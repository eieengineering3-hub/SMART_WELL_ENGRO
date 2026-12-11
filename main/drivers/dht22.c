/**
 * ============================================================================
 * DHT22 Temperature & Humidity Sensor Driver - Implementation
 * ============================================================================
 * 
 * This driver implements the single-wire protocol for DHT22/AM2302 sensors.
 * Communication is timing-critical and requires precise microsecond delays.
 * 
 * PROTOCOL:
 * 1. Host pulls line low for >1ms to signal start
 * 2. Host releases line (pulled high by external resistor)
 * 3. DHT22 responds with 80us low + 80us high
 * 4. DHT22 sends 40 bits:
 *    - Each bit: 50us low + (26-28us=0 or 70us=1) high
 * 5. Data format: [RH_MSB][RH_LSB][Temp_MSB][Temp_LSB][Checksum]
 * 
 * AUTHOR: [Sarmad Shabbir]
 * DATE: February 2, 2026
 * ============================================================================
 */

#include "dht22.h"
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"

#define DHT_GPIO GPIO_NUM_6

static const char *TAG = "DHT22";
static portMUX_TYPE dht_spinlock = portMUX_INITIALIZER_UNLOCKED;

/**
 * @brief Wait for GPIO pin to reach specific level with timeout
 * 
 * @param level Expected GPIO level (0 or 1)
 * @param timeout_us Maximum wait time in microseconds
 * @return Number of microseconds waited (>=timeout_us indicates timeout)
 */
static int wait_for_state(int level, int timeout_us) {
    int count = 0;
    while (gpio_get_level(DHT_GPIO) != level && count < timeout_us) {
        count++;
        esp_rom_delay_us(1);
    }
    return count;
}

/**
 * @brief Read raw 40-bit data from DHT22 sensor
 * 
 * This function performs the complete communication sequence:
 * - Send start signal
 * - Wait for DHT22 response
 * - Read 40 data bits (5 bytes)
 * 
 * @param data Array to store 5 bytes of raw data
 * @return ESP_OK on success
 *         ESP_ERR_TIMEOUT if communication timeout occurred
 */
static esp_err_t dht22_read_raw(uint8_t data[5]) {
    memset(data, 0, 5);
    
    // Step 1: Send start signal using PUSH-PULL output (not open-drain)
    // This ensures a strong LOW signal that the DHT22 can detect
    gpio_set_direction(DHT_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(DHT_GPIO, 0);
    // NOTE: pdMS_TO_TICKS(3) = 0 at 100Hz tick rate (integer truncation)!
    // Use precise busy-wait instead to guarantee the required >1ms LOW pulse.
    esp_rom_delay_us(3000);  // Pull LOW for exactly 3ms (DHT22 needs >1ms)
    
    // Step 2: Release line and switch to input with pull-up
    // Enter critical section BEFORE releasing to avoid missing DHT22's fast response
    portENTER_CRITICAL(&dht_spinlock);
    
    // Drive HIGH briefly then switch to input
    gpio_set_level(DHT_GPIO, 1);
    esp_rom_delay_us(20);               // 20us HIGH
    
    // Switch to input with pull-up using direct register writes (faster than gpio_config)
    gpio_set_direction(DHT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(DHT_GPIO, GPIO_PULLUP_ONLY);
    
    // Step 3: Wait for DHT22 response
    // DHT22 pulls LOW for ~80us after 20-40us delay, then HIGH for ~80us
    int cnt = wait_for_state(0, 1000);  // 1ms timeout - very generous
    if (cnt >= 1000) {
        portEXIT_CRITICAL(&dht_spinlock);
        ESP_LOGW(TAG, "No response from DHT22 (GPIO%d stuck HIGH) - check wiring!", DHT_GPIO);
        return ESP_ERR_TIMEOUT;
    }
    
    // Wait for line to go HIGH (sensor response high phase)
    if (wait_for_state(1, 100) >= 100) {
        portEXIT_CRITICAL(&dht_spinlock);
        ESP_LOGW(TAG, "Timeout waiting for DHT22 response (high)");
        return ESP_ERR_TIMEOUT;
    }
    
    // Wait for line to go LOW (start of first data bit)
    if (wait_for_state(0, 100) >= 100) {
        portEXIT_CRITICAL(&dht_spinlock);
        ESP_LOGW(TAG, "Timeout waiting for data start");
        return ESP_ERR_TIMEOUT;
    }
    
    // Step 3: Read 40 bits (5 bytes)
    for (int i = 0; i < 40; i++) {
        // Wait for start of bit (line goes HIGH after ~50us low)
        if (wait_for_state(1, 80) >= 80) {
            portEXIT_CRITICAL(&dht_spinlock);
            ESP_LOGW(TAG, "Timeout on bit %d (start)", i);
            return ESP_ERR_TIMEOUT;
        }
        
        // Measure high pulse width: 26-28us = 0, 70us = 1
        int high_time = wait_for_state(0, 100);
        
        if (high_time >= 100) {
            portEXIT_CRITICAL(&dht_spinlock);
            ESP_LOGW(TAG, "Timeout on bit %d (data)", i);
            return ESP_ERR_TIMEOUT;
        }
        
        // If high pulse > 40us, it's a '1'
        if (high_time > 40) {
            data[i / 8] |= (1 << (7 - (i % 8)));
        }
    }
    
    portEXIT_CRITICAL(&dht_spinlock);
    
    return ESP_OK;
}

/**
 * @brief Parse and validate DHT22 raw data
 * 
 * Validates checksum and extracts temperature and humidity values.
 * 
 * @param data Raw 5-byte data from sensor
 * @param temperature Pointer to store temperature (can be NULL)
 * @param humidity Pointer to store humidity (can be NULL)
 * @return ESP_OK on success, ESP_FAIL if checksum failed
 */
static esp_err_t dht22_parse(uint8_t data[5], float *temperature, float *humidity) {
    // Verify checksum
    uint8_t checksum = data[0] + data[1] + data[2] + data[3];
    if (checksum != data[4]) {
        ESP_LOGW(TAG, "Checksum failed: [%02X %02X %02X %02X] sum=%02X != %02X", 
                 data[0], data[1], data[2], data[3], checksum, data[4]);
        return ESP_FAIL;
    }
    
    // Calculate humidity (16 bits)
    if (humidity != NULL) {
        uint16_t hum = (data[0] << 8) | data[1];
        *humidity = hum / 10.0f;
        
        // Sanity check
        if (*humidity < 0 || *humidity > 100) {
            ESP_LOGW(TAG, "Humidity out of range: %.1f%%", *humidity);
            return ESP_FAIL;
        }
    }
    
    // Calculate temperature (16 bits, MSB is sign bit)
    if (temperature != NULL) {
        uint16_t temp = (data[2] << 8) | data[3];
        if (temp & 0x8000) {
            *temperature = -((temp & 0x7FFF) / 10.0f);
        } else {
            *temperature = temp / 10.0f;
        }
        
        // Sanity check
        if (*temperature < -40 || *temperature > 80) {
            ESP_LOGW(TAG, "Temperature out of range: %.1f°C", *temperature);
            return ESP_FAIL;
        }
    }
    
    return ESP_OK;
}

/**
 * @brief Initialize DHT22 sensor
 * 
 * Configures GPIO as input with pull-up and waits for sensor to stabilize.
 */
esp_err_t dht22_init(void) {
    // Configure GPIO as open-drain with pull-up
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << DHT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO config failed");
        return ret;
    }
    
    // Wait for DHT22 to stabilize
    vTaskDelay(pdMS_TO_TICKS(2000));
    
    ESP_LOGI(TAG, "DHT22 initialized on GPIO %d", DHT_GPIO);
    ESP_LOGI(TAG, "Note: External 4.7K-10K pull-up resistor recommended");
    return ESP_OK;
}

/**
 * @brief Read temperature from DHT22 sensor
 * 
 * Note: DHT22 requires at least 2 seconds between consecutive reads.
 */
esp_err_t dht22_read_temperature(float *temperature) {
    if (!temperature) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // DHT22 is unreliable — retry up to 3 times with 2s gaps
    for (int attempt = 0; attempt < 3; attempt++) {
        uint8_t data[5];
        
        esp_err_t ret = dht22_read_raw(data);
        if (ret == ESP_OK) {
            ret = dht22_parse(data, temperature, NULL);
            if (ret == ESP_OK) {
                return ESP_OK;
            }
        }
        
        if (attempt < 2) {
            vTaskDelay(pdMS_TO_TICKS(2000));  // DHT22 needs 2s between reads
        }
    }
    
    return ESP_ERR_TIMEOUT;
}

/**
 * @brief Read temperature and humidity from DHT22 sensor
 * 
 * Note: DHT22 requires at least 2 seconds between consecutive reads.
 */
esp_err_t dht22_read(float *temperature, float *humidity) {
    if (!temperature || !humidity) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint8_t data[5];
    
    esp_err_t ret = dht22_read_raw(data);
    if (ret != ESP_OK) {
        return ret;
    }
    
    ret = dht22_parse(data, temperature, humidity);
    if (ret != ESP_OK) {
        return ret;
    }
    
    return ESP_OK;
}

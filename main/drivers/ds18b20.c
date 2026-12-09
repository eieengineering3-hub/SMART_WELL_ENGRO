/**
 * ============================================================================
 * DS18B20 Waterproof Temperature Sensor Driver — Implementation
 * ============================================================================
 *
 * Implements the Dallas/Maxim 1-Wire protocol for the DS18B20.
 *
 * PROTOCOL SUMMARY:
 *  1. Reset pulse  : master pulls low ≥480 µs, releases; device responds
 *                    with a presence pulse (60–240 µs low).
 *  2. Write '1' bit: pull low 6 µs, release for 64 µs.
 *  3. Write '0' bit: pull low 60 µs, release 10 µs (recovery).
 *  4. Read  bit    : pull low 6 µs, release, sample after 9 µs.
 *  5. Commands used:
 *       0xCC  Skip ROM     (single device on bus)
 *       0x44  Convert T    (start temperature conversion)
 *       0xBE  Read Scratchpad (9 bytes, byte 8 = CRC-8)
 *
 * CRC:
 *   Polynomial X^8 + X^5 + X^4 + 1 (0x8C reflected).
 *   Valid scratchpad has CRC of bytes 0–7 equal to byte 8.
 *
 * TEMPERATURE:
 *   Bytes 0–1 of scratchpad = signed 16-bit, LSB first.
 *   Temperature (°C) = raw_value / 16.0  (12-bit resolution default).
 *
 * AUTHOR: [Sarmad Shabbir]
 * DATE: June 2026
 * ============================================================================
 */

#include "ds18b20.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"

#define DS18B20_GPIO  GPIO_NUM_5

static const char *TAG = "DS18B20";
static portMUX_TYPE ow_spinlock = portMUX_INITIALIZER_UNLOCKED;

/* ── Low-level 1-Wire helpers ──────────────────────────────────── */

/** Drive the data line LOW (push-pull output). */
static IRAM_ATTR void ow_drive_low(void)
{
    gpio_set_direction(DS18B20_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(DS18B20_GPIO, 0);
}

/** Release data line — becomes HIGH via external pull-up (input mode). */
static IRAM_ATTR void ow_release(void)
{
    gpio_set_direction(DS18B20_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(DS18B20_GPIO, GPIO_PULLUP_ONLY);
}

/**
 * @brief Issue a 1-Wire reset and detect the presence pulse.
 * @return true if a device responded with a presence pulse.
 */
static IRAM_ATTR bool ow_reset(void)
{
    ow_drive_low();
    esp_rom_delay_us(480);   /* ≥480 µs reset pulse                  */
    ow_release();
    esp_rom_delay_us(70);    /* Wait for presence: device pulls low   */
                             /* within 15–60 µs, holds 60–240 µs     */
    bool present = (gpio_get_level(DS18B20_GPIO) == 0);
    esp_rom_delay_us(410);   /* Complete the 480 µs recovery window   */
    return present;
}

/**
 * @brief Write a single bit onto the 1-Wire bus.
 * @param bit  1 → write '1',  0 → write '0'
 */
static IRAM_ATTR void ow_write_bit(int bit)
{
    if (bit) {
        ow_drive_low();
        esp_rom_delay_us(6);    /* 6 µs low for '1' */
        ow_release();
        esp_rom_delay_us(64);   /* Remainder of 70 µs time slot */
    } else {
        ow_drive_low();
        esp_rom_delay_us(60);   /* 60 µs low for '0' */
        ow_release();
        esp_rom_delay_us(10);   /* Recovery */
    }
}

/**
 * @brief Write a byte onto the 1-Wire bus (LSB first).
 */
static IRAM_ATTR void ow_write_byte(uint8_t byte)
{
    for (int i = 0; i < 8; i++) {
        ow_write_bit(byte & 0x01);
        byte >>= 1;
    }
}

/**
 * @brief Read a single bit from the 1-Wire bus.
 * @return 0 or 1
 */
static IRAM_ATTR int ow_read_bit(void)
{
    ow_drive_low();
    esp_rom_delay_us(6);    /* Low strobe ~6 µs   */
    ow_release();
    esp_rom_delay_us(9);    /* Wait, then sample  */
    int bit = gpio_get_level(DS18B20_GPIO);
    esp_rom_delay_us(55);   /* Remainder of slot  */
    return bit;
}

/**
 * @brief Read a byte from the 1-Wire bus (LSB first).
 */
static IRAM_ATTR uint8_t ow_read_byte(void)
{
    uint8_t byte = 0;
    for (int i = 0; i < 8; i++) {
        if (ow_read_bit()) {
            byte |= (1 << i);
        }
    }
    return byte;
}

/* ── CRC-8 (Dallas/Maxim, polynomial 0x31, reflected 0x8C) ────── */

static uint8_t ow_crc8(const uint8_t *data, int len)
{
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; j++) {
            uint8_t mix = (crc ^ byte) & 0x01;
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            byte >>= 1;
        }
    }
    return crc;
}

/* ── Public API ────────────────────────────────────────────────── */

esp_err_t ds18b20_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask   = (1ULL << DS18B20_GPIO),
        .mode           = GPIO_MODE_INPUT,
        .pull_up_en     = GPIO_PULLUP_ENABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(500));   /* Let sensor power up */

    portENTER_CRITICAL(&ow_spinlock);
    bool present = ow_reset();
    portEXIT_CRITICAL(&ow_spinlock);

    if (!present) {
        ESP_LOGW(TAG, "DS18B20 not detected on GPIO %d — check wiring & pull-up!", DS18B20_GPIO);
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "DS18B20 detected on GPIO %d (4.7K pull-up required)", DS18B20_GPIO);
    return ESP_OK;
}

esp_err_t ds18b20_read_temperature(float *temperature)
{
    if (!temperature) {
        return ESP_ERR_INVALID_ARG;
    }

    /* ── Step 1: Send Convert T command ─────────────────────── */
    portENTER_CRITICAL(&ow_spinlock);
    bool present = ow_reset();
    if (!present) {
        portEXIT_CRITICAL(&ow_spinlock);
        ESP_LOGW(TAG, "No presence pulse (Convert T phase)");
        return ESP_ERR_TIMEOUT;
    }
    ow_write_byte(0xCC);   /* Skip ROM (single device) */
    ow_write_byte(0x44);   /* Convert T                */
    portEXIT_CRITICAL(&ow_spinlock);

    /* Wait for 12-bit conversion to complete (max 750 ms) */
    vTaskDelay(pdMS_TO_TICKS(800));

    /* ── Step 2: Read Scratchpad (9 bytes) ───────────────────── */
    portENTER_CRITICAL(&ow_spinlock);
    present = ow_reset();
    if (!present) {
        portEXIT_CRITICAL(&ow_spinlock);
        ESP_LOGW(TAG, "No presence pulse (Read Scratchpad phase)");
        return ESP_ERR_TIMEOUT;
    }
    ow_write_byte(0xCC);   /* Skip ROM */
    ow_write_byte(0xBE);   /* Read Scratchpad */

    uint8_t sp[9];
    for (int i = 0; i < 9; i++) {
        sp[i] = ow_read_byte();
    }
    portEXIT_CRITICAL(&ow_spinlock);

    /* ── CRC check ───────────────────────────────────────────── */
    uint8_t crc = ow_crc8(sp, 8);
    if (crc != sp[8]) {
        ESP_LOGW(TAG, "CRC mismatch: calc=0x%02X, recv=0x%02X  [%02X %02X %02X %02X %02X %02X %02X %02X %02X]",
                 crc, sp[8],
                 sp[0], sp[1], sp[2], sp[3], sp[4], sp[5], sp[6], sp[7], sp[8]);
        return ESP_FAIL;
    }

    /* ── Parse temperature ───────────────────────────────────── */
    int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
    float temp  = raw / 16.0f;   /* 12-bit: 1 LSB = 0.0625 °C */

    if (temp < -55.0f || temp > 125.0f) {
        ESP_LOGW(TAG, "Temperature out of range: %.2f °C", temp);
        return ESP_FAIL;
    }

    *temperature = temp;
    ESP_LOGI(TAG, "Temperature: %.2f °C", temp);
    return ESP_OK;
}

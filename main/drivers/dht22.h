/**
 * ============================================================================
 * DHT22 Temperature & Humidity Sensor Driver
 * ============================================================================
 * 
 * HARDWARE:
 * - DHT22 (AM2302) digital temperature and humidity sensor
 * - GPIO: GPIO_NUM_6
 * - External pull-up resistor: 4.7K-10K to 3.3V (recommended)
 * 
 * FEATURES:
 * - Temperature range: -40°C to +80°C (±0.5°C accuracy)
 * - Humidity range: 0-100% RH (±2% accuracy)
 * - Single-wire digital interface
 * 
 * TIMING:
 * - Minimum sampling period: 2 seconds
 * - Data transmission: ~5ms
 * 
 * AUTHOR: [Sarmad Shabbir]
 * DATE: February 2, 2026
 * ============================================================================
 */

#ifndef DHT22_H
#define DHT22_H

#include "esp_err.h"

/**
 * @brief Initialize DHT22 sensor
 * 
 * Configures GPIO and waits for sensor to stabilize (2 seconds).
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t dht22_init(void);

/**
 * @brief Read temperature from DHT22 sensor
 * 
 * Performs a complete sensor read cycle (~5ms).
 * Note: DHT22 requires at least 2 seconds between consecutive reads.
 * 
 * @param temperature Pointer to store temperature in degrees Celsius
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if temperature pointer is NULL
 *         ESP_ERR_TIMEOUT if communication timeout occurred
 *         ESP_FAIL if checksum validation failed
 */
esp_err_t dht22_read_temperature(float *temperature);

/**
 * @brief Read temperature and humidity from DHT22 sensor
 * 
 * Performs a complete sensor read cycle (~5ms).
 * Note: DHT22 requires at least 2 seconds between consecutive reads.
 * 
 * @param temperature Pointer to store temperature in degrees Celsius
 * @param humidity Pointer to store relative humidity (0-100%)
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if pointers are NULL
 *         ESP_ERR_TIMEOUT if communication timeout occurred
 *         ESP_FAIL if checksum validation failed
 */
esp_err_t dht22_read(float *temperature, float *humidity);

#endif // DHT22_H

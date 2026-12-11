/**
 * ============================================================================
 * DS18B20 Waterproof Temperature Sensor Driver
 * ============================================================================
 *
 * HARDWARE:
 * - DS18B20 waterproof digital temperature sensor
 * - GPIO: GPIO_NUM_6 (1-Wire data line)
 * - External pull-up resistor: 4.7K to 3.3V (REQUIRED)
 *
 * FEATURES:
 * - Temperature range: -55°C to +125°C (±0.5°C from -10°C to +85°C)
 * - Resolution: 12-bit (0.0625°C LSB) — default power-on setting
 * - Single-wire (1-Wire) digital interface
 *
 * TIMING:
 * - Temperature conversion: up to 750 ms (12-bit)
 * - Minimum read interval: ~1 second recommended
 *
 * WIRING (3-wire, external VCC mode):
 *   Red   → 3.3V
 *   Black → GND
 *   Yellow → GPIO_NUM_6  (+ 4.7K pull-up to 3.3V)
 *
 * AUTHOR: [Sarmad Shabbir]
 * DATE: June 2026
 * ============================================================================
 */

#ifndef DS18B20_H
#define DS18B20_H

#include "esp_err.h"

/**
 * @brief Initialize DS18B20 sensor
 *
 * Configures GPIO with pull-up and confirms device presence.
 *
 * @return ESP_OK on success (device present), ESP_ERR_NOT_FOUND if absent
 */
esp_err_t ds18b20_init(void);

/**
 * @brief Read temperature from DS18B20 sensor
 *
 * Issues Convert-T command, waits 800 ms for 12-bit conversion,
 * then reads and validates the 9-byte scratchpad via CRC-8.
 *
 * @param temperature Pointer to store temperature in degrees Celsius
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if temperature pointer is NULL
 *         ESP_ERR_TIMEOUT     if no presence pulse detected
 *         ESP_FAIL            if CRC check fails or value is out of range
 */
esp_err_t ds18b20_read_temperature(float *temperature);

#endif /* DS18B20_H */

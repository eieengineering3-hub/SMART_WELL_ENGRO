#ifndef DRIVERS_SPI_DIAG_H
#define DRIVERS_SPI_DIAG_H

#include <stdbool.h>
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * SPI Bus helper for shared SPI2 bus (W5500, ATM90E32, LoRa)
 * 
 * Uses a GLOBAL mutex to prevent bus contention between devices.
 * All devices sharing SPI2 must use spi_diag_transmit() to ensure
 * atomic SPI transactions.
 */

/* Initialize SPI mutex - MUST be called before any SPI transactions */
void spi_diag_init(void);

/* Get the global SPI mutex for external use (e.g., ATM90E32 driver) */
SemaphoreHandle_t spi_diag_get_mutex(void);

/* Take the SPI bus mutex (use for multi-transaction sequences) */
void spi_diag_take_mutex(void);

/* Give the SPI bus mutex */
void spi_diag_give_mutex(void);

/* Set radio active flag - prevents ATM90E32 readings during LoRa TX/RX */
void spi_diag_set_radio_active(bool active);

/* Check if radio is currently active */
bool spi_diag_is_radio_active(void);

/* Get milliseconds since radio last went idle */
uint32_t spi_diag_ms_since_radio_idle(void);

/* Set ATM90E32 reading active flag - prevents LoRa TX during ATM reads */
void spi_diag_set_atm_reading(bool active);

/* Check if ATM90E32 is currently reading */
bool spi_diag_is_atm_reading(void);

/* Transmit wrapper with mutex protection for bus arbitration */
esp_err_t spi_diag_transmit(spi_device_handle_t handle, spi_transaction_t *trans);

#ifdef __cplusplus
}
#endif

#endif // DRIVERS_SPI_DIAG_H

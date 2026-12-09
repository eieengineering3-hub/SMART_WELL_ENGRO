/**
 * ============================================================================
 * SPI DIAGNOSTICS AND BUS ARBITRATION MODULE
 * ============================================================================
 * 
 * OVERVIEW:
 * ---------
 * This module provides SPI transaction wrappers with optional mutex protection
 * for coordinating access between multiple devices on the shared SPI2 bus.
 * 
 * BUS ARCHITECTURE:
 * -----------------
 * Three devices share SPI2_HOST:
 *   1. W5500 Ethernet (CS=37) - Uses ESP-IDF's internal bus locking
 *   2. ATM90E32 Energy Meter (CS=48) - Uses this module's mutex
 *   3. LoRa SX127x (CS=41) - Uses this module's mutex
 * 
 * MUTEX STRATEGY:
 * ---------------
 * - W5500 driver handles its own bus arbitration internally
 * - ATM90E32 and LoRa use the global mutex provided here
 * - The mutex prevents simultaneous access which could corrupt data
 * 
 * USAGE:
 * ------
 * 1. Call spi_diag_init() once at startup
 * 2. Use spi_diag_transmit() instead of spi_device_transmit()
 * 3. Optionally use spi_diag_take_mutex/give_mutex for multi-transaction
 *    operations that need atomicity
 * 
 * KNOWN ISSUES:
 * -------------
 * The LoRa SX127x module has a MISO tri-state issue. Even with CS HIGH,
 * it can drive the MISO line and interfere with other devices. The solution
 * is to keep LoRa in SLEEP mode when not actively transmitting.
 * 
 * ============================================================================
 */

#include "drivers/spi_diag.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include <stdbool.h>

static const char *TAG = "SPI_DIAG";

/**
 * @brief Global SPI mutex for bus arbitration
 * 
 * This mutex is shared by ATM90E32 and LoRa drivers to prevent
 * simultaneous SPI transactions. W5500 uses ESP-IDF's internal
 * bus locking mechanism instead.
 */
static SemaphoreHandle_t g_spi_bus_mutex = NULL;

/**
 * @brief Radio active flag
 * 
 * Set to true when LoRa is performing TX/RX operations.
 * ATM90E32 should defer readings while this flag is set to
 * avoid SPI bus contention and corrupted readings.
 */
static volatile bool g_radio_active = false;
static volatile uint32_t g_radio_active_since = 0;
static volatile uint32_t g_radio_last_idle_time = 0;  // Tick when radio LAST went idle
static volatile bool g_atm_reading_active = false;     // TRUE when ATM90E32 is reading

/**
 * @brief Set the radio active flag
 * 
 * Call this when starting a LoRa TX or RX sequence.
 * This prevents ATM90E32 from interleaving reads during the sequence.
 */
void spi_diag_set_radio_active(bool active)
{
    g_radio_active = active;
    if (active) {
        g_radio_active_since = xTaskGetTickCount();
        ESP_LOGI(TAG, ">>> RADIO ACTIVE - ATM90E32 should wait <<<");
    } else {
        g_radio_last_idle_time = xTaskGetTickCount();
        ESP_LOGI(TAG, ">>> RADIO IDLE - ATM90E32 can proceed <<<");
    }
}

/**
 * @brief Get milliseconds since radio last went idle
 * @return ms since radio finished, or UINT32_MAX if never been active
 */
uint32_t spi_diag_ms_since_radio_idle(void)
{
    if (g_radio_last_idle_time == 0) return UINT32_MAX;  // Never been active
    return (xTaskGetTickCount() - g_radio_last_idle_time) * portTICK_PERIOD_MS;
}

/**
 * @brief Set/clear ATM90E32 reading active flag
 * When set, LoRa task must NOT start new TX operations.
 */
void spi_diag_set_atm_reading(bool active)
{
    g_atm_reading_active = active;
    if (active) {
        ESP_LOGI(TAG, ">>> ATM90E32 READING - LoRa must wait <<<");
    } else {
        ESP_LOGI(TAG, ">>> ATM90E32 DONE - LoRa can proceed <<<");
    }
}

/**
 * @brief Check if ATM90E32 is currently reading
 * @return true if ATM90E32 is doing SPI reads, false otherwise
 */
bool spi_diag_is_atm_reading(void)
{
    return g_atm_reading_active;
}

/**
 * @brief Check if radio is currently active
 * 
 * @return true if LoRa is doing TX/RX, false otherwise
 */
bool spi_diag_is_radio_active(void)
{
    // Safety timeout: if radio_active has been set for more than 5 seconds, clear it
    // This prevents a stuck flag from permanently blocking ATM90E32
    if (g_radio_active) {
        uint32_t elapsed = (xTaskGetTickCount() - g_radio_active_since) * portTICK_PERIOD_MS;
        if (elapsed > 5000) {
            g_radio_active = false;
            ESP_LOGW(TAG, "Radio active flag timed out after %lu ms - clearing", elapsed);
        }
    }
    return g_radio_active;
}

/**
 * @brief Initialize SPI diagnostics module
 * 
 * Creates the global SPI bus mutex. Should be called once during
 * system initialization, before any SPI devices are used.
 */
void spi_diag_init(void)
{
    if (g_spi_bus_mutex == NULL) {
        g_spi_bus_mutex = xSemaphoreCreateMutex();
        if (g_spi_bus_mutex == NULL) {
            ESP_LOGE(TAG, "Failed to create SPI bus mutex!");
        } else {
            ESP_LOGI(TAG, "SPI bus mutex initialized - shared by ATM90E32 and LoRa");
        }
    }
}

/**
 * @brief Get the SPI bus mutex handle
 * 
 * @return SemaphoreHandle_t The mutex handle, or NULL if not initialized
 * 
 * Useful for drivers that need direct access to the mutex for
 * complex multi-transaction operations.
 */
SemaphoreHandle_t spi_diag_get_mutex(void)
{
    return g_spi_bus_mutex;
}

/**
 * @brief Acquire the SPI bus mutex (blocking)
 * 
 * Blocks indefinitely until the mutex is available. Use this for
 * multi-transaction sequences that must be atomic.
 * 
 * Always pair with spi_diag_give_mutex().
 */
void spi_diag_take_mutex(void)
{
    if (g_spi_bus_mutex != NULL) {
        xSemaphoreTake(g_spi_bus_mutex, portMAX_DELAY);
    }
}

/**
 * @brief Release the SPI bus mutex
 * 
 * Must be called after spi_diag_take_mutex() when the transaction
 * sequence is complete.
 */
void spi_diag_give_mutex(void)
{
    if (g_spi_bus_mutex != NULL) {
        xSemaphoreGive(g_spi_bus_mutex);
    }
}

/**
 * @brief Perform an SPI transaction with mutex protection
 * 
 * @param handle SPI device handle from spi_bus_add_device()
 * @param trans  Pointer to transaction structure
 * @return ESP_OK on success, error code on failure
 * 
 * This function:
 * 1. Acquires the SPI bus mutex (100ms timeout, proceeds anyway if timeout)
 * 2. Performs the SPI transaction
 * 3. Releases the mutex
 * 
 * The short timeout prevents deadlocks while still providing
 * protection for most cases.
 */
esp_err_t spi_diag_transmit(spi_device_handle_t handle, spi_transaction_t *trans)
{
    if (handle == NULL || trans == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    esp_err_t rc = ESP_OK;
    
    /* Take the mutex to serialize with ATM90E32/LoRa */
    /* W5500 uses ESP-IDF's internal bus locking via spi_device_acquire_bus */
    if (g_spi_bus_mutex != NULL) {
        if (xSemaphoreTake(g_spi_bus_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGW(TAG, "SPI mutex timeout - proceeding anyway");
        }
    }
    
    /* Perform the SPI transaction */
    rc = spi_device_transmit(handle, trans);
    
    /* Release the mutex */
    if (g_spi_bus_mutex != NULL) {
        xSemaphoreGive(g_spi_bus_mutex);
    }
    
    return rc;
}

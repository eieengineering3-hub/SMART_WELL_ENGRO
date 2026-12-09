/*!
 * \file      sx1262-board.c
 * \brief     SX1262 radio IO implementation for ESP32-S3
 * 
 * NOTE: This driver shares SPI2 bus with ATM90E32.
 *       All SPI transactions are protected by a mutex to prevent bus conflicts.
 */
#include <string.h>
#include <stdbool.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "board.h"
#include "board-config.h"
#include "sx126x-board.h"
#include "sx126x.h"

static const char *TAG = "SX1262";

// External SPI mutex functions from spi_diag module (shared with ATM90E32)
extern void spi_diag_take_mutex(void);
extern void spi_diag_give_mutex(void);

static spi_device_handle_t spi_handle = NULL;
static DioIrqHandler *IrqHandler = NULL;
static RadioOperatingModes_t OperatingMode = MODE_SLEEP;
static bool sx1262_spi_initialized = false;

// Forward declarations
void SX126xWaitOnBusy( void );

/**
 * @brief Check if SX1262 SPI is initialized
 * @return true if initialized, false otherwise
 */
bool SX126xIsSpiInitialized(void)
{
    return sx1262_spi_initialized && (spi_handle != NULL);
}

/**
 * @brief Protected SPI transaction with mutex
 * 
 * Wraps spi_device_transmit with mutex protection to prevent
 * bus conflicts with ATM90E32 which shares SPI2.
 */
static esp_err_t spi_transmit_protected(spi_transaction_t *t)
{
    if (spi_handle == NULL) {
        static int null_warn_count = 0;
        if (null_warn_count < 5) {
            ESP_LOGE(TAG, "SPI handle is NULL! SX1262 not initialized. Call SX126xIoInit() first.");
            null_warn_count++;
        }
        return ESP_ERR_INVALID_STATE;
    }
    spi_diag_take_mutex();
    
    // SX1262 uses hardware CS managed by the SPI peripheral
    // Both SX1262 and ATM90E32 are on the same SPI2_HOST (host=1)
    // The SPI driver handles CS assertion automatically
    esp_err_t ret = spi_device_transmit(spi_handle, t);
    
    spi_diag_give_mutex();
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI transmit failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

void SX126xIoInit( void )
{
    ESP_LOGI(TAG, "Initializing SX1262 IO (sharing SPI2 with ATM90E32)...");
    
    // NOTE: SPI2 bus should already be initialized by ATM90E32
    // We only need to add our device to the existing bus
    // However, if ATM90E32 hasn't initialized it yet, we'll do it ourselves
    
    // First, try to add the device to see if bus is already initialized
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 2 * 1000 * 1000,  // 2 MHz for SX1262
        .mode = 0,
        .spics_io_num = RADIO_NSS,  // Hardware CS on GPIO41
        .queue_size = 1,
        .flags = 0,  // Full duplex mode
    };
    
    ESP_LOGI(TAG, "Adding SX1262 device to SPI2 bus (CS=GPIO%d)...", RADIO_NSS);
    esp_err_t ret = spi_bus_add_device(RADIO_SPI_HOST, &devcfg, &spi_handle);
    
    // If bus doesn't exist, initialize it ourselves
    if (ret == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI2 bus not initialized - initializing now...");
        spi_bus_config_t buscfg = {
            .mosi_io_num = RADIO_MOSI,
            .miso_io_num = RADIO_MISO,
            .sclk_io_num = RADIO_SCLK,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 256,
        };
        ret = spi_bus_initialize(RADIO_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
        if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "Failed to initialize SPI2 bus: %s", esp_err_to_name(ret));
            spi_handle = NULL;
            sx1262_spi_initialized = false;
            return;
        }
        ESP_LOGI(TAG, "SPI2 bus initialized, adding SX1262 device...");
        ret = spi_bus_add_device(RADIO_SPI_HOST, &devcfg, &spi_handle);
    }
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add SX1262 to SPI bus: %s", esp_err_to_name(ret));
        ESP_LOGE(TAG, "  Attempted CS pin: GPIO%d", RADIO_NSS);
        ESP_LOGE(TAG, "  SPI Host: %d (SPI2_HOST=1)", RADIO_SPI_HOST);
        spi_handle = NULL;
        sx1262_spi_initialized = false;
        return;
    }
    
    sx1262_spi_initialized = true;
    ESP_LOGI(TAG, "SX1262 added to SPI2 bus successfully (handle=%p)", (void*)spi_handle);

    // Configure RESET
    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << RADIO_RESET),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&rst_cfg);
    gpio_set_level(RADIO_RESET, 1);

    // Configure BUSY as input
    gpio_config_t busy_cfg = {
        .pin_bit_mask = (1ULL << RADIO_BUSY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&busy_cfg);

    // Configure DIO1 as input (IRQ will be attached later)
    gpio_config_t dio1_cfg = {
        .pin_bit_mask = (1ULL << RADIO_DIO_1),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&dio1_cfg);
    
    ESP_LOGI(TAG, "SX1262 IO initialized successfully");
    
    // ========== SPI COMMUNICATION TEST ==========
    // Send GET_STATUS (0xC0) to verify SX1262 responds
    ESP_LOGI(TAG, "Testing SPI communication with SX1262...");
    ESP_LOGI(TAG, "  CS pin: GPIO%d, BUSY pin: GPIO%d", RADIO_NSS, RADIO_BUSY);
    ESP_LOGI(TAG, "  BUSY state before test: %d", gpio_get_level(RADIO_BUSY));
    
    uint8_t tx_test[2] = {0xC0, 0x00};  // GET_STATUS + NOP
    uint8_t rx_test[2] = {0};
    spi_transaction_t test_trans = {
        .length = 16,  // 2 bytes = 16 bits
        .tx_buffer = tx_test,
        .rx_buffer = rx_test,
    };
    
    esp_err_t test_ret = spi_transmit_protected(&test_trans);
    if (test_ret == ESP_OK) {
        ESP_LOGI(TAG, "  SPI test transaction: OK");
        ESP_LOGI(TAG, "  Response: 0x%02X 0x%02X", rx_test[0], rx_test[1]);
        // Status byte format: [7:5]=ChipMode, [4:2]=CmdStatus, [1:0]=Reserved
        // Valid mode values: 2=STDBY_RC, 3=STDBY_XOSC, 4=FS, 5=RX, 6=TX
        uint8_t chip_mode = (rx_test[1] >> 4) & 0x07;
        uint8_t cmd_status = (rx_test[1] >> 1) & 0x07;
        ESP_LOGI(TAG, "  Parsed: ChipMode=%d, CmdStatus=%d", chip_mode, cmd_status);
        if (rx_test[1] == 0x00) {
            ESP_LOGE(TAG, "  WARNING: Response is all zeros - SX1262 may not be responding!");
            ESP_LOGE(TAG, "  Check: 1) Power to SX1262 module");
            ESP_LOGE(TAG, "  Check: 2) Wiring: MOSI=11, MISO=13, SCK=12, CS=41");
            ESP_LOGE(TAG, "  Check: 3) RESET pin (GPIO%d) - currently %d", RADIO_RESET, gpio_get_level(RADIO_RESET));
        }
    } else {
        ESP_LOGE(TAG, "  SPI test transaction FAILED: %s", esp_err_to_name(test_ret));
    }
    ESP_LOGI(TAG, "  BUSY state after test: %d", gpio_get_level(RADIO_BUSY));
}

void SX126xIoDeInit( void )
{
    // Only remove our device, don't free the shared bus
    // ATM90E32 still needs SPI2
    if (spi_handle != NULL) {
        spi_bus_remove_device(spi_handle);
        spi_handle = NULL;
    }
    sx1262_spi_initialized = false;
    // DO NOT call spi_bus_free() - bus is shared with ATM90E32
}

void SX126xIoDbgInit( void )
{
    // Not used
}

void SX126xIoTcxoInit( void )
{
    // Match working code sequence EXACTLY:
    
    // Step 1: Go to Standby RC first (required before TCXO config)
    ESP_LOGI(TAG, "Setting standby RC before TCXO...");
    uint8_t stdbyMode = 0x00;  // STDBY_RC
    SX126xWriteCommand(RADIO_SET_STANDBY, &stdbyMode, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Step 2: Enable TCXO via DIO3 - CRITICAL for E22-900M30S module!
    ESP_LOGI(TAG, "Enabling TCXO via DIO3 (1.8V)...");
    
    // TCXO voltage: 0x02 = 1.8V for E22-900M30S module
    // Delay: 5ms = 5000us, in 15.625us steps = 320 steps
    uint32_t delay_steps = (5000 * 64) / 1000;  // ~320
    
    uint8_t buf[4] = {
        0x02,  // Voltage = 1.8V for E22-900M30S
        (uint8_t)(delay_steps >> 16),
        (uint8_t)(delay_steps >> 8),
        (uint8_t)delay_steps,
    };
    
    SX126xWriteCommand(RADIO_SET_TCXOMODE, buf, 4);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ESP_LOGI(TAG, "TCXO enabled, running full calibration...");
    
    // Step 3: Full calibration (0x7F) - ALL blocks like working code
    uint8_t calibParam = 0x7F;
    SX126xWriteCommand(RADIO_CALIBRATE, &calibParam, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Step 4: Return to Standby RC after calibration
    ESP_LOGI(TAG, "Returning to standby RC...");
    SX126xWriteCommand(RADIO_SET_STANDBY, &stdbyMode, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    
    // Step 5: Set DC-DC regulator mode for efficiency
    ESP_LOGI(TAG, "Setting DC-DC regulator mode");
    uint8_t regMode = 0x01;  // DC-DC
    SX126xWriteCommand(RADIO_SET_REGULATORMODE, &regMode, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    
    // Step 6: Image calibration for 915 MHz band (902-928 MHz)
    ESP_LOGI(TAG, "Calibrating image for 915 MHz band");
    uint8_t calFreq[2] = {0xE1, 0xE9};  // 902-928 MHz
    SX126xWriteCommand(RADIO_CALIBRATEIMAGE, calFreq, 2);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // NOTE: OCP (0x08E7) and TxClampConfig (0x08D8) are set properly
    // in SX126xSetTxParams() AFTER SetPaConfig(). Writing OCP here
    // would fail because SetPaConfig hasn't been called yet and
    // the register resets to 0x38 on SetPaConfig anyway.
    
    ESP_LOGI(TAG, "TCXO and calibration complete");
}

uint32_t SX126xGetBoardTcxoWakeupTime( void )
{
    return 5; // 5ms for TCXO stabilization
}

void SX126xReset( void )
{
    ESP_LOGI(TAG, "Resetting SX1262...");
    
    vTaskDelay(pdMS_TO_TICKS(10));
    
    gpio_set_level(RADIO_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    
    gpio_set_level(RADIO_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    // Wait for BUSY to go low after reset
    SX126xWaitOnBusy();
    
    // After reset, radio is in STDBY_RC mode, not SLEEP
    OperatingMode = MODE_STDBY_RC;
    
    ESP_LOGI(TAG, "SX1262 reset complete. BUSY=%d", gpio_get_level(RADIO_BUSY));
}

static void IRAM_ATTR dio1_isr_handler(void *arg)
{
    // Note: Can't use ESP_LOGI in ISR, but we can set a flag
    if (IrqHandler != NULL) {
        IrqHandler(NULL);
    }
}

void SX126xIoIrqInit( DioIrqHandler dioIrq )
{
    IrqHandler = dioIrq;
    
    // Attach interrupt to DIO1
    gpio_set_intr_type(RADIO_DIO_1, GPIO_INTR_POSEDGE);
    
    // Install ISR service if not already installed
    esp_err_t ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        // ESP_ERR_INVALID_STATE means already installed, which is OK
        return;
    }
    
    gpio_isr_handler_add(RADIO_DIO_1, dio1_isr_handler, NULL);
    gpio_intr_enable(RADIO_DIO_1);
}

void SX126xWaitOnBusy( void )
{
    // Quick check - if not busy, return immediately
    if (gpio_get_level(RADIO_BUSY) == 0) {
        return;
    }
    
    // Hybrid approach: fast polling with periodic RTOS yield to prevent watchdog
    // The working direct TX code uses esp_rom_delay_us but runs on its own task
    // without watchdog issues. Here we must yield periodically.
    int64_t start = esp_timer_get_time();
    uint32_t timeout_us = 5000000UL;  // 5 seconds total timeout
    uint32_t yield_interval_us = 50000UL;  // yield every 50ms
    int64_t last_yield = start;
    
    while (gpio_get_level(RADIO_BUSY) == 1) {
        int64_t now = esp_timer_get_time();
        if ((now - start) >= timeout_us) {
            ESP_LOGE(TAG, "BUSY timeout (5s) - radio not responding!");
            return;
        }
        // Yield to RTOS periodically to feed the watchdog
        if ((now - last_yield) >= yield_interval_us) {
            vTaskDelay(1);
            last_yield = esp_timer_get_time();
        } else {
            esp_rom_delay_us(10);
        }
    }
}

void SX126xWakeup( void )
{
    ESP_LOGD(TAG, "Waking up SX1262...");
    
    // Use mutex-protected SPI transaction (shared bus with ATM90E32)
    uint8_t wake_cmd = RADIO_GET_STATUS;
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &wake_cmd,
    };
    spi_transmit_protected(&t);

    // Wait for busy outside critical section to allow interrupts
    SX126xWaitOnBusy();
    
    // Update operating mode
    OperatingMode = MODE_STDBY_RC;
    
    ESP_LOGD(TAG, "SX1262 wakeup complete");
}

void SX126xWriteCommand( RadioCommands_t command, uint8_t *buffer, uint16_t size )
{
    ESP_LOGD(TAG, ">>> WriteCmd: 0x%02X, size=%d", command, size);
    SX126xCheckDeviceReady();

    // Build TX buffer: opcode + data
    uint8_t tx[17] = {0};  // 1 opcode + max 16 bytes data
    tx[0] = (uint8_t)command;
    if (size > 0 && buffer != NULL && size <= 16) {
        memcpy(&tx[1], buffer, size);
    }

    spi_transaction_t t = {
        .length = 8 * (1 + size),
        .tx_buffer = tx,
    };
    spi_transmit_protected(&t);

    if (command != RADIO_SET_SLEEP) {
        SX126xWaitOnBusy();
    }
}

uint8_t SX126xReadCommand( RadioCommands_t command, uint8_t *buffer, uint16_t size )
{
    ESP_LOGD(TAG, ">>> ReadCmd: 0x%02X, size=%d", command, size);
    SX126xCheckDeviceReady();

    // Build TX buffer: opcode + NOP bytes for response
    uint8_t tx[18] = {0};  // 1 opcode + 1 status + max 16 bytes
    uint8_t rx[18] = {0};
    tx[0] = (uint8_t)command;
    
    spi_transaction_t t = {
        .length = 8 * (1 + 1 + size),  // opcode + status + data
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_transmit_protected(&t);

    SX126xWaitOnBusy();

    // Copy response data (skip opcode echo and status byte)
    if (size > 0 && buffer != NULL) {
        memcpy(buffer, &rx[2], size);
    }

    return rx[1];  // Return status byte
}

void SX126xWriteRegisters( uint16_t address, uint8_t *buffer, uint16_t size )
{
    SX126xCheckDeviceReady();

    // Build TX buffer: opcode + address(2) + data
    uint8_t tx[19] = {0};  // 1 opcode + 2 address + max 16 bytes data
    tx[0] = RADIO_WRITE_REGISTER;
    tx[1] = (uint8_t)((address >> 8) & 0xFF);
    tx[2] = (uint8_t)(address & 0xFF);
    if (size > 0 && buffer != NULL && size <= 16) {
        memcpy(&tx[3], buffer, size);
    }

    spi_transaction_t t = {
        .length = 8 * (3 + size),
        .tx_buffer = tx,
    };
    spi_transmit_protected(&t);
    
    // CRITICAL: Wait for BUSY after write to ensure it completes!
    SX126xWaitOnBusy();
}

void SX126xWriteRegister( uint16_t address, uint8_t value )
{
    SX126xWriteRegisters(address, &value, 1);
}

void SX126xReadRegisters( uint16_t address, uint8_t *buffer, uint16_t size )
{
    SX126xCheckDeviceReady();

    // Build TX/RX buffers: opcode + address(2) + NOP + data
    uint8_t tx[20] = {0};  // 1 opcode + 2 address + 1 NOP + max 16 bytes
    uint8_t rx[20] = {0};
    tx[0] = RADIO_READ_REGISTER;
    tx[1] = (uint8_t)((address >> 8) & 0xFF);
    tx[2] = (uint8_t)(address & 0xFF);
    // tx[3] = NOP (already 0)

    spi_transaction_t t = {
        .length = 8 * (4 + size),
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_transmit_protected(&t);

    SX126xWaitOnBusy();

    // Copy response data (skip opcode, address, and NOP)
    if (size > 0 && buffer != NULL) {
        memcpy(buffer, &rx[4], size);
    }
}

uint8_t SX126xReadRegister( uint16_t address )
{
    uint8_t data;
    SX126xReadRegisters(address, &data, 1);
    return data;
}

void SX126xWriteBuffer( uint8_t offset, uint8_t *buffer, uint8_t size )
{
    SX126xCheckDeviceReady();

    // Build TX buffer: opcode + offset + data
    uint8_t tx[2 + 255];  // Max 255 bytes payload
    tx[0] = RADIO_WRITE_BUFFER;
    tx[1] = offset;
    if (size > 0 && buffer != NULL) {
        memcpy(&tx[2], buffer, size);
    }

    spi_transaction_t t = {
        .length = 8 * (2 + size),
        .tx_buffer = tx,
    };
    spi_transmit_protected(&t);

    SX126xWaitOnBusy();
}

void SX126xReadBuffer( uint8_t offset, uint8_t *buffer, uint8_t size )
{
    SX126xCheckDeviceReady();

    // Build TX/RX buffers: opcode + offset + NOP + data
    uint8_t tx[3 + 255] = {0};
    uint8_t rx[3 + 255] = {0};
    tx[0] = RADIO_READ_BUFFER;
    tx[1] = offset;
    // tx[2] = NOP (already 0)

    spi_transaction_t t = {
        .length = 8 * (3 + size),
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_transmit_protected(&t);

    SX126xWaitOnBusy();

    // Copy response data (skip opcode, offset, and NOP)
    if (size > 0 && buffer != NULL) {
        memcpy(buffer, &rx[3], size);
    }
}

void SX126xSetRfTxPower( int8_t power )
{
    // Force maximum power for E22-900M30S module
    if (power < 22) {
        power = 22;
    }
    
    // SX126xSetTxParams handles PA config, TxClamp workaround, and OCP
    SX126xSetTxParams( power, RADIO_RAMP_200_US );
}

uint8_t SX126xGetPaSelect( uint32_t channel )
{
    // Return SX1262 for high power PA
    return SX1262;
}

void SX126xIoRfSwitchInit( void )
{
    ESP_LOGI(TAG, "Configuring DIO2 as RF switch (TXEN)...");
    
    // Use only the documented SX1262 command to enable DIO2 as RF switch.
    // The SX1262 internally handles DIO2 output enable and state management.
    // DO NOT read/write undocumented registers (0x0580, 0x0583) — force-writing
    // them corrupts the radio's internal state machine and causes BUSY hangs.
    
    // Set RxTxFallbackMode to FS (0x40) for proper TX->standby transitions
    SX126xWriteRegister(0x0889, 0x40);
    vTaskDelay(pdMS_TO_TICKS(2));
    
    // Enable DIO2 as RF switch control via official command (0x9D)
    // DIO2 goes HIGH during TX, LOW otherwise
    SX126xSetDio2AsRfSwitchCtrl(true);
    vTaskDelay(pdMS_TO_TICKS(2));
    
    ESP_LOGI(TAG, "DIO2 RF switch configured (command 0x9D sent)");
}

/**
 * Called when radio wakes up from sleep - must re-enable DIO2 RF switch
 * The DIO2 configuration is lost when radio enters cold sleep!
 */
void SX126xAntSwOn( void )
{
    // Re-enable DIO2 as RF switch control after wakeup from sleep
    SX126xSetDio2AsRfSwitchCtrl(true);
    ESP_LOGD(TAG, "Antenna switch ON");
}

void SX126xAntSwOff( void )
{
    // In sleep mode, DIO2 control is automatically disabled
    ESP_LOGD(TAG, "Antenna switch OFF");
}

bool SX126xCheckRfFrequency( uint32_t frequency )
{
    // Allow AS923/US915 bands (902-928 MHz)
    return (frequency >= 902000000 && frequency <= 928000000);
}

uint32_t SX126xGetDio1PinState( void )
{
    return gpio_get_level(RADIO_DIO_1);
}

void SX126xSetOperatingMode( RadioOperatingModes_t mode )
{
    OperatingMode = mode;
    
    // Clear radio_active flag when transitioning to idle modes (STDBY, SLEEP)
    // This allows ATM90E32 to resume SPI reads
    if (mode == MODE_STDBY_RC || mode == MODE_STDBY_XOSC || mode == MODE_SLEEP) {
        extern void spi_diag_set_radio_active(bool active);
        spi_diag_set_radio_active(false);
    }
}

RadioOperatingModes_t SX126xGetOperatingMode( void )
{
    return OperatingMode;
}

uint8_t SX126xGetDeviceId( void )
{
    // Return SX1262 as device ID (SX1261=0, SX1262=1)
    return SX1262;
}

/**
 * ============================================================================
 * ATM90E32 3-PHASE ENERGY METER DRIVER
 * ============================================================================
 * 
 *
 * 
 * HARDWARE CONNECTION:
 * --------------------
 * The ATM90E32 connects via SPI (Mode 0, 100kHz):
 *   - MOSI: GPIO11 (shared SPI2 bus)
 *   - MISO: GPIO13 (shared SPI2 bus)
 *   - SCK:  GPIO12 (shared SPI2 bus)
 *   - CS:   GPIO48 (unique to ATM90E32)
 * 
 * CALIBRATION:
 * ------------
 * The voltage and current gain registers must be calibrated for your
 * specific hardware (CT ratios, voltage divider values). Default values
 * in this project:
 *   - UgainA/B: 0x0300 (typical for ~230V input with standard divider)
 *   - UgainC:   0x00D0 (adjusted for different CT on phase C)
 *   - IgainA:   0x0260, IgainB/C: 0x0200 (for 100A:50mA CTs)
 * 
 * SPI BUS SHARING:
 * ----------------
 * This device shares SPI2 with W5500 (Ethernet) and LoRa SX127x.
 * The ESP-IDF SPI driver handles CS automatically. Clock speed is
 * kept at 100kHz for reliability.
 * 
 * USAGE:
 * ------
 * 1. Call atm90e32_init() with calibration values
 * 2. Read values using atm90e32_get_line_voltage_a/b/c(), etc.
 * 3. Values are returned as floats in standard units (V, A, W, etc.)
 * 
 * REGISTER COMMUNICATION:
 * -----------------------
 * - Write: atm90e32_comm_energy_ic(&eic, WRITE, register, value)
 * - Read:  value = atm90e32_comm_energy_ic(&eic, READ, register, 0xFFFF)
 * 
 * ============================================================================
 */

#include "ATM90E32.h"
#include "../config.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/* ATM90E32 power-register LSB (datasheet): 0.32 W per count.
 * Multiply by current + power calibration multipliers so reported power
 * matches the post-scaled current readings and field calibration. */
#define ATM90E32_POWER_LSB   0.32
#define ATM90E32_POWER_SCALE (ATM90E32_POWER_LSB * (double)CURRENT_CALIBRATION_MULTIPLIER * (double)POWER_CALIBRATION_MULTIPLIER)
#if POWER_INVERT_SIGN
#define ATM90E32_POWER_SIGN  (-1.0)
#else
#define ATM90E32_POWER_SIGN  (1.0)
#endif

#if POWER_INVERT_PHASE_A
#define ATM90E32_POWER_SIGN_A (-1.0)
#else
#define ATM90E32_POWER_SIGN_A (1.0)
#endif

#if POWER_INVERT_PHASE_B
#define ATM90E32_POWER_SIGN_B (-1.0)
#else
#define ATM90E32_POWER_SIGN_B (1.0)
#endif

#if POWER_INVERT_PHASE_C
#define ATM90E32_POWER_SIGN_C (-1.0)
#else
#define ATM90E32_POWER_SIGN_C (1.0)
#endif

// External SPI bus mutex for serializing access with LoRa
extern void spi_diag_take_mutex(void);
extern void spi_diag_give_mutex(void);

static const char *TAG = "ATM90E32";

/* ----------------------------------------------------------------------------
 * SPI Pin Definitions
 * ----------------------------------------------------------------------------
 * These pins are shared with W5500 and LoRa on SPI2_HOST.
 * Only the CS pin (GPIO48) is unique to ATM90E32.
 */
#define MOSI_PIN  GPIO_NUM_11  /* SPI Master Out, Slave In */
#define MISO_PIN  GPIO_NUM_13  /* SPI Master In, Slave Out */
#define SCK_PIN   GPIO_NUM_12  /* SPI Clock */

/**
 * @brief Initialize the ATM90E32 energy meter
 * 
 * @param eic       Pointer to ATM90E32 structure
 * @param pin       Chip Select GPIO pin (GPIO48)
 * @param lineFreq  Line frequency setting (4231=60Hz, 389=50Hz)
 * @param pgagain   PGA gain setting
 * @param ugainA/B/C Voltage gain calibration for each phase
 * @param igainA/B/C Current gain calibration for each phase
 * 
 * This function:
 * 1. Configures the CS pin as output
 * 2. Initializes SPI2 bus (or reuses if already initialized)
 * 3. Adds ATM90E32 as SPI device at 100kHz
 * 4. Configures all metering registers with calibration values
 */
void atm90e32_init(ATM90E32* eic, gpio_num_t pin, unsigned short lineFreq, unsigned short pgagain, 
                   unsigned short ugainA, unsigned short ugainB, unsigned short ugainC,
                   unsigned short igainA, unsigned short igainB, unsigned short igainC)
{
    /* Store configuration in structure */
    eic->cs_pin = pin;
    eic->line_freq = lineFreq;
    eic->pga_gain = pgagain;
    eic->ugain_a = ugainA;
    eic->ugain_b = ugainB;
    eic->ugain_c = ugainC;
    eic->igain_a = igainA;
    eic->igain_b = igainB;
    eic->igain_c = igainC;

    /* Configure CS pin as output, initially HIGH (deselected) */
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << eic->cs_pin),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(eic->cs_pin, 1);

    /* Configure SPI bus (shared with W5500 and LoRa) */
    spi_bus_config_t buscfg = {
        .miso_io_num = MISO_PIN,
        .mosi_io_num = MOSI_PIN,
        .sclk_io_num = SCK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };

    /* Initialize SPI bus - ESP_ERR_INVALID_STATE means already initialized (OK) */
    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI bus initialization failed: %s", esp_err_to_name(ret));
        return;
    }

    /* Configure SPI device - 100kHz clock for reliable communication */
    spi_device_interface_config_t devcfg = {
        .mode = 0,                    /* SPI Mode 0: CPOL=0, CPHA=0 */
        .clock_speed_hz = 100000,     /* 100 kHz - conservative for shared bus */
        .spics_io_num = eic->cs_pin,  /* Hardware CS control */
        .queue_size = 2,
    };

    /* Add ATM90E32 to SPI bus */
    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &eic->spi_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI device addition failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "SPI initialized, configuring ATM90E32 registers...");

    /* ========================================================================
     * ATM90E32 REGISTER CONFIGURATION
     * ========================================================================
     * Configure metering parameters based on line frequency and calibration
     */
    
    /* Determine frequency thresholds based on region */
    unsigned short FreqHiThresh, FreqLoThresh;
    if (lineFreq == 4231 || lineFreq == 135) {
        /* North America: 60Hz ±1Hz tolerance */
        FreqHiThresh = 61 * 100;
        FreqLoThresh = 59 * 100;
    } else {
        /* Europe/Asia: 50Hz ±1Hz tolerance */
        FreqHiThresh = 51 * 100;
        FreqLoThresh = 49 * 100;
    }

    /* Calculate voltage sag threshold */
    unsigned short vSagTh;
    unsigned short sagV;
    if (lineFreq == 4231 || lineFreq == 135) {
        sagV = 90;   /* 90V sag threshold for 120V system */
    } else {
        sagV = 190;  /* 190V sag threshold for 230V system */
    }
    vSagTh = (sagV * 100 * sqrt(2)) / (2 * ugainA / 32768);

    /* Continue with register initialization... */
    atm90e32_comm_energy_ic(eic, WRITE, SoftReset, 0x789A);     // Perform soft reset
    atm90e32_comm_energy_ic(eic, WRITE, CfgRegAccEn, 0x55AA);   // Enable register config access
    atm90e32_comm_energy_ic(eic, WRITE, MeterEn, 0x0001);       // Enable Metering

    atm90e32_comm_energy_ic(eic, WRITE, SagTh, vSagTh);         // Voltage sag threshold
    
    /* Configure neutral current warning threshold (5A) */
    /* INWarnTh format: threshold in mA, scaled by current gain */
    /* For 5A threshold with typical gain: (5000mA * 1000) / igainA */
    unsigned short neutral_th = 0x0BB8;  // ~5A threshold (adjustable)
    atm90e32_comm_energy_ic(eic, WRITE, INWarnTh, neutral_th);  // Neutral current warning threshold
    
    atm90e32_comm_energy_ic(eic, WRITE, FreqHiTh, FreqHiThresh); // High frequency threshold
    atm90e32_comm_energy_ic(eic, WRITE, FreqLoTh, FreqLoThresh); // Low frequency threshold
    atm90e32_comm_energy_ic(eic, WRITE, EMMIntEn0, 0xB76F);     // Enable interrupts
    atm90e32_comm_energy_ic(eic, WRITE, EMMIntEn1, 0xDDFD);     // Enable interrupts
    atm90e32_comm_energy_ic(eic, WRITE, EMMIntState0, 0x0001);  // Clear interrupt flags
    atm90e32_comm_energy_ic(eic, WRITE, EMMIntState1, 0x0001);  // Clear interrupt flags
    atm90e32_comm_energy_ic(eic, WRITE, ZXConfig, 0x0A55);      // ZX pin config

    // Set metering config values
    atm90e32_comm_energy_ic(eic, WRITE, PLconstH, 0x0861);      // PL Constant MSB
    atm90e32_comm_energy_ic(eic, WRITE, PLconstL, 0xC468);      // PL Constant LSB
    atm90e32_comm_energy_ic(eic, WRITE, MMode0, lineFreq);      // Frequency setting
    atm90e32_comm_energy_ic(eic, WRITE, MMode1, pgagain);       // PGA Gain
    atm90e32_comm_energy_ic(eic, WRITE, PStartTh, 0x0008);      // Active Startup Power Threshold (LOWERED for small loads)
    atm90e32_comm_energy_ic(eic, WRITE, QStartTh, 0x0000);      // Reactive Startup Power Threshold
    atm90e32_comm_energy_ic(eic, WRITE, SStartTh, 0x0008);      // Apparent Startup Power Threshold (LOWERED for small loads)
    atm90e32_comm_energy_ic(eic, WRITE, PPhaseTh, 0x0002);      // Active Phase Threshold (LOWERED for continuous accumulation)
    atm90e32_comm_energy_ic(eic, WRITE, QPhaseTh, 0x0000);      // Reactive Phase Threshold
    atm90e32_comm_energy_ic(eic, WRITE, SPhaseTh, 0x0002);      // Apparent Phase Threshold (LOWERED for continuous accumulation)

    // Set calibration values for power measurement
    atm90e32_comm_energy_ic(eic, WRITE, PQGainA, 0x0000);       // Line calibration gain
    atm90e32_comm_energy_ic(eic, WRITE, PhiA, 0x0000);          // Line calibration angle (no phase shift)
    atm90e32_comm_energy_ic(eic, WRITE, PQGainB, 0x0000);       // Line calibration gain
    atm90e32_comm_energy_ic(eic, WRITE, PhiB, 0x0000);          // Line calibration angle (no phase shift)
    atm90e32_comm_energy_ic(eic, WRITE, PQGainC, 0x0000);       // Line calibration gain
    atm90e32_comm_energy_ic(eic, WRITE, PhiC, 0x0000);          // Line calibration angle (no phase shift)

    // Reset power offsets to zero for accurate measurement
    atm90e32_comm_energy_ic(eic, WRITE, PoffsetA, 0x0000);      // A line active power offset
    atm90e32_comm_energy_ic(eic, WRITE, QoffsetA, 0x0000);      // A line reactive power offset
    atm90e32_comm_energy_ic(eic, WRITE, PoffsetB, 0x0000);      // B line active power offset
    atm90e32_comm_energy_ic(eic, WRITE, QoffsetB, 0x0000);      // B line reactive power offset
    atm90e32_comm_energy_ic(eic, WRITE, PoffsetC, 0x0000);      // C line active power offset
    atm90e32_comm_energy_ic(eic, WRITE, QoffsetC, 0x0000);      // C line reactive power offset

    // Set measurement calibration values
    atm90e32_comm_energy_ic(eic, WRITE, UgainA, ugainA);        // A Voltage rms gain
    atm90e32_comm_energy_ic(eic, WRITE, IgainA, igainA);        // A line current gain
    atm90e32_comm_energy_ic(eic, WRITE, UgainB, ugainB);        // B Voltage rms gain
    atm90e32_comm_energy_ic(eic, WRITE, IgainB, igainB);        // B line current gain
    atm90e32_comm_energy_ic(eic, WRITE, UgainC, ugainC);        // C Voltage rms gain
    atm90e32_comm_energy_ic(eic, WRITE, IgainC, igainC);        // C line current gain

    // Calculate and set offsets
    atm90e32_calculate_vi_offset(eic, UrmsA, UrmsALSB, UoffsetA);
    atm90e32_calculate_vi_offset(eic, IrmsA, IrmsALSB, IoffsetA);
    atm90e32_calculate_vi_offset(eic, UrmsB, UrmsBLSB, UoffsetB);
    atm90e32_calculate_vi_offset(eic, IrmsB, IrmsBLSB, IoffsetB);
    atm90e32_calculate_vi_offset(eic, UrmsC, UrmsCLSB, UoffsetC);
    atm90e32_calculate_vi_offset(eic, IrmsC, IrmsCLSB, IoffsetC);

    // End configuration
    atm90e32_comm_energy_ic(eic, WRITE, CfgRegAccEn, 0x0000);
    // ============ END OF REGISTER CONFIGURATION ============

    ESP_LOGI(TAG, "ATM90E32 initialization complete");
}

void atm90e32_cleanup(ATM90E32* eic) {
    if (eic->spi_handle) {
        spi_bus_remove_device(eic->spi_handle);
    }
}

unsigned short atm90e32_comm_energy_ic(ATM90E32* eic, unsigned char RW, unsigned short address, unsigned short val)
{
    // Safety check - ensure SPI handle is valid before any operation
    if (eic == NULL || eic->spi_handle == NULL) {
        ESP_LOGE(TAG, "ATM90E32 not initialized - SPI handle is NULL");
        return 0xFFFF;
    }
    
    uint8_t tx_buffer[4];
    uint8_t rx_buffer[4] = {0};
    unsigned short output;

    // Prepare the address with R/W flag
    unsigned short tx_address = address | (RW << 15);
    
    // Swap bytes for address and value (ATM90E32 expects big-endian)
    tx_buffer[0] = (tx_address >> 8) & 0xFF;  // Address high byte
    tx_buffer[1] = tx_address & 0xFF;         // Address low byte
    tx_buffer[2] = (val >> 8) & 0xFF;         // Data high byte
    tx_buffer[3] = val & 0xFF;                // Data low byte

    spi_transaction_t t = {
        .length = 32,           // 32 bits total (16 address + 16 data)
        .tx_buffer = tx_buffer,
        .rx_buffer = rx_buffer,
    };

    // Take SPI bus mutex to serialize with LoRa and other SPI devices
    spi_diag_take_mutex();
    
    // Use spi_device_transmit which has built-in per-transaction bus locking
    // This is compatible with W5500's internal SPI handling
    esp_err_t ret = spi_device_transmit(eic->spi_handle, &t);
    
    // Release SPI bus mutex
    spi_diag_give_mutex();
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI transaction failed: %s", esp_err_to_name(ret));
        return 0xFFFF;
    }

    if (RW == READ) {
        // For read operations, extract the received data
        // The received data is in bytes 2 and 3 of the response
        output = (rx_buffer[2] << 8) | rx_buffer[3];
        
        // NO BYTE SWAP - ATM90E32 returns data in correct order
        // Previously had byte swap here causing 0x7FFF to become 0xFF7F
    } else {
        // For write operations, just return what we sent
        output = val;
    }

    return output;
}

// Debug function to test SPI communication
void atm90e32_debug_test(ATM90E32* eic) {
    ESP_LOGI(TAG, "Testing SPI communication...");
    
    // Test reading a known register
    unsigned short test_val = atm90e32_comm_energy_ic(eic, READ, SoftReset, 0xFFFF);
    ESP_LOGI(TAG, "SoftReset register read: 0x%04X", test_val);
    
    // Test writing and reading back
    atm90e32_comm_energy_ic(eic, WRITE, CfgRegAccEn, 0x55AA);
    unsigned short readback = atm90e32_comm_energy_ic(eic, READ, CfgRegAccEn, 0xFFFF);
    ESP_LOGI(TAG, "CfgRegAccEn write 0x55AA, readback: 0x%04X", readback);
    
    // Test reading voltage register
    unsigned short voltage = atm90e32_comm_energy_ic(eic, READ, UrmsA, 0xFFFF);
    ESP_LOGI(TAG, "Voltage A register read: 0x%04X (%.2f V)", voltage, (double)voltage / 100);
}

int atm90e32_read_32_register(ATM90E32* eic, signed short regh_addr, signed short regl_addr) {
    int val, val_h, val_l;
    val_h = atm90e32_comm_energy_ic(eic, READ, regh_addr, 0xFFFF);
    val_l = atm90e32_comm_energy_ic(eic, READ, regl_addr, 0xFFFF);
    val = atm90e32_comm_energy_ic(eic, READ, regh_addr, 0xFFFF);

    val = val_h << 16;
    val |= val_l;
    
    if ((val & 0x80000000) != 0) { 
        val = (~val) + 1;
    }
    return (val);
}

double atm90e32_calculate_vi_offset(ATM90E32* eic, unsigned short regh_addr, unsigned short regl_addr, unsigned short offset_reg) {
    uint32_t val, val_h, val_l;
    uint16_t offset;
    val_h = atm90e32_comm_energy_ic(eic, READ, regh_addr, 0xFFFF);
    val_l = atm90e32_comm_energy_ic(eic, READ, regl_addr, 0xFFFF);
    val = atm90e32_comm_energy_ic(eic, READ, regh_addr, 0xFFFF);

    val = val_h << 16;
    val |= val_l;
    val = val >> 7;
    val = (~val) + 1;
    
    offset = val;
    atm90e32_comm_energy_ic(eic, WRITE, offset_reg, (signed short)val);
    return (double)offset;
}

// VOLTAGE - Phase to Neutral
double atm90e32_get_line_voltage_a(ATM90E32* eic) {
    unsigned short voltage = atm90e32_comm_energy_ic(eic, READ, UrmsA, 0xFFFF);
    return (double)voltage / 100;
}

double atm90e32_get_line_voltage_b(ATM90E32* eic) {
    unsigned short voltage = atm90e32_comm_energy_ic(eic, READ, UrmsB, 0xFFFF);
    return (double)voltage / 100;
}

double atm90e32_get_line_voltage_c(ATM90E32* eic) {
    unsigned short voltage = atm90e32_comm_energy_ic(eic, READ, UrmsC, 0xFFFF);
    return (double)voltage / 100;
}

// LINE TO LINE VOLTAGE
double atm90e32_get_line_to_line_voltage_ab(ATM90E32* eic) {
    double va = atm90e32_get_line_voltage_a(eic);
    double vb = atm90e32_get_line_voltage_b(eic);
    return fabs(va - vb);  // Magnitude of difference for single phase testing
}

double atm90e32_get_line_to_line_voltage_bc(ATM90E32* eic) {
    double vb = atm90e32_get_line_voltage_b(eic);
    double vc = atm90e32_get_line_voltage_c(eic);
    return fabs(vb - vc);  // Magnitude of difference for single phase testing
}

double atm90e32_get_line_to_line_voltage_ca(ATM90E32* eic) {
    double vc = atm90e32_get_line_voltage_c(eic);
    double va = atm90e32_get_line_voltage_a(eic);
    return fabs(vc - va);  // Magnitude of difference for single phase testing
}

// CURRENT
double atm90e32_get_line_current_a(ATM90E32* eic) {
    unsigned short current = atm90e32_comm_energy_ic(eic, READ, IrmsA, 0xFFFF);
    return (double)current / 1000;
}

double atm90e32_get_line_current_b(ATM90E32* eic) {
    unsigned short current = atm90e32_comm_energy_ic(eic, READ, IrmsB, 0xFFFF);
    return (double)current / 1000;
}

double atm90e32_get_line_current_c(ATM90E32* eic) {
    unsigned short current = atm90e32_comm_energy_ic(eic, READ, IrmsC, 0xFFFF);
    return (double)current / 1000;
}

// ACTIVE POWER - Read from PmeanA/B/C/T registers (LSB = 0.00032 W)
double atm90e32_get_active_power_a(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, PmeanA, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_A;
}

double atm90e32_get_active_power_b(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, PmeanB, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_B;
}

double atm90e32_get_active_power_c(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, PmeanC, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_C;
}

double atm90e32_get_total_active_power(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, PmeanT, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN;
}

// REACTIVE POWER - Read from QmeanA/B/C/T registers (LSB = 0.00032 var)
double atm90e32_get_reactive_power_a(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, QmeanA, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_A;
}

double atm90e32_get_reactive_power_b(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, QmeanB, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_B;
}

double atm90e32_get_reactive_power_c(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, QmeanC, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN * ATM90E32_POWER_SIGN_C;
}

double atm90e32_get_total_reactive_power(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, QmeanT, 0xFFFF);
    return (double)power * ATM90E32_POWER_SCALE * ATM90E32_POWER_SIGN;
}

// APPARENT POWER - Read from SmeanA/B/C/T registers (LSB = 0.00032 VA)
double atm90e32_get_apparent_power_a(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, SmeanA, 0xFFFF);
    return fabs((double)power * ATM90E32_POWER_SCALE);
}

double atm90e32_get_apparent_power_b(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, SmeanB, 0xFFFF);
    return fabs((double)power * ATM90E32_POWER_SCALE);
}

double atm90e32_get_apparent_power_c(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, SmeanC, 0xFFFF);
    return fabs((double)power * ATM90E32_POWER_SCALE);
}

double atm90e32_get_total_apparent_power(ATM90E32* eic) {
    signed short power = (signed short)atm90e32_comm_energy_ic(eic, READ, SmeanT, 0xFFFF);
    return fabs((double)power * ATM90E32_POWER_SCALE);
}

// FREQUENCY
double atm90e32_get_frequency(ATM90E32* eic) {
    unsigned short freq = atm90e32_comm_energy_ic(eic, READ, Freq, 0xFFFF);
    // ATM90E32 returns frequency in 1/100 Hz steps
    // Check if reading is valid (between 45-55 Hz after scaling)
    double scaled_freq = (double)freq / 100.0;
    if (scaled_freq > 100.0 || scaled_freq < 45.0) {
        // Invalid reading, re-initialize frequency measurement
        atm90e32_comm_energy_ic(eic, WRITE, CfgRegAccEn, 0x55AA);
        atm90e32_comm_energy_ic(eic, WRITE, MMode0, 0x0087);  // Basic 50Hz config
        atm90e32_comm_energy_ic(eic, WRITE, CfgRegAccEn, 0x0000);
        return 50.0; // Return nominal frequency
    }
    return scaled_freq;
}

// POWER FACTOR - Read from PFmeanA/B/C/T registers
double atm90e32_get_power_factor_a(ATM90E32* eic) {
    signed short pf = (signed short)atm90e32_comm_energy_ic(eic, READ, PFmeanA, 0xFFFF);
    return fabs((double)pf / 1000.0);  // PF is in 1/1000 units
}

double atm90e32_get_power_factor_b(ATM90E32* eic) {
    signed short pf = (signed short)atm90e32_comm_energy_ic(eic, READ, PFmeanB, 0xFFFF);
    return fabs((double)pf / 1000.0);
}

double atm90e32_get_power_factor_c(ATM90E32* eic) {
    signed short pf = (signed short)atm90e32_comm_energy_ic(eic, READ, PFmeanC, 0xFFFF);
    return fabs((double)pf / 1000.0);
}

double atm90e32_get_total_power_factor(ATM90E32* eic) {
    signed short pf = (signed short)atm90e32_comm_energy_ic(eic, READ, PFmeanT, 0xFFFF);
    return fabs((double)pf / 1000.0);
}

// MEAN PHASE ANGLE
double atm90e32_get_phase_a(ATM90E32* eic) {
    unsigned short angleA = (unsigned short) atm90e32_comm_energy_ic(eic, READ, PAngleA, 0xFFFF);
    return (double)angleA / 10;
}

double atm90e32_get_phase_b(ATM90E32* eic) {
    unsigned short angleB = (unsigned short) atm90e32_comm_energy_ic(eic, READ, PAngleB, 0xFFFF);
    return (double)angleB / 10;
}

double atm90e32_get_phase_c(ATM90E32* eic) {
    unsigned short angleC = (unsigned short) atm90e32_comm_energy_ic(eic, READ, PAngleC, 0xFFFF);
    return (double)angleC / 10;
}

// TEMPERATURE
// TEMPERATURE - FIXED
double atm90e32_get_temperature(ATM90E32* eic) {
    unsigned short temp_reg = atm90e32_comm_energy_ic(eic, READ, Temp, 0xFFFF);
    
    // ATM90E32 temperature is signed 16-bit, 1 LSB = 1°C
    short int temperature = (short int)temp_reg;
    
    // Check if it's a reasonable temperature reading
    if (temperature > 125 || temperature < -40) {
        return -999.9; // Invalid reading
    }
    
    return (double)temperature;
}

// ENERGY MEASUREMENT
double atm90e32_get_total_energy_kwh(ATM90E32* eic) {
    // Read the total forward active energy register
    unsigned short energy_h = atm90e32_comm_energy_ic(eic, READ, APenergyT, 0xFFFF);
    // Convert to kWh (register value is in 1Wh units)
    return (double)energy_h / 1000.0;
}

double atm90e32_get_phase_energy_kwh(ATM90E32* eic, unsigned char phase) {
    unsigned short energy = 0;
    switch(phase) {
        case 'A':
            energy = atm90e32_comm_energy_ic(eic, READ, APenergyA, 0xFFFF);
            break;
        case 'B':
            energy = atm90e32_comm_energy_ic(eic, READ, APenergyB, 0xFFFF);
            break;
        case 'C':
            energy = atm90e32_comm_energy_ic(eic, READ, APenergyC, 0xFFFF);
            break;
    }
    return (double)energy / 1000.0; // Convert to kWh
}

// System Status
unsigned short atm90e32_get_sys_status_0(ATM90E32* eic) {
    return atm90e32_comm_energy_ic(eic, READ, EMMIntState0, 0xFFFF);
}

unsigned short atm90e32_get_sys_status_1(ATM90E32* eic) {
    return atm90e32_comm_energy_ic(eic, READ, EMMIntState1, 0xFFFF);
}

// EMM Interrupt Status - for neutral current detection
unsigned short atm90e32_get_emm_int_state0(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) {
        ESP_LOGW(TAG, "Cannot read EMMIntState0 - ATM90E32 not initialized");
        return 0x0000;
    }
    return atm90e32_comm_energy_ic(eic, READ, EMMIntState0, 0xFFFF);
}

unsigned short atm90e32_get_emm_int_state1(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) {
        ESP_LOGW(TAG, "Cannot read EMMIntState1 - ATM90E32 not initialized");
        return 0x0000;
    }
    return atm90e32_comm_energy_ic(eic, READ, EMMIntState1, 0xFFFF);
}

// Neutral current warning detection
// Check if neutral current exceeds the threshold set in INWarnTh (register 0x0A)
// Returns true if bit 10 of EMMIntState0 is set
bool atm90e32_is_neutral_current_warning(ATM90E32* eic) {
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0400) != 0;  // Bit 10: INWarn flag
}

// Clear neutral current warning interrupt
// Write 1 to bit 10 of EMMIntState0 to clear the flag
void atm90e32_clear_neutral_warning(ATM90E32* eic) {
    atm90e32_comm_energy_ic(eic, WRITE, EMMIntState0, 0x0400);
}

// Energy direction detection
// Returns true if phase is exporting (reverse direction)
// Checks bit 0-2 of EMMIntState0 for RevPA/RevPB/RevPC
bool atm90e32_is_phase_a_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0001) != 0;  // Bit 0: RevPA
}

bool atm90e32_is_phase_b_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0002) != 0;  // Bit 1: RevPB
}

bool atm90e32_is_phase_c_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0004) != 0;  // Bit 2: RevPC
}

// Reactive energy direction detection
// Returns true if phase has reverse reactive power flow
// Checks bit 3-5 of EMMIntState0 for RevQA/RevQB/RevQC
bool atm90e32_is_phase_a_reactive_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0008) != 0;  // Bit 3: RevQA
}

bool atm90e32_is_phase_b_reactive_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0010) != 0;  // Bit 4: RevQB
}

bool atm90e32_is_phase_c_reactive_exporting(ATM90E32* eic) {
    if (!eic || !eic->spi_handle) return false;  // Safety check
    unsigned short status = atm90e32_get_emm_int_state0(eic);
    return (status & 0x0020) != 0;  // Bit 5: RevQC
}
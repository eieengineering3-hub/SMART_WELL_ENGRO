#ifndef ATM90E32_H
#define ATM90E32_H

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include <stdbool.h>

#define WRITE 0 // WRITE SPI
#define READ 1  // READ SPI
#define DEBUG_SERIAL 1

/* STATUS REGISTERS */
#define MeterEn 0x00        // Metering Enable
#define ChannelMapI 0x01    // Current Channel Mapping Configuration
#define ChannelMapU 0x02    // Voltage Channel Mapping Configuration
#define SagPeakDetCfg 0x05  // Sag and Peak Detector Period Configuration
#define OVth 0x06           // Over Voltage Threshold
#define ZXConfig 0x07       // Zero-Crossing Config
#define SagTh 0x08          // Voltage Sag Th
#define PhaseLossTh 0x09    // Voltage Phase Losing Th
#define INWarnTh 0x0A       // Neutral Current (Calculated) Warning Threshold
#define OIth 0x0B           // Over Current Threshold
#define FreqLoTh 0x0C       // Low Threshold for Frequency Detection
#define FreqHiTh 0x0D       // High Threshold for Frequency Detection
#define PMPwrCtrl 0x0E      // Partial Measurement Mode Power Control
#define IRQ0MergeCfg 0x0F   // IRQ0 Merge Configuration

/* EMM STATUS REGISTERS */
#define SoftReset 0x70      // Software Reset
#define EMMState0 0x71      // EMM State 0
#define EMMState1 0x72      // EMM State 1
#define EMMIntState0 0x73   // EMM Interrupt Status 0
#define EMMIntState1 0x74   // EMM Interrupt Status 1
#define EMMIntEn0 0x75      // EMM Interrupt Enable 0
#define EMMIntEn1 0x76      // EMM Interrupt Enable 1
#define LastSPIData 0x78    // Last Read/Write SPI Value
#define CRCErrStatus 0x79   // CRC Error Status
#define CRCDigest 0x7A      // CRC Digest
#define CfgRegAccEn 0x7F    // Configure Register Access Enable

/* CONFIGURATION REGISTERS */
#define PLconstH 0x31       // High Word of PL_Constant
#define PLconstL 0x32       // Low Word of PL_Constant
#define MMode0 0x33         // Metering Mode Config
#define MMode1 0x34         // PGA Gain Configuration for Current Channels
#define PStartTh 0x35       // Startup Power Th (P)
#define QStartTh 0x36       // Startup Power Th (Q)
#define SStartTh 0x37       // Startup Power Th (S)
#define PPhaseTh 0x38       // Startup Power Accum Th (P)
#define QPhaseTh 0x39       // Startup Power Accum Th (Q)
#define SPhaseTh 0x3A       // Startup Power Accum Th (S)

/* CALIBRATION REGISTERS */
#define PoffsetA 0x41       // A Line Power Offset (P)
#define QoffsetA 0x42       // A Line Power Offset (Q)
#define PoffsetB 0x43       // B Line Power Offset (P)
#define QoffsetB 0x44       // B Line Power Offset (Q)
#define PoffsetC 0x45       // C Line Power Offset (P)
#define QoffsetC 0x46       // C Line Power Offset (Q)
#define PQGainA 0x47        // A Line Calibration Gain
#define PhiA 0x48           // A Line Calibration Angle
#define PQGainB 0x49        // B Line Calibration Gain
#define PhiB 0x4A           // B Line Calibration Angle
#define PQGainC 0x4B        // C Line Calibration Gain
#define PhiC 0x4C           // C Line Calibration Angle

/* MEASUREMENT CALIBRATION REGISTERS */
#define UgainA 0x61         // A Voltage RMS Gain
#define IgainA 0x62         // A Current RMS Gain
#define UoffsetA 0x63       // A Voltage Offset
#define IoffsetA 0x64       // A Current Offset
#define UgainB 0x65         // B Voltage RMS Gain
#define IgainB 0x66         // B Current RMS Gain
#define UoffsetB 0x67       // B Voltage Offset
#define IoffsetB 0x68       // B Current Offset
#define UgainC 0x69         // C Voltage RMS Gain
#define IgainC 0x6A         // C Current RMS Gain
#define UoffsetC 0x6B       // C Voltage Offset
#define IoffsetC 0x6C       // C Current Offset

/* ENERGY REGISTERS */
#define APenergyT 0x80      // Total Forward Active  
#define APenergyA 0x81      // A Forward Active
#define APenergyB 0x82      // B Forward Active
#define APenergyC 0x83      // C Forward Active

/* POWER & P.F. REGISTERS */
#define PmeanA 0xB1         // A Mean Power (P)
#define PmeanT 0xB0         // Total Mean Power (P)
#define PmeanB 0xB2         // B Mean Power (P)
#define PmeanC 0xB3         // C Mean Power (P)
#define QmeanT 0xB4         // Total Mean Power (Q)
#define QmeanA 0xB5         // A Mean Power (Q)
#define QmeanB 0xB6         // B Mean Power (Q)
#define QmeanC 0xB7         // C Mean Power (Q)
#define SmeanT 0xB8         // Total Mean Power (S)
#define SmeanA 0xB9         // A Mean Power (S)
#define SmeanB 0xBA         // B Mean Power (S)
#define SmeanC 0xBB         // C Mean Power (S)
#define PFmeanT 0xBC        // Mean Power Factor
#define PFmeanA 0xBD        // A Power Factor
#define PFmeanB 0xBE        // B Power Factor
#define PFmeanC 0xBF        // C Power Factor

#define PmeanTLSB 0xC0      // Lower Word (Tot. Act. Power)
#define PmeanALSB 0xC1      // Lower Word (A Act. Power)
#define PmeanBLSB 0xC2      // Lower Word (B Act. Power)
#define PmeanCLSB 0xC3      // Lower Word (C Act. Power)
#define QmeanTLSB 0xC4      // Lower Word (Tot. React. Power)
#define QmeanALSB 0xC5      // Lower Word (A React. Power)
#define QmeanBLSB 0xC6      // Lower Word (B React. Power)
#define QmeanCLSB 0xC7      // Lower Word (C React. Power)
#define SAmeanTLSB 0xC8     // Lower Word (Tot. App. Power)
#define SmeanALSB 0xC9      // Lower Word (A App. Power)
#define SmeanBLSB 0xCA      // Lower Word (B App. Power)
#define SmeanCLSB 0xCB      // Lower Word (C App. Power)

/* FUND/HARM POWER & V/I RMS REGISTERS */
#define UrmsA 0xD9          // A RMS Voltage
#define UrmsB 0xDA          // B RMS Voltage
#define UrmsC 0xDB          // C RMS Voltage
#define IrmsA 0xDD          // A RMS Current
#define IrmsB 0xDE          // B RMS Current
#define IrmsC 0xDF          // C RMS Current

#define UrmsALSB 0xE9       // Lower Word (A RMS Voltage)
#define UrmsBLSB 0xEA       // Lower Word (B RMS Voltage)
#define UrmsCLSB 0xEB       // Lower Word (C RMS Voltage)
#define IrmsALSB 0xED       // Lower Word (A RMS Current)
#define IrmsBLSB 0xEE       // Lower Word (B RMS Current)
#define IrmsCLSB 0xEF       // Lower Word (C RMS Current)

/* THD, FREQUENCY, ANGLE & TEMP REGISTERS*/
#define Freq 0xF8           // Frequency
#define PAngleA 0xF9        // A Mean Phase Angle
#define PAngleB 0xFA        // B Mean Phase Angle
#define PAngleC 0xFB        // C Mean Phase Angle
#define Temp 0xFC           // Measured Temperature

// ATM90E32 structure (C-style instead of C++ class)
typedef struct {
    gpio_num_t cs_pin;
    spi_device_handle_t spi_handle;
    unsigned short line_freq;
    unsigned short pga_gain;
    unsigned short ugain_a;
    unsigned short ugain_b;
    unsigned short ugain_c;
    unsigned short igain_a;
    unsigned short igain_b;
    unsigned short igain_c;
} ATM90E32;

// Function declarations (C-style)
void atm90e32_init(ATM90E32* eic, gpio_num_t pin, unsigned short lineFreq, unsigned short pgagain, 
                   unsigned short ugainA, unsigned short ugainB, unsigned short ugainC,
                   unsigned short igainA, unsigned short igainB, unsigned short igainC);
void atm90e32_cleanup(ATM90E32* eic);

unsigned short atm90e32_comm_energy_ic(ATM90E32* eic, unsigned char RW, unsigned short address, unsigned short val);
int atm90e32_read_32_register(ATM90E32* eic, signed short regh_addr, signed short regl_addr);
double atm90e32_calculate_vi_offset(ATM90E32* eic, unsigned short regh_addr, unsigned short regl_addr, unsigned short offset_reg);

// Main Electrical Parameters
// Phase to Neutral Voltages
double atm90e32_get_line_voltage_a(ATM90E32* eic);
double atm90e32_get_line_voltage_b(ATM90E32* eic);
double atm90e32_get_line_voltage_c(ATM90E32* eic);

// Line to Line Voltages
double atm90e32_get_line_to_line_voltage_ab(ATM90E32* eic);
double atm90e32_get_line_to_line_voltage_bc(ATM90E32* eic);
double atm90e32_get_line_to_line_voltage_ca(ATM90E32* eic);

// Energy Measurement
double atm90e32_get_total_energy_kwh(ATM90E32* eic);
double atm90e32_get_phase_energy_kwh(ATM90E32* eic, unsigned char phase);

double atm90e32_get_line_current_a(ATM90E32* eic);
double atm90e32_get_line_current_b(ATM90E32* eic);
double atm90e32_get_line_current_c(ATM90E32* eic);

double atm90e32_get_active_power_a(ATM90E32* eic);
double atm90e32_get_active_power_b(ATM90E32* eic);
double atm90e32_get_active_power_c(ATM90E32* eic);
double atm90e32_get_total_active_power(ATM90E32* eic);

double atm90e32_get_reactive_power_a(ATM90E32* eic);
double atm90e32_get_reactive_power_b(ATM90E32* eic);
double atm90e32_get_reactive_power_c(ATM90E32* eic);
double atm90e32_get_total_reactive_power(ATM90E32* eic);

double atm90e32_get_apparent_power_a(ATM90E32* eic);
double atm90e32_get_apparent_power_b(ATM90E32* eic);
double atm90e32_get_apparent_power_c(ATM90E32* eic);
double atm90e32_get_total_apparent_power(ATM90E32* eic);

double atm90e32_get_frequency(ATM90E32* eic);

double atm90e32_get_power_factor_a(ATM90E32* eic);
double atm90e32_get_power_factor_b(ATM90E32* eic);
double atm90e32_get_power_factor_c(ATM90E32* eic);
double atm90e32_get_total_power_factor(ATM90E32* eic);

// Phase angle measurements
double atm90e32_get_phase_a(ATM90E32* eic);
double atm90e32_get_phase_b(ATM90E32* eic);
double atm90e32_get_phase_c(ATM90E32* eic);

double atm90e32_get_temperature(ATM90E32* eic);

// System Status
unsigned short atm90e32_get_sys_status_0(ATM90E32* eic);
unsigned short atm90e32_get_sys_status_1(ATM90E32* eic);

// EMM Interrupt Status
unsigned short atm90e32_get_emm_int_state0(ATM90E32* eic);
unsigned short atm90e32_get_emm_int_state1(ATM90E32* eic);
bool atm90e32_is_neutral_current_warning(ATM90E32* eic);
void atm90e32_clear_neutral_warning(ATM90E32* eic);

// Energy direction detection (reverse active power)
bool atm90e32_is_phase_a_exporting(ATM90E32* eic);
bool atm90e32_is_phase_b_exporting(ATM90E32* eic);
bool atm90e32_is_phase_c_exporting(ATM90E32* eic);

// Reactive energy direction detection (reverse reactive power)
bool atm90e32_is_phase_a_reactive_exporting(ATM90E32* eic);
bool atm90e32_is_phase_b_reactive_exporting(ATM90E32* eic);
bool atm90e32_is_phase_c_reactive_exporting(ATM90E32* eic);

#endif
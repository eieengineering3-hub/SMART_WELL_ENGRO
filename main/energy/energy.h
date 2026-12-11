/**
 * Energy module — ATM90E32 sensor globals, voltage/current limits, energy
 * tracking, binary payload builder, NVS persistence, moving average, phase
 * detection.
 */
#ifndef ENERGY_H
#define ENERGY_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "config.h"

/* ── ATM90E32 sensor data (written by app_main loop, read everywhere) ─── */
extern float atm_voltage_a, atm_voltage_b, atm_voltage_c;
extern float atm_current_a, atm_current_b, atm_current_c;
extern double atm_active_power_a, atm_active_power_b, atm_active_power_c;
extern double atm_total_active_power, atm_total_reactive_power, atm_total_apparent_power;
extern double atm_total_power_factor;
extern float atm_frequency;
extern double atm_total_energy_kwh;

/* ── Per-phase power (needed by binary payload) ──────────────── */
extern double atm_reactive_power_a, atm_reactive_power_b, atm_reactive_power_c;
extern double atm_apparent_power_a, atm_apparent_power_b, atm_apparent_power_c;
extern double atm_power_factor_a, atm_power_factor_b, atm_power_factor_c;

/* ── Line-to-line voltages ───────────────────────────────────── */
extern float atm_voltage_ab, atm_voltage_bc, atm_voltage_ca;

/* ── Misc sensor globals ─────────────────────────────────────── */
extern float ds18b20_temperature;
extern bool  ds18b20_data_valid;
extern bool  atm90e32_has_valid_readings;
extern float atm_neutral_current;

/* ── Theft detection ─────────────────────────────────────────── */
extern bool  theft_alert_active;
extern char  theft_alert_device[32];
extern char  theft_alert_message[64];
extern bool  theft_data_updated;

/* ── Voltage / trip current limits ───────────────────────────── */
extern float g_over_voltage_limit;
extern float g_under_voltage_limit;
extern float g_trip_current;
extern bool  g_voltage_limits_received;
extern bool  g_trip_current_received;

/* ── Energy tracking state ─────────────────────────────────── */
extern bool energy_tracking_active;

/* ── Energy offset / rollover (internal, exposed for app_main restore) ── */
extern double   atm_energy_offset_kwh;
extern double   atm_last_chip_energy_kwh;
extern uint32_t atm_energy_rollover_count;
extern double   atm_last_saved_energy_kwh;
extern bool     energy_data_updated;

/* ── Phase sequence detection (type in config.h) ─────────────── */

extern phase_sequence_t current_phase_sequence;
extern float phase_angles[3];

/* ── Moving average (SAMPLE_COUNT in config.h) ───────────────── */
extern float moving_avg_voltageA[], moving_avg_voltageB[], moving_avg_voltageC[];
extern float moving_avg_currentA[], moving_avg_currentB[], moving_avg_currentC[];
extern int sample_index_voltageA, sample_index_voltageB, sample_index_voltageC;
extern int sample_index_currentA, sample_index_currentB, sample_index_currentC;
extern float manual_energy_A_Wh, manual_energy_B_Wh, manual_energy_C_Wh;
extern uint32_t last_energy_calc_time;

/* ── Public functions ────────────────────────────────────────── */

/* Voltage / trip limit checks & NVS */
bool is_voltage_within_limits(void);
void voltage_limits_save_nvs(void);
void voltage_limits_load_nvs(void);
void trip_current_save_nvs(void);
void trip_current_load_nvs(void);

/* Energy tracking (motor ON/OFF cycle) */
void   energy_tracking_start(void);
void   energy_tracking_update(void);
void   energy_tracking_stop(double *out_energy_kwh, int *out_runtime_minutes);
void   energy_tracking_stop_and_publish(void);

/* Binary payload builder */
int lorawan_build_binary_payload(uint8_t *buf, int buf_size);

/* Telemetry publishers */
void publish_combined_sensor_data_mqtt(void);
void publish_theft_alert_mqtt(void);

/* NVS persistence */
double load_energy_from_nvs(void);
void   save_energy_to_nvs(void);
void   energy_persistence_task(void *arg);

/* Moving average & phase detection */
float  get_moving_avg(float new_value, float *buffer, int *index);
void   calculate_line_to_line_voltages(float vA, float vB, float vC, float *vAB, float *vBC, float *vCA);
void   manual_energy_calculation(float powerA, float powerB, float powerC, uint32_t current_time);
phase_sequence_t detect_phase_sequence(float vA, float vB, float vC, float vAB, float vBC, float vCA);
const char *get_phase_sequence_string(phase_sequence_t seq);
void   simulate_phase_angles(phase_sequence_t seq, float *angles);

/* DS18B20 + telemetry tasks */
void ds18b20_task(void *arg);
void telemetry_publisher_task(void *arg);

#endif /* ENERGY_H */

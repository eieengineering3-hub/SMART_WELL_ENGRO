/**
 * Energy module — ATM90E32 globals, voltage/trip limits, energy tracking,
 * binary payload builder, persistent energy, moving avg, phase detection,
 * DS18B20, telemetry publisher.
 */
#include "energy.h"
#include "config.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "rtc/rtc.h"
#include "led/led.h"
#include "lorawan/lorawan.h"
#include "atm90e32/ATM90E32.h"
#include "drivers/ds18b20.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

/* ── External refs ───────────────────────────────────────────── */
extern bool mqtt_connected;
extern esp_mqtt_client_handle_t global_mqtt_client;

/* ══════════════════════════════════════════════════════════════
 *  GLOBAL VARIABLE DEFINITIONS  (declared extern in energy.h)
 * ══════════════════════════════════════════════════════════════ */

/* ATM90E32 sensor data */
float atm_voltage_a = 0, atm_voltage_b = 0, atm_voltage_c = 0;
float atm_current_a = 0, atm_current_b = 0, atm_current_c = 0;
float atm_voltage_ab = 0, atm_voltage_bc = 0, atm_voltage_ca = 0;
double atm_active_power_a = 0, atm_active_power_b = 0, atm_active_power_c = 0;
double atm_reactive_power_a = 0, atm_reactive_power_b = 0, atm_reactive_power_c = 0;
double atm_apparent_power_a = 0, atm_apparent_power_b = 0, atm_apparent_power_c = 0;
double atm_power_factor_a = 0, atm_power_factor_b = 0, atm_power_factor_c = 0;
double atm_total_active_power = 0, atm_total_reactive_power = 0, atm_total_apparent_power = 0;
double atm_total_power_factor = 0;
float  atm_frequency = 0;
double atm_total_energy_kwh = 0;
double atm_energy_offset_kwh = 0;
double atm_last_chip_energy_kwh = 0;
uint32_t atm_energy_rollover_count = 0;
bool   energy_data_updated = false;
double atm_last_saved_energy_kwh = 0;

/* DS18B20 */
float ds18b20_temperature = 0;
bool  ds18b20_data_valid = false;

/* Power quality */
bool  atm90e32_has_valid_readings = false;
float atm_neutral_current = 0;

/* Theft detection */
bool  theft_alert_active = false;
char  theft_alert_device[32] = "";
char  theft_alert_message[64] = "";
static uint8_t theft_source_mac[6] = {0};
static int theft_rssi = 0;
static uint32_t theft_timestamp = 0;
bool  theft_data_updated = false;

/* Voltage / trip limits */
float g_over_voltage_limit = 270.0f;
float g_under_voltage_limit = 180.0f;
float g_trip_current = 50.0f;
bool  g_voltage_limits_received = false;
bool  g_trip_current_received = false;

/* Moving average */
float moving_avg_voltageA[SAMPLE_COUNT] = {0};
float moving_avg_voltageB[SAMPLE_COUNT] = {0};
float moving_avg_voltageC[SAMPLE_COUNT] = {0};
float moving_avg_currentA[SAMPLE_COUNT] = {0};
float moving_avg_currentB[SAMPLE_COUNT] = {0};
float moving_avg_currentC[SAMPLE_COUNT] = {0};
int sample_index_voltageA = 0, sample_index_voltageB = 0, sample_index_voltageC = 0;
int sample_index_currentA = 0, sample_index_currentB = 0, sample_index_currentC = 0;

/* Manual energy calc */
float manual_energy_A_Wh = 0, manual_energy_B_Wh = 0, manual_energy_C_Wh = 0;
uint32_t last_energy_calc_time = 0;

/* Phase sequence */
phase_sequence_t current_phase_sequence = PHASE_SEQ_UNKNOWN;
float phase_angles[3] = {0};

/* Energy tracking (motor ON/OFF) */
bool    energy_tracking_active = false;
static double  energy_consumed_kwh = 0;
static int64_t energy_tracking_start_time = 0;
static int64_t energy_last_sample_time = 0;

/* ══════════════════════════════════════════════════════════════
 *  VOLTAGE / TRIP LIMITS  — NVS SAVE / LOAD
 * ══════════════════════════════════════════════════════════════ */

bool is_voltage_within_limits(void) {
    float va = atm_voltage_a, vb = atm_voltage_b, vc = atm_voltage_c;
    bool pa = (va > PHASE_VOLTAGE_THRESHOLD);
    bool pb = (vb > PHASE_VOLTAGE_THRESHOLD);
    bool pc = (vc > PHASE_VOLTAGE_THRESHOLD);
    if (!pa && !pb && !pc) return false;
    if (pa && va > g_over_voltage_limit) return false;
    if (pb && vb > g_over_voltage_limit) return false;
    if (pc && vc > g_over_voltage_limit) return false;
    if (pa && va < g_under_voltage_limit) return false;
    if (pb && vb < g_under_voltage_limit) return false;
    if (pc && vc < g_under_voltage_limit) return false;
    return true;
}

void voltage_limits_save_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("volt_lim", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "over",  (int32_t)(g_over_voltage_limit  * 100));
        nvs_set_i32(h, "under", (int32_t)(g_under_voltage_limit * 100));
        nvs_commit(h); nvs_close(h);
    }
}

void voltage_limits_load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("volt_lim", NVS_READONLY, &h) == ESP_OK) {
        int32_t ov = 0, uv = 0;
        if (nvs_get_i32(h, "over", &ov) == ESP_OK) { g_over_voltage_limit = ov / 100.0f; g_voltage_limits_received = true; }
        if (nvs_get_i32(h, "under", &uv) == ESP_OK) { g_under_voltage_limit = uv / 100.0f; g_voltage_limits_received = true; }
        nvs_close(h);
    }
}

void trip_current_save_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("trip_curr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "trip_a", (int32_t)(g_trip_current * 100));
        nvs_commit(h); nvs_close(h);
    }
}

void trip_current_load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("trip_curr", NVS_READONLY, &h) == ESP_OK) {
        int32_t val = 0;
        if (nvs_get_i32(h, "trip_a", &val) == ESP_OK) { g_trip_current = val / 100.0f; g_trip_current_received = true; }
        nvs_close(h);
    }
}

/* ══════════════════════════════════════════════════════════════
 *  ENERGY TRACKING  (motor ON → OFF cycle)
 * ══════════════════════════════════════════════════════════════ */

void energy_tracking_start(void) {
    energy_consumed_kwh = 0;
    energy_tracking_start_time = esp_timer_get_time() / 1000;
    energy_last_sample_time = energy_tracking_start_time;
    energy_tracking_active = true;
}

void energy_tracking_update(void) {
    if (!energy_tracking_active) return;
    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t dt_ms = now_ms - energy_last_sample_time;
    if (dt_ms <= 0) return;
    double dt_hours = (double)dt_ms / 3600000.0;
    double power_kw = atm_total_active_power / 1000.0;
    double inc = power_kw * dt_hours;
    if (inc > 0) energy_consumed_kwh += inc;
    energy_last_sample_time = now_ms;
}

void energy_tracking_stop(double *out_energy_kwh, int *out_runtime_minutes) {
    *out_energy_kwh = 0; *out_runtime_minutes = 0;
    if (!energy_tracking_active) return;
    energy_tracking_update();
    energy_tracking_active = false;
    int64_t total_ms = (esp_timer_get_time() / 1000) - energy_tracking_start_time;
    if (total_ms < 0 || energy_tracking_start_time == 0) total_ms = 0;
    int total_min = (int)((total_ms / 1000 + 30) / 60);
    if (isnan(energy_consumed_kwh) || isinf(energy_consumed_kwh)) energy_consumed_kwh = 0;
    if (total_min < 0) total_min = 0;
    *out_energy_kwh = energy_consumed_kwh;
    *out_runtime_minutes = total_min;
    energy_consumed_kwh = 0; energy_tracking_start_time = 0; energy_last_sample_time = 0;
}

void energy_tracking_stop_and_publish(void) {
    double ek = 0; int rm = 0;
    energy_tracking_stop(&ek, &rm);
    char p[256];
    snprintf(p, sizeof(p), "{\"consumed_units\":%.6f,\"motor_run_time\":%d}", ek, rm);
    lorawan_queue_cmd_response(p);
}

/* ══════════════════════════════════════════════════════════════
 *  BINARY PAYLOAD BUILDER  (73-byte LoRaWAN uplink)
 * ══════════════════════════════════════════════════════════════ */

static inline int buf_put_u16(uint8_t *buf, int off, uint16_t v) {
    buf[off] = (uint8_t)(v & 0xFF); buf[off+1] = (uint8_t)(v >> 8); return off + 2;
}
static inline int buf_put_i16(uint8_t *buf, int off, int16_t v) {
    buf[off] = (uint8_t)((uint16_t)v & 0xFF); buf[off+1] = (uint8_t)((uint16_t)v >> 8); return off + 2;
}
static inline int buf_put_u32(uint8_t *buf, int off, uint32_t v) {
    buf[off] = (uint8_t)(v); buf[off+1] = (uint8_t)(v>>8); buf[off+2] = (uint8_t)(v>>16); buf[off+3] = (uint8_t)(v>>24); return off + 4;
}

int lorawan_build_binary_payload(uint8_t *buf, int buf_size) {
    if (buf_size < LORAWAN_BINARY_PAYLOAD_SIZE) return 0;
    int off = 0;
    buf[off++] = 0x01;
    off = buf_put_u32(buf, off, LoRaWANUplinkCounter);
    /* voltages ×10 */
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_a  * 10.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_b  * 10.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_c  * 10.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_ab * 10.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_bc * 10.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_voltage_ca * 10.0f));
    /* currents ×100 */
    off = buf_put_u16(buf, off, (uint16_t)(atm_current_a * 100.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_current_b * 100.0f));
    off = buf_put_u16(buf, off, (uint16_t)(atm_current_c * 100.0f));
    /* active power /100 */
    off = buf_put_i16(buf, off, (int16_t)(atm_active_power_a  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_active_power_b  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_active_power_c  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_total_active_power / 100.0));
    /* reactive power /100 */
    off = buf_put_i16(buf, off, (int16_t)(atm_reactive_power_a  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_reactive_power_b  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_reactive_power_c  / 100.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_total_reactive_power / 100.0));
    /* apparent power /100 */
    off = buf_put_u16(buf, off, (uint16_t)(atm_apparent_power_a  / 100.0));
    off = buf_put_u16(buf, off, (uint16_t)(atm_apparent_power_b  / 100.0));
    off = buf_put_u16(buf, off, (uint16_t)(atm_apparent_power_c  / 100.0));
    off = buf_put_u16(buf, off, (uint16_t)(atm_total_apparent_power / 100.0));
    /* power factor ×1000 */
    off = buf_put_i16(buf, off, (int16_t)(atm_power_factor_a  * 1000.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_power_factor_b  * 1000.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_power_factor_c  * 1000.0));
    off = buf_put_i16(buf, off, (int16_t)(atm_total_power_factor * 1000.0));
    /* frequency ×100 */
    off = buf_put_u16(buf, off, (uint16_t)(atm_frequency * 100.0f));
    /* energy kWh ×1000 → Wh */
    off = buf_put_u32(buf, off, (uint32_t)(atm_total_energy_kwh * 1000.0));
    /* temperature ×10 */
    float temp = ds18b20_data_valid ? ds18b20_temperature : 0.0f;
    off = buf_put_i16(buf, off, (int16_t)(temp * 10.0f));
    /* epoch */
    off = buf_put_u32(buf, off, (uint32_t)time(NULL));
    /* remaining time */
    off = buf_put_u32(buf, off, g_remaining_time_sec);
    /* status flags */
    int ph = 0;
    if (atm_voltage_a > 50.0f) ph++;
    if (atm_voltage_b > 50.0f) ph++;
    if (atm_voltage_c > 50.0f) ph++;
    bool elec = (ph > 0);
    bool status_run = (g_motor_is_on || motor_toggle_state);
    bool relay_on = (gpio_get_level(RELAY_GPIO) == (RELAY_ACTIVE_HIGH ? 1 : 0));
    uint8_t flags = 0;
    if (relay_on)          flags |= (1 << 0);
    if (status_run)        flags |= (1 << 1);
    if (g_schedule_active) flags |= (1 << 2);
    if (elec)              flags |= (1 << 3);
    flags |= ((ph & 0x03) << 4);
    buf[off++] = flags;
    /* g_motor_state only tracks the SCHEDULE state machine: a remote or manual
     * ON leaves it IDLE, so the frame used to report "idle" in byte 72 while
     * status_run in byte 71 reported "running" — the same frame contradicting
     * itself, and any decoder keyed on byte 72 saw the motor as off.
     * Report RUNNING whenever the motor is actually meant to be on. Only the
     * transmitted byte is derived; g_motor_state itself is left untouched so
     * the schedule state machine keeps its own semantics. */
    motor_state_t reported_state = g_motor_state;
    if (status_run && (reported_state == MOTOR_STATE_IDLE ||
                       reported_state == MOTOR_STATE_COMPLETED)) {
        reported_state = MOTOR_STATE_RUNNING;
    }
    buf[off++] = (uint8_t)reported_state;
    return off;
}

/* ══════════════════════════════════════════════════════════════
 *  TELEMETRY PUBLISHERS
 * ══════════════════════════════════════════════════════════════ */

void publish_combined_sensor_data_mqtt(void) {
    if (!lorawan_ready || !mqtt_connected || global_mqtt_client == NULL) return;

    struct tm now_tm = {0};
    rtc_get_time(&now_tm);

    char motor_remaining[16] = "00:00:00";
    char motor_total_run[16] = "00:00:00";
    format_seconds_to_hhmmss(g_remaining_time_sec, motor_remaining, sizeof(motor_remaining));
    format_seconds_to_hhmmss(g_total_run_time_sec, motor_total_run, sizeof(motor_total_run));

    int phases_available = 0;
    if (atm_voltage_a > 50.0f) phases_available++;
    if (atm_voltage_b > 50.0f) phases_available++;
    if (atm_voltage_c > 50.0f) phases_available++;

    const char *electricity_status = (phases_available > 0) ? "true" : "false";
    bool status_run = (g_motor_is_on || motor_toggle_state);
    const char *motor_state = motor_state_to_string(g_motor_state);

    char json_payload[1024];
    snprintf(json_payload, sizeof(json_payload),
        "{"
        "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f,"
        "\"voltage_ab\":%.1f,\"voltage_bc\":%.1f,\"voltage_ca\":%.1f,"
        "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f,"
        "\"active_power_total\":%.2f,\"reactive_power_total\":%.2f,\"apparent_power_total\":%.2f,"
        "\"power_factor_total\":%.3f,\"frequency\":%.2f,\"total_energy_kwh\":%.6f,"
        "\"temperature\":%.2f,\"temperature_valid\":%s,\"neutral_current\":%.2f,"
        "\"phase_sequence\":\"%s\",\"phases_available\":%d,\"electricity\":%s,"
        "\"status_run\":%s,\"motor_state\":\"%s\",\"power_status\":\"%s\","
        "\"schedule_active\":%s,\"remaining_time\":\"%s\",\"total_run_time\":\"%s\","
        "\"rtc_time\":%lu,\"rtc_year\":%d,\"rtc_month\":%d,\"rtc_day\":%d,"
        "\"rtc_hour\":%d,\"rtc_min\":%d,\"rtc_sec\":%d"
        "}",
        atm_voltage_a, atm_voltage_b, atm_voltage_c,
        atm_voltage_ab, atm_voltage_bc, atm_voltage_ca,
        atm_current_a, atm_current_b, atm_current_c,
        atm_total_active_power, atm_total_reactive_power, atm_total_apparent_power,
        atm_total_power_factor, atm_frequency, atm_total_energy_kwh,
        ds18b20_data_valid ? ds18b20_temperature : 0.0f,
        ds18b20_data_valid ? "true" : "false",
        atm_neutral_current,
        get_phase_sequence_string(current_phase_sequence),
        phases_available, electricity_status,
        status_run ? "true" : "false",
        motor_state,
        status_run ? "ON" : "OFF",
        g_schedule_active ? "true" : "false",
        motor_remaining,
        motor_total_run,
        (unsigned long)time(NULL),
        now_tm.tm_year + 1900, now_tm.tm_mon + 1, now_tm.tm_mday,
        now_tm.tm_hour, now_tm.tm_min, now_tm.tm_sec);

    if (esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", json_payload, 0, 1, 0) >= 0) {
        energy_data_updated = false;
    }

    energy_data_updated = true;
}

void publish_theft_alert_mqtt(void) {
    if (global_mqtt_client == NULL || !theft_data_updated) return;
    const char *child_id = "unknown";
    if (strcmp(theft_alert_device, "Energy_Meter_Child_1") == 0) child_id = "child_1";
    else if (strcmp(theft_alert_device, "Energy_Meter_Child_2") == 0) child_id = "child_2";

    char json_payload[512];
    snprintf(json_payload, sizeof(json_payload),
        "{\"alert_type\":\"theft_detection\","
        "\"alert_active\":%s,"
        "\"device_id\":\"%s\","
        "\"child_id\":\"%s\","
        "\"alert_message\":\"%s\","
        "\"source_mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\","
        "\"signal_strength\":%d,"
        "\"timestamp\":%lu,"
        "\"severity\":\"HIGH\","
        "\"location\":\"Energy_Meter_Network\"}",
        theft_alert_active ? "true" : "false",
        theft_alert_device, child_id, theft_alert_message,
        theft_source_mac[0], theft_source_mac[1], theft_source_mac[2],
        theft_source_mac[3], theft_source_mac[4], theft_source_mac[5],
        theft_rssi, (unsigned long)theft_timestamp);

    if (mqtt_connected && global_mqtt_client) {
        int msg_id = esp_mqtt_client_publish(global_mqtt_client,
            "v1/devices/me/telemetry", json_payload, 0, 1, 0);
        if (msg_id >= 0) theft_data_updated = false;
    }
}

/* ══════════════════════════════════════════════════════════════
 *  PERSISTENT ENERGY  (NVS — mWh storage)
 * ══════════════════════════════════════════════════════════════ */

double load_energy_from_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("storage", NVS_READONLY, &h) != ESP_OK) return 0.0;
    uint64_t mwh = 0; uint32_t rolls = 0;
    esp_err_t e = nvs_get_u64(h, "energy_mwh", &mwh);
    nvs_get_u32(h, "energy_roll", &rolls);
    atm_energy_rollover_count = rolls;
    nvs_close(h);
    return (e == ESP_OK) ? mwh / 1000000.0 : 0.0;
}

void save_energy_to_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("storage", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u64(h, "energy_mwh", (uint64_t)(atm_total_energy_kwh * 1000000.0));
    nvs_set_u32(h, "energy_roll", atm_energy_rollover_count);
    nvs_commit(h); nvs_close(h);
}

void energy_persistence_task(void *arg) {
    vTaskDelay(pdMS_TO_TICKS(30000));
    for (;;) { save_energy_to_nvs(); vTaskDelay(pdMS_TO_TICKS(300000)); }
}

/* ══════════════════════════════════════════════════════════════
 *  MOVING AVERAGE & PHASE DETECTION
 * ══════════════════════════════════════════════════════════════ */

float get_moving_avg(float new_value, float *buffer, int *index) {
    buffer[*index] = new_value;
    *index = (*index + 1) % SAMPLE_COUNT;
    float sum = 0;
    for (int i = 0; i < SAMPLE_COUNT; i++) sum += buffer[i];
    return sum / SAMPLE_COUNT;
}

void calculate_line_to_line_voltages(float vA, float vB, float vC, float *vAB, float *vBC, float *vCA) {
    *vAB = sqrtf((vA * vA) + (vB * vB) + (vA * vB));
    *vBC = sqrtf((vB * vB) + (vC * vC) + (vB * vC));
    *vCA = sqrtf((vC * vC) + (vA * vA) + (vC * vA));
}

void manual_energy_calculation(float powerA, float powerB, float powerC, uint32_t current_time) {
    if (last_energy_calc_time == 0) { last_energy_calc_time = current_time; return; }
    uint32_t dt_ms = current_time - last_energy_calc_time;
    float dt_h = (float)dt_ms / 3600000.0f;
    manual_energy_A_Wh += fabsf(powerA) * dt_h;
    manual_energy_B_Wh += fabsf(powerB) * dt_h;
    manual_energy_C_Wh += fabsf(powerC) * dt_h;
    last_energy_calc_time = current_time;
}

phase_sequence_t detect_phase_sequence(float vA, float vB, float vC, float vAB, float vBC, float vCA) {
    float thr = 10.0f;
    if (fabsf(vAB - vBC) > thr || fabsf(vBC - vCA) > thr || fabsf(vCA - vAB) > thr) {
        if (vA >= vB && vB >= vC) return PHASE_SEQ_ABC;
        if (vA >= vC && vC >= vB) return PHASE_SEQ_ACB;
        if (vB >= vA && vA >= vC) return PHASE_SEQ_BAC;
        if (vB >= vC && vC >= vA) return PHASE_SEQ_BCA;
        if (vC >= vA && vA >= vB) return PHASE_SEQ_CAB;
        if (vC >= vB && vB >= vA) return PHASE_SEQ_CBA;
    }
    return PHASE_SEQ_UNKNOWN;
}

const char *get_phase_sequence_string(phase_sequence_t seq) {
    switch (seq) {
        case PHASE_SEQ_ABC: return "ABC (Positive Sequence)";
        case PHASE_SEQ_ACB: return "ACB (Negative Sequence)";
        case PHASE_SEQ_BAC: return "BAC";
        case PHASE_SEQ_BCA: return "BCA";
        case PHASE_SEQ_CAB: return "CAB";
        case PHASE_SEQ_CBA: return "CBA";
        default: return "UNKNOWN (Single-phase or Balanced)";
    }
}

void simulate_phase_angles(phase_sequence_t seq, float *angles) {
    switch (seq) {
        case PHASE_SEQ_ABC: angles[0]=0; angles[1]=-120; angles[2]=120; break;
        case PHASE_SEQ_ACB: angles[0]=0; angles[1]=120; angles[2]=-120; break;
        default: angles[0]=angles[1]=angles[2]=0; break;
    }
}

/* ══════════════════════════════════════════════════════════════
 *  DS18B20 + TELEMETRY TASKS
 * ══════════════════════════════════════════════════════════════ */

void ds18b20_task(void *arg) {
    static bool overheat_active = false;
    for (;;) {
        float temperature;
        if (ds18b20_read_temperature(&temperature) == ESP_OK) {
            ds18b20_temperature = temperature;
            ds18b20_data_valid = true;

            ESP_LOGI("DS18B20", "Temperature reading: %.2f °C", temperature);

            /* Orange LED warning when temperature exceeds threshold */
            if (temperature >= DS18B20_OVERHEAT_THRESHOLD && !overheat_active) {
                overheat_active = true;
                ESP_LOGW("DS18B20", "OVERHEAT WARNING: %.2f °C >= %.0f °C", temperature, DS18B20_OVERHEAT_THRESHOLD);
                led_event_flash(50, 25, 0, 3000);
                g_led_idle_mode = LED_IDLE_SOLID_ORANGE;
            } else if (temperature < (DS18B20_OVERHEAT_THRESHOLD - 3.0f) && overheat_active) {
                /* Clear overheat with 3°C hysteresis */
                overheat_active = false;
                ESP_LOGI("DS18B20", "Temperature back to normal: %.2f °C", temperature);
                g_led_idle_mode = LED_IDLE_BLINK_GREEN;
            }
        } else {
            ds18b20_data_valid = false;
            ESP_LOGW("DS18B20", "Failed to read temperature");
        }
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

void telemetry_publisher_task(void *arg) {
    for (;;) {
        publish_combined_sensor_data_mqtt();
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

/**
 * Power quality module — 4 monitoring tasks.
 * Tasks read ATM90E32 globals and publish MQTT alerts.
 * Phase error/resolved is sent via LoRaWAN for immediate delivery.
 */
#include "power_quality.h"
#include "config.h"
#include "energy/energy.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "lorawan/lorawan.h"
#include "atm90e32/ATM90E32.h"
#include "drivers/spi_diag.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

static const char *TAG = "POWER_QUALITY";

extern bool mqtt_connected;
extern esp_mqtt_client_handle_t global_mqtt_client;
extern ATM90E32 eic;

/* ══════════════════════════════════════════════════════════════
 *  POWER QUALITY MONITORING  (120 s)
 * ══════════════════════════════════════════════════════════════ */

void power_quality_monitoring_task(void *pvParameters) {
    for (int w = 0; w < 30 && !mqtt_connected; w++) vTaskDelay(pdMS_TO_TICKS(1000));
    int aw = 0;
    while (!atm90e32_has_valid_readings && aw < 60) { aw++; vTaskDelay(pdMS_TO_TICKS(1000)); }
    vTaskDelay(pdMS_TO_TICKS(5000));

    uint32_t last_error_code = 0, last_sag_error_code = 0;
    bool last_neutral_alert = false, last_phase_seq_error = false;
    bool last_phase_error_lora = false;
    const TickType_t phase_check_interval = pdMS_TO_TICKS(5000);
    int slow_tick = 0;
    const int slow_div = (int)(120000 / 5000);

    for (;;) {
        float va = atm_voltage_a, vb = atm_voltage_b, vc = atm_voltage_c;
        float ca = atm_current_a, cb = atm_current_b, cc = atm_current_c;

        int miss = 0;
        if (va < PHASE_VOLTAGE_THRESHOLD) miss++;
        if (vb < PHASE_VOLTAGE_THRESHOLD) miss++;
        if (vc < PHASE_VOLTAGE_THRESHOLD) miss++;
        bool phase_error = (miss > 0 && miss < 3);
        bool no_electricity = (miss == 3);

        bool sag_a = (va >= PHASE_VOLTAGE_THRESHOLD && va < VOLTAGE_SAG_THRESHOLD);
        bool sag_b = (vb >= PHASE_VOLTAGE_THRESHOLD && vb < VOLTAGE_SAG_THRESHOLD);
        bool sag_c = (vc >= PHASE_VOLTAGE_THRESHOLD && vc < VOLTAGE_SAG_THRESHOLD);
        bool voltage_sag = sag_a || sag_b || sag_c;

        bool neutral_alert = atm90e32_is_neutral_current_warning(&eic);
        float neutral_current = sqrtf(ca*ca + cb*cb + cc*cc);
        atm_neutral_current = neutral_current;

        bool sequence_error = false;
        if (!phase_error && !no_electricity) {
            float avg_v = (va + vb + vc) / 3.0f, tol_v = avg_v * 0.15f;
            bool balanced = (fabsf(va - avg_v) < tol_v && fabsf(vb - avg_v) < tol_v && fabsf(vc - avg_v) < tol_v);
            if (balanced) {
                float avg_c = (ca + cb + cc) / 3.0f, tol_c = avg_c * 0.3f;
                sequence_error = (fabsf(ca - avg_c) > tol_c || fabsf(cb - avg_c) > tol_c || fabsf(cc - avg_c) > tol_c);
            }
        }

        if (phase_error != last_phase_error_lora && lorawan_ready) {
            if (phase_error) {
                const char *p = "{\"phase_error\":true,\"rwDevButton\":10}";
                lorawan_queue_cmd_response_with_sends(p, 2);
                /* Phase fault reports the fault only — status_run:false is reserved
                 * for a remote OFF command or a detected manual OFF. */
            } else {
                const char *p = "{\"rwDevButton\":14,\"phase_error\":false,\"electricity\":true}";
                lorawan_queue_cmd_response_with_sends(p, 2);
            }
            last_phase_error_lora = phase_error;
        }

        slow_tick++;
        if (slow_tick < slow_div) {
            vTaskDelay(phase_check_interval);
            continue;
        }
        slow_tick = 0;

        /* Alert 1: Phase loss (handled via LoRaWAN) */
        uint32_t err_code = 0;
        if (va < PHASE_VOLTAGE_THRESHOLD) err_code |= 0x10;
        if (vb < PHASE_VOLTAGE_THRESHOLD) err_code |= 0x20;
        if (vc < PHASE_VOLTAGE_THRESHOLD) err_code |= 0x40;

        /* Alert 3: Voltage sag */
        uint32_t sag_code = 0;
        if (sag_a) sag_code |= 0x80;
        if (sag_b) sag_code |= 0x100;
        if (sag_c) sag_code |= 0x200;

        if (voltage_sag && sag_code != last_sag_error_code && mqtt_connected && global_mqtt_client) {
            char p[300]; snprintf(p, sizeof(p),
                "{\"rwDevButton\":15,\"voltage_sag\":true,\"errorCode\":\"0x%08lX\","
                "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f}",
                (unsigned long)sag_code, va, vb, vc);
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
        } else if (!voltage_sag && last_sag_error_code != 0 && mqtt_connected && global_mqtt_client) {
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry",
                "{\"rwDevButton\":16,\"errorCode\":\"0x00000000\",\"voltage_sag\":false}", 0, 1, 0);
        }

        /* Alert 4: Neutral current */
        if (neutral_alert && !last_neutral_alert && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{\"rwDevButton\":17,\"neutral_current_alert\":true,"
                "\"neutral_current\":%.2f,\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                neutral_current, ca, cb, cc);
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            atm90e32_clear_neutral_warning(&eic);
        } else if (!neutral_alert && last_neutral_alert && mqtt_connected && global_mqtt_client) {
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry",
                "{\"rwDevButton\":18,\"neutral_current_alert\":false}", 0, 1, 0);
        }

        /* Alert 5: Phase sequence */
        if (sequence_error && !last_phase_seq_error && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{\"errorCode\":\"0x00000800\",\"phase_sequence_error\":true,"
                "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}", ca, cb, cc);
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
        } else if (!sequence_error && last_phase_seq_error && mqtt_connected && global_mqtt_client) {
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry",
                "{\"errorCode\":\"0x00000000\",\"phase_sequence_error\":false}", 0, 1, 0);
        }

        /* Alert 6: Phase recovery (handled via LoRaWAN) */

        last_error_code = err_code;
        last_sag_error_code = sag_code;
        last_neutral_alert = neutral_alert;
        last_phase_seq_error = sequence_error;

        vTaskDelay(phase_check_interval);
    }
}

/* ══════════════════════════════════════════════════════════════
 *  ENERGY DIRECTION  (120 s, uses ATM90E32 registers directly)
 * ══════════════════════════════════════════════════════════════ */

void energy_direction_task(void *pvParameters) {
    for (int w = 0; w < 30 && !mqtt_connected; w++) vTaskDelay(pdMS_TO_TICKS(1000));
    vTaskDelay(pdMS_TO_TICKS(5000));

    int aw = 0;
    while (!eic.spi_handle && aw < 100) { aw++; vTaskDelay(pdMS_TO_TICKS(500)); }
    if (!eic.spi_handle) { vTaskDelete(NULL); return; }
    vTaskDelay(pdMS_TO_TICKS(5000));

    bool lda = false, ldb = false, ldc = false;
    bool lra = false, lrb = false, lrc = false;

    for (;;) {
        if (!eic.spi_handle) { vTaskDelay(pdMS_TO_TICKS(60000)); continue; }

        int rw = 0;
        while (spi_diag_is_radio_active() && rw < 30) { vTaskDelay(pdMS_TO_TICKS(100)); rw++; }

        /* Active energy direction per phase */
        bool da = atm90e32_is_phase_a_exporting(&eic);
        bool db = atm90e32_is_phase_b_exporting(&eic);
        bool dc = atm90e32_is_phase_c_exporting(&eic);

        if (da != lda && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_a_direction\":\"%s\",\"power_a\":%.2f,\"current_a\":%.2f}",
                da ? "\"errorCode\":\"0x00008000\"," : "\"rwDevButton\":22,\"errorCode\":\"0x00000000\",",
                da ? "exporting" : "importing",
                atm90e32_get_active_power_a(&eic), atm90e32_get_line_current_a(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            lda = da;
        }
        if (db != ldb && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_b_direction\":\"%s\",\"power_b\":%.2f,\"current_b\":%.2f}",
                db ? "\"errorCode\":\"0x00004000\"," : "\"rwDevButton\":22,\"errorCode\":\"0x00000000\",",
                db ? "exporting" : "importing",
                atm90e32_get_active_power_b(&eic), atm90e32_get_line_current_b(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            ldb = db;
        }
        if (dc != ldc && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_c_direction\":\"%s\",\"power_c\":%.2f,\"current_c\":%.2f}",
                dc ? "\"errorCode\":\"0x00002000\"," : "\"rwDevButton\":22,\"errorCode\":\"0x00000000\",",
                dc ? "exporting" : "importing",
                atm90e32_get_active_power_c(&eic), atm90e32_get_line_current_c(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            ldc = dc;
        }

        /* Reactive energy direction */
        bool ra = atm90e32_is_phase_a_reactive_exporting(&eic);
        bool rb = atm90e32_is_phase_b_reactive_exporting(&eic);
        bool rc = atm90e32_is_phase_c_reactive_exporting(&eic);

        if (ra != lra && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_a_reactive_direction\":\"%s\",\"reactive_power_a\":%.2f}",
                ra ? "\"errorCode\":\"0x00080000\"," : "\"rwDevButton\":24,\"errorCode\":\"0x00000000\",",
                ra ? "exporting" : "importing", atm90e32_get_reactive_power_a(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            lra = ra;
        }
        if (rb != lrb && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_b_reactive_direction\":\"%s\",\"reactive_power_b\":%.2f}",
                rb ? "\"errorCode\":\"0x00040000\"," : "\"rwDevButton\":24,\"errorCode\":\"0x00000000\",",
                rb ? "exporting" : "importing", atm90e32_get_reactive_power_b(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            lrb = rb;
        }
        if (rc != lrc && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{%s\"phase_c_reactive_direction\":\"%s\",\"reactive_power_c\":%.2f}",
                rc ? "\"errorCode\":\"0x00020000\"," : "\"rwDevButton\":24,\"errorCode\":\"0x00000000\",",
                rc ? "exporting" : "importing", atm90e32_get_reactive_power_c(&eic));
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            lrc = rc;
        }

        vTaskDelay(pdMS_TO_TICKS(120000));
    }
}

/* ══════════════════════════════════════════════════════════════
 *  PHASE MONITORING  (60 s)
 * ══════════════════════════════════════════════════════════════ */

void phase_monitoring_task(void *pvParameters) {
    for (int w = 0; w < 30 && !mqtt_connected; w++) vTaskDelay(pdMS_TO_TICKS(1000));
    vTaskDelay(pdMS_TO_TICKS(10000));

    bool last_phase_error = false;
    for (;;) {
        float va = atm_voltage_a, vb = atm_voltage_b, vc = atm_voltage_c;
        int miss = 0;
        if (va < PHASE_VOLTAGE_THRESHOLD) miss++;
        if (vb < PHASE_VOLTAGE_THRESHOLD) miss++;
        if (vc < PHASE_VOLTAGE_THRESHOLD) miss++;
        bool phase_error = (miss > 0 && miss < 3);
        bool no_electricity = (miss == 3);

        if (phase_error && !last_phase_error && mqtt_connected && global_mqtt_client) {
            bool elec = !(va < PHASE_VOLTAGE_THRESHOLD && vb < PHASE_VOLTAGE_THRESHOLD && vc < PHASE_VOLTAGE_THRESHOLD);
            char p[256]; snprintf(p, sizeof(p),
                "{\"rwDevButton\":10,\"phase_error\":true,\"electricity\":%s,"
                "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f}",
                elec ? "true" : "false", va, vb, vc);
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
        } else if (no_electricity && mqtt_connected && global_mqtt_client) {
            char p[256]; snprintf(p, sizeof(p),
                "{\"rwDevButton\":10,\"electricity\":false,"
                "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f}", va, vb, vc);
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
        } else if (!phase_error && last_phase_error && mqtt_connected && global_mqtt_client) {
            esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry",
                "{\"rwDevButton\":14,\"errorCode\":\"0x00000000\",\"phase_error\":false,\"electricity\":true}", 0, 1, 0);
        }
        last_phase_error = phase_error;
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}

/* ══════════════════════════════════════════════════════════════
 *  OVERCURRENT MONITORING  (5 s)
 * ══════════════════════════════════════════════════════════════ */

void overcurrent_monitoring_task(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(5000));
    bool last_trip = false;

    for (;;) {
        float ca = atm_current_a, cb = atm_current_b, cc = atm_current_c;
        bool oc = (ca > g_trip_current || cb > g_trip_current || cc > g_trip_current);

        if (oc && !last_trip) {
            /* Trip motor immediately */
            relay2_state = false;
            relay2_write(false);
            g_schedule_active = false;
            ESP_LOGE(TAG, "OVERCURRENT TRIP — relay OFF");

            if (mqtt_connected && global_mqtt_client) {
                char p[256]; snprintf(p, sizeof(p),
                    "{\"rwDevButton\":12,\"status_trip\":true,"
                    "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}", ca, cb, cc);
                esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry", p, 0, 1, 0);
            }
        } else if (!oc && last_trip) {
            if (mqtt_connected && global_mqtt_client) {
                esp_mqtt_client_publish(global_mqtt_client, "v1/devices/me/telemetry",
                    "{\"rwDevButton\":8,\"status_trip\":false}", 0, 1, 0);
            }
        }
        last_trip = oc;
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

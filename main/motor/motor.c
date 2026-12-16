/**
 * Motor control module — schedule-based motor with NVS persistence
 * and power failure recovery.
 */
#include "motor.h"
#include "config.h"
#include "lorawan/lorawan.h"

static const char *TAG_RTC = "MOTOR";
#include "relay/relay.h"
#include "led/led.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <time.h>
#include <string.h>
#include <stdio.h>

/* ── External globals (defined in config / app_main) ─────────── */
extern float atm_voltage_a, atm_voltage_b, atm_voltage_c;

/* Energy tracking (defined in energy module) */
extern void energy_tracking_start(void);
extern void energy_tracking_stop(double *out_energy_kwh, int *out_runtime_minutes);

/* motor_toggle_state (defined in lorawan module) */
extern volatile bool motor_toggle_state;
extern volatile bool g_remote_intent_on;
extern bool    g_pending_remote_on;
extern void    lorawan_motor_schedule_stopped(void);

/* Schedule evaluation (defined in rtc module) */
extern void check_datetime_schedules(void);
extern bool rtc_set_time(const struct tm *tm);
extern bool rtc_get_time(struct tm *out_tm);
extern bool rtc_system_time_is_valid(void);
extern void nvs_save_time(void);  /* rtc.c: refuses to save an unset clock */

/* ── Motor module globals ────────────────────────────────────── */
motor_state_t g_motor_state = MOTOR_STATE_IDLE;
bool g_motor_is_on = false;
bool g_schedule_active = false;
uint32_t g_remaining_time_sec = 0;
uint32_t g_total_run_time_sec = 0;
int64_t g_schedule_end_time = 0;

/* Internal motor state */
int64_t g_schedule_start_time = 0;
static SemaphoreHandle_t g_motor_mutex = NULL;
static float g_last_current_b = 0;
static float g_last_current_c = 0;

#define NVS_MOTOR_NAMESPACE "motor_ctrl"
#define NVS_SYSTEM_RESET_KEY "reset_state"
#define MOTOR_RESET_MAGIC 0x4D525354UL

typedef struct {
    uint32_t magic;
    uint8_t was_on;
    uint8_t schedule_active;
    uint8_t restore_acknowledged;
    uint8_t motor_state;
    uint32_t remaining_time_sec;
    uint32_t total_run_time_sec;
    int64_t schedule_start_time;
    int64_t schedule_end_time;
} motor_reset_snapshot_t;

static motor_reset_snapshot_t g_system_reset_snapshot;
static volatile bool g_system_reset_pending;

/* NVS time backup (saved through rtc.c's nvs_save_time) */
static uint32_t g_nvs_time_save_counter = 0;

/* ── Motor relay helper ──────────────────────────────────────── */

static void motor_set_relay(bool on) {
    relay_write(on);
    g_relay_override = on;
    g_relay_override_state = on;
    ESP_LOGI(TAG_RTC, "Motor relay set to %s", on ? "ON" : "OFF");
}

/* ── State to string ─────────────────────────────────────────── */

const char *motor_state_to_string(motor_state_t state) {
    switch (state) {
        case MOTOR_STATE_IDLE:      return "IDLE";
        case MOTOR_STATE_WAITING:   return "WAITING";
        case MOTOR_STATE_RUNNING:   return "RUNNING";
        case MOTOR_STATE_PAUSED:    return "PAUSED";
        case MOTOR_STATE_COMPLETED: return "COMPLETED";
        default:                    return "UNKNOWN";
    }
}

void format_seconds_to_hhmmss(uint32_t seconds, char *buf, size_t buf_size) {
    uint32_t hours = seconds / 3600;
    uint32_t minutes = (seconds % 3600) / 60;
    uint32_t secs = seconds % 60;
    snprintf(buf, buf_size, "%02lu:%02lu:%02lu",
             (unsigned long)hours, (unsigned long)minutes, (unsigned long)secs);
}

/* ── NVS save / load ─────────────────────────────────────────── */

void motor_save_to_nvs(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_MOTOR_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG_RTC, "Motor NVS: failed to open for write");
        return;
    }
    motor_schedule_t data = {
        .schedule_active = g_schedule_active,
        .start_time = g_schedule_start_time,
        .end_time = g_schedule_end_time,
        .remaining_time_sec = g_remaining_time_sec,
        .motor_state = g_motor_state,
        .total_run_time_sec = g_total_run_time_sec,
        .last_update_time = (int64_t)time(NULL)
    };
    esp_err_t err = nvs_set_blob(h, "sched_data", &data, sizeof(data));
    if (err == ESP_OK) nvs_commit(h);
    nvs_close(h);
}

static void motor_load_system_reset_snapshot(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_MOTOR_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err != ESP_OK) {
        ESP_LOGE(TAG_RTC, "Motor reset-state NVS open failed: %d", (int)err);
        return;
    }

    size_t size = sizeof(g_system_reset_snapshot);
    err = nvs_get_blob(h, NVS_SYSTEM_RESET_KEY, &g_system_reset_snapshot, &size);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err != ESP_OK || size != sizeof(g_system_reset_snapshot) ||
        g_system_reset_snapshot.magic != MOTOR_RESET_MAGIC) {
        ESP_LOGE(TAG_RTC, "Motor reset-state record is invalid; refusing automatic restore");
        memset(&g_system_reset_snapshot, 0, sizeof(g_system_reset_snapshot));
        return;
    }

    g_system_reset_pending = true;
}

static void motor_load_from_nvs(void) {
    if (g_system_reset_pending) {
        g_motor_state = MOTOR_STATE_IDLE;
        g_schedule_active = false;
        g_remaining_time_sec = 0;
        g_remote_intent_on = false;
        motor_toggle_state = false;
        motor_set_relay(false);
        ESP_LOGW(TAG_RTC, "Recovery reset pending; holding motor OFF until safety validation");
        return;
    }

    nvs_handle_t h;
    if (nvs_open(NVS_MOTOR_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG_RTC, "Motor NVS: no saved schedule, starting fresh");
        return;
    }
    motor_schedule_t data = {0};
    size_t len = sizeof(data);
    esp_err_t err = nvs_get_blob(h, "sched_data", &data, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(data)) return;

    ESP_LOGI(TAG_RTC, "Motor NVS loaded: state=%s, active=%d, remain=%lu",
             motor_state_to_string(data.motor_state), data.schedule_active,
             (unsigned long)data.remaining_time_sec);

    if (data.schedule_active) {
        time_t now = time(NULL);

        if (data.motor_state == MOTOR_STATE_PAUSED && data.remaining_time_sec > 0) {
            /* Power failure recovery */
            g_schedule_active = true;
            g_motor_state = MOTOR_STATE_RUNNING;
            g_remaining_time_sec = data.remaining_time_sec;
            g_total_run_time_sec = data.total_run_time_sec;
            g_schedule_end_time = (int64_t)now + (int64_t)g_remaining_time_sec;
            g_schedule_start_time = data.start_time;
            motor_set_relay(true);
            g_remote_intent_on = true;   /* restored active schedule = user still wants ON */
            ESP_LOGI(TAG_RTC, "POWER FAILURE RECOVERY: Resuming with %lu sec remaining",
                     (unsigned long)g_remaining_time_sec);
            motor_save_to_nvs();
        } else if (data.motor_state == MOTOR_STATE_WAITING) {
            g_schedule_active = true;
            g_schedule_start_time = data.start_time;
            g_schedule_end_time = data.end_time;
            g_total_run_time_sec = 0;
            if (now >= data.start_time && now < data.end_time) {
                g_motor_state = MOTOR_STATE_RUNNING;
                g_remaining_time_sec = (uint32_t)(data.end_time - now);
                motor_set_relay(true);
                g_remote_intent_on = true;
                lorawan_set_remote_pending(true);
            } else if (now >= data.end_time) {
                g_motor_state = MOTOR_STATE_COMPLETED;
                g_schedule_active = false;
            } else {
                g_motor_state = MOTOR_STATE_WAITING;
            }
        } else if (data.motor_state == MOTOR_STATE_RUNNING && data.remaining_time_sec > 0) {
            g_schedule_active = true;
            g_motor_state = MOTOR_STATE_RUNNING;
            g_remaining_time_sec = data.remaining_time_sec;
            g_total_run_time_sec = data.total_run_time_sec;
            g_schedule_start_time = data.start_time;
            g_schedule_end_time = (int64_t)now + (int64_t)g_remaining_time_sec;
            motor_set_relay(true);
            g_remote_intent_on = true;
            lorawan_set_remote_pending(true);
        } else {
            g_motor_state = MOTOR_STATE_IDLE;
            g_schedule_active = false;
        }
    } else {
        g_motor_state = MOTOR_STATE_IDLE;
        g_schedule_active = false;
    }
}

/* ── Cancel schedule ─────────────────────────────────────────── */

void motor_cancel_active_schedule(void) {
    if (g_schedule_active) {
        ESP_LOGW(TAG_RTC, "Schedule CANCELLED (no auto-resume)");
        g_motor_state = MOTOR_STATE_IDLE;
        g_schedule_active = false;
        g_remaining_time_sec = 0;
        motor_save_to_nvs();
    }
}

/* ── Schedule RPC handler ────────────────────────────────────── */

bool motor_handle_schedule_rpc(int64_t start_time, uint32_t duration_sec) {
    if (duration_sec == 0) return false;
    if (g_motor_mutex && xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        time_t now = time(NULL);
        g_schedule_active = true;
        g_schedule_start_time = start_time;
        g_schedule_end_time = start_time + (int64_t)duration_sec;
        g_remaining_time_sec = duration_sec;
        g_total_run_time_sec = 0;

        /* Scheduled / auto-timer runs are also a form of remote-issued intent */
        g_remote_intent_on = true;

        if (now >= start_time) {
            g_motor_state = MOTOR_STATE_RUNNING;
            g_remaining_time_sec = (uint32_t)(g_schedule_end_time - now);
            if (g_remaining_time_sec > 0) {
                motor_set_relay(true);
                lorawan_set_remote_pending(true);
            } else {
                g_motor_state = MOTOR_STATE_COMPLETED;
                g_schedule_active = false;
            }
        } else {
            g_motor_state = MOTOR_STATE_WAITING;
        }
        motor_save_to_nvs();
        xSemaphoreGive(g_motor_mutex);
        return true;
    }
    return false;
}

void motor_cancel_schedule(void) {
    if (g_motor_mutex && xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        motor_set_relay(false);
        g_motor_state = MOTOR_STATE_IDLE;
        g_schedule_active = false;
        g_remaining_time_sec = 0;
        g_remote_intent_on = false;   /* user cancelled — intent is OFF */
        motor_save_to_nvs();
        xSemaphoreGive(g_motor_mutex);
    }
}

bool motor_prepare_for_system_reset(bool *was_on) {
    if (!g_motor_mutex ||
        xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG_RTC, "Unable to lock motor state for recovery reset");
        return false;
    }

    motor_reset_snapshot_t snapshot = {
        .magic = MOTOR_RESET_MAGIC,
        .was_on = (g_motor_is_on || motor_toggle_state || relay1_state ||
                   g_motor_state == MOTOR_STATE_RUNNING) ? 1U : 0U,
        .schedule_active = g_schedule_active ? 1U : 0U,
        .restore_acknowledged = 0,
        .motor_state = (uint8_t)g_motor_state,
        .remaining_time_sec = g_remaining_time_sec,
        .total_run_time_sec = g_total_run_time_sec,
        .schedule_start_time = g_schedule_start_time,
        .schedule_end_time = g_schedule_end_time
    };

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_MOTOR_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_SYSTEM_RESET_KEY, &snapshot, sizeof(snapshot));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) {
        xSemaphoreGive(g_motor_mutex);
        ESP_LOGE(TAG_RTC, "Failed to persist motor recovery state: %d", (int)err);
        return false;
    }

    g_system_reset_snapshot = snapshot;
    g_system_reset_pending = true;
    motor_set_relay(false);
    motor_toggle_state = false;
    g_remote_intent_on = false;
    g_schedule_active = false;
    g_motor_state = MOTOR_STATE_IDLE;
    g_remaining_time_sec = 0;
    xSemaphoreGive(g_motor_mutex);
    motor_save_to_nvs();

    if (was_on) *was_on = snapshot.was_on != 0;
    ESP_LOGW(TAG_RTC, "Motor stopped and reset recovery state saved");
    return true;
}

bool motor_has_pending_system_reset(void) {
    return g_system_reset_pending;
}

void motor_mark_system_reset_acknowledged(bool acknowledged) {
    if (!g_system_reset_pending) return;
    g_system_reset_snapshot.restore_acknowledged = acknowledged ? 1U : 0U;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_MOTOR_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_SYSTEM_RESET_KEY, &g_system_reset_snapshot,
                           sizeof(g_system_reset_snapshot));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK)
        ESP_LOGE(TAG_RTC, "Failed to persist reset acknowledgment state: %d", (int)err);
}

bool motor_complete_system_reset_recovery(bool safety_checks_passed) {
    if (!g_system_reset_pending) return false;

    if (!g_motor_mutex ||
        xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG_RTC, "Unable to lock motor state for recovery completion");
        return false;
    }

    bool restore = safety_checks_passed &&
                   g_system_reset_snapshot.restore_acknowledged &&
                   g_system_reset_snapshot.was_on;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_MOTOR_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_erase_key(h, NVS_SYSTEM_RESET_KEY);
        if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) {
        xSemaphoreGive(g_motor_mutex);
        ESP_LOGE(TAG_RTC, "Failed to consume motor reset recovery state: %d", (int)err);
        return false;
    }

    g_system_reset_pending = false;
    if (restore) {
        if (g_system_reset_snapshot.schedule_active &&
            g_system_reset_snapshot.remaining_time_sec > 0) {
            time_t now = time(NULL);
            g_schedule_active = true;
            g_motor_state = MOTOR_STATE_RUNNING;
            g_remaining_time_sec = g_system_reset_snapshot.remaining_time_sec;
            g_total_run_time_sec = g_system_reset_snapshot.total_run_time_sec;
            g_schedule_start_time = (int64_t)now;
            g_schedule_end_time = (int64_t)now + g_remaining_time_sec;
        } else {
            g_schedule_active = false;
            g_motor_state = MOTOR_STATE_IDLE;
            g_remaining_time_sec = 0;
        }
        motor_toggle_state = true;
        g_remote_intent_on = true;
        relay1_state = true;
        motor_set_relay(true);
    } else {
        g_schedule_active = false;
        g_motor_state = MOTOR_STATE_IDLE;
        g_remaining_time_sec = 0;
        g_remote_intent_on = false;
        motor_toggle_state = false;
        motor_set_relay(false);
    }
    xSemaphoreGive(g_motor_mutex);

    if (restore) {
        lorawan_set_remote_pending(true);
        energy_tracking_start();
    } else {
        lorawan_set_remote_pending(false);
    }
    motor_save_to_nvs();
    memset(&g_system_reset_snapshot, 0, sizeof(g_system_reset_snapshot));
    ESP_LOGI(TAG_RTC, "Recovery complete; motor restore=%s", restore ? "yes" : "no");
    return restore;
}

/* ── Motor current check (power failure detection) ───────────── */

void motor_check_current(float currentB, float currentC) {
    float max_current = (currentB > currentC) ? currentB : currentC;
    bool motor_detected = (max_current > MOTOR_CURRENT_THRESHOLD);

    if (g_motor_mutex && xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        bool prev = g_motor_is_on;
        g_motor_is_on = motor_detected;
        g_last_current_b = currentB;
        g_last_current_c = currentC;

        if (g_motor_state == MOTOR_STATE_RUNNING && !motor_detected && max_current < POWER_FAILURE_THRESHOLD) {
            ESP_LOGW(TAG_RTC, "POWER FAILURE DETECTED: IB=%.2fA IC=%.2fA, RUNNING → PAUSED",
                     currentB, currentC);
            g_motor_state = MOTOR_STATE_PAUSED;
            motor_set_relay(false);
            motor_save_to_nvs();
        }
        if (motor_detected != prev) {
            ESP_LOGI(TAG_RTC, "Motor current change: %s (IB=%.2fA, IC=%.2fA, state=%s)",
                     motor_detected ? "DETECTED" : "NOT DETECTED",
                     currentB, currentC, motor_state_to_string(g_motor_state));
        }
        xSemaphoreGive(g_motor_mutex);
    }
}

/* ── State machine (called every second) ─────────────────────── */

static void motor_update_state_machine(void) {
    if (g_motor_mutex && xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (g_system_reset_pending) {
            xSemaphoreGive(g_motor_mutex);
            return;
        }

        time_t now = time(NULL);
        motor_state_t prev = g_motor_state;

        switch (g_motor_state) {
        case MOTOR_STATE_IDLE:
            break;

        case MOTOR_STATE_WAITING:
            if (now >= g_schedule_start_time) {
                g_motor_state = MOTOR_STATE_RUNNING;
                g_remaining_time_sec = (uint32_t)(g_schedule_end_time - now);
                motor_set_relay(true);
                g_remote_intent_on = true;
                lorawan_set_remote_pending(true);
                energy_tracking_start();
                motor_save_to_nvs();
                char payload[128];
                snprintf(payload, sizeof(payload),
                    "{\"rwDevButton\":24,\"status_run\":true,\"schedule_active\":true}");
                lorawan_queue_cmd_response_with_sends(payload, 2);
            }
            break;

        case MOTOR_STATE_RUNNING: {
            /* Phase loss detection */
            float va = atm_voltage_a, vb = atm_voltage_b, vc = atm_voltage_c;
            int missing = 0;
            if (va < PHASE_VOLTAGE_THRESHOLD) missing++;
            if (vb < PHASE_VOLTAGE_THRESHOLD) missing++;
            if (vc < PHASE_VOLTAGE_THRESHOLD) missing++;

            if (missing > 0 && missing < 3) {
                /* Phase error — trip & cancel */
                g_motor_state = MOTOR_STATE_IDLE;
                motor_set_relay(false);
                motor_toggle_state = false;
                g_remote_intent_on  = false;   /* schedule aborted by fault — clear intent */
                double ekwh = 0; int emin = 0;
                energy_tracking_stop(&ekwh, &emin);
                relay2_state = true;
                relay2_write(true);
                if (!relay2_timer) relay2_timer = xTimerCreate("r2", pdMS_TO_TICKS(500), pdFALSE, NULL, relay2_timer_cb_fn);
                if (relay2_timer) { xTimerStop(relay2_timer, 0); xTimerChangePeriod(relay2_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay2_timer, 0); }
                buzzer_rpc_notify();
                snprintf(last_stop_reason, sizeof(last_stop_reason), "Phase_Error");
                g_schedule_active = false;
                g_remaining_time_sec = 0;
                unexpected_stop_detected = true;
                const char *ph = "{\"phase_error\":true,\"rwDevButton\":10}";
                lorawan_queue_cmd_response_with_sends(ph, 2);
                motor_save_to_nvs();
                break;
            } else if (missing == 3) {
                /* Full power loss — pause for auto-resume */
                g_motor_state = MOTOR_STATE_PAUSED;
                motor_set_relay(false);
                char pw[256]; snprintf(pw, sizeof(pw),
                    "{\"rwDevButton\":6,\"status_run\":false,\"schedule_active\":true,\"remaining_time\":%lu}",
                    (unsigned long)g_remaining_time_sec);
                lorawan_queue_cmd_response_with_sends(pw, 2);
                unexpected_stop_detected = true;
                motor_save_to_nvs();
                break;
            }

            /* Update remaining time */
            g_remaining_time_sec = (g_schedule_end_time > now) ? (uint32_t)(g_schedule_end_time - now) : 0;
            if (g_motor_is_on) g_total_run_time_sec++;

            /* Time completed */
            if (now >= g_schedule_end_time || g_remaining_time_sec == 0) {
                motor_toggle_state = false;
                /* Only clear remote intent when no concurrent Remote ON is pending.
                 * If the user pressed Remote ON just as the schedule ended, keeping
                 * g_remote_intent_on = true lets the CT rising edge be correctly
                 * confirmed as a remote event rather than misclassified as manual. */
                if (!g_pending_remote_on) {
                    g_remote_intent_on = false;   /* schedule finished normally — intent is OFF */
                }
                relay2_state = true;
                relay2_write(true);
                if (!relay2_timer) relay2_timer = xTimerCreate("r2s", pdMS_TO_TICKS(500), pdFALSE, NULL, relay2_timer_cb_fn);
                if (relay2_timer) { xTimerStop(relay2_timer, 0); xTimerChangePeriod(relay2_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay2_timer, 0); }
                double ek = 0; int em = 0;
                energy_tracking_stop(&ek, &em);
                char dp[300]; snprintf(dp, sizeof(dp),
                    "{\"rwDevButton\":25,\"status_run\":false,\"schedule_active\":false,"
                    "\"consumed_units\":%.6f,\"motor_run_time\":%d}", ek, em);
                lorawan_queue_cmd_response_with_sends(dp, 2);
                /* Signal schedule stop for CT falling-edge confirmation without
                 * disturbing any active Remote ON pending state. */
                lorawan_motor_schedule_stopped();
                last_relay_activation_time = esp_timer_get_time() / 1000;
                unexpected_stop_detected = true;
                g_motor_state = MOTOR_STATE_COMPLETED;
                g_schedule_active = false;
                g_remaining_time_sec = 0;
                motor_save_to_nvs();
            }
            if ((g_total_run_time_sec % 30) == 0 && g_total_run_time_sec > 0) motor_save_to_nvs();
            break;
        }

        case MOTOR_STATE_PAUSED: {
            float va = atm_voltage_a, vb = atm_voltage_b, vc = atm_voltage_c;
            bool all_ok = (va > PHASE_VOLTAGE_THRESHOLD) && (vb > PHASE_VOLTAGE_THRESHOLD) && (vc > PHASE_VOLTAGE_THRESHOLD);
            if (g_schedule_active && all_ok && g_remaining_time_sec > 0) {
                time_t now2 = time(NULL);
                g_motor_state = MOTOR_STATE_RUNNING;
                g_schedule_end_time = (int64_t)now2 + (int64_t)g_remaining_time_sec;
                motor_toggle_state = true;
                g_remote_intent_on  = true;   /* auto-resume from power failure */
                lorawan_set_remote_pending(true);
                relay1_state = true;
                relay1_write(true);
                if (!relay1_timer) relay1_timer = xTimerCreate("r1r", pdMS_TO_TICKS(500), pdFALSE, NULL, relay1_timer_cb_fn);
                if (relay1_timer) { xTimerStop(relay1_timer, 0); xTimerChangePeriod(relay1_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay1_timer, 0); }
                last_relay_activation_time = esp_timer_get_time() / 1000;
                unexpected_stop_detected = false;
                energy_tracking_start();
                char rp[256]; snprintf(rp, sizeof(rp),
                    "{\"rwDevButton\":5,\"status_run\":true,\"schedule_active\":true,\"remaining_time\":%lu}",
                    (unsigned long)g_remaining_time_sec);
                lorawan_queue_cmd_response_with_sends(rp, 2);
                motor_save_to_nvs();
            }
            break;
        }

        case MOTOR_STATE_COMPLETED:
            g_schedule_active = false;
            g_motor_state = MOTOR_STATE_IDLE;
            g_remaining_time_sec = 0;
            motor_save_to_nvs();
            break;
        }

        if (g_motor_state != prev)
            ESP_LOGI(TAG_RTC, "Motor state: %s -> %s",
                     motor_state_to_string(prev), motor_state_to_string(g_motor_state));
        xSemaphoreGive(g_motor_mutex);
    }
}

/* ── Timer helpers ───────────────────────────────────────────── */

void motor_update_timers(void) { motor_update_state_machine(); }

/* ── Telemetry ───────────────────────────────────────────────── */

int motor_get_telemetry_json(char *buf, size_t buf_size) {
    if (!buf || buf_size == 0) return 0;
    const char *st = "IDLE";
    const char *ps = "OFF";
    uint32_t rem = 0;
    bool active = false;
    int64_t rtc = 0;
    uint32_t run = 0;
    if (g_motor_mutex && xSemaphoreTake(g_motor_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        st = motor_state_to_string(g_motor_state);
        bool motor_cmd_or_detected = (g_motor_is_on || motor_toggle_state);
        ps = motor_cmd_or_detected ? "ON" : "OFF";
        rem = g_remaining_time_sec;
        active = g_schedule_active;
        rtc = (int64_t)time(NULL);
        run = g_total_run_time_sec;
        xSemaphoreGive(g_motor_mutex);
    }
    char r_str[16] = "00:00:00", t_str[16] = "00:00:00";
    format_seconds_to_hhmmss(rem, r_str, sizeof(r_str));
    format_seconds_to_hhmmss(run, t_str, sizeof(t_str));
    return snprintf(buf, buf_size,
        "\"motor_state\":\"%s\",\"power_status\":\"%s\",\"remaining_time\":\"%s\","
        "\"schedule_active\":%s,\"rtc_time\":%lld,\"total_run_time\":\"%s\"",
        st, ps, r_str, active ? "true" : "false", (long long)rtc, t_str);
}

/* ── Init ────────────────────────────────────────────────────── */

void motor_control_init(void) {
    g_motor_mutex = xSemaphoreCreateMutex();
    if (!g_motor_mutex) {
        ESP_LOGE(TAG_RTC, "Failed to create motor mutex");
        return;
    }
    motor_load_system_reset_snapshot();
    motor_load_from_nvs();
    ESP_LOGI(TAG_RTC, "Motor control initialized: state=%s, schedule=%s",
             motor_state_to_string(g_motor_state), g_schedule_active ? "active" : "none");
}

void motor_start_auto_timer(uint32_t duration_sec) {
    time_t now = time(NULL);
    motor_handle_schedule_rpc(now, duration_sec);
}

void motor_stop_auto_timer(void) {
    motor_cancel_schedule();
}

/* ── Motor timer FreeRTOS task (1 s) ─────────────────────────── */

void motor_timer_task(void *arg) {
    ESP_LOGI(TAG_RTC, "Motor timer task started (1s interval)");
    for (;;) {
        motor_update_timers();
        check_datetime_schedules();

        g_nvs_time_save_counter++;
        if (g_nvs_time_save_counter >= 60) {
            g_nvs_time_save_counter = 0;
            /* Only persist a clock that has actually been set; otherwise the
             * 1970 boot time would overwrite the NVS and DS1307 backups. */
            if (rtc_system_time_is_valid()) {
                nvs_save_time();
                time_t now = time(NULL);
                struct tm tn;
                if (localtime_r(&now, &tn) != NULL) rtc_set_time(&tn);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

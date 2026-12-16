/**
 * Telemetry module — MQTT event handler (RPC + attribute handlers),
 * MQTT init/start/stop, system health check.
 */
#include "telemetry.h"
#include "config.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "rtc/rtc.h"
#include "energy/energy.h"
#include "led/led.h"
#include "lorawan/lorawan.h"
#include "atm90e32/ATM90E32.h"
#include "drivers/spi_diag.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/spi_master.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>

static const char *TAG_MQTT = "MQTT";

#if CONFIG_SPIRAM
#include "esp_psram.h"
#endif

/* ── External refs ───────────────────────────────────────────── */
extern volatile bool lorawan_ready;
extern ATM90E32 eic;
extern int g_window_count;
extern volatile bool motor_toggle_state;
extern volatile bool g_remote_intent_on;
extern int64_t g_remote_cmd_lock_until_ms;

/* ── MQTT globals (defined here) ─────────────────────────────── */
esp_mqtt_client_handle_t global_mqtt_client = NULL;
bool mqtt_connected = false;
static bool mqtt_started = false;

/* ══════════════════════════════════════════════════════════════
 *  MQTT EVENT HANDLER
 * ══════════════════════════════════════════════════════════════ */

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                                int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;
    int msg_id;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_CONNECTED");
        global_mqtt_client = client;
        mqtt_connected = true;
        esp_mqtt_client_subscribe(client, "v1/devices/me/rpc/request/+", 0);
        esp_mqtt_client_subscribe(client, "v1/devices/me/attributes/response/+", 0);
        esp_mqtt_client_subscribe(client, "v1/devices/me/attributes", 0);
        esp_mqtt_client_subscribe(client, CONFIG_EXAMPLE_MQTT_TEST_TOPIC, 0);
        esp_mqtt_client_publish(client, "v1/devices/me/attributes/request/1",
            "{\"sharedKeys\":\"scheduleList,over_lim,under_lim,max_load_current_A\"}", 0, 1, 0);
        esp_mqtt_client_publish(client, "v1/devices/me/telemetry",
            "{\"message\":\"Hello from ESP32-S3\"}", 0, 1, 0);
        publish_combined_sensor_data_mqtt();
        break;

    case MQTT_EVENT_DISCONNECTED:
        mqtt_connected = false;
        break;

    case MQTT_EVENT_SUBSCRIBED:
        msg_id = esp_mqtt_client_publish(client, CONFIG_EXAMPLE_MQTT_TEST_TOPIC,
            CONFIG_EXAMPLE_MQTT_TEST_DATA, 0, 0, 0);
        (void)msg_id;
        publish_combined_sensor_data_mqtt();
        break;

    case MQTT_EVENT_DATA:
        /* ── RPC request ── */
        if (event->topic_len > 26 &&
            strncmp(event->topic, "v1/devices/me/rpc/request/", 26) == 0) {
            char req_id[16];
            snprintf(req_id, sizeof(req_id), "%.*s", event->topic_len - 26, event->topic + 26);
            char resp_topic[64];
            snprintf(resp_topic, sizeof(resp_topic), "v1/devices/me/rpc/response/%s", req_id);

            char *payload = strndup(event->data, event->data_len);
            if (!payload) { esp_mqtt_client_publish(client, resp_topic, "{\"success\":false}", 0, 1, 0); return; }
            cJSON *root = cJSON_Parse(payload);
            if (!root) { free(payload); esp_mqtt_client_publish(client, resp_topic, "{\"success\":false,\"error\":\"bad json\"}", 0, 1, 0); return; }

            const cJSON *method = cJSON_GetObjectItem(root, "method");
            const cJSON *params = cJSON_GetObjectItem(root, "params");
            bool ok = false;

            if (cJSON_IsString(method)) {
                /* setRelay */
                if (strcmp(method->valuestring, "setRelay") == 0) {
                    bool state = false;
                    if (cJSON_IsBool(params)) state = cJSON_IsTrue(params);
                    else if (cJSON_IsObject(params)) { const cJSON *st = cJSON_GetObjectItem(params, "state"); if (cJSON_IsBool(st)) state = cJSON_IsTrue(st); }
                    g_relay_override = true; g_relay_override_state = state;
                    relay_write(state); ok = true;
                }
                /* setRelay2 */
                else if (strcmp(method->valuestring, "setRelay2") == 0) {
                    bool state = false;
                    if (cJSON_IsBool(params)) state = cJSON_IsTrue(params);
                    else if (cJSON_IsObject(params)) { const cJSON *st = cJSON_GetObjectItem(params, "state"); if (cJSON_IsBool(st)) state = cJSON_IsTrue(st); }
                    if (state) {
                        if (!is_voltage_within_limits()) {
                            esp_mqtt_client_publish(client, resp_topic, "{\"success\":false,\"error\":\"voltage_outside_limits\"}", 0, 1, 0);
                            cJSON_Delete(root); free(payload); return;
                        }
                        relay2_state = true; relay2_write(true);
                        if (!relay2_timer) relay2_timer = xTimerCreate("relay2", pdMS_TO_TICKS(30000), pdFALSE, NULL, relay2_timer_cb_fn);
                        if (relay2_timer) { xTimerStop(relay2_timer, 0); xTimerChangePeriod(relay2_timer, pdMS_TO_TICKS(30000), 0); xTimerStart(relay2_timer, 0); }
                    } else {
                        if (relay2_timer) xTimerStop(relay2_timer, 0);
                        relay2_state = false; relay2_write(false);
                    }
                    ok = true;
                }
                /* clearOverride */
                else if (strcmp(method->valuestring, "clearOverride") == 0) {
                    g_relay_override = false; ok = true;
                }
                /* runFor */
                else if (strcmp(method->valuestring, "runFor") == 0) {
                    unsigned d_min = 0, d_sec = 0;
                    if (cJSON_IsNumber(params)) d_min = (unsigned)params->valueint;
                    else if (cJSON_IsObject(params)) {
                        const cJSON *mn = cJSON_GetObjectItem(params, "minutes");
                        const cJSON *sc = cJSON_GetObjectItem(params, "seconds");
                        if (cJSON_IsNumber(mn)) d_min = (unsigned)mn->valueint;
                        if (cJSON_IsNumber(sc)) d_sec = (unsigned)sc->valueint;
                    }
                    if (d_sec > 0) { motor_start_auto_timer(d_sec); ok = true; }
                    else if (d_min > 0) { motor_start_auto_timer(d_min * 60); ok = true; }
                }
                /* rpcCommand */
                else if (strcmp(method->valuestring, "rpcCommand") == 0) {
                    unsigned d_sec = 0;
                    if (cJSON_IsObject(params)) { const cJSON *sc = cJSON_GetObjectItem(params, "seconds"); if (cJSON_IsNumber(sc)) d_sec = (unsigned)sc->valueint; }
                    else if (cJSON_IsNumber(params)) d_sec = (unsigned)params->valueint;
                    if (d_sec > 0) { motor_start_auto_timer(d_sec); ok = true; }
                }
                /* schedule_motor */
                else if (strcmp(method->valuestring, "schedule_motor") == 0) {
                    int64_t st_time = 0; uint32_t dur = 0;
                    if (cJSON_IsObject(params)) {
                        const cJSON *st = cJSON_GetObjectItem(params, "start_time");
                        const cJSON *du = cJSON_GetObjectItem(params, "duration_sec");
                        if (cJSON_IsNumber(st)) st_time = (int64_t)st->valuedouble;
                        if (cJSON_IsNumber(du)) dur = (uint32_t)du->valueint;
                    }
                    if (st_time > 0 && dur > 0) {
                        ok = motor_handle_schedule_rpc(st_time, dur);
                        char sr[128]; snprintf(sr, sizeof(sr), "{\"success\":%s,\"state\":\"%s\"}", ok?"true":"false", motor_state_to_string(g_motor_state));
                        esp_mqtt_client_publish(client, resp_topic, sr, 0, 1, 0);
                        cJSON_Delete(root); free(payload); return;
                    }
                }
                /* stopMotor */
                else if (strcmp(method->valuestring, "stopMotor") == 0) {
                    motor_stop_auto_timer(); ok = true;
                }
                /* getMotorStatus */
                else if (strcmp(method->valuestring, "getMotorStatus") == 0) {
                    char buf[256]; int len = snprintf(buf, sizeof(buf), "{");
                    len += motor_get_telemetry_json(buf+len, sizeof(buf)-len);
                    snprintf(buf+len, sizeof(buf)-len, "}");
                    esp_mqtt_client_publish(client, resp_topic, buf, 0, 1, 0);
                    ok = true;
                }
                /* getRelay */
                else if (strcmp(method->valuestring, "getRelay") == 0) {
                    char buf[48]; snprintf(buf, sizeof(buf), "{\"state\":%s}", gpio_get_level(RELAY_GPIO)?"true":"false");
                    esp_mqtt_client_publish(client, resp_topic, buf, 0, 1, 0); ok = true;
                }
                /* setSchedule */
                else if (strcmp(method->valuestring, "setSchedule") == 0) {
                    char *sch = cJSON_PrintUnformatted((cJSON*)params);
                    if (sch) { if (schedule_from_json(sch)) { schedule_save_nvs(); ok = true; } cJSON_free(sch); }
                }
                /* addWindow */
                else if (strcmp(method->valuestring, "addWindow") == 0) {
                    if (schedule_add_window_from_params(params)) ok = true;
                }
                /* clearWindows */
                else if (strcmp(method->valuestring, "clearWindows") == 0) {
                    g_window_count = 0; schedule_save_nvs(); ok = true;
                }
                /* getSchedule */
                else if (strcmp(method->valuestring, "getSchedule") == 0) {
                    cJSON *obj = schedule_to_json_obj();
                    char *sch = cJSON_PrintUnformatted(obj);
                    if (sch) { esp_mqtt_client_publish(client, resp_topic, sch, 0, 1, 0); cJSON_free(sch); ok = true; }
                    cJSON_Delete(obj);
                }
                /* setTime */
                else if (strcmp(method->valuestring, "setTime") == 0) {
                    cJSON *yr = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "year") : NULL;
                    cJSON *mo = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "mon")  : NULL;
                    cJSON *md = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "mday") : NULL;
                    cJSON *hr = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "hour") : NULL;
                    cJSON *mi = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "min")  : NULL;
                    cJSON *se = cJSON_IsObject(params) ? cJSON_GetObjectItem(params, "sec")  : NULL;
                    if (cJSON_IsNumber(yr) && cJSON_IsNumber(mo) && cJSON_IsNumber(md) &&
                        cJSON_IsNumber(hr) && cJSON_IsNumber(mi) && cJSON_IsNumber(se)) {
                        struct tm t = {0};
                        t.tm_year = yr->valueint - 1900;
                        t.tm_mon  = mo->valueint - 1;
                        t.tm_mday = md->valueint;
                        t.tm_hour = hr->valueint;
                        t.tm_min  = mi->valueint;
                        t.tm_sec  = se->valueint;
                        ok = rtc_set_time(&t);  /* rejects out-of-range values */
                    }
                }
            }
            cJSON_Delete(root); free(payload);
            esp_mqtt_client_publish(client, resp_topic, ok ? "{\"success\":true}" : "{\"success\":false}", 0, 1, 0);
        }
        /* ── Attribute updates ── */
        else if (event->topic_len >= 24 &&
                 strncmp(event->topic, "v1/devices/me/attributes", 24) == 0) {
            char *payload = strndup(event->data, event->data_len);
            if (!payload) break;
            cJSON *root = cJSON_Parse(payload);
            if (!root) { free(payload); break; }
            cJSON *shared = cJSON_GetObjectItem(root, "shared");

            /* rwDevButton */
            cJSON *btn = cJSON_GetObjectItem(root, "rwDevButton");
            if (!btn && shared) btn = cJSON_GetObjectItem(shared, "rwDevButton");
            if (cJSON_IsNumber(btn)) {
                int bv = btn->valueint;

                /* btn 1 = ON */
                if (bv == 1) {
                    if (!is_voltage_within_limits()) {
                        char w[256]; snprintf(w, sizeof(w),
                            "{\"rwDevButton\":1,\"status_run\":false,\"voltage_blocked\":true,"
                            "\"over_lim\":%.1f,\"under_lim\":%.1f,"
                            "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f}",
                            g_over_voltage_limit, g_under_voltage_limit,
                            atm_voltage_a, atm_voltage_b, atm_voltage_c);
                        esp_mqtt_client_publish(client, "v1/devices/me/telemetry", w, 0, 1, 0);
                        bv = -1;
                    } else {
                        bool elec = (atm_voltage_a > PHASE_VOLTAGE_THRESHOLD) ||
                                    (atm_voltage_b > PHASE_VOLTAGE_THRESHOLD) ||
                                    (atm_voltage_c > PHASE_VOLTAGE_THRESHOLD);
                        char okp[160];
                        snprintf(okp, sizeof(okp),
                            "{\"rwDevButton\":1,\"active\":true,\"electricity\":%s,\"status_run\":true}",
                            elec ? "true" : "false");
                        /* Mark user intent + arm remote-command lock so the ensuing current
                         * rise is never misreported as a "manual ON" event. */
                        motor_toggle_state = true;
                        g_remote_intent_on  = true;
                        unauthorized_load_detected = false;
                        g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
                        g_manual_detect_guard_until_ms = esp_timer_get_time()/1000 + MANUAL_DETECT_GUARD_MS;
                        relay2_state = true; relay2_write(true);
                        last_relay_activation_time = esp_timer_get_time() / 1000;
                        energy_tracking_start();
                        if (!relay2_timer) relay2_timer = xTimerCreate("relay2", pdMS_TO_TICKS(500), pdFALSE, NULL, relay2_timer_cb_fn);
                        if (relay2_timer) { xTimerStop(relay2_timer, 0); xTimerChangePeriod(relay2_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay2_timer, 0); }
                        esp_mqtt_client_publish(client, "v1/devices/me/telemetry", okp, 0, 1, 0);
                        bv = -1;
                    }
                }
                /* btn 2 = OFF */
                else if (bv == 2) {
                    /* Mark user intent + arm remote-command lock symmetrically with ON */
                    motor_toggle_state = false;
                    g_remote_intent_on  = false;
                    g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
                    g_manual_detect_guard_until_ms = esp_timer_get_time()/1000 + MANUAL_DETECT_GUARD_MS;
                    relay1_state = true; relay1_write(true);
                    snprintf(last_stop_reason, sizeof(last_stop_reason), "MQTT_OFF");
                    double ek = 0; int rm = 0;
                    energy_tracking_stop(&ek, &rm);
                    if (!relay1_timer) relay1_timer = xTimerCreate("relay1", pdMS_TO_TICKS(500), pdFALSE, NULL, relay1_timer_cb_fn);
                    if (relay1_timer) { xTimerStop(relay1_timer, 0); xTimerChangePeriod(relay1_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay1_timer, 0); }
                    char p[256]; snprintf(p, sizeof(p),
                        "{\"rwDevButton\":2,\"status_run\":false,\"consumed_units\":%.6f,\"motor_run_time\":%d}", ek, rm);
                    esp_mqtt_client_publish(client, "v1/devices/me/telemetry", p, 0, 1, 0);
                    motor_cancel_active_schedule();
                    unexpected_stop_detected = true;
                    unauthorized_load_detected = false;
                    bv = -1;
                }

                /* Unknown button — echo */
                if (bv != 1 && bv != 2 && bv != 9 && bv != 13 && bv != -1) {
                    bool elec = (atm_voltage_a > PHASE_VOLTAGE_THRESHOLD) ||
                                (atm_voltage_b > PHASE_VOLTAGE_THRESHOLD) ||
                                (atm_voltage_c > PHASE_VOLTAGE_THRESHOLD);
                    char p[128]; snprintf(p, sizeof(p),
                        "{\"status_run\":false,\"electricity\":%s,\"active\":\"true\"}",
                        elec ? "true" : "false");
                    esp_mqtt_client_publish(client, "v1/devices/me/telemetry", p, 0, 1, 0);
                    int ev = (bv == 1) ? 10 : (bv == 2) ? 14 : bv;
                    char e[64]; snprintf(e, sizeof(e), "{\"rwDevButton\":%d}", ev);
                    esp_mqtt_client_publish(client, "v1/devices/me/telemetry", e, 0, 1, 0);
                }
            }

            /* relay_windows */
            {
                cJSON *rw = cJSON_GetObjectItem(root, "relay_windows");
                if (!rw && shared) rw = cJSON_GetObjectItem(shared, "relay_windows");
                if (cJSON_IsArray(rw)) {
                    cJSON *wrap = cJSON_CreateObject();
                    cJSON_AddItemReferenceToObject(wrap, "relay_windows", rw);
                    char *s = cJSON_PrintUnformatted(wrap);
                    if (s) { if (schedule_from_json(s)) schedule_save_nvs(); cJSON_free(s); }
                    cJSON_Delete(wrap);
                }
            }

            /* relay_command_only */
            {
                cJSON *co = cJSON_GetObjectItem(root, "relay_command_only");
                if (!co && shared) co = cJSON_GetObjectItem(shared, "relay_command_only");
                if (cJSON_IsBool(co)) g_relay_command_only = cJSON_IsTrue(co);
            }

            /* scheduleList */
            {
                cJSON *sl = cJSON_GetObjectItem(root, "scheduleList");
                if (!sl && shared) sl = cJSON_GetObjectItem(shared, "scheduleList");
                if (sl) {
                    if (cJSON_IsArray(sl)) {
                        cJSON *fi = cJSON_GetArrayItem(sl, 0);
                        if (fi && cJSON_GetObjectItem(fi, "schedule_on")) {
                            parse_datetime_schedule_list(sl);
                        } else {
                            cJSON *wrapper = cJSON_CreateObject();
                            cJSON_AddItemReferenceToObject(wrapper, "relay_windows", sl);
                            char *s = cJSON_PrintUnformatted(wrapper);
                            if (s) { if (schedule_from_json(s)) schedule_save_nvs(); free(s); }
                            cJSON_Delete(wrapper);
                        }
                    } else if (cJSON_IsObject(sl)) {
                        char *s = cJSON_PrintUnformatted(sl);
                        if (s) { if (schedule_from_json(s)) schedule_save_nvs(); free(s); }
                    } else if (cJSON_IsString(sl)) {
                        if (schedule_from_json(sl->valuestring)) schedule_save_nvs();
                    }
                }
            }

            /* over_lim / under_lim */
            {
                cJSON *ol = cJSON_GetObjectItem(root, "over_lim");
                cJSON *ul = cJSON_GetObjectItem(root, "under_lim");
                if (!ol && shared) ol = cJSON_GetObjectItem(shared, "over_lim");
                if (!ul && shared) ul = cJSON_GetObjectItem(shared, "under_lim");
                bool upd = false;
                if (cJSON_IsNumber(ol)) { float v = (float)ol->valuedouble; if (v > 0 && v < 500) { g_over_voltage_limit = v; upd = true; } }
                if (cJSON_IsNumber(ul)) { float v = (float)ul->valuedouble; if (v >= 0 && v < 500) { g_under_voltage_limit = v; upd = true; } }
                if (upd) { g_voltage_limits_received = true; voltage_limits_save_nvs();
                    char p[128]; snprintf(p, sizeof(p), "{\"over_lim\":%.1f,\"under_lim\":%.1f}", g_over_voltage_limit, g_under_voltage_limit);
                    esp_mqtt_client_publish(client, "v1/devices/me/telemetry", p, 0, 1, 0);
                }
            }

            /* max_load_current_A */
            {
                cJSON *tc = cJSON_GetObjectItem(root, "max_load_current_A");
                if (!tc && shared) tc = cJSON_GetObjectItem(shared, "max_load_current_A");
                if (cJSON_IsNumber(tc)) {
                    float v = (float)tc->valuedouble;
                    if (v > 0 && v <= 1000) {
                        g_trip_current = v; g_trip_current_received = true;
                        trip_current_save_nvs();
                        char p[64]; snprintf(p, sizeof(p), "{\"max_load_current_A\":%.1f}", g_trip_current);
                        esp_mqtt_client_publish(client, "v1/devices/me/telemetry", p, 0, 1, 0);
                    }
                }
            }

            cJSON_Delete(root);
            free(payload);
        }
        break;

    case MQTT_EVENT_ERROR:
        if (event->error_handle) {
            esp_mqtt_error_codes_t *e = event->error_handle;
            if (e->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT || e->esp_tls_last_esp_err == 0x8004)
                mqtt_connected = false;
        }
        break;

    default:
        break;
    }
}

/* ══════════════════════════════════════════════════════════════
 *  MQTT LIFECYCLE
 * ══════════════════════════════════════════════════════════════ */

#ifndef CONFIG_EXAMPLE_MQTT_TEST_TOPIC
#define CONFIG_EXAMPLE_MQTT_TEST_TOPIC "test/topic"
#endif
#ifndef CONFIG_EXAMPLE_MQTT_TEST_DATA
#define CONFIG_EXAMPLE_MQTT_TEST_DATA "hello"
#endif

void init_mqtt_client(void) {
    if (global_mqtt_client) {
        esp_mqtt_client_stop(global_mqtt_client);
        esp_mqtt_client_destroy(global_mqtt_client);
        global_mqtt_client = NULL;
        mqtt_started = false; mqtt_connected = false;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    char uri[128];
    snprintf(uri, sizeof(uri), "mqtt://%s", CONFIG_TB_SERVER);
    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = uri,
        .broker.address.port = CONFIG_TB_PORT,
        .credentials.username = CONFIG_TB_TOKEN,
        .session.keepalive = 60,
        .network.reconnect_timeout_ms = 10000,
        .network.timeout_ms = 30000,
    };
    global_mqtt_client = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(global_mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
}

void stop_mqtt_client(void) {
    if (global_mqtt_client) {
        esp_mqtt_client_stop(global_mqtt_client);
        mqtt_connected = false; mqtt_started = false;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void start_mqtt_client(void) {
    if (mqtt_started && mqtt_connected) return;
    if (mqtt_started && !mqtt_connected) { stop_mqtt_client(); vTaskDelay(pdMS_TO_TICKS(1000)); }
    if (!global_mqtt_client) init_mqtt_client();
    if (esp_mqtt_client_start(global_mqtt_client) == ESP_OK) mqtt_started = true;
    else mqtt_started = false;
}



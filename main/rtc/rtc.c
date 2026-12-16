/**
 * RTC module — DS1307 I2C, time management, relay schedule evaluation
 */
#include "rtc.h"
#include "config.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "energy/energy.h"
#include "led/led.h"
#include "lorawan/lorawan.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <sys/time.h>

static const char *TAG_RTC = "RTC_RELAY";

/* ── External globals ────────────────────────────────────────── */
extern volatile bool lorawan_ready;
extern volatile bool motor_toggle_state;
extern volatile bool g_remote_intent_on;
extern bool mqtt_connected;
extern void lorawan_queue_cmd_response(const char *json_payload);
extern void lorawan_queue_cmd_response_with_sends(const char *json_payload, uint8_t sends);
extern float atm_voltage_a, atm_voltage_b, atm_voltage_c;

/* ── RTC module globals ──────────────────────────────────────── */
rtc_time_source_t g_rtc_time_source = RTC_TIME_SOURCE_UNKNOWN;
datetime_schedule_t g_datetime_schedules[MAX_DATETIME_SCHEDULES] = {0};
int g_datetime_schedule_count = 0;
SemaphoreHandle_t g_schedule_mutex = NULL;

/* ── Relay window schedule (type from config.h) ──────────────── */
static relay_window_t g_windows[MAX_RELAY_WINDOWS] = {0};
int g_window_count = 0;

/* ── BCD helpers ─────────────────────────────────────────────── */

static uint8_t bcd2dec(uint8_t val) { return (val / 16 * 10) + (val % 16); }
static uint8_t dec2bcd(uint8_t val) { return ((val / 10) << 4) | (val % 10); }

/* The DS1307 stores a two-digit year, so only 2000-2099 can be represented.
 * Anything before 2024 means the system clock was never set (1970 after a
 * reboot); writing that would wrap the year byte (1970 -> 0x66 -> "2066"). */
#define RTC_MIN_VALID_YEAR  2024
#define RTC_MAX_VALID_YEAR  2099
#define RTC_MIN_VALID_EPOCH ((time_t)1704067200)  /* 2024-01-01 00:00:00 UTC */

bool rtc_system_time_is_valid(void) {
    return time(NULL) >= RTC_MIN_VALID_EPOCH;
}

/* ── I2C bus / device handles ────────────────────────────────── */
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_ds1307_dev = NULL;

bool rtc_i2c_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = 0,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &s_i2c_bus) != ESP_OK) return false;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = DS1307_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_ds1307_dev) != ESP_OK) return false;
    return (i2c_master_probe(s_i2c_bus, DS1307_ADDR, pdMS_TO_TICKS(100)) == ESP_OK);
}

/* ── DS1307 I2C read ─────────────────────────────────────────── */

static esp_err_t ds1307_read(uint8_t reg_addr, uint8_t *data, size_t len) {
    return i2c_master_transmit_receive(s_ds1307_dev, &reg_addr, 1, data, len, pdMS_TO_TICKS(1000));
}

/* ── RTC get / set / validate ────────────────────────────────── */

bool rtc_get_time(struct tm *out_tm) {
    uint8_t data[7];
    if (ds1307_read(0x00, data, 7) != ESP_OK) return false;
    bool clock_halted = (data[0] & 0x80) != 0;
    out_tm->tm_sec  = bcd2dec(data[0] & 0x7F);
    out_tm->tm_min  = bcd2dec(data[1] & 0x7F);
    out_tm->tm_hour = bcd2dec(data[2] & 0x3F);
    out_tm->tm_mday = bcd2dec(data[4] & 0x3F);
    out_tm->tm_mon  = bcd2dec(data[5] & 0x1F) - 1;
    out_tm->tm_year = bcd2dec(data[6]) + 100;
    return !clock_halted;
}

bool rtc_set_time(const struct tm *tm) {
    if (tm == NULL || !rtc_time_is_valid(tm)) {
        ESP_LOGW(TAG_RTC, "DS1307 set refused: invalid time %04d-%02d-%02d %02d:%02d:%02d",
                 tm ? tm->tm_year + 1900 : 0, tm ? tm->tm_mon + 1 : 0,
                 tm ? tm->tm_mday : 0, tm ? tm->tm_hour : 0,
                 tm ? tm->tm_min : 0, tm ? tm->tm_sec : 0);
        return false;
    }
    uint8_t data[7];
    data[0] = dec2bcd(tm->tm_sec) & 0x7F;
    data[1] = dec2bcd(tm->tm_min);
    data[2] = dec2bcd(tm->tm_hour) & 0x3F;
    data[3] = dec2bcd(1);
    data[4] = dec2bcd(tm->tm_mday);
    data[5] = dec2bcd(tm->tm_mon + 1);
    data[6] = dec2bcd(tm->tm_year - 100);
    uint8_t buf[8];
    buf[0] = 0x00; /* register address */
    memcpy(buf + 1, data, 7);
    esp_err_t ret = i2c_master_transmit(s_ds1307_dev, buf, sizeof(buf), pdMS_TO_TICKS(1000));
    if (ret == ESP_OK) {
        ESP_LOGI(TAG_RTC, "DS1307 set: %04d-%02d-%02d %02d:%02d:%02d",
                 tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday,
                 tm->tm_hour, tm->tm_min, tm->tm_sec);
    }
    return ret == ESP_OK;
}

bool rtc_time_is_valid(const struct tm *tm) {
    int year = tm->tm_year + 1900;
    if (year < RTC_MIN_VALID_YEAR || year > RTC_MAX_VALID_YEAR) return false;
    if (tm->tm_mon < 0 || tm->tm_mon > 11) return false;
    if (tm->tm_mday < 1 || tm->tm_mday > 31) return false;
    if (tm->tm_hour < 0 || tm->tm_hour > 23) return false;
    if (tm->tm_min < 0 || tm->tm_min > 59) return false;
    if (tm->tm_sec < 0 || tm->tm_sec > 59) return false;
    return true;
}

/* ── NVS time backup ─────────────────────────────────────────── */

static bool nvs_load_time(struct tm *out_tm) {
    nvs_handle_t h;
    if (nvs_open("time_backup", NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t valid = 0; int64_t timestamp = 0;
    esp_err_t e1 = nvs_get_u8(h, "valid", &valid);
    esp_err_t e2 = nvs_get_i64(h, "timestamp", &timestamp);
    nvs_close(h);
    if (e1 != ESP_OK || e2 != ESP_OK || valid != 1) return false;
    time_t ts = (time_t)timestamp;
    struct tm *tp = localtime(&ts);
    if (!tp || !rtc_time_is_valid(tp)) return false;
    *out_tm = *tp;
    return true;
}

static bool g_rtc_initialized = false;

/* ── NVS time save (public, called from lorawan gateway sync) ── */
void nvs_save_time(void) {
    /* Never replace a good backup with an unset (1970) clock. */
    if (!rtc_system_time_is_valid()) return;
    nvs_handle_t h;
    if (nvs_open("time_backup", NVS_READWRITE, &h) != ESP_OK) return;
    time_t now = time(NULL);
    nvs_set_i64(h, "timestamp", (int64_t)now);
    nvs_set_u8(h, "valid", 1);
    nvs_commit(h);
    nvs_close(h);
}

void rtc_init_from_backup(void) {
    if (g_rtc_initialized) return;
    setenv("TZ", "PKT-5", 1);
    tzset();
    struct tm rtc_tm = {0};
    bool time_set = false;
    bool read_ok = rtc_get_time(&rtc_tm);

    if (read_ok && rtc_time_is_valid(&rtc_tm)) {
        g_rtc_time_source = RTC_TIME_SOURCE_RTC_BACKUP;
        struct timeval tv = { .tv_sec = mktime(&rtc_tm) };
        settimeofday(&tv, NULL);
        time_set = true;
        ESP_LOGI(TAG_RTC, "Boot: time from DS1307: %04d-%02d-%02d %02d:%02d:%02d",
                 rtc_tm.tm_year+1900, rtc_tm.tm_mon+1, rtc_tm.tm_mday,
                 rtc_tm.tm_hour, rtc_tm.tm_min, rtc_tm.tm_sec);
    }
    if (!time_set) {
        struct tm nvs_tm = {0};
        if (nvs_load_time(&nvs_tm)) {
            g_rtc_time_source = RTC_TIME_SOURCE_RTC_BACKUP;
            struct timeval tv = { .tv_sec = mktime(&nvs_tm) };
            settimeofday(&tv, NULL);
            time_set = true;
            rtc_set_time(&nvs_tm);
            ESP_LOGI(TAG_RTC, "Boot: time from NVS backup");
        }
    }
    if (!time_set) {
        ESP_LOGW(TAG_RTC, "Boot: no valid time found, waiting for network");
    }
    g_rtc_initialized = true;
}

/* ── Schedule evaluation ─────────────────────────────────────── */

static uint8_t dow_to_bit(int wday) { return (uint8_t)(1u << (wday % 7)); }

static bool parse_hhmm(const char *s, uint16_t *out_min) {
    if (!s || !out_min) return false;
    int h = 0, m = 0;
    if (sscanf(s, "%d:%d", &h, &m) != 2) return false;
    if (h < 0 || h > 23 || m < 0 || m > 59) return false;
    *out_min = (uint16_t)(h * 60 + m);
    return true;
}

bool schedule_eval(const struct tm *now_tm) {
    if (!now_tm) return false;
    uint16_t minute = (uint16_t)(now_tm->tm_hour * 60 + now_tm->tm_min);
    uint8_t bit = dow_to_bit(now_tm->tm_wday);
    for (int i = 0; i < g_window_count; ++i) {
        if (!g_windows[i].enabled) continue;
        if ((g_windows[i].days_mask & bit) == 0) continue;
        uint16_t s = g_windows[i].start_min, e = g_windows[i].end_min;
        if (s <= e) { if (minute >= s && minute < e) return true; }
        else { if (minute >= s || minute < e) return true; }
    }
    return false;
}

/* ── Schedule JSON persistence ───────────────────────────────── */

bool schedule_from_json(const char *json) {
    if (!json) return false;
    cJSON *root = cJSON_Parse(json);
    if (!root) return false;
    cJSON *arr = cJSON_GetObjectItem(root, "relay_windows");
    if (!cJSON_IsArray(arr)) { cJSON_Delete(root); return false; }
    int count = cJSON_GetArraySize(arr);
    if (count > MAX_RELAY_WINDOWS) count = MAX_RELAY_WINDOWS;
    int written = 0;
    memset(g_windows, 0, sizeof(g_windows));
    for (int i = 0; i < count; ++i) {
        cJSON *it = cJSON_GetArrayItem(arr, i);
        if (!cJSON_IsObject(it)) continue;
        cJSON *days = cJSON_GetObjectItem(it, "days");
        cJSON *start = cJSON_GetObjectItem(it, "start");
        cJSON *end = cJSON_GetObjectItem(it, "end");
        cJSON *en = cJSON_GetObjectItem(it, "enabled");
        if (!cJSON_IsArray(days) || !cJSON_IsString(start) || !cJSON_IsString(end)) continue;
        relay_window_t w = {0};
        int dsz = cJSON_GetArraySize(days);
        for (int j = 0; j < dsz; ++j) {
            cJSON *dv = cJSON_GetArrayItem(days, j);
            if (cJSON_IsNumber(dv)) { int d = dv->valueint; if (d >= 0 && d <= 6) w.days_mask |= (1u << d); }
        }
        if (!parse_hhmm(start->valuestring, &w.start_min)) continue;
        if (!parse_hhmm(end->valuestring, &w.end_min)) continue;
        w.enabled = cJSON_IsBool(en) ? cJSON_IsTrue(en) : true;
        g_windows[written++] = w;
    }
    g_window_count = written;
    cJSON_Delete(root);
    return true;
}

void *schedule_to_json_obj(void) {
    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_CreateArray();
    cJSON_AddItemToObject(root, "relay_windows", arr);
    for (int i = 0; i < g_window_count; ++i) {
        cJSON *it = cJSON_CreateObject();
        cJSON *days = cJSON_CreateArray();
        for (int d = 0; d < 7; ++d)
            if (g_windows[i].days_mask & (1u << d)) cJSON_AddItemToArray(days, cJSON_CreateNumber(d));
        char s_buf[8], e_buf[8];
        snprintf(s_buf, sizeof(s_buf), "%02u:%02u", (unsigned)(g_windows[i].start_min / 60), (unsigned)(g_windows[i].start_min % 60));
        snprintf(e_buf, sizeof(e_buf), "%02u:%02u", (unsigned)(g_windows[i].end_min / 60), (unsigned)(g_windows[i].end_min % 60));
        cJSON_AddItemToObject(it, "days", days);
        cJSON_AddStringToObject(it, "start", s_buf);
        cJSON_AddStringToObject(it, "end", e_buf);
        cJSON_AddBoolToObject(it, "enabled", g_windows[i].enabled);
        cJSON_AddItemToArray(arr, it);
    }
    return root;
}

bool schedule_save_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("relay_cfg", NVS_READWRITE, &h) != ESP_OK) return false;
    cJSON *root = schedule_to_json_obj();
    char *str = cJSON_PrintUnformatted(root);
    bool ok = false;
    if (str) {
        if (nvs_set_str(h, "sched", str) == ESP_OK) { nvs_commit(h); ok = true; }
        cJSON_free(str);
    }
    cJSON_Delete(root);
    nvs_close(h);
    return ok;
}

bool schedule_load_nvs(void) {
    nvs_handle_t h;
    if (nvs_open("relay_cfg", NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = 0; bool ok = false;
    if (nvs_get_str(h, "sched", NULL, &len) == ESP_OK && len > 0) {
        char *buf = malloc(len);
        if (buf && nvs_get_str(h, "sched", buf, &len) == ESP_OK) ok = schedule_from_json(buf);
        free(buf);
    }
    nvs_close(h);
    return ok;
}

bool schedule_add_window_from_params(const void *params_cjson) {
    const cJSON *params = (const cJSON *)params_cjson;
    if (!cJSON_IsObject((cJSON*)params) || g_window_count >= MAX_RELAY_WINDOWS) return false;
    relay_window_t w = {0};
    const cJSON *days = cJSON_GetObjectItem(params, "days");
    const cJSON *start = cJSON_GetObjectItem(params, "start");
    const cJSON *dur = cJSON_GetObjectItem(params, "duration_min");
    const cJSON *en = cJSON_GetObjectItem(params, "enabled");
    if (!cJSON_IsArray(days) || !cJSON_IsString(start) || !cJSON_IsNumber(dur)) return false;
    for (int j = 0; j < cJSON_GetArraySize(days); ++j) {
        const cJSON *dv = cJSON_GetArrayItem(days, j);
        if (cJSON_IsNumber(dv)) { int d = dv->valueint; if (d >= 0 && d <= 6) w.days_mask |= (1u << d); }
    }
    if (!parse_hhmm(start->valuestring, &w.start_min)) return false;
    unsigned dm = (unsigned)dur->valueint;
    w.end_min = (uint16_t)((w.start_min + (dm % (24*60))) % (24*60));
    w.enabled = cJSON_IsBool(en) ? cJSON_IsTrue(en) : true;
    g_windows[g_window_count++] = w;
    schedule_save_nvs();
    return true;
}

/* ── Datetime string parsing ─────────────────────────────────── */

time_t parse_datetime_string(const char *datetime_str) {
    if (!datetime_str) return 0;
    struct tm tm = {0};
    int year, month, day, hour, min;
    if (sscanf(datetime_str, "%d-%d-%d %d:%d", &year, &month, &day, &hour, &min) == 5) {
        tm.tm_year = year - 1900; tm.tm_mon = month - 1; tm.tm_mday = day;
        tm.tm_hour = hour; tm.tm_min = min; tm.tm_sec = 0; tm.tm_isdst = -1;
        time_t timestamp = mktime(&tm);
        #define PKT_OFFSET_SECONDS (5 * 3600)
        timestamp += PKT_OFFSET_SECONDS;
        return timestamp;
    }
    return 0;
}

/* ── Datetime-based schedule system ──────────────────────────── */

bool parse_datetime_schedule_list(void *scheduleArray_cjson) {
    cJSON *scheduleArray = (cJSON *)scheduleArray_cjson;
    if (!cJSON_IsArray(scheduleArray)) return false;
    if (!g_schedule_mutex) g_schedule_mutex = xSemaphoreCreateMutex();
    if (xSemaphoreTake(g_schedule_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;

    int count = cJSON_GetArraySize(scheduleArray);
    if (count > MAX_DATETIME_SCHEDULES) count = MAX_DATETIME_SCHEDULES;
    memset(g_datetime_schedules, 0, sizeof(g_datetime_schedules));
    g_datetime_schedule_count = 0;

    for (int i = 0; i < count; i++) {
        cJSON *item = cJSON_GetArrayItem(scheduleArray, i);
        if (!cJSON_IsObject(item)) continue;
        cJSON *id = cJSON_GetObjectItem(item, "id");
        cJSON *name = cJSON_GetObjectItem(item, "name");
        cJSON *son = cJSON_GetObjectItem(item, "schedule_on");
        cJSON *soff = cJSON_GetObjectItem(item, "schedule_off");
        cJSON *status = cJSON_GetObjectItem(item, "status");
        if (!cJSON_IsNumber(id) || !cJSON_IsString(son) || !cJSON_IsString(soff) || !cJSON_IsBool(status)) continue;

        datetime_schedule_t *sc = &g_datetime_schedules[g_datetime_schedule_count];
        sc->id = id->valueint;
        if (cJSON_IsString(name)) strncpy(sc->name, name->valuestring, sizeof(sc->name) - 1);
        else snprintf(sc->name, sizeof(sc->name), "Schedule %d", sc->id);
        sc->schedule_on = parse_datetime_string(son->valuestring);
        sc->schedule_off = parse_datetime_string(soff->valuestring);
        sc->status = cJSON_IsTrue(status);
        sc->triggered_on = false;
        sc->triggered_off = false;
        if (sc->schedule_on > 0 && sc->schedule_off > 0) g_datetime_schedule_count++;
    }
    xSemaphoreGive(g_schedule_mutex);
    return true;
}

void check_datetime_schedules(void) {
    if (g_datetime_schedule_count == 0 || !g_schedule_mutex) return;
    if (xSemaphoreTake(g_schedule_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;

    time_t now = time(NULL);
    if (now < 1000000000) { xSemaphoreGive(g_schedule_mutex); return; }

    for (int i = 0; i < g_datetime_schedule_count; i++) {
        datetime_schedule_t *sc = &g_datetime_schedules[i];
        if (!sc->status) continue;

        /* ── MOTOR ON ── */
        if (!sc->triggered_on && now >= sc->schedule_on && now < sc->schedule_off) {
            if ((g_motor_state == MOTOR_STATE_RUNNING || g_motor_state == MOTOR_STATE_PAUSED) &&
                (g_schedule_active || g_remaining_time_sec > 0)) {
                sc->triggered_on = true; continue;
            }
            if (!is_voltage_within_limits()) continue;

            led_event_flash(0, 50, 0, 3000);
            g_led_idle_mode = LED_IDLE_BREATH_GREEN;

            motor_toggle_state = true;
            g_remote_intent_on  = true;
            lorawan_set_remote_pending(true);
            relay1_state = true;
            relay1_write(true);
            last_relay_activation_time = esp_timer_get_time() / 1000;
            extern void energy_tracking_start(void);
            energy_tracking_start();

            if (!relay1_timer) relay1_timer = xTimerCreate("r1s", pdMS_TO_TICKS(500), pdFALSE, NULL, relay1_timer_cb_fn);
            if (relay1_timer) { xTimerStop(relay1_timer, 0); xTimerChangePeriod(relay1_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay1_timer, 0); }

            g_motor_state = MOTOR_STATE_RUNNING;
            g_schedule_active = true;
            g_schedule_start_time = sc->schedule_on;
            g_schedule_end_time = sc->schedule_off;
            g_remaining_time_sec = (uint32_t)(sc->schedule_off - now);
            g_total_run_time_sec = 0;
            motor_save_to_nvs();

            char p[192];
            snprintf(p, sizeof(p), "{\"rwDevButton\":24,\"status_run\":true,\"schedule_active\":true,\"schedule_id\":%d}", sc->id);
            lorawan_queue_cmd_response_with_sends(p, 2);

            sc->triggered_on = true;
        }

        /* ── REMAINING TIME UPDATE ── */
        if (sc->triggered_on && !sc->triggered_off && g_schedule_active && g_motor_state == MOTOR_STATE_RUNNING) {
            g_remaining_time_sec = (g_schedule_end_time > now) ? (uint32_t)(g_schedule_end_time - now) : 0;
        }

        /* ── MOTOR OFF ── */
        if (sc->triggered_on && !sc->triggered_off && g_schedule_active &&
            g_motor_state == MOTOR_STATE_RUNNING && g_schedule_end_time > 0 && now >= g_schedule_end_time) {
            led_event_flash(50, 0, 0, 3000);
            g_led_idle_mode = LED_IDLE_OFF;

            motor_toggle_state = false;
            /* Only clear remote intent if no fresher Remote ON command is pending.
             * This prevents the schedule end from wiping g_remote_intent_on right
             * after the user pressed Remote ON (which happens to coincide with
             * the schedule ending), which would cause the subsequent CT rising
             * edge to be misclassified as Manual ON. */
            if (!g_pending_remote_on) {
                g_remote_intent_on = false;
            }
            /* Use lorawan_motor_schedule_stopped() instead of
             * lorawan_set_remote_pending(false) — the latter would clear
             * g_pending_remote_on_until_ms and race with a concurrent Remote ON. */
            lorawan_motor_schedule_stopped();
            relay2_state = true;
            relay2_write(true);
            extern void energy_tracking_stop(double *, int *);
            double ek = 0; int em = 0;
            energy_tracking_stop(&ek, &em);
            if (!relay2_timer) relay2_timer = xTimerCreate("r2s", pdMS_TO_TICKS(500), pdFALSE, NULL, relay2_timer_cb_fn);
            if (relay2_timer) { xTimerStop(relay2_timer, 0); xTimerChangePeriod(relay2_timer, pdMS_TO_TICKS(500), 0); xTimerStart(relay2_timer, 0); }

            char p[300];
            snprintf(p, sizeof(p),
                "{\"rwDevButton\":25,\"status_run\":false,\"schedule_active\":false,"
                "\"schedule_id\":%d,\"consumed_units\":%.6f,\"motor_run_time\":%d}", sc->id, ek, em);
            lorawan_queue_cmd_response_with_sends(p, 2);

            last_relay_activation_time = esp_timer_get_time() / 1000;
            unexpected_stop_detected = true;
            snprintf(last_stop_reason, sizeof(last_stop_reason), "Schedule_Stop");
            g_motor_state = MOTOR_STATE_IDLE;
            g_schedule_active = false;
            g_remaining_time_sec = 0;
            motor_save_to_nvs();
            sc->triggered_off = true;
        }
    }
    xSemaphoreGive(g_schedule_mutex);
}

/* ── RTC + relay task ────────────────────────────────────────── */

void rtc_relay_task(void *arg) {
    /* I2C already initialized in app_main boot POST */

    rtc_init_from_backup();

    gpio_reset_pin(RELAY_GPIO);
    gpio_set_level(RELAY_GPIO, 1);
    gpio_set_direction(RELAY_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(RELAY_GPIO, 1);
    relay_write(false);

    if (!schedule_load_nvs())
        ESP_LOGW(TAG_RTC, "No saved schedule");

    ESP_LOGI(TAG_RTC, "RTC + Relay schedule control started");

    bool last_state = false;
    struct tm now_tm = {0};

    for (;;) {
        if (!rtc_get_time(&now_tm)) { vTaskDelay(pdMS_TO_TICKS(2000)); continue; }

        bool desired = g_relay_override ? g_relay_override_state
                     : (g_relay_command_only ? false : schedule_eval(&now_tm));
        if (desired != last_state) {
            relay_write(desired);
            last_state = desired;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

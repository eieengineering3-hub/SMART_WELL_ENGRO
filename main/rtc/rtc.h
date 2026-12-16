/**
 * RTC module — DS1307 I2C, time management, relay/schedule task
 */
#pragma once

#include <stdbool.h>
#include <time.h>
#include "config.h"

/* DS1307 RTC read/write */
bool rtc_get_time(struct tm *out_tm);
bool rtc_set_time(const struct tm *tm);
bool rtc_time_is_valid(const struct tm *tm);
bool rtc_system_time_is_valid(void);  /* false until the clock has been set */
void rtc_init_from_backup(void);
bool rtc_i2c_init(void);

/* Schedule evaluation helpers */
bool schedule_eval(const struct tm *now_tm);
bool schedule_from_json(const char *json);
bool schedule_load_nvs(void);
bool schedule_save_nvs(void);
bool schedule_add_window_from_params(const void *params_cjson);
void *schedule_to_json_obj(void);

/* Datetime schedule system */
bool parse_datetime_schedule_list(void *scheduleArray_cjson);
void check_datetime_schedules(void);
time_t parse_datetime_string(const char *datetime_str);

/* NTP sync */
#if ENABLE_RTC_NTP_SYNC
void rtc_sync_from_ntp(void);
#endif

/* NVS time backup */
void nvs_save_time(void);

/* FreeRTOS tasks */
void rtc_relay_task(void *arg);

/* Schedule window state (shared) */
extern int g_window_count;

/* Datetime schedule system globals */
extern datetime_schedule_t g_datetime_schedules[MAX_DATETIME_SCHEDULES];
extern int g_datetime_schedule_count;
extern SemaphoreHandle_t g_schedule_mutex;

/* RTC time source tracking */
extern rtc_time_source_t g_rtc_time_source;

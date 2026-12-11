/**
 * Motor control module — schedule-based motor control with NVS persistence
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

/* Motor state (shared with other modules) */
extern motor_state_t g_motor_state;
extern bool g_motor_is_on;
extern bool g_schedule_active;
extern uint32_t g_remaining_time_sec;
extern uint32_t g_total_run_time_sec;
extern int64_t g_schedule_end_time;
extern int64_t g_schedule_start_time;

/* Motor lifecycle */
void motor_control_init(void);
void motor_update_timers(void);
void motor_check_current(float currentB, float currentC);

/* Schedule RPC */
bool motor_handle_schedule_rpc(int64_t start_time, uint32_t duration_sec);
void motor_cancel_schedule(void);
void motor_cancel_active_schedule(void);
bool motor_prepare_for_system_reset(bool *was_on);
bool motor_has_pending_system_reset(void);
void motor_mark_system_reset_acknowledged(bool acknowledged);
bool motor_complete_system_reset_recovery(bool safety_checks_passed);

/* Legacy compatibility */
void motor_start_auto_timer(uint32_t duration_sec);
void motor_stop_auto_timer(void);

/* NVS persistence */
void motor_save_to_nvs(void);

/* Telemetry */
int  motor_get_telemetry_json(char *buf, size_t buf_size);
const char *motor_state_to_string(motor_state_t state);
void format_seconds_to_hhmmss(uint32_t seconds, char *buf, size_t buf_size);

/* Motor timer task (FreeRTOS) */
void motor_timer_task(void *arg);

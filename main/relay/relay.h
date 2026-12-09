/**
 * Relay & Buzzer module — Relay1 (GPIO21), Relay2 (GPIO10), Buzzer (GPIO9)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

/* Relay write functions */
void relay1_write(bool on);
void relay2_write(bool on);
void relay_write(bool on);

/* Buzzer */
void buzzer_beep(uint32_t duration_ms);
void buzzer_rpc_notify(void);

/* Relay scheduling helpers */
void relay_start_override_ms(uint32_t ms);

/* Timer callbacks (used by motor module) */
void relay1_timer_cb_fn(TimerHandle_t xTimer);
void relay2_timer_cb_fn(TimerHandle_t xTimer);
void relay_override_timer_cb_fn(TimerHandle_t xTimer);

/* Publish relay2 status via LoRaWAN */
void publish_relay2_status(bool state);

/* Relay state (shared with other modules) */
extern bool relay1_state;
extern bool relay2_state;
extern void *relay1_timer;
extern void *relay2_timer;

/* Override / command-only mode */
extern bool g_relay_override;
extern bool g_relay_override_state;
extern bool g_relay_command_only;

/* Motor / load detection state */
extern bool unexpected_stop_detected;
extern bool unauthorized_load_detected;
extern int64_t last_relay_activation_time;
extern char last_stop_reason[64];

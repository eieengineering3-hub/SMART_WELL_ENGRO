/**
 * Relay & Buzzer module implementation
 */
#include "relay.h"
#include "config.h"
#include "led/led.h"
#include "lorawan/lorawan.h"
#include "energy/energy.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_timer.h"

/* Module state */
bool relay1_state = false;
bool relay2_state = false;
void *relay1_timer = NULL;
void *relay2_timer = NULL;

/* Override / command-only mode */
bool g_relay_override = false;
bool g_relay_override_state = false;
bool g_relay_command_only = false;

/* Motor / load detection */
bool unexpected_stop_detected = false;
bool unauthorized_load_detected = false;
int64_t last_relay_activation_time = 0;
char last_stop_reason[64] = "";

static TimerHandle_t relay_override_timer_h = NULL;
static TimerHandle_t buzzer_timer = NULL;
static bool buzzer_active = false;

/* ── Relay write ─────────────────────────────────────────────── */

void relay1_write(bool on)
{
    int level = on ? (RELAY_ACTIVE_HIGH ? 1 : 0) : (RELAY_ACTIVE_HIGH ? 0 : 1);
    gpio_set_level(RELAY_GPIO, level);
    simple_led_set(on);
    ESP_LOGI("RELAY1", "Relay1 (GPIO%d) %s [Level=%d]", RELAY_GPIO, on ? "ON" : "OFF", level);
}

void relay2_write(bool on)
{
    int level = on ? (RELAY_ACTIVE_HIGH ? 1 : 0) : (RELAY_ACTIVE_HIGH ? 0 : 1);
    gpio_set_level(RELAY2_GPIO, level);
    ESP_LOGI("RELAY2", "Relay2 (GPIO%d) %s [Level=%d]", RELAY2_GPIO, on ? "ON" : "OFF", level);
}

void relay_write(bool on)
{
    relay1_write(on);
}

/* ── Publish relay2 status via LoRaWAN ───────────────────────── */

void publish_relay2_status(bool state)
{
    if (!lorawan_ready) {
        ESP_LOGW("RELAY2", "LoRaWAN not ready, cannot publish relay2 status");
        return;
    }
    bool elec = (atm_voltage_a > PHASE_VOLTAGE_THRESHOLD) ||
                (atm_voltage_b > PHASE_VOLTAGE_THRESHOLD) ||
                (atm_voltage_c > PHASE_VOLTAGE_THRESHOLD);
    char payload[128];
    snprintf(payload, sizeof(payload),
        "{\"status_run\":%s,\"electricity\":%s,\"active\":\"true\"}",
        state ? "true" : "false", elec ? "true" : "false");
    lorawan_queue_cmd_response_with_sends(payload, 2);
    ESP_LOGI("RELAY2", "Queued relay2 status via LoRaWAN: %s", state ? "ON" : "OFF");
}

/* ── Timer callbacks ─────────────────────────────────────────── */

void relay1_timer_cb_fn(TimerHandle_t xTimer)
{
    (void)xTimer;
    relay1_state = false;
    int level = RELAY_ACTIVE_HIGH ? 0 : 1;
    gpio_set_level(RELAY_GPIO, level);
}

void relay2_timer_cb_fn(TimerHandle_t xTimer)
{
    (void)xTimer;
    relay2_state = false;
    int level = RELAY_ACTIVE_HIGH ? 0 : 1;
    gpio_set_level(RELAY2_GPIO, level);
}

void relay_override_timer_cb_fn(TimerHandle_t xTimer)
{
    (void)xTimer;
    g_relay_override = false;
    ESP_LOGI("RELAY", "Override expired -> back to schedule");
}

/* ── Override helpers ─────────────────────────────────────────── */

void relay_start_override_ms(uint32_t ms)
{
    if (!relay_override_timer_h) {
        relay_override_timer_h = xTimerCreate("ovr", pdMS_TO_TICKS(1000), pdFALSE, NULL, relay_override_timer_cb_fn);
        if (!relay_override_timer_h) {
            ESP_LOGE("RELAY", "Failed to create override timer");
            return;
        }
    }
    g_relay_override = true;
    g_relay_override_state = true;
    relay_write(true);
    xTimerStop(relay_override_timer_h, 0);
    xTimerChangePeriod(relay_override_timer_h, pdMS_TO_TICKS(ms), 0);
    xTimerStart(relay_override_timer_h, 0);
    ESP_LOGI("RELAY", "Override: Relay ON for %lu ms", (unsigned long)ms);
}

/* ── Buzzer ──────────────────────────────────────────────────── */

static void buzzer_timer_cb(TimerHandle_t xTimer)
{
    gpio_set_level(BUZZER_GPIO, 0);
    buzzer_active = false;
}

void buzzer_beep(uint32_t duration_ms)
{
    if (!buzzer_timer) {
        buzzer_timer = xTimerCreate("buzzer", pdMS_TO_TICKS(200), pdFALSE, NULL, buzzer_timer_cb);
    }
    if (buzzer_timer) {
        xTimerStop(buzzer_timer, 0);
        gpio_set_level(BUZZER_GPIO, 1);
        buzzer_active = true;
        xTimerChangePeriod(buzzer_timer, pdMS_TO_TICKS(duration_ms), 0);
        xTimerStart(buzzer_timer, 0);
    }
}

void buzzer_rpc_notify(void)
{
    buzzer_beep(150);
}

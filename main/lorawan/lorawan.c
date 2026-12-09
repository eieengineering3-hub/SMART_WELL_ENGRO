/**
 * LoRaWAN OTAA/ABP module — SX1262 E22-900M30S, AS923, Class C.
 *
 * Contains:  OTAA/ABP credentials, MAC callbacks,
 *            McpsIndication downlink command handler (Port 1 + Port 2),
 *            MlmeConfirm (gateway time sync via DeviceTimeReq),
 *            send_uplink / publish_telemetry helpers,
 *            lorawan_task main loop (IRQ polling, ACK queue drain, periodic uplink),
 *            Frame-counter NVS persistence,
 *            CMD response ring-buffer queue.
 */
#include "lorawan.h"
#include "config.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "rtc/rtc.h"
#include "energy/energy.h"
#include "led/led.h"
#include "atm90e32/ATM90E32.h"
#include "drivers/spi_diag.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>
#include <sys/time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "nvs.h"

/* LoRaWAN Stack */
#include "board.h"
#include "board-config.h"
#include "LoRaMac.h"
#include "LoRaMacCrypto.h"
#include "Region.h"
#include "Commissioning.h"
#include "radio.h"

static const char *TAG_LORA = "LoRaWAN";
#define TAG_DOWNLINK "LORA_DL"

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
#define DOWNLINK_LOGI(...) ESP_LOGI(TAG_DOWNLINK, __VA_ARGS__)
#define DOWNLINK_LOGW(...) ESP_LOGW(TAG_DOWNLINK, __VA_ARGS__)
#define DOWNLINK_LOGE(...) ESP_LOGE(TAG_DOWNLINK, __VA_ARGS__)
#else
#define DOWNLINK_LOGI(...) do {} while (0)
#define DOWNLINK_LOGW(...) do {} while (0)
#define DOWNLINK_LOGE(...) do {} while (0)
#endif

/* ══════════════════════════════════════════════════════════════
 *  OTAA / ABP CREDENTIALS
 * ══════════════════════════════════════════════════════════════ */
#define LORAWAN_USE_OTAA 1

static uint32_t LoRaDevAddr = 0x00718BD6;

static uint8_t LoRaNwkSKey[] = {
    0xfb,0x56,0xfd,0xcd,0x4f,0xed,0x0d,0x7f,
    0x93,0x2d,0x79,0x3a,0x74,0x01,0xbc,0xdb
};

static uint8_t LoRaAppSKey[] = {
    0x53,0xdb,0xa1,0x7c,0x70,0x6b,0x80,0x52,
    0x84,0x31,0x2f,0xee,0x1d,0xb1,0x34,0x00
};

static uint8_t LoRaDevEui[] = {
    0x8a,0xd7,0x9a,0xf0,0x72,0x54,0xc6,0xc6
};

#if LORAWAN_USE_OTAA
static uint8_t LoRaJoinEui[] = {0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x05, 0xB1, 0x23};
static uint8_t LoRaAppKey[] = {
    0xd6, 0x3b, 0x80, 0x83, 0x6e, 0x99, 0x81, 0xd3,
    0xb9, 0xb6, 0x09, 0x67, 0xca, 0x1d, 0xd4, 0x2d
};
#endif
/* ══════════════════════════════════════════════════════════════
 *  APPLICATION STATE
 * ══════════════════════════════════════════════════════════════ */

static LoRaWANState_t LoRaWANAppState = LORAWAN_STATE_IDLE;
static uint8_t  LoRaWANDataBuffer[LORAWAN_MAX_PAYLOAD_SIZE];
uint32_t LoRaWANUplinkCounter   = 0;
static uint32_t LoRaWANDownlinkCounter = 0;
static uint32_t LoRaWANLastUplinkTime  = 0;
static volatile bool LoRaWANMacProcessPending = false;
static volatile bool LoRaWANTxInProgress      = false;
volatile bool lorawan_ready = false;
static uint32_t lorawan_next_join_attempt_ms = 0;

/* ══════════════════════════════════════════════════════════════
 *  COMMAND-RESPONSE RING BUFFER
 * ══════════════════════════════════════════════════════════════ */

static lorawan_cmd_response_entry_t lorawan_cmd_response_queue[LORAWAN_CMD_RESPONSE_QUEUE_SIZE];
static volatile uint8_t lorawan_cmd_queue_head  = 0;
static volatile uint8_t lorawan_cmd_queue_tail  = 0;
static volatile uint8_t lorawan_cmd_queue_count = 0;
static uint32_t lorawan_cmd_response_queued_time     = 0;
static uint32_t lorawan_cmd_response_last_retry_time = 0;
static uint8_t  lorawan_cmd_response_retry_count     = 0;

static uint32_t lorawan_tx_start_time = 0;

volatile bool motor_toggle_state = false;
volatile bool g_remote_intent_on = false;
bool g_maintenance_mode = false;
int64_t g_remote_cmd_lock_until_ms = 0;
int64_t g_manual_detect_guard_until_ms = 0;  /* kept for legacy compat — no longer used */
bool    g_pending_remote_on  = false;  /* remote ON sent, waiting for CT rising-edge confirm  */
bool    g_pending_remote_off = false;  /* remote OFF sent, waiting for CT falling-edge confirm */
int64_t g_pending_remote_deadline_ms = 0;

/* Absolute timestamp (ms) until which a remote ON is still pending.
 * Set only by lorawan_set_remote_pending(true). Unlike g_pending_remote_on
 * this is NOT cleared by lorawan_set_remote_pending(false) so schedule
 * completions cannot race with a fresh Remote ON command and erase the
 * pending state before the CT rising edge is detected. */
int64_t g_pending_remote_on_until_ms = 0;

/* Set the pending remote state after any remote motor command.
 * Explicit OFF commands clear g_pending_remote_on_until_ms (user changed
 * their mind).  Schedule completions must NOT call this — use
 * lorawan_motor_schedule_stopped() instead. */
void lorawan_set_remote_pending(bool motor_on) {
    int64_t now = esp_timer_get_time()/1000;
    if (motor_on) {
        g_pending_remote_on  = true;
        g_pending_remote_off = false;
        g_pending_remote_on_until_ms = now + REMOTE_CT_CONFIRM_TIMEOUT_MS;
    } else {
        g_pending_remote_off = true;
        g_pending_remote_on  = false;
        g_pending_remote_on_until_ms = 0;  /* explicit OFF cancels the ON window */
        /* Remote OFF received → reflect the stopped motor in telemetry immediately.
         * status_run in the periodic payload is (g_motor_is_on || motor_toggle_state);
         * motor_toggle_state is already cleared by the caller, but g_motor_is_on is
         * only refreshed by the 40 s current re-read, so without this the motor could
         * keep reporting as running for up to a full cycle after OFF. */
        g_motor_is_on = false;
    }
    g_pending_remote_deadline_ms = now + REMOTE_CT_CONFIRM_TIMEOUT_MS;
}

/* Called by schedule completion code when the motor timer runs out naturally.
 * Sets the pending-OFF flag for CT falling-edge confirmation WITHOUT clearing
 * g_pending_remote_on or g_pending_remote_on_until_ms.  This prevents a race
 * where a schedule end fires within the same second as a fresh Remote ON
 * command and wipes the pending state, causing the subsequent CT rising edge
 * to be misclassified as a Manual ON event. */
void lorawan_motor_schedule_stopped(void) {
    int64_t now = esp_timer_get_time()/1000;
    g_pending_remote_off = true;
    /* g_pending_remote_on / g_pending_remote_on_until_ms intentionally NOT touched */
    g_pending_remote_deadline_ms = now + REMOTE_CT_CONFIRM_TIMEOUT_MS;
}

/* LED step variable (kept for compatibility, no longer drives animation) */
volatile uint8_t lora_led_step = 0;

/* ── External refs ─────────────────────────────────────────── */
extern int g_window_count;
extern ATM90E32 eic;

/* ANSI color codes for serial log highlighting */
#define LOG_UL  "\033[1;36m"   /* cyan bold   — uplink   */
#define LOG_DL  "\033[1;35m"   /* magenta bold — downlink */
#define LOG_RST "\033[0m"

/* Returns true if at least one phase has live voltage (>50 V).
 * Used to set electricity field in command-response uplinks dynamically
 * so we never report electricity:true when all phases are dead. */
static inline bool elec_present(void) {
    return (atm_voltage_a > 50.0f || atm_voltage_b > 50.0f || atm_voltage_c > 50.0f);
}

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
static const char *lorawan_downlink_command_name(uint8_t cmd) {
    switch (cmd) {
    case 0x01: return "setRelay";
    case 0x02: return "setRelay2";
    case 0x03: return "clearOverride";
    case 0x04: return "rpcCommand";
    case 0x05: return "runFor";
    case 0x06: return "stopMotor";
    case 0x07: return "toggleMotor";
    case 0x08: return "scheduleMotor";
    case 0x09: return "getMotorStatus";
    case 0x0A: return "motorOn";
    case 0x0B: return "motorOff";
    case 0x0E: return "addSchedule";
    case 0x0F: return "clearAllSchedules";
    case 0x10: return "listSchedules";
    case 0x31: return "relay1PulseOn";
    case 0x32: return "relay2PulseOn";
    case 0x33: return "maintenanceStarted";
    case 0x34: return "maintenanceCompleted";
    default: return "unknown";
    }
}

static void lorawan_log_raw_downlink(const uint8_t *buffer, uint8_t size) {
    char hex[3 * UINT8_MAX + 1];
    for (uint8_t i = 0; i < size; i++) {
        size_t offset = (size_t)i * 3;
        snprintf(hex + offset, sizeof(hex) - offset, "%02X%s",
                 buffer[i], (i + 1 < size) ? " " : "");
    }
    if (size == 0) hex[0] = '\0';
    DOWNLINK_LOGI("DOWNLINK RAW (%u bytes): %s", size, hex);
}

static void lorawan_log_decoded_downlink(uint8_t port, const uint8_t *buffer, uint8_t size) {
    if (port == 1 && size > 0) {
        uint8_t cmd = buffer[0];
        if ((cmd == 0x01 || cmd == 0x02) && size >= 2) {
            DOWNLINK_LOGI("DOWNLINK DECODED: %s (0x%02X), state=%s",
                     lorawan_downlink_command_name(cmd), cmd, buffer[1] ? "ON" : "OFF");
        } else if (cmd == 0x07) {
            DOWNLINK_LOGI("DOWNLINK DECODED: %s (0x%02X), requested_state=%s",
                     lorawan_downlink_command_name(cmd), cmd,
                     motor_toggle_state ? "OFF" : "ON");
        } else if (cmd == 0x04) {
            uint32_t seconds = 0;
            if (size >= 5)      seconds = ((uint32_t)buffer[1] << 24) | ((uint32_t)buffer[2] << 16) | ((uint32_t)buffer[3] << 8) | buffer[4];
            else if (size >= 3) seconds = ((uint32_t)buffer[1] << 8) | buffer[2];
            else if (size >= 2) seconds = buffer[1];
            DOWNLINK_LOGI("DOWNLINK DECODED: rpcCommand motor_timer=%lu seconds",
                     (unsigned long)seconds);
        } else if (cmd == 0x05 && size >= 3) {
            uint32_t minutes = ((uint32_t)buffer[1] << 8) | buffer[2];
            uint32_t seconds = (size >= 4) ? buffer[3] : 0;
            DOWNLINK_LOGI("DOWNLINK DECODED: runFor minutes=%lu seconds=%lu",
                     (unsigned long)minutes, (unsigned long)seconds);
        } else if (cmd == 0x08 && size >= 9) {
            uint32_t start = ((uint32_t)buffer[1] << 24) | ((uint32_t)buffer[2] << 16) |
                             ((uint32_t)buffer[3] << 8) | buffer[4];
            uint32_t duration = ((uint32_t)buffer[5] << 24) | ((uint32_t)buffer[6] << 16) |
                                ((uint32_t)buffer[7] << 8) | buffer[8];
            DOWNLINK_LOGI("DOWNLINK DECODED: scheduleMotor start=%lu duration=%lu seconds",
                     (unsigned long)start, (unsigned long)duration);
        } else {
            DOWNLINK_LOGI("DOWNLINK DECODED: port=%u command=%s (0x%02X), %u bytes",
                     port, lorawan_downlink_command_name(cmd), cmd, size);
        }
    } else if (port == 2 && size >= 2) {
        DOWNLINK_LOGI("DOWNLINK DECODED: port=2 relay1=%s relay2=%s",
                 buffer[0] ? "ON" : "OFF", buffer[1] ? "ON" : "OFF");
    } else if (port == 2 && size == 1) {
        DOWNLINK_LOGI("DOWNLINK DECODED: port=2 single-byte relay2=%s",
                 buffer[0] ? "ON" : "OFF");
    } else {
        DOWNLINK_LOGI("DOWNLINK DECODED: port=%u, %u bytes (unsupported or incomplete command)",
                 port, size);
    }
}
#endif

/* Gateway time-sync tracking */
#define LORAWAN_TIME_SYNC_INTERVAL_SEC   (24*60*60)
#define LORAWAN_TIME_SYNC_MAX_RETRIES    10
static int64_t  g_last_gateway_time_sync_epoch   = 0;
static bool     g_gateway_time_sync_requested     = false;
static bool     g_gateway_time_first_sync_done    = false;
static uint8_t  g_time_sync_retry_count           = 0;

/* ══════════════════════════════════════════════════════════════
 *  QUEUE COMMAND RESPONSE  (public API)
 * ══════════════════════════════════════════════════════════════ */

static void lorawan_queue_cmd_response_internal(const char *json, uint8_t sends, bool priority) {
    if (sends == 0) sends = 1;
    if (sends > LORAWAN_ACK_SENDS_PER_ENTRY) sends = LORAWAN_ACK_SENDS_PER_ENTRY;

    if (lorawan_cmd_queue_count >= LORAWAN_CMD_RESPONSE_QUEUE_SIZE) {
        DOWNLINK_LOGE("ACK QUEUE FULL (%d/%d) — dropping %s",
                      lorawan_cmd_queue_count, LORAWAN_CMD_RESPONSE_QUEUE_SIZE,
                      priority ? "newest" : "oldest");
        if (priority) {
            lorawan_cmd_queue_head = (lorawan_cmd_queue_head + LORAWAN_CMD_RESPONSE_QUEUE_SIZE - 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
        } else {
            lorawan_cmd_queue_tail = (lorawan_cmd_queue_tail + 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
        }
        lorawan_cmd_queue_count--;
    }
    size_t len = strlen(json);
    if (len > LORAWAN_MAX_CMD_RESPONSE) len = LORAWAN_MAX_CMD_RESPONSE;

    uint8_t slot;
    if (priority) {
        lorawan_cmd_queue_tail = (lorawan_cmd_queue_tail + LORAWAN_CMD_RESPONSE_QUEUE_SIZE - 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
        slot = lorawan_cmd_queue_tail;
    } else {
        slot = lorawan_cmd_queue_head;
    }

    lorawan_cmd_response_entry_t *e = &lorawan_cmd_response_queue[slot];
    memcpy(e->buf, json, len);
    e->len = (uint8_t)len;
    e->sends_remaining = sends;
    e->is_priority = priority;

    if (!priority) {
        lorawan_cmd_queue_head = (lorawan_cmd_queue_head + 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
    }
    lorawan_cmd_queue_count++;

    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (lorawan_cmd_queue_count == 1) {
        lorawan_cmd_response_queued_time = now_ms;
        lorawan_cmd_response_last_retry_time = 0;
        lorawan_cmd_response_retry_count = 0;
    } else if (priority) {
        /* Make the new front entry immediately eligible once the current TX clears. */
        lorawan_cmd_response_queued_time = now_ms - LORAWAN_CMD_RESPONSE_DELAY_MS;
        lorawan_cmd_response_last_retry_time = 0;
        lorawan_cmd_response_retry_count = 0;
    }
    DOWNLINK_LOGW(LOG_UL "⬆ LoRaWAN RESPONSE queued (%sACK, %d bytes, queue %d/%d): %.*s" LOG_RST,
                  priority ? "PRIORITY " : "",
                  (int)len, lorawan_cmd_queue_count, LORAWAN_CMD_RESPONSE_QUEUE_SIZE, (int)len, json);

    /* Guarantee fresh regular telemetry uplinks follow EVERY acknowledgment,
     * so the dashboard always receives updated sensor data right after any ACK
     * — manual on/off, remote on/off, faults, schedules, maintenance, etc.
     * The telemetry is repeated the SAME number of times the ACK is sent, so a
     * twice-sent acknowledgment is followed by two regular telemetry frames. */
    lorawan_force_immediate_telemetry_n(sends);
}

void lorawan_queue_cmd_response_with_sends(const char *json, uint8_t sends) {
    lorawan_queue_cmd_response_internal(json, sends, false);
}

void lorawan_queue_priority_cmd_response_with_sends(const char *json, uint8_t sends) {
    lorawan_queue_cmd_response_internal(json, sends, true);
}

void lorawan_queue_cmd_response(const char *json) {
    lorawan_queue_cmd_response_with_sends(json, 1);
}

/* ─── Immediate-telemetry repeat counter ──────────────────────
 * Set by lorawan_force_immediate_telemetry_n(); decremented each
 * time a periodic uplink fires.  While > 0 the uplink timer is
 * reset to 0 after every send so the next one fires immediately. */
static uint8_t g_immediate_telemetry_pending = 0;

/* Reset the periodic uplink timer so the binary telemetry fires immediately
 * after the ACK queue drains.  Idempotent — safe to call multiple times. */
void lorawan_force_immediate_telemetry(void) {
    LoRaWANLastUplinkTime = 0;
    if (g_immediate_telemetry_pending < 1) g_immediate_telemetry_pending = 1;
}

/* Queue N rapid telemetry uplinks to fire back-to-back once the ACK queue
 * is empty.  Resets the uplink timer after each successful send until the
 * counter reaches zero, then resumes normal periodic scheduling. */
void lorawan_force_immediate_telemetry_n(uint8_t count) {
    if (count == 0) return;
    g_immediate_telemetry_pending = count;
    LoRaWANLastUplinkTime = 0;
}

/* ══════════════════════════════════════════════════════════════
 *  NVS FRAME COUNTER PERSISTENCE
 * ══════════════════════════════════════════════════════════════ */

#if !LORAWAN_USE_OTAA
static uint32_t lorawan_load_frame_counter(const char *key, uint32_t default_value) {
    nvs_handle_t h;
    uint32_t val = default_value;
    esp_err_t err = nvs_open(LORAWAN_NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return default_value;
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open frame-counter NVS: %d", (int)err);
        return default_value;
    }

    err = nvs_get_u32(h, key, &val);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return default_value;
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to load frame counter '%s': %d", key, (int)err);
        return default_value;
    }
    return val;
}

static void lorawan_save_frame_counter(const char *key, uint32_t value) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(LORAWAN_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open frame-counter NVS: %d", (int)err);
        return;
    }
    err = nvs_set_u32(h, key, value);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK)
        ESP_LOGE(TAG_LORA, "Failed to save frame counter '%s': %d", key, (int)err);
}
#endif

#if LORAWAN_USE_OTAA
#define LORAWAN_NVS_DEV_NONCE                    "dev_nonce"
/* ChirpStack has already reported DevNonce 1 as used for this device. */
#define LORAWAN_DEV_NONCE_LAST_USED_INITIAL      1U

static const char* lorawan_status_to_string(LoRaMacStatus_t s);

static bool lorawan_reserve_dev_nonce(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open DevNonce NVS: %d", (int)err);
        return false;
    }

    uint16_t last_used = LORAWAN_DEV_NONCE_LAST_USED_INITIAL;
    err = nvs_get_u16(handle, LORAWAN_NVS_DEV_NONCE, &last_used);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        last_used = LORAWAN_DEV_NONCE_LAST_USED_INITIAL;
    } else if (err != ESP_OK) {
        nvs_close(handle);
        ESP_LOGE(TAG_LORA, "Failed to read DevNonce from NVS: %d", (int)err);
        return false;
    }

    if (last_used == UINT16_MAX) {
        nvs_close(handle);
        ESP_LOGE(TAG_LORA, "DevNonce exhausted; device must be reprovisioned");
        return false;
    }

    uint16_t reserved = (uint16_t)(last_used + 1U);
    err = nvs_set_u16(handle, LORAWAN_NVS_DEV_NONCE, reserved);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to reserve DevNonce in NVS: %d", (int)err);
        return false;
    }

    MibRequestConfirm_t mib = {0};
    mib.Type = MIB_NVM_CTXS;
    LoRaMacStatus_t status = LoRaMacMibGetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK || mib.Param.Contexts == NULL) {
        ESP_LOGE(TAG_LORA, "Failed to access LoRaMAC DevNonce context: %s",
                 lorawan_status_to_string(status));
        return false;
    }

    /* The MAC increments this value while constructing the next Join Request. */
    mib.Param.Contexts->Crypto.DevNonce = last_used;
    ESP_LOGI(TAG_LORA, "Reserved OTAA DevNonce %u", (unsigned int)reserved);
    return true;
}
#endif

/* ══════════════════════════════════════════════════════════════
 *  UTILITY
 * ══════════════════════════════════════════════════════════════ */

static uint32_t lorawan_get_current_time_ms(void) {
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static const char* lorawan_status_to_string(LoRaMacStatus_t s) {
    switch (s) {
        case LORAMAC_STATUS_OK:                     return "OK";
        case LORAMAC_STATUS_BUSY:                   return "BUSY";
        case LORAMAC_STATUS_SERVICE_UNKNOWN:         return "SERVICE_UNKNOWN";
        case LORAMAC_STATUS_PARAMETER_INVALID:       return "PARAMETER_INVALID";
        case LORAMAC_STATUS_FREQUENCY_INVALID:       return "FREQUENCY_INVALID";
        case LORAMAC_STATUS_DATARATE_INVALID:        return "DATARATE_INVALID";
        case LORAMAC_STATUS_FREQ_AND_DR_INVALID:     return "FREQ_AND_DR_INVALID";
        case LORAMAC_STATUS_NO_NETWORK_JOINED:       return "NO_NETWORK_JOINED";
        case LORAMAC_STATUS_LENGTH_ERROR:            return "LENGTH_ERROR";
        case LORAMAC_STATUS_REGION_NOT_SUPPORTED:    return "REGION_NOT_SUPPORTED";
        case LORAMAC_STATUS_SKIPPED_APP_DATA:        return "SKIPPED_APP_DATA";
        case LORAMAC_STATUS_DUTYCYCLE_RESTRICTED:    return "DUTYCYCLE_RESTRICTED";
        case LORAMAC_STATUS_NO_CHANNEL_FOUND:        return "NO_CHANNEL_FOUND";
        case LORAMAC_STATUS_NO_FREE_CHANNEL_FOUND:   return "NO_FREE_CHANNEL_FOUND";
        default: return "UNKNOWN";
    }
}

static const char* lorawan_event_status_to_string(LoRaMacEventInfoStatus_t status) {
    switch (status) {
        case LORAMAC_EVENT_INFO_STATUS_OK:                    return "OK";
        case LORAMAC_EVENT_INFO_STATUS_ERROR:                 return "ERROR";
        case LORAMAC_EVENT_INFO_STATUS_TX_TIMEOUT:            return "TX_TIMEOUT";
        case LORAMAC_EVENT_INFO_STATUS_RX1_TIMEOUT:            return "RX1_TIMEOUT";
        case LORAMAC_EVENT_INFO_STATUS_RX2_TIMEOUT:            return "RX2_TIMEOUT";
        case LORAMAC_EVENT_INFO_STATUS_RX1_ERROR:              return "RX1_ERROR";
        case LORAMAC_EVENT_INFO_STATUS_RX2_ERROR:              return "RX2_ERROR";
        case LORAMAC_EVENT_INFO_STATUS_JOIN_FAIL:              return "JOIN_FAIL";
        case LORAMAC_EVENT_INFO_STATUS_DOWNLINK_REPEATED:      return "DOWNLINK_REPEATED";
        case LORAMAC_EVENT_INFO_STATUS_TX_DR_PAYLOAD_SIZE_ERROR: return "TX_DR_PAYLOAD_SIZE_ERROR";
        case LORAMAC_EVENT_INFO_STATUS_ADDRESS_FAIL:           return "ADDRESS_FAIL";
        case LORAMAC_EVENT_INFO_STATUS_MIC_FAIL:               return "MIC_FAIL";
        case LORAMAC_EVENT_INFO_STATUS_MULTICAST_FAIL:         return "MULTICAST_FAIL";
        case LORAMAC_EVENT_INFO_STATUS_BEACON_LOCKED:          return "BEACON_LOCKED";
        case LORAMAC_EVENT_INFO_STATUS_BEACON_LOST:            return "BEACON_LOST";
        case LORAMAC_EVENT_INFO_STATUS_BEACON_NOT_FOUND:       return "BEACON_NOT_FOUND";
        default:                                               return "UNKNOWN";
    }
}

/* ══════════════════════════════════════════════════════════════
 *  MAC CALLBACKS
 * ══════════════════════════════════════════════════════════════ */

static void LoRaWAN_OnMacProcessNotify(void) { LoRaWANMacProcessPending = true; }

/* ── McpsConfirm (TX complete) ─────────────────────────────── */
static void LoRaWAN_McpsConfirm(McpsConfirm_t *c) {
    LoRaWANTxInProgress = false;

    /* Green flash = TX confirmed OK */
    led_event_flash(0, 50, 0, 500);

    ESP_LOGI(TAG_LORA, "McpsConfirm: Status=%d DR=%d Ack=%d", c->Status, c->Datarate, c->AckReceived);

    LoRaWANUplinkCounter = c->UpLinkCounter + 1;
#if !LORAWAN_USE_OTAA
    lorawan_save_frame_counter(LORAWAN_NVS_FCNT_UP, LoRaWANUplinkCounter);
#endif
    LoRaWANAppState = LORAWAN_STATE_IDLE;
}

/* ── McpsIndication (downlink) ─────────────────────────────── */
static void LoRaWAN_McpsIndication(McpsIndication_t *ind) {
    if (ind->Status != LORAMAC_EVENT_INFO_STATUS_OK) return;
    LoRaWANDownlinkCounter = ind->DownLinkCounter;
#if !LORAWAN_USE_OTAA
    lorawan_save_frame_counter(LORAWAN_NVS_FCNT_DOWN, ind->DownLinkCounter);
#endif

    /* Magenta flash on any downlink */
    led_event_flash(50, 0, 50, 1500);

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
    const char *rxs = (ind->RxSlot == 0) ? "RX1" : (ind->RxSlot == 1) ? "RX2" : "RXC";
#endif
    DOWNLINK_LOGW(LOG_DL "⬇ DOWNLINK #%lu  Port:%d  %d bytes  RSSI:%d  Slot:%s" LOG_RST,
                  LoRaWANDownlinkCounter, ind->Port, ind->BufferSize, ind->Rssi, rxs);

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
    if (ind->BufferSize > 0 && ind->Buffer) {
        lorawan_log_raw_downlink(ind->Buffer, ind->BufferSize);
        lorawan_log_decoded_downlink(ind->Port, ind->Buffer, ind->BufferSize);
    }
#endif

    if (ind->BufferSize == 0 || !ind->Buffer) return;

    switch (ind->Port) {
    /* ─── PORT 1: COMMAND PROTOCOL ─── */
    case 1: {
        uint8_t *buf = ind->Buffer;
        uint8_t  len = ind->BufferSize;
        uint8_t  cmd = buf[0];

        buzzer_rpc_notify();
        downlink_led_blink3();

        switch (cmd) {

        /* 0x01  setRelay */
        case 0x01: {
            if (len < 2) break;
            bool st = (buf[1] != 0);
            /* Arm lock + set coherent intent flags for BOTH on and off so the
             * resulting current rise/decay is never misread as a manual event. */
            g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            lorawan_set_remote_pending(st);
            motor_toggle_state = st;
            g_remote_intent_on  = st;   /* sticky user intent — survives fault handlers */
            unauthorized_load_detected = false;
            g_relay_override = true; g_relay_override_state = st;
            DOWNLINK_LOGI("DOWNLINK ACTION: setting motor relay %s", st ? "ON" : "OFF");
            relay_write(st); relay1_state = st;
            char r[160]; snprintf(r,sizeof(r),
                "{\"rwDevButton\":%d,\"active\":%s,\"electricity\":%s,\"status_run\":%s,\"motor_state\":\"%s\"}",
                st?1:2, st?"true":"false", elec_present()?"true":"false", st?"true":"false", st?"on":"off");
            lorawan_queue_priority_cmd_response_with_sends(r, 2);
            lorawan_force_immediate_telemetry();
            break;
        }

        /* 0x02  setRelay2 (30s auto-off) */
        case 0x02: {
            if (len < 2) break;
            bool st = (buf[1] != 0);
            if (st) {
                if (!is_voltage_within_limits()) {
                    DOWNLINK_LOGW("DOWNLINK ACTION: relay2 ON rejected by voltage limits");
                    char r[288]; snprintf(r,sizeof(r),
                        "{\"rwDevButton\":1,\"status_run\":false,\"voltage_blocked\":true,"
                        "\"over_lim\":%.1f,\"under_lim\":%.1f,"
                        "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f,\"motor_state\":\"off\"}",
                        g_over_voltage_limit, g_under_voltage_limit,
                        atm_voltage_a, atm_voltage_b, atm_voltage_c);
                    lorawan_queue_cmd_response(r);
                    break;
                }
                g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
                lorawan_set_remote_pending(true);
                motor_toggle_state = true;
                g_remote_intent_on  = true;
                unauthorized_load_detected = false;
                relay2_state = true; relay2_write(true);
                if (!relay2_timer) relay2_timer = xTimerCreate("relay2",pdMS_TO_TICKS(30000),pdFALSE,NULL,relay2_timer_cb_fn);
                if (relay2_timer) { xTimerStop(relay2_timer,0); xTimerChangePeriod(relay2_timer,pdMS_TO_TICKS(30000),0); xTimerStart(relay2_timer,0); }
                DOWNLINK_LOGI("DOWNLINK ACTION: relay2 ON for 30 seconds");
                { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":1,\"active\":true,\"electricity\":%s,\"status_run\":true,\"motor_state\":\"on\"}",elec_present()?"true":"false"); lorawan_queue_priority_cmd_response_with_sends(_r,2); }
                lorawan_force_immediate_telemetry();
            } else {
                g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
                lorawan_set_remote_pending(false);
                motor_toggle_state = false;
                g_remote_intent_on  = false;
                unauthorized_load_detected = false;
                if (relay2_timer) xTimerStop(relay2_timer,0);
                DOWNLINK_LOGI("DOWNLINK ACTION: relay2 OFF");
                relay2_state = false; relay2_write(false);
                { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":2,\"active\":false,\"electricity\":%s,\"status_run\":false,\"motor_state\":\"off\"}",elec_present()?"true":"false"); lorawan_queue_priority_cmd_response_with_sends(_r,2); }
                lorawan_force_immediate_telemetry();
            }
            break;
        }

        /* 0x03  clearOverride */
        case 0x03:
            g_relay_override = false;
            DOWNLINK_LOGI("DOWNLINK ACTION: cleared relay override");
            break;

        /* 0x04  rpcCommand (variable-length seconds) */
        case 0x04: {
            uint32_t d = 0;
            if (len >= 5)      d = ((uint32_t)buf[1]<<24)|((uint32_t)buf[2]<<16)|((uint32_t)buf[3]<<8)|buf[4];
            else if (len >= 3) d = ((uint32_t)buf[1]<<8)|buf[2];
            else if (len >= 2) d = buf[1];
            if (d > 0) {
                DOWNLINK_LOGI("DOWNLINK ACTION: starting motor timer for %lu seconds", (unsigned long)d);
                motor_start_auto_timer(d);
            }
            break;
        }

        /* 0x05  runFor (minutes + optional seconds) */
        case 0x05: {
            if (len < 3) break;
            uint32_t m = ((uint32_t)buf[1]<<8)|buf[2];
            uint32_t s = (len >= 4) ? buf[3] : 0;
            uint32_t t = m*60+s;
            if (t > 0) {
                DOWNLINK_LOGI("DOWNLINK ACTION: starting motor timer for %lu seconds", (unsigned long)t);
                motor_start_auto_timer(t);
            }
            break;
        }

        /* 0x06  stopMotor */
        case 0x06:
            DOWNLINK_LOGI("DOWNLINK ACTION: stopping motor timer");
            motor_stop_auto_timer();
            break;

        /* 0x07  rwDevButton TOGGLE */
        case 0x07: {
            if (!motor_toggle_state) {
                /* TOGGLE ON */
                if (!is_voltage_within_limits()) {
                    DOWNLINK_LOGW("DOWNLINK ACTION: motor ON rejected by voltage limits");
                    char r[288]; snprintf(r,sizeof(r),
                        "{\"rwDevButton\":1,\"status_run\":false,\"voltage_blocked\":true,"
                        "\"over_lim\":%.1f,\"under_lim\":%.1f,"
                        "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f,\"motor_state\":\"off\"}",
                        g_over_voltage_limit, g_under_voltage_limit,
                        atm_voltage_a, atm_voltage_b, atm_voltage_c);
                    lorawan_queue_cmd_response(r);
                    break;
                }
                DOWNLINK_LOGI("DOWNLINK ACTION: toggle resolved to motor ON");
                motor_toggle_state = true;
                g_remote_intent_on  = true;
                unauthorized_load_detected = false;
                relay1_state = true; relay1_write(true);
                last_relay_activation_time = esp_timer_get_time()/1000;
                g_remote_cmd_lock_until_ms = last_relay_activation_time + REMOTE_CMD_LOCK_MS;
                lorawan_set_remote_pending(true);
                energy_tracking_start();
                if (!relay1_timer) relay1_timer = xTimerCreate("relay1",pdMS_TO_TICKS(500),pdFALSE,NULL,relay1_timer_cb_fn);
                if (relay1_timer) { xTimerStop(relay1_timer,0); xTimerChangePeriod(relay1_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay1_timer,0); }
                { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":1,\"active\":true,\"electricity\":%s,\"status_run\":true,\"motor_state\":\"on\"}",elec_present()?"true":"false"); lorawan_queue_priority_cmd_response_with_sends(_r,2); }
                lorawan_force_immediate_telemetry();
            } else {
                /* TOGGLE OFF */
                DOWNLINK_LOGI("DOWNLINK ACTION: toggle resolved to motor OFF");
                g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
                lorawan_set_remote_pending(false);
                motor_toggle_state = false;
                g_remote_intent_on  = false;
                relay2_state = true; relay2_write(true);
                snprintf(last_stop_reason, sizeof(last_stop_reason), "LoRa_OFF");
                double ek = 0; int rm = 0;
                energy_tracking_stop(&ek, &rm);
                if (!relay2_timer) relay2_timer = xTimerCreate("relay2",pdMS_TO_TICKS(500),pdFALSE,NULL,relay2_timer_cb_fn);
                if (relay2_timer) { xTimerStop(relay2_timer,0); xTimerChangePeriod(relay2_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay2_timer,0); }
                motor_cancel_active_schedule();
                unexpected_stop_detected = true;
                unauthorized_load_detected = false;
                char r[224]; snprintf(r,sizeof(r),
                    "{\"rwDevButton\":2,\"status_run\":false,\"consumed_units\":%.6f,\"motor_run_time\":%d,\"motor_state\":\"off\"}",ek,rm);
                lorawan_queue_priority_cmd_response_with_sends(r, 2);
                lorawan_force_immediate_telemetry();
            }
            break;
        }

        /* 0x08  schedule_motor */
        case 0x08: {
            if (len < 9) break;
            int64_t  st = ((int64_t)buf[1]<<24)|((int64_t)buf[2]<<16)|((int64_t)buf[3]<<8)|buf[4];
            uint32_t du = ((uint32_t)buf[5]<<24)|((uint32_t)buf[6]<<16)|((uint32_t)buf[7]<<8)|buf[8];
            if (st > 0 && du > 0) {
                DOWNLINK_LOGI("DOWNLINK ACTION: scheduling motor start=%lld duration=%lu seconds",
                              (long long)st, (unsigned long)du);
                motor_handle_schedule_rpc(st, du);
            }
            break;
        }

        /* 0x09  getMotorStatus */
        case 0x09: {
            char m[256]; motor_get_telemetry_json(m, sizeof(m));
            ESP_LOGI(TAG_LORA, "MotorStatus: {%s}", m);
            break;
        }

        /* 0x0A  Motor ON (explicit) */
        case 0x0A: {
            if (!is_voltage_within_limits()) {
                DOWNLINK_LOGW("DOWNLINK ACTION: motor ON rejected by voltage limits");
                char r[288]; snprintf(r,sizeof(r),
                    "{\"rwDevButton\":1,\"status_run\":false,\"voltage_blocked\":true,"
                    "\"over_lim\":%.1f,\"under_lim\":%.1f,"
                    "\"voltage_a\":%.1f,\"voltage_b\":%.1f,\"voltage_c\":%.1f,\"motor_state\":\"off\"}",
                    g_over_voltage_limit, g_under_voltage_limit,
                    atm_voltage_a, atm_voltage_b, atm_voltage_c);
                lorawan_queue_cmd_response(r);
                break;
            }
            DOWNLINK_LOGI("DOWNLINK ACTION: turning motor ON");
            motor_toggle_state = true;
            g_remote_intent_on  = true;
            unauthorized_load_detected = false;
            relay1_state = true; relay1_write(true);
            last_relay_activation_time = esp_timer_get_time()/1000;
            g_remote_cmd_lock_until_ms = last_relay_activation_time + REMOTE_CMD_LOCK_MS;
            lorawan_set_remote_pending(true);
            energy_tracking_start();
            if (!relay1_timer) relay1_timer = xTimerCreate("relay1",pdMS_TO_TICKS(500),pdFALSE,NULL,relay1_timer_cb_fn);
            if (relay1_timer) { xTimerStop(relay1_timer,0); xTimerChangePeriod(relay1_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay1_timer,0); }
            led_event_flash(0, 50, 0, 2000);
            g_led_idle_mode = LED_IDLE_BREATH_GREEN;
            { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":1,\"active\":true,\"electricity\":%s,\"status_run\":true,\"motor_state\":\"on\"}",elec_present()?"true":"false"); lorawan_queue_priority_cmd_response_with_sends(_r,2); }
            lorawan_force_immediate_telemetry();
            break;
        }

        /* 0x0B  Motor OFF (explicit) */
        case 0x0B: {
            DOWNLINK_LOGI("DOWNLINK ACTION: turning motor OFF");
            g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            lorawan_set_remote_pending(false);
            motor_toggle_state = false;
            g_remote_intent_on  = false;
            relay2_state = true; relay2_write(true);
            snprintf(last_stop_reason, sizeof(last_stop_reason), "LoRa_OFF");
            double ek = 0; int rm = 0;
            energy_tracking_stop(&ek, &rm);
            if (!relay2_timer) relay2_timer = xTimerCreate("relay2",pdMS_TO_TICKS(500),pdFALSE,NULL,relay2_timer_cb_fn);
            if (relay2_timer) { xTimerStop(relay2_timer,0); xTimerChangePeriod(relay2_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay2_timer,0); }
            motor_cancel_active_schedule();
            unexpected_stop_detected = true;
            unauthorized_load_detected = false;
            led_event_flash(50, 0, 0, 2000);
            g_led_idle_mode = LED_IDLE_OFF;
            char r[224]; snprintf(r,sizeof(r),
                "{\"rwDevButton\":2,\"status_run\":false,\"consumed_units\":%.6f,\"motor_run_time\":%d,\"motor_state\":\"off\"}",ek,rm);
            lorawan_queue_priority_cmd_response_with_sends(r, 2);
            lorawan_force_immediate_telemetry();
            break;
        }

        /* 0x0E  addSchedule (datetime) */
        case 0x0E: {
            if (len < 10) break;
            uint8_t sid = buf[1];
            time_t on_e = ((uint32_t)buf[2]<<24)|((uint32_t)buf[3]<<16)|((uint32_t)buf[4]<<8)|buf[5];
            time_t off_e = ((uint32_t)buf[6]<<24)|((uint32_t)buf[7]<<16)|((uint32_t)buf[8]<<8)|buf[9];
            if (on_e <= 0 || off_e <= on_e) break;
            if (!g_schedule_mutex) g_schedule_mutex = xSemaphoreCreateMutex();
            if (g_schedule_mutex && xSemaphoreTake(g_schedule_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                int slot = -1;
                for (int i = 0; i < g_datetime_schedule_count; i++)
                    if (g_datetime_schedules[i].id == sid) { slot = i; break; }
                if (slot < 0 && g_datetime_schedule_count < MAX_DATETIME_SCHEDULES)
                    slot = g_datetime_schedule_count++;
                if (slot >= 0) {
                    datetime_schedule_t *s = &g_datetime_schedules[slot];
                    s->id = sid; snprintf(s->name, sizeof(s->name), "LoRa_%d", sid);
                    s->schedule_on = on_e; s->schedule_off = off_e;
                    s->status = true; s->triggered_on = false; s->triggered_off = false;
                    char resp[192]; snprintf(resp,sizeof(resp),
                        "{\"schedule_added\":true,\"id\":%d,\"on_epoch\":%ld,\"off_epoch\":%ld}",
                        sid,(long)on_e,(long)off_e);
                    lorawan_queue_cmd_response(resp);
                }
                xSemaphoreGive(g_schedule_mutex);
            }
            break;
        }

        /* 0x0F  clearAllSchedules */
        case 0x0F: {
            if (!g_schedule_mutex) g_schedule_mutex = xSemaphoreCreateMutex();
            if (g_schedule_mutex && xSemaphoreTake(g_schedule_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                int old = g_datetime_schedule_count;
                memset(g_datetime_schedules, 0, sizeof(datetime_schedule_t)*MAX_DATETIME_SCHEDULES);
                g_datetime_schedule_count = 0;
                xSemaphoreGive(g_schedule_mutex);
                char r[64]; snprintf(r,sizeof(r),"{\"schedules_cleared\":%d}",old);
                lorawan_queue_cmd_response(r);
            }
            break;
        }

        /* 0x10  listSchedules */
        case 0x10: {
            if (!g_schedule_mutex) g_schedule_mutex = xSemaphoreCreateMutex();
            if (g_schedule_mutex && xSemaphoreTake(g_schedule_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                char r[256]; snprintf(r,sizeof(r),
                    "{\"schedule_count\":%d,\"motor_state\":\"%s\",\"schedule_active\":%s,\"remaining_sec\":%lu}",
                    g_datetime_schedule_count, motor_state_to_string(g_motor_state),
                    g_schedule_active?"true":"false", (unsigned long)g_remaining_time_sec);
                lorawan_queue_cmd_response(r);
                xSemaphoreGive(g_schedule_mutex);
            }
            break;
        }

        /* 0x31 '1'  Relay1 pulse ON 0.5s */
        case 0x31: {
            DOWNLINK_LOGI("DOWNLINK ACTION: pulsing relay1 ON for 500 ms");
            relay1_state = true; relay_write(true);
            /* Remote ON: arm CT-confirmation window + sticky intent so the
             * current rise 20-30 s later is confirmed as remote, never manual. */
            motor_toggle_state = true;
            g_remote_intent_on = true;
            unauthorized_load_detected = false;
            lorawan_set_remote_pending(true);
            g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            if (!relay1_timer) relay1_timer = xTimerCreate("relay1",pdMS_TO_TICKS(500),pdFALSE,NULL,relay1_timer_cb_fn);
            if (relay1_timer) { xTimerStop(relay1_timer,0); xTimerChangePeriod(relay1_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay1_timer,0); }
            { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":1,\"active\":true,\"electricity\":%s,\"status_run\":true,\"motor_state\":\"on\"}",elec_present()?"true":"false"); lorawan_queue_cmd_response_with_sends(_r,2); }
            break;
        }

        /* 0x32 '2'  Relay2 pulse ON 0.5s */
        case 0x32: {
            DOWNLINK_LOGI("DOWNLINK ACTION: pulsing relay2 ON for 500 ms");
            relay2_state = true; relay2_write(true);
            /* Remote OFF: arm CT falling-edge confirmation + clear intent so the
             * current decay is confirmed as remote, never misread as manual OFF. */
            motor_toggle_state = false;
            g_remote_intent_on = false;
            unexpected_stop_detected = true;
            unauthorized_load_detected = false;
            lorawan_set_remote_pending(false);
            g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            if (!relay2_timer) relay2_timer = xTimerCreate("relay2",pdMS_TO_TICKS(500),pdFALSE,NULL,relay2_timer_cb_fn);
            if (relay2_timer) { xTimerStop(relay2_timer,0); xTimerChangePeriod(relay2_timer,pdMS_TO_TICKS(500),0); xTimerStart(relay2_timer,0); }
            { char _r[128]; snprintf(_r,sizeof(_r),"{\"rwDevButton\":2,\"active\":false,\"electricity\":%s,\"status_run\":false,\"motor_state\":\"off\"}",elec_present()?"true":"false"); lorawan_queue_cmd_response_with_sends(_r,2); }
            break;
        }

        /* 0x33  Maintenance started — set maintenance mode flag and notify ThingsBoard */
        case 0x33: {
            DOWNLINK_LOGI("DOWNLINK ACTION: enabling maintenance mode and holding motor OFF relay");
            g_maintenance_mode = true;
            /* Hold motor OFF relay ON during maintenance until cleared */
            relay2_state = true;
            relay2_write(true);
            if (relay2_timer) {
                xTimerStop(relay2_timer, 0);
            }
            lorawan_queue_cmd_response_with_sends("{\"maintenance_mode\":true,\"rwDevButton\":9}", 2);
            break;
        }

        /* 0x34  Maintenance completed — clear maintenance mode flag and notify ThingsBoard */
        case 0x34: {
            DOWNLINK_LOGI("DOWNLINK ACTION: disabling maintenance mode and releasing motor OFF relay");
            g_maintenance_mode = false;
            /* Release motor OFF relay when maintenance ends */
            relay2_state = false;
            relay2_write(false);
            lorawan_queue_cmd_response_with_sends("{\"maintenance_mode\":false,\"rwDevButton\":13}", 2);
            break;
        }

        default:
            ESP_LOGW(TAG_LORA, "Unknown command: 0x%02X", cmd);
            break;
        } /* end cmd switch */
        break;
    }

    /* ─── PORT 2: SIMPLE RELAY CONTROL ─── */
    case 2: {
        uint8_t *buf = ind->Buffer;
        uint8_t  len = ind->BufferSize;
        buzzer_rpc_notify();
        downlink_led_blink3();

        if (len >= 2) {
            bool r1 = (buf[0] != 0); bool r2 = (buf[1] != 0);
            DOWNLINK_LOGI("DOWNLINK ACTION: port 2 relay1=%s relay2=%s",
                          r1 ? "ON" : "OFF", r2 ? "ON" : "OFF");
            g_relay_override = true; g_relay_override_state = r1;
            relay_write(r1); relay1_state = r1;
            relay2_state = r2; relay2_write(r2);
            /* Motor ends up ON only if the ON-pulse relay (r1) is energised.
             * Arm the matching CT-confirmation window + intent so the ensuing
             * current change is attributed to this remote command, not manual. */
            if (r1) {
                motor_toggle_state = true;
                g_remote_intent_on = true;
                unauthorized_load_detected = false;
                lorawan_set_remote_pending(true);
            } else {
                motor_toggle_state = false;
                g_remote_intent_on = false;
                unexpected_stop_detected = true;
                unauthorized_load_detected = false;
                lorawan_set_remote_pending(false);
            }
            g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            char r[128]; snprintf(r,sizeof(r),
                "{\"rwDevButton\":%d,\"active\":%s,\"electricity\":%s,\"status_run\":%s}",
                r1?1:2, r1?"true":"false", elec_present()?"true":"false", r1?"true":"false");
            lorawan_queue_cmd_response_with_sends(r, 2);
        } else if (len == 1) {
            bool r2 = (buf[0] != 0);
            DOWNLINK_LOGI("DOWNLINK ACTION: port 2 relay2=%s", r2 ? "ON" : "OFF");
            relay2_state = r2; relay2_write(r2);
            /* Single-byte form drives the OFF-pulse relay only — remote OFF. */
            if (r2) {
                motor_toggle_state = false;
                g_remote_intent_on = false;
                unexpected_stop_detected = true;
                unauthorized_load_detected = false;
                lorawan_set_remote_pending(false);
                g_remote_cmd_lock_until_ms = esp_timer_get_time()/1000 + REMOTE_CMD_LOCK_MS;
            }
            char r[128]; snprintf(r,sizeof(r),
                "{\"rwDevButton\":%d,\"active\":%s,\"electricity\":%s,\"status_run\":%s}",
                r2?2:1, r2?"false":"true", elec_present()?"true":"false", r2?"false":"true");
            lorawan_queue_cmd_response_with_sends(r, 2);
        }
        break;
    }
    default: break;
    } /* end port switch */
}

/* ── MlmeConfirm (link-check / DeviceTimeAns) ──────────────── */
static void LoRaWAN_MlmeConfirm(MlmeConfirm_t *c) {
    switch (c->MlmeRequest) {
    case MLME_JOIN:
        if (c->Status == LORAMAC_EVENT_INFO_STATUS_OK) {
            LoRaWANUplinkCounter = 0;
            LoRaWANDownlinkCounter = 0;
            MibRequestConfirm_t classMib;
            classMib.Type = MIB_DEVICE_CLASS;
            classMib.Param.Class = CLASS_C;
            LoRaMacStatus_t classStatus = LoRaMacMibSetRequestConfirm(&classMib);
            if (classStatus != LORAMAC_STATUS_OK)
                ESP_LOGE(TAG_LORA, "Failed to switch to Class C after OTAA join: %s",
                         lorawan_status_to_string(classStatus));

            lorawan_ready = true;
            g_led_idle_mode = LED_IDLE_SOLID_CYAN;
            led_event_flash(50, 25, 0, 3000);
            MibRequestConfirm_t mib;
            mib.Type = MIB_DEV_ADDR;
            LoRaMacMibGetRequestConfirm(&mib);
            ESP_LOGI(TAG_LORA, "OTAA join successful - DevAddr=%08lX  Class %s",
                     (unsigned long)mib.Param.DevAddr,
                     classStatus == LORAMAC_STATUS_OK ? "C" : "A");
        } else {
            lorawan_ready = false;
            lorawan_next_join_attempt_ms = lorawan_get_current_time_ms() + 30000;
            ESP_LOGW(TAG_LORA, "OTAA join failed: %s",
                     lorawan_event_status_to_string(c->Status));
        }
        break;
    case MLME_LINK_CHECK:
        if (c->Status == LORAMAC_EVENT_INFO_STATUS_OK)
            ESP_LOGI(TAG_LORA, "Link Check: margin=%d gw=%d", c->DemodMargin, c->NbGateways);
        break;
    case MLME_DEVICE_TIME:
        if (c->Status == LORAMAC_EVENT_INFO_STATUS_OK) {
            SysTime_t st = SysTimeGet();
            time_t gw = (time_t)st.Seconds;
            struct timeval tv = { .tv_sec = gw }; settimeofday(&tv, NULL);
            struct tm tm; localtime_r(&gw, &tm);
            rtc_set_time(&tm);
            nvs_save_time();
            g_last_gateway_time_sync_epoch = gw;
            g_gateway_time_sync_requested = false;
            g_gateway_time_first_sync_done = true;
            g_time_sync_retry_count = 0;
            ESP_LOGI(TAG_LORA, "Gateway time sync: %04d-%02d-%02d %02d:%02d:%02d",
                     tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
            /* Brief green flash for time sync success (cyan reserved for LoRa joined) */
            led_event_flash(0, 50, 0, 2000);
        } else {
            g_time_sync_retry_count++;
            g_gateway_time_sync_requested = false;
        }
        break;
    default: break;
    }
}

static void LoRaWAN_MlmeIndication(MlmeIndication_t *m) { (void)m; }

/* ══════════════════════════════════════════════════════════════
 *  SEND UPLINK
 * ══════════════════════════════════════════════════════════════ */

static LoRaMacStatus_t lorawan_send_uplink(uint8_t *data, uint8_t size,
                                            uint8_t port, bool confirmed) {
    if (!lorawan_ready) return LORAMAC_STATUS_NO_NETWORK_JOINED;
    if (LoRaWANTxInProgress) return LORAMAC_STATUS_BUSY;

    McpsReq_t req;
    LoRaMacTxInfo_t txInfo;

    LoRaMacStatus_t s = LoRaMacQueryTxPossible(size, &txInfo);
    if (s != LORAMAC_STATUS_OK) {
        if (s == LORAMAC_STATUS_DUTYCYCLE_RESTRICTED) return s;
        if (size > txInfo.MaxPossibleApplicationDataSize)
            size = txInfo.MaxPossibleApplicationDataSize;
    }

    if (LoRaWANUplinkCounter > 0 && (LoRaWANUplinkCounter % LORAWAN_LINK_CHECK_INTERVAL) == 0) {
        MlmeReq_t ml; ml.Type = MLME_LINK_CHECK; LoRaMacMlmeRequest(&ml);
    }

    if (confirmed) {
        req.Type = MCPS_CONFIRMED;
        req.Req.Confirmed.fPort = port;
        req.Req.Confirmed.fBuffer = data;
        req.Req.Confirmed.fBufferSize = size;
        req.Req.Confirmed.Datarate = DR_5;
    } else {
        req.Type = MCPS_UNCONFIRMED;
        req.Req.Unconfirmed.fPort = port;
        req.Req.Unconfirmed.fBuffer = data;
        req.Req.Unconfirmed.fBufferSize = size;
        req.Req.Unconfirmed.Datarate = DR_5;
    }

    s = LoRaMacMcpsRequest(&req);
    if (s == LORAMAC_STATUS_OK) {
        LoRaWANTxInProgress = true;
        lorawan_tx_start_time = lorawan_get_current_time_ms();
        LoRaWANAppState = LORAWAN_STATE_TX_PENDING;
        /* Blue flash for TX */
        led_event_flash(0, 0, 50, 500);
        /* Yellow LED quick blink on every uplink */
        uplink_led_blink();
        ESP_LOGI(TAG_LORA, LOG_UL "⬆ TX queued  port=%d  size=%d  confirmed=%d  fcnt=%lu" LOG_RST,
                 port, (int)size, (int)confirmed, (unsigned long)LoRaWANUplinkCounter);
    } else {
        ESP_LOGE(TAG_LORA, LOG_UL "⬆ TX FAILED: %s" LOG_RST, lorawan_status_to_string(s));
    }
    return s;
}

/* ══════════════════════════════════════════════════════════════
 *  PRINT CREDENTIALS
 * ══════════════════════════════════════════════════════════════ */

static void lorawan_print_credentials(void) {
#if LORAWAN_USE_OTAA
    ESP_LOGI(TAG_LORA, "DevEUI: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X  JoinEUI: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X  Region: AS923  OTAA Class C",
             LoRaDevEui[0],LoRaDevEui[1],LoRaDevEui[2],LoRaDevEui[3],
             LoRaDevEui[4],LoRaDevEui[5],LoRaDevEui[6],LoRaDevEui[7],
             LoRaJoinEui[0],LoRaJoinEui[1],LoRaJoinEui[2],LoRaJoinEui[3],
             LoRaJoinEui[4],LoRaJoinEui[5],LoRaJoinEui[6],LoRaJoinEui[7]);
#else
    ESP_LOGI(TAG_LORA, "DevAddr: %08lX  DevEUI: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X  Region: AS923  ABP Class C",
             LoRaDevAddr,
             LoRaDevEui[0],LoRaDevEui[1],LoRaDevEui[2],LoRaDevEui[3],
             LoRaDevEui[4],LoRaDevEui[5],LoRaDevEui[6],LoRaDevEui[7]);
#endif
}

/* ══════════════════════════════════════════════════════════════
 *  LORAWAN TASK  (public entry point)
 * ══════════════════════════════════════════════════════════════ */

void lorawan_task(void *pvParameters) {
    ESP_LOGI(TAG_LORA, "LoRaWAN task starting...");

    /* ── Hard-reset SX1262 ── */
    gpio_reset_pin(RADIO_RESET);
    gpio_set_direction(RADIO_RESET, GPIO_MODE_OUTPUT);
    gpio_reset_pin(RADIO_BUSY);
    gpio_set_direction(RADIO_BUSY, GPIO_MODE_INPUT);
    gpio_set_pull_mode(RADIO_BUSY, GPIO_PULLDOWN_ONLY);

    gpio_set_level(RADIO_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(RADIO_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    int busy_wait = 0;
    while (gpio_get_level(RADIO_BUSY) == 1 && busy_wait < 200) {
        vTaskDelay(pdMS_TO_TICKS(10)); busy_wait++;
    }
    if (busy_wait >= 200)
        ESP_LOGE(TAG_LORA, "SX1262 BUSY still HIGH after reset!");
    else
        ESP_LOGI(TAG_LORA, "SX1262 ready after %d ms", busy_wait * 10);

    /* ── Board HW init ── */
    BoardInitMcu();

    /* ── MAC init ── */
    LoRaMacPrimitives_t prim = {
        .MacMcpsConfirm    = LoRaWAN_McpsConfirm,
        .MacMcpsIndication = LoRaWAN_McpsIndication,
        .MacMlmeConfirm    = LoRaWAN_MlmeConfirm,
        .MacMlmeIndication = LoRaWAN_MlmeIndication,
    };
    LoRaMacCallback_t cb = {
        .GetBatteryLevel   = BoardGetBatteryLevel,
        .MacProcessNotify  = LoRaWAN_OnMacProcessNotify,
    };

    LoRaMacStatus_t status = LoRaMacInitialization(&prim, &cb, LORAMAC_REGION_AS923);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG_LORA, "LoRaMac init failed: %s", lorawan_status_to_string(status));
        vTaskDelete(NULL); return;
    }
    LoRaMacStart();

    /* ── Activation parameters ── */
    MibRequestConfirm_t mib;

#if LORAWAN_USE_OTAA
    mib.Type = MIB_DEV_EUI;  mib.Param.DevEui  = LoRaDevEui;  LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_JOIN_EUI; mib.Param.JoinEui = LoRaJoinEui; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_APP_KEY;  mib.Param.AppKey  = LoRaAppKey; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_NWK_KEY;  mib.Param.NwkKey  = LoRaAppKey; LoRaMacMibSetRequestConfirm(&mib);
#else
    mib.Type = MIB_DEV_ADDR;           mib.Param.DevAddr = LoRaDevAddr;           LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_F_NWK_S_INT_KEY;    mib.Param.FNwkSIntKey = LoRaNwkSKey;       LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_S_NWK_S_INT_KEY;    mib.Param.SNwkSIntKey = LoRaNwkSKey;       LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_NWK_S_ENC_KEY;      mib.Param.NwkSEncKey  = LoRaNwkSKey;       LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_APP_S_KEY;          mib.Param.AppSKey     = LoRaAppSKey;       LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_NETWORK_ACTIVATION; mib.Param.NetworkActivation = ACTIVATION_TYPE_ABP; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_ABP_LORAWAN_VERSION; mib.Param.AbpLrWanVersion.Value = 0x01000300; LoRaMacMibSetRequestConfirm(&mib);
#endif

#if LORAWAN_USE_OTAA
    LoRaWANUplinkCounter = 0;
    LoRaWANDownlinkCounter = 0;
#else
    LoRaWANUplinkCounter = lorawan_load_frame_counter(LORAWAN_NVS_FCNT_UP, 0);
    uint32_t saved_downlink_counter =
        lorawan_load_frame_counter(LORAWAN_NVS_FCNT_DOWN, UINT32_MAX);
    LoRaWANDownlinkCounter = (saved_downlink_counter == UINT32_MAX)
        ? 0 : saved_downlink_counter;

    LoRaMacCryptoStatus_t fcnt_status =
        LoRaMacCryptoSetFCntUp(LoRaWANUplinkCounter);
    if (fcnt_status == LORAMAC_CRYPTO_SUCCESS) {
        fcnt_status = LoRaMacCryptoSetFCntDown(saved_downlink_counter);
    }
    if (fcnt_status != LORAMAC_CRYPTO_SUCCESS) {
        ESP_LOGE(TAG_LORA, "Failed to restore ABP frame counters: crypto status=%d",
                 fcnt_status);
        vTaskDelete(NULL);
        return;
    }
    if (saved_downlink_counter == UINT32_MAX) {
        ESP_LOGI(TAG_LORA, "Restored ABP frame counters: up=%lu down=initial",
                 (unsigned long)LoRaWANUplinkCounter);
    } else {
        ESP_LOGI(TAG_LORA, "Restored ABP frame counters: up=%lu down=%lu",
                 (unsigned long)LoRaWANUplinkCounter,
                 (unsigned long)saved_downlink_counter);
    }
#endif

    /* ── Radio parameters ── */
    mib.Type = MIB_ADR; mib.Param.AdrEnable = true; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_CHANNELS_DEFAULT_DATARATE; mib.Param.ChannelsDefaultDatarate = DR_5; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_CHANNELS_DATARATE;         mib.Param.ChannelsDatarate         = DR_5; LoRaMacMibSetRequestConfirm(&mib);

    mib.Type = MIB_PUBLIC_NETWORK; mib.Param.EnablePublicNetwork = true; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_CHANNELS_DEFAULT_TX_POWER; mib.Param.ChannelsDefaultTxPower = TX_POWER_0; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_SYSTEM_MAX_RX_ERROR; mib.Param.SystemMaxRxError = 50; LoRaMacMibSetRequestConfirm(&mib);

    /* RX2 / RXC channels — 923.3 MHz DR2 */
    mib.Type = MIB_RX2_CHANNEL;         mib.Param.Rx2Channel.Frequency = 923300000;        mib.Param.Rx2Channel.Datarate = DR_2;         LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RX2_DEFAULT_CHANNEL;  mib.Param.Rx2DefaultChannel.Frequency = 923300000;  mib.Param.Rx2DefaultChannel.Datarate = DR_2;  LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RXC_CHANNEL;         mib.Param.RxCChannel.Frequency = 923200000;        mib.Param.RxCChannel.Datarate = DR_2;         LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RXC_DEFAULT_CHANNEL;  mib.Param.RxCDefaultChannel.Frequency = 923200000;  mib.Param.RxCDefaultChannel.Datarate = DR_2;  LoRaMacMibSetRequestConfirm(&mib);

    /* ── Uplink channel plan ──────────────────────────────────────────────
     * The AS923 defaults provide 923.5 and 923.4 MHz; add the server's
     * remaining 923.2 MHz channel as channel 2. */
    {
        ChannelParams_t ch;
        ch.Rx1Frequency = 0;
        ch.DrRange.Fields.Min = DR_0;
        ch.DrRange.Fields.Max = DR_5;
        ch.Band = 0;
        ch.Frequency = 923200000;

        LoRaMacStatus_t cs = LoRaMacChannelAdd(2, ch);
        ESP_LOGI(TAG_LORA, "Channel 2: 923200000 Hz %s",
                 cs == LORAMAC_STATUS_OK ? "OK" : lorawan_status_to_string(cs));
    }

#if !LORAWAN_USE_OTAA
    /* Class C for ABP; OTAA switches after the join request completes. */
    mib.Type = MIB_DEVICE_CLASS; mib.Param.Class = CLASS_C;
    status = LoRaMacMibSetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK)
        ESP_LOGE(TAG_LORA, "Failed Class C: %s", lorawan_status_to_string(status));
#endif

    lorawan_print_credentials();
#if LORAWAN_USE_OTAA
    lorawan_ready = false;
    LoRaWANAppState = LORAWAN_STATE_IDLE;
    ESP_LOGI(TAG_LORA, "OTAA selected  UL:923.2/923.4/923.5 MHz  RXC:923.2/DR2");

    MlmeReq_t joinReq;
    joinReq.Type = MLME_JOIN;
    joinReq.Req.Join.NetworkActivation = ACTIVATION_TYPE_OTAA;
    joinReq.Req.Join.Datarate = DR_5;
    if (lorawan_reserve_dev_nonce()) {
        status = LoRaMacMlmeRequest(&joinReq);
        if (status == LORAMAC_STATUS_OK) {
            ESP_LOGI(TAG_LORA, "OTAA join request sent");
        } else {
            lorawan_next_join_attempt_ms = lorawan_get_current_time_ms() + 30000;
            ESP_LOGE(TAG_LORA, "OTAA join request failed: %s",
                     lorawan_status_to_string(status));
        }
    } else {
        lorawan_next_join_attempt_ms = lorawan_get_current_time_ms() + 30000;
    }
#else
    lorawan_ready = true;
    LoRaWANAppState = LORAWAN_STATE_IDLE;
    ESP_LOGI(TAG_LORA, "ABP + CLASS C active  UL:923.2/923.4/923.5 MHz  RXC:923.2/DR2");
    led_event_flash(50, 25, 0, 3000);
    g_led_idle_mode = LED_IDLE_SOLID_CYAN;
#endif

    uint32_t last_classc_log = 0;
    uint32_t classc_count = 0;
    #define CLASSC_LOG_INTERVAL_MS 60000

    /* ══════════════════════════════════════════════════════════
     *  MAIN LOOP
     * ══════════════════════════════════════════════════════════ */
    while (1) {
        /* Poll radio IRQs aggressively for downlink responsiveness */
        for (int i = 0; i < 10; i++) {
            if (Radio.IrqProcess) Radio.IrqProcess();
            if (LoRaWANMacProcessPending) { LoRaWANMacProcessPending = false; LoRaMacProcess(); }
        }

        uint32_t now = lorawan_get_current_time_ms();

#if LORAWAN_USE_OTAA
        if (!lorawan_ready && !LoRaWANTxInProgress &&
            lorawan_next_join_attempt_ms != 0 &&
            (int32_t)(now - lorawan_next_join_attempt_ms) >= 0) {
            MlmeReq_t joinReq;
            joinReq.Type = MLME_JOIN;
            joinReq.Req.Join.NetworkActivation = ACTIVATION_TYPE_OTAA;
            joinReq.Req.Join.Datarate = DR_5;
            if (lorawan_reserve_dev_nonce()) {
                LoRaMacStatus_t joinStatus = LoRaMacMlmeRequest(&joinReq);
                if (joinStatus == LORAMAC_STATUS_OK) {
                    lorawan_next_join_attempt_ms = 0;
                    ESP_LOGI(TAG_LORA, "Retrying OTAA join");
                } else {
                    lorawan_next_join_attempt_ms = now + 30000;
                    ESP_LOGW(TAG_LORA, "OTAA join retry deferred: %s",
                             lorawan_status_to_string(joinStatus));
                }
            } else {
                lorawan_next_join_attempt_ms = now + 30000;
            }
        }
#endif

        /* ── Periodic Class-C status log ── */
        if (!LoRaWANTxInProgress && (now - last_classc_log) >= CLASSC_LOG_INTERVAL_MS) {
            last_classc_log = now; classc_count++;
            MibRequestConfirm_t chk;
            chk.Type = MIB_DEVICE_CLASS; LoRaMacMibGetRequestConfirm(&chk);
            uint8_t rs = Radio.GetStatus();
            ESP_LOGW(TAG_LORA, "Class C #%lu  class=%s  radio=%s  up=%lu  dn=%lu",
                     classc_count,
                     (chk.Param.Class == CLASS_C) ? "C" : "A",
                     (rs==1)?"RX":(rs==2)?"TX":"IDLE",
                     LoRaWANUplinkCounter, LoRaWANDownlinkCounter);
        }

        /* ── TX stuck recovery ── */
        if (LoRaWANTxInProgress && lorawan_tx_start_time > 0 &&
            (now - lorawan_tx_start_time) >= LORAWAN_TX_STUCK_TIMEOUT_MS) {
            ESP_LOGE(TAG_LORA, "TX stuck %lums — force clear", (unsigned long)(now - lorawan_tx_start_time));
            LoRaWANTxInProgress = false; lorawan_tx_start_time = 0;
            LoRaWANAppState = LORAWAN_STATE_IDLE;
            LoRaWANMacProcessPending = true; LoRaMacProcess();
        }

        /* ── Drain ACK queue ── */
        if (!LoRaWANTxInProgress && lorawan_cmd_queue_count > 0) {
            if (LoRaWANMacProcessPending) { LoRaWANMacProcessPending = false; LoRaMacProcess(); }
            uint32_t since_q = now - lorawan_cmd_response_queued_time;
            uint32_t since_r = now - lorawan_cmd_response_last_retry_time;

            if (since_q >= LORAWAN_CMD_RESPONSE_DELAY_MS &&
                since_r >= LORAWAN_CMD_RESPONSE_RETRY_INTERVAL_MS) {

                lorawan_cmd_response_entry_t *e = &lorawan_cmd_response_queue[lorawan_cmd_queue_tail];
                lorawan_cmd_response_retry_count++;
                lorawan_cmd_response_last_retry_time = now;

                /* Priority sends are UNCONFIRMED so McpsConfirm fires immediately
                 * after the TX completes (no 1-2 s RX-window wait).  This makes
                 * the 3 back-to-back sends complete in ~300-600 ms instead of
                 * ~9-12 s, giving the gateway the best chance to receive all 3.
                 * Normal ACK responses stay CONFIRMED for reliable delivery. */
                bool use_confirmed = !e->is_priority;
                LoRaMacStatus_t tx = lorawan_send_uplink(e->buf, e->len,
                                      LORAWAN_CMD_RESPONSE_PORT, use_confirmed);

                if (tx == LORAMAC_STATUS_OK) {
                    if (e->sends_remaining > 0) e->sends_remaining--;
                    if (e->sends_remaining > 0) {
                    /* Priority: fire next send as soon as this TX completes — no added wait.
                     * Normal: stagger by LORAWAN_ACK_REPEAT_DELAY_MS. */
                    lorawan_cmd_response_retry_count = 0;
                    if (e->is_priority) {
                        lorawan_cmd_response_last_retry_time = 0;
                        lorawan_cmd_response_queued_time = now - LORAWAN_CMD_RESPONSE_DELAY_MS;
                    } else {
                        lorawan_cmd_response_last_retry_time = now;
                        lorawan_cmd_response_queued_time = now - LORAWAN_CMD_RESPONSE_DELAY_MS + LORAWAN_ACK_REPEAT_DELAY_MS;
                    }
                    } else {
                        /* All sends done — advance */
                        lorawan_cmd_queue_tail = (lorawan_cmd_queue_tail + 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
                        lorawan_cmd_queue_count--;
                        lorawan_cmd_response_retry_count = 0;
                        if (lorawan_cmd_queue_count > 0) {
                            lorawan_cmd_response_queued_time = now;
                            lorawan_cmd_response_last_retry_time = 0;
                        }
                    }
                } else if (tx == LORAMAC_STATUS_DUTYCYCLE_RESTRICTED) {
                    /* Duty-cycle limit hit — do NOT count as a retry, just wait */
                    lorawan_cmd_response_retry_count = 0;
                    ESP_LOGW(TAG_LORA, LOG_UL "⬆ ACK duty-cycle restricted — waiting" LOG_RST);
                } else {
                    ESP_LOGW(TAG_LORA, LOG_UL "⬆ ACK send failed: %s (retry %d/%d)" LOG_RST,
                             lorawan_status_to_string(tx),
                             lorawan_cmd_response_retry_count,
                             LORAWAN_CMD_RESPONSE_MAX_RETRIES);
                    if (lorawan_cmd_response_retry_count >= LORAWAN_CMD_RESPONSE_MAX_RETRIES) {
                        /* Give up on this entry */
                        lorawan_cmd_queue_tail = (lorawan_cmd_queue_tail + 1) % LORAWAN_CMD_RESPONSE_QUEUE_SIZE;
                        lorawan_cmd_queue_count--;
                        lorawan_cmd_response_retry_count = 0;
                        if (lorawan_cmd_queue_count > 0) {
                            lorawan_cmd_response_queued_time = now;
                            lorawan_cmd_response_last_retry_time = 0;
                        }
                    }
                }
            } /* end if (since_q && since_r) */
        } /* end drain ACK queue */

        /* ── Periodic telemetry uplink ── */
        switch (LoRaWANAppState) {
        case LORAWAN_STATE_IDLE:
            /* Throttled skip-reason log: at most once every 10s */
            {
                static uint32_t s_last_skip_log = 0;
                if ((now - s_last_skip_log) >= 10000) {
                    if (LoRaWANTxInProgress) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: TX in progress");
                        s_last_skip_log = now;
                    } else if (lorawan_cmd_queue_count > 0) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: ACK queue=%u", (unsigned)lorawan_cmd_queue_count);
                        s_last_skip_log = now;
                    } else if ((now - LoRaWANLastUplinkTime) < LORAWAN_UPLINK_INTERVAL_MS) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: wait %lums", (unsigned long)(LORAWAN_UPLINK_INTERVAL_MS - (now - LoRaWANLastUplinkTime)));
                        s_last_skip_log = now;
                    }
                }
            }

            if (!LoRaWANTxInProgress && lorawan_cmd_queue_count == 0 &&
                (now - LoRaWANLastUplinkTime) >= LORAWAN_UPLINK_INTERVAL_MS) {

                /* Gateway time sync piggyback */
                bool need_ts = false;
                if (!g_gateway_time_first_sync_done && !g_gateway_time_sync_requested) {
                    if (g_time_sync_retry_count < LORAWAN_TIME_SYNC_MAX_RETRIES) need_ts = true;
                    else {
                        static uint32_t s_bo = 0;
                        if (now - s_bo >= 600000) { need_ts = true; g_time_sync_retry_count = 0; s_bo = now; }
                    }
                } else if (g_gateway_time_first_sync_done && !g_gateway_time_sync_requested) {
                    time_t ne = time(NULL);
                    if (ne > 1000000000 && (ne - g_last_gateway_time_sync_epoch) >= LORAWAN_TIME_SYNC_INTERVAL_SEC) {
                        need_ts = true; g_time_sync_retry_count = 0;
                    }
                }
                if (need_ts) {
                    MlmeReq_t tr; tr.Type = MLME_DEVICE_TIME;
                    if (LoRaMacMlmeRequest(&tr) == LORAMAC_STATUS_OK)
                        g_gateway_time_sync_requested = true;
                }

                int plen = lorawan_build_binary_payload(LoRaWANDataBuffer, LORAWAN_MAX_PAYLOAD_SIZE);
                bool conf = g_gateway_time_sync_requested ? true : LORAWAN_USE_CONFIRMED;

                LoRaMacStatus_t tx = lorawan_send_uplink(LoRaWANDataBuffer, plen, LORAWAN_APP_PORT, conf);
                if (tx == LORAMAC_STATUS_OK) {
                    ESP_LOGI(TAG_LORA, LOG_UL "⬆ PERIODIC UPLINK  %u bytes  conf=%d  fcnt=%lu" LOG_RST,
                             (unsigned)plen, conf, (unsigned long)LoRaWANUplinkCounter);
                    if (g_immediate_telemetry_pending > 0) {
                        g_immediate_telemetry_pending--;
                        /* Keep timer at 0 so next send fires immediately */
                        LoRaWANLastUplinkTime = (g_immediate_telemetry_pending > 0) ? 0 : now;
                    } else {
                        LoRaWANLastUplinkTime = now;
                    }
                } else {
                    ESP_LOGW(TAG_LORA, LOG_UL "⬆ Periodic uplink failed: %s" LOG_RST, lorawan_status_to_string(tx));
                    g_immediate_telemetry_pending = 0;
                    LoRaWANLastUplinkTime = now; /* prevent rapid-fire */
                }
            }
            break;
        case LORAWAN_STATE_TX_PENDING: break;
        case LORAWAN_STATE_TX_DONE:    LoRaWANAppState = LORAWAN_STATE_IDLE; break;
        case LORAWAN_STATE_ERROR:
            LoRaWANAppState = LORAWAN_STATE_IDLE;
            LoRaWANMacProcessPending = true;
            break;
        }

        /* ── LED idle update (no animation state machine) ── */
        led_idle_update();

        /* Extra IRQ poll after processing */
        for (int i = 0; i < 5; i++) {
            if (Radio.IrqProcess) Radio.IrqProcess();
            if (LoRaWANMacProcessPending) { LoRaWANMacProcessPending = false; LoRaMacProcess(); }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

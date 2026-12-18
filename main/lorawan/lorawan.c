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
#include "fuota/fuota.h"
#include "fuota/fuota_trace.h"
#include "nvs_secure/nvs_secure.h"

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
#include "esp_system.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"
#include "nvs.h"

/* LoRaWAN Stack */
#include "board.h"
#include "board-config.h"
#include "LoRaMac.h"
#include "LoRaMacCrypto.h"
#include "LmHandler.h"
#include "Region.h"
#include "Commissioning.h"
#include "radio.h"
#include "sx126x.h"

static const char *TAG_LORA = "LoRaWAN";
#define TAG_DOWNLINK "LORA_DL"

const char *lorawan_status_to_string(LoRaMacStatus_t status);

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
#define LORAWAN_DEFAULT_USE_OTAA 1

static uint32_t LoRaDevAddr = 0x00dd71ca;

static uint8_t LoRaNwkSKey[] = {
    0x5a,0xe4,0x7b,0xd1,0x5e,0xcb,0xac,0x40,
    0x63,0xf6,0xc4,0x46,0x58,0x96,0xd0,0x75
};

static uint8_t LoRaAppSKey[] = {
    0xe3,0xd5,0x0e,0x6f,0xd7,0xdb,0x35,0xef,
    0xdc,0x55,0x11,0xee,0x31,0x35,0xdd,0xe7
};

static uint8_t LoRaDevEui[] = {
    0x8a,0xd7,0x9a,0xf0,0x72,0x54,0xc6,0xc6
};

static uint8_t LoRaJoinEui[] = {0x8a,0xd7,0x9a,0xf0,0x72,0x54,0xc6,0xc6};

static uint8_t LoRaAppKey[] = {
    0xd6,0x3b,0x80,0x83,0x6e,0x99,0x81,0xd3,
    0xb9,0xb6,0x09,0x67,0xca,0x1d,0xd4,0x2d
};

#define LORAWAN_CFG_MAGIC             0x4C574347UL
#define LORAWAN_CFG_VERSION           1U
#define LORAWAN_RX2_FREQUENCY_HZ      923200000U
#define LORAWAN_LEGACY_RX2_FREQUENCY_HZ 923300000U
#define LORAWAN_HEALTH_MAGIC          0x4C57484CUL
#define LORAWAN_HEALTH_VERSION        1U
#define LORAWAN_CFG_NAMESPACE         "lora_cfg"
#define LORAWAN_CFG_ACTIVE_KEY        "active"
#define LORAWAN_CFG_PENDING_KEY       "pending"
#define LORAWAN_CFG_PENDING_FLAG_KEY  "pending_set"
#define LORAWAN_CFG_CREDENTIALS_KEY   "credentials"
#define LORAWAN_CFG_PENDING_CREDENTIALS_KEY "cred_pending"
#define LORAWAN_HEALTH_KEY            "health"
#define LORAWAN_PROVISIONING_PORT     3U
#define LORAWAN_PROVISIONING_VERSION  1U
#define LORAWAN_BOOT_TEST_UPLINK_INTERVAL_MS 60000UL
/* Diagnostic report parts; the last one carries the firmware identity. */
#define LORAWAN_DIAGNOSTIC_PARTS      6U
#define LORAWAN_FW_ID_KEY             "fw_id"
#define LORAWAN_HEARTBEAT_INTERVAL_MS (60UL * 60UL * 1000UL)
#define LORAWAN_HEARTBEAT_TIMEOUT_MS  (2UL * 60UL * 1000UL)
#define LORAWAN_HEARTBEAT_RETRY_MS    (5UL * 60UL * 1000UL)
#define LORAWAN_HEARTBEAT_MAX_RETRIES 5U
#define LORAWAN_UPLINK_FAILURE_MS     (30UL * 60UL * 1000UL)
#define LORAWAN_MIN_UPLINK_INTERVAL_MS (60UL * 1000UL)
#define LORAWAN_RESET_STATUS_TIMEOUT_MS (30UL * 1000UL)
#define LORAWAN_MAX_UPLINK_INTERVAL_MS (24UL * 60UL * 60UL * 1000UL)

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t use_otaa;
    uint8_t adr_enabled;
    uint8_t datarate;
    uint8_t diagnostics_enabled;
    uint16_t reserved;
    uint32_t uplink_interval_ms;
    uint32_t diagnostics_interval_ms;
    uint32_t uplink_frequencies[8];
    uint32_t rx2_frequency;
    uint8_t rx2_datarate;
    uint8_t reserved_tail[3];
} lorawan_runtime_config_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t boot_count;
    uint32_t recovery_reset_count;
    uint32_t failed_confirmed_uplinks;
    uint32_t last_failure_duration_ms;
    uint32_t last_reset_reason;
    uint8_t report_pending;
    uint8_t reserved_tail[3];
} lorawan_health_state_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t dev_addr;
    uint8_t dev_eui[8];
    uint8_t join_eui[8];
    uint8_t app_key[16];
    uint8_t nwk_s_key[16];
    uint8_t app_s_key[16];
} lorawan_credentials_t;

#if defined(CONFIG_NVS_ENCRYPTION) && CONFIG_NVS_ENCRYPTION
#define LORAWAN_CREDENTIAL_STORAGE_ENABLED 1
#else
#define LORAWAN_CREDENTIAL_STORAGE_ENABLED 0
#endif

typedef enum {
    LORAWAN_TX_NORMAL = 0,
    LORAWAN_TX_HEARTBEAT,
    LORAWAN_TX_DIAGNOSTIC,
    LORAWAN_TX_RESET_STATUS
} lorawan_tx_kind_t;

typedef enum {
    LORAWAN_RESET_IDLE = 0,
    LORAWAN_RESET_PREPARE,
    LORAWAN_RESET_EXECUTE
} lorawan_reset_phase_t;

static lorawan_runtime_config_t g_lorawan_config;
static lorawan_runtime_config_t g_staged_config;
static lorawan_credentials_t g_lorawan_credentials;
static lorawan_credentials_t g_staged_credentials;
static lorawan_health_state_t g_health_state;
static uint16_t g_config_transaction_id;
static bool g_config_transaction_open;
static bool g_config_pending_boot;
static bool g_config_pending_confirm;
static bool g_config_waiting_reboot;
static bool g_staged_credentials_changed;
static bool g_pending_credentials_changed;
static uint8_t g_config_join_failures;
static uint32_t g_last_diagnostics_uplink_ms;
static uint32_t g_diagnostics_retry_ms;
static uint8_t g_diagnostic_part = 1;
static uint32_t g_last_heartbeat_ms;
static uint32_t g_heartbeat_retry_ms;
static uint16_t g_heartbeat_sequence;
static uint8_t g_heartbeat_retries;
static bool g_heartbeat_waiting;
static bool g_heartbeat_due;
static bool g_diagnostics_due;
static bool g_uplink_failure_active;
static uint32_t g_uplink_failure_started_ms;
static volatile lorawan_tx_kind_t g_current_tx_kind = LORAWAN_TX_NORMAL;
static volatile bool g_current_tx_confirmed;
static bool g_tx_stuck_reported;
static volatile bool g_reboot_after_tx_ack;
static volatile bool g_recovery_reset_requested;
static volatile lorawan_reset_phase_t g_reset_phase;
static uint32_t g_reset_status_retry_ms;
static uint32_t g_reset_status_deadline_ms;
static uint32_t g_reset_execute_at_ms;
static uint32_t g_device_boot_count;
static esp_reset_reason_t g_boot_reset_reason;
static uint16_t g_reset_command_transaction_id;
static uint8_t g_reset_reason_code;
static bool g_motor_reset_prepared;
static bool g_boot_recovery_pending;
static bool g_diagnostic_report_pending;

#define LORAWAN_NUM_ALLOWED_CHANNELS 8U

static const uint32_t LORAWAN_ALLOWED_CHANNELS[LORAWAN_NUM_ALLOWED_CHANNELS] = {
    923500000U, /* Ch 0: AS923 Default 1 */
    923400000U, /* Ch 1: AS923 Default 2 */
    923200000U, /* Ch 2: RX2 / Multicast */
    923700000U, /* Ch 3 */
    924200000U, /* Ch 4 */
    924400000U, /* Ch 5 */
    924600000U, /* Ch 6 */
    924800000U  /* Ch 7 */
};

static bool lorawan_apply_uplink_channel_mask(const uint32_t *frequencies,
                                               size_t frequency_count)
{
    uint16_t channels_mask = 0;

    for (size_t i = 0; i < frequency_count; i++) {
        if (frequencies[i] == 0) continue;
        bool found = false;
        for (uint8_t ch_idx = 0; ch_idx < LORAWAN_NUM_ALLOWED_CHANNELS; ch_idx++) {
            if (frequencies[i] == LORAWAN_ALLOWED_CHANNELS[ch_idx]) {
                channels_mask |= (uint16_t)(1U << ch_idx);
                found = true;
                break;
            }
        }
        if (!found) {
            return false;
        }
    }

    MibRequestConfirm_t mib = {0};
    mib.Type = MIB_CHANNELS_MASK;
    mib.Param.ChannelsMask = &channels_mask;
    LoRaMacStatus_t status = LoRaMacMibSetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG_LORA, "Failed to apply uplink channel mask 0x%04X: %s",
                 (unsigned)channels_mask, lorawan_status_to_string(status));
        return false;
    }

    mib.Type = MIB_CHANNELS_DEFAULT_MASK;
    mib.Param.ChannelsDefaultMask = &channels_mask;
    status = LoRaMacMibSetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG_LORA, "Failed to apply default uplink channel mask 0x%04X: %s",
                 (unsigned)channels_mask, lorawan_status_to_string(status));
        return false;
    }

    ESP_LOGI(TAG_LORA, "Uplink channel mask applied: 0x%04X",
             (unsigned)channels_mask);
    return true;
}

static void lorawan_config_set_defaults(lorawan_runtime_config_t *config) {
    memset(config, 0, sizeof(*config));
    config->magic = LORAWAN_CFG_MAGIC;
    config->version = LORAWAN_CFG_VERSION;
    config->use_otaa = LORAWAN_DEFAULT_USE_OTAA;
    config->adr_enabled = 1;
    config->datarate = DR_5;
    config->uplink_interval_ms = LORAWAN_UPLINK_INTERVAL_MS;
    config->diagnostics_interval_ms = LORAWAN_HEARTBEAT_INTERVAL_MS;
    memcpy(config->uplink_frequencies, LORAWAN_ALLOWED_CHANNELS,
           sizeof(config->uplink_frequencies));
    config->rx2_frequency = LORAWAN_RX2_FREQUENCY_HZ;
    config->rx2_datarate = DR_2;
}

static bool lorawan_config_is_valid(const lorawan_runtime_config_t *config) {
    if (config->magic != LORAWAN_CFG_MAGIC ||
        config->version != LORAWAN_CFG_VERSION ||
        config->use_otaa > 1 ||
        config->adr_enabled > 1 ||
        config->diagnostics_enabled > 1 ||
        config->datarate > DR_5 ||
        config->rx2_datarate != DR_2 ||
        (config->rx2_frequency != LORAWAN_RX2_FREQUENCY_HZ &&
         config->rx2_frequency != LORAWAN_LEGACY_RX2_FREQUENCY_HZ) ||
        config->uplink_interval_ms < LORAWAN_MIN_UPLINK_INTERVAL_MS ||
        config->uplink_interval_ms > LORAWAN_MAX_UPLINK_INTERVAL_MS ||
        config->diagnostics_interval_ms < LORAWAN_MIN_UPLINK_INTERVAL_MS ||
        config->diagnostics_interval_ms > LORAWAN_MAX_UPLINK_INTERVAL_MS) {
        return false;
    }
    uint32_t enabled_channel_count = 0;
    for (size_t i = 0; i < LORAWAN_NUM_ALLOWED_CHANNELS; i++) {
        uint32_t frequency = config->uplink_frequencies[i];
        if (frequency == 0) continue;
        enabled_channel_count++;
        bool allowed = false;
        for (size_t j = 0; j < LORAWAN_NUM_ALLOWED_CHANNELS; j++) {
            if (frequency == LORAWAN_ALLOWED_CHANNELS[j]) {
                allowed = true;
                break;
            }
        }
        if (!allowed) return false;
        for (size_t j = i + 1; j < LORAWAN_NUM_ALLOWED_CHANNELS; j++) {
            if (config->uplink_frequencies[j] != 0 &&
                frequency == config->uplink_frequencies[j]) {
                return false;
            }
        }
    }
    return enabled_channel_count > 0;
}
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

bool LmHandlerIsBusy(void)
{
    return !lorawan_ready || LoRaMacIsBusy() || LoRaWANTxInProgress ||
           LoRaWANAppState != LORAWAN_STATE_IDLE;
}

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

/* ABP only. Writing NVS on every frame wears the flash (an uplink and an ACK
 * every minute). The uplink counter is saved every LORAWAN_FCNT_UP_SAVE_STEP
 * frames and skipped forward by the same step on boot, so a counter value is
 * never reused. The downlink counter is saved at once for any frame carrying
 * data or MAC commands (no command can be replayed after a reboot) and every
 * LORAWAN_FCNT_DOWN_SAVE_STEP frames for empty ACKs. */
#define LORAWAN_FCNT_UP_SAVE_STEP   32U
#define LORAWAN_FCNT_DOWN_SAVE_STEP 16U
static uint32_t g_fcnt_up_saved;
static uint32_t g_fcnt_down_saved;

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

#define LORAWAN_NVS_DEV_NONCE                    "dev_nonce"
/* ChirpStack has already reported DevNonce 1 as used for this device. */
#define LORAWAN_DEV_NONCE_LAST_USED_INITIAL      1U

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

/* ══════════════════════════════════════════════════════════════
 *  UTILITY
 * ══════════════════════════════════════════════════════════════ */

static uint32_t lorawan_get_current_time_ms(void) {
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static void lorawan_credentials_set_defaults(lorawan_credentials_t *credentials) {
    memset(credentials, 0, sizeof(*credentials));
    credentials->magic = LORAWAN_CFG_MAGIC;
    credentials->version = LORAWAN_CFG_VERSION;
    credentials->dev_addr = LoRaDevAddr;
    memcpy(credentials->dev_eui, LoRaDevEui, sizeof(credentials->dev_eui));
    memcpy(credentials->join_eui, LoRaJoinEui, sizeof(credentials->join_eui));
    memcpy(credentials->app_key, LoRaAppKey, sizeof(credentials->app_key));
    memcpy(credentials->nwk_s_key, LoRaNwkSKey, sizeof(credentials->nwk_s_key));
    memcpy(credentials->app_s_key, LoRaAppSKey, sizeof(credentials->app_s_key));
}

#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
static bool lorawan_credentials_are_valid(const lorawan_credentials_t *credentials) {
    if (credentials->magic != LORAWAN_CFG_MAGIC ||
        credentials->version != LORAWAN_CFG_VERSION ||
        credentials->dev_addr == 0) {
        return false;
    }

    uint8_t dev_eui_or = 0;
    uint8_t join_eui_or = 0;
    uint8_t app_key_or = 0;
    uint8_t nwk_key_or = 0;
    uint8_t app_s_key_or = 0;
    for (size_t i = 0; i < 8; i++) {
        dev_eui_or |= credentials->dev_eui[i];
        join_eui_or |= credentials->join_eui[i];
    }
    for (size_t i = 0; i < 16; i++) {
        app_key_or |= credentials->app_key[i];
        nwk_key_or |= credentials->nwk_s_key[i];
        app_s_key_or |= credentials->app_s_key[i];
    }
    return dev_eui_or != 0 && join_eui_or != 0 && app_key_or != 0 &&
           nwk_key_or != 0 && app_s_key_or != 0;
}
#endif

static void lorawan_credentials_apply(const lorawan_credentials_t *credentials) {
    LoRaDevAddr = credentials->dev_addr;
    memcpy(LoRaDevEui, credentials->dev_eui, sizeof(LoRaDevEui));
    memcpy(LoRaJoinEui, credentials->join_eui, sizeof(LoRaJoinEui));
    memcpy(LoRaAppKey, credentials->app_key, sizeof(LoRaAppKey));
    memcpy(LoRaNwkSKey, credentials->nwk_s_key, sizeof(LoRaNwkSKey));
    memcpy(LoRaAppSKey, credentials->app_s_key, sizeof(LoRaAppSKey));
}

#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
static bool lorawan_credentials_read_blob(nvs_handle_t handle, const char *key,
                                          lorawan_credentials_t *credentials,
                                          bool *found) {
    *found = false;
    size_t size = sizeof(*credentials);
    esp_err_t err = nvs_get_blob(handle, key, credentials, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) return true;
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to read credential record '%s': %d",
                 key, (int)err);
        return false;
    }
    *found = true;
    if (size != sizeof(*credentials) ||
        !lorawan_credentials_are_valid(credentials)) {
        ESP_LOGE(TAG_LORA, "Stored credential record '%s' is invalid", key);
        return false;
    }
    return true;
}
#endif

static bool lorawan_config_read_blob(nvs_handle_t handle, const char *key,
                                     lorawan_runtime_config_t *config,
                                     bool *found, bool *invalid) {
    *found = false;
    if (invalid != NULL) {
        *invalid = false;
    }
    size_t size = sizeof(*config);
    esp_err_t err = nvs_get_blob(handle, key, config, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) return true;
    if (err == ESP_ERR_NVS_INVALID_LENGTH ||
        err == ESP_ERR_NVS_TYPE_MISMATCH) {
        if (invalid != NULL) {
            *invalid = true;
        }
        ESP_LOGE(TAG_LORA,
                 "Stored LoRaWAN configuration '%s' has an incompatible NVS type or size",
                 key);
        return false;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to read LoRaWAN configuration '%s': %d",
                 key, (int)err);
        return false;
    }
    *found = true;
    if (size != sizeof(*config)) {
        if (invalid != NULL) {
            *invalid = true;
        }
        ESP_LOGE(TAG_LORA,
                 "Stored LoRaWAN configuration '%s' has size %u; expected %u",
                 key, (unsigned)size, (unsigned)sizeof(*config));
        return false;
    }
    if (!lorawan_config_is_valid(config)) {
        if (invalid != NULL) {
            *invalid = true;
        }
        ESP_LOGE(TAG_LORA,
                 "Stored LoRaWAN configuration '%s' has invalid field values",
                 key);
        return false;
    }
    if (config->rx2_frequency == LORAWAN_LEGACY_RX2_FREQUENCY_HZ) {
        config->rx2_frequency = LORAWAN_RX2_FREQUENCY_HZ;
        ESP_LOGI(TAG_LORA, "Migrated stored RX2 frequency to 923.2 MHz");
    }
    return true;
}

static void lorawan_credentials_apply(const lorawan_credentials_t *credentials);

static bool lorawan_config_load(void) {
    lorawan_config_set_defaults(&g_lorawan_config);
    lorawan_credentials_set_defaults(&g_lorawan_credentials);
    g_config_pending_boot = false;
    g_config_pending_confirm = false;
    g_config_waiting_reboot = false;
    g_pending_credentials_changed = false;

    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG_LORA, "No persisted LoRaWAN configuration; using firmware defaults");
        return true;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open LoRaWAN config NVS: %d", (int)err);
        return false;
    }

    lorawan_runtime_config_t stored;
    bool found = false;
    bool invalid = false;
    if (!lorawan_config_read_blob(handle, LORAWAN_CFG_ACTIVE_KEY, &stored,
                                  &found, &invalid)) {
        if (!invalid) {
            nvs_close(handle);
            return false;
        }

        err = nvs_erase_key(handle, LORAWAN_CFG_ACTIVE_KEY);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        if (err != ESP_OK) {
            nvs_close(handle);
            ESP_LOGE(TAG_LORA,
                     "Failed to erase invalid active LoRaWAN configuration: %d",
                     (int)err);
            return false;
        }
        found = false;
        ESP_LOGW(TAG_LORA,
                 "Removed only invalid active LoRaWAN config; defaults remain available");
    }
    if (found) g_lorawan_config = stored;

#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
    lorawan_credentials_t stored_credentials;
    if (!lorawan_credentials_read_blob(handle, LORAWAN_CFG_CREDENTIALS_KEY,
                                       &stored_credentials, &found)) {
        nvs_close(handle);
        return false;
    }
    if (found) {
        g_lorawan_credentials = stored_credentials;
    }
#endif

    uint8_t pending = 0;
    err = nvs_get_u8(handle, LORAWAN_CFG_PENDING_FLAG_KEY, &pending);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(handle);
        ESP_LOGE(TAG_LORA, "Failed to read pending LoRaWAN config flag: %d", (int)err);
        return false;
    }
    if (pending == 1) {
        if (!lorawan_config_read_blob(handle, LORAWAN_CFG_PENDING_KEY, &stored,
                                      &found, NULL)) {
            nvs_close(handle);
            return false;
        }
        if (found) {
            g_lorawan_config = stored;
            g_config_pending_boot = true;
            g_config_pending_confirm = true;
            g_config_waiting_reboot = true;
#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
            if (!lorawan_credentials_read_blob(handle,
                    LORAWAN_CFG_PENDING_CREDENTIALS_KEY, &stored_credentials,
                    &found)) {
                nvs_close(handle);
                return false;
            }
            if (found) {
                g_lorawan_credentials = stored_credentials;
                g_pending_credentials_changed = true;
            }
#endif
            ESP_LOGW(TAG_LORA, "Applying staged LoRaWAN configuration for this boot");
        } else {
            ESP_LOGE(TAG_LORA, "Pending LoRaWAN config is invalid; refusing to apply it");
            nvs_close(handle);
            return false;
        }
    } else if (pending > 1) {
        nvs_close(handle);
        ESP_LOGE(TAG_LORA, "Pending LoRaWAN config flag has invalid value");
        return false;
    }
    nvs_close(handle);
    lorawan_credentials_apply(&g_lorawan_credentials);
    return true;
}

/* Firmware identity = app version (version.txt) + first 8 hex digits of the
 * ELF SHA-256. The hash differs between any two builds, even when someone
 * forgets to bump version.txt. */
static char g_fw_elf_id[9];

static const char *lorawan_fw_elf_id(void) {
    if (g_fw_elf_id[0] == '\0') {
        esp_app_get_elf_sha256(g_fw_elf_id, sizeof(g_fw_elf_id));
    }
    return g_fw_elf_id;
}

/* True when this image has not yet reported itself over LoRaWAN. */
static bool lorawan_fw_id_changed(void) {
    nvs_handle_t handle;
    char stored[sizeof(g_fw_elf_id)] = {0};
    size_t length = sizeof(stored);
    if (nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) return true;
    esp_err_t err = nvs_get_str(handle, LORAWAN_FW_ID_KEY, stored, &length);
    nvs_close(handle);
    return err != ESP_OK || strcmp(stored, lorawan_fw_elf_id()) != 0;
}

static void lorawan_fw_id_store(void) {
    nvs_handle_t handle;
    if (nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return;
    if (nvs_set_str(handle, LORAWAN_FW_ID_KEY, lorawan_fw_elf_id()) == ESP_OK)
        nvs_commit(handle);
    nvs_close(handle);
}

static bool lorawan_health_store(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, LORAWAN_HEALTH_KEY, &g_health_state,
                           sizeof(g_health_state));
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to persist LoRaWAN health state: %d", (int)err);
        return false;
    }
    return true;
}

static bool lorawan_health_load_and_count_boot(void) {
    memset(&g_health_state, 0, sizeof(g_health_state));
    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        g_health_state.magic = LORAWAN_HEALTH_MAGIC;
        g_health_state.version = LORAWAN_HEALTH_VERSION;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open LoRaWAN health state: %d", (int)err);
        return false;
    } else {
        size_t size = sizeof(g_health_state);
        err = nvs_get_blob(handle, LORAWAN_HEALTH_KEY, &g_health_state, &size);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            memset(&g_health_state, 0, sizeof(g_health_state));
            g_health_state.magic = LORAWAN_HEALTH_MAGIC;
            g_health_state.version = LORAWAN_HEALTH_VERSION;
        } else if (err != ESP_OK || size != sizeof(g_health_state) ||
                   g_health_state.magic != LORAWAN_HEALTH_MAGIC ||
                   g_health_state.version != LORAWAN_HEALTH_VERSION) {
            nvs_close(handle);
            ESP_LOGE(TAG_LORA, "Persisted LoRaWAN health state is invalid");
            return false;
        }
        nvs_close(handle);
    }

    g_health_state.boot_count++;
    g_device_boot_count = g_health_state.boot_count;
    g_diagnostic_report_pending = g_health_state.report_pending != 0;
    g_diagnostics_due = g_diagnostic_report_pending;
    return lorawan_health_store();
}

static bool lorawan_config_promote_pending(void) {
    if (!g_config_pending_confirm) return true;

    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, LORAWAN_CFG_ACTIVE_KEY, &g_lorawan_config,
                           sizeof(g_lorawan_config));
#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
        if (err == ESP_OK && g_pending_credentials_changed) {
            err = nvs_set_blob(handle, LORAWAN_CFG_CREDENTIALS_KEY,
                               &g_lorawan_credentials, sizeof(g_lorawan_credentials));
        }
        if (err == ESP_OK && g_pending_credentials_changed) {
            esp_err_t erase_err = nvs_erase_key(handle,
                                                LORAWAN_CFG_PENDING_CREDENTIALS_KEY);
            if (erase_err != ESP_OK && erase_err != ESP_ERR_NVS_NOT_FOUND)
                err = erase_err;
        }
#endif
        if (err == ESP_OK) {
            esp_err_t erase_err = nvs_erase_key(handle, LORAWAN_CFG_PENDING_KEY);
            if (erase_err != ESP_OK && erase_err != ESP_ERR_NVS_NOT_FOUND)
                err = erase_err;
        }
        if (err == ESP_OK) {
            esp_err_t erase_err = nvs_erase_key(handle, LORAWAN_CFG_PENDING_FLAG_KEY);
            if (erase_err != ESP_OK && erase_err != ESP_ERR_NVS_NOT_FOUND)
                err = erase_err;
        }
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to promote staged LoRaWAN config: %d", (int)err);
        return false;
    }

    g_config_pending_boot = false;
    g_config_pending_confirm = false;
    g_config_waiting_reboot = false;
    g_pending_credentials_changed = false;
    ESP_LOGI(TAG_LORA, "Staged LoRaWAN config is now active");
    return true;
}

static bool lorawan_config_rollback_pending(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to open LoRaWAN config for rollback: %d", (int)err);
        return false;
    }

    lorawan_runtime_config_t previous;
    bool have_previous = false;
    if (!lorawan_config_read_blob(handle, LORAWAN_CFG_ACTIVE_KEY, &previous,
                                  &have_previous, NULL)) {
        nvs_close(handle);
        return false;
    }
    if (have_previous) {
        g_lorawan_config = previous;
    } else {
        lorawan_config_set_defaults(&g_lorawan_config);
    }
#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
    lorawan_credentials_t previous_credentials;
    bool have_previous_credentials = false;
    if (!lorawan_credentials_read_blob(handle, LORAWAN_CFG_CREDENTIALS_KEY,
                                       &previous_credentials,
                                       &have_previous_credentials)) {
        nvs_close(handle);
        return false;
    }
    if (have_previous_credentials) {
        g_lorawan_credentials = previous_credentials;
        lorawan_credentials_apply(&g_lorawan_credentials);
    } else {
        lorawan_credentials_set_defaults(&g_lorawan_credentials);
        lorawan_credentials_apply(&g_lorawan_credentials);
    }
    esp_err_t credential_erase_err =
        nvs_erase_key(handle, LORAWAN_CFG_PENDING_CREDENTIALS_KEY);
    if (credential_erase_err != ESP_OK &&
        credential_erase_err != ESP_ERR_NVS_NOT_FOUND) {
        err = credential_erase_err;
    }
#endif
    if (err == ESP_OK) {
        err = nvs_erase_key(handle, LORAWAN_CFG_PENDING_KEY);
        if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    }
    if (err == ESP_OK) {
        esp_err_t erase_err = nvs_erase_key(handle, LORAWAN_CFG_PENDING_FLAG_KEY);
        if (erase_err != ESP_OK && erase_err != ESP_ERR_NVS_NOT_FOUND)
            err = erase_err;
    }
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to clear staged LoRaWAN config: %d", (int)err);
        return false;
    }

    g_config_pending_boot = false;
    g_config_pending_confirm = false;
    g_config_waiting_reboot = false;
    g_config_join_failures = 0;
    g_pending_credentials_changed = false;
    g_staged_credentials_changed = false;
    g_reset_reason_code = 4;
    g_recovery_reset_requested = true;
    ESP_LOGE(TAG_LORA, "Staged configuration failed to join; rolling back on reboot");
    return true;
}

const char* lorawan_status_to_string(LoRaMacStatus_t s) {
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

const char* lorawan_event_status_to_string(LoRaMacEventInfoStatus_t status) {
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

enum {
    PROVISION_BEGIN = 0x01,
    PROVISION_SET_PARAMETER = 0x02,
    PROVISION_COMMIT = 0x03,
    PROVISION_ABORT = 0x04,
    PROVISION_REBOOT = 0x05,
    PROVISION_HEARTBEAT_ACK = 0x06,
    PROVISION_REQUEST_STATUS = 0x07
};

enum {
    PARAM_ACTIVATION_MODE = 0x01,
    PARAM_ADR_ENABLED = 0x02,
    PARAM_DATARATE = 0x03,
    PARAM_UPLINK_INTERVAL = 0x10,
    PARAM_DIAGNOSTICS_ENABLED = 0x11,
    PARAM_DIAGNOSTICS_INTERVAL = 0x12,
    PARAM_UPLINK_CHANNELS = 0x20,
    PARAM_RX2_CONFIGURATION = 0x21,
    PARAM_DEV_EUI = 0x30,
    PARAM_JOIN_EUI = 0x31,
    PARAM_APP_KEY = 0x32,
    PARAM_DEV_ADDR = 0x33,
    PARAM_NWK_S_KEY = 0x34,
    PARAM_APP_S_KEY = 0x35
};

enum {
    PROVISION_RESULT_OK = 0,
    PROVISION_RESULT_BAD_FRAME = 1,
    PROVISION_RESULT_BAD_TRANSACTION = 2,
    PROVISION_RESULT_INVALID_VALUE = 3,
    PROVISION_RESULT_SECURE_STORAGE_REQUIRED = 4,
    PROVISION_RESULT_STORAGE_ERROR = 5,
    PROVISION_RESULT_REBOOT_REQUIRED = 6
};

static void lorawan_queue_provisioning_result(uint8_t opcode, uint16_t transaction_id,
                                               uint8_t parameter_id, uint8_t result) {
    char payload[112];
    snprintf(payload, sizeof(payload),
             "{\"cfgVersion\":1,\"cfgCmd\":%u,\"cfgTxn\":%u,\"cfgParam\":%u,\"cfgResult\":%u}",
             opcode, transaction_id, parameter_id, result);
    lorawan_queue_cmd_response_with_sends(payload, 1);
}

static uint32_t lorawan_read_u32_le(const uint8_t *bytes) {
    return (uint32_t)bytes[0] |
           ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) |
           ((uint32_t)bytes[3] << 24);
}

static bool lorawan_config_radio_changed(const lorawan_runtime_config_t *left,
                                         const lorawan_runtime_config_t *right) {
    return left->use_otaa != right->use_otaa ||
           left->adr_enabled != right->adr_enabled ||
           left->datarate != right->datarate ||
           left->rx2_frequency != right->rx2_frequency ||
           left->rx2_datarate != right->rx2_datarate ||
           memcmp(left->uplink_frequencies, right->uplink_frequencies,
                  sizeof(left->uplink_frequencies)) != 0;
}

static bool lorawan_config_commit_staged(void) {
    if (!g_config_transaction_open ||
        !lorawan_config_is_valid(&g_staged_config)) {
        return false;
    }

#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
    if (g_staged_credentials_changed &&
        !lorawan_credentials_are_valid(&g_staged_credentials)) {
        return false;
    }
#else
    if (g_staged_credentials_changed) return false;
#endif

    if (g_config_waiting_reboot) return false;

    bool radio_changed = lorawan_config_radio_changed(&g_lorawan_config,
                                                      &g_staged_config) ||
                         g_staged_credentials_changed;
    lorawan_runtime_config_t active_config = g_staged_config;
    if (radio_changed) {
        active_config.use_otaa = g_lorawan_config.use_otaa;
        active_config.adr_enabled = g_lorawan_config.adr_enabled;
        active_config.datarate = g_lorawan_config.datarate;
        memcpy(active_config.uplink_frequencies,
               g_lorawan_config.uplink_frequencies,
               sizeof(active_config.uplink_frequencies));
        active_config.rx2_frequency = g_lorawan_config.rx2_frequency;
        active_config.rx2_datarate = g_lorawan_config.rx2_datarate;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(LORAWAN_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, LORAWAN_CFG_ACTIVE_KEY,
                           &active_config, sizeof(active_config));
        if (err == ESP_OK && radio_changed) {
            err = nvs_set_blob(handle, LORAWAN_CFG_PENDING_KEY,
                               &g_staged_config, sizeof(g_staged_config));
        }
#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
        if (err == ESP_OK && radio_changed && g_staged_credentials_changed) {
            err = nvs_set_blob(handle, LORAWAN_CFG_PENDING_CREDENTIALS_KEY,
                               &g_staged_credentials, sizeof(g_staged_credentials));
        }
#endif
        if (err == ESP_OK && radio_changed) {
            err = nvs_set_u8(handle, LORAWAN_CFG_PENDING_FLAG_KEY, 1);
        }
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "Failed to commit LoRaWAN configuration: %d", (int)err);
        return false;
    }

    g_lorawan_config = active_config;
    g_config_waiting_reboot = radio_changed;
    if (radio_changed)
        g_pending_credentials_changed = g_staged_credentials_changed;
    g_last_diagnostics_uplink_ms = 0;
    g_config_transaction_open = false;
    g_staged_credentials_changed = false;
    ESP_LOGI(TAG_LORA, "LoRaWAN configuration committed; reboot required=%s",
             radio_changed ? "yes" : "no");
    return true;
}

static uint8_t lorawan_config_set_parameter(uint8_t parameter_id,
                                           const uint8_t *value, uint8_t length) {
    if (!g_config_transaction_open) return PROVISION_RESULT_BAD_TRANSACTION;

    switch (parameter_id) {
    case PARAM_ACTIVATION_MODE:
        if (length != 1 || value[0] > 1) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.use_otaa = value[0];
        break;
    case PARAM_ADR_ENABLED:
        if (length != 1 || value[0] > 1) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.adr_enabled = value[0];
        break;
    case PARAM_DATARATE:
        if (length != 1 || value[0] > DR_5) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.datarate = value[0];
        break;
    case PARAM_UPLINK_INTERVAL: {
        if (length != 4) return PROVISION_RESULT_INVALID_VALUE;
        uint32_t seconds = lorawan_read_u32_le(value);
        if (seconds < 60 || seconds > 86400) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.uplink_interval_ms = seconds * 1000U;
        break;
    }
    case PARAM_DIAGNOSTICS_ENABLED:
        if (length != 1 || value[0] > 1) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.diagnostics_enabled = value[0];
        break;
    case PARAM_DIAGNOSTICS_INTERVAL: {
        if (length != 4) return PROVISION_RESULT_INVALID_VALUE;
        uint32_t seconds = lorawan_read_u32_le(value);
        if (seconds < 60 || seconds > 86400) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.diagnostics_interval_ms = seconds * 1000U;
        break;
    }
    case PARAM_UPLINK_CHANNELS:
        if (length != sizeof(g_staged_config.uplink_frequencies))
            return PROVISION_RESULT_INVALID_VALUE;
        uint32_t enabled_channel_count = 0;
        for (size_t i = 0; i < LORAWAN_NUM_ALLOWED_CHANNELS; i++) {
            uint32_t frequency = lorawan_read_u32_le(value + i * 4);
            g_staged_config.uplink_frequencies[i] = frequency;
            if (frequency != 0) enabled_channel_count++;
        }
        if (enabled_channel_count == 0) {
            return PROVISION_RESULT_INVALID_VALUE;
        }
        break;
    case PARAM_RX2_CONFIGURATION:
        if (length != 5) return PROVISION_RESULT_INVALID_VALUE;
        g_staged_config.rx2_frequency = lorawan_read_u32_le(value);
        g_staged_config.rx2_datarate = value[4];
        if (g_staged_config.rx2_frequency != LORAWAN_RX2_FREQUENCY_HZ ||
            g_staged_config.rx2_datarate != DR_2) {
            return PROVISION_RESULT_INVALID_VALUE;
        }
        break;
    case PARAM_DEV_EUI:
    case PARAM_JOIN_EUI:
    case PARAM_APP_KEY:
    case PARAM_DEV_ADDR:
    case PARAM_NWK_S_KEY:
    case PARAM_APP_S_KEY:
#if LORAWAN_CREDENTIAL_STORAGE_ENABLED
        /* Built with encryption, but NVS may still be plaintext this boot
         * (migration deferred while an OTA image is pending verification). */
        if (!nvs_secure_storage_is_encrypted()) {
            return PROVISION_RESULT_SECURE_STORAGE_REQUIRED;
        }
        if ((parameter_id == PARAM_DEV_EUI || parameter_id == PARAM_JOIN_EUI) &&
            length == 8) {
            uint8_t *target = (parameter_id == PARAM_DEV_EUI)
                ? g_staged_credentials.dev_eui : g_staged_credentials.join_eui;
            memcpy(target, value, 8);
        } else if ((parameter_id == PARAM_APP_KEY ||
                    parameter_id == PARAM_NWK_S_KEY ||
                    parameter_id == PARAM_APP_S_KEY) && length == 16) {
            uint8_t *target = parameter_id == PARAM_APP_KEY
                ? g_staged_credentials.app_key
                : parameter_id == PARAM_NWK_S_KEY
                    ? g_staged_credentials.nwk_s_key
                    : g_staged_credentials.app_s_key;
            memcpy(target, value, 16);
        } else if (parameter_id == PARAM_DEV_ADDR && length == 4) {
            g_staged_credentials.dev_addr = lorawan_read_u32_le(value);
        } else {
            return PROVISION_RESULT_INVALID_VALUE;
        }
        g_staged_credentials_changed = true;
        break;
#else
        (void)value;
        (void)length;
        return PROVISION_RESULT_SECURE_STORAGE_REQUIRED;
#endif
    default:
        return PROVISION_RESULT_INVALID_VALUE;
    }
    return PROVISION_RESULT_OK;
}

static void lorawan_handle_provisioning_downlink(const uint8_t *buffer,
                                                 uint8_t size) {
    if (size < 4 || buffer[0] != LORAWAN_PROVISIONING_VERSION) {
        lorawan_queue_provisioning_result(0, 0, 0, PROVISION_RESULT_BAD_FRAME);
        return;
    }

    uint8_t opcode = buffer[1];
    uint16_t transaction_id = ((uint16_t)buffer[2] << 8) | buffer[3];
    uint8_t parameter_id = (size > 4) ? buffer[4] : 0;
    uint8_t result = PROVISION_RESULT_BAD_FRAME;

    switch (opcode) {
    case PROVISION_BEGIN:
        if (size != 4 || g_config_transaction_open || g_config_waiting_reboot) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        g_staged_config = g_lorawan_config;
        g_staged_credentials = g_lorawan_credentials;
        g_staged_credentials_changed = false;
        g_config_transaction_id = transaction_id;
        g_config_transaction_open = true;
        result = PROVISION_RESULT_OK;
        break;

    case PROVISION_SET_PARAMETER:
        if (size < 6 || !g_config_transaction_open ||
            transaction_id != g_config_transaction_id ||
            (uint16_t)(6U + buffer[5]) != size) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        parameter_id = buffer[4];
        result = lorawan_config_set_parameter(parameter_id, buffer + 6, buffer[5]);
        break;

    case PROVISION_COMMIT:
        if (size != 4 || !g_config_transaction_open ||
            transaction_id != g_config_transaction_id) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        if (!lorawan_config_is_valid(&g_staged_config)) {
            result = PROVISION_RESULT_INVALID_VALUE;
            break;
        }
        if (!lorawan_config_commit_staged()) {
            result = PROVISION_RESULT_STORAGE_ERROR;
            break;
        }
        result = g_config_waiting_reboot ? PROVISION_RESULT_REBOOT_REQUIRED
                                         : PROVISION_RESULT_OK;
        break;

    case PROVISION_ABORT:
        if (size != 4 || !g_config_transaction_open ||
            transaction_id != g_config_transaction_id) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        g_config_transaction_open = false;
        g_staged_credentials_changed = false;
        result = PROVISION_RESULT_OK;
        break;

    case PROVISION_REBOOT:
        if (size != 4 || g_config_transaction_open) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        g_reset_command_transaction_id = transaction_id;
        g_reset_reason_code = 1;
        g_recovery_reset_requested = true;
        result = PROVISION_RESULT_OK;
        break;

    case PROVISION_HEARTBEAT_ACK:
        if (size != 4 || !g_heartbeat_waiting ||
            transaction_id != g_heartbeat_sequence) {
            result = PROVISION_RESULT_BAD_TRANSACTION;
            break;
        }
        g_heartbeat_waiting = false;
        g_heartbeat_retries = 0;
        g_heartbeat_due = false;
        g_heartbeat_retry_ms = 0;
        g_uplink_failure_active = false;
        g_uplink_failure_started_ms = 0;
        if (g_config_pending_confirm) lorawan_config_promote_pending();
        result = PROVISION_RESULT_OK;
        break;

    case PROVISION_REQUEST_STATUS:
        if (size != 4) {
            result = PROVISION_RESULT_BAD_FRAME;
            break;
        }
        g_diagnostic_part = 1;
        g_diagnostics_due = true;
        result = PROVISION_RESULT_OK;
        break;

    default:
        result = PROVISION_RESULT_BAD_FRAME;
        break;
    }

    lorawan_queue_provisioning_result(opcode, transaction_id, parameter_id, result);
}

/* ══════════════════════════════════════════════════════════════
 *  MAC CALLBACKS
 * ══════════════════════════════════════════════════════════════ */

static void LoRaWAN_OnMacProcessNotify(void) { LoRaWANMacProcessPending = true; }

/* ── McpsConfirm (TX complete) ─────────────────────────────── */
static void LoRaWAN_McpsConfirm(McpsConfirm_t *c) {
    LoRaWANTxInProgress = false;
    g_tx_stuck_reported = false;
    fuota_lorawan_on_mcps_confirm(c);

    /* Green flash = TX confirmed OK */
    led_event_flash(0, 50, 0, 500);

    ESP_LOGI(TAG_LORA, "McpsConfirm: Status=%d DR=%d Ack=%d NbTrans=%u",
             c->Status, c->Datarate, c->AckReceived, c->NbTrans);

    LoRaWANUplinkCounter = c->UpLinkCounter + 1;
    if (!g_lorawan_config.use_otaa &&
        LoRaWANUplinkCounter - g_fcnt_up_saved >= LORAWAN_FCNT_UP_SAVE_STEP) {
        lorawan_save_frame_counter(LORAWAN_NVS_FCNT_UP, LoRaWANUplinkCounter);
        g_fcnt_up_saved = LoRaWANUplinkCounter;
    }

    uint32_t now = lorawan_get_current_time_ms();
    lorawan_tx_kind_t tx_kind = g_current_tx_kind;
    bool was_confirmed = g_current_tx_confirmed;
    g_current_tx_kind = LORAWAN_TX_NORMAL;
    g_current_tx_confirmed = false;

    if (was_confirmed && c->AckReceived) {
        if (c->Status == LORAMAC_EVENT_INFO_STATUS_OK) {
            fuota_mark_confirmed_uplink_ack();
        }
        g_uplink_failure_active = false;
        g_uplink_failure_started_ms = 0;
        if (tx_kind == LORAWAN_TX_DIAGNOSTIC) {
            if (g_diagnostic_part < LORAWAN_DIAGNOSTIC_PARTS) {
                g_diagnostic_part++;
                g_diagnostics_due = true;
            } else {
                lorawan_fw_id_store();  /* version reached the server */
                g_diagnostic_part = 1;
                g_diagnostic_report_pending = false;
                g_health_state.report_pending = 0;
                g_diagnostics_due = false;
                lorawan_health_store();
            }
        }
        if (g_config_pending_confirm && !g_lorawan_config.use_otaa)
            lorawan_config_promote_pending();
    } else if (was_confirmed) {
        g_health_state.failed_confirmed_uplinks++;
        lorawan_health_store();
        if (tx_kind == LORAWAN_TX_DIAGNOSTIC) {
            g_diagnostics_due = false;
            g_diagnostics_retry_ms = now + LORAWAN_HEARTBEAT_RETRY_MS;
        }
        if (!g_uplink_failure_active) {
            g_uplink_failure_active = true;
            g_uplink_failure_started_ms = now;
        }
    }

    if (tx_kind == LORAWAN_TX_RESET_STATUS) {
        bool reset_status_acknowledged =
            c->Status == LORAMAC_EVENT_INFO_STATUS_OK && c->AckReceived;
        motor_mark_system_reset_acknowledged(reset_status_acknowledged);
        ESP_LOGW(TAG_LORA,
                 "Reset status TX complete (ack=%d); proceeding with restart",
                 reset_status_acknowledged);
        g_reset_phase = LORAWAN_RESET_EXECUTE;
        g_reset_execute_at_ms = now + 1500U;
    }
    LoRaWANAppState = LORAWAN_STATE_IDLE;
}

/* ── McpsIndication (downlink) ─────────────────────────────── */
static void LoRaWAN_McpsIndication(McpsIndication_t *ind) {
    if (ind->Status != LORAMAC_EVENT_INFO_STATUS_OK) return;
    /* Multicast frames carry the multicast group's own frame counter; only
     * unicast frames may update the device's downlink counter. */
    if (!ind->Multicast) {
        LoRaWANDownlinkCounter = ind->DownLinkCounter;
        bool carries_data = ind->Port != 0 || ind->BufferSize > 0;
        if (!g_lorawan_config.use_otaa &&
            (carries_data ||
             ind->DownLinkCounter - g_fcnt_down_saved >= LORAWAN_FCNT_DOWN_SAVE_STEP)) {
            lorawan_save_frame_counter(LORAWAN_NVS_FCNT_DOWN, ind->DownLinkCounter);
            g_fcnt_down_saved = ind->DownLinkCounter;
        }
    }

    bool fuota_fragment = fuota_is_data_fragment(ind->Port, ind->Buffer,
                                                 ind->BufferSize);
    if (fuota_fragment) {
        /* FUOTA data fragment: short white blip (they arrive back to back) */
        led_event_flash(30, 30, 30, 80);
    } else if (fuota_is_fuota_port(ind->Port)) {
        /* FUOTA control command (TS003/TS004/TS005): yellow */
        led_event_flash(50, 50, 0, 1500);
    } else {
        /* Magenta flash on any other downlink */
        led_event_flash(50, 0, 50, 1500);
    }

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
    const char *rxs = (ind->RxSlot == 0) ? "RX1" : (ind->RxSlot == 1) ? "RX2" : "RXC";
#endif
    DOWNLINK_LOGW(LOG_DL "⬇ DOWNLINK #%lu  Port:%d  %d bytes  RSSI:%d  Slot:%s" LOG_RST,
                  LoRaWANDownlinkCounter, ind->Port, ind->BufferSize, ind->Rssi, rxs);

#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
    if (ind->BufferSize > 0 && ind->Buffer) {
        if (ind->Port == LORAWAN_PROVISIONING_PORT) {
            DOWNLINK_LOGI("Provisioning command received (%u bytes); values redacted",
                          ind->BufferSize);
        } else if (fuota_is_fuota_port(ind->Port)) {
            /* Decoded by the FUOTA trace; skip hex dumps of every fragment */
        } else {
            lorawan_log_raw_downlink(ind->Buffer, ind->BufferSize);
            lorawan_log_decoded_downlink(ind->Port, ind->Buffer, ind->BufferSize);
        }
    }
#endif

    if (ind->BufferSize == 0 || !ind->Buffer) return;

    fuota_lorawan_on_mcps_indication(ind);
    if (fuota_is_fuota_port(ind->Port)) {
        return;
    }

    switch (ind->Port) {
    case LORAWAN_PROVISIONING_PORT:
        lorawan_handle_provisioning_downlink(ind->Buffer, ind->BufferSize);
        break;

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
    fuota_lorawan_on_mlme_confirm(c);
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
            g_config_join_failures = 0;
            if (g_config_pending_confirm && classStatus == LORAMAC_STATUS_OK) {
                lorawan_config_promote_pending();
            }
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
            if (g_config_pending_confirm &&
                ++g_config_join_failures >= 5) {
                lorawan_config_rollback_pending();
            }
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
            time_t gw = (time_t)st.Seconds - LORAWAN_GPS_UTC_LEAP_SECONDS;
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

static void LoRaWAN_MlmeIndication(MlmeIndication_t *m) {
    fuota_lorawan_on_mlme_indication(m);
}

/* ══════════════════════════════════════════════════════════════
 *  SEND UPLINK
 * ══════════════════════════════════════════════════════════════ */

static LoRaMacStatus_t lorawan_query_tx_possible(uint8_t size,
                                                  LoRaMacTxInfo_t *tx_info,
                                                  uint8_t *tx_datarate) {
    MibRequestConfirm_t mib = {0};
    mib.Type = MIB_CHANNELS_DATARATE;
    LoRaMacStatus_t status = LoRaMacMibGetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG_LORA, "Failed to read current uplink data rate: %s",
                 lorawan_status_to_string(status));
        return status;
    }

    uint8_t current_datarate = (uint8_t)mib.Param.ChannelsDatarate;
    status = LoRaMacQueryTxPossible(size, tx_info);
    if (status == LORAMAC_STATUS_OK) {
        *tx_datarate = current_datarate;
        return status;
    }
    if (status != LORAMAC_STATUS_LENGTH_ERROR || current_datarate >= DR_5) {
        return status;
    }

    for (uint8_t datarate = current_datarate + 1U;
         datarate <= DR_5; datarate++) {
        MibRequestConfirm_t rate_mib = {0};
        rate_mib.Type = MIB_CHANNELS_DATARATE;
        rate_mib.Param.ChannelsDatarate = datarate;
        status = LoRaMacMibSetRequestConfirm(&rate_mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGW(TAG_LORA, "Unable to test uplink DR%u: %s",
                     (unsigned)datarate, lorawan_status_to_string(status));
            break;
        }

        status = LoRaMacQueryTxPossible(size, tx_info);
        if (status == LORAMAC_STATUS_OK) {
            *tx_datarate = datarate;
            ESP_LOGW(TAG_LORA,
                     "Uplink payload %u bytes needs DR%u; raised from DR%u",
                     (unsigned)size, (unsigned)datarate,
                     (unsigned)current_datarate);
            return status;
        }
        if (status != LORAMAC_STATUS_LENGTH_ERROR) {
            break;
        }
    }

    MibRequestConfirm_t restore_mib = {0};
    restore_mib.Type = MIB_CHANNELS_DATARATE;
    restore_mib.Param.ChannelsDatarate = current_datarate;
    LoRaMacStatus_t restore_status =
        LoRaMacMibSetRequestConfirm(&restore_mib);
    if (restore_status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG_LORA, "Failed to restore uplink DR%u: %s",
                 (unsigned)current_datarate,
                 lorawan_status_to_string(restore_status));
        return restore_status;
    }

    return LoRaMacQueryTxPossible(size, tx_info);
}

static LoRaMacStatus_t lorawan_send_uplink(uint8_t *data, uint8_t size,
                                            uint8_t port, bool confirmed,
                                            lorawan_tx_kind_t tx_kind) {
    if (!lorawan_ready) return LORAMAC_STATUS_NO_NETWORK_JOINED;
    if (LoRaWANTxInProgress || LoRaMacIsBusy()) return LORAMAC_STATUS_BUSY;

    McpsReq_t req;
    LoRaMacTxInfo_t txInfo;
    uint8_t tx_datarate;

    LoRaMacStatus_t s = lorawan_query_tx_possible(size, &txInfo,
                                                   &tx_datarate);
    if (s != LORAMAC_STATUS_OK) {
        if (s == LORAMAC_STATUS_LENGTH_ERROR) {
            ESP_LOGW(TAG_LORA, "Uplink payload too large for current DR: %u > %u bytes",
                     (unsigned)size,
                     (unsigned)txInfo.MaxPossibleApplicationDataSize);
        }
        return s;
    }

    if (LoRaWANUplinkCounter > 0 && (LoRaWANUplinkCounter % LORAWAN_LINK_CHECK_INTERVAL) == 0) {
        MlmeReq_t ml; ml.Type = MLME_LINK_CHECK; LoRaMacMlmeRequest(&ml);
    }

    if (confirmed) {
        req.Type = MCPS_CONFIRMED;
        req.Req.Confirmed.fPort = port;
        req.Req.Confirmed.fBuffer = data;
        req.Req.Confirmed.fBufferSize = size;
        req.Req.Confirmed.Datarate = tx_datarate;
        req.Req.Confirmed.NbTrials = LORAWAN_CONFIRMED_UPLINK_ATTEMPTS;
    } else {
        req.Type = MCPS_UNCONFIRMED;
        req.Req.Unconfirmed.fPort = port;
        req.Req.Unconfirmed.fBuffer = data;
        req.Req.Unconfirmed.fBufferSize = size;
        req.Req.Unconfirmed.Datarate = tx_datarate;
    }

    s = LoRaMacMcpsRequest(&req);
    if (s == LORAMAC_STATUS_OK) {
        g_current_tx_kind = tx_kind;
        g_current_tx_confirmed = confirmed;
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

LoRaMacStatus_t lorawan_send_fuota_payload(uint8_t port, uint8_t *data,
                                           uint8_t size, bool confirmed) {
    if (!lorawan_ready) return LORAMAC_STATUS_NO_NETWORK_JOINED;
    if (size > 0 && data == NULL) return LORAMAC_STATUS_PARAMETER_INVALID;
    if (LoRaWANTxInProgress) return LORAMAC_STATUS_BUSY;

    LoRaMacTxInfo_t tx_info;
    uint8_t tx_datarate;
    LoRaMacStatus_t status = lorawan_query_tx_possible(
        size, &tx_info, &tx_datarate);
    if (status != LORAMAC_STATUS_OK) {
        return status;
    }

    McpsReq_t request = {0};
    if (confirmed) {
        request.Type = MCPS_CONFIRMED;
        request.Req.Confirmed.fPort = port;
        request.Req.Confirmed.fBuffer = data;
        request.Req.Confirmed.fBufferSize = size;
        request.Req.Confirmed.Datarate = tx_datarate;
        request.Req.Confirmed.NbTrials = LORAWAN_CONFIRMED_UPLINK_ATTEMPTS;
    } else {
        request.Type = MCPS_UNCONFIRMED;
        request.Req.Unconfirmed.fPort = port;
        request.Req.Unconfirmed.fBuffer = data;
        request.Req.Unconfirmed.fBufferSize = size;
        request.Req.Unconfirmed.Datarate = tx_datarate;
    }

    status = LoRaMacMcpsRequest(&request);
    if (status == LORAMAC_STATUS_OK) {
        g_current_tx_kind = LORAWAN_TX_NORMAL;
        g_current_tx_confirmed = confirmed;
        LoRaWANTxInProgress = true;
        lorawan_tx_start_time = lorawan_get_current_time_ms();
        LoRaWANAppState = LORAWAN_STATE_TX_PENDING;
    }
    return status;
}

/* ══════════════════════════════════════════════════════════════
 *  PRINT CREDENTIALS
 * ══════════════════════════════════════════════════════════════ */

static void lorawan_print_credentials(void) {
    ESP_LOGI(TAG_LORA, "Region: AS923  Activation: %s  Class C",
             g_lorawan_config.use_otaa ? "OTAA" : "ABP");
}

static uint8_t lorawan_build_heartbeat(uint8_t *buffer, size_t capacity,
                                       uint16_t sequence) {
    int length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"hb\",\"s\":%u,\"b\":%lu,\"r\":%lu}",
                          sequence,
                          (unsigned long)g_device_boot_count,
                          (unsigned long)g_health_state.recovery_reset_count);
    if (length <= 0 || (size_t)length >= capacity) return 0;
    return (uint8_t)length;
}

static uint8_t lorawan_build_diagnostic(uint8_t *buffer, size_t capacity,
                                       uint8_t part) {
    int length;
    if (part == 1) {
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"d\",\"b\":%lu,\"r\":%lu,\"q\":%u,\"h\":%u}",
                          (unsigned long)g_device_boot_count,
                          (unsigned long)g_health_state.recovery_reset_count,
                          (unsigned)g_health_state.last_reset_reason,
                          (unsigned)g_boot_reset_reason);
    } else if (part == 2) {
        uint32_t failure_seconds = g_health_state.report_pending
            ? g_health_state.last_failure_duration_ms / 1000U
            : g_uplink_failure_active
                ? (lorawan_get_current_time_ms() - g_uplink_failure_started_ms) / 1000U
                : g_health_state.last_failure_duration_ms / 1000U;
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"f\",\"n\":%lu,\"s\":%lu,\"m\":%u}",
                          (unsigned long)g_health_state.failed_confirmed_uplinks,
                          (unsigned long)failure_seconds,
                          (unsigned)motor_toggle_state);
    } else if (part == 3) {
        MibRequestConfirm_t mib = {0};
        mib.Type = MIB_CHANNELS_DATARATE;
        LoRaMacStatus_t status = LoRaMacMibGetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed to read current uplink data rate: %s",
                     lorawan_status_to_string(status));
            return 0;
        }
        uint8_t current_datarate = (uint8_t)mib.Param.ChannelsDatarate;
        mib.Type = MIB_DEVICE_CLASS;
        status = LoRaMacMibGetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed to read current device class: %s",
                     lorawan_status_to_string(status));
            return 0;
        }
        uint8_t current_class = (uint8_t)mib.Param.Class;
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"u\",\"a\":%u,\"d\":%u,\"c\":%u}",
                          (unsigned)g_lorawan_config.adr_enabled,
                          (unsigned)current_datarate,
                          (unsigned)current_class);
    } else if (part == 4) {
        MibRequestConfirm_t mib = {0};
        mib.Type = MIB_RX2_CHANNEL;
        LoRaMacStatus_t status = LoRaMacMibGetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed to read RX2 configuration: %s",
                     lorawan_status_to_string(status));
            return 0;
        }
        uint32_t rx2_frequency = mib.Param.Rx2Channel.Frequency / 1000U;
        uint8_t rx2_datarate = mib.Param.Rx2Channel.Datarate;
        mib.Type = MIB_RXC_CHANNEL;
        status = LoRaMacMibGetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed to read Class C RX configuration: %s",
                     lorawan_status_to_string(status));
            return 0;
        }
        uint32_t rxc_frequency = mib.Param.RxCChannel.Frequency / 1000U;
        uint8_t rxc_datarate = mib.Param.RxCChannel.Datarate;
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"x\",\"f\":%lu,\"d\":%u,\"c\":%lu,\"e\":%u}",
                          (unsigned long)rx2_frequency, (unsigned)rx2_datarate,
                          (unsigned long)rxc_frequency, (unsigned)rxc_datarate);
    } else if (part == 5) {
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"c\",\"v\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu]}",
                          (unsigned long)(g_lorawan_config.uplink_frequencies[0] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[1] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[2] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[3] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[4] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[5] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[6] / 1000U),
                          (unsigned long)(g_lorawan_config.uplink_frequencies[7] / 1000U));
    } else if (part == 6) {
        const esp_app_desc_t *app = esp_app_get_description();
        length = snprintf((char *)buffer, capacity,
                          "{\"t\":\"v\",\"v\":\"%.16s\",\"e\":\"%s\"}",
                          app->version, lorawan_fw_elf_id());
    } else {
        return 0;
    }

    if (length <= 0 || (size_t)length >= capacity) return 0;
    return (uint8_t)length;
}

static uint8_t lorawan_build_reset_status(uint8_t *buffer, size_t capacity) {
    static const char status[] =
        "{\"rwDevButton\":2,\"active\":false,\"status_run\":false}";
    size_t length = sizeof(status) - 1;
    if (length >= capacity) return 0;
    memcpy(buffer, status, length);
    return (uint8_t)length;
}

static void lorawan_process_boot_recovery(void) {
    if (!g_boot_recovery_pending || !lorawan_ready ||
        !atm90e32_has_valid_readings ||
        motor_toggle_state || LoRaWANTxInProgress ||
        lorawan_cmd_queue_count != 0) {
        return;
    }

    bool three_phases_valid =
        atm_voltage_a > PHASE_VOLTAGE_THRESHOLD &&
        atm_voltage_b > PHASE_VOLTAGE_THRESHOLD &&
        atm_voltage_c > PHASE_VOLTAGE_THRESHOLD;
    bool safe_to_restore = three_phases_valid && is_voltage_within_limits();
    bool restored = motor_complete_system_reset_recovery(safe_to_restore);
    if (!motor_has_pending_system_reset()) {
        g_boot_recovery_pending = false;
        g_health_state.report_pending = 1;
        g_diagnostic_report_pending = true;
        g_diagnostics_due = true;
        if (restored) {
            ESP_LOGI(TAG_LORA, "Motor restored after reset; three-phase voltage checks passed");
        } else {
            ESP_LOGW(TAG_LORA, "Motor remains OFF after reset; restore acknowledgment or voltage checks missing");
        }
        lorawan_health_store();
    }
}

static void lorawan_process_recovery_reset(uint32_t now) {
    if (g_recovery_reset_requested && g_reset_phase == LORAWAN_RESET_IDLE) {
        g_recovery_reset_requested = false;
        g_reset_phase = LORAWAN_RESET_PREPARE;
        g_motor_reset_prepared = false;
        g_reset_status_deadline_ms = 0;
    }

    if (g_reset_phase == LORAWAN_RESET_PREPARE) {
        if (!g_motor_reset_prepared) {
            if (g_reset_status_retry_ms != 0 &&
                (int32_t)(now - g_reset_status_retry_ms) < 0) {
                return;
            }
            if (!motor_prepare_for_system_reset(NULL)) {
                g_reset_status_retry_ms = now + 30000U;
                return;
            }
            g_motor_reset_prepared = true;
            g_reset_status_retry_ms = 0;
            g_reset_status_deadline_ms =
                now + LORAWAN_RESET_STATUS_TIMEOUT_MS;
            ESP_LOGW(TAG_LORA, "Preparing safe recovery reset: reason=%u txn=%u",
                     (unsigned)g_reset_reason_code,
                     (unsigned)g_reset_command_transaction_id);
        }

        if (LoRaWANTxInProgress || LoRaMacIsBusy() ||
            lorawan_cmd_queue_count != 0) {
            if ((int32_t)(now - g_reset_status_deadline_ms) >= 0) {
                ESP_LOGE(TAG_LORA,
                         "Reset status did not complete within %lu ms; restarting",
                         (unsigned long)LORAWAN_RESET_STATUS_TIMEOUT_MS);
                motor_mark_system_reset_acknowledged(false);
                g_reset_phase = LORAWAN_RESET_EXECUTE;
                g_reset_execute_at_ms = now + 1500U;
            }
            return;
        }

        uint8_t payload[96];
        uint8_t length = lorawan_build_reset_status(payload, sizeof(payload));
        if (length == 0) {
            ESP_LOGE(TAG_LORA, "Unable to build motor-off reset status uplink");
            motor_mark_system_reset_acknowledged(false);
            g_reset_phase = LORAWAN_RESET_EXECUTE;
            g_reset_execute_at_ms = now + 1500U;
            return;
        }
        LoRaMacStatus_t status = lorawan_send_uplink(
            payload, length, LORAWAN_APP_PORT, true, LORAWAN_TX_RESET_STATUS);
        if (status == LORAMAC_STATUS_OK) {
            return;
        } else {
            ESP_LOGE(TAG_LORA, "Reset status uplink could not start: %s",
                     lorawan_status_to_string(status));
            motor_mark_system_reset_acknowledged(false);
            g_reset_phase = LORAWAN_RESET_EXECUTE;
            g_reset_execute_at_ms = now + 1500U;
        }
        return;
    }

    if (g_reset_phase == LORAWAN_RESET_EXECUTE &&
        (int32_t)(now - g_reset_execute_at_ms) >= 0) {
        g_health_state.recovery_reset_count++;
        g_health_state.last_reset_reason = g_reset_reason_code;
        g_health_state.last_failure_duration_ms = g_uplink_failure_active
            ? now - g_uplink_failure_started_ms : 0;
        g_health_state.report_pending = 1;
        if (!lorawan_health_store()) {
            ESP_LOGE(TAG_LORA,
                     "Unable to persist health before recovery reset; proceeding");
        }
        ESP_LOGW(TAG_LORA, "Restarting after recovery reset (reason=%u, uplink failures=%lu)",
                 (unsigned)g_reset_reason_code,
                 (unsigned long)g_health_state.failed_confirmed_uplinks);
        g_reset_phase = LORAWAN_RESET_IDLE;
        esp_restart();
    }
}

/* ══════════════════════════════════════════════════════════════
 *  LORAWAN TASK  (public entry point)
 * ══════════════════════════════════════════════════════════════ */

void lorawan_task(void *pvParameters) {
    ESP_LOGI(TAG_LORA, "LoRaWAN task starting...");
    g_boot_reset_reason = esp_reset_reason();
    if (!lorawan_config_load()) {
        ESP_LOGE(TAG_LORA, "LoRaWAN configuration could not be loaded safely");
        vTaskDelete(NULL);
        return;
    }
    if (!lorawan_health_load_and_count_boot()) {
        ESP_LOGE(TAG_LORA, "LoRaWAN health state could not be loaded safely");
        vTaskDelete(NULL);
        return;
    }
    g_boot_recovery_pending = motor_has_pending_system_reset();
    if (g_boot_recovery_pending) g_diagnostics_due = false;
    g_uplink_failure_active = true;
    g_uplink_failure_started_ms = lorawan_get_current_time_ms();
    g_last_heartbeat_ms = g_uplink_failure_started_ms;
    g_heartbeat_due = true;
    if (g_config_pending_boot) {
        g_diagnostics_due = true;
        g_diagnostic_report_pending = true;
    }
    /* New firmware (e.g. after FUOTA): send one diagnostic report so the
     * server learns the running version. Recovery sends its own report. */
    if (!g_boot_recovery_pending && lorawan_fw_id_changed()) {
        ESP_LOGI(TAG_LORA, "Firmware %s (elf %s) not reported yet; queueing diagnostics",
                 esp_app_get_description()->version, lorawan_fw_elf_id());
        g_diagnostic_part = 1;
        g_diagnostics_due = true;
    }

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
    esp_err_t fuota_err = fuota_lorawan_init();
    if (fuota_err != ESP_OK) {
        ESP_LOGE(TAG_LORA, "FUOTA initialization failed: %s",
                 esp_err_to_name(fuota_err));
    }

    RadioStatus_t sx_status = SX126xGetStatus();
    if (sx_status.Value != 0 && sx_status.Value != 0xFF) {
        fuota_mark_radio_ready();
        ESP_LOGI(TAG_LORA, "SX1262 GetStatus self-test passed (0x%02X)",
                 sx_status.Value);
    } else {
        ESP_LOGE(TAG_LORA, "SX1262 GetStatus self-test failed (0x%02X)",
                 sx_status.Value);
    }

    /* ── Activation parameters ── */
    MibRequestConfirm_t mib;
    if (g_lorawan_config.use_otaa) {
        mib.Type = MIB_DEV_EUI;  mib.Param.DevEui = LoRaDevEui;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set DevEUI");
        mib.Type = MIB_JOIN_EUI; mib.Param.JoinEui = LoRaJoinEui;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set JoinEUI");
        mib.Type = MIB_APP_KEY; mib.Param.AppKey = LoRaAppKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set AppKey");
        mib.Type = MIB_NWK_KEY; mib.Param.NwkKey = LoRaAppKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set NwkKey");
        LoRaWANUplinkCounter = 0;
        LoRaWANDownlinkCounter = 0;
    } else {
        mib.Type = MIB_DEV_ADDR; mib.Param.DevAddr = LoRaDevAddr;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP DevAddr");
        mib.Type = MIB_F_NWK_S_INT_KEY; mib.Param.FNwkSIntKey = LoRaNwkSKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP NwkSKey");
        mib.Type = MIB_S_NWK_S_INT_KEY; mib.Param.SNwkSIntKey = LoRaNwkSKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP SNwkSIntKey");
        mib.Type = MIB_NWK_S_ENC_KEY; mib.Param.NwkSEncKey = LoRaNwkSKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP NwkSEncKey");
        mib.Type = MIB_APP_S_KEY; mib.Param.AppSKey = LoRaAppSKey;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP AppSKey");
        mib.Type = MIB_NETWORK_ACTIVATION;
        mib.Param.NetworkActivation = ACTIVATION_TYPE_ABP;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to activate ABP");
        mib.Type = MIB_ABP_LORAWAN_VERSION;
        mib.Param.AbpLrWanVersion.Value = 0x01000300;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to set ABP LoRaWAN version");

        /* The saved uplink counter may be up to one save step behind the
         * last frame sent; skip ahead so no counter is reused, and persist
         * the new starting point at once. */
        uint32_t saved_uplink_counter =
            lorawan_load_frame_counter(LORAWAN_NVS_FCNT_UP, UINT32_MAX);
        LoRaWANUplinkCounter = (saved_uplink_counter == UINT32_MAX)
            ? 0 : saved_uplink_counter + LORAWAN_FCNT_UP_SAVE_STEP;
        lorawan_save_frame_counter(LORAWAN_NVS_FCNT_UP, LoRaWANUplinkCounter);
        g_fcnt_up_saved = LoRaWANUplinkCounter;
        uint32_t saved_downlink_counter =
            lorawan_load_frame_counter(LORAWAN_NVS_FCNT_DOWN, UINT32_MAX);
        g_fcnt_down_saved = (saved_downlink_counter == UINT32_MAX)
            ? 0 : saved_downlink_counter;
        LoRaWANDownlinkCounter = (saved_downlink_counter == UINT32_MAX)
            ? 0 : saved_downlink_counter;

        LoRaMacCryptoStatus_t fcnt_status =
            LoRaMacCryptoSetFCntUp(LoRaWANUplinkCounter);
        if (fcnt_status == LORAMAC_CRYPTO_SUCCESS)
            fcnt_status = LoRaMacCryptoSetFCntDown(saved_downlink_counter);
        if (fcnt_status != LORAMAC_CRYPTO_SUCCESS) {
            ESP_LOGE(TAG_LORA, "Failed to restore ABP frame counters: crypto status=%d",
                     fcnt_status);
            vTaskDelete(NULL);
            return;
        }
        ESP_LOGI(TAG_LORA, "Restored ABP frame counters: up=%lu down=%s",
                 (unsigned long)LoRaWANUplinkCounter,
                 saved_downlink_counter == UINT32_MAX ? "initial" : "saved");
    }

    /* ── Radio parameters ── */
    mib.Type = MIB_ADR;
    mib.Param.AdrEnable = g_lorawan_config.adr_enabled != 0;
    status = LoRaMacMibSetRequestConfirm(&mib);
    if (status != LORAMAC_STATUS_OK) ESP_LOGE(TAG_LORA, "Failed to apply ADR setting");
    mib.Type = MIB_CHANNELS_DEFAULT_DATARATE;
    mib.Param.ChannelsDefaultDatarate = g_lorawan_config.datarate;
    LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_CHANNELS_DATARATE;
    mib.Param.ChannelsDatarate = g_lorawan_config.datarate;
    LoRaMacMibSetRequestConfirm(&mib);

    mib.Type = MIB_PUBLIC_NETWORK; mib.Param.EnablePublicNetwork = true; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_CHANNELS_DEFAULT_TX_POWER; mib.Param.ChannelsDefaultTxPower = TX_POWER_0; LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_SYSTEM_MAX_RX_ERROR; mib.Param.SystemMaxRxError = 100; LoRaMacMibSetRequestConfirm(&mib);

    /* RX2 / RXC channels — 923.2 MHz DR2 */
    mib.Type = MIB_RX2_CHANNEL;
    mib.Param.Rx2Channel.Frequency = g_lorawan_config.rx2_frequency;
    mib.Param.Rx2Channel.Datarate = g_lorawan_config.rx2_datarate;
    LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RX2_DEFAULT_CHANNEL;
    mib.Param.Rx2DefaultChannel.Frequency = g_lorawan_config.rx2_frequency;
    mib.Param.Rx2DefaultChannel.Datarate = g_lorawan_config.rx2_datarate;
    LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RXC_CHANNEL;
    mib.Param.RxCChannel.Frequency = g_lorawan_config.rx2_frequency;
    mib.Param.RxCChannel.Datarate = g_lorawan_config.rx2_datarate;
    LoRaMacMibSetRequestConfirm(&mib);
    mib.Type = MIB_RXC_DEFAULT_CHANNEL;
    mib.Param.RxCDefaultChannel.Frequency = g_lorawan_config.rx2_frequency;
    mib.Param.RxCDefaultChannel.Datarate = g_lorawan_config.rx2_datarate;
    LoRaMacMibSetRequestConfirm(&mib);

    /* ── Uplink channel plan ──────────────────────────────────────────────
     * AS923 provides Ch 0 and Ch 1 by default. Register Ch 2..7 so uplinks
     * and RX1 downlinks can hop across all eight gateway frequencies. */
    for (uint8_t ch_idx = 2; ch_idx < LORAWAN_NUM_ALLOWED_CHANNELS; ch_idx++) {
        ChannelParams_t ch = {0};
        ch.Rx1Frequency = 0;
        ch.DrRange.Fields.Min = DR_0;
        ch.DrRange.Fields.Max = DR_5;
        ch.Band = 0;
        ch.Frequency = LORAWAN_ALLOWED_CHANNELS[ch_idx];

        LoRaMacStatus_t cs = LoRaMacChannelAdd(ch_idx, ch);
        if (cs != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed to configure uplink channel %u (%lu Hz): %s",
                     (unsigned)ch_idx, (unsigned long)ch.Frequency,
                     lorawan_status_to_string(cs));
            vTaskDelete(NULL);
            return;
        }
        ESP_LOGI(TAG_LORA, "Uplink channel %u: %lu Hz",
                 (unsigned)ch_idx, (unsigned long)ch.Frequency);
    }

    if (!lorawan_apply_uplink_channel_mask(
            g_lorawan_config.uplink_frequencies,
            sizeof(g_lorawan_config.uplink_frequencies) /
                sizeof(g_lorawan_config.uplink_frequencies[0]))) {
        ESP_LOGE(TAG_LORA, "Failed to apply configured uplink channel selection");
        vTaskDelete(NULL);
        return;
    }

    if (!g_lorawan_config.use_otaa) {
        mib.Type = MIB_DEVICE_CLASS;
        mib.Param.Class = CLASS_C;
        status = LoRaMacMibSetRequestConfirm(&mib);
        if (status != LORAMAC_STATUS_OK) {
            ESP_LOGE(TAG_LORA, "Failed Class C: %s", lorawan_status_to_string(status));
            vTaskDelete(NULL);
            return;
        }
    }

    lorawan_print_credentials();
    if (g_lorawan_config.use_otaa) {
        lorawan_ready = false;
        LoRaWANAppState = LORAWAN_STATE_IDLE;
        ESP_LOGI(TAG_LORA, "OTAA selected; RX2/RXC=%lu Hz DR%u",
                 (unsigned long)g_lorawan_config.rx2_frequency,
                 g_lorawan_config.rx2_datarate);

        MlmeReq_t joinReq;
        joinReq.Type = MLME_JOIN;
        joinReq.Req.Join.NetworkActivation = ACTIVATION_TYPE_OTAA;
        joinReq.Req.Join.Datarate = g_lorawan_config.datarate;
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
    } else {
        lorawan_ready = true;
        LoRaWANAppState = LORAWAN_STATE_IDLE;
        ESP_LOGI(TAG_LORA, "ABP + Class C active; RX2/RXC=%lu Hz DR%u",
                 (unsigned long)g_lorawan_config.rx2_frequency,
                 g_lorawan_config.rx2_datarate);
        led_event_flash(50, 25, 0, 3000);
        g_led_idle_mode = LED_IDLE_SOLID_CYAN;
    }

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
        fuota_lorawan_process();

        uint32_t now = lorawan_get_current_time_ms();

        if (g_lorawan_config.use_otaa && !lorawan_ready && !LoRaWANTxInProgress &&
            lorawan_next_join_attempt_ms != 0 &&
            (int32_t)(now - lorawan_next_join_attempt_ms) >= 0) {
            MlmeReq_t joinReq;
            joinReq.Type = MLME_JOIN;
            joinReq.Req.Join.NetworkActivation = ACTIVATION_TYPE_OTAA;
            joinReq.Req.Join.Datarate = g_lorawan_config.datarate;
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

        if (g_lorawan_config.diagnostics_enabled &&
            (now - g_last_diagnostics_uplink_ms) >=
                g_lorawan_config.diagnostics_interval_ms) {
            if (!g_diagnostics_due) g_diagnostic_part = 1;
            g_diagnostics_due = true;
        }
        if (!g_diagnostics_due && g_diagnostics_retry_ms != 0 &&
            (int32_t)(now - g_diagnostics_retry_ms) >= 0) {
            g_diagnostic_part = 1;
            g_diagnostics_due = true;
            g_diagnostics_retry_ms = 0;
        }

        if (g_heartbeat_waiting && !g_heartbeat_due &&
            !LoRaWANTxInProgress &&
            (int32_t)(now - g_heartbeat_retry_ms) >= 0) {
            if (g_heartbeat_retries >= LORAWAN_HEARTBEAT_MAX_RETRIES) {
                ESP_LOGE(TAG_LORA, "Heartbeat downlink unanswered after %u retries",
                         (unsigned)LORAWAN_HEARTBEAT_MAX_RETRIES);
                g_heartbeat_waiting = false;
                g_reset_reason_code = 2;
                g_recovery_reset_requested = true;
            } else {
                g_heartbeat_due = true;
            }
        } else if (!g_heartbeat_waiting && !g_heartbeat_due &&
                   g_heartbeat_retry_ms != 0 &&
                   (int32_t)(now - g_heartbeat_retry_ms) >= 0) {
            g_heartbeat_retry_ms = 0;
            g_heartbeat_due = true;
        } else if (!g_heartbeat_waiting && !g_heartbeat_due &&
                   g_heartbeat_retry_ms == 0 &&
                   (now - g_last_heartbeat_ms) >= LORAWAN_HEARTBEAT_INTERVAL_MS) {
            g_heartbeat_due = true;
        }

        if (g_uplink_failure_active &&
            (now - g_uplink_failure_started_ms) >= LORAWAN_UPLINK_FAILURE_MS &&
            g_reset_phase == LORAWAN_RESET_IDLE) {
            ESP_LOGE(TAG_LORA, "Confirmed uplinks have failed for 30 minutes");
            g_reset_reason_code = 3;
            g_recovery_reset_requested = true;
        }

        lorawan_process_boot_recovery();
        lorawan_process_recovery_reset(now);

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
        uint32_t tx_elapsed_ms = lorawan_get_current_time_ms() -
                                 lorawan_tx_start_time;
        if (LoRaWANTxInProgress && lorawan_tx_start_time > 0 &&
            tx_elapsed_ms >= LORAWAN_TX_STUCK_TIMEOUT_MS) {
            if (LoRaMacIsBusy()) {
                if (!g_tx_stuck_reported) {
                    ESP_LOGW(TAG_LORA,
                             "TX pending for %lums; MAC remains busy, waiting for MAC completion",
                             (unsigned long)tx_elapsed_ms);
                    g_tx_stuck_reported = true;
                }
            } else {
                ESP_LOGE(TAG_LORA, "TX completion missing after %lums while MAC is idle",
                         (unsigned long)tx_elapsed_ms);
                lorawan_tx_kind_t stuck_kind = g_current_tx_kind;
                if (g_current_tx_confirmed) {
                    g_health_state.failed_confirmed_uplinks++;
                    lorawan_health_store();
                    if (!g_uplink_failure_active) {
                        g_uplink_failure_active = true;
                        g_uplink_failure_started_ms = now;
                    }
                }
                if (stuck_kind == LORAWAN_TX_HEARTBEAT) {
                    g_heartbeat_due = false;
                    g_heartbeat_retry_ms = now + LORAWAN_HEARTBEAT_RETRY_MS;
                } else if (stuck_kind == LORAWAN_TX_DIAGNOSTIC) {
                    g_diagnostics_due = false;
                    g_diagnostics_retry_ms = now + LORAWAN_HEARTBEAT_RETRY_MS;
                } else if (stuck_kind == LORAWAN_TX_RESET_STATUS) {
                    motor_mark_system_reset_acknowledged(false);
                    g_reset_phase = LORAWAN_RESET_EXECUTE;
                    g_reset_execute_at_ms = now + 1500U;
                }
                g_current_tx_kind = LORAWAN_TX_NORMAL;
                g_current_tx_confirmed = false;
                LoRaWANTxInProgress = false;
                lorawan_tx_start_time = 0;
                LoRaWANAppState = LORAWAN_STATE_IDLE;
                g_tx_stuck_reported = false;
            }
        }

        /* ── Drain ACK queue ── */
        if (!LoRaWANTxInProgress && !LoRaMacIsBusy() &&
            lorawan_cmd_queue_count > 0) {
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
                                      LORAWAN_CMD_RESPONSE_PORT, use_confirmed,
                                      LORAWAN_TX_NORMAL);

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

        /* Heartbeat/diagnostics wait while FUOTA fragments are arriving: a
         * device uplink there collides with the gateway's multicast TX. */
        if (g_reset_phase == LORAWAN_RESET_IDLE &&
            !g_recovery_reset_requested &&
            !fuota_is_busy() &&
            lorawan_ready && !LoRaWANTxInProgress && !LoRaMacIsBusy() &&
            lorawan_cmd_queue_count == 0) {
            if (g_heartbeat_due) {
                uint16_t sequence = g_heartbeat_waiting
                    ? g_heartbeat_sequence
                    : (uint16_t)(g_heartbeat_sequence + 1U);
                uint8_t payload[64];
                uint8_t length = lorawan_build_heartbeat(
                    payload, sizeof(payload), sequence);
                LoRaMacStatus_t tx = length
                    ? lorawan_send_uplink(payload, length, LORAWAN_APP_PORT,
                                          true, LORAWAN_TX_HEARTBEAT)
                    : LORAMAC_STATUS_LENGTH_ERROR;
                if (tx == LORAMAC_STATUS_OK) {
                    if (!g_heartbeat_waiting) {
                        g_heartbeat_sequence = sequence;
                        g_heartbeat_waiting = true;
                        g_heartbeat_retries = 0;
                        g_last_heartbeat_ms = now;
                        g_heartbeat_retry_ms = now + LORAWAN_HEARTBEAT_TIMEOUT_MS;
                    } else {
                        g_heartbeat_retries++;
                        g_heartbeat_retry_ms = now +
                            (g_heartbeat_retries < LORAWAN_HEARTBEAT_MAX_RETRIES
                                ? LORAWAN_HEARTBEAT_RETRY_MS
                                : LORAWAN_HEARTBEAT_TIMEOUT_MS);
                    }
                    g_heartbeat_due = false;
                } else {
                    g_heartbeat_due = false;
                    g_heartbeat_retry_ms = now + LORAWAN_HEARTBEAT_RETRY_MS;
                }
            } else if (g_diagnostics_due &&
                       (g_diagnostics_retry_ms == 0 ||
                        (int32_t)(now - g_diagnostics_retry_ms) >= 0)) {
                uint8_t payload[128];
                uint8_t length = lorawan_build_diagnostic(
                    payload, sizeof(payload), g_diagnostic_part);
                LoRaMacStatus_t tx = length
                    ? lorawan_send_uplink(payload, length, LORAWAN_APP_PORT,
                                          true, LORAWAN_TX_DIAGNOSTIC)
                    : LORAMAC_STATUS_LENGTH_ERROR;
                if (tx == LORAMAC_STATUS_OK) {
                    g_diagnostics_due = false;
                    g_diagnostics_retry_ms = 0;
                    g_last_diagnostics_uplink_ms = now;
                } else {
                    g_diagnostics_due = false;
                    g_diagnostics_retry_ms = now + LORAWAN_HEARTBEAT_RETRY_MS;
                }
            }
        }

        /* ── Periodic telemetry uplink ── */
        /* After a FUOTA update the new image must get one confirmed uplink
         * ACKed or it rolls back, so uplink at least once a minute until then. */
        bool boot_test_pending = fuota_boot_test_pending();
        uint32_t uplink_interval_ms = g_lorawan_config.uplink_interval_ms;
        if (boot_test_pending && uplink_interval_ms > LORAWAN_BOOT_TEST_UPLINK_INTERVAL_MS)
            uplink_interval_ms = LORAWAN_BOOT_TEST_UPLINK_INTERVAL_MS;

        switch (LoRaWANAppState) {
        case LORAWAN_STATE_IDLE:
            /* Throttled skip-reason log: at most once every 10s */
            {
                static uint32_t s_last_skip_log = 0;
                if ((now - s_last_skip_log) >= 10000) {
                    if (LoRaWANTxInProgress) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: TX in progress");
                        s_last_skip_log = now;
                    } else if (fuota_is_busy()) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: FUOTA session active");
                        s_last_skip_log = now;
                    } else if (lorawan_cmd_queue_count > 0) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: ACK queue=%u", (unsigned)lorawan_cmd_queue_count);
                        s_last_skip_log = now;
                    } else if ((now - LoRaWANLastUplinkTime) < uplink_interval_ms) {
                        ESP_LOGI(TAG_LORA, "Uplink skip: wait %lums",
                                 (unsigned long)(uplink_interval_ms -
                                                 (now - LoRaWANLastUplinkTime)));
                        s_last_skip_log = now;
                    }
                }
            }

            if (g_reset_phase == LORAWAN_RESET_IDLE &&
                !g_recovery_reset_requested &&
                !fuota_is_busy() &&
                !LoRaWANTxInProgress && !LoRaMacIsBusy() &&
                lorawan_cmd_queue_count == 0 &&
                !g_heartbeat_due && !g_diagnostics_due &&
                (now - LoRaWANLastUplinkTime) >= uplink_interval_ms) {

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
                bool conf = (g_gateway_time_sync_requested || boot_test_pending)
                                ? true : LORAWAN_USE_CONFIRMED;

                LoRaMacStatus_t tx = lorawan_send_uplink(LoRaWANDataBuffer, plen,
                                      LORAWAN_APP_PORT, conf, LORAWAN_TX_NORMAL);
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

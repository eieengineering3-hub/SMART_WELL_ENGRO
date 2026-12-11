/**
 * ============================================================================
 * CONFIG.H — Shared Macros, GPIO Pins, Constants, and Type Definitions
 * ============================================================================
 * Central configuration for all firmware modules.
 * Include this in every module that needs hardware definitions or shared types.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

/* ============================================================================
 * GPIO PIN DEFINITIONS
 * ============================================================================ */

/* LED */
#define LED_STRIP_GPIO          19      /* WS2812B RGB LED strip data pin */
#define LED_STRIP_NUM           1       /* Number of LEDs on the strip */
#define SIMPLE_LED_GPIO         20      /* Simple indicator LED */

/* Relays */
#define RELAY_GPIO              10      /* Relay 1 (Motor ON pulse) */
#define RELAY2_GPIO             21      /* Relay 2 (Motor OFF pulse) */

/* Buzzer */
#define BUZZER_GPIO             9       /* Active-HIGH buzzer */

/* I2C (DS1307 RTC) */
#define I2C_MASTER_SCL_IO       35
#define I2C_MASTER_SDA_IO       36
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_FREQ_HZ      100000
#define I2C_MASTER_TX_BUF_DISABLE 0
#define I2C_MASTER_RX_BUF_DISABLE 0
#define DS1307_ADDR             0x68

/* ATM90E32 Energy Meter */
#define ATM90E32_CS_PIN         48

/* Relay polarity */
#ifndef RELAY_ACTIVE_HIGH
#define RELAY_ACTIVE_HIGH       1       /* 1 = Active-HIGH, 0 = Active-LOW */
#endif

/* ============================================================================
 * LoRaWAN ABP CONFIGURATION
 * ============================================================================ */
#define LORAWAN_UPLINK_INTERVAL_MS      60000
#define LORAWAN_LINK_CHECK_INTERVAL     3
#define LORAWAN_APP_PORT                2
#define LORAWAN_USE_CONFIRMED           true
/* Includes the first on-air transmission. */
#define LORAWAN_CONFIRMED_UPLINK_ATTEMPTS 2U
#define LORAWAN_MAX_PAYLOAD_SIZE        222
#define LORAWAN_BINARY_PAYLOAD_SIZE     73

#define LORAWAN_NVS_NAMESPACE           "lorawan"
#define LORAWAN_NVS_FCNT_UP             "fcnt_up"
#define LORAWAN_NVS_FCNT_DOWN           "fcnt_down"

/* Command response queue */
#define LORAWAN_CMD_RESPONSE_PORT       LORAWAN_APP_PORT
#define LORAWAN_MAX_CMD_RESPONSE        192
#define LORAWAN_CMD_RESPONSE_DELAY_MS   700
#define LORAWAN_CMD_RESPONSE_MAX_RETRIES  60
#define LORAWAN_CMD_RESPONSE_RETRY_INTERVAL_MS  200
#define LORAWAN_CMD_RESPONSE_QUEUE_SIZE 32

/* ACK double-send */
#define LORAWAN_ACK_SENDS_PER_ENTRY     5
#define LORAWAN_ACK_REPEAT_DELAY_MS     1500

/* TX stuck detection */
/* Allow Class B/C MAC response windows and retransmission scheduling to finish. */
#define LORAWAN_TX_STUCK_TIMEOUT_MS     15000

/* ============================================================================
 * THINGSBOARD / MQTT CONFIGURATION
 * ============================================================================ */
#ifndef CONFIG_TB_SERVER
#define CONFIG_TB_SERVER        "103.175.122.40"
#endif
#ifndef CONFIG_TB_PORT
#define CONFIG_TB_PORT          1883
#endif
#ifndef CONFIG_TB_TOKEN
#define CONFIG_TB_TOKEN         "gj91xs990k9ooqr2hws9"
#endif

#ifndef CONFIG_EXAMPLE_MQTT_TEST_TOPIC
#define CONFIG_EXAMPLE_MQTT_TEST_TOPIC  "test/topic"
#endif
#ifndef CONFIG_EXAMPLE_MQTT_TEST_DATA
#define CONFIG_EXAMPLE_MQTT_TEST_DATA   "hello"
#endif

/* ============================================================================
 * MOTOR CONTROL THRESHOLDS
 * ============================================================================ */
#define MOTOR_CURRENT_THRESHOLD         5.0f
#define POWER_FAILURE_THRESHOLD         0.5f

/* ============================================================================
 * POWER QUALITY THRESHOLDS
 * ============================================================================ */
#ifndef PHASE_VOLTAGE_THRESHOLD
#define PHASE_VOLTAGE_THRESHOLD         50.0
#endif
#ifndef VOLTAGE_SAG_THRESHOLD
#define VOLTAGE_SAG_THRESHOLD           180.0
#endif
#define NEUTRAL_CURRENT_THRESHOLD       5.0
#define NORMAL_VOLTAGE_MIN              200.0
#define NORMAL_VOLTAGE_MAX              250.0
#define OVERCURRENT_THRESHOLD           5.0f

/* ============================================================================
 * ENERGY / ATM90E32 CONFIGURATION
 * ============================================================================ */
#define SAMPLE_COUNT                    10
#define CURRENT_CALIBRATION_MULTIPLIER  2.0f
#define POWER_CALIBRATION_MULTIPLIER    59.6
#define POWER_INVERT_SIGN               1
#define POWER_INVERT_PHASE_A            0
#define POWER_INVERT_PHASE_B            1
#define POWER_INVERT_PHASE_C            0
#define MIN_VOLTAGE_THRESHOLD           20.0f
#define MIN_CURRENT_THRESHOLD           0.15f
#define MIN_POWER_THRESHOLD             1.0f

/* Relay timing */
#define RELAY_COMMAND_IGNORE_WINDOW_MS  5000

/* Option D: remote-command lock duration (ms) applied after any remote ON/OFF.
 * Manual detection is completely suppressed for this window.
 * Must exceed one full sensor-read cycle (ATM_READ_INTERVAL_MS = 40 s) so the
 * transient current rise (ON) / decay (OFF) is never misread as a manual event. */
#define REMOTE_CMD_LOCK_MS              50000

/* Option D: minimum duration (ms) that current must stay above threshold
 * continuously before a genuine manual ON uplink is sent. */
#define MANUAL_ON_DEBOUNCE_MS           6000

/* Manual detection thresholds */
#define MANUAL_BUTTON_CURRENT_THRESHOLD 1.0f
#define MOTOR_RUNNING_THRESHOLD         0.7f

#define MOTOR_STOPPED_THRESHOLD         0.5f

/* ATM read interval */
#define ATM_READ_INTERVAL_MS            40000

/* ============================================================================
 * RTC CONFIGURATION
 * ============================================================================ */
#define ENABLE_RTC_NTP_SYNC             1
#define RTC_YEAR_MIN                    2026
#define PKT_OFFSET_SECONDS              (5 * 3600)

/* ============================================================================
 * SCHEDULE CONFIGURATION
 * ============================================================================ */
#define MAX_RELAY_WINDOWS               8
#define MAX_DATETIME_SCHEDULES          10

/* ============================================================================
 * SHARED TYPE DEFINITIONS
 * ============================================================================ */

typedef enum {
    LORAWAN_STATE_IDLE,
    LORAWAN_STATE_TX_PENDING,
    LORAWAN_STATE_TX_DONE,
    LORAWAN_STATE_ERROR
} LoRaWANState_t;

typedef enum {
    MOTOR_STATE_IDLE = 0,
    MOTOR_STATE_WAITING,
    MOTOR_STATE_RUNNING,
    MOTOR_STATE_PAUSED,
    MOTOR_STATE_COMPLETED
} motor_state_t;

typedef enum {
    LED_IDLE_OFF = 0,
    LED_IDLE_BLINK_GREEN,      /* normal: everything OK */
    LED_IDLE_SOLID_GREEN,      /* solid green */
    LED_IDLE_BLINK_RED,        /* fault detected */
    LED_IDLE_SOLID_ORANGE,     /* DHT22 overheat */
    LED_IDLE_SOLID_CYAN,       /* LoRa joined, waiting for first read */
    LED_IDLE_BREATH_GREEN,     /* motor running */
} led_idle_mode_t;

/* DS18B20 overheat threshold (°C) */
#define DS18B20_OVERHEAT_THRESHOLD  55.0f

typedef enum {
    RTC_TIME_SOURCE_UNKNOWN = 0,
    RTC_TIME_SOURCE_NTP,
    RTC_TIME_SOURCE_RTC_BACKUP,
    RTC_TIME_SOURCE_LORAWAN_GATEWAY
} rtc_time_source_t;

typedef struct {
    int id;
    char name[32];
    time_t schedule_on;
    time_t schedule_off;
    bool status;
    bool triggered_on;
    bool triggered_off;
} datetime_schedule_t;

typedef struct {
    uint8_t days_mask;
    uint16_t start_min;
    uint16_t end_min;
    bool enabled;
} relay_window_t;

typedef struct {
    uint8_t buf[LORAWAN_MAX_CMD_RESPONSE];
    uint8_t len;
    uint8_t sends_remaining;
    bool    is_priority;   /* if true: repeat immediately after TX, no extra wait */
} lorawan_cmd_response_entry_t;

typedef struct {
    bool schedule_active;
    int64_t start_time;
    int64_t end_time;
    uint32_t remaining_time_sec;
    motor_state_t motor_state;
    uint32_t total_run_time_sec;
    int64_t last_update_time;
} motor_schedule_t;

/* Phase sequence */
typedef enum {
    PHASE_SEQ_ABC = 0,
    PHASE_SEQ_ACB,
    PHASE_SEQ_BAC,
    PHASE_SEQ_BCA,
    PHASE_SEQ_CAB,
    PHASE_SEQ_CBA,
    PHASE_SEQ_UNKNOWN
} phase_sequence_t;

#endif /* CONFIG_H */

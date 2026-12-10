#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "LoRaMac.h"

/* Flag: LoRaWAN is initialised and can send */
extern volatile bool lorawan_ready;

/* Motor toggle state tracked by LoRaWAN downlink handler.
 * NOTE: This flag can be silently cleared by fault handlers (undervoltage,
 * phase loss, trip, etc.) to update the dashboard status_run button. Do NOT
 * use it for manual-vs-remote arbitration — use g_remote_intent_on instead. */
extern volatile bool motor_toggle_state;

/* Persistent user intent flag: reflects the LAST explicit ON/OFF command the
 * user issued (via LoRaWAN downlink, MQTT rwDevButton, schedule, or auto-timer).
 * Fault handlers MUST NOT clear this flag — it is sticky until the user changes
 * their intent. Used to reliably suppress false "manual ON/OFF" detection
 * during the (potentially multi-minute) motor spin-up / spin-down window. */
extern volatile bool g_remote_intent_on;

/* Remote-command lock: manual ON detection is suppressed until this timestamp (ms) */
extern int64_t g_remote_cmd_lock_until_ms;

/* Manual-detect guard: after any remote motor command, manual ON/OFF detection is
 * suppressed for 120 s.  This covers the full motor spin-up / spin-down window so
 * a current rising/falling edge triggered by a remote command is never misread as
 * a physical manual button press. */
extern int64_t g_manual_detect_guard_until_ms;
#define MANUAL_DETECT_GUARD_MS  120000

/* Pending remote command state — the ONLY reliable way to distinguish a CT
 * edge caused by a remote command from a genuine manual operation.
 *
 *  g_pending_remote_on  — set immediately when any remote ON is sent;
 *                         cleared when CT rising-edge confirms current, or timeout.
 *  g_pending_remote_off — set immediately when any remote OFF is sent;
 *                         cleared when CT falling-edge confirms stop, or timeout.
 *
 * While either flag is set, CT edges are treated as remote confirmation and
 * do NOT generate a manual ON/OFF event (rwDevButton:3/4). */
extern bool g_pending_remote_on;
extern bool g_pending_remote_off;
extern int64_t g_pending_remote_deadline_ms;
/* Absolute deadline (ms since boot) for the remote ON confirmation window.
 * Unlike g_pending_remote_on this is never cleared by an OFF command, so it
 * survives a schedule-completion race and provides a reliable guard in the
 * CT rising-edge detection path. */
extern int64_t g_pending_remote_on_until_ms;
#define REMOTE_CT_CONFIRM_TIMEOUT_MS  120000

/* Call this after every explicit remote relay ON or OFF command.
 * Sets the appropriate pending flag and arms the confirmation timeout.
 * Do NOT call with motor_on=false from schedule-completion code — use
 * lorawan_motor_schedule_stopped() instead. */
void lorawan_set_remote_pending(bool motor_on);

/* Call this when a motor schedule completes naturally (timer expired).
 * Sets pending-OFF for CT falling-edge confirmation WITHOUT disturbing any
 * active pending-ON state from a concurrent Remote ON command. */
void lorawan_motor_schedule_stopped(void);

/* Maintenance mode flag (set true by 0x33, cleared to false by 0x34) */
extern bool g_maintenance_mode;

/* LED animation step (0 = idle, >0 = animation in progress) */
extern volatile uint8_t lora_led_step;

/* Uplink frame counter */
extern uint32_t LoRaWANUplinkCounter;

/* Queue a JSON command response to be sent as a LoRaWAN uplink.
 * Safe to call from any context (ring-buffer, non-blocking). */
void lorawan_queue_cmd_response(const char *json);

/* Queue a JSON command response with a custom repeat count. */
void lorawan_queue_cmd_response_with_sends(const char *json, uint8_t sends);

/* Queue a HIGH-PRIORITY JSON command response.
 * Inserted at the front of the ACK queue and made eligible for immediate send
 * as soon as the current LoRa TX/RX window clears. Use sparingly for urgent
 * edge-triggered state confirms such as motor current detection. */
void lorawan_queue_priority_cmd_response_with_sends(const char *json, uint8_t sends);

/* Force the periodic binary telemetry uplink to fire immediately (on the next
 * lorawan_task iteration once the ACK queue is empty). Call this after any
 * motor event so the server receives a full sensor snapshot straight away. */
void lorawan_force_immediate_telemetry(void);

/* Force N rapid telemetry uplinks after the ACK queue drains.
 * Each one fires as soon as the previous TX completes.
 * Use lorawan_force_immediate_telemetry_n(2) after motor events
 * to guarantee the server receives at least two full sensor snapshots. */
void lorawan_force_immediate_telemetry_n(uint8_t count);

/* Sends a FUOTA package reply through the active LoRaMac instance. */
LoRaMacStatus_t lorawan_send_fuota_payload(uint8_t port, uint8_t *data,
                                           uint8_t size, bool confirmed);

/* The main LoRaWAN FreeRTOS task  (priority 8, 8192 stack). */
void lorawan_task(void *pvParameters);

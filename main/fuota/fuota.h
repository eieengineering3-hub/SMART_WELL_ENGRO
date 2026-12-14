#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "LoRaMac.h"

/* LoRaMac-node SysTime is GPS seconds + UNIX_GPS_EPOCH_OFFSET, which runs
 * ahead of UTC by the GPS-UTC leap second count. Subtract it before setting
 * the wall clock. */
#define LORAWAN_GPS_UTC_LEAP_SECONDS 18

esp_err_t fuota_boot_guard_init(void);
void fuota_mark_radio_ready(void);
void fuota_mark_confirmed_uplink_ack(void);
bool fuota_is_session_active(void);

esp_err_t fuota_lorawan_init(void);
void fuota_lorawan_process(void);
void fuota_lorawan_on_mcps_confirm(McpsConfirm_t *confirm);
void fuota_lorawan_on_mcps_indication(McpsIndication_t *indication);
void fuota_lorawan_on_mlme_confirm(MlmeConfirm_t *confirm);
void fuota_lorawan_on_mlme_indication(MlmeIndication_t *indication);

LoRaMacStatus_t lorawan_send_fuota_payload(uint8_t port, uint8_t *data,
                                           uint8_t size, bool confirmed);
const char *lorawan_status_to_string(LoRaMacStatus_t status);
const char *lorawan_event_status_to_string(LoRaMacEventInfoStatus_t status);

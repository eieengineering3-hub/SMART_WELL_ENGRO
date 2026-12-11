#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "LoRaMac.h"

#define FUOTA_PORT_MCAST_SETUP    200U
#define FUOTA_PORT_FRAGMENTATION  201U
#define FUOTA_PORT_CLOCK_SYNC     202U

#define FUOTA_CMD_DATA_FRAGMENT   0x08U

static inline bool fuota_is_fuota_port(uint8_t port)
{
    return port >= FUOTA_PORT_MCAST_SETUP && port <= FUOTA_PORT_CLOCK_SYNC;
}

static inline bool fuota_is_data_fragment(uint8_t port, const uint8_t *buffer,
                                          uint8_t size)
{
    return port == FUOTA_PORT_FRAGMENTATION && buffer != NULL && size > 0 &&
           buffer[0] == FUOTA_CMD_DATA_FRAGMENT;
}

/* Logs every TS003/TS004/TS005 command in a downlink, decoded by name, and
 * copies the commands that are safe to hand to the LoRaMac-node packages into
 * out. Returns the number of bytes copied, or -1 if the frame is malformed
 * and must be dropped. out_size must be at least indication->BufferSize. */
int fuota_trace_downlink(const McpsIndication_t *indication, uint8_t *out,
                         size_t out_size);

/* Logs a TS003/TS004/TS005 answer uplink and what happened to it. */
void fuota_trace_answer(uint8_t port, const uint8_t *data, uint8_t size,
                        const char *outcome);

/* Resets per-session counters (call when a fragmentation session starts). */
void fuota_trace_reset_fragment_count(void);

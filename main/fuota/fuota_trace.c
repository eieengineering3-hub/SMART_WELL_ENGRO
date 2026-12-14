#include "fuota_trace.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "systime.h"

static const char *TAG = "FUOTA";

static uint32_t s_fragment_frames;

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le24(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static const char *rx_slot_name(LoRaMacRxSlot_t slot)
{
    switch (slot) {
    case RX_SLOT_WIN_1:                 return "RX1";
    case RX_SLOT_WIN_2:                 return "RX2";
    case RX_SLOT_WIN_CLASS_C:           return "RXC";
    case RX_SLOT_WIN_CLASS_C_MULTICAST: return "RXC-MC";
    default:                            return "other";
    }
}

/* SysTime below this (2020-01-01 UTC) means only the uptime is known. */
#define FUOTA_TRACE_MIN_SYNCED_TIME 1577836800UL

static int32_t seconds_until_gps(uint32_t gps_seconds)
{
    SysTime_t now = SysTimeGet();
    return (int32_t)(gps_seconds + UNIX_GPS_EPOCH_OFFSET - now.Seconds);
}

void fuota_trace_reset_fragment_count(void)
{
    s_fragment_frames = 0;
}

/* Each decoder logs one command and returns the bytes it consumed after the
 * command id, or -1 when the command is unknown, truncated or invalid.
 * It clears *keep for commands that must not reach the LoRaMac-node package. */

static int decode_mcast_request(uint8_t cmd, const uint8_t *p, size_t n,
                                bool *keep)
{
    switch (cmd) {
    case 0x00:
        ESP_LOGI(TAG, "  TS004 PackageVersionReq");
        return 0;
    case 0x01:
        if (n < 1) return -1;
        /* LoRaMac-node leaves this command unimplemented and does not consume
         * its parameter byte, so the next byte would be misparsed. */
        ESP_LOGW(TAG, "  TS004 McGroupStatusReq mask=0x%X - not supported, ignored",
                 p[0] & 0x0F);
        *keep = false;
        return 1;
    case 0x02:
        if (n < 29) return -1;
        if (p[0] & 0xFC) {
            /* The package indexes its group table with the raw byte. */
            ESP_LOGW(TAG, "  TS004 McGroupSetupReq with invalid group header 0x%02X",
                     p[0]);
            return -1;
        }
        ESP_LOGI(TAG, "  TS004 McGroupSetupReq group=%u McAddr=%08lX FCnt=%lu..%lu",
                 p[0] & 0x03, (unsigned long)le32(p + 1),
                 (unsigned long)le32(p + 21), (unsigned long)le32(p + 25));
        return 29;
    case 0x03:
        if (n < 1) return -1;
        ESP_LOGI(TAG, "  TS004 McGroupDeleteReq group=%u", p[0] & 0x03);
        return 1;
    case 0x04:
    case 0x05: {
        if (n < 10) return -1;
        uint32_t session_time = le32(p + 1);
        int32_t start_in = seconds_until_gps(session_time);
        ESP_LOGI(TAG, "  TS004 %s group=%u start in %ld s, timeout=%lu s, "
                      "freq=%lu Hz, DR%u",
                 cmd == 0x04 ? "McClassCSessionReq" : "McClassBSessionReq",
                 p[0] & 0x03, (long)start_in,
                 1UL << (p[5] & 0x0F), (unsigned long)(le24(p + 6) * 100U),
                 p[9]);
        if (SysTimeGet().Seconds < FUOTA_TRACE_MIN_SYNCED_TIME) {
            ESP_LOGW(TAG, "  Device clock is not synchronized (no DeviceTimeAns or "
                          "TS003 sync yet): the session start cannot be scheduled");
        } else if (start_in <= 0) {
            ESP_LOGW(TAG, "  Session start time has already passed by %ld s",
                     (long)-start_in);
        } else if (start_in > 0xFFFFFF) {
            ESP_LOGW(TAG, "  Session start is %ld s away; the device clock or the "
                          "server time is wrong", (long)start_in);
        }
        return 10;
    }
    default:
        return -1;
    }
}

static int decode_frag_request(uint8_t cmd, const uint8_t *p, size_t n,
                               bool *keep)
{
    (void)keep;
    switch (cmd) {
    case 0x00:
        ESP_LOGI(TAG, "  TS005 PackageVersionReq");
        return 0;
    case 0x01:
        if (n < 1) return -1;
        ESP_LOGI(TAG, "  TS005 FragSessionStatusReq session=%u %s",
                 (p[0] >> 1) & 0x03, (p[0] & 0x01) ? "all-devices" : "missing-only");
        return 1;
    case 0x02: {
        if (n < 10) return -1;
        uint16_t nb_frag = le16(p + 1);
        uint8_t frag_size = p[3];
        uint8_t padding = p[5];
        ESP_LOGI(TAG, "  TS005 FragSessionSetupReq session=%u mcMask=0x%X "
                      "frags=%u x %u B, padding=%u -> %lu B, algo=%u, "
                      "ackDelay=%u, descriptor=%08lX",
                 (p[0] >> 4) & 0x03, p[0] & 0x0F, nb_frag, frag_size, padding,
                 (unsigned long)nb_frag * frag_size - padding,
                 (p[4] >> 3) & 0x07, p[4] & 0x07, (unsigned long)le32(p + 6));
        return 10;
    }
    case 0x03:
        if (n < 1) return -1;
        ESP_LOGI(TAG, "  TS005 FragSessionDeleteReq session=%u", p[0] & 0x03);
        return 1;
    case FUOTA_CMD_DATA_FRAGMENT: {
        if (n < 2) return -1;
        uint16_t index_and_n = le16(p);
        s_fragment_frames++;
        if (s_fragment_frames == 1) {
            ESP_LOGI(TAG, "  TS005 DataFragment #%u session=%u (%u B) - first "
                          "fragment; progress is logged every 100",
                     index_and_n & 0x3FFF, index_and_n >> 14,
                     (unsigned)(n - 2));
        } else {
            ESP_LOGD(TAG, "  TS005 DataFragment #%u session=%u (%u B)",
                     index_and_n & 0x3FFF, index_and_n >> 14, (unsigned)(n - 2));
        }
        return (int)n;
    }
    default:
        return -1;
    }
}

static int decode_clock_request(uint8_t cmd, const uint8_t *p, size_t n,
                                bool *keep)
{
    (void)keep;
    switch (cmd) {
    case 0x00:
        ESP_LOGI(TAG, "  TS003 PackageVersionReq");
        return 0;
    case 0x01:
        if (n < 5) return -1;
        ESP_LOGI(TAG, "  TS003 AppTimeAns correction=%ld s token=%u",
                 (long)(int32_t)le32(p), p[4] & 0x0F);
        return 5;
    case 0x02:
        if (n < 1) return -1;
        ESP_LOGI(TAG, "  TS003 DeviceAppTimePeriodicityReq period=%lu s",
                 128UL << (p[0] & 0x0F));
        return 1;
    case 0x03:
        if (n < 1) return -1;
        ESP_LOGI(TAG, "  TS003 ForceDeviceResyncReq transmissions=%u",
                 p[0] & 0x07);
        return 1;
    default:
        return -1;
    }
}

int fuota_trace_downlink(const McpsIndication_t *ind, uint8_t *out,
                         size_t out_size)
{
    if (ind == NULL || ind->Buffer == NULL || ind->BufferSize == 0 ||
        !fuota_is_fuota_port(ind->Port) || out == NULL ||
        out_size < ind->BufferSize) {
        return -1;
    }

    bool fragment = fuota_is_data_fragment(ind->Port, ind->Buffer,
                                           ind->BufferSize);
    if (!fragment || s_fragment_frames == 0) {
        ESP_LOGI(TAG, "FUOTA downlink port %u, %u B, %s, %s, RSSI %d, SNR %d",
                 ind->Port, ind->BufferSize,
                 ind->Multicast ? "multicast" : "unicast",
                 rx_slot_name(ind->RxSlot), ind->Rssi, ind->Snr);
    }

    const uint8_t *buffer = ind->Buffer;
    size_t size = ind->BufferSize;
    size_t index = 0;
    size_t out_len = 0;
    while (index < size) {
        size_t cmd_start = index;
        uint8_t cmd = buffer[index++];
        const uint8_t *payload = buffer + index;
        size_t remaining = size - index;
        bool keep = true;
        int consumed;
        switch (ind->Port) {
        case FUOTA_PORT_MCAST_SETUP:
            consumed = decode_mcast_request(cmd, payload, remaining, &keep);
            break;
        case FUOTA_PORT_FRAGMENTATION:
            consumed = decode_frag_request(cmd, payload, remaining, &keep);
            break;
        default:
            consumed = decode_clock_request(cmd, payload, remaining, &keep);
            break;
        }
        if (consumed < 0) {
            /* The LoRaMac-node packages do not check lengths and would read
             * past the frame, so the whole frame is dropped. */
            ESP_LOGW(TAG, "  Invalid, unknown or truncated command 0x%02X "
                          "(%u B left) - frame dropped:", cmd, (unsigned)remaining);
            ESP_LOG_BUFFER_HEX_LEVEL(TAG, ind->Buffer, ind->BufferSize,
                                     ESP_LOG_WARN);
            return -1;
        }
        index += (size_t)consumed;
        if (keep) {
            memcpy(out + out_len, buffer + cmd_start, index - cmd_start);
            out_len += index - cmd_start;
        }
    }
    return (int)out_len;
}

static const char *answer_name(uint8_t port, uint8_t cmd)
{
    if (cmd == 0x00) {
        return "PackageVersionAns";
    }
    switch (port) {
    case FUOTA_PORT_MCAST_SETUP:
        switch (cmd) {
        case 0x01: return "McGroupStatusAns";
        case 0x02: return "McGroupSetupAns";
        case 0x03: return "McGroupDeleteAns";
        case 0x04: return "McClassCSessionAns";
        case 0x05: return "McClassBSessionAns";
        default:   return "unknown";
        }
    case FUOTA_PORT_FRAGMENTATION:
        switch (cmd) {
        case 0x01: return "FragSessionStatusAns";
        case 0x02: return "FragSessionSetupAns";
        case 0x03: return "FragSessionDeleteAns";
        default:   return "unknown";
        }
    default:
        switch (cmd) {
        case 0x01: return "AppTimeReq";
        case 0x02: return "DeviceAppTimePeriodicityAns";
        default:   return "unknown";
        }
    }
}

/* Short human-readable verdict for the answers that carry error bits. */
static void answer_detail(uint8_t port, uint8_t cmd, const uint8_t *p,
                          size_t n, char *out, size_t out_size)
{
    out[0] = '\0';
    if (n < 1) {
        return;
    }
    if (port == FUOTA_PORT_MCAST_SETUP) {
        if (cmd == 0x02) {
            snprintf(out, out_size, "group=%u %s", p[0] & 0x03,
                     (p[0] & 0x04) ? "ERROR: group id invalid" : "OK");
        } else if (cmd == 0x03) {
            snprintf(out, out_size, "group=%u %s", p[0] & 0x03,
                     (p[0] & 0x04) ? "ERROR: group undefined" : "OK");
        } else if (cmd == 0x04 || cmd == 0x05) {
            uint8_t errors = p[0] & 0x1C;
            if (errors == 0 && n >= 4) {
                snprintf(out, out_size, "group=%u OK, starts in %lu s",
                         p[0] & 0x03, (unsigned long)le24(p + 1));
            } else {
                snprintf(out, out_size, "group=%u ERROR:%s%s%s", p[0] & 0x03,
                         (errors & 0x04) ? " DR" : "",
                         (errors & 0x08) ? " frequency" : "",
                         (errors & 0x10) ? " group-undefined" : "");
            }
        }
    } else if (port == FUOTA_PORT_FRAGMENTATION) {
        if (cmd == 0x02) {
            uint8_t errors = p[0] & 0x0F;
            if (errors == 0) {
                snprintf(out, out_size, "session=%u OK", p[0] >> 6);
            } else {
                snprintf(out, out_size, "session=%u ERROR:%s%s%s%s", p[0] >> 6,
                         (errors & 0x01) ? " encoding-unsupported" : "",
                         (errors & 0x02) ? " not-enough-memory" : "",
                         (errors & 0x04) ? " index-unsupported" : "",
                         (errors & 0x08) ? " wrong-descriptor" : "");
            }
        } else if (cmd == 0x01 && n >= 4) {
            uint16_t received = le16(p);
            snprintf(out, out_size, "session=%u received=%u missing=%u%s",
                     received >> 14, received & 0x3FFF, p[2],
                     (p[3] & 0x01) ? " ERROR: matrix memory" : "");
        } else if (cmd == 0x03) {
            snprintf(out, out_size, "session=%u %s", p[0] & 0x03,
                     (p[0] & 0x04) ? "ERROR: session does not exist" : "OK");
        }
    } else if (cmd == 0x01 && n >= 5) {
        snprintf(out, out_size, "token=%u answer-required=%u",
                 p[4] & 0x0F, (p[4] >> 4) & 0x01);
    }
}

void fuota_trace_answer(uint8_t port, const uint8_t *data, uint8_t size,
                        const char *outcome)
{
    if (data == NULL || size == 0) {
        ESP_LOGI(TAG, "FUOTA uplink port %u (empty): %s", port, outcome);
        return;
    }

    char detail[96];
    answer_detail(port, data[0], data + 1, size - 1U, detail, sizeof(detail));
    ESP_LOGI(TAG, "FUOTA uplink port %u %s%s%s (%u B): %s", port,
             answer_name(port, data[0]), detail[0] ? " " : "", detail,
             size, outcome);
}

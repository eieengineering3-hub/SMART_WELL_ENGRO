// ChirpStack v4 Uplink Decoder
// JSON command responses (tolerant) + AppTimeReq (6 bytes) + Binary Telemetry (73 bytes)
// Device Profile -> Codec -> JavaScript

// ─── Helpers (declared once, shared by all branches) ───
function u16(b, off) { return b[off] | (b[off + 1] << 8); }
function i16(b, off) { var v = u16(b, off); return v > 0x7FFF ? v - 0x10000 : v; }
function u32(b, off) { return (b[off] | (b[off + 1] << 8) | (b[off + 2] << 16) | (b[off + 3] << 24)) >>> 0; }

function bytesToString(bytes) {
    var s = "";
    for (var i = 0; i < bytes.length; i++) {
        s += String.fromCharCode(bytes[i]);
    }
    return s;
}

// Parse JSON; if the frame is malformed or truncated, keep only the
// complete "key":value pairs. Returns null if nothing usable is found.
function parseJsonTolerant(str) {
    // 1) Normal path (also tolerates trailing commas)
    try {
        return { obj: JSON.parse(str.replace(/,\s*([}\]])/g, "$1")), partial: false };
    } catch (e) {
        // fall through to salvage
    }

    // 2) Salvage path: a value counts only if fully formed and followed by , or }
    var out = {};
    var count = 0;
    var re = /"([^"\\]+)"\s*:\s*("(?:[^"\\]|\\.)*"|-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?|true|false|null)(?=\s*[,}])/g;
    var m;
    while ((m = re.exec(str)) !== null) {
        try {
            out[m[1]] = JSON.parse(m[2]);
            count++;
        } catch (e2) {
            // skip a malformed value
        }
    }
    return count > 0 ? { obj: out, partial: true } : null;
}

function decodeUplink(input) {
    var bytes = input.bytes;

    if (bytes.length === 0) {
        return { errors: ["Empty payload"] };
    }

    // ─── JSON command response (rwDevButton echo, alerts, etc.) ───
    if (bytes[0] === 0x7B) { // '{'
        var str = bytesToString(bytes);
        var res = parseJsonTolerant(str);

        if (!res) {
            return { errors: ["JSON unrecoverable | raw: " + str] };
        }

        var data = res.obj;
        if (res.partial) {
            data.partial_payload = true; // frame was incomplete; only complete fields kept
        }
        return { data: data };
    }

    // ─── AppTimeReq — Application Layer Clock Synchronization ───
    if (bytes.length === 6 && bytes[0] === 0x01) {
        var deviceTime = u32(bytes, 1);
        var param = bytes[5];

        return {
            data: {
                message_type: "AppTimeReq",
                device_time_gps_epoch: deviceTime,
                ans_required: ((param >> 4) & 0x01) === 1,
                token_req: param & 0x0F,
                description: "Application layer time sync request — device requesting time correction from server"
            }
        };
    }

    // ─── Binary telemetry (73 bytes, version 0x01) ───
    if (bytes.length !== 73 || bytes[0] !== 0x01) {
        return {
            errors: [
                "Invalid payload: expected 73 bytes (binary telemetry), 6 bytes (AppTimeReq) or JSON, got " +
                bytes.length + " bytes, first byte 0x" + bytes[0].toString(16)
            ]
        };
    }

    var flags = bytes[71];

    return {
        data: {
            message_type: "BinaryTelemetry",
            lora_uplink_counter:    u32(bytes, 1),
            voltage_a:              u16(bytes,  5) / 10,
            voltage_b:              u16(bytes,  7) / 10,
            voltage_c:              u16(bytes,  9) / 10,
            voltage_ab:             u16(bytes, 11) / 10,
            voltage_bc:             u16(bytes, 13) / 10,
            voltage_ca:             u16(bytes, 15) / 10,
            current_a:              u16(bytes, 17) / 100,
            current_b:              u16(bytes, 19) / 100,
            current_c:              u16(bytes, 21) / 100,
            active_power_a:         i16(bytes, 23) / 10,
            active_power_b:         i16(bytes, 25) / 10,
            active_power_c:         i16(bytes, 27) / 10,
            total_active_power:     i16(bytes, 29) / 10,
            reactive_power_a:       i16(bytes, 31) / 10,
            reactive_power_b:       i16(bytes, 33) / 10,
            reactive_power_c:       i16(bytes, 35) / 10,
            total_reactive_power:   i16(bytes, 37) / 10,
            apparent_power_a:       u16(bytes, 39) / 10,
            apparent_power_b:       u16(bytes, 41) / 10,
            apparent_power_c:       u16(bytes, 43) / 10,
            total_apparent_power:   u16(bytes, 45) / 10,
            power_factor_a:         i16(bytes, 47) / 1000,
            power_factor_b:         i16(bytes, 49) / 1000,
            power_factor_c:         i16(bytes, 51) / 1000,
            total_power_factor:     i16(bytes, 53) / 1000,
            frequency:              u16(bytes, 55) / 100,
            total_energy_kwh:       u32(bytes, 57) / 1000,
            temperature:            i16(bytes, 61) / 10,
            epoch:                  u32(bytes, 63),
            motor_remaining_time:   u32(bytes, 67),
            relay_state:            !!(flags & 0x01),
            rpc_command_active:     !!(flags & 0x04),
            electricity:            !!(flags & 0x08),
            phases_available:       (flags >> 4) & 0x03,
            protocol_version:       bytes[0]
        }
    };
}
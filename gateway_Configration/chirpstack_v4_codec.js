// ChirpStack v4 codec for SmartWell LoRaWAN uplinks and FPort 3 commands.
//
// Uplinks sent by the firmware:
//   FPort 2   73-byte binary power telemetry (energy.c lorawan_build_binary_payload)
//             JSON frames starting with '{':
//               {"t":"hb",...}                  heartbeat
//               {"t":"d"|"f"|"u"|"x"|"c"|"v"}   diagnostic report parts 1-6
//               {"cfgVersion":1,...}            provisioning result
//               {"rwDevButton":n,...} and other events (motor, alarms, schedules)
//   FPort 200 TS004 multicast setup answers   (FUOTA)
//   FPort 201 TS005 fragmentation answers     (FUOTA)
//   FPort 202 TS003 clock sync requests       (FUOTA)
//
// The power telemetry frame also carries motor/relay state (bytes 67-72).
// status_run (flag bit 1), schedule_active (flag bit 2) and motor_state
// (byte 72) are NOT decoded here: they are reported by the rwDevButton event
// frames, and decoding them from periodic telemetry overwrote the event state.

var PORT_APP = 2;
var PORT_MCAST_SETUP = 200;
var PORT_FRAGMENTATION = 201;
var PORT_CLOCK_SYNC = 202;
var TELEMETRY_LENGTH = 73;

function u16(bytes, offset) {
    return bytes[offset] | (bytes[offset + 1] << 8);
}

function i16(bytes, offset) {
    var value = u16(bytes, offset);
    return value > 0x7FFF ? value - 0x10000 : value;
}

function u24(bytes, offset) {
    return bytes[offset] | (bytes[offset + 1] << 8) | (bytes[offset + 2] << 16);
}

function u32(bytes, offset) {
    return (bytes[offset] |
        (bytes[offset + 1] << 8) |
        (bytes[offset + 2] << 16) |
        (bytes[offset + 3] << 24)) >>> 0;
}

function putU32LE(bytes, value) {
    bytes.push(value & 0xFF);
    bytes.push((value >>> 8) & 0xFF);
    bytes.push((value >>> 16) & 0xFF);
    bytes.push((value >>> 24) & 0xFF);
}

function round(value, decimals) {
    var factor = Math.pow(10, decimals);
    return Math.round(value * factor) / factor;
}

function bytesToString(bytes) {
    var result = "";
    for (var i = 0; i < bytes.length; i++) {
        result += String.fromCharCode(bytes[i]);
    }
    return result;
}

function bytesToHex(bytes) {
    var result = [];
    for (var i = 0; i < bytes.length; i++) {
        result.push(("0" + bytes[i].toString(16)).slice(-2).toUpperCase());
    }
    return result.join(" ");
}

function parseJsonTolerant(text) {
    try {
        return { obj: JSON.parse(text.replace(/,\s*([}\]])/g, "$1")), partial: false };
    } catch (e) {
        var result = {};
        var count = 0;
        var regex = /"([^"\\]+)"\s*:\s*("(?:[^"\\]|\\.)*"|-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?|true|false|null)(?=\s*[,}])/g;
        var match;
        while ((match = regex.exec(text)) !== null) {
            try {
                result[match[1]] = JSON.parse(match[2]);
                count++;
            } catch (ignored) {
                // Ignore malformed individual fields and keep other complete fields.
            }
        }
        return count ? { obj: result, partial: true } : null;
    }
}

function resultDescription(code) {
    var descriptions = {
        0: "success",
        1: "bad frame",
        2: "bad transaction",
        3: "invalid value",
        4: "secure storage required; credential write rejected",
        5: "storage error",
        6: "reboot required to apply staged radio settings"
    };
    return descriptions[code] || "unknown result";
}

// lorawan.c g_reset_reason_code (recovery resets requested by the firmware)
function recoveryReasonDescription(code) {
    var descriptions = {
        0: "none",
        1: "remote reboot command",
        2: "heartbeat unanswered",
        3: "confirmed uplinks failing for 30 minutes",
        4: "configuration change"
    };
    return descriptions[code] || "unknown";
}

// ESP-IDF esp_reset_reason_t
function bootResetDescription(code) {
    var descriptions = {
        0: "unknown",
        1: "power on",
        2: "external pin",
        3: "software restart",
        4: "panic",
        5: "interrupt watchdog",
        6: "task watchdog",
        7: "other watchdog",
        8: "deep sleep wake",
        9: "brownout",
        10: "SDIO",
        11: "USB",
        12: "JTAG",
        13: "eFuse error",
        14: "power glitch",
        15: "CPU lockup"
    };
    return descriptions[code] || "unknown";
}

function deviceClassName(code) {
    return ["A", "B", "C"][code] || "unknown";
}

function buildHeartbeatResponse(sequence) {
    var value = Number(sequence);
    if (!isIntegerInRange(value, 0, 0xFFFF)) {
        return null;
    }
    var bytes = [0x01, 0x06, (value >>> 8) & 0xFF, value & 0xFF];
    return {
        command: "heartbeat_response",
        sequence: value,
        fPort: 3,
        confirmed: false,
        bytes: bytes,
        hex: bytesToHex(bytes)
    };
}

/* ── JSON frames (FPort 2) ─────────────────────────────────── */

function decodeJsonUplink(bytes) {
    var parsed = parseJsonTolerant(bytesToString(bytes));
    if (!parsed) {
        return { errors: ["Unrecoverable JSON uplink"] };
    }

    var data = parsed.obj;
    if (parsed.partial) {
        data.partial_payload = true;
    }

    // {"cfgVersion":1,"cfgCmd":n,"cfgTxn":n,"cfgParam":n,"cfgResult":n}
    if (data.cfgVersion !== undefined && data.cfgResult !== undefined) {
        data.message_type = "ProvisioningResult";
        data.result_description = resultDescription(Number(data.cfgResult));
        data.reboot_required = Number(data.cfgResult) === 6;
        return { data: data };
    }

    switch (data.t) {
    case "hb":
        // {"t":"hb","s":seq,"b":boot_count,"r":recovery_resets}
        var response = buildHeartbeatResponse(data.s);
        data.message_type = "Heartbeat";
        data.heartbeat_sequence = Number(data.s);
        data.boot_count = Number(data.b);
        data.recovery_reset_count = Number(data.r);
        if (response) {
            // A ChirpStack integration must enqueue this hint as a separate downlink.
            data.auto_downlink = response;
        } else {
            data.heartbeat_sequence_error = "Missing or invalid heartbeat sequence";
        }
        return { data: data };
    case "d":
        // {"t":"d","b":boot_count,"r":recovery_resets,"q":recovery_reason,"h":boot_reset_reason}
        data.message_type = "DiagnosticBoot";
        data.boot_count = Number(data.b);
        data.recovery_reset_count = Number(data.r);
        data.last_recovery_reason = Number(data.q);
        data.last_recovery_reason_text = recoveryReasonDescription(Number(data.q));
        data.boot_reset_reason = Number(data.h);
        data.boot_reset_reason_text = bootResetDescription(Number(data.h));
        return { data: data };
    case "f":
        // {"t":"f","n":failed_confirmed,"s":failure_seconds,"m":motor_toggle}
        data.message_type = "DiagnosticFailures";
        data.failed_confirmed_uplinks = Number(data.n);
        data.uplink_failure_seconds = Number(data.s);
        return { data: data };
    case "u":
        // {"t":"u","a":adr,"d":datarate,"c":class}
        data.message_type = "DiagnosticRadio";
        data.adr_enabled = Number(data.a) === 1;
        data.current_datarate = Number(data.d);
        data.device_class = deviceClassName(Number(data.c));
        return { data: data };
    case "x":
        // {"t":"x","f":rx2_khz,"d":rx2_dr,"c":rxc_khz,"e":rxc_dr}
        data.message_type = "DiagnosticReceiveChannels";
        data.rx2_frequency_khz = Number(data.f);
        data.rx2_datarate = Number(data.d);
        data.rxc_frequency_khz = Number(data.c);
        data.rxc_datarate = Number(data.e);
        return { data: data };
    case "c":
        // {"t":"c","v":[8 x khz]}
        data.message_type = "DiagnosticUplinkChannels";
        if (Array.isArray(data.v)) {
            data.uplink_frequencies_khz = data.v;
        }
        return { data: data };
    case "v":
        // {"t":"v","v":"1.1.0","e":"<first 8 hex of ELF SHA-256>"}
        data.message_type = "DiagnosticFirmware";
        data.firmware_version = String(data.v);
        data.firmware_elf_id = String(data.e);
        return { data: data };
    }

    // Everything else is an event/response frame (rwDevButton, alarms,
    // schedules, energy summary); fields are passed through unchanged.
    data.message_type = data.rwDevButton !== undefined ? "DeviceEvent" : "JsonUplink";
    return { data: data };
}

/* ── Binary power telemetry (FPort 2, 73 bytes) ───────────── */

function decodeTelemetry(bytes) {
    if (bytes.length !== TELEMETRY_LENGTH || bytes[0] !== 0x01) {
        return {
            errors: [
                "Invalid binary telemetry: expected 73 bytes beginning with 0x01; got " +
                bytes.length + " bytes"
            ]
        };
    }

    // Firmware encoding (energy.c):
    //   voltage x10 (V), current x100 (A),
    //   active/reactive/apparent power: (int16)(W / 100) -> 1 count = 100 W,
    //   power factor x1000, frequency x100 (Hz), energy x1000 (Wh -> kWh),
    //   temperature x10 (degC).
    // Power is decoded to W (and var / VA), the same unit as the MQTT telemetry.
    var flags = bytes[71];
    return {
        data: {
            message_type: "BinaryTelemetry",
            protocol_version: bytes[0],
            lora_uplink_counter: u32(bytes, 1),
            voltage_a: u16(bytes, 5) / 10,
            voltage_b: u16(bytes, 7) / 10,
            voltage_c: u16(bytes, 9) / 10,
            voltage_ab: u16(bytes, 11) / 10,
            voltage_bc: u16(bytes, 13) / 10,
            voltage_ca: u16(bytes, 15) / 10,
            current_a: u16(bytes, 17) / 100,
            current_b: u16(bytes, 19) / 100,
            current_c: u16(bytes, 21) / 100,
            active_power_a: i16(bytes, 23) * 100,
            active_power_b: i16(bytes, 25) * 100,
            active_power_c: i16(bytes, 27) * 100,
            total_active_power: i16(bytes, 29) * 100,
            reactive_power_a: i16(bytes, 31) * 100,
            reactive_power_b: i16(bytes, 33) * 100,
            reactive_power_c: i16(bytes, 35) * 100,
            total_reactive_power: i16(bytes, 37) * 100,
            apparent_power_a: u16(bytes, 39) * 100,
            apparent_power_b: u16(bytes, 41) * 100,
            apparent_power_c: u16(bytes, 43) * 100,
            total_apparent_power: u16(bytes, 45) * 100,
            power_factor_a: i16(bytes, 47) / 1000,
            power_factor_b: i16(bytes, 49) / 1000,
            power_factor_c: i16(bytes, 51) / 1000,
            total_power_factor: i16(bytes, 53) / 1000,
            frequency: u16(bytes, 55) / 100,
            total_energy_kwh: round(u32(bytes, 57) / 1000, 3),
            temperature: i16(bytes, 61) / 10,
            epoch: u32(bytes, 63),
            motor_remaining_time: u32(bytes, 67),
            relay_state: !!(flags & 0x01),
            rpc_command_active: !!(flags & 0x04),
            electricity: !!(flags & 0x08),
            phases_available: (flags >> 4) & 0x03
            // status_run (flags bit 1), schedule_active (flags bit 2) and
            // motor_state (byte 72) intentionally not decoded: see the header.
        }
    };
}

/* ── FUOTA answers (FPorts 200, 201, 202) ─────────────────── */

function statusBits(value, names) {
    var result = {};
    for (var bit = 0; bit < names.length; bit++) {
        if (names[bit]) {
            result[names[bit]] = !!(value & (1 << bit));
        }
    }
    return result;
}

function decodeFuotaCommands(port, bytes) {
    var commands = [];
    var i = 0;
    while (i < bytes.length) {
        var cid = bytes[i++];
        var cmd = { cid: cid };
        var need = 0;

        if (cid === 0x00) {
            need = 2;
            if (i + need > bytes.length) break;
            cmd.command = "PackageVersionAns";
            cmd.package_identifier = bytes[i];
            cmd.package_version = bytes[i + 1];
        } else if (port === PORT_CLOCK_SYNC && cid === 0x01) {
            need = 5;
            if (i + need > bytes.length) break;
            var param = bytes[i + 4];
            cmd.command = "AppTimeReq";
            cmd.device_time_gps_epoch = u32(bytes, i);
            cmd.ans_required = ((param >> 4) & 0x01) === 1;
            cmd.token_req = param & 0x0F;
        } else if (port === PORT_CLOCK_SYNC && cid === 0x02) {
            need = 5;
            if (i + need > bytes.length) break;
            cmd.command = "DeviceAppTimePeriodicityAns";
            cmd.not_supported = !!(bytes[i] & 0x01);
            cmd.device_time_gps_epoch = u32(bytes, i + 1);
        } else if (port === PORT_MCAST_SETUP && cid === 0x01) {
            // McGroupStatusAns: status byte, then McGroupID + McAddr (5 bytes)
            // for every bit set in AnsGroupMask.
            need = 1;
            if (i + need > bytes.length) break;
            var mask = bytes[i] & 0x0F;
            var groupCount = (mask & 1) + ((mask >> 1) & 1) + ((mask >> 2) & 1) + ((mask >> 3) & 1);
            need += groupCount * 5;
            if (i + need > bytes.length) break;
            cmd.command = "McGroupStatusAns";
            cmd.ans_group_mask = mask;
            cmd.nb_total_groups = (bytes[i] >> 4) & 0x07;
            cmd.groups = [];
            for (var g = 0; g < groupCount; g++) {
                var at = i + 1 + g * 5;
                cmd.groups.push({ id: bytes[at] & 0x03, mc_addr: u32(bytes, at + 1) });
            }
        } else if (port === PORT_MCAST_SETUP && (cid === 0x02 || cid === 0x03)) {
            need = 1;
            if (i + need > bytes.length) break;
            cmd.command = cid === 0x02 ? "McGroupSetupAns" : "McGroupDeleteAns";
            cmd.mc_group_id = bytes[i] & 0x03;
            cmd[cid === 0x02 ? "id_error" : "mc_group_undefined"] = !!(bytes[i] & 0x04);
        } else if (port === PORT_MCAST_SETUP && (cid === 0x04 || cid === 0x05)) {
            need = 1;
            if (i + need > bytes.length) break;
            var status = bytes[i];
            cmd.command = cid === 0x04 ? "McClassCSessionAns" : "McClassBSessionAns";
            cmd.mc_group_id = status & 0x03;
            var errors = statusBits(status, [null, null, "dr_error", "freq_error", "mc_group_undefined"]);
            for (var key in errors) { cmd[key] = errors[key]; }
            if ((status & 0x1C) === 0) {
                need += 3;
                if (i + need > bytes.length) break;
                cmd.time_to_start_s = u24(bytes, i + 1);
            }
        } else if (port === PORT_FRAGMENTATION && cid === 0x01) {
            need = 4;
            if (i + need > bytes.length) break;
            var rxAndIndex = u16(bytes, i);
            cmd.command = "FragSessionStatusAns";
            cmd.frag_index = (rxAndIndex >> 14) & 0x03;
            cmd.nb_frag_received = rxAndIndex & 0x3FFF;
            cmd.missing_frag = bytes[i + 2];
            cmd.not_enough_matrix_memory = !!(bytes[i + 3] & 0x01);
        } else if (port === PORT_FRAGMENTATION && (cid === 0x02 || cid === 0x03)) {
            need = 1;
            if (i + need > bytes.length) break;
            var fragStatus = bytes[i];
            cmd.command = cid === 0x02 ? "FragSessionSetupAns" : "FragSessionDeleteAns";
            // SetupAns carries the index in bits 7-6, DeleteAns in bits 1-0.
            cmd.frag_index = cid === 0x02 ? (fragStatus >> 6) & 0x03 : fragStatus & 0x03;
            var fragErrors = cid === 0x02
                ? statusBits(fragStatus, ["encoding_unsupported", "not_enough_memory",
                                          "frag_session_index_not_supported", "wrong_descriptor"])
                : statusBits(fragStatus, [null, null, "session_does_not_exist"]);
            for (var name in fragErrors) { cmd[name] = fragErrors[name]; }
        } else {
            return {
                errors: ["Unknown FUOTA command 0x" + cid.toString(16) + " on FPort " + port]
            };
        }

        commands.push(cmd);
        i += need;
    }

    if (i < bytes.length || commands.length === 0) {
        return { errors: ["Truncated FUOTA frame on FPort " + port + ": " + bytesToHex(bytes)] };
    }
    return {
        data: {
            message_type: "Fuota",
            package: port === PORT_MCAST_SETUP ? "TS004 multicast setup"
                : port === PORT_FRAGMENTATION ? "TS005 fragmentation"
                : "TS003 clock sync",
            commands: commands
        }
    };
}

/* ── Entry point ───────────────────────────────────────────── */

function decodeUplink(input) {
    var bytes = input && input.bytes;
    if (!Array.isArray(bytes) || bytes.length === 0) {
        return { errors: ["Empty or invalid payload"] };
    }
    var port = input.fPort;

    if (port === PORT_MCAST_SETUP || port === PORT_FRAGMENTATION ||
        port === PORT_CLOCK_SYNC) {
        return decodeFuotaCommands(port, bytes);
    }

    if (port !== undefined && port !== PORT_APP) {
        return { errors: ["Unexpected uplink FPort " + port] };
    }

    if (bytes[0] === 0x7B) {  // '{'
        return decodeJsonUplink(bytes);
    }
    return decodeTelemetry(bytes);
}

function isIntegerInRange(value, minimum, maximum) {
    return typeof value === "number" &&
        isFinite(value) &&
        Math.floor(value) === value &&
        value >= minimum &&
        value <= maximum;
}

function normalizeBoolean(value, name) {
    if (value === true || value === 1 || value === "1" ||
        value === "true" || value === "enabled" || value === "on") {
        return 1;
    }
    if (value === false || value === 0 || value === "0" ||
        value === "false" || value === "disabled" || value === "off") {
        return 0;
    }
    throw new Error(name + " must be true/false or 1/0");
}

function normalizeDatarate(value) {
    if (typeof value === "string") {
        var match = /^DR([0-5])$/i.exec(value);
        if (match) {
            value = Number(match[1]);
        }
    }
    value = Number(value);
    if (!isIntegerInRange(value, 0, 5)) {
        throw new Error("Initial data rate must be DR0 through DR5");
    }
    return value;
}

function normalizeTransactionId(data) {
    var value = data.transactionId;
    if (value === undefined) {
        value = data.transaction_id;
    }
    value = Number(value);
    if (!isIntegerInRange(value, 0, 0xFFFF)) {
        throw new Error("transactionId must be an integer from 0 to 65535");
    }
    return value;
}

function parameterNumber(parameter) {
    if (typeof parameter === "number" &&
        isIntegerInRange(parameter, 0, 0xFF)) {
        return parameter;
    }

    var names = {
        activation: 0x01,
        activation_mode: 0x01,
        adr: 0x02,
        adr_enabled: 0x02,
        datarate: 0x03,
        initial_datarate: 0x03,
        uplink_interval: 0x10,
        uplink_interval_seconds: 0x10,
        diagnostics_enabled: 0x11,
        diagnostics_interval: 0x12,
        diagnostics_interval_seconds: 0x12,
        uplink_channels: 0x20,
        rx2_configuration: 0x21
    };
    var key = String(parameter || "").toLowerCase();
    if (names[key] === undefined) {
        throw new Error("Unknown or unsupported SET parameter: " + key);
    }
    return names[key];
}

function encodeParameterValue(parameter, value) {
    var result = [];
    var number;

    switch (parameter) {
    case 0x01:
        if (typeof value === "string") {
            value = value.toUpperCase() === "OTAA" ? 1 :
                value.toUpperCase() === "ABP" ? 0 : value;
        }
        result.push(normalizeBoolean(value, "activation (OTAA=1, ABP=0)"));
        break;
    case 0x02:
    case 0x11:
        result.push(normalizeBoolean(value, "boolean parameter"));
        break;
    case 0x03:
        result.push(normalizeDatarate(value));
        break;
    case 0x10:
    case 0x12:
        number = Number(value);
        if (!isIntegerInRange(number, 60, 86400)) {
            throw new Error("Interval must be 60 to 86400 seconds");
        }
        putU32LE(result, number);
        break;
    case 0x20:
        var channels = Array.isArray(value) ? value : value.frequenciesHz;
        var allowedChannels = [
            923500000, 923400000, 923200000, 923700000,
            924200000, 924400000, 924600000, 924800000
        ];
        if (!Array.isArray(channels) || channels.length !== 8) {
            throw new Error("Firmware requires exactly eight uplink channel parameters");
        }
        for (var i = 0; i < channels.length; i++) {
            number = Number(channels[i]);
            if (number === 0) {
                result.push(0, 0, 0, 0);
                continue;
            }
            if (!isIntegerInRange(number, 1, 0xFFFFFFFF)) {
                throw new Error("Channel frequencies must be positive uint32 values");
            }
            if (allowedChannels.indexOf(number) === -1) {
                throw new Error("Channel frequency is not in the AS923 gateway channel pool");
            }
            if (channels.slice(0, i).filter(function (v) { return Number(v) !== 0; }).indexOf(number) !== -1) {
                throw new Error("Uplink channel frequencies must be distinct");
            }
            putU32LE(result, number);
        }
        break;
    case 0x21:
        if (!value || typeof value !== "object") {
            throw new Error("RX2 value must contain frequencyHz and datarate");
        }
        number = Number(value.frequencyHz);
        if (number !== 923200000 || Number(value.datarate) !== 2) {
            throw new Error("Firmware requires RX2 at 923200000 Hz / DR2");
        }
        putU32LE(result, number);
        result.push(2);
        break;
    case 0x30:
    case 0x31:
    case 0x32:
    case 0x33:
    case 0x34:
    case 0x35:
        throw new Error("Credential SETs are rejected by this build because NVS encryption is disabled");
    default:
        throw new Error("Unsupported SET parameter ID 0x" +
            parameter.toString(16));
    }
    return result;
}

function encodeDownlink(input) {
    try {
        var data = input && input.data;
        if (!data || typeof data !== "object") {
            throw new Error("input.data must describe a provisioning command");
        }

        var command = String(data.command || "").toLowerCase();
        var opcodes = {
            begin: 0x01,
            commit: 0x03,
            abort: 0x04,
            reboot: 0x05,
            safe_reboot: 0x05,
            heartbeat_response: 0x06,
            heartbeat_ack: 0x06,
            request_diagnostics: 0x07,
            diagnostics: 0x07
        };
        var bytes;

        if (command === "set" || command === "set_parameter") {
            var transactionId = normalizeTransactionId(data);
            var parameter = parameterNumber(data.parameter !== undefined
                ? data.parameter
                : data.parameterId !== undefined
                    ? data.parameterId
                    : data.parameter_id);
            var valueBytes = encodeParameterValue(parameter, data.value);
            bytes = [
                0x01, 0x02,
                (transactionId >>> 8) & 0xFF,
                transactionId & 0xFF,
                parameter,
                valueBytes.length
            ].concat(valueBytes);
        } else if (command === "heartbeat_response" ||
                   command === "heartbeat_ack") {
            var response = buildHeartbeatResponse(data.sequence);
            if (!response) {
                throw new Error("Heartbeat response needs a sequence from 0 to 65535");
            }
            bytes = response.bytes;
        } else {
            var opcode = opcodes[command];
            if (opcode === undefined) {
                throw new Error("Unsupported command: " + command);
            }
            var id = normalizeTransactionId(data);
            bytes = [0x01, opcode, (id >>> 8) & 0xFF, id & 0xFF];
        }

        return { fPort: 3, bytes: bytes };
    } catch (error) {
        return { errors: [error.message] };
    }
}

function parameterName(parameter) {
    var names = {
        0x01: "activation_mode",
        0x02: "adr_enabled",
        0x03: "initial_datarate",
        0x10: "uplink_interval_seconds",
        0x11: "diagnostics_enabled",
        0x12: "diagnostics_interval_seconds",
        0x20: "uplink_channels",
        0x21: "rx2_configuration",
        0x30: "DevEUI",
        0x31: "JoinEUI",
        0x32: "AppKey",
        0x33: "DevAddr",
        0x34: "NwkSKey",
        0x35: "AppSKey"
    };
    return names[parameter] || "unknown";
}

function decodeDownlink(input) {
    var bytes = input && input.bytes;
    if (!Array.isArray(bytes) || bytes.length < 4 || bytes[0] !== 0x01) {
        return { errors: ["Invalid provisioning frame"] };
    }

    var opcode = bytes[1];
    var transactionId = (bytes[2] << 8) | bytes[3];
    var commands = {
        0x01: "begin",
        0x02: "set",
        0x03: "commit",
        0x04: "abort",
        0x05: "safe_reboot",
        0x06: "heartbeat_response",
        0x07: "request_diagnostics"
    };
    if (commands[opcode] === undefined) {
        return { errors: ["Unsupported provisioning opcode 0x" +
            opcode.toString(16)] };
    }
    var data = {
        protocol_version: bytes[0],
        opcode: opcode,
        command: commands[opcode] || "unknown",
        transaction_id: transactionId
    };

    if (opcode === 0x02) {
        if (bytes.length < 6 || bytes.length !== 6 + bytes[5]) {
            return { errors: ["Malformed SET frame length"] };
        }
        data.parameter_id = bytes[4];
        data.parameter = parameterName(bytes[4]);
        data.value_bytes = bytes.slice(6);
        if (bytes[4] === 0x01 && bytes[5] === 1) {
            data.value = bytes[6] ? "OTAA" : "ABP";
        } else if ((bytes[4] === 0x02 || bytes[4] === 0x11) &&
                   bytes[5] === 1) {
            data.value = bytes[6] === 1;
        } else if (bytes[4] === 0x03 && bytes[5] === 1) {
            data.value = "DR" + bytes[6];
        } else if ((bytes[4] === 0x10 || bytes[4] === 0x12) &&
                   bytes[5] === 4) {
            data.value_seconds = u32(bytes, 6);
        } else if (bytes[4] === 0x20 && bytes[5] === 32) {
            data.value_frequencies_hz = [];
            for (var channelIndex = 0; channelIndex < 8; channelIndex++) {
                data.value_frequencies_hz.push(u32(bytes, 6 + channelIndex * 4));
            }
        } else if (bytes[4] === 0x21 && bytes[5] === 5) {
            data.value = {
                frequency_hz: u32(bytes, 6),
                datarate: bytes[10]
            };
        }
    } else if (opcode === 0x06) {
        if (bytes.length !== 4) {
            return { errors: ["Heartbeat response must be exactly 4 bytes"] };
        }
        data.sequence = transactionId;
    } else if (bytes.length !== 4) {
        return { errors: ["Unexpected bytes after provisioning command"] };
    }

    return { data: data };
}

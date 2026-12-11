// ChirpStack v4 codec for SmartWell LoRaWAN uplinks and FPort 3 commands.

function u16(bytes, offset) {
    return bytes[offset] | (bytes[offset + 1] << 8);
}

function i16(bytes, offset) {
    var value = u16(bytes, offset);
    return value > 0x7FFF ? value - 0x10000 : value;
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

function decodeJsonUplink(bytes) {
    var parsed = parseJsonTolerant(bytesToString(bytes));
    if (!parsed) {
        return { errors: ["Unrecoverable JSON uplink"] };
    }

    var data = parsed.obj;
    if (parsed.partial) {
        data.partial_payload = true;
    }

    if (data.cfgVersion !== undefined && data.cfgResult !== undefined) {
        data.message_type = "ProvisioningResult";
        data.result_description = resultDescription(Number(data.cfgResult));
        data.reboot_required = Number(data.cfgResult) === 6;
        return { data: data };
    }

    if (data.t === "hb") {
        var response = buildHeartbeatResponse(data.s);
        data.message_type = "Heartbeat";
        if (response) {
            // A ChirpStack integration must enqueue this hint as a separate downlink.
            data.auto_downlink = response;
        } else {
            data.heartbeat_sequence_error = "Missing or invalid heartbeat sequence";
        }
        return { data: data };
    }

    if (data.t === "d") {
        data.message_type = "DiagnosticBoot";
    } else if (data.t === "f") {
        data.message_type = "DiagnosticFailures";
    } else if (data.t === "u") {
        data.message_type = "DiagnosticRadio";
        data.adr_enabled = Number(data.a) === 1;
        data.current_datarate = Number(data.d);
        data.device_class = Number(data.c);
    } else if (data.t === "x") {
        data.message_type = "DiagnosticReceiveChannels";
        data.rx2_frequency_khz = Number(data.f);
        data.rx2_datarate = Number(data.d);
        data.rxc_frequency_khz = Number(data.c);
        data.rxc_datarate = Number(data.e);
    } else if (data.t === "c") {
        data.message_type = "DiagnosticUplinkChannels";
        if (Array.isArray(data.v)) {
            data.uplink_frequencies_khz = data.v;
        }
    } else {
        data.message_type = data.message_type || "JsonUplink";
    }
    return { data: data };
}

function decodeTelemetry(bytes) {
    if (bytes.length !== 73 || bytes[0] !== 0x01) {
        return {
            errors: [
                "Invalid binary telemetry: expected 73 bytes beginning with 0x01; got " +
                bytes.length + " bytes"
            ]
        };
    }

    var flags = bytes[71];
    var scheduleActive = !!(flags & 0x04);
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
            active_power_a: i16(bytes, 23) / 100,
            active_power_b: i16(bytes, 25) / 100,
            active_power_c: i16(bytes, 27) / 100,
            total_active_power: i16(bytes, 29) / 100,
            reactive_power_a: i16(bytes, 31) / 100,
            reactive_power_b: i16(bytes, 33) / 100,
            reactive_power_c: i16(bytes, 35) / 100,
            total_reactive_power: i16(bytes, 37) / 100,
            apparent_power_a: u16(bytes, 39) / 100,
            apparent_power_b: u16(bytes, 41) / 100,
            apparent_power_c: u16(bytes, 43) / 100,
            total_apparent_power: u16(bytes, 45) / 100,
            power_factor_a: i16(bytes, 47) / 1000,
            power_factor_b: i16(bytes, 49) / 1000,
            power_factor_c: i16(bytes, 51) / 1000,
            total_power_factor: i16(bytes, 53) / 1000,
            frequency: u16(bytes, 55) / 100,
            total_energy_kwh: u32(bytes, 57) / 1000,
            temperature: i16(bytes, 61) / 10,
            epoch: u32(bytes, 63),
            motor_remaining_time: u32(bytes, 67),
            relay_state: !!(flags & 0x01),
            status_run: !!(flags & 0x02),
            schedule_active: scheduleActive,
            rpc_command_active: scheduleActive,
            electricity: !!(flags & 0x08),
            phases_available: (flags >> 4) & 0x03,
            motor_state: bytes[72]
        }
    };
}

function decodeUplink(input) {
    var bytes = input && input.bytes;
    if (!Array.isArray(bytes) || bytes.length === 0) {
        return { errors: ["Empty or invalid payload"] };
    }

    if (bytes[0] === 0x7B) {
        return decodeJsonUplink(bytes);
    }

    if (bytes.length === 6 && bytes[0] === 0x01) {
        var param = bytes[5];
        return {
            data: {
                message_type: "AppTimeReq",
                device_time_gps_epoch: u32(bytes, 1),
                ans_required: ((param >> 4) & 0x01) === 1,
                token_req: param & 0x0F
            }
        };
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

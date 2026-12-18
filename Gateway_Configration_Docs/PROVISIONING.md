# LoRaWAN downlink provisioning

This file is the compact protocol summary. For complete byte-for-byte gateway
payloads, worked transactions, result handling, heartbeat examples, and
operator steps, see [GATEWAY_COMMAND_MANUAL.md](GATEWAY_COMMAND_MANUAL.md) or
the [PDF manual](GATEWAY_COMMAND_MANUAL.pdf).
For firmware persistence, security constraints, recovery behavior, and field
validation, see [DEVELOPER_HANDOVER.md](DEVELOPER_HANDOVER.md).

## ChirpStack desktop tool

The GUI is in `downlink commands script`. From that directory, install
dependencies with `python -m pip install -r requirements.txt` and run
`python chirpstack_downlink_gui.py`.

The GUI remembers the gRPC address, DevEUI, API key, TLS/confirmed settings,
FPort, command values, and next transaction ID in
`chirpstack_settings.json`. The API key is Windows-user encrypted with DPAPI;
it is not written as readable text. The transaction ID is displayed in decimal
and encoded big-endian in the command frame. Logs are written to
`downlink_commands.log`; they do not contain the API key. Both runtime files
are ignored by Git.

Selecting a parameter builds and queues BEGIN, SET, and COMMIT in order. Other
commands are selected from the same dropdown. Provisioning commands use the
firmware-required FPort 3. Queue acceptance does not prove delivery, so verify
each command's FPort 2 `cfgResult` in ChirpStack. A partly queued transaction
is saved as pending and must be aborted before starting another configuration.

**Set LoRaWAN credentials** sends DevEUI, JoinEUI, AppKey, DevAddr, NwkSKey and
AppSKey in one BEGIN → SET… → COMMIT transaction. Enter hex exactly as
ChirpStack shows it (MSB first); the GUI converts DevAddr to the little-endian
order the firmware expects. Leave a field blank to keep the device's current
value. Credentials are never written to the settings JSON, and AppKey, NwkSKey
and AppSKey are hidden in the preview and in `downlink_commands.log`.

The device accepts credentials only once its NVS is encrypted (HMAC scheme);
otherwise cfgResult is 4. A successful commit returns cfgResult 6. Before
sending **Request safe reboot**, create or update the device in ChirpStack with
the new DevEUI and AppKey. If the DevEUI changed, put the new DevEUI in
"Device DevEUI" afterwards to reach the device. The supplied PDF's
RX2 frequency differs from the current firmware validator: the GUI uses
923200000 Hz / DR2, which the current source accepts. Verify the network-server
and regulatory channel plan before deploying radio changes.

Provisioning commands are binary LoRaWAN application payloads on FPort 3. Multi-byte transaction IDs are big-endian. Numeric configuration values are little-endian unless noted otherwise.

## Frame format

All commands start with protocol version `0x01`, opcode, and a 16-bit transaction ID:

| Opcode | Command | Payload after transaction ID |
| --- | --- | --- |
| `0x01` | Begin configuration transaction | None |
| `0x02` | Set parameter | Parameter ID, one-byte value length, value |
| `0x03` | Commit transaction | None |
| `0x04` | Abort transaction | None |
| `0x05` | Request safe reboot | None |
| `0x06` | Heartbeat response | None; transaction ID must equal the heartbeat sequence |
| `0x07` | Request diagnostic report | None |

A `Set parameter` frame is:

```text
01 02 <txn-hi> <txn-lo> <parameter-id> <value-length> <value...>
```

Begin, commit, abort, reboot, heartbeat-response, and diagnostic-request frames are four bytes total. Configuration writes must be bracketed by begin and commit; use the same transaction ID throughout.

## Parameters

| ID | Parameter | Encoding and accepted values |
| --- | --- | --- |
| `0x01` | Activation | One byte: `0` = ABP, `1` = OTAA |
| `0x02` | ADR | One byte: `0` = disabled, `1` = enabled |
| `0x03` | Initial data rate | One byte: AS923 DR0 through DR5 |
| `0x10` | Uplink interval | `uint32` seconds, 60–86400 |
| `0x11` | Periodic diagnostics | One byte: `0` = disabled, `1` = enabled |
| `0x12` | Diagnostics interval | `uint32` seconds, 60–86400 |
| `0x20` | Uplink channels | Eight `uint32` channel parameters in Hz; `0` disables that channel. Allowed enabled frequencies: 923500000, 923400000, 923200000, 923700000, 924200000, 924400000, 924600000, 924800000 |
| `0x21` | RX2 frequency and data rate | `uint32` frequency in Hz followed by one DR byte; currently restricted to 923200000 Hz / DR2 |
| `0x30` | DevEUI | 8 bytes |
| `0x31` | JoinEUI | 8 bytes |
| `0x32` | AppKey | 16 bytes |
| `0x33` | DevAddr | `uint32` |
| `0x34` | ABP NwkSKey | 16 bytes |
| `0x35` | ABP AppSKey | 16 bytes |

Intervals and diagnostic enablement take effect immediately. Activation, ADR/data rate, channel, RX2, and credential changes are staged for the next reboot. A committed radio/credential change returns result `6` (`reboot required`); send opcode `0x05` to perform the safe reboot.

Credential changes are rejected unless ESP-IDF NVS encryption is enabled. The current project configuration has NVS encryption disabled, so credentials cannot currently be changed through provisioning. Secret values are never logged or echoed in command results.

## Results and health reports

Command results are queued as JSON uplinks on FPort 2:

```json
{"cfgVersion":1,"cfgCmd":2,"cfgTxn":7,"cfgParam":16,"cfgResult":0}
```

Result codes are `0` success, `1` malformed frame, `2` invalid transaction, `3` invalid value, `4` secure storage required, `5` storage error, and `6` reboot required.

The device sends a confirmed heartbeat once after boot and then hourly on FPort 2:

```json
{"t":"hb","s":1,"b":12,"r":2}
```

The network-server application must reply on FPort 3 with `01 06 <sequence-hi> <sequence-lo>`. The device waits two minutes, then retries five times at five-minute intervals. If no matching application response arrives, it requests a safe reboot.

Diagnostic reports are sent as five confirmed JSON uplinks (`t` values `d`, `f`, `u`, `x`, and `c`). `d` reports boot/reset counts and reset reasons; `f` reports confirmed-uplink failures, failure duration in seconds, and motor state; `u` reports ADR, current data rate, and MAC class; `x` reports RX2/RXC frequency in kHz and their data rates; `c` reports configured uplink frequencies in kHz. A reboot or uplink failure report remains pending until all diagnostic parts are acknowledged.

Before a recovery reboot, the device turns the motor off and sends a confirmed `{"rwDevButton":2,"active":false,"status_run":false}` uplink. It restores a previously running motor only if this status uplink was acknowledged and, after reboot, valid readings and all three phase-voltage safety checks pass. Otherwise it keeps the motor off.

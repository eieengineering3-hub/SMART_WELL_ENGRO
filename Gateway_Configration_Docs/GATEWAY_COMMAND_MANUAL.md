# SmartWell LoRaWAN Gateway Command Manual

Firmware protocol version 1

## 1. Purpose and important limits

This manual describes the binary provisioning commands accepted by the SmartWell
ESP32 LoRaWAN firmware. Commands are application payload bytes, not LoRaWAN MAC
commands.

**Credential storage:** the firmware is built with HMAC-based NVS encryption
(eFuse KEY5). Credential writes (DevEUI, JoinEUI, AppKey, DevAddr, NwkSKey,
AppSKey) are accepted only once NVS is actually encrypted on the device. They
are still rejected with result code 4 while the encryption migration is
deferred: on the first boot of a FUOTA image, until the image passes its boot
self-test and the device reboots once more (send opcode 05). Flash encryption
is not enabled, so the firmware image itself remains readable from flash.

The firmware currently accepts only this AS923 uplink channel plan:

- 923500000 Hz
- 923400000 Hz
- 923200000 Hz

RX2 is restricted to 923200000 Hz at DR2. Stored configurations from builds
using 923300000 Hz are migrated to this frequency at load. These are firmware
constraints, not general LoRaWAN or regulatory recommendations. Confirm the
network-server and local regulatory configuration before deployment.

## 2. Sending a command

Queue provisioning payloads on **FPort 3**. The device sends command results,
heartbeat messages, diagnostics, and ordinary application uplinks on **FPort
2**. In ChirpStack, submit the bytes represented by the hex strings below
(encode them as the API's required binary/base64 data field when using its API).

The device must be active and reachable. Firmware uses Class C operation;
actual delivery still depends on the network server, gateway, radio coverage,
and downlink scheduling.

### Frame format

All commands begin with:

```text
01 <opcode> <transaction-id-high> <transaction-id-low>
```

The transaction ID is 16-bit **big-endian**. For parameter writes, append:

```text
<parameter-id> <value-length> <value-bytes...>
```

Multi-byte parameter values are **little-endian**. Byte arrays (EUIs and keys)
are sent in the byte order supplied; the firmware copies these bytes without
reversing them. Use one transaction ID for BEGIN, each SET, COMMIT or ABORT.
Use a fresh ID for a new configuration transaction. A heartbeat response is the
exception: its transaction ID must equal the sequence (`s`) of the heartbeat
being answered.

## 3. Command opcodes

| Opcode | Command | Payload after transaction ID |
| --- | --- | --- |
| `01` | BEGIN configuration transaction | None |
| `02` | SET parameter | Parameter ID, one-byte length, value |
| `03` | COMMIT configuration transaction | None |
| `04` | ABORT configuration transaction | None |
| `05` | Request safe reboot | None |
| `06` | Heartbeat application response | None; ID must match heartbeat `s` |
| `07` | Request five-part diagnostic report | None |

Each non-SET command is four bytes total. Examples:

| Action | Hex payload |
| --- | --- |
| Begin transaction `0x1234` | `01 01 12 34` |
| Commit transaction `0x1234` | `01 03 12 34` |
| Abort transaction `0x1234` | `01 04 12 34` |
| Request safe reboot, ID `0x1235` | `01 05 12 35` |
| Reply to heartbeat sequence `0x0001` | `01 06 00 01` |
| Request diagnostics, ID `0x1236` | `01 07 12 36` |

Reboot (`05`) is rejected while a configuration transaction is open. It does
not require a matching open transaction; use a unique ID for server-side
tracking. After a radio-setting commit, send a separate reboot command to apply
the staged settings.

## 4. Parameter reference and exact SET examples

The examples use transaction ID `0x1234`. The SET frame prefix is:
`01 02 12 34`.

| ID | Parameter | Accepted value |
| --- | --- | --- |
| `01` | Activation mode | One byte: `00` ABP, `01` OTAA |
| `02` | ADR | One byte: `00` disabled, `01` enabled |
| `03` | Initial data rate | One byte: AS923 DR0 through DR5 (`00`-`05`) |
| `10` | Uplink interval | `uint32` seconds, 60-86400, little-endian |
| `11` | Periodic diagnostics | One byte: `00` disabled, `01` enabled |
| `12` | Diagnostics interval | `uint32` seconds, 60-86400, little-endian |
| `20` | Uplink channel list | Eight little-endian `uint32` parameters from the 923.2–924.8 MHz AS923 pool; `0` disables a channel |
| `21` | RX2 frequency and DR | Little-endian `uint32` Hz, then one DR byte |
| `30` | DevEUI | 8 raw bytes |
| `31` | JoinEUI | 8 raw bytes |
| `32` | AppKey | 16 raw bytes |
| `33` | DevAddr | Little-endian `uint32` |
| `34` | ABP NwkSKey | 16 raw bytes |
| `35` | ABP AppSKey | 16 raw bytes |

Exact examples:

| Setting | Hex SET payload |
| --- | --- |
| OTAA | `01 02 12 34 01 01 01` |
| ADR enabled | `01 02 12 34 02 01 01` |
| Initial DR5 | `01 02 12 34 03 01 05` |
| Uplink interval 600 seconds | `01 02 12 34 10 04 58 02 00 00` |
| Periodic diagnostics enabled | `01 02 12 34 11 01 01` |
| Diagnostics interval 3600 seconds | `01 02 12 34 12 04 10 0E 00 00` |
| Eight-channel plan example | `01 02 12 34 20 20 E0 7D 0B 37 40 F7 09 37 00 EA 06 37 20 8B 0E 37 40 2C 16 37 80 39 19 37 C0 46 1C 37 00 54 1F 37` |
| RX2 923200000 Hz, DR2 | `01 02 12 34 21 05 00 EA 06 37 02` |

The example encodes all eight frequencies. Each parameter must be `0` to
disable that channel or one of 923500000, 923400000, 923200000, 923700000,
924200000, 924400000, 924600000, and 924800000 Hz. At least one channel must
remain enabled. Enabled frequencies must be distinct. The configured channel
mask is applied after reboot.

Credential SET frame shapes are shown below for protocol completeness only.
Replace each bracketed field with exactly the listed number of raw bytes. These
are not sendable literal frames. The firmware returns result 4 for each of
these credential parameters while NVS is not yet encrypted on the device.

```text
DevEUI:   01 02 12 34 30 08 <8 DevEUI bytes>
JoinEUI:  01 02 12 34 31 08 <8 JoinEUI bytes>
AppKey:   01 02 12 34 32 10 <16 AppKey bytes>
DevAddr:  01 02 12 34 33 04 <4 DevAddr bytes, little-endian>
NwkSKey:  01 02 12 34 34 10 <16 NwkSKey bytes>
AppSKey:  01 02 12 34 35 10 <16 AppSKey bytes>
```

Never put real keys in documentation, logs, screenshots, tickets, or source
control. The credential bytes are stored in the order supplied; DevAddr is
decoded as a little-endian integer.

## 5. Complete configuration transaction

This example sets the uplink interval to 10 minutes, enables periodic
diagnostics, and sets their interval to one hour. All frames use transaction ID
`0x1234` and are sent in order on FPort 3:

```text
01 01 12 34
01 02 12 34 10 04 58 02 00 00
01 02 12 34 11 01 01
01 02 12 34 12 04 10 0E 00 00
01 03 12 34
```

These settings do not change the radio activation/channel settings and do not
require reboot. A radio or credential change is staged for reboot; commit
returns result 6, after which send a safe reboot command, for example
`01 05 12 35`.

If a SET fails, stop and inspect its result before committing. ABORT discards
the open transaction. Do not start a second transaction until the first is
committed or aborted.

## 6. Command-result uplinks

For each provisioning command, the device queues a JSON result on FPort 2:

```json
{"cfgVersion":1,"cfgCmd":2,"cfgTxn":4660,"cfgParam":16,"cfgResult":0}
```

Fields are decimal JSON numbers. `cfgCmd` is the opcode, `cfgTxn` is the
transaction ID, `cfgParam` is the parameter ID (zero for commands without one),
and `cfgResult` is the result code.

| Code | Meaning |
| --- | --- |
| `0` | Success |
| `1` | Bad frame |
| `2` | Bad transaction (wrong state/ID or invalid command framing) |
| `3` | Invalid value or invalid staged configuration |
| `4` | Secure storage required; credential write rejected |
| `5` | Storage error while committing |
| `6` | Commit succeeded; reboot required to apply staged radio/credential settings |

The device confirms command-result uplinks. Application integrations should
correlate each result using `cfgTxn`, `cfgCmd`, and `cfgParam`, and should not
assume a command succeeded until result code 0 or 6 is received.

## 7. Heartbeat and diagnostics

The device sends a confirmed heartbeat on FPort 2 after joining at boot, then
hourly. Example:

```json
{"t":"hb","s":1,"b":12,"r":2}
```

- `s`: 16-bit heartbeat sequence; echo this in the opcode `06` transaction ID.
- `b`: persisted boot count.
- `r`: persisted recovery-reset count.

For this example, the matching application downlink is `01 06 00 01` on FPort
3. A LoRaWAN MAC ACK by itself is not the application heartbeat response.
The firmware waits 2 minutes for the application response, then makes up to five
retries at 5-minute intervals. If the matching response is still absent after
the final retry timeout, it begins a safe recovery reset. The heartbeat is sent
again hourly after a successful response.

Opcode `07` requests a five-part confirmed report on FPort 2. The parts are:

| `t` | Example shape | Fields |
| --- | --- | --- |
| `d` | `{"t":"d","b":12,"r":2,"q":3,"h":1}` | Boot count, recovery-reset count, firmware reset reason, ESP reset reason |
| `f` | `{"t":"f","n":4,"s":1800,"m":0}` | Failed confirmed uplinks, last/current failure duration in seconds, motor state |
| `u` | `{"t":"u","a":1,"d":5,"c":2}` | ADR enabled, current MAC data rate, numeric MAC class |
| `x` | `{"t":"x","f":923200,"d":2,"c":923200,"e":2}` | RX2 frequency in kHz and DR; Class-C RX frequency in kHz and DR |
| `c` | `{"t":"c","v":[923500,923400,923200]}` | Configured uplink frequencies in kHz |

Diagnostic JSON field values are numeric; frequencies in `x` and `c` are kHz.
Reports are sent one part at a time. A part advances only after its confirmed
uplink receives a MAC ACK; a report remains pending until all five are
acknowledged. Diagnostics can also be enabled periodically using parameter
`0x11` and interval parameter `0x12`.

## 8. Reboot and link-recovery behavior

Opcode `05` requests a safe reboot. Before rebooting, the firmware prepares the
motor for shutdown and sends this confirmed status uplink on FPort 2:

```json
{"rwDevButton":2,"active":false,"status_run":false}
```

The device attempts that status uplink up to six times total (initial attempt
plus five retries). On ACK, it records the acknowledgement; after reboot, a
previously running motor is restored only if valid readings and all three
phase-voltage safety checks pass. Without the ACK or safety checks, the motor
remains off.

Recovery reset reasons reported in `q` are:

| Code | Meaning |
| --- | --- |
| `1` | Gateway-requested safe reboot |
| `2` | Heartbeat application response timed out |
| `3` | No confirmed-uplink ACK for 30 minutes |
| `4` | Staged OTAA configuration failed five joins and was rolled back |

Recovery counters and pending diagnostic status are persisted in NVS. A device
reboot does not reset those counters.

## 9. Gateway operator checklist

1. Confirm the device is joined, its DevEUI/profile are correct, and the
   network-server region/channel plan matches the deployed gateway.
2. Queue the raw command bytes on FPort 3. Use exactly the frame lengths and
   transaction IDs shown here.
3. For configuration, send BEGIN, SET frame(s), then COMMIT in order. Wait for
   each JSON result on FPort 2 and verify its `cfgTxn` and result code.
4. For radio changes, wait for result 6 and then send opcode 05 on FPort 3.
5. For heartbeats, queue the exact response `01 06 <sequence-high>
   <sequence-low>` on FPort 3. Do not treat the LoRaWAN MAC ACK as a substitute.
6. Send credential SET commands only to a device whose NVS is encrypted. A
   result 4 means the encryption migration is still pending: send opcode 05
   once, then retry. Do not retry secrets repeatedly.
7. Check the five diagnostic uplinks and gateway/network-server event logs
   before changing radio settings.

For firmware-specific implementation notes and a developer handover, see
`DEVELOPER_HANDOVER.md`.

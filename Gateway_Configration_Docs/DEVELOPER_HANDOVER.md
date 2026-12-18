# SmartWell LoRaWAN Provisioning - Developer Handover

## Scope and implementation status

This document covers the ESP32-S3 LoRaWAN provisioning and link-health
implementation in `main/lorawan/lorawan.c`, plus safe motor handling in
`main/motor/motor.c` and `main/motor/motor.h`. The matching gateway-facing
payload reference, including exact hex for every opcode and parameter, is
`GATEWAY_COMMAND_MANUAL.md`.

The firmware build was verified in the preceding implementation work. The
device was not flashed, and no ChirpStack/network-server integration test was
performed. Treat all gateway examples as protocol documentation, not field
certification.

## Gateway integration contract

- Provisioning downlinks: FPort 3, version byte `01`.
- Command-result, heartbeat, diagnostics, and reset-status uplinks: FPort 2.
- Normal binary telemetry also uses FPort 2.
- Transaction IDs are big-endian; numeric SET values are little-endian.
- SET must be inside one BEGIN/COMMIT transaction; use the same transaction ID
  for all frames in that transaction.
- Heartbeat ACK opcode `06` is a separate application downlink, and its
  transaction ID must equal the outstanding heartbeat sequence.
- The result uplink is JSON with `cfgVersion`, `cfgCmd`, `cfgTxn`, `cfgParam`,
  and `cfgResult`. Do not infer success from a LoRaWAN MAC ACK alone.

See the gateway manual for all opcode and parameter frames, accepted byte
values, exact current channel plan, examples, result codes, heartbeat JSON, and
diagnostic JSON.

### Complete gateway command index

| Opcode | Meaning |
| --- | --- |
| `01` | BEGIN configuration transaction |
| `02` | SET one parameter: parameter ID, byte length, then encoded value |
| `03` | COMMIT the current transaction |
| `04` | ABORT the current transaction |
| `05` | Request safe reboot |
| `06` | Reply to heartbeat; transaction ID equals heartbeat sequence |
| `07` | Request diagnostic report |

| Parameter ID | Meaning | Encoding |
| --- | --- | --- |
| `01` | Activation | `00` ABP; `01` OTAA |
| `02` | ADR | `00` off; `01` on |
| `03` | Initial data rate | One byte, DR0-DR5 |
| `10` | Uplink interval | Little-endian `uint32` seconds, 60-86400 |
| `11` | Periodic diagnostics | `00` off; `01` on |
| `12` | Diagnostics interval | Little-endian `uint32` seconds, 60-86400 |
| `20` | Uplink channels | Three little-endian `uint32` frequencies; 923500000, 923400000, 923200000 Hz |
| `21` | RX2 frequency/DR | `uint32` Hz plus DR; only 923200000 / DR2 accepted |
| `30` | DevEUI | 8 raw bytes |
| `31` | JoinEUI | 8 raw bytes |
| `32` | AppKey | 16 raw bytes |
| `33` | DevAddr | Little-endian `uint32` |
| `34` | NwkSKey | 16 raw bytes |
| `35` | AppSKey | 16 raw bytes |

The exact command bytes, including credential frame templates, are in
`GATEWAY_COMMAND_MANUAL.md`. Credential writes fail with result 4 until NVS
is encrypted on the device (see "Security and credentials").

## Configuration and persistence flow

1. `lorawan_config_load()` initializes firmware defaults and loads active and
   pending configuration from NVS namespace `lora_cfg`.
2. `lorawan_handle_provisioning_downlink()` validates version, frame size,
   opcode, transaction state, and transaction ID.
3. BEGIN copies active runtime settings and credentials into the staging
   objects. SET validates and mutates only the staging objects.
4. COMMIT validates the whole radio configuration, persists it, and determines
   whether a reboot is required.
5. Interval and diagnostic changes are stored in the active configuration and
   take effect without restarting the radio.
6. Activation, ADR, data rate, channels, RX2, and credentials are radio-state
   changes. These are written as pending settings and applied at the next boot.
   The command result is 6 (`reboot required`); a separate opcode `05` initiates
   the safe reboot.
7. Pending configuration is promoted after successful activation/confirmed
   uplink, depending on the activation path. A staged OTAA config that fails
   five join attempts is rolled back and raises reset reason 4.

`lorawan_config_is_valid()` accepts eight `uint32` channel parameters. A `0`
disables that position; enabled values must be distinct members of the fixed
AS923 pool: 923.2, 923.4, 923.5, 923.7, 924.2, 924.4, 924.6, and 924.8 MHz.
RX2 remains fixed at 923.2 MHz / DR2. Parameter `0x20` stores the complete
eight-channel selection and the next reboot applies it as a LoRaMAC
active/default channel mask.

## Protocol result handling

Current result codes:

| Code | Meaning |
| --- | --- |
| 0 | Success |
| 1 | Bad frame |
| 2 | Bad transaction / wrong state or transaction ID |
| 3 | Invalid value or invalid full configuration |
| 4 | Secure storage required |
| 5 | NVS/storage failure |
| 6 | Commit succeeded; reboot required |

The command-result queue sends JSON on FPort 2 and confirms these uplinks.
Invalid SET or COMMIT requests leave the transaction open unless explicitly
aborted. BEGIN is rejected if a transaction is already open or a reboot is
pending. ABORT discards staged runtime and credential values. A heartbeat ACK
and diagnostic request do not need an open configuration transaction.

## Security and credentials

Credential parameter IDs are DevEUI `30`, JoinEUI `31`, AppKey `32`, DevAddr
`33`, NwkSKey `34`, and AppSKey `35`. `lorawan_config_set_parameter()` compiles
credential storage support only when `CONFIG_NVS_ENCRYPTION` is enabled, and
at runtime refuses credentials (result 4) unless `nvs_secure_storage_is_encrypted()`.

NVS encryption uses the HMAC scheme: the XTS keys are derived by the HMAC
peripheral from a random key that `main/nvs_secure/nvs_secure.c` burns into
eFuse KEY5 on first use (`CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID=5`). Flash
encryption is not required and is not enabled. Boot behaviour:

- Existing plaintext NVS (older firmware) is copied to RAM, the partition is
  erased, re-opened encrypted, and every entry is written back. DevNonce,
  frame counters, and runtime config survive. Losing power during this
  sub-second window loses NVS contents; reset the device's DevNonces in
  ChirpStack if that happens.
- While the running OTA image is pending verification, the migration is
  deferred and NVS stays plaintext, so a rollback to older firmware still
  works. It runs on the first reboot after the image is confirmed.
- Burning the eFuse is permanent. Never downgrade a migrated device to
  firmware built without NVS encryption: the old firmware cannot read
  encrypted NVS and wipes it. If that happens anyway, the next encrypted
  build detects the plaintext entries and migrates them again.
- `components/lorawan_esp32/board.c` must not call `nvs_flash_init()`; NVS
  is initialised only by `nvs_secure_storage_init()` in `app_main`.

Do not enable credential provisioning in production until encrypted NVS is
configured and validated on the target, including key protection and recovery
behavior. Do not log or echo credentials. The downlink logging path explicitly
redacts provisioning payload values; preserve that property in future changes.
The command manual uses placeholders and contains no live keys.

## Heartbeat and link recovery

- Heartbeat payload: `{"t":"hb","s":<sequence>,"b":<boot-count>,"r":<reset-count>}`.
- It is a confirmed uplink sent after the device is ready and then hourly.
- The application must queue opcode `06` with the matching 16-bit sequence on
  FPort 3. A network-server MAC ACK alone does not clear
  `g_heartbeat_waiting`.
- First application-response timeout: 2 minutes. Up to five retries follow at
  5-minute intervals; after the fifth retry's final 2-minute wait, reset reason
  2 is requested.
- Confirmed-uplink failure tracking requests reset reason 3 after 30 minutes
  without a confirmed-uplink ACK. A successful confirmed uplink clears the
  failure timer.
- A safe recovery reset turns the motor off, persists reset state, attempts a
  confirmed motor-off status uplink up to six times total, then restarts.
- After boot, a previously running motor is restored only if the status uplink
  was acknowledged, sensor readings are valid, and all three phase voltages
  pass the existing safety checks. Otherwise it remains off.

Heartbeat/reset timing is best-effort firmware timing; gateway queue delays,
regional duty-cycle limits, radio coverage, and network-server scheduling can
delay delivery. Do not interpret an absent downlink as proof that the gateway
hardware itself is faulty.

## Diagnostic uplink schema

Opcode `07` schedules the same five-part report used for pending health reports.
Parts use confirmed FPort 2 uplinks and advance only after MAC ACK:

| Part | Exact JSON fields | Interpretation |
| --- | --- | --- |
| `d` | `t,b,r,q,h` | Boot count, recovery-reset count, firmware reset reason, ESP reset reason |
| `f` | `t,n,s,m` | Failed confirmed uplinks, failure duration seconds, motor state |
| `u` | `t,a,d,c` | ADR setting, current MAC data rate, numeric MAC class |
| `x` | `t,f,d,c,e` | RX2 frequency kHz / DR and Class-C RX frequency kHz / DR |
| `c` | `t,v` | Three configured uplink frequencies in kHz |

Example:

```json
{"t":"x","f":923200,"d":2,"c":923200,"e":2}
```

`c` is the Class-C RX channel, not a second configurable RX2 value. Numeric MAC
class values are emitted from the LoRaMAC enum; consumers should map them using
the firmware's LoRaMAC version rather than hardcoding assumptions without
verification.

## Firmware-specific caveats

1. **Flash encryption is off:** NVS is encrypted (HMAC scheme), but the
   firmware image, including compiled-in default keys, is readable from flash.
2. **Channels/RX2 are constrained:** only the documented three uplink
   frequencies and RX2 923.2 MHz / DR2 pass validation.
3. **Class C:** firmware switches to Class C after successful OTAA join; verify
   network-server device profile and observed RXC settings as well.
4. **Confirmed traffic:** heartbeat, diagnostics, command results, and reset
   status use confirmed uplinks. Routine telemetry also uses
   `LORAWAN_USE_CONFIRMED` (true), with up to three transmissions per confirmed
   frame. Unconfirmed command responses continue to use the network's `NbTrans`.
5. **Low data rate payload limits:** binary telemetry is built as a 73-byte
   payload. If the radio's regional/data-rate maximum is smaller, the firmware
   rejects the oversized payload rather than truncating it. Validate telemetry
   behavior across ADR-selected data rates in a live network.
6. **MAC ACK vs application reply:** only the heartbeat `01 06 <sequence>` ACK
   clears the application heartbeat wait. The confirmed-uplink ACK is tracked
   separately for link-health behavior.

## Source map for maintainers

| Area | Source |
| --- | --- |
| Runtime defaults, channel validation, storage flags | `main/lorawan/lorawan.c` |
| Opcode/parameter parser and result JSON | `lorawan_handle_provisioning_downlink()` and `lorawan_config_set_parameter()` in `main/lorawan/lorawan.c` |
| Heartbeat/diagnostic builders | `lorawan_build_heartbeat()` and `lorawan_build_diagnostic()` in `main/lorawan/lorawan.c` |
| Confirmed-uplink ACK and heartbeat retry handling | `LoRaWAN_McpsConfirm()` and `lorawan_task()` in `main/lorawan/lorawan.c` |
| Downlink FPort dispatch | `LoRaWAN_McpsIndication()` in `main/lorawan/lorawan.c` |
| Motor reset snapshot and safe recovery | `main/motor/motor.c` and `main/motor/motor.h` |
| Build-time LoRaWAN defaults | `main/config.h` |
| NVS encryption build setting | `sdkconfig`, `sdkconfig.defaults` |
| NVS encryption boot/migration | `main/nvs_secure/nvs_secure.c` |

## Release and field-validation checklist

- Confirm AS923 sub-band/channel and local regulatory requirements with the
  network operator before deployment.
- Confirm the boot log shows `NVS partition "nvs" is encrypted` before
  sending credential changes.
- Confirm ChirpStack's device profile region, Class C setting, and channel plan.
- Test each opcode and each result code with a non-production device.
- Test heartbeat application response separately from LoRaWAN MAC ACK.
- Test missed-heartbeat and 30-minute confirmed-uplink recovery paths.
- Verify motor-off status delivery, ACK persistence, and all motor safety
  interlocks before claiming automatic restoration behavior.
- Validate binary telemetry at DR0-DR5 and under regional payload limits.
- Capture network-server events and gateway logs for downlink timing verification.

# ESP32-S3 Firmware — Current Status & FUOTA Readiness

**Scope:** Snapshot of the firmware project as uploaded (`New folder.zip`), assessed against the ESP32-S3 **N8R2** target (8 MB quad flash, 2 MB quad PSRAM) and the delta FUOTA plan (`esp32s3_chirpstack_fuota_plan.md`).
**Method:** Static review of source and configuration only. No build artifacts were included, nothing was compiled, and nothing was flashed. Items marked *(not verified)* need confirmation on hardware.

---

## 1. Summary

| Area | Status |
| :--- | :--- |
| Application firmware | Working LoRaWAN-based motor monitoring/control product (energy metering, relays, schedules, telemetry, provisioning, link-recovery logic) |
| LoRaWAN stack | Semtech LoRaMac-node used directly, AS923, Class C, OTAA (ABP selectable) |
| Radio | SX1262 (E22 module) on shared SPI2; DIO2 RF-switch control and 1.8 V TCXO implemented |
| FUOTA (TS003/004/005) | **Not integrated.** Package source is present but not compiled or registered |
| OTA / rollback | **Not enabled.** No `esp_ota_*` usage, rollback flag off, no OTA partitions in effect |
| Build config vs. N8R2 | **Mismatched** (configured for 16 MB flash and octal PSRAM) |
| Pin map vs. N8R2 | **Compatible** (no GPIO 26–32 used) |

---

## 2. Project Overview

* **Target / toolchain:** `esp32s3`, ESP-IDF **6.0.1** (per `dependencies.lock`).
* **Managed components:** `espressif/cjson`, `espressif/led_strip`, `espressif/mqtt`.
* **Local components:** `LoRaMac-node` (vendored upstream, with local edits), `lorawan_esp32` (ESP32-S3/SX1262 board port), `esp_eth_w5500_patch` (documentation stub only).
* **Firmware modules (`main/`):** `lorawan`, `motor`, `relay`, `energy` (ATM90E32), `power_quality`, `telemetry`, `rtc` (DS1307), `led`, `drivers` (DS18B20, SPI diagnostics).
* **Supporting tooling in repo:** ChirpStack v4 payload codec (JS), heartbeat responder service (Python), downlink-command GUI (Python), gateway command manual (MD/PDF), developer handover and provisioning docs.
* **Runtime tasks (`app_main.c`):** LoRaWAN (prio 8, 8 KB), power quality (10 KB), energy direction, overcurrent, motor timer, telemetry publisher, RTC/relay, energy persistence, optional DS18B20.

---

## 3. Hardware Interface as Implemented

### 3.1 Radio (SX1262 / E22) — `lorawan_esp32/board-config.h`

| Signal | GPIO | Notes |
| :--- | :--- | :--- |
| NSS | 41 | |
| SCK / MOSI / MISO | 12 / 11 / 13 | SPI2 host, shared bus |
| NRST | 1 | |
| BUSY | 42 | |
| DIO1 | 2 | ISR placed in IRAM |
| RXEN / TXEN | — | RXEN tied to 3V3; TXEN driven by DIO2 via `SetDio2AsRfSwitchCtrl(true)`, re-applied after wake from sleep |

* TCXO is enabled via DIO3 at 1.8 V, followed by full calibration.
* SPI bus is initialised with `max_transfer_sz = 256` and auto DMA.
* The source and comments reference **E22-900M30S** (30 dBm), whereas the FUOTA plan references **E22-900M22S**. Confirm the actual module; pinout and TCXO behaviour are the same family, but TX power and supply current differ.

### 3.2 Other peripherals — `main/config.h`

| Function | GPIO |
| :--- | :--- |
| ATM90E32 CS (shared SPI2) | 48 |
| Relay 1 / Relay 2 | 10 / 21 |
| Buzzer | 9 |
| I2C SCL / SDA (DS1307) | 35 / 36 |
| WS2812 LED / simple LED | 19 / 20 |

### 3.3 Pin-compatibility with N8R2

* No pin in use falls in GPIO 26–32 (flash/PSRAM). **Compatible.**
* GPIO 35/36 (I2C) are free on N8R2 (quad PSRAM) but would conflict on octal-PSRAM (R8) modules.
* GPIO 19/20 (LEDs) are the USB D-/D+ pins; acceptable provided native USB is not used.
* ATM90E32 and SX1262 share SPI2 (SCLK 12 / MOSI 11 / MISO 13) with separate chip selects. Any new flash/FEC task must not block SPI access for the radio.

---

## 4. Build Configuration vs. N8R2

| Item | Current (`sdkconfig`) | Required for N8R2 |
| :--- | :--- | :--- |
| Flash size | 16 MB | **8 MB** |
| Flash mode | DIO, 80 MHz | QIO, 80 MHz recommended |
| PSRAM mode | **Octal** (CS 26 / CLK 30 settings) | **Quad** (2 MB) |
| PSRAM init | `IGNORE_NOTFOUND=y`, memtest on | Keep ignore-not-found; revisit memtest for boot time |
| Partition table | `PARTITION_TABLE_TWO_OTA=y` (built-in `partitions_two_ota.csv`); `PARTITION_TABLE_CUSTOM` not set | Custom table from the FUOTA plan |
| `partitions.csv` in repo | Single `factory` app (2 MB), no `otadata`, no OTA slots | Not used by the current build, and unsuitable for OTA |
| Rollback | `BOOTLOADER_APP_ROLLBACK_ENABLE` not set | Enable |
| NVS encryption | Disabled | Required before credential provisioning is allowed |
| Compiler optimization | Debug (`-Og`) | Consider size/perf profile for release; measure image size |
| Task WDT / Int WDT | 5 s / 300 ms | Review against flash erase/write during patching |

**Note on the partition table:** `CMakeLists.txt` sets `PARTITION_TABLE_CSV`, but `sdkconfig` selects the built-in two-OTA table. The repo's `partitions.csv` therefore appears to be ignored. Confirm with `idf.py partition-table` *(not verified)*. A custom table must be selected via `CONFIG_PARTITION_TABLE_CUSTOM=y`.

---

## 5. LoRaWAN Stack State

* **Stack usage:** `LoRaMacInitialization()` is called directly (`lorawan.c`). `LmHandler` is **not** used by the application.
* **Region:** **AS923** (`LORAMAC_REGION_AS923`). The FUOTA plan was drafted for EU868 and must be updated.
* **Channel/RX2 policy:** Validation restricts uplink channels to three fixed frequencies and RX2 to **923.2 MHz / DR2**. Class C RXC uses the same channel/DR.
* **Activation:** OTAA by default, ABP selectable; frame counters and DevNonce persisted in NVS.
* **Class:** Switches to Class C after join (or immediately when using ABP).
* **Secure element:** Soft-SE (software crypto, no hardware SE).
* **Application ports:**
  * FPort 2 — binary/JSON telemetry, heartbeat, diagnostics, command results (confirmed uplinks, up to 3 attempts).
  * FPort 3 — provisioning downlinks (BEGIN/SET/COMMIT/ABORT/REBOOT/heartbeat-ACK/diagnostics).
  * FPorts 200/201/202 — **not handled**.
* **Link recovery:** Hourly confirmed heartbeat requiring an application-layer ACK; safe reboot after missed ACKs or 30 min without a confirmed-uplink ACK. Motor is turned off before recovery reboots and restored only if safety checks pass.
* **Local modifications:** `LoRaMac.c`, `LmHandler.c`, `LoRaMacCrypto.[ch]`, `RegionAS923.[ch]`, `soft-se.c` and `sx126x/radio.c` carry later modification dates than the rest of the vendored tree, so the stack appears to be locally modified and upstream package code cannot be assumed to drop in unchanged.

### 5.1 FUOTA package status

| Component | Present in repo | Compiled | Registered / used |
| :--- | :--- | :--- | :--- |
| `LmhpClockSync` (TS003) | Yes | **No** | No |
| `LmhpRemoteMcastSetup` (TS004) | Yes | **No** | No |
| `LmhpFragmentation` + `FragDecoder` (TS005) | Yes | **No** | No |
| `LmHandler` | Yes | **No** | No |
| Multicast / Class C session handling | MAC-level only | — | Not wired to TS004 |

The component `CMakeLists.txt` lists only MAC, region, radio, system and soft-SE sources; the package and `LmHandler` sources are excluded.

---

## 6. Gap Analysis vs. FUOTA Plan

| Plan step | Current state | Work required |
| :--- | :--- | :--- |
| 1. Partition table + rollback flag | Built-in two-OTA table, rollback off, 16 MB config | Select custom 8 MB table, enable rollback, fix flash/PSRAM config |
| 2. SX1262 driver (TCXO, RF switch, BUSY, DIO1) | Implemented and in use | Pin map already matches the plan; verify module variant |
| 3. LoRaWAN + TS003/004/005 | Packages not built or registered | Integrate `LmHandler` or port the three packages onto the direct LoRaMac API; handle FPorts 200–202 |
| 4. `patch` partition writer | None | Implement raw sector-aligned writer driven by the fragmentation callbacks |
| 5. Delta patcher (`esp_delta_ota` / detools) | None | Add component; source from running slot, write to inactive slot via `esp_ota_write()` |
| 6. Boot self-test + rollback | None | Add pending-verify check; gate on SX1262 status and confirmed uplink; integrate with existing heartbeat/link logic |
| 7. Host-side patch tooling | None | Create wrapper script and ChirpStack deployment automation |
| Firmware identity in telemetry | Heartbeat carries only sequence, boot count, reset count | Add firmware version and image SHA-256 prefix |

---

## 7. Issues and Risks Observed

1. **N8R2 mismatch in `sdkconfig`:** 16 MB flash header and octal PSRAM settings on a 8 MB / quad part. Fix before any OTA work, otherwise partition and boot behaviour are undefined.
2. **Partition table not effective:** custom `partitions.csv` is not selected; OTA slots/sizes in effect are the IDF defaults (1 MB app slots on the built-in table). Check the current image size against the final slot size.
3. **No rollback protection:** a bad update or a boot loop would require physical recovery until rollback and a self-test gate are implemented.
4. **FUOTA data rate:** RX2/RXC is limited to DR2 (SF10) on AS923, which is slow and has a small per-frame payload. Multicast parameters, fragment size, redundancy and expected transfer time must be recalculated, and the channel/RX2 validator may need extending for a dedicated multicast channel.
5. **Class C in the field:** the device is permanently Class C after join; multicast Class C session timing (TS004) must coexist with the existing confirmed-uplink and command-response queue logic.
6. **Hard-coded defaults in `config.h`:** ThingsBoard server address and device token have in-source fallback values. Move them to Kconfig/NVS and rotate the token if the repo has been shared. (Values intentionally not reproduced here.)
7. **NVS encryption disabled:** credential provisioning is rejected by design (result code 4). Multicast session keys received through TS004 would also be held unprotected.
8. **Motor-safety interaction:** an OTA reboot must reuse the existing safe-recovery path (motor off, confirmed status uplink, post-boot restore checks) rather than a bare `esp_restart()`.
9. **Watchdog and flash timing:** 5 s task WDT and 300 ms interrupt WDT must be validated against sector erase and long delta-apply loops.
10. **Repository hygiene:** top-level `README.md` is leftover example text (PPPoS), the vendored LoRaMac-node tree includes unused STM32/SAM HAL code, `__pycache__` and runtime logs are present, and `esp_eth_w5500_patch` contains only a comment block referencing ESP-IDF 5.3.1 while the project locks 6.0.1. `esp_eth` is commented out of `main/CMakeLists.txt` although Ethernet is enabled in `sdkconfig`.
11. **No firmware version constant** was found in the application (the `firmwareVersion.h` files are upstream samples).

---

## 8. Recommended Next Actions

1. Correct `sdkconfig` for N8R2 (8 MB flash, quad PSRAM, QIO) and rebuild; record `idf.py size` for the current image.
2. Adopt the 8 MB partition table from the FUOTA plan with `CONFIG_PARTITION_TABLE_CUSTOM=y`; enable app rollback.
3. Add firmware version + image SHA-256 to the build and to the heartbeat uplink.
4. Implement the boot self-test / rollback gate first (it is independent of FUOTA and de-risks every later step); test with a deliberately failing image.
5. Update the FUOTA plan for AS923 (multicast channel, DR, fragment size, redundancy) and decide whether to adopt `LmHandler` or port the packages to the direct LoRaMac API.
6. Integrate TS003 → TS004 → TS005 with the `patch` partition writer, then the delta patcher, then host-side tooling.
7. Resolve the items in section 7 (secrets, NVS encryption, E22 module variant, repo cleanup) in parallel.

---

*Not verified:* actual image size, behaviour of the current build on N8R2 hardware, which partition table the toolchain emits, and end-to-end operation against ChirpStack.

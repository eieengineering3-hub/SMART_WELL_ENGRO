# ARCHITECTURE & IMPLEMENTATION PLAN: ESP32 Delta FUOTA with Hardware Rollback via ChirpStack

## 1. System Context & Objective
* **Target Hardware:** ESP32 (16 MB Flash) paired with **Ebyte E22-900M22S** (Semtech SX1262 SPI LoRa transceiver, EU868 / 850–930 MHz).
* **Network Server:** ChirpStack v4 (using ChirpStack FUOTA Server / LoRaWAN Application Layer Packages).
* **Core Goal:** Execute reliable, bandwidth-efficient Firmware Updates Over-The-Air (FUOTA) by transmitting compressed binary delta patches over LoRaWAN Class C multicast, reconstructing the target firmware on-device, and enforcing bootloader-level hardware rollback on boot failure.

---

## 2. Hardware Interface Specification (ESP32 <-> E22-900M22S)

| E22-900M22S Pin | Pin # | ESP32 GPIO | Direction | Notes / Configuration |
| :--- | :--- | :--- | :--- | :--- |
| `VCC` | 9 | `3.3V` | Power | Decouple with 10 uF + 100 nF capacitors |
| `GND` | 1–5, 10–12, 20, 22 | `GND` | Power | Common ground plane |
| `NSS` | 19 | `GPIO 5` | Output | SPI Chip Select (Active Low) |
| `SCK` | 18 | `GPIO 18` | Output | VSPI Clock |
| `MOSI` | 17 | `GPIO 23` | Output | VSPI MOSI |
| `MISO` | 16 | `GPIO 19` | Input | VSPI MISO |
| `NRST` | 15 | `GPIO 14` | Output | Active-Low Hardware Reset |
| `BUSY` | 14 | `GPIO 4` | Input | Poll LOW before any SPI transaction |
| `DIO1` | 13 | `GPIO 2` | Input (IRQ) | Rising-edge interrupt for RX/TX done |
| `RXEN` | 6 | `GPIO 26` | Output | HIGH during RX, LOW during TX |
| `TXEN` | 7 | `GPIO 27` | Output | HIGH during TX, LOW during RX (or tie to `DIO2`) |

### Radio Driver Constraints (SX1262)
* **TCXO Configuration:** Enable DIO3 TCXO control at `1.8V` during SX1262 initialization.
* **RF Switch Control:** Explicitly toggle `RXEN` and `TXEN` on state transitions (`SetRx`, `SetTx`, `SetStandby`).
* **SPI Concurrency:** Keep `DIO1` ISR minimal (set FreeRTOS task notification/flag only). Perform SPI FIFO reads and flash writes inside a dedicated FreeRTOS task to prevent SPI0/SPI1 flash cache contention.

---

## 3. 16 MB Flash Partition Table (`partitions.csv`)

```csv
# Name,   Type, SubType, Offset,   Size,     Flags
nvs,      data, nvs,     0x9000,   0x6000,
otadata,  data, ota,     0xF000,   0x2000,
phy_init, data, phy,     0x11000,  0x1000,
factory,  app,  factory, 0x20000,  0x300000,
ota_0,    app,  ota_0,   0x320000, 0x400000,
ota_1,    app,  ota_1,   0x720000, 0x400000,
patch,    data, fat,     0xB20000, 0x100000,
storage,  data, littlefs,0xC20000, 0x3E0000,
```

### Partition Roles
* `factory` (3 MB): Untouched golden recovery firmware.
* `ota_0` & `ota_1` (4 MB each): Alternating active/inactive application slots.
* `patch` (1 MB): Raw or filesystem staging partition for incoming LoRaWAN delta patch fragments.
* `storage` (~3.8 MB): Persistent application logs and configuration.

---

## 4. End-to-End Delta FUOTA + Rollback State Machine

```
[IDLE / CLASS A]
   │  1. Uplink heartbeat reports current firmware SHA-256 & version
   ▼
[FUOTA SETUP (TS003 + TS004)]
   │  2. ChirpStack syncs RTC (FPort 202) & configures Multicast Group (FPort 200)
   │  3. ESP32 switches SX1262 to Class C at scheduled McStartTime
   ▼
[FRAGMENTATION RECEPTION (TS005 - FPort 201)]
   │  4. Receive fragmented delta patch blocks + FEC parity frames
   │  5. Reconstruct missing fragments via FEC; write patch to `patch` partition
   │  6. Switch SX1262 back to Class A; send FragSessionStatusReq/Ans
   ▼
[PATCH VERIFICATION & RECONSTRUCTION]
   │  7. Verify delta patch header (base_sha256 == running partition SHA-256)
   │  8. Verify patch payload SHA-256
   │  9. Stream (Running OTA Slot + Delta Patch) -> Delta Engine -> Inactive OTA Slot
   ▼
[STAGING & REBOOT]
   │ 10. Verify reconstructed image SHA-256 == target_sha256
   │ 11. Set boot partition to inactive slot (`ESP_OTA_IMG_PENDING_VERIFY`)
   │ 12. Execute `esp_restart()`
   ▼
[POST-BOOT SELF-TEST & ROLLBACK GUARD]
   ├── PASS: SX1262 initializes + LoRaWAN join/uplink succeeds
   │         -> Call `esp_ota_mark_app_valid_cancel_rollback()` -> [IDLE / CLASS A]
   └── FAIL: Panic, WDT reset, or SX1262/LoRaWAN health check timeout
             -> Bootloader reverts `otadata` to previous slot -> Reboot to old FW
```

---

## 5. Software Components & Protocol Implementation

### A. LoRaWAN & ChirpStack FUOTA Stack (Device Side)
Use **RadioLib** (LoRaWAN v1.0.4 / v1.1) or **Semtech LoRa Basics Modem (SWL2001)** ported to ESP-IDF, implementing the three LoRa Alliance application packages expected by ChirpStack FUOTA:
1. **TS003 (Application Layer Clock Synchronization - FPort 202):**
   * Handles `AppTimeReq` / `AppTimeAns` so the ESP32 internal RTC aligns with GPS epoch time used by ChirpStack multicast scheduling.
2. **TS004 (Remote Multicast Setup - FPort 200):**
   * Processes `McGroupSetupReq` (stores `McAddr`, `McAppSKey`, `McNwkSKey`).
   * Processes `McClassCSessionReq` (schedules timer to switch SX1262 into continuous RX Class C on the designated frequency and data rate).
3. **TS005 (Fragmented Data Block Transport - FPort 201):**
   * Processes `FragSessionSetupReq` (allocates buffer/flash offsets for `NbFrag` and `FragSize`).
   * Buffers incoming `DataFragment` frames and applies Forward Error Correction (FEC) matrix decoding to recover lost packets without uplink ACKs.

### B. Delta Patch Format & Reconstruction Engine
* **Host-Side Patch Generation (CI/CD):**
  * Archive every released `.bin` artifact indexed by its SHA-256 hash.
  * Generate patch using `detools` (`detools create_patch --compression heatshrink old.bin new.bin update.patch`) or `janpatch` / `jojoDiff`.
  * Prepend a custom 72-byte metadata header to `update.patch`:
    * `magic` (4 bytes): `0x444C5441` (`"DLTA"`)
    * `base_sha256` (32 bytes): Expected SHA-256 of currently active partition
    * `target_sha256` (32 bytes): Expected SHA-256 of reconstructed image
    * `patch_size` (4 bytes): Byte length of patch payload
* **Device-Side Patch Execution:**
  * Use Espressif's **`esp_delta_ota`** component (or `detools` C decoder with `heatshrink` static buffers, `< 16 KB` RAM footprint).
  * Read source bytes directly from the active memory-mapped flash partition (`esp_partition_mmap` on `ota_0` or `ota_1`).
  * Write reconstructed output chunks sequentially via `esp_ota_write()` into the inactive partition.

### C. Hardware Rollback Configuration (`sdkconfig`)
Enable the following ESP-IDF bootloader flags:
```ini
CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y
CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK=n
```
* **Self-Test Gate:** On startup, check `esp_ota_get_state_partition()`. If state is `ESP_OTA_IMG_PENDING_VERIFY`, start a 120-second hardware watchdog/timer. Only call `esp_ota_mark_app_valid_cancel_rollback()` after:
  1. SX1262 SPI register read (`GetStatus`) succeeds.
  2. Device successfully transmits a confirmed LoRaWAN uplink containing the new firmware version/SHA-256 to ChirpStack.

---

## 6. ChirpStack FUOTA Deployment Workflow

1. **Device Telemetry Alignment:**
   * Device sends periodic uplink on application FPort (e.g., FPort 10) containing `[fw_major, fw_minor, fw_patch, active_sha256_prefix]`.
   * Backend queries ChirpStack REST/gRPC API to group devices running identical `active_sha256` hashes.
2. **Generate Delta Artifact:**
   * Server runs `detools` against `archived_fw_<active_sha256>.bin` and `target_fw_vX.Y.Z.bin` to produce `delta.patch`.
3. **Create ChirpStack FUOTA Deployment:**
   * Configure multicast group parameters (EU868 RX2 / DR3–DR5 recommended for faster air time, e.g., `869.525 MHz`, `DR5 / SF7BW125`).
   * Set redundancy factor (e.g., `15%–20%` extra FEC parity frames to tolerate packet loss without retransmission).
   * Upload `delta.patch` payload to ChirpStack FUOTA Server and schedule deployment.
4. **Post-Deployment Verification:**
   * Monitor ChirpStack FUOTA deployment status (`FragSessionStatusAns` uplinks) and confirm updated devices report the new `target_sha256` in their subsequent application heartbeats.

---

## 7. Agent Implementation Checklist
- [ ] **Step 1:** Configure `partitions.csv` for 16 MB flash (`factory`, `ota_0`, `ota_1`, `patch`, `storage`) and enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.
- [ ] **Step 2:** Implement SX1262 SPI driver wrapper for E22-900M22S (`1.8V` TCXO, `RXEN`/`TXEN` GPIO toggling, `BUSY` polling, `DIO1` IRQ).
- [ ] **Step 3:** Integrate LoRaWAN stack + FUOTA application packages (`TS003`, `TS004`, `TS005`) and verify Class C multicast reception with ChirpStack.
- [ ] **Step 4:** Implement `patch` partition writer for TS005 reconstructed binary output.
- [ ] **Step 5:** Integrate `esp_delta_ota` / `detools` patcher reading from active partition and streaming to inactive partition via `esp_ota_write()`.
- [ ] **Step 6:** Implement boot self-test health check and `esp_ota_mark_app_valid_cancel_rollback()` / `esp_ota_mark_app_invalid_rollback_and_reboot()` logic.
- [ ] **Step 7:** Build host-side Python script to wrap `detools` patches with the 72-byte SHA-256 verification header and push deployments via ChirpStack API.

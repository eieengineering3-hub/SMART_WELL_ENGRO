# AI Agent Implementation Specification: ESP32 ChirpStack FUOTA + Delta OTA + Hardware Rollback (4 MB Flash)

## 1. Objective & System Overview
Implement a secure, bandwidth-optimized Firmware Update Over-The-Air (FUOTA) pipeline on an **ESP32 (4 MB Flash)** paired with an **Ebyte E22-900M22S (Semtech SX1262)** SPI LoRa transceiver, orchestrated via **ChirpStack LoRaWAN Network Server**.

Because total flash is constrained to **4 MB (`0x400000`)**, the system omits a `factory` rescue partition and uses **dual 1.8 MB OTA slots (`ota_0`, `ota_1`)** paired with a **384 KB raw binary `patch` partition** (no filesystem overhead). Firmware updates are delivered as compressed binary diffs (Delta OTA) over LoRaWAN Class C multicast and reconstructed on-device with full bootloader rollback protection.

---

## 2. Hardware Architecture & Constraints

### 2.1 Pin Mapping (ESP32 VSPI ↔ Ebyte E22-900M22S)
| E22-900M22S Pin | Pin # | ESP32 GPIO | Direction | Critical Hardware Notes |
| :--- | :--- | :--- | :--- | :--- |
| `VCC` | 9 | `3V3` | Power | Requires clean 3.3V supply + 10 µF & 100 nF decoupling capacitors. |
| `GND` | 1-5, 10-12, 20, 22 | `GND` | Power | Tie all ground pads to common ground plane. |
| `NSS` | 19 | `GPIO 5` | Output | SPI Chip Select (Active Low). |
| `SCK` | 18 | `GPIO 18` | Output | VSPI Clock. |
| `MOSI` | 17 | `GPIO 23` | Output | VSPI Master Out Slave In. |
| `MISO` | 16 | `GPIO 19` | Input | VSPI Master In Slave Out. |
| `NRST` | 15 | `GPIO 14` | Output | Hardware Reset (Active Low). |
| `BUSY` | 14 | `GPIO 4` | Input | **Mandatory:** Host must poll/wait until `BUSY == LOW` before any SPI transaction. |
| `DIO1` | 13 | `GPIO 2` | Input | **Mandatory:** Hardware interrupt for TX/RX Done and Timeout events. |
| `RXEN` | 6 | `GPIO 26` | Output | RF switch Receive Enable (`HIGH` during RX, `LOW` during TX). |
| `TXEN` | 7 | `GPIO 27` | Output | RF switch Transmit Enable (`HIGH` during TX, `LOW` during RX). |

### 2.2 E22-900M22S (SX1262) Driver Requirements
1. **TCXO Control:** Configure `DIO3` as TCXO power supply at **`1.8V`** (`radio.begin(..., 1.8)` in RadioLib or `SX126X_DIO3_TCXO_1V8` in Semtech HAL).
2. **RF Switch Control:** Explicitly toggle `RXEN` and `TXEN` GPIOs on mode transitions. Do not rely on `DIO2` internal RF switch mode unless `TXEN` is physically bridged to `DIO2`.
3. **SPI Bus Arbitration:** `DIO1` ISR must only set an RTOS event flag/semaphore. All SPI reads from the SX1262 FIFO and flash writes (`esp_partition_write`, `esp_ota_write`) must execute within a dedicated FreeRTOS task to avoid SPI0/SPI1 cache contention.

---

## 3. 4 MB Flash Partition Layout (`partitions.csv`)

To fit dual OTA partitions and a delta staging area inside `0x400000` (4,194,304 bytes), use a **raw custom data partition (`subtype = 0x82`)** for `patch` instead of SPIFFS/LittleFS. This eliminates filesystem metadata overhead and avoids mounting a filesystem driver in RAM.

```csv
# Name,   Type, SubType, Offset,   Size,     Flags
nvs,      data, nvs,     0x9000,   0x6000,
otadata,  data, ota,     0xf000,   0x2000,
phy_init, data, phy,     0x11000,  0x1000,
ota_0,    app,  ota_0,   0x20000,  0x1C0000,
ota_1,    app,  ota_1,   0x1E0000, 0x1C0000,
patch,    data, 0x82,    0x3A0000, 0x60000,
```

### 3.1 Partition Capacity & Boundary Rules
* **`ota_0` & `ota_1` (`0x1C0000` = 1,835,008 bytes each):** Compiled application binary **must not exceed ~1.75 MB**. Disable Wi-Fi and Bluetooth in `sdkconfig` (`CONFIG_ESP_WIFI_ENABLED=n`, `CONFIG_BT_ENABLED=n`) and enable size optimization (`CONFIG_COMPILER_OPTIMIZATION_SIZE=y`) to keep binary footprint around 500 KB–850 KB.
* **`patch` (`0x60000` = 393,216 bytes / 384 KB):** Raw flash sector staging area. Must be erased in **4 KB (`0x1000`) sector-aligned blocks** before writing incoming fragments.
* **No `factory` Partition:** Rollback protection operates strictly between `ota_0` and `ota_1`. The currently running partition is read-only during delta reconstruction and is never modified in place.

---

## 4. Software Stack & Libraries

### 4.1 Recommended Firmware Components
* **Framework:** ESP-IDF (v5.x recommended) or PlatformIO with ESP-IDF.
* **LoRa Radio + LoRaWAN Stack:**
  * **Option 1:** Semtech **LoRa Basics Modem (SWL2001)** ported to ESP32 + SX1262 HAL (native support for TS003, TS004, TS005).
  * **Option 2:** **RadioLib** (`SX1262` + `LoRaWANNode`) paired with LoRa Alliance FUOTA application-layer handlers on FPorts 200–202.
* **Delta Patch Engine:**
  * **Espressif `esp_delta_ota`** (`espressif/esp_delta_ota` component based on `detools` + `heatshrink` decompression). Operates with `< 16 KB` RAM overhead by streaming chunks from the active OTA partition and `patch` partition into `esp_ota_write()`.

### 4.2 Required `sdkconfig` Settings
```ini
CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y
CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK=n
CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
CONFIG_COMPILER_OPTIMIZATION_SIZE=y
```

---

## 5. Raw Flash Read/Write Architecture for `patch` Partition

Because `patch` (`subtype = 0x82`) has no filesystem, AI agents must implement a lightweight raw flash wrapper using `esp_partition.h`:

### 5.1 Pre-Update Erase & Fragment Storage
1. **Locate Partition:**
   ```c
   const esp_partition_t *patch_part = esp_partition_find_first(
       ESP_PARTITION_TYPE_DATA, 0x82, "patch");
   ```
2. **Sector-Aligned Erase:** Upon receiving the `FragSessionSetupReq` (TS005) specifying `NbFrag * FragSize`, calculate total patch size, verify `total_size <= 0x60000` (393,216 bytes), round up to the nearest `4096` bytes (`0x1000`), and erase via `esp_partition_erase_range(patch_part, 0, aligned_erase_size)`.
3. **Writing Reconstructed TS005 Blocks:**
   * TS005 fragments arrive out-of-order or with missing packets recovered via Forward Error Correction (FEC) parity matrices.
   * Maintain a RAM bitmask tracking received fragment indices (`0` to `NbFrag - 1`).
   * Write each valid uncoded fragment directly to its exact byte offset in flash:
     `esp_partition_write(patch_part, frag_index * frag_size, payload, frag_size)`
   * When coded FEC parity fragments arrive, solve missing rows in RAM and write the recovered data fragments to their corresponding offsets in `patch_part`.

### 5.2 Custom Metadata Header (First 128 Bytes of `patch` Payload)
Prepend a fixed **128-byte header** to the `detools` patch file on the server before uploading to ChirpStack:
* `magic` (`uint32_t`): `0x44454C54` (`"DELT"`)
* `patch_size` (`uint32_t`): Exact byte length of the `detools` payload following this header.
* `base_fw_sha256` (`uint8_t[32]`): SHA-256 hash of the exact running firmware binary (`ota_0` or `ota_1`) this patch was built against.
* `target_fw_sha256` (`uint8_t[32]`): Expected SHA-256 hash of the reconstructed target binary.
* `patch_sha256` (`uint8_t[32]`): SHA-256 hash of the `detools` patch payload (`patch_size` bytes).
* `reserved` (`uint8_t[24]`): Zero-padded alignment bytes.

---

## 6. End-to-End Execution State Machine

### Phase 1: Version & Base-Hash Reporting (Class A Uplink)
1. Upon joining ChirpStack, the ESP32 computes the SHA-256 hash of its currently running OTA partition (`esp_ota_get_running_partition()`) using `esp_partition_get_sha256()`.
2. The device transmits an application uplink containing its **Firmware Version ID** and **truncated/full Base SHA-256** so the backend selects the exact matching base `.bin` artifact.

### Phase 2: ChirpStack Multicast & Time Sync (Class A → Class C)
1. **TS003 (Clock Synchronization - FPort 202):** ChirpStack syncs the ESP32 RTC via `AppTimeReq` / `AppTimeAns`.
2. **TS004 (Remote Multicast Setup - FPort 200):** ChirpStack sends `McGroupSetupReq` (`McAddr`, `McKey_encrypted`) and `McClassCSessionReq` (start GPS epoch time, timeout, downlink frequency, and data rate).
3. **TS005 (Fragmented Data Block Transport - FPort 201):** ChirpStack sends `FragSessionSetupReq` defining fragment size, fragment count, and block redundancy. The ESP32 erases the `patch` partition and replies with `FragSessionSetupAns`.
4. **Radio Transition:** At the scheduled GPS timestamp, the ESP32 switches the SX1262 into **continuous RX mode (Class C)** tuned to the multicast channel/DR.

### Phase 3: Fragment Reception & FEC Recovery
1. The SX1262 receives multicast downlink frames on FPort 201.
2. Uncoded fragments are written immediately to `patch` at `offset = frag_idx * frag_size`.
3. Once all `NbFrag` fragments are present (either directly or reconstructed via FEC parity frames), the ESP32 switches the SX1262 back to **Class A** and sends `FragSessionStatusReq` confirming completion.

### Phase 4: Pre-Patch Verification & Delta Reconstruction
1. **Read Header:** Read bytes `0..127` from `patch` via `esp_partition_read()`. Verify `magic == 0x44454C54` and `patch_size + 128 <= 0x60000`.
2. **Verify Base Firmware:** Compare header `base_fw_sha256` against `esp_partition_get_sha256(running_part)`. **Abort immediately** if mismatched (prevents corrupting target flash if the device previously rolled back).
3. **Verify Patch Integrity:** Stream `patch` bytes `128..(128 + patch_size)` through mbedTLS SHA-256 and confirm it equals `patch_sha256`.
4. **Apply Delta Patch:**
   * Identify inactive target slot via `esp_ota_get_next_update_partition(NULL)`.
   * Call `esp_ota_begin(target_part, OTA_SIZE_UNKNOWN, &ota_handle)`.
   * Initialize `esp_delta_ota` / `detools_apply_patch_init()` with custom read callbacks:
     * `base_read(offset, buf, len)` → calls `esp_partition_read(running_part, offset, buf, len)`
     * `patch_read(offset, buf, len)` → calls `esp_partition_read(patch_part, 128 + offset, buf, len)`
     * `target_write(buf, len)` → calls `esp_ota_write(ota_handle, buf, len)`
   * Execute patch loop until EOF, then call `esp_ota_end(ota_handle)`.
5. **Verify Reconstructed Image:** Compute SHA-256 of `target_part` (`esp_partition_get_sha256`) and verify it matches `target_fw_sha256`.

### Phase 5: Boot Switch & Hardware Rollback Gate
1. Call `esp_ota_set_boot_partition(target_part)` and `esp_restart()`.
2. The ESP32 bootloader boots `target_part` in **`ESP_OTA_IMG_PENDING_VERIFY`** state.
3. **Self-Test Sequence (Must pass within watchdog timeout, e.g., 60s):**
   * Initialize VSPI and verify E22-900M22S SX1262 register read/reset succeeds.
   * Rejoin ChirpStack (OTAA or restored ABP/session context in NVS) and receive a confirmed uplink ACK from the network server.
4. **Commit or Rollback:**
   * **Success:** Call `esp_ota_mark_app_valid_cancel_rollback()`. Image state transitions permanently to `ESP_OTA_IMG_VALID`.
   * **Failure / Crash / Timeout:** Call `esp_ota_mark_app_invalid_rollback_and_reboot()` (or trigger hardware WDT reset). Bootloader reverts `otadata` to the previous valid OTA slot (`ota_0` or `ota_1`) and boots cleanly.

---

## 7. Server-Side ChirpStack Deployment Pipeline

1. **Archive Build Artifacts:** Store every production `.bin` image indexed by its SHA-256 hash and version number.
2. **Generate Delta Patch:**
   ```bash
   detools create_patch --compression heatshrink old_firmware.bin new_firmware.bin raw_delta.patch
   ```
3. **Wrap with 128-Byte Header:** Run a Python build script to prepend the `DELT` metadata header (`magic`, `patch_size`, `base_fw_sha256`, `target_fw_sha256`, `patch_sha256`) to `raw_delta.patch` → `fuota_payload.bin`.
4. **Enforce Size Limit:** Assert `len(fuota_payload.bin) <= 393216` (384 KB) before creating the ChirpStack FUOTA deployment.
5. **Configure ChirpStack FUOTA Job:**
   * **Fragment Size:** Set to match regional maximum payload minus LoRaWAN header overhead (e.g., **50 bytes** at EU868 DR0–DR2, or **200 bytes** at DR3–DR5).
   * **Redundancy:** Add **15%–25% FEC parity fragments** to absorb RF packet loss without retransmissions.
   * **Multicast Data Rate:** Use **DR3 (SF9) or DR4 (SF8)** if gateway link budget permits to minimize Class C air-time and battery drain.

---

## 8. AI Agent Implementation Checklist

- [ ] **1. Partition & Config:** Create 4 MB `partitions.csv` with `ota_0` (`0x1C0000`), `ota_1` (`0x1C0000`), and raw `patch` (`0x60000`, subtype `0x82`). Enable `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` and disable Wi-Fi/BT.
- [ ] **2. Radio Driver:** Implement SX1262 SPI driver for E22-900M22S with `BUSY` polling, `DIO1` interrupt task, `1.8V` TCXO setup, and `RXEN`/`TXEN` GPIO toggling.
- [ ] **3. Raw Flash Module:** Implement `patch_storage.c` using `esp_partition_erase_range`, `esp_partition_write`, and `esp_partition_read` with bounds checking (`<= 0x60000`).
- [ ] **4. LoRaWAN + FUOTA Stack:** Integrate TS003 (Clock Sync), TS004 (Multicast Setup + Class C switching), and TS005 (Fragmentation + FEC solver) writing directly to `patch_storage`.
- [ ] **5. Delta Engine:** Integrate `esp_delta_ota` / `detools` with 128-byte header validation, SHA-256 verification (base, patch, and target), and `esp_ota_write` streaming.
- [ ] **6. Rollback Self-Test:** Implement boot-state inspection (`esp_ota_get_state_partition`) on startup; require SX1262 health check + ChirpStack confirmed uplink before calling `esp_ota_mark_app_valid_cancel_rollback()`.
- [ ] **7. Build Tooling:** Create Python script to wrap `detools` patches with the 128-byte header and verify the `< 384 KB` constraint.

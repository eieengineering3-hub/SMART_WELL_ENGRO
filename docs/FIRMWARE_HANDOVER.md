# SmartWell Firmware: Developer Handover

**Status as of 2026-12-14**, branch `failsafe_testing`, HEAD `11a3b08`

This document is for the developer taking over the SmartWell controller firmware. It covers what works, the state the repository is in, and every known open issue, ordered by severity. Each issue gives the evidence, the code location and the recommended fix.

---

## 1. System at a glance

| Item | Value |
|---|---|
| MCU / SDK | ESP32-S3, ESP-IDF **v6.0.1** |
| Radio | SX1262 (E22-900M30S) |
| LoRaWAN stack | LoRaMac-node (vendored in `components/LoRaMac-node`), ESP32 port in `components/lorawan_esp32` |
| Region / class | AS923, **Class C** from join onward |
| Network server | ChirpStack v4 (with its FUOTA deployment feature) |
| RX2 / RXC / multicast | 923.2 MHz, DR2 |
| Uplink channels | 923.5, 923.4, 923.2, 923.7, 924.2, 924.4, 924.6, 924.8 MHz |
| RTC | DS1307 on I²C, plus a time backup in NVS. Timezone `PKT-5` |
| OTA | Delta OTA (`esp_delta_ota`) with app rollback enabled (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`) |

### Main modules

| Path | Responsibility |
|---|---|
| `main/lorawan/lorawan.c` | MAC callbacks, downlink command handler (ports 1, 2, 3), uplink scheduling, heartbeat/diagnostics, gateway time sync, recovery reset |
| `main/fuota/fuota.c` | FUOTA packages (TS003 clock sync, TS004 multicast setup, TS005 fragmentation), answer queue, delta apply, boot self-test / rollback |
| `main/fuota/fuota_trace.c` | Decodes and logs every FUOTA command; sanity checks on session timing |
| `main/fuota/patch_storage.c` | Patch partition storage for reassembled fragments |
| `main/rtc/rtc.c` | DS1307 driver, NVS time backup, boot time restore |
| `components/lorawan_esp32/rtc-board.c` | LoRaMac-node RTC port (timer + SysTime backup) |
| `tools/fuota/` | Delta patch creation (`create_delta_patch.bat`), reference binaries, `mcast_manual_test.py`, README |

### FUOTA LoRaWAN ports

| Port | Package | Purpose |
|---|---|---|
| 200 | TS004 Remote Multicast Setup | `McGroupSetupReq`, `McClassCSessionReq`, … |
| 201 | TS005 Fragmented Data Block | `FragSessionSetupReq`, data fragments, `FragSessionStatusReq` |
| 202 | TS003 Clock Sync | `AppTimeReq/Ans` |

What to upload to ChirpStack: the **delta patch** (`tools/fuota/update_delta.bin`), not the full image.

---

## 2. What has been verified on hardware (2026-12-14)

A real ChirpStack v4 FUOTA deployment completed end to end:

1. `McGroupSetupAns`, `FragSessionSetupAns`, `McClassCSessionAns`: all sent and acknowledged.
2. The multicast group `0x00E6E9E6` was received, the MIC passed and there were no frame-counter gaps.
3. **181 fragments × 50 B** (9,030 B delta, 20 B padding) were received. One was lost and recovered from a redundancy fragment.
4. `All fragments recovered (9030 bytes)` → `Verified delta image; rebooting into ota_0`.
5. The new image booted from `ota_0`, rejoined over OTAA (Class C) and logged `Boot self-test passed; rollback cancelled`.

Also working: OTAA join, Class C reception, port-1/2/3 downlinks, the ACK response queue, link check, FUOTA LED indications (white blip for a fragment, yellow for a FUOTA command, magenta for any other downlink).

---

## 3. Repository and build state: read this first

### 3.1 A git merge is half finished (**blocking**)

`.git/MERGE_HEAD` points to `ea9edb2` (`origin/failsafe_testing`: "Changed Uplink Channels Configuration"). Still unresolved (`AA`):

- `main/lorawan/lorawan.c`
- `tools/fuota/binary/new/firmware.bin`
- `tools/fuota/binary/old/firmware.bin`

Facts:
- The working-tree `lorawan.c` is identical, apart from line endings, to the **local side (`:2`, HEAD)**. That side contains all the FUOTA work: `fuota_trace` hooks, multicast-safe downlink counter, FUOTA LEDs, leap-second correction and invalid-config auto-recovery.
- The remote side (`:3`) is older and **lacks all of that**. It also has a **different ABP `NwkSKey`** (`51 73 6f fe …` remote vs `5a e4 7b d1 …` local). The NwkSKey is only used in ABP mode; OTAA is the default.
- Some editors (e.g. VS Code's merge view) can show both sides back to back. Do not save that view: it gives a file with every definition duplicated.

**Action:** confirm which ABP key is correct, then `git add` the three files and finish the merge commit. For the reference binaries, keep the pair that produced `tools/fuota/update_delta.bin`.

### 3.2 The last build is older than the latest fixes

`build/ESP_IDF_FINA_PROJECT_CODE.bin` is from 13:53. The clock-fix edits (`rtc-board.c`, `fuota_trace.c`, `fuota.h`, `fuota.c`, `lorawan.c`) are from 17:47–18:38 and are committed in `11a3b08`. **No device is running the clock fix yet.**

### 3.3 Build environment gotcha

ESP-IDF v6.0.1 `idf.py` refuses to run when `MSYSTEM` is set (Git Bash / MSYS): it prints "MSys/Mingw is no longer supported" and exits without building. Build from the **ESP-IDF PowerShell or CMD prompt**:

```powershell
. C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1
Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue
idf.py build
idf.py -p COMx flash monitor
```

---

## 4. Open issues

Severity: **Critical** = wrong behaviour in the field or blocks work · **High** = security or reliability risk · **Medium** = degraded behaviour or a fragile assumption · **Low** = hygiene / maintainability.

| ID | Severity | Title | Status |
|---|---|---|---|
| FW-01 | Critical | Unfinished git merge | Done (merge committed in f99176f) |
| FW-02 | Critical | LoRaWAN stack clock = uptime → wall clock set to 1970 | Fixed, built — **verify on hardware** |
| FW-03 | Critical | `rtc_set_time` accepts any date; 1970 is stored as 2066 and accepted on boot | Fixed, built — **verify on hardware** |
| FW-04 | High | LoRaWAN root keys hard-coded and committed; no flash encryption or secure boot | Open |
| FW-05 | High | FUOTA image is only checked by SHA-256 (no signature) | Open |
| FW-06 | Medium | Multicast reception only works because the multicast channel equals the RXC channel | Verify after FW-02 |
| FW-07 | Medium | Device reboots 100 ms after rebuilding the image → ChirpStack's final step shows "failed" | Fixed, built — **verify on hardware** |
| FW-08 | Medium | Confirmed uplinks lost while gateway is busy with multicast (`McpsConfirm Status=9`); can make a good update roll back | Mitigated, built — **verify on hardware** |
| FW-09 | Medium | Heartbeat/diagnostic uplinks not paused during a FUOTA session | Fixed, built — **verify on hardware** |
| FW-10 | Medium | Firmware version is not traceable (`89724f2-dirty`) | Fixed, built — **verify on hardware** |
| FW-11 | Low | Local patches to vendored LoRaMac-node are undocumented | Done (`patches/loramac-node/`) |
| FW-12 | Low | `build/` (1,615 files) tracked in git, no `.gitignore` | `.gitignore` added; untracking pending (team decision) |
| FW-13 | Low | Leap-second offset hard-coded to 18 | Accepted (documented in `fuota.h`) |
| FW-14 | Low | ABP mode writes frame counters to NVS on every frame | Fixed, built — **verify on hardware** (ABP only) |
| FW-15 | High | LoRaWAN key printed to the serial log on every MIC (`soft-se.c`) | Fixed, built |

#### Fixes made on 2026-12-15 (built, not yet tested on hardware)

- **FW-03** `rtc.c`: `rtc_set_time()` refuses dates outside 2024–2099; `nvs_save_time()` refuses to save an unset clock. `motor.c` had its own copy of `nvs_save_time()` that saved every 60 s even before the clock was set: it now uses the guarded `rtc.c` version and only writes when `rtc_system_time_is_valid()`. `telemetry.c` `setTime` no longer dereferences missing JSON fields.
- **FW-07** `fuota.c`: after the image is verified the device stays on the old firmware and reboots 5 s after its `FragSessionStatusAns` is transmitted (or a `FragSessionDeleteReq` arrives), 10 min after the multicast session ends, or after 120 min at the latest. New FUOTA sessions are rejected while the reboot is pending.
- **FW-07 (status)** `fuota.c` `LmHandlerSend()`: LoRaMac-node reports fragments *lost on the way* as `MissingFrag`, even when redundancy recovered them; ChirpStack marks the device failed for any non-zero value. After a verified update the answer now reports `MissingFrag = 0`.
- **FW-08** `fuota.c` / `lorawan.c`: boot self-test window raised from 120 s to 15 min, and while it is pending periodic uplinks are forced confirmed and sent at least every 60 s.
- **FW-09** `lorawan.c`: heartbeat and diagnostic uplinks now wait while `fuota_is_busy()` (fragments arriving or patch being applied), like periodic telemetry.
- **FW-10** `version.txt` (now `1.1.0`) sets the app version; bump it for every release. Diagnostics have a 6th part `{"t":"v","v":"1.1.0","e":"<8 hex>"}` (version + ELF SHA-256 prefix, unique per build). It is sent automatically once after every firmware change (e.g. after FUOTA) and on every status request; the ELF id is stored in NVS (`lora_cfg/fw_id`) once acknowledged.
- **FW-11** `patches/loramac-node/`: full diff of the 17 locally changed files against upstream v4.7.0 (verified with `git apply --check`) and a README explaining each change.
- **FW-12** `.gitignore` added (`build/`, `managed_components/`, `sdkconfig.old`). Still to do once the team agrees: `git rm -r --cached build managed_components sdkconfig.old` and commit (teammates' local copies are deleted on their next pull; both regenerate on build).
- **FW-14** `lorawan.c` (ABP only): uplink counter saved every 32 frames and skipped forward 32 on boot (never reused); downlink counter saved at once for frames with data or MAC commands, every 16 frames for empty ACKs.
- **FW-15** `soft-se.c` printed the 16-byte LoRaWAN key on every MIC at INFO level, and `LoRaMacCrypto.c` dumped MIC inputs. Both reduced to `ESP_LOGV` without key material. Treat keys from any captured logs as exposed (see FW-04).

---

### FW-01 · Unfinished git merge (Critical)

See §3.1. Until it is resolved, any `git commit -a`, branch switch or pull is risky, and CI or another developer may pick up the wrong `lorawan.c`.

**Fix:** resolve as described in §3.1 and commit.

---

### FW-02 · LoRaWAN stack clock = uptime → wall clock set to 1970 (Critical)

**Symptom (field log):**
```
RTC_RELAY: DS1307 set: 1970-01-01 05:01:01
LoRaWAN:   Gateway time sync: 1970-01-01 05:01:01
```
During FUOTA the `McClassCSessionReq` start time decoded as about 1.8 billion seconds away. The device answered "starts in 2075988 s" (24-bit truncation), and the session timer was 1,941,770,272 ms (32-bit wrap).

**Root cause:** `RtcBkupWrite()` / `RtcBkupRead()` in `components/lorawan_esp32/rtc-board.c` were stubs (write did nothing, read returned 0). LoRaMac-node keeps the network time as an offset stored through these calls. The `DeviceTimeAns` offset was therefore thrown away, and `SysTimeGet()` returned seconds since boot. `MLME_DEVICE_TIME` in `lorawan.c` then copied that uptime into the system clock, the DS1307 and NVS.

**Fix (committed in `11a3b08`, not yet built):**
- `rtc-board.c`: the backup values are stored in RAM behind a spinlock.
- `lorawan.c` (`MLME_DEVICE_TIME`) and `fuota.c` (`fuota_time_updated`): subtract `LORAWAN_GPS_UTC_LEAP_SECONDS` (18). SysTime is GPS time plus 315,964,800 s, which runs 18 s ahead of UTC.
- `fuota_trace.c`: warns if the clock is not synced (`< 2020-01-01`), if the session start is already in the past, or if it is more than 2²⁴ s in the future.

**Verify:** after flashing, `Gateway time sync:` must show the correct local date and time (PKT). The FUOTA trace must show a small "start in N s" for the Class C session.

---

### FW-03 · `rtc_set_time` accepts any date; 1970 is stored as 2066 (Critical)

**Location:** `main/rtc/rtc.c`: `rtc_set_time()`, `dec2bcd()`, `rtc_time_is_valid()`; also `nvs_save_time()`.

**Mechanism:** `data[6] = dec2bcd(tm->tm_year - 100)` with year 1970 → `dec2bcd((uint8_t)-30)` = `dec2bcd(226)` → `0x166` → stored as `0x66`. When read back, that is **2066**. `rtc_time_is_valid()` accepts years 2024–2100, so on the next boot the system clock is set to 2066-01-01. This matches the `DS1307 read 2066-01-01` seen at boot.

Even with FW-02 fixed, any future bad time source (or a `DeviceTimeAns` before sync) would corrupt the RTC the same way. `nvs_save_time()` also saves an invalid time with `valid=1`. It is rejected on load (< 2024), but it overwrites the last good backup.

**Fix:**
1. In `rtc_set_time()`, return `false` unless `rtc_time_is_valid(tm)`.
2. In the `MLME_DEVICE_TIME` handler, reject `gw` before 2024 (and log it) instead of applying it.
3. Only call `nvs_save_time()` when `time(NULL)` is valid.
4. Tighten `rtc_time_is_valid()` to something like "between the build date and build date + 20 years".
5. One-off: once FW-02 is deployed, the next good gateway time sync rewrites the DS1307. Until then, devices that already stored 2066 will boot with the wrong date.

---

### FW-04 · LoRaWAN root keys hard-coded and committed (High)

**Location:** `main/lorawan/lorawan.c` lines ~70–105: `LoRaAppKey`, `LoRaNwkSKey`, `LoRaAppSKey`, DevEUI and JoinEUI (current values plus older commented-out ones).

- The keys are in git history and on the remote.
- `CONFIG_NVS_ENCRYPTION` is off, so `LORAWAN_CREDENTIAL_STORAGE_ENABLED = 0`: credential provisioning over port 3 is refused with `SECURE_STORAGE_REQUIRED`, and every device shares the compiled-in keys.
- `CONFIG_FLASH_ENCRYPTION_ENABLED` and `CONFIG_SECURE_BOOT` are off, so anyone with physical access can read the keys out of flash.
- Since GenAppKey = AppKey, the multicast keys used for FUOTA derive from this AppKey (see FW-05).

**Fix:** give each device its own keys, provisioned into encrypted NVS (enable flash encryption + NVS encryption). Remove the keys from source, then rotate the AppKey of every affected device in ChirpStack. Removing them from git history is optional; rotating the keys is what matters.

---

### FW-05 · FUOTA image only checked by SHA-256 (High)

**Location:** `main/fuota/fuota.c`, roughly lines 240–375. The patch header carries the SHA-256 of the running image and of the target image. After applying the patch, the code checks that the rebuilt image matches.

That proves **integrity**, not **origin**. Anyone who can send valid multicast frames (anyone holding the AppKey, see FW-04) can build a patch that passes. Secure boot is off, so the bootloader does not check either.

**Fix:** sign the patch header (ECDSA P-256) and check it before `esp_ota_set_boot_partition`, or enable Secure Boot v2 so the bootloader rejects unsigned images.

---

### FW-06 · Multicast works only because the multicast channel equals RXC (Medium)

The device received the fragments even though FW-02 put the Class C session start ~24 days in the future. This worked only because the deployment's multicast frequency and DR (923.2 MHz, DR2) are the same as the unicast Class C RX window, which was already listening. If a deployment uses a different multicast frequency or DR, **the update will silently receive nothing**.

**Fix / verify:** after FW-02, run a deployment and confirm from the log that the session starts at the scheduled time. Optionally also test with a multicast DR different from RXC.

---

### FW-07 · Reboot 100 ms after rebuilding the image (Medium)

**Location:** `main/fuota/fuota.c:371-373` (`vTaskDelay(100 ms)` then `esp_restart()`).

ChirpStack's deployment keeps sending its configured redundancy fragments, then sends `FragSessionStatusReq`. The device has already rebooted and rejoined, which wipes its multicast group and fragmentation session. The result:

- The remaining redundancy fragments (e.g. FCnt 182–217 with ~20% redundancy) come back as `ADDRESS MISMATCH`. This is harmless, but it keeps the gateway busy (see FW-08).
- The status request gets no real answer, so the **deployment shows failed or timed out at the last step even though the update succeeded.**

**Fix options:**
- (a) After verifying the image, set the boot partition but wait to reboot until `FragSessionStatusReq` has been answered, or until a timeout of a few minutes. Keep Class C running meanwhile.
- (b) Lower the deployment's redundancy setting. That shortens the tail but does not fix the status step.
- Also: send the firmware version in an uplink after boot so ChirpStack or the backend can confirm the update independently.

---

### FW-08 · Confirmed uplinks lost during multicast (`Status=9`) (Medium)

**Symptom:** after the FUOTA reboot, confirmed uplinks fcnt 6, 8 and 9 got no ACK. Each coincided with a missing multicast frame, which points to the half-duplex gateway transmitting multicast instead of the ACK. The log shows `McpsConfirm: Status=9` (`TX_DR_PAYLOAD_SIZE_ERROR`).

**Root cause of the misleading code:** LoRaMac-node reports status 9 whenever scheduling a *retransmission* fails (`OnTxDelayedTimerEvent`, `LoRaMac.c:2005`). The payload is not too large. With `LORAWAN_CONFIRMED_UPLINK_ATTEMPTS = 2`, that confirmed uplink is then dropped.

**Risks:**
- **A good update can roll back.** After a FUOTA reboot, `boot_rollback_guard_task` (`fuota.c`) needs the radio self-test **and** one acknowledged confirmed uplink within `FUOTA_BOOT_VERIFY_TIMEOUT` (120 s); otherwise it calls `esp_ota_mark_app_invalid_rollback_and_reboot()`. During that window, the redundancy fragments still arriving (FW-07) are exactly what costs ACKs. The 2026-12-14 test passed, but this is a race.
- Failed confirmed uplinks count toward `LORAWAN_UPLINK_FAILURE_MS` (30 min) → a **recovery reset** (`reason=3`) during a long deployment.

**Fix:**
- Log the real cause in `LoRaWAN_McpsConfirm` (status 9 with `AckReceived=0` means "retransmission not scheduled").
- Re-queue the payload at application level when it isn't acknowledged.
- Pause or extend the uplink-failure timer while `fuota_is_session_active()`.
- Make the boot self-test retry several confirmed uplinks over a longer window (e.g. 10 min), and fix FW-07 so no multicast tail follows the reboot.
- Investigate why `ScheduleTx` fails on retransmission (likely duty cycle or no free channel); log its return code.

---

### FW-09 · Heartbeat/diagnostic uplinks not paused during FUOTA (Medium)

**Location:** `lorawan_task()` in `lorawan.c`. Periodic telemetry checks `!fuota_is_session_active()`; the heartbeat and diagnostic block does not. Each confirmed uplink during a Class C multicast session can collide with fragments and adds to FW-08.

**Fix:** add `!fuota_is_session_active()` to the heartbeat/diagnostic condition (heartbeat timeouts must then be extended accordingly), or make those uplinks unconfirmed during a session.

---

### FW-10 · Firmware version not traceable (Medium)

The FUOTA'd image reported `App version: 89724f2-dirty`. The version comes from `git describe` at build time, and the tree was dirty. Two different images can therefore report the same version, and nothing reports the version over LoRaWAN.

**Fix:** set `PROJECT_VER` explicitly (e.g. `version.txt`, semantic versioning), build release images only from a clean, tagged commit, and include the version in the boot/diagnostic uplink.

---

### FW-11 · Local patches to vendored LoRaMac-node undocumented (Low)

Local changes in third-party code:
- `components/LoRaMac-node/src/mac/LoRaMac.c`: `OpenContinuousRxCWindow()` skips opening RXC while a TX is in progress, and extra `ESP_LOGx` calls were added.
- `components/lorawan_esp32/rtc-board.c`: `RtcBkupWrite/Read` (FW-02).
- `FragDecoder.h` / `LmhpFragmentation.c/.h` differ between local and remote branches (they were a merge conflict). Check the resolved values (`FRAG_MAX_NB 5000`, `FRAG_MAX_SIZE 222`, `FRAG_MAX_REDUNDANCY 200`). A deployment with more than 200 redundancy fragments will fail.

**Fix:** keep these as patch files (e.g. `patches/loramac-node/*.patch`) with a short README so a stack upgrade does not lose them.

---

### FW-12 · `build/` tracked in git, no `.gitignore` (Low)

1,615 files under `build/` are committed. Every commit churns megabytes of binaries, and diffs and merges get noisy. Dotfiles from `managed_components/` are also staged.

**Fix:** add a `.gitignore` (`build/`, `managed_components/`, `sdkconfig.old`, `.vscode/` if not shared), then run `git rm -r --cached build`. Keep only the release images you need, ideally as release assets rather than in the repository.

---

### FW-13 · Leap-second offset hard-coded (Low)

`LORAWAN_GPS_UTC_LEAP_SECONDS 18` in `main/fuota/fuota.h`. This is correct today, and no new leap second has been announced. Document it; revisit only if the IERS announces one.

---

### FW-14 · ABP frame counters written to NVS on every frame (Low, ABP only)

`lorawan_save_frame_counter()` is called on every uplink confirm and downlink in ABP mode, which wears out the flash over years of 60 s uplinks. OTAA (the default) is not affected.

**Fix:** save every N frames, plus a jump of N on boot.

---

## 5. Recommended order of work

1. **FW-01:** finish the merge (confirm the ABP key first).
2. **FW-03:** add the date checks in `rtc.c` and in the time-sync handler.
3. Build and flash. Check `Gateway time sync` shows the correct date (**FW-02**).
4. Run a ChirpStack FUOTA deployment and check that the session start time is correct (**FW-06**).
5. **FW-07 / FW-08 / FW-09:** make FUOTA robust (delayed reboot, uplink handling during a session).
6. **FW-10:** versioning plus a version uplink.
7. **FW-04 / FW-05:** security hardening (per-device keys, flash and NVS encryption, signed images). Plan this carefully: enabling flash encryption is irreversible on production units.
8. **FW-11 / FW-12 / FW-13 / FW-14:** repository hygiene.

---

## 6. FUOTA operating procedure (current)

1. Build the **old** and **new** images from clean commits and copy them to `tools/fuota/binary/old/` and `.../new/`.
2. Run `tools/fuota/create_delta_patch.bat` → `tools/fuota/update_delta.bin`.
3. In ChirpStack, create a FUOTA deployment:
   - Upload `update_delta.bin`.
   - Multicast: Class C, 923.2 MHz, DR2 (must match the device until FW-06 is verified).
   - Fragment size 50 B (fits DR2).
   - Redundancy ≈ 10–20% (≤ 200 fragments).
4. Watch the serial log: lines tagged `FUOTA` decode every step; `Fragment progress n/total` appears every 100 fragments.
5. Success is `Verified delta image in ota_X; boot partition set`, then `FUOTA reboot in 5 s: FragSessionStatusAns transmitted` (or `... multicast session ended`, or the 120 min cap), then `Rebooting into the new firmware`. After boot: `Boot self-test passed; rollback cancelled`. The boot self-test needs one confirmed uplink acknowledged within 15 min (the device sends a confirmed uplink every 60 s until then); otherwise it rolls back.
6. With FW-07 fixed the device answers ChirpStack's `FragSessionStatusReq` before rebooting, so the deployment should complete. If BlockAckDelay is large (answer delay up to 2^(BlockAckDelay+4) s) the 10 min post-session wait may expire first; keep BlockAckDelay small.

`tools/fuota/mcast_manual_test.py` can build port-200/201/202 payloads for manual multicast tests.

---

## 7. Log reference

| Log line | Meaning |
|---|---|
| `ADDRESS MISMATCH … DevAddr=0x00E6E9E6` | Multicast frame for a group the device no longer has (normal after the FUOTA reboot) |
| `McpsConfirm: Status=9 Ack=0` | Retransmission of a confirmed uplink could not be scheduled; the payload was **not** too large (FW-08) |
| `Uplink skip: FUOTA session active` | Periodic telemetry paused while a FUOTA session runs (idle timeout 30 min) |
| `Gateway time sync: 1970-…` | FW-02 not deployed on this unit |
| `DS1307 set/read: 2066-…` | FW-03 |
| `OpenContinuousRxCWindow skipped: TX in progress` | Local LoRaMac.c guard (FW-11), normal |

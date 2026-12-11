# Delta FUOTA patch generation

Install the host dependencies:

```powershell
python -m pip install -r tools\fuota\requirements.txt
```

On Windows, `detools` may need Microsoft C++ Build Tools to compile its native
extension if a compatible wheel is unavailable.

Keep the exact `.bin` image used on each device release. Create a patch from
the image currently running on the device to the new ESP32-S3 image:

```powershell
python tools\fuota\create_delta_patch.py `
  --base archived\firmware-old.bin `
  --target build\ESP_IDF_FINA_PROJECT_CODE.bin `
  --output update.delta
```

The script uses Espressif's image validation hashes for the base and target
(matching `esp_partition_get_sha256` on-device), generates a heatshrink
`detools` patch, applies it locally to verify exact reconstruction, and then
wraps it in the device's 128-byte header:

| Offset | Size | Contents |
| --- | ---: | --- |
| 0 | 4 | ASCII `DELT` |
| 4 | 4 | Patch payload size, unsigned little-endian |
| 8 | 32 | Base image validation hash |
| 40 | 32 | Target image validation hash |
| 72 | 32 | SHA-256 of the patch payload |
| 104 | 24 | Reserved, zero-filled |

The complete artifact must fit the 1 MiB `patch` partition. Send this artifact
through TS005 fragmentation; configure its fragment count, fragment size, and
padding to describe the complete artifact, including the 128-byte header.
Firmware accepts fragment sizes up to 222 bytes and at most 5,000 source
fragments, with up to 200 redundancy fragments. The full transfer must still
fit the 1 MiB patch partition; reconstructed fragments are staged in PSRAM
before the patch is committed to flash.

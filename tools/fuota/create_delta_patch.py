#!/usr/bin/env python3
"""Create a verified ESP32-S3 delta patch using the device's 128-byte FUOTA header."""

import argparse
import contextlib
import filecmp
import hashlib
import io
import os
from pathlib import Path
import re
import shutil
import struct
import tempfile

import detools
import esptool


HEADER_SIZE = 128
PATCH_PARTITION_SIZE = 0x100000
PATCH_MAGIC = b"DELT"
VALIDATION_HASH_RE = re.compile(
    r"Validation Hash:\s*([0-9a-f]{64})\s*\(valid\)", re.IGNORECASE
)


def image_validation_hash(image_path: Path, chip: str) -> bytes:
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        esptool.main(["--chip", chip, "image-info", str(image_path)])

    match = VALIDATION_HASH_RE.search(output.getvalue())
    if match is None:
        raise ValueError(f"No valid ESP image validation hash found in {image_path}")
    return bytes.fromhex(match.group(1))


def sha256_file(file_path: Path) -> bytes:
    digest = hashlib.sha256()
    with file_path.open("rb") as source:
        for chunk in iter(lambda: source.read(64 * 1024), b""):
            digest.update(chunk)
    return digest.digest()


def create_patch(base: Path, target: Path, output: Path, chip: str,
                 partition_size: int) -> int:
    base = base.resolve()
    target = target.resolve()
    output = output.resolve()
    if base == target or output in (base, target):
        raise ValueError("Base, target, and output paths must be different")
    if partition_size <= HEADER_SIZE:
        raise ValueError("Patch partition size must exceed the header size")

    base_hash = image_validation_hash(base, chip)
    target_hash = image_validation_hash(target, chip)
    output.parent.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="fuota_patch_", dir=output.parent) as temp:
        temp_dir = Path(temp)
        payload_path = temp_dir / "payload.patch"
        reconstructed_path = temp_dir / "reconstructed.bin"
        staged_path = temp_dir / output.name

        detools.create_patch_filenames(
            str(base), str(target), str(payload_path), compression="heatshrink"
        )
        detools.apply_patch_filenames(
            str(base), str(payload_path), str(reconstructed_path)
        )
        if not filecmp.cmp(target, reconstructed_path, shallow=False):
            raise ValueError("Generated delta does not reconstruct the target image")

        payload_size = payload_path.stat().st_size
        artifact_size = HEADER_SIZE + payload_size
        if payload_size == 0 or artifact_size > partition_size:
            raise ValueError(
                f"Patch artifact is {artifact_size} bytes; "
                f"partition capacity is {partition_size} bytes"
            )

        header = (
            struct.pack("<4sI", PATCH_MAGIC, payload_size)
            + base_hash
            + target_hash
            + sha256_file(payload_path)
            + bytes(24)
        )
        if len(header) != HEADER_SIZE:
            raise AssertionError("Internal FUOTA header size mismatch")

        with staged_path.open("wb") as staged, payload_path.open("rb") as payload:
            staged.write(header)
            shutil.copyfileobj(payload, staged)
        os.replace(staged_path, output)

    print(
        f"Created {output}: {artifact_size} bytes "
        f"(payload {payload_size} bytes; partition limit {partition_size} bytes)"
    )
    print(f"Base image hash:   {base_hash.hex()}")
    print(f"Target image hash: {target_hash.hex()}")
    return artifact_size


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chip", default="esp32s3", help="esptool chip target")
    parser.add_argument("--base", required=True, type=Path,
                        help="Archived firmware image matching the device")
    parser.add_argument("--target", required=True, type=Path,
                        help="New firmware image")
    parser.add_argument("--output", required=True, type=Path,
                        help="Output FUOTA artifact")
    parser.add_argument(
        "--partition-size",
        type=lambda value: int(value, 0),
        default=PATCH_PARTITION_SIZE,
        help="Maximum complete artifact size (default: 0x100000)",
    )
    args = parser.parse_args()
    create_patch(args.base, args.target, args.output, args.chip,
                 args.partition_size)


if __name__ == "__main__":
    main()

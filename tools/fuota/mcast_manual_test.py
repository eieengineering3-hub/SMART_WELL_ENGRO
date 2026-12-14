#!/usr/bin/env python3
"""Generate payloads for a manual LoRaWAN multicast / FUOTA test.

Prints:
  * the downlinks to enqueue on the device (fPort 200 / 201), as hex
  * the keys to enter in a ChirpStack multicast group
  * optionally, the DataFragment payloads to enqueue on that multicast group

Key derivation follows LoRaMac-node for a LoRaWAN 1.0.x device, where the
firmware uses the AppKey as GenAppKey:
  McRootKey = aes128_encrypt(GenAppKey, 0x00 | pad16)
  McKEKey   = aes128_encrypt(McRootKey, 0x00 | pad16)
  McKey_enc = aes128_decrypt(McKEKey, McKey)       (sent in McGroupSetupReq)
  McAppSKey = aes128_encrypt(McKey, 0x01 | McAddr | pad16)
  McNwkSKey = aes128_encrypt(McKey, 0x02 | McAddr | pad16)
"""

import argparse
import math
import os
import struct
import time
from pathlib import Path

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes

UNIX_GPS_EPOCH_OFFSET = 315964800
GPS_LEAP_SECONDS = 18
DATA_FRAGMENT_HEADER = 3  # command id + 2-byte index/counter


def aes_encrypt(key: bytes, block: bytes) -> bytes:
    enc = Cipher(algorithms.AES(key), modes.ECB()).encryptor()
    return enc.update(block) + enc.finalize()


def aes_decrypt(key: bytes, block: bytes) -> bytes:
    dec = Cipher(algorithms.AES(key), modes.ECB()).decryptor()
    return dec.update(block) + dec.finalize()


def hex16(text: str) -> bytes:
    value = bytes.fromhex(text.replace(" ", "").replace("-", ""))
    if len(value) != 16:
        raise argparse.ArgumentTypeError("expected 16 bytes (32 hex characters)")
    return value


def derive_keys(gen_app_key: bytes, mc_key: bytes, mc_addr: int):
    mc_root_key = aes_encrypt(gen_app_key, bytes(16))
    mc_ke_key = aes_encrypt(mc_root_key, bytes(16))
    mc_key_encrypted = aes_decrypt(mc_ke_key, mc_key)
    addr = struct.pack("<I", mc_addr)
    mc_app_s_key = aes_encrypt(mc_key, b"\x01" + addr + bytes(11))
    mc_nwk_s_key = aes_encrypt(mc_key, b"\x02" + addr + bytes(11))
    return mc_key_encrypted, mc_app_s_key, mc_nwk_s_key


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--app-key", required=True, type=hex16,
                        help="Device AppKey (used as GenAppKey by this firmware)")
    parser.add_argument("--mc-addr", default="01FFAA01",
                        help="Multicast address, hex (default 01FFAA01)")
    parser.add_argument("--mc-key", type=hex16,
                        help="Multicast key, hex (default: random)")
    parser.add_argument("--group", type=int, default=0, choices=range(4))
    parser.add_argument("--freq", type=int, default=923200000,
                        help="Multicast frequency in Hz (default 923200000)")
    parser.add_argument("--dr", type=int, default=2, help="Multicast data rate (default 2)")
    parser.add_argument("--start-in", type=int, default=120,
                        help="Seconds from now until the Class C session starts "
                             "(must cover delivery of the other commands; default 120)")
    parser.add_argument("--timeout-exp", type=int, default=10, choices=range(16),
                        help="Session lasts 2^N seconds (default 10 = 1024 s)")
    parser.add_argument("--file", type=Path,
                        help="File to send as fragments, e.g. update.delta")
    parser.add_argument("--frag-size", type=int, default=100,
                        help="Fragment size in bytes, max 112 at AS923 DR2 (default 100)")
    parser.add_argument("--frag-index", type=int, default=0, choices=range(4))
    args = parser.parse_args()

    mc_addr = int(args.mc_addr, 16)
    mc_key = args.mc_key or os.urandom(16)
    mc_key_enc, app_s_key, nwk_s_key = derive_keys(args.app_key, mc_key, mc_addr)

    group_setup = (bytes([0x02, args.group]) + struct.pack("<I", mc_addr) +
                   mc_key_enc + struct.pack("<II", 0, 0xFFFFFFFF))

    gps_now = int(time.time()) - UNIX_GPS_EPOCH_OFFSET + GPS_LEAP_SECONDS
    session_time = gps_now + args.start_in
    freq_field = (args.freq // 100).to_bytes(3, "little")
    class_c_session = (bytes([0x04, args.group]) + struct.pack("<I", session_time) +
                       bytes([args.timeout_exp]) + freq_field + bytes([args.dr]))

    print("== ChirpStack: Application -> Multicast groups -> Add ==")
    print(f"  Group type          : Class C, scheduling: Delay")
    print(f"  Multicast address   : {mc_addr:08X}")
    print(f"  McNwkSKey           : {nwk_s_key.hex()}")
    print(f"  McAppSKey           : {app_s_key.hex()}")
    print(f"  Frame-counter       : 0")
    print(f"  Data rate           : {args.dr}")
    print(f"  Frequency (Hz)      : {args.freq}")
    print(f"  Add the device and the gateway to the group.")
    print(f"  (McKey used: {mc_key.hex()})")
    print()
    print("== Device queue (Devices -> device -> Queue, payload as hex) ==")
    print(f"  1. fPort 200  McGroupSetupReq      : {group_setup.hex()}")

    step = 2
    fragments = []
    if args.file is not None:
        data = args.file.read_bytes()
        if not 1 <= args.frag_size <= 112:
            parser.error("--frag-size must be 1..112 for AS923 DR2")
        nb_frag = math.ceil(len(data) / args.frag_size)
        padding = nb_frag * args.frag_size - len(data)
        frag_setup = (bytes([0x02, (args.frag_index << 4) | (1 << args.group)]) +
                      struct.pack("<H", nb_frag) +
                      bytes([args.frag_size, 0x00, padding]) + bytes(4))
        print(f"  {step}. fPort 201  FragSessionSetupReq  : {frag_setup.hex()}"
              f"   ({nb_frag} x {args.frag_size} B, padding {padding})")
        step += 1
        padded = data + bytes(padding)
        for n in range(1, nb_frag + 1):
            chunk = padded[(n - 1) * args.frag_size:n * args.frag_size]
            header = struct.pack("<BH", 0x08, (args.frag_index << 14) | n)
            fragments.append(header + chunk)

    print(f"  {step}. fPort 200  McClassCSessionReq   : {class_c_session.hex()}")
    print(f"     Session starts {args.start_in} s after this script ran "
          f"(GPS time {session_time}); regenerate if you are slower than that.")
    print()

    if fragments:
        out = args.file.with_suffix(args.file.suffix + ".fragments.txt")
        out.write_text("\n".join(f.hex() for f in fragments) + "\n")
        print("== Multicast group queue (after the session has started) ==")
        print(f"  Enqueue {len(fragments)} payloads on fPort 201, in order, one per line from:")
        print(f"  {out}")
        print("  No redundancy fragments: every fragment must arrive.")


if __name__ == "__main__":
    main()

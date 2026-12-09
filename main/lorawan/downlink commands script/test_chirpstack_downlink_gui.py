import os
import unittest

from chirpstack_downlink_gui import (
    build_command_frame,
    build_configuration_frames,
    build_set_frame,
    encode_parameter,
    format_transaction_id,
    increment_transaction_id,
    parse_decimal_id,
    protect_api_token,
    unprotect_api_token,
)


class DownlinkFrameTests(unittest.TestCase):
    def test_configuration_is_ordered_and_uses_same_big_endian_id(self):
        frames = build_configuration_frames(4660, 0x10, "600")
        self.assertEqual(
            frames,
            (
                bytes.fromhex("01 01 12 34"),
                bytes.fromhex("01 02 12 34 10 04 58 02 00 00"),
                bytes.fromhex("01 03 12 34"),
            ),
        )

    def test_fixed_radio_values_match_current_firmware(self):
        self.assertEqual(
            build_set_frame(4660, 0x20, None),
            bytes.fromhex(
                "01 02 12 34 20 0C E0 7D 0B 37 40 F7 09 37 00 EA 06 37"
            ),
        )
        self.assertEqual(
            build_set_frame(4660, 0x21, None),
            bytes.fromhex("01 02 12 34 21 05 00 EA 06 37 02"),
        )

    def test_values_are_checked_and_credentials_are_not_sendable(self):
        with self.assertRaises(ValueError):
            encode_parameter(0x10, "59")
        with self.assertRaises(ValueError):
            encode_parameter(0x03, "6")
        with self.assertRaises(ValueError):
            encode_parameter(0x32, "001122")

    def test_decimal_transaction_id_is_displayed_and_encoded_as_hex(self):
        self.assertEqual(parse_decimal_id("4660"), 4660)
        self.assertEqual(format_transaction_id(4660), "4660 (0x1234)")
        self.assertEqual(build_command_frame(0x07, 4660), bytes.fromhex("01 07 12 34"))
        self.assertEqual(increment_transaction_id(4660), 4661)
        self.assertEqual(increment_transaction_id(65535), 0)
        with self.assertRaises(ValueError):
            parse_decimal_id("0x1234")
        with self.assertRaises(ValueError):
            parse_decimal_id("65536")

    @unittest.skipUnless(os.name == "nt", "Windows DPAPI is only available on Windows")
    def test_api_token_encryption_round_trip(self):
        token = "dummy-token-for-unit-test"
        encrypted = protect_api_token(token)
        self.assertNotEqual(encrypted, token)
        self.assertEqual(unprotect_api_token(encrypted), token)


if __name__ == "__main__":
    unittest.main()

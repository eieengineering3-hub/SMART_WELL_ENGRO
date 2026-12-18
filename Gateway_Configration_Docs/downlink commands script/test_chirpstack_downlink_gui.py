import os
import unittest

from chirpstack_downlink_gui import (
    build_command_frame,
    build_configuration_frames,
    build_credential_frames,
    build_set_frame,
    encode_parameter,
    format_frame_for_display,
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
                "01 02 12 34 20 20 E0 7D 0B 37 40 F7 09 37 00 EA 06 37 "
                "20 8B 0E 37 40 2C 16 37 80 39 19 37 C0 46 1C 37 00 54 1F 37"
            ),
        )
        self.assertEqual(
            build_set_frame(4660, 0x21, None),
            bytes.fromhex("01 02 12 34 21 05 00 EA 06 37 02"),
        )

    def test_values_are_checked(self):
        with self.assertRaises(ValueError):
            encode_parameter(0x10, "59")
        with self.assertRaises(ValueError):
            encode_parameter(0x03, "6")
        with self.assertRaises(ValueError):
            encode_parameter(0x32, "001122")
        with self.assertRaises(ValueError):
            encode_parameter(0x20, "923500000,923500000,923200000,923700000,924200000,924400000,924600000,924800000")
        with self.assertRaises(ValueError):
            encode_parameter(0x20, "923500000,923400000,999999999,923700000,924200000,924400000,924600000,924800000")
        with self.assertRaises(ValueError):
            encode_parameter(0x20, "0,0,0,0,0,0,0,0")

    def test_credentials_are_encoded_msb_first_and_dev_addr_little_endian(self):
        self.assertEqual(
            build_set_frame(4660, 0x30, "00-11-22-33-44-55-66-77"),
            bytes.fromhex("01 02 12 34 30 08 00 11 22 33 44 55 66 77"),
        )
        self.assertEqual(
            build_set_frame(4660, 0x32, "000102030405060708090A0B0C0D0E0F"),
            bytes.fromhex("01 02 12 34 32 10 00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F"),
        )
        self.assertEqual(
            build_set_frame(4660, 0x33, "0x260B1234"),
            bytes.fromhex("01 02 12 34 33 04 34 12 0B 26"),
        )

    def test_credential_values_are_validated(self):
        with self.assertRaises(ValueError):
            encode_parameter(0x32, "001122")
        with self.assertRaises(ValueError):
            encode_parameter(0x30, "00112233445566ZZ")
        with self.assertRaises(ValueError):
            encode_parameter(0x34, "00" * 16)
        with self.assertRaises(ValueError):
            encode_parameter(0x33, "00000000")

    def test_credential_transaction_skips_blank_fields(self):
        frames = build_credential_frames(
            4660, {0x30: "0011223344556677", 0x32: " ", 0x33: "260B1234"}
        )
        self.assertEqual(
            frames,
            (
                bytes.fromhex("01 01 12 34"),
                bytes.fromhex("01 02 12 34 30 08 00 11 22 33 44 55 66 77"),
                bytes.fromhex("01 02 12 34 33 04 34 12 0B 26"),
                bytes.fromhex("01 03 12 34"),
            ),
        )
        with self.assertRaises(ValueError):
            build_credential_frames(4660, {0x30: "", 0x32: ""})

    def test_secret_values_are_hidden_in_display(self):
        key_frame = build_set_frame(4660, 0x32, "A1" * 16)
        shown = format_frame_for_display(key_frame)
        self.assertEqual(shown, "01 02 12 34 32 10 <AppKey 16 bytes hidden>")
        self.assertNotIn("A1", shown)
        eui_frame = build_set_frame(4660, 0x30, "0011223344556677")
        self.assertEqual(
            format_frame_for_display(eui_frame),
            "01 02 12 34 30 08 00 11 22 33 44 55 66 77",
        )

    def test_custom_eight_channel_selection_is_encoded_little_endian(self):
        payload = encode_parameter(
            0x20,
            "923700000,0,923200000,0,924200000,924400000,0,924800000",
        )
        self.assertEqual(
            payload,
            bytes.fromhex(
                "20 8B 0E 37 00 00 00 00 00 EA 06 37 00 00 00 00 "
                "40 2C 16 37 80 39 19 37 00 00 00 00 00 54 1F 37"
            ),
        )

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

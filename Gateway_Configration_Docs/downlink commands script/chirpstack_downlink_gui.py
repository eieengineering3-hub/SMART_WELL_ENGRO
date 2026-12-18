#!/usr/bin/env python3
"""SmartWell ChirpStack downlink GUI with persistent local settings."""

import base64
import ctypes
import json
import logging
import logging.handlers
import os
import threading
import tkinter as tk
from ctypes import wintypes
from pathlib import Path
from tkinter import messagebox, ttk


APP_DIR = Path(__file__).resolve().parent
SETTINGS_PATH = APP_DIR / "chirpstack_settings.json"
LOG_PATH = APP_DIR / "downlink_commands.log"
PROTOCOL_VERSION = 0x01
PROVISIONING_FPORT = 3
CHANNELS_HZ = (
    923500000,
    923400000,
    923200000,
    923700000,
    924200000,
    924400000,
    924600000,
    924800000,
)
RX2_FREQUENCY_HZ = 923200000
RX2_DATA_RATE = 2
MAX_TRANSACTION_ID = 0xFFFF

PARAMETER_ACTIONS = {
    "Set activation mode": (0x01, "choice", ("ABP", "OTAA"), "OTAA"),
    "Set ADR": (0x02, "choice", ("Disabled", "Enabled"), "Enabled"),
    "Set initial data rate": (0x03, "choice", tuple(str(n) for n in range(6)), "5"),
    "Set uplink interval": (0x10, "integer", None, "600"),
    "Set periodic diagnostics": (
        0x11, "choice", ("Disabled", "Enabled"), "Disabled"
    ),
    "Set diagnostics interval": (0x12, "integer", None, "3600"),
    "Set uplink channel list": (
        0x20,
        "channels",
        None,
        "923500000,923400000,923200000,923700000,924200000,924400000,924600000,924800000",
    ),
    "Set RX2 configuration": (0x21, "fixed", None, "923200000 Hz / DR2"),
}
ONE_OFF_ACTIONS = {
    "Request safe reboot": 0x05,
    "Reply to heartbeat": 0x06,
    "Request diagnostics": 0x07,
    "Abort pending transaction": 0x04,
}
CREDENTIAL_ACTION = "Set LoRaWAN credentials"
# (field key, label, parameter ID, byte length, secret). Values are entered as
# hex exactly as ChirpStack displays them (MSB first).
CREDENTIAL_FIELDS = (
    ("dev_eui", "DevEUI", 0x30, 8, False),
    ("join_eui", "JoinEUI / AppEUI", 0x31, 8, False),
    ("app_key", "AppKey", 0x32, 16, True),
    ("dev_addr", "DevAddr", 0x33, 4, False),
    ("nwk_s_key", "NwkSKey", 0x34, 16, True),
    ("app_s_key", "AppSKey", 0x35, 16, True),
)
CREDENTIAL_NAMES = {field[2]: field[1] for field in CREDENTIAL_FIELDS}
CREDENTIAL_LENGTHS = {field[2]: field[3] for field in CREDENTIAL_FIELDS}
SECRET_PARAMETER_IDS = frozenset(field[2] for field in CREDENTIAL_FIELDS if field[4])
DEV_ADDR_PARAMETER_ID = 0x33

ACTION_NAMES = {
    0x01: "BEGIN",
    0x02: "SET",
    0x03: "COMMIT",
    0x04: "ABORT",
    0x05: "Safe reboot",
    0x06: "Heartbeat response",
    0x07: "Request diagnostics",
}

DEFAULT_SETTINGS = {
    "server": "localhost:8080",
    "dev_eui": "",
    "use_tls": False,
    "f_port": PROVISIONING_FPORT,
    "confirmed": False,
    "next_transaction_id": 1,
    "pending_transaction_id": None,
    "last_transaction_id": None,
    "action": "Set uplink interval",
    "values": {},
    "api_token_dpapi": "",
}


def _validate_transaction_id(transaction_id):
    if isinstance(transaction_id, bool) or not isinstance(transaction_id, int):
        raise ValueError("Transaction ID must be an integer from 0 to 65535.")
    if not 0 <= transaction_id <= MAX_TRANSACTION_ID:
        raise ValueError("Transaction ID must be from 0 to 65535.")


def parse_decimal_id(text, name="Transaction ID"):
    value = text.strip()
    if not value or not value.isdecimal():
        raise ValueError("{} must be entered as a decimal integer.".format(name))
    parsed = int(value, 10)
    _validate_transaction_id(parsed)
    return parsed


def format_transaction_id(transaction_id):
    _validate_transaction_id(transaction_id)
    return "{:d} (0x{:04X})".format(transaction_id, transaction_id)


def increment_transaction_id(transaction_id):
    _validate_transaction_id(transaction_id)
    return (transaction_id + 1) & MAX_TRANSACTION_ID


def build_command_frame(opcode, transaction_id):
    """Build a four-byte command frame; transaction ID is big-endian."""
    _validate_transaction_id(transaction_id)
    if opcode not in (0x01, 0x03, 0x04, 0x05, 0x06, 0x07):
        raise ValueError("Unsupported non-SET command.")
    return bytes(
        (PROTOCOL_VERSION, opcode, transaction_id >> 8, transaction_id & 0xFF)
    )


def encode_parameter(parameter_id, value):
    """Validate a supported firmware parameter and encode its bytes."""
    if parameter_id == 0x01:
        if value not in ("ABP", "OTAA"):
            raise ValueError("Activation mode must be ABP or OTAA.")
        return bytes((0x01 if value == "OTAA" else 0x00,))
    if parameter_id in (0x02, 0x11):
        if value not in ("Disabled", "Enabled"):
            raise ValueError("Choose Disabled or Enabled.")
        return bytes((0x01 if value == "Enabled" else 0x00,))
    if parameter_id == 0x03:
        try:
            data_rate = int(value)
        except (TypeError, ValueError):
            raise ValueError("Initial data rate must be DR0 through DR5.") from None
        if not 0 <= data_rate <= 5:
            raise ValueError("Initial data rate must be DR0 through DR5.")
        return bytes((data_rate,))
    if parameter_id in (0x10, 0x12):
        try:
            seconds = int(value)
        except (TypeError, ValueError):
            raise ValueError("Interval must be a whole number of seconds.") from None
        if not 60 <= seconds <= 86400:
            raise ValueError("Interval must be between 60 and 86400 seconds.")
        return seconds.to_bytes(4, "little")
    if parameter_id == 0x20:
        if value is None:
            channels = list(CHANNELS_HZ)
            return b"".join(frequency.to_bytes(4, "little") for frequency in channels)
        parts = [part.strip() for part in str(value).split(",")]
        if len(parts) != 8:
            raise ValueError("Enter exactly eight comma-separated channel parameters.")
        try:
            channels = [int(part) for part in parts]
        except ValueError as exc:
            raise ValueError("Channel frequencies must be whole numbers.") from exc
        enabled = [frequency for frequency in channels if frequency != 0]
        if len(set(enabled)) != len(enabled):
            raise ValueError("Channel frequencies must be distinct.")
        if not enabled:
            raise ValueError("At least one uplink channel must be enabled.")
        invalid = [frequency for frequency in channels if frequency != 0 and frequency not in CHANNELS_HZ]
        if invalid:
            raise ValueError("Channel frequencies must be selected from the 8-channel AS923 pool.")
        return b"".join(frequency.to_bytes(4, "little") for frequency in channels)
    if parameter_id == 0x21:
        return RX2_FREQUENCY_HZ.to_bytes(4, "little") + bytes((RX2_DATA_RATE,))
    if parameter_id in CREDENTIAL_LENGTHS:
        name = CREDENTIAL_NAMES[parameter_id]
        raw = parse_hex(value, name, CREDENTIAL_LENGTHS[parameter_id])
        if not any(raw):
            raise ValueError("{} must not be all zeros.".format(name))
        if parameter_id == DEV_ADDR_PARAMETER_ID:
            # Entered as displayed (MSB first); the firmware reads a little-endian u32.
            return raw[::-1]
        return raw
    raise ValueError("Unsupported parameter 0x{:02X}.".format(parameter_id))


def build_set_frame(transaction_id, parameter_id, value):
    _validate_transaction_id(transaction_id)
    value_bytes = encode_parameter(parameter_id, value)
    return bytes(
        (
            PROTOCOL_VERSION,
            0x02,
            transaction_id >> 8,
            transaction_id & 0xFF,
            parameter_id,
            len(value_bytes),
        )
    ) + value_bytes


def build_configuration_frames(transaction_id, parameter_id, value):
    """Build an ordered BEGIN, SET, COMMIT sequence for one parameter."""
    return (
        build_command_frame(0x01, transaction_id),
        build_set_frame(transaction_id, parameter_id, value),
        build_command_frame(0x03, transaction_id),
    )


def build_credential_frames(transaction_id, values):
    """Build BEGIN, one SET per non-blank credential, COMMIT in one transaction.

    ``values`` maps credential parameter IDs to hex text. Blank values are
    skipped: BEGIN stages the device's active credentials, so they are kept.
    """
    sets = [
        build_set_frame(transaction_id, parameter_id, text)
        for _key, _label, parameter_id, _length, _secret in CREDENTIAL_FIELDS
        for text in (values.get(parameter_id, ""),)
        if text is not None and str(text).strip()
    ]
    if not sets:
        raise ValueError("Enter at least one credential value.")
    return (
        (build_command_frame(0x01, transaction_id),)
        + tuple(sets)
        + (build_command_frame(0x03, transaction_id),)
    )


def format_frame_for_display(frame):
    """Hex for previews and logs, with AppKey/NwkSKey/AppSKey values hidden."""
    if len(frame) >= 6 and frame[1] == 0x02 and frame[4] in SECRET_PARAMETER_IDS:
        return "{} <{} {} bytes hidden>".format(
            frame[:6].hex(" ").upper(), CREDENTIAL_NAMES[frame[4]], len(frame) - 6
        )
    return frame.hex(" ").upper()


def _dpapi_transform(data, protect):
    if os.name != "nt":
        raise OSError("Windows DPAPI is required to persist the API token securely.")

    class DataBlob(ctypes.Structure):
        _fields_ = [
            ("cbData", wintypes.DWORD),
            ("pbData", ctypes.POINTER(ctypes.c_ubyte)),
        ]

    input_buffer = (ctypes.c_ubyte * len(data)).from_buffer_copy(data)
    input_blob = DataBlob(
        len(data), ctypes.cast(input_buffer, ctypes.POINTER(ctypes.c_ubyte))
    )
    output_blob = DataBlob()
    crypt32 = ctypes.WinDLL("crypt32", use_last_error=True)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    flags = 0x1  # CRYPTPROTECT_UI_FORBIDDEN

    if protect:
        transform = crypt32.CryptProtectData
        transform.argtypes = [
            ctypes.POINTER(DataBlob),
            wintypes.LPCWSTR,
            ctypes.POINTER(DataBlob),
            ctypes.c_void_p,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(DataBlob),
        ]
        transform.restype = wintypes.BOOL
        succeeded = transform(
            ctypes.byref(input_blob),
            "SmartWell ChirpStack API token",
            None,
            None,
            None,
            flags,
            ctypes.byref(output_blob),
        )
        description = None
    else:
        transform = crypt32.CryptUnprotectData
        transform.argtypes = [
            ctypes.POINTER(DataBlob),
            ctypes.POINTER(wintypes.LPWSTR),
            ctypes.POINTER(DataBlob),
            ctypes.c_void_p,
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(DataBlob),
        ]
        transform.restype = wintypes.BOOL
        description = wintypes.LPWSTR()
        succeeded = transform(
            ctypes.byref(input_blob),
            ctypes.byref(description),
            None,
            None,
            None,
            flags,
            ctypes.byref(output_blob),
        )

    if not succeeded:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        return ctypes.string_at(output_blob.pbData, output_blob.cbData)
    finally:
        kernel32.LocalFree.argtypes = [ctypes.c_void_p]
        kernel32.LocalFree.restype = ctypes.c_void_p
        kernel32.LocalFree(ctypes.cast(output_blob.pbData, ctypes.c_void_p))
        if description is not None and description.value:
            kernel32.LocalFree(ctypes.cast(description, ctypes.c_void_p))


def protect_api_token(token):
    if not token:
        return ""
    protected = _dpapi_transform(token.encode("utf-8"), protect=True)
    return base64.b64encode(protected).decode("ascii")


def unprotect_api_token(encoded_token):
    if not encoded_token:
        return ""
    try:
        encrypted = base64.b64decode(encoded_token, validate=True)
    except ValueError:
        raise ValueError("Saved API token data is not valid base64.") from None
    return _dpapi_transform(encrypted, protect=False).decode("utf-8")


def parse_hex(text, name, length):
    """Parse hex text (spaces, ':' , '-' and a 0x prefix allowed) of exact length."""
    normalized = str(text).strip()
    if normalized.lower().startswith("0x"):
        normalized = normalized[2:]
    for separator in (":", "-", " ", ","):
        normalized = normalized.replace(separator, "")
    if len(normalized) != length * 2:
        raise ValueError(
            "{} must contain exactly {} hexadecimal characters.".format(name, length * 2)
        )
    try:
        return bytes.fromhex(normalized)
    except ValueError:
        raise ValueError("{} must contain only hexadecimal characters.".format(name)) from None


def _parse_dev_eui(text):
    return parse_hex(text, "DevEUI", 8).hex()


def _make_logger():
    logger = logging.getLogger("smartwell.chirpstack_downlink")
    logger.setLevel(logging.INFO)
    logger.propagate = False
    if not logger.handlers:
        handler = logging.handlers.RotatingFileHandler(
            LOG_PATH, maxBytes=1_000_000, backupCount=3, encoding="utf-8"
        )
        handler.setFormatter(
            logging.Formatter("%(asctime)s %(levelname)s %(message)s")
        )
        logger.addHandler(handler)
    return logger


def _is_configuration_action(action):
    return action in PARAMETER_ACTIONS or action == CREDENTIAL_ACTION


class ChirpStackDownlinkApp:
    def __init__(self, root):
        self.root = root
        self.logger = _make_logger()
        self.settings = dict(DEFAULT_SETTINGS)
        self.settings_error = None
        self._load_settings()
        self.root.title("SmartWell ChirpStack Downlink Tool")
        self.root.minsize(760, 680)
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)

        self.server_var = tk.StringVar(value=self.settings["server"])
        self.token_var = tk.StringVar(value=self.settings.get("api_token", ""))
        self.dev_eui_var = tk.StringVar(value=self.settings["dev_eui"])
        self.tls_var = tk.BooleanVar(value=self.settings["use_tls"])
        self.confirmed_var = tk.BooleanVar(value=self.settings["confirmed"])
        self.fport_var = tk.StringVar(value=str(PROVISIONING_FPORT))
        self.next_id_var = tk.StringVar(
            value=str(self.settings["next_transaction_id"])
        )
        self.action_var = tk.StringVar(value=self.settings["action"])
        self.status_var = tk.StringVar(value="Ready.")
        self.pending_frames = []
        self.busy = False
        self.save_after_id = None
        self.action_value_vars = {}
        # Credentials live only in memory: never saved to settings or the log.
        self.credential_vars = {
            key: tk.StringVar() for key, _label, _pid, _length, _secret in CREDENTIAL_FIELDS
        }
        for variable in self.credential_vars.values():
            variable.trace_add("write", self._refresh_preview)
        self.show_keys_var = tk.BooleanVar(value=False)
        self.secret_entries = []

        self._build_ui()
        self._bind_setting_changes()
        self._update_id_display()
        self._update_action_fields()
        if self.settings_error:
            self.status_var.set(self.settings_error)
        elif not SETTINGS_PATH.exists():
            self._save_settings(show_status=False)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _load_settings(self):
        if not SETTINGS_PATH.exists():
            return
        try:
            data = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Settings JSON must contain an object.")
            self.settings.update(data)
            self.settings["f_port"] = PROVISIONING_FPORT
            next_id = self.settings.get("next_transaction_id", 1)
            _validate_transaction_id(next_id)
            pending_id = self.settings.get("pending_transaction_id")
            if pending_id is not None:
                _validate_transaction_id(pending_id)
            if self.settings.get("action") not in (
                set(PARAMETER_ACTIONS) | set(ONE_OFF_ACTIONS) | {CREDENTIAL_ACTION}
            ):
                raise ValueError("Saved action is not supported.")
            if not isinstance(self.settings.get("values", {}), dict):
                raise ValueError("Saved command values must be a JSON object.")
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.settings = dict(DEFAULT_SETTINGS)
            self.settings_error = (
                "Could not read settings: {}. Review the settings JSON or enter "
                "connection details again.".format(exc)
            )
            self.logger.error("Settings load failed: %s", exc)
            return

        try:
            self.settings["api_token"] = unprotect_api_token(
                self.settings.get("api_token_dpapi", "")
            )
        except (OSError, ValueError, UnicodeError) as exc:
            self.settings["api_token"] = ""
            self.settings_error = (
                "Saved API key could not be decrypted for this Windows account. "
                "Enter it again and save settings."
            )
            self.logger.error("Saved API token decryption failed: %s", exc)

    def _build_ui(self):
        main = ttk.Frame(self.root, padding=12)
        main.grid(row=0, column=0, sticky="nsew")
        main.columnconfigure(0, weight=1)
        main.rowconfigure(2, weight=1)

        connection = ttk.LabelFrame(main, text="Saved ChirpStack connection", padding=10)
        connection.grid(row=0, column=0, sticky="ew")
        connection.columnconfigure(1, weight=1)
        ttk.Label(connection, text="gRPC address").grid(row=0, column=0, sticky="w")
        ttk.Entry(connection, textvariable=self.server_var).grid(
            row=0, column=1, sticky="ew", padx=(8, 0)
        )
        ttk.Label(connection, text="API key").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(connection, textvariable=self.token_var, show="*").grid(
            row=1, column=1, sticky="ew", padx=(8, 0), pady=(6, 0)
        )
        ttk.Label(connection, text="Device DevEUI").grid(
            row=2, column=0, sticky="w", pady=(6, 0)
        )
        ttk.Entry(connection, textvariable=self.dev_eui_var).grid(
            row=2, column=1, sticky="ew", padx=(8, 0), pady=(6, 0)
        )
        ttk.Checkbutton(connection, text="Use TLS", variable=self.tls_var).grid(
            row=3, column=1, sticky="w", pady=(6, 0)
        )

        transfer = ttk.LabelFrame(main, text="Downlink defaults", padding=10)
        transfer.grid(row=1, column=0, sticky="ew", pady=(8, 8))
        ttk.Label(transfer, text="FPort").grid(row=0, column=0, sticky="w")
        ttk.Entry(
            transfer, textvariable=self.fport_var, width=6, state="readonly"
        ).grid(row=0, column=1, sticky="w", padx=(6, 14))
        ttk.Checkbutton(
            transfer,
            text="Confirmed LoRaWAN downlink (MAC ACK is not the application result)",
            variable=self.confirmed_var,
        ).grid(row=0, column=2, sticky="w")
        ttk.Label(transfer, text="Next transaction ID (decimal)").grid(
            row=1, column=0, sticky="w", pady=(6, 0)
        )
        ttk.Entry(
            transfer, textvariable=self.next_id_var, width=10, state="readonly"
        ).grid(row=1, column=1, sticky="w", padx=(6, 0), pady=(6, 0))
        self.id_hex_var = tk.StringVar()
        ttk.Label(transfer, textvariable=self.id_hex_var).grid(
            row=1, column=2, sticky="w", padx=(8, 0), pady=(6, 0)
        )

        action_frame = ttk.LabelFrame(main, text="Command", padding=10)
        action_frame.grid(row=2, column=0, sticky="nsew")
        action_frame.columnconfigure(1, weight=1)
        action_names = (
            tuple(PARAMETER_ACTIONS) + (CREDENTIAL_ACTION,) + tuple(ONE_OFF_ACTIONS)
        )
        self.action_combo = ttk.Combobox(
            action_frame,
            textvariable=self.action_var,
            values=action_names,
            state="readonly",
            width=34,
        )
        self.action_combo.grid(row=0, column=0, sticky="w")
        self.action_combo.bind("<<ComboboxSelected>>", self._on_action_changed)
        self.value_area = ttk.Frame(action_frame)
        self.value_area.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 8))
        self.preview = tk.Text(action_frame, height=8, width=78, wrap="none", state="disabled")
        self.preview.grid(row=2, column=0, columnspan=2, sticky="nsew")
        action_frame.rowconfigure(2, weight=1)

        buttons = ttk.Frame(action_frame)
        buttons.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        self.send_button = ttk.Button(
            buttons, text="Queue command", command=self._send_selected_action
        )
        self.send_button.pack(side="left")
        ttk.Button(buttons, text="Save settings", command=self._save_settings).pack(
            side="left", padx=(8, 0)
        )
        ttk.Label(
            main,
            text=(
                "Configuration changes are queued as BEGIN → SET → COMMIT. "
                "Verify each cfgResult on FPort 2; queue acceptance does not prove delivery. "
                "The API key is DPAPI-encrypted in the settings JSON."
            ),
            wraplength=730,
            foreground="#8a3b00",
        ).grid(row=3, column=0, sticky="ew", pady=(8, 4))
        ttk.Label(main, textvariable=self.status_var, wraplength=730).grid(
            row=4, column=0, sticky="ew"
        )

    def _bind_setting_changes(self):
        for variable in (
            self.server_var,
            self.token_var,
            self.dev_eui_var,
            self.tls_var,
            self.confirmed_var,
            self.action_var,
        ):
            variable.trace_add("write", self._schedule_settings_save)
        self.next_id_var.trace_add("write", self._update_id_display)

    def _update_id_display(self, *_args):
        try:
            transaction_id = parse_decimal_id(self.next_id_var.get())
        except ValueError:
            self.id_hex_var.set("(invalid decimal ID)")
            return
        self.id_hex_var.set("Sent as 0x{:04X}".format(transaction_id))

    def _on_action_changed(self, _event=None):
        self._remember_current_action_value()
        self._update_action_fields()
        self._schedule_settings_save()

    def _remember_current_action_value(self):
        action = self.action_var.get()
        variable = self.action_value_vars.get(action)
        if variable is not None:
            self.settings.setdefault("values", {})[action] = variable.get()

    def _update_action_fields(self):
        for child in self.value_area.winfo_children():
            child.destroy()

        action = self.action_var.get()
        if action in PARAMETER_ACTIONS:
            parameter_id, kind, choices, default = PARAMETER_ACTIONS[action]
            ttk.Label(self.value_area, text="Value").grid(row=0, column=0, sticky="w")
            previous_variable = self.action_value_vars.get(action)
            saved_value = (
                previous_variable.get()
                if previous_variable is not None
                else self.settings.get("values", {}).get(action, default)
            )
            variable = tk.StringVar(value=str(saved_value))
            self.action_value_vars[action] = variable
            variable.trace_add("write", self._schedule_settings_save)
            if kind == "choice":
                control = ttk.Combobox(
                    self.value_area,
                    textvariable=variable,
                    values=choices,
                    state="readonly",
                    width=28,
                )
                control.grid(row=0, column=1, sticky="w", padx=(8, 0))
            elif kind == "integer":
                control = ttk.Entry(self.value_area, textvariable=variable, width=30)
                control.grid(row=0, column=1, sticky="w", padx=(8, 0))
                ttk.Label(
                    self.value_area, text="60–86400 seconds"
                ).grid(row=0, column=2, sticky="w", padx=(8, 0))
            elif kind == "channels":
                control = ttk.Entry(self.value_area, textvariable=variable, width=42)
                control.grid(row=0, column=1, sticky="w", padx=(8, 0))
                ttk.Label(
                    self.value_area,
                    text="8 values; use 0 to disable: 923500000,923400000,...",
                ).grid(row=0, column=2, sticky="w", padx=(8, 0))
            elif parameter_id == 0x21:
                ttk.Label(
                    self.value_area,
                    text="923200000 Hz / DR2 (firmware accepted value)",
                ).grid(row=0, column=1, sticky="w", padx=(8, 0))
        elif action == CREDENTIAL_ACTION:
            self._build_credential_fields()
        elif action == "Reply to heartbeat":
            self._add_decimal_field(
                "Heartbeat sequence (s)",
                action,
                self._saved_action_value(action, ""),
            )
        elif action == "Abort pending transaction":
            pending = self.settings.get("pending_transaction_id")
            default = str(pending) if pending is not None else ""
            self._add_decimal_field(
                "Transaction ID to abort (decimal)",
                action,
                self._saved_action_value(action, default),
            )
        else:
            ttk.Label(
                self.value_area,
                text="Uses the displayed next transaction ID: {}.".format(
                    self.id_hex_var.get()
                ),
            ).grid(row=0, column=0, sticky="w")
        self._refresh_preview()

    def _build_credential_fields(self):
        self.secret_entries = []
        hints = {
            8: "16 hex characters",
            16: "32 hex characters",
            4: "8 hex characters, as shown in ChirpStack",
        }
        for row, (key, label, _pid, length, secret) in enumerate(CREDENTIAL_FIELDS):
            ttk.Label(self.value_area, text=label).grid(
                row=row, column=0, sticky="w", pady=(0, 4)
            )
            entry = ttk.Entry(
                self.value_area,
                textvariable=self.credential_vars[key],
                width=40,
                show="" if not secret or self.show_keys_var.get() else "*",
            )
            entry.grid(row=row, column=1, sticky="w", padx=(8, 0), pady=(0, 4))
            if secret:
                self.secret_entries.append(entry)
            ttk.Label(self.value_area, text=hints[length]).grid(
                row=row, column=2, sticky="w", padx=(8, 0), pady=(0, 4)
            )
        row = len(CREDENTIAL_FIELDS)
        ttk.Checkbutton(
            self.value_area,
            text="Show keys",
            variable=self.show_keys_var,
            command=self._toggle_key_visibility,
        ).grid(row=row, column=1, sticky="w")
        ttk.Button(
            self.value_area, text="Clear", command=self._clear_credentials
        ).grid(row=row, column=2, sticky="w", padx=(8, 0))
        ttk.Label(
            self.value_area,
            text=(
                "Leave a field blank to keep the device's current value. Hex MSB first, "
                "as ChirpStack shows it. Not saved to disk. Applied after reboot: wait "
                "for cfgResult 6, then send Request safe reboot."
            ),
            wraplength=640,
            foreground="#555555",
        ).grid(row=row + 1, column=0, columnspan=3, sticky="w", pady=(6, 0))

    def _toggle_key_visibility(self):
        show = "" if self.show_keys_var.get() else "*"
        for entry in self.secret_entries:
            entry.configure(show=show)

    def _clear_credentials(self):
        for variable in self.credential_vars.values():
            variable.set("")

    def _credential_values(self):
        return {
            pid: self.credential_vars[key].get()
            for key, _label, pid, _length, _secret in CREDENTIAL_FIELDS
        }

    def _saved_action_value(self, action, default):
        previous_variable = self.action_value_vars.get(action)
        if previous_variable is not None:
            return previous_variable.get()
        return self.settings.get("values", {}).get(action, default)

    def _add_decimal_field(self, label, action, default):
        ttk.Label(self.value_area, text=label).grid(row=0, column=0, sticky="w")
        variable = tk.StringVar(value=str(default))
        self.action_value_vars[action] = variable
        variable.trace_add("write", self._schedule_settings_save)
        ttk.Entry(self.value_area, textvariable=variable, width=18).grid(
            row=0, column=1, sticky="w", padx=(8, 0)
        )

    def _selected_frames(self):
        action = self.action_var.get()
        if action in PARAMETER_ACTIONS:
            parameter_id, _kind, _choices, _default = PARAMETER_ACTIONS[action]
            value = (
                self.action_value_vars[action].get()
                if action in self.action_value_vars
                else _default
            )
            transaction_id = parse_decimal_id(self.next_id_var.get())
            return build_configuration_frames(transaction_id, parameter_id, value)
        if action == CREDENTIAL_ACTION:
            transaction_id = parse_decimal_id(self.next_id_var.get())
            return build_credential_frames(transaction_id, self._credential_values())
        if action == "Reply to heartbeat":
            sequence = parse_decimal_id(
                self.action_value_vars.get(action, tk.StringVar()).get(),
                "Heartbeat sequence",
            )
            return (build_command_frame(0x06, sequence),)
        if action == "Abort pending transaction":
            transaction_id = parse_decimal_id(
                self.action_value_vars.get(action, tk.StringVar()).get(),
                "Transaction ID to abort",
            )
            return (build_command_frame(0x04, transaction_id),)
        opcode = ONE_OFF_ACTIONS[action]
        transaction_id = parse_decimal_id(self.next_id_var.get())
        return (build_command_frame(opcode, transaction_id),)

    def _refresh_preview(self, *_args):
        try:
            frames = self._selected_frames()
            text = "\n".join(
                "{}. {}".format(index + 1, format_frame_for_display(frame))
                for index, frame in enumerate(frames)
            )
        except (ValueError, KeyError):
            text = "Enter a valid value to preview the payload."
        self.preview.configure(state="normal")
        self.preview.delete("1.0", "end")
        self.preview.insert("1.0", text)
        self.preview.configure(state="disabled")

    def _send_selected_action(self):
        if self.busy:
            return
        action = self.action_var.get()
        try:
            server = self.server_var.get().strip()
            token = self.token_var.get()
            dev_eui = _parse_dev_eui(self.dev_eui_var.get())
            if not server:
                raise ValueError("Enter the ChirpStack gRPC address.")
            if not token:
                raise ValueError("Enter a ChirpStack API key.")
            frames = self._selected_frames()
        except (ValueError, KeyError) as exc:
            messagebox.showerror("Invalid command details", str(exc), parent=self.root)
            return

        if action == CREDENTIAL_ACTION and not self._confirm_credential_change(dev_eui):
            return

        pending = self.settings.get("pending_transaction_id")
        is_configuration = _is_configuration_action(action)
        if pending is not None and action != "Abort pending transaction":
            messagebox.showerror(
                "Transaction needs attention",
                "Transaction {} was left pending. Abort it before sending another "
                "command.".format(format_transaction_id(pending)),
                parent=self.root,
            )
            return
        if is_configuration:
            transaction_id = parse_decimal_id(self.next_id_var.get())
            self.settings["pending_transaction_id"] = transaction_id
            self._reserve_next_id(transaction_id)
        elif action == "Abort pending transaction":
            transaction_id = parse_decimal_id(
                self.action_value_vars[action].get(), "Transaction ID to abort"
            )
            if pending is not None and transaction_id != pending:
                messagebox.showerror(
                    "Transaction ID mismatch",
                    "Abort ID must match the pending transaction ({})".format(
                        format_transaction_id(pending)
                    ),
                    parent=self.root,
                )
                return
        elif action != "Reply to heartbeat":
            transaction_id = parse_decimal_id(self.next_id_var.get())
        else:
            transaction_id = parse_decimal_id(
                self.action_value_vars[action].get(), "Heartbeat sequence"
            )

        try:
            self._save_settings(show_status=False)
        except OSError as exc:
            messagebox.showerror(
                "Could not save settings",
                "The command was not sent because settings could not be saved: {}".format(exc),
                parent=self.root,
            )
            return

        confirmed = self.confirmed_var.get()
        use_tls = self.tls_var.get()
        f_port = PROVISIONING_FPORT
        self.pending_frames = frames
        self.busy = True
        self.send_button.configure(state="disabled")
        self.status_var.set(
            "Queueing {} frame(s) for {}...".format(len(frames), dev_eui)
        )
        self.logger.info(
            "Queue start action=%s dev_eui=%s f_port=%d confirmed=%s txid_decimal=%s "
            "txid_hex=%s frame_count=%d",
            action,
            dev_eui,
            f_port,
            confirmed,
            transaction_id,
            "0x{:04X}".format(transaction_id),
            len(frames),
        )

        def worker():
            channel = None
            try:
                import grpc
                from chirpstack_api import api

                if use_tls:
                    channel = grpc.secure_channel(
                        server, grpc.ssl_channel_credentials()
                    )
                else:
                    channel = grpc.insecure_channel(server)
                client = api.DeviceServiceStub(channel)
                queue_ids = []
                for index, payload in enumerate(frames):
                    request = api.EnqueueDeviceQueueItemRequest()
                    request.queue_item.dev_eui = dev_eui
                    request.queue_item.confirmed = confirmed
                    request.queue_item.f_port = f_port
                    request.queue_item.data = payload
                    response = client.Enqueue(
                        request,
                        metadata=(("authorization", "Bearer " + token),),
                        timeout=15,
                    )
                    queue_ids.append(response.id)
                    self.logger.info(
                        "Queued frame action=%s sequence=%d/%d f_port=%d txid_decimal=%s "
                        "payload_hex=%s queue_id=%s",
                        action,
                        index + 1,
                        len(frames),
                        f_port,
                        transaction_id,
                        format_frame_for_display(payload),
                        response.id,
                    )
                    self.root.after(
                        0,
                        lambda index=index: self.status_var.set(
                            "Queued {}/{} frame(s)...".format(index + 1, len(frames))
                        ),
                    )
            except ImportError as exc:
                error = (
                    "Install dependencies from requirements.txt in this folder: "
                    "{}".format(exc)
                )
                self.root.after(
                    0, lambda error=error: self._send_failed(action, transaction_id, error)
                )
                return
            except Exception as exc:
                error = str(exc)
                self.logger.error(
                    "Queue failed action=%s frame_index=%d error=%s",
                    action,
                    len(queue_ids) if "queue_ids" in locals() else 0,
                    error,
                )
                self.root.after(
                    0, lambda error=error: self._send_failed(action, transaction_id, error)
                )
                return
            finally:
                if channel is not None:
                    channel.close()

            self.root.after(
                0,
                lambda: self._send_succeeded(
                    action, transaction_id, queue_ids, is_configuration
                ),
            )

        threading.Thread(target=worker, daemon=True).start()

    def _confirm_credential_change(self, target_dev_eui):
        values = self._credential_values()
        changed = [
            label
            for _key, label, pid, _length, _secret in CREDENTIAL_FIELDS
            if str(values.get(pid, "")).strip()
        ]
        new_dev_eui = str(values.get(0x30, "")).strip()
        note = ""
        if new_dev_eui:
            new_dev_eui = parse_hex(new_dev_eui, "DevEUI", 8).hex()
            if new_dev_eui != target_dev_eui:
                note = (
                    "\n\nThe DevEUI changes from {} to {}. After the reboot the "
                    "device joins as {}; that device must already exist in "
                    "ChirpStack with the matching AppKey.".format(
                        target_dev_eui, new_dev_eui, new_dev_eui
                    )
                )
        return messagebox.askyesno(
            "Change LoRaWAN credentials?",
            "Send {} to device {}?{}\n\nWrong keys leave the device unable to "
            "join until it is re-flashed or reprovisioned. Continue?".format(
                ", ".join(changed), target_dev_eui, note
            ),
            icon="warning",
            parent=self.root,
        )

    def _reserve_next_id(self, transaction_id):
        self.settings["next_transaction_id"] = increment_transaction_id(transaction_id)
        self.next_id_var.set(str(self.settings["next_transaction_id"]))

    def _send_succeeded(self, action, transaction_id, queue_ids, is_configuration):
        self.busy = False
        self.send_button.configure(state="normal")
        if is_configuration:
            self.settings["pending_transaction_id"] = None
            self.settings["last_transaction_id"] = transaction_id
        elif action == "Abort pending transaction":
            self.settings["pending_transaction_id"] = None
        elif action != "Reply to heartbeat":
            self._reserve_next_id(transaction_id)
        try:
            self._save_settings(show_status=False)
        except OSError as exc:
            self.logger.error("Settings save after queue success failed: %s", exc)
            self.status_var.set(
                "Downlink(s) queued, but updated settings could not be saved: {}".format(exc)
            )
            return

        self.logger.info(
            "Queue complete action=%s txid_decimal=%s txid_hex=0x%04X queue_ids=%s",
            action,
            transaction_id,
            transaction_id,
            ",".join(str(item) for item in queue_ids),
        )
        self._update_id_display()
        self._refresh_preview()
        if action == CREDENTIAL_ACTION:
            self.status_var.set(
                "Credentials queued ({}). Wait for cfgResult 6 on FPort 2, make sure "
                "ChirpStack has the new device/keys, then send Request safe "
                "reboot.".format(", ".join("queue {}".format(item) for item in queue_ids))
            )
            messagebox.showinfo(
                "Credentials queued",
                "{} frame(s) queued on FPort {}.\n\nNext steps:\n"
                "1. Check the FPort 2 cfgResult: 6 means staged, reboot required; "
                "4 means the device's NVS is not encrypted yet.\n"
                "2. Make sure ChirpStack has a device with the new DevEUI/AppKey.\n"
                "3. Send 'Request safe reboot'.\n"
                "4. If you changed the DevEUI, update 'Device DevEUI' above to "
                "reach the device afterwards.".format(len(queue_ids), PROVISIONING_FPORT),
                parent=self.root,
            )
            return
        self.status_var.set(
            "{} queued successfully ({}). Verify delivery and FPort 2 application "
            "results in ChirpStack.".format(
                action,
                ", ".join("queue {}".format(item) for item in queue_ids),
            )
        )
        messagebox.showinfo(
            "Downlink queued",
            "{} frame(s) queued on FPort {}.\n\nQueue IDs: {}\n\n"
            "ChirpStack queue acceptance is not proof of device delivery. "
            "Check the device events and cfgResult uplinks on FPort 2.".format(
                len(queue_ids), PROVISIONING_FPORT, ", ".join(map(str, queue_ids))
            ),
            parent=self.root,
        )

    def _send_failed(self, action, transaction_id, error):
        self.busy = False
        self.send_button.configure(state="normal")
        self.logger.error(
            "Queue operation failed action=%s txid_decimal=%s txid_hex=0x%04X error=%s",
            action,
            transaction_id,
            transaction_id,
            error,
        )
        if _is_configuration_action(action):
            note = (
                " Partial transaction state is saved; abort transaction {} before "
                "trying another configuration.".format(transaction_id)
            )
        else:
            note = ""
        self.status_var.set("Queue operation failed.{}".format(note))
        messagebox.showerror(
            "Could not queue downlink",
            "{}{}".format(error, note),
            parent=self.root,
        )

    def _settings_document(self):
        values = dict(self.settings.get("values", {}))
        for action, variable in self.action_value_vars.items():
            values[action] = variable.get()
        encrypted_token = protect_api_token(self.token_var.get())
        return {
            "server": self.server_var.get().strip(),
            "api_token_dpapi": encrypted_token,
            "dev_eui": self.dev_eui_var.get().strip(),
            "use_tls": self.tls_var.get(),
            "f_port": PROVISIONING_FPORT,
            "confirmed": self.confirmed_var.get(),
            "next_transaction_id": int(self.next_id_var.get()),
            "pending_transaction_id": self.settings.get("pending_transaction_id"),
            "last_transaction_id": self.settings.get("last_transaction_id"),
            "action": self.action_var.get(),
            "values": values,
        }

    def _save_settings(self, show_status=True):
        try:
            document = self._settings_document()
            temporary_path = SETTINGS_PATH.with_suffix(".tmp")
            temporary_path.write_text(
                json.dumps(document, indent=2) + "\n", encoding="utf-8"
            )
            temporary_path.replace(SETTINGS_PATH)
        except (OSError, ValueError, TypeError) as exc:
            self.logger.error("Settings save failed: %s", exc)
            if show_status:
                self.status_var.set("Settings were not saved: {}".format(exc))
            raise
        self.settings.update(document)
        self.settings["api_token"] = self.token_var.get()
        if show_status:
            self.status_var.set("Settings saved to chirpstack_settings.json.")

    def _schedule_settings_save(self, *_args):
        if not hasattr(self, "root"):
            return
        if self.save_after_id is not None:
            self.root.after_cancel(self.save_after_id)
        self.save_after_id = self.root.after(700, self._save_settings_deferred)

    def _save_settings_deferred(self):
        self.save_after_id = None
        try:
            self._save_settings(show_status=False)
        except (OSError, ValueError, TypeError):
            self.status_var.set(
                "Settings could not be saved. Check the log and retry Save settings."
            )

    def _on_close(self):
        if self.save_after_id is not None:
            self.root.after_cancel(self.save_after_id)
        try:
            self._save_settings(show_status=False)
        except (OSError, ValueError, TypeError):
            if not messagebox.askyesno(
                "Settings not saved",
                "Settings could not be saved. Close anyway?",
                parent=self.root,
            ):
                return
        self.root.destroy()


def main():
    root = tk.Tk()
    ChirpStackDownlinkApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

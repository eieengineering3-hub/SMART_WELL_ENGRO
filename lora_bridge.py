#!/usr/bin/env python3
"""
REAL-TIME LORA BRIDGE - Updated Token & NO DEDUP
"""

import paho.mqtt.client as mqtt
import json
import base64
import logging
import time
import threading

logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s.%(msecs)03d - %(message)s',
    datefmt='%H:%M:%S',
    handlers=[
        logging.FileHandler('/home/eie/lora-bridge/bridge.log'),
        logging.StreamHandler()
    ]
)
log = logging.getLogger(__name__)
logging.getLogger("paho-mqtt").setLevel(logging.WARNING)

# ===== CONFIGURATION =====
TB_HOST = "103.175.122.40"
TB_PORT = 1883

# name, ThingsBoard token, ChirpStack device EUI
DEVICES = [
    ("MMP 1",  "FAaaYe2unT8ridng6Qjv", "e445cba506753c44"),
    ("MMP 2",  "owLc7JKoOsOUVnhPoqi4", "fcc104128f102d79"),
    ("MMP 3",  "h17HX5ZqFst964WxtSIk", "984542ce1e625d16"),
    ("MMP 4",  "eBzvi9YjXznSmffjjXQw", "bc1493717ff03b83"),
    ("MMP 5",  "gK3JXz1dFQwlY73MG2U7", "425fbcb7766e42b3"),
    ("MMP 6",  "4Ix3UUwsTtJLeRUPiknh", "3c9a03eacea70e89"),
    ("MMP 7",  "Oo5bkbqKmiQSJMISHpM4", "5de6cf631e18892b"),
    ("MMP 8",  "asgxXvDA6RMXkKSG4spd", "b5f613cea5e9f183"),
    ("MMP 9",  "0GRP5aNyIYhNQRyCGhSy", "4e0dcf0d438c2f0f"),
    ("MMP 10", "VbQwdzK1DIldCFP8CH90", "834488b3479b34f2"),
]

CHIRPSTACK_HOST = "localhost"
CHIRPSTACK_PORT = 1883
CHIRPSTACK_APP_ID = "72594355-4266-4291-a26f-d2a1e88fe237"

# =========================


class Bridge:
    def __init__(self, device_token, device_eui, name):
        self.count = 0
        self.device_token = device_token
        self.device_eui = device_eui
        self.name = name
        self.cs_topic = f"application/{CHIRPSTACK_APP_ID}/device/{self.device_eui}/command/down"

        # ChirpStack
        self.cs_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        self.cs_client.on_connect = self._on_cs_connect
        self.cs_client.connect(CHIRPSTACK_HOST, CHIRPSTACK_PORT, 60)
        self.cs_client.loop_start()

        # ThingsBoard
        self.tb_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        self.tb_client.username_pw_set(self.device_token)
        self.tb_client.on_connect = self._on_tb_connect
        self.tb_client.on_message = self._on_tb_message
        self.tb_client.connect(TB_HOST, TB_PORT, 60)
        self.tb_client.loop_start()

    def _on_cs_connect(self, client, userdata, flags, rc):
        if rc == 0:
            log.info("✅ ChirpStack ready")

    def _on_tb_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe("v1/devices/me/attributes", qos=1)
            client.subscribe("v1/devices/me/rpc/request/+", qos=1)
            log.info(f"✅ ThingsBoard ready ({self.name})")

    def _on_tb_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload)
            button_value = None

            if "rwDevButton" in payload:
                button_value = payload["rwDevButton"]
            elif "maintenance_mode" in payload:
                button_value = 3 if payload["maintenance_mode"] else 4

            if msg.topic.startswith("v1/devices/me/rpc/request/"):
                if payload.get("method") == "rwDevButton":
                    button_value = payload.get("params")
                    req_id = msg.topic.split("/")[-1]
                    client.publish(f"v1/devices/me/rpc/response/{req_id}", json.dumps({"success": True}), qos=1)

            if button_value is not None:
                self.count += 1

                # Send to ChirpStack (NO DEDUP)
                data_b64 = base64.b64encode(str(button_value).encode()).decode()
                cs_payload = json.dumps({"devEui": self.device_eui, "confirmed": False, "fPort": 1, "data": data_b64})
                result = self.cs_client.publish(self.cs_topic, cs_payload)

                if result.rc == mqtt.MQTT_ERR_SUCCESS:
                    name = {1: "🔘 Button 1", 2: "🔘 Button 2", 3: "🔧 Maintenance ON", 4: "🔧 Maintenance OFF"}.get(button_value, f"Button {button_value}")
                    log.info(f"[{self.name}] #{self.count} {name} → triggered")
                else:
                    log.error(f"[{self.name}] Failed to send button {button_value}")

        except Exception as e:
            log.error(f"[{self.name}] Error: {e}")

    def run(self):
        log.info("=" * 50)
        log.info("LoRa Bridge Running - NO DEDUP")
        log.info(f"Device EUI: {self.device_eui}")
        log.info(f"ThingsBoard Token: {self.device_token[:10]}...")
        log.info("=" * 50)

        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            log.info(f"Total commands forwarded: {self.count}")


if __name__ == "__main__":
    bridges = [Bridge(token, eui, name) for name, token, eui in DEVICES]
    log.info("=" * 50)
    log.info("LoRa Bridge Running - NO DEDUP")
    for b in bridges:
        log.info(f"Device: {b.name}  EUI: {b.device_eui}  Token: {b.device_token[:10]}...")
    log.info("=" * 50)

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        total = sum(b.count for b in bridges)
        log.info(f"Total commands forwarded: {total}")

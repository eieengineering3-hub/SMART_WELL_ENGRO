#!/usr/bin/env python3
"""SmartWell heartbeat responder.

Listens for ChirpStack v4 uplinks over MQTT. For each heartbeat
{"t":"hb","s":N,...} on FPort 2, queues 01 06 <N high> <N low> on FPort 3.
"""
import base64
import json
import logging
import os
from collections import OrderedDict

import paho.mqtt.client as mqtt

MQTT_HOST = os.getenv("MQTT_HOST", "localhost")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
MQTT_USER = os.getenv("MQTT_USER", "")
MQTT_PASSWORD = os.getenv("MQTT_PASSWORD", "")
APP_ID = os.getenv("APP_ID", "31290452-31ba-4c25-9577-783680ae3c2c")
# Comma-separated DevEUIs. Empty = every device in the application.
DEVICE_EUIS = {e.strip().lower() for e in os.getenv("DEVICE_EUIS", "").split(",") if e.strip()}

UPLINK_FPORT = 2
DOWNLINK_FPORT = 3

log = logging.getLogger("heartbeat")
seen = OrderedDict()  # deduplicationId of uplinks already answered


def heartbeat_sequence(event):
    """Return the heartbeat sequence, or None if this is not a valid heartbeat."""
    if event.get("fPort") != UPLINK_FPORT:
        return None
    try:
        body = json.loads(base64.b64decode(event["data"]))
    except (KeyError, TypeError, ValueError):
        body = event.get("object")  # fall back to the codec output
    if not isinstance(body, dict) or body.get("t") != "hb":
        return None
    s = body.get("s")
    if isinstance(s, float) and s.is_integer():
        s = int(s)
    if type(s) is not int or not 0 <= s <= 0xFFFF:
        log.warning("Heartbeat with invalid sequence: %r", s)
        return None
    return s


def build_reply(sequence):
    return bytes([0x01, 0x06]) + sequence.to_bytes(2, "big")


def on_connect(client, userdata, flags, rc):
    if rc != 0:
        log.error("MQTT connect refused, rc=%s", rc)
        return
    for kind in ("up", "txack"):
        client.subscribe(f"application/{APP_ID}/device/+/event/{kind}", qos=1)
    log.info("Connected to %s:%s, listening", MQTT_HOST, MQTT_PORT)


def on_disconnect(client, userdata, rc):
    log.warning("MQTT disconnected, rc=%s", rc)


def on_message(client, userdata, msg):
    try:
        if msg.retain:
            return
        parts = msg.topic.split("/")
        dev_eui, kind = parts[3].lower(), parts[-1]
        if DEVICE_EUIS and dev_eui not in DEVICE_EUIS:
            return
        event = json.loads(msg.payload)
        if kind == "txack":
            log.info("%s gateway accepted a downlink, fCntDown=%s", dev_eui, event.get("fCntDown"))
            return
        sequence = heartbeat_sequence(event)
        if sequence is None:
            return
        uplink_id = event.get("deduplicationId")
        if uplink_id and uplink_id in seen:
            return
        reply = build_reply(sequence)
        command = {
            "devEui": dev_eui,
            "confirmed": False,
            "fPort": DOWNLINK_FPORT,
            "data": base64.b64encode(reply).decode(),
        }
        topic = f"application/{APP_ID}/device/{dev_eui}/command/down"
        result = client.publish(topic, json.dumps(command), qos=1)
        if result.rc != mqtt.MQTT_ERR_SUCCESS:
            log.error("%s publish failed, rc=%s", dev_eui, result.rc)
            return
        log.info("%s heartbeat s=%d -> sent %s on FPort %d",
                 dev_eui, sequence, reply.hex(" "), DOWNLINK_FPORT)
        if uplink_id:
            seen[uplink_id] = True
            if len(seen) > 1000:
                seen.popitem(last=False)
    except Exception:
        log.exception("Failed to handle message on %s", msg.topic)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
    if hasattr(mqtt, "CallbackAPIVersion"):  # paho-mqtt 2.x
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
    else:
        client = mqtt.Client()
    if MQTT_USER:
        client.username_pw_set(MQTT_USER, MQTT_PASSWORD)
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=60)
    client.loop_forever(retry_first_connection=True)


if __name__ == "__main__":
    main()

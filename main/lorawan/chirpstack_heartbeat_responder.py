#!/usr/bin/env python3
"""Queue SmartWell application heartbeat responses through ChirpStack MQTT."""

import base64
import json
import logging
import os
from collections import deque

import paho.mqtt.client as mqtt


LOG = logging.getLogger("chirpstack-heartbeat")
MQTT_HOST = os.getenv("CHIRPSTACK_MQTT_HOST", "localhost")
MQTT_PORT = int(os.getenv("CHIRPSTACK_MQTT_PORT", "1883"))
MQTT_USERNAME = os.getenv("CHIRPSTACK_MQTT_USERNAME")
MQTT_PASSWORD = os.getenv("CHIRPSTACK_MQTT_PASSWORD")
APP_FILTER = os.getenv("CHIRPSTACK_APP_ID")
KEEPALIVE_SECONDS = 60
MAX_RECENT_EVENTS = 4096

_recent_event_ids = set()
_recent_event_order = deque()


def _topic_parts(topic):
    parts = topic.split("/")
    if (
        len(parts) != 6
        or parts[0] != "application"
        or parts[2] != "device"
        or parts[4] != "event"
        or parts[5] != "up"
    ):
        return None

    app_id, dev_eui = parts[1], parts[3].lower()
    if len(dev_eui) != 16 or any(ch not in "0123456789abcdef" for ch in dev_eui):
        return None
    if APP_FILTER and app_id != APP_FILTER:
        return None
    return app_id, dev_eui


def _heartbeat_object(event):
    decoded = event.get("object")
    if isinstance(decoded, dict):
        return decoded

    encoded = event.get("data")
    if not isinstance(encoded, str):
        return None
    try:
        raw = base64.b64decode(encoded, validate=True)
        decoded = json.loads(raw.decode("utf-8"))
    except (ValueError, UnicodeDecodeError, json.JSONDecodeError):
        return None
    return decoded if isinstance(decoded, dict) else None


def _heartbeat_sequence(event):
    port = event.get("fPort")
    if port is not None:
        try:
            if int(port) != 2:
                return None
        except (TypeError, ValueError):
            return None

    decoded = _heartbeat_object(event)
    if not decoded:
        return None

    automatic = decoded.get("auto_downlink")
    if isinstance(automatic, dict):
        sequence = automatic.get("sequence")
    elif decoded.get("t") == "hb" or decoded.get("message_type") == "Heartbeat":
        sequence = decoded.get("s", decoded.get("sequence"))
    else:
        return None

    if isinstance(sequence, bool) or not isinstance(sequence, int):
        return None
    return sequence if 0 <= sequence <= 0xFFFF else None


def _event_key(event, app_id, dev_eui, sequence):
    deduplication_id = event.get("deduplicationId")
    if isinstance(deduplication_id, str) and deduplication_id:
        return app_id + ":" + deduplication_id
    return "{}:{}:{}:{}".format(
        app_id, dev_eui, event.get("fCnt", "unknown"), sequence
    )


def _remember_event(event_key):
    if event_key in _recent_event_ids:
        return False
    _recent_event_ids.add(event_key)
    _recent_event_order.append(event_key)
    if len(_recent_event_order) > MAX_RECENT_EVENTS:
        expired = _recent_event_order.popleft()
        _recent_event_ids.discard(expired)
    return True


def _handle_uplink(client, message):
    route = _topic_parts(message.topic)
    if route is None:
        return
    app_id, dev_eui = route

    try:
        event = json.loads(message.payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        LOG.warning("Ignoring malformed uplink event on %s", message.topic)
        return
    if not isinstance(event, dict):
        return

    sequence = _heartbeat_sequence(event)
    if sequence is None:
        return

    event_key = _event_key(event, app_id, dev_eui, sequence)
    if event_key in _recent_event_ids:
        return

    frame = bytes((0x01, 0x06, (sequence >> 8) & 0xFF, sequence & 0xFF))
    downlink = {
        "devEui": dev_eui,
        "confirmed": False,
        "fPort": 3,
        "data": base64.b64encode(frame).decode("ascii"),
    }
    topic = "application/{}/device/{}/command/down".format(app_id, dev_eui)
    result = client.publish(topic, json.dumps(downlink), qos=1)
    if result.rc != mqtt.MQTT_ERR_SUCCESS:
        LOG.error(
            "Could not queue heartbeat response for %s sequence %d: MQTT rc=%s",
            dev_eui,
            sequence,
            result.rc,
        )
        return

    _remember_event(event_key)
    LOG.info(
        "Queued heartbeat response for %s sequence %d on FPort 3",
        dev_eui,
        sequence,
    )


def main():
    logging.basicConfig(
        level=os.getenv("LOG_LEVEL", "INFO").upper(),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    if hasattr(mqtt, "CallbackAPIVersion"):
        client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION1
        )
    else:
        client = mqtt.Client()

    if MQTT_USERNAME:
        client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)

    app_topic = APP_FILTER if APP_FILTER else "+"
    subscribe_topic = "application/{}/device/+/event/up".format(app_topic)
    client.on_connect = lambda connected, userdata, flags, rc: (
        connected.subscribe(subscribe_topic, qos=1)
        if rc == 0
        else LOG.error("ChirpStack MQTT connection failed: rc=%s", rc)
    )
    client.on_message = _handle_uplink

    LOG.info("Connecting to ChirpStack MQTT at %s:%d", MQTT_HOST, MQTT_PORT)
    LOG.info("Subscribing to %s", subscribe_topic)
    client.connect(MQTT_HOST, MQTT_PORT, KEEPALIVE_SECONDS)
    client.loop_forever()


if __name__ == "__main__":
    main()

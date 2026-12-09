/**
 * Telemetry module — MQTT event handler, RPC / attribute handlers, MQTT init.
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "mqtt_client.h"
#include <stdbool.h>

/* MQTT client + state */
extern esp_mqtt_client_handle_t global_mqtt_client;
extern bool mqtt_connected;

/* MQTT lifecycle */
void init_mqtt_client(void);
void start_mqtt_client(void);
void stop_mqtt_client(void);

#endif /* TELEMETRY_H */

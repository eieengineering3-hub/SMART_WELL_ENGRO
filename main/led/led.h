/**
 * LED module — WS2812B RGB strip (GPIO19) + Simple LED (GPIO20)
 */
#ifndef LED_H
#define LED_H

#include "config.h"

/* Initialize hardware */
void led_strip_init(void);
void simple_led_init(void);
void led_service_start(void);   /* call once after POST to start LED task */


/* RGB LED strip control */
void led_set_color_raw(uint8_t r, uint8_t g, uint8_t b);
void led_set_color(uint8_t r, uint8_t g, uint8_t b);
void led_off(void);

/* Simple LED (GPIO20) */
void simple_led_set(bool on);
void downlink_led_blink3(void);
void uplink_led_blink(void);    /* quick 2× blink on every uplink */

/* Status colors */
void led_status_error(void);
void led_status_success(void);
void led_status_idle(void);
void led_status_reading(void);
void led_status_connected(void);
void led_status_special(void);
void led_status_all_ok(void);
void led_status_warning(void);
void led_status_relay2_on(void);
void led_status_relay2_off(void);

/* Blink patterns */
void led_blink_once(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms);
void led_blink_fast(uint8_t r, uint8_t g, uint8_t b, uint8_t count);

/* Event flash & idle state */
void led_event_flash(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms);
void led_idle_update(void);

/* Shared state accessors */
extern led_idle_mode_t g_led_idle_mode;
extern volatile uint8_t lora_led_step;

#endif /* LED_H */

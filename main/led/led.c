/**
 * LED module — WS2812B RGB strip (GPIO19) + Simple LED (GPIO20)
 */
#include "led.h"
#include "config.h"
#include "led_strip.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"
#include "esp_log.h"

/* Module state */
static led_strip_handle_t led_strip = NULL;
static bool led_strip_initialized = false;
static SemaphoreHandle_t led_mutex = NULL;
static bool led_task_started = false;

/* Shared globals */
led_idle_mode_t g_led_idle_mode = LED_IDLE_OFF;
/* lora_led_step is defined in lorawan.c, declared extern in led.h */

/* Event flash state */
static uint32_t g_led_event_flash_end = 0;
static uint8_t g_led_flash_r = 0, g_led_flash_g = 0, g_led_flash_b = 0;

/* Helper: get millis */
static uint32_t led_get_ms(void) {
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static void led_service_task(void *arg) {
    (void)arg;
    for (;;) {
        led_idle_update();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ── RGB LED Strip ───────────────────────────────────────────── */

void led_strip_init(void) {
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = LED_STRIP_NUM,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .led_model = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };
    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip);
    if (ret == ESP_OK) {
        led_strip_initialized = true;
        led_strip_clear(led_strip);
        led_mutex = xSemaphoreCreateMutex();
        ESP_LOGI("LED", "RGB LED strip initialized on GPIO %d", LED_STRIP_GPIO);
    } else {
        ESP_LOGE("LED", "LED strip init failed: %s", esp_err_to_name(ret));
    }
}



void led_service_start(void) {
    if (!led_task_started && led_strip_initialized) {
        xTaskCreate(led_service_task, "led_service", 3072, NULL, 2, NULL);
        led_task_started = true;
    }
}

void led_set_color_raw(uint8_t r, uint8_t g, uint8_t b) {
    if (!led_strip_initialized || led_strip == NULL) return;
    if (led_mutex && xSemaphoreTake(led_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        led_strip_set_pixel(led_strip, 0, r, g, b);
        led_strip_refresh(led_strip);
        xSemaphoreGive(led_mutex);
    }
}

void led_set_color(uint8_t r, uint8_t g, uint8_t b) {
    led_set_color_raw(r, g, b);
}

void led_off(void) {
    if (!led_strip_initialized || led_strip == NULL) return;
    if (led_mutex && xSemaphoreTake(led_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        led_strip_set_pixel(led_strip, 0, 0, 0, 0);
        led_strip_refresh(led_strip);
        xSemaphoreGive(led_mutex);
    }
}

/* ── Simple LED (GPIO20) ─────────────────────────────────────── */

void simple_led_init(void) {
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << SIMPLE_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_cfg);
    gpio_set_level(SIMPLE_LED_GPIO, 0);
    ESP_LOGI("LED", "Simple LED initialized on GPIO %d", SIMPLE_LED_GPIO);
}

void simple_led_set(bool on) {
    gpio_set_level(SIMPLE_LED_GPIO, on ? 1 : 0);
}

/* ── Downlink blink (3× blink via timer) ─────────────────────── */

static TimerHandle_t downlink_led_timer = NULL;
static int downlink_led_blink_step = 0;

static void downlink_led_timer_cb(TimerHandle_t xTimer) {
    downlink_led_blink_step++;
    switch (downlink_led_blink_step) {
        case 1: gpio_set_level(SIMPLE_LED_GPIO, 0); break;
        case 2: gpio_set_level(SIMPLE_LED_GPIO, 1); break;
        case 3: gpio_set_level(SIMPLE_LED_GPIO, 0); break;
        case 4: gpio_set_level(SIMPLE_LED_GPIO, 1); break;
        case 5: gpio_set_level(SIMPLE_LED_GPIO, 0);
                xTimerStop(xTimer, 0); return;
        default: gpio_set_level(SIMPLE_LED_GPIO, 0);
                 xTimerStop(xTimer, 0); return;
    }
}

void downlink_led_blink3(void) {
    if (!downlink_led_timer) {
        downlink_led_timer = xTimerCreate("dl_led", pdMS_TO_TICKS(120), pdTRUE, NULL, downlink_led_timer_cb);
    }
    if (downlink_led_timer) {
        xTimerStop(downlink_led_timer, 0);
        downlink_led_blink_step = 0;
        gpio_set_level(SIMPLE_LED_GPIO, 1);
        xTimerChangePeriod(downlink_led_timer, pdMS_TO_TICKS(120), 0);
        xTimerStart(downlink_led_timer, 0);
    }
}

/* ── Uplink blink (2× fast blink via timer) ──────────────────── */

static TimerHandle_t uplink_led_timer = NULL;
static int uplink_led_blink_step = 0;

static void uplink_led_timer_cb(TimerHandle_t xTimer) {
    uplink_led_blink_step++;
    switch (uplink_led_blink_step) {
        case 1: gpio_set_level(SIMPLE_LED_GPIO, 0); break;
        case 2: gpio_set_level(SIMPLE_LED_GPIO, 1); break;
        case 3: gpio_set_level(SIMPLE_LED_GPIO, 0);
                xTimerStop(xTimer, 0); return;
        default: gpio_set_level(SIMPLE_LED_GPIO, 0);
                 xTimerStop(xTimer, 0); return;
    }
}

void uplink_led_blink(void) {
    if (!uplink_led_timer) {
        uplink_led_timer = xTimerCreate("ul_led", pdMS_TO_TICKS(80), pdTRUE, NULL, uplink_led_timer_cb);
    }
    if (uplink_led_timer) {
        xTimerStop(uplink_led_timer, 0);
        uplink_led_blink_step = 0;
        gpio_set_level(SIMPLE_LED_GPIO, 1);
        xTimerChangePeriod(uplink_led_timer, pdMS_TO_TICKS(80), 0);
        xTimerStart(uplink_led_timer, 0);
    }
}

/* ── Status color shortcuts ──────────────────────────────────── */
/*  RGB Color Legend (8 distinct, easy to tell apart):
 *  +-----------+-------------+------------------------------------------+
 *  | Color     | RGB         | Indication                               |
 *  +-----------+-------------+------------------------------------------+
 *  | RED       | (50, 0, 0)  | Error / Motor OFF / Fault                |
 *  | GREEN     | (0, 50, 0)  | Motor ON / Relay active / Success        |
 *  | BLUE      | (0, 0, 50)  | LoRa TX in progress (uplink sending)     |
 *  | CYAN      | (0, 50, 50) | LoRa joined / Network ready              |
 *  | MAGENTA   | (50, 0, 50) | Downlink received / Special event        |
 *  | ORANGE    | (50, 25, 0) | DHT22 overheat warning (>= 55°C)         |
 *  | WHITE     | (30, 30, 30)| All systems normal / Firmware OK         |
 *  | DIM CYAN  | (0, 10, 10) | Boot / Startup                           |
 *  +-----------+-------------+------------------------------------------+
 *  Yellow LED (GPIO20): quick 2× blink on every LoRa uplink
 *                       3× blink on every downlink
 */

void led_status_error(void)     { led_set_color(50, 0, 0); }
void led_status_success(void)   { led_set_color(0, 50, 0); }
void led_status_idle(void)      { led_set_color(0, 0, 50); }
void led_status_reading(void)   { led_set_color(50, 50, 0); }
void led_status_connected(void) { led_set_color(0, 50, 50); }
void led_status_special(void)   { led_set_color(50, 0, 50); }
void led_status_all_ok(void)    { led_set_color(30, 30, 30); }
void led_status_warning(void)   { led_set_color(50, 20, 0); }
void led_status_relay2_on(void) { led_set_color(0, 50, 50); }
void led_status_relay2_off(void){ led_set_color(50, 0, 50); }

/* ── Blink patterns ──────────────────────────────────────────── */

void led_blink_once(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms) {
    if (!led_strip_initialized || led_strip == NULL) return;
    led_set_color(r, g, b);
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
    led_strip_clear(led_strip);
}

void led_blink_fast(uint8_t r, uint8_t g, uint8_t b, uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        led_blink_once(r, g, b, 100);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ── Event flash & idle update ───────────────────────────────── */

void led_event_flash(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms) {
    g_led_flash_r = r;
    g_led_flash_g = g;
    g_led_flash_b = b;
    g_led_event_flash_end = led_get_ms() + duration_ms;
    led_set_color_raw(r, g, b);
}

void led_idle_update(void) {
    uint32_t now = led_get_ms();

    /* Event flash takes priority */
    if (g_led_event_flash_end > 0) {
        if (now < g_led_event_flash_end) {
            /* Flash still active — re-apply flash color in case something overrode it */
            led_set_color_raw(g_led_flash_r, g_led_flash_g, g_led_flash_b);
            return;
        }
        /* Flash expired — clear and fall through to idle */
        g_led_event_flash_end = 0;
    }

    /* Idle mode */
    switch (g_led_idle_mode) {
        case LED_IDLE_OFF:
            led_set_color_raw(0, 0, 0);
            break;
        case LED_IDLE_BLINK_GREEN: {
            /* Continuous green blink: 500ms ON, 500ms OFF */
            uint32_t phase = now % 1000;
            if (phase < 500)
                led_set_color_raw(0, 40, 0);
            else
                led_set_color_raw(0, 0, 0);
            break;
        }
        case LED_IDLE_SOLID_GREEN:
            led_set_color_raw(0, 40, 0);
            break;
        case LED_IDLE_BLINK_RED: {
            /* Double-blink red pattern: 2 fast blinks then pause */
            uint32_t phase = now % 2000;
            if (phase < 150)
                led_set_color_raw(50, 0, 0);
            else if (phase < 300)
                led_set_color_raw(0, 0, 0);
            else if (phase < 450)
                led_set_color_raw(50, 0, 0);
            else
                led_set_color_raw(0, 0, 0);
            break;
        }
        case LED_IDLE_BREATH_GREEN: {
            /* Breathing green: motor running */
            uint32_t period_ms = 3000;
            uint32_t phase = now % period_ms;
            uint8_t brightness;
            if (phase < period_ms / 2)
                brightness = (uint8_t)(phase * 50 / (period_ms / 2));
            else
                brightness = (uint8_t)((period_ms - phase) * 50 / (period_ms / 2));
            led_set_color_raw(0, brightness, 0);
            break;
        }
        case LED_IDLE_SOLID_ORANGE:
            led_set_color_raw(50, 20, 0);
            break;
        case LED_IDLE_SOLID_CYAN:
            led_set_color_raw(0, 40, 40);
            break;
    }
}

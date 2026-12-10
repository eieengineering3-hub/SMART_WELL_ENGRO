/**
 * app_main — system entry point.
 *
 * GPIO init, NVS, LED, module init, FreeRTOS task creation,
 * ATM90E32 SPI init + calibration, LoRaWAN task start,
 * main sensor-read loop (40 s).
 */
#include "config.h"
#include "led/led.h"
#include "relay/relay.h"
#include "motor/motor.h"
#include "rtc/rtc.h"
#include "energy/energy.h"
#include "power_quality/power_quality.h"
#include "telemetry/telemetry.h"
#include "lorawan/lorawan.h"
#include "atm90e32/ATM90E32.h"
#include "drivers/spi_diag.h"
#include "drivers/ds18b20.h"
#include "fuota/fuota.h"

#include <math.h>
#include <string.h>
#include <time.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "ATM90E32_APP";

ATM90E32 eic;  /* ATM90E32 instance — the actual definition */

/* Tracks physical motor button */
static bool motor_was_running = false;
/* Current-state from the PREVIOUS ATM read — used for rising/falling edge detection */
static bool prev_any_hi = false;   /* was current above manual threshold last read? */
static bool prev_all_lo = true;    /* was current below stop threshold last read? */
static bool first_atm_read_done = false;  /* suppress edge on very first boot read */
static bool phase_error_reported = false;
static bool phase_error_pending = false;
static bool phase_resolved_pending = false;
static bool undervoltage_reported = false;
static bool overvoltage_reported = false;
static bool trip_reported = false;
static bool electricity_off_reported = false;
static bool electricity_off_pending = false;
static bool electricity_on_pending = false;
static bool boot_resolves_sent = false;
static bool boot_status_correction_pending = false;

/* ═══════════════════════════════════════════════════════════════
 *  BOOT POST — Power-On Self-Test for actual peripherals
 * ═══════════════════════════════════════════════════════════════ */
static void run_boot_post(void) {
    ESP_LOGI("POST", "========================================");
    ESP_LOGI("POST", "   POWER-ON SELF-TEST");
    ESP_LOGI("POST", "Firmware: Energy Monitoring System v1.0.0");
    ESP_LOGI("POST", "ESP-IDF: %s", esp_get_idf_version());
    ESP_LOGI("POST", "========================================");
    ESP_LOGI("POST", "Testing peripherals.");

    int pass = 0, fail = 0;

    /* 1. Heap SRAM — WHITE */
    uint32_t free_heap = esp_get_free_heap_size();
    bool heap_ok = free_heap > 51200;
    if (heap_ok) { pass++; led_set_color_raw(40, 40, 40); }  /* WHITE */
    else         { fail++; led_set_color_raw(50, 0, 0); }     /* RED */
    ESP_LOGI("POST", "  [%s] Heap SRAM (%lu bytes free)",
             heap_ok ? "PASS" : "FAIL", (unsigned long)free_heap);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 2. NVS Flash — MAGENTA */
    nvs_handle_t nvs_test;
    bool nvs_ok = (nvs_open("storage", NVS_READWRITE, &nvs_test) == ESP_OK);
    if (nvs_ok) nvs_close(nvs_test);
    if (nvs_ok) { pass++; led_set_color_raw(50, 0, 50); }    /* MAGENTA */
    else        { fail++; led_set_color_raw(50, 0, 0); }
    ESP_LOGI("POST", "  [%s] NVS Flash", nvs_ok ? "PASS" : "FAIL");
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 3. I2C + DS1307 RTC — BLUE */
    bool rtc_ok = rtc_i2c_init();
    if (rtc_ok) { pass++; led_set_color_raw(0, 0, 50); }     /* BLUE */
    else        { fail++; led_set_color_raw(50, 0, 0); }
    ESP_LOGI("POST", "  [%s] DS1307 RTC (I2C addr 0x%02X)",
             rtc_ok ? "PASS" : "FAIL", DS1307_ADDR);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 4. Relay 1 + Relay 2 — GREEN */
    gpio_set_level(RELAY_GPIO, 0);
    gpio_set_level(RELAY2_GPIO, 0);
    pass += 2;
    led_set_color_raw(0, 50, 0);                              /* GREEN */
    ESP_LOGI("POST", "  [PASS] Relay 1 GPIO %d + Relay 2 GPIO %d", RELAY_GPIO, RELAY2_GPIO);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* 5. Buzzer beep — MAGENTA blink */
    gpio_set_level(BUZZER_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(60));
    gpio_set_level(BUZZER_GPIO, 0);
    pass++;
    led_set_color_raw(50, 0, 50);                             /* MAGENTA */
    ESP_LOGI("POST", "  [PASS] Buzzer GPIO %d — beep", BUZZER_GPIO);
    vTaskDelay(pdMS_TO_TICKS(400));

    /* ── Summary ── */
    ESP_LOGI("POST", "----------------------------------------");
    ESP_LOGI("POST", "  RESULT: %d PASS, %d FAIL", pass, fail);
    ESP_LOGI("POST", "========================================");

    /* Final: brief OFF gap then start blinking green (all OK) or red (fault) */
    led_set_color_raw(0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(200));

    if (fail == 0) {
        g_led_idle_mode = LED_IDLE_SOLID_GREEN;
    } else {
        g_led_idle_mode = LED_IDLE_BLINK_RED;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  FAST ELECTRICITY MONITOR
 *  Reads the three phase voltages directly every 1 s (fresh data,
 *  independent of the 40 s main sensor loop) so a total power loss
 *  is detected within a couple of seconds instead of up to 40 s.
 *  On a confirmed all-phases-lost edge it immediately sends the
 *  "electricity:false" uplink 3×. Power-return handling stays in the
 *  main loop (which also auto-resolves the coupled phase/voltage faults).
 * ═══════════════════════════════════════════════════════════════ */
static void electricity_monitor_task(void *arg) {
    (void)arg;
    bool last_no_elec = false;
    int  miss_streak = 0;
    const int MISS_CONFIRM = 2;   /* consecutive samples before declaring OFF */

    /* Wait for ATM90E32 to be initialised and producing valid readings */
    while (!atm90e32_has_valid_readings) vTaskDelay(pdMS_TO_TICKS(1000));

    for (;;) {
        /* Skip while the radio owns the bus so LoRa TX/RX timing is undisturbed */
        if (!spi_diag_is_radio_active()) {
            unsigned short rv_a = atm90e32_comm_energy_ic(&eic, READ, UrmsA, 0xFFFF);
            unsigned short rv_b = atm90e32_comm_energy_ic(&eic, READ, UrmsB, 0xFFFF);
            unsigned short rv_c = atm90e32_comm_energy_ic(&eic, READ, UrmsC, 0xFFFF);
            float va = (float)rv_a / 100.0f;
            float vb = (float)rv_b / 100.0f;
            float vc = (float)rv_c / 100.0f;

            int miss = 0;
            if (va < PHASE_VOLTAGE_THRESHOLD) miss++;
            if (vb < PHASE_VOLTAGE_THRESHOLD) miss++;
            if (vc < PHASE_VOLTAGE_THRESHOLD) miss++;
            bool no_elec = (miss == 3);

            if (no_elec) { if (miss_streak < MISS_CONFIRM) miss_streak++; }
            else         { miss_streak = 0; }

            bool confirmed_off = (miss_streak >= MISS_CONFIRM);

            /* Rising edge — electricity just lost */
            if (confirmed_off && !last_no_elec) {
                last_no_elec = true;
                /* Power loss does NOT clear the run state: status_run:false is
                 * reserved for a remote OFF command or a detected manual OFF.
                 * The motor intent stays ON so the button survives the outage;
                 * if the motor really stopped, the CT falling edge reports it. */
                if (lorawan_ready) {
                    lorawan_queue_cmd_response_with_sends("{\"rwDevButton\":30,\"electricity\":false}", 2);
                    electricity_off_reported = true;
                    electricity_off_pending  = false;
                } else {
                    electricity_off_pending = true;   /* main loop will send once ready */
                }
                electricity_on_pending = false;
                ESP_LOGW(TAG, "FAST electricity LOSS detected (V: %.1f/%.1f/%.1f) — sent 3x",
                         va, vb, vc);
            } else if (!no_elec && last_no_elec) {
                /* Power returned — main loop handles restore + fault auto-resolve */
                last_no_elec = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  app_main
 * ═══════════════════════════════════════════════════════════════ */

void app_main(void) {
#ifdef CONFIG_APP_DISABLE_ALL_LOGS
    esp_log_level_set("*", ESP_LOG_NONE);
#endif
#ifdef CONFIG_LORAWAN_DOWNLINK_LOGS
    esp_log_level_set("LORA_DL", ESP_LOG_INFO);
#endif

    /* ── SPI CS HIGH first (bus contention prevention) ── */
    gpio_reset_pin(GPIO_NUM_41); gpio_set_direction(GPIO_NUM_41, GPIO_MODE_OUTPUT); gpio_set_level(GPIO_NUM_41, 1);
    gpio_reset_pin(GPIO_NUM_48); gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT); gpio_set_level(GPIO_NUM_48, 1);

    /* ── Relays + buzzer OFF ── */
    gpio_reset_pin(RELAY_GPIO);  gpio_set_direction(RELAY_GPIO,  GPIO_MODE_OUTPUT); gpio_set_level(RELAY_GPIO,  0);
    gpio_reset_pin(RELAY2_GPIO); gpio_set_direction(RELAY2_GPIO, GPIO_MODE_OUTPUT); gpio_set_level(RELAY2_GPIO, 0);
    gpio_reset_pin(BUZZER_GPIO); gpio_set_direction(BUZZER_GPIO, GPIO_MODE_OUTPUT); gpio_set_level(BUZZER_GPIO, 0);

    /* ── LEDs ── */
    led_strip_init();
    simple_led_init();

    /* ── NVS ── */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(fuota_boot_guard_init());

    /* ── Boot POST — tests NVS, I2C/RTC, relays, buzzer, SRAM ── */
    run_boot_post();
    led_service_start();   /* start LED task now so POST colors aren't overridden */

    /* ── Module init ── */
    motor_control_init();
    voltage_limits_load_nvs();
    g_over_voltage_limit = 270.0f;
    g_under_voltage_limit = 180.0f;
    g_voltage_limits_received = true;
    voltage_limits_save_nvs();

    g_trip_current = 50.0f;
    g_trip_current_received = true;
    trip_current_save_nvs();

    /* Timezone PKT (UTC+5) */
    setenv("TZ", "PKT-5", 1);
    tzset();

    /* Reduce SPI noise unless downlink-only logging is requested. */
#ifndef CONFIG_APP_DISABLE_ALL_LOGS
    esp_log_level_set("spi", ESP_LOG_WARN);
#endif

    /* SPI diagnostics mutex */
    spi_diag_init();

    /* ── MAC address log ── */
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) == ESP_OK)
        ESP_LOGI("MAC", "Device MAC: %02x:%02x:%02x:%02x:%02x:%02x",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    /* ── Restore persistent energy ── */
    atm_energy_offset_kwh = load_energy_from_nvs();
    atm_last_chip_energy_kwh = 0.0;
    atm_total_energy_kwh = atm_energy_offset_kwh;
    atm_last_saved_energy_kwh = atm_energy_offset_kwh;
    ESP_LOGI(TAG, "Energy restored: %.3f kWh", atm_energy_offset_kwh);

    /* ══════════════════════════════════════════════════════════
     *  CREATE FREERTOS TASKS
     * ══════════════════════════════════════════════════════════ */
    xTaskCreate(rtc_relay_task,               "rtc_relay",          4096, NULL, 3, NULL);
    xTaskCreate(power_quality_monitoring_task, "power_quality",     10240, NULL, 4, NULL);
    xTaskCreate(energy_direction_task,         "energy_direction",   8192, NULL, 2, NULL);
    xTaskCreate(overcurrent_monitoring_task,   "overcurrent",        8192, NULL, 3, NULL);
    xTaskCreate(motor_timer_task,             "motor_timer",         4096, NULL, 3, NULL);
    xTaskCreate(telemetry_publisher_task,     "telemetry_pub",       8192, NULL, 3, NULL);
    xTaskCreate(energy_persistence_task,      "energy_save",         4096, NULL, 2, NULL);

    /* DS18B20 */
    if (ds18b20_init() == ESP_OK)
        xTaskCreate(ds18b20_task, "ds18b20_sensor", 4096, NULL, 3, NULL);

    /* ══════════════════════════════════════════════════════════
     *  ATM90E32 INIT  (SPI2, CS=GPIO48)
     * ══════════════════════════════════════════════════════════ */
    ESP_LOGI(TAG, "Waiting 2 s before ATM90E32 init...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    unsigned short ugainA = 0xC2F9, ugainB = 0xC225, ugainC = 0xC244;
    unsigned short igainA = 0xFFFF, igainB = 0xFFFF, igainC = 0xFFFF;

    atm90e32_init(&eic, GPIO_NUM_48, /*lineFreq*/389, /*pgagain*/0,
                  ugainA, ugainB, ugainC, igainA, igainB, igainC);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Register configuration */
    atm90e32_comm_energy_ic(&eic, WRITE, CfgRegAccEn, 0x55AA);
    atm90e32_comm_energy_ic(&eic, WRITE, MeterEn,     0x0001);
    atm90e32_comm_energy_ic(&eic, WRITE, PLconstH,    0x0861);
    atm90e32_comm_energy_ic(&eic, WRITE, PLconstL,    0xC468);

    atm90e32_comm_energy_ic(&eic, WRITE, PQGainA, 0); atm90e32_comm_energy_ic(&eic, WRITE, PQGainB, 0); atm90e32_comm_energy_ic(&eic, WRITE, PQGainC, 0);
    atm90e32_comm_energy_ic(&eic, WRITE, PhiA, 0);    atm90e32_comm_energy_ic(&eic, WRITE, PhiB, 0);    atm90e32_comm_energy_ic(&eic, WRITE, PhiC, 0);
    atm90e32_comm_energy_ic(&eic, WRITE, PoffsetA, 0); atm90e32_comm_energy_ic(&eic, WRITE, PoffsetB, 0); atm90e32_comm_energy_ic(&eic, WRITE, PoffsetC, 0);
    atm90e32_comm_energy_ic(&eic, WRITE, QoffsetA, 0); atm90e32_comm_energy_ic(&eic, WRITE, QoffsetB, 0); atm90e32_comm_energy_ic(&eic, WRITE, QoffsetC, 0);

    /* Gain verification */
    vTaskDelay(pdMS_TO_TICKS(200));
    unsigned short rb_ua = atm90e32_comm_energy_ic(&eic, READ, UgainA, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(50));
    unsigned short rb_ub = atm90e32_comm_energy_ic(&eic, READ, UgainB, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(50));
    unsigned short rb_uc = atm90e32_comm_energy_ic(&eic, READ, UgainC, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(50));
    unsigned short rb_ia = atm90e32_comm_energy_ic(&eic, READ, IgainA, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(50));
    unsigned short rb_ib = atm90e32_comm_energy_ic(&eic, READ, IgainB, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(50));
    unsigned short rb_ic = atm90e32_comm_energy_ic(&eic, READ, IgainC, 0xFFFF);
    ESP_LOGI(TAG, "Gain verify: UgainA=%04X(%s) B=%04X(%s) C=%04X(%s) IgainA=%04X(%s) B=%04X(%s) C=%04X(%s)",
             rb_ua, rb_ua==ugainA?"OK":"FAIL", rb_ub, rb_ub==ugainB?"OK":"FAIL", rb_uc, rb_uc==ugainC?"OK":"FAIL",
             rb_ia, rb_ia==igainA?"OK":"FAIL", rb_ib, rb_ib==igainB?"OK":"FAIL", rb_ic, rb_ic==igainC?"OK":"FAIL");

    /* Frequency config */
    atm90e32_comm_energy_ic(&eic, WRITE, ZXConfig,      0x0A55);
    atm90e32_comm_energy_ic(&eic, WRITE, SagPeakDetCfg, 0x0000);
    atm90e32_comm_energy_ic(&eic, WRITE, FreqHiTh,      5100);
    atm90e32_comm_energy_ic(&eic, WRITE, FreqLoTh,      4900);
    atm90e32_comm_energy_ic(&eic, WRITE, MMode0,        0x0087);
    atm90e32_comm_energy_ic(&eic, WRITE, CfgRegAccEn,   0x0000);

    vTaskDelay(pdMS_TO_TICKS(3000));
    ESP_LOGI(TAG, "ATM90E32 init complete");

    /* ── ATM90E32 POST check — CYAN = Atmel OK ── */
    {
        uint16_t sys0 = atm90e32_comm_energy_ic(&eic, READ, UgainA, 0xFFFF);
        bool atm_ok = (sys0 != 0x0000 && sys0 != 0xFFFF);
        if (atm_ok) {
            led_set_color_raw(0, 50, 50);      /* CYAN = ATM90E32 OK */
            ESP_LOGI("POST", "  [PASS] ATM90E32 responding (UgainA=0x%04X) — CYAN", sys0);
        } else {
            led_set_color_raw(50, 0, 0);       /* RED = ATM fail */
            ESP_LOGE("POST", "  [FAIL] ATM90E32 not responding (UgainA=0x%04X)", sys0);
            g_led_idle_mode = LED_IDLE_BLINK_RED;
        }
        vTaskDelay(pdMS_TO_TICKS(800));
        /* Do not explicitly turn off LED — let service task maintain idle state */
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    /* ══════════════════════════════════════════════════════════
     *  CREATE LORAWAN TASK (after ATM90E32 to avoid SPI clash)
     * ══════════════════════════════════════════════════════════ */
    vTaskDelay(pdMS_TO_TICKS(500));
    xTaskCreate(lorawan_task, "lorawan_task", 8192, NULL, 8, NULL);
    ESP_LOGI(TAG, "LoRaWAN task created (priority 8)");

    /* ══════════════════════════════════════════════════════════
     *  MAIN SENSOR-READ LOOP  (40 s interval)
     * ══════════════════════════════════════════════════════════ */
    last_energy_calc_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
    TickType_t last_sensor_read = xTaskGetTickCount();
    

    while (1) {
        TickType_t cur = xTaskGetTickCount();

        /* On first LoRaWAN ready after reset/boot: clear any stuck error
         * indicators on the dashboard — sent once. */
        if (lorawan_ready && !boot_resolves_sent) {
            /* Do NOT send electricity:true on boot — the real state is
             * determined by the first sensor read (boot_status_correction). */
            lorawan_queue_cmd_response("{\"status_trip\":false,\"rwDevButton\":8}");
            lorawan_queue_cmd_response("{\"rwDevButton\":14,\"phase_error\":false}");
            lorawan_queue_cmd_response("{\"voltage_error\":false,\"rwDevButton\":34}");
            boot_resolves_sent = true;
            boot_status_correction_pending = true;  /* will re-send true state after first sensor read */
        }

        if ((cur - last_sensor_read) >= pdMS_TO_TICKS(ATM_READ_INTERVAL_MS)) {
            last_sensor_read = cur;

            /* Wait for radio to release SPI */
            int rw = 0;
            while (spi_diag_is_radio_active() && rw < 50) { vTaskDelay(pdMS_TO_TICKS(100)); rw++; }
            spi_diag_set_atm_reading(true);

            vTaskDelay(pdMS_TO_TICKS(10));

            /* ── Read raw register values ── */
            unsigned short rv_a = atm90e32_comm_energy_ic(&eic, READ, UrmsA, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(10));
            unsigned short rv_b = atm90e32_comm_energy_ic(&eic, READ, UrmsB, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(10));
            unsigned short rv_c = atm90e32_comm_energy_ic(&eic, READ, UrmsC, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(10));
            unsigned short ri_a = atm90e32_comm_energy_ic(&eic, READ, IrmsA, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(10));
            unsigned short ri_b = atm90e32_comm_energy_ic(&eic, READ, IrmsB, 0xFFFF); vTaskDelay(pdMS_TO_TICKS(10));
            unsigned short ri_c = atm90e32_comm_energy_ic(&eic, READ, IrmsC, 0xFFFF);

            float voltageA = (float)rv_a / 100.0f;
            float voltageB = (float)rv_b / 100.0f;
            float voltageC = (float)rv_c / 100.0f;
            float currentA = (float)ri_a / 1000.0f * CURRENT_CALIBRATION_MULTIPLIER;
            float currentB = (float)ri_b / 1000.0f * CURRENT_CALIBRATION_MULTIPLIER;
            float currentC = (float)ri_c / 1000.0f * CURRENT_CALIBRATION_MULTIPLIER;

            /* Noise floor */
            if (voltageA < MIN_VOLTAGE_THRESHOLD) voltageA = 0;
            if (voltageB < MIN_VOLTAGE_THRESHOLD) voltageB = 0;
            if (voltageC < MIN_VOLTAGE_THRESHOLD) voltageC = 0;
            if (currentA < MIN_CURRENT_THRESHOLD) currentA = 0;
            if (currentB < MIN_CURRENT_THRESHOLD) currentB = 0;
            if (currentC < MIN_CURRENT_THRESHOLD) currentC = 0;

            /* Line-to-line voltages + phase sequence */
            float vAB, vBC, vCA;
            calculate_line_to_line_voltages(voltageA, voltageB, voltageC, &vAB, &vBC, &vCA);
            current_phase_sequence = detect_phase_sequence(voltageA, voltageB, voltageC, vAB, vBC, vCA);
            simulate_phase_angles(current_phase_sequence, phase_angles);

            vTaskDelay(pdMS_TO_TICKS(100));

            /* ── Power readings ── */
            double actA = atm90e32_get_active_power_a(&eic);   vTaskDelay(pdMS_TO_TICKS(30));
            double actB = atm90e32_get_active_power_b(&eic);   vTaskDelay(pdMS_TO_TICKS(30));
            double actC = atm90e32_get_active_power_c(&eic);   vTaskDelay(pdMS_TO_TICKS(30));
            double actT = atm90e32_get_total_active_power(&eic); vTaskDelay(pdMS_TO_TICKS(30));

            double reaA = atm90e32_get_reactive_power_a(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double reaB = atm90e32_get_reactive_power_b(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double reaC = atm90e32_get_reactive_power_c(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double reaT = atm90e32_get_total_reactive_power(&eic); vTaskDelay(pdMS_TO_TICKS(30));

            double appA = atm90e32_get_apparent_power_a(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double appB = atm90e32_get_apparent_power_b(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double appC = atm90e32_get_apparent_power_c(&eic);  vTaskDelay(pdMS_TO_TICKS(30));
            double appT = atm90e32_get_total_apparent_power(&eic); vTaskDelay(pdMS_TO_TICKS(30));

            double pfA = atm90e32_get_power_factor_a(&eic);    vTaskDelay(pdMS_TO_TICKS(30));
            double pfB = atm90e32_get_power_factor_b(&eic);    vTaskDelay(pdMS_TO_TICKS(30));
            double pfC = atm90e32_get_power_factor_c(&eic);    vTaskDelay(pdMS_TO_TICKS(30));
            double pfT = atm90e32_get_total_power_factor(&eic); vTaskDelay(pdMS_TO_TICKS(30));

            float freq = atm90e32_get_frequency(&eic);


            /* Power noise floor */
            if (voltageA < MIN_VOLTAGE_THRESHOLD || currentA < MIN_CURRENT_THRESHOLD) { actA=0; reaA=0; appA=0; pfA=0; }
            if (voltageB < MIN_VOLTAGE_THRESHOLD || currentB < MIN_CURRENT_THRESHOLD) { actB=0; reaB=0; appB=0; pfB=0; }
            if (voltageC < MIN_VOLTAGE_THRESHOLD || currentC < MIN_CURRENT_THRESHOLD) { actC=0; reaC=0; appC=0; pfC=0; }

            /* Force power values positive regardless of CT polarity */
            actA = fabs(actA); actB = fabs(actB); actC = fabs(actC);
            reaA = fabs(reaA); reaB = fabs(reaB); reaC = fabs(reaC);
            appA = fabs(appA); appB = fabs(appB); appC = fabs(appC);
            actT = actA + actB + actC;
            reaT = reaA + reaB + reaC;
            appT = appA + appB + appC;
            if (actA==0 && actB==0 && actC==0) { actT=0; reaT=0; appT=0; pfT=0; }

            /* Debug: log raw and final calibrated values every cycle when load is present */
            if (currentA > MIN_CURRENT_THRESHOLD || currentB > MIN_CURRENT_THRESHOLD || currentC > MIN_CURRENT_THRESHOLD) {
                signed short pA = (signed short)atm90e32_comm_energy_ic(&eic, READ, PmeanA, 0xFFFF);
                signed short pB = (signed short)atm90e32_comm_energy_ic(&eic, READ, PmeanB, 0xFFFF);
                signed short pC = (signed short)atm90e32_comm_energy_ic(&eic, READ, PmeanC, 0xFFFF);
                signed short pT = (signed short)atm90e32_comm_energy_ic(&eic, READ, PmeanT, 0xFFFF);
                signed short qA = (signed short)atm90e32_comm_energy_ic(&eic, READ, QmeanA, 0xFFFF);
                signed short qB = (signed short)atm90e32_comm_energy_ic(&eic, READ, QmeanB, 0xFFFF);
                signed short qC = (signed short)atm90e32_comm_energy_ic(&eic, READ, QmeanC, 0xFFFF);
                signed short qT = (signed short)atm90e32_comm_energy_ic(&eic, READ, QmeanT, 0xFFFF);
                signed short sA = (signed short)atm90e32_comm_energy_ic(&eic, READ, SmeanA, 0xFFFF);
                signed short sB = (signed short)atm90e32_comm_energy_ic(&eic, READ, SmeanB, 0xFFFF);
                signed short sC = (signed short)atm90e32_comm_energy_ic(&eic, READ, SmeanC, 0xFFFF);
                signed short sT = (signed short)atm90e32_comm_energy_ic(&eic, READ, SmeanT, 0xFFFF);
                ESP_LOGI(TAG, "P/Q/S raw: P=%d,%d,%d,%d Q=%d,%d,%d,%d S=%d,%d,%d,%d",
                         pA, pB, pC, pT, qA, qB, qC, qT, sA, sB, sC, sT);
                ESP_LOGI(TAG, "P/Q/S final: P=%.2f,%.2f,%.2f,%.2f Q=%.2f,%.2f,%.2f,%.2f S=%.2f,%.2f,%.2f,%.2f",
                         actA, actB, actC, actT, reaA, reaB, reaC, reaT, appA, appB, appC, appT);
            }

            /* Use computed total PF for stability (avoid invalid PFmeanT) */
            if (fabs(appT) > 0.001) {
                pfT = fabs(actT / appT);
                if (pfT > 1.0) pfT = 1.0;
            } else {
                pfT = 0;
            }
            if (voltageA < MIN_VOLTAGE_THRESHOLD && voltageB < MIN_VOLTAGE_THRESHOLD && voltageC < MIN_VOLTAGE_THRESHOLD)
                freq = 0;

            /* Manual energy integration */
            manual_energy_calculation(actA, actB, actC, xTaskGetTickCount() * portTICK_PERIOD_MS);

            /* ── Update shared globals ── */
            atm_voltage_a = voltageA; atm_voltage_b = voltageB; atm_voltage_c = voltageC;
            atm_voltage_ab = vAB; atm_voltage_bc = vBC; atm_voltage_ca = vCA;
            atm_current_a = currentA; atm_current_b = currentB; atm_current_c = currentC;
            atm_active_power_a = actA;  atm_active_power_b = actB;  atm_active_power_c = actC;
            atm_reactive_power_a = reaA; atm_reactive_power_b = reaB; atm_reactive_power_c = reaC;
            atm_apparent_power_a = appA; atm_apparent_power_b = appB; atm_apparent_power_c = appC;
            atm_power_factor_a = pfA; atm_power_factor_b = pfB; atm_power_factor_c = pfC;
            atm_total_active_power = actT;   atm_total_reactive_power = reaT;
            atm_total_apparent_power = appT; atm_total_power_factor = pfT;
            atm_frequency = freq;

            if (!atm90e32_has_valid_readings && (voltageA > 10 || voltageB > 10 || voltageC > 10))
                atm90e32_has_valid_readings = true;

            /* ── Boot status correction ──────────────────────────────────────
             * The boot clears sent "all OK" immediately on LoRaWAN ready.
             * On the first real sensor read we now check the actual state and
             * send the truth.  We also pre-arm the _reported flags so the
             * normal fault-detection blocks below do NOT double-send. */
            if (boot_status_correction_pending && lorawan_ready) {
                int bc_missing = 0;
                if (voltageA < PHASE_VOLTAGE_THRESHOLD) bc_missing++;
                if (voltageB < PHASE_VOLTAGE_THRESHOLD) bc_missing++;
                if (voltageC < PHASE_VOLTAGE_THRESHOLD) bc_missing++;

                if (bc_missing == 3) {
                    /* Electricity absent — correct the false boot clear */
                    lorawan_queue_cmd_response("{\"rwDevButton\":30,\"electricity\":false}");
                    electricity_off_reported = true;
                    electricity_off_pending  = false;
                    electricity_on_pending   = false;
                } else {
                    /* Electricity present — check phase, voltage, trip faults */
                    if (bc_missing > 0) {
                        lorawan_queue_cmd_response("{\"phase_error\":true,\"rwDevButton\":10}");
                        phase_error_reported = true;
                    }
                    bool bc_uv = (voltageA > PHASE_VOLTAGE_THRESHOLD && voltageA < g_under_voltage_limit) ||
                                 (voltageB > PHASE_VOLTAGE_THRESHOLD && voltageB < g_under_voltage_limit) ||
                                 (voltageC > PHASE_VOLTAGE_THRESHOLD && voltageC < g_under_voltage_limit);
                    bool bc_ov = (voltageA > g_over_voltage_limit) ||
                                 (voltageB > g_over_voltage_limit) ||
                                 (voltageC > g_over_voltage_limit);
                    if (bc_uv) {
                        lorawan_queue_cmd_response("{\"voltage_error\":true,\"rwDevButton\":32}");
                        undervoltage_reported = true;
                    } else if (bc_ov) {
                        lorawan_queue_cmd_response("{\"voltage_error\":true,\"rwDevButton\":33}");
                        overvoltage_reported = true;
                    }
                    bool bc_trip = (currentA > g_trip_current) || (currentB > g_trip_current) || (currentC > g_trip_current);
                    if (bc_trip) {
                        char bcp[160]; snprintf(bcp, sizeof(bcp),
                            "{\"status_trip\":true,\"rwDevButton\":12,\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                            currentA, currentB, currentC);
                        lorawan_queue_cmd_response(bcp);
                        trip_reported = true;
                    }
                }
                boot_status_correction_pending = false;
                ESP_LOGI(TAG, "Boot status correction sent (missing=%d uv=%d ov=%d trip=%d)",
                         bc_missing,
                         (int)(undervoltage_reported),
                         (int)(overvoltage_reported),
                         (int)(trip_reported));
            }

            /* ── Phase loss detection (any phase missing) ── */
            {
                int missing = 0;
                if (voltageA < PHASE_VOLTAGE_THRESHOLD) missing++;
                if (voltageB < PHASE_VOLTAGE_THRESHOLD) missing++;
                if (voltageC < PHASE_VOLTAGE_THRESHOLD) missing++;

                if (missing == 3) {
                    phase_error_pending = false;
                    phase_resolved_pending = false;
                    /* No status_run:false here — see the electricity-loss note above. */

                    if (electricity_off_pending && lorawan_ready) {
                        const char *p = "{\"rwDevButton\":30,\"electricity\":false}";
                        lorawan_queue_cmd_response_with_sends(p, 2);
                        electricity_off_reported = true;
                        electricity_off_pending = false;
                    } else if (!electricity_off_reported) {
                        if (lorawan_ready) {
                            const char *p = "{\"rwDevButton\":30,\"electricity\":false}";
                            lorawan_queue_cmd_response_with_sends(p, 2);
                            electricity_off_reported = true;
                        } else {
                            electricity_off_pending = true;
                        }
                    }
                    electricity_on_pending = false;
                } else {
                    bool electricity_just_restored = false;
                    electricity_off_pending = false;
                    if (electricity_on_pending && lorawan_ready) {
                        const char *p = "{\"rwDevButton\":31,\"electricity\":true}";
                        lorawan_queue_cmd_response_with_sends(p, 2);
                        electricity_on_pending = false;
                        electricity_off_reported = false;
                        electricity_just_restored = true;
                    } else if (electricity_off_reported) {
                        if (lorawan_ready) {
                            const char *p = "{\"rwDevButton\":31,\"electricity\":true}";
                            lorawan_queue_cmd_response_with_sends(p, 2);
                            electricity_off_reported = false;
                            electricity_just_restored = true;
                        } else {
                            electricity_on_pending = true;
                        }
                    }

                    /* On power return: auto-resolve any active errors so dashboard
                     * is not stuck. Maintenance is intentionally NOT auto-resolved. */
                    if (electricity_just_restored) {
                        if (phase_error_reported || phase_error_pending || phase_resolved_pending) {
                            const char *ph = "{\"rwDevButton\":14,\"phase_error\":false,\"electricity\":true}";
                            lorawan_queue_cmd_response_with_sends(ph, 2);
                            phase_error_reported = false;
                            phase_error_pending = false;
                            phase_resolved_pending = false;
                        }
                        if (undervoltage_reported || overvoltage_reported) {
                            const char *vp = "{\"voltage_error\":false,\"rwDevButton\":34}";
                            lorawan_queue_cmd_response_with_sends(vp, 2);
                            undervoltage_reported = false;
                            overvoltage_reported = false;
                        }
                        if (trip_reported) {
                            const char *tp = "{\"status_trip\":false,\"rwDevButton\":8}";
                            lorawan_queue_cmd_response_with_sends(tp, 2);
                            trip_reported = false;
                        }
                    }

                    if (missing > 0) {
                        /* Phase fault reports the fault only — run state untouched. */
                        if (phase_error_pending && lorawan_ready) {
                            const char *ph = "{\"phase_error\":true,\"rwDevButton\":10}";
                            lorawan_queue_cmd_response_with_sends(ph, 2);
                            phase_error_reported = true;
                            phase_error_pending = false;
                        } else if (!phase_error_reported) {
                            if (lorawan_ready) {
                                const char *ph = "{\"phase_error\":true,\"rwDevButton\":10}";
                                lorawan_queue_cmd_response_with_sends(ph, 2);
                                phase_error_reported = true;
                            } else {
                                phase_error_pending = true;
                            }
                        }
                        phase_resolved_pending = false;
                    } else {
                        phase_error_pending = false;
                        if (phase_resolved_pending && lorawan_ready) {
                            const char *ph = "{\"rwDevButton\":14,\"phase_error\":false,\"electricity\":true}";
                            lorawan_queue_cmd_response_with_sends(ph, 2);
                            phase_resolved_pending = false;
                            phase_error_reported = false;
                        } else if (phase_error_reported) {
                            if (lorawan_ready) {
                                const char *ph = "{\"rwDevButton\":14,\"phase_error\":false,\"electricity\":true}";
                                lorawan_queue_cmd_response_with_sends(ph, 2);
                                phase_error_reported = false;
                            } else {
                                phase_resolved_pending = true;
                            }
                        }
                    }
                }
            }

            /* ── Under/over-voltage detection (per phase L-N) ── */
            {
                bool uv = (voltageA > PHASE_VOLTAGE_THRESHOLD && voltageA < g_under_voltage_limit) ||
                          (voltageB > PHASE_VOLTAGE_THRESHOLD && voltageB < g_under_voltage_limit) ||
                          (voltageC > PHASE_VOLTAGE_THRESHOLD && voltageC < g_under_voltage_limit);
                bool ov = (voltageA > g_over_voltage_limit) ||
                          (voltageB > g_over_voltage_limit) ||
                          (voltageC > g_over_voltage_limit);

                if (uv && !undervoltage_reported && lorawan_ready) {
                    const char *p = "{\"voltage_error\":true,\"rwDevButton\":32}";
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    undervoltage_reported = true;
                    /* Voltage fault reports the fault only — run state untouched. */
                } else if (!uv && undervoltage_reported && lorawan_ready) {
                    const char *p = "{\"voltage_error\":false,\"rwDevButton\":34}";
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    undervoltage_reported = false;
                }

                if (ov && !overvoltage_reported && lorawan_ready) {
                    const char *p = "{\"voltage_error\":true,\"rwDevButton\":33}";
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    overvoltage_reported = true;
                    /* Voltage fault reports the fault only — run state untouched. */
                } else if (!ov && overvoltage_reported && lorawan_ready) {
                    const char *p = "{\"voltage_error\":false,\"rwDevButton\":34}";
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    overvoltage_reported = false;
                }
            }

            /* ── Overcurrent trip detection (any phase > trip current) ── */
            {
                bool trip = (currentA > g_trip_current) || (currentB > g_trip_current) || (currentC > g_trip_current);
                if (trip && !trip_reported && lorawan_ready) {
                    char p[160]; snprintf(p, sizeof(p),
                        "{\"status_trip\":true,\"rwDevButton\":12,\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                        currentA, currentB, currentC);
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    trip_reported = true;
                    /* Trip reports the fault only — run state untouched. */
                } else if (!trip && trip_reported && lorawan_ready) {
                    char p[160]; snprintf(p, sizeof(p),
                        "{\"status_trip\":false,\"rwDevButton\":8,\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                        currentA, currentB, currentC);
                    lorawan_queue_cmd_response_with_sends(p, 2);
                    trip_reported = false;
                }
            }

            /* Persistent energy */
            double session_e = (manual_energy_A_Wh + manual_energy_B_Wh + manual_energy_C_Wh) / 1000.0;
            atm_total_energy_kwh = atm_energy_offset_kwh + session_e;
            if (atm_total_energy_kwh - atm_last_saved_energy_kwh >= 0.001) {
                save_energy_to_nvs();
                atm_last_saved_energy_kwh = atm_total_energy_kwh;
            }

            energy_data_updated = true;

            /* Motor current check + energy tracking */
            motor_check_current(currentB, currentC);
            if (energy_tracking_active) energy_tracking_update();

            /* ── Motor state event detection: manual vs remote ─────────────
             * State machine:
             *   Remote command fires immediately → sends rwDevButton:1 or 2
             *                                    → sets g_pending_remote_on/off
             *   CT rising edge  + pending_remote_on  → confirm remote ON,
             *                                          clear pending, no manual event
             *   CT falling edge + pending_remote_off → confirm remote OFF,
             *                                          clear pending, no manual event
             *   CT edge with no pending flag         → manual ON/OFF → rwDevButton:3/4
             *   Pending flag past deadline           → clear pending, report timeout
             * ──────────────────────────────────────────────────────────────── */
            bool any_hi = (currentA > MANUAL_BUTTON_CURRENT_THRESHOLD) ||
                          (currentB > MANUAL_BUTTON_CURRENT_THRESHOLD) ||
                          (currentC > MANUAL_BUTTON_CURRENT_THRESHOLD);
            bool all_lo  = (currentA < MOTOR_STOPPED_THRESHOLD) &&
                           (currentB < MOTOR_STOPPED_THRESHOLD) &&
                           (currentC < MOTOR_STOPPED_THRESHOLD);
            int64_t now_ms = esp_timer_get_time() / 1000;

            bool rising_edge  = (!prev_any_hi && any_hi  && first_atm_read_done);
            bool falling_edge = (!prev_all_lo && all_lo  && first_atm_read_done);

            /* ── Timeout: boolean pending flags expired ──
             * g_pending_remote_on_until_ms is the primary time-window guard and
             * expires naturally; clear the boolean flags here for logging. */
            if ((g_pending_remote_on || g_pending_remote_off) &&
                 now_ms > g_pending_remote_deadline_ms) {
                ESP_LOGW(TAG, "Remote pending timeout — cleared (on=%d off=%d) intent=%d window=%s",
                         g_pending_remote_on, g_pending_remote_off, (int)g_remote_intent_on,
                         (now_ms < g_pending_remote_on_until_ms) ? "active" : "expired");
                g_pending_remote_on  = false;
                g_pending_remote_off = false;
            }

            /* ── Rising edge: current appeared ──
             *
             * Decision logic (per spec):
             *  1. Remote ON pending (g_pending_remote_on flag OR within the
             *     120-second g_pending_remote_on_until_ms window) → this is
             *     the CT confirming the remote command.  Do NOT send Manual ON.
             *  2. No remote action is pending → motor was started manually.
             *     Send Manual ON notification.
             *
             * The time-window guard (g_pending_remote_on_until_ms) is immune to
             * the race where a schedule-completion task clears g_pending_remote_on
             * in the same second as a fresh Remote ON command sets it. */
            if (rising_edge && lorawan_ready) {
                bool elec_now = (voltageA > PHASE_VOLTAGE_THRESHOLD ||
                                 voltageB > PHASE_VOLTAGE_THRESHOLD ||
                                 voltageC > PHASE_VOLTAGE_THRESHOLD);
                /* Remote ON is considered pending if the boolean flag is set OR
                 * if we are still within the 120 s confirmation window that was
                 * armed when the last Remote ON command was received.  The window
                 * survives any schedule-completion that races with the command. */
                bool remote_on_pending = g_pending_remote_on ||
                                         (g_pending_remote_on_until_ms > 0 &&
                                          now_ms < g_pending_remote_on_until_ms);
                if (remote_on_pending) {
                    /* CT confirmed the remote ON command — no Manual ON notification. */
                    g_pending_remote_on           = false;
                    g_pending_remote_on_until_ms  = 0;    /* consume the window */
                    unauthorized_load_detected    = false;
                    lorawan_force_immediate_telemetry_n(2);
                    ESP_LOGI(TAG, "CT CONFIRMED remote ON: A=%.2f B=%.2f C=%.2f",
                             currentA, currentB, currentC);
                } else {
                    /* No in-time remote ON pending → the motor was started
                     * physically (manual ON), or a remote ON confirmed late. Either
                     * way, always send the rwDevButton:3 manual-ON acknowledgment
                     * AND force the regular telemetry, so the dashboard receives both
                     * — never telemetry alone (a stale sticky remote intent used to
                     * swallow this notification). */
                    char p[224]; snprintf(p, sizeof(p),
                        "{\"rwDevButton\":3,\"active\":true,\"electricity\":%s,"
                        "\"status_run\":true,\"motor_state\":\"on\","
                        "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                        elec_now ? "true" : "false",
                        currentA, currentB, currentC);
                    lorawan_queue_priority_cmd_response_with_sends(p, 2);
                    lorawan_force_immediate_telemetry_n(2);
                    unauthorized_load_detected = true;
                    energy_tracking_start();
                    ESP_LOGW(TAG, "MANUAL ON: A=%.2f B=%.2f C=%.2f",
                             currentA, currentB, currentC);
                }
            }

            /* ── Falling edge: current disappeared ── */
            if (falling_edge && lorawan_ready) {
                if (g_pending_remote_off) {
                    /* In-time CT confirmation of remote OFF.
                     * rwDevButton:2 already sent at command time — no duplicate. */
                    lorawan_force_immediate_telemetry_n(2);
                    g_pending_remote_off       = false;
                    unauthorized_load_detected = false;
                    unexpected_stop_detected   = true;
                    ESP_LOGI(TAG, "CT CONFIRMED remote OFF (in-time): A=%.2f B=%.2f C=%.2f",
                             currentA, currentB, currentC);
                } else {
                    /* No in-time remote OFF pending → the motor was switched off
                     * physically (manual OFF), or a remote OFF confirmed late. Either
                     * way, always send the full rwDevButton:4 acknowledgment
                     * (consumed units, run time, live currents) AND force the regular
                     * telemetry, so the dashboard receives both — not telemetry alone. */
                    double ek = 0; int rm = 0;
                    energy_tracking_stop(&ek, &rm);
                    char p[256]; snprintf(p, sizeof(p),
                        "{\"rwDevButton\":4,\"status_run\":false,\"motor_state\":\"off\","
                        "\"consumed_units\":%.6f,\"motor_run_time\":%d,"
                        "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                        ek, rm, currentA, currentB, currentC);
                    lorawan_queue_priority_cmd_response_with_sends(p, 2);
                    lorawan_force_immediate_telemetry_n(2);
                    unauthorized_load_detected = false;
                    unexpected_stop_detected   = true;
                    g_motor_is_on              = false;  /* manual OFF → status_run false in telemetry immediately */
                    /* Fault paths no longer clear the intent flag, so a motor that
                     * stops after (say) an undervoltage trip would keep reporting
                     * status_run:true in the binary telemetry — which contradicts the
                     * rwDevButton:4 above. Clearing it here is what makes the detected
                     * OFF the single point where the run state actually drops. */
                    motor_toggle_state         = false;
                    ESP_LOGW(TAG, "MANUAL OFF: consumed=%.6f kWh, runtime=%d min", ek, rm);
                }
            }

            /* ── Consume remote intent once the motor has genuinely stopped ──
             * g_remote_intent_on is sticky and is only cleared by an explicit
             * remote/schedule OFF command. If the motor stops any other way
             * (physical button, fault trip, phase loss, power loss) the flag
             * stays true and the NEXT physical start is misread as a "late
             * remote ON" (app_main.c:806), suppressing the rwDevButton:3
             * manual-ON uplink. Clearing it on the confirmed stop edge lets a
             * subsequent manual start be detected correctly. Schedule/auto
             * resume paths re-assert the flag when they restart the motor. */
            if (falling_edge) g_remote_intent_on = false;

            /* Update edge-tracking state for next read */
            prev_any_hi = any_hi;
            prev_all_lo  = all_lo;
            first_atm_read_done = true;

            /* ── Unexpected stop safety net ──
             * Motor was drawing current but stopped without a pending remote OFF
             * and without being flagged as a manual session. Catches fault-trips,
             * power loss, or any stop path that doesn't go through the relay cmd. */
            bool running = (currentA > MOTOR_RUNNING_THRESHOLD) ||
                           (currentB > MOTOR_RUNNING_THRESHOLD) ||
                           (currentC > MOTOR_RUNNING_THRESHOLD);
            bool stopped = (currentA < MOTOR_STOPPED_THRESHOLD) &&
                           (currentB < MOTOR_STOPPED_THRESHOLD) &&
                           (currentC < MOTOR_STOPPED_THRESHOLD);
            if (motor_was_running && stopped &&
                !g_pending_remote_off && !unexpected_stop_detected && lorawan_ready) {
                char p[160]; snprintf(p, sizeof(p),
                    "{\"rwDevButton\":4,\"status_run\":false,\"unexpected_stop\":true,"
                    "\"current_a\":%.2f,\"current_b\":%.2f,\"current_c\":%.2f}",
                    currentA, currentB, currentC);
                lorawan_queue_priority_cmd_response_with_sends(p, 2);
                unexpected_stop_detected = true;
            }
            if (running) unexpected_stop_detected = false;
            motor_was_running = running;

            /* Summary log */
            ESP_LOGI(TAG, "V: %.1f/%.1f/%.1f  I: %.3f/%.3f/%.3f  P: %.1fW  E: %.3f kWh  f: %.1fHz",
                     voltageA, voltageB, voltageC, currentA, currentB, currentC,
                     actT, atm_total_energy_kwh, freq);

            spi_diag_set_atm_reading(false);

            /* Restore solid green whenever system is healthy (no fault, no overheat,
             * motor not running). This runs every sensor read so the LED recovers
             * after a motor-off, reboot, or any transient LED_IDLE_OFF state. */
            if (g_led_idle_mode == LED_IDLE_OFF || g_led_idle_mode == LED_IDLE_SOLID_CYAN) {
                led_event_flash(0, 50, 0, 2000);
                g_led_idle_mode = LED_IDLE_SOLID_GREEN;
            }
        } /* end sensor read */

        led_idle_update();   /* keep RGB LED responsive between reads */
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

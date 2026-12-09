idf_component_register(
    SRCS
        "app_main.c"
        "led/led.c"
        "relay/relay.c"
        "motor/motor.c"
        "rtc/rtc.c"
        "energy/energy.c"
        "power_quality/power_quality.c"
        "telemetry/telemetry.c"
        "lorawan/lorawan.c"
        "atm90e32/ATM90E32.c"
        "drivers/spi_diag.c"
        "drivers/ds18b20.c"
    INCLUDE_DIRS
        "."
        "led"
        "relay"
        "motor"
        "rtc"
        "energy"
        "power_quality"
        "telemetry"
        "lorawan"
        "atm90e32"
        "drivers"
    REQUIRES
        esp_driver_gpio
        esp_driver_spi
        esp_driver_i2c
        esp_driver_uart
        led_strip
        # LoRaWAN components
        LoRaMac-node
        lorawan_esp32
        # Other requirements
        # esp_wifi
        esp_netif
        nvs_flash
        cjson
        mqtt
        esp_timer
        esp_event
        mbedtls
        esp_psram
        # esp_eth
)
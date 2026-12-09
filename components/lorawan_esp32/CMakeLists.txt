idf_component_register(
    SRCS
        "board.c"
        "sx1262-board.c"
        "rtc-board.c"
        "timer-board.c"
        "delay-board.c"
    INCLUDE_DIRS
        "."
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/boards"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/mac"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/mac/region"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/radio"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/radio/sx126x"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/system"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/peripherals"
        "${CMAKE_CURRENT_LIST_DIR}/../LoRaMac-node/src/peripherals/soft-se"
    REQUIRES
        esp_driver_gpio
        esp_driver_spi
        esp_driver_gptimer
        esp_timer
        freertos
        spi_flash
        nvs_flash
        led_strip
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    # Enable AS923 region (change to REGION_US915 if needed)
    REGION_AS923
    # Soft-SE (software secure element, no hardware crypto chip)
    SOFT_SE
    # Context management
    CONTEXT_MANAGEMENT_ENABLED
)

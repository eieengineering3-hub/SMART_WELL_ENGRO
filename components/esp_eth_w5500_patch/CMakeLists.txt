# Patch for W5500 driver to accept chip version 0x08
# This overrides the version check in the ESP-IDF W5500 driver

idf_component_register(
    SRCS "w5500_version_patch.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_eth
)

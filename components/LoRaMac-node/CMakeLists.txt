##
## ESP-IDF component wrapper for LoRaMac-node
## Based on Semtech LoRaMac-node official stack
##

idf_component_register(
    SRCS 
        "src/mac/LoRaMac.c"
        "src/mac/LoRaMacAdr.c"
        "src/mac/LoRaMacClassB.c"
        "src/mac/LoRaMacCommands.c"
        "src/mac/LoRaMacConfirmQueue.c"
        "src/mac/LoRaMacCrypto.c"
        "src/mac/LoRaMacParser.c"
        "src/mac/LoRaMacSerializer.c"
        "src/mac/region/Region.c"
        "src/mac/region/RegionAS923.c"
        "src/mac/region/RegionAU915.c"
        "src/mac/region/RegionBaseUS.c"
        "src/mac/region/RegionCN470.c"
        "src/mac/region/RegionCN470A20.c"
        "src/mac/region/RegionCN470A26.c"
        "src/mac/region/RegionCN470B20.c"
        "src/mac/region/RegionCN470B26.c"
        "src/mac/region/RegionCN779.c"
        "src/mac/region/RegionCommon.c"
        "src/mac/region/RegionEU433.c"
        "src/mac/region/RegionEU868.c"
        "src/mac/region/RegionIN865.c"
        "src/mac/region/RegionKR920.c"
        "src/mac/region/RegionRU864.c"
        "src/mac/region/RegionUS915.c"
        "src/radio/sx126x/radio.c"
        "src/radio/sx126x/sx126x.c"
        "src/system/nvmm.c"
        "src/system/systime.c"
        # NOTE: timer.c is EXCLUDED - using timer-board.c from lorawan_esp32 component instead
        "src/boards/mcu/utilities.c"
        "src/peripherals/soft-se/aes.c"
        "src/peripherals/soft-se/cmac.c"
        "src/peripherals/soft-se/soft-se.c"
        "src/peripherals/soft-se/soft-se-hal.c"
        "src/apps/LoRaMac/common/LmHandler/packages/LmhpClockSync.c"
        "src/apps/LoRaMac/common/LmHandler/packages/LmhpRemoteMcastSetup.c"
        "src/apps/LoRaMac/common/LmHandler/packages/LmhpFragmentation.c"
        "src/apps/LoRaMac/common/LmHandler/packages/FragDecoder.c"
    INCLUDE_DIRS 
        "src"
        "src/mac"
        "src/mac/region"
        "src/radio"
        "src/radio/sx126x"
        "src/system"
        "src/boards"
        "src/peripherals/soft-se"
        "src/apps/LoRaMac/common/LmHandler"
        "src/apps/LoRaMac/common/LmHandler/packages"
    REQUIRES mbedtls lorawan_esp32
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    REGION_AS923
    REGION_AU915
    REGION_CN470
    REGION_CN779
    REGION_EU433
    REGION_EU868
    REGION_IN865
    REGION_KR920
    REGION_RU864
    REGION_US915
    SOFT_SE
    CONTEXT_MANAGEMENT_ENABLED
)

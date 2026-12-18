/*!
 * \file      board.c
 * \brief     Board support for ESP32-S3 with ESP-IDF
 */
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "board.h"
#include "board-config.h"
#include "rtc-board.h"
#include "timer.h"
#include "sx126x-board.h"

/*!
 * Unique Devices IDs register set ( STM32 )
 */
#define ID1                                 ( 0x1FF0F420 )
#define ID2                                 ( 0x1FF0F424 )
#define ID3                                 ( 0x1FF0F428 )

static portMUX_TYPE critical_mux = portMUX_INITIALIZER_UNLOCKED;

void BoardCriticalSectionBegin( uint32_t *mask )
{
    (void)mask; // Not used in ESP32
    portENTER_CRITICAL(&critical_mux);
}

void BoardCriticalSectionEnd( uint32_t *mask )
{
    (void)mask; // Not used in ESP32  
    portEXIT_CRITICAL(&critical_mux);
}

void BoardInitPeriph( void )
{
    // GPIO for LED
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(LED_GPIO, 0);
}

void BoardInitMcu( void )
{
    // NVS is initialised once by app_main (nvs_secure_storage_init) before the
    // LoRaWAN task starts. Do not call nvs_flash_init() here: with NVS
    // encryption it would burn the HMAC eFuse key while a migration is deferred.

    // Initialize board peripherals
    BoardInitPeriph();
    
    // Initialize RTC
    RtcInit();
    
    // Initialize Radio
    SX126xIoInit();
}

void BoardResetMcu( void )
{
    esp_restart();
}

void BoardDeInitMcu( void )
{
    SX126xIoDeInit();
}

uint32_t BoardGetRandomSeed( void )
{
    return esp_random();
}

void BoardGetUniqueId( uint8_t *id )
{
    // Use ESP32 MAC address as unique ID
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);
    
    // Expand 6-byte MAC to 8-byte ID
    id[0] = mac[0];
    id[1] = mac[1];
    id[2] = mac[2];
    id[3] = 0xFF;
    id[4] = 0xFE;
    id[5] = mac[3];
    id[6] = mac[4];
    id[7] = mac[5];
}

uint8_t BoardGetBatteryLevel( void )
{
    // No battery monitoring, return full
    return 254; // 254 = external power
}

static bool McuInitialized = false;

void BoardInit( void )
{
    if( McuInitialized == false )
    {
        BoardInitMcu();
        McuInitialized = true;
    }
}

/*!
 * \file      delay-board.c
 * \brief     Delay implementation for ESP32
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"

void DelayMsMcu( uint32_t ms )
{
    if (ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

void DelayMs( uint32_t ms )
{
    DelayMsMcu(ms);
}

void Delay( float s )
{
    DelayMs((uint32_t)(s * 1000.0f));
}

/*!
 * \file      rtc-board.c
 * \brief     RTC implementation for ESP32
 */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rtc-board.h"

// RTC time reference (microseconds since boot)
static uint64_t RtcTimeReference = 0;

void RtcInit( void )
{
    RtcTimeReference = esp_timer_get_time();
}

uint32_t RtcGetTimerValue( void )
{
    return (uint32_t)((esp_timer_get_time() - RtcTimeReference) / 1000);
}

uint32_t RtcGetTimerElapsedTime( void )
{
    return (uint32_t)((esp_timer_get_time() - RtcTimeReference) / 1000);
}

uint32_t RtcGetMinimumTimeout( void )
{
    return 1; // 1 ms
}

uint32_t RtcMs2Tick( uint32_t milliseconds )
{
    return milliseconds;
}

uint32_t RtcTick2Ms( uint32_t tick )
{
    return tick;
}

void RtcDelayMs( uint32_t milliseconds )
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

void RtcSetAlarm( uint32_t timeout )
{
    // Handled by timer-board.c
}

uint32_t RtcGetCalendarTime( uint16_t *milliseconds )
{
    uint64_t now_us = esp_timer_get_time();
    if (milliseconds != NULL) {
        *milliseconds = (uint16_t)((now_us / 1000) % 1000);
    }
    return (uint32_t)(now_us / 1000000);
}

void RtcBkupWrite( uint32_t data0, uint32_t data1 )
{
    // Not implemented - would use NVS for persistence
}

void RtcBkupRead( uint32_t *data0, uint32_t *data1 )
{
    *data0 = 0;
    *data1 = 0;
}

void RtcProcess( void )
{
    // Not needed for ESP32
}

TimerTime_t RtcTempCompensation( TimerTime_t period, float temperature )
{
    return period; // No compensation
}

uint32_t RtcSetTimerContext( void )
{
    RtcTimeReference = esp_timer_get_time();
    return (uint32_t)(RtcTimeReference / 1000);
}

void RtcStopAlarm( void )
{
    // Alarm stop is handled by timer-board.c
}

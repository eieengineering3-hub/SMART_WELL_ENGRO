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

/* SysTimeSet() stores the offset between network time and the calendar
 * counter (seconds since boot) here, and SysTimeGet() adds it back. Without
 * it SysTime is only the uptime, so DeviceTimeAns, TS003 clock sync and the
 * TS004 session start time have no effect. The offset is kept in RAM because
 * the calendar counter restarts at every boot; it is set again by the next
 * time sync. */
static uint32_t RtcBkupSeconds = 0;
static uint32_t RtcBkupSubSeconds = 0;
static portMUX_TYPE RtcBkupLock = portMUX_INITIALIZER_UNLOCKED;

void RtcBkupWrite( uint32_t data0, uint32_t data1 )
{
    taskENTER_CRITICAL( &RtcBkupLock );
    RtcBkupSeconds = data0;
    RtcBkupSubSeconds = data1;
    taskEXIT_CRITICAL( &RtcBkupLock );
}

void RtcBkupRead( uint32_t *data0, uint32_t *data1 )
{
    taskENTER_CRITICAL( &RtcBkupLock );
    *data0 = RtcBkupSeconds;
    *data1 = RtcBkupSubSeconds;
    taskEXIT_CRITICAL( &RtcBkupLock );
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

/*!
 * \file      timer-board.c
 * \brief     Timer implementation for ESP32
 */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "timer.h"
#include "rtc-board.h"
#include "esp_log.h"

static const char *TAG = "TIMER_BOARD";

// Timer tracking structure
typedef struct {
    esp_timer_handle_t handle;
    TimerEvent_t *timer_obj;
} TimerEntry_t;

// ESP timer handle storage
static TimerEntry_t timer_entries[16] = {0};
static uint8_t timer_entry_count = 0;

static void timer_callback(void *arg)
{
    TimerEvent_t *cur = (TimerEvent_t *)arg;
    ESP_LOGI(TAG, ">>> Timer fired! Calling MAC callback <<<");
    if (cur != NULL && cur->Callback != NULL) {
        // Call with the MAC layer's context, NOT our internal index
        cur->Callback(cur->Context);
    } else {
        ESP_LOGW(TAG, "Timer callback is NULL!");
    }
}

void TimerInit( TimerEvent_t *obj, void ( *callback )( void *context ) )
{
    obj->Timestamp = 0;
    obj->ReloadValue = 0;
    obj->IsStarted = false;
    obj->IsNext2Expire = false;
    obj->Callback = callback;
    obj->Context = NULL;  // MAC layer will set this
    obj->Next = NULL;

    // Create ESP timer
    esp_timer_create_args_t timer_args = {
        .callback = timer_callback,
        .arg = obj,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "lora_timer"
    };
    
    if (timer_entry_count < 16) {
        esp_err_t err = esp_timer_create(&timer_args, &timer_entries[timer_entry_count].handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to create timer: %s", esp_err_to_name(err));
            return;
        }
        timer_entries[timer_entry_count].timer_obj = obj;
        timer_entry_count++;
        ESP_LOGI(TAG, ">>> TimerInit: created timer #%d, callback=%p <<<", timer_entry_count - 1, callback);
    } else {
        ESP_LOGE(TAG, "Too many timers! Max 16.");
    }
}

void TimerSetContext( TimerEvent_t *obj, void* context )
{
    // MAC layer sets its own context here - don't interfere!
    obj->Context = context;
}

void TimerStart( TimerEvent_t *obj )
{
    obj->Timestamp = RtcGetTimerValue();
    obj->IsStarted = true;
    
    // Find timer handle for this object
    esp_timer_handle_t handle = NULL;
    int found_idx = -1;
    for (int i = 0; i < timer_entry_count; i++) {
        if (timer_entries[i].timer_obj == obj) {
            handle = timer_entries[i].handle;
            found_idx = i;
            break;
        }
    }
    
    if (handle == NULL) {
        ESP_LOGE(TAG, "TimerStart: No handle found for obj=%p! (searched %d entries)", obj, timer_entry_count);
        return;
    }
    
    ESP_LOGI(TAG, ">>> TimerStart: %lu ms (entry #%d, obj=%p) <<<", (unsigned long)obj->ReloadValue, found_idx, obj);
    
    if (obj->ReloadValue > 0) {
        esp_err_t err = esp_timer_start_once(handle, (uint64_t)obj->ReloadValue * 1000ULL);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_timer_start_once FAILED: %s", esp_err_to_name(err));
        }
    } else {
        // Immediate callback
        ESP_LOGI(TAG, "  ReloadValue is 0, calling immediately");
        timer_callback(obj);
    }
}

void TimerStop( TimerEvent_t *obj )
{
    obj->IsStarted = false;
    
    // Find timer handle for this object
    for (int i = 0; i < timer_entry_count; i++) {
        if (timer_entries[i].timer_obj == obj) {
            esp_timer_stop(timer_entries[i].handle);
            break;
        }
    }
}

void TimerReset( TimerEvent_t *obj )
{
    TimerStop(obj);
    TimerStart(obj);
}

void TimerSetValue( TimerEvent_t *obj, uint32_t value )
{
    TimerStop(obj);
    obj->Timestamp = RtcGetTimerValue();
    obj->ReloadValue = value;
}

TimerTime_t TimerGetCurrentTime( void )
{
    return RtcGetTimerValue();
}

TimerTime_t TimerGetElapsedTime( TimerTime_t past )
{
    if (past == 0) {
        return 0;
    }
    uint32_t nowInTicks = RtcGetTimerValue();
    uint32_t pastInTicks = past;
    return (TimerTime_t)(nowInTicks - pastInTicks);
}

void TimerLowPowerHandler( void )
{
    // Not needed for ESP32
}

void TimerProcess( void )
{
    // Not needed - ESP timer handles everything
}


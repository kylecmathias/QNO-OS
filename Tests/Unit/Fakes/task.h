#pragma once

#include "FreeRTOS.h"

inline constexpr BaseType_t taskSCHEDULER_SUSPENDED = 0;
inline constexpr BaseType_t taskSCHEDULER_NOT_STARTED = 1;
inline constexpr BaseType_t taskSCHEDULER_RUNNING = 2;

extern "C" {
    BaseType_t xTaskGetSchedulerState(void);
    char* pcTaskGetName(TaskHandle_t xTaskToQuery);
    UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t xTask);
}

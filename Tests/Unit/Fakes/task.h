#pragma once

#include "FreeRTOS.h"

inline constexpr BaseType_t taskSCHEDULER_SUSPENDED = 0;
inline constexpr BaseType_t taskSCHEDULER_NOT_STARTED = 1;
inline constexpr BaseType_t taskSCHEDULER_RUNNING = 2;

using StaticTask_t = TaskControlBlock_t;
using TaskFunction_t = void (*)(void*);

extern "C" {
    BaseType_t xTaskGetSchedulerState(void);
    char* pcTaskGetName(TaskHandle_t xTaskToQuery);
    UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t xTask);
    TaskHandle_t xTaskCreateStatic(TaskFunction_t pxTaskCode, const char* pcName, uint32_t ulStackDepth,
                                   void* pvParameters, UBaseType_t uxPriority,
                                   StackType_t* puxStackBuffer, StaticTask_t* pxTaskBuffer);
}

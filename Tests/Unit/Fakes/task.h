#pragma once

#include "FreeRTOS.h"

inline constexpr BaseType_t taskSCHEDULER_SUSPENDED = 0;
inline constexpr BaseType_t taskSCHEDULER_NOT_STARTED = 1;
inline constexpr BaseType_t taskSCHEDULER_RUNNING = 2;

using StaticTask_t = TaskControlBlock_t;
using TaskFunction_t = void (*)(void*);

#define taskENTER_CRITICAL() do {} while (0)
#define taskEXIT_CRITICAL() do {} while (0)
#define taskYIELD() fake_task_yield()

extern "C" {
    BaseType_t xTaskGetSchedulerState(void);
    TaskHandle_t xTaskGetCurrentTaskHandle(void);
    char* pcTaskGetName(TaskHandle_t xTaskToQuery);
    UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t xTask);
    TaskHandle_t xTaskCreateStatic(TaskFunction_t pxTaskCode, const char* pcName, uint32_t ulStackDepth,
                                   void* pvParameters, UBaseType_t uxPriority,
                                   StackType_t* puxStackBuffer, StaticTask_t* pxTaskBuffer);
    void vTaskDelete(TaskHandle_t xTaskToDelete);
    void vTaskSuspend(TaskHandle_t xTaskToSuspend);
    void vTaskResume(TaskHandle_t xTaskToResume);
    void vTaskDelay(TickType_t xTicksToDelay);
    void vTaskSuspendAll(void);
    BaseType_t xTaskResumeAll(void);
    void fake_task_yield(void);
}

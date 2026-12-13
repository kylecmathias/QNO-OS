#pragma once

#include <cstddef>
#include <cstdint>

using StackType_t = uint32_t;
using BaseType_t = int32_t;
using UBaseType_t = uint32_t;
using TickType_t = uint32_t;

inline constexpr BaseType_t pdFALSE = 0;
inline constexpr BaseType_t pdTRUE = 1;
inline constexpr TickType_t portMAX_DELAY = 0xFFFFFFFFU;
inline constexpr UBaseType_t tskIDLE_PRIORITY = 0U;
inline constexpr size_t configMINIMAL_STACK_SIZE = 128U;
inline constexpr UBaseType_t configMAX_PRIORITIES = 5U;
inline constexpr size_t configMAX_TASK_NAME_LEN = 16U;

#define pdMS_TO_TICKS(ms) (static_cast<TickType_t>(ms))
#define portYIELD_FROM_ISR(woken) do { (void)(woken); } while (0)
#define taskDISABLE_INTERRUPTS() do {} while (0)

struct StaticSemaphore_t {
    uint32_t count = 0;
    uint32_t max_count = 0;
    bool is_mutex = false;
    bool active = false;
};

using SemaphoreHandle_t = StaticSemaphore_t*;

struct TaskControlBlock_t {
    int dummy = 0;
};
using TaskHandle_t = TaskControlBlock_t*;

extern "C" {
    void* pvPortMalloc(size_t xWantedSize);
    void vPortFree(void* pv);
    size_t xPortGetFreeHeapSize(void);
    size_t xPortGetMinimumEverFreeHeapSize(void);
    void xPortResetHeapMinimumEverFreeHeapSize(void);
}

#pragma once

#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#define ENABLE_LOGGING 1
#define RUNTIME_CHECKS 1

inline constexpr size_t MAIN_STACK_DEPTH = 8192 / sizeof(StackType_t); //2k * 4 = 8kb
inline constexpr UBaseType_t MAIN_PRIORITY = tskIDLE_PRIORITY;

inline constexpr size_t TASK_STACK_DEPTH = 1024 / sizeof(StackType_t); //256 * 4 = 1kb
inline constexpr UBaseType_t TASK_PRIORITY = tskIDLE_PRIORITY;

static_assert(MAIN_STACK_DEPTH >= configMINIMAL_STACK_SIZE, "MAIN_STACK_DEPTH must be >= configMINIMAL_STACK_SIZE");
static_assert(TASK_STACK_DEPTH >= configMINIMAL_STACK_SIZE, "TASK_STACK_DEPTH must be >= configMINIMAL_STACK_SIZE");
static_assert(MAIN_PRIORITY < configMAX_PRIORITIES, "MAIN_PRIORITY must be < configMAX_PRIORITIES");
static_assert(TASK_PRIORITY < configMAX_PRIORITIES, "TASK_PRIORITY must be < configMAX_PRIORITIES");
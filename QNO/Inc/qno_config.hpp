#pragma once

#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#define ENABLE_LOGGING 1

inline constexpr size_t MAIN_STACK_DEPTH = 8192 / sizeof(StackType_t); //2k * 4 = 8kb
inline constexpr UBaseType_t MAIN_PRIORITY = tskIDLE_PRIORITY;

inline constexpr size_t TASK_STACK_DEPTH = 1024 / sizeof(StackType_t); //256 * 4 = 1kb
inline constexpr UBaseType_t TASK_PRIORITY = tskIDLE_PRIORITY;
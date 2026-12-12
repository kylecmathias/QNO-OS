#pragma once

#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

#ifdef __cplusplus
}

namespace QNO::Panic {
    void putc(char c);
    void puts(const char* s);
    void putsBounded(const char* s, size_t max_len);
    void putUint(size_t value);
    void putHex(uint32_t value);
    void flush();
    [[noreturn]] void halt();
}
#endif

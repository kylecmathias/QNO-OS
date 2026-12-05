#include "qno_hooks.hpp"

#include <cstddef>
#include <cstdint>

#include "stm32u5xx_hal.h"

namespace {

constexpr uint32_t kUartSpinLimit = 1000000U;

// Emergency polled UART output directly on USART1 registers:
// safe to call with interrupts disabled, on a corrupted stack, or when the heap is exhausted.
void panic_putc(char c) {
    if ((USART1->CR1 & (USART_CR1_UE | USART_CR1_TE)) != (USART_CR1_UE | USART_CR1_TE)) {
        return;
    }

    uint32_t spins = kUartSpinLimit;
    while (((USART1->ISR & USART_ISR_TXE_TXFNF) == 0U) && (spins > 0U)) {
        --spins;
    }
    if (spins == 0U) {
        return;
    }

    USART1->TDR = static_cast<uint8_t>(c);
}

void panic_puts(const char *s) {
    if (s == nullptr) {
        return;
    }

    while (*s != '\0') {
        if (*s == '\n') {
            panic_putc('\r');
        }
        panic_putc(*s++);
    }
}

void panic_puts_bounded(const char *s, size_t max_len) {
    if (s == nullptr) {
        panic_puts("<unknown>");
        return;
    }

    for (size_t i = 0; i < max_len && s[i] != '\0'; ++i) {
        const char c = s[i];
        panic_putc((c >= 0x20 && c <= 0x7E) ? c : '?');
    }
}

void panic_put_uint(size_t value) {
    char buf[16];
    size_t len = 0;

    do {
        buf[len++] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    } while (value > 0U && len < sizeof(buf));

    while (len > 0U) {
        panic_putc(buf[--len]);
    }
}

void panic_flush() {
    if ((USART1->CR1 & (USART_CR1_UE | USART_CR1_TE)) != (USART_CR1_UE | USART_CR1_TE)) {
        return;
    }

    uint32_t spins = kUartSpinLimit;
    while (((USART1->ISR & USART_ISR_TC) == 0U) && (spins > 0U)) {
        --spins;
    }
}

[[noreturn]] void panic_halt() {
    panic_flush();

    if ((DCB->DHCSR & DCB_DHCSR_C_DEBUGEN_Msk) != 0U) {
        __BKPT(0);
    }

#ifdef DEBUG
    for (;;) {
        __NOP();
    }
#else
    NVIC_SystemReset();
    for (;;) {}
#endif
}

} // namespace

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;

    // Stack corruption is unrecoverable: stop scheduling/ISRs immediately.
    taskDISABLE_INTERRUPTS();

    panic_puts("\n[QNO PANIC] Stack overflow in task: ");
    panic_puts_bounded(pcTaskName, configMAX_TASK_NAME_LEN);
    panic_puts("\n");

    panic_halt();
}

extern "C" void vApplicationMallocFailedHook(void) {
    // Treating OOM as fatal fails fast instead of letting callers dereference nullptr.
    // If you want callers to handle nullptr gracefully instead, log without disabling
    // interrupts or calling panic_halt().
    taskDISABLE_INTERRUPTS();

    panic_puts("\n[QNO PANIC] FreeRTOS malloc failed");
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        panic_puts(" in task: ");
        panic_puts_bounded(pcTaskGetName(nullptr), configMAX_TASK_NAME_LEN);
    }
    panic_puts("\n[QNO PANIC] Free heap: ");
    panic_put_uint(xPortGetFreeHeapSize());
    panic_puts(" B, min ever: ");
    panic_put_uint(xPortGetMinimumEverFreeHeapSize());
    panic_puts(" B\n");

    panic_halt();
}

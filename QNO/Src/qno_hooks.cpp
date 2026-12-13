#include "qno_hooks.hpp"
#include "qno_config.hpp"

#include <cstddef>
#include <cstdint>

#include "stm32u5xx_hal.h"

namespace {
    inline constexpr uint32_t UART_SPIN_LIMIT = 1000000U;
    inline constexpr char HEX_DIGITS[] = "0123456789ABCDEF";

    USART_TypeDef* panicUart() {
#if defined(QNO_STDIO_LPUART1) && QNO_STDIO_LPUART1
        return LPUART1;
#else
        return USART1;
#endif
    }
}

namespace QNO::Panic {
    // Emergency polled UART output directly on registers:
    // safe to call with interrupts disabled, on a corrupted stack, or when the heap is exhausted.
    void putc(char c) {
        USART_TypeDef* uart = panicUart();
        if ((uart->CR1 & (USART_CR1_UE | USART_CR1_TE)) != (USART_CR1_UE | USART_CR1_TE)) {
            return;
        }

        uint32_t spins = UART_SPIN_LIMIT;
        while (((uart->ISR & USART_ISR_TXE_TXFNF) == 0U) && (spins > 0U)) {
            --spins;
        }
        if (spins == 0U) {
            return;
        }

        uart->TDR = static_cast<uint8_t>(c);
    }

    void puts(const char* s) {
        if (s == nullptr) {
            return;
        }

        while (*s != '\0') {
            if (*s == '\n') {
                putc('\r');
            }
            putc(*s++);
        }
    }

    void putsBounded(const char* s, size_t max_len) {
        if (s == nullptr) {
            puts("<unknown>");
            return;
        }

        for (size_t i = 0; i < max_len && s[i] != '\0'; ++i) {
            const char c = s[i];
            putc((c >= 0x20 && c <= 0x7E) ? c : '?');
        }
    }

    void putUint(size_t value) {
        char buf[16];
        size_t len = 0;

        do {
            buf[len++] = static_cast<char>('0' + (value % 10U));
            value /= 10U;
        } while (value > 0U && len < sizeof(buf));

        while (len > 0U) {
            putc(buf[--len]);
        }
    }

    void putHex(uint32_t value) {
        puts("0x");
        for (int shift = 28; shift >= 0; shift -= 4) {
            putc(HEX_DIGITS[(value >> shift) & 0xFU]);
        }
    }

    void flush() {
        USART_TypeDef* uart = panicUart();
        if ((uart->CR1 & (USART_CR1_UE | USART_CR1_TE)) != (USART_CR1_UE | USART_CR1_TE)) {
            return;
        }

        uint32_t spins = UART_SPIN_LIMIT;
        while (((uart->ISR & USART_ISR_TC) == 0U) && (spins > 0U)) {
            --spins;
        }
    }

    [[noreturn]] void halt() {
        flush();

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
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;

    // Stack corruption is unrecoverable: stop scheduling/ISRs immediately.
    taskDISABLE_INTERRUPTS();

    QNO::Panic::puts("\n[QNO PANIC] Stack overflow in task: ");
    QNO::Panic::putsBounded(pcTaskName, configMAX_TASK_NAME_LEN);
    QNO::Panic::puts("\n");

    QNO::Panic::halt();
}

extern "C" void vApplicationMallocFailedHook(void) {
    // Treating OOM as fatal fails fast instead of letting callers dereference nullptr.
    // If you want callers to handle nullptr gracefully instead, log without disabling
    // interrupts or calling halt().
    taskDISABLE_INTERRUPTS();

    QNO::Panic::puts("\n[QNO PANIC] FreeRTOS malloc failed");
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        QNO::Panic::puts(" in task: ");
        QNO::Panic::putsBounded(pcTaskGetName(nullptr), configMAX_TASK_NAME_LEN);
    }
    QNO::Panic::puts("\n[QNO PANIC] Free heap: ");
    QNO::Panic::putUint(xPortGetFreeHeapSize());
    QNO::Panic::puts(" B, min ever: ");
    QNO::Panic::putUint(xPortGetMinimumEverFreeHeapSize());
    QNO::Panic::puts(" B\n");

    QNO::Panic::halt();
}

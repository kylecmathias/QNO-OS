#include "qno_logging.hpp"
#include "qno_hooks.hpp"
#include "qno_lock.hpp"

#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
#include "qno_bridge.hpp"
#endif

#include <cstdint>
#include <span>

#include "FreeRTOS.h"
#include "task.h"

#include "stm32u5xx_hal.h"
#include "usart.h"

namespace {
    inline constexpr uint32_t UART_TX_TIMEOUT_MS = 100U;

#if defined(QNO_STDIO_LPUART1) && QNO_STDIO_LPUART1
    UART_HandleTypeDef* const STDIO_UART = &hlpuart1;
#else
    UART_HandleTypeDef* const STDIO_UART = &huart1;
#endif

    QNO::Mutex uart_tx_mutex{};
    QNO::Mutex uart_rx_mutex{};

    bool initialized = false;

#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    inline constexpr size_t MON_PUTC_BUF_SIZE = 64U;
    inline constexpr uint32_t MON_READ_POLL_MS = 10U;
    uint8_t mon_putc_buf[MON_PUTC_BUF_SIZE]{};
    size_t mon_putc_len = 0U;

    void flushPutcBufferUnlocked() {
        if (mon_putc_len > 0U) {
            QNO::Bridge::monitorWrite(std::span<const uint8_t>(mon_putc_buf, mon_putc_len));
            mon_putc_len = 0U;
        }
    }
#endif

    bool canUseMutex() {
        return (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) && (__get_IPSR() == 0U);
    }

#if !(defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR)
    int transmitBuffer(const uint8_t* data, int len) {
        int remaining = len;
        while (remaining > 0) {
            const uint16_t chunk = (remaining > 0xFFFF) ? 0xFFFFU : static_cast<uint16_t>(remaining);
            if (HAL_UART_Transmit(STDIO_UART, const_cast<uint8_t*>(data), chunk, UART_TX_TIMEOUT_MS) != HAL_OK) {
                break;
            }
            data += chunk;
            remaining -= chunk;
        }
        return len - remaining;
    }
#endif
}

namespace Logging {
    void init() {
        if (initialized) return;

        uart_tx_mutex.init();
        uart_rx_mutex.init();
        initialized = true;
    }

    [[noreturn]] void FATAL(const char* text) {
        __disable_irq();

    #ifdef ENABLE_LOGGING
        const uint32_t caller = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(__builtin_return_address(0)));

        QNO::Panic::puts("\n");
        QNO::Panic::puts(Red);
        QNO::Panic::puts("[FATAL]: ");
        QNO::Panic::puts(text != nullptr ? text : "<null>");
        QNO::Panic::puts(Reset);
        QNO::Panic::puts("\n  Caller = ");
        QNO::Panic::putHex(caller);

        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
            QNO::Panic::puts("  Task = ");
            QNO::Panic::putsBounded(pcTaskGetName(nullptr), configMAX_TASK_NAME_LEN);
        }

        QNO::Panic::puts("\n  Heap   = ");
        QNO::Panic::putUint(xPortGetFreeHeapSize());
        QNO::Panic::puts(" B free (min ever: ");
        QNO::Panic::putUint(xPortGetMinimumEverFreeHeapSize());
        QNO::Panic::puts(" B)\n");
    #else
        (void)text;
    #endif

        QNO::Panic::halt();
    }
}

extern "C" int __io_putchar(int ch) {
    uint8_t c = static_cast<uint8_t>(ch);
#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    if (!canUseMutex()) return ch;
    QNO::LockGuard guard(uart_tx_mutex);
    if (!guard) return -1;
    mon_putc_buf[mon_putc_len++] = c;
    if (c == '\n' || c == '\r' || mon_putc_len >= MON_PUTC_BUF_SIZE) {
        flushPutcBufferUnlocked();
    }
    return ch;
#else
    if (canUseMutex()) {
        QNO::LockGuard guard(uart_tx_mutex);
        if (!guard) return -1;
        HAL_UART_Transmit(STDIO_UART, &c, 1, UART_TX_TIMEOUT_MS);
        return ch;
    }
    HAL_UART_Transmit(STDIO_UART, &c, 1, UART_TX_TIMEOUT_MS);
    return ch;
#endif
}

extern "C" int __io_getchar(void) {
    uint8_t c = 0;
#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    if (!canUseMutex()) return -1;
    QNO::LockGuard guard(uart_rx_mutex);
    if (!guard) return -1;
    while (QNO::Bridge::monitorRead(std::span<uint8_t>(&c, 1U)) == 0U) {
        vTaskDelay(pdMS_TO_TICKS(MON_READ_POLL_MS));
    }
    return c;
#else
    if (canUseMutex()) {
        QNO::LockGuard guard(uart_rx_mutex);
        if (!guard) return -1;
        HAL_UART_Receive(STDIO_UART, &c, 1, HAL_MAX_DELAY);
        return c;
    }
    HAL_UART_Receive(STDIO_UART, &c, 1, HAL_MAX_DELAY);
    return c;
#endif
}

extern "C" int _write(int file, char* ptr, int len) {
    (void)file;
    if (ptr == nullptr || len <= 0) {
        return 0;
    }

    const auto* data = reinterpret_cast<const uint8_t*>(ptr);
#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    if (!canUseMutex()) return len;
    QNO::LockGuard guard(uart_tx_mutex);
    if (!guard) return 0;
    flushPutcBufferUnlocked();
    QNO::Bridge::monitorWrite(std::span<const uint8_t>(data, static_cast<size_t>(len)));
    return len;
#else
    if (canUseMutex()) {
        QNO::LockGuard guard(uart_tx_mutex);
        if (!guard) return 0;
        return transmitBuffer(data, len);
    }
    return transmitBuffer(data, len);
#endif
}

extern "C" int _read(int file, char* ptr, int len) {
    (void)file;
    if (ptr == nullptr || len <= 0) {
        return 0;
    }

#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    if (!canUseMutex()) return 0;
    QNO::LockGuard guard(uart_rx_mutex);
    if (!guard) return 0;
    size_t got = 0U;
    while ((got = QNO::Bridge::monitorRead(
                std::span<uint8_t>(reinterpret_cast<uint8_t*>(ptr), static_cast<size_t>(len)))) == 0U) {
        vTaskDelay(pdMS_TO_TICKS(MON_READ_POLL_MS));
    }
    return static_cast<int>(got);
#else
    if (canUseMutex()) {
        QNO::LockGuard guard(uart_rx_mutex);
        if (!guard) return 0;
        for (int i = 0; i < len; ++i) {
            uint8_t c = 0;
            HAL_UART_Receive(STDIO_UART, &c, 1, HAL_MAX_DELAY);
            ptr[i] = static_cast<char>(c);
        }
        return len;
    }

    for (int i = 0; i < len; ++i) {
        uint8_t c = 0;
        HAL_UART_Receive(STDIO_UART, &c, 1, HAL_MAX_DELAY);
        ptr[i] = static_cast<char>(c);
    }
    return len;
#endif
}

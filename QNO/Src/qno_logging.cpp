#include <cstdint>

#include "stm32u5xx_hal.h"
#include "usart.h"

namespace {
    constexpr uint32_t UARTTxTimeoutMS = 100U;
} 

extern "C" int __io_putchar(int ch) {
    uint8_t c = static_cast<uint8_t>(ch);
    HAL_UART_Transmit(&huart1, &c, 1, UARTTxTimeoutMS);
    return ch;
}

extern "C" int __io_getchar(void) {
    uint8_t c = 0;
    HAL_UART_Receive(&huart1, &c, 1, HAL_MAX_DELAY);
    return c;
}

extern "C" int _write(int file, char* ptr, int len) {
    (void)file;
    if (ptr == nullptr || len <= 0) {
        return 0;
    }

    int remaining = len;
    auto* data = reinterpret_cast<uint8_t*>(ptr);

    while (remaining > 0) {
        const uint16_t chunk = (remaining > 0xFFFF) ? 0xFFFFU : static_cast<uint16_t>(remaining);
        if (HAL_UART_Transmit(&huart1, data, chunk, UARTTxTimeoutMS) != HAL_OK) {
            break;
        }
        data += chunk;
        remaining -= chunk;
    }

    return len - remaining;
}

extern "C" int _read(int file, char* ptr, int len) {
    (void)file;
    if (ptr == nullptr || len <= 0) {
        return 0;
    }

    for (int i = 0; i < len; ++i) {
        ptr[i] = static_cast<char>(__io_getchar());
    }
    return len;
}

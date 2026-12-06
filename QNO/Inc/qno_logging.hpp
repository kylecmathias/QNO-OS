#pragma once

#include <cstdio>

#include "stm32u5xx_hal.h"

namespace Logging {
    constexpr const char* Reset = "\033[0m";
    constexpr const char* Cyan = "\033[36m";
    constexpr const char* Yellow = "\033[33m";         
    constexpr const char* Orange = "\033[38;5;208m";   
    constexpr const char* Red = "\033[1;31m";       

    inline void LOG(const char* text) {
        std::printf("%s[LOG]: %s%s\r\n", Cyan, text, Reset);
    }

    inline void WARN(const char* text) {
        std::printf("%s[WARN]: %s%s\r\n", Yellow, text, Reset);
    }

    inline void CRITICAL(const char* text) {
        std::printf("%s[CRITICAL]: %s%s\r\n", Orange, text, Reset);
    }

    [[noreturn]] inline void FATAL(const char* text) {
        std::printf("%s[FATAL]: %s%s\r\n", Red, text, Reset);
        std::fflush(stdout);
        __disable_irq();
        while (true);
    }
}

using Logging::LOG;
using Logging::WARN;
using Logging::CRITICAL;
using Logging::FATAL;
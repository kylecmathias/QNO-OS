#pragma once

#include "qno_config.hpp"

#include <cstdio>

namespace Logging {
    void init(); //initializes internal UART stdio mutexes (called by qno_boot)

    #ifdef ENABLE_LOGGING
    inline constexpr const char* Reset = "\033[0m";
    inline constexpr const char* Cyan = "\033[36m";
    inline constexpr const char* Yellow = "\033[33m";
    inline constexpr const char* Orange = "\033[38;5;208m";
    inline constexpr const char* Red = "\033[1;31m";

    inline void LOG(const char* text) {
        std::printf("%s[LOG]: %s%s\r\n", Cyan, text, Reset);
    }

    inline void WARN(const char* text) {
        std::printf("%s[WARN]: %s%s\r\n", Yellow, text, Reset);
    }

    inline void CRITICAL(const char* text) {
        std::printf("%s[CRITICAL]: %s%s\r\n", Orange, text, Reset);
    }
    #else
    inline void LOG(const char* text) { (void)text; }

    inline void WARN(const char* text) { (void)text; }

    inline void CRITICAL(const char* text) { (void)text; }
    #endif /* #ifdef ENABLE_LOGGING */

    [[noreturn]] void FATAL(const char* text);
}

using Logging::LOG;
using Logging::WARN;
using Logging::CRITICAL;
using Logging::FATAL;

#if defined(RUNTIME_CHECKS) && RUNTIME_CHECKS
    #define QNO_CHECK_WARN(cond, msg) do { if (!(cond)) { ::Logging::WARN(msg); } } while (0)

    #define QNO_CHECK_CRITICAL(cond, msg, ...) do { if (!(cond)) { ::Logging::CRITICAL(msg); return __VA_ARGS__; } } while (0)

    #define QNO_CHECK_FATAL(cond, msg) do { if (!(cond)) { ::Logging::FATAL(msg); } } while (0)
#else
    #define QNO_CHECK_WARN(cond, msg) do { (void)0; } while (0)
    #define QNO_CHECK_CRITICAL(cond, msg, ...) do { (void)0; } while (0)
    #define QNO_CHECK_FATAL(cond, msg) do { (void)0; } while (0)
#endif
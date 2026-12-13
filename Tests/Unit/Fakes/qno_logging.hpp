#pragma once

#include "qno_config.hpp"

namespace Logging {
    void init();
    void LOG(const char* text);
    void WARN(const char* text);
    void CRITICAL(const char* text);
    [[noreturn]] void FATAL(const char* text);
}

using Logging::LOG;
using Logging::WARN;
using Logging::CRITICAL;
using Logging::FATAL;

#if defined(RUNTIME_CHECKS) && RUNTIME_CHECKS
    #define QNO_CHECK_WARN(cond, msg) \
        do { if (!(cond)) { ::Logging::WARN(msg); } } while (0)

    #define QNO_CHECK_CRITICAL(cond, msg, ...) \
        do { if (!(cond)) { ::Logging::CRITICAL(msg); return __VA_ARGS__; } } while (0)

    #define QNO_CHECK_FATAL(cond, msg) \
        do { if (!(cond)) { ::Logging::FATAL(msg); } } while (0)
#else
    #define QNO_CHECK_WARN(cond, msg) do { (void)0; } while (0)
    #define QNO_CHECK_CRITICAL(cond, msg, ...) do { (void)0; } while (0)
    #define QNO_CHECK_FATAL(cond, msg) do { (void)0; } while (0)
#endif

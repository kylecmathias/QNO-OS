#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace QNO::Sys {
    enum class ResetReason : uint8_t {
        UNKNOWN,
        POWER_ON,
        PIN,
        SOFTWARE,
        WATCHDOG,
        LOW_POWER
    };

    struct HeapStats {
        size_t free_bytes;
        size_t min_ever_free_bytes;
    };

    void init(); //captures boot reset reason and enables Cortex-M33 fault traps

    HeapStats getHeapStats();
    size_t getCurrentTaskStackHighWaterMark(); //minimum remaining free stack in bytes

    ResetReason getResetReason();
    std::array<uint32_t, 3> getUniqueID();

    [[noreturn]] void reset();
}
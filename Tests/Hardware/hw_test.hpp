#pragma once

#include <cstdint>

namespace HwTest {
    void section(const char* name);
    void check(bool cond, const char* name);
    uint32_t passedCount();
    uint32_t failedCount();

    void runSysAndTimeTests();
    void runRtosAndGpioTests();
    void runSignalTests();
    void runLedIntegrityTests();
    void runBridgeTests();
    void runRailTests();
}

#pragma once

#include <cstdint>

namespace HwTest {
    void section(const char* name);
    void check(bool cond, const char* name);
    void checkQuiet(bool cond, const char* name); //counts every case, prints only on FAIL
    void summaryCheck(bool cond, uint32_t sub_passed, uint32_t sub_total, const char* name);
    uint32_t passedCount();
    uint32_t failedCount();

    void runSysAndTimeTests();
    void runRtosAndGpioTests();
    void runTaskAndBusTests();
    void runSignalTests();
    void runLedIntegrityTests();
    void runBridgeTests();
    void runRailTests();
    void runConcurrencyStressTests();

    void runCryptoSiliconTests();
    void runDspComputeTests();
    void runMemoryRtosTests();
    void runAlgoVmTests();
    void runDualBusIntegrationTests();
}

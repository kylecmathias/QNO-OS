#include "hw_test.hpp"
#include "hw_test_corpus.hpp"
#include "qno_main.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_leds.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

extern "C" {
    extern uint8_t _sidata[];
    extern uint8_t _sdata[];
    extern uint8_t _edata[];
    extern uint8_t _ebss[];
}

namespace {
    std::atomic<uint32_t> g_passed{0U};
    std::atomic<uint32_t> g_failed{0U};
    bool g_all_passed = false;

    uint8_t triangleWave(uint32_t phase) {
        const uint32_t p = phase & 511U;
        return static_cast<uint8_t>((p < 256U) ? p : (511U - p));
    }

    bool timerTicking(const TIM_TypeDef* tim) {
        const uint32_t c0 = tim->CNT;
        const uint64_t t0 = QNO::Time::micros();
        while ((QNO::Time::micros() - t0) < 500ULL) {
            if (tim->CNT != c0) return true;
        }
        return false;
    }
}

namespace HwTest {
    void section(const char* name) {
        std::printf("\r\n[HW TEST] %s\r\n", name);
    }

    void check(bool cond, const char* name) {
        if (cond) {
            g_passed.fetch_add(1U, std::memory_order_relaxed);
            std::printf("  [PASS] %s\r\n", name);
        } else {
            g_failed.fetch_add(1U, std::memory_order_relaxed);
            std::printf("  [FAIL] %s\r\n", name);
        }
    }

    void checkQuiet(bool cond, const char* name) {
        if (cond) {
            g_passed.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_failed.fetch_add(1U, std::memory_order_relaxed);
            std::printf("  [FAIL] %s\r\n", name);
        }
    }

    void summaryCheck(bool cond, uint32_t sub_passed, uint32_t sub_total, const char* name) {
        if (cond) {
            g_passed.fetch_add(1U, std::memory_order_relaxed);
            std::printf("  [PASS] %s (%lu/%lu sub-cases)\r\n",
                        name,
                        static_cast<unsigned long>(sub_passed),
                        static_cast<unsigned long>(sub_total));
        } else {
            g_failed.fetch_add(1U, std::memory_order_relaxed);
            std::printf("  [FAIL] %s (%lu/%lu sub-cases)\r\n",
                        name,
                        static_cast<unsigned long>(sub_passed),
                        static_cast<unsigned long>(sub_total));
        }
    }

    uint32_t passedCount() { return g_passed.load(std::memory_order_relaxed); }
    uint32_t failedCount() { return g_failed.load(std::memory_order_relaxed); }

    void runLedIntegrityTests() {
        section("QNO::LED (TIM5/TIM8/TIM16 Hardware, GPIOF Upper-Pin Safety, Double-Buffer Stress)");

        check(timerTicking(TIM5) && timerTicking(TIM8) && timerTicking(TIM16),
              "TIM5 (LED3), TIM8 (LED4), and TIM16 (Matrix BAM) actively running");
        check((TIM8->BDTR & TIM_BDTR_MOE) != 0U, "TIM8 advanced-timer MOE enabled for LED4 CH1N..3N");

        const uint32_t upper_before = GPIOF->MODER & ~0x003FFFFFU;
        bool upper_intact = true;

        QNO::LED::LEDMatrix mat{};
        for (uint32_t iter = 0U; iter < 200U; ++iter) {
            for (uint8_t r = 0U; r < QNO::LED::LED_MATRIX_ROWS; ++r) {
                for (uint8_t c = 0U; c < QNO::LED::LED_MATRIX_COLS; ++c) {
                    mat[r][c] = static_cast<uint8_t>((iter * 7U + r * 29U + c * 17U) & 0xFFU);
                }
            }
            QNO::LED::matrixUpdate(mat);
            if ((GPIOF->MODER & ~0x003FFFFFU) != upper_before) {
                upper_intact = false;
            }
        }
        QNO::LED::clearMatrix();
        vTaskDelay(pdMS_TO_TICKS(15));
        if ((GPIOF->MODER & ~0x003FFFFFU) != upper_before) {
            upper_intact = false;
        }
        check(upper_intact, "200 rapid double-buffered matrixUpdate() calls preserved GPIOF PF11..PF15");

        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 120, .G = 0, .B = 0 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 120, .G = 0, .B = 0 });
        vTaskDelay(pdMS_TO_TICKS(120));
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 120, .B = 0 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 0, .G = 120, .B = 0 });
        vTaskDelay(pdMS_TO_TICKS(120));
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 0, .B = 120 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 0, .G = 0, .B = 120 });
        vTaskDelay(pdMS_TO_TICKS(120));
        check(TIM5->CCR3 == 120U && TIM8->CCR3 == 120U, "TIM5/TIM8 RGB CCR updates latched cleanly");
    }
}

void app_setup() {
    const uint64_t suite_start_ms = QNO::Time::millis();

    const uintptr_t flash_end = reinterpret_cast<uintptr_t>(_sidata) +
                                static_cast<uintptr_t>(_edata - _sdata);
    const uint32_t flash_used = static_cast<uint32_t>(flash_end - HwTest::Corpus::FLASH_BANK1_BASE);
    const uint32_t flash_total = 2048U * 1024U;
    const uint32_t flash_pct_x10 = static_cast<uint32_t>((static_cast<uint64_t>(flash_used) * 1000ULL) / flash_total);

    const uint32_t ram_used = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_ebss) - 0x20000000UL);
    const uint32_t ram_total = 768U * 1024U;
    const uint32_t ram_pct_x10 = static_cast<uint32_t>((static_cast<uint64_t>(ram_used) * 1000ULL) / ram_total);

    std::printf("\r\n==============================================================\r\n");
    std::printf(" QNO-OS On-Target Hardware Verification Suite\r\n");
    std::printf(" Flash: %lu / %lu KB (%lu.%lu%%) [End 0x%08lX | Bank2=%s]\r\n",
                static_cast<unsigned long>(flash_used / 1024U),
                static_cast<unsigned long>(flash_total / 1024U),
                static_cast<unsigned long>(flash_pct_x10 / 10U),
                static_cast<unsigned long>(flash_pct_x10 % 10U),
                static_cast<unsigned long>(flash_end),
                (flash_end > HwTest::Corpus::FLASH_BANK2_BASE) ? "ACTIVE" : "UNUSED");
    std::printf(" SRAM : %lu / %lu KB (%lu.%lu%%) | Corpus: %u KB\r\n",
                static_cast<unsigned long>(ram_used / 1024U),
                static_cast<unsigned long>(ram_total / 1024U),
                static_cast<unsigned long>(ram_pct_x10 / 10U),
                static_cast<unsigned long>(ram_pct_x10 % 10U),
                static_cast<unsigned>(HwTest::Corpus::TOTAL_BYTES / 1024U));
    std::printf("==============================================================\r\n");

    HwTest::runSysAndTimeTests();
    HwTest::runRtosAndGpioTests();
    HwTest::runTaskAndBusTests();
    HwTest::runSignalTests();
    HwTest::runLedIntegrityTests();
    HwTest::runBridgeTests();
    HwTest::runRailTests();
    HwTest::runConcurrencyStressTests();

    HwTest::runCryptoSiliconTests();
    HwTest::runDspComputeTests();
    HwTest::runMemoryRtosTests();
    HwTest::runAlgoVmTests();
    HwTest::runDualBusIntegrationTests();

    const uint64_t suite_elapsed_ms = QNO::Time::millis() - suite_start_ms;
    g_all_passed = (HwTest::failedCount() == 0U);

    const auto final_heap = QNO::Sys::getHeapStats();
    const size_t final_hwm = QNO::Sys::getCurrentTaskStackHighWaterMark();

    std::printf("\r\n==============================================================\r\n");
    std::printf(" Summary: %lu passed, %lu failed (%lu ms) -> %s\r\n",
                static_cast<unsigned long>(HwTest::passedCount()),
                static_cast<unsigned long>(HwTest::failedCount()),
                static_cast<unsigned long>(suite_elapsed_ms),
                g_all_passed ? "ALL PASSED" : "FAILED");
    std::printf(" Footprint: Flash %lu.%lu%% (%lu KB) | SRAM %lu.%lu%% (%lu KB)\r\n",
                static_cast<unsigned long>(flash_pct_x10 / 10U),
                static_cast<unsigned long>(flash_pct_x10 % 10U),
                static_cast<unsigned long>(flash_used / 1024U),
                static_cast<unsigned long>(ram_pct_x10 / 10U),
                static_cast<unsigned long>(ram_pct_x10 % 10U),
                static_cast<unsigned long>(ram_used / 1024U));
    std::printf(" Post-suite Heap: %u B free (min %u B) | Stack HWM: %u B\r\n",
                static_cast<unsigned>(final_heap.free_bytes),
                static_cast<unsigned>(final_heap.min_ever_free_bytes),
                static_cast<unsigned>(final_hwm));
    std::printf(" Visual: LED3=%s | LED4=RGB fade | Matrix=2D BAM wave\r\n",
                g_all_passed ? "GREEN (PASS)" : "RED (FAIL)");
    std::printf("==============================================================\r\n");

    if (g_all_passed) {
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 80, .B = 0 });
    } else {
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 120, .G = 0, .B = 0 });
    }
}

void app_main() {
    static uint32_t frame = 0U;

    const uint32_t phase = frame * 4U;
    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, {
        .R = triangleWave(phase),
        .G = triangleWave(phase + 170U),
        .B = triangleWave(phase + 340U)
    });

    QNO::LED::LEDMatrix mat{};
    for (uint8_t r = 0U; r < QNO::LED::LED_MATRIX_ROWS; ++r) {
        for (uint8_t c = 0U; c < QNO::LED::LED_MATRIX_COLS; ++c) {
            const uint32_t w1 = triangleWave((frame * 7U) + (c * 28U) + (r * 20U));
            const uint32_t w2 = triangleWave((frame * 5U) + ((12U - c) * 20U) + (r * 36U));
            mat[r][c] = static_cast<uint8_t>((w1 + w2) / 2U);
        }
    }
    QNO::LED::matrixUpdate(mat);

    ++frame;
    vTaskDelay(pdMS_TO_TICKS(25));
}

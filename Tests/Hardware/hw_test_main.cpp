#include "hw_test.hpp"
#include "qno_main.hpp"

#include <cstdint>
#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_leds.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

namespace {
    uint32_t g_passed = 0U;
    uint32_t g_failed = 0U;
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
            ++g_passed;
            std::printf("  [PASS] %s\r\n", name);
        } else {
            ++g_failed;
            std::printf("  [FAIL] %s\r\n", name);
        }
    }

    uint32_t passedCount() { return g_passed; }
    uint32_t failedCount() { return g_failed; }

    void runLedIntegrityTests() {
        section("QNO::LED (TIM5/TIM8/TIM16 Hardware, GPIOF Upper-Pin Safety, Double-Buffer Stress)");

        check(timerTicking(TIM5) && timerTicking(TIM8) && timerTicking(TIM16),
              "TIM5 (LED3), TIM8 (LED4), and TIM16 (Matrix BAM) actively running");
        check((TIM8->BDTR & TIM_BDTR_MOE) != 0U, "TIM8 advanced-timer MOE enabled for LED4 CH1N..3N");

        // Snapshot PF11..PF15 bits of GPIOF->MODER before hammering the matrix scanner
        const uint32_t upper_before = GPIOF->MODER & ~0x003FFFFFU;
        bool upper_intact = true;

        // Hammer double-buffer rebuilds 200 times while TIM16 BAM ISR scans at ~6.7 kHz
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

        // Quick visual R -> G -> B channel order check on both LED3 and LED4
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 120, .G = 0, .B = 0 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 120, .G = 0, .B = 0 });
        vTaskDelay(pdMS_TO_TICKS(180));
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 120, .B = 0 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 0, .G = 120, .B = 0 });
        vTaskDelay(pdMS_TO_TICKS(180));
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 0, .B = 120 });
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 0, .G = 0, .B = 120 });
        vTaskDelay(pdMS_TO_TICKS(180));
        check(TIM5->CCR3 == 120U && TIM8->CCR3 == 120U, "TIM5/TIM8 RGB CCR updates latched cleanly");
    }
}

void app_setup() {
    const uint64_t suite_start_ms = QNO::Time::millis();

    std::printf("\r\n======================================================\r\n");
    std::printf(" QNO-OS Comprehensive On-Target Hardware Test Suite\r\n");
    std::printf("======================================================\r\n");

    HwTest::runSysAndTimeTests();
    HwTest::runRtosAndGpioTests();
    HwTest::runSignalTests();
    HwTest::runLedIntegrityTests();
    HwTest::runBridgeTests();
    HwTest::runRailTests();

    const uint64_t suite_elapsed_ms = QNO::Time::millis() - suite_start_ms;
    g_all_passed = (HwTest::failedCount() == 0U);

    const auto final_heap = QNO::Sys::getHeapStats();
    const size_t final_hwm = QNO::Sys::getCurrentTaskStackHighWaterMark();

    std::printf("\r\n======================================================\r\n");
    std::printf(" Summary: %lu passed, %lu failed (%lu ms) -> %s\r\n",
                static_cast<unsigned long>(HwTest::passedCount()),
                static_cast<unsigned long>(HwTest::failedCount()),
                static_cast<unsigned long>(suite_elapsed_ms),
                g_all_passed ? "ALL PASSED" : "FAILED");
    std::printf(" Post-suite Heap: %u B free (min %u B) | Stack HWM: %u B\r\n",
                static_cast<unsigned>(final_heap.free_bytes),
                static_cast<unsigned>(final_heap.min_ever_free_bytes),
                static_cast<unsigned>(final_hwm));
    std::printf(" Visual: LED3=%s | LED4=RGB fade | Matrix=2D BAM wave\r\n",
                g_all_passed ? "GREEN (PASS)" : "RED (FAIL)");
    std::printf("======================================================\r\n");

    if (g_all_passed) {
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 80, .B = 0 });
    } else {
        QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 120, .G = 0, .B = 0 });
    }
}

void app_main() {
    static uint32_t frame = 0U;

    // LED4: smooth rainbow cycle via TIM8 complementary CH1N..3N
    const uint32_t phase = frame * 4U;
    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, {
        .R = triangleWave(phase),
        .G = triangleWave(phase + 170U),
        .B = triangleWave(phase + 340U)
    });

    // 8x13 Matrix: smooth 2D interfering dual-wave 5-bit BAM brightness plasma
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

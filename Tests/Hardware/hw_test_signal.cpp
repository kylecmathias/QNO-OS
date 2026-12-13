#include "hw_test.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_gpio.hpp"
#include "qno_signal.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"
#include "gpdma.h"

namespace {
    uint16_t readAdcAveraged(QNO::Pins pin, uint8_t samples = 4U) {
        uint32_t sum = 0U;
        for (uint8_t i = 0U; i < samples; ++i) {
            const uint16_t v = QNO::Signal::analogIn(pin);
            if (v == QNO::Signal::ADC_INVALID) return QNO::Signal::ADC_INVALID;
            sum += v;
        }
        return static_cast<uint16_t>(sum / samples);
    }

    bool timerIsTicking(const TIM_TypeDef* tim) {
        const uint32_t c0 = tim->CNT;
        const uint64_t start = QNO::Time::micros();
        while ((QNO::Time::micros() - start) < 500ULL) {
            if (tim->CNT != c0) return true;
        }
        return false;
    }
}

namespace HwTest {
    void runSignalTests() {
        section("QNO::Signal (ADC1 Scan, Live DAC1->ADC1 Loopback, CORDIC+GPDMA1 Sine, Multi-Timer PWM)");

        // 1. Multi-channel ADC1 scan on A2..A5
        const QNO::Pins adc_pins[] = { QNO::A2, QNO::A3, QNO::A4, QNO::A5 };
        bool scan_ok = true;
        std::printf("  ADC1 A2..A5 raw:");
        for (QNO::Pins p : adc_pins) {
            QNO::Signal::initIn(p);
            const uint16_t v = QNO::Signal::analogIn(p);
            std::printf(" %u", static_cast<unsigned>(v));
            if (v == QNO::Signal::ADC_INVALID || v > QNO::Signal::ADC_14_MAX) {
                scan_ok = false;
            }
        }
        std::printf("\r\n");
        check(scan_ok, "ADC1 multi-channel scan (A2..A5) valid 14-bit conversions");

        // 2. Live DAC1_OUT1 -> ADC1_IN9 same-pin analog loopback on A0 (PA4)
        QNO::Signal::initOut(QNO::A0, 0U);
        vTaskDelay(pdMS_TO_TICKS(3));
        const uint16_t v_low = readAdcAveraged(QNO::A0);

        QNO::Signal::analogOut(QNO::A0, 2048U);
        vTaskDelay(pdMS_TO_TICKS(3));
        const uint16_t v_mid = readAdcAveraged(QNO::A0);

        QNO::Signal::analogOut(QNO::A0, QNO::Signal::DAC_12_MAX);
        vTaskDelay(pdMS_TO_TICKS(3));
        const uint16_t v_high = readAdcAveraged(QNO::A0);

        std::printf("  DAC1->ADC1 A0 loopback: 0%%=%u, 50%%=%u, 100%%=%u (ideal ~0, 8192, 16383)\r\n",
                    static_cast<unsigned>(v_low),
                    static_cast<unsigned>(v_mid),
                    static_cast<unsigned>(v_high));

        check(v_low < 600U, "DAC1 0% output reads near 0V on ADC1 (< 600)");
        check(v_mid >= 7200U && v_mid <= 9200U, "DAC1 50% output reads near 1.65V on ADC1 (7200..9200)");
        check(v_high > 15400U && v_high <= QNO::Signal::ADC_14_MAX, "DAC1 100% output reads near 3.3V on ADC1 (> 15400)");

        // 3. Live CORDIC Q1.31 + TIM7 TRGO + Circular GPDMA1 + DAC1 -> ADC1 50 Hz sine wave capture!
        QNO::Signal::analogGenerator(QNO::A0, QNO::Signal::Waveform::SINE, 50U, QNO::Signal::DAC_12_MAX, 0.0f, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(2));

        uint16_t min_s = QNO::Signal::ADC_14_MAX;
        uint16_t max_s = 0U;
        uint32_t crossings = 0U;
        bool prev_high = false;
        bool have_prev = false;
        constexpr uint16_t MID = 8192U;

        // Sample 120 points spaced ~250 us apart (~30 ms = 1.5 cycles of 50 Hz sine)
        for (int i = 0; i < 120; ++i) {
            const uint16_t v = QNO::Signal::analogIn(QNO::A0);
            if (v <= QNO::Signal::ADC_14_MAX) {
                min_s = std::min(min_s, v);
                max_s = std::max(max_s, v);
                const bool is_high = (v >= MID);
                if (have_prev && is_high != prev_high) {
                    ++crossings;
                }
                prev_high = is_high;
                have_prev = true;
            }
            const uint64_t wait_start = QNO::Time::micros();
            while ((QNO::Time::micros() - wait_start) < 250ULL) {}
        }

        std::printf("  CORDIC+DMA+DAC1 50 Hz sine capture: min=%u, max=%u, p2p=%u, zero-crossings=%lu\r\n",
                    static_cast<unsigned>(min_s),
                    static_cast<unsigned>(max_s),
                    static_cast<unsigned>(max_s > min_s ? (max_s - min_s) : 0U),
                    static_cast<unsigned long>(crossings));
        if (min_s >= 1500U || max_s <= 14800U) {
            std::printf("  [DIAG] DAC CR=%08lX SR=%08lX DHR1=%lu DOR1=%lu\r\n",
                        static_cast<unsigned long>(DAC1->CR),
                        static_cast<unsigned long>(DAC1->SR),
                        static_cast<unsigned long>(DAC1->DHR12R1),
                        static_cast<unsigned long>(DAC1->DOR1));
            std::printf("  [DIAG] TIM7 CR1=%04lX CNT=%lu PSC=%lu ARR=%lu\r\n",
                        static_cast<unsigned long>(TIM7->CR1),
                        static_cast<unsigned long>(TIM7->CNT),
                        static_cast<unsigned long>(TIM7->PSC),
                        static_cast<unsigned long>(TIM7->ARR));
            std::printf("  [DIAG] DMA4 CCR=%08lX CSR=%08lX CBR1=%lu CSAR=%08lX CDAR=%08lX ERR=%08lX\r\n",
                        static_cast<unsigned long>(GPDMA1_Channel4->CCR),
                        static_cast<unsigned long>(GPDMA1_Channel4->CSR),
                        static_cast<unsigned long>(GPDMA1_Channel4->CBR1),
                        static_cast<unsigned long>(GPDMA1_Channel4->CSAR),
                        static_cast<unsigned long>(GPDMA1_Channel4->CDAR),
                        static_cast<unsigned long>(handle_GPDMA1_Channel4.ErrorCode));
        }

        check(min_s < 1500U && max_s > 14800U, "Live CORDIC+TIM7+GPDMA1+DAC1 sine wave spans full rail-to-rail range");
        check(crossings >= 2U && crossings <= 5U, "Live 50 Hz sine wave oscillated cleanly through midpoint");

        QNO::Signal::stopAnalogGenerator(QNO::A0);
        // Set A0 back to steady DC and confirm oscillation stopped
        QNO::Signal::initOut(QNO::A0, 2048U);
        vTaskDelay(pdMS_TO_TICKS(2));
        uint16_t stop_min = QNO::Signal::ADC_14_MAX;
        uint16_t stop_max = 0U;
        for (int i = 0; i < 20; ++i) {
            const uint16_t v = QNO::Signal::analogIn(QNO::A0);
            stop_min = std::min(stop_min, v);
            stop_max = std::max(stop_max, v);
            const uint64_t w = QNO::Time::micros();
            while ((QNO::Time::micros() - w) < 250ULL) {}
        }
        check(stop_max >= stop_min && static_cast<uint32_t>(stop_max - stop_min) < 500U, "stopAnalogGenerator(A0) halted DMA wave cleanly");
        QNO::Signal::initIn(QNO::A0);

        // 4. Multi-Timer PWM (TIM1 CH3N, TIM3 CH3, TIM4 CH3+CH4 sibling rescaling)
        QNO::Signal::PWMGenerator(QNO::D3, QNO::Signal::PWM_DUTY_50, 1000U);   // TIM3_CH3
        QNO::Signal::PWMGenerator(QNO::D9, QNO::Signal::PWM_DUTY_50, 10000U);  // TIM4_CH3 -> ARR 15999, CCR3 8000
        const uint32_t ccr3_before = TIM4->CCR3;
        QNO::Signal::PWMGenerator(QNO::D10, 0x40000000U, 20000U);              // TIM4_CH4 -> ARR 7999, CCR3 rescaled -> 4000!
        QNO::Signal::PWMGenerator(QNO::D11, QNO::Signal::PWM_DUTY_50, 5000U);  // TIM1_CH3N (complementary)

        check(timerIsTicking(TIM3) && timerIsTicking(TIM4) && timerIsTicking(TIM1),
              "TIM1, TIM3, TIM4 hardware PWM counters actively running");
        check(ccr3_before == 8000U && TIM4->ARR == 7999U && TIM4->CCR3 == 4000U && TIM4->CCR4 == 2000U,
              "Shared TIM4 sibling CCR rescaled accurately on live hardware (10 kHz -> 20 kHz)");
        check((TIM1->BDTR & TIM_BDTR_MOE) != 0U, "TIM1 advanced-timer MOE enabled for complementary CH3N (D11)");

        QNO::Signal::stopPWMGenerator(QNO::D3);
        QNO::Signal::stopPWMGenerator(QNO::D9);
        QNO::Signal::stopPWMGenerator(QNO::D10);
        QNO::Signal::stopPWMGenerator(QNO::D11);
    }
}

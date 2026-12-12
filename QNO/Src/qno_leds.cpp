#include "qno_leds.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <cstddef>
#include <cstring>

#include "stm32u5xx_hal.h"
#include "tim.h"

namespace {
    inline constexpr uint8_t MATRIX_PINS = 11U;
    inline constexpr uint32_t MATRIX_LEDS = QNO::LED::LED_MATRIX_ROWS * QNO::LED::LED_MATRIX_COLS;
    inline constexpr uint16_t MATRIX_PIN_MASK = 0x07FFU;
    inline constexpr uint32_t MATRIX_MODER_MASK = 0x003FFFFFU;
    inline constexpr uint8_t BAM_BITS = 5U;
    inline constexpr uint8_t BAM_SHIFT = 8U - BAM_BITS;
    inline constexpr uint32_t BASE_SLOT_US = 24U;

    static_assert(MATRIX_LEDS <= static_cast<uint32_t>(MATRIX_PINS) * (MATRIX_PINS - 1U), "Charlieplex pin count cannot address MATRIX_LEDS");
    static_assert(BAM_BITS >= 1U && BAM_BITS <= 8U, "BAM_BITS must be between 1 and 8");
    static_assert(((BASE_SLOT_US << (BAM_BITS - 1U)) - 1U) <= 0xFFFFU, "Max BAM slot ARR overflows 16-bit TIM16");

    struct LEDPair {
        uint8_t anode;
        uint8_t cathode;
    };

    struct ScanStep {
        uint32_t moder;
        uint32_t bsrr;
    };

    consteval std::array<LEDPair, MATRIX_LEDS> makeMatrixLUT() {
        std::array<LEDPair, MATRIX_LEDS> lut{};
        size_t idx = 0;

        for (uint8_t hi = 1; hi < MATRIX_PINS && idx < MATRIX_LEDS; hi++) {
            for (uint8_t lo = 0; lo < hi && idx < MATRIX_LEDS; lo++) {
                lut[idx++] = { 
                    .anode = lo, 
                    .cathode = hi 
                };

                if (idx < MATRIX_LEDS) {
                    lut[idx++] = {
                        .anode = hi,
                        .cathode = lo
                    };
                }
            }
        }

        return lut;
    }

    inline constexpr auto MATRIX_LUT = makeMatrixLUT();
    static_assert(MATRIX_LUT.size() == MATRIX_LEDS, "MATRIX_LUT size mismatch");

    QNO::Mutex led_mutex{};
    QNO::LED::LEDMatrix matrix{};
    ScanStep scan_buf[2][BAM_BITS][MATRIX_PINS]{};
    std::atomic<uint8_t> active_buf{0};

    uint8_t isr_anode = 0;
    uint8_t isr_plane = 0;
    bool initialized = false;

    void rebuildScanBuffer() {
        const uint8_t next = 1U - active_buf.load(std::memory_order_relaxed);
        uint16_t cathodes[BAM_BITS][MATRIX_PINS]{};

        for (size_t row = 0; row < QNO::LED::LED_MATRIX_ROWS; row++) {
            for (size_t col = 0; col < QNO::LED::LED_MATRIX_COLS; col++) {
                const uint8_t level = matrix[row][col] >> BAM_SHIFT;
                if (level == 0) continue;

                const auto [anode, cathode] = MATRIX_LUT[row * QNO::LED::LED_MATRIX_COLS + col];
                for (size_t plane = 0; plane < BAM_BITS; plane++) {
                    if ((level & (1U << plane)) != 0U) {
                        cathodes[plane][anode] |= static_cast<uint16_t>(1U << cathode);
                    }
                }
            }
        }

        for (size_t plane = 0; plane < BAM_BITS; plane++) {
            for (uint8_t anode = 0; anode < MATRIX_PINS; anode++) {
                const uint16_t cathode_mask = cathodes[plane][anode];
                if (cathode_mask == 0U) {
                    scan_buf[next][plane][anode] = { .moder = 0U, .bsrr = 0U };
                    continue;
                }

                uint32_t moder = 1U << (2U * anode);
                for (uint8_t pin = 0; pin < MATRIX_PINS; pin++) {
                    if ((cathode_mask & (1U << pin)) != 0U) {
                        moder |= (1U << (2U * pin));
                    }
                }

                scan_buf[next][plane][anode] = {
                    .moder = moder,
                    .bsrr = (1U << anode) | (static_cast<uint32_t>(cathode_mask) << 16U)
                };
            }
        }

        active_buf.store(next, std::memory_order_release);
    }
}

void qno_led_matrix_isr() {
    const uint8_t buf = active_buf.load(std::memory_order_acquire);
    const ScanStep& step = scan_buf[buf][isr_plane][isr_anode];

    GPIOF->MODER &= ~MATRIX_MODER_MASK;
    GPIOF->BSRR = step.bsrr;
    GPIOF->MODER |= step.moder;

    const uint32_t arr = (BASE_SLOT_US << isr_plane) - 1;
    TIM16->ARR = arr;
    if (TIM16->CNT >= arr) {
        TIM16->CNT = 0;
    }

    if (++isr_anode >= MATRIX_PINS) {
        isr_anode = 0;
        if (++isr_plane >= BAM_BITS) {
            isr_plane = 0;
        }
    }
}

namespace QNO::LED {
    void init() {
        if (initialized) return;

        led_mutex.init();

        GPIOF->MODER &= ~MATRIX_MODER_MASK;
        GPIOF->OTYPER &= ~MATRIX_PIN_MASK;
        GPIOF->PUPDR &= ~MATRIX_MODER_MASK;
        GPIOF->OSPEEDR = (GPIOF->OSPEEDR & ~MATRIX_MODER_MASK) | 0x002AAAAAU;

        matrix = {};
        memset(&scan_buf, 0, sizeof(scan_buf));
        active_buf.store(0, std::memory_order_relaxed);
        isr_anode = 0;
        isr_plane = 0;

        HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
        HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
        HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);

        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
        HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);

        __HAL_TIM_SET_COUNTER(&htim16, 0);
        __HAL_TIM_SET_AUTORELOAD(&htim16, BASE_SLOT_US - 1U);
        __HAL_TIM_CLEAR_FLAG(&htim16, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(&htim16);

        initialized = true;
    }

    void matrixUpdate(const LEDMatrix& mat) {
        QNO_CHECK_CRITICAL(initialized, "LED::matrixUpdate: LED not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "LED::matrixUpdate: cannot be called from ISR");

        LockGuard guard(led_mutex);
        if (!guard) return;

        matrix = mat;

        rebuildScanBuffer();
    }

    void setMatrixLED(uint8_t column, uint8_t row, uint8_t pwm) {
        QNO_CHECK_CRITICAL(initialized, "LED::setMatrixLED: LED not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "LED::setMatrixLED: cannot be called from ISR");
        QNO_CHECK_CRITICAL(row < LED_MATRIX_ROWS && column < LED_MATRIX_COLS, "LED::setMatrixLED: coordinates out of bounds");
        if (row >= LED_MATRIX_ROWS || column >= LED_MATRIX_COLS) return;

        LockGuard guard(led_mutex);
        if (!guard) return;

        if (matrix[row][column] == pwm) return;
        matrix[row][column] = pwm;

        rebuildScanBuffer();
    }

    void clearMatrix() {
        QNO_CHECK_CRITICAL(initialized, "LED::clearMatrix: LED not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "LED::clearMatrix: cannot be called from ISR");
        matrixUpdate({});
    }

    void updateRGBLED(RGBLED led, RGBChannels channels) {
        QNO_CHECK_CRITICAL(initialized, "LED::updateRGBLED: LED not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "LED::updateRGBLED: cannot be called from ISR");
        QNO_CHECK_CRITICAL(led == RGBLED::LED3 || led == RGBLED::LED4, "LED::updateRGBLED: invalid RGBLED");
        if (led != RGBLED::LED3 && led != RGBLED::LED4) return;

        QNO::LockGuard guard(led_mutex);
        if (!guard) return;

        TIM_TypeDef* tim = (led == RGBLED::LED3) ? TIM5 : TIM8;
        tim->CCR1 = channels.R;
        tim->CCR2 = channels.G;
        tim->CCR3 = channels.B;
    }
}
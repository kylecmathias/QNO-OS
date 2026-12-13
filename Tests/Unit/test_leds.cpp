#include "doctest.h"
#include "fake_state.hpp"
#include "qno_leds.hpp"

TEST_CASE("LED rejects calls before init") {
    fake_hw.reset();

    QNO::LED::setMatrixLED(0, 0, 255);
    QNO::LED::clearMatrix();
    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { 10, 20, 30 });
    CHECK(fake_hw.criticals.size() == 3U);
}

TEST_CASE("LED init preserves upper GPIOF pins and starts TIM5, TIM8, TIM16") {
    fake_hw.reset();

    // Put sentinel bits on PF11..PF15 (bits 22..31 of MODER/PUPDR/OSPEEDR, bits 11..15 of OTYPER)
    constexpr uint32_t UPPER_MODER = 0xAA800000U;
    constexpr uint32_t UPPER_OTYPER = 0x0000F800U;
    GPIOF->MODER = UPPER_MODER | 0x003FFFFFU;
    GPIOF->OTYPER = UPPER_OTYPER | 0x07FFU;
    GPIOF->PUPDR = UPPER_MODER | 0x003FFFFFU;
    GPIOF->OSPEEDR = UPPER_MODER;

    QNO::LED::init();

    // Lower PF0..PF10 configured cleanly, upper PF11..PF15 completely untouched
    CHECK(GPIOF->MODER == UPPER_MODER);
    CHECK(GPIOF->OTYPER == UPPER_OTYPER);
    CHECK(GPIOF->PUPDR == UPPER_MODER);
    CHECK(GPIOF->OSPEEDR == (UPPER_MODER | 0x002AAAAAU));

    // TIM5 CH1..3, TIM8 CH1N..3N, and TIM16 IT all started
    CHECK(fake_hw.tim5_pwm_running[0]);
    CHECK(fake_hw.tim5_pwm_running[1]);
    CHECK(fake_hw.tim5_pwm_running[2]);
    CHECK(fake_hw.tim8_pwmn_running[0]);
    CHECK(fake_hw.tim8_pwmn_running[1]);
    CHECK(fake_hw.tim8_pwmn_running[2]);
    CHECK(fake_hw.tim16_it_running);
}

TEST_CASE("LED RGB channel updates and bounds/enum guards") {
    fake_hw.reset();
    QNO::LED::init();

    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 12, .G = 34, .B = 56 });
    CHECK(TIM5->CCR1 == 12U);
    CHECK(TIM5->CCR2 == 34U);
    CHECK(TIM5->CCR3 == 56U);

    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, { .R = 200, .G = 150, .B = 100 });
    CHECK(TIM8->CCR1 == 200U);
    CHECK(TIM8->CCR2 == 150U);
    CHECK(TIM8->CCR3 == 100U);

    // Invalid RGBLED enum & out-of-bounds matrix coordinates trigger CRITICAL
    QNO::LED::updateRGBLED(static_cast<QNO::LED::RGBLED>(9), { 1, 2, 3 });
    QNO::LED::setMatrixLED(13, 0, 255);
    QNO::LED::setMatrixLED(0, 8, 255);
    CHECK(fake_hw.criticals.size() == 3U);
}

TEST_CASE("LED matrix BAM scan ISR drives exact Charlieplex pairs and preserves PF11..PF15") {
    fake_hw.reset();
    QNO::LED::init();

    constexpr uint32_t UPPER_SENTINEL = 0xA5C00000U;
    GPIOF->MODER = UPPER_SENTINEL;

    // Pixel (col=0, row=0) -> idx 0 -> {anode=0, cathode=1}, pwm=255 -> 5-bit level 31 (all 5 planes)
    // Pixel (col=1, row=0) -> idx 1 -> {anode=1, cathode=0}, pwm=128 -> 5-bit level 16 (plane 4 ONLY!)
    QNO::LED::LEDMatrix mat{};
    mat[0][0] = 255U;
    mat[0][1] = 128U;
    QNO::LED::matrixUpdate(mat);

    const uint32_t expected_arr[5] = { 23U, 47U, 95U, 191U, 383U };
    int p00_lit_planes = 0;
    int p10_lit_planes = 0;

    // Step through one complete 5-plane x 11-anode frame = 55 ISR calls
    for (int plane = 0; plane < 5; ++plane) {
        for (int anode = 0; anode < 11; ++anode) {
            TIM16->CNT = 0U;
            qno_led_matrix_isr();

            // Upper GPIOF bits must NEVER be clobbered
            CHECK((GPIOF->MODER & ~0x003FFFFFU) == UPPER_SENTINEL);
            // TIM16 ARR must match the plane we just turned ON
            CHECK(TIM16->ARR == expected_arr[plane]);

            const uint32_t lower_moder = GPIOF->MODER & 0x003FFFFFU;
            if (anode == 0) {
                // PF0 HIGH + PF1 LOW, only PF0 & PF1 as output (0b01 at bits 0..1 and 2..3 = 0x05)
                CHECK(lower_moder == 0x00000005U);
                CHECK(GPIOF->BSRR == ((1U << 0U) | (1U << (16U + 1U))));
                ++p00_lit_planes;
            } else if (anode == 1) {
                if (plane == 4) {
                    CHECK(lower_moder == 0x00000005U);
                    CHECK(GPIOF->BSRR == ((1U << 1U) | (1U << (16U + 0U))));
                    ++p10_lit_planes;
                } else {
                    CHECK(lower_moder == 0U);
                    CHECK(GPIOF->BSRR == 0U);
                }
            } else {
                // All other anodes completely dark (Hi-Z)
                CHECK(lower_moder == 0U);
                CHECK(GPIOF->BSRR == 0U);
            }
        }
    }

    CHECK(p00_lit_planes == 5);
    CHECK(p10_lit_planes == 1);

    // clearMatrix turns every step back to Hi-Z
    QNO::LED::clearMatrix();
    for (int i = 0; i < 55; ++i) {
        qno_led_matrix_isr();
        CHECK((GPIOF->MODER & 0x003FFFFFU) == 0U);
        CHECK((GPIOF->MODER & ~0x003FFFFFU) == UPPER_SENTINEL);
    }
}

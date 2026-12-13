#include "doctest.h"
#include "fake_state.hpp"
#include "gpdma.h"
#include "qno_gpio.hpp"
#include "qno_signal.hpp"

#include <algorithm>

TEST_CASE("Signal rejects calls before init") {
    fake_hw.reset();

    QNO::Signal::initIn(QNO::A0);
    CHECK(QNO::Signal::analogIn(QNO::A0) == QNO::Signal::ADC_INVALID);
    QNO::Signal::analogOut(QNO::A0, 1000U);
    QNO::Signal::PWMGenerator(QNO::D3, QNO::Signal::PWM_DUTY_50, 1000U);
    CHECK(fake_hw.criticals.size() == 4U);
}

TEST_CASE("Signal ADC input calibration, channel selection, and error handling") {
    fake_hw.reset();
    QNO::GPIO::init();
    QNO::Signal::init();

    // Non-ADC pin rejected
    QNO::Signal::initIn(QNO::D2);
    CHECK(QNO::Signal::analogIn(QNO::D2) == QNO::Signal::ADC_INVALID);
    CHECK(fake_hw.criticals.size() == 2U);

    fake_hw.clearLogs();
    fake_hw.adc_value = 12345U;
    QNO::Signal::initIn(QNO::A2);
    CHECK(fake_hw.adc_calibrated);
    CHECK(fake_hw.last_adc_channel == ADC_CHANNEL_11);
    CHECK(QNO::Signal::analogIn(QNO::A2) == 12345U);

    // Conversion timeout returns ADC_INVALID and logs WARN
    fake_hw.adc_poll_status = HAL_TIMEOUT;
    CHECK(QNO::Signal::analogIn(QNO::A2) == QNO::Signal::ADC_INVALID);
    CHECK(fake_hw.warnings.size() == 1U);
}

TEST_CASE("Signal DAC output, clamping, and CORDIC waveform generator") {
    fake_hw.reset();
    QNO::GPIO::init();
    QNO::Signal::init();

    // Non-DAC pin rejected
    QNO::Signal::initOut(QNO::A2, 1000U);
    CHECK(fake_hw.criticals.size() == 1U);

    // Clamping > DAC_12_MAX logs WARN and writes 4095
    fake_hw.clearLogs();
    QNO::Signal::initOut(QNO::A0, 5000U);
    CHECK(fake_hw.warnings.size() == 1U);
    CHECK(fake_hw.dac_started[0]);
    CHECK(fake_hw.dac_value[0] == QNO::Signal::DAC_12_MAX);

    QNO::Signal::analogOut(QNO::A0, 2048U);
    CHECK(fake_hw.dac_value[0] == 2048U);

    // Sine wave via CORDIC + TIM7 + circular DMA
    fake_hw.clearLogs();
    QNO::Signal::analogGenerator(QNO::A0, QNO::Signal::Waveform::SINE, 1000U, QNO::Signal::DAC_12_MAX, 0.0f, 0.0f);
    CHECK(fake_hw.cordic_configured);
    CHECK(fake_hw.cordic_calc_calls == 1);
    CHECK(fake_hw.dac_dma_active[0]);
    CHECK(fake_hw.tim7_running);
    CHECK(fake_hw.dac_trigger[0] == DAC_TRIGGER_T7_TRGO);
    REQUIRE(handle_GPDMA1_Channel4.linked_queue != nullptr);
    REQUIRE(handle_GPDMA1_Channel4.linked_queue->head != nullptr);
    CHECK(handle_GPDMA1_Channel4.linked_queue->head->cfg.Init.TransferAllocatedPort ==
          (DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1));
    CHECK(handle_GPDMA1_Channel4.linked_queue->head->cfg.Init.SrcDataWidth == DMA_SRC_DATAWIDTH_WORD);
    CHECK(handle_GPDMA1_Channel4.linked_queue->head->cfg.Init.DestDataWidth == DMA_DEST_DATAWIDTH_WORD);
    REQUIRE(fake_hw.dac_dma_samples[0].size() == 256U);

    // Check sine wave spans full [0, 4095] range and starts near midpoint (~2048)
    const auto [min_it, max_it] = std::minmax_element(fake_hw.dac_dma_samples[0].begin(), fake_hw.dac_dma_samples[0].end());
    CHECK(*min_it <= 2U);
    CHECK(*max_it >= 4093U);
    CHECK(fake_hw.dac_dma_samples[0][0] >= 2046U);
    CHECK(fake_hw.dac_dma_samples[0][0] <= 2050U);

    // Calling initIn on A0 automatically stops the DAC generator and TIM7
    QNO::Signal::initIn(QNO::A0);
    CHECK_FALSE(fake_hw.dac_dma_active[0]);
    CHECK_FALSE(fake_hw.tim7_running);

    // Square wave with massive positive offset clamps cleanly at 4095
    QNO::Signal::analogGenerator(QNO::A1, QNO::Signal::Waveform::SQUARE, 500U, 2000U, 0.0f, 5000.0f);
    REQUIRE(!fake_hw.dac_dma_samples[1].empty());
    for (uint16_t s : fake_hw.dac_dma_samples[1]) {
        CHECK(s == QNO::Signal::DAC_12_MAX);
    }

    QNO::Signal::stopAnalogGenerator(QNO::A1);
    CHECK_FALSE(fake_hw.dac_dma_active[1]);
    CHECK_FALSE(fake_hw.tim7_running);
}

TEST_CASE("Signal PWM generator, sibling rescaling, complementary channels, and stop") {
    fake_hw.reset();
    QNO::GPIO::init();
    QNO::Signal::init();

    // Non-PWM pin rejected
    QNO::Signal::PWMGenerator(QNO::D2, QNO::Signal::PWM_DUTY_50, 1000U);
    CHECK(fake_hw.criticals.size() == 1U);

    // D9 (TIM4_CH3) and D10 (TIM4_CH4) share TIM4
    fake_hw.clearLogs();
    QNO::Signal::PWMGenerator(QNO::D9, QNO::Signal::PWM_DUTY_50, 10000U); // 160 MHz / 10 kHz = 16000 -> ARR = 15999
    CHECK(fake_hw.tim4_pwm_running[2]);
    CHECK(TIM4->PSC == 0U);
    CHECK(TIM4->ARR == 15999U);
    CHECK(TIM4->CCR3 == 8000U);

    // Start sibling D10 at 25% duty with a NEW frequency (20 kHz -> ARR = 7999)
    // D9's CCR3 must automatically rescale from 8000 -> 4000!
    QNO::Signal::PWMGenerator(QNO::D10, 0x40000000U, 20000U);
    CHECK(fake_hw.tim4_pwm_running[3]);
    CHECK(TIM4->ARR == 7999U);
    CHECK(TIM4->CCR3 == 4000U);
    CHECK(TIM4->CCR4 == 2000U);

    // D11 uses TIM1 complementary channel CH3N
    QNO::Signal::PWMGenerator(QNO::D11, QNO::Signal::PWM_DUTY_MAX, 5000U);
    CHECK(fake_hw.tim1_pwmn_running[2]);
    CHECK(TIM1->CCR3 == TIM1->ARR + 1U);

    // Frequency == 0 stops PWM cleanly
    QNO::Signal::PWMGenerator(QNO::D11, QNO::Signal::PWM_DUTY_50, 0U);
    CHECK_FALSE(fake_hw.tim1_pwmn_running[2]);

    QNO::Signal::stopPWMGenerator(QNO::D9);
    CHECK_FALSE(fake_hw.tim4_pwm_running[2]);
}

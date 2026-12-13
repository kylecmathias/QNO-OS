#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "FreeRTOS.h"
#include "task.h"
#include "stm32u5xx_hal.h"

struct FakeFatalException : public std::runtime_error {
    explicit FakeFatalException(const std::string& msg) : std::runtime_error(msg) {}
};

struct FakeHaltException : public std::runtime_error {
    FakeHaltException() : std::runtime_error("QNO::Panic::halt") {}
};

struct FakeResetException : public std::runtime_error {
    FakeResetException() : std::runtime_error("NVIC_SystemReset") {}
};

struct FakeGpioInitRecord {
    GPIO_TypeDef* port = nullptr;
    GPIO_InitTypeDef cfg{};
};

struct FakeHW {
    // Hardware register blocks
    SCB_Type scb{};
    RCC_TypeDef rcc{};
    GPIO_TypeDef gpioa{}, gpiob{}, gpioc{}, gpiod{}, gpioe{}, gpiof{}, gpiog{}, gpioh{};
    TIM_TypeDef tim1{}, tim2{}, tim3{}, tim4{}, tim5{}, tim7{}, tim8{}, tim16{};
    DAC_TypeDef dac1{};
    USART_TypeDef lpuart1{}, usart1{};
    SPI_TypeDef spi3{};

    // CPU & FreeRTOS fake state
    uint32_t ipsr = 0U;
    bool irq_disabled = false;
    bool reset_called = false;
    bool throw_on_reset = true;
    BaseType_t scheduler_state = taskSCHEDULER_RUNNING;
    int tasks_created = 0;
    std::string current_task_name = "test_task";
    size_t free_heap_bytes = 65536U;
    size_t min_ever_heap_bytes = 32768U;
    UBaseType_t stack_high_water_words = 512U;
    std::array<uint32_t, 3> uid = { 0x11223344U, 0x55667788U, 0x99AABBCCU };
    uint32_t pclk1_hz = 160000000U;
    uint32_t pclk2_hz = 160000000U;

    // RTC state
    std::array<uint32_t, 32> rtc_bkp{};
    RTC_TimeTypeDef rtc_time{};
    RTC_DateTypeDef rtc_date{};
    HAL_StatusTypeDef rtc_set_time_status = HAL_OK;
    HAL_StatusTypeDef rtc_set_date_status = HAL_OK;
    int rtc_set_calls = 0;

    // GPIO / EXTI / NVIC state
    std::vector<FakeGpioInitRecord> gpio_inits;
    int gpio_deinit_calls = 0;
    std::array<bool, 64> nvic_enabled{};
    std::array<uint32_t, 64> nvic_priority{};
    uint16_t exti_cleared_rising = 0U;
    uint16_t exti_cleared_falling = 0U;

    // ADC / DAC / CORDIC / TIM state
    bool adc_calibrated = false;
    uint32_t last_adc_channel = 0U;
    uint32_t adc_value = 0U;
    HAL_StatusTypeDef adc_start_status = HAL_OK;
    HAL_StatusTypeDef adc_poll_status = HAL_OK;

    std::array<uint32_t, 2> dac_value{};
    std::array<bool, 2> dac_started{};
    std::array<bool, 2> dac_dma_active{};
    std::array<uint32_t, 2> dac_trigger{};
    std::array<std::vector<uint16_t>, 2> dac_dma_samples;

    bool cordic_configured = false;
    int cordic_calc_calls = 0;

    bool tim7_running = false;
    bool tim16_it_running = false;
    std::array<bool, 4> tim5_pwm_running{};
    std::array<bool, 4> tim8_pwmn_running{};
    std::array<bool, 4> tim1_pwm_running{};
    std::array<bool, 4> tim1_pwmn_running{};
    std::array<bool, 4> tim3_pwm_running{};
    std::array<bool, 4> tim4_pwm_running{};

    // LPUART1 / Bridge fake state
    std::vector<std::vector<uint8_t>> lpuart_tx_frames;
    std::function<void(std::span<const uint8_t>)> on_lpuart_tx;
    HAL_StatusTypeDef lpuart_tx_status = HAL_OK;
    uint8_t* lpuart_rx_dst = nullptr;
    bool lpuart_rx_armed = false;

    // SPI3 / Rail fake state
    const uint8_t* spi3_tx_src = nullptr;
    uint8_t* spi3_rx_dst = nullptr;
    uint16_t spi3_dma_size = 0U;
    bool spi3_dma_armed = false;
    int spi3_dma_arm_calls = 0;
    std::function<void()> on_sem_wait;

    // Logging / Panic capture
    std::vector<std::string> logs;
    std::vector<std::string> warnings;
    std::vector<std::string> criticals;
    std::vector<std::string> fatals;
    std::string panic_output;

    void reset();
    void feedLpuartRx(std::span<const uint8_t> bytes);
    std::vector<uint8_t> clockSpi3(std::span<const uint8_t> mosi_slot);
    void clearLogs() {
        logs.clear();
        warnings.clear();
        criticals.clear();
        fatals.clear();
        panic_output.clear();
    }
};

extern FakeHW fake_hw;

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
    SPI_TypeDef spi2{}, spi3{};
    I2C_TypeDef i2c2{}, i2c4{};
    FDCAN_GlobalTypeDef fdcan1{};
    SAI_Block_TypeDef sai1_a{};
    PSSI_TypeDef pssi{};

    // CPU & FreeRTOS fake state
    uint32_t ipsr = 0U;
    bool irq_disabled = false;
    bool reset_called = false;
    bool throw_on_reset = true;
    BaseType_t scheduler_state = taskSCHEDULER_RUNNING;
    int tasks_created = 0;
    int tasks_deleted = 0;
    int tasks_suspended = 0;
    int tasks_resumed = 0;
    int task_yield_calls = 0;
    uint32_t last_delay_ticks = 0U;
    TaskHandle_t current_task_handle = nullptr;
    TaskFunction_t last_task_fn = nullptr;
    void* last_task_param = nullptr;
    TaskHandle_t last_task_handle = nullptr;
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

    // SPI2 master fake state
    int spi2_init_calls = 0;
    HAL_StatusTypeDef spi2_init_status = HAL_OK;
    HAL_StatusTypeDef spi2_xfer_status = HAL_OK;
    int spi2_fail_after = -1; //if >= 0, fail when spi2_xfer_calls reaches this count
    int spi2_xfer_calls = 0;
    int spi2_dma_calls = 0;
    int spi2_abort_calls = 0;
    bool spi2_dma_auto_complete = false; //true = fire completion ISR immediately (for sync DMA tests)
    bool spi2_dma_pending = false;
    uint8_t spi2_dma_op = 0U; //1=TX, 2=RX, 3=TXRX
    std::vector<uint8_t> spi2_tx_log;
    std::vector<uint8_t> spi2_rx_queue;
    size_t spi2_rx_pos = 0U;
    std::function<void(std::span<const uint8_t>, std::span<uint8_t>)> on_spi2_xfer;

    // I2C2 (idx 0) & I2C4 (idx 1) fake state
    struct FakeI2cBus {
        int init_calls = 0;
        int deinit_calls = 0;
        int dma_calls = 0;
        int poll_calls = 0;
        int abort_calls = 0;
        HAL_StatusTypeDef xfer_status = HAL_OK;
        bool dma_auto_complete = false;
        bool dma_pending = false;
        uint8_t dma_op = 0U; //1=MasterTx, 2=MasterRx, 3=MemTx, 4=MemRx
        uint16_t last_dev_addr = 0U;
        uint16_t last_mem_addr = 0U;
        uint16_t last_mem_size = 0U;
        std::array<bool, 128> present{};
        std::vector<uint8_t> tx_log;
        std::vector<uint8_t> rx_queue;
        size_t rx_pos = 0U;
    };
    FakeI2cBus i2c_bus[2]{};

    // USART1 fake state
    int usart1_init_calls = 0;
    int usart1_poll_tx_calls = 0;
    int usart1_dma_tx_calls = 0;
    int usart1_abort_tx_calls = 0;
    HAL_StatusTypeDef usart1_tx_status = HAL_OK;
    bool usart1_tx_dma_auto_complete = false;
    bool usart1_tx_dma_pending = false;
    std::vector<uint8_t> usart1_tx_log;
    uint8_t* usart1_rx_buf = nullptr;
    uint16_t usart1_rx_cap = 0U;
    bool usart1_rx_armed = false;

    // FDCAN1 fake state
    struct FakeCanMsg {
        FDCAN_RxHeaderTypeDef hdr{};
        std::array<uint8_t, 64> data{};
    };
    int fdcan_init_calls = 0;
    int fdcan_start_calls = 0;
    int fdcan_stop_calls = 0;
    bool fdcan_running = false;
    uint32_t fdcan_tx_free = 3U;
    uint32_t fdcan_non_match_std = FDCAN_ACCEPT_IN_RX_FIFO0;
    FDCAN_ProtocolStatusTypeDef fdcan_proto_status{};
    FDCAN_ErrorCountersTypeDef fdcan_err_counters{};
    std::vector<FDCAN_FilterTypeDef> fdcan_filters;
    std::vector<std::pair<FDCAN_TxHeaderTypeDef, std::array<uint8_t, 64>>> fdcan_tx_log;
    std::vector<FakeCanMsg> fdcan_rx_fifo[2];

    // SAI1 fake state
    int sai_init_calls = 0;
    int sai_dma_start_calls = 0;
    int sai_dma_stop_calls = 0;
    int sai_dma_pause_calls = 0;
    int sai_dma_resume_calls = 0;
    int sai_poll_read_calls = 0;
    uint8_t* sai_dma_buf = nullptr;
    uint16_t sai_dma_size = 0U;
    bool sai_dma_running = false;
    std::vector<uint8_t> sai_rx_queue;
    size_t sai_rx_pos = 0U;

    // PSSI fake state
    int pssi_init_calls = 0;
    int pssi_dma_reinit_calls = 0;
    int pssi_poll_rx_calls = 0;
    int pssi_poll_tx_calls = 0;
    int pssi_dma_rx_calls = 0;
    int pssi_dma_tx_calls = 0;
    int pssi_abort_calls = 0;
    HAL_StatusTypeDef pssi_xfer_status = HAL_OK;
    bool pssi_dma_auto_complete = false;
    bool pssi_dma_pending = false;
    bool pssi_dma_is_tx = false;
    std::vector<uint8_t> pssi_tx_log;
    std::vector<uint8_t> pssi_rx_queue;
    size_t pssi_rx_pos = 0U;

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
    void completeSpi2Dma(bool ok = true);
    void completeI2cDma(int bus_idx, bool ok = true);
    void feedUsart1Rx(std::span<const uint8_t> bytes, bool idle = true);
    void completeUsart1TxDma(bool ok = true);
    void injectCanRx(uint32_t fifo, const FDCAN_RxHeaderTypeDef& hdr, std::span<const uint8_t> data);
    void notifyCanTxEmpty();
    void triggerSaiHalf(std::span<const uint8_t> samples);
    void triggerSaiFull(std::span<const uint8_t> samples);
    void triggerSaiError();
    void completePssiDma(bool ok = true);
    void runLastTask();
    void clearLogs() {
        logs.clear();
        warnings.clear();
        criticals.clear();
        fatals.clear();
        panic_output.clear();
    }
};

extern FakeHW fake_hw;

#include "fake_state.hpp"
#include "qno_hooks.hpp"
#include "qno_logging.hpp"

#include "adc.h"
#include "cordic.h"
#include "dac.h"
#include "gpdma.h"
#include "rtc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#include <cmath>
#include <cstdio>

FakeHW fake_hw{};

SCB_Type* SCB = &fake_hw.scb;
RCC_TypeDef* RCC = &fake_hw.rcc;
GPIO_TypeDef* GPIOA = &fake_hw.gpioa;
GPIO_TypeDef* GPIOB = &fake_hw.gpiob;
GPIO_TypeDef* GPIOC = &fake_hw.gpioc;
GPIO_TypeDef* GPIOD = &fake_hw.gpiod;
GPIO_TypeDef* GPIOE = &fake_hw.gpioe;
GPIO_TypeDef* GPIOF = &fake_hw.gpiof;
GPIO_TypeDef* GPIOG = &fake_hw.gpiog;
GPIO_TypeDef* GPIOH = &fake_hw.gpioh;
TIM_TypeDef* TIM1 = &fake_hw.tim1;
TIM_TypeDef* TIM2 = &fake_hw.tim2;
TIM_TypeDef* TIM3 = &fake_hw.tim3;
TIM_TypeDef* TIM4 = &fake_hw.tim4;
TIM_TypeDef* TIM5 = &fake_hw.tim5;
TIM_TypeDef* TIM7 = &fake_hw.tim7;
TIM_TypeDef* TIM8 = &fake_hw.tim8;
TIM_TypeDef* TIM16 = &fake_hw.tim16;
DAC_TypeDef* DAC1 = &fake_hw.dac1;
USART_TypeDef* LPUART1 = &fake_hw.lpuart1;
USART_TypeDef* USART1 = &fake_hw.usart1;
SPI_TypeDef* SPI3 = &fake_hw.spi3;

TIM_HandleTypeDef htim2{ TIM2, {} };
TIM_HandleTypeDef htim5{ TIM5, {} };
TIM_HandleTypeDef htim7{ TIM7, {} };
TIM_HandleTypeDef htim8{ TIM8, {} };
TIM_HandleTypeDef htim16{ TIM16, {} };
RTC_HandleTypeDef hrtc{ nullptr };
ADC_HandleTypeDef hadc1{ nullptr };
DAC_HandleTypeDef hdac1{ DAC1, nullptr, nullptr };
CORDIC_HandleTypeDef hcordic{ nullptr };
DMA_HandleTypeDef handle_GPDMA1_Channel4{};
DMA_HandleTypeDef handle_GPDMA1_Channel5{};
UART_HandleTypeDef hlpuart1{ LPUART1 };
UART_HandleTypeDef huart1{ USART1 };
SPI_HandleTypeDef hspi3{ SPI3 };

void FakeHW::reset() {
    *this = FakeHW{};
    htim2 = { TIM2, {} };
    htim5 = { TIM5, {} };
    htim7 = { TIM7, {} };
    htim8 = { TIM8, {} };
    htim16 = { TIM16, {} };
    hdac1 = { DAC1, nullptr, nullptr };
    handle_GPDMA1_Channel4 = {};
    handle_GPDMA1_Channel5 = {};
    hlpuart1 = { LPUART1 };
    huart1 = { USART1 };
    hspi3 = { SPI3 };
}

void FakeHW::feedLpuartRx(std::span<const uint8_t> bytes) {
    const uint32_t saved_ipsr = ipsr;
    ipsr = 30U; // Simulate LPUART1_IRQn active in ISR context
    for (uint8_t b : bytes) {
        if (!lpuart_rx_armed || lpuart_rx_dst == nullptr) {
            break;
        }
        *lpuart_rx_dst = b;
        lpuart_rx_armed = false;
        HAL_UART_RxCpltCallback(&hlpuart1);
    }
    ipsr = saved_ipsr;
}

std::vector<uint8_t> FakeHW::clockSpi3(std::span<const uint8_t> mosi_slot) {
    std::vector<uint8_t> miso;
    if (!spi3_dma_armed || spi3_tx_src == nullptr || spi3_rx_dst == nullptr || spi3_dma_size == 0U) {
        return miso;
    }
    const size_t n = spi3_dma_size;
    miso.assign(spi3_tx_src, spi3_tx_src + n);
    std::fill(spi3_rx_dst, spi3_rx_dst + n, 0U);
    const size_t copy_len = (mosi_slot.size() < n) ? mosi_slot.size() : n;
    for (size_t i = 0U; i < copy_len; ++i) {
        spi3_rx_dst[i] = mosi_slot[i];
    }
    spi3_dma_armed = false;

    const uint32_t saved_ipsr = ipsr;
    ipsr = 35U; // Simulate SPI3_IRQn active in ISR context
    HAL_SPI_TxRxCpltCallback(&hspi3);
    ipsr = saved_ipsr;
    return miso;
}

// ---- Fake Logging & Panic ----
namespace Logging {
    void init() {}
    void LOG(const char* text) { fake_hw.logs.emplace_back(text ? text : "<null>"); }
    void WARN(const char* text) { fake_hw.warnings.emplace_back(text ? text : "<null>"); }
    void CRITICAL(const char* text) { fake_hw.criticals.emplace_back(text ? text : "<null>"); }
    [[noreturn]] void FATAL(const char* text) {
        const std::string msg = text ? text : "<null>";
        fake_hw.fatals.push_back(msg);
        throw FakeFatalException(msg);
    }
}

namespace QNO::Panic {
    void putc(char c) { fake_hw.panic_output.push_back(c); }
    void puts(const char* s) {
        if (s != nullptr) fake_hw.panic_output.append(s);
    }
    void putsBounded(const char* s, size_t max_len) {
        if (s == nullptr) {
            puts("<unknown>");
            return;
        }
        for (size_t i = 0; i < max_len && s[i] != '\0'; ++i) {
            putc(s[i]);
        }
    }
    void putUint(size_t value) {
        fake_hw.panic_output.append(std::to_string(value));
    }
    void putHex(uint32_t value) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "0x%08X", static_cast<unsigned>(value));
        fake_hw.panic_output.append(buf);
    }
    void flush() {}
    [[noreturn]] void halt() { throw FakeHaltException(); }
}

// ---- Fake FreeRTOS ----
extern "C" {
    void* pvPortMalloc(size_t xWantedSize) {
        static uint8_t dummy_block = 0;
        return (xWantedSize > 0U) ? static_cast<void*>(&dummy_block) : nullptr;
    }
    void vPortFree(void*) {}
    size_t xPortGetFreeHeapSize(void) { return fake_hw.free_heap_bytes; }
    size_t xPortGetMinimumEverFreeHeapSize(void) { return fake_hw.min_ever_heap_bytes; }
    void xPortResetHeapMinimumEverFreeHeapSize(void) { fake_hw.min_ever_heap_bytes = fake_hw.free_heap_bytes; }
    BaseType_t xTaskGetSchedulerState(void) { return fake_hw.scheduler_state; }
    char* pcTaskGetName(TaskHandle_t) { return fake_hw.current_task_name.data(); }
    UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return fake_hw.stack_high_water_words; }

    TaskHandle_t xTaskCreateStatic(TaskFunction_t, const char*, uint32_t,
                                   void*, UBaseType_t, StackType_t*, StaticTask_t* pxTaskBuffer) {
        ++fake_hw.tasks_created;
        return pxTaskBuffer;
    }

    SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* pxMutexBuffer) {
        if (pxMutexBuffer == nullptr) return nullptr;
        pxMutexBuffer->count = 1U;
        pxMutexBuffer->max_count = 1U;
        pxMutexBuffer->is_mutex = true;
        pxMutexBuffer->active = true;
        return pxMutexBuffer;
    }

    SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* pxSemaphoreBuffer) {
        if (pxSemaphoreBuffer == nullptr) return nullptr;
        pxSemaphoreBuffer->count = 0U;
        pxSemaphoreBuffer->max_count = 1U;
        pxSemaphoreBuffer->is_mutex = false;
        pxSemaphoreBuffer->active = true;
        return pxSemaphoreBuffer;
    }

    SemaphoreHandle_t xSemaphoreCreateCountingStatic(UBaseType_t uxMaxCount, UBaseType_t uxInitialCount, StaticSemaphore_t* pxSemaphoreBuffer) {
        if (pxSemaphoreBuffer == nullptr || uxMaxCount == 0U || uxInitialCount > uxMaxCount) return nullptr;
        pxSemaphoreBuffer->count = uxInitialCount;
        pxSemaphoreBuffer->max_count = uxMaxCount;
        pxSemaphoreBuffer->is_mutex = false;
        pxSemaphoreBuffer->active = true;
        return pxSemaphoreBuffer;
    }

    BaseType_t xSemaphoreTake(SemaphoreHandle_t xSemaphore, TickType_t xTicksToWait) {
        if (xSemaphore == nullptr || !xSemaphore->active) return pdFALSE;
        if (xSemaphore->count == 0U && xTicksToWait > 0U && fake_hw.on_sem_wait) {
            auto hook = fake_hw.on_sem_wait;
            hook();
        }
        if (xSemaphore->count == 0U) return pdFALSE;
        --xSemaphore->count;
        return pdTRUE;
    }

    BaseType_t xSemaphoreGive(SemaphoreHandle_t xSemaphore) {
        if (xSemaphore == nullptr || !xSemaphore->active || xSemaphore->count >= xSemaphore->max_count) return pdFALSE;
        ++xSemaphore->count;
        return pdTRUE;
    }

    BaseType_t xSemaphoreTakeFromISR(SemaphoreHandle_t xSemaphore, BaseType_t* pxHigherPriorityTaskWoken) {
        if (pxHigherPriorityTaskWoken) *pxHigherPriorityTaskWoken = pdFALSE;
        return xSemaphoreTake(xSemaphore, 0U);
    }

    BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t xSemaphore, BaseType_t* pxHigherPriorityTaskWoken) {
        if (pxHigherPriorityTaskWoken) *pxHigherPriorityTaskWoken = pdFALSE;
        return xSemaphoreGive(xSemaphore);
    }

    void vSemaphoreDelete(SemaphoreHandle_t xSemaphore) {
        if (xSemaphore != nullptr) {
            xSemaphore->active = false;
        }
    }

    // ---- Fake CMSIS / RCC / System ----
    uint32_t __get_IPSR(void) { return fake_hw.ipsr; }
    void __disable_irq(void) { fake_hw.irq_disabled = true; }
    void NVIC_SystemReset(void) {
        fake_hw.reset_called = true;
        if (fake_hw.throw_on_reset) {
            throw FakeResetException();
        }
    }

    uint32_t HAL_RCC_GetPCLK1Freq(void) { return fake_hw.pclk1_hz; }
    uint32_t HAL_RCC_GetPCLK2Freq(void) { return fake_hw.pclk2_hz; }
    uint32_t HAL_GetUIDw0(void) { return fake_hw.uid[0]; }
    uint32_t HAL_GetUIDw1(void) { return fake_hw.uid[1]; }
    uint32_t HAL_GetUIDw2(void) { return fake_hw.uid[2]; }

    // ---- Fake GPIO / EXTI / NVIC ----
    void HAL_GPIO_Init(GPIO_TypeDef* GPIOx, const GPIO_InitTypeDef* GPIO_Init) {
        if (GPIOx == nullptr || GPIO_Init == nullptr) return;
        fake_hw.gpio_inits.push_back({ GPIOx, *GPIO_Init });
    }

    void HAL_GPIO_DeInit(GPIO_TypeDef*, uint32_t) {
        ++fake_hw.gpio_deinit_calls;
    }

    void HAL_GPIO_WritePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState) {
        if (GPIOx == nullptr) return;
        if (PinState == GPIO_PIN_SET) {
            GPIOx->ODR |= GPIO_Pin;
        } else {
            GPIOx->ODR &= ~static_cast<uint32_t>(GPIO_Pin);
        }
    }

    GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin) {
        if (GPIOx == nullptr) return GPIO_PIN_RESET;
        return ((GPIOx->IDR & GPIO_Pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    }

    void HAL_GPIO_TogglePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin) {
        if (GPIOx == nullptr) return;
        GPIOx->ODR ^= GPIO_Pin;
    }

    __attribute__((weak)) void HAL_GPIO_EXTI_Rising_Callback(uint16_t) {}
    __attribute__((weak)) void HAL_GPIO_EXTI_Falling_Callback(uint16_t) {}

    void HAL_GPIO_EXTI_IRQHandler(uint16_t GPIO_Pin) {
        HAL_GPIO_EXTI_Rising_Callback(GPIO_Pin);
    }

    void HAL_NVIC_SetPriority(IRQn_Type IRQn, uint32_t PreemptPriority, uint32_t) {
        const auto idx = static_cast<size_t>(IRQn);
        if (idx < fake_hw.nvic_priority.size()) fake_hw.nvic_priority[idx] = PreemptPriority;
    }

    void HAL_NVIC_EnableIRQ(IRQn_Type IRQn) {
        const auto idx = static_cast<size_t>(IRQn);
        if (idx < fake_hw.nvic_enabled.size()) fake_hw.nvic_enabled[idx] = true;
    }

    void HAL_NVIC_DisableIRQ(IRQn_Type IRQn) {
        const auto idx = static_cast<size_t>(IRQn);
        if (idx < fake_hw.nvic_enabled.size()) fake_hw.nvic_enabled[idx] = false;
    }

    void HAL_NVIC_ClearPendingIRQ(IRQn_Type) {}

    void fake_exti_clear_rising(uint16_t mask) { fake_hw.exti_cleared_rising |= mask; }
    void fake_exti_clear_falling(uint16_t mask) { fake_hw.exti_cleared_falling |= mask; }

    // ---- Fake RTC ----
    uint32_t HAL_RTCEx_BKUPRead(RTC_HandleTypeDef*, uint32_t BackupRegister) {
        return (BackupRegister < fake_hw.rtc_bkp.size()) ? fake_hw.rtc_bkp[BackupRegister] : 0U;
    }

    void HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef*, uint32_t BackupRegister, uint32_t Data) {
        if (BackupRegister < fake_hw.rtc_bkp.size()) fake_hw.rtc_bkp[BackupRegister] = Data;
    }

    HAL_StatusTypeDef HAL_RTC_SetTime(RTC_HandleTypeDef*, RTC_TimeTypeDef* sTime, uint32_t) {
        ++fake_hw.rtc_set_calls;
        if (fake_hw.rtc_set_time_status != HAL_OK) return fake_hw.rtc_set_time_status;
        if (sTime != nullptr) fake_hw.rtc_time = *sTime;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_RTC_SetDate(RTC_HandleTypeDef*, RTC_DateTypeDef* sDate, uint32_t) {
        if (fake_hw.rtc_set_date_status != HAL_OK) return fake_hw.rtc_set_date_status;
        if (sDate != nullptr) fake_hw.rtc_date = *sDate;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_RTC_GetTime(RTC_HandleTypeDef*, RTC_TimeTypeDef* sTime, uint32_t) {
        if (sTime != nullptr) *sTime = fake_hw.rtc_time;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_RTC_GetDate(RTC_HandleTypeDef*, RTC_DateTypeDef* sDate, uint32_t) {
        if (sDate != nullptr) *sDate = fake_hw.rtc_date;
        return HAL_OK;
    }

    // ---- Fake TIM ----
    static size_t timChIdx(uint32_t ch) { return (ch / 4U) & 3U; }

    void fake_tim_set_compare(TIM_HandleTypeDef* htim, uint32_t ch, uint32_t val) {
        if (htim == nullptr || htim->Instance == nullptr) return;
        switch (ch) {
            case TIM_CHANNEL_1: htim->Instance->CCR1 = val; break;
            case TIM_CHANNEL_2: htim->Instance->CCR2 = val; break;
            case TIM_CHANNEL_3: htim->Instance->CCR3 = val; break;
            case TIM_CHANNEL_4: htim->Instance->CCR4 = val; break;
            default: break;
        }
    }

    void fake_rcc_tim_clk_enable(uint32_t) {}

    HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef* htim) {
        if (htim && htim->Instance == TIM7) fake_hw.tim7_running = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_Base_Stop(TIM_HandleTypeDef* htim) {
        if (htim && htim->Instance == TIM7) fake_hw.tim7_running = false;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* htim) {
        if (htim && htim->Instance == TIM16) fake_hw.tim16_it_running = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef* htim) {
        if (htim && htim->Instance) {
            htim->Instance->PSC = htim->Init.Prescaler;
            htim->Instance->ARR = htim->Init.Period;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef* htim, const TIM_OC_InitTypeDef* sConfig, uint32_t Channel) {
        if (htim && sConfig) fake_tim_set_compare(htim, Channel, sConfig->Pulse);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef* htim, uint32_t Channel) {
        if (!htim || !htim->Instance) return HAL_ERROR;
        const size_t idx = timChIdx(Channel);
        if (htim->Instance == TIM1) fake_hw.tim1_pwm_running[idx] = true;
        else if (htim->Instance == TIM3) fake_hw.tim3_pwm_running[idx] = true;
        else if (htim->Instance == TIM4) fake_hw.tim4_pwm_running[idx] = true;
        else if (htim->Instance == TIM5) fake_hw.tim5_pwm_running[idx] = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef* htim, uint32_t Channel) {
        if (!htim || !htim->Instance) return HAL_ERROR;
        const size_t idx = timChIdx(Channel);
        if (htim->Instance == TIM1) fake_hw.tim1_pwm_running[idx] = false;
        else if (htim->Instance == TIM3) fake_hw.tim3_pwm_running[idx] = false;
        else if (htim->Instance == TIM4) fake_hw.tim4_pwm_running[idx] = false;
        else if (htim->Instance == TIM5) fake_hw.tim5_pwm_running[idx] = false;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef* htim, uint32_t Channel) {
        if (!htim || !htim->Instance) return HAL_ERROR;
        const size_t idx = timChIdx(Channel);
        if (htim->Instance == TIM1) fake_hw.tim1_pwmn_running[idx] = true;
        else if (htim->Instance == TIM8) fake_hw.tim8_pwmn_running[idx] = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_TIMEx_PWMN_Stop(TIM_HandleTypeDef* htim, uint32_t Channel) {
        if (!htim || !htim->Instance) return HAL_ERROR;
        const size_t idx = timChIdx(Channel);
        if (htim->Instance == TIM1) fake_hw.tim1_pwmn_running[idx] = false;
        else if (htim->Instance == TIM8) fake_hw.tim8_pwmn_running[idx] = false;
        return HAL_OK;
    }

    // ---- Fake ADC / DAC / CORDIC / GPDMA ----
    HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*, uint32_t, uint32_t) {
        fake_hw.adc_calibrated = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef*, const ADC_ChannelConfTypeDef* sConfig) {
        if (sConfig) fake_hw.last_adc_channel = sConfig->Channel;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef*) { return fake_hw.adc_start_status; }
    HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef*) { return HAL_OK; }
    HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef*, uint32_t) { return fake_hw.adc_poll_status; }
    uint32_t HAL_ADC_GetValue(const ADC_HandleTypeDef*) { return fake_hw.adc_value; }

    HAL_StatusTypeDef HAL_DAC_ConfigChannel(DAC_HandleTypeDef*, const DAC_ChannelConfTypeDef* sConfig, uint32_t Channel) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        if (sConfig) fake_hw.dac_trigger[idx] = sConfig->DAC_Trigger;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DAC_SetValue(DAC_HandleTypeDef*, uint32_t Channel, uint32_t, uint32_t Data) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        fake_hw.dac_value[idx] = Data;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DAC_Start(DAC_HandleTypeDef*, uint32_t Channel) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        fake_hw.dac_started[idx] = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DAC_Stop(DAC_HandleTypeDef*, uint32_t Channel) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        fake_hw.dac_started[idx] = false;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DAC_Start_DMA(DAC_HandleTypeDef*, uint32_t Channel, const uint32_t* pData, uint32_t Length, uint32_t) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        fake_hw.dac_dma_active[idx] = true;
        fake_hw.dac_dma_samples[idx].resize(Length);
        for (uint32_t i = 0U; i < Length; ++i) {
            fake_hw.dac_dma_samples[idx][i] = static_cast<uint16_t>(pData[i]);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DAC_Stop_DMA(DAC_HandleTypeDef*, uint32_t Channel) {
        const size_t idx = (Channel == DAC_CHANNEL_1) ? 0U : 1U;
        fake_hw.dac_dma_active[idx] = false;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_CORDIC_Configure(CORDIC_HandleTypeDef*, const CORDIC_ConfigTypeDef*) {
        fake_hw.cordic_configured = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_CORDIC_Calculate(CORDIC_HandleTypeDef*, const int32_t* pInBuff, int32_t* pOutBuff, uint32_t NbCalc, uint32_t) {
        ++fake_hw.cordic_calc_calls;
        constexpr double PI = 3.14159265358979323846;
        for (uint32_t i = 0; i < NbCalc; ++i) {
            // Q1.31 input angle in [-1, 1) corresponds to [-pi, pi)
            const double rad = (static_cast<double>(pInBuff[i]) / 2147483648.0) * PI;
            const double s = std::sin(rad);
            double scaled = s * 2147483648.0;
            if (scaled >= 2147483647.0) scaled = 2147483647.0;
            if (scaled <= -2147483648.0) scaled = -2147483648.0;
            pOutBuff[i] = static_cast<int32_t>(scaled);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DMAEx_List_BuildNode(const DMA_NodeConfTypeDef* pNodeConfig, DMA_NodeTypeDef* pNode) {
        if (!pNodeConfig || !pNode) return HAL_ERROR;
        pNode->cfg = *pNodeConfig;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DMAEx_List_InsertNode_Tail(DMA_QListTypeDef* pQList, DMA_NodeTypeDef* pNewNode) {
        if (!pQList || !pNewNode) return HAL_ERROR;
        pQList->head = pNewNode;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DMAEx_List_SetCircularMode(DMA_QListTypeDef* pQList) {
        if (!pQList) return HAL_ERROR;
        pQList->circular = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_DMAEx_List_LinkQ(DMA_HandleTypeDef* hdma, DMA_QListTypeDef* pQList) {
        if (!hdma || !pQList) return HAL_ERROR;
        hdma->linked_queue = pQList;
        return HAL_OK;
    }

    // ---- Fake UART / LPUART ----
    HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size, uint32_t) {
        if (!huart || !pData) return HAL_ERROR;
        if (huart->Instance == LPUART1) {
            if (fake_hw.lpuart_tx_status != HAL_OK) return fake_hw.lpuart_tx_status;
            fake_hw.lpuart_tx_frames.emplace_back(pData, pData + Size);
            if (fake_hw.on_lpuart_tx) {
                fake_hw.on_lpuart_tx(std::span<const uint8_t>(pData, Size));
            }
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size) {
        if (!huart || !pData || Size == 0U) return HAL_ERROR;
        if (huart->Instance == LPUART1) {
            fake_hw.lpuart_rx_dst = pData;
            fake_hw.lpuart_rx_armed = true;
        }
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_UART_RxCpltCallback(UART_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_UART_ErrorCallback(UART_HandleTypeDef*) {}

    // ---- Fake SPI3 DMA ----
    HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size) {
        if (!hspi || !pTxData || !pRxData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI3) {
            fake_hw.spi3_tx_src = pTxData;
            fake_hw.spi3_rx_dst = pRxData;
            fake_hw.spi3_dma_size = Size;
            fake_hw.spi3_dma_armed = true;
            ++fake_hw.spi3_dma_arm_calls;
        }
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_SPI_ErrorCallback(SPI_HandleTypeDef*) {}
}

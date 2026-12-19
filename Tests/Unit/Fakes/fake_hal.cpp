#include "fake_state.hpp"
#include "qno_hooks.hpp"
#include "qno_logging.hpp"

#include "adc.h"
#include "cordic.h"
#include "dac.h"
#include "fdcan.h"
#include "gpdma.h"
#include "i2c.h"
#include "pssi.h"
#include "rtc.h"
#include "sai.h"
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
SPI_TypeDef* SPI2 = &fake_hw.spi2;
SPI_TypeDef* SPI3 = &fake_hw.spi3;
I2C_TypeDef* I2C2 = &fake_hw.i2c2;
I2C_TypeDef* I2C4 = &fake_hw.i2c4;
FDCAN_GlobalTypeDef* FDCAN1 = &fake_hw.fdcan1;
SAI_Block_TypeDef* SAI1_Block_A = &fake_hw.sai1_a;
PSSI_TypeDef* PSSI = &fake_hw.pssi;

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
DMA_HandleTypeDef handle_GPDMA1_Channel6{};
DMA_HandleTypeDef handle_GPDMA1_Channel7{};
DMA_HandleTypeDef handle_GPDMA1_Channel8{};
DMA_HandleTypeDef handle_GPDMA1_Channel9{};
DMA_HandleTypeDef handle_GPDMA1_Channel10{};
DMA_HandleTypeDef handle_GPDMA1_Channel11{};
DMA_HandleTypeDef handle_GPDMA1_Channel12{};
DMA_HandleTypeDef handle_GPDMA1_Channel13{};
DMA_HandleTypeDef handle_GPDMA1_Channel14{};
DMA_HandleTypeDef handle_GPDMA1_Channel15{};
UART_HandleTypeDef hlpuart1{ LPUART1 };
UART_HandleTypeDef huart1{ USART1, {}, &handle_GPDMA1_Channel9, &handle_GPDMA1_Channel8 };
SPI_HandleTypeDef hspi2{ SPI2, {}, &handle_GPDMA1_Channel7, &handle_GPDMA1_Channel6 };
SPI_HandleTypeDef hspi3{ SPI3, {}, nullptr, nullptr };
I2C_HandleTypeDef hi2c2{ I2C2, {}, &handle_GPDMA1_Channel11, &handle_GPDMA1_Channel10 };
I2C_HandleTypeDef hi2c4{ I2C4, {}, &handle_GPDMA1_Channel13, &handle_GPDMA1_Channel12 };
FDCAN_HandleTypeDef hfdcan1{ FDCAN1, {} };
SAI_HandleTypeDef hsai_BlockA1{ SAI1_Block_A, {}, {}, nullptr, nullptr };
PSSI_HandleTypeDef hpssi{ PSSI, {}, nullptr, &handle_GPDMA1_Channel15 };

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
    handle_GPDMA1_Channel6 = {};
    handle_GPDMA1_Channel7 = {};
    handle_GPDMA1_Channel8 = {};
    handle_GPDMA1_Channel9 = {};
    handle_GPDMA1_Channel10 = {};
    handle_GPDMA1_Channel11 = {};
    handle_GPDMA1_Channel12 = {};
    handle_GPDMA1_Channel13 = {};
    handle_GPDMA1_Channel14 = {};
    handle_GPDMA1_Channel15 = {};
    hlpuart1 = { LPUART1 };
    huart1 = { USART1, {}, &handle_GPDMA1_Channel9, &handle_GPDMA1_Channel8 };
    hspi2 = { SPI2, {}, &handle_GPDMA1_Channel7, &handle_GPDMA1_Channel6 };
    hspi3 = { SPI3, {}, nullptr, nullptr };
    hi2c2 = { I2C2, {}, &handle_GPDMA1_Channel11, &handle_GPDMA1_Channel10 };
    hi2c4 = { I2C4, {}, &handle_GPDMA1_Channel13, &handle_GPDMA1_Channel12 };
    hfdcan1 = { FDCAN1, {} };
    hsai_BlockA1 = { SAI1_Block_A, {}, {}, nullptr, nullptr };
    hpssi = { PSSI, {}, nullptr, &handle_GPDMA1_Channel15 };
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

void FakeHW::completeSpi2Dma(bool ok) {
    if (!spi2_dma_pending) return;
    const uint8_t op = spi2_dma_op;
    spi2_dma_pending = false;
    spi2_dma_op = 0U;

    const uint32_t saved_ipsr = ipsr;
    ipsr = 36U; // Simulate GPDMA1/SPI2 IRQ context
    if (!ok) {
        HAL_SPI_ErrorCallback(&hspi2);
    } else if (op == 1U) {
        HAL_SPI_TxCpltCallback(&hspi2);
    } else if (op == 2U) {
        HAL_SPI_RxCpltCallback(&hspi2);
    } else {
        HAL_SPI_TxRxCpltCallback(&hspi2);
    }
    ipsr = saved_ipsr;
}

void FakeHW::completeI2cDma(int bus_idx, bool ok) {
    if (bus_idx < 0 || bus_idx > 1) return;
    auto& bus = i2c_bus[bus_idx];
    if (!bus.dma_pending) return;
    const uint8_t op = bus.dma_op;
    bus.dma_pending = false;
    bus.dma_op = 0U;

    I2C_HandleTypeDef* hi2c = (bus_idx == 0) ? &hi2c2 : &hi2c4;
    const uint32_t saved_ipsr = ipsr;
    ipsr = 37U; // Simulate I2C/GPDMA1 IRQ context
    if (!ok) {
        HAL_I2C_ErrorCallback(hi2c);
    } else if (op == 1U) {
        HAL_I2C_MasterTxCpltCallback(hi2c);
    } else if (op == 2U) {
        HAL_I2C_MasterRxCpltCallback(hi2c);
    } else if (op == 3U) {
        HAL_I2C_MemTxCpltCallback(hi2c);
    } else {
        HAL_I2C_MemRxCpltCallback(hi2c);
    }
    ipsr = saved_ipsr;
}

void FakeHW::feedUsart1Rx(std::span<const uint8_t> bytes, bool idle) {
    if (!usart1_rx_armed || usart1_rx_buf == nullptr || usart1_rx_cap == 0U) return;
    const uint32_t saved_ipsr = ipsr;
    ipsr = 38U; // Simulate USART1/GPDMA1 IRQ context
    size_t offset = 0U;
    while (offset < bytes.size()) {
        if (!usart1_rx_armed) break;
        const size_t chunk = (bytes.size() - offset > usart1_rx_cap) ? usart1_rx_cap : (bytes.size() - offset);
        for (size_t i = 0U; i < chunk; ++i) {
            usart1_rx_buf[i] = bytes[offset + i];
        }
        offset += chunk;
        const bool is_last = (offset == bytes.size());
        if (chunk == usart1_rx_cap) {
            huart1.RxEventType = HAL_UART_RXEVENT_TC;
            usart1_rx_armed = false;
        } else {
            huart1.RxEventType = (idle && is_last) ? HAL_UART_RXEVENT_IDLE : HAL_UART_RXEVENT_HT;
            if (huart1.RxEventType == HAL_UART_RXEVENT_IDLE) usart1_rx_armed = false;
        }
        HAL_UARTEx_RxEventCallback(&huart1, static_cast<uint16_t>(chunk));
    }
    ipsr = saved_ipsr;
}

void FakeHW::completeUsart1TxDma(bool ok) {
    if (!usart1_tx_dma_pending) return;
    usart1_tx_dma_pending = false;
    const uint32_t saved_ipsr = ipsr;
    ipsr = 39U;
    if (ok) {
        HAL_UART_TxCpltCallback(&huart1);
    } else {
        HAL_UART_ErrorCallback(&huart1);
    }
    ipsr = saved_ipsr;
}

void FakeHW::injectCanRx(uint32_t fifo, const FDCAN_RxHeaderTypeDef& hdr, std::span<const uint8_t> data) {
    const size_t idx = (fifo == FDCAN_RX_FIFO1) ? 1U : 0U;
    FakeCanMsg msg{};
    msg.hdr = hdr;
    const size_t n = (data.size() > 64U) ? 64U : data.size();
    for (size_t i = 0U; i < n; ++i) msg.data[i] = data[i];
    fdcan_rx_fifo[idx].push_back(msg);

    const uint32_t saved_ipsr = ipsr;
    ipsr = 40U;
    if (idx == 0U) {
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    } else {
        HAL_FDCAN_RxFifo1Callback(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    }
    ipsr = saved_ipsr;
}

void FakeHW::notifyCanTxEmpty() {
    fdcan_tx_free = 3U;
    const uint32_t saved_ipsr = ipsr;
    ipsr = 41U;
    HAL_FDCAN_TxFifoEmptyCallback(&hfdcan1);
    ipsr = saved_ipsr;
}

void FakeHW::triggerSaiHalf(std::span<const uint8_t> samples) {
    if (!sai_dma_running || sai_dma_buf == nullptr || sai_dma_size < 2U) return;
    const size_t half = sai_dma_size / 2U;
    const size_t n = (samples.size() < half) ? samples.size() : half;
    for (size_t i = 0U; i < n; ++i) sai_dma_buf[i] = samples[i];
    const uint32_t saved_ipsr = ipsr;
    ipsr = 42U;
    HAL_SAI_RxHalfCpltCallback(&hsai_BlockA1);
    ipsr = saved_ipsr;
}

void FakeHW::triggerSaiFull(std::span<const uint8_t> samples) {
    if (!sai_dma_running || sai_dma_buf == nullptr || sai_dma_size < 2U) return;
    const size_t half = sai_dma_size / 2U;
    const size_t n = (samples.size() < half) ? samples.size() : half;
    for (size_t i = 0U; i < n; ++i) sai_dma_buf[half + i] = samples[i];
    const uint32_t saved_ipsr = ipsr;
    ipsr = 42U;
    HAL_SAI_RxCpltCallback(&hsai_BlockA1);
    ipsr = saved_ipsr;
}

void FakeHW::triggerSaiError() {
    const uint32_t saved_ipsr = ipsr;
    ipsr = 42U;
    HAL_SAI_ErrorCallback(&hsai_BlockA1);
    ipsr = saved_ipsr;
}

void FakeHW::completePssiDma(bool ok) {
    if (!pssi_dma_pending) return;
    const bool is_tx = pssi_dma_is_tx;
    pssi_dma_pending = false;
    const uint32_t saved_ipsr = ipsr;
    ipsr = 43U;
    if (!ok) {
        HAL_PSSI_ErrorCallback(&hpssi);
    } else if (is_tx) {
        HAL_PSSI_TxCpltCallback(&hpssi);
    } else {
        HAL_PSSI_RxCpltCallback(&hpssi);
    }
    ipsr = saved_ipsr;
}

void FakeHW::runLastTask() {
    if (last_task_fn == nullptr) return;
    TaskFunction_t fn = last_task_fn;
    void* param = last_task_param;
    TaskHandle_t prev = current_task_handle;
    current_task_handle = last_task_handle;
    fn(param);
    current_task_handle = prev;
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
    TaskHandle_t xTaskGetCurrentTaskHandle(void) { return fake_hw.current_task_handle; }
    char* pcTaskGetName(TaskHandle_t) { return fake_hw.current_task_name.data(); }
    UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return fake_hw.stack_high_water_words; }

    TaskHandle_t xTaskCreateStatic(TaskFunction_t pxTaskCode, const char*, uint32_t,
                                   void* pvParameters, UBaseType_t, StackType_t*, StaticTask_t* pxTaskBuffer) {
        ++fake_hw.tasks_created;
        fake_hw.last_task_fn = pxTaskCode;
        fake_hw.last_task_param = pvParameters;
        fake_hw.last_task_handle = pxTaskBuffer;
        return pxTaskBuffer;
    }

    void vTaskDelete(TaskHandle_t) { ++fake_hw.tasks_deleted; }
    void vTaskSuspend(TaskHandle_t) { ++fake_hw.tasks_suspended; }
    void vTaskResume(TaskHandle_t) { ++fake_hw.tasks_resumed; }
    void vTaskDelay(TickType_t xTicksToDelay) { fake_hw.last_delay_ticks = xTicksToDelay; }
    void vTaskSuspendAll(void) {}
    BaseType_t xTaskResumeAll(void) { return pdFALSE; }
    void fake_task_yield(void) { ++fake_hw.task_yield_calls; }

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

    HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef* hdma) {
        if (!hdma) return HAL_ERROR;
        if (hdma == &handle_GPDMA1_Channel15) ++fake_hw.pssi_dma_reinit_calls;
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
    HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef* huart) {
        if (!huart) return HAL_ERROR;
        if (huart->Instance == USART1) ++fake_hw.usart1_init_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size, uint32_t) {
        if (!huart || !pData) return HAL_ERROR;
        if (huart->Instance == LPUART1) {
            if (fake_hw.lpuart_tx_status != HAL_OK) return fake_hw.lpuart_tx_status;
            fake_hw.lpuart_tx_frames.emplace_back(pData, pData + Size);
            if (fake_hw.on_lpuart_tx) {
                fake_hw.on_lpuart_tx(std::span<const uint8_t>(pData, Size));
            }
        } else if (huart->Instance == USART1) {
            ++fake_hw.usart1_poll_tx_calls;
            if (fake_hw.usart1_tx_status != HAL_OK) return fake_hw.usart1_tx_status;
            fake_hw.usart1_tx_log.insert(fake_hw.usart1_tx_log.end(), pData, pData + Size);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size) {
        if (!huart || !pData || Size == 0U) return HAL_ERROR;
        if (huart->Instance == USART1) {
            ++fake_hw.usart1_dma_tx_calls;
            if (fake_hw.usart1_tx_status != HAL_OK) return fake_hw.usart1_tx_status;
            fake_hw.usart1_tx_log.insert(fake_hw.usart1_tx_log.end(), pData, pData + Size);
            fake_hw.usart1_tx_dma_pending = true;
            if (fake_hw.usart1_tx_dma_auto_complete) fake_hw.completeUsart1TxDma(true);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size) {
        if (!huart || !pData || Size == 0U) return HAL_ERROR;
        if (huart->Instance == LPUART1) {
            fake_hw.lpuart_rx_dst = pData;
            fake_hw.lpuart_rx_armed = true;
        } else if (huart->Instance == USART1) {
            fake_hw.usart1_rx_buf = pData;
            fake_hw.usart1_rx_cap = Size;
            fake_hw.usart1_rx_armed = true;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size) {
        if (!huart || !pData || Size == 0U) return HAL_ERROR;
        if (huart->Instance == USART1) {
            fake_hw.usart1_rx_buf = pData;
            fake_hw.usart1_rx_cap = Size;
            fake_hw.usart1_rx_armed = true;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef* huart) {
        if (!huart) return HAL_ERROR;
        if (huart->Instance == USART1) {
            ++fake_hw.usart1_abort_tx_calls;
            fake_hw.usart1_tx_dma_pending = false;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef* huart) {
        if (!huart) return HAL_ERROR;
        if (huart->Instance == USART1) {
            fake_hw.usart1_rx_armed = false;
        }
        return HAL_OK;
    }

    __attribute__((weak)) void qno_usart1_rx_cplt_isr() {}
    __attribute__((weak)) void qno_usart1_error_isr() {}
    __attribute__((weak)) void HAL_UART_TxCpltCallback(UART_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
        if (huart && huart->Instance == USART1) qno_usart1_rx_cplt_isr();
    }
    __attribute__((weak)) void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
        if (huart && huart->Instance == USART1) qno_usart1_error_isr();
    }
    __attribute__((weak)) void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef*, uint16_t) {}

    // ---- Fake SPI2 Blocking & DMA Master ----
    HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef* hspi) {
        if (!hspi) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            ++fake_hw.spi2_init_calls;
            return fake_hw.spi2_init_status;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef* hspi) {
        if (!hspi) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            ++fake_hw.spi2_abort_calls;
            fake_hw.spi2_dma_pending = false;
            fake_hw.spi2_dma_op = 0U;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef* hspi, const uint8_t* pData, uint16_t Size, uint32_t) {
        if (!hspi || !pData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            fake_hw.spi2_tx_log.insert(fake_hw.spi2_tx_log.end(), pData, pData + Size);
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>(pData, Size), std::span<uint8_t>{});
            }
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef* hspi, uint8_t* pData, uint16_t Size, uint32_t) {
        if (!hspi || !pData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            for (uint16_t i = 0U; i < Size; ++i) {
                pData[i] = (fake_hw.spi2_rx_pos < fake_hw.spi2_rx_queue.size())
                    ? fake_hw.spi2_rx_queue[fake_hw.spi2_rx_pos++]
                    : 0x00U;
            }
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>{}, std::span<uint8_t>(pData, Size));
            }
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size, uint32_t) {
        if (!hspi || !pTxData || !pRxData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            fake_hw.spi2_tx_log.insert(fake_hw.spi2_tx_log.end(), pTxData, pTxData + Size);
            for (uint16_t i = 0U; i < Size; ++i) {
                pRxData[i] = (fake_hw.spi2_rx_pos < fake_hw.spi2_rx_queue.size())
                    ? fake_hw.spi2_rx_queue[fake_hw.spi2_rx_pos++]
                    : static_cast<uint8_t>(pTxData[i] ^ 0xFFU);
            }
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>(pTxData, Size), std::span<uint8_t>(pRxData, Size));
            }
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pData, uint16_t Size) {
        if (!hspi || !pData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            ++fake_hw.spi2_dma_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            fake_hw.spi2_tx_log.insert(fake_hw.spi2_tx_log.end(), pData, pData + Size);
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>(pData, Size), std::span<uint8_t>{});
            }
            fake_hw.spi2_dma_pending = true;
            fake_hw.spi2_dma_op = 1U;
            if (fake_hw.spi2_dma_auto_complete) fake_hw.completeSpi2Dma(true);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SPI_Receive_DMA(SPI_HandleTypeDef* hspi, uint8_t* pData, uint16_t Size) {
        if (!hspi || !pData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            ++fake_hw.spi2_dma_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            for (uint16_t i = 0U; i < Size; ++i) {
                pData[i] = (fake_hw.spi2_rx_pos < fake_hw.spi2_rx_queue.size())
                    ? fake_hw.spi2_rx_queue[fake_hw.spi2_rx_pos++]
                    : 0x00U;
            }
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>{}, std::span<uint8_t>(pData, Size));
            }
            fake_hw.spi2_dma_pending = true;
            fake_hw.spi2_dma_op = 2U;
            if (fake_hw.spi2_dma_auto_complete) fake_hw.completeSpi2Dma(true);
        }
        return HAL_OK;
    }

    // ---- Fake SPI2 / SPI3 DMA ----
    HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size) {
        if (!hspi || !pTxData || !pRxData || Size == 0U) return HAL_ERROR;
        if (hspi->Instance == SPI2) {
            if (fake_hw.spi2_fail_after >= 0 && fake_hw.spi2_xfer_calls >= fake_hw.spi2_fail_after) return HAL_ERROR;
            ++fake_hw.spi2_xfer_calls;
            ++fake_hw.spi2_dma_calls;
            if (fake_hw.spi2_xfer_status != HAL_OK) return fake_hw.spi2_xfer_status;
            fake_hw.spi2_tx_log.insert(fake_hw.spi2_tx_log.end(), pTxData, pTxData + Size);
            for (uint16_t i = 0U; i < Size; ++i) {
                pRxData[i] = (fake_hw.spi2_rx_pos < fake_hw.spi2_rx_queue.size())
                    ? fake_hw.spi2_rx_queue[fake_hw.spi2_rx_pos++]
                    : static_cast<uint8_t>(pTxData[i] ^ 0xFFU);
            }
            if (fake_hw.on_spi2_xfer) {
                fake_hw.on_spi2_xfer(std::span<const uint8_t>(pTxData, Size), std::span<uint8_t>(pRxData, Size));
            }
            fake_hw.spi2_dma_pending = true;
            fake_hw.spi2_dma_op = 3U;
            if (fake_hw.spi2_dma_auto_complete) fake_hw.completeSpi2Dma(true);
            return HAL_OK;
        }
        if (hspi->Instance == SPI3) {
            fake_hw.spi3_tx_src = pTxData;
            fake_hw.spi3_rx_dst = pRxData;
            fake_hw.spi3_dma_size = Size;
            fake_hw.spi3_dma_armed = true;
            ++fake_hw.spi3_dma_arm_calls;
        }
        return HAL_OK;
    }

    __attribute__((weak)) void qno_spi2_txrx_cplt_isr() {}
    __attribute__((weak)) void qno_spi2_error_isr() {}
    __attribute__((weak)) void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
        if (hspi && hspi->Instance == SPI2) qno_spi2_txrx_cplt_isr();
    }
    __attribute__((weak)) void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi) {
        if (hspi && hspi->Instance == SPI2) qno_spi2_error_isr();
    }

    // ---- Fake I2C2 / I2C4 ----
    static int i2cBusIndex(const I2C_HandleTypeDef* hi2c) {
        if (!hi2c) return -1;
        if (hi2c->Instance == I2C2) return 0;
        if (hi2c->Instance == I2C4) return 1;
        return -1;
    }

    HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef* hi2c) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0) return HAL_ERROR;
        ++fake_hw.i2c_bus[idx].init_calls;
        if (hi2c->Instance) hi2c->Instance->TIMINGR = hi2c->Init.Timing;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef* hi2c) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0) return HAL_ERROR;
        ++fake_hw.i2c_bus[idx].deinit_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef* hi2c, uint32_t) {
        return (i2cBusIndex(hi2c) >= 0) ? HAL_OK : HAL_ERROR;
    }

    HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef* hi2c, uint32_t) {
        return (i2cBusIndex(hi2c) >= 0) ? HAL_OK : HAL_ERROR;
    }

    HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint32_t, uint32_t) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        bus.last_dev_addr = DevAddress;
        const uint8_t addr7 = static_cast<uint8_t>((DevAddress >> 1U) & 0x7FU);
        return bus.present[addr7] ? HAL_OK : HAL_ERROR;
    }

    HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size, uint32_t) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.poll_calls;
        bus.last_dev_addr = DevAddress;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        bus.tx_log.insert(bus.tx_log.end(), pData, pData + Size);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size, uint32_t) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.poll_calls;
        bus.last_dev_addr = DevAddress;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        for (uint16_t i = 0U; i < Size; ++i) {
            pData[i] = (bus.rx_pos < bus.rx_queue.size()) ? bus.rx_queue[bus.rx_pos++] : 0x00U;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size, uint32_t) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.poll_calls;
        bus.last_dev_addr = DevAddress;
        bus.last_mem_addr = MemAddress;
        bus.last_mem_size = MemAddSize;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        bus.tx_log.insert(bus.tx_log.end(), pData, pData + Size);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size, uint32_t) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.poll_calls;
        bus.last_dev_addr = DevAddress;
        bus.last_mem_addr = MemAddress;
        bus.last_mem_size = MemAddSize;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        for (uint16_t i = 0U; i < Size; ++i) {
            pData[i] = (bus.rx_pos < bus.rx_queue.size()) ? bus.rx_queue[bus.rx_pos++] : 0x00U;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Master_Transmit_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.dma_calls;
        bus.last_dev_addr = DevAddress;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        bus.tx_log.insert(bus.tx_log.end(), pData, pData + Size);
        bus.dma_pending = true;
        bus.dma_op = 1U;
        if (bus.dma_auto_complete) fake_hw.completeI2cDma(idx, true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Master_Receive_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.dma_calls;
        bus.last_dev_addr = DevAddress;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        for (uint16_t i = 0U; i < Size; ++i) {
            pData[i] = (bus.rx_pos < bus.rx_queue.size()) ? bus.rx_queue[bus.rx_pos++] : 0x00U;
        }
        bus.dma_pending = true;
        bus.dma_op = 2U;
        if (bus.dma_auto_complete) fake_hw.completeI2cDma(idx, true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Mem_Write_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.dma_calls;
        bus.last_dev_addr = DevAddress;
        bus.last_mem_addr = MemAddress;
        bus.last_mem_size = MemAddSize;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        bus.tx_log.insert(bus.tx_log.end(), pData, pData + Size);
        bus.dma_pending = true;
        bus.dma_op = 3U;
        if (bus.dma_auto_complete) fake_hw.completeI2cDma(idx, true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Mem_Read_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0 || !pData || Size == 0U) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.dma_calls;
        bus.last_dev_addr = DevAddress;
        bus.last_mem_addr = MemAddress;
        bus.last_mem_size = MemAddSize;
        if (bus.xfer_status != HAL_OK) return bus.xfer_status;
        for (uint16_t i = 0U; i < Size; ++i) {
            pData[i] = (bus.rx_pos < bus.rx_queue.size()) ? bus.rx_queue[bus.rx_pos++] : 0x00U;
        }
        bus.dma_pending = true;
        bus.dma_op = 4U;
        if (bus.dma_auto_complete) fake_hw.completeI2cDma(idx, true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_I2C_Master_Abort_IT(I2C_HandleTypeDef* hi2c, uint16_t DevAddress) {
        const int idx = i2cBusIndex(hi2c);
        if (idx < 0) return HAL_ERROR;
        auto& bus = fake_hw.i2c_bus[idx];
        ++bus.abort_calls;
        bus.last_dev_addr = DevAddress;
        bus.dma_pending = false;
        bus.dma_op = 0U;
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_I2C_ErrorCallback(I2C_HandleTypeDef*) {}

    // ---- Fake FDCAN1 ----
    HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef* hfdcan) {
        if (!hfdcan) return HAL_ERROR;
        ++fake_hw.fdcan_init_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef* hfdcan, const FDCAN_FilterTypeDef* sFilterConfig) {
        if (!hfdcan || !sFilterConfig) return HAL_ERROR;
        fake_hw.fdcan_filters.push_back(*sFilterConfig);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef* hfdcan, uint32_t NonMatchingStd, uint32_t, uint32_t, uint32_t) {
        if (!hfdcan) return HAL_ERROR;
        fake_hw.fdcan_non_match_std = NonMatchingStd;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef* hfdcan, uint32_t, uint32_t) {
        return hfdcan ? HAL_OK : HAL_ERROR;
    }

    HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef* hfdcan) {
        if (!hfdcan) return HAL_ERROR;
        ++fake_hw.fdcan_start_calls;
        fake_hw.fdcan_running = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef* hfdcan) {
        if (!hfdcan) return HAL_ERROR;
        ++fake_hw.fdcan_stop_calls;
        fake_hw.fdcan_running = false;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef* hfdcan, const FDCAN_TxHeaderTypeDef* pTxHeader, const uint8_t* pTxData) {
        if (!hfdcan || !pTxHeader || !pTxData || fake_hw.fdcan_tx_free == 0U) return HAL_ERROR;
        std::array<uint8_t, 64> buf{};
        for (size_t i = 0U; i < 64U; ++i) buf[i] = pTxData[i];
        fake_hw.fdcan_tx_log.emplace_back(*pTxHeader, buf);

        //simulate hardware internal loopback when configured in internal loopback mode
        if (hfdcan->Init.Mode == FDCAN_MODE_INTERNAL_LOOPBACK) {
            FDCAN_RxHeaderTypeDef rx_hdr{};
            rx_hdr.Identifier = pTxHeader->Identifier;
            rx_hdr.IdType = pTxHeader->IdType;
            rx_hdr.RxFrameType = pTxHeader->TxFrameType;
            rx_hdr.DataLength = pTxHeader->DataLength;
            rx_hdr.FDFormat = pTxHeader->FDFormat;
            rx_hdr.BitRateSwitch = pTxHeader->BitRateSwitch;
            rx_hdr.RxTimestamp = 0x1234U;
            fake_hw.injectCanRx(FDCAN_RX_FIFO0, rx_hdr, buf);
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef* hfdcan, uint32_t RxLocation, FDCAN_RxHeaderTypeDef* pRxHeader, uint8_t* pRxData) {
        if (!hfdcan || !pRxHeader || !pRxData) return HAL_ERROR;
        const size_t idx = (RxLocation == FDCAN_RX_FIFO1) ? 1U : 0U;
        auto& q = fake_hw.fdcan_rx_fifo[idx];
        if (q.empty()) return HAL_ERROR;
        *pRxHeader = q.front().hdr;
        for (size_t i = 0U; i < 64U; ++i) pRxData[i] = q.front().data[i];
        q.erase(q.begin());
        return HAL_OK;
    }

    uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo) {
        if (!hfdcan) return 0U;
        const size_t idx = (RxFifo == FDCAN_RX_FIFO1) ? 1U : 0U;
        return static_cast<uint32_t>(fake_hw.fdcan_rx_fifo[idx].size());
    }

    uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef* hfdcan) {
        return hfdcan ? fake_hw.fdcan_tx_free : 0U;
    }

    HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef* hfdcan, FDCAN_ProtocolStatusTypeDef* ProtocolStatus) {
        if (!hfdcan || !ProtocolStatus) return HAL_ERROR;
        *ProtocolStatus = fake_hw.fdcan_proto_status;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef* hfdcan, FDCAN_ErrorCountersTypeDef* ErrorCounters) {
        if (!hfdcan || !ErrorCounters) return HAL_ERROR;
        *ErrorCounters = fake_hw.fdcan_err_counters;
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef*, uint32_t) {}
    __attribute__((weak)) void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef*, uint32_t) {}
    __attribute__((weak)) void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef*, uint32_t) {}

    // ---- Fake SAI1 ----
    HAL_StatusTypeDef HAL_SAI_Init(SAI_HandleTypeDef* hsai) {
        if (!hsai) return HAL_ERROR;
        ++fake_hw.sai_init_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SAI_Receive(SAI_HandleTypeDef* hsai, uint8_t* pData, uint16_t Size, uint32_t) {
        if (!hsai || !pData || Size == 0U) return HAL_ERROR;
        ++fake_hw.sai_poll_read_calls;
        for (uint16_t i = 0U; i < Size; ++i) {
            pData[i] = (fake_hw.sai_rx_pos < fake_hw.sai_rx_queue.size())
                ? fake_hw.sai_rx_queue[fake_hw.sai_rx_pos++]
                : 0x00U;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SAI_Receive_DMA(SAI_HandleTypeDef* hsai, uint8_t* pData, uint16_t Size) {
        if (!hsai || !pData || Size == 0U || hsai->hdmarx == nullptr) return HAL_ERROR;
        ++fake_hw.sai_dma_start_calls;
        fake_hw.sai_dma_buf = pData;
        fake_hw.sai_dma_size = Size;
        fake_hw.sai_dma_running = true;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SAI_DMAStop(SAI_HandleTypeDef* hsai) {
        if (!hsai) return HAL_ERROR;
        ++fake_hw.sai_dma_stop_calls;
        fake_hw.sai_dma_running = false;
        fake_hw.sai_dma_buf = nullptr;
        fake_hw.sai_dma_size = 0U;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SAI_DMAPause(SAI_HandleTypeDef* hsai) {
        if (!hsai) return HAL_ERROR;
        ++fake_hw.sai_dma_pause_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_SAI_DMAResume(SAI_HandleTypeDef* hsai) {
        if (!hsai) return HAL_ERROR;
        ++fake_hw.sai_dma_resume_calls;
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_SAI_ErrorCallback(SAI_HandleTypeDef*) {}

    // ---- Fake PSSI ----
    HAL_StatusTypeDef HAL_PSSI_Init(PSSI_HandleTypeDef* handle) {
        if (!handle) return HAL_ERROR;
        ++fake_hw.pssi_init_calls;
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_PSSI_Receive(PSSI_HandleTypeDef* handle, uint8_t* pData, uint32_t Size, uint32_t) {
        if (!handle || !pData || Size == 0U) return HAL_ERROR;
        ++fake_hw.pssi_poll_rx_calls;
        if (fake_hw.pssi_xfer_status != HAL_OK) return fake_hw.pssi_xfer_status;
        for (uint32_t i = 0U; i < Size; ++i) {
            pData[i] = (fake_hw.pssi_rx_pos < fake_hw.pssi_rx_queue.size())
                ? fake_hw.pssi_rx_queue[fake_hw.pssi_rx_pos++]
                : 0x00U;
        }
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_PSSI_Transmit(PSSI_HandleTypeDef* handle, uint8_t* pData, uint32_t Size, uint32_t) {
        if (!handle || !pData || Size == 0U) return HAL_ERROR;
        ++fake_hw.pssi_poll_tx_calls;
        if (fake_hw.pssi_xfer_status != HAL_OK) return fake_hw.pssi_xfer_status;
        fake_hw.pssi_tx_log.insert(fake_hw.pssi_tx_log.end(), pData, pData + Size);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_PSSI_Receive_DMA(PSSI_HandleTypeDef* handle, uint32_t* pData, uint32_t Size) {
        if (!handle || !pData || Size == 0U || handle->hdmarx == nullptr) return HAL_ERROR;
        ++fake_hw.pssi_dma_rx_calls;
        if (fake_hw.pssi_xfer_status != HAL_OK) return fake_hw.pssi_xfer_status;
        auto* dst = reinterpret_cast<uint8_t*>(pData);
        for (uint32_t i = 0U; i < Size; ++i) {
            dst[i] = (fake_hw.pssi_rx_pos < fake_hw.pssi_rx_queue.size())
                ? fake_hw.pssi_rx_queue[fake_hw.pssi_rx_pos++]
                : 0x00U;
        }
        fake_hw.pssi_dma_pending = true;
        fake_hw.pssi_dma_is_tx = false;
        if (fake_hw.pssi_dma_auto_complete) fake_hw.completePssiDma(true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_PSSI_Transmit_DMA(PSSI_HandleTypeDef* handle, uint32_t* pData, uint32_t Size) {
        if (!handle || !pData || Size == 0U || handle->hdmatx == nullptr) return HAL_ERROR;
        ++fake_hw.pssi_dma_tx_calls;
        if (fake_hw.pssi_xfer_status != HAL_OK) return fake_hw.pssi_xfer_status;
        const auto* src = reinterpret_cast<const uint8_t*>(pData);
        fake_hw.pssi_tx_log.insert(fake_hw.pssi_tx_log.end(), src, src + Size);
        fake_hw.pssi_dma_pending = true;
        fake_hw.pssi_dma_is_tx = true;
        if (fake_hw.pssi_dma_auto_complete) fake_hw.completePssiDma(true);
        return HAL_OK;
    }

    HAL_StatusTypeDef HAL_PSSI_Abort_DMA(PSSI_HandleTypeDef* handle) {
        if (!handle) return HAL_ERROR;
        ++fake_hw.pssi_abort_calls;
        fake_hw.pssi_dma_pending = false;
        return HAL_OK;
    }

    __attribute__((weak)) void HAL_PSSI_TxCpltCallback(PSSI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_PSSI_RxCpltCallback(PSSI_HandleTypeDef*) {}
    __attribute__((weak)) void HAL_PSSI_ErrorCallback(PSSI_HandleTypeDef*) {}
}

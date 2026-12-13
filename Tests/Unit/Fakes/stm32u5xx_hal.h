#pragma once

#include <cstddef>
#include <cstdint>

// ---- Common HAL status / flag enums ----
enum HAL_StatusTypeDef {
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
};

enum FlagStatus {
    RESET = 0,
    SET = 1
};

enum FunctionalState {
    DISABLE = 0,
    ENABLE = 1
};

inline constexpr uint32_t __NVIC_PRIO_BITS = 4U;

enum IRQn_Type : int32_t {
    EXTI0_IRQn = 11,
    EXTI1_IRQn = 12,
    EXTI2_IRQn = 13,
    EXTI3_IRQn = 14,
    EXTI4_IRQn = 15,
    EXTI5_IRQn = 16,
    EXTI6_IRQn = 17,
    EXTI7_IRQn = 18,
    EXTI8_IRQn = 19,
    EXTI9_IRQn = 20,
    EXTI10_IRQn = 21,
    EXTI11_IRQn = 22,
    EXTI12_IRQn = 23,
    EXTI13_IRQn = 24,
    EXTI14_IRQn = 25,
    EXTI15_IRQn = 26
};

// ---- Core / SCB / RCC / DCB registers ----
struct SCB_Type {
    uint32_t ICSR = 0;
    uint32_t CCR = 0;
    uint32_t SHCSR = 0;
    uint32_t CFSR = 0;
    uint32_t HFSR = 0;
    uint32_t MMFAR = 0;
    uint32_t BFAR = 0;
};

struct RCC_TypeDef {
    uint32_t CSR = 0;
};

inline constexpr uint32_t SCB_ICSR_VECTACTIVE_Msk = 0x1FFUL;
inline constexpr uint32_t SCB_CCR_DIV_0_TRP_Msk = 1UL << 4;
inline constexpr uint32_t SCB_SHCSR_MEMFAULTENA_Msk = 1UL << 16;
inline constexpr uint32_t SCB_SHCSR_BUSFAULTENA_Msk = 1UL << 17;
inline constexpr uint32_t SCB_SHCSR_USGFAULTENA_Msk = 1UL << 18;

inline constexpr uint32_t SCB_CFSR_IACCVIOL_Msk    = 1UL << 0;
inline constexpr uint32_t SCB_CFSR_DACCVIOL_Msk    = 1UL << 1;
inline constexpr uint32_t SCB_CFSR_MUNSTKERR_Msk   = 1UL << 3;
inline constexpr uint32_t SCB_CFSR_MSTKERR_Msk     = 1UL << 4;
inline constexpr uint32_t SCB_CFSR_MMARVALID_Msk   = 1UL << 7;
inline constexpr uint32_t SCB_CFSR_IBUSERR_Msk     = 1UL << 8;
inline constexpr uint32_t SCB_CFSR_PRECISERR_Msk   = 1UL << 9;
inline constexpr uint32_t SCB_CFSR_IMPRECISERR_Msk = 1UL << 10;
inline constexpr uint32_t SCB_CFSR_UNSTKERR_Msk    = 1UL << 11;
inline constexpr uint32_t SCB_CFSR_STKERR_Msk      = 1UL << 12;
inline constexpr uint32_t SCB_CFSR_BFARVALID_Msk   = 1UL << 15;
inline constexpr uint32_t SCB_CFSR_UNDEFINSTR_Msk  = 1UL << 16;
inline constexpr uint32_t SCB_CFSR_INVSTATE_Msk    = 1UL << 17;
inline constexpr uint32_t SCB_CFSR_INVPC_Msk       = 1UL << 18;
inline constexpr uint32_t SCB_CFSR_NOCP_Msk        = 1UL << 19;
inline constexpr uint32_t SCB_CFSR_STKOF_Msk       = 1UL << 20;
inline constexpr uint32_t SCB_CFSR_UNALIGNED_Msk   = 1UL << 24;
inline constexpr uint32_t SCB_CFSR_DIVBYZERO_Msk   = 1UL << 25;

inline constexpr uint32_t RCC_CSR_RMVF     = 1UL << 23;
inline constexpr uint32_t RCC_CSR_PINRSTF  = 1UL << 26;
inline constexpr uint32_t RCC_CSR_BORRSTF  = 1UL << 27;
inline constexpr uint32_t RCC_CSR_SFTRSTF  = 1UL << 28;
inline constexpr uint32_t RCC_CSR_IWDGRSTF = 1UL << 29;
inline constexpr uint32_t RCC_CSR_WWDGRSTF = 1UL << 30;
inline constexpr uint32_t RCC_CSR_LPWRRSTF = 1UL << 31;

// ---- GPIO ----
struct GPIO_TypeDef {
    uint32_t MODER = 0;
    uint32_t OTYPER = 0;
    uint32_t OSPEEDR = 0;
    uint32_t PUPDR = 0;
    uint32_t IDR = 0;
    uint32_t ODR = 0;
    uint32_t BSRR = 0;
};

inline constexpr uint16_t GPIO_PIN_0  = 0x0001U;
inline constexpr uint16_t GPIO_PIN_1  = 0x0002U;
inline constexpr uint16_t GPIO_PIN_2  = 0x0004U;
inline constexpr uint16_t GPIO_PIN_3  = 0x0008U;
inline constexpr uint16_t GPIO_PIN_4  = 0x0010U;
inline constexpr uint16_t GPIO_PIN_5  = 0x0020U;
inline constexpr uint16_t GPIO_PIN_6  = 0x0040U;
inline constexpr uint16_t GPIO_PIN_7  = 0x0080U;
inline constexpr uint16_t GPIO_PIN_8  = 0x0100U;
inline constexpr uint16_t GPIO_PIN_9  = 0x0200U;
inline constexpr uint16_t GPIO_PIN_10 = 0x0400U;
inline constexpr uint16_t GPIO_PIN_11 = 0x0800U;
inline constexpr uint16_t GPIO_PIN_12 = 0x1000U;
inline constexpr uint16_t GPIO_PIN_13 = 0x2000U;
inline constexpr uint16_t GPIO_PIN_14 = 0x4000U;
inline constexpr uint16_t GPIO_PIN_15 = 0x8000U;

inline constexpr uint32_t GPIO_NOPULL = 0U;
inline constexpr uint32_t GPIO_PULLUP = 1U;
inline constexpr uint32_t GPIO_PULLDOWN = 2U;

inline constexpr uint32_t GPIO_MODE_INPUT = 0x00U;
inline constexpr uint32_t GPIO_MODE_OUTPUT_PP = 0x01U;
inline constexpr uint32_t GPIO_MODE_OUTPUT_OD = 0x11U;
inline constexpr uint32_t GPIO_MODE_AF_PP = 0x02U;
inline constexpr uint32_t GPIO_MODE_ANALOG = 0x03U;
inline constexpr uint32_t GPIO_MODE_IT_RISING = 0x10110000U;
inline constexpr uint32_t GPIO_MODE_IT_FALLING = 0x10210000U;
inline constexpr uint32_t GPIO_MODE_IT_RISING_FALLING = 0x10310000U;

inline constexpr uint32_t GPIO_SPEED_FREQ_LOW = 0U;
inline constexpr uint32_t GPIO_SPEED_FREQ_MEDIUM = 1U;
inline constexpr uint32_t GPIO_SPEED_FREQ_HIGH = 2U;
inline constexpr uint32_t GPIO_SPEED_FREQ_VERY_HIGH = 3U;

inline constexpr uint8_t GPIO_AF1_TIM1 = 1U;
inline constexpr uint8_t GPIO_AF2_TIM3 = 2U;
inline constexpr uint8_t GPIO_AF2_TIM4 = 2U;
inline constexpr uint8_t GPIO_AF2_TIM5 = 2U;
inline constexpr uint8_t GPIO_AF3_TIM8 = 3U;

enum GPIO_PinState {
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET = 1
};

struct GPIO_InitTypeDef {
    uint32_t Pin = 0;
    uint32_t Mode = 0;
    uint32_t Pull = 0;
    uint32_t Speed = 0;
    uint32_t Alternate = 0;
};

// ---- TIM ----
struct TIM_TypeDef {
    uint32_t CR1 = 0;
    uint32_t SR = 0;
    uint32_t EGR = 0;
    uint32_t CNT = 0;
    uint32_t PSC = 0;
    uint32_t ARR = 0;
    uint32_t CCR1 = 0;
    uint32_t CCR2 = 0;
    uint32_t CCR3 = 0;
    uint32_t CCR4 = 0;
};

struct TIM_Base_InitTypeDef {
    uint32_t Prescaler = 0;
    uint32_t CounterMode = 0;
    uint32_t Period = 0;
    uint32_t ClockDivision = 0;
    uint32_t RepetitionCounter = 0;
    uint32_t AutoReloadPreload = 0;
};

struct TIM_HandleTypeDef {
    TIM_TypeDef* Instance = nullptr;
    TIM_Base_InitTypeDef Init{};
};

struct TIM_OC_InitTypeDef {
    uint32_t OCMode = 0;
    uint32_t Pulse = 0;
    uint32_t OCPolarity = 0;
    uint32_t OCNPolarity = 0;
    uint32_t OCFastMode = 0;
    uint32_t OCIdleState = 0;
    uint32_t OCNIdleState = 0;
};

inline constexpr uint32_t TIM_CHANNEL_1 = 0x00U;
inline constexpr uint32_t TIM_CHANNEL_2 = 0x04U;
inline constexpr uint32_t TIM_CHANNEL_3 = 0x08U;
inline constexpr uint32_t TIM_CHANNEL_4 = 0x0CU;

inline constexpr uint32_t TIM_COUNTERMODE_UP = 0U;
inline constexpr uint32_t TIM_CLOCKDIVISION_DIV1 = 0U;
inline constexpr uint32_t TIM_AUTORELOAD_PRELOAD_DISABLE = 0U;
inline constexpr uint32_t TIM_AUTORELOAD_PRELOAD_ENABLE = 1U;
inline constexpr uint32_t TIM_OCMODE_PWM1 = 0x60U;
inline constexpr uint32_t TIM_OCPOLARITY_HIGH = 0U;
inline constexpr uint32_t TIM_OCPOLARITY_LOW = 1U;
inline constexpr uint32_t TIM_OCNPOLARITY_HIGH = 0U;
inline constexpr uint32_t TIM_OCNPOLARITY_LOW = 1U;
inline constexpr uint32_t TIM_OCFAST_DISABLE = 0U;
inline constexpr uint32_t TIM_OCIDLESTATE_RESET = 0U;
inline constexpr uint32_t TIM_OCNIDLESTATE_RESET = 0U;
inline constexpr uint32_t TIM_FLAG_UPDATE = 1U;
inline constexpr uint32_t TIM_EGR_UG = 1U;

// ---- RTC ----
struct RTC_HandleTypeDef {
    void* Instance = nullptr;
};

struct RTC_TimeTypeDef {
    uint8_t Hours = 0;
    uint8_t Minutes = 0;
    uint8_t Seconds = 0;
    uint8_t TimeFormat = 0;
    uint32_t SubSeconds = 0;
    uint32_t SecondFraction = 0;
    uint32_t DayLightSaving = 0;
    uint32_t StoreOperation = 0;
};

struct RTC_DateTypeDef {
    uint8_t WeekDay = 0;
    uint8_t Month = 0;
    uint8_t Date = 0;
    uint8_t Year = 0;
};

inline constexpr uint32_t RTC_BKP_DR24 = 24U;
inline constexpr uint32_t RTC_BKP_DR31 = 31U;
inline constexpr uint8_t RTC_HOURFORMAT_24 = 0U;
inline constexpr uint32_t RTC_DAYLIGHTSAVING_NONE = 0U;
inline constexpr uint32_t RTC_STOREOPERATION_RESET = 0U;
inline constexpr uint32_t RTC_FORMAT_BIN = 0U;

// ---- ADC ----
struct ADC_HandleTypeDef {
    void* Instance = nullptr;
};

struct ADC_ChannelConfTypeDef {
    uint32_t Channel = 0;
    uint32_t Rank = 0;
    uint32_t SamplingTime = 0;
    uint32_t SingleDiff = 0;
    uint32_t OffsetNumber = 0;
    uint32_t Offset = 0;
};

inline constexpr uint32_t ADC_CHANNEL_1 = 1U;
inline constexpr uint32_t ADC_CHANNEL_2 = 2U;
inline constexpr uint32_t ADC_CHANNEL_9 = 9U;
inline constexpr uint32_t ADC_CHANNEL_10 = 10U;
inline constexpr uint32_t ADC_CHANNEL_11 = 11U;
inline constexpr uint32_t ADC_CHANNEL_12 = 12U;
inline constexpr uint32_t ADC_REGULAR_RANK_1 = 1U;
inline constexpr uint32_t ADC_SAMPLETIME_68CYCLES = 4U;
inline constexpr uint32_t ADC_SINGLE_ENDED = 0U;
inline constexpr uint32_t ADC_OFFSET_NONE = 0U;
inline constexpr uint32_t ADC_CALIB_OFFSET_LINEARITY = 1U;

// ---- UART / LPUART ----
struct USART_TypeDef {
    uint32_t CR1 = 0;
    uint32_t ISR = 0;
    uint32_t TDR = 0;
};

struct UART_HandleTypeDef {
    USART_TypeDef* Instance = nullptr;
};

// ---- SPI ----
struct SPI_TypeDef {
    uint32_t CR1 = 0;
    uint32_t SR = 0;
};

struct SPI_HandleTypeDef {
    SPI_TypeDef* Instance = nullptr;
};

// ---- DAC ----
struct DAC_TypeDef {
    uint32_t DHR12R1 = 0;
    uint32_t DHR12R2 = 0;
};

struct DMA_HandleTypeDef;

struct DAC_HandleTypeDef {
    DAC_TypeDef* Instance = nullptr;
    DMA_HandleTypeDef* DMA_Handle1 = nullptr;
    DMA_HandleTypeDef* DMA_Handle2 = nullptr;
};

struct DAC_ChannelConfTypeDef {
    uint32_t DAC_HighFrequency = 0;
    FunctionalState DAC_DMADoubleDataMode = DISABLE;
    FunctionalState DAC_SignedFormat = DISABLE;
    uint32_t DAC_SampleAndHold = 0;
    uint32_t DAC_Trigger = 0;
    uint32_t DAC_OutputBuffer = 0;
    uint32_t DAC_ConnectOnChipPeripheral = 0;
    uint32_t DAC_UserTrimming = 0;
};

inline constexpr uint32_t DAC_CHANNEL_1 = 0U;
inline constexpr uint32_t DAC_CHANNEL_2 = 16U;
inline constexpr uint32_t DAC_ALIGN_12B_R = 0U;
inline constexpr uint32_t DAC_TRIGGER_NONE = 0U;
inline constexpr uint32_t DAC_TRIGGER_T7_TRGO = 6U;
inline constexpr uint32_t DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_80MHZ = 2U;
inline constexpr uint32_t DAC_SAMPLEANDHOLD_DISABLE = 0U;
inline constexpr uint32_t DAC_OUTPUTBUFFER_ENABLE = 0U;
inline constexpr uint32_t DAC_CHIPCONNECT_EXTERNAL = 1U;
inline constexpr uint32_t DAC_TRIMMING_FACTORY = 0U;

// ---- CORDIC ----
struct CORDIC_HandleTypeDef {
    void* Instance = nullptr;
};

struct CORDIC_ConfigTypeDef {
    uint32_t Function = 0;
    uint32_t Scale = 0;
    uint32_t InSize = 0;
    uint32_t OutSize = 0;
    uint32_t NbWrite = 0;
    uint32_t NbRead = 0;
    uint32_t Precision = 0;
};

inline constexpr uint32_t CORDIC_FUNCTION_SINE = 1U;
inline constexpr uint32_t CORDIC_SCALE_0 = 0U;
inline constexpr uint32_t CORDIC_INSIZE_32BITS = 0U;
inline constexpr uint32_t CORDIC_OUTSIZE_32BITS = 0U;
inline constexpr uint32_t CORDIC_NBWRITE_1 = 0U;
inline constexpr uint32_t CORDIC_NBREAD_1 = 0U;
inline constexpr uint32_t CORDIC_PRECISION_6CYCLES = 6U;

// ---- GPDMA Linked List ----
struct DMA_InitTypeDef {
    uint32_t Request = 0;
    uint32_t BlkHWRequest = 0;
    uint32_t Direction = 0;
    uint32_t SrcInc = 0;
    uint32_t DestInc = 0;
    uint32_t SrcDataWidth = 0;
    uint32_t DestDataWidth = 0;
    uint32_t SrcBurstLength = 0;
    uint32_t DestBurstLength = 0;
    uint32_t TransferAllocatedPort = 0;
    uint32_t TransferEventMode = 0;
    uint32_t Mode = 0;
};

struct DMA_DataHandlingConfTypeDef {
    uint32_t DataExchange = 0;
    uint32_t DataAlignment = 0;
};

struct DMA_TriggerConfTypeDef {
    uint32_t TriggerPolarity = 0;
};

struct DMA_NodeConfTypeDef {
    uint32_t NodeType = 0;
    DMA_InitTypeDef Init{};
    DMA_DataHandlingConfTypeDef DataHandlingConfig{};
    DMA_TriggerConfTypeDef TriggerConfig{};
    uint32_t SrcAddress = 0;
    uint32_t DstAddress = 0;
    uint32_t DataSize = 0;
};

struct DMA_NodeTypeDef {
    DMA_NodeConfTypeDef cfg{};
};

struct DMA_QListTypeDef {
    DMA_NodeTypeDef* head = nullptr;
    bool circular = false;
};

struct DMA_HandleTypeDef {
    void* Parent = nullptr;
    DMA_QListTypeDef* linked_queue = nullptr;
};

inline constexpr uint32_t DMA_GPDMA_LINEAR_NODE = 1U;
inline constexpr uint32_t GPDMA1_REQUEST_DAC1_CH1 = 1U;
inline constexpr uint32_t GPDMA1_REQUEST_DAC1_CH2 = 2U;
inline constexpr uint32_t DMA_BREQ_SINGLE_BURST = 0U;
inline constexpr uint32_t DMA_MEMORY_TO_PERIPH = 1U;
inline constexpr uint32_t DMA_SINC_INCREMENTED = 1U;
inline constexpr uint32_t DMA_DINC_FIXED = 0U;
inline constexpr uint32_t DMA_SRC_DATAWIDTH_HALFWORD = 1U;
inline constexpr uint32_t DMA_DEST_DATAWIDTH_HALFWORD = 1U;
inline constexpr uint32_t DMA_SRC_DATAWIDTH_WORD = 2U;
inline constexpr uint32_t DMA_DEST_DATAWIDTH_WORD = 2U;
inline constexpr uint32_t DMA_SRC_ALLOCATED_PORT0 = 0U;
inline constexpr uint32_t DMA_DEST_ALLOCATED_PORT0 = 0U;
inline constexpr uint32_t DMA_DEST_ALLOCATED_PORT1 = 1U;
inline constexpr uint32_t DMA_TCEM_BLOCK_TRANSFER = 0U;
inline constexpr uint32_t DMA_NORMAL = 0U;
inline constexpr uint32_t DMA_EXCHANGE_NONE = 0U;
inline constexpr uint32_t DMA_DATA_RIGHTALIGN_ZEROPADDED = 0U;
inline constexpr uint32_t DMA_TRIG_POLARITY_MASKED = 0U;

#define __HAL_LINKDMA(handle, field, dma_handle) \
    do { (handle)->field = &(dma_handle); (dma_handle).Parent = (handle); } while (0)

// ---- Peripheral instance pointers (backed by FakeHW) ----
extern SCB_Type* SCB;
extern RCC_TypeDef* RCC;
extern GPIO_TypeDef* GPIOA;
extern GPIO_TypeDef* GPIOB;
extern GPIO_TypeDef* GPIOC;
extern GPIO_TypeDef* GPIOD;
extern GPIO_TypeDef* GPIOE;
extern GPIO_TypeDef* GPIOF;
extern GPIO_TypeDef* GPIOG;
extern GPIO_TypeDef* GPIOH;
extern TIM_TypeDef* TIM1;
extern TIM_TypeDef* TIM2;
extern TIM_TypeDef* TIM3;
extern TIM_TypeDef* TIM4;
extern TIM_TypeDef* TIM5;
extern TIM_TypeDef* TIM7;
extern TIM_TypeDef* TIM8;
extern TIM_TypeDef* TIM16;
extern DAC_TypeDef* DAC1;
extern USART_TypeDef* LPUART1;
extern USART_TypeDef* USART1;
extern SPI_TypeDef* SPI3;

// ---- TIM macros ----
#define __HAL_TIM_GET_COUNTER(htim) ((htim)->Instance->CNT)
#define __HAL_TIM_SET_COUNTER(htim, val) ((htim)->Instance->CNT = (val))
#define __HAL_TIM_SET_PRESCALER(htim, val) ((htim)->Instance->PSC = (val))
#define __HAL_TIM_SET_AUTORELOAD(htim, val) ((htim)->Instance->ARR = (val))
#define __HAL_TIM_GET_FLAG(htim, flag) ((((htim)->Instance->SR & (flag)) != 0U) ? SET : RESET)
#define __HAL_TIM_CLEAR_FLAG(htim, flag) ((htim)->Instance->SR &= ~(flag))
#define __HAL_TIM_SET_COMPARE(htim, ch, val) fake_tim_set_compare((htim), (ch), (val))

#define __HAL_RCC_TIM1_CLK_ENABLE() fake_rcc_tim_clk_enable(1U)
#define __HAL_RCC_TIM3_CLK_ENABLE() fake_rcc_tim_clk_enable(3U)
#define __HAL_RCC_TIM4_CLK_ENABLE() fake_rcc_tim_clk_enable(4U)

#define __HAL_GPIO_EXTI_CLEAR_RISING_IT(mask) fake_exti_clear_rising(mask)
#define __HAL_GPIO_EXTI_CLEAR_FALLING_IT(mask) fake_exti_clear_falling(mask)

// ---- Fake C HAL / CMSIS APIs ----
extern "C" {
    uint32_t __get_IPSR(void);
    void __disable_irq(void);
    void NVIC_SystemReset(void);

    uint32_t HAL_RCC_GetPCLK1Freq(void);
    uint32_t HAL_RCC_GetPCLK2Freq(void);
    uint32_t HAL_GetUIDw0(void);
    uint32_t HAL_GetUIDw1(void);
    uint32_t HAL_GetUIDw2(void);

    void HAL_GPIO_Init(GPIO_TypeDef* GPIOx, const GPIO_InitTypeDef* GPIO_Init);
    void HAL_GPIO_DeInit(GPIO_TypeDef* GPIOx, uint32_t GPIO_Pin);
    void HAL_GPIO_WritePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
    GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin);
    void HAL_GPIO_TogglePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin);
    void HAL_GPIO_EXTI_IRQHandler(uint16_t GPIO_Pin);
    void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin);
    void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin);

    void HAL_NVIC_SetPriority(IRQn_Type IRQn, uint32_t PreemptPriority, uint32_t SubPriority);
    void HAL_NVIC_EnableIRQ(IRQn_Type IRQn);
    void HAL_NVIC_DisableIRQ(IRQn_Type IRQn);
    void HAL_NVIC_ClearPendingIRQ(IRQn_Type IRQn);

    uint32_t HAL_RTCEx_BKUPRead(RTC_HandleTypeDef* hrtc, uint32_t BackupRegister);
    void HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef* hrtc, uint32_t BackupRegister, uint32_t Data);
    HAL_StatusTypeDef HAL_RTC_SetTime(RTC_HandleTypeDef* hrtc, RTC_TimeTypeDef* sTime, uint32_t Format);
    HAL_StatusTypeDef HAL_RTC_SetDate(RTC_HandleTypeDef* hrtc, RTC_DateTypeDef* sDate, uint32_t Format);
    HAL_StatusTypeDef HAL_RTC_GetTime(RTC_HandleTypeDef* hrtc, RTC_TimeTypeDef* sTime, uint32_t Format);
    HAL_StatusTypeDef HAL_RTC_GetDate(RTC_HandleTypeDef* hrtc, RTC_DateTypeDef* sDate, uint32_t Format);

    HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef* htim);
    HAL_StatusTypeDef HAL_TIM_Base_Stop(TIM_HandleTypeDef* htim);
    HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* htim);
    HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef* htim);
    HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef* htim, const TIM_OC_InitTypeDef* sConfig, uint32_t Channel);
    HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef* htim, uint32_t Channel);
    HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef* htim, uint32_t Channel);
    HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef* htim, uint32_t Channel);
    HAL_StatusTypeDef HAL_TIMEx_PWMN_Stop(TIM_HandleTypeDef* htim, uint32_t Channel);

    HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef* hadc, uint32_t CalibrationMode, uint32_t SingleDiff);
    HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef* hadc, const ADC_ChannelConfTypeDef* sConfig);
    HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef* hadc);
    HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef* hadc);
    HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef* hadc, uint32_t Timeout);
    uint32_t HAL_ADC_GetValue(const ADC_HandleTypeDef* hadc);

    HAL_StatusTypeDef HAL_DAC_ConfigChannel(DAC_HandleTypeDef* hdac, const DAC_ChannelConfTypeDef* sConfig, uint32_t Channel);
    HAL_StatusTypeDef HAL_DAC_SetValue(DAC_HandleTypeDef* hdac, uint32_t Channel, uint32_t Alignment, uint32_t Data);
    HAL_StatusTypeDef HAL_DAC_Start(DAC_HandleTypeDef* hdac, uint32_t Channel);
    HAL_StatusTypeDef HAL_DAC_Stop(DAC_HandleTypeDef* hdac, uint32_t Channel);
    HAL_StatusTypeDef HAL_DAC_Start_DMA(DAC_HandleTypeDef* hdac, uint32_t Channel, const uint32_t* pData, uint32_t Length, uint32_t Alignment);
    HAL_StatusTypeDef HAL_DAC_Stop_DMA(DAC_HandleTypeDef* hdac, uint32_t Channel);

    HAL_StatusTypeDef HAL_CORDIC_Configure(CORDIC_HandleTypeDef* hcordic, const CORDIC_ConfigTypeDef* sConfig);
    HAL_StatusTypeDef HAL_CORDIC_Calculate(CORDIC_HandleTypeDef* hcordic, const int32_t* pInBuff, int32_t* pOutBuff, uint32_t NbCalc, uint32_t Timeout);

    HAL_StatusTypeDef HAL_DMAEx_List_BuildNode(const DMA_NodeConfTypeDef* pNodeConfig, DMA_NodeTypeDef* pNode);
    HAL_StatusTypeDef HAL_DMAEx_List_InsertNode_Tail(DMA_QListTypeDef* pQList, DMA_NodeTypeDef* pNewNode);
    HAL_StatusTypeDef HAL_DMAEx_List_SetCircularMode(DMA_QListTypeDef* pQList);
    HAL_StatusTypeDef HAL_DMAEx_List_LinkQ(DMA_HandleTypeDef* hdma, DMA_QListTypeDef* pQList);

    HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size);
    void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart);
    void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart);

    HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size);
    void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi);
    void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi);

    void fake_tim_set_compare(TIM_HandleTypeDef* htim, uint32_t ch, uint32_t val);
    void fake_rcc_tim_clk_enable(uint32_t tim_num);
    void fake_exti_clear_rising(uint16_t mask);
    void fake_exti_clear_falling(uint16_t mask);
}

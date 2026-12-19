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
#define UART_WORDLENGTH_8B          0x00000000U
#define UART_WORDLENGTH_9B          0x00001000U
#define UART_STOPBITS_1             0x00000000U
#define UART_STOPBITS_2             0x00002000U
#define UART_PARITY_NONE            0x00000000U
#define UART_PARITY_EVEN            0x00000400U
#define UART_PARITY_ODD             0x00000600U
#define HAL_UART_RXEVENT_TC         0x00000000U
#define HAL_UART_RXEVENT_HT         0x00000001U
#define HAL_UART_RXEVENT_IDLE       0x00000002U

struct USART_TypeDef {
    uint32_t CR1 = 0;
    uint32_t ISR = 0;
    uint32_t TDR = 0;
};

struct UART_InitTypeDef {
    uint32_t BaudRate = 115200U;
    uint32_t WordLength = UART_WORDLENGTH_8B;
    uint32_t StopBits = UART_STOPBITS_1;
    uint32_t Parity = UART_PARITY_NONE;
};

struct DMA_HandleTypeDef;

struct UART_HandleTypeDef {
    USART_TypeDef* Instance = nullptr;
    UART_InitTypeDef Init{};
    DMA_HandleTypeDef* hdmatx = nullptr;
    DMA_HandleTypeDef* hdmarx = nullptr;
    uint32_t RxEventType = HAL_UART_RXEVENT_TC;
};

// ---- SPI ----
#define SPI_MODE_MASTER             0x00000001U
#define SPI_MODE_SLAVE              0x00000000U
#define SPI_DIRECTION_2LINES        0x00000000U
#define SPI_DATASIZE_4BIT           0x00000003U
#define SPI_DATASIZE_8BIT           0x00000007U
#define SPI_POLARITY_LOW            0x00000000U
#define SPI_POLARITY_HIGH           0x00000001U
#define SPI_PHASE_1EDGE             0x00000000U
#define SPI_PHASE_2EDGE             0x00000001U
#define SPI_NSS_SOFT                0x00000001U
#define SPI_FIRSTBIT_MSB            0x00000000U
#define SPI_FIRSTBIT_LSB            0x00000001U
#define SPI_NSS_PULSE_DISABLE       0x00000000U
#define SPI_NSS_PULSE_ENABLE        0x00000001U
#define SPI_BAUDRATEPRESCALER_2     0x00000000U
#define SPI_BAUDRATEPRESCALER_4     0x00000001U
#define SPI_BAUDRATEPRESCALER_8     0x00000002U
#define SPI_BAUDRATEPRESCALER_16    0x00000003U
#define SPI_BAUDRATEPRESCALER_32    0x00000004U
#define SPI_BAUDRATEPRESCALER_64    0x00000005U
#define SPI_BAUDRATEPRESCALER_128   0x00000006U
#define SPI_BAUDRATEPRESCALER_256   0x00000007U

struct SPI_TypeDef {
    uint32_t CR1 = 0;
    uint32_t SR = 0;
};

struct SPI_InitTypeDef {
    uint32_t Mode = SPI_MODE_MASTER;
    uint32_t Direction = SPI_DIRECTION_2LINES;
    uint32_t DataSize = SPI_DATASIZE_4BIT;
    uint32_t CLKPolarity = SPI_POLARITY_LOW;
    uint32_t CLKPhase = SPI_PHASE_1EDGE;
    uint32_t NSS = SPI_NSS_SOFT;
    uint32_t BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    uint32_t FirstBit = SPI_FIRSTBIT_MSB;
    uint32_t NSSPMode = SPI_NSS_PULSE_ENABLE;
};

struct DMA_HandleTypeDef;

struct SPI_HandleTypeDef {
    SPI_TypeDef* Instance = nullptr;
    SPI_InitTypeDef Init{};
    DMA_HandleTypeDef* hdmatx = nullptr;
    DMA_HandleTypeDef* hdmarx = nullptr;
};

// ---- I2C ----
#define I2C_MEMADD_SIZE_8BIT        0x00000001U
#define I2C_MEMADD_SIZE_16BIT       0x00000010U
#define I2C_ANALOGFILTER_ENABLE     0x00000000U
#define I2C_ANALOGFILTER_DISABLE    0x00001000U

struct I2C_TypeDef {
    uint32_t CR1 = 0;
    uint32_t TIMINGR = 0;
};

struct I2C_InitTypeDef {
    uint32_t Timing = 0x30909DECU;
};

struct I2C_HandleTypeDef {
    I2C_TypeDef* Instance = nullptr;
    I2C_InitTypeDef Init{};
    DMA_HandleTypeDef* hdmatx = nullptr;
    DMA_HandleTypeDef* hdmarx = nullptr;
};

// ---- FDCAN ----
#define FDCAN_CLOCK_DIV1                0U
#define FDCAN_FRAME_CLASSIC             0U
#define FDCAN_FRAME_FD_NO_BRS           1U
#define FDCAN_FRAME_FD_BRS              2U
#define FDCAN_MODE_NORMAL               0U
#define FDCAN_MODE_BUS_MONITORING       1U
#define FDCAN_MODE_INTERNAL_LOOPBACK    2U
#define FDCAN_MODE_EXTERNAL_LOOPBACK    3U
#define FDCAN_TX_FIFO_OPERATION         0U
#define FDCAN_STANDARD_ID               0U
#define FDCAN_EXTENDED_ID               1U
#define FDCAN_DATA_FRAME                0U
#define FDCAN_REMOTE_FRAME              1U
#define FDCAN_ESI_ACTIVE                0U
#define FDCAN_BRS_OFF                   0U
#define FDCAN_BRS_ON                    1U
#define FDCAN_CLASSIC_CAN               0U
#define FDCAN_FD_CAN                    1U
#define FDCAN_NO_TX_EVENTS              0U
#define FDCAN_FILTER_RANGE              0U
#define FDCAN_FILTER_DUAL               1U
#define FDCAN_FILTER_MASK               2U
#define FDCAN_FILTER_DISABLE            0U
#define FDCAN_FILTER_TO_RXFIFO0         1U
#define FDCAN_FILTER_TO_RXFIFO1         2U
#define FDCAN_ACCEPT_IN_RX_FIFO0        0U
#define FDCAN_REJECT                    2U
#define FDCAN_FILTER_REMOTE             0U
#define FDCAN_RX_FIFO0                  0U
#define FDCAN_RX_FIFO1                  1U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE   0x0001U
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST  0x0004U
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE   0x0008U
#define FDCAN_IT_RX_FIFO1_MESSAGE_LOST  0x0020U
#define FDCAN_IT_TX_FIFO_EMPTY          0x0200U
#define FDCAN_DLC_BYTES_0               0x00000000U
#define FDCAN_DLC_BYTES_1               0x00010000U
#define FDCAN_DLC_BYTES_2               0x00020000U
#define FDCAN_DLC_BYTES_3               0x00030000U
#define FDCAN_DLC_BYTES_4               0x00040000U
#define FDCAN_DLC_BYTES_5               0x00050000U
#define FDCAN_DLC_BYTES_6               0x00060000U
#define FDCAN_DLC_BYTES_7               0x00070000U
#define FDCAN_DLC_BYTES_8               0x00080000U
#define FDCAN_DLC_BYTES_12              0x00090000U
#define FDCAN_DLC_BYTES_16              0x000A0000U
#define FDCAN_DLC_BYTES_20              0x000B0000U
#define FDCAN_DLC_BYTES_24              0x000C0000U
#define FDCAN_DLC_BYTES_32              0x000D0000U
#define FDCAN_DLC_BYTES_48              0x000E0000U
#define FDCAN_DLC_BYTES_64              0x000F0000U

struct FDCAN_GlobalTypeDef {
    uint32_t CCCR = 0;
};

struct FDCAN_InitTypeDef {
    uint32_t ClockDivider = FDCAN_CLOCK_DIV1;
    uint32_t FrameFormat = FDCAN_FRAME_CLASSIC;
    uint32_t Mode = FDCAN_MODE_NORMAL;
    FunctionalState AutoRetransmission = DISABLE;
    FunctionalState TransmitPause = DISABLE;
    FunctionalState ProtocolException = DISABLE;
    uint32_t NominalPrescaler = 16U;
    uint32_t NominalSyncJumpWidth = 1U;
    uint32_t NominalTimeSeg1 = 1U;
    uint32_t NominalTimeSeg2 = 1U;
    uint32_t DataPrescaler = 1U;
    uint32_t DataSyncJumpWidth = 1U;
    uint32_t DataTimeSeg1 = 1U;
    uint32_t DataTimeSeg2 = 1U;
    uint32_t StdFiltersNbr = 0U;
    uint32_t ExtFiltersNbr = 0U;
    uint32_t TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
};

struct FDCAN_FilterTypeDef {
    uint32_t IdType = 0;
    uint32_t FilterIndex = 0;
    uint32_t FilterType = 0;
    uint32_t FilterConfig = 0;
    uint32_t FilterID1 = 0;
    uint32_t FilterID2 = 0;
};

struct FDCAN_TxHeaderTypeDef {
    uint32_t Identifier = 0;
    uint32_t IdType = 0;
    uint32_t TxFrameType = 0;
    uint32_t DataLength = 0;
    uint32_t ErrorStateIndicator = 0;
    uint32_t BitRateSwitch = 0;
    uint32_t FDFormat = 0;
    uint32_t TxEventFifoControl = 0;
    uint32_t MessageMarker = 0;
};

struct FDCAN_RxHeaderTypeDef {
    uint32_t Identifier = 0;
    uint32_t IdType = 0;
    uint32_t RxFrameType = 0;
    uint32_t DataLength = 0;
    uint32_t ErrorStateIndicator = 0;
    uint32_t BitRateSwitch = 0;
    uint32_t FDFormat = 0;
    uint32_t RxTimestamp = 0;
    uint32_t FilterIndex = 0;
    uint32_t IsFilterMatchingFrame = 0;
};

struct FDCAN_ProtocolStatusTypeDef {
    uint32_t ErrorPassive = 0;
    uint32_t Warning = 0;
    uint32_t BusOff = 0;
};

struct FDCAN_ErrorCountersTypeDef {
    uint32_t TxErrorCnt = 0;
    uint32_t RxErrorCnt = 0;
};

struct FDCAN_HandleTypeDef {
    FDCAN_GlobalTypeDef* Instance = nullptr;
    FDCAN_InitTypeDef Init{};
};

// ---- SAI ----
#define SAI_AUDIO_FREQUENCY_8K          8000U
#define SAI_AUDIO_FREQUENCY_16K         16000U
#define SAI_AUDIO_FREQUENCY_32K         32000U
#define SAI_AUDIO_FREQUENCY_44K         44100U
#define SAI_AUDIO_FREQUENCY_48K         48000U
#define SAI_AUDIO_FREQUENCY_96K         96000U
#define SAI_SLOTACTIVE_0                0x00000001U

struct SAI_Block_TypeDef {
    uint32_t CR1 = 0;
    uint32_t DR = 0;
};

struct SAI_InitTypeDef {
    uint32_t AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
};

struct SAI_SlotInitTypeDef {
    uint32_t SlotActive = SAI_SLOTACTIVE_0;
};

struct SAI_HandleTypeDef {
    SAI_Block_TypeDef* Instance = nullptr;
    SAI_InitTypeDef Init{};
    SAI_SlotInitTypeDef SlotInit{};
    DMA_HandleTypeDef* hdmatx = nullptr;
    DMA_HandleTypeDef* hdmarx = nullptr;
};

// ---- PSSI ----
#define HAL_PSSI_8BITS                  0U
#define HAL_PSSI_8LINES                 0U
#define HAL_PSSI_DE_RDY_DISABLE         0U
#define HAL_PSSI_RDY_ENABLE             1U
#define HAL_PSSI_DE_ENABLE              2U
#define HAL_PSSI_DE_RDY_ALT_ENABLE      3U
#define HAL_PSSI_FALLING_EDGE           0U
#define HAL_PSSI_RISING_EDGE            1U
#define HAL_PSSI_DEPOL_ACTIVE_LOW       0U
#define HAL_PSSI_DEPOL_ACTIVE_HIGH      1U
#define HAL_PSSI_RDYPOL_ACTIVE_LOW      0U
#define HAL_PSSI_RDYPOL_ACTIVE_HIGH     1U

struct PSSI_TypeDef {
    uint32_t CR = 0;
    uint32_t DR = 0;
};

struct PSSI_InitTypeDef {
    uint32_t DataWidth = HAL_PSSI_8BITS;
    uint32_t BusWidth = HAL_PSSI_8LINES;
    uint32_t ControlSignal = HAL_PSSI_DE_RDY_ALT_ENABLE;
    uint32_t ClockPolarity = HAL_PSSI_FALLING_EDGE;
    uint32_t DataEnablePolarity = HAL_PSSI_DEPOL_ACTIVE_LOW;
    uint32_t ReadyPolarity = HAL_PSSI_RDYPOL_ACTIVE_LOW;
};

struct PSSI_HandleTypeDef {
    PSSI_TypeDef* Instance = nullptr;
    PSSI_InitTypeDef Init{};
    DMA_HandleTypeDef* hdmatx = nullptr;
    DMA_HandleTypeDef* hdmarx = nullptr;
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
    DMA_InitTypeDef Init{};
    void* Parent = nullptr;
    DMA_QListTypeDef* linked_queue = nullptr;
};

inline constexpr uint32_t DMA_GPDMA_LINEAR_NODE = 1U;
inline constexpr uint32_t GPDMA1_REQUEST_DAC1_CH1 = 1U;
inline constexpr uint32_t GPDMA1_REQUEST_DAC1_CH2 = 2U;
inline constexpr uint32_t GPDMA1_REQUEST_SAI1_A = 36U;
inline constexpr uint32_t DMA_BREQ_SINGLE_BURST = 0U;
inline constexpr uint32_t DMA_PERIPH_TO_MEMORY = 0U;
inline constexpr uint32_t DMA_MEMORY_TO_PERIPH = 1U;
inline constexpr uint32_t DMA_SINC_FIXED = 0U;
inline constexpr uint32_t DMA_SINC_INCREMENTED = 1U;
inline constexpr uint32_t DMA_DINC_FIXED = 0U;
inline constexpr uint32_t DMA_DINC_INCREMENTED = 1U;
inline constexpr uint32_t DMA_SRC_DATAWIDTH_BYTE = 0U;
inline constexpr uint32_t DMA_DEST_DATAWIDTH_BYTE = 0U;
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
extern SPI_TypeDef* SPI2;
extern SPI_TypeDef* SPI3;
extern I2C_TypeDef* I2C2;
extern I2C_TypeDef* I2C4;
extern FDCAN_GlobalTypeDef* FDCAN1;
extern SAI_Block_TypeDef* SAI1_Block_A;
extern PSSI_TypeDef* PSSI;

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

    HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef* hdma);
    HAL_StatusTypeDef HAL_DMAEx_List_BuildNode(const DMA_NodeConfTypeDef* pNodeConfig, DMA_NodeTypeDef* pNode);
    HAL_StatusTypeDef HAL_DMAEx_List_InsertNode_Tail(DMA_QListTypeDef* pQList, DMA_NodeTypeDef* pNewNode);
    HAL_StatusTypeDef HAL_DMAEx_List_SetCircularMode(DMA_QListTypeDef* pQList);
    HAL_StatusTypeDef HAL_DMAEx_List_LinkQ(DMA_HandleTypeDef* hdma, DMA_QListTypeDef* pQList);

    HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef* huart);
    HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef* huart, const uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef* huart, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef* huart);
    HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef* huart);
    void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart);
    void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart);
    void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart);
    void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size);

    HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef* hspi);
    HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef* hspi);
    HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef* hspi, const uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef* hspi, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_SPI_Receive_DMA(SPI_HandleTypeDef* hspi, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef* hspi, const uint8_t* pTxData, uint8_t* pRxData, uint16_t Size);
    void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi);
    void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef* hspi);
    void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi);
    void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi);

    HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef* hi2c);
    HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef* hi2c);
    HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef* hi2c, uint32_t AnalogFilter);
    HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef* hi2c, uint32_t DigitalFilter);
    HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint32_t Trials, uint32_t Timeout);
    HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_I2C_Master_Transmit_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_I2C_Master_Receive_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_I2C_Mem_Write_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_I2C_Mem_Read_DMA(I2C_HandleTypeDef* hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_I2C_Master_Abort_IT(I2C_HandleTypeDef* hi2c, uint16_t DevAddress);
    void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c);
    void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c);
    void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef* hi2c);
    void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* hi2c);
    void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c);

    HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef* hfdcan);
    HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef* hfdcan, const FDCAN_FilterTypeDef* sFilterConfig);
    HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef* hfdcan, uint32_t NonMatchingStd, uint32_t NonMatchingExt, uint32_t RejectRemoteStd, uint32_t RejectRemoteExt);
    HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef* hfdcan, uint32_t ActiveITs, uint32_t BufferIndexes);
    HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef* hfdcan);
    HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef* hfdcan);
    HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef* hfdcan, const FDCAN_TxHeaderTypeDef* pTxHeader, const uint8_t* pTxData);
    HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef* hfdcan, uint32_t RxLocation, FDCAN_RxHeaderTypeDef* pRxHeader, uint8_t* pRxData);
    uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo);
    uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef* hfdcan);
    HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef* hfdcan, FDCAN_ProtocolStatusTypeDef* ProtocolStatus);
    HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef* hfdcan, FDCAN_ErrorCountersTypeDef* ErrorCounters);
    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs);
    void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo1ITs);
    void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef* hfdcan);
    void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t BufferIndexes);

    HAL_StatusTypeDef HAL_SAI_Init(SAI_HandleTypeDef* hsai);
    HAL_StatusTypeDef HAL_SAI_Receive(SAI_HandleTypeDef* hsai, uint8_t* pData, uint16_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_SAI_Receive_DMA(SAI_HandleTypeDef* hsai, uint8_t* pData, uint16_t Size);
    HAL_StatusTypeDef HAL_SAI_DMAStop(SAI_HandleTypeDef* hsai);
    HAL_StatusTypeDef HAL_SAI_DMAPause(SAI_HandleTypeDef* hsai);
    HAL_StatusTypeDef HAL_SAI_DMAResume(SAI_HandleTypeDef* hsai);
    void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef* hsai);
    void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef* hsai);
    void HAL_SAI_ErrorCallback(SAI_HandleTypeDef* hsai);

    HAL_StatusTypeDef HAL_PSSI_Init(PSSI_HandleTypeDef* hpssi);
    HAL_StatusTypeDef HAL_PSSI_Receive(PSSI_HandleTypeDef* hpssi, uint8_t* pData, uint32_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_PSSI_Transmit(PSSI_HandleTypeDef* hpssi, uint8_t* pData, uint32_t Size, uint32_t Timeout);
    HAL_StatusTypeDef HAL_PSSI_Receive_DMA(PSSI_HandleTypeDef* hpssi, uint32_t* pData, uint32_t Size);
    HAL_StatusTypeDef HAL_PSSI_Transmit_DMA(PSSI_HandleTypeDef* hpssi, uint32_t* pData, uint32_t Size);
    HAL_StatusTypeDef HAL_PSSI_Abort_DMA(PSSI_HandleTypeDef* hpssi);
    void HAL_PSSI_TxCpltCallback(PSSI_HandleTypeDef* hpssi);
    void HAL_PSSI_RxCpltCallback(PSSI_HandleTypeDef* hpssi);
    void HAL_PSSI_ErrorCallback(PSSI_HandleTypeDef* hpssi);

    void fake_tim_set_compare(TIM_HandleTypeDef* htim, uint32_t ch, uint32_t val);
    void fake_rcc_tim_clk_enable(uint32_t tim_num);
    void fake_exti_clear_rising(uint16_t mask);
    void fake_exti_clear_falling(uint16_t mask);
}

#include "qno_signal.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "stm32u5xx_hal.h"
#include "adc.h"
#include "cordic.h"
#include "dac.h"
#include "gpdma.h"
#include "tim.h"

namespace {
    inline constexpr uint32_t MAX_WAVE_SAMPLES = 256U;
    inline constexpr uint32_t MIN_WAVE_SAMPLES = 16U;
    inline constexpr uint32_t MAX_DAC_SAMPLE_RATE = 1000000U; //hz
    inline constexpr float VREF_DEFAULT = 3300.0f; //3v3
    inline constexpr double TWO_PI = 6.28318530717958647692;
    inline constexpr uint32_t MAX_PWM_ARR = 65534U;

    static_assert(MIN_WAVE_SAMPLES >= 2U && MIN_WAVE_SAMPLES <= MAX_WAVE_SAMPLES, "Invalid DAC wave sample bounds");
    static_assert(QNO::Signal::DAC_12_MAX == 4095U, "DAC_12_MAX must match 12-bit DAC resolution");
    static_assert(QNO::Signal::PWM_DUTY_MAX > 0U, "PWM_DUTY_MAX must be > 0");
    static_assert(MAX_PWM_ARR <= 65535U, "MAX_PWM_ARR must fit in 16-bit timer ARR");

    enum class PWMTimerID : uint8_t {
        TIM_1 = 0,
        TIM_3 = 1,
        TIM_4 = 2,
        COUNT = 3
    };

    struct PWMPinMap {
        PWMTimerID timer;
        uint32_t channel;
        uint8_t channel_idx; //0-3
        uint8_t af;
        bool complementary;
    };

    struct PWMTimerState {
        TIM_HandleTypeDef handle{};
        bool initialized = false;
        uint32_t frequency = 0U;
        uint32_t arr = 0U;
        bool ch_active[4] = { false, false, false, false };
        uint32_t ch_duty[4] = { 0U, 0U, 0U, 0U };
    };

    PWMTimerState pwm_timers[static_cast<size_t>(PWMTimerID::COUNT)]{};

    bool adc_calibrated = false;
    bool cordic_configured = false;

    uint32_t dac_wave_buf[2][MAX_WAVE_SAMPLES]{};
    DMA_NodeTypeDef dac_dma_node[2]{};
    DMA_QListTypeDef dac_dma_queue[2]{};
    bool dac_dma_linked[2] = { false, false };
    bool dac_gen_active[2] = { false, false };

    int32_t cordic_in_buf[MAX_WAVE_SAMPLES]{};
    int32_t cordic_out_buf[MAX_WAVE_SAMPLES]{};

    QNO::Mutex adc_mutex{};
    QNO::Mutex dac_mutex{};
    QNO::Mutex pwm_mutex{};

    bool initialized = false;

    constexpr bool pinToADCChannel(QNO::Pins pin, uint32_t& channel) {
        switch (pin) {
            case QNO::A0: channel = ADC_CHANNEL_9; return true; // PA4
            case QNO::A1: channel = ADC_CHANNEL_10; return true; // PA5
            case QNO::A2: channel = ADC_CHANNEL_11; return true; // PA6
            case QNO::A3: channel = ADC_CHANNEL_12; return true; // PA7
            case QNO::A4: channel = ADC_CHANNEL_2; return true; // PC1
            case QNO::A5: channel = ADC_CHANNEL_1; return true; // PC0
            default: return false;
        }
    }

    constexpr bool pinToDACChannel(QNO::Pins pin, uint32_t& channel) {
        switch (pin) {
            case QNO::A0: channel = DAC_CHANNEL_1; return true; // PA4
            case QNO::A1: channel = DAC_CHANNEL_2; return true; // PA5
            default: return false;
        }
    }

    constexpr bool pinToPWMMap(QNO::Pins pin, PWMPinMap& out) {
        switch (pin) {
            case QNO::D5:  out = { PWMTimerID::TIM_1, TIM_CHANNEL_4, 3U, GPIO_AF1_TIM1, false }; return true; // PA11
            case QNO::D11: out = { PWMTimerID::TIM_1, TIM_CHANNEL_3, 2U, GPIO_AF1_TIM1, true  }; return true; // PB15 (CH3N)
            case QNO::D12: out = { PWMTimerID::TIM_1, TIM_CHANNEL_2, 1U, GPIO_AF1_TIM1, true  }; return true; // PB14 (CH2N)
            case QNO::D13: out = { PWMTimerID::TIM_1, TIM_CHANNEL_1, 0U, GPIO_AF1_TIM1, true  }; return true; // PB13 (CH1N)

            case QNO::D3:  out = { PWMTimerID::TIM_3, TIM_CHANNEL_3, 2U, GPIO_AF2_TIM3, false }; return true; // PB0
            case QNO::D6:  out = { PWMTimerID::TIM_3, TIM_CHANNEL_4, 3U, GPIO_AF2_TIM3, false }; return true; // PB1
            case QNO::D8:  out = { PWMTimerID::TIM_3, TIM_CHANNEL_1, 0U, GPIO_AF2_TIM3, false }; return true; // PB4

            case QNO::D9:  out = { PWMTimerID::TIM_4, TIM_CHANNEL_3, 2U, GPIO_AF2_TIM4, false }; return true; // PB8
            case QNO::D10: out = { PWMTimerID::TIM_4, TIM_CHANNEL_4, 3U, GPIO_AF2_TIM4, false }; return true; // PB9

            default: return false;
        }
    }

    TIM_TypeDef* PWMTimerInstance(PWMTimerID id) {
        switch (id) {
            case PWMTimerID::TIM_1: return TIM1;
            case PWMTimerID::TIM_3: return TIM3;
            case PWMTimerID::TIM_4: return TIM4;
            default: return nullptr;
        }
    }
    
    uint32_t PWMTimerClock(PWMTimerID id) { //hz
        return (id == PWMTimerID::TIM_1) ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    }

    void enablePWMTimerClock(PWMTimerID id) {
        switch (id) {
            case PWMTimerID::TIM_1: __HAL_RCC_TIM1_CLK_ENABLE(); break;
            case PWMTimerID::TIM_3: __HAL_RCC_TIM3_CLK_ENABLE(); break;
            case PWMTimerID::TIM_4: __HAL_RCC_TIM4_CLK_ENABLE(); break;
            default: break;
        }
    }

    constexpr uint32_t indexToTimChannel(uint8_t idx) {
        switch (idx) {
            case 0U: return TIM_CHANNEL_1;
            case 1U: return TIM_CHANNEL_2;
            case 2U: return TIM_CHANNEL_3;
            default: return TIM_CHANNEL_4;
        }
    }

    constexpr uint32_t dutyToPulse(uint32_t duty, uint32_t arr) {
        const uint64_t ticks = static_cast<uint64_t>(arr) + 1ULL;
        const uint64_t scaled = (static_cast<uint64_t>(duty) * ticks + 0x7FFFFFFFULL) / 0xFFFFFFFFULL;
        return static_cast<uint32_t>(scaled);
    }

    void PWMPscArr(uint32_t tim_clk_hz, uint32_t frequency_hz, uint32_t& psc_out, uint32_t& arr_out) {
        uint32_t total_ticks = tim_clk_hz / frequency_hz;
        if (total_ticks < 2U) total_ticks = 2U;

        uint32_t psc = total_ticks / (MAX_PWM_ARR + 1U);
        if (psc > 65535U) psc = 65535U;

        uint32_t arr = total_ticks / (psc + 1U);
        arr = (arr > 1U) ? (arr - 1U) : 1U;
        if (arr > MAX_PWM_ARR) arr = MAX_PWM_ARR;

        psc_out = psc;
        arr_out = arr;
    }

    bool configurePWMTimer(PWMTimerID id, uint32_t frequency_hz) {
        auto& state = pwm_timers[static_cast<size_t>(id)];

        uint32_t psc = 0U;
        uint32_t arr = 0U;
        PWMPscArr(PWMTimerClock(id), frequency_hz, psc, arr);

        if (!state.initialized) {
            enablePWMTimerClock(id);

            state.handle.Instance = PWMTimerInstance(id);
            state.handle.Init = {
                .Prescaler = psc,
                .CounterMode = TIM_COUNTERMODE_UP,
                .Period = arr,
                .ClockDivision = TIM_CLOCKDIVISION_DIV1,
                .RepetitionCounter = 0U,
                .AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE
            };

            if (HAL_TIM_PWM_Init(&state.handle) != HAL_OK) {
                return false;
            }

            state.initialized = true;
            state.frequency = frequency_hz;
            state.arr = arr;
            return true;
        }

        if (state.frequency != frequency_hz) {
            __HAL_TIM_SET_PRESCALER(&state.handle, psc);
            __HAL_TIM_SET_AUTORELOAD(&state.handle, arr);

            for (uint8_t i = 0U; i < 4U; i++) {
                if (state.ch_active[i]) {
                    __HAL_TIM_SET_COMPARE(&state.handle, indexToTimChannel(i), dutyToPulse(state.ch_duty[i], arr));
                }
            }

            state.handle.Instance->EGR = TIM_EGR_UG;
            state.frequency = frequency_hz;
            state.arr = arr;
        }

        return true;
    }

    constexpr size_t DACChannelIndex(uint32_t dac_ch) {
        return (dac_ch == DAC_CHANNEL_1) ? 0U : 1U;
    }

    void verifyADCCalibration() {
        if (!adc_calibrated) {
            HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED);
            adc_calibrated = true;
        }
    }

    void verifyCordicConfig() {
        if (cordic_configured) return;

        CORDIC_ConfigTypeDef cfg = {
            .Function = CORDIC_FUNCTION_SINE,
            .Scale = CORDIC_SCALE_0,
            .InSize = CORDIC_INSIZE_32BITS,
            .OutSize = CORDIC_OUTSIZE_32BITS,
            .NbWrite = CORDIC_NBWRITE_1,
            .NbRead = CORDIC_NBREAD_1,
            .Precision = CORDIC_PRECISION_6CYCLES
        };

        HAL_CORDIC_Configure(&hcordic, &cfg);

        cordic_configured = true;
    }

    void setPinAnalog(QNO::Pins pin) {
        const auto [port, mask] = QNO::GPIO::getRaw(pin);
        if (port == nullptr) return;

        GPIO_InitTypeDef cfg = {
            .Pin = mask,
            .Mode = GPIO_MODE_ANALOG,
            .Pull = GPIO_NOPULL
        };
        
        HAL_GPIO_Init(port, &cfg);
    }

    void selectADCChannel(uint32_t adc_ch) {
        ADC_ChannelConfTypeDef adc_cfg = {
            .Channel = adc_ch,
            .Rank = ADC_REGULAR_RANK_1,
            .SamplingTime = ADC_SAMPLETIME_68CYCLES,
            .SingleDiff = ADC_SINGLE_ENDED,
            .OffsetNumber = ADC_OFFSET_NONE,
            .Offset = 0U
        };
        
        HAL_ADC_ConfigChannel(&hadc1, &adc_cfg);
    }

    void configureDACChannel(uint32_t dac_ch, uint32_t trigger) {
        DAC_ChannelConfTypeDef dac_cfg = {
            .DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_ABOVE_80MHZ,
            .DAC_DMADoubleDataMode = DISABLE,
            .DAC_SignedFormat = DISABLE,
            .DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE,
            .DAC_Trigger = trigger,
            .DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE,
            .DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL,
            .DAC_UserTrimming = DAC_TRIMMING_FACTORY
        };
        
        HAL_DAC_ConfigChannel(&hdac1, &dac_cfg, dac_ch);
    }

    bool verifyDACDMA(size_t idx) {
        if (dac_dma_linked[idx]) return true;

        DMA_HandleTypeDef* hdma = (idx == 0U) ? &handle_GPDMA1_Channel4 : &handle_GPDMA1_Channel5;

        DMA_NodeConfTypeDef node_cfg = {
            .NodeType = DMA_GPDMA_LINEAR_NODE,
            .Init = {
                .Request  = (idx == 0U) ? GPDMA1_REQUEST_DAC1_CH1 : GPDMA1_REQUEST_DAC1_CH2,
                .BlkHWRequest = DMA_BREQ_SINGLE_BURST,
                .Direction = DMA_MEMORY_TO_PERIPH,
                .SrcInc = DMA_SINC_INCREMENTED,
                .DestInc = DMA_DINC_FIXED,
                .SrcDataWidth = DMA_SRC_DATAWIDTH_WORD,
                .DestDataWidth = DMA_DEST_DATAWIDTH_WORD,
                .SrcBurstLength = 1U,
                .DestBurstLength = 1U,
                .TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1,
                .TransferEventMode = DMA_TCEM_BLOCK_TRANSFER,
                .Mode = DMA_NORMAL
            },
            .DataHandlingConfig = {
                .DataExchange = DMA_EXCHANGE_NONE,
                .DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED
            },
            .TriggerConfig = {
                .TriggerPolarity = DMA_TRIG_POLARITY_MASKED
            },
            .SrcAddress = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(dac_wave_buf[idx])),
            .DstAddress = static_cast<uint32_t>(reinterpret_cast<uintptr_t>((idx == 0U) ? &DAC1->DHR12R1 : &DAC1->DHR12R2)),
            .DataSize = MAX_WAVE_SAMPLES * sizeof(uint32_t)
        };
    
        if (HAL_DMAEx_List_BuildNode(&node_cfg, &dac_dma_node[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_InsertNode_Tail(&dac_dma_queue[idx], &dac_dma_node[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_SetCircularMode(&dac_dma_queue[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_LinkQ(hdma, &dac_dma_queue[idx]) != HAL_OK) return false;

        if (idx == 0U) {
            __HAL_LINKDMA(&hdac1, DMA_Handle1, handle_GPDMA1_Channel4);
        } 
        else {
            __HAL_LINKDMA(&hdac1, DMA_Handle2, handle_GPDMA1_Channel5);
        }

        dac_dma_linked[idx] = true;
        return true;
    }

    void configureTim7SampleRate(uint32_t sample_rate_hz) {
        const uint32_t tim_clk = HAL_RCC_GetPCLK1Freq();
        uint32_t total_ticks = tim_clk / sample_rate_hz;
        if (total_ticks < 2U) total_ticks = 2U;

        uint32_t psc = total_ticks / 65536U;
        if (psc > 65535U) psc = 65535U;

        uint32_t arr = (total_ticks / (psc + 1U));
        arr = (arr > 0U) ? (arr - 1U) : 0U;
        if (arr > 65535U) arr = 65535U;

        __HAL_TIM_SET_PRESCALER(&htim7, psc);
        __HAL_TIM_SET_AUTORELOAD(&htim7, arr);
        __HAL_TIM_SET_COUNTER(&htim7, 0U);
        htim7.Instance->EGR = TIM_EGR_UG; 
    }

    uint16_t scaleAndClampSample(float norm, uint16_t amplitude, float offset_mv) {
        const float max_f = static_cast<float>(QNO::Signal::DAC_12_MAX);
        const float center = (max_f * 0.5f) + (offset_mv * (max_f / VREF_DEFAULT));
        const float half_amp = static_cast<float>(std::min(amplitude, QNO::Signal::DAC_12_MAX)) * 0.5f;
        const float raw = center + (norm * half_amp);
        const float clamped = std::clamp(raw, 0.0f, max_f);
        return static_cast<uint16_t>(clamped + 0.5f);
    }

    void fillWaveBuffer(uint32_t* dst, uint32_t num_samples, QNO::Signal::Waveform wave, uint16_t amplitude, float phase_rad, float offset_mv) {
        double phase_turns = std::fmod(static_cast<double>(phase_rad), TWO_PI) / TWO_PI;
        if (phase_turns < 0.0) phase_turns += 1.0;

        const uint32_t phase_start = static_cast<uint32_t>(
            static_cast<uint64_t>(phase_turns * 4294967296.0) & 0xFFFFFFFFULL
        );
        const uint32_t phase_step = static_cast<uint32_t>((1ULL << 32) / num_samples);

        if (wave == QNO::Signal::Waveform::SINE) {
            verifyCordicConfig();

            for (size_t i = 0; i < num_samples; i++) {
                cordic_in_buf[i] = static_cast<int32_t>(phase_start + (i * phase_step));
            }

            HAL_CORDIC_Calculate(&hcordic, cordic_in_buf, cordic_out_buf, num_samples, 10U);

            for (size_t i = 0; i < num_samples; i++) {
                const float norm = static_cast<float>(cordic_out_buf[i]) / 2147483648.0f;
                dst[i] = scaleAndClampSample(norm, amplitude, offset_mv);
            }
            return;
        }

        const float inv_n = 1.0f / static_cast<float>(num_samples);
        for (size_t i = 0; i < num_samples; i++) {
            const uint32_t phase_u32 = phase_start + (i * phase_step);
            const float u = static_cast<float>(phase_u32) / 4294967296.0f; // [0.0, 1.0)
            float norm = 0.0f;

            switch (wave) {
                case QNO::Signal::Waveform::SQUARE:
                    norm = (u < 0.5f) ? 1.0f : -1.0f;
                    break;
                case QNO::Signal::Waveform::TRIANGLE:
                    if (u < 0.25f) {
                        norm = 4.0f * u;
                    } 
                    else if (u < 0.75f) {
                        norm = 2.0f - (4.0f * u);
                    } 
                    else {
                        norm = (4.0f * u) - 4.0f;
                    }
                    break;
                case QNO::Signal::Waveform::SAWTOOTH:
                    norm = (2.0f * u) - 1.0f;
                    break;
                case QNO::Signal::Waveform::IMPULSE:
                    norm = (u < inv_n) ? 1.0f : -1.0f;
                    break;
                case QNO::Signal::Waveform::SINE:
                    break;
            }

            dst[i] = scaleAndClampSample(norm, amplitude, offset_mv);
        }
    }

    void stopAnalogGeneratorUnlocked(QNO::Pins pin) {
        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) return;

        const size_t idx = DACChannelIndex(dac_ch);
        if (!dac_gen_active[idx]) return;

        HAL_DAC_Stop_DMA(&hdac1, dac_ch);
        dac_gen_active[idx] = false;

        if (!dac_gen_active[0] && !dac_gen_active[1]) {
            HAL_TIM_Base_Stop(&htim7);
        }
    }

    void stopPWMGeneratorUnlocked(QNO::Pins pin) {
        PWMPinMap map{};
        if (!pinToPWMMap(pin, map)) return;

        auto& state = pwm_timers[static_cast<size_t>(map.timer)];
        if (!state.initialized || !state.ch_active[map.channel_idx]) return;

        if (map.complementary) {
            HAL_TIMEx_PWMN_Stop(&state.handle, map.channel);
        }
        else {
            HAL_TIM_PWM_Stop(&state.handle, map.channel);
        }

        state.ch_active[map.channel_idx] = false;
        state.ch_duty[map.channel_idx] = 0U;

        const auto [port, mask] = QNO::GPIO::getRaw(pin);
        if (port != nullptr) {
            HAL_GPIO_DeInit(port, mask);
        }
    }
} 

namespace QNO::Signal {
    void init() {
        if (initialized) return;

        adc_mutex.init();
        dac_mutex.init();
        pwm_mutex.init();
        initialized = true;
    }

    void initIn(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "Signal::initIn: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::initIn: cannot be called from ISR");

        uint32_t adc_ch = 0;
        if (!pinToADCChannel(pin, adc_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::initIn: pin does not support ADC");
            return;
        }

        uint32_t dac_ch = 0;
        if (pinToDACChannel(pin, dac_ch)) {
            QNO::LockGuard dac_guard(dac_mutex);
            if (!dac_guard) return;
            stopAnalogGeneratorUnlocked(pin);
            HAL_DAC_Stop(&hdac1, dac_ch);
        }

        QNO::LockGuard adc_guard(adc_mutex);
        if (!adc_guard) return;

        setPinAnalog(pin);
        verifyADCCalibration();
        selectADCChannel(adc_ch);
    }

    void initOut(Pins pin, uint16_t initial) {
        QNO_CHECK_CRITICAL(initialized, "Signal::initOut: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::initOut: cannot be called from ISR");

        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::initOut: pin does not support DAC (A0/A1 only)");
            return;
        }

        QNO_CHECK_WARN(initial <= DAC_12_MAX, "Signal::initOut: initial value clamped to DAC_12_MAX");

        QNO::LockGuard guard(dac_mutex);
        if (!guard) return;

        stopAnalogGeneratorUnlocked(pin);
        HAL_DAC_Stop(&hdac1, dac_ch);

        setPinAnalog(pin);
        configureDACChannel(dac_ch, DAC_TRIGGER_NONE);

        const uint16_t clamped = std::min(initial, DAC_12_MAX);
        HAL_DAC_SetValue(&hdac1, dac_ch, DAC_ALIGN_12B_R, clamped);
        HAL_DAC_Start(&hdac1, dac_ch);
    }

    void analogOut(Pins pin, uint16_t value) {
        QNO_CHECK_CRITICAL(initialized, "Signal::analogOut: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::analogOut: cannot be called from ISR");

        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::analogOut: pin does not support DAC (A0/A1 only)");
            return;
        }

        QNO_CHECK_WARN(value <= DAC_12_MAX, "Signal::analogOut: value clamped to DAC_12_MAX");

        QNO::LockGuard guard(dac_mutex);
        if (!guard) return;

        const uint16_t clamped = std::min(value, DAC_12_MAX);
        HAL_DAC_SetValue(&hdac1, dac_ch, DAC_ALIGN_12B_R, clamped);
    }

    uint16_t analogIn(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "Signal::analogIn: Signal not initialized", ADC_INVALID);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::analogIn: cannot be called from ISR", ADC_INVALID);

        uint32_t adc_ch = 0;
        if (!pinToADCChannel(pin, adc_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::analogIn: pin does not support ADC", ADC_INVALID);
            return ADC_INVALID;
        }

        QNO::LockGuard guard(adc_mutex);
        if (!guard) return ADC_INVALID;

        verifyADCCalibration();
        selectADCChannel(adc_ch);

        if (HAL_ADC_Start(&hadc1) != HAL_OK) {
            QNO_CHECK_WARN(false, "Signal::analogIn: HAL_ADC_Start failed");
            return ADC_INVALID;
        }

        uint16_t result = ADC_INVALID;
        if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK) {
            result = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc1));
        }
        else {
            QNO_CHECK_WARN(false, "Signal::analogIn: ADC conversion timed out");
        }

        HAL_ADC_Stop(&hadc1);
        return result;
    }

    void analogGenerator(Pins pin, Waveform wave, uint32_t frequency, uint16_t amplitude, float phase, float offset) {
        QNO_CHECK_CRITICAL(initialized, "Signal::analogGenerator: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::analogGenerator: cannot be called from ISR");

        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::analogGenerator: pin does not support DAC (A0/A1 only)");
            return;
        }

        QNO_CHECK_WARN(amplitude <= DAC_12_MAX, "Signal::analogGenerator: amplitude clamped to DAC_12_MAX");

        QNO::LockGuard guard(dac_mutex);
        if (!guard) return;

        if (frequency == 0U) {
            stopAnalogGeneratorUnlocked(pin);
            return;
        }

        QNO_CHECK_WARN(frequency <= (MAX_DAC_SAMPLE_RATE / MIN_WAVE_SAMPLES), "Signal::analogGenerator: frequency exceeds max DAC sample rate");

        const size_t idx = DACChannelIndex(dac_ch);

        stopAnalogGeneratorUnlocked(pin);
        HAL_DAC_Stop(&hdac1, dac_ch);

        const uint32_t max_n_for_freq = MAX_DAC_SAMPLE_RATE / frequency;
        const uint32_t num_samples = std::clamp(max_n_for_freq, MIN_WAVE_SAMPLES, MAX_WAVE_SAMPLES);
        const uint32_t sample_rate_hz = std::min(frequency * num_samples, MAX_DAC_SAMPLE_RATE);

        fillWaveBuffer(dac_wave_buf[idx], num_samples, wave, amplitude, phase, offset);

        setPinAnalog(pin);
        if (!verifyDACDMA(idx)) {
            QNO_CHECK_CRITICAL(false, "Signal::analogGenerator: failed to link DAC DMA");
            return;
        }

        configureDACChannel(dac_ch, DAC_TRIGGER_T7_TRGO);
        configureTim7SampleRate(sample_rate_hz);

        if (HAL_DAC_Start_DMA(&hdac1, dac_ch, dac_wave_buf[idx], num_samples, DAC_ALIGN_12B_R) == HAL_OK) {
            dac_gen_active[idx] = true;
            HAL_TIM_Base_Start(&htim7);
        }
        else {
            QNO_CHECK_CRITICAL(false, "Signal::analogGenerator: HAL_DAC_Start_DMA failed");
        }
    }

    void PWMGenerator(Pins pin, uint32_t duty, uint32_t frequency) {
        QNO_CHECK_CRITICAL(initialized, "Signal::PWMGenerator: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::PWMGenerator: cannot be called from ISR");

        PWMPinMap map{};
        if (!pinToPWMMap(pin, map)) {
            QNO_CHECK_CRITICAL(false, "Signal::PWMGenerator: pin does not support PWM");
            return;
        }

        QNO::LockGuard guard(pwm_mutex);
        if (!guard) return;

        if (frequency == 0U) {
            stopPWMGeneratorUnlocked(pin);
            return;
        }

        const auto [port, mask] = GPIO::getRaw(pin);
        if (port == nullptr) return;

        if (!configurePWMTimer(map.timer, frequency)) {
            QNO_CHECK_CRITICAL(false, "Signal::PWMGenerator: timer configuration failed");
            return;
        }

        auto& state = pwm_timers[static_cast<size_t>(map.timer)];
        const uint32_t pulse = dutyToPulse(duty, state.arr);

        if (state.ch_active[map.channel_idx]) {
            state.ch_duty[map.channel_idx] = duty;
            __HAL_TIM_SET_COMPARE(&state.handle, map.channel, pulse);
            return;
        }

        GPIO_InitTypeDef gpio_cfg = {
            .Pin = mask,
            .Mode = GPIO_MODE_AF_PP,
            .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_HIGH,
            .Alternate = map.af
        };
        HAL_GPIO_Init(port, &gpio_cfg);

        TIM_OC_InitTypeDef oc_cfg = {
            .OCMode = TIM_OCMODE_PWM1,
            .Pulse = pulse,
            .OCPolarity = TIM_OCPOLARITY_HIGH,
            .OCNPolarity = TIM_OCNPOLARITY_LOW,
            .OCFastMode = TIM_OCFAST_DISABLE,
            .OCIdleState = TIM_OCIDLESTATE_RESET,
            .OCNIdleState = TIM_OCNIDLESTATE_RESET
        };

        if (HAL_TIM_PWM_ConfigChannel(&state.handle, &oc_cfg, map.channel) != HAL_OK) {
            QNO_CHECK_CRITICAL(false, "Signal::PWMGenerator: HAL_TIM_PWM_ConfigChannel failed");
            return;
        }

        const HAL_StatusTypeDef status = map.complementary
            ? HAL_TIMEx_PWMN_Start(&state.handle, map.channel)
            : HAL_TIM_PWM_Start(&state.handle, map.channel);

        if (status == HAL_OK) {
            state.ch_active[map.channel_idx] = true;
            state.ch_duty[map.channel_idx] = duty;
        }
        else {
            QNO_CHECK_CRITICAL(false, "Signal::PWMGenerator: failed to start PWM channel");
        }
    }

    void stopAnalogGenerator(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "Signal::stopAnalogGenerator: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::stopAnalogGenerator: cannot be called from ISR");

        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) {
            QNO_CHECK_CRITICAL(false, "Signal::stopAnalogGenerator: pin does not support DAC (A0/A1 only)");
            return;
        }

        QNO::LockGuard guard(dac_mutex);
        if (!guard) return;
        stopAnalogGeneratorUnlocked(pin);
    }

    void stopPWMGenerator(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "Signal::stopPWMGenerator: Signal not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Signal::stopPWMGenerator: cannot be called from ISR");

        PWMPinMap map{};
        if (!pinToPWMMap(pin, map)) {
            QNO_CHECK_CRITICAL(false, "Signal::stopPWMGenerator: pin does not support PWM");
            return;
        }

        QNO::LockGuard guard(pwm_mutex);
        if (!guard) return;
        stopPWMGeneratorUnlocked(pin);
    }
}
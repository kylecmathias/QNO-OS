#include "qno_signal.hpp"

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
    constexpr uint32_t MAX_WAVE_SAMPLES = 256U;
    constexpr uint32_t MIN_WAVE_SAMPLES = 16U;
    constexpr uint32_t MAX_DAC_SAMPLE_RATE = 1000000U; //hz
    constexpr float VREF_DEFAULT = 3300.0f; //3v3
    constexpr double TWO_PI = 6.28318530717958647692;

    bool adc_calibrated = false;
    bool cordic_configured = false;

    uint16_t dac_wave_buf[2][MAX_WAVE_SAMPLES] {};
    DMA_NodeTypeDef dac_dma_node[2] {};
    DMA_QListTypeDef dac_dma_queue[2] {};
    bool dac_dma_linked[2] = { false, false };
    bool dac_gen_active[2] = { false, false };

    int32_t cordic_in_buf[MAX_WAVE_SAMPLES]{};
    int32_t cordic_out_buf[MAX_WAVE_SAMPLES]{};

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
                .SrcDataWidth = DMA_SRC_DATAWIDTH_HALFWORD,
                .DestDataWidth = DMA_DEST_DATAWIDTH_HALFWORD,
                .SrcBurstLength = 1U,
                .DestBurstLength = 1U,
                .TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0,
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
            .SrcAddress = reinterpret_cast<uint32_t>(dac_wave_buf[idx]),
            .DstAddress = reinterpret_cast<uint32_t>((idx == 0U) ? &DAC1->DHR12R1 : &DAC1->DHR12R2),
            .DataSize = MAX_WAVE_SAMPLES * sizeof(uint16_t)
        };
    
        if (HAL_DMAEx_List_BuildNode(&node_cfg, &dac_dma_node[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_InsertNode_Tail(&dac_dma_queue[idx], &dac_dma_node[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_SetCircularMode(&dac_dma_queue[idx]) != HAL_OK) return false;
        if (HAL_DMAEx_List_LinkQ(hdma, &dac_dma_queue[idx]) != HAL_OK) return false;

        if (idx == 0U) {
            __HAL_LINKDMA(&hdac1, DMA_Handle1, handle_GPDMA1_Channel4);
        } else {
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
        const float max_f = static_cast<float>(QNO::SIGNAL::DAC_12_MAX);
        const float center = (max_f * 0.5f) + (offset_mv * (max_f / VREF_DEFAULT));
        const float half_amp = static_cast<float>(std::min(amplitude, QNO::SIGNAL::DAC_12_MAX)) * 0.5f;
        const float raw = center + (norm * half_amp);
        const float clamped = std::clamp(raw, 0.0f, max_f);
        return static_cast<uint16_t>(clamped + 0.5f);
    }

    void fillWaveBuffer(uint16_t* dst, uint32_t num_samples, QNO::SIGNAL::Waveform wave, uint16_t amplitude, float phase_rad, float offset_mv) {
        double phase_turns = std::fmod(static_cast<double>(phase_rad), TWO_PI) / TWO_PI;
        if (phase_turns < 0.0) phase_turns += 1.0;

        const uint32_t phase_start = static_cast<uint32_t>(
            static_cast<uint64_t>(phase_turns * 4294967296.0) & 0xFFFFFFFFULL
        );
        const uint32_t phase_step = static_cast<uint32_t>((1ULL << 32) / num_samples);

        if (wave == QNO::SIGNAL::Waveform::SINE) {
            verifyCordicConfig();

            for (uint32_t i = 0; i < num_samples; ++i) {
                cordic_in_buf[i] = static_cast<int32_t>(phase_start + (i * phase_step));
            }

            HAL_CORDIC_Calculate(&hcordic, cordic_in_buf, cordic_out_buf, num_samples, 10U);

            for (uint32_t i = 0; i < num_samples; ++i) {
                const float norm = static_cast<float>(cordic_out_buf[i]) / 2147483648.0f;
                dst[i] = scaleAndClampSample(norm, amplitude, offset_mv);
            }
            return;
        }

        const float inv_n = 1.0f / static_cast<float>(num_samples);
        for (uint32_t i = 0; i < num_samples; ++i) {
            const uint32_t phase_u32 = phase_start + (i * phase_step);
            const float u = static_cast<float>(phase_u32) / 4294967296.0f; // [0.0, 1.0)
            float norm = 0.0f;

            switch (wave) {
                case QNO::SIGNAL::Waveform::SQUARE:
                    norm = (u < 0.5f) ? 1.0f : -1.0f;
                    break;
                case QNO::SIGNAL::Waveform::TRIANGLE:
                    if (u < 0.25f) {
                        norm = 4.0f * u;
                    } else if (u < 0.75f) {
                        norm = 2.0f - (4.0f * u);
                    } else {
                        norm = (4.0f * u) - 4.0f;
                    }
                    break;
                case QNO::SIGNAL::Waveform::SAWTOOTH:
                    norm = (2.0f * u) - 1.0f;
                    break;
                case QNO::SIGNAL::Waveform::IMPULSE:
                    norm = (u < inv_n) ? 1.0f : -1.0f;
                    break;
                case QNO::SIGNAL::Waveform::SINE:
                    break;
            }

            dst[i] = scaleAndClampSample(norm, amplitude, offset_mv);
        }
    }
} 

namespace QNO::SIGNAL {
    void initIn(Pins pin) {
        uint32_t adc_ch = 0;
        if (!pinToADCChannel(pin, adc_ch)) return;

        uint32_t dac_ch = 0;
        if (pinToDACChannel(pin, dac_ch)) {
            stopAnalogGenerator(pin);
            HAL_DAC_Stop(&hdac1, dac_ch);
        }

        setPinAnalog(pin);
        verifyADCCalibration();
        selectADCChannel(adc_ch);
    }

    void initOut(Pins pin, uint16_t initial) {
        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) return;

        stopAnalogGenerator(pin);
        HAL_DAC_Stop(&hdac1, dac_ch);

        setPinAnalog(pin);
        configureDACChannel(dac_ch, DAC_TRIGGER_NONE);

        const uint16_t clamped = std::min(initial, DAC_12_MAX);
        HAL_DAC_SetValue(&hdac1, dac_ch, DAC_ALIGN_12B_R, clamped);
        HAL_DAC_Start(&hdac1, dac_ch);
    }

    void analogOut(Pins pin, uint16_t value) {
        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) return;

        const uint16_t clamped = std::min(value, DAC_12_MAX);
        HAL_DAC_SetValue(&hdac1, dac_ch, DAC_ALIGN_12B_R, clamped);
    }

    uint16_t analogIn(Pins pin) {
        uint32_t adc_ch = 0;
        if (!pinToADCChannel(pin, adc_ch)) return ADC_INVALID;

        verifyADCCalibration();
        selectADCChannel(adc_ch);

        if (HAL_ADC_Start(&hadc1) != HAL_OK) return ADC_INVALID;

        uint16_t result = ADC_INVALID;
        if (HAL_ADC_PollForConversion(&hadc1, 10U) == HAL_OK) {
            result = static_cast<uint16_t>(HAL_ADC_GetValue(&hadc1));
        }

        HAL_ADC_Stop(&hadc1);
        return result;
    }

    void analogGenerator(Pins pin, Waveform wave, uint32_t frequency, uint16_t amplitude, float phase, float offset) {
        uint32_t dac_ch = 0;
        if (!pinToDACChannel(pin, dac_ch)) return;

        if (frequency == 0U) {
            stopAnalogGenerator(pin);
            return;
        }

        const size_t idx = DACChannelIndex(dac_ch);

        stopAnalogGenerator(pin);
        HAL_DAC_Stop(&hdac1, dac_ch);

        const uint32_t max_n_for_freq = MAX_DAC_SAMPLE_RATE / frequency;
        const uint32_t num_samples = std::clamp(max_n_for_freq, MIN_WAVE_SAMPLES, MAX_WAVE_SAMPLES);
        const uint32_t sample_rate_hz = std::min(frequency * num_samples, MAX_DAC_SAMPLE_RATE);

        fillWaveBuffer(dac_wave_buf[idx], num_samples, wave, amplitude, phase, offset);

        setPinAnalog(pin);
        if (!verifyDACDMA(idx)) return;

        configureDACChannel(dac_ch, DAC_TRIGGER_T7_TRGO);
        configureTim7SampleRate(sample_rate_hz);

        if (HAL_DAC_Start_DMA(&hdac1, dac_ch, reinterpret_cast<const uint32_t*>(dac_wave_buf[idx]), num_samples, DAC_ALIGN_12B_R) == HAL_OK) {
            dac_gen_active[idx] = true;
            HAL_TIM_Base_Start(&htim7);
        }
    }

    void PWMGenerator(Pins pin, uint32_t duty, uint32_t frequency) {
        (void)pin;
        (void)duty;
        (void)frequency;
    }

    void stopAnalogGenerator(Pins pin) {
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

    void stopPWMGenerator(Pins pin) {
        (void)pin;
    }
}
#include "qno_gpio.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <array>
#include <bit>
#include <cstddef>

namespace {
    const QNO::GPIO::RawPin PinLUT[] = {
        // Digital header (D0-D13)
        /* D0     */ { GPIOB, GPIO_PIN_7  }, // USART1_RX
        /* D1     */ { GPIOB, GPIO_PIN_6  }, // USART1_TX
        /* D2     */ { GPIOB, GPIO_PIN_3  },
        /* D3     */ { GPIOB, GPIO_PIN_0  }, // NOT 5V tolerant
        /* D4     */ { GPIOA, GPIO_PIN_12 }, // FDCAN1_TX
        /* D5     */ { GPIOA, GPIO_PIN_11 }, // FDCAN1_RX
        /* D6     */ { GPIOB, GPIO_PIN_1  },
        /* D7     */ { GPIOB, GPIO_PIN_2  },
        /* D8     */ { GPIOB, GPIO_PIN_4  },
        /* D9     */ { GPIOB, GPIO_PIN_8  },
        /* D10    */ { GPIOB, GPIO_PIN_9  }, // SPI2_CS
        /* D11    */ { GPIOB, GPIO_PIN_15 }, // SPI2_MOSI
        /* D12    */ { GPIOB, GPIO_PIN_14 }, // SPI2_MISO
        /* D13    */ { GPIOB, GPIO_PIN_13 }, // SPI2_SCK

        // Analog header (A0-A5 / D14-D19)
        /* A0     */ { GPIOA, GPIO_PIN_4  }, // ADC1_IN9 / DAC1_OUT1 (NOT 5V tolerant)
        /* A1     */ { GPIOA, GPIO_PIN_5  }, // ADC1_IN10 / DAC1_OUT2 (NOT 5V tolerant)
        /* A2     */ { GPIOA, GPIO_PIN_6  }, // ADC1_IN11
        /* A3     */ { GPIOA, GPIO_PIN_7  }, // ADC1_IN12
        /* A4     */ { GPIOC, GPIO_PIN_1  }, // ADC1_IN2 / I2C3_SDA
        /* A5     */ { GPIOC, GPIO_PIN_0  }, // ADC1_IN1 / I2C3_SCL

        // Dedicated I2C header (D20-D21)
        /* D20    */ { GPIOB, GPIO_PIN_11 }, // I2C2_SDA
        /* D21    */ { GPIOB, GPIO_PIN_10 }, // I2C2_SCL

        // Onboard STM32 RGB LEDs (active-low)
        /* LED3_R */ { GPIOH, GPIO_PIN_10 },
        /* LED3_G */ { GPIOH, GPIO_PIN_11 },
        /* LED3_B */ { GPIOH, GPIO_PIN_12 },
        /* LED4_R */ { GPIOH, GPIO_PIN_13 },
        /* LED4_G */ { GPIOH, GPIO_PIN_14 },
        /* LED4_B */ { GPIOH, GPIO_PIN_15 },
    };

    static_assert(std::size(PinLUT) == static_cast<size_t>(QNO::Pins::COUNT), "PinLUT must match QNO::Pins");

    inline constexpr uint32_t EXTI_IRQ_PRIORITY = 6U;
    static_assert(EXTI_IRQ_PRIORITY < (1U << __NVIC_PRIO_BITS), "EXTI_IRQ_PRIORITY exceeds NVIC priority bits");

    struct ExtiSlot {
        void (*isr)(void*) = nullptr;
        void* arg = nullptr;
        GPIO_TypeDef* port = nullptr;
    };

    ExtiSlot exti_slots[16]{};
    static_assert(std::size(exti_slots) == 16U, "STM32U5 has 16 GPIO EXTI lines");

    QNO::Mutex gpio_cfg_mutex{};
    bool initialized = false;

    constexpr uint8_t maskToLine(uint16_t mask) {
        return (mask != 0U) ? static_cast<uint8_t>(std::countr_zero(mask)) : 16U;
    }

    constexpr IRQn_Type lineToIrqn(uint8_t line) {
        return static_cast<IRQn_Type>(EXTI0_IRQn + line);
    }

    void dispatchExti(uint16_t mask) {
        const uint8_t line = maskToLine(mask);
        if (line < 16U && exti_slots[line].isr != nullptr) {
            exti_slots[line].isr(exti_slots[line].arg);
        }
    }

    void detachInterruptUnlocked(QNO::Pins pin) {
        const auto [port, mask] = QNO::GPIO::getRaw(pin);
        if (port == nullptr || mask == 0U) return;

        const uint8_t line = maskToLine(mask);
        if (line >= 16U || exti_slots[line].port != port) return;

        const IRQn_Type irqn = lineToIrqn(line);

        HAL_NVIC_DisableIRQ(irqn);
        exti_slots[line] = {};

        __HAL_GPIO_EXTI_CLEAR_RISING_IT(mask);
        __HAL_GPIO_EXTI_CLEAR_FALLING_IT(mask);
        HAL_NVIC_ClearPendingIRQ(irqn);

        GPIO_InitTypeDef cfg = {
            .Pin = mask,
            .Mode = GPIO_MODE_INPUT,
            .Pull = GPIO_NOPULL
        };

        HAL_GPIO_Init(port, &cfg);
    }
}

namespace QNO::GPIO {
    void init() {
        if (initialized) return;

        gpio_cfg_mutex.init();
        initialized = true;
    }

    RawPin getRaw(Pins pin) {
        const auto idx = static_cast<size_t>(pin);
        if (idx >= std::size(PinLUT)) return { nullptr, 0 };

        return PinLUT[idx];
    }

    void initIn(Pins pin, Pull pull) {
        QNO_CHECK_CRITICAL(initialized, "GPIO::initIn: GPIO not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "GPIO::initIn: cannot be called from ISR");

        const auto [port, mask] = getRaw(pin);
        QNO_CHECK_CRITICAL(port != nullptr, "GPIO::initIn: invalid pin");
        if (port == nullptr) return;

        QNO::LockGuard guard(gpio_cfg_mutex);
        if (!guard) return;

        GPIO_InitTypeDef cfg = {
            .Pin = mask,
            .Mode = GPIO_MODE_INPUT,
            .Pull = static_cast<uint32_t>(pull)
        };

        HAL_GPIO_Init(port, &cfg);
    }

    void initOut(Pins pin, OutputMode out, Logic initial, Speed slew) {
        QNO_CHECK_CRITICAL(initialized, "GPIO::initOut: GPIO not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "GPIO::initOut: cannot be called from ISR");

        const auto [port, mask] = getRaw(pin);
        QNO_CHECK_CRITICAL(port != nullptr, "GPIO::initOut: invalid pin");
        if (port == nullptr) return;

        QNO::LockGuard guard(gpio_cfg_mutex);
        if (!guard) return;

        HAL_GPIO_WritePin(port, mask, static_cast<GPIO_PinState>(initial));

        GPIO_InitTypeDef cfg = {
            .Pin = mask,
            .Mode = static_cast<uint32_t>(out),
            .Pull = GPIO_NOPULL,
            .Speed = static_cast<uint32_t>(slew)
        };

        HAL_GPIO_Init(port, &cfg);
    }

    void release(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "GPIO::release: GPIO not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "GPIO::release: cannot be called from ISR");

        const auto [port, mask] = getRaw(pin);
        QNO_CHECK_CRITICAL(port != nullptr, "GPIO::release: invalid pin");
        if (port == nullptr) return;

        QNO::LockGuard guard(gpio_cfg_mutex);
        if (!guard) return;

        const uint8_t line = maskToLine(mask);
        if (line < 16U && exti_slots[line].port == port) {
            const IRQn_Type irqn = lineToIrqn(line);
            HAL_NVIC_DisableIRQ(irqn);
            exti_slots[line] = {};
            __HAL_GPIO_EXTI_CLEAR_RISING_IT(mask);
            __HAL_GPIO_EXTI_CLEAR_FALLING_IT(mask);
            HAL_NVIC_ClearPendingIRQ(irqn);
        }

        HAL_GPIO_DeInit(port, mask);
    }

    void digitalOut(Pins pin, Logic val) {
        const auto [port, mask] = getRaw(pin);
        if (port == nullptr) {
            if (__get_IPSR() == 0U) {
                QNO_CHECK_CRITICAL(false, "GPIO::digitalOut: invalid pin");
            }
            return;
        }

        HAL_GPIO_WritePin(port, mask, static_cast<GPIO_PinState>(val));
    }

    Logic digitalIn(Pins pin) {
        const auto [port, mask] = getRaw(pin);
        if (port == nullptr) {
            if (__get_IPSR() == 0U) {
                QNO_CHECK_CRITICAL(false, "GPIO::digitalIn: invalid pin", Logic::LOW);
            }
            return Logic::LOW;
        }

        return static_cast<Logic>(HAL_GPIO_ReadPin(port, mask));
    }

    void digitalToggle(Pins pin) {
        const auto [port, mask] = getRaw(pin);
        if (port == nullptr) {
            if (__get_IPSR() == 0U) {
                QNO_CHECK_CRITICAL(false, "GPIO::digitalToggle: invalid pin");
            }
            return;
        }

        HAL_GPIO_TogglePin(port, mask);
    }

    void attachInterrupt(Pins pin, void (*isr)(void*), Edge edge, void* arg, Pull pull) {
        QNO_CHECK_CRITICAL(initialized, "GPIO::attachInterrupt: GPIO not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "GPIO::attachInterrupt: cannot be called from ISR");

        const auto [port, mask] = getRaw(pin);
        QNO_CHECK_CRITICAL(port != nullptr && mask != 0U, "GPIO::attachInterrupt: invalid pin");
        if (port == nullptr || mask == 0U) return;

        QNO::LockGuard guard(gpio_cfg_mutex);
        if (!guard) return;

        if (isr == nullptr) {
            detachInterruptUnlocked(pin);
            return;
        }

        const uint8_t line = maskToLine(mask);
        QNO_CHECK_CRITICAL(line < 16U, "GPIO::attachInterrupt: invalid EXTI line");
        if (line >= 16U) return;

        QNO_CHECK_WARN(exti_slots[line].isr == nullptr || exti_slots[line].port == port,
                       "GPIO::attachInterrupt: EXTI line conflict with another GPIO port (overwriting)");

        const IRQn_Type irqn = lineToIrqn(line);

        HAL_NVIC_DisableIRQ(irqn);

        exti_slots[line] = { isr, arg, port };

        GPIO_InitTypeDef cfg = {
            .Pin = mask,
            .Mode = static_cast<uint32_t>(edge),
            .Pull = static_cast<uint32_t>(pull)
        };

        HAL_GPIO_Init(port, &cfg);

        __HAL_GPIO_EXTI_CLEAR_RISING_IT(mask);
        __HAL_GPIO_EXTI_CLEAR_FALLING_IT(mask);
        HAL_NVIC_ClearPendingIRQ(irqn);

        HAL_NVIC_SetPriority(irqn, EXTI_IRQ_PRIORITY, 0U);
        HAL_NVIC_EnableIRQ(irqn);
    }

    void detachInterrupt(Pins pin) {
        QNO_CHECK_CRITICAL(initialized, "GPIO::detachInterrupt: GPIO not initialized");
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "GPIO::detachInterrupt: cannot be called from ISR");

        const auto [port, mask] = getRaw(pin);
        QNO_CHECK_CRITICAL(port != nullptr, "GPIO::detachInterrupt: invalid pin");
        if (port == nullptr) return;

        QNO::LockGuard guard(gpio_cfg_mutex);
        if (!guard) return;
        detachInterruptUnlocked(pin);
    }
}

extern "C" void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin) {
    dispatchExti(GPIO_Pin);
}

extern "C" void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin) {
    dispatchExti(GPIO_Pin);
}

// Weak-overriding IRQ handlers for EXTI lines not generated by CubeMX in stm32u5xx_it.c
// (EXTI7_IRQHandler and EXTI8_IRQHandler are already defined in Core/Src/stm32u5xx_it.c)
extern "C" {
void EXTI0_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);  }
void EXTI1_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);  }
void EXTI2_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_2);  }
void EXTI3_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3);  }
void EXTI4_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4);  }
void EXTI5_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5);  }
void EXTI6_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_6);  }
void EXTI9_IRQHandler(void)  { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_9);  }
void EXTI10_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_10); }
void EXTI11_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_11); }
void EXTI12_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_12); }
void EXTI13_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13); }
void EXTI14_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_14); }
void EXTI15_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_15); }
}

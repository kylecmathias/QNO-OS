#pragma once

#include <cstdint>

#include "stm32u5xx_hal.h"

namespace QNO {
    //enum for the pin numbers on the arduino uno q
    enum class Pins : uint8_t {
        // Digital header (D0-D13)
        D0 = 0, // PB7  (USART1_RX)
        D1,     // PB6  (USART1_TX)
        D2,     // PB3
        D3,     // PB0  (TIM3_CH3, NOT 5V tolerant - 3.3V max)
        D4,     // PA12 (FDCAN1_TX)
        D5,     // PA11 (FDCAN1_RX, TIM1_CH4)
        D6,     // PB1  (TIM3_CH4)
        D7,     // PB2
        D8,     // PB4
        D9,     // PB8  (TIM4_CH3)
        D10,    // PB9  (SPI2_CS, TIM4_CH4)
        D11,    // PB15 (SPI2_MOSI)
        D12,    // PB14 (SPI2_MISO)
        D13,    // PB13 (SPI2_SCK)

        // Analog header (A0-A5 / D14-D19)
        A0,     // PA4  (ADC1_IN9 / DAC1_OUT1, NOT 5V tolerant - 3.3V max)
        A1,     // PA5  (ADC1_IN10 / DAC1_OUT2, NOT 5V tolerant - 3.3V max)
        A2,     // PA6  (ADC1_IN11)
        A3,     // PA7  (ADC1_IN12)
        A4,     // PC1  (ADC1_IN2 / I2C3_SDA)
        A5,     // PC0  (ADC1_IN1 / I2C3_SCL)

        // Dedicated I2C header (D20-D21)
        D20,    // PB11 (I2C2_SDA)
        D21,    // PB10 (I2C2_SCL)

        // Onboard STM32 RGB LEDs (active-low: LOW = ON, HIGH = OFF)
        LED3_R, // PH10
        LED3_G, // PH11
        LED3_B, // PH12
        LED4_R, // PH13
        LED4_G, // PH14
        LED4_B, // PH15

        COUNT,

        // Convenience aliases (placed after COUNT so COUNT == number of unique pins)
        D14 = A0,
        D15 = A1,
        D16 = A2,
        D17 = A3,
        D18 = A4,
        D19 = A5,
        SDA = D20,
        SCL = D21,
        LED_BUILTIN = LED3_R
    };

    using enum Pins;
}

namespace QNO::GPIO {
    //pull resistor to use for input pins
    enum class Pull : uint8_t {
        NOPULL = GPIO_NOPULL,
        PULLUP = GPIO_PULLUP,
        PULLDOWN = GPIO_PULLDOWN
    };

    //low or high digital logic level
    enum class Logic : uint8_t {
        LOW = GPIO_PIN_RESET, //0v reset
        HIGH = GPIO_PIN_SET //3v3 set
    };

    //speed at which the logic level changes
    enum class Speed : uint8_t {
        LOW = GPIO_SPEED_FREQ_LOW,
        MEDIUM = GPIO_SPEED_FREQ_MEDIUM,
        HIGH = GPIO_SPEED_FREQ_HIGH,
        VERY_HIGH = GPIO_SPEED_FREQ_VERY_HIGH
    };

    enum class Edge : uint32_t {
        RISING = GPIO_MODE_IT_RISING,
        FALLING = GPIO_MODE_IT_FALLING,
        RISING_FALLING = GPIO_MODE_IT_RISING_FALLING
    };

    enum class OutputMode : uint32_t {
        PUSHPULL = GPIO_MODE_OUTPUT_PP,
        OPENDRAIN = GPIO_MODE_OUTPUT_OD
    };

    //actual stm32u585 pin
    struct RawPin {
        GPIO_TypeDef* port;
        uint16_t mask;
    };

    void init(); //initializes internal GPIO config mutex (called by qno_boot)

    void initIn(Pins pin, Pull pull = Pull::NOPULL); //initialize a pin as digital in with the arduino pin number and pull
    void initOut(Pins pin, OutputMode out = OutputMode::PUSHPULL, Logic initial = Logic::LOW, Speed slew = Speed::LOW); //initialize a pin as digital out with arduino pin number, output mode, starting logic level, and switching speed
    void release(Pins pin); //deinitialize a pin with arduino pin number

    void digitalOut(Pins pin, Logic val); //outputs a high or low signal from a digital pin
    Logic digitalIn(Pins pin); //gets the signal from a pin thats digital in
    void digitalToggle(Pins pin); //toggles the value from a digital out pin

    RawPin getRaw(Pins pin); //gets the stm32 gpio number of an arduino pin

    void attachInterrupt(Pins pin, void (*isr)(void*), Edge edge = Edge::RISING_FALLING, void* arg = nullptr, Pull pull = Pull::NOPULL); //sets a digital pin as an interrupt trigger
    void detachInterrupt(Pins pin); //removes interrupt from a digital pin
}

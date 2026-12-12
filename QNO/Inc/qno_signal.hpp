#pragma once

#include <cstdint>

#include "qno_gpio.hpp"

namespace QNO::Signal {
    inline constexpr uint16_t ADC_INVALID = 0xFFFF;

    inline constexpr uint16_t ADC_14_MAX = 16383;
    inline constexpr uint16_t DAC_12_MAX = 4095;
    inline constexpr uint16_t DAC_12_50 = static_cast<uint16_t>(DAC_12_MAX / 2);

    inline constexpr uint32_t PWM_DUTY_MAX = 0xFFFFFFFFU;
    inline constexpr uint32_t PWM_DUTY_50 = 0x7FFFFFFFU;

    enum class Waveform {
        SINE,
        SQUARE,
        TRIANGLE,
        SAWTOOTH,
        IMPULSE
    };

    void init(); //initializes internal signal mutexes (called by qno_boot)

    void initIn(Pins pin); //initialize a pin as analog in with the arduino pin number
    void initOut(Pins pin, uint16_t initial = DAC_12_50); //initialize a pin as analog out with arduino pin number and initial duty cycle defaulting to 50%

    void analogOut(Pins pin, uint16_t value); //not sure on the full interface yet but this is assuming 12 bit dac and directly sets the analog value
    uint16_t analogIn(Pins pin); //gives a step from 0-16383 (14 bit adc), cannot give anything more than that 

    void analogGenerator(Pins pin, Waveform wave, uint32_t frequency = 1, uint16_t amplitude = DAC_12_MAX, float phase = 0, float offset = 0); //sets a continuous analog wave to be generated with the four given parameters and cutoff at vref (default 3v3 and no higher ever), frequency in hz, amplitude from 0-4095 duty, phase in radians, offset in mv of how to move the wave vertically (it will still flatline at the floor of 0 and ceiling of vref, offset of 0 is centered at vref/2) 
    void PWMGenerator(Pins pin, uint32_t duty = PWM_DUTY_50, uint32_t frequency = 1); //generates a consistent pwm signal from a pin, 0 is 0% duty and UINT32_MAX is 100% duty

    void stopAnalogGenerator(Pins pin); //stop the analog wave generator on a pin
    void stopPWMGenerator(Pins pin); //stop the pwm generator on a pin
}
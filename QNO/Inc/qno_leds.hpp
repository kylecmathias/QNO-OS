#pragma once

#ifdef __cplusplus
#include <array>
#include <cstdint>
#endif /* #ifdef _cplusplus */

#ifdef __cplusplus
extern "C" {
#endif /* #ifdef __cplusplus */
    void qno_led_matrix_isr(void);
#ifdef __cplusplus
}
#endif /* #ifdef __cplusplus */

#ifdef __cplusplus

namespace QNO::LED {
    inline constexpr uint8_t LED_MATRIX_ROWS = 8;
    inline constexpr uint8_t LED_MATRIX_COLS = 13;

    using LEDMatrix = std::array<std::array<uint8_t, LED_MATRIX_COLS>, LED_MATRIX_ROWS>;

    enum class RGBLED : uint8_t {
        LED3,
        LED4
    };

    struct RGBChannels {
        uint8_t R;
        uint8_t G;
        uint8_t B;
    };

    void init(); //initialize LEDs 

    void matrixUpdate(const LEDMatrix& mat); //update the current LED matrix with a new one
    void setMatrixLED(uint8_t column, uint8_t row, uint8_t pwm); //set the PWM of a single LED on the LED matrix
    void clearMatrix(); //set the entire LED matrix off

    void updateRGBLED(RGBLED led, RGBChannels channels); //change the color of one of the mcu controlled rgbleds
}

#endif /* #ifdef __cplusplus */
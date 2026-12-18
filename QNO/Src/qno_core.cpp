#include "qno_core.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_bridge.hpp"
#include "qno_can.hpp"
#include "qno_gpio.hpp"
#include "qno_i2c.hpp"
#include "qno_logging.hpp"
#include "qno_main.hpp"
#include "qno_pssi.hpp"
#include "qno_sai.hpp"
#include "qno_signal.hpp"
#include "qno_spi.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"
#include "qno_uart.hpp"
#include "qno_leds.hpp"

#include "stm32u5xx_hal.h"
#include "tim.h"

static StaticTask_t main_tcb;
static StackType_t main_stack[MAIN_STACK_DEPTH];

void qno_task(void*) {
#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
    QNO::Bridge::init();
#endif
    app_setup();

    while (1) {
        app_main();
        taskYIELD();
    }
}

void qno_boot(void) {
    QNO::Sys::init();

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim2);

    Logging::init();
    QNO::Time::init();
    QNO::GPIO::init();
    QNO::Signal::init();
    QNO::SPI::init();
    QNO::I2C::init();
    QNO::UART::init();
    QNO::CAN::init();
    QNO::SAI::init();
    QNO::Pssi::init();
    QNO::LED::init();

    [[maybe_unused]] TaskHandle_t main_task_handle = xTaskCreateStatic(qno_task, "user program", MAIN_STACK_DEPTH, (void*) 1, MAIN_PRIORITY, main_stack, &main_tcb);
    QNO_CHECK_FATAL(main_task_handle != nullptr, "qno_boot: failed to create main task");
    vTaskStartScheduler();
    QNO_CHECK_FATAL(false, "qno_boot: scheduler exited unexpectedly");
}


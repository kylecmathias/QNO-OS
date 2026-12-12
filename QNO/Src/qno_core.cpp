#include "qno_core.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_gpio.hpp"
#include "qno_logging.hpp"
#include "qno_main.hpp"
#include "qno_signal.hpp"
#include "qno_time.hpp"
#include "qno_leds.hpp"

#include "stm32u5xx_hal.h"
#include "tim.h"

static StaticTask_t main_tcb;
static StackType_t main_stack[MAIN_STACK_DEPTH];

void qno_task(void*) {
    app_setup();

    while (1) {
        app_main();
        taskYIELD();
    }
}

void qno_boot(void) {
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim2);

    Logging::init();
    QNO::Time::init();
    QNO::GPIO::init();
    QNO::Signal::init();
    QNO::LED::init();

    TaskHandle_t main_task_handle = nullptr;
    main_task_handle = xTaskCreateStatic(qno_task, "user program", MAIN_STACK_DEPTH, (void*) 1, MAIN_PRIORITY, main_stack, &main_tcb);
    vTaskStartScheduler();
}


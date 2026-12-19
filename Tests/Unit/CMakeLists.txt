cmake_minimum_required(VERSION 3.22)

project(QNO-OS-Tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

set(QNO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

# Shared doctest main + fake HAL/FreeRTOS object library
add_library(qno_test_harness STATIC
    "${CMAKE_CURRENT_SOURCE_DIR}/test_main.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/Fakes/fake_hal.cpp"
)

# Fakes MUST precede QNO/Inc so fake qno_logging.hpp / FreeRTOS.h / stm32u5xx_hal.h are picked up
target_include_directories(qno_test_harness PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/Fakes"
    "${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty"
    "${QNO_ROOT}/QNO/Inc"
)

target_compile_options(qno_test_harness PUBLIC
    -Wall
    -Wextra
    -g
)

function(qno_add_test target_name)
    add_executable(${target_name} ${ARGN})
    target_link_libraries(${target_name} PRIVATE qno_test_harness)
    add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

qno_add_test(test_lock
    "${CMAKE_CURRENT_SOURCE_DIR}/test_lock.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_time
    "${CMAKE_CURRENT_SOURCE_DIR}/test_time.cpp"
    "${QNO_ROOT}/QNO/Src/qno_time.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_gpio
    "${CMAKE_CURRENT_SOURCE_DIR}/test_gpio.cpp"
    "${QNO_ROOT}/QNO/Src/qno_gpio.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_signal
    "${CMAKE_CURRENT_SOURCE_DIR}/test_signal.cpp"
    "${QNO_ROOT}/QNO/Src/qno_signal.cpp"
    "${QNO_ROOT}/QNO/Src/qno_gpio.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_leds
    "${CMAKE_CURRENT_SOURCE_DIR}/test_leds.cpp"
    "${QNO_ROOT}/QNO/Src/qno_leds.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_sys
    "${CMAKE_CURRENT_SOURCE_DIR}/test_sys.cpp"
    "${QNO_ROOT}/QNO/Src/qno_sys.cpp"
)

qno_add_test(test_msgpack
    "${CMAKE_CURRENT_SOURCE_DIR}/test_msgpack.cpp"
    "${QNO_ROOT}/QNO/Src/qno_msgpack.cpp"
)

qno_add_test(test_bridge
    "${CMAKE_CURRENT_SOURCE_DIR}/test_bridge.cpp"
    "${QNO_ROOT}/QNO/Src/qno_bridge.cpp"
    "${QNO_ROOT}/QNO/Src/qno_msgpack.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_rail
    "${CMAKE_CURRENT_SOURCE_DIR}/test_rail.cpp"
    "${QNO_ROOT}/QNO/Src/qno_rail.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_spi
    "${CMAKE_CURRENT_SOURCE_DIR}/test_spi.cpp"
    "${QNO_ROOT}/QNO/Src/qno_spi.cpp"
    "${QNO_ROOT}/QNO/Src/qno_gpio.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_i2c
    "${CMAKE_CURRENT_SOURCE_DIR}/test_i2c.cpp"
    "${QNO_ROOT}/QNO/Src/qno_i2c.cpp"
    "${QNO_ROOT}/QNO/Src/qno_time.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_uart
    "${CMAKE_CURRENT_SOURCE_DIR}/test_uart.cpp"
    "${QNO_ROOT}/QNO/Src/qno_uart.cpp"
    "${QNO_ROOT}/QNO/Src/qno_time.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_can
    "${CMAKE_CURRENT_SOURCE_DIR}/test_can.cpp"
    "${QNO_ROOT}/QNO/Src/qno_can.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_sai
    "${CMAKE_CURRENT_SOURCE_DIR}/test_sai.cpp"
    "${QNO_ROOT}/QNO/Src/qno_sai.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_pssi
    "${CMAKE_CURRENT_SOURCE_DIR}/test_pssi.cpp"
    "${QNO_ROOT}/QNO/Src/qno_pssi.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

qno_add_test(test_task
    "${CMAKE_CURRENT_SOURCE_DIR}/test_task.cpp"
    "${QNO_ROOT}/QNO/Src/qno_task.cpp"
    "${QNO_ROOT}/QNO/Src/qno_lock.cpp"
)

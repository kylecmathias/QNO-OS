#include "doctest.h"
#include "fake_state.hpp"
#include "qno_gpio.hpp"

extern "C" void EXTI4_IRQHandler(void);

TEST_CASE("GPIO rejects config calls before init") {
    fake_hw.reset();

    QNO::GPIO::initIn(QNO::D2);
    QNO::GPIO::initOut(QNO::D2);
    QNO::GPIO::release(QNO::D2);
    CHECK(fake_hw.criticals.size() == 3U);
}

TEST_CASE("GPIO pin LUT resolution and digital IO") {
    fake_hw.reset();
    QNO::GPIO::init();

    const auto d0 = QNO::GPIO::getRaw(QNO::D0);
    CHECK(d0.port == GPIOB);
    CHECK(d0.mask == GPIO_PIN_7);

    const auto a0 = QNO::GPIO::getRaw(QNO::A0);
    CHECK(a0.port == GPIOA);
    CHECK(a0.mask == GPIO_PIN_4);

    const auto led = QNO::GPIO::getRaw(QNO::LED_BUILTIN);
    CHECK(led.port == GPIOH);
    CHECK(led.mask == GPIO_PIN_10);

    const auto bad = QNO::GPIO::getRaw(static_cast<QNO::Pins>(99));
    CHECK(bad.port == nullptr);
    CHECK(bad.mask == 0U);

    // initOut writes initial HIGH before configuring pin
    QNO::GPIO::initOut(QNO::D2, QNO::GPIO::OutputMode::PUSHPULL, QNO::GPIO::Logic::HIGH);
    CHECK((GPIOB->ODR & GPIO_PIN_3) != 0U);
    REQUIRE(fake_hw.gpio_inits.size() == 1U);
    CHECK(fake_hw.gpio_inits[0].port == GPIOB);
    CHECK(fake_hw.gpio_inits[0].cfg.Pin == GPIO_PIN_3);
    CHECK(fake_hw.gpio_inits[0].cfg.Mode == GPIO_MODE_OUTPUT_PP);

    QNO::GPIO::digitalOut(QNO::D2, QNO::GPIO::Logic::LOW);
    CHECK((GPIOB->ODR & GPIO_PIN_3) == 0U);

    QNO::GPIO::digitalToggle(QNO::D2);
    CHECK((GPIOB->ODR & GPIO_PIN_3) != 0U);

    GPIOB->IDR |= GPIO_PIN_3;
    CHECK(QNO::GPIO::digitalIn(QNO::D2) == QNO::GPIO::Logic::HIGH);
    GPIOB->IDR &= ~static_cast<uint32_t>(GPIO_PIN_3);
    CHECK(QNO::GPIO::digitalIn(QNO::D2) == QNO::GPIO::Logic::LOW);

    // Invalid casted pin in task context logs CRITICAL
    const auto bad_pin = static_cast<QNO::Pins>(200);
    QNO::GPIO::digitalOut(bad_pin, QNO::GPIO::Logic::HIGH);
    CHECK(QNO::GPIO::digitalIn(bad_pin) == QNO::GPIO::Logic::LOW);
    QNO::GPIO::digitalToggle(bad_pin);
    CHECK(fake_hw.criticals.size() == 3U);

    // Invalid pin in ISR context does not invoke task-only printf logging
    fake_hw.clearLogs();
    fake_hw.ipsr = 16U;
    QNO::GPIO::digitalOut(bad_pin, QNO::GPIO::Logic::HIGH);
    CHECK(fake_hw.criticals.empty());
}

TEST_CASE("GPIO EXTI attach, dispatch, cross-port conflict warning, and detach") {
    fake_hw.reset();
    QNO::GPIO::init();

    int hits = 0;
    auto cb = [](void* arg) { ++(*static_cast<int*>(arg)); };

    // A0 is PA4 -> EXTI4
    QNO::GPIO::attachInterrupt(QNO::A0, cb, QNO::GPIO::Edge::RISING, &hits);
    CHECK(fake_hw.nvic_enabled[static_cast<size_t>(EXTI4_IRQn)]);
    CHECK(fake_hw.nvic_priority[static_cast<size_t>(EXTI4_IRQn)] == 6U);
    CHECK(fake_hw.warnings.empty());

    EXTI4_IRQHandler();
    CHECK(hits == 1);

    // D8 is PB4 -> ALSO EXTI4! Should emit cross-port conflict WARN
    int hits_b = 0;
    QNO::GPIO::attachInterrupt(QNO::D8, cb, QNO::GPIO::Edge::FALLING, &hits_b);
    CHECK(fake_hw.warnings.size() == 1U);

    EXTI4_IRQHandler();
    CHECK(hits == 1);
    CHECK(hits_b == 1);

    // Detach disables EXTI4 and stops dispatch
    QNO::GPIO::detachInterrupt(QNO::D8);
    CHECK_FALSE(fake_hw.nvic_enabled[static_cast<size_t>(EXTI4_IRQn)]);
    EXTI4_IRQHandler();
    CHECK(hits_b == 1);
}

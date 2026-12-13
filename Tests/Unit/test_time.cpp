#include "doctest.h"
#include "fake_state.hpp"
#include "qno_time.hpp"

TEST_CASE("Time rejects RTC calls before init") {
    fake_hw.reset();

    QNO::Time::DateTime valid_dt{
        .year = 26, .month = 12, .day = 12,
        .hour = 17, .minute = 30, .second = 0,
        .milliseconds = 0, .weekday = 6
    };

    CHECK_FALSE(QNO::Time::setRTC(valid_dt));
    CHECK(fake_hw.criticals.size() == 1U);

    (void)QNO::Time::getRTC();
    CHECK(fake_hw.criticals.size() == 2U);
}

TEST_CASE("Time micros and millis track 64-bit TIM2 overflow and update flag race") {
    fake_hw.reset();
    QNO::Time::init();

    TIM2->CNT = 5000U;
    TIM2->SR = 0U;
    CHECK(QNO::Time::micros() == 5000ULL);
    CHECK(QNO::Time::millis() == 5ULL);

    // Simulate one 32-bit overflow (~71.5 minutes)
    qno_tim2_overflow();
    TIM2->CNT = 1234U;
    CHECK(QNO::Time::micros() == ((1ULL << 32) | 1234ULL));

    // Pending TIM_FLAG_UPDATE with low CNT < 0x80000000 means wrap just happened before ISR incremented overflow
    TIM2->SR = TIM_FLAG_UPDATE;
    TIM2->CNT = 100U;
    CHECK(QNO::Time::micros() == ((2ULL << 32) | 100ULL));

    // Pending TIM_FLAG_UPDATE with high CNT >= 0x80000000 means CNT was read before wrap -> do NOT increment
    TIM2->CNT = 0xFFFFFFF0U;
    CHECK(QNO::Time::micros() == ((1ULL << 32) | 0xFFFFFFF0ULL));
}

TEST_CASE("Time RTC validation, round-trip, backup register, and error handling") {
    fake_hw.reset();
    QNO::Time::init();

    CHECK_FALSE(QNO::Time::isRTCValid());

    // Invalid DateTime fields must fail with CRITICAL and not call HAL
    QNO::Time::DateTime bad_month{ .year = 26, .month = 13, .day = 1, .hour = 0, .minute = 0, .second = 0, .milliseconds = 0, .weekday = 1 };
    CHECK_FALSE(QNO::Time::setRTC(bad_month));
    CHECK(fake_hw.rtc_set_calls == 0);
    CHECK(fake_hw.criticals.size() == 1U);

    QNO::Time::DateTime bad_hour{ .year = 26, .month = 6, .day = 15, .hour = 24, .minute = 0, .second = 0, .milliseconds = 0, .weekday = 1 };
    CHECK_FALSE(QNO::Time::setRTC(bad_hour));
    CHECK(fake_hw.rtc_set_calls == 0);
    CHECK(fake_hw.criticals.size() == 2U);

    // Valid DateTime sets RTC and writes magic marker to DR24 (leaving DR0..DR23 untouched)
    fake_hw.clearLogs();
    QNO::Time::DateTime dt{
        .year = 26, .month = 12, .day = 12,
        .hour = 17, .minute = 45, .second = 30,
        .milliseconds = 0, .weekday = 6
    };
    CHECK(QNO::Time::setRTC(dt));
    CHECK(QNO::Time::isRTCValid());
    CHECK(fake_hw.rtc_bkp[24] == 0x32F2A55AU);
    for (size_t i = 0; i < 24; ++i) {
        CHECK(fake_hw.rtc_bkp[i] == 0U);
    }

    // Sub-second millisecond calculation (SecondFraction = 255, SubSeconds = 127 -> ~500 ms)
    fake_hw.rtc_time.SecondFraction = 255U;
    fake_hw.rtc_time.SubSeconds = 127U;
    const auto read_back = QNO::Time::getRTC();
    CHECK(read_back.year == 26);
    CHECK(read_back.month == 12);
    CHECK(read_back.day == 12);
    CHECK(read_back.hour == 17);
    CHECK(read_back.minute == 45);
    CHECK(read_back.second == 30);
    CHECK(read_back.weekday == 6);
    CHECK(read_back.milliseconds == 500U);

    // HAL write failure logs WARN and returns false
    fake_hw.clearLogs();
    fake_hw.rtc_set_time_status = HAL_ERROR;
    CHECK_FALSE(QNO::Time::setRTC(dt));
    CHECK(fake_hw.warnings.size() == 1U);

    // ISR guard on RTC functions
    fake_hw.clearLogs();
    fake_hw.rtc_set_time_status = HAL_OK;
    fake_hw.ipsr = 15U;
    CHECK_FALSE(QNO::Time::setRTC(dt));
    (void)QNO::Time::getRTC();
    CHECK(fake_hw.criticals.size() == 2U);
}

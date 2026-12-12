#include "qno_time.hpp"
#include "qno_lock.hpp"

#include <cstdint>
#include <atomic>

#include "stm32u5xx_hal.h"
#include "tim.h"
#include "rtc.h"

namespace {
    inline constexpr uint32_t RTC_VALID_NUMBER = 0x32F2A55A;
    inline constexpr uint32_t RTC_BACKUP_REG = RTC_BKP_DR24;

    std::atomic<uint32_t> tim2_overflow{0}; //us
    QNO::Mutex rtc_mutex{};

    bool initialized = false;
}


void qno_tim2_overflow(void) {
    tim2_overflow.fetch_add(1, std::memory_order_release);
}


namespace QNO::Time {
    void init() {
        if (initialized) return;

        rtc_mutex.init();
    }

    uint64_t millis() {
        return static_cast<uint64_t>(micros() / 1000ULL);
    }

    uint64_t micros() {
        uint32_t high1, low, high2;
        do {
            high1 = tim2_overflow.load(std::memory_order_acquire);
            low = __HAL_TIM_GET_COUNTER(&htim2);
            high2 = tim2_overflow.load(std::memory_order_acquire);
        } while (high1 != high2);

        if ((__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) != RESET) && (low < 0x80000000U)) {
            high1++;
        }

        return (static_cast<uint64_t>(high1) << 32) | low;
    }

    bool isRTCValid() {
        return HAL_RTCEx_BKUPRead(&hrtc, RTC_BACKUP_REG) == RTC_VALID_NUMBER;
    }

    bool setRTC(const DateTime& current_dt) {
        QNO::LockGuard guard(rtc_mutex);
        if (!guard) return false;

        RTC_TimeTypeDef rtc_time = {
            .Hours = current_dt.hour,
            .Minutes = current_dt.minute,
            .Seconds = current_dt.second,
            .TimeFormat = RTC_HOURFORMAT_24,
            .DayLightSaving = RTC_DAYLIGHTSAVING_NONE, 
            .StoreOperation = RTC_STOREOPERATION_RESET
        };

        RTC_DateTypeDef rtc_date = {
            .WeekDay = current_dt.weekday,
            .Month = current_dt.month,
            .Date = current_dt.day,
            .Year = current_dt.year
        };

        HAL_StatusTypeDef stat_time, stat_date;

        stat_time = HAL_RTC_SetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN);
        stat_date = HAL_RTC_SetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN);

        if (stat_time == HAL_OK && stat_date == HAL_OK) {
            HAL_RTCEx_BKUPWrite(&hrtc, RTC_BACKUP_REG, RTC_VALID_NUMBER);
            return true;
        }
        return false;
    }

    DateTime getRTC() {
        QNO::LockGuard guard(rtc_mutex);
        if (!guard) return {};

        RTC_TimeTypeDef rtc_time{};
        RTC_DateTypeDef rtc_date{};

        HAL_RTC_GetTime(&hrtc, &rtc_time, RTC_FORMAT_BIN);
        HAL_RTC_GetDate(&hrtc, &rtc_date, RTC_FORMAT_BIN);

        uint32_t ms = 0;
        if (rtc_time.SubSeconds <= rtc_time.SecondFraction) {
            ms = ((rtc_time.SecondFraction - rtc_time.SubSeconds) * 1000UL) / (rtc_time.SecondFraction + 1UL);
        }

        return DateTime{
            .year = rtc_date.Year,
            .month = rtc_date.Month,
            .day = rtc_date.Date,
            .hour = rtc_time.Hours,
            .minute = rtc_time.Minutes,
            .second = rtc_time.Seconds,
            .milliseconds = ms,
            .weekday = rtc_date.WeekDay,
        };
    }
}
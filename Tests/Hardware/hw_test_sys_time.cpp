#include "hw_test.hpp"

#include <cstdint>
#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"
#include "rtc.h"

namespace {
    const char* resetReasonStr(QNO::Sys::ResetReason r) {
        switch (r) {
            case QNO::Sys::ResetReason::POWER_ON:  return "POWER_ON";
            case QNO::Sys::ResetReason::PIN:       return "PIN";
            case QNO::Sys::ResetReason::SOFTWARE:  return "SOFTWARE";
            case QNO::Sys::ResetReason::WATCHDOG:  return "WATCHDOG";
            case QNO::Sys::ResetReason::LOW_POWER: return "LOW_POWER";
            default:                               return "UNKNOWN";
        }
    }
}

namespace HwTest {
    void runSysAndTimeTests() {
        section("QNO::Sys (Silicon, Heap Alloc/Free Round-Trip, Stack HWM, Fault Traps)");

        const auto uid = QNO::Sys::getUniqueID();
        const auto heap_before = QNO::Sys::getHeapStats();
        const size_t hwm = QNO::Sys::getCurrentTaskStackHighWaterMark();

        std::printf("  UID   = %08lX-%08lX-%08lX\r\n",
                    static_cast<unsigned long>(uid[0]),
                    static_cast<unsigned long>(uid[1]),
                    static_cast<unsigned long>(uid[2]));
        std::printf("  Reset = %s | Heap = %u B free (min %u B) | Stack HWM = %u B\r\n",
                    resetReasonStr(QNO::Sys::getResetReason()),
                    static_cast<unsigned>(heap_before.free_bytes),
                    static_cast<unsigned>(heap_before.min_ever_free_bytes),
                    static_cast<unsigned>(hwm));

        check((uid[0] | uid[1] | uid[2]) != 0U, "Unique 96-bit silicon ID is non-zero");
        check(heap_before.free_bytes >= 2048U, "FreeRTOS heap primed and >= 2 KB free");
        check(hwm > 256U && hwm <= (MAIN_STACK_DEPTH * sizeof(StackType_t)), "Current task stack HWM valid");

        // Verify Cortex-M33 fault traps + DIV_0_TRP actually latched in SCB hardware
        const uint32_t shcsr_expected = SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
        check((SCB->SHCSR & shcsr_expected) == shcsr_expected, "SCB MemManage/BusFault/UsageFault enabled");
        check((SCB->CCR & SCB_CCR_DIV_0_TRP_Msk) != 0U, "SCB DIV_0_TRP hardware divide-by-zero trap enabled");

        // Real pvPortMalloc / vPortFree round-trip verifying heap accounting
        void* block = pvPortMalloc(512U);
        const auto heap_during = QNO::Sys::getHeapStats();
        if (block != nullptr) {
            vPortFree(block);
        }
        const auto heap_after = QNO::Sys::getHeapStats();
        check(block != nullptr && heap_during.free_bytes <= (heap_before.free_bytes - 512U),
              "pvPortMalloc(512) reduces free heap accurately");
        check(heap_after.free_bytes == heap_before.free_bytes &&
              heap_after.min_ever_free_bytes == heap_during.free_bytes,
              "vPortFree restores free heap and preserves min_ever watermark");

        // ---- QNO::Time ----
        section("QNO::Time (TIM2 10k Monotonicity, Multi-Delay Accuracy, LSE RTC Midnight Rollover)");

        // 10,000 back-to-back micros() reads: strict monotonicity + latency check
        uint64_t prev = QNO::Time::micros();
        const uint64_t bench_start = prev;
        bool monotonic = true;
        for (uint32_t i = 0U; i < 10000U; ++i) {
            const uint64_t now = QNO::Time::micros();
            if (now < prev) {
                monotonic = false;
                break;
            }
            prev = now;
        }
        const uint64_t bench_us = prev - bench_start;
        std::printf("  10,000 micros() reads took %lu us (~%lu ns/call)\r\n",
                    static_cast<unsigned long>(bench_us),
                    static_cast<unsigned long>(bench_us / 10U));
        check(monotonic, "10,000 rapid micros() calls strictly monotonic");

        // Multi-interval FreeRTOS tick vs TIM2 accuracy (10 ms and 50 ms)
        const uint64_t t10_0 = QNO::Time::micros();
        vTaskDelay(pdMS_TO_TICKS(10));
        const uint64_t dt10 = QNO::Time::micros() - t10_0;

        const uint64_t t50_0 = QNO::Time::micros();
        const uint64_t m50_0 = QNO::Time::millis();
        vTaskDelay(pdMS_TO_TICKS(50));
        const uint64_t dt50 = QNO::Time::micros() - t50_0;
        const uint64_t dm50 = QNO::Time::millis() - m50_0;

        std::printf("  10 ms delay -> %lu us | 50 ms delay -> %lu us (%lu ms)\r\n",
                    static_cast<unsigned long>(dt10),
                    static_cast<unsigned long>(dt50),
                    static_cast<unsigned long>(dm50));

        check(dt10 >= 8500ULL && dt10 <= 12500ULL, "10 ms delay matches TIM2 micros()");
        check(dt50 >= 48000ULL && dt50 <= 53000ULL, "50 ms delay matches TIM2 micros()");
        check(dm50 >= 48ULL && dm50 <= 53ULL, "50 ms delay matches TIM2 millis()");

        // Live LSE 32.768 kHz RTC midnight rollover test (23:59:59 -> 00:00:00 next day)
        // Preserve user DR0 to verify QNO's DR24 magic marker never touches user backup registers.
        const uint32_t saved_dr0 = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0);
        constexpr uint32_t USER_SENTINEL = 0xCAFEBABEU;
        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, USER_SENTINEL);

        const bool had_valid_rtc = QNO::Time::isRTCValid();
        const auto saved_dt = had_valid_rtc ? QNO::Time::getRTC() : QNO::Time::DateTime{};

        const QNO::Time::DateTime pre_midnight{
            .year = 26, .month = 12, .day = 12,
            .hour = 23, .minute = 59, .second = 59,
            .milliseconds = 0, .weekday = 6
        };
        check(QNO::Time::setRTC(pre_midnight), "setRTC(2026-12-12 23:59:59) succeeded");
        check(QNO::Time::isRTCValid(), "isRTCValid() returns true after setRTC()");

        vTaskDelay(pdMS_TO_TICKS(1250));
        const auto post_midnight = QNO::Time::getRTC();
        std::printf("  RTC after +1.25s = 20%02u-%02u-%02u %02u:%02u:%02u.%03lu (wd=%u)\r\n",
                    post_midnight.year, post_midnight.month, post_midnight.day,
                    post_midnight.hour, post_midnight.minute, post_midnight.second,
                    static_cast<unsigned long>(post_midnight.milliseconds),
                    post_midnight.weekday);

        check(post_midnight.day == 13U && post_midnight.hour == 0U &&
              post_midnight.minute == 0U && post_midnight.second <= 2U,
              "LSE 32.768 kHz RTC rolled over midnight to 2026-12-13 00:00:xx");
        check(post_midnight.milliseconds > 0U && post_midnight.milliseconds < 1000U,
              "RTC sub-second milliseconds active and in [1..999]");
        check(HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0) == USER_SENTINEL,
              "User backup register RTC_BKP_DR0 untouched by QNO DR24");

        // Restore original DR0 & RTC if it was valid before test
        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, saved_dr0);
        if (had_valid_rtc) {
            QNO::Time::setRTC(saved_dt);
        }
    }
}

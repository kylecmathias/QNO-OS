#include "hw_test.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_gpio.hpp"
#include "qno_lock.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

namespace {
    inline constexpr uint32_t CONTENTION_ITERS = 3000U;
    inline constexpr uint32_t INVARIANT_SUM = 100000U;
    inline constexpr uint32_t RING_CAP = 8U;
    inline constexpr uint32_t PIPE_ITEMS = 64U;

    // Shared 3-task contention state
    QNO::Mutex stress_mtx{};
    QNO::Semaphore workers_done{};
    uint32_t inv_a = 0U;
    uint32_t inv_b = INVARIANT_SUM;
    std::atomic<bool> invariant_ok{true};

    // Timeout test state
    QNO::Mutex timeout_mtx{};
    QNO::Semaphore holder_ready{};
    QNO::Semaphore holder_done{};

    // Producer-consumer ring buffer state
    uint32_t ring_buf[RING_CAP]{};
    uint32_t ring_head = 0U;
    uint32_t ring_tail = 0U;
    QNO::Semaphore sem_empty{};
    QNO::Semaphore sem_filled{};
    QNO::Semaphore prod_done{};

    // Static worker task allocations (reused sequentially across sub-tests)
    StaticTask_t worker1_tcb{};
    StackType_t worker1_stack[TASK_STACK_DEPTH]{};
    StaticTask_t worker2_tcb{};
    StackType_t worker2_stack[TASK_STACK_DEPTH]{};

    void contentionWorker(void*) {
        for (uint32_t i = 0U; i < CONTENTION_ITERS; ++i) {
            QNO::LockGuard guard(stress_mtx);
            if (!guard) {
                invariant_ok.store(false, std::memory_order_relaxed);
                continue;
            }
            const uint32_t a = inv_a + 1U;
            // Small busy loop inside critical section to amplify preemption pressure
            for (int spin = 0; spin < 8; ++spin) { __NOP(); }
            const uint32_t b = inv_b - 1U;
            inv_a = a;
            inv_b = b;
            if ((inv_a + inv_b) != INVARIANT_SUM) {
                invariant_ok.store(false, std::memory_order_relaxed);
            }
        }
        workers_done.post();
        vTaskDelete(nullptr);
    }

    void mutexHolderWorker(void*) {
        {
            QNO::LockGuard guard(timeout_mtx);
            holder_ready.post();
            vTaskDelay(pdMS_TO_TICKS(35));
        } // release guard BEFORE vTaskDelete(nullptr) (which never returns!)
        holder_done.post();
        vTaskDelete(nullptr);
    }

    void producerWorker(void*) {
        for (uint32_t i = 1U; i <= PIPE_ITEMS; ++i) {
            if (sem_empty.wait(500)) {
                ring_buf[ring_head] = i * 7U;
                ring_head = (ring_head + 1U) % RING_CAP;
                sem_filled.post();
            }
        }
        prod_done.post();
        vTaskDelete(nullptr);
    }

    struct ExtiTestCtx {
        QNO::Semaphore* sem;
        std::atomic<uint32_t> count;
    };

    void extiTestIsr(void* arg) {
        auto* ctx = static_cast<ExtiTestCtx*>(arg);
        ctx->count.fetch_add(1U, std::memory_order_relaxed);
        ctx->sem->postFromISR();
    }
}

namespace HwTest {
    void runRtosAndGpioTests() {
        section("QNO::Lock (3-Task Mutex Stress, Timeout Precision, Counting-Sem Ring Buffer)");

        // 1. 3-task preemptive mutex invariant stress
        stress_mtx.init();
        workers_done.init(2U, 0U);
        inv_a = 0U;
        inv_b = INVARIANT_SUM;
        invariant_ok.store(true, std::memory_order_relaxed);

        TaskHandle_t w1 = xTaskCreateStatic(contentionWorker, "mtx_w1", TASK_STACK_DEPTH, nullptr, MAIN_PRIORITY, worker1_stack, &worker1_tcb);
        TaskHandle_t w2 = xTaskCreateStatic(contentionWorker, "mtx_w2", TASK_STACK_DEPTH, nullptr, MAIN_PRIORITY, worker2_stack, &worker2_tcb);
        check(w1 != nullptr && w2 != nullptr, "Created 2 static contention worker tasks");

        for (uint32_t i = 0U; i < CONTENTION_ITERS; ++i) {
            QNO::LockGuard guard(stress_mtx);
            if (guard) {
                inv_a = inv_a + 1U;
                inv_b = inv_b - 1U;
                if ((inv_a + inv_b) != INVARIANT_SUM) {
                    invariant_ok.store(false, std::memory_order_relaxed);
                }
            }
        }

        const bool w_done = workers_done.wait(2000) && workers_done.wait(2000);
        check(w_done, "Both contention workers completed");
        check(invariant_ok.load() && inv_a == (CONTENTION_ITERS * 3U) && (inv_a + inv_b) == INVARIANT_SUM,
              "9,000 concurrent critical sections preserved invariant without torn reads");
        vTaskDelay(pdMS_TO_TICKS(5)); // allow idle task to reap deleted static workers cleanly

        // 2. Mutex timeout accuracy verified via TIM2
        timeout_mtx.init();
        holder_ready.init(1U, 0U);
        holder_done.init(1U, 0U);

        xTaskCreateStatic(mutexHolderWorker, "mtx_hold", TASK_STACK_DEPTH, nullptr, MAIN_PRIORITY + 1U, worker1_stack, &worker1_tcb);
        check(holder_ready.wait(200), "Holder task acquired mutex");

        const uint64_t t_start = QNO::Time::micros();
        const bool timed_out_lock = timeout_mtx.lock(12);
        const uint64_t t_elapsed = QNO::Time::micros() - t_start;
        std::printf("  Mutex 12 ms timeout took %lu us\r\n", static_cast<unsigned long>(t_elapsed));
        check(!timed_out_lock && t_elapsed >= 10000ULL && t_elapsed <= 18000ULL,
              "Mutex::lock(12) timed out accurately (~12 ms)");

        const bool acquired_after = timeout_mtx.lock(100);
        if (acquired_after) {
            timeout_mtx.unlock();
        }
        check(acquired_after && holder_done.wait(100), "Mutex acquired cleanly once holder released");
        vTaskDelay(pdMS_TO_TICKS(5));

        // 3. Producer-consumer ring buffer with counting semaphores
        ring_head = 0U;
        ring_tail = 0U;
        sem_empty.init(RING_CAP, RING_CAP);
        sem_filled.init(RING_CAP, 0U);
        prod_done.init(1U, 0U);

        xTaskCreateStatic(producerWorker, "pipe_prod", TASK_STACK_DEPTH, nullptr, MAIN_PRIORITY, worker1_stack, &worker1_tcb);

        bool fifo_ok = true;
        uint32_t received = 0U;
        for (uint32_t i = 1U; i <= PIPE_ITEMS; ++i) {
            if (!sem_filled.wait(500)) {
                fifo_ok = false;
                break;
            }
            const uint32_t val = ring_buf[ring_tail];
            ring_tail = (ring_tail + 1U) % RING_CAP;
            sem_empty.post();
            if (val != i * 7U) {
                fifo_ok = false;
            }
            ++received;
        }
        check(fifo_ok && received == PIPE_ITEMS && prod_done.wait(200),
              "64-item counting-semaphore producer/consumer ring buffer verified");
        vTaskDelay(pdMS_TO_TICKS(5));

        // ---- QNO::GPIO + Hardware EXTI ----
        section("QNO::GPIO (Pad Readback Loopback + Live NVIC EXTI2 -> postFromISR Wakeup)");

        // Test digitalOut / digitalIn / digitalToggle on D7 (PB2)
        QNO::GPIO::initOut(QNO::D7, QNO::GPIO::OutputMode::PUSHPULL, QNO::GPIO::Logic::HIGH);
        const bool read_hi = (QNO::GPIO::digitalIn(QNO::D7) == QNO::GPIO::Logic::HIGH);
        QNO::GPIO::digitalOut(QNO::D7, QNO::GPIO::Logic::LOW);
        const bool read_lo = (QNO::GPIO::digitalIn(QNO::D7) == QNO::GPIO::Logic::LOW);
        QNO::GPIO::digitalToggle(QNO::D7);
        const bool read_tog = (QNO::GPIO::digitalIn(QNO::D7) == QNO::GPIO::Logic::HIGH);
        check(read_hi && read_lo && read_tog, "GPIO D7 (PB2) digitalOut/In/Toggle verified on physical pad");

        // Live hardware EXTI2 (PB2 = GPIO_PIN_2) software-triggered interrupt -> Semaphore::postFromISR()
        QNO::Semaphore exti_sem{};
        exti_sem.init(8U, 0U);
        ExtiTestCtx exti_ctx{ .sem = &exti_sem, .count = {0U} };

        QNO::GPIO::attachInterrupt(QNO::D7, extiTestIsr, QNO::GPIO::Edge::RISING, &exti_ctx, QNO::GPIO::Pull::PULLDOWN);

        bool exti_woke = true;
        for (int i = 0; i < 3; ++i) {
            EXTI->SWIER1 = GPIO_PIN_2; // fires real hardware NVIC EXTI2_IRQHandler!
            if (!exti_sem.wait(100)) {
                exti_woke = false;
            }
        }
        check(exti_woke && exti_ctx.count.load() == 3U,
              "3 real NVIC EXTI2 interrupts dispatched and woke FreeRTOS task via postFromISR()");

        QNO::GPIO::detachInterrupt(QNO::D7);
        EXTI->SWIER1 = GPIO_PIN_2;
        vTaskDelay(pdMS_TO_TICKS(5));
        check(exti_ctx.count.load() == 3U, "detachInterrupt(D7) cleanly masked EXTI2");

        QNO::GPIO::release(QNO::D7);
    }
}

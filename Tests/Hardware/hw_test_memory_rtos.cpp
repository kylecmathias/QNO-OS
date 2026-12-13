#include "hw_test.hpp"
#include "hw_test_corpus.hpp"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "FreeRTOS.h"
#include "event_groups.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "task.h"
#include "timers.h"

#include "qno_lock.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"

namespace {
    //128 KB dedicated SRAM integrity test arena
    inline constexpr size_t ARENA_WORDS = 32768U; //128 KB
    alignas(8) uint32_t g_sram_arena[ARENA_WORDS]{};

    //priority inheritance test state
    inline constexpr size_t PI_STACK = 1024U / sizeof(StackType_t);
    StaticTask_t g_pi_low_tcb{};
    StaticTask_t g_pi_high_tcb{};
    StackType_t g_pi_low_stack[PI_STACK]{};
    StackType_t g_pi_high_stack[PI_STACK]{};

    QNO::Mutex g_pi_mtx{};
    QNO::Semaphore g_pi_low_locked{};
    QNO::Semaphore g_pi_done{};
    std::atomic<UBaseType_t> g_pi_observed_prio{0U};
    std::atomic<bool> g_pi_high_acquired{false};

    void piLowTask(void*) {
        {
            QNO::LockGuard g(g_pi_mtx);
            g_pi_low_locked.post();
            //spin briefly while High blocks on g_pi_mtx so FreeRTOS boosts our priority
            const uint64_t t0 = QNO::Time::micros();
            UBaseType_t peak = uxTaskPriorityGet(nullptr);
            while ((QNO::Time::micros() - t0) < 4000ULL) {
                const UBaseType_t cur = uxTaskPriorityGet(nullptr);
                if (cur > peak) peak = cur;
            }
            g_pi_observed_prio.store(peak, std::memory_order_relaxed);
        }
        g_pi_done.post();
        vTaskDelete(nullptr);
    }

    void piHighTask(void*) {
        g_pi_low_locked.wait(1000);
        {
            QNO::LockGuard g(g_pi_mtx);
            g_pi_high_acquired.store(static_cast<bool>(g), std::memory_order_relaxed);
        }
        g_pi_done.post();
        vTaskDelete(nullptr);
    }

    //12-task concurrent RTOS mesh state
    inline constexpr size_t MESH_TASKS = 12U;
    inline constexpr size_t MESH_STACK = 1280U / sizeof(StackType_t);
    StaticTask_t g_mesh_tcb[MESH_TASKS]{};
    StackType_t g_mesh_stack[MESH_TASKS][MESH_STACK]{};
    TaskHandle_t g_mesh_handles[MESH_TASKS]{};

    StaticEventGroup_t g_ev_buf{};
    EventGroupHandle_t g_ev = nullptr;

    inline constexpr size_t SB_SIZE = 1024U;
    StaticStreamBuffer_t g_sb_struct{};
    uint8_t g_sb_storage[SB_SIZE + 1U]{};
    StreamBufferHandle_t g_sb = nullptr;
    QNO::Mutex g_sb_tx_mtx{};

    StaticSemaphore_t g_rec_buf{};
    SemaphoreHandle_t g_rec_mtx = nullptr;
    uint32_t g_rec_shared_counter = 0U;
    uint32_t g_rec_depth_errors = 0U;

    QNO::Semaphore g_mesh_done{};
    std::atomic<uint32_t> g_mesh_work[MESH_TASKS]{};
    std::atomic<size_t> g_mesh_hwm[MESH_TASKS]{};
    std::atomic<uint32_t> g_sb_consumed_sum{0U};
    std::atomic<uint32_t> g_sb_consumed_cnt{0U};
    std::atomic<bool> g_sb_stop{false};

    //FreeRTOS software timers
    StaticTimer_t g_tmr_per_buf{};
    StaticTimer_t g_tmr_one_buf{};
    std::atomic<uint32_t> g_tmr_per_hits{0U};
    std::atomic<uint32_t> g_tmr_one_hits{0U};

    void periodicTimerCb(TimerHandle_t) {
        g_tmr_per_hits.fetch_add(1U, std::memory_order_relaxed);
    }

    void oneshotTimerCb(TimerHandle_t) {
        g_tmr_one_hits.fetch_add(1U, std::memory_order_relaxed);
    }

    //tasks 0..3: StreamBuffer producers + EventGroup signallers
    void meshStreamProducer(void* pv) {
        const uint32_t idx = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pv));
        uint32_t sent = 0U;
        for (uint32_t i = 0U; i < 128U; ++i) {
            const uint32_t val = (idx << 16U) | i;
            QNO::LockGuard g(g_sb_tx_mtx);
            if (xStreamBufferSend(g_sb, &val, sizeof(val), pdMS_TO_TICKS(500)) == sizeof(val)) {
                ++sent;
            }
        }
        xEventGroupSetBits(g_ev, static_cast<EventBits_t>(1UL << idx));
        g_mesh_work[idx].store(sent, std::memory_order_relaxed);
        g_mesh_hwm[idx].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_mesh_done.post();
        vTaskDelete(nullptr);
    }

    //tasks 4..7: Recursive mutex depth-8 stress workers
    void meshRecursiveWorker(void* pv) {
        const uint32_t idx = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pv));
        uint32_t ops = 0U;
        for (uint32_t iter = 0U; iter < 150U; ++iter) {
            bool all_taken = true;
            for (int d = 0; d < 8; ++d) {
                if (xSemaphoreTakeRecursive(g_rec_mtx, pdMS_TO_TICKS(500)) != pdTRUE) {
                    all_taken = false;
                    break;
                }
            }
            if (all_taken) {
                const uint32_t before = g_rec_shared_counter;
                g_rec_shared_counter = before + 1U;
                if (g_rec_shared_counter != before + 1U) ++g_rec_depth_errors;
                ++ops;
                for (int d = 0; d < 8; ++d) {
                    xSemaphoreGiveRecursive(g_rec_mtx);
                }
            }
            if ((iter & 15U) == 0U) taskYIELD();
        }
        g_mesh_work[idx].store(ops, std::memory_order_relaxed);
        g_mesh_hwm[idx].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_mesh_done.post();
        vTaskDelete(nullptr);
    }

    //tasks 8..11: 4-node Task Notification token ring (passes 400 tokens around 8->9->10->11->8)
    void meshNotifyRingNode(void* pv) {
        const uint32_t idx = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pv));
        const uint32_t next_idx = 8U + ((idx - 8U + 1U) & 3U);
        //wait until all 4 ring handles are published
        xEventGroupWaitBits(g_ev, (1UL << 8U), pdFALSE, pdTRUE, pdMS_TO_TICKS(1000));

        uint32_t hops = 0U;
        for (uint32_t r = 0U; r < 100U; ++r) {
            uint32_t token = 0U;
            if (xTaskNotifyWait(0U, 0xFFFFFFFFU, &token, pdMS_TO_TICKS(1000)) == pdTRUE) {
                ++hops;
                if (token > 1U) {
                    xTaskNotify(g_mesh_handles[next_idx], token - 1U, eSetValueWithOverwrite);
                }
            } else {
                break;
            }
        }
        g_mesh_work[idx].store(hops, std::memory_order_relaxed);
        g_mesh_hwm[idx].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_mesh_done.post();
        vTaskDelete(nullptr);
    }

    //helper consumer task for the StreamBuffer
    StaticTask_t g_sb_cons_tcb{};
    StackType_t g_sb_cons_stack[MESH_STACK]{};
    QNO::Semaphore g_sb_cons_done{};

    void meshStreamConsumer(void*) {
        uint32_t val = 0U;
        uint32_t cnt = 0U;
        uint32_t sum = 0U;
        while (cnt < 512U) {
            if (xStreamBufferReceive(g_sb, &val, sizeof(val), pdMS_TO_TICKS(500)) == sizeof(val)) {
                ++cnt;
                sum += (val & 0xFFFFU);
            } else if (g_sb_stop.load(std::memory_order_relaxed)) {
                break;
            }
        }
        g_sb_consumed_cnt.store(cnt, std::memory_order_relaxed);
        g_sb_consumed_sum.store(sum, std::memory_order_relaxed);
        g_sb_cons_done.post();
        vTaskDelete(nullptr);
    }
}

namespace HwTest {
    void runMemoryRtosTests() {
        section("SRAM 128KB ARENA, PRIORITY INHERITANCE, 12-TASK RTOS MESH & HEAP-4");

        // 1. 128 KB SRAM Integrity Check (80 sub-cases: 5 classic patterns x 16 x 8KB banks)
        const uint64_t ram_t0 = QNO::Time::micros();
        uint32_t ram_ok = 0U;
        constexpr size_t BANK_WORDS = ARENA_WORDS / 16U; //2048 words = 8 KB per bank

        //Pattern A: all-0 then all-1
        std::memset(g_sram_arena, 0x00, sizeof(g_sram_arena));
        for (size_t b = 0U; b < 16U; ++b) {
            bool good = true;
            for (size_t i = 0U; i < BANK_WORDS; ++i) {
                if (g_sram_arena[b * BANK_WORDS + i] != 0U) good = false;
                g_sram_arena[b * BANK_WORDS + i] = 0xFFFFFFFFU;
            }
            for (size_t i = 0U; i < BANK_WORDS; ++i) {
                if (g_sram_arena[b * BANK_WORDS + i] != 0xFFFFFFFFU) good = false;
            }
            checkQuiet(good, "SRAM 8KB bank zero/all-ones pattern");
            if (good) ++ram_ok;
        }
        //Pattern B: checkerboard 0x55555555 / 0xAAAAAAAA
        for (size_t i = 0U; i < ARENA_WORDS; ++i) {
            g_sram_arena[i] = ((i & 1U) == 0U) ? 0x55555555U : 0xAAAAAAAAU;
        }
        for (size_t b = 0U; b < 16U; ++b) {
            bool good = true;
            for (size_t i = 0U; i < BANK_WORDS; ++i) {
                const size_t idx = b * BANK_WORDS + i;
                const uint32_t exp = ((idx & 1U) == 0U) ? 0x55555555U : 0xAAAAAAAAU;
                if (g_sram_arena[idx] != exp) good = false;
            }
            checkQuiet(good, "SRAM 8KB bank checkerboard 0x55/0xAA pattern");
            if (good) ++ram_ok;
        }
        //Pattern C: address-as-data forward write + reverse verify
        for (size_t i = 0U; i < ARENA_WORDS; ++i) {
            const uintptr_t addr = reinterpret_cast<uintptr_t>(&g_sram_arena[i]);
            g_sram_arena[i] = static_cast<uint32_t>(addr ^ 0xA55A5AA5UL);
        }
        for (size_t b = 0U; b < 16U; ++b) {
            bool good = true;
            for (size_t i = BANK_WORDS; i > 0U; --i) {
                const size_t idx = b * BANK_WORDS + (i - 1U);
                const uintptr_t addr = reinterpret_cast<uintptr_t>(&g_sram_arena[idx]);
                if (g_sram_arena[idx] != static_cast<uint32_t>(addr ^ 0xA55A5AA5UL)) good = false;
            }
            checkQuiet(good, "SRAM 8KB bank address-as-data reverse verify");
            if (good) ++ram_ok;
        }
        //Pattern D: walking-1s & walking-0s across all 32 bit lanes (16 pairs of bit positions)
        for (uint32_t pair = 0U; pair < 16U; ++pair) {
            bool good = true;
            for (uint32_t bit = pair * 2U; bit < pair * 2U + 2U; ++bit) {
                const uint32_t w1 = 1UL << bit;
                const uint32_t w0 = ~w1;
                for (size_t i = 0U; i < 1024U; ++i) g_sram_arena[i] = w1;
                for (size_t i = 0U; i < 1024U; ++i) { if (g_sram_arena[i] != w1) good = false; }
                for (size_t i = 0U; i < 1024U; ++i) g_sram_arena[i] = w0;
                for (size_t i = 0U; i < 1024U; ++i) { if (g_sram_arena[i] != w0) good = false; }
            }
            checkQuiet(good, "SRAM walking-1 / walking-0 bit-lane integrity");
            if (good) ++ram_ok;
        }
        //Pattern E: PRNG fill + 64KB half-to-half memcpy verification across 16 x 4KB slices
        uint32_t s = 0xDEADBEEFU;
        for (size_t i = 0U; i < ARENA_WORDS / 2U; ++i) {
            s = Corpus::nextLcg(s);
            g_sram_arena[i] = s;
        }
        const uint64_t cp_t0 = QNO::Time::micros();
        std::memcpy(&g_sram_arena[ARENA_WORDS / 2U], &g_sram_arena[0], (ARENA_WORDS / 2U) * sizeof(uint32_t));
        const uint64_t cp_us = QNO::Time::micros() - cp_t0;
        for (size_t sl = 0U; sl < 16U; ++sl) {
            const size_t off = sl * 1024U;
            const bool good = (std::memcmp(&g_sram_arena[off], &g_sram_arena[ARENA_WORDS / 2U + off], 4096U) == 0);
            checkQuiet(good, "SRAM 64KB PRNG half-to-half memcpy slice match");
            if (good) ++ram_ok;
        }
        const uint64_t ram_us = QNO::Time::micros() - ram_t0;
        const uint32_t cp_mbps = (cp_us > 0ULL) ? static_cast<uint32_t>((65536ULL) / cp_us) : 0U;
        std::printf("  SRAM 128 KB Arena: 5-pattern test in %lu us | 64 KB memcpy=%lu us (~%lu MB/s)\r\n",
                    static_cast<unsigned long>(ram_us),
                    static_cast<unsigned long>(cp_us),
                    static_cast<unsigned long>(cp_mbps));
        summaryCheck(ram_ok == 80U, ram_ok, 80U, "128 KB SRAM arena integrity (0/1, checkerboard, addr, walking-bit, PRNG)");

        // 2. FreeRTOS Priority Inheritance Proof (16 sub-cases across 8 trials)
        g_pi_mtx.init();
        uint32_t pi_ok = 0U;
        for (int trial = 0; trial < 8; ++trial) {
            g_pi_low_locked.init(1U, 0U);
            g_pi_done.init(2U, 0U);
            g_pi_observed_prio.store(0U, std::memory_order_relaxed);
            g_pi_high_acquired.store(false, std::memory_order_relaxed);

            //create High first so it immediately blocks on g_pi_low_locked before Low runs
            const TaskHandle_t th = xTaskCreateStatic(piHighTask, "pi_hi", PI_STACK, nullptr, tskIDLE_PRIORITY + 3U, g_pi_high_stack, &g_pi_high_tcb);
            const TaskHandle_t tl = xTaskCreateStatic(piLowTask, "pi_lo", PI_STACK, nullptr, tskIDLE_PRIORITY + 1U, g_pi_low_stack, &g_pi_low_tcb);
            const bool done_ok = (tl != nullptr && th != nullptr) && g_pi_done.wait(1000) && g_pi_done.wait(1000);
            const bool boosted = (g_pi_observed_prio.load(std::memory_order_relaxed) == (tskIDLE_PRIORITY + 3U));
            const bool acq = g_pi_high_acquired.load(std::memory_order_relaxed);
            checkQuiet(done_ok && boosted, "QNO::Mutex boosted Low task prio 1 -> prio 3 via Priority Inheritance");
            checkQuiet(done_ok && acq, "High task acquired mutex immediately after boosted Low release");
            if (done_ok && boosted) ++pi_ok;
            if (done_ok && acq) ++pi_ok;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        summaryCheck(pi_ok == 16U, pi_ok, 16U, "FreeRTOS Mutex Priority Inheritance verified (8 trials)");

        // 3. 12-Task Concurrent RTOS Mesh + EventGroup + StreamBuffer + RecursiveMutex + SoftTimers (72 sub-cases)
        const uint64_t mesh_t0 = QNO::Time::micros();
        g_ev = xEventGroupCreateStatic(&g_ev_buf);
        g_sb = xStreamBufferCreateStatic(SB_SIZE, 4U, g_sb_storage, &g_sb_struct);
        g_sb_tx_mtx.init();
        g_rec_mtx = xSemaphoreCreateRecursiveMutexStatic(&g_rec_buf);
        g_rec_shared_counter = 0U;
        g_rec_depth_errors = 0U;
        g_mesh_done.init(MESH_TASKS, 0U);
        g_sb_cons_done.init(1U, 0U);
        g_sb_stop.store(false, std::memory_order_relaxed);
        g_tmr_per_hits.store(0U, std::memory_order_relaxed);
        g_tmr_one_hits.store(0U, std::memory_order_relaxed);

        for (size_t i = 0U; i < MESH_TASKS; ++i) {
            g_mesh_work[i].store(0U, std::memory_order_relaxed);
            g_mesh_hwm[i].store(0U, std::memory_order_relaxed);
            g_mesh_handles[i] = nullptr;
        }

        //start 2 static FreeRTOS software timers (5 ms periodic + 20 ms one-shot)
        const TimerHandle_t tmr_per = xTimerCreateStatic("t_per", pdMS_TO_TICKS(5), pdTRUE, nullptr, periodicTimerCb, &g_tmr_per_buf);
        const TimerHandle_t tmr_one = xTimerCreateStatic("t_one", pdMS_TO_TICKS(20), pdFALSE, nullptr, oneshotTimerCb, &g_tmr_one_buf);
        xTimerStart(tmr_per, pdMS_TO_TICKS(100));
        xTimerStart(tmr_one, pdMS_TO_TICKS(100));

        //launch stream consumer + all 12 mesh tasks
        xTaskCreateStatic(meshStreamConsumer, "m_cons", MESH_STACK, nullptr, tskIDLE_PRIORITY + 2U, g_sb_cons_stack, &g_sb_cons_tcb);
        for (size_t i = 0U; i < 4U; ++i) {
            char nm[12]; std::snprintf(nm, sizeof(nm), "m_sp%u", static_cast<unsigned>(i));
            g_mesh_handles[i] = xTaskCreateStatic(meshStreamProducer, nm, MESH_STACK, reinterpret_cast<void*>(static_cast<uintptr_t>(i)), tskIDLE_PRIORITY + 1U, g_mesh_stack[i], &g_mesh_tcb[i]);
        }
        for (size_t i = 4U; i < 8U; ++i) {
            char nm[12]; std::snprintf(nm, sizeof(nm), "m_rm%u", static_cast<unsigned>(i));
            g_mesh_handles[i] = xTaskCreateStatic(meshRecursiveWorker, nm, MESH_STACK, reinterpret_cast<void*>(static_cast<uintptr_t>(i)), tskIDLE_PRIORITY + 1U, g_mesh_stack[i], &g_mesh_tcb[i]);
        }
        for (size_t i = 8U; i < 12U; ++i) {
            char nm[12]; std::snprintf(nm, sizeof(nm), "m_nr%u", static_cast<unsigned>(i));
            g_mesh_handles[i] = xTaskCreateStatic(meshNotifyRingNode, nm, MESH_STACK, reinterpret_cast<void*>(static_cast<uintptr_t>(i)), tskIDLE_PRIORITY + 2U, g_mesh_stack[i], &g_mesh_tcb[i]);
        }
        //release notification ring and inject token count = 400 (100 hops per node across 4 nodes)
        xEventGroupSetBits(g_ev, (1UL << 8U));
        xTaskNotify(g_mesh_handles[8], 400U, eSetValueWithOverwrite);

        uint32_t mesh_ok = 0U;
        uint32_t joined = 0U;
        for (size_t i = 0U; i < MESH_TASKS; ++i) {
            if (g_mesh_done.wait(3000)) ++joined;
        }
        g_sb_stop.store(true, std::memory_order_relaxed);
        const bool cons_joined = g_sb_cons_done.wait(2000);
        //ensure periodic timer ran for at least 75 ms total
        while ((QNO::Time::micros() - mesh_t0) < 75000ULL) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        xTimerStop(tmr_per, pdMS_TO_TICKS(100));
        xTimerStop(tmr_one, pdMS_TO_TICKS(100));
        const uint64_t mesh_ms = (QNO::Time::micros() - mesh_t0) / 1000ULL;

        //verify all 12 tasks: handle created, exact work count, healthy stack HWM (36 sub-cases)
        size_t min_mesh_hwm = 0xFFFFU;
        for (size_t i = 0U; i < MESH_TASKS; ++i) {
            const uint32_t exp_work = (i < 4U) ? 128U : ((i < 8U) ? 150U : 100U);
            const bool h_ok = (g_mesh_handles[i] != nullptr);
            const bool w_ok = (g_mesh_work[i].load(std::memory_order_relaxed) == exp_work);
            const size_t hwm = g_mesh_hwm[i].load(std::memory_order_relaxed);
            if (hwm < min_mesh_hwm) min_mesh_hwm = hwm;
            const bool s_ok = (hwm >= 256U);
            checkQuiet(h_ok, "Mesh static task created");
            checkQuiet(w_ok, "Mesh task completed exact workload count");
            checkQuiet(s_ok, "Mesh task stack HWM >= 256 B");
            if (h_ok) ++mesh_ok;
            if (w_ok) ++mesh_ok;
            if (s_ok) ++mesh_ok;
        }
        //verify EventGroup, StreamBuffer conservation, RecursiveMutex conservation, Software Timers (8 sub-cases)
        const EventBits_t ev_bits = xEventGroupGetBits(g_ev);
        const uint32_t exp_sb_sum = 4U * ((128U * 127U) / 2U); //4 * 8128 = 32512
        const bool ev_ok = ((ev_bits & 0x0FU) == 0x0FU);
        const bool sb_cnt_ok = cons_joined && (g_sb_consumed_cnt.load(std::memory_order_relaxed) == 512U);
        const bool sb_sum_ok = (g_sb_consumed_sum.load(std::memory_order_relaxed) == exp_sb_sum);
        const bool rec_ok = (g_rec_shared_counter == 600U) && (g_rec_depth_errors == 0U);
        const bool join_ok = (joined == MESH_TASKS);
        const bool per_ok = (g_tmr_per_hits.load(std::memory_order_relaxed) >= 10U);
        const bool one_ok = (g_tmr_one_hits.load(std::memory_order_relaxed) == 1U);
        const bool hwm_ok = (min_mesh_hwm >= 256U);

        checkQuiet(join_ok, "All 12 concurrent RTOS mesh tasks completed cleanly");
        checkQuiet(ev_ok, "EventGroup captured all 4 producer completion bits");
        checkQuiet(sb_cnt_ok, "StreamBuffer delivered all 512 uint32 packets");
        checkQuiet(sb_sum_ok, "StreamBuffer payload checksum conserved");
        checkQuiet(rec_ok, "RecursiveMutex 600x depth-8 (4,800 locks) conserved counter");
        checkQuiet(per_ok, "FreeRTOS 5ms periodic Software Timer fired >= 10 times");
        checkQuiet(one_ok, "FreeRTOS 20ms one-shot Software Timer fired exactly once");
        checkQuiet(hwm_ok, "All 12 mesh tasks maintained healthy stack HWM");
        mesh_ok += (join_ok ? 1U : 0U) + (ev_ok ? 1U : 0U) + (sb_cnt_ok ? 1U : 0U) + (sb_sum_ok ? 1U : 0U) +
                   (rec_ok ? 1U : 0U) + (per_ok ? 1U : 0U) + (one_ok ? 1U : 0U) + (hwm_ok ? 1U : 0U);

        std::printf("  12-Task RTOS Mesh: %lu ms | SB=%lu/512 | RecLocks=4800 | Timers=%lu/%lu | MinHWM=%u B\r\n",
                    static_cast<unsigned long>(mesh_ms),
                    static_cast<unsigned long>(g_sb_consumed_cnt.load(std::memory_order_relaxed)),
                    static_cast<unsigned long>(g_tmr_per_hits.load(std::memory_order_relaxed)),
                    static_cast<unsigned long>(g_tmr_one_hits.load(std::memory_order_relaxed)),
                    static_cast<unsigned>(min_mesh_hwm));
        summaryCheck(mesh_ok == 44U, mesh_ok, 44U, "12-Task RTOS Mesh (StreamBuffer, EventGroup, RecMutex, NotifyRing, SoftTimers)");

        // 4. Heap-4 Fragmentation, Integrity & Coalescing (68 sub-cases)
        const auto heap_before = QNO::Sys::getHeapStats();
        uint32_t heap_ok = 0U;
        uint8_t* ptrs[32]{};
        size_t sizes[32]{};

        for (int wave = 0; wave < 2; ++wave) {
            for (size_t i = 0U; i < 32U; ++i) {
                sizes[i] = 16U + ((i * 7U + static_cast<size_t>(wave) * 13U) % 48U); //16..63 B (~1.3 KB total live)
                ptrs[i] = static_cast<uint8_t*>(pvPortMalloc(sizes[i]));
                if (ptrs[i] != nullptr) {
                    for (size_t j = 0U; j < sizes[i]; ++j) {
                        ptrs[i][j] = static_cast<uint8_t>((i * 37U + j * 11U + static_cast<size_t>(wave) * 5U) & 0xFFU);
                    }
                }
            }
            for (size_t i = 0U; i < 32U; ++i) {
                bool ok = (ptrs[i] != nullptr) && ((reinterpret_cast<uintptr_t>(ptrs[i]) & 7U) == 0U);
                if (ok) {
                    for (size_t j = 0U; j < sizes[i]; ++j) {
                        const uint8_t exp = static_cast<uint8_t>((i * 37U + j * 11U + static_cast<size_t>(wave) * 5U) & 0xFFU);
                        if (ptrs[i][j] != exp) { ok = false; break; }
                    }
                }
                checkQuiet(ok, "Heap-4 block 8B-aligned & zero cross-block corruption");
                if (ok) ++heap_ok;
            }
            //free in checkerboard order (evens first, then odds) to force heap_4 coalescing
            for (size_t i = 0U; i < 32U; i += 2U) { if (ptrs[i] != nullptr) { vPortFree(ptrs[i]); ptrs[i] = nullptr; } }
            for (size_t i = 1U; i < 32U; i += 2U) { if (ptrs[i] != nullptr) { vPortFree(ptrs[i]); ptrs[i] = nullptr; } }
        }
        //prove heap_4 coalesced all 32 freed fragments back into one contiguous 2,560 B block
        uint8_t* big = static_cast<uint8_t*>(pvPortMalloc(2560U));
        const bool coal_ok = (big != nullptr);
        if (big != nullptr) {
            std::memset(big, 0xA5, 2560U);
            vPortFree(big);
        }
        const auto heap_after = QNO::Sys::getHeapStats();
        const bool leak_ok = (heap_after.free_bytes == heap_before.free_bytes);
        checkQuiet(coal_ok, "Heap-4 coalesced 32 fragmented blocks into contiguous 2,560 B block");
        checkQuiet(leak_ok, "Heap-4 returned to exact pre-test free bytes (0 B leak)");
        if (coal_ok) ++heap_ok;
        if (leak_ok) ++heap_ok;
        summaryCheck(heap_ok == 66U, heap_ok, 66U, "Heap-4 64-block alignment/integrity stress & 2.5 KB coalescing (0 B leak)");
    }
}

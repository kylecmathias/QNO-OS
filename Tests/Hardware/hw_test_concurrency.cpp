#include "hw_test.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_bridge.hpp"
#include "qno_config.hpp"
#include "qno_leds.hpp"
#include "qno_lock.hpp"
#include "qno_rail.hpp"
#include "qno_sys.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

namespace {
    RAILDATA Fig8Packet {
        uint32_t seed;
        uint32_t value;
    };

    RAILDATA ChaosPacket {
        uint32_t seq;
        uint32_t seed;
        uint32_t checksum;
    };

    RAILDATA StormResult {
        uint32_t ok_mask;
        uint32_t rpc_done;
        uint32_t data_done;
        uint32_t blobs_done;
    };

    inline constexpr uint16_t PID_CHAOS = 25U;
    inline constexpr uint16_t PID_BLOB_RX = 26U;
    inline constexpr uint16_t PID_BLOB_TX = 27U;

    inline constexpr uint16_t FN_ECHO_U32 = 3U;
    inline constexpr uint16_t FN_FIG8_TO_BRIDGE = 20U;
    inline constexpr uint16_t FN_START_STORM = 21U;
    inline constexpr uint16_t FN_GET_STORM_RESULT = 22U;
    inline constexpr uint16_t FN_GET_TX_BLOB_HASH = 23U;

    inline constexpr uint16_t MCU_FN_FIG8_RAIL = 30U;
    inline constexpr uint16_t MCU_FN_CHAOS_HASH = 31U;
    inline constexpr uint16_t MCU_FN_CHAOS_DEF = 32U;
    inline constexpr uint16_t MCU_FN_GET_RX_BLOB_HASH = 33U;

    uint32_t fnv1aUpdate(uint32_t h, std::span<const uint8_t> data) {
        for (uint8_t b : data) {
            h = (h ^ b) * 0x01000193U;
        }
        return h;
    }

    uint32_t fnv1a32(std::span<const uint8_t> data) {
        return fnv1aUpdate(0x811C9DC5U, data);
    }

    // =========================================================================
    //  Stage 1: 4-Task Lock Hierarchy + 2-Stage Bounded FNV-1a/CRC-16 Pipeline
    // =========================================================================
    inline constexpr size_t PIPE_CAP = 32U;
    inline constexpr uint32_t PIPE_ITEMS = 1500U;
    inline constexpr size_t PIPE_STACK = 1536U / sizeof(StackType_t);

    struct PipeItem {
        uint32_t id;
        uint32_t payload;
        uint32_t hash;
        uint64_t ts_us;
    };

    struct BoundedQueue {
        QNO::Mutex mtx{};
        QNO::Semaphore slots{};
        QNO::Semaphore items{};
        PipeItem buf[PIPE_CAP]{};
        size_t head = 0U;
        size_t tail = 0U;

        void init() {
            mtx.init();
            slots.init(static_cast<UBaseType_t>(PIPE_CAP), static_cast<UBaseType_t>(PIPE_CAP));
            items.init(static_cast<UBaseType_t>(PIPE_CAP), 0U);
            head = 0U;
            tail = 0U;
        }

        bool push(const PipeItem& it) {
            if (!slots.wait(2000)) return false;
            {
                QNO::LockGuard g(mtx);
                if (!g) return false;
                buf[head] = it;
                head = (head + 1U) % PIPE_CAP;
            }
            items.post();
            return true;
        }

        bool pop(PipeItem& out) {
            if (!items.wait(2000)) return false;
            {
                QNO::LockGuard g(mtx);
                if (!g) return false;
                out = buf[tail];
                tail = (tail + 1U) % PIPE_CAP;
            }
            slots.post();
            return true;
        }
    };

    BoundedQueue g_q_a{};
    BoundedQueue g_q_b{};
    QNO::Mutex g_hier_m[3]{};
    uint32_t g_hier_state[3]{};
    QNO::Semaphore g_pipe_done{};
    std::atomic<uint32_t> g_pipe_errors{0U};
    std::atomic<uint32_t> g_pipe_final_hash{0U};

    StaticTask_t g_pipe_tcb[4]{};
    StackType_t g_pipe_stack[4][PIPE_STACK]{};

    void pipeProducerTask(void* pv) {
        const uint32_t lane = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pv));
        const uint32_t half = PIPE_ITEMS / 2U;
        for (uint32_t i = 0U; i < half; ++i) {
            const uint32_t id = (i * 2U) + lane;
            const uint32_t val = (id * 2654435761U) ^ 0x5A5A5A5AU;
            //strictly ordered 3-mutex hierarchy lock: M0 -> M1 -> M2
            if ((i & 7U) == 0U) {
                QNO::LockGuard g0(g_hier_m[0]);
                QNO::LockGuard g1(g_hier_m[1]);
                QNO::LockGuard g2(g_hier_m[2]);
                g_hier_state[0] += 1U;
                g_hier_state[1] += 2U;
                g_hier_state[2] = g_hier_state[0] + g_hier_state[1];
            }
            const PipeItem item{ .id = id, .payload = val, .hash = 0U, .ts_us = QNO::Time::micros() };
            if (!g_q_a.push(item)) {
                g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
        }
        g_pipe_done.post();
        vTaskDelete(nullptr);
    }

    void pipeTransformerTask(void*) {
        for (uint32_t i = 0U; i < PIPE_ITEMS; ++i) {
            PipeItem it{};
            if (!g_q_a.pop(it)) {
                g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
            const uint8_t raw[8] = {
                static_cast<uint8_t>(it.id & 0xFFU), static_cast<uint8_t>((it.id >> 8U) & 0xFFU),
                static_cast<uint8_t>((it.id >> 16U) & 0xFFU), static_cast<uint8_t>((it.id >> 24U) & 0xFFU),
                static_cast<uint8_t>(it.payload & 0xFFU), static_cast<uint8_t>((it.payload >> 8U) & 0xFFU),
                static_cast<uint8_t>((it.payload >> 16U) & 0xFFU), static_cast<uint8_t>((it.payload >> 24U) & 0xFFU)
            };
            const uint16_t c = QNO::Rail::crc16(raw);
            it.hash = fnv1a32(raw) ^ (static_cast<uint32_t>(c) << 16U);
            if (!g_q_b.push(it)) {
                g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
        }
        g_pipe_done.post();
        vTaskDelete(nullptr);
    }

    void pipeVerifierTask(void*) {
        uint32_t xor_acc = 0U;
        uint32_t id_sum = 0U;
        for (uint32_t i = 0U; i < PIPE_ITEMS; ++i) {
            PipeItem it{};
            if (!g_q_b.pop(it)) {
                g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
            const uint32_t exp_val = (it.id * 2654435761U) ^ 0x5A5A5A5AU;
            if (it.payload != exp_val || QNO::Time::micros() < it.ts_us) {
                g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
            }
            xor_acc ^= it.hash;
            id_sum += it.id;
        }
        const uint32_t expected_sum = (PIPE_ITEMS * (PIPE_ITEMS - 1U)) / 2U;
        if (id_sum != expected_sum) {
            g_pipe_errors.fetch_add(1U, std::memory_order_relaxed);
        }
        g_pipe_final_hash.store(xor_acc, std::memory_order_relaxed);
        g_pipe_done.post();
        vTaskDelete(nullptr);
    }

    // =========================================================================
    //  Stage 2: Figure-8 Cross-Bus Relay Handlers (LPUART1 <-> SPI3)
    // =========================================================================
    uint32_t mcuFig8Rail(const Fig8Packet& p) {
        return (p.value ^ 0x12345678U) + p.seed;
    }

    uint32_t mcuFig8Bridge(uint32_t seed, uint32_t val) {
        return (val ^ 0x87654321U) + seed;
    }

    // =========================================================================
    //  Stage 3: 9-Context Concurrent Full-System Load Test
    // =========================================================================
    inline constexpr size_t STORM_STACK_BIG = 2048U / sizeof(StackType_t);
    inline constexpr size_t STORM_STACK_MED = 1536U / sizeof(StackType_t);

    StaticTask_t g_storm_tcb[5]{};
    StackType_t g_storm_s0[STORM_STACK_BIG]{};
    StackType_t g_storm_s1[STORM_STACK_BIG]{};
    StackType_t g_storm_s2[STORM_STACK_MED]{};
    StackType_t g_storm_s3[STORM_STACK_MED]{};
    StackType_t g_storm_s4[STORM_STACK_BIG]{};

    QNO::Semaphore g_storm_done{};
    std::atomic<bool> g_storm_active{false};
    std::atomic<bool> g_storm_echo_stop{false};

    std::atomic<uint32_t> g_storm_rail_ok{0U};
    std::atomic<uint32_t> g_storm_bridge_ok{0U};
    std::atomic<uint32_t> g_storm_led_ok{0U};
    std::atomic<uint32_t> g_storm_time_ok{0U};
    std::atomic<uint32_t> g_storm_echo_ok{0U};
    std::atomic<size_t> g_storm_hwm[5]{};

    std::atomic<uint32_t> g_rx_blob_hashes[4]{};
    std::atomic<uint32_t> g_rx_blob_count{0U};
    std::atomic<uint32_t> g_chaos_rpc_hits{0U};
    std::atomic<uint32_t> g_chaos_def_hits{0U};
    std::atomic<uint32_t> g_chaos_data_hits{0U};

    uint8_t g_storm_tx_blob[1024]{};
    uint8_t g_storm_rx_chunk[QNO::Rail::MAX_PAYLOAD_SIZE]{};
    QNO::LED::LEDMatrix g_storm_mat{};
    QNO::Rail::Endpoint g_ep_chaos{};
    QNO::Rail::Endpoint g_ep_blob_rx{};

    uint32_t mcuChaosHash(uint32_t seed) {
        g_chaos_rpc_hits.fetch_add(1U, std::memory_order_relaxed);
        return (seed ^ 0x55AA55AAU) * 0x01000193U;
    }

    uint32_t mcuChaosDeferred(uint32_t seed) {
        g_chaos_def_hits.fetch_add(1U, std::memory_order_relaxed);
        return (seed + 1337U) ^ 0xCAFEBABEU;
    }

    uint32_t mcuGetRxBlobHash(uint32_t idx) {
        return (idx < 4U) ? g_rx_blob_hashes[idx].load(std::memory_order_acquire) : 0U;
    }

    //Task A: MCU -> MPU Rail RPCs + callAsync/collect + 3x 1,024 B (5-chunk!) blobs
    void stormRailTask(void*) {
        bool ok = true;

        //1. Send 3x 1,024 B (5-chunk!) PRNG blobs MCU -> MPU and verify Linux FNV-1a hashes
        uint32_t exp_hashes[3]{};
        for (uint32_t b = 0U; b < 3U; ++b) {
            for (size_t i = 0U; i < sizeof(g_storm_tx_blob); ++i) {
                g_storm_tx_blob[i] = static_cast<uint8_t>((b * 91U + i * 19U + (i >> 3U)) & 0xFFU);
            }
            exp_hashes[b] = fnv1a32(std::span<const uint8_t>(g_storm_tx_blob, sizeof(g_storm_tx_blob)));
            uint32_t tries = 0U;
            while (!QNO::Rail::notify(std::span<const uint8_t>(g_storm_tx_blob, sizeof(g_storm_tx_blob)), PID_BLOB_TX)) {
                if (++tries > 40U) { ok = false; break; }
                vTaskDelay(pdMS_TO_TICKS(5));
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }

        //2. 40 interleaved async + sync Rail SPI3 RPCs right in the middle of the storm
        for (uint32_t round = 0U; round < 10U && ok; ++round) {
            QNO::Rail::CallToken toks[4]{};
            for (uint32_t k = 0U; k < 4U; ++k) {
                uint32_t tries = 0U;
                while (!(toks[k] = QNO::Rail::callAsync(FN_ECHO_U32, round * 100U + k)).valid()) {
                    if (++tries > 40U) { ok = false; break; }
                    vTaskDelay(pdMS_TO_TICKS(2));
                }
            }
            uint32_t vals[4]{};
            bool done[4]{};
            const uint64_t t0 = QNO::Time::millis();
            while ((QNO::Time::millis() - t0) < 2000ULL) {
                bool rem = false;
                for (uint32_t k = 0U; k < 4U; ++k) {
                    if (!done[k]) {
                        if (QNO::Rail::collect(toks[k], vals[k])) done[k] = true;
                        else rem = true;
                    }
                }
                if (!rem) break;
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            for (uint32_t k = 0U; k < 4U; ++k) {
                if (!done[k] || vals[k] != (round * 100U + k)) ok = false;
            }
        }

        //3. Verify Linux computed the exact FNV-1a hash for all 3 MCU -> MPU 1,024 B blobs
        for (uint32_t b = 0U; b < 3U && ok; ++b) {
            bool matched = false;
            for (int retry = 0; retry < 20; ++retry) {
                uint32_t got_h = 0U;
                if (QNO::Rail::call(FN_GET_TX_BLOB_HASH, b, got_h, 1000U) && got_h == exp_hashes[b]) {
                    matched = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(25));
            }
            if (!matched) ok = false;
        }

        g_storm_rail_ok.store(ok ? 1U : 0U, std::memory_order_relaxed);
        g_storm_hwm[0].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_storm_done.post();
        vTaskDelete(nullptr);
    }

    //Task B: Concurrent LPUART1 Bridge hammering right alongside 12 MHz SPI3 Rail
    void stormBridgeTask(void*) {
        bool ok = true;
        for (uint32_t i = 0U; i < 20U && ok; ++i) {
            uint32_t got = 0U;
            if (!QNO::Bridge::callWithTimeout("peer/echo_u32", 2000U, got, 50000U + i) || got != (50000U + i)) {
                ok = false;
                break;
            }
            if ((i & 3U) == 0U) {
                float m = 0.0f;
                if (!QNO::Bridge::callWithTimeout("peer/math", 2000U, m, static_cast<int64_t>(i), 10U, 2.5f, true) ||
                    std::fabs(m - (static_cast<float>(i) + 25.0f)) > 0.01f) {
                    ok = false;
                }
            }
        }
        g_storm_bridge_ok.store(ok ? 1U : 0U, std::memory_order_relaxed);
        g_storm_hwm[1].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_storm_done.post();
        vTaskDelete(nullptr);
    }

    //Task C: Continuous 100 Hz 8x13 LED Matrix BAM + TIM8 RGB fade + GPIOF upper-pin watchdog
    void stormLedDspTask(void*) {
        const uint32_t upper_before = GPIOF->MODER & ~0x003FFFFFU;
        bool ok = true;
        uint32_t frame = 0U;
        while (g_storm_active.load(std::memory_order_relaxed)) {
            for (uint8_t r = 0U; r < QNO::LED::LED_MATRIX_ROWS; ++r) {
                for (uint8_t c = 0U; c < QNO::LED::LED_MATRIX_COLS; ++c) {
                    const uint32_t v = ((frame * 11U + r * 31U + c * 19U) ^ (frame >> 1U)) & 0xFFU;
                    g_storm_mat[r][c] = static_cast<uint8_t>(v);
                }
            }
            QNO::LED::matrixUpdate(g_storm_mat);
            QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED4, {
                .R = static_cast<uint8_t>((frame * 5U) & 0xFFU),
                .G = static_cast<uint8_t>((frame * 9U + 85U) & 0xFFU),
                .B = static_cast<uint8_t>((frame * 13U + 170U) & 0xFFU)
            });
            if ((GPIOF->MODER & ~0x003FFFFFU) != upper_before) ok = false;
            ++frame;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (frame < 10U) ok = false;
        g_storm_led_ok.store(ok ? 1U : 0U, std::memory_order_relaxed);
        g_storm_hwm[2].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_storm_done.post();
        vTaskDelete(nullptr);
    }

    //Task D: 50,000 TIM2 micros() monotonicity + LSE RTC validity checks under full IRQ load
    void stormTimeTask(void*) {
        bool ok = true;
        uint64_t prev_us = QNO::Time::micros();
        for (uint32_t i = 0U; i < 50000U; ++i) {
            const uint64_t now_us = QNO::Time::micros();
            if (now_us < prev_us) {
                ok = false;
                break;
            }
            prev_us = now_us;
            if ((i & 4095U) == 0U) {
                const auto dt = QNO::Time::getRTC();
                if (dt.month < 1U || dt.month > 12U || dt.day < 1U || dt.day > 31U || dt.second > 59U) {
                    ok = false;
                }
                taskYIELD();
            }
        }
        g_storm_time_ok.store(ok ? 1U : 0U, std::memory_order_relaxed);
        g_storm_hwm[3].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_storm_done.post();
        vTaskDelete(nullptr);
    }

    //Task E: Services incoming MPU -> MCU Data transmit(), streaming 1 KB blobs, and DEFERRED RPC dispatch()
    void stormMpuResponderTask(void*) {
        bool ok = g_ep_chaos.open(PID_CHAOS) && g_ep_blob_rx.open(PID_BLOB_RX);

        uint32_t cur_blob_hash = 0x811C9DC5U;
        size_t cur_blob_bytes = 0U;

        while (!g_storm_echo_stop.load(std::memory_order_relaxed)) {
            //1. Pump DEFERRED RPC calls (MCU_FN_CHAOS_DEF)
            QNO::Rail::dispatchAll();

            //2. Answer incoming Data Plane transmit() packets on PID_CHAOS
            ChaosPacket req{};
            QNO::Rail::RxMeta meta{};
            while (g_ep_chaos.poll(req, &meta)) {
                if ((req.seq ^ req.seed) == req.checksum) {
                    const ChaosPacket rep{
                        .seq = req.seq,
                        .seed = req.seed,
                        .checksum = (req.seed ^ 0xDEAD1337U) + req.seq * 17U
                    };
                    if (g_ep_chaos.respond(meta.seq, rep)) {
                        g_chaos_data_hits.fetch_add(1U, std::memory_order_relaxed);
                    }
                }
            }

            //3. Stream-reassemble incoming 1,024 B (5-chunk!) blobs on PID_BLOB_RX without giant RAM buffers
            size_t clen = 0U;
            QNO::Rail::RxMeta bmeta{};
            while (g_ep_blob_rx.poll(std::span<uint8_t>(g_storm_rx_chunk, sizeof(g_storm_rx_chunk)), clen, &bmeta)) {
                if ((bmeta.flags & QNO::Rail::FLAG_FIRST) != 0U) {
                    cur_blob_hash = 0x811C9DC5U;
                    cur_blob_bytes = 0U;
                }
                cur_blob_hash = fnv1aUpdate(cur_blob_hash, std::span<const uint8_t>(g_storm_rx_chunk, clen));
                cur_blob_bytes += clen;
                if ((bmeta.flags & QNO::Rail::FLAG_LAST) != 0U && cur_blob_bytes == 1024U) {
                    const uint32_t idx = g_rx_blob_count.fetch_add(1U, std::memory_order_relaxed);
                    if (idx < 4U) {
                        g_rx_blob_hashes[idx].store(cur_blob_hash, std::memory_order_release);
                    }
                    cur_blob_bytes = 0U;
                }
            }

            vTaskDelay(pdMS_TO_TICKS(1));
        }

        g_ep_chaos.close();
        g_ep_blob_rx.close();
        g_storm_echo_ok.store(ok ? 1U : 0U, std::memory_order_relaxed);
        g_storm_hwm[4].store(QNO::Sys::getCurrentTaskStackHighWaterMark(), std::memory_order_relaxed);
        g_storm_done.post();
        vTaskDelete(nullptr);
    }
}

namespace HwTest {
    void runConcurrencyStressTests() {
        section("CONCURRENCY & CROSS-BUS STRESS (Pipeline + Figure-8 Relay + 9-Context Concurrent Load)");

        // ---- Stage 1: 4-Task Ordered Lock-Hierarchy + 2-Stage FNV-1a/CRC-16 Pipeline ----
        {
            g_q_a.init();
            g_q_b.init();
            for (auto& m : g_hier_m) m.init();
            g_hier_state[0] = g_hier_state[1] = g_hier_state[2] = 0U;
            g_pipe_done.init(4U, 0U);
            g_pipe_errors.store(0U, std::memory_order_relaxed);
            g_pipe_final_hash.store(0U, std::memory_order_relaxed);

            const uint64_t t0 = QNO::Time::micros();
            xTaskCreateStatic(pipeProducerTask, "p_prod0", PIPE_STACK, reinterpret_cast<void*>(0U), MAIN_PRIORITY, g_pipe_stack[0], &g_pipe_tcb[0]);
            xTaskCreateStatic(pipeProducerTask, "p_prod1", PIPE_STACK, reinterpret_cast<void*>(1U), MAIN_PRIORITY, g_pipe_stack[1], &g_pipe_tcb[1]);
            xTaskCreateStatic(pipeTransformerTask, "p_xform", PIPE_STACK, nullptr, MAIN_PRIORITY, g_pipe_stack[2], &g_pipe_tcb[2]);
            xTaskCreateStatic(pipeVerifierTask, "p_verif", PIPE_STACK, nullptr, MAIN_PRIORITY, g_pipe_stack[3], &g_pipe_tcb[3]);

            bool joined = true;
            for (int i = 0; i < 4; ++i) {
                if (!g_pipe_done.wait(4000)) joined = false;
            }
            const uint64_t dt_us = QNO::Time::micros() - t0;
            const bool hier_ok = (g_hier_state[2] == g_hier_state[0] + g_hier_state[1]) && (g_hier_state[0] > 0U);
            std::printf("  Stage 1: 1,500-item 4-task FNV-1a/CRC-16 pipeline took %lu ms (xor=0x%08lX)\r\n",
                        static_cast<unsigned long>(dt_us / 1000ULL),
                        static_cast<unsigned long>(g_pipe_final_hash.load()));
            check(joined && g_pipe_errors.load() == 0U && hier_ok,
                  "Stage 1: 4-task lock-hierarchy + 2-stage bounded pipeline passed (0 errors)");
        }

        // ---- Stage 2: Figure-8 Cross-Bus Relay (LPUART1 Bridge <-> Linux <-> 12 MHz SPI3 Rail) ----
        {
            const bool b_ok = QNO::Bridge::provide("mcu/fig8_bridge", mcuFig8Bridge);
            const bool r_ok = QNO::Rail::bind(MCU_FN_FIG8_RAIL, mcuFig8Rail);

            uint32_t fwd_pass = 0U;
            uint32_t rev_pass = 0U;
            const uint64_t t0 = QNO::Time::micros();
            for (uint32_t i = 0U; i < 5U; ++i) {
                const uint32_t seed = 100U + i;
                const uint32_t val = 0x10203040U + i * 0x11111U;

                //Forward Figure-8: STM32 -> LPUART1 Bridge -> bridge_peer -> SPI3 Rail -> STM32 -> Bridge
                uint32_t got_fwd = 0U;
                const uint32_t x_fwd = ((val ^ 0xA5A55A5AU) + seed * 37U);
                const uint32_t exp_fwd = (x_fwd ^ 0x12345678U) + seed;
                if (QNO::Bridge::callWithTimeout("peer/fig8_to_rail", 2500U, got_fwd, seed, val) && got_fwd == exp_fwd) {
                    ++fwd_pass;
                }

                //Reverse Figure-8: STM32 -> SPI3 Rail -> rail_peer -> LPUART1 Bridge -> STM32 -> Rail
                uint32_t got_rev = 0U;
                const uint32_t x_rev = ((val ^ 0x5A5AA5A5U) + seed * 53U);
                const uint32_t exp_rev = (x_rev ^ 0x87654321U) + seed;
                if (QNO::Rail::call(FN_FIG8_TO_BRIDGE, Fig8Packet{ .seed = seed, .value = val }, got_rev, 2500U) && got_rev == exp_rev) {
                    ++rev_pass;
                }
            }
            const uint64_t dt_ms = (QNO::Time::micros() - t0) / 1000ULL;
            std::printf("  Stage 2: Figure-8 Cross-Bus Relay (LPUART1<->SPI3): fwd=%lu/5, rev=%lu/5 (%lu ms)\r\n",
                        static_cast<unsigned long>(fwd_pass), static_cast<unsigned long>(rev_pass),
                        static_cast<unsigned long>(dt_ms));
            check(b_ok && r_ok && fwd_pass == 5U, "Stage 2: Forward Figure-8 (STM32->Bridge->Linux->Rail->STM32) 5/5");
            check(b_ok && r_ok && rev_pass == 5U, "Stage 2: Reverse Figure-8 (STM32->Rail->Linux->Bridge->STM32) 5/5");

            QNO::Bridge::unprovide("mcu/fig8_bridge");
            QNO::Rail::unbind(MCU_FN_FIG8_RAIL);
        }

        // ---- Stage 3: 9-Context Concurrent Full-System Load Test ----
        {
            const auto heap_before = QNO::Sys::getHeapStats();
            QNO::Rail::resetStats();

            for (auto& h : g_rx_blob_hashes) h.store(0U, std::memory_order_relaxed);
            g_rx_blob_count.store(0U, std::memory_order_relaxed);
            g_chaos_rpc_hits.store(0U, std::memory_order_relaxed);
            g_chaos_def_hits.store(0U, std::memory_order_relaxed);
            g_chaos_data_hits.store(0U, std::memory_order_relaxed);
            g_storm_rail_ok.store(0U, std::memory_order_relaxed);
            g_storm_bridge_ok.store(0U, std::memory_order_relaxed);
            g_storm_led_ok.store(0U, std::memory_order_relaxed);
            g_storm_time_ok.store(0U, std::memory_order_relaxed);
            g_storm_echo_ok.store(0U, std::memory_order_relaxed);

            QNO::Rail::bind(MCU_FN_CHAOS_HASH, mcuChaosHash, QNO::Rail::DispatchMode::IMMEDIATE);
            QNO::Rail::bind(MCU_FN_CHAOS_DEF, mcuChaosDeferred, QNO::Rail::DispatchMode::DEFERRED);
            QNO::Rail::bind(MCU_FN_GET_RX_BLOB_HASH, mcuGetRxBlobHash, QNO::Rail::DispatchMode::IMMEDIATE);

            g_storm_done.init(5U, 0U);
            g_storm_active.store(true, std::memory_order_relaxed);
            g_storm_echo_stop.store(false, std::memory_order_relaxed);

            const uint64_t t0 = QNO::Time::millis();

            //Start STM32 responder task first, then trigger 3-thread Linux load, then start remaining 4 STM32 worker tasks
            xTaskCreateStatic(stormMpuResponderTask, "st_echo", STORM_STACK_BIG, nullptr, MAIN_PRIORITY, g_storm_s4, &g_storm_tcb[4]);
            vTaskDelay(pdMS_TO_TICKS(10));

            uint8_t storm_started = 0U;
            const bool linux_launched = QNO::Rail::call(FN_START_STORM, storm_started, 1500U) && storm_started == 1U;

            xTaskCreateStatic(stormRailTask, "st_rail", STORM_STACK_BIG, nullptr, MAIN_PRIORITY, g_storm_s0, &g_storm_tcb[0]);
            xTaskCreateStatic(stormBridgeTask, "st_brdg", STORM_STACK_BIG, nullptr, MAIN_PRIORITY, g_storm_s1, &g_storm_tcb[1]);
            xTaskCreateStatic(stormLedDspTask, "st_led", STORM_STACK_MED, nullptr, MAIN_PRIORITY, g_storm_s2, &g_storm_tcb[2]);
            xTaskCreateStatic(stormTimeTask, "st_time", STORM_STACK_MED, nullptr, MAIN_PRIORITY, g_storm_s3, &g_storm_tcb[3]);

            //While all 5 worker tasks + 3 Linux threads run concurrently, main_task runs heap fragmentation stress
            bool heap_frag_ok = true;
            for (int round = 0; round < 30; ++round) {
                void* p1 = pvPortMalloc(64U);
                void* p2 = pvPortMalloc(192U);
                void* p3 = pvPortMalloc(128U);
                if (!p1 || !p2 || !p3) {
                    heap_frag_ok = false;
                } else {
                    std::memset(p1, 0xAA, 64U);
                    std::memset(p2, 0x55, 192U);
                    std::memset(p3, 0xCC, 128U);
                }
                vPortFree(p2); //free middle block first to force heap_4 coalescing!
                void* p4 = pvPortMalloc(160U);
                if (!p4) heap_frag_ok = false;
                vPortFree(p1);
                vPortFree(p3);
                vPortFree(p4);
                vTaskDelay(pdMS_TO_TICKS(8));
            }

            //Wait for Rail, Bridge, and Time storm tasks (3 tasks) to finish
            //Note: LED task stops once g_storm_active=false; Echo task stops after Linux storm completes
            StormResult linux_res{};
            const bool linux_done = linux_launched && QNO::Rail::call(FN_GET_STORM_RESULT, linux_res, 10000U);

            //Signal LED and Echo tasks to wrap up cleanly
            g_storm_active.store(false, std::memory_order_relaxed);
            g_storm_echo_stop.store(true, std::memory_order_relaxed);

            bool all_joined = true;
            for (int i = 0; i < 5; ++i) {
                if (!g_storm_done.wait(8000)) all_joined = false;
            }
            const uint64_t storm_ms = QNO::Time::millis() - t0;

            QNO::Rail::unbind(MCU_FN_CHAOS_HASH);
            QNO::Rail::unbind(MCU_FN_CHAOS_DEF);
            QNO::Rail::unbind(MCU_FN_GET_RX_BLOB_HASH);

            const auto heap_after = QNO::Sys::getHeapStats();
            const auto st = QNO::Rail::getStats();

            size_t min_hwm = 99999U;
            for (int i = 0; i < 5; ++i) {
                const size_t h = g_storm_hwm[i].load();
                if (h < min_hwm) min_hwm = h;
            }

            std::printf("  Stage 3 Concurrent Load (%lu ms): STM32 rpc=%lu def=%lu data=%lu rx_1KB=%lu | Linux mask=0x%lX (%lu/60, %lu/20, %lu/4)\r\n",
                        static_cast<unsigned long>(storm_ms),
                        static_cast<unsigned long>(g_chaos_rpc_hits.load()),
                        static_cast<unsigned long>(g_chaos_def_hits.load()),
                        static_cast<unsigned long>(g_chaos_data_hits.load()),
                        static_cast<unsigned long>(g_rx_blob_count.load()),
                        static_cast<unsigned long>(linux_res.ok_mask),
                        static_cast<unsigned long>(linux_res.rpc_done),
                        static_cast<unsigned long>(linux_res.data_done),
                        static_cast<unsigned long>(linux_res.blobs_done));
            std::printf("  Stage 3 SPI3 Stats: tx=%lu rx=%lu crc_err=%lu len_err=%lu spi_err=%lu | Min Task HWM=%u B\r\n",
                        static_cast<unsigned long>(st.tx_frames), static_cast<unsigned long>(st.rx_frames),
                        static_cast<unsigned long>(st.crc_errors), static_cast<unsigned long>(st.length_errors),
                        static_cast<unsigned long>(st.spi_errors), static_cast<unsigned>(min_hwm));

            check(all_joined, "Stage 3: All 5 concurrent FreeRTOS worker tasks completed without deadlock");
            check(g_storm_rail_ok.load() == 1U, "Stage 3: Task A (3x 1 KB blobs + 40 async/collect SPI3 RPCs) passed");
            check(g_storm_bridge_ok.load() == 1U, "Stage 3: Task B (20 concurrent LPUART1 Bridge RPCs during SPI3 load) passed");
            check(g_storm_led_ok.load() == 1U, "Stage 3: Task C (100 Hz 2D LED Matrix BAM + GPIOF upper-pin guard) passed");
            check(g_storm_time_ok.load() == 1U, "Stage 3: Task D (50,000 TIM2 monotonic reads + LSE RTC checks under IRQ load) passed");
            check(g_storm_echo_ok.load() == 1U && g_rx_blob_count.load() == 4U,
                  "Stage 3: Task E (streaming 4x 1 KB MPU->MCU blobs + Data respond + DEFERRED dispatch) passed");
            check(linux_done && linux_res.ok_mask == 0x7U,
                  "Stage 3: 3 concurrent Linux worker threads verified 60/60 RPCs + 20/20 Data + 4/4 1 KB blobs");
            check(heap_frag_ok && heap_after.free_bytes == heap_before.free_bytes,
                  "Stage 3: Live heap_4 fragmentation stress completed with 0 B leaked");
            check(st.crc_errors == 0U && st.length_errors == 0U && st.spi_errors == 0U,
                  "Stage 3: Zero CRC, length, or SPI3 DMA hardware errors under 9-context concurrent load");
            check(min_hwm >= 200U, "Stage 3: Every worker task maintained >= 200 B free stack headroom");
        }
    }
}

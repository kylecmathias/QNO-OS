#include "hw_test.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string_view>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_bridge.hpp"
#include "qno_config.hpp"
#include "qno_lock.hpp"
#include "qno_msgpack.hpp"
#include "qno_signal.hpp"
#include "qno_time.hpp"

namespace {
    // ---- MCU-side RPC handlers invoked live from the Linux MPU peer ----
    int mcuAdd(int a, int b) {
        return a + b;
    }

    uint32_t mcuReadAdcA2() {
        return QNO::Signal::analogIn(QNO::Pins::A2);
    }

    int mcuCallbackPrint(int v) {
        // Proves printf() -> mon/write inside a Bridge::provide() callback never deadlocks
        std::printf("    [MCU RPC CB] mcu/cb_print(%d) running on qno_bridge task\r\n", v);
        return v * 2;
    }

    bool mcuRawStats(QNO::MsgPack::Reader& args, QNO::MsgPack::Writer& result, void*) {
        uint32_t argc = 0;
        int64_t val = 0;
        if (!args.readArrayHeader(argc) || argc != 1U || !args.readInt(val)) {
            return false;
        }
        return result.writeArrayHeader(2U) &&
               result.writeInt(val * 10) &&
               result.writeBool(val > 0);
    }

    std::atomic<uint32_t> g_mcu_notify_count{0U};
    std::atomic<int32_t> g_mcu_notify_sum{0};

    void mcuNotifyHit(int v) {
        g_mcu_notify_count.fetch_add(1U, std::memory_order_relaxed);
        g_mcu_notify_sum.fetch_add(v, std::memory_order_relaxed);
    }

    // ---- Multi-task concurrent Bridge::call() stress workers ----
    inline constexpr size_t BRIDGE_WORKER_STACK = 2048U / sizeof(StackType_t);
    StaticTask_t g_bw_tcb[2]{};
    StackType_t g_bw_stack[2][BRIDGE_WORKER_STACK]{};
    QNO::Semaphore g_bw_done{};
    std::atomic<uint32_t> g_bw_ok{0U};

    struct BridgeWorkerArg {
        uint32_t base;
        uint32_t count;
    };
    BridgeWorkerArg g_bw_args[2]{};

    void bridgeConcurrentWorker(void* pv) {
        const auto* arg = static_cast<const BridgeWorkerArg*>(pv);
        bool all_ok = true;
        for (uint32_t i = 0U; i < arg->count; ++i) {
            const uint32_t sent = arg->base + i;
            uint32_t got = 0U;
            if (!QNO::Bridge::callWithTimeout("peer/echo_u32", 1500U, got, sent) || got != sent) {
                all_ok = false;
                break;
            }
        }
        if (all_ok) {
            g_bw_ok.fetch_add(1U, std::memory_order_relaxed);
        }
        g_bw_done.post();
        vTaskDelete(nullptr);
    }
}

namespace HwTest {
    void runBridgeTests() {
        section("QNO::Bridge (Live LPUART1 <-> arduino-router <-> Linux MPU Full-Duplex RPC)");

        // Ensure Bridge is initialized (no-op if QNO_STDIO_BRIDGE_MONITOR already initialized it)
        QNO::Bridge::init();

        // ---- Phase A: Real arduino-router built-in verification ----
        check(QNO::Bridge::isReady(), "Bridge synced with arduino-router via $/reset");

#if defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR
        check(QNO::Bridge::isMonitorConnected(), "arduino-router reports active monitor client (mon/connected)");
#endif

        // Query arduino-router's built-in $/version
        {
            const uint8_t empty_args[1] = { 0x90U };
            uint8_t ver_reply[64]{};
            size_t ver_len = 0U;
            bool ver_ok = QNO::Bridge::callRaw("$/version", empty_args, ver_reply, ver_len, 1000U);
            std::string_view ver_str{};
            if (ver_ok) {
                QNO::MsgPack::Reader r(std::span<const uint8_t>(ver_reply, ver_len));
                ver_ok = r.readString(ver_str) && !ver_str.empty();
            }
            if (ver_ok) {
                std::printf("  arduino-router $/version = %.*s\r\n",
                            static_cast<int>(ver_str.size()), ver_str.data());
            }
            check(ver_ok, "Queried real arduino-router $/version over LPUART1");
        }

        // Calling a non-existent method cleanly returns false without stalling
        {
            int dummy = 0;
            check(!QNO::Bridge::callWithTimeout("qno/nonexistent_method", 500U, dummy),
                  "Unknown RPC method returns clean error without hanging");
        }

        // ---- Phase B: Wait briefly for Linux peer (bridge_peer.py) ----
        int ping_reply = 0;
        bool peer_online = false;
        uint64_t ping_rtt_us = 0U;
        for (int attempt = 0; attempt < 15; ++attempt) {
            const uint64_t t0 = QNO::Time::micros();
            if (QNO::Bridge::callWithTimeout("peer/ping", 300U, ping_reply) && ping_reply == 1337) {
                ping_rtt_us = QNO::Time::micros() - t0;
                peer_online = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        if (!peer_online) {
            std::printf("  [INFO] Linux bridge_peer.py not attached; skipping Phase B peer RPC torture\r\n");
            return;
        }

        std::printf("  Linux peer/ping = %d (RTT = %lu us)\r\n",
                    ping_reply, static_cast<unsigned long>(ping_rtt_us));
        check(peer_online, "MCU -> Linux MPU peer/ping round-trip succeeded");

        // 1. Multi-type RPC: (int64, uint32, float, bool) -> Python float64 -> MCU float32
        {
            float math_res = 0.0f;
            const bool ok = QNO::Bridge::call("peer/math", math_res,
                                              static_cast<int64_t>(-42), 100U, 2.5f, true);
            const bool exact = ok && (std::fabs(math_res - 208.0f) < 0.01f);
            const int scaled = static_cast<int>(math_res * 100.0f + (math_res >= 0.0f ? 0.5f : -0.5f));
            std::printf("  MCU -> MPU peer/math(-42, 100, 2.5, true) = %d.%02d\r\n",
                        scaled / 100, (scaled < 0 ? -scaled : scaled) % 100);
            check(exact, "Multi-type MCU -> MPU RPC + Python float64->float32 coercion");
        }

        // 2. String round-trip via callRaw (peer/reverse)
        {
            uint8_t arg_buf[64]{};
            QNO::MsgPack::Writer w(arg_buf);
            const bool packed = w.writeArrayHeader(1U) && w.writeString("QNO-OS-STM32U585") && w.ok();
            uint8_t rep_buf[64]{};
            size_t rep_len = 0U;
            bool ok = packed && QNO::Bridge::callRaw("peer/reverse", w.written(), rep_buf, rep_len, 1000U);
            std::string_view rev{};
            if (ok) {
                QNO::MsgPack::Reader r(std::span<const uint8_t>(rep_buf, rep_len));
                ok = r.readString(rev) && (rev == "585U23MTS-SO-ONQ");
            }
            check(ok, "callRaw() string round-trip (peer/reverse == '585U23MTS-SO-ONQ')");
        }

        // 3. Remote exception / RPC error propagation
        {
            int fail_out = 0;
            check(!QNO::Bridge::call("peer/fail", fail_out),
                  "Remote Python exception returns clean false without leaking pending slot");
        }

        // 4. Fire-and-forget 25-packet notify() burst with checksum verification
        {
            bool reset_ok = false;
            QNO::Bridge::call("peer/notify_reset", reset_ok);
            bool all_sent = true;
            for (int i = 0; i < 25; ++i) {
                if (!QNO::Bridge::notify("peer/notify_sink", i)) {
                    all_sent = false;
                }
            }
            // Give router + peer a brief beat to drain the queued notifications before querying stats
            vTaskDelay(pdMS_TO_TICKS(60));

            const uint8_t empty_args[1] = { 0x90U };
            uint8_t stat_buf[32]{};
            size_t stat_len = 0U;
            int64_t rx_count = -1, rx_sum = -1;
            bool stats_ok = QNO::Bridge::callRaw("peer/get_notify_stats", empty_args, stat_buf, stat_len, 1000U);
            if (stats_ok) {
                QNO::MsgPack::Reader r(std::span<const uint8_t>(stat_buf, stat_len));
                uint32_t n = 0;
                stats_ok = r.readArrayHeader(n) && n == 2U && r.readInt(rx_count) && r.readInt(rx_sum);
            }
            std::printf("  MCU -> MPU 25x notify() burst: received=%ld, sum=%ld (expected 25, 300)\r\n",
                        static_cast<long>(rx_count), static_cast<long>(rx_sum));
            check(all_sent && stats_ok && rx_count == 25 && rx_sum == 300,
                  "25-packet fire-and-forget MCU -> MPU notify() burst arrived intact (0 drops)");
        }

        // 5. 50-call sustained synchronous throughput benchmark
        {
            const uint64_t t0 = QNO::Time::micros();
            bool all_ok = true;
            for (uint32_t i = 0U; i < 50U; ++i) {
                uint32_t got = 0U;
                if (!QNO::Bridge::call("peer/echo_u32", got, i + 1000U) || got != (i + 1000U)) {
                    all_ok = false;
                    break;
                }
            }
            const uint64_t elapsed_us = QNO::Time::micros() - t0;
            std::printf("  50x sync RPCs took %lu ms (avg %lu us/call)\r\n",
                        static_cast<unsigned long>(elapsed_us / 1000ULL),
                        static_cast<unsigned long>(elapsed_us / 50ULL));
            check(all_ok, "50 consecutive synchronous MCU -> MPU RPC round-trips verified");
        }

        // 6. Multi-task FreeRTOS concurrent Bridge::call() contention (2 tasks x 20 calls = 40 calls)
        {
            g_bw_done.init(2U, 0U);
            g_bw_ok.store(0U, std::memory_order_relaxed);
            g_bw_args[0] = { .base = 10000U, .count = 20U };
            g_bw_args[1] = { .base = 20000U, .count = 20U };

            TaskHandle_t h0 = xTaskCreateStatic(
                bridgeConcurrentWorker, "br_w0", BRIDGE_WORKER_STACK,
                &g_bw_args[0], MAIN_PRIORITY, g_bw_stack[0], &g_bw_tcb[0]);
            TaskHandle_t h1 = xTaskCreateStatic(
                bridgeConcurrentWorker, "br_w1", BRIDGE_WORKER_STACK,
                &g_bw_args[1], MAIN_PRIORITY, g_bw_stack[1], &g_bw_tcb[1]);

            const bool w0_done = (h0 != nullptr) && g_bw_done.wait(4000);
            const bool w1_done = (h1 != nullptr) && g_bw_done.wait(4000);
            check(w0_done && w1_done && g_bw_ok.load(std::memory_order_relaxed) == 2U,
                  "2 concurrent FreeRTOS tasks completed 40 interleaved RPCs without cross-talk");
        }

        // 7. Full-duplex re-entrant MPU -> MCU RPC suite (Linux calls back into STM32!)
        {
            g_mcu_notify_count.store(0U, std::memory_order_relaxed);
            g_mcu_notify_sum.store(0, std::memory_order_relaxed);

            const bool reg_ok =
                QNO::Bridge::provide("mcu/add", mcuAdd) &&
                QNO::Bridge::provide("mcu/fma", [](float a, float b, float c) -> float {
                    return a * b + c;
                }) &&
                QNO::Bridge::provide("mcu/str_len", [](std::string_view s) -> uint32_t {
                    return static_cast<uint32_t>(s.size());
                }) &&
                QNO::Bridge::provide("mcu/adc_a2", mcuReadAdcA2) &&
                QNO::Bridge::provide("mcu/cb_print", mcuCallbackPrint) &&
                QNO::Bridge::provideRaw("mcu/raw_stats", mcuRawStats) &&
                QNO::Bridge::provide("mcu/notify_hit", mcuNotifyHit);
            check(reg_ok, "Registered 7 MCU RPC methods with arduino-router ($/register)");

            uint32_t mask = 0U;
            const bool driven = QNO::Bridge::callWithTimeout("peer/drive_mcu_tests", 8000U, mask);
            // Allow any trailing MPU -> MCU notifications to finish landing
            vTaskDelay(pdMS_TO_TICKS(50));

            std::printf("  Full-duplex MPU -> MCU test bitmask = 0x%03lX (expected 0x3FF)\r\n",
                        static_cast<unsigned long>(mask));

            check(driven && (mask & (1U << 0)) != 0U, "MPU -> MCU free function call (mcu/add(19, 23) == 42)");
            check(driven && (mask & (1U << 1)) != 0U, "MPU -> MCU captureless lambda 3x float64->float32 (mcu/fma)");
            check(driven && (mask & (1U << 2)) != 0U, "MPU -> MCU string_view argument (mcu/str_len == 13)");
            check(driven && (mask & (1U << 3)) != 0U, "MPU -> MCU live STM32 14-bit ADC1 read via RPC (mcu/adc_a2)");
            check(driven && (mask & (1U << 4)) != 0U, "MPU -> MCU printf() inside RPC callback (zero deadlock!)");
            check(driven && (mask & (1U << 5)) != 0U, "MPU -> MCU provideRaw() returning MsgPack array [100, true]");
            check(driven && (mask & (1U << 6)) != 0U, "MPU -> MCU unknown method cleanly returned RPC error");
            check(driven && (mask & (1U << 7)) != 0U, "MPU -> MCU wrong arg count cleanly returned handler error");
            check(driven && (mask & (1U << 9)) != 0U, "MPU -> MCU 25-call rapid stress loop verified");

            const uint32_t n_cnt = g_mcu_notify_count.load(std::memory_order_relaxed);
            const int32_t n_sum = g_mcu_notify_sum.load(std::memory_order_relaxed);
            std::printf("  MPU -> MCU 20x notify burst: received=%lu, sum=%ld (expected 20, 190)\r\n",
                        static_cast<unsigned long>(n_cnt), static_cast<long>(n_sum));
            check(driven && (mask & (1U << 8)) != 0U && n_cnt == 20U && n_sum == 190,
                  "MPU -> MCU 20-packet notification burst received intact (0 drops)");

            const bool unreg_ok =
                QNO::Bridge::unprovide("mcu/add") &&
                QNO::Bridge::unprovide("mcu/fma") &&
                QNO::Bridge::unprovide("mcu/str_len") &&
                QNO::Bridge::unprovide("mcu/adc_a2") &&
                QNO::Bridge::unprovide("mcu/cb_print") &&
                QNO::Bridge::unprovide("mcu/raw_stats") &&
                QNO::Bridge::unprovide("mcu/notify_hit");
            check(unreg_ok, "Unregistered all 7 MCU RPC methods cleanly ($/unregister)");
        }
    }
}

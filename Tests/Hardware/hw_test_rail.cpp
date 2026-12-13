#include "hw_test.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_lock.hpp"
#include "qno_rail.hpp"
#include "qno_signal.hpp"
#include "qno_time.hpp"

namespace {
    RAILDATA MotorCmd {
        float rpm;
        uint16_t torque;
        uint8_t mode;
    };

    RAILDATA MotorStatus {
        int32_t ticks;
        uint8_t ok;
    };

    RAILDATA MathArgs {
        int32_t a;
        uint32_t b;
        float scale;
    };

    RAILDATA AddPair {
        int32_t a;
        int32_t b;
    };

    RAILDATA FmaArgs {
        float a;
        float b;
        float c;
    };

    RAILDATA TriggerStats {
        uint32_t count;
        int32_t total;
    };

    inline constexpr uint16_t PID_DATA = 10U;
    inline constexpr uint16_t PID_REQ = 12U;

    inline constexpr uint16_t FN_PING = 1U;
    inline constexpr uint16_t FN_MATH = 2U;
    inline constexpr uint16_t FN_ECHO_U32 = 3U;
    inline constexpr uint16_t FN_FAIL = 4U;
    inline constexpr uint16_t FN_TRIG_RESET = 5U;
    inline constexpr uint16_t FN_TRIG_HIT = 6U;
    inline constexpr uint16_t FN_TRIG_STATS = 7U;
    inline constexpr uint16_t FN_DRIVE_MCU = 8U;

    inline constexpr uint16_t MCU_FN_ADD = 10U;
    inline constexpr uint16_t MCU_FN_FMA = 11U;
    inline constexpr uint16_t MCU_FN_ADC_A2 = 12U;
    inline constexpr uint16_t MCU_FN_DEFERRED = 13U;
    inline constexpr uint16_t MCU_FN_TRIG_HIT = 14U;

    int32_t mcuAdd(const AddPair& p) { return p.a + p.b; }
    uint32_t mcuAdcA2() { return QNO::Signal::analogIn(QNO::Pins::A2); }

    std::atomic<uint32_t> g_deferred_runs{0U};
    int32_t mcuDeferredMul7(int32_t v) {
        g_deferred_runs.fetch_add(1U, std::memory_order_relaxed);
        return v * 7;
    }

    std::atomic<uint32_t> g_trig_count{0U};
    std::atomic<int32_t> g_trig_sum{0};
    void mcuTrigHit(int32_t v) {
        g_trig_count.fetch_add(1U, std::memory_order_relaxed);
        g_trig_sum.fetch_add(v, std::memory_order_relaxed);
    }

    //helper task that pumps QNO::Rail::dispatchAll() while Linux invokes MCU_FN_DEFERRED
    inline constexpr size_t DISPATCH_STACK = 1024U / sizeof(StackType_t);
    StaticTask_t g_disp_tcb{};
    StackType_t g_disp_stack[DISPATCH_STACK]{};
    std::atomic<bool> g_disp_run{false};
    QNO::Semaphore g_disp_done{};

    void deferredDispatchTask(void*) {
        while (g_disp_run.load(std::memory_order_relaxed)) {
            QNO::Rail::dispatchAll();
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        g_disp_done.post();
        vTaskDelete(nullptr);
    }

    //static buffers so we keep main task stack lean
    uint8_t g_big_tx[600]{};
    uint8_t g_big_rx[512]{};
}

namespace HwTest {
    void runRailTests() {
        section("QNO::Rail (Live 12 MHz SPI3 GPDMA1 <-> qno-raild <-> Python qno_rail)");

        QNO::Rail::init();
        QNO::Rail::resetStats();

        //Wait briefly for qno-raild + rail_peer.py to answer FN_PING over SPI3
        uint32_t ping_val = 0U;
        bool peer_online = false;
        uint64_t ping_rtt_us = 0U;
        for (int attempt = 0; attempt < 20; ++attempt) {
            const uint64_t t0 = QNO::Time::micros();
            if (QNO::Rail::call(FN_PING, ping_val, 250U) && ping_val == 0x524CU) {
                ping_rtt_us = QNO::Time::micros() - t0;
                peer_online = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }

        if (!peer_online) {
            const auto st = QNO::Rail::getStats();
            std::printf("  [INFO] Rail peer offline (tx=%lu rx=%lu crc_err=%lu spi_err=%lu); skipping Rail tests\r\n",
                        static_cast<unsigned long>(st.tx_frames), static_cast<unsigned long>(st.rx_frames),
                        static_cast<unsigned long>(st.crc_errors), static_cast<unsigned long>(st.spi_errors));
            return;
        }

        std::printf("  Linux Rail FN_PING = 0x%04lX (RTT = %lu us)\r\n",
                    static_cast<unsigned long>(ping_val), static_cast<unsigned long>(ping_rtt_us));
        check(peer_online, "MCU -> Linux MPU SPI3 Rail FN_PING round-trip succeeded");

        //1. Binary packed struct -> float RPC call
        {
            float res = 0.0f;
            const MathArgs args{ .a = -42, .b = 100U, .scale = 2.5f };
            const bool ok = QNO::Rail::call(FN_MATH, args, res, 500U);
            const bool exact = ok && (std::fabs(res - 145.0f) < 0.01f);
            const int scaled = static_cast<int>(res * 100.0f + (res >= 0.0f ? 0.5f : -0.5f));
            std::printf("  MCU -> MPU Rail FN_MATH((-42+100)*2.5) = %d.%02d\r\n",
                        scaled / 100, (scaled < 0 ? -scaled : scaled) % 100);
            check(exact, "MCU -> MPU binary RAILDATA struct RPC call(FN_MATH) verified");
        }

        //2. Remote exception -> FLAG_ERROR returns false cleanly
        {
            uint32_t dummy = 0U;
            check(!QNO::Rail::call(FN_FAIL, dummy, 500U), "Remote Rail RPC exception cleanly returned FLAG_ERROR");
        }

        //3. Non-blocking callAsync() + collect() with 4 concurrent in-flight RPCs
        {
            QNO::Rail::CallToken toks[4]{};
            for (uint32_t i = 0U; i < 4U; ++i) {
                toks[i] = QNO::Rail::callAsync(FN_ECHO_U32, 500U + i);
            }
            bool all_valid = toks[0].valid() && toks[1].valid() && toks[2].valid() && toks[3].valid();
            uint32_t vals[4]{};
            bool done[4]{};
            const uint64_t t0 = QNO::Time::millis();
            while ((QNO::Time::millis() - t0) < 1000ULL) {
                bool remaining = false;
                for (uint32_t i = 0U; i < 4U; ++i) {
                    if (!done[i]) {
                        if (QNO::Rail::collect(toks[i], vals[i])) {
                            done[i] = true;
                        } else {
                            remaining = true;
                        }
                    }
                }
                if (!remaining) break;
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            const bool async_ok = all_valid && done[0] && done[1] && done[2] && done[3] &&
                                  vals[0] == 500U && vals[1] == 501U && vals[2] == 502U && vals[3] == 503U;
            check(async_ok, "4 concurrent non-blocking callAsync() + collect() RPCs verified");
        }

        //4. 25-packet fire-and-forget MCU -> MPU trigger() burst
        {
            uint8_t rst = 0U;
            QNO::Rail::call(FN_TRIG_RESET, rst, 500U);
            bool sent_ok = true;
            for (int32_t i = 0; i < 25; ++i) {
                //retry briefly if 8-slot TX ring fills during fast burst
                uint32_t retries = 0U;
                while (!QNO::Rail::trigger(FN_TRIG_HIT, i)) {
                    if (++retries > 50U) {
                        sent_ok = false;
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(1));
                }
            }
            vTaskDelay(pdMS_TO_TICKS(30));
            TriggerStats ts{};
            const bool got = QNO::Rail::call(FN_TRIG_STATS, ts, 500U);
            std::printf("  MCU -> MPU 25x Rail trigger() burst: received=%lu, sum=%ld (expected 25, 300)\r\n",
                        static_cast<unsigned long>(ts.count), static_cast<long>(ts.total));
            check(sent_ok && got && ts.count == 25U && ts.total == 300,
                  "25-packet MCU -> MPU fire-and-forget trigger() burst arrived intact");
        }

        //5. 50-call sustained synchronous SPI3 RPC speed benchmark (compare directly vs Bridge!)
        {
            const uint64_t t0 = QNO::Time::micros();
            bool all_ok = true;
            for (uint32_t i = 0U; i < 50U; ++i) {
                uint32_t got = 0U;
                if (!QNO::Rail::call(FN_ECHO_U32, i + 2000U, got, 500U) || got != (i + 2000U)) {
                    all_ok = false;
                    break;
                }
            }
            const uint64_t dt_us = QNO::Time::micros() - t0;
            std::printf("  50x sync Rail SPI3 RPCs took %lu ms (avg %lu us/call!)\r\n",
                        static_cast<unsigned long>(dt_us / 1000ULL),
                        static_cast<unsigned long>(dt_us / 50ULL));
            check(all_ok, "50 consecutive synchronous SPI3 Rail RPC round-trips verified");
        }

        //6. Data Plane: Endpoint struct + string + 600 B multi-chunk blob + blocking transmit()
        QNO::Rail::Endpoint ep_data(PID_DATA);
        QNO::Rail::Endpoint ep_req(PID_REQ);
        check(ep_data.isOpen() && ep_req.isOpen(), "Opened Rail Data Endpoints (PID 10 & PID 12)");

        {
            const MotorCmd cmd{ .rpm = 3600.5f, .torque = 75U, .mode = 3U };
            for (size_t i = 0U; i < sizeof(g_big_tx); ++i) g_big_tx[i] = static_cast<uint8_t>(i & 0xFFU);

            const bool s1 = ep_data.notify(cmd);
            const bool s2 = ep_data.notify("QNO-Rail-SPI3");
            vTaskDelay(pdMS_TO_TICKS(10));
            const bool s3 = ep_data.notify(std::span<const uint8_t>(g_big_tx, sizeof(g_big_tx)));
            check(s1 && s2 && s3, "Data Plane sent MotorCmd + string + 600 B multi-chunk blob over SPI3");

            const MotorCmd tx_req{ .rpm = 1200.0f, .torque = 34U, .mode = 1U };
            MotorStatus tx_res{};
            const bool tx_ok = ep_req.transmit(tx_req, tx_res, 500U) && tx_res.ok == 1U && tx_res.ticks == 1234;
            check(tx_ok, "Data Plane blocking Endpoint::transmit(MotorCmd -> MotorStatus) verified");
        }

        //7. Full-duplex MPU -> MCU O(1) vtable RPCs (IMMEDIATE + DEFERRED) + MPU -> MCU Data RX
        {
            g_deferred_runs.store(0U, std::memory_order_relaxed);
            g_trig_count.store(0U, std::memory_order_relaxed);
            g_trig_sum.store(0, std::memory_order_relaxed);

            const bool bound_ok =
                QNO::Rail::bind(MCU_FN_ADD, mcuAdd) &&
                QNO::Rail::bind(MCU_FN_FMA, [](const FmaArgs& a) -> float { return a.a * a.b + a.c; }) &&
                QNO::Rail::bind(MCU_FN_ADC_A2, mcuAdcA2) &&
                QNO::Rail::bind(MCU_FN_DEFERRED, mcuDeferredMul7, QNO::Rail::DispatchMode::DEFERRED) &&
                QNO::Rail::bind(MCU_FN_TRIG_HIT, mcuTrigHit);
            check(bound_ok, "Bound 5 O(1) vtable RPC handlers (4 IMMEDIATE + 1 DEFERRED)");

            g_disp_done.init(1U, 0U);
            g_disp_run.store(true, std::memory_order_relaxed);
            xTaskCreateStatic(deferredDispatchTask, "rail_disp", DISPATCH_STACK, nullptr, MAIN_PRIORITY, g_disp_stack, &g_disp_tcb);

            uint32_t mask = 0U;
            const bool driven = QNO::Rail::call(FN_DRIVE_MCU, mask, 8000U);

            vTaskDelay(pdMS_TO_TICKS(30));
            g_disp_run.store(false, std::memory_order_relaxed);
            g_disp_done.wait(500);

            std::printf("  Full-duplex MPU -> MCU Rail bitmask = 0x%02lX (expected 0xFF)\r\n",
                        static_cast<unsigned long>(mask));

            check(driven && (mask & (1U << 0)) != 0U, "MPU -> MCU O(1) vtable IMMEDIATE call (MCU_FN_ADD == 42)");
            check(driven && (mask & (1U << 1)) != 0U, "MPU -> MCU captureless lambda FMA (MCU_FN_FMA == 11.25)");
            check(driven && (mask & (1U << 2)) != 0U, "MPU -> MCU live 14-bit STM32 ADC1 read over SPI3");
            check(driven && (mask & (1U << 3)) != 0U && g_deferred_runs.load() == 1U,
                  "MPU -> MCU DEFERRED handler executed via QNO::Rail::dispatch()");
            check(driven && (mask & (1U << 4)) != 0U, "MPU -> MCU unbound fn_id 60 cleanly returned FLAG_ERROR");
            check(driven && (mask & (1U << 6)) != 0U, "MPU -> MCU 50-call rapid SPI3 stress loop verified");
            check(driven && (mask & (1U << 7)) != 0U, "Linux verified MCU -> MPU MotorCmd + string + 600 B chunked blob");

            const uint32_t tc = g_trig_count.load(std::memory_order_relaxed);
            const int32_t ts = g_trig_sum.load(std::memory_order_relaxed);
            std::printf("  MPU -> MCU 20x Rail trigger() burst: received=%lu, sum=%ld (expected 20, 190)\r\n",
                        static_cast<unsigned long>(tc), static_cast<long>(ts));
            check(driven && (mask & (1U << 5)) != 0U && tc == 20U && ts == 190,
                  "MPU -> MCU 20-packet trigger() burst received intact (0 drops)");

            //Receive MPU -> MCU MotorCmd + 400 B multi-chunk blob on ep_data
            MotorCmd rx_cmd{};
            const bool rx_struct_ok = ep_data.wait(rx_cmd, 500) &&
                                      (std::fabs(rx_cmd.rpm - 4800.0f) < 0.1f) &&
                                      rx_cmd.torque == 99U && rx_cmd.mode == 7U;
            check(rx_struct_ok, "MPU -> MCU Data Plane Endpoint::wait(MotorCmd) received cleanly");

            size_t rx_blob_len = 0U;
            QNO::Rail::RxMeta rx_meta{};
            const bool rx_blob_got = ep_data.wait(std::span<uint8_t>(g_big_rx, sizeof(g_big_rx)), rx_blob_len, 500, &rx_meta);
            bool rx_blob_match = rx_blob_got && rx_blob_len == 400U;
            for (size_t i = 0U; rx_blob_match && i < 400U; ++i) {
                if (g_big_rx[i] != static_cast<uint8_t>((i * 5U) & 0xFFU)) rx_blob_match = false;
            }
            check(rx_blob_match, "MPU -> MCU 400 B multi-chunk blob reassembled intact via Endpoint::wait()");

            QNO::Rail::unbind(MCU_FN_ADD);
            QNO::Rail::unbind(MCU_FN_FMA);
            QNO::Rail::unbind(MCU_FN_ADC_A2);
            QNO::Rail::unbind(MCU_FN_DEFERRED);
            QNO::Rail::unbind(MCU_FN_TRIG_HIT);
        }

        const auto st = QNO::Rail::getStats();
        std::printf("  Rail SPI3 Stats: tx=%lu rx=%lu rpc=%lu crc_err=%lu len_err=%lu spi_err=%lu drops=%lu/%lu\r\n",
                    static_cast<unsigned long>(st.tx_frames), static_cast<unsigned long>(st.rx_frames),
                    static_cast<unsigned long>(st.rpc_calls), static_cast<unsigned long>(st.crc_errors),
                    static_cast<unsigned long>(st.length_errors), static_cast<unsigned long>(st.spi_errors),
                    static_cast<unsigned long>(st.tx_drops), static_cast<unsigned long>(st.rx_drops));
        check(st.crc_errors == 0U && st.length_errors == 0U && st.spi_errors == 0U,
              "Zero CRC, length, or SPI3 DMA hardware errors across entire Rail torture suite");
    }
}

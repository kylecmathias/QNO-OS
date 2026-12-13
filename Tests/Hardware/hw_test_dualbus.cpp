#include "hw_test.hpp"
#include "hw_test_corpus.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string_view>
#include <utility>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_bridge.hpp"
#include "qno_lock.hpp"
#include "qno_msgpack.hpp"
#include "qno_rail.hpp"
#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

extern HASH_HandleTypeDef hhash;

namespace {
    RAILDATA Sha256Digest {
        uint8_t bytes[32];
    };

    RAILDATA MultiPidPacket {
        uint16_t pid_idx;
        uint16_t seq;
        uint32_t magic;
    };

    inline constexpr uint16_t PID_APOC_BANK2 = 35U;
    inline constexpr uint16_t PID_FANOUT_BASE = 40U;

    inline constexpr uint16_t FN_ECHO_U32 = 3U;
    inline constexpr uint16_t FN_BANK2_RESET = 24U;
    inline constexpr uint16_t FN_BANK2_GET_SHA = 25U;
    inline constexpr uint16_t FN_SWEEP_VTABLE32 = 26U;
    inline constexpr uint16_t FN_FANOUT_8_PIDS = 27U;

    //32 simultaneous MCU vtable handlers across slots 32..63 (even=IMMEDIATE, odd=DEFERRED)
    std::atomic<uint32_t> g_vt_hits[32]{};

    template <uint16_t FN_ID>
    uint32_t vtableSlotHandler(uint32_t seed) {
        constexpr uint32_t k = static_cast<uint32_t>(FN_ID - 32U);
        g_vt_hits[k].fetch_add(1U, std::memory_order_relaxed);
        return (seed ^ (0xA5000000U | (static_cast<uint32_t>(FN_ID) << 8U) | k)) + (static_cast<uint32_t>(FN_ID) * 131U);
    }

    template <size_t... Is>
    void bindAll32Slots(std::index_sequence<Is...>) {
        (QNO::Rail::bind(static_cast<uint16_t>(32U + Is),
                         &vtableSlotHandler<static_cast<uint16_t>(32U + Is)>,
                         ((Is & 1U) == 0U) ? QNO::Rail::DispatchMode::IMMEDIATE : QNO::Rail::DispatchMode::DEFERRED), ...);
    }

    template <size_t... Is>
    void unbindAll32Slots(std::index_sequence<Is...>) {
        (QNO::Rail::unbind(static_cast<uint16_t>(32U + Is)), ...);
    }

    //static dispatcher task for the 16 DEFERRED vtable slots
    inline constexpr size_t APOC_DISP_STACK = 1024U / sizeof(StackType_t);
    StaticTask_t g_apoc_disp_tcb{};
    StackType_t g_apoc_disp_stack[APOC_DISP_STACK]{};
    std::atomic<bool> g_apoc_disp_run{false};
    QNO::Semaphore g_apoc_disp_done{};

    void apocDeferredDispatcher(void*) {
        while (g_apoc_disp_run.load(std::memory_order_relaxed)) {
            QNO::Rail::dispatchAll();
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        g_apoc_disp_done.post();
        vTaskDelete(nullptr);
    }

    //8 simultaneous static Endpoints for multi-PID demux testing (kept static off task stack)
    QNO::Rail::Endpoint g_fanout_eps[8]{};
    uint8_t g_bank2_tx_buf[1024]{};
}

namespace HwTest {
    void runDualBusIntegrationTests() {
        section("DUAL-BUS INTEGRATION (64KB Bank-2 SHA-256 Stream, 32-Slot VTable, 8-PID Fanout, MsgPack/Bridge Matrix)");

        // 1. Live 64 KB Flash Bank-2 -> SPI3 Rail -> Linux OpenSSL hashlib.sha256 Cross-Verification (64 sub-cases)
        hhash.Init.DataType = HASH_DATATYPE_8B;
        HAL_HASH_Init(&hhash);

        uint8_t rst = 0U;
        check(QNO::Rail::call(FN_BANK2_RESET, rst, 1000) && rst == 1U,
              "Linux rail_peer reset Bank-2 SHA-256 stream receiver");

        const uint8_t* bank2_ptr = reinterpret_cast<const uint8_t*>(Corpus::qno_flash_rail_corpus);
        check(reinterpret_cast<uintptr_t>(bank2_ptr) >= Corpus::FLASH_BANK2_BASE,
              "Source stream pointer verified inside STM32U585 Flash Bank 2 (>= 0x08100000)");

        const uint64_t b2_t0 = QNO::Time::micros();
        uint32_t b2_ok = 0U;
        for (uint32_t blk = 0U; blk < 64U; ++blk) {
            const uint8_t* src = bank2_ptr + (blk * 4096U); //64 distinct pages spanning 256 KB of Bank 2
            uint8_t stm_dig[32]{};
            const bool h_ok = (HAL_HASHEx_SHA256_Start(&hhash, src, 1024U, stm_dig, 1000U) == HAL_OK);
            std::memcpy(g_bank2_tx_buf, src, 1024U);
            const bool tx_ok = QNO::Rail::notify(std::span<const uint8_t>(g_bank2_tx_buf, 1024U), PID_APOC_BANK2);
            Sha256Digest linux_dig{};
            const bool rpc_ok = QNO::Rail::call(FN_BANK2_GET_SHA, blk, linux_dig, 2000);
            const bool match = h_ok && tx_ok && rpc_ok &&
                               (std::memcmp(stm_dig, linux_dig.bytes, 32U) == 0);
            checkQuiet(match, "Bank-2 1KB block: STM32 HW SHA-256 == Linux Python hashlib.sha256 over SPI3");
            if (match) ++b2_ok;
        }
        const uint64_t b2_ms = (QNO::Time::micros() - b2_t0) / 1000ULL;
        const uint32_t b2_kbps = (b2_ms > 0ULL) ? static_cast<uint32_t>((65536ULL * 1000ULL) / (b2_ms * 1024ULL)) : 0U;
        std::printf("  Bank-2 -> SPI3 -> Linux SHA-256: 64 x 1KB (64 KB) in %lu ms (~%lu KB/s eff. w/ RPC verify)\r\n",
                    static_cast<unsigned long>(b2_ms), static_cast<unsigned long>(b2_kbps));
        summaryCheck(b2_ok == 64U, b2_ok, 64U, "64 KB Flash Bank-2 streamed over SPI3 & 256-bit SHA-256 matched on Linux");

        // 2. Massive QNO::MsgPack Edge-Case Matrix (32 local + 32 live Bridge LPUART1 RPCs = 64 sub-cases)
        uint32_t mp_local_ok = 0U;
        uint8_t mp_buf[128]{};
        static const int64_t INT_EDGES[16] = {
            0LL, 1LL, -1LL, -32LL, -33LL, 127LL, 128LL, -128LL,
            -129LL, 255LL, 256LL, -32768LL, 32767LL, 65536LL, -2147483648LL, 2147483647LL
        };
        for (size_t i = 0U; i < 16U; ++i) {
            QNO::MsgPack::Writer w(mp_buf);
            const bool wok = w.writeInt(INT_EDGES[i]) &&
                             w.writeUint(static_cast<uint64_t>(i * 65537ULL)) &&
                             w.writeBool((i & 1U) != 0U);
            QNO::MsgPack::Reader r(w.written());
            int64_t iv = 0; uint64_t uv = 0; bool bv = false;
            const bool rok = wok && r.readInt(iv) && r.readUint(uv) && r.readBool(bv) && (r.remaining() == 0U) &&
                             (iv == INT_EDGES[i]) && (uv == static_cast<uint64_t>(i * 65537ULL)) && (bv == ((i & 1U) != 0U));
            checkQuiet(rok, "QNO::MsgPack integer/uint/bool boundary round-trip");
            if (rok) ++mp_local_ok;
        }
        for (size_t i = 0U; i < 16U; ++i) {
            QNO::MsgPack::Writer w(mp_buf);
            const float fv = -123.456f + static_cast<float>(i) * 19.25f;
            const double dv = 3.141592653589793 * static_cast<double>(i + 1U);
            char txt[24];
            std::snprintf(txt, sizeof(txt), "qno-mp-%02u", static_cast<unsigned>(i));
            const uint8_t bin[4] = { static_cast<uint8_t>(i), static_cast<uint8_t>(~i), 0x5AU, 0xA5U };
            const bool wok = w.writeArrayHeader(4U) && w.writeFloat(fv) && w.writeDouble(dv) &&
                             w.writeString(txt) && w.writeBin(bin);
            QNO::MsgPack::Reader r(w.written());
            uint32_t arr_n = 0U; float rf = 0.0f; double rd = 0.0;
            std::string_view rs{}; std::span<const uint8_t> rb{};
            const bool rok = wok && r.readArrayHeader(arr_n) && (arr_n == 4U) &&
                             r.readFloat(rf) && r.readDouble(rd) && r.readString(rs) && r.readBin(rb) &&
                             (r.remaining() == 0U) &&
                             (std::fabsf(rf - fv) < 1e-4f) && (std::fabs(rd - dv) < 1e-9) &&
                             (rs == txt) && (rb.size() == 4U) && (std::memcmp(rb.data(), bin, 4U) == 0);
            checkQuiet(rok, "QNO::MsgPack array(float, double, str, bin) round-trip");
            if (rok) ++mp_local_ok;
        }
        summaryCheck(mp_local_ok == 32U, mp_local_ok, 32U, "QNO::MsgPack 32 boundary & compound serialization cases");

        uint32_t br_apoc_ok = 0U;
        for (uint32_t i = 0U; i < 16U; ++i) {
            const int32_t x = static_cast<int32_t>(i) - 5;
            const int32_t a = 3, b = -7, c = 41 + static_cast<int32_t>(i);
            const uint32_t exp = static_cast<uint32_t>(a * x * x + b * x + c);
            uint32_t res = 0U;
            const bool ok = QNO::Bridge::call("peer/poly_eval", res, x, a, b, c) && (res == exp);
            checkQuiet(ok, "QNO::Bridge live 4-arg peer/poly_eval RPC");
            if (ok) ++br_apoc_ok;
        }
        for (uint32_t i = 0U; i < 16U; ++i) {
            char msg[32];
            std::snprintf(msg, sizeof(msg), "QNO-BRIDGE-SHA-%02lu", static_cast<unsigned long>(i));
            uint8_t dig[32]{};
            HAL_HASHEx_SHA256_Start(&hhash, reinterpret_cast<const uint8_t*>(msg), std::strlen(msg), dig, 1000U);
            const uint32_t exp_tag = (static_cast<uint32_t>(dig[0]) << 24U) | (static_cast<uint32_t>(dig[1]) << 16U) |
                                     (static_cast<uint32_t>(dig[2]) << 8U) | static_cast<uint32_t>(dig[3]);
            uint32_t res = 0U;
            const bool ok = QNO::Bridge::call("peer/sha256_tag", res, static_cast<const char*>(msg)) && (res == exp_tag);
            checkQuiet(ok, "QNO::Bridge live peer/sha256_tag matches STM32 HW SHA-256");
            if (ok) ++br_apoc_ok;
        }
        summaryCheck(br_apoc_ok == 32U, br_apoc_ok, 32U, "QNO::Bridge 32 live poly_eval + STM32-HW/Linux-OpenSSL SHA-256 RPCs");

        // 3. 32-Slot QNO::Rail VTable Saturation (fn_ids 32..63: 16 IMMEDIATE + 16 DEFERRED = 64 sub-cases)
        for (size_t i = 0U; i < 32U; ++i) g_vt_hits[i].store(0U, std::memory_order_relaxed);
        bindAll32Slots(std::make_index_sequence<32>{});
        g_apoc_disp_done.init(1U, 0U);
        g_apoc_disp_run.store(true, std::memory_order_relaxed);
        xTaskCreateStatic(apocDeferredDispatcher, "apoc_dsp", APOC_DISP_STACK, nullptr,
                          tskIDLE_PRIORITY + 2U, g_apoc_disp_stack, &g_apoc_disp_tcb);

        uint32_t mask = 0U;
        const bool sweep_ok = QNO::Rail::call(FN_SWEEP_VTABLE32, mask, 8000);
        g_apoc_disp_run.store(false, std::memory_order_relaxed);
        g_apoc_disp_done.wait(1000);
        unbindAll32Slots(std::make_index_sequence<32>{});
        if (!sweep_ok) mask = 0U;

        uint32_t vt_ok = 0U;
        for (uint32_t k = 0U; k < 32U; ++k) {
            const bool linux_bit = ((mask & (1UL << k)) != 0U);
            const bool mcu_hit = (g_vt_hits[k].load(std::memory_order_relaxed) == 1U);
            checkQuiet(linux_bit, "Linux verified MCU Rail vtable slot 32..63 reply");
            checkQuiet(mcu_hit, "MCU Rail vtable slot 32..63 executed exactly once");
            if (linux_bit) ++vt_ok;
            if (mcu_hit) ++vt_ok;
        }
        summaryCheck(vt_ok == 64U, vt_ok, 64U, "QNO::Rail 32-Slot VTable Saturation (fn 32..63: 16 IMM + 16 DEF)");

        // 4. 8-Endpoint Multi-PID Fanout Matrix (32 sub-cases) + 32-Wave callAsync/collect Pipeline (32 sub-cases)
        bool all_ep_opened = true;
        for (uint16_t p = 0U; p < 8U; ++p) {
            if (!g_fanout_eps[p].open(static_cast<uint16_t>(PID_FANOUT_BASE + p))) all_ep_opened = false;
        }
        check(all_ep_opened, "Opened 8 simultaneous QNO::Rail::Endpoints on PIDs 40..47");

        uint32_t fan_sent = 0U;
        check(QNO::Rail::call(FN_FANOUT_8_PIDS, fan_sent, 2000) && fan_sent == 32U,
              "Linux fanned out 32 interleaved frames across PIDs 40..47");

        uint32_t fan_ok = 0U;
        for (uint16_t p = 0U; p < 8U; ++p) {
            for (uint16_t seq = 0U; seq < 4U; ++seq) {
                MultiPidPacket pkt{};
                const bool got = g_fanout_eps[p].wait(pkt, 1500);
                const uint32_t exp_magic = 0xCAFE0000U | (static_cast<uint32_t>(p) << 8U) | static_cast<uint32_t>(seq);
                const bool good = got && (pkt.pid_idx == p) && (pkt.seq == seq) && (pkt.magic == exp_magic);
                checkQuiet(good, "8-Endpoint multi-PID demux preserved exact PID & FIFO ordering");
                if (good) ++fan_ok;
            }
        }
        for (uint16_t p = 0U; p < 8U; ++p) g_fanout_eps[p].close();
        summaryCheck(fan_ok == 32U, fan_ok, 32U, "8 Simultaneous Rail::Endpoints demuxed 32 interleaved frames with 0 crosstalk");

        //32 callAsync -> collect pipelined RPCs (4 in flight per wave x 8 waves)
        uint32_t async_ok = 0U;
        for (uint32_t wave = 0U; wave < 8U; ++wave) {
            QNO::Rail::CallToken tokens[4]{};
            uint32_t seeds[4]{};
            for (uint32_t j = 0U; j < 4U; ++j) {
                seeds[j] = 0x90000000U | (wave << 8U) | j;
                tokens[j] = QNO::Rail::callAsync(FN_ECHO_U32, seeds[j]);
            }
            for (uint32_t j = 0U; j < 4U; ++j) {
                uint32_t got = 0U;
                bool ok = false;
                const uint64_t t0 = QNO::Time::micros();
                while ((QNO::Time::micros() - t0) < 1500000ULL) {
                    if (QNO::Rail::collect(tokens[j], got)) {
                        ok = (got == seeds[j]);
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(1));
                }
                if (!ok) QNO::Rail::cancel(tokens[j]);
                checkQuiet(ok, "QNO::Rail 4-way pipelined callAsync() -> collect() matched");
                if (ok) ++async_ok;
            }
        }
        summaryCheck(async_ok == 32U, async_ok, 32U, "QNO::Rail 32 pipelined callAsync()/collect() RPCs (8 waves x 4 in-flight)");

        // 5. Final Transport Zero-Error Audit
        const auto rstats = QNO::Rail::getStats();
        std::printf("  Final SPI3 Rail Counters: tx=%lu rx=%lu crc_err=%lu len_err=%lu spi_err=%lu\r\n",
                    static_cast<unsigned long>(rstats.tx_frames),
                    static_cast<unsigned long>(rstats.rx_frames),
                    static_cast<unsigned long>(rstats.crc_errors),
                    static_cast<unsigned long>(rstats.length_errors),
                    static_cast<unsigned long>(rstats.spi_errors));
        check(rstats.crc_errors == 0U && rstats.length_errors == 0U && rstats.spi_errors == 0U,
              "Zero CRC / length / SPI3 hardware errors across full hardware verification suite");
    }
}

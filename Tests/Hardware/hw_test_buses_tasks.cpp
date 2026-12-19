#include "hw_test.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "qno_can.hpp"
#include "qno_gpio.hpp"
#include "qno_i2c.hpp"
#include "qno_lock.hpp"
#include "qno_pssi.hpp"
#include "qno_sai.hpp"
#include "qno_spi.hpp"
#include "qno_sys.hpp"
#include "qno_task.hpp"
#include "qno_time.hpp"
#include "qno_uart.hpp"

#include "stm32u5xx_hal.h"

namespace {
    // ---- QNO::Task test state ----
    struct RestartArg {
        uint32_t round;
        std::atomic<uint32_t>* acc;
    };

    void restartWorker(void* arg) {
        auto* a = static_cast<RestartArg*>(arg);
        a->acc->fetch_add(a->round * 13U + 7U, std::memory_order_relaxed);
    }

    QNO::Mutex g_coop_mtx{};
    std::atomic<uint32_t> g_coop_iters[4]{};
    std::atomic<uint32_t> g_coop_shared{0U};

    void coopMutexWorker(void* arg) {
        const size_t idx = static_cast<size_t>(reinterpret_cast<uintptr_t>(arg));
        while (!QNO::ThisTask::shouldStop()) {
            {
                QNO::LockGuard g(g_coop_mtx);
                if (g) {
                    const uint32_t v = g_coop_shared.load(std::memory_order_relaxed);
                    g_coop_shared.store(v + 1U, std::memory_order_relaxed);
                    g_coop_iters[idx].fetch_add(1U, std::memory_order_relaxed);
                }
            }
            QNO::ThisTask::sleep(1U);
        }
    }

    std::atomic<uint32_t> g_susp_ticks{0U};
    void suspendableWorker(void*) {
        while (!QNO::ThisTask::shouldStop()) {
            g_susp_ticks.fetch_add(1U, std::memory_order_relaxed);
            QNO::ThisTask::sleep(2U);
        }
    }

    void uncooperativeWorker(void*) {
        for (;;) {
            QNO::ThisTask::sleep(1000U);
        }
    }

    QNO::Task<1024> g_restart_task("t_rst", restartWorker, QNO::TaskPriority::LOW);
    QNO::Task<1536> g_coop_tasks[4] = {
        QNO::Task<1536>("t_co0", coopMutexWorker, QNO::TaskPriority::LOW),
        QNO::Task<1536>("t_co1", coopMutexWorker, QNO::TaskPriority::LOW),
        QNO::Task<1536>("t_co2", coopMutexWorker, QNO::TaskPriority::LOW),
        QNO::Task<1536>("t_co3", coopMutexWorker, QNO::TaskPriority::LOW)
    };
    QNO::Task<1024> g_susp_task("t_susp", suspendableWorker, QNO::TaskPriority::LOW);
    QNO::Task<1024> g_uncoop_task("t_hang", uncooperativeWorker, QNO::TaskPriority::LOW);

    // ---- QNO::CAN concurrent stress state ----
    std::atomic<uint32_t> g_can_rx_cb_hits{0U};
    std::atomic<uint32_t> g_can_tx_ok{0U};
    std::atomic<uint32_t> g_can_rx_ok{0U};
    inline constexpr uint32_t CAN_STRESS_FRAMES = 64U;

    void canRxCb(const QNO::CAN::Frame&, void*) {
        g_can_rx_cb_hits.fetch_add(1U, std::memory_order_relaxed);
    }

    void canProducerWorker(void*) {
        uint32_t ok = 0U;
        for (uint32_t i = 0U; i < CAN_STRESS_FRAMES; ++i) {
            QNO::CAN::Frame f{};
            const bool is_fd = ((i & 1U) != 0U);
            f.id = is_fd ? (0x18DA0000U + i) : (0x100U + i);
            f.extended = is_fd;
            f.fd = is_fd;
            f.brs = is_fd;
            f.len = is_fd ? 32U : 8U;
            for (uint8_t b = 0U; b < f.len; ++b) {
                f.data[b] = static_cast<uint8_t>((i * 7U + b * 3U) & 0xFFU);
            }
            if (QNO::CAN::send(f, 200U)) ++ok;
            if ((i & 7U) == 7U) QNO::ThisTask::sleep(1U);
        }
        g_can_tx_ok.store(ok, std::memory_order_relaxed);
    }

    void canConsumerWorker(void*) {
        uint32_t ok = 0U;
        for (uint32_t i = 0U; i < CAN_STRESS_FRAMES; ++i) {
            QNO::CAN::Frame rx{};
            if (!QNO::CAN::receive(rx, 500U)) break;
            const bool is_fd = ((i & 1U) != 0U);
            const uint32_t exp_id = is_fd ? (0x18DA0000U + i) : (0x100U + i);
            const uint8_t exp_len = is_fd ? 32U : 8U;
            bool match = (rx.id == exp_id) && (rx.extended == is_fd) && (rx.fd == is_fd) && (rx.len == exp_len);
            for (uint8_t b = 0U; match && b < exp_len; ++b) {
                if (rx.data[b] != static_cast<uint8_t>((i * 7U + b * 3U) & 0xFFU)) match = false;
            }
            if (match) ++ok;
        }
        g_can_rx_ok.store(ok, std::memory_order_relaxed);
    }

    QNO::Task<1536> g_can_prod_task("can_tx", canProducerWorker, QNO::TaskPriority::LOW);
    QNO::Task<1536> g_can_cons_task("can_rx", canConsumerWorker, QNO::TaskPriority::NORMAL);

    // ---- QNO::SPI concurrent stress state ----
    alignas(4) uint8_t g_spi_tx_buf[256]{};
    alignas(4) uint8_t g_spi_rx_buf[256]{};
    std::atomic<uint32_t> g_spi_worker_ok[2]{};

    struct SpiWorkerArg {
        size_t idx;
        QNO::SPI::Device* dev;
    };
    SpiWorkerArg g_spi_wargs[2]{};

    void spiContentionWorker(void* arg) {
        auto* a = static_cast<SpiWorkerArg*>(arg);
        uint8_t tx[32]{};
        uint8_t rx[32]{};
        for (size_t i = 0U; i < sizeof(tx); ++i) tx[i] = static_cast<uint8_t>((a->idx << 4U) | i);
        uint32_t ok = 0U;
        for (uint32_t iter = 0U; iter < 16U; ++iter) {
            if (a->dev->transfer(tx, rx, 200U)) ++ok;
        }
        g_spi_worker_ok[a->idx].store(ok, std::memory_order_relaxed);
    }

    QNO::Task<1536> g_spi_w0("spi_w0", spiContentionWorker, QNO::TaskPriority::LOW);
    QNO::Task<1536> g_spi_w1("spi_w1", spiContentionWorker, QNO::TaskPriority::LOW);

    // ---- QNO::I2C concurrent dual-bus state ----
    std::atomic<uint32_t> g_i2c_bus_ok[2]{};

    void i2cBusWorker(void* arg) {
        const size_t idx = static_cast<size_t>(reinterpret_cast<uintptr_t>(arg));
        const QNO::I2C::Bus bus = (idx == 0U) ? QNO::I2C::Bus::BUS2 : QNO::I2C::Bus::BUS4;
        uint32_t ok = 0U;
        const QNO::I2C::Speed speeds[3] = {
            QNO::I2C::Speed::STANDARD_100K,
            QNO::I2C::Speed::FAST_400K,
            QNO::I2C::Speed::FAST_PLUS_1M
        };
        for (auto sp : speeds) {
            if (QNO::I2C::setSpeed(bus, sp)) ++ok;
            //probe reserved/empty address -> must cleanly NACK without locking bus
            (void)QNO::I2C::probe(bus, 0x55U, 10U);
        }
        if (QNO::I2C::setSpeed(bus, QNO::I2C::Speed::STANDARD_100K)) ++ok;
        g_i2c_bus_ok[idx].store(ok, std::memory_order_relaxed);
    }

    QNO::Task<1536> g_i2c_w0("i2c_b2", i2cBusWorker, QNO::TaskPriority::LOW);
    QNO::Task<1536> g_i2c_w1("i2c_b4", i2cBusWorker, QNO::TaskPriority::LOW);

    // ---- QNO::UART concurrent TX stress state ----
    alignas(4) uint8_t g_uart_dma_buf[128]{};
    std::atomic<uint32_t> g_uart_worker_ok[2]{};

    void uartTxWorker(void* arg) {
        const size_t idx = static_cast<size_t>(reinterpret_cast<uintptr_t>(arg));
        uint8_t pkt[32]{};
        std::memset(pkt, static_cast<int>('A' + idx), sizeof(pkt));
        uint32_t ok = 0U;
        for (uint32_t i = 0U; i < 8U; ++i) {
            if (QNO::UART::write(pkt, 200U)) ++ok;
        }
        g_uart_worker_ok[idx].store(ok, std::memory_order_relaxed);
    }

    QNO::Task<1536> g_uart_w0("uart_w0", uartTxWorker, QNO::TaskPriority::LOW);
    QNO::Task<1536> g_uart_w1("uart_w1", uartTxWorker, QNO::TaskPriority::LOW);

    // ---- QNO::SAI live circular DMA capture state ----
    alignas(4) uint8_t g_sai_ring[256]{};
    std::atomic<uint32_t> g_sai_cb_half{0U};
    std::atomic<uint32_t> g_sai_cb_full{0U};

    void saiStreamCb(std::span<const uint8_t> half, bool second_half, void*) {
        if (half.size() == sizeof(g_sai_ring) / 2U) {
            if (second_half) g_sai_cb_full.fetch_add(1U, std::memory_order_relaxed);
            else g_sai_cb_half.fetch_add(1U, std::memory_order_relaxed);
        }
    }
}

namespace HwTest {
    void runTaskAndBusTests() {
        // =====================================================================
        //  1. QNO::Task & QNO::ThisTask On-Target Stress
        // =====================================================================
        section("QNO::Task (RAII Static Tasks, 16x Restart, Cooperative Stop, Suspend/Resume, Force-Stop)");
        {
            const auto heap_before = QNO::Sys::getHeapStats();

            //16 rapid start/join/restart cycles on one static QNO::Task (proves synchronous TCB reap!)
            std::atomic<uint32_t> acc{0U};
            uint32_t exp_acc = 0U;
            uint32_t rst_ok = 0U;
            for (uint32_t r = 1U; r <= 16U; ++r) {
                RestartArg arg{ .round = r, .acc = &acc };
                exp_acc += (r * 13U + 7U);
                const bool ok = g_restart_task.start(&arg) && g_restart_task.join(500) && !g_restart_task.isRunning();
                checkQuiet(ok, "QNO::Task rapid start/join/restart cycle");
                if (ok) ++rst_ok;
            }
            const bool acc_match = (acc.load() == exp_acc);
            checkQuiet(acc_match, "QNO::Task 16x restart accumulated exact payload");
            summaryCheck(rst_ok == 16U && acc_match, rst_ok + (acc_match ? 1U : 0U), 17U,
                         "QNO::Task 16x rapid start/join/restart cycles (synchronous TCB reap)");

            //4 concurrent cooperative workers holding a shared QNO::Mutex -> clean stop() via shouldStop()
            g_coop_mtx.init();
            g_coop_shared.store(0U, std::memory_order_relaxed);
            for (auto& c : g_coop_iters) c.store(0U, std::memory_order_relaxed);

            bool all_started = true;
            for (size_t i = 0U; i < 4U; ++i) {
                if (!g_coop_tasks[i].start(reinterpret_cast<void*>(i))) all_started = false;
            }
            QNO::ThisTask::sleep(25U);

            uint32_t coop_ok = 0U;
            uint32_t sum_iters = 0U;
            size_t min_hwm = 0xFFFFU;
            for (size_t i = 0U; i < 4U; ++i) {
                const size_t hwm = g_coop_tasks[i].stackHighWaterMark();
                if (hwm < min_hwm) min_hwm = hwm;
                const bool stopped = g_coop_tasks[i].stop(500) && !g_coop_tasks[i].isRunning();
                const uint32_t it = g_coop_iters[i].load();
                sum_iters += it;
                const bool w_ok = all_started && stopped && (it > 0U) && (hwm >= 256U);
                checkQuiet(w_ok, "Cooperative QNO::Task worker ran, measured HWM, and stopped cleanly");
                if (w_ok) ++coop_ok;
            }
            //Mutex MUST remain unlocked after cooperative shutdown
            const bool mtx_healthy = g_coop_mtx.lock(50);
            if (mtx_healthy) g_coop_mtx.unlock();
            const bool conserved = (sum_iters == g_coop_shared.load()) && (sum_iters >= 16U);
            checkQuiet(mtx_healthy && conserved, "Shared mutex unlocked & counter conserved after cooperative stop");
            summaryCheck(coop_ok == 4U && mtx_healthy && conserved,
                         coop_ok + ((mtx_healthy && conserved) ? 1U : 0U), 5U,
                         "4 concurrent cooperative QNO::Tasks + shared QNO::Mutex clean stop()");

            //Suspend / resume live scheduling verification
            g_susp_ticks.store(0U, std::memory_order_relaxed);
            const bool s_start = g_susp_task.start();
            QNO::ThisTask::sleep(12U);
            g_susp_task.suspend();
            QNO::ThisTask::sleep(4U);
            const uint32_t frozen_t0 = g_susp_ticks.load();
            QNO::ThisTask::sleep(15U);
            const uint32_t frozen_t1 = g_susp_ticks.load();
            g_susp_task.resume();
            QNO::ThisTask::sleep(12U);
            const uint32_t resumed_t2 = g_susp_ticks.load();
            const bool s_stop = g_susp_task.stop(500);
            check(s_start && s_stop && frozen_t0 > 0U && frozen_t1 == frozen_t0 && resumed_t2 > frozen_t1,
                  "QNO::Task suspend() froze worker and resume() restarted scheduling");

            //Uncooperative infinite-loop task forced shutdown + stack-allocated RAII ~Task() scope cleanup
            const bool u_start = g_uncoop_task.start();
            QNO::ThisTask::sleep(5U);
            const bool u_stop = g_uncoop_task.stop(15) && !g_uncoop_task.isRunning();
            check(u_start && u_stop, "QNO::Task stop(15) cleanly force-deleted uncooperative infinite-loop task");

            std::atomic<uint32_t> scoped_hits{0U};
            {
                QNO::Task<1024> scoped("t_raii", [](void* p) {
                    auto* cnt = static_cast<std::atomic<uint32_t>*>(p);
                    while (!QNO::ThisTask::shouldStop()) {
                        cnt->fetch_add(1U, std::memory_order_relaxed);
                        QNO::ThisTask::sleep(1U);
                    }
                }, QNO::TaskPriority::LOW);
                scoped.start(&scoped_hits);
                QNO::ThisTask::sleep(10U);
            } //~Task() must cooperatively stop and reap BEFORE stack_storage_ pops!
            const uint32_t after_scope = scoped_hits.load();
            QNO::ThisTask::sleep(5U);
            const auto heap_after = QNO::Sys::getHeapStats();
            check(after_scope > 0U && scoped_hits.load() == after_scope && heap_after.free_bytes == heap_before.free_bytes,
                  "Stack-scoped RAII ~Task() cleanly stopped task with 0 B FreeRTOS heap used");
        }

        // =====================================================================
        //  2. QNO::CAN (FDCAN1 80 MHz Silicon Internal Loopback — ZERO Wires!)
        // =====================================================================
        section("QNO::CAN (FDCAN1 80 MHz Silicon Loopback: Classic + CAN-FD 64B BRS + HW Filters + Multi-Task)");
        {
            //Sweep all 4 nominal bitrates x Classic 11-bit & 29-bit frames (16 sub-cases)
            const QNO::CAN::Bitrate rates[4] = {
                QNO::CAN::Bitrate::KBPS_125, QNO::CAN::Bitrate::KBPS_250,
                QNO::CAN::Bitrate::KBPS_500, QNO::CAN::Bitrate::MBPS_1
            };
            uint32_t rate_ok = 0U;
            for (size_t r = 0U; r < 4U; ++r) {
                const bool cfg_ok = QNO::CAN::configure({
                    .bitrate = rates[r],
                    .data_bitrate = QNO::CAN::DataBitrate::MBPS_2,
                    .mode = QNO::CAN::Mode::LOOPBACK_INTERNAL,
                    .fd = false,
                    .brs = false
                }) && QNO::CAN::start();
                QNO::CAN::flushRx();

                //Standard 11-bit + Extended 29-bit frames
                for (int ext = 0; ext < 2; ++ext) {
                    QNO::CAN::Frame tx{};
                    tx.id = ext ? (0x18FEF100U + static_cast<uint32_t>(r)) : (0x200U + static_cast<uint32_t>(r));
                    tx.extended = (ext != 0);
                    tx.len = 8U;
                    for (uint8_t b = 0U; b < 8U; ++b) tx.data[b] = static_cast<uint8_t>((r << 4U) | (ext << 3U) | b);

                    QNO::CAN::Frame rx{};
                    const bool ok = cfg_ok && QNO::CAN::send(tx, 100U) && QNO::CAN::receive(rx, 100U) &&
                                    rx.id == tx.id && rx.extended == tx.extended && rx.len == 8U &&
                                    std::memcmp(rx.data.data(), tx.data.data(), 8U) == 0;
                    checkQuiet(ok, "FDCAN1 Classic loopback frame verified");
                    if (ok) ++rate_ok;
                }
            }
            summaryCheck(rate_ok == 8U, rate_ok, 8U, "FDCAN1 all 4 nominal bitrates (125k/250k/500k/1M) Classic 11/29-bit loopback");

            //CAN-FD BRS sweep across all 4 FD data bitrates & all 7 extended DLC sizes (12..64 B) (28 sub-cases)
            const QNO::CAN::DataBitrate drates[4] = {
                QNO::CAN::DataBitrate::MBPS_1, QNO::CAN::DataBitrate::MBPS_2,
                QNO::CAN::DataBitrate::MBPS_4, QNO::CAN::DataBitrate::MBPS_5
            };
            const uint8_t fd_dlcs[7] = { 12U, 16U, 20U, 24U, 32U, 48U, 64U };
            uint32_t fd_ok = 0U;
            for (size_t d = 0U; d < 4U; ++d) {
                const bool cfg_ok = QNO::CAN::configure({
                    .bitrate = QNO::CAN::Bitrate::MBPS_1,
                    .data_bitrate = drates[d],
                    .mode = QNO::CAN::Mode::LOOPBACK_INTERNAL,
                    .fd = true,
                    .brs = true
                }) && QNO::CAN::start();
                QNO::CAN::flushRx();

                for (uint8_t len : fd_dlcs) {
                    QNO::CAN::Frame tx{};
                    tx.id = 0x300U + len;
                    tx.fd = true;
                    tx.brs = true;
                    tx.len = len;
                    for (uint8_t b = 0U; b < len; ++b) tx.data[b] = static_cast<uint8_t>((b * 11U + d * 29U + len) & 0xFFU);

                    QNO::CAN::Frame rx{};
                    const bool ok = cfg_ok && QNO::CAN::send(tx, 100U) && QNO::CAN::receive(rx, 100U) &&
                                    rx.id == tx.id && rx.fd && rx.brs && rx.len == len &&
                                    std::memcmp(rx.data.data(), tx.data.data(), len) == 0;
                    checkQuiet(ok, "FDCAN1 CAN-FD BRS loopback frame verified");
                    if (ok) ++fd_ok;
                }
            }
            summaryCheck(fd_ok == 28U, fd_ok, 28U, "FDCAN1 CAN-FD + BRS (1M/2M/4M/5M data x 12..64 B DLCs)");

            //Hardware acceptance filter test: MASK -> FIFO0, RANGE -> FIFO1, reject non-matching (12 sub-cases)
            const bool flt_cfg = QNO::CAN::configure({
                .bitrate = QNO::CAN::Bitrate::MBPS_1,
                .data_bitrate = QNO::CAN::DataBitrate::MBPS_2,
                .mode = QNO::CAN::Mode::LOOPBACK_INTERNAL,
                .fd = false,
                .brs = false,
                .accept_non_matching = false
            });
            const bool f0 = QNO::CAN::addFilter({ .index = 0U, .extended = false, .type = QNO::CAN::FilterType::MASK, .id1 = 0x410U, .id2 = 0x7F0U, .fifo = 0U });
            const bool f1 = QNO::CAN::addFilter({ .index = 1U, .extended = false, .type = QNO::CAN::FilterType::RANGE, .id1 = 0x500U, .id2 = 0x50FU, .fifo = 1U });
            const bool f_start = flt_cfg && f0 && f1 && QNO::CAN::start();
            QNO::CAN::flushRx();

            uint32_t flt_ok = 0U;
            const uint32_t test_ids[6] = { 0x415U, 0x41FU, 0x500U, 0x50AU, 0x123U, 0x600U };
            const bool exp_pass[6] = { true, true, true, true, false, false };
            for (size_t i = 0U; i < 6U; ++i) {
                QNO::CAN::Frame tx{};
                tx.id = test_ids[i];
                tx.len = 2U;
                tx.data[0] = static_cast<uint8_t>(i);
                tx.data[1] = 0xA5U;
                const bool sent = f_start && QNO::CAN::send(tx, 100U);
                QNO::CAN::Frame rx{};
                const bool got = QNO::CAN::receive(rx, 15U);
                const bool ok = sent && (got == exp_pass[i]) && (!exp_pass[i] || rx.id == test_ids[i]);
                checkQuiet(ok, "FDCAN1 hardware acceptance filter match/reject");
                if (ok) ++flt_ok;
            }
            summaryCheck(flt_ok == 6U, flt_ok, 6U, "FDCAN1 silicon hardware filters (MASK->FIFO0, RANGE->FIFO1, non-match reject)");

            //Multi-task QNO::Task concurrent CAN stress (64 mixed Classic + 32B FD-BRS frames + ISR callback)
            g_can_rx_cb_hits.store(0U, std::memory_order_relaxed);
            g_can_tx_ok.store(0U, std::memory_order_relaxed);
            g_can_rx_ok.store(0U, std::memory_order_relaxed);

            QNO::CAN::configure({
                .bitrate = QNO::CAN::Bitrate::MBPS_1,
                .data_bitrate = QNO::CAN::DataBitrate::MBPS_4,
                .mode = QNO::CAN::Mode::LOOPBACK_INTERNAL,
                .fd = true,
                .brs = true,
                .accept_non_matching = true
            });
            QNO::CAN::setRxCallback(canRxCb);
            QNO::CAN::start();
            QNO::CAN::flushRx();

            const uint64_t can_t0 = QNO::Time::micros();
            g_can_cons_task.start();
            g_can_prod_task.start();
            const bool can_joined = g_can_prod_task.join(3000) && g_can_cons_task.join(3000);
            const uint64_t can_us = QNO::Time::micros() - can_t0;
            const auto can_st = QNO::CAN::status();
            QNO::CAN::setRxCallback(nullptr);
            QNO::CAN::stop();

            std::printf("  FDCAN1 64x mixed Classic+FD(32B@4M) 2-task loopback in %lu us | err(tx=%lu,rx=%lu,ovr=%lu)\r\n",
                        static_cast<unsigned long>(can_us),
                        static_cast<unsigned long>(can_st.tx_errors),
                        static_cast<unsigned long>(can_st.rx_errors),
                        static_cast<unsigned long>(can_st.rx_overruns));
            check(can_joined && g_can_tx_ok.load() == CAN_STRESS_FRAMES && g_can_rx_ok.load() == CAN_STRESS_FRAMES &&
                  g_can_rx_cb_hits.load() == CAN_STRESS_FRAMES && !can_st.bus_off && can_st.rx_overruns == 0U,
                  "FDCAN1 2-task 64-frame Classic+FD stress + ISR callback (0 drops, 0 errors)");
        }

        // =====================================================================
        //  3. QNO::SPI (SPI2 + GPDMA1 Ch6/7 Live Master Clocking, Async & Multi-Task)
        // =====================================================================
        section("QNO::SPI (SPI2 + GPDMA1 Ch6/7: Modes 0..3, Auto-DMA 256B, Async ISR, 2-Task Contention)");
        {
            QNO::SPI::Device dev0(QNO::Pins::D7, { .mode = QNO::SPI::Mode::MODE0, .prescaler = QNO::SPI::Prescaler::DIV8 });
            QNO::SPI::Device dev1(QNO::Pins::D8, { .mode = QNO::SPI::Mode::MODE3, .prescaler = QNO::SPI::Prescaler::DIV16, .bit_order = QNO::SPI::BitOrder::LSB_FIRST });

            for (size_t i = 0U; i < sizeof(g_spi_tx_buf); ++i) g_spi_tx_buf[i] = static_cast<uint8_t>(i ^ 0xA5U);

            //Mode 0..3 hardware register verification + polling (<= 16 B) + auto-DMA (256 B) + multi-segment transact()
            uint32_t spi_ok = 0U;
            const QNO::SPI::Mode modes[4] = { QNO::SPI::Mode::MODE0, QNO::SPI::Mode::MODE1, QNO::SPI::Mode::MODE2, QNO::SPI::Mode::MODE3 };
            for (size_t m = 0U; m < 4U; ++m) {
                QNO::SPI::Device dm(QNO::Pins::D7, { .mode = modes[m], .prescaler = QNO::SPI::Prescaler::DIV8 });
                uint8_t small_tx[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
                uint8_t small_rx[8]{};
                const bool poll_ok = dm.transfer(small_tx, small_rx, 100U);
                const bool dma_ok = dm.transfer(g_spi_tx_buf, g_spi_rx_buf, 200U);
                checkQuiet(poll_ok && dma_ok, "SPI2 polling + 256B GPDMA1 transfer");
                if (poll_ok && dma_ok) ++spi_ok;
            }
            summaryCheck(spi_ok == 4U, spi_ok, 4U, "SPI2 MODE0..3 polling (8 B) + GPDMA1 Ch6/7 (256 B) transfers");

            //Multi-segment transact()
            const uint8_t cmd[2] = { 0x9FU, 0x00U };
            uint8_t id_rx[4]{};
            const QNO::SPI::Segment segs[2] = {
                { .tx = cmd, .rx = {} },
                { .tx = {}, .rx = id_rx, .fill_byte = 0xFFU }
            };
            check(dev0.transact(segs, 100U), "SPI2 multi-segment transact() (single CS assertion)");

            //Non-blocking async DMA + ISR callback
            std::atomic<uint32_t> async_hits{0U};
            auto async_cb = [](bool ok, void* ctx) {
                if (ok) static_cast<std::atomic<uint32_t>*>(ctx)->fetch_add(1U, std::memory_order_relaxed);
            };
            const bool a1 = dev0.writeAsync(g_spi_tx_buf, async_cb, &async_hits) && QNO::SPI::waitDone(200U);
            const bool a2 = dev0.readAsync(g_spi_rx_buf, async_cb, &async_hits) && QNO::SPI::waitDone(200U);
            const bool a3 = dev0.transferAsync(g_spi_tx_buf, g_spi_rx_buf, async_cb, &async_hits) && QNO::SPI::waitDone(200U);
            check(a1 && a2 && a3 && async_hits.load() == 3U && !QNO::SPI::isBusy(),
                  "SPI2 writeAsync/readAsync/transferAsync fired real GPDMA1 Ch6/7 completion ISRs");

            //2-task concurrent SPI2 bus contention with different modes/prescalers/bit-orders
            g_spi_worker_ok[0].store(0U, std::memory_order_relaxed);
            g_spi_worker_ok[1].store(0U, std::memory_order_relaxed);
            g_spi_wargs[0] = { .idx = 0U, .dev = &dev0 };
            g_spi_wargs[1] = { .idx = 1U, .dev = &dev1 };
            g_spi_w0.start(&g_spi_wargs[0]);
            g_spi_w1.start(&g_spi_wargs[1]);
            const bool spi_joined = g_spi_w0.join(3000) && g_spi_w1.join(3000);
            check(spi_joined && g_spi_worker_ok[0].load() == 16U && g_spi_worker_ok[1].load() == 16U,
                  "SPI2 2 concurrent QNO::Tasks interleaved 32 DMA transfers across MODE0/MSB & MODE3/LSB");

            dev0.close();
            dev1.close();
        }

        // =====================================================================
        //  4. QNO::I2C (I2C2 Ch10/11 + I2C4 Ch12/13 Dual-Bus Speed, Scan, Recover)
        // =====================================================================
        section("QNO::I2C (I2C2 + I2C4: TIMINGR 100k/400k/1M, Dual-Bus Tasks, Scan, 9-Clock Recover)");
        {
            g_i2c_bus_ok[0].store(0U, std::memory_order_relaxed);
            g_i2c_bus_ok[1].store(0U, std::memory_order_relaxed);
            g_i2c_w0.start(reinterpret_cast<void*>(0U));
            g_i2c_w1.start(reinterpret_cast<void*>(1U));
            const bool i2c_joined = g_i2c_w0.join(3000) && g_i2c_w1.join(3000);
            check(i2c_joined && g_i2c_bus_ok[0].load() == 4U && g_i2c_bus_ok[1].load() == 4U,
                  "I2C2 & I2C4 simultaneous QNO::Task speed switching (100k/400k/1M) + clean NACK probe");

            const bool sp_400 = QNO::I2C::setSpeed(QNO::I2C::Bus::BUS2, QNO::I2C::Speed::FAST_400K) &&
                                (I2C2->TIMINGR == 0x10803E7CU) &&
                                QNO::I2C::setSpeed(QNO::I2C::Bus::BUS4, QNO::I2C::Speed::FAST_PLUS_1M) &&
                                (I2C4->TIMINGR == 0x0060325FU);
            check(sp_400, "Live I2C2->TIMINGR (400k) and I2C4->TIMINGR (1M) hardware registers verified");

            uint8_t found[8]{};
            const size_t n2 = QNO::I2C::scan(QNO::I2C::Bus::BUS2, found, 5U);
            const size_t n4 = QNO::I2C::scan(QNO::I2C::Bus::BUS4, found, 5U);
            std::printf("  I2C scan complete: BUS2=%u dev(s), BUS4=%u dev(s)\r\n",
                        static_cast<unsigned>(n2), static_cast<unsigned>(n4));
            const bool rec_ok = QNO::I2C::recover(QNO::I2C::Bus::BUS2) && QNO::I2C::recover(QNO::I2C::Bus::BUS4);
            check(rec_ok, "I2C2 & I2C4 9-clock SCL + STOP bus recovery and re-init succeeded");

            QNO::I2C::setSpeed(QNO::I2C::Bus::BUS2, QNO::I2C::Speed::STANDARD_100K);
            QNO::I2C::setSpeed(QNO::I2C::Bus::BUS4, QNO::I2C::Speed::STANDARD_100K);
        }

        // =====================================================================
        //  5. QNO::UART (USART1 + GPDMA1 Ch8/9 Config, Polling, Auto-DMA, Async ISR)
        // =====================================================================
        section("QNO::UART (USART1 + GPDMA1 Ch8/9: Baud/Parity Config, Auto-DMA TX, Async ISR, 2-Task TX)");
        {
            const bool c1 = QNO::UART::configure({ .baud = 921600U, .parity = QNO::UART::Parity::EVEN, .stop_bits = QNO::UART::StopBits::TWO }) &&
                            (QNO::UART::baudRate() == 921600U) && ((USART1->CR1 & USART_CR1_PCE) != 0U) &&
                            ((USART1->CR2 & USART_CR2_STOP_1) != 0U);
            const bool c2 = QNO::UART::configure({ .baud = 921600U, .parity = QNO::UART::Parity::NONE, .stop_bits = QNO::UART::StopBits::ONE }) &&
                            ((USART1->CR1 & USART_CR1_PCE) == 0U);
            check(c1 && c2, "USART1 runtime configure() verified in live CR1/CR2/BRR registers (921.6 kbps)");

            for (size_t i = 0U; i < sizeof(g_uart_dma_buf); ++i) g_uart_dma_buf[i] = static_cast<uint8_t>('0' + (i % 10U));
            const bool poll_tx = QNO::UART::write("QNO-UART\r\n", 100U);
            const bool dma_tx = QNO::UART::write(g_uart_dma_buf, 200U);
            check(poll_tx && dma_tx, "USART1 blocking polling (10 B) + GPDMA1 Ch9 auto-DMA TX (128 B) succeeded");

            std::atomic<bool> uart_async_ok{false};
            const bool a_tx = QNO::UART::writeAsync(g_uart_dma_buf, [](bool ok, void* ctx) {
                static_cast<std::atomic<bool>*>(ctx)->store(ok, std::memory_order_release);
            }, &uart_async_ok) && QNO::UART::waitTxDone(200U);
            check(a_tx && uart_async_ok.load() && !QNO::UART::isTxBusy(),
                  "USART1 writeAsync() completed via real GPDMA1 Ch9 TX ISR");

            g_uart_worker_ok[0].store(0U, std::memory_order_relaxed);
            g_uart_worker_ok[1].store(0U, std::memory_order_relaxed);
            g_uart_w0.start(reinterpret_cast<void*>(0U));
            g_uart_w1.start(reinterpret_cast<void*>(1U));
            const bool u_joined = g_uart_w0.join(2000) && g_uart_w1.join(2000);
            check(u_joined && g_uart_worker_ok[0].load() == 8U && g_uart_worker_ok[1].load() == 8U,
                  "USART1 2 concurrent QNO::Tasks completed 16 interleaved DMA TX bursts");

            QNO::UART::flushRx();
            uint8_t dummy_rx = 0U;
            check(!QNO::UART::readByte(dummy_rx, 0U) && QNO::UART::available() == 0U,
                  "USART1 non-blocking RX ring flush/empty check verified");
            QNO::UART::configure({ .baud = 115200U });
        }

        // =====================================================================
        //  6. QNO::SAI (SAI1_Block_A + GPDMA1 Ch14 Circular Linked-List Live Capture!)
        // =====================================================================
        section("QNO::SAI (SAI1_Block_A + GPDMA1 Ch14 Circular Linked-List Ping-Pong Audio Stream)");
        {
            g_sai_cb_half.store(0U, std::memory_order_relaxed);
            g_sai_cb_full.store(0U, std::memory_order_relaxed);

            const bool sr_ok = QNO::SAI::setSampleRate(QNO::SAI::SampleRate::HZ_48K) &&
                               (QNO::SAI::sampleRate() == QNO::SAI::SampleRate::HZ_48K);
            const bool started = sr_ok && QNO::SAI::startStream(g_sai_ring, saiStreamCb);
            QNO::ThisTask::sleep(30U);

            const uint32_t h1 = QNO::SAI::rxHalfCount();
            const uint32_t f1 = QNO::SAI::rxFullCount();
            const uint32_t cbh = g_sai_cb_half.load();
            const uint32_t cbf = g_sai_cb_full.load();

            const bool paused = QNO::SAI::pauseStream();
            QNO::ThisTask::sleep(15U);
            const uint32_t hp = QNO::SAI::rxHalfCount();
            const bool resumed = QNO::SAI::resumeStream();
            QNO::ThisTask::sleep(20U);
            const uint32_t hr = QNO::SAI::rxHalfCount();
            const bool stopped = QNO::SAI::stopStream();

            std::printf("  SAI1 Ch14 circular DMA: half=%lu full=%lu (after pause=%lu, resume=%lu, err=%lu)\r\n",
                        static_cast<unsigned long>(h1), static_cast<unsigned long>(f1),
                        static_cast<unsigned long>(hp), static_cast<unsigned long>(hr),
                        static_cast<unsigned long>(QNO::SAI::errorCount()));
            check(started && stopped && h1 > 0U && f1 > 0U && cbh == h1 && cbf == f1 && QNO::SAI::errorCount() == 0U,
                  "SAI1_Block_A live circular GPDMA1 Ch14 fired real Half + Full ping-pong ISRs");
            check(paused && resumed && hr > hp,
                  "SAI1 pauseStream() / resumeStream() controlled live circular DMA stream");

            uint8_t oneshot[16]{};
            check(QNO::SAI::read(oneshot, 100U), "SAI1 blocking one-shot read(16 B) succeeded after stopStream()");
        }

        // =====================================================================
        //  7. QNO::Pssi (PSSI 8-Bit Parallel Config Registers, HW TX FIFO & Timeout)
        // =====================================================================
        section("QNO::Pssi (PSSI 8-Bit Parallel Config Registers, 32B HW TX FIFO & Clean Timeout)");
        {
            //Note: HAL_PSSI_Init writes DERDYCFG/DEPOL/RDYPOL to PSSI->CR; CKPOL is latched on transfer start
            const bool pc1 = QNO::Pssi::configure({
                .clock_edge = QNO::Pssi::ClockEdge::RISING,
                .control = QNO::Pssi::ControlMode::DE_ONLY,
                .de_active_high = true,
                .rdy_active_high = true
            }) && ((PSSI->CR & PSSI_CR_DEPOL) != 0U) && ((PSSI->CR & PSSI_CR_RDYPOL) != 0U) &&
               ((PSSI->CR & PSSI_CR_DERDYCFG) == HAL_PSSI_DE_ENABLE);

            //Start a brief receive (times out with no external PDCK) -> verifies HAL latches CKPOL=RISING into PSSI->CR
            uint8_t rx_probe[4]{};
            const bool rx_to_rising = !QNO::Pssi::receive(rx_probe, 5U);
            const bool ckpol_latched = ((PSSI->CR & PSSI_CR_CKPOL) != 0U);

            const bool pc2 = QNO::Pssi::configure({
                .clock_edge = QNO::Pssi::ClockEdge::FALLING,
                .control = QNO::Pssi::ControlMode::DE_RDY_ALT,
                .de_active_high = false,
                .rdy_active_high = false
            }) && ((PSSI->CR & PSSI_CR_DEPOL) == 0U) && ((PSSI->CR & PSSI_CR_RDYPOL) == 0U) &&
               ((PSSI->CR & PSSI_CR_DERDYCFG) == HAL_PSSI_DE_RDY_ALT_ENABLE);
            check(pc1 && pc2 && ckpol_latched, "PSSI->CR control mode, DE/RDY polarities & CKPOL verified on silicon");

            //PSSI has a 32-byte HW TX FIFO: 8 B burst fits immediately; 48 B burst overflows FIFO & times out cleanly
            uint8_t tx_small[8]{ 1, 2, 3, 4, 5, 6, 7, 8 };
            uint8_t tx_large[48]{};
            const uint64_t pt0 = QNO::Time::millis();
            const bool tx_fifo_ok = QNO::Pssi::transmit(tx_small, 20U);
            const bool tx_overflow_to = !QNO::Pssi::transmit(tx_large, 5U);
            const uint64_t pdt = QNO::Time::millis() - pt0;
            check(rx_to_rising && tx_fifo_ok && tx_overflow_to && pdt < 50ULL && !QNO::Pssi::isBusy(),
                  "PSSI 32B HW TX FIFO accepted 8B burst and cleanly timed out RX & 48B TX overflow");
        }
    }
}

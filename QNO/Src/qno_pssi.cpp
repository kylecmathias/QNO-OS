#include "qno_pssi.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <climits>

#include "stm32u5xx_hal.h"
#include "pssi.h"

namespace {
    QNO::Semaphore g_bus_sem{}; //binary semaphore so DMA completion ISR can release via postFromISR()
    QNO::Semaphore g_sync_done{};
    QNO::Semaphore g_async_done{};

    bool g_initialized = false;
    DMA_HandleTypeDef* g_dma = nullptr;
    bool g_dma_dir_tx = false;

    std::atomic<bool> g_sync_dma_active{false};
    std::atomic<bool> g_sync_dma_ok{false};

    std::atomic<bool> g_async_in_flight{false};
    std::atomic<bool> g_async_last_ok{true};
    QNO::Pssi::AsyncCallback g_async_cb = nullptr;
    void* g_async_ctx = nullptr;

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    uint32_t toHalControl(QNO::Pssi::ControlMode mode) {
        switch (mode) {
            case QNO::Pssi::ControlMode::DE_ONLY: return HAL_PSSI_DE_ENABLE;
            case QNO::Pssi::ControlMode::RDY_ONLY: return HAL_PSSI_RDY_ENABLE;
            case QNO::Pssi::ControlMode::DISABLED: return HAL_PSSI_DE_RDY_DISABLE;
            default: return HAL_PSSI_DE_RDY_ALT_ENABLE;
        }
    }

    bool canUseDma(const void* ptr, size_t bytes) {
        if (g_dma == nullptr) return false;
        if (bytes <= QNO::Pssi::DMA_THRESHOLD_BYTES || bytes > QNO::Pssi::MAX_DMA_BYTES) return false;
        if ((bytes & 3U) != 0U) return false;
        return (reinterpret_cast<uintptr_t>(ptr) & 3U) == 0U;
    }

    //PSSI is half-duplex and shares GPDMA1 Ch15; reconfigure channel direction on demand
    bool ensureDmaDirection(bool tx) {
        if (g_dma == nullptr) return false;
        if (g_dma_dir_tx == tx) {
            if (tx && hpssi.hdmatx == nullptr) {
                hpssi.hdmatx = g_dma;
                g_dma->Parent = &hpssi;
            } else if (!tx && hpssi.hdmarx == nullptr) {
                hpssi.hdmarx = g_dma;
                g_dma->Parent = &hpssi;
            }
            return true;
        }

        if (tx) {
            g_dma->Init.Direction = DMA_MEMORY_TO_PERIPH;
            g_dma->Init.SrcInc = DMA_SINC_INCREMENTED;
            g_dma->Init.DestInc = DMA_DINC_FIXED;
        } else {
            g_dma->Init.Direction = DMA_PERIPH_TO_MEMORY;
            g_dma->Init.SrcInc = DMA_SINC_FIXED;
            g_dma->Init.DestInc = DMA_DINC_INCREMENTED;
        }
        if (HAL_DMA_Init(g_dma) != HAL_OK) return false;

        hpssi.hdmatx = tx ? g_dma : nullptr;
        hpssi.hdmarx = tx ? nullptr : g_dma;
        g_dma->Parent = &hpssi;
        g_dma_dir_tx = tx;
        return true;
    }

    void completeFromISR(const PSSI_HandleTypeDef* handle, bool ok) {
        if (handle == nullptr || handle->Instance != PSSI) return;

        if (g_sync_dma_active.exchange(false, std::memory_order_acq_rel)) {
            g_sync_dma_ok.store(ok, std::memory_order_release);
            g_sync_done.postFromISR();
            return;
        }
        if (g_async_in_flight.exchange(false, std::memory_order_acq_rel)) {
            const auto cb = g_async_cb;
            void* ctx = g_async_ctx;
            g_async_cb = nullptr;
            g_async_ctx = nullptr;
            g_async_last_ok.store(ok, std::memory_order_release);
            g_bus_sem.postFromISR();
            g_async_done.postFromISR();
            if (cb != nullptr) cb(ok, ctx);
        }
    }

    bool startAsyncWords(bool tx, uint32_t* ptr, size_t words, QNO::Pssi::AsyncCallback cb, void* ctx) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Pssi::*Async: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "Pssi::*Async: PSSI not initialized", false);
        QNO_CHECK_CRITICAL(g_dma != nullptr, "Pssi::*Async: GPDMA1 Ch15 not configured", false);
        if (!g_initialized || g_dma == nullptr) return false;

        if (words == 0U) {
            if (cb != nullptr) cb(true, ctx);
            return true;
        }

        const size_t bytes = words * sizeof(uint32_t);
        QNO_CHECK_CRITICAL(bytes <= QNO::Pssi::MAX_DMA_BYTES, "Pssi::*Async: transfer exceeds MAX_DMA_BYTES", false);
        if (bytes > QNO::Pssi::MAX_DMA_BYTES) return false;

        if (!g_bus_sem.wait(QNO::NO_WAIT)) return false;
        if (!ensureDmaDirection(tx)) {
            g_bus_sem.post();
            return false;
        }

        g_async_cb = cb;
        g_async_ctx = ctx;
        (void)g_async_done.wait(QNO::NO_WAIT);
        g_async_last_ok.store(false, std::memory_order_relaxed);
        g_async_in_flight.store(true, std::memory_order_release);

        const HAL_StatusTypeDef st = tx
            ? HAL_PSSI_Transmit_DMA(&hpssi, ptr, static_cast<uint32_t>(bytes))
            : HAL_PSSI_Receive_DMA(&hpssi, ptr, static_cast<uint32_t>(bytes));

        if (st != HAL_OK) {
            g_async_in_flight.store(false, std::memory_order_release);
            g_async_cb = nullptr;
            g_async_ctx = nullptr;
            g_bus_sem.post();
            return false;
        }
        return true;
    }
}

extern "C" void HAL_PSSI_TxCpltCallback(PSSI_HandleTypeDef* handle) { completeFromISR(handle, true); }
extern "C" void HAL_PSSI_RxCpltCallback(PSSI_HandleTypeDef* handle) { completeFromISR(handle, true); }
extern "C" void HAL_PSSI_ErrorCallback(PSSI_HandleTypeDef* handle) { completeFromISR(handle, false); }

namespace QNO::Pssi {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::init: cannot be called from ISR");
        g_bus_sem.init(1U, 1U);
        g_sync_done.init(1U, 0U);
        g_async_done.init(1U, 0U);

        g_dma = (hpssi.hdmarx != nullptr) ? hpssi.hdmarx : hpssi.hdmatx;
        g_dma_dir_tx = (hpssi.hdmarx == nullptr && hpssi.hdmatx != nullptr);

        g_sync_dma_active.store(false, std::memory_order_relaxed);
        g_sync_dma_ok.store(false, std::memory_order_relaxed);
        g_async_in_flight.store(false, std::memory_order_relaxed);
        g_async_last_ok.store(true, std::memory_order_relaxed);
        g_async_cb = nullptr;
        g_async_ctx = nullptr;
        g_initialized = true;
    }

    bool configure(const Config& cfg) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::configure: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "PSSI::configure: PSSI not initialized", false);
        if (!g_initialized) return false;

        if (!g_bus_sem.wait(clampTimeout(DEFAULT_TIMEOUT_MS))) return false;

        hpssi.Init.DataWidth = HAL_PSSI_8BITS;
        hpssi.Init.BusWidth = HAL_PSSI_8LINES;
        hpssi.Init.ControlSignal = toHalControl(cfg.control);
        hpssi.Init.ClockPolarity = (cfg.clock_edge == ClockEdge::RISING) ? HAL_PSSI_RISING_EDGE : HAL_PSSI_FALLING_EDGE;
        hpssi.Init.DataEnablePolarity = cfg.de_active_high ? HAL_PSSI_DEPOL_ACTIVE_HIGH : HAL_PSSI_DEPOL_ACTIVE_LOW;
        hpssi.Init.ReadyPolarity = cfg.rdy_active_high ? HAL_PSSI_RDYPOL_ACTIVE_HIGH : HAL_PSSI_RDYPOL_ACTIVE_LOW;

        const bool ok = (HAL_PSSI_Init(&hpssi) == HAL_OK);
        g_bus_sem.post();
        return ok;
    }

    bool isBusy() {
        return g_async_in_flight.load(std::memory_order_acquire);
    }

    bool waitDone(uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::waitDone: cannot be called from ISR");
        if (!g_async_in_flight.load(std::memory_order_acquire)) {
            return g_async_last_ok.load(std::memory_order_acquire);
        }
        if (!g_async_done.wait(clampTimeout(timeout_ms))) return false;
        return g_async_last_ok.load(std::memory_order_acquire);
    }

    void abort() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::abort: cannot be called from ISR");
        if (!g_async_in_flight.exchange(false, std::memory_order_acq_rel)) return;

        HAL_PSSI_Abort_DMA(&hpssi);
        g_async_cb = nullptr;
        g_async_ctx = nullptr;
        g_async_last_ok.store(false, std::memory_order_release);
        g_bus_sem.post();
        g_async_done.post();
    }

    bool receive(std::span<uint8_t> out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::receive: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "PSSI::receive: PSSI not initialized", false);
        if (!g_initialized) return false;
        if (out.empty()) return true;

        if (!g_bus_sem.wait(clampTimeout(timeout_ms))) return false;

        bool ok = false;
        if (canUseDma(out.data(), out.size()) && ensureDmaDirection(false)) {
            (void)g_sync_done.wait(QNO::NO_WAIT);
            g_sync_dma_ok.store(false, std::memory_order_relaxed);
            g_sync_dma_active.store(true, std::memory_order_release);
            if (HAL_PSSI_Receive_DMA(&hpssi, reinterpret_cast<uint32_t*>(out.data()), static_cast<uint32_t>(out.size())) == HAL_OK) {
                if (g_sync_done.wait(clampTimeout(timeout_ms))) {
                    ok = g_sync_dma_ok.load(std::memory_order_acquire);
                } else {
                    g_sync_dma_active.store(false, std::memory_order_release);
                    HAL_PSSI_Abort_DMA(&hpssi);
                }
            } else {
                g_sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_PSSI_Receive(&hpssi, out.data(), static_cast<uint32_t>(out.size()), timeout_ms) == HAL_OK);
        }

        g_bus_sem.post();
        return ok;
    }

    bool transmit(std::span<const uint8_t> data, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "PSSI::transmit: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "PSSI::transmit: PSSI not initialized", false);
        if (!g_initialized) return false;
        if (data.empty()) return true;

        if (!g_bus_sem.wait(clampTimeout(timeout_ms))) return false;

        bool ok = false;
        if (canUseDma(data.data(), data.size()) && ensureDmaDirection(true)) {
            (void)g_sync_done.wait(QNO::NO_WAIT);
            g_sync_dma_ok.store(false, std::memory_order_relaxed);
            g_sync_dma_active.store(true, std::memory_order_release);
            if (HAL_PSSI_Transmit_DMA(&hpssi, const_cast<uint32_t*>(reinterpret_cast<const uint32_t*>(data.data())), static_cast<uint32_t>(data.size())) == HAL_OK) {
                if (g_sync_done.wait(clampTimeout(timeout_ms))) {
                    ok = g_sync_dma_ok.load(std::memory_order_acquire);
                } else {
                    g_sync_dma_active.store(false, std::memory_order_release);
                    HAL_PSSI_Abort_DMA(&hpssi);
                }
            } else {
                g_sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_PSSI_Transmit(&hpssi, const_cast<uint8_t*>(data.data()), static_cast<uint32_t>(data.size()), timeout_ms) == HAL_OK);
        }

        g_bus_sem.post();
        return ok;
    }

    bool receiveAsync(std::span<uint32_t> out_words, AsyncCallback cb, void* ctx) {
        return startAsyncWords(false, out_words.data(), out_words.size(), cb, ctx);
    }

    bool transmitAsync(std::span<const uint32_t> words, AsyncCallback cb, void* ctx) {
        return startAsyncWords(true, const_cast<uint32_t*>(words.data()), words.size(), cb, ctx);
    }
}

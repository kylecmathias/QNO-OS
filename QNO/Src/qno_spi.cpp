#include "qno_spi.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <climits>
#include <cstring>

#include "stm32u5xx_hal.h"
#include "spi.h"

namespace {
    //binary semaphore used as bus lock so async DMA ISR can release it via postFromISR()
    QNO::Semaphore spi2_bus_sem{};
    QNO::Semaphore spi2_sync_done_sem{};
    QNO::Semaphore spi2_async_done_sem{};

    bool spi2_initialized = false;
    bool spi2_cfg_valid = false;
    QNO::SPI::Config spi2_active_cfg{};

    //DMA transfer tracking shared between task and SPI2/GPDMA1 ISRs
    std::atomic<bool> sync_dma_active{false};
    std::atomic<bool> sync_dma_ok{false};

    std::atomic<bool> async_in_flight{false};
    std::atomic<bool> async_last_ok{true};
    GPIO_TypeDef* async_cs_port = nullptr;
    uint16_t async_cs_mask = 0U;
    GPIO_PinState async_cs_idle = GPIO_PIN_SET;
    QNO::SPI::AsyncCallback async_cb = nullptr;
    void* async_ctx = nullptr;

    //static DMA fill buffer for blocking read() with explicit fill_byte
    alignas(4) uint8_t dma_fill_buf[256]{};

    constexpr bool isValidCsPin(QNO::Pins pin) {
        const auto idx = static_cast<size_t>(pin);
        if (idx >= static_cast<size_t>(QNO::Pins::COUNT)) return false;
        //reject SPI2 bus pins (D11=MOSI, D12=MISO, D13=SCK)
        if (pin == QNO::Pins::D11 || pin == QNO::Pins::D12 || pin == QNO::Pins::D13) return false;
        return true;
    }

    constexpr uint32_t toHalPolarity(QNO::SPI::Mode mode) {
        return (mode == QNO::SPI::Mode::MODE2 || mode == QNO::SPI::Mode::MODE3) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
    }

    constexpr uint32_t toHalPhase(QNO::SPI::Mode mode) {
        return (mode == QNO::SPI::Mode::MODE1 || mode == QNO::SPI::Mode::MODE3) ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
    }

    constexpr uint32_t toHalFirstBit(QNO::SPI::BitOrder order) {
        return (order == QNO::SPI::BitOrder::LSB_FIRST) ? SPI_FIRSTBIT_LSB : SPI_FIRSTBIT_MSB;
    }

    constexpr uint32_t toHalPrescaler(QNO::SPI::Prescaler p) {
        switch (p) {
            case QNO::SPI::Prescaler::DIV2: return SPI_BAUDRATEPRESCALER_2;
            case QNO::SPI::Prescaler::DIV4: return SPI_BAUDRATEPRESCALER_4;
            case QNO::SPI::Prescaler::DIV8: return SPI_BAUDRATEPRESCALER_8;
            case QNO::SPI::Prescaler::DIV16: return SPI_BAUDRATEPRESCALER_16;
            case QNO::SPI::Prescaler::DIV32: return SPI_BAUDRATEPRESCALER_32;
            case QNO::SPI::Prescaler::DIV64: return SPI_BAUDRATEPRESCALER_64;
            case QNO::SPI::Prescaler::DIV128: return SPI_BAUDRATEPRESCALER_128;
            case QNO::SPI::Prescaler::DIV256: return SPI_BAUDRATEPRESCALER_256;
            default: return SPI_BAUDRATEPRESCALER_16;
        }
    }

    constexpr bool sameWireConfig(const QNO::SPI::Config& a, const QNO::SPI::Config& b) {
        return a.mode == b.mode && a.prescaler == b.prescaler && a.bit_order == b.bit_order;
    }

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    bool hasTxDma() { return hspi2.hdmatx != nullptr; }
    bool hasRxDma() { return hspi2.hdmarx != nullptr; }

    //caller must hold spi2_bus_sem
    bool applyBusConfig(const QNO::SPI::Config& cfg) {
        if (spi2_cfg_valid && sameWireConfig(spi2_active_cfg, cfg)) return true;

        hspi2.Init.Mode = SPI_MODE_MASTER;
        hspi2.Init.Direction = SPI_DIRECTION_2LINES;
        hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
        hspi2.Init.CLKPolarity = toHalPolarity(cfg.mode);
        hspi2.Init.CLKPhase = toHalPhase(cfg.mode);
        hspi2.Init.NSS = SPI_NSS_SOFT;
        hspi2.Init.BaudRatePrescaler = toHalPrescaler(cfg.prescaler);
        hspi2.Init.FirstBit = toHalFirstBit(cfg.bit_order);
        hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

        if (HAL_SPI_Init(&hspi2) != HAL_OK) {
            spi2_cfg_valid = false;
            return false;
        }
        spi2_active_cfg = cfg;
        spi2_cfg_valid = true;
        return true;
    }

    void completeSpi2FromISR(bool ok) {
        if (sync_dma_active.exchange(false, std::memory_order_acq_rel)) {
            sync_dma_ok.store(ok, std::memory_order_release);
            spi2_sync_done_sem.postFromISR();
            return;
        }

        if (async_in_flight.exchange(false, std::memory_order_acq_rel)) {
            if (async_cs_port != nullptr) {
                HAL_GPIO_WritePin(async_cs_port, async_cs_mask, async_cs_idle);
            }
            const auto cb = async_cb;
            void* ctx = async_ctx;
            async_cs_port = nullptr;
            async_cb = nullptr;
            async_ctx = nullptr;

            async_last_ok.store(ok, std::memory_order_release);
            spi2_bus_sem.postFromISR();
            spi2_async_done_sem.postFromISR();
            if (cb != nullptr) cb(ok, ctx);
        }
    }

    bool waitSyncDma(uint32_t timeout_ms) {
        if (!spi2_sync_done_sem.wait(clampTimeout(timeout_ms))) {
            sync_dma_active.store(false, std::memory_order_release);
            HAL_SPI_Abort(&hspi2);
            return false;
        }
        return sync_dma_ok.load(std::memory_order_acquire);
    }

    bool runSegment(const QNO::SPI::Segment& seg, uint32_t timeout_ms) {
        const bool has_tx = !seg.tx.empty();
        const bool has_rx = !seg.rx.empty();
        if (!has_tx && !has_rx) return true;

        //full-duplex segment requires equal lengths
        if (has_tx && has_rx) {
            QNO_CHECK_CRITICAL(seg.tx.size() == seg.rx.size(), "SPI::transact: tx/rx segment length mismatch", false);
            if (seg.tx.size() != seg.rx.size()) return false;

            const bool use_dma = (seg.tx.size() > QNO::SPI::DMA_THRESHOLD_BYTES) && hasTxDma() && hasRxDma();
            size_t off = 0U;
            while (off < seg.tx.size()) {
                const size_t rem = seg.tx.size() - off;
                const uint16_t chunk = (rem > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(rem);
                if (use_dma) {
                    (void)spi2_sync_done_sem.wait(QNO::NO_WAIT);
                    sync_dma_ok.store(false, std::memory_order_relaxed);
                    sync_dma_active.store(true, std::memory_order_release);
                    if (HAL_SPI_TransmitReceive_DMA(&hspi2, seg.tx.data() + off, seg.rx.data() + off, chunk) != HAL_OK) {
                        sync_dma_active.store(false, std::memory_order_release);
                        return false;
                    }
                    if (!waitSyncDma(timeout_ms)) return false;
                } else {
                    if (HAL_SPI_TransmitReceive(&hspi2, seg.tx.data() + off, seg.rx.data() + off, chunk, timeout_ms) != HAL_OK) {
                        return false;
                    }
                }
                off += chunk;
            }
            return true;
        }

        //TX-only segment
        if (has_tx) {
            const bool use_dma = (seg.tx.size() > QNO::SPI::DMA_THRESHOLD_BYTES) && hasTxDma();
            size_t off = 0U;
            while (off < seg.tx.size()) {
                const size_t rem = seg.tx.size() - off;
                const uint16_t chunk = (rem > 0xFFFFU) ? 0xFFFFU : static_cast<uint16_t>(rem);
                if (use_dma) {
                    (void)spi2_sync_done_sem.wait(QNO::NO_WAIT);
                    sync_dma_ok.store(false, std::memory_order_relaxed);
                    sync_dma_active.store(true, std::memory_order_release);
                    if (HAL_SPI_Transmit_DMA(&hspi2, seg.tx.data() + off, chunk) != HAL_OK) {
                        sync_dma_active.store(false, std::memory_order_release);
                        return false;
                    }
                    if (!waitSyncDma(timeout_ms)) return false;
                } else {
                    if (HAL_SPI_Transmit(&hspi2, seg.tx.data() + off, chunk, timeout_ms) != HAL_OK) {
                        return false;
                    }
                }
                off += chunk;
            }
            return true;
        }

        //RX-only segment: clock explicit fill_byte on MOSI via chunked TransmitReceive
        const bool use_dma = (seg.rx.size() > QNO::SPI::DMA_THRESHOLD_BYTES) && hasTxDma() && hasRxDma();
        std::memset(dma_fill_buf, seg.fill_byte, sizeof(dma_fill_buf));
        size_t off = 0U;
        while (off < seg.rx.size()) {
            const size_t rem = seg.rx.size() - off;
            const uint16_t chunk = (rem > sizeof(dma_fill_buf)) ? static_cast<uint16_t>(sizeof(dma_fill_buf)) : static_cast<uint16_t>(rem);
            if (use_dma) {
                (void)spi2_sync_done_sem.wait(QNO::NO_WAIT);
                sync_dma_ok.store(false, std::memory_order_relaxed);
                sync_dma_active.store(true, std::memory_order_release);
                if (HAL_SPI_TransmitReceive_DMA(&hspi2, dma_fill_buf, seg.rx.data() + off, chunk) != HAL_OK) {
                    sync_dma_active.store(false, std::memory_order_release);
                    return false;
                }
                if (!waitSyncDma(timeout_ms)) return false;
            } else {
                if (HAL_SPI_TransmitReceive(&hspi2, dma_fill_buf, seg.rx.data() + off, chunk, timeout_ms) != HAL_OK) {
                    return false;
                }
            }
            off += chunk;
        }
        return true;
    }

    enum class AsyncOp : uint8_t { TX, RX, TXRX };

    bool startAsyncTransfer(QNO::Pins cs, const QNO::SPI::Config& cfg, AsyncOp op,
                            std::span<const uint8_t> tx, std::span<uint8_t> rx,
                            QNO::SPI::AsyncCallback cb, void* ctx) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::Device::*Async: cannot be called from ISR");
        QNO_CHECK_CRITICAL(spi2_initialized, "SPI::Device::*Async: SPI not initialized", false);
        if (!spi2_initialized) return false;

        size_t len = 0U;
        if (op == AsyncOp::TX) {
            len = tx.size();
            QNO_CHECK_CRITICAL(hasTxDma(), "SPI::Device::writeAsync: SPI2 TX DMA not configured", false);
            if (!hasTxDma()) return false;
        } else if (op == AsyncOp::RX) {
            len = rx.size();
            QNO_CHECK_CRITICAL(hasRxDma(), "SPI::Device::readAsync: SPI2 RX DMA not configured", false);
            if (!hasRxDma()) return false;
        } else {
            QNO_CHECK_CRITICAL(tx.size() == rx.size(), "SPI::Device::transferAsync: tx/rx length mismatch", false);
            QNO_CHECK_CRITICAL(hasTxDma() && hasRxDma(), "SPI::Device::transferAsync: SPI2 DMA not configured", false);
            if (tx.size() != rx.size() || !hasTxDma() || !hasRxDma()) return false;
            len = tx.size();
        }

        if (len == 0U) {
            if (cb != nullptr) cb(true, ctx);
            return true;
        }
        QNO_CHECK_CRITICAL(len <= 0xFFFFU, "SPI::Device::*Async: transfer exceeds 65535 B DMA limit", false);
        if (len > 0xFFFFU) return false;

        //non-blocking acquire of SPI2 bus lock
        if (!spi2_bus_sem.wait(QNO::NO_WAIT)) return false;

        if (!applyBusConfig(cfg)) {
            spi2_bus_sem.post();
            return false;
        }

        const auto raw = QNO::GPIO::getRaw(cs);
        async_cs_port = raw.port;
        async_cs_mask = raw.mask;
        async_cs_idle = cfg.cs_active_low ? GPIO_PIN_SET : GPIO_PIN_RESET;
        async_cb = cb;
        async_ctx = ctx;
        (void)spi2_async_done_sem.wait(QNO::NO_WAIT);
        async_last_ok.store(false, std::memory_order_relaxed);
        async_in_flight.store(true, std::memory_order_release);

        const GPIO_PinState active_state = cfg.cs_active_low ? GPIO_PIN_RESET : GPIO_PIN_SET;
        HAL_GPIO_WritePin(async_cs_port, async_cs_mask, active_state);

        HAL_StatusTypeDef st = HAL_ERROR;
        const uint16_t size16 = static_cast<uint16_t>(len);
        if (op == AsyncOp::TX) {
            st = HAL_SPI_Transmit_DMA(&hspi2, tx.data(), size16);
        } else if (op == AsyncOp::RX) {
            st = HAL_SPI_Receive_DMA(&hspi2, rx.data(), size16);
        } else {
            st = HAL_SPI_TransmitReceive_DMA(&hspi2, tx.data(), rx.data(), size16);
        }

        if (st != HAL_OK) {
            async_in_flight.store(false, std::memory_order_release);
            HAL_GPIO_WritePin(async_cs_port, async_cs_mask, async_cs_idle);
            async_cs_port = nullptr;
            async_cb = nullptr;
            async_ctx = nullptr;
            spi2_bus_sem.post();
            return false;
        }
        return true;
    }
}

//shared SPI2 DMA/IRQ callbacks (TxRx and Error are dispatched from qno_rail.cpp on SPI2)
extern "C" void qno_spi2_txrx_cplt_isr() {
    completeSpi2FromISR(true);
}

extern "C" void qno_spi2_error_isr() {
    completeSpi2FromISR(false);
}

extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (hspi == nullptr || hspi->Instance != SPI2) return;
    completeSpi2FromISR(true);
}

extern "C" void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (hspi == nullptr || hspi->Instance != SPI2) return;
    completeSpi2FromISR(true);
}

namespace QNO::SPI {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::init: cannot be called from ISR");
        spi2_bus_sem.init(1U, 1U);
        spi2_sync_done_sem.init(1U, 0U);
        spi2_async_done_sem.init(1U, 0U);
        spi2_initialized = true;
        spi2_cfg_valid = false;
        sync_dma_active.store(false, std::memory_order_relaxed);
        async_in_flight.store(false, std::memory_order_relaxed);
        async_last_ok.store(true, std::memory_order_relaxed);
        async_cs_port = nullptr;
        async_cb = nullptr;
        async_ctx = nullptr;
        applyBusConfig(Config{});
    }

    bool isBusy() {
        return async_in_flight.load(std::memory_order_acquire);
    }

    bool waitDone(uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::waitDone: cannot be called from ISR");
        if (!async_in_flight.load(std::memory_order_acquire)) {
            return async_last_ok.load(std::memory_order_acquire);
        }
        if (!spi2_async_done_sem.wait(clampTimeout(timeout_ms))) {
            return false;
        }
        return async_last_ok.load(std::memory_order_acquire);
    }

    void abort() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::abort: cannot be called from ISR");
        if (!async_in_flight.exchange(false, std::memory_order_acq_rel)) return;

        HAL_SPI_Abort(&hspi2);
        if (async_cs_port != nullptr) {
            HAL_GPIO_WritePin(async_cs_port, async_cs_mask, async_cs_idle);
        }
        async_cs_port = nullptr;
        async_cb = nullptr;
        async_ctx = nullptr;
        async_last_ok.store(false, std::memory_order_release);
        spi2_bus_sem.post();
        spi2_async_done_sem.post();
    }

    Device::Device(QNO::Pins cs, Config cfg) {
        open(cs, cfg);
    }

    Device::~Device() {
        close();
    }

    bool Device::open(QNO::Pins cs, Config cfg) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::Device::open: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidCsPin(cs), "SPI::Device::open: invalid or SPI2-reserved CS pin", false);
        if (!isValidCsPin(cs)) return false;

        if (open_) close();

        const auto idle_level = cfg.cs_active_low ? QNO::GPIO::Logic::HIGH : QNO::GPIO::Logic::LOW;
        QNO::GPIO::initOut(cs, QNO::GPIO::OutputMode::PUSHPULL, idle_level, QNO::GPIO::Speed::VERY_HIGH);

        cs_ = cs;
        cfg_ = cfg;
        open_ = true;
        return true;
    }

    void Device::close() {
        if (!open_) return;
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::Device::close: cannot be called from ISR");

        //if this device owns an in-flight async transfer, abort cleanly before releasing CS
        const auto raw = QNO::GPIO::getRaw(cs_);
        if (async_in_flight.load(std::memory_order_acquire) &&
            async_cs_port == raw.port && async_cs_mask == raw.mask) {
            QNO::SPI::abort();
        }

        const auto idle_level = cfg_.cs_active_low ? QNO::GPIO::Logic::HIGH : QNO::GPIO::Logic::LOW;
        QNO::GPIO::digitalOut(cs_, idle_level);
        QNO::GPIO::release(cs_);

        cs_ = QNO::Pins::COUNT;
        open_ = false;
    }

    bool Device::isOpen() const { return open_; }
    QNO::Pins Device::csPin() const { return cs_; }
    const Config& Device::config() const { return cfg_; }

    bool Device::transact(std::span<const Segment> segments, uint32_t timeout_ms) const {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SPI::Device::transact: cannot be called from ISR");
        QNO_CHECK_CRITICAL(spi2_initialized, "SPI::Device::transact: SPI not initialized", false);
        QNO_CHECK_CRITICAL(open_, "SPI::Device::transact: device not open", false);
        if (!spi2_initialized || !open_) return false;
        if (segments.empty()) return true;

        if (!spi2_bus_sem.wait(clampTimeout(timeout_ms))) return false;

        if (!applyBusConfig(cfg_)) {
            spi2_bus_sem.post();
            return false;
        }

        const auto active_level = cfg_.cs_active_low ? QNO::GPIO::Logic::LOW : QNO::GPIO::Logic::HIGH;
        const auto idle_level = cfg_.cs_active_low ? QNO::GPIO::Logic::HIGH : QNO::GPIO::Logic::LOW;

        QNO::GPIO::digitalOut(cs_, active_level);
        bool ok = true;
        for (const auto& seg : segments) {
            if (!runSegment(seg, timeout_ms)) {
                ok = false;
                break;
            }
        }
        QNO::GPIO::digitalOut(cs_, idle_level);
        spi2_bus_sem.post();
        return ok;
    }

    bool Device::transfer(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms) const {
        const Segment seg{ .tx = tx, .rx = rx };
        return transact(std::span<const Segment>(&seg, 1U), timeout_ms);
    }

    bool Device::write(std::span<const uint8_t> tx, uint32_t timeout_ms) const {
        const Segment seg{ .tx = tx };
        return transact(std::span<const Segment>(&seg, 1U), timeout_ms);
    }

    bool Device::read(std::span<uint8_t> rx, uint8_t fill_byte, uint32_t timeout_ms) const {
        const Segment seg{ .rx = rx, .fill_byte = fill_byte };
        return transact(std::span<const Segment>(&seg, 1U), timeout_ms);
    }

    bool Device::writeThenRead(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms) const {
        const Segment segs[2] = {
            { .tx = tx },
            { .rx = rx }
        };
        return transact(segs, timeout_ms);
    }

    bool Device::writeThenWrite(std::span<const uint8_t> first, std::span<const uint8_t> second, uint32_t timeout_ms) const {
        const Segment segs[2] = {
            { .tx = first },
            { .tx = second }
        };
        return transact(segs, timeout_ms);
    }

    bool Device::transferByte(uint8_t tx, uint8_t& rx, uint32_t timeout_ms) const {
        return transfer(std::span<const uint8_t>(&tx, 1U), std::span<uint8_t>(&rx, 1U), timeout_ms);
    }

    bool Device::transferAsync(std::span<const uint8_t> tx, std::span<uint8_t> rx, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "SPI::Device::transferAsync: device not open", false);
        if (!open_) return false;
        return startAsyncTransfer(cs_, cfg_, AsyncOp::TXRX, tx, rx, cb, ctx);
    }

    bool Device::writeAsync(std::span<const uint8_t> tx, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "SPI::Device::writeAsync: device not open", false);
        if (!open_) return false;
        return startAsyncTransfer(cs_, cfg_, AsyncOp::TX, tx, {}, cb, ctx);
    }

    bool Device::readAsync(std::span<uint8_t> rx, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "SPI::Device::readAsync: device not open", false);
        if (!open_) return false;
        return startAsyncTransfer(cs_, cfg_, AsyncOp::RX, {}, rx, cb, ctx);
    }
}

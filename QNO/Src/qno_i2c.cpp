#include "qno_i2c.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"
#include "qno_time.hpp"

#include <atomic>
#include <climits>

#include "stm32u5xx_hal.h"
#include "i2c.h"

namespace {
    inline constexpr size_t BUS_COUNT = 2U;

    //STM32U585 I2C TIMINGR values for 160 MHz PCLK1 (analog filter on, digital filter 0)
    inline constexpr uint32_t TIMING_100K = 0x30909DECU;
    inline constexpr uint32_t TIMING_400K = 0x10803E7CU;
    inline constexpr uint32_t TIMING_1M = 0x0060325FU;

    struct BusState {
        QNO::Semaphore bus_sem{}; //binary semaphore so async ISR can release via postFromISR()
        QNO::Semaphore sync_done_sem{};
        QNO::Semaphore async_done_sem{};
        bool initialized = false;
        QNO::I2C::Speed speed = QNO::I2C::Speed::STANDARD_100K;

        std::atomic<bool> sync_dma_active{false};
        std::atomic<bool> sync_dma_ok{false};

        std::atomic<bool> async_in_flight{false};
        std::atomic<bool> async_last_ok{true};
        uint16_t async_dev_addr = 0U;
        QNO::I2C::AsyncCallback async_cb = nullptr;
        void* async_ctx = nullptr;
    };

    BusState g_bus[BUS_COUNT]{};

    constexpr bool isValidBus(QNO::I2C::Bus bus) {
        return static_cast<size_t>(bus) < BUS_COUNT;
    }

    constexpr bool isValidAddr7(uint8_t addr7) {
        return addr7 <= 0x7FU;
    }

    constexpr uint16_t toHalAddr(uint8_t addr7) {
        return static_cast<uint16_t>(addr7) << 1U;
    }

    constexpr uint16_t toHalRegSize(QNO::I2C::RegSize s) {
        return (s == QNO::I2C::RegSize::BITS_16) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    }

    constexpr uint32_t toHalTiming(QNO::I2C::Speed s) {
        switch (s) {
            case QNO::I2C::Speed::STANDARD_100K: return TIMING_100K;
            case QNO::I2C::Speed::FAST_400K: return TIMING_400K;
            case QNO::I2C::Speed::FAST_PLUS_1M: return TIMING_1M;
            default: return TIMING_100K;
        }
    }

    I2C_HandleTypeDef* handleFor(QNO::I2C::Bus bus) {
        return (bus == QNO::I2C::Bus::BUS4) ? &hi2c4 : &hi2c2;
    }

    int busIndexFromHandle(const I2C_HandleTypeDef* hi2c) {
        if (hi2c == nullptr) return -1;
        if (hi2c->Instance == I2C2) return 0;
        if (hi2c->Instance == I2C4) return 1;
        return -1;
    }

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    void busyDelayUs(uint32_t us) {
#if defined(__arm__) || defined(__thumb__)
        const uint64_t t0 = QNO::Time::micros();
        while ((QNO::Time::micros() - t0) < static_cast<uint64_t>(us)) {}
#else
        (void)us;
#endif
    }

    void completeBusFromISR(const I2C_HandleTypeDef* hi2c, bool ok) {
        const int idx = busIndexFromHandle(hi2c);
        if (idx < 0) return;
        auto& st = g_bus[idx];

        if (st.sync_dma_active.exchange(false, std::memory_order_acq_rel)) {
            st.sync_dma_ok.store(ok, std::memory_order_release);
            st.sync_done_sem.postFromISR();
            return;
        }

        if (st.async_in_flight.exchange(false, std::memory_order_acq_rel)) {
            const auto cb = st.async_cb;
            void* ctx = st.async_ctx;
            st.async_cb = nullptr;
            st.async_ctx = nullptr;
            st.async_dev_addr = 0U;

            st.async_last_ok.store(ok, std::memory_order_release);
            st.bus_sem.postFromISR();
            st.async_done_sem.postFromISR();
            if (cb != nullptr) cb(ok, ctx);
        }
    }

    bool waitSyncDma(BusState& st, I2C_HandleTypeDef* hi2c, uint16_t dev_addr, uint32_t timeout_ms) {
        if (!st.sync_done_sem.wait(clampTimeout(timeout_ms))) {
            st.sync_dma_active.store(false, std::memory_order_release);
            HAL_I2C_Master_Abort_IT(hi2c, dev_addr);
            return false;
        }
        return st.sync_dma_ok.load(std::memory_order_acquire);
    }

    enum class AsyncOp : uint8_t { WRITE, READ, WRITE_REG, READ_REG };

    bool startAsync(QNO::I2C::Bus bus, uint8_t addr7, AsyncOp op,
                    uint16_t reg, QNO::I2C::RegSize reg_size,
                    std::span<const uint8_t> tx, std::span<uint8_t> rx,
                    QNO::I2C::AsyncCallback cb, void* ctx) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::*Async: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::*Async: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::*Async: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::*Async: I2C not initialized", false);
        if (!st.initialized) return false;

        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const bool is_tx = (op == AsyncOp::WRITE || op == AsyncOp::WRITE_REG);
        const size_t len = is_tx ? tx.size() : rx.size();

        if (is_tx) {
            QNO_CHECK_CRITICAL(hi2c->hdmatx != nullptr, "I2C::*Async: TX DMA not configured", false);
            if (hi2c->hdmatx == nullptr) return false;
        } else {
            QNO_CHECK_CRITICAL(hi2c->hdmarx != nullptr, "I2C::*Async: RX DMA not configured", false);
            if (hi2c->hdmarx == nullptr) return false;
        }

        if (len == 0U) {
            if (cb != nullptr) cb(true, ctx);
            return true;
        }
        QNO_CHECK_CRITICAL(len <= 0xFFFFU, "I2C::*Async: transfer exceeds 65535 B DMA limit", false);
        if (len > 0xFFFFU) return false;

        if (!st.bus_sem.wait(QNO::NO_WAIT)) return false;

        const uint16_t dev_addr = toHalAddr(addr7);
        const uint16_t size16 = static_cast<uint16_t>(len);
        st.async_dev_addr = dev_addr;
        st.async_cb = cb;
        st.async_ctx = ctx;
        (void)st.async_done_sem.wait(QNO::NO_WAIT);
        st.async_last_ok.store(false, std::memory_order_relaxed);
        st.async_in_flight.store(true, std::memory_order_release);

        HAL_StatusTypeDef hal_st = HAL_ERROR;
        if (op == AsyncOp::WRITE) {
            hal_st = HAL_I2C_Master_Transmit_DMA(hi2c, dev_addr, const_cast<uint8_t*>(tx.data()), size16);
        } else if (op == AsyncOp::READ) {
            hal_st = HAL_I2C_Master_Receive_DMA(hi2c, dev_addr, rx.data(), size16);
        } else if (op == AsyncOp::WRITE_REG) {
            hal_st = HAL_I2C_Mem_Write_DMA(hi2c, dev_addr, reg, toHalRegSize(reg_size), const_cast<uint8_t*>(tx.data()), size16);
        } else {
            hal_st = HAL_I2C_Mem_Read_DMA(hi2c, dev_addr, reg, toHalRegSize(reg_size), rx.data(), size16);
        }

        if (hal_st != HAL_OK) {
            st.async_in_flight.store(false, std::memory_order_release);
            st.async_cb = nullptr;
            st.async_ctx = nullptr;
            st.async_dev_addr = 0U;
            st.bus_sem.post();
            return false;
        }
        return true;
    }
}

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c) { completeBusFromISR(hi2c, true); }
extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c) { completeBusFromISR(hi2c, true); }
extern "C" void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef* hi2c) { completeBusFromISR(hi2c, true); }
extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef* hi2c) { completeBusFromISR(hi2c, true); }
extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c) { completeBusFromISR(hi2c, false); }

namespace QNO::I2C {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::init: cannot be called from ISR");
        for (auto& st : g_bus) {
            st.bus_sem.init(1U, 1U);
            st.sync_done_sem.init(1U, 0U);
            st.async_done_sem.init(1U, 0U);
            st.initialized = true;
            st.speed = Speed::STANDARD_100K;
            st.sync_dma_active.store(false, std::memory_order_relaxed);
            st.async_in_flight.store(false, std::memory_order_relaxed);
            st.async_last_ok.store(true, std::memory_order_relaxed);
            st.async_dev_addr = 0U;
            st.async_cb = nullptr;
            st.async_ctx = nullptr;
        }
    }

    bool setSpeed(Bus bus, Speed speed, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::setSpeed: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::setSpeed: invalid bus", false);
        if (!isValidBus(bus)) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::setSpeed: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        if (st.speed == speed) {
            st.bus_sem.post();
            return true;
        }

        I2C_HandleTypeDef* hi2c = handleFor(bus);
        hi2c->Init.Timing = toHalTiming(speed);
        const bool ok = (HAL_I2C_Init(hi2c) == HAL_OK) &&
                        (HAL_I2CEx_ConfigAnalogFilter(hi2c, I2C_ANALOGFILTER_ENABLE) == HAL_OK) &&
                        (HAL_I2CEx_ConfigDigitalFilter(hi2c, 0U) == HAL_OK);
        if (ok) st.speed = speed;
        st.bus_sem.post();
        return ok;
    }

    bool probe(Bus bus, uint8_t addr7, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::probe: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::probe: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::probe: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::probe: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        const bool ok = (HAL_I2C_IsDeviceReady(handleFor(bus), toHalAddr(addr7), 2U, timeout_ms) == HAL_OK);
        st.bus_sem.post();
        return ok;
    }

    size_t scan(Bus bus, std::span<uint8_t> out_addrs, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::scan: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::scan: invalid bus", 0U);
        if (!isValidBus(bus)) return 0U;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::scan: I2C not initialized", 0U);
        if (!st.initialized) return 0U;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return 0U;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        size_t found = 0U;
        for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
            if (HAL_I2C_IsDeviceReady(hi2c, toHalAddr(addr), 1U, timeout_ms) == HAL_OK) {
                if (found < out_addrs.size()) out_addrs[found] = addr;
                ++found;
            }
        }
        st.bus_sem.post();
        return found;
    }

    bool recover(Bus bus) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::recover: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::recover: invalid bus", false);
        if (!isValidBus(bus)) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::recover: I2C not initialized", false);
        if (!st.initialized) return false;

        if (st.async_in_flight.load(std::memory_order_acquire)) abort(bus);
        if (!st.bus_sem.wait(clampTimeout(DEFAULT_TIMEOUT_MS))) return false;

        I2C_HandleTypeDef* hi2c = handleFor(bus);
        HAL_I2C_DeInit(hi2c);

        //bit-bang 9 SCL pulses + STOP condition on bus pins to release any stuck slave
        GPIO_TypeDef* port = (bus == Bus::BUS4) ? GPIOD : GPIOB;
        const uint16_t scl = (bus == Bus::BUS4) ? GPIO_PIN_12 : GPIO_PIN_10;
        const uint16_t sda = (bus == Bus::BUS4) ? GPIO_PIN_13 : GPIO_PIN_11;

        GPIO_InitTypeDef gpio{};
        gpio.Pin = scl | sda;
        gpio.Mode = GPIO_MODE_OUTPUT_OD;
        gpio.Pull = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(port, &gpio);

        HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
        busyDelayUs(5U);
        for (int i = 0; i < 9; ++i) {
            HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET);
            busyDelayUs(5U);
            HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
            busyDelayUs(5U);
        }
        //generate STOP: SDA low -> SCL high -> SDA high
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET);
        busyDelayUs(5U);
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
        busyDelayUs(5U);
        HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
        busyDelayUs(5U);

        hi2c->Init.Timing = toHalTiming(st.speed);
        const bool ok = (HAL_I2C_Init(hi2c) == HAL_OK) &&
                        (HAL_I2CEx_ConfigAnalogFilter(hi2c, I2C_ANALOGFILTER_ENABLE) == HAL_OK) &&
                        (HAL_I2CEx_ConfigDigitalFilter(hi2c, 0U) == HAL_OK);
        st.bus_sem.post();
        return ok;
    }

    bool isBusy(Bus bus) {
        if (!isValidBus(bus)) return false;
        return g_bus[static_cast<size_t>(bus)].async_in_flight.load(std::memory_order_acquire);
    }

    bool waitDone(Bus bus, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::waitDone: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::waitDone: invalid bus", false);
        if (!isValidBus(bus)) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        if (!st.async_in_flight.load(std::memory_order_acquire)) {
            return st.async_last_ok.load(std::memory_order_acquire);
        }
        if (!st.async_done_sem.wait(clampTimeout(timeout_ms))) return false;
        return st.async_last_ok.load(std::memory_order_acquire);
    }

    void abort(Bus bus) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::abort: cannot be called from ISR");
        if (!isValidBus(bus)) return;

        auto& st = g_bus[static_cast<size_t>(bus)];
        if (!st.async_in_flight.exchange(false, std::memory_order_acq_rel)) return;

        HAL_I2C_Master_Abort_IT(handleFor(bus), st.async_dev_addr);
        st.async_dev_addr = 0U;
        st.async_cb = nullptr;
        st.async_ctx = nullptr;
        st.async_last_ok.store(false, std::memory_order_release);
        st.bus_sem.post();
        st.async_done_sem.post();
    }

    bool write(Bus bus, uint8_t addr7, std::span<const uint8_t> data, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::write: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::write: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::write: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;
        if (data.empty()) return true;
        QNO_CHECK_CRITICAL(data.size() <= 0xFFFFU, "I2C::write: payload exceeds 65535 B", false);
        if (data.size() > 0xFFFFU) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::write: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const uint16_t dev_addr = toHalAddr(addr7);
        const uint16_t size16 = static_cast<uint16_t>(data.size());
        bool ok = false;

        if (data.size() > DMA_THRESHOLD_BYTES && hi2c->hdmatx != nullptr) {
            (void)st.sync_done_sem.wait(QNO::NO_WAIT);
            st.sync_dma_ok.store(false, std::memory_order_relaxed);
            st.sync_dma_active.store(true, std::memory_order_release);
            if (HAL_I2C_Master_Transmit_DMA(hi2c, dev_addr, const_cast<uint8_t*>(data.data()), size16) == HAL_OK) {
                ok = waitSyncDma(st, hi2c, dev_addr, timeout_ms);
            } else {
                st.sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_I2C_Master_Transmit(hi2c, dev_addr, const_cast<uint8_t*>(data.data()), size16, timeout_ms) == HAL_OK);
        }

        st.bus_sem.post();
        return ok;
    }

    bool read(Bus bus, uint8_t addr7, std::span<uint8_t> out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::read: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::read: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::read: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;
        if (out.empty()) return true;
        QNO_CHECK_CRITICAL(out.size() <= 0xFFFFU, "I2C::read: buffer exceeds 65535 B", false);
        if (out.size() > 0xFFFFU) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::read: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const uint16_t dev_addr = toHalAddr(addr7);
        const uint16_t size16 = static_cast<uint16_t>(out.size());
        bool ok = false;

        if (out.size() > DMA_THRESHOLD_BYTES && hi2c->hdmarx != nullptr) {
            (void)st.sync_done_sem.wait(QNO::NO_WAIT);
            st.sync_dma_ok.store(false, std::memory_order_relaxed);
            st.sync_dma_active.store(true, std::memory_order_release);
            if (HAL_I2C_Master_Receive_DMA(hi2c, dev_addr, out.data(), size16) == HAL_OK) {
                ok = waitSyncDma(st, hi2c, dev_addr, timeout_ms);
            } else {
                st.sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_I2C_Master_Receive(hi2c, dev_addr, out.data(), size16, timeout_ms) == HAL_OK);
        }

        st.bus_sem.post();
        return ok;
    }

    bool writeRead(Bus bus, uint8_t addr7, std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::writeRead: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::writeRead: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::writeRead: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;

        if (tx.empty()) return read(bus, addr7, rx, timeout_ms);
        if (rx.empty()) return write(bus, addr7, tx, timeout_ms);

        //1- or 2-byte command prefixes map directly to hardware repeated-START Mem_Read
        if (tx.size() == 1U) return readReg(bus, addr7, tx[0], rx, RegSize::BITS_8, timeout_ms);
        if (tx.size() == 2U) {
            const uint16_t reg16 = (static_cast<uint16_t>(tx[0]) << 8U) | tx[1];
            return readReg(bus, addr7, reg16, rx, RegSize::BITS_16, timeout_ms);
        }

        QNO_CHECK_CRITICAL(tx.size() <= 0xFFFFU && rx.size() <= 0xFFFFU, "I2C::writeRead: transfer exceeds 65535 B", false);
        if (tx.size() > 0xFFFFU || rx.size() > 0xFFFFU) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::writeRead: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const uint16_t dev_addr = toHalAddr(addr7);
        bool ok = (HAL_I2C_Master_Transmit(hi2c, dev_addr, const_cast<uint8_t*>(tx.data()), static_cast<uint16_t>(tx.size()), timeout_ms) == HAL_OK);
        if (ok) {
            if (rx.size() > DMA_THRESHOLD_BYTES && hi2c->hdmarx != nullptr) {
                (void)st.sync_done_sem.wait(QNO::NO_WAIT);
                st.sync_dma_ok.store(false, std::memory_order_relaxed);
                st.sync_dma_active.store(true, std::memory_order_release);
                if (HAL_I2C_Master_Receive_DMA(hi2c, dev_addr, rx.data(), static_cast<uint16_t>(rx.size())) == HAL_OK) {
                    ok = waitSyncDma(st, hi2c, dev_addr, timeout_ms);
                } else {
                    st.sync_dma_active.store(false, std::memory_order_release);
                    ok = false;
                }
            } else {
                ok = (HAL_I2C_Master_Receive(hi2c, dev_addr, rx.data(), static_cast<uint16_t>(rx.size()), timeout_ms) == HAL_OK);
            }
        }
        st.bus_sem.post();
        return ok;
    }

    bool writeReg(Bus bus, uint8_t addr7, uint16_t reg, std::span<const uint8_t> data, RegSize reg_size, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::writeReg: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::writeReg: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::writeReg: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;
        if (data.empty()) return true;
        QNO_CHECK_CRITICAL(data.size() <= 0xFFFFU, "I2C::writeReg: payload exceeds 65535 B", false);
        if (data.size() > 0xFFFFU) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::writeReg: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const uint16_t dev_addr = toHalAddr(addr7);
        const uint16_t mem_sz = toHalRegSize(reg_size);
        const uint16_t size16 = static_cast<uint16_t>(data.size());
        bool ok = false;

        if (data.size() > DMA_THRESHOLD_BYTES && hi2c->hdmatx != nullptr) {
            (void)st.sync_done_sem.wait(QNO::NO_WAIT);
            st.sync_dma_ok.store(false, std::memory_order_relaxed);
            st.sync_dma_active.store(true, std::memory_order_release);
            if (HAL_I2C_Mem_Write_DMA(hi2c, dev_addr, reg, mem_sz, const_cast<uint8_t*>(data.data()), size16) == HAL_OK) {
                ok = waitSyncDma(st, hi2c, dev_addr, timeout_ms);
            } else {
                st.sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_I2C_Mem_Write(hi2c, dev_addr, reg, mem_sz, const_cast<uint8_t*>(data.data()), size16, timeout_ms) == HAL_OK);
        }

        st.bus_sem.post();
        return ok;
    }

    bool readReg(Bus bus, uint8_t addr7, uint16_t reg, std::span<uint8_t> out, RegSize reg_size, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "I2C::readReg: cannot be called from ISR");
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::readReg: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::readReg: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;
        if (out.empty()) return true;
        QNO_CHECK_CRITICAL(out.size() <= 0xFFFFU, "I2C::readReg: buffer exceeds 65535 B", false);
        if (out.size() > 0xFFFFU) return false;

        auto& st = g_bus[static_cast<size_t>(bus)];
        QNO_CHECK_CRITICAL(st.initialized, "I2C::readReg: I2C not initialized", false);
        if (!st.initialized) return false;

        if (!st.bus_sem.wait(clampTimeout(timeout_ms))) return false;
        I2C_HandleTypeDef* hi2c = handleFor(bus);
        const uint16_t dev_addr = toHalAddr(addr7);
        const uint16_t mem_sz = toHalRegSize(reg_size);
        const uint16_t size16 = static_cast<uint16_t>(out.size());
        bool ok = false;

        if (out.size() > DMA_THRESHOLD_BYTES && hi2c->hdmarx != nullptr) {
            (void)st.sync_done_sem.wait(QNO::NO_WAIT);
            st.sync_dma_ok.store(false, std::memory_order_relaxed);
            st.sync_dma_active.store(true, std::memory_order_release);
            if (HAL_I2C_Mem_Read_DMA(hi2c, dev_addr, reg, mem_sz, out.data(), size16) == HAL_OK) {
                ok = waitSyncDma(st, hi2c, dev_addr, timeout_ms);
            } else {
                st.sync_dma_active.store(false, std::memory_order_release);
            }
        } else {
            ok = (HAL_I2C_Mem_Read(hi2c, dev_addr, reg, mem_sz, out.data(), size16, timeout_ms) == HAL_OK);
        }

        st.bus_sem.post();
        return ok;
    }

    bool writeReg8(Bus bus, uint8_t addr7, uint8_t reg, uint8_t val, uint32_t timeout_ms) {
        return writeReg(bus, addr7, reg, std::span<const uint8_t>(&val, 1U), RegSize::BITS_8, timeout_ms);
    }

    bool readReg8(Bus bus, uint8_t addr7, uint8_t reg, uint8_t& out, uint32_t timeout_ms) {
        return readReg(bus, addr7, reg, std::span<uint8_t>(&out, 1U), RegSize::BITS_8, timeout_ms);
    }

    bool writeAsync(Bus bus, uint8_t addr7, std::span<const uint8_t> data, AsyncCallback cb, void* ctx) {
        return startAsync(bus, addr7, AsyncOp::WRITE, 0U, RegSize::BITS_8, data, {}, cb, ctx);
    }

    bool readAsync(Bus bus, uint8_t addr7, std::span<uint8_t> out, AsyncCallback cb, void* ctx) {
        return startAsync(bus, addr7, AsyncOp::READ, 0U, RegSize::BITS_8, {}, out, cb, ctx);
    }

    bool writeRegAsync(Bus bus, uint8_t addr7, uint16_t reg, std::span<const uint8_t> data, RegSize reg_size, AsyncCallback cb, void* ctx) {
        return startAsync(bus, addr7, AsyncOp::WRITE_REG, reg, reg_size, data, {}, cb, ctx);
    }

    bool readRegAsync(Bus bus, uint8_t addr7, uint16_t reg, std::span<uint8_t> out, RegSize reg_size, AsyncCallback cb, void* ctx) {
        return startAsync(bus, addr7, AsyncOp::READ_REG, reg, reg_size, {}, out, cb, ctx);
    }

    // ---- Device ----
    Device::Device(Bus bus, uint8_t addr7, RegSize reg_size) {
        open(bus, addr7, reg_size);
    }

    bool Device::open(Bus bus, uint8_t addr7, RegSize reg_size) {
        QNO_CHECK_CRITICAL(isValidBus(bus), "I2C::Device::open: invalid bus", false);
        QNO_CHECK_CRITICAL(isValidAddr7(addr7), "I2C::Device::open: invalid 7-bit address", false);
        if (!isValidBus(bus) || !isValidAddr7(addr7)) return false;

        bus_ = bus;
        addr7_ = addr7;
        reg_size_ = reg_size;
        open_ = true;
        return true;
    }

    void Device::close() {
        open_ = false;
        addr7_ = 0U;
    }

    bool Device::isOpen() const { return open_; }
    Bus Device::bus() const { return bus_; }
    uint8_t Device::address() const { return addr7_; }
    RegSize Device::regSize() const { return reg_size_; }

    bool Device::probe(uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::probe: device not open", false);
        return open_ && I2C::probe(bus_, addr7_, timeout_ms);
    }

    bool Device::write(std::span<const uint8_t> data, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::write: device not open", false);
        return open_ && I2C::write(bus_, addr7_, data, timeout_ms);
    }

    bool Device::read(std::span<uint8_t> out, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::read: device not open", false);
        return open_ && I2C::read(bus_, addr7_, out, timeout_ms);
    }

    bool Device::writeRead(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::writeRead: device not open", false);
        return open_ && I2C::writeRead(bus_, addr7_, tx, rx, timeout_ms);
    }

    bool Device::writeReg(uint16_t reg, std::span<const uint8_t> data, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::writeReg: device not open", false);
        return open_ && I2C::writeReg(bus_, addr7_, reg, data, reg_size_, timeout_ms);
    }

    bool Device::readReg(uint16_t reg, std::span<uint8_t> out, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::readReg: device not open", false);
        return open_ && I2C::readReg(bus_, addr7_, reg, out, reg_size_, timeout_ms);
    }

    bool Device::writeReg8(uint8_t reg, uint8_t val, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::writeReg8: device not open", false);
        return open_ && I2C::writeReg8(bus_, addr7_, reg, val, timeout_ms);
    }

    bool Device::readReg8(uint8_t reg, uint8_t& out, uint32_t timeout_ms) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::readReg8: device not open", false);
        return open_ && I2C::readReg8(bus_, addr7_, reg, out, timeout_ms);
    }

    bool Device::writeAsync(std::span<const uint8_t> data, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::writeAsync: device not open", false);
        return open_ && I2C::writeAsync(bus_, addr7_, data, cb, ctx);
    }

    bool Device::readAsync(std::span<uint8_t> out, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::readAsync: device not open", false);
        return open_ && I2C::readAsync(bus_, addr7_, out, cb, ctx);
    }

    bool Device::writeRegAsync(uint16_t reg, std::span<const uint8_t> data, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::writeRegAsync: device not open", false);
        return open_ && I2C::writeRegAsync(bus_, addr7_, reg, data, reg_size_, cb, ctx);
    }

    bool Device::readRegAsync(uint16_t reg, std::span<uint8_t> out, AsyncCallback cb, void* ctx) const {
        QNO_CHECK_CRITICAL(open_, "I2C::Device::readRegAsync: device not open", false);
        return open_ && I2C::readRegAsync(bus_, addr7_, reg, out, reg_size_, cb, ctx);
    }
}

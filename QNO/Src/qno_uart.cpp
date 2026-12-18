#include "qno_uart.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"
#include "qno_time.hpp"

#include <atomic>
#include <climits>
#include <cstring>

#include "stm32u5xx_hal.h"
#include "usart.h"

namespace {
    inline constexpr size_t DMA_RX_CHUNK_SIZE = 64U;
    static_assert((QNO::UART::RX_RING_SIZE & (QNO::UART::RX_RING_SIZE - 1U)) == 0U, "RX_RING_SIZE must be power of 2");
    inline constexpr size_t RX_RING_MASK = QNO::UART::RX_RING_SIZE - 1U;

    QNO::Semaphore g_tx_sem{}; //binary semaphore so TX DMA ISR can release via postFromISR()
    QNO::Semaphore g_sync_tx_done{};
    QNO::Semaphore g_async_tx_done{};
    QNO::Semaphore g_rx_sem{};
    bool g_initialized = false;
    QNO::UART::Config g_cfg{};

    std::atomic<bool> g_sync_tx_active{false};
    std::atomic<bool> g_sync_tx_ok{false};
    std::atomic<bool> g_async_tx_in_flight{false};
    std::atomic<bool> g_async_tx_last_ok{true};
    QNO::UART::AsyncCallback g_async_tx_cb = nullptr;
    void* g_async_tx_ctx = nullptr;

    uint8_t g_dma_rx_chunk[DMA_RX_CHUNK_SIZE]{};
    uint16_t g_dma_rx_last_pos = 0U;
    uint8_t g_rx_ring[QNO::UART::RX_RING_SIZE]{};
    std::atomic<size_t> g_rx_head{0U};
    std::atomic<size_t> g_rx_tail{0U};
    std::atomic<uint32_t> g_rx_overruns{0U};

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    uint32_t toHalParity(QNO::UART::Parity p) {
        switch (p) {
            case QNO::UART::Parity::EVEN: return UART_PARITY_EVEN;
            case QNO::UART::Parity::ODD: return UART_PARITY_ODD;
            default: return UART_PARITY_NONE;
        }
    }

    uint32_t toHalStopBits(QNO::UART::StopBits s) {
        return (s == QNO::UART::StopBits::TWO) ? UART_STOPBITS_2 : UART_STOPBITS_1;
    }

    void ringPushFromISR(const uint8_t* data, size_t len) {
        size_t head = g_rx_head.load(std::memory_order_relaxed);
        const size_t tail = g_rx_tail.load(std::memory_order_acquire);
        for (size_t i = 0U; i < len; ++i) {
            const size_t next = (head + 1U) & RX_RING_MASK;
            if (next == tail) {
                g_rx_overruns.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
            g_rx_ring[head] = data[i];
            head = next;
        }
        g_rx_head.store(head, std::memory_order_release);
    }

    void armRxDma() {
        g_dma_rx_last_pos = 0U;
        if (huart1.hdmarx != nullptr) {
            HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_dma_rx_chunk, static_cast<uint16_t>(DMA_RX_CHUNK_SIZE));
        } else {
            HAL_UART_Receive_IT(&huart1, g_dma_rx_chunk, 1U);
        }
    }

    void completeTxFromISR(bool ok) {
        if (g_sync_tx_active.exchange(false, std::memory_order_acq_rel)) {
            g_sync_tx_ok.store(ok, std::memory_order_release);
            g_sync_tx_done.postFromISR();
            return;
        }
        if (g_async_tx_in_flight.exchange(false, std::memory_order_acq_rel)) {
            const auto cb = g_async_tx_cb;
            void* ctx = g_async_tx_ctx;
            g_async_tx_cb = nullptr;
            g_async_tx_ctx = nullptr;
            g_async_tx_last_ok.store(ok, std::memory_order_release);
            g_tx_sem.postFromISR();
            g_async_tx_done.postFromISR();
            if (cb != nullptr) cb(ok, ctx);
        }
    }
}

//dispatched by qno_bridge.cpp when huart->Instance == USART1
extern "C" void qno_usart1_rx_cplt_isr() {
    ringPushFromISR(&g_dma_rx_chunk[0], 1U);
    g_rx_sem.postFromISR();
    armRxDma();
}

extern "C" void qno_usart1_error_isr() {
    completeTxFromISR(false);
    armRxDma();
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart != nullptr && huart->Instance == USART1) {
        completeTxFromISR(true);
    }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size) {
    if (huart == nullptr || huart->Instance != USART1) return;

    if (Size > g_dma_rx_last_pos && Size <= DMA_RX_CHUNK_SIZE) {
        ringPushFromISR(&g_dma_rx_chunk[g_dma_rx_last_pos], static_cast<size_t>(Size - g_dma_rx_last_pos));
        g_dma_rx_last_pos = Size;
        g_rx_sem.postFromISR();
    }

    if (Size >= DMA_RX_CHUNK_SIZE || huart->RxEventType == HAL_UART_RXEVENT_IDLE) {
        armRxDma();
    }
}

namespace QNO::UART {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::init: cannot be called from ISR");
        g_tx_sem.init(1U, 1U);
        g_sync_tx_done.init(1U, 0U);
        g_async_tx_done.init(1U, 0U);
        g_rx_sem.init(1U, 0U);

        g_cfg = Config{};
        g_sync_tx_active.store(false, std::memory_order_relaxed);
        g_async_tx_in_flight.store(false, std::memory_order_relaxed);
        g_async_tx_last_ok.store(true, std::memory_order_relaxed);
        g_async_tx_cb = nullptr;
        g_async_tx_ctx = nullptr;
        g_rx_head.store(0U, std::memory_order_relaxed);
        g_rx_tail.store(0U, std::memory_order_relaxed);
        g_rx_overruns.store(0U, std::memory_order_relaxed);
        g_initialized = true;

        armRxDma();
    }

    bool configure(const Config& cfg) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::configure: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::configure: UART not initialized", false);
        QNO_CHECK_CRITICAL(cfg.baud >= 300U && cfg.baud <= 10000000U, "UART::configure: baud rate out of range", false);
        if (!g_initialized || cfg.baud < 300U || cfg.baud > 10000000U) return false;

        if (!g_tx_sem.wait(clampTimeout(DEFAULT_TIMEOUT_MS))) return false;
        HAL_UART_AbortReceive(&huart1);

        huart1.Init.BaudRate = cfg.baud;
        huart1.Init.Parity = toHalParity(cfg.parity);
        huart1.Init.WordLength = (cfg.parity == Parity::NONE) ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
        huart1.Init.StopBits = toHalStopBits(cfg.stop_bits);

        const bool ok = (HAL_UART_Init(&huart1) == HAL_OK);
        if (ok) g_cfg = cfg;
        armRxDma();
        g_tx_sem.post();
        return ok;
    }

    uint32_t baudRate() {
        return g_cfg.baud;
    }

    size_t available() {
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        const size_t tail = g_rx_tail.load(std::memory_order_acquire);
        return (head - tail) & RX_RING_MASK;
    }

    void flushRx() {
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        g_rx_tail.store(head, std::memory_order_release);
    }

    uint32_t rxOverruns() {
        return g_rx_overruns.load(std::memory_order_relaxed);
    }

    bool isTxBusy() {
        return g_async_tx_in_flight.load(std::memory_order_acquire);
    }

    bool waitTxDone(uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::waitTxDone: cannot be called from ISR");
        if (!g_async_tx_in_flight.load(std::memory_order_acquire)) {
            return g_async_tx_last_ok.load(std::memory_order_acquire);
        }
        if (!g_async_tx_done.wait(clampTimeout(timeout_ms))) return false;
        return g_async_tx_last_ok.load(std::memory_order_acquire);
    }

    void abortTx() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::abortTx: cannot be called from ISR");
        if (!g_async_tx_in_flight.exchange(false, std::memory_order_acq_rel)) return;

        HAL_UART_AbortTransmit(&huart1);
        g_async_tx_cb = nullptr;
        g_async_tx_ctx = nullptr;
        g_async_tx_last_ok.store(false, std::memory_order_release);
        g_tx_sem.post();
        g_async_tx_done.post();
    }

    bool write(std::span<const uint8_t> data, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::write: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::write: UART not initialized", false);
        if (!g_initialized) return false;
        if (data.empty()) return true;

        if (!g_tx_sem.wait(clampTimeout(timeout_ms))) return false;

        bool ok = true;
        size_t offset = 0U;
        while (offset < data.size()) {
            const size_t chunk = (data.size() - offset > 0xFFFFU) ? 0xFFFFU : (data.size() - offset);
            const uint16_t size16 = static_cast<uint16_t>(chunk);
            const uint8_t* ptr = data.data() + offset;

            if (chunk > DMA_THRESHOLD_BYTES && huart1.hdmatx != nullptr) {
                (void)g_sync_tx_done.wait(QNO::NO_WAIT);
                g_sync_tx_ok.store(false, std::memory_order_relaxed);
                g_sync_tx_active.store(true, std::memory_order_release);
                if (HAL_UART_Transmit_DMA(&huart1, ptr, size16) != HAL_OK) {
                    g_sync_tx_active.store(false, std::memory_order_release);
                    ok = false;
                    break;
                }
                if (!g_sync_tx_done.wait(clampTimeout(timeout_ms))) {
                    g_sync_tx_active.store(false, std::memory_order_release);
                    HAL_UART_AbortTransmit(&huart1);
                    ok = false;
                    break;
                }
                if (!g_sync_tx_ok.load(std::memory_order_acquire)) {
                    ok = false;
                    break;
                }
            } else {
                if (HAL_UART_Transmit(&huart1, ptr, size16, timeout_ms) != HAL_OK) {
                    ok = false;
                    break;
                }
            }
            offset += chunk;
        }

        g_tx_sem.post();
        return ok;
    }

    bool write(std::string_view text, uint32_t timeout_ms) {
        return write(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(text.data()), text.size()), timeout_ms);
    }

    bool writeByte(uint8_t byte, uint32_t timeout_ms) {
        return write(std::span<const uint8_t>(&byte, 1U), timeout_ms);
    }

    bool writeAsync(std::span<const uint8_t> data, AsyncCallback cb, void* ctx) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::writeAsync: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::writeAsync: UART not initialized", false);
        QNO_CHECK_CRITICAL(huart1.hdmatx != nullptr, "UART::writeAsync: TX DMA not configured", false);
        if (!g_initialized || huart1.hdmatx == nullptr) return false;

        if (data.empty()) {
            if (cb != nullptr) cb(true, ctx);
            return true;
        }
        QNO_CHECK_CRITICAL(data.size() <= 0xFFFFU, "UART::writeAsync: transfer exceeds 65535 B DMA limit", false);
        if (data.size() > 0xFFFFU) return false;

        if (!g_tx_sem.wait(QNO::NO_WAIT)) return false;

        g_async_tx_cb = cb;
        g_async_tx_ctx = ctx;
        (void)g_async_tx_done.wait(QNO::NO_WAIT);
        g_async_tx_last_ok.store(false, std::memory_order_relaxed);
        g_async_tx_in_flight.store(true, std::memory_order_release);

        if (HAL_UART_Transmit_DMA(&huart1, data.data(), static_cast<uint16_t>(data.size())) != HAL_OK) {
            g_async_tx_in_flight.store(false, std::memory_order_release);
            g_async_tx_cb = nullptr;
            g_async_tx_ctx = nullptr;
            g_tx_sem.post();
            return false;
        }
        return true;
    }

    size_t read(std::span<uint8_t> out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::read: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::read: UART not initialized", 0U);
        if (!g_initialized || out.empty()) return 0U;

        if (available() == 0U) {
            if (timeout_ms == 0U) return 0U;
            if (!g_rx_sem.wait(clampTimeout(timeout_ms))) return 0U;
        }

        size_t tail = g_rx_tail.load(std::memory_order_relaxed);
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        size_t count = 0U;
        while (tail != head && count < out.size()) {
            out[count++] = g_rx_ring[tail];
            tail = (tail + 1U) & RX_RING_MASK;
        }
        g_rx_tail.store(tail, std::memory_order_release);
        return count;
    }

    bool readExact(std::span<uint8_t> out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::readExact: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::readExact: UART not initialized", false);
        if (!g_initialized) return false;
        if (out.empty()) return true;

        const uint64_t deadline = QNO::Time::millis() + static_cast<uint64_t>(timeout_ms);
        size_t got = 0U;
        while (got < out.size()) {
            const uint64_t now = QNO::Time::millis();
            const uint32_t rem = (now < deadline) ? static_cast<uint32_t>(deadline - now) : 0U;
            const size_t n = read(out.subspan(got), rem);
            got += n;
            if (got < out.size() && (n == 0U || QNO::Time::millis() >= deadline)) {
                return false;
            }
        }
        return true;
    }

    bool readByte(uint8_t& out, uint32_t timeout_ms) {
        return read(std::span<uint8_t>(&out, 1U), timeout_ms) == 1U;
    }

    size_t readLine(std::span<char> out, uint32_t timeout_ms, char delim) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "UART::readLine: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "UART::readLine: UART not initialized", 0U);
        if (!g_initialized || out.size() < 2U) return 0U;

        const uint64_t deadline = QNO::Time::millis() + static_cast<uint64_t>(timeout_ms);
        size_t len = 0U;
        while (len + 1U < out.size()) {
            const uint64_t now = QNO::Time::millis();
            const uint32_t rem = (now < deadline) ? static_cast<uint32_t>(deadline - now) : 0U;
            uint8_t b = 0U;
            if (!readByte(b, rem)) break;
            if (static_cast<char>(b) == delim) break;
            out[len++] = static_cast<char>(b);
        }
        out[len] = '\0';
        return len;
    }
}

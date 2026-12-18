#include "qno_rail.hpp"
#include "qno_config.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "FreeRTOS.h"
#include "task.h"

#include "spi.h"
#include "stm32u5xx_hal.h"

namespace {
    inline constexpr size_t TX_RING_SLOTS = 16U;
    inline constexpr size_t TX_RING_MASK = TX_RING_SLOTS - 1U;
    inline constexpr size_t RX_RING_SLOTS = 16U;
    inline constexpr size_t RX_RING_MASK = RX_RING_SLOTS - 1U;
    inline constexpr size_t MAX_ENDPOINTS = 16U;
    inline constexpr size_t MAX_PENDING_CALLS = 8U;
    inline constexpr size_t DEFERRED_RPC_QUEUE_DEPTH = 16U;
    inline constexpr size_t RAIL_TASK_STACK_DEPTH = 3072U / sizeof(StackType_t);
    inline constexpr UBaseType_t RAIL_TASK_PRIORITY = MAIN_PRIORITY + 1U;

    static_assert((TX_RING_SLOTS & (TX_RING_SLOTS - 1U)) == 0U, "TX_RING_SLOTS must be power of 2");
    static_assert((RX_RING_SLOTS & (RX_RING_SLOTS - 1U)) == 0U, "RX_RING_SLOTS must be power of 2");
    static_assert(RAIL_TASK_STACK_DEPTH >= configMINIMAL_STACK_SIZE, "Rail task stack too small");
    static_assert(RAIL_TASK_PRIORITY < configMAX_PRIORITIES, "Rail task priority exceeds configMAX_PRIORITIES");

    using EndpointRxCb = void (*)(uint16_t pid, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload, void* ctx);

    struct EndpointSlot {
        bool in_use = false;
        uint16_t pid = 0U;
        EndpointRxCb cb = nullptr;
        void* ctx = nullptr;
    };

    struct PendingCall {
        bool in_use = false;
        bool completed = false;
        bool ok = false;
        bool is_rpc = false;
        bool is_async = false;
        uint16_t id = 0U;
        uint8_t seq = 0U;
        uint8_t* reply_buf = nullptr;
        size_t reply_cap = 0U;
        size_t reply_len = 0U;
        uint8_t async_buf[QNO::Rail::MAX_PAYLOAD_SIZE]{};
        QNO::Semaphore done{};
    };

    struct RpcSlot {
        bool bound = false;
        QNO::Rail::RawRpcHandler handler = nullptr;
        void* ctx = nullptr;
        QNO::Rail::DispatchMode mode = QNO::Rail::DispatchMode::IMMEDIATE;
    };

    struct DeferredRpcEntry {
        uint16_t fn_id = 0U;
        uint8_t flags = QNO::Rail::FLAG_NONE;
        uint8_t seq = 0U;
        uint16_t length = 0U;
        uint8_t args[QNO::Rail::MAX_PAYLOAD_SIZE]{};
    };

    //zero-copy SPI3 DMA TX/RX rings
    alignas(4) uint8_t tx_ring[TX_RING_SLOTS][QNO::Rail::SLOT_SIZE]{};
    alignas(4) uint8_t idle_tx_slot[QNO::Rail::SLOT_SIZE]{};
    std::atomic<uint32_t> tx_head{0U};
    std::atomic<uint32_t> tx_tail{0U};
    bool dma_tx_in_flight = false;

    alignas(4) uint8_t rx_ring[RX_RING_SLOTS][QNO::Rail::SLOT_SIZE]{};
    std::atomic<uint32_t> rx_head{0U};
    std::atomic<uint32_t> rx_tail{0U};
    uint32_t dma_rx_slot = 0U;
    QNO::Semaphore rx_sem{};

    //static tables and locks
    EndpointSlot endpoints[MAX_ENDPOINTS]{};
    PendingCall pending[MAX_PENDING_CALLS]{};
    RpcSlot vtable[QNO::Rail::MAX_RPC_FUNCS]{};
    DeferredRpcEntry deferred_queue[DEFERRED_RPC_QUEUE_DEPTH]{};
    size_t deferred_head = 0U;
    size_t deferred_tail = 0U;
    size_t deferred_count = 0U;

    QNO::Mutex tx_mutex{};
    QNO::Mutex reg_mutex{};
    QNO::Mutex pending_mutex{};
    QNO::Mutex rpc_mutex{};
    QNO::Mutex deferred_mutex{};
    std::atomic<uint32_t> next_seq{1U};

    //atomic telemetry counters (updated from ISR and task contexts)
    std::atomic<uint32_t> st_tx_frames{0U};
    std::atomic<uint32_t> st_rx_frames{0U};
    std::atomic<uint32_t> st_crc_errors{0U};
    std::atomic<uint32_t> st_length_errors{0U};
    std::atomic<uint32_t> st_tx_drops{0U};
    std::atomic<uint32_t> st_rx_drops{0U};
    std::atomic<uint32_t> st_spi_errors{0U};
    std::atomic<uint32_t> st_rpc_calls{0U};
    std::atomic<uint32_t> st_rpc_errors{0U};

    StaticTask_t rail_tcb{};
    StackType_t rail_stack[RAIL_TASK_STACK_DEPTH]{};
    bool initialized = false;

    //CRC-16-CCITT (poly 0x1021, init 0xFFFF) via compact 16-entry nibble table
    uint16_t computeCrc16(std::span<const uint8_t> data) {
        static constexpr uint16_t NIBBLE_LUT[16] = {
            0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
            0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU
        };
        uint16_t crc = 0xFFFFU;
        for (uint8_t b : data) {
            crc = static_cast<uint16_t>((crc << 4U) ^ NIBBLE_LUT[((crc >> 12U) ^ (b >> 4U)) & 0x0FU]);
            crc = static_cast<uint16_t>((crc << 4U) ^ NIBBLE_LUT[((crc >> 12U) ^ (b & 0x0FU)) & 0x0FU]);
        }
        return crc;
    }

    uint8_t allocSeq() {
        uint8_t s = static_cast<uint8_t>(next_seq.fetch_add(1U, std::memory_order_relaxed) & 0xFFU);
        if (s == 0U) s = static_cast<uint8_t>(next_seq.fetch_add(1U, std::memory_order_relaxed) & 0xFFU);
        return s;
    }

    void armNextSpiDmaFromISR() {
        uint8_t* tx_ptr = idle_tx_slot;
        const uint32_t t = tx_tail.load(std::memory_order_relaxed);
        const uint32_t h = tx_head.load(std::memory_order_acquire);
        if (t != h) {
            tx_ptr = tx_ring[t];
            dma_tx_in_flight = true;
        } else {
            dma_tx_in_flight = false;
        }
        HAL_SPI_TransmitReceive_DMA(&hspi3, tx_ptr, rx_ring[dma_rx_slot], static_cast<uint16_t>(QNO::Rail::SLOT_SIZE));
    }

    //packs a single slot into tx_ring[tx_head] and advances tx_head
    bool enqueueSingleSlot(uint16_t id, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload) {
        if (payload.size() > QNO::Rail::MAX_PAYLOAD_SIZE) return false;

        QNO::LockGuard guard(tx_mutex);
        if (!guard) return false;

        const uint32_t head = tx_head.load(std::memory_order_relaxed);
        const uint32_t next = (head + 1U) & TX_RING_MASK;
        if (next == tx_tail.load(std::memory_order_acquire)) {
            st_tx_drops.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        uint8_t* slot = tx_ring[head];
        const QNO::Rail::FrameHeader hdr{
            .magic = QNO::Rail::FRAME_MAGIC,
            .id = id,
            .flags = flags,
            .seq = seq,
            .length = static_cast<uint16_t>(payload.size())
        };
        std::memcpy(slot, &hdr, QNO::Rail::HEADER_SIZE);
        if (!payload.empty()) {
            std::memcpy(slot + QNO::Rail::HEADER_SIZE, payload.data(), payload.size());
        }

        const size_t crc_off = QNO::Rail::HEADER_SIZE + payload.size();
        const uint16_t crc = computeCrc16(std::span<const uint8_t>(slot, crc_off));
        slot[crc_off] = static_cast<uint8_t>(crc & 0xFFU);
        slot[crc_off + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);

        const size_t used = crc_off + QNO::Rail::CRC_SIZE;
        if (used < QNO::Rail::SLOT_SIZE) {
            std::memset(slot + used, 0, QNO::Rail::SLOT_SIZE - used);
        }

        tx_head.store(next, std::memory_order_release);
        st_tx_frames.fetch_add(1U, std::memory_order_relaxed);
        return true;
    }

    //queues arbitrary-length payload across 1 or more sequenced chunks
    bool enqueueChunked(uint16_t id, uint8_t base_flags, std::span<const uint8_t> bytes) {
        if (bytes.size() <= QNO::Rail::MAX_PAYLOAD_SIZE) {
            return enqueueSingleSlot(id, static_cast<uint8_t>(base_flags | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST), allocSeq(), bytes);
        }

        size_t offset = 0U;
        while (offset < bytes.size()) {
            const size_t rem = bytes.size() - offset;
            const size_t chunk = (rem > QNO::Rail::MAX_PAYLOAD_SIZE) ? QNO::Rail::MAX_PAYLOAD_SIZE : rem;
            uint8_t f = base_flags;
            if (offset == 0U) f |= QNO::Rail::FLAG_FIRST;
            if (offset + chunk >= bytes.size()) {
                f |= QNO::Rail::FLAG_LAST;
            } else {
                f |= QNO::Rail::FLAG_MORE;
            }
            if (!enqueueSingleSlot(id, f, allocSeq(), bytes.subspan(offset, chunk))) {
                return false;
            }
            offset += chunk;
        }
        return true;
    }

    void executeRpcSlot(uint16_t fn_id, uint8_t flags, uint8_t seq, std::span<const uint8_t> args) {
        QNO::Rail::RawRpcHandler handler = nullptr;
        void* ctx = nullptr;
        {
            QNO::LockGuard guard(rpc_mutex);
            if (guard && fn_id < QNO::Rail::MAX_RPC_FUNCS && vtable[fn_id].bound) {
                handler = vtable[fn_id].handler;
                ctx = vtable[fn_id].ctx;
            }
        }

        const bool wants_reply = (flags & QNO::Rail::FLAG_REQUEST) != 0U;
        if (handler == nullptr) {
            st_rpc_errors.fetch_add(1U, std::memory_order_relaxed);
            if (wants_reply) {
                enqueueSingleSlot(fn_id, static_cast<uint8_t>(QNO::Rail::FLAG_RPC | QNO::Rail::FLAG_RESPONSE | QNO::Rail::FLAG_ERROR | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST), seq, {});
            }
            return;
        }

        st_rpc_calls.fetch_add(1U, std::memory_order_relaxed);
        uint8_t reply_buf[QNO::Rail::MAX_PAYLOAD_SIZE]{};
        size_t reply_len = 0U;
        const bool ok = handler(args, std::span<uint8_t>(reply_buf, sizeof(reply_buf)), reply_len, ctx) && (reply_len <= sizeof(reply_buf));
        if (!ok) {
            st_rpc_errors.fetch_add(1U, std::memory_order_relaxed);
        }

        if (wants_reply) {
            const uint8_t rf = static_cast<uint8_t>(QNO::Rail::FLAG_RPC | QNO::Rail::FLAG_RESPONSE | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST | (ok ? 0U : QNO::Rail::FLAG_ERROR));
            enqueueSingleSlot(fn_id, rf, seq, ok ? std::span<const uint8_t>(reply_buf, reply_len) : std::span<const uint8_t>{});
        }
    }

    bool matchPendingResponse(uint16_t id, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload) {
        const bool is_rpc = (flags & QNO::Rail::FLAG_RPC) != 0U;
        const bool is_err = (flags & QNO::Rail::FLAG_ERROR) != 0U;

        QNO::LockGuard guard(pending_mutex);
        if (!guard) return false;

        for (auto& slot : pending) {
            if (slot.in_use && !slot.completed && slot.is_rpc == is_rpc && slot.id == id && slot.seq == seq) {
                if (!is_err && payload.size() <= slot.reply_cap) {
                    if (slot.reply_buf != nullptr && !payload.empty()) {
                        std::memcpy(slot.reply_buf, payload.data(), payload.size());
                    }
                    slot.reply_len = payload.size();
                    slot.ok = true;
                } else {
                    slot.reply_len = 0U;
                    slot.ok = false;
                }
                slot.completed = true;
                slot.done.post();
                return true;
            }
        }
        return false;
    }

    void routeDataFrame(uint16_t pid, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload) {
        if ((flags & QNO::Rail::FLAG_RESPONSE) != 0U) {
            if (matchPendingResponse(pid, flags, seq, payload)) {
                return;
            }
        }

        //snapshot matching endpoints so callbacks run without holding reg_mutex
        EndpointRxCb cbs[MAX_ENDPOINTS]{};
        void* ctxs[MAX_ENDPOINTS]{};
        size_t count = 0U;
        {
            QNO::LockGuard guard(reg_mutex);
            if (!guard) return;
            for (const auto& ep : endpoints) {
                if (ep.in_use && ep.pid == pid && ep.cb != nullptr) {
                    cbs[count] = ep.cb;
                    ctxs[count] = ep.ctx;
                    ++count;
                }
            }
        }

        for (size_t i = 0U; i < count; ++i) {
            cbs[i](pid, flags, seq, payload, ctxs[i]);
        }
    }

    void routeRpcFrame(uint16_t fn_id, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload) {
        if ((flags & QNO::Rail::FLAG_RESPONSE) != 0U) {
            matchPendingResponse(fn_id, flags, seq, payload);
            return;
        }

        bool bound = false;
        QNO::Rail::DispatchMode mode = QNO::Rail::DispatchMode::IMMEDIATE;
        {
            QNO::LockGuard guard(rpc_mutex);
            if (guard && fn_id < QNO::Rail::MAX_RPC_FUNCS && vtable[fn_id].bound) {
                bound = true;
                mode = vtable[fn_id].mode;
            }
        }

        if (!bound) {
            st_rpc_errors.fetch_add(1U, std::memory_order_relaxed);
            if ((flags & QNO::Rail::FLAG_REQUEST) != 0U) {
                enqueueSingleSlot(fn_id, static_cast<uint8_t>(QNO::Rail::FLAG_RPC | QNO::Rail::FLAG_RESPONSE | QNO::Rail::FLAG_ERROR | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST), seq, {});
            }
            return;
        }

        if (mode == QNO::Rail::DispatchMode::DEFERRED) {
            bool queued = false;
            {
                QNO::LockGuard guard(deferred_mutex);
                if (guard && deferred_count < DEFERRED_RPC_QUEUE_DEPTH) {
                    auto& e = deferred_queue[deferred_head];
                    e.fn_id = fn_id;
                    e.flags = flags;
                    e.seq = seq;
                    e.length = static_cast<uint16_t>(payload.size());
                    if (!payload.empty()) {
                        std::memcpy(e.args, payload.data(), payload.size());
                    }
                    deferred_head = (deferred_head + 1U) % DEFERRED_RPC_QUEUE_DEPTH;
                    ++deferred_count;
                    queued = true;
                }
            }
            if (!queued) {
                st_rx_drops.fetch_add(1U, std::memory_order_relaxed);
                st_rpc_errors.fetch_add(1U, std::memory_order_relaxed);
                if ((flags & QNO::Rail::FLAG_REQUEST) != 0U) {
                    enqueueSingleSlot(fn_id, static_cast<uint8_t>(QNO::Rail::FLAG_RPC | QNO::Rail::FLAG_RESPONSE | QNO::Rail::FLAG_ERROR | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST), seq, {});
                }
            }
            return;
        }

        executeRpcSlot(fn_id, flags, seq, payload);
    }

    void processSlot(const uint8_t* slot) {
        QNO::Rail::FrameHeader hdr{};
        std::memcpy(&hdr, slot, QNO::Rail::HEADER_SIZE);

        if (hdr.magic != QNO::Rail::FRAME_MAGIC) return;

        if (hdr.length > QNO::Rail::MAX_PAYLOAD_SIZE) {
            st_length_errors.fetch_add(1U, std::memory_order_relaxed);
            return;
        }

        const size_t crc_off = QNO::Rail::HEADER_SIZE + hdr.length;
        const uint16_t rx_crc = static_cast<uint16_t>(slot[crc_off]) | (static_cast<uint16_t>(slot[crc_off + 1U]) << 8U);
        const uint16_t expected_crc = computeCrc16(std::span<const uint8_t>(slot, crc_off));
        if (rx_crc != expected_crc) {
            st_crc_errors.fetch_add(1U, std::memory_order_relaxed);
            return;
        }

        st_rx_frames.fetch_add(1U, std::memory_order_relaxed);
        const std::span<const uint8_t> payload(slot + QNO::Rail::HEADER_SIZE, hdr.length);

        if ((hdr.flags & QNO::Rail::FLAG_RPC) != 0U) {
            routeRpcFrame(hdr.id, hdr.flags, hdr.seq, payload);
        } else {
            routeDataFrame(hdr.id, hdr.flags, hdr.seq, payload);
        }
    }

    int32_t registerEndpointInternal(uint16_t pid, EndpointRxCb cb, void* ctx) {
        QNO::LockGuard guard(reg_mutex);
        if (!guard) return -1;

#if !(defined(QNO_RAIL_ALLOW_SHARED_CHANNELS) && QNO_RAIL_ALLOW_SHARED_CHANNELS)
        for (const auto& ep : endpoints) {
            if (ep.in_use && ep.pid == pid) {
                QNO_CHECK_CRITICAL(false, "Rail::Endpoint::open: duplicate pid not allowed", -1);
                return -1;
            }
        }
#endif

        for (size_t i = 0U; i < MAX_ENDPOINTS; ++i) {
            if (!endpoints[i].in_use) {
                endpoints[i] = { .in_use = true, .pid = pid, .cb = cb, .ctx = ctx };
                return static_cast<int32_t>(i);
            }
        }
        QNO_CHECK_CRITICAL(false, "Rail::Endpoint::open: endpoint table full", -1);
        return -1;
    }

    void unregisterEndpointInternal(int32_t handle) {
        if (handle < 0 || static_cast<size_t>(handle) >= MAX_ENDPOINTS) return;
        QNO::LockGuard guard(reg_mutex);
        if (!guard) return;
        endpoints[static_cast<size_t>(handle)] = {};
    }

    //shared blocking request/response helper for both Data transmitRaw() and RPC callRaw()
    bool blockingRequest(uint16_t id, uint8_t req_flags, std::span<const uint8_t> req, std::span<uint8_t> res_buf, size_t& out_len, uint32_t timeout_ms) {
        out_len = 0U;
        if (req.size() > QNO::Rail::MAX_PAYLOAD_SIZE) return false;

        PendingCall* slot = nullptr;
        const uint8_t seq = allocSeq();
        const bool is_rpc = (req_flags & QNO::Rail::FLAG_RPC) != 0U;
        {
            QNO::LockGuard guard(pending_mutex);
            if (!guard) return false;
            for (auto& s : pending) {
                if (!s.in_use) {
                    s.in_use = true;
                    s.completed = false;
                    s.ok = false;
                    s.is_rpc = is_rpc;
                    s.is_async = false;
                    s.id = id;
                    s.seq = seq;
                    s.reply_buf = res_buf.data();
                    s.reply_cap = res_buf.size();
                    s.reply_len = 0U;
                    s.done.wait(QNO::NO_WAIT);
                    slot = &s;
                    break;
                }
            }
        }

        if (slot == nullptr) {
            QNO_CHECK_CRITICAL(false, "Rail: no free pending call slots", false);
            return false;
        }

        const uint8_t wire_flags = static_cast<uint8_t>(req_flags | QNO::Rail::FLAG_REQUEST | QNO::Rail::FLAG_FIRST | QNO::Rail::FLAG_LAST);
        bool ok = false;
        if (enqueueSingleSlot(id, wire_flags, seq, req)) {
            if (slot->done.wait(static_cast<int32_t>(timeout_ms))) {
                ok = slot->ok;
                out_len = slot->reply_len;
            }
        }

        {
            QNO::LockGuard guard(pending_mutex);
            if (guard) {
                slot->in_use = false;
                slot->completed = false;
                slot->reply_buf = nullptr;
                slot->reply_cap = 0U;
            }
        }
        return ok;
    }

    void railRxTask(void*) {
        for (;;) {
            QNO::Rail::processRx();
            rx_sem.wait(20);
        }
    }

    bool voidNoArgTrampoline(std::span<const uint8_t> args, std::span<uint8_t>, size_t& out_len, void* ctx) {
        if (!args.empty()) return false;
        reinterpret_cast<void (*)()>(ctx)();
        out_len = 0U;
        return true;
    }
}

extern "C" __attribute__((weak)) void qno_spi2_txrx_cplt_isr() {}
extern "C" __attribute__((weak)) void qno_spi2_error_isr() {}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (hspi == nullptr) return;
    if (hspi->Instance == SPI2) {
        qno_spi2_txrx_cplt_isr();
        return;
    }
    if (hspi->Instance != SPI3) return;

    //advance tx_tail if the completed DMA transfer sent a real queued slot
    if (dma_tx_in_flight) {
        const uint32_t next_t = (tx_tail.load(std::memory_order_relaxed) + 1U) & TX_RING_MASK;
        tx_tail.store(next_t, std::memory_order_release);
        dma_tx_in_flight = false;
    }

    //check if RX slot starts with FRAME_MAGIC (little-endian: 0x4C, 0x52)
    bool wake = false;
    const uint8_t* rx = rx_ring[dma_rx_slot];
    const uint16_t magic = static_cast<uint16_t>(rx[0]) | (static_cast<uint16_t>(rx[1]) << 8U);
    if (magic == QNO::Rail::FRAME_MAGIC) {
        const uint32_t next_h = (dma_rx_slot + 1U) & RX_RING_MASK;
        if (next_h != rx_tail.load(std::memory_order_acquire)) {
            rx_head.store(next_h, std::memory_order_release);
            dma_rx_slot = next_h;
            wake = true;
        } else {
            st_rx_drops.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    armNextSpiDmaFromISR();
    if (wake) {
        rx_sem.postFromISR();
    }
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi) {
    if (hspi == nullptr) return;
    if (hspi->Instance == SPI2) {
        qno_spi2_error_isr();
        return;
    }
    if (hspi->Instance != SPI3) return;
    st_spi_errors.fetch_add(1U, std::memory_order_relaxed);
    dma_tx_in_flight = false;
    armNextSpiDmaFromISR();
}

namespace QNO::Rail {
    uint16_t crc16(std::span<const uint8_t> data) {
        return computeCrc16(data);
    }

    void init() {
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::init: cannot be called from ISR");
        if (initialized) return;

        tx_mutex.init();
        reg_mutex.init();
        pending_mutex.init();
        rpc_mutex.init();
        deferred_mutex.init();
        rx_sem.init(1U, 0U);

        for (auto& s : pending) {
            s.in_use = false;
            s.completed = false;
            s.done.init(1U, 0U);
        }
        for (auto& e : endpoints) e = {};
        for (auto& r : vtable) r = {};
        std::memset(idle_tx_slot, 0, sizeof(idle_tx_slot));

        tx_head.store(0U, std::memory_order_relaxed);
        tx_tail.store(0U, std::memory_order_relaxed);
        rx_head.store(0U, std::memory_order_relaxed);
        rx_tail.store(0U, std::memory_order_relaxed);
        dma_rx_slot = 0U;
        dma_tx_in_flight = false;
        deferred_head = 0U;
        deferred_tail = 0U;
        deferred_count = 0U;
        next_seq.store(1U, std::memory_order_relaxed);
        resetStats();

        [[maybe_unused]] TaskHandle_t handle = xTaskCreateStatic(railRxTask, "qno_rail", RAIL_TASK_STACK_DEPTH, nullptr, RAIL_TASK_PRIORITY, rail_stack, &rail_tcb);
        QNO_CHECK_FATAL(handle != nullptr, "Rail::init: failed to create Rail RX task");

        initialized = true;
        HAL_SPI_TransmitReceive_DMA(&hspi3, idle_tx_slot, rx_ring[dma_rx_slot], static_cast<uint16_t>(SLOT_SIZE));
    }

    void processRx() {
        if (!initialized) return;

        for (;;) {
            const uint32_t tail = rx_tail.load(std::memory_order_relaxed);
            const uint32_t head = rx_head.load(std::memory_order_acquire);
            if (tail == head) return;

            processSlot(rx_ring[tail]);
            rx_tail.store((tail + 1U) & RX_RING_MASK, std::memory_order_release);
        }
    }

    Stats getStats() {
        return {
            .tx_frames = st_tx_frames.load(std::memory_order_relaxed),
            .rx_frames = st_rx_frames.load(std::memory_order_relaxed),
            .crc_errors = st_crc_errors.load(std::memory_order_relaxed),
            .length_errors = st_length_errors.load(std::memory_order_relaxed),
            .tx_drops = st_tx_drops.load(std::memory_order_relaxed),
            .rx_drops = st_rx_drops.load(std::memory_order_relaxed),
            .spi_errors = st_spi_errors.load(std::memory_order_relaxed),
            .rpc_calls = st_rpc_calls.load(std::memory_order_relaxed),
            .rpc_errors = st_rpc_errors.load(std::memory_order_relaxed)
        };
    }

    void resetStats() {
        st_tx_frames.store(0U, std::memory_order_relaxed);
        st_rx_frames.store(0U, std::memory_order_relaxed);
        st_crc_errors.store(0U, std::memory_order_relaxed);
        st_length_errors.store(0U, std::memory_order_relaxed);
        st_tx_drops.store(0U, std::memory_order_relaxed);
        st_rx_drops.store(0U, std::memory_order_relaxed);
        st_spi_errors.store(0U, std::memory_order_relaxed);
        st_rpc_calls.store(0U, std::memory_order_relaxed);
        st_rpc_errors.store(0U, std::memory_order_relaxed);
    }

    // ---- Data Plane (One-Shot) ----
    bool notify(std::span<const uint8_t> bytes, uint16_t pid, uint8_t flags) {
        QNO_CHECK_CRITICAL(initialized, "Rail::notify: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::notify: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U) return false;
        return enqueueChunked(pid, static_cast<uint8_t>(flags & ~(FLAG_RPC | FLAG_REQUEST | FLAG_RESPONSE)), bytes);
    }

    bool notify(std::string_view msg, uint16_t pid) {
        return notify(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(msg.data()), msg.size()), pid, FLAG_STRING);
    }

    bool transmitRaw(std::span<const uint8_t> req, std::span<uint8_t> res_buf, size_t& out_len, uint16_t pid, uint32_t timeout_ms, uint8_t req_flags) {
        out_len = 0U;
        QNO_CHECK_CRITICAL(initialized, "Rail::transmit: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::transmit: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U) return false;
        return blockingRequest(pid, static_cast<uint8_t>(req_flags & ~FLAG_RPC), req, res_buf, out_len, timeout_ms);
    }

    bool transmit(std::string_view req, std::span<char> res_buf, size_t& out_len, uint16_t pid, uint32_t timeout_ms) {
        return transmitRaw(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(req.data()), req.size()),
                           std::span<uint8_t>(reinterpret_cast<uint8_t*>(res_buf.data()), res_buf.size()),
                           out_len, pid, timeout_ms, FLAG_STRING);
    }

    bool respond(uint16_t pid, uint8_t req_seq, std::span<const uint8_t> reply, uint8_t flags) {
        QNO_CHECK_CRITICAL(initialized, "Rail::respond: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::respond: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U || reply.size() > MAX_PAYLOAD_SIZE) return false;
        const uint8_t f = static_cast<uint8_t>((flags & ~FLAG_RPC) | FLAG_RESPONSE | FLAG_FIRST | FLAG_LAST);
        return enqueueSingleSlot(pid, f, req_seq, reply);
    }

    bool respond(uint16_t pid, uint8_t req_seq, std::string_view reply) {
        return respond(pid, req_seq, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(reply.data()), reply.size()), FLAG_STRING);
    }

    // ---- Endpoint ----
    Endpoint::Endpoint(uint16_t pid) {
        open(pid);
    }

    Endpoint::~Endpoint() {
        close();
    }

    bool Endpoint::open(uint16_t pid) {
        QNO_CHECK_CRITICAL(initialized, "Rail::Endpoint::open: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::Endpoint::open: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U) return false;

        if (handle_ >= 0) close();

        rx_mutex_.init();
        rx_sem_.init(static_cast<UBaseType_t>(ENDPOINT_QUEUE_DEPTH), 0U);
        rx_head_ = 0U;
        rx_tail_ = 0U;
        rx_count_ = 0U;

        const int32_t h = registerEndpointInternal(pid, &Endpoint::onRxFrame, this);
        if (h < 0) return false;
        handle_ = h;
        pid_ = pid;
        return true;
    }

    void Endpoint::close() {
        if (handle_ >= 0) {
            unregisterEndpointInternal(handle_);
            handle_ = -1;
            pid_ = 0U;
        }
    }

    bool Endpoint::isOpen() const { return handle_ >= 0; }
    uint16_t Endpoint::pid() const { return pid_; }

    void Endpoint::onRxFrame(uint16_t, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload, void* ctx) {
        auto* self = static_cast<Endpoint*>(ctx);
        if (self == nullptr || payload.size() > MAX_PAYLOAD_SIZE) return;

        bool pushed = false;
        {
            QNO::LockGuard guard(self->rx_mutex_);
            if (guard && self->rx_count_ < ENDPOINT_QUEUE_DEPTH) {
                auto& q = self->rx_queue_[self->rx_head_];
                q.length = static_cast<uint16_t>(payload.size());
                q.flags = flags;
                q.seq = seq;
                if (!payload.empty()) {
                    std::memcpy(q.data, payload.data(), payload.size());
                }
                self->rx_head_ = (self->rx_head_ + 1U) % ENDPOINT_QUEUE_DEPTH;
                ++self->rx_count_;
                pushed = true;
            }
        }
        if (pushed) {
            self->rx_sem_.post();
        } else {
            st_rx_drops.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    bool Endpoint::popRaw(std::span<uint8_t> dst, size_t& out_len, RxMeta* meta) {
        out_len = 0U;
        QNO::LockGuard guard(rx_mutex_);
        if (!guard || rx_count_ == 0U) return false;

        //pop first slot (and reassemble contiguous chunks if multi-slot and dst fits)
        const auto& first = rx_queue_[rx_tail_];
        if (first.length > dst.size()) {
            rx_tail_ = (rx_tail_ + 1U) % ENDPOINT_QUEUE_DEPTH;
            --rx_count_;
            st_length_errors.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        if (first.length > 0U) {
            std::memcpy(dst.data(), first.data, first.length);
        }
        size_t total = first.length;
        uint8_t combined_flags = first.flags;
        const uint8_t first_seq = first.seq;
        rx_tail_ = (rx_tail_ + 1U) % ENDPOINT_QUEUE_DEPTH;
        --rx_count_;

        while ((combined_flags & FLAG_LAST) == 0U && rx_count_ > 0U) {
            const auto& next = rx_queue_[rx_tail_];
            if ((next.flags & FLAG_FIRST) != 0U || (total + next.length) > dst.size()) {
                break;
            }
            if (next.length > 0U) {
                std::memcpy(dst.data() + total, next.data, next.length);
            }
            total += next.length;
            combined_flags |= (next.flags & FLAG_LAST);
            rx_tail_ = (rx_tail_ + 1U) % ENDPOINT_QUEUE_DEPTH;
            --rx_count_;
            rx_sem_.wait(QNO::NO_WAIT); //consume extra semaphore token for merged chunk
        }

        out_len = total;
        if (meta != nullptr) {
            meta->flags = combined_flags;
            meta->seq = first_seq;
        }
        return true;
    }

    bool Endpoint::notify(std::span<const uint8_t> bytes, uint8_t flags) const {
        return isOpen() && Rail::notify(bytes, pid_, flags);
    }

    bool Endpoint::notify(std::string_view msg) const {
        return isOpen() && Rail::notify(msg, pid_);
    }

    bool Endpoint::poll(std::span<uint8_t> dst, size_t& out_len, RxMeta* meta) {
        out_len = 0U;
        if (!isOpen() || !rx_sem_.wait(QNO::NO_WAIT)) return false;
        return popRaw(dst, out_len, meta);
    }

    bool Endpoint::poll(std::span<char> dst, size_t& out_len, RxMeta* meta) {
        return poll(std::span<uint8_t>(reinterpret_cast<uint8_t*>(dst.data()), dst.size()), out_len, meta);
    }

    bool Endpoint::wait(std::span<uint8_t> dst, size_t& out_len, int32_t timeout_ms, RxMeta* meta) {
        out_len = 0U;
        if (!isOpen() || !rx_sem_.wait(timeout_ms)) return false;
        return popRaw(dst, out_len, meta);
    }

    bool Endpoint::wait(std::span<char> dst, size_t& out_len, int32_t timeout_ms, RxMeta* meta) {
        return wait(std::span<uint8_t>(reinterpret_cast<uint8_t*>(dst.data()), dst.size()), out_len, timeout_ms, meta);
    }

    bool Endpoint::transmit(std::span<const uint8_t> req, std::span<uint8_t> res_buf, size_t& out_len, uint32_t timeout_ms) const {
        out_len = 0U;
        return isOpen() && Rail::transmitRaw(req, res_buf, out_len, pid_, timeout_ms, FLAG_NONE);
    }

    bool Endpoint::transmit(std::string_view req, std::span<char> res_buf, size_t& out_len, uint32_t timeout_ms) const {
        out_len = 0U;
        return isOpen() && Rail::transmit(req, res_buf, out_len, pid_, timeout_ms);
    }

    bool Endpoint::respond(uint8_t req_seq, std::span<const uint8_t> reply, uint8_t flags) const {
        return isOpen() && Rail::respond(pid_, req_seq, reply, flags);
    }

    bool Endpoint::respond(uint8_t req_seq, std::string_view reply) const {
        return isOpen() && Rail::respond(pid_, req_seq, reply);
    }

    void Endpoint::clear() {
        if (!isOpen()) return;
        QNO::LockGuard guard(rx_mutex_);
        if (!guard) return;
        rx_head_ = 0U;
        rx_tail_ = 0U;
        rx_count_ = 0U;
        while (rx_sem_.wait(QNO::NO_WAIT)) {}
    }

    // ---- RPC Plane ----
    bool bindRaw(uint16_t fn_id, RawRpcHandler handler, void* ctx, DispatchMode mode) {
        QNO_CHECK_CRITICAL(initialized, "Rail::bind: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::bind: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(fn_id < MAX_RPC_FUNCS, "Rail::bind: fn_id out of range", false);
        QNO_CHECK_CRITICAL(handler != nullptr, "Rail::bind: null handler", false);
        if (!initialized || __get_IPSR() != 0U || fn_id >= MAX_RPC_FUNCS || handler == nullptr) return false;

        QNO::LockGuard guard(rpc_mutex);
        if (!guard) return false;
        vtable[fn_id] = { .bound = true, .handler = handler, .ctx = ctx, .mode = mode };
        return true;
    }

    bool unbind(uint16_t fn_id) {
        QNO_CHECK_CRITICAL(initialized, "Rail::unbind: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::unbind: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(fn_id < MAX_RPC_FUNCS, "Rail::unbind: fn_id out of range", false);
        if (!initialized || __get_IPSR() != 0U || fn_id >= MAX_RPC_FUNCS) return false;

        QNO::LockGuard guard(rpc_mutex);
        if (!guard || !vtable[fn_id].bound) return false;
        vtable[fn_id] = {};
        return true;
    }

    bool bind(uint16_t fn_id, void (*fn)(), DispatchMode mode) {
        return bindRaw(fn_id, &voidNoArgTrampoline, reinterpret_cast<void*>(fn), mode);
    }

    bool dispatch() {
        if (!initialized || __get_IPSR() != 0U) return false;

        DeferredRpcEntry entry{};
        {
            QNO::LockGuard guard(deferred_mutex);
            if (!guard || deferred_count == 0U) return false;
            entry = deferred_queue[deferred_tail];
            deferred_tail = (deferred_tail + 1U) % DEFERRED_RPC_QUEUE_DEPTH;
            --deferred_count;
        }

        executeRpcSlot(entry.fn_id, entry.flags, entry.seq, std::span<const uint8_t>(entry.args, entry.length));
        return true;
    }

    size_t dispatchAll() {
        size_t n = 0U;
        while (dispatch()) ++n;
        return n;
    }

    bool triggerRaw(uint16_t fn_id, std::span<const uint8_t> args) {
        QNO_CHECK_CRITICAL(initialized, "Rail::trigger: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::trigger: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U || args.size() > MAX_PAYLOAD_SIZE) return false;
        return enqueueSingleSlot(fn_id, static_cast<uint8_t>(FLAG_RPC | FLAG_FIRST | FLAG_LAST), allocSeq(), args);
    }

    bool trigger(uint16_t fn_id) {
        return triggerRaw(fn_id, {});
    }

    bool callRaw(uint16_t fn_id, std::span<const uint8_t> args, std::span<uint8_t> ret_buf, size_t& out_ret_len, uint32_t timeout_ms) {
        out_ret_len = 0U;
        QNO_CHECK_CRITICAL(initialized, "Rail::call: Rail not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::call: cannot be called from ISR", false);
        if (!initialized || __get_IPSR() != 0U) return false;
        return blockingRequest(fn_id, FLAG_RPC, args, ret_buf, out_ret_len, timeout_ms);
    }

    bool callVoid(uint16_t fn_id, uint32_t timeout_ms) {
        uint8_t dummy[1]{};
        size_t len = 0U;
        return callRaw(fn_id, {}, dummy, len, timeout_ms);
    }

    CallToken callAsyncRaw(uint16_t fn_id, std::span<const uint8_t> args) {
        QNO_CHECK_CRITICAL(initialized, "Rail::callAsync: Rail not initialized", CallToken{});
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Rail::callAsync: cannot be called from ISR", CallToken{});
        if (!initialized || __get_IPSR() != 0U || args.size() > MAX_PAYLOAD_SIZE) return {};

        int8_t slot_idx = -1;
        const uint8_t seq = allocSeq();
        {
            QNO::LockGuard guard(pending_mutex);
            if (!guard) return {};
            for (size_t i = 0U; i < MAX_PENDING_CALLS; ++i) {
                if (!pending[i].in_use) {
                    auto& s = pending[i];
                    s.in_use = true;
                    s.completed = false;
                    s.ok = false;
                    s.is_rpc = true;
                    s.is_async = true;
                    s.id = fn_id;
                    s.seq = seq;
                    s.reply_buf = s.async_buf;
                    s.reply_cap = MAX_PAYLOAD_SIZE;
                    s.reply_len = 0U;
                    s.done.wait(QNO::NO_WAIT);
                    slot_idx = static_cast<int8_t>(i);
                    break;
                }
            }
        }

        if (slot_idx < 0) {
            QNO_CHECK_CRITICAL(false, "Rail::callAsync: no free pending call slots", CallToken{});
            return {};
        }

        const uint8_t wire_flags = static_cast<uint8_t>(FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST);
        if (!enqueueSingleSlot(fn_id, wire_flags, seq, args)) {
            QNO::LockGuard guard(pending_mutex);
            if (guard) pending[static_cast<size_t>(slot_idx)].in_use = false;
            return {};
        }

        return { .slot = slot_idx, .seq = seq, .fn_id = fn_id };
    }

    CallToken callAsync(uint16_t fn_id) {
        return callAsyncRaw(fn_id, {});
    }

    bool collectRaw(CallToken& token, std::span<uint8_t> ret_buf, size_t& out_ret_len) {
        out_ret_len = 0U;
        if (!initialized || !token.valid() || static_cast<size_t>(token.slot) >= MAX_PENDING_CALLS) return false;

        QNO::LockGuard guard(pending_mutex);
        if (!guard) return false;

        auto& s = pending[static_cast<size_t>(token.slot)];
        if (!s.in_use || !s.is_async || s.seq != token.seq || s.id != token.fn_id) {
            token = {};
            return false;
        }
        if (!s.completed) return false;

        bool ok = s.ok && (s.reply_len <= ret_buf.size());
        if (ok && s.reply_len > 0U) {
            std::memcpy(ret_buf.data(), s.async_buf, s.reply_len);
        }
        out_ret_len = ok ? s.reply_len : 0U;

        s.in_use = false;
        s.completed = false;
        s.reply_buf = nullptr;
        s.reply_cap = 0U;
        token = {};
        return ok;
    }

    bool collectVoid(CallToken& token) {
        uint8_t dummy[1]{};
        size_t len = 0U;
        return collectRaw(token, dummy, len);
    }

    void cancel(CallToken& token) {
        if (!initialized || !token.valid() || static_cast<size_t>(token.slot) >= MAX_PENDING_CALLS) {
            token = {};
            return;
        }
        QNO::LockGuard guard(pending_mutex);
        if (guard) {
            auto& s = pending[static_cast<size_t>(token.slot)];
            if (s.in_use && s.is_async && s.seq == token.seq && s.id == token.fn_id) {
                s.in_use = false;
                s.completed = false;
                s.reply_buf = nullptr;
                s.reply_cap = 0U;
            }
        }
        token = {};
    }
}

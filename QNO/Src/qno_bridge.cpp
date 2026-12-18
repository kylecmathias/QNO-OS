#include "qno_bridge.hpp"
#include "qno_config.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "FreeRTOS.h"
#include "task.h"

#include "stm32u5xx_hal.h"
#include "usart.h"

namespace {
    inline constexpr size_t MAX_METHODS = 32U;
    inline constexpr size_t MAX_METHOD_NAME = 48U;
    inline constexpr size_t MAX_PENDING_CALLS = 4U;
    inline constexpr size_t RX_RING_SIZE = 1024U;
    inline constexpr size_t RX_RING_MASK = RX_RING_SIZE - 1U;
    inline constexpr size_t MON_RX_BUF_SIZE = 128U;
    inline constexpr size_t MON_TX_CHUNK_SIZE = 256U;
    inline constexpr uint32_t UART_TX_TIMEOUT_MS = 200U;
    inline constexpr uint32_t ROUTER_SYNC_TIMEOUT_MS = 250U;
    inline constexpr size_t BRIDGE_TASK_STACK_DEPTH = 4096U / sizeof(StackType_t);
    inline constexpr UBaseType_t BRIDGE_TASK_PRIORITY = MAIN_PRIORITY + 1U;

    inline constexpr uint64_t RPC_TYPE_REQUEST = 0U;
    inline constexpr uint64_t RPC_TYPE_RESPONSE = 1U;
    inline constexpr uint64_t RPC_TYPE_NOTIFICATION = 2U;

    static_assert((RX_RING_SIZE & (RX_RING_SIZE - 1U)) == 0U, "RX_RING_SIZE must be a power of 2");
    static_assert(QNO::Bridge::MAX_FRAME_SIZE >= 64U, "MAX_FRAME_SIZE must be >= 64");
    static_assert(BRIDGE_TASK_STACK_DEPTH >= configMINIMAL_STACK_SIZE, "Bridge task stack too small");
    static_assert(BRIDGE_TASK_PRIORITY < configMAX_PRIORITIES, "Bridge task priority exceeds configMAX_PRIORITIES");

    struct MethodSlot {
        bool in_use = false;
        char name[MAX_METHOD_NAME]{};
        size_t name_len = 0;
        QNO::Bridge::RawHandler handler = nullptr;
        void* ctx = nullptr;
    };

    struct PendingCall {
        bool in_use = false;
        uint32_t msgid = 0;
        bool ok = false;
        uint8_t* reply_buf = nullptr;
        size_t reply_cap = 0;
        size_t reply_len = 0;
        QNO::Semaphore done{};
    };

    uint8_t rx_ring[RX_RING_SIZE]{};
    std::atomic<uint32_t> rx_head{0};
    std::atomic<uint32_t> rx_tail{0};
    uint8_t rx_isr_byte = 0;
    QNO::Semaphore rx_sem{};

    uint8_t rx_accum[QNO::Bridge::MAX_FRAME_SIZE]{};
    size_t rx_accum_len = 0;

    uint8_t rx_frame_copy[QNO::Bridge::MAX_FRAME_SIZE]{};
    uint8_t rx_res_buf[QNO::Bridge::MAX_FRAME_SIZE]{};
    uint8_t tx_frame_buf[QNO::Bridge::MAX_FRAME_SIZE]{};

    MethodSlot methods[MAX_METHODS]{};
    PendingCall pending[MAX_PENDING_CALLS]{};
    QNO::Mutex tx_mutex{};
    QNO::Mutex reg_mutex{};
    QNO::Mutex pending_mutex{};
    QNO::Mutex mon_rx_mutex{};
    std::atomic<uint32_t> next_msgid{1U};

    uint8_t mon_rx_buf[MON_RX_BUF_SIZE]{};
    size_t mon_rx_head = 0U;
    size_t mon_rx_tail = 0U;

    StaticTask_t bridge_tcb{};
    StackType_t bridge_stack[BRIDGE_TASK_STACK_DEPTH]{};

    bool initialized = false;
    bool router_synced = false;

    void ringPushFromISR(uint8_t byte) {
        const uint32_t head = rx_head.load(std::memory_order_relaxed);
        const uint32_t next = (head + 1U) & RX_RING_MASK;
        if (next != rx_tail.load(std::memory_order_acquire)) {
            rx_ring[head] = byte;
            rx_head.store(next, std::memory_order_release);
        }
    }

    size_t ringPopBatch(uint8_t* dst, size_t max_len) {
        size_t count = 0;
        uint32_t tail = rx_tail.load(std::memory_order_relaxed);
        const uint32_t head = rx_head.load(std::memory_order_acquire);
        while (count < max_len && tail != head) {
            dst[count++] = rx_ring[tail];
            tail = (tail + 1U) & RX_RING_MASK;
        }
        if (count > 0U) {
            rx_tail.store(tail, std::memory_order_release);
        }
        return count;
    }

    bool transmitFrameUnlocked(std::span<const uint8_t> frame) {
        return HAL_UART_Transmit(&hlpuart1, const_cast<uint8_t*>(frame.data()),
                                 static_cast<uint16_t>(frame.size()), UART_TX_TIMEOUT_MS) == HAL_OK;
    }

    void sendErrorResponse(uint32_t msgid, std::string_view err_msg) {
        QNO::LockGuard guard(tx_mutex);
        if (!guard) return;
        QNO::MsgPack::Writer w(tx_frame_buf);
        if (w.writeArrayHeader(4U) &&
            w.writeUint(RPC_TYPE_RESPONSE) &&
            w.writeUint(msgid) &&
            w.writeString(err_msg) &&
            w.writeNil() &&
            w.ok()) {
            transmitFrameUnlocked(w.written());
        }
    }

    void sendOkResponse(uint32_t msgid, std::span<const uint8_t> packed_result) {
        QNO::LockGuard guard(tx_mutex);
        if (!guard) return;
        QNO::MsgPack::Writer w(tx_frame_buf);
        if (w.writeArrayHeader(4U) &&
            w.writeUint(RPC_TYPE_RESPONSE) &&
            w.writeUint(msgid) &&
            w.writeNil() &&
            w.writeRaw(packed_result) &&
            w.ok()) {
            transmitFrameUnlocked(w.written());
        }
    }

    bool findHandler(std::string_view method, QNO::Bridge::RawHandler& out_handler, void*& out_ctx) {
        QNO::LockGuard guard(reg_mutex);
        if (!guard) return false;

        for (const auto& slot : methods) {
            if (slot.in_use && slot.name_len == method.size() &&
                std::memcmp(slot.name, method.data(), slot.name_len) == 0) {
                out_handler = slot.handler;
                out_ctx = slot.ctx;
                return true;
            }
        }
        return false;
    }

    void handleRequest(QNO::MsgPack::Reader& r) {
        uint64_t msgid64 = 0;
        std::string_view method{};
        std::span<const uint8_t> raw_params{};

        if (!r.readUint(msgid64) || !r.readString(method) || !r.readRawValue(raw_params)) {
            return;
        }

        const uint32_t msgid = static_cast<uint32_t>(msgid64);
        QNO::Bridge::RawHandler handler = nullptr;
        void* ctx = nullptr;

        if (!findHandler(method, handler, ctx)) {
            sendErrorResponse(msgid, "method not found");
            return;
        }

        QNO::MsgPack::Reader args_reader(raw_params);
        QNO::MsgPack::Writer res_writer(rx_res_buf);

        if (handler(args_reader, res_writer, ctx) && res_writer.ok()) {
            if (res_writer.size() == 0U) {
                res_writer.writeNil();
            }
            sendOkResponse(msgid, res_writer.written());
        } else {
            sendErrorResponse(msgid, "handler error");
        }
    }

    void handleResponse(QNO::MsgPack::Reader& r) {
        uint64_t msgid64 = 0;
        std::span<const uint8_t> raw_err{};
        std::span<const uint8_t> raw_res{};

        if (!r.readUint(msgid64) || !r.readRawValue(raw_err) || !r.readRawValue(raw_res)) {
            return;
        }

        const uint32_t msgid = static_cast<uint32_t>(msgid64);
        const bool is_ok = (raw_err.size() == 1U && raw_err[0] == 0xC0U); //nil error

        QNO::LockGuard guard(pending_mutex);
        if (!guard) return;

        for (auto& slot : pending) {
            if (slot.in_use && slot.msgid == msgid) {
                if (is_ok && raw_res.size() <= slot.reply_cap) {
                    if (slot.reply_buf != nullptr && !raw_res.empty()) {
                        std::memcpy(slot.reply_buf, raw_res.data(), raw_res.size());
                    }
                    slot.reply_len = raw_res.size();
                    slot.ok = true;
                } else {
                    slot.reply_len = 0U;
                    slot.ok = false;
                }
                slot.done.post();
                return;
            }
        }
    }

    void handleNotification(QNO::MsgPack::Reader& r) {
        std::string_view method{};
        std::span<const uint8_t> raw_params{};

        if (!r.readString(method) || !r.readRawValue(raw_params)) {
            return;
        }

        QNO::Bridge::RawHandler handler = nullptr;
        void* ctx = nullptr;
        if (!findHandler(method, handler, ctx)) {
            return;
        }

        uint8_t dummy_buf[32]{};
        QNO::MsgPack::Reader args_reader(raw_params);
        QNO::MsgPack::Writer dummy_writer(dummy_buf);
        handler(args_reader, dummy_writer, ctx);
    }

    void processFrame(std::span<const uint8_t> frame) {
        QNO::MsgPack::Reader r(frame);
        uint32_t arr_len = 0;
        uint64_t msg_type = 0;
        if (!r.readArrayHeader(arr_len) || !r.readUint(msg_type)) {
            return;
        }

        if (msg_type == RPC_TYPE_REQUEST && arr_len == 4U) {
            handleRequest(r);
        } else if (msg_type == RPC_TYPE_RESPONSE && arr_len == 4U) {
            handleResponse(r);
        } else if (msg_type == RPC_TYPE_NOTIFICATION && arr_len == 3U) {
            handleNotification(r);
        }
    }

    void bridgeRxTask(void*) {
        for (;;) {
            QNO::Bridge::poll();
            rx_sem.wait(20);
        }
    }
}

extern "C" __attribute__((weak)) void qno_usart1_rx_cplt_isr() {}
extern "C" __attribute__((weak)) void qno_usart1_error_isr() {}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart == nullptr) return;
    if (huart->Instance == LPUART1) {
        ringPushFromISR(rx_isr_byte);
        HAL_UART_Receive_IT(&hlpuart1, &rx_isr_byte, 1U);
        rx_sem.postFromISR();
    } else if (huart->Instance == USART1) {
        qno_usart1_rx_cplt_isr();
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart == nullptr) return;
    if (huart->Instance == LPUART1) {
        HAL_UART_Receive_IT(&hlpuart1, &rx_isr_byte, 1U);
    } else if (huart->Instance == USART1) {
        qno_usart1_error_isr();
    }
}

namespace QNO::Bridge {
    void init() {
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Bridge::init: cannot be called from ISR");
        if (initialized) return;

#if defined(QNO_STDIO_LPUART1) && QNO_STDIO_LPUART1 && !(defined(QNO_STDIO_BRIDGE_MONITOR) && QNO_STDIO_BRIDGE_MONITOR)
        QNO_CHECK_WARN(false, "Bridge::init: QNO_STDIO_LPUART1 is enabled; stdio and Bridge share LPUART1");
#endif

        tx_mutex.init();
        reg_mutex.init();
        pending_mutex.init();
        mon_rx_mutex.init();
        rx_sem.init(1U, 0U);

        for (auto& slot : pending) {
            slot.in_use = false;
            slot.done.init(1U, 0U);
        }

        for (auto& slot : methods) {
            slot = {};
        }

        rx_head.store(0U, std::memory_order_relaxed);
        rx_tail.store(0U, std::memory_order_relaxed);
        rx_accum_len = 0U;
        mon_rx_head = 0U;
        mon_rx_tail = 0U;
        next_msgid.store(1U, std::memory_order_relaxed);
        router_synced = false;

        [[maybe_unused]] TaskHandle_t handle = xTaskCreateStatic(
            bridgeRxTask, "qno_bridge", BRIDGE_TASK_STACK_DEPTH,
            nullptr, BRIDGE_TASK_PRIORITY, bridge_stack, &bridge_tcb
        );
        QNO_CHECK_FATAL(handle != nullptr, "Bridge::init: failed to create Bridge RX task");

        initialized = true;

        HAL_UART_Receive_IT(&hlpuart1, &rx_isr_byte, 1U);

        uint8_t empty_args[1] = { 0x90U };
        uint8_t reply_buf[32]{};
        size_t reply_len = 0U;
        router_synced = callRaw("$/reset", empty_args, reply_buf, reply_len, ROUTER_SYNC_TIMEOUT_MS);
    }

    bool isReady() {
        return initialized && router_synced;
    }

    bool isMonitorConnected() {
        if (!initialized || __get_IPSR() != 0U) return false;
        bool connected = false;
        if (!callWithTimeout("mon/connected", ROUTER_SYNC_TIMEOUT_MS, connected)) {
            return false;
        }
        return connected;
    }

    void monitorReset() {
        if (!initialized || __get_IPSR() != 0U) return;
        {
            QNO::LockGuard guard(mon_rx_mutex);
            if (guard) {
                mon_rx_head = 0U;
                mon_rx_tail = 0U;
            }
        }
        uint8_t empty_args[1] = { 0x90U };
        notifyRaw("mon/reset", empty_args);
    }

    size_t monitorWrite(std::span<const uint8_t> data) {
        if (!initialized || data.empty() || __get_IPSR() != 0U) return 0U;

        size_t sent = 0U;
        while (sent < data.size()) {
            const size_t remaining = data.size() - sent;
            const size_t chunk_len = (remaining > MON_TX_CHUNK_SIZE) ? MON_TX_CHUNK_SIZE : remaining;

            uint8_t arg_buf[MON_TX_CHUNK_SIZE + 8U]{};
            MsgPack::Writer w(arg_buf);
            const std::string_view sv(reinterpret_cast<const char*>(data.data() + sent), chunk_len);
            if (!w.writeArrayHeader(1U) || !w.writeString(sv) || !w.ok()) {
                break;
            }
            if (!notifyRaw("mon/write", w.written())) {
                break;
            }
            sent += chunk_len;
        }
        return sent;
    }

    size_t monitorRead(std::span<uint8_t> out_buf) {
        if (!initialized || out_buf.empty() || __get_IPSR() != 0U) return 0U;

        QNO::LockGuard guard(mon_rx_mutex);
        if (!guard) return 0U;

        if (mon_rx_head < mon_rx_tail) {
            const size_t avail = mon_rx_tail - mon_rx_head;
            const size_t take = (avail < out_buf.size()) ? avail : out_buf.size();
            std::memcpy(out_buf.data(), mon_rx_buf + mon_rx_head, take);
            mon_rx_head += take;
            if (mon_rx_head == mon_rx_tail) {
                mon_rx_head = 0U;
                mon_rx_tail = 0U;
            }
            return take;
        }

        const uint32_t req_len = static_cast<uint32_t>(MON_RX_BUF_SIZE);
        uint8_t arg_buf[16]{};
        MsgPack::Writer w(arg_buf);
        if (!w.writeArrayHeader(1U) || !w.writeUint(req_len) || !w.ok()) {
            return 0U;
        }

        uint8_t reply_buf[MAX_FRAME_SIZE]{};
        size_t reply_len = 0U;
        if (!callRaw("mon/read", w.written(), reply_buf, reply_len, ROUTER_SYNC_TIMEOUT_MS) || reply_len == 0U) {
            return 0U;
        }

        MsgPack::Reader r(std::span<const uint8_t>(reply_buf, reply_len));
        if (r.isNil()) {
            return 0U;
        }

        std::span<const uint8_t> payload{};
        std::string_view payload_str{};
        if (!r.readBin(payload)) {
            MsgPack::Reader r2(std::span<const uint8_t>(reply_buf, reply_len));
            if (r2.readString(payload_str)) {
                payload = std::span<const uint8_t>(
                    reinterpret_cast<const uint8_t*>(payload_str.data()), payload_str.size());
            } else {
                return 0U;
            }
        }

        if (payload.empty()) return 0U;

        const size_t take = (payload.size() < out_buf.size()) ? payload.size() : out_buf.size();
        std::memcpy(out_buf.data(), payload.data(), take);

        const size_t leftover = payload.size() - take;
        if (leftover > 0U) {
            const size_t keep = (leftover > MON_RX_BUF_SIZE) ? MON_RX_BUF_SIZE : leftover;
            std::memcpy(mon_rx_buf, payload.data() + take, keep);
            mon_rx_head = 0U;
            mon_rx_tail = keep;
        }

        return take;
    }

    void poll() {
        if (!initialized) return;

        for (;;) {
            if (rx_accum_len < sizeof(rx_accum)) {
                const size_t pulled = ringPopBatch(rx_accum + rx_accum_len, sizeof(rx_accum) - rx_accum_len);
                rx_accum_len += pulled;
                if (pulled == 0U && rx_accum_len == 0U) {
                    return;
                }
            }

            if (rx_accum_len == 0U) return;

            size_t frame_len = 0U;
            const auto status = MsgPack::measureFrame(std::span<const uint8_t>(rx_accum, rx_accum_len), frame_len);

            if (status == MsgPack::FrameStatus::COMPLETE && frame_len > 0U) {
                std::memcpy(rx_frame_copy, rx_accum, frame_len);
                rx_accum_len -= frame_len;
                if (rx_accum_len > 0U) {
                    std::memmove(rx_accum, rx_accum + frame_len, rx_accum_len);
                }
                processFrame(std::span<const uint8_t>(rx_frame_copy, frame_len));
                continue;
            }

            if (status == MsgPack::FrameStatus::INVALID) {
                --rx_accum_len;
                if (rx_accum_len > 0U) {
                    std::memmove(rx_accum, rx_accum + 1U, rx_accum_len);
                }
                continue;
            }

            if (rx_accum_len >= sizeof(rx_accum)) {
                --rx_accum_len;
                std::memmove(rx_accum, rx_accum + 1U, rx_accum_len);
                continue;
            }

            return;
        }
    }

    bool provideRaw(std::string_view method, RawHandler handler, void* ctx) {
        QNO_CHECK_CRITICAL(initialized, "Bridge::provideRaw: Bridge not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Bridge::provideRaw: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(!method.empty() && method.size() < MAX_METHOD_NAME, "Bridge::provideRaw: invalid method name length", false);
        QNO_CHECK_CRITICAL(handler != nullptr, "Bridge::provideRaw: null handler", false);

        if (!initialized || method.empty() || method.size() >= MAX_METHOD_NAME || handler == nullptr) {
            return false;
        }

        bool stored = false;
        {
            QNO::LockGuard guard(reg_mutex);
            if (!guard) return false;

            for (auto& slot : methods) {
                if (slot.in_use && slot.name_len == method.size() &&
                    std::memcmp(slot.name, method.data(), slot.name_len) == 0) {
                    slot.handler = handler;
                    slot.ctx = ctx;
                    stored = true;
                    break;
                }
            }

            if (!stored) {
                for (auto& slot : methods) {
                    if (!slot.in_use) {
                        slot.in_use = true;
                        std::memcpy(slot.name, method.data(), method.size());
                        slot.name[method.size()] = '\0';
                        slot.name_len = method.size();
                        slot.handler = handler;
                        slot.ctx = ctx;
                        stored = true;
                        break;
                    }
                }
            }
        }

        if (!stored) {
            QNO_CHECK_CRITICAL(false, "Bridge::provideRaw: method registry full", false);
            return false;
        }

        uint8_t arg_buf[MAX_METHOD_NAME + 8U]{};
        MsgPack::Writer w(arg_buf);
        if (w.writeArrayHeader(1U) && w.writeString(method) && w.ok()) {
            uint8_t reply_buf[32]{};
            size_t reply_len = 0U;
            if (callRaw("$/register", w.written(), reply_buf, reply_len, ROUTER_SYNC_TIMEOUT_MS)) {
                router_synced = true;
            }
        }

        return true;
    }

    bool unprovide(std::string_view method) {
        QNO_CHECK_CRITICAL(initialized, "Bridge::unprovide: Bridge not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Bridge::unprovide: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(!method.empty() && method.size() < MAX_METHOD_NAME, "Bridge::unprovide: invalid method name", false);

        if (!initialized || method.empty() || method.size() >= MAX_METHOD_NAME) return false;

        bool removed = false;
        {
            QNO::LockGuard guard(reg_mutex);
            if (!guard) return false;

            for (auto& slot : methods) {
                if (slot.in_use && slot.name_len == method.size() &&
                    std::memcmp(slot.name, method.data(), slot.name_len) == 0) {
                    slot = {};
                    removed = true;
                    break;
                }
            }
        }

        if (!removed) return false;

        uint8_t arg_buf[MAX_METHOD_NAME + 8U]{};
        MsgPack::Writer w(arg_buf);
        if (w.writeArrayHeader(1U) && w.writeString(method) && w.ok()) {
            uint8_t reply_buf[32]{};
            size_t reply_len = 0U;
            callRaw("$/unregister", w.written(), reply_buf, reply_len, ROUTER_SYNC_TIMEOUT_MS);
        }

        return true;
    }

    bool callRaw(std::string_view method,
                 std::span<const uint8_t> packed_args,
                 std::span<uint8_t> reply_buf,
                 size_t& reply_len,
                 uint32_t timeout_ms) {
        reply_len = 0U;
        QNO_CHECK_CRITICAL(initialized, "Bridge::callRaw: Bridge not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Bridge::callRaw: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(!method.empty(), "Bridge::callRaw: empty method name", false);

        if (!initialized || method.empty()) return false;

        PendingCall* slot = nullptr;
        const uint32_t msgid = next_msgid.fetch_add(1U, std::memory_order_relaxed);
        {
            QNO::LockGuard guard(pending_mutex);
            if (!guard) return false;

            for (auto& s : pending) {
                if (!s.in_use) {
                    s.in_use = true;
                    s.msgid = msgid;
                    s.ok = false;
                    s.reply_buf = reply_buf.data();
                    s.reply_cap = reply_buf.size();
                    s.reply_len = 0U;
                    s.done.wait(QNO::NO_WAIT);
                    slot = &s;
                    break;
                }
            }
        }

        if (slot == nullptr) {
            QNO_CHECK_CRITICAL(false, "Bridge::callRaw: no free pending call slots", false);
            return false;
        }

        bool tx_ok = false;
        {
            QNO::LockGuard guard(tx_mutex);
            if (guard) {
                MsgPack::Writer w(tx_frame_buf);
                const bool encoded = w.writeArrayHeader(4U) &&
                                     w.writeUint(RPC_TYPE_REQUEST) &&
                                     w.writeUint(msgid) &&
                                     w.writeString(method) &&
                                     w.writeRaw(packed_args) &&
                                     w.ok();
                if (encoded) {
                    tx_ok = transmitFrameUnlocked(w.written());
                }
            }
        }

        bool ok = false;
        if (tx_ok) {
            if (slot->done.wait(static_cast<int32_t>(timeout_ms))) {
                ok = slot->ok;
                reply_len = slot->reply_len;
            }
        }

        {
            QNO::LockGuard guard(pending_mutex);
            if (guard) {
                slot->in_use = false;
                slot->reply_buf = nullptr;
                slot->reply_cap = 0U;
            }
        }

        return ok;
    }

    bool notifyRaw(std::string_view method, std::span<const uint8_t> packed_args) {
        QNO_CHECK_CRITICAL(initialized, "Bridge::notifyRaw: Bridge not initialized", false);
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Bridge::notifyRaw: cannot be called from ISR", false);
        QNO_CHECK_CRITICAL(!method.empty(), "Bridge::notifyRaw: empty method name", false);

        if (!initialized || method.empty()) return false;

        QNO::LockGuard guard(tx_mutex);
        if (!guard) return false;
        MsgPack::Writer w(tx_frame_buf);
        const bool encoded = w.writeArrayHeader(3U) &&
                             w.writeUint(RPC_TYPE_NOTIFICATION) &&
                             w.writeString(method) &&
                             w.writeRaw(packed_args) &&
                             w.ok();
        if (!encoded) return false;

        return transmitFrameUnlocked(w.written());
    }
}
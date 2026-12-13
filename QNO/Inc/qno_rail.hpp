#pragma once

#include "qno_config.hpp"
#include "qno_lock.hpp"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>
#include <type_traits>

#define RAILDATA struct [[gnu::packed]]

namespace QNO::Rail {
    inline constexpr size_t SLOT_SIZE = QNO_RAIL_SLOT_SIZE;
    inline constexpr size_t HEADER_SIZE = 8U;
    inline constexpr size_t CRC_SIZE = 2U;
    inline constexpr size_t MAX_PAYLOAD_SIZE = SLOT_SIZE - HEADER_SIZE - CRC_SIZE;
    inline constexpr uint16_t FRAME_MAGIC = 0x524CU; //"RL"
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t ENDPOINT_QUEUE_DEPTH = QNO_RAIL_ENDPOINT_QUEUE_DEPTH;
    inline constexpr size_t MAX_RPC_FUNCS = QNO_RAIL_MAX_RPC_FUNCS;

    static_assert(SLOT_SIZE >= 32U && SLOT_SIZE <= 512U && ((SLOT_SIZE & (SLOT_SIZE - 1U)) == 0U), "QNO_RAIL_SLOT_SIZE must be a power of 2 in [32, 64, 128, 256, 512]");
    static_assert(ENDPOINT_QUEUE_DEPTH >= 1U, "QNO_RAIL_ENDPOINT_QUEUE_DEPTH must be >= 1");
    static_assert(MAX_RPC_FUNCS >= 1U && MAX_RPC_FUNCS <= 256U, "QNO_RAIL_MAX_RPC_FUNCS must be in [1..256]");

    //frame header flags
    inline constexpr uint8_t FLAG_NONE = 0x00U;
    inline constexpr uint8_t FLAG_MORE = 0x01U; //more TX slots queued behind this one
    inline constexpr uint8_t FLAG_FIRST = 0x02U; //first chunk of message
    inline constexpr uint8_t FLAG_LAST = 0x04U; //final chunk of message
    inline constexpr uint8_t FLAG_REQUEST = 0x08U; //expects FLAG_RESPONSE
    inline constexpr uint8_t FLAG_RESPONSE = 0x10U; //reply matching request seq
    inline constexpr uint8_t FLAG_STRING = 0x20U; //UTF-8/ASCII payload
    inline constexpr uint8_t FLAG_RPC = 0x40U; //0 = data (id=pid), 1 = RPC (id=fn_id)
    inline constexpr uint8_t FLAG_ERROR = 0x80U; //remote RPC error or unbound fn_id

    //8-byte wire header: [FrameHeader][payload][uint16_t crc16][zero pad...]
    RAILDATA FrameHeader {
        uint16_t magic; //FRAME_MAGIC, 0x0000 = idle SPI slot
        uint16_t id; //endpoint pid or RPC vtable fn_id
        uint8_t flags;
        uint8_t seq;
        uint16_t length;
    };
    static_assert(sizeof(FrameHeader) == HEADER_SIZE, "FrameHeader must be exactly 8 bytes");

    struct RxMeta {
        uint8_t flags = FLAG_NONE;
        uint8_t seq = 0U;
    };

    enum class DispatchMode : uint8_t {
        IMMEDIATE = 0U, //run directly on qno_rail task
        DEFERRED = 1U //queue until user calls dispatch()
    };

    //non-blocking handle returned by callAsync()
    struct CallToken {
        int8_t slot = -1;
        uint8_t seq = 0U;
        uint16_t fn_id = 0U;
        bool valid() const { return slot >= 0; }
    };

    struct Stats {
        uint32_t tx_frames = 0U;
        uint32_t rx_frames = 0U;
        uint32_t crc_errors = 0U;
        uint32_t length_errors = 0U;
        uint32_t tx_drops = 0U;
        uint32_t rx_drops = 0U;
        uint32_t spi_errors = 0U;
        uint32_t rpc_calls = 0U;
        uint32_t rpc_errors = 0U;
    };

    //trivially copyable struct or scalar fitting in a single slot
    template <typename T>
    concept RailPayload =
        std::is_trivially_copyable_v<T> &&
        !std::is_pointer_v<T> &&
        !std::is_array_v<std::remove_cvref_t<T>> &&
        !std::same_as<std::remove_cvref_t<T>, std::string_view> &&
        !std::same_as<std::remove_cvref_t<T>, std::span<const uint8_t>> &&
        !std::same_as<std::remove_cvref_t<T>, std::span<uint8_t>> &&
        !std::same_as<std::remove_cvref_t<T>, std::span<char>> &&
        (sizeof(T) > 0U) &&
        (sizeof(T) <= MAX_PAYLOAD_SIZE);

    //bus control
    void init();
    void processRx(); //drains DMA RX ring into endpoints and RPC handlers
    uint16_t crc16(std::span<const uint8_t> data); //CRC-16-CCITT (0x1021, init 0xFFFF)
    Stats getStats();
    void resetStats();

    //data plane (one-shot)
    bool notify(std::span<const uint8_t> bytes, uint16_t pid, uint8_t flags = FLAG_NONE);
    bool notify(std::string_view msg, uint16_t pid);
    template <RailPayload T> bool notify(const T& data, uint16_t pid) {
        return notify(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&data), sizeof(T)), pid, FLAG_NONE);
    }

    bool transmitRaw(std::span<const uint8_t> req, std::span<uint8_t> res_buf, size_t& out_len, uint16_t pid, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS, uint8_t req_flags = FLAG_NONE);
    bool transmit(std::string_view req, std::span<char> res_buf, size_t& out_len, uint16_t pid, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    template <RailPayload TReq, RailPayload TRes> bool transmit(const TReq& req, TRes& res, uint16_t pid, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) {
        uint8_t buf[sizeof(TRes)]{};
        size_t len = 0U;
        if (!transmitRaw(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&req), sizeof(TReq)), buf, len, pid, timeout_ms, FLAG_NONE) || len != sizeof(TRes)) {
            return false;
        }
        std::memcpy(&res, buf, sizeof(TRes));
        return true;
    }

    bool respond(uint16_t pid, uint8_t req_seq, std::span<const uint8_t> reply, uint8_t flags = FLAG_NONE);
    bool respond(uint16_t pid, uint8_t req_seq, std::string_view reply);
    template <RailPayload T> bool respond(uint16_t pid, uint8_t req_seq, const T& reply) {
        return respond(pid, req_seq, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&reply), sizeof(T)), FLAG_NONE);
    }

    //stateful RX/TX endpoint bound to a pid
    class Endpoint {
    public:
        Endpoint() = default;
        explicit Endpoint(uint16_t pid);
        ~Endpoint();

        Endpoint(const Endpoint&) = delete;
        Endpoint& operator=(const Endpoint&) = delete;
        Endpoint(Endpoint&&) = delete;
        Endpoint& operator=(Endpoint&&) = delete;

        bool open(uint16_t pid);
        void close();
        bool isOpen() const;
        uint16_t pid() const;

        bool notify(std::span<const uint8_t> bytes, uint8_t flags = FLAG_NONE) const;
        bool notify(std::string_view msg) const;
        template <RailPayload T> bool notify(const T& data) const {
            return isOpen() && Rail::notify(data, pid_);
        }

        bool poll(std::span<uint8_t> dst, size_t& out_len, RxMeta* meta = nullptr);
        bool poll(std::span<char> dst, size_t& out_len, RxMeta* meta = nullptr);
        template <RailPayload T> bool poll(T& out, RxMeta* meta = nullptr) {
            uint8_t buf[sizeof(T)]{};
            size_t len = 0U;
            if (!poll(std::span<uint8_t>(buf, sizeof(T)), len, meta) || len != sizeof(T)) {
                return false;
            }
            std::memcpy(&out, buf, sizeof(T));
            return true;
        }

        bool wait(std::span<uint8_t> dst, size_t& out_len, int32_t timeout_ms = QNO::WAIT_FOREVER, RxMeta* meta = nullptr);
        bool wait(std::span<char> dst, size_t& out_len, int32_t timeout_ms = QNO::WAIT_FOREVER, RxMeta* meta = nullptr);
        template <RailPayload T> bool wait(T& out, int32_t timeout_ms = QNO::WAIT_FOREVER, RxMeta* meta = nullptr) {
            uint8_t buf[sizeof(T)]{};
            size_t len = 0U;
            if (!wait(std::span<uint8_t>(buf, sizeof(T)), len, timeout_ms, meta) || len != sizeof(T)) {
                return false;
            }
            std::memcpy(&out, buf, sizeof(T));
            return true;
        }

        bool transmit(std::span<const uint8_t> req, std::span<uint8_t> res_buf, size_t& out_len, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool transmit(std::string_view req, std::span<char> res_buf, size_t& out_len, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        template <RailPayload TReq, RailPayload TRes> bool transmit(const TReq& req, TRes& res, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const {
            return isOpen() && Rail::transmit(req, res, pid_, timeout_ms);
        }

        bool respond(uint8_t req_seq, std::span<const uint8_t> reply, uint8_t flags = FLAG_NONE) const;
        bool respond(uint8_t req_seq, std::string_view reply) const;
        template <RailPayload T> bool respond(uint8_t req_seq, const T& reply) const {
            return isOpen() && Rail::respond(pid_, req_seq, reply);
        }

        void clear();

    private:
        struct QueuedSlot {
            uint16_t length = 0U;
            uint8_t flags = FLAG_NONE;
            uint8_t seq = 0U;
            uint8_t data[MAX_PAYLOAD_SIZE]{};
        };

        static void onRxFrame(uint16_t pid, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload, void* ctx);
        bool popRaw(std::span<uint8_t> dst, size_t& out_len, RxMeta* meta);

        int32_t handle_ = -1;
        uint16_t pid_ = 0U;
        QNO::Mutex rx_mutex_{};
        QNO::Semaphore rx_sem_{};
        QueuedSlot rx_queue_[ENDPOINT_QUEUE_DEPTH]{};
        size_t rx_head_ = 0U;
        size_t rx_tail_ = 0U;
        size_t rx_count_ = 0U;
    };

    //RPC plane (O(1) vtable indexed by fn_id)
    using RawRpcHandler = bool (*)(std::span<const uint8_t> args, std::span<uint8_t> reply_buf, size_t& out_reply_len, void* ctx);

    bool bindRaw(uint16_t fn_id, RawRpcHandler handler, void* ctx = nullptr, DispatchMode mode = DispatchMode::IMMEDIATE);
    bool unbind(uint16_t fn_id);

    namespace detail {
        template <RailPayload TArg, typename FnPtr>
        bool trampolineVoidArg(std::span<const uint8_t> args, std::span<uint8_t>, size_t& out_len, void* ctx) {
            if (args.size() != sizeof(TArg)) return false;
            TArg arg{};
            std::memcpy(&arg, args.data(), sizeof(TArg));
            reinterpret_cast<FnPtr>(ctx)(arg);
            out_len = 0U;
            return true;
        }

        template <RailPayload TRet>
        bool trampolineRetVoid(std::span<const uint8_t> args, std::span<uint8_t> reply_buf, size_t& out_len, void* ctx) {
            if (!args.empty() || reply_buf.size() < sizeof(TRet)) return false;
            const TRet ret = reinterpret_cast<TRet (*)()>(ctx)();
            std::memcpy(reply_buf.data(), &ret, sizeof(TRet));
            out_len = sizeof(TRet);
            return true;
        }

        template <RailPayload TRet, RailPayload TArg, typename FnPtr>
        bool trampolineRetArg(std::span<const uint8_t> args, std::span<uint8_t> reply_buf, size_t& out_len, void* ctx) {
            if (args.size() != sizeof(TArg) || reply_buf.size() < sizeof(TRet)) return false;
            TArg arg{};
            std::memcpy(&arg, args.data(), sizeof(TArg));
            const TRet ret = reinterpret_cast<FnPtr>(ctx)(arg);
            std::memcpy(reply_buf.data(), &ret, sizeof(TRet));
            out_len = sizeof(TRet);
            return true;
        }
    }

    bool bind(uint16_t fn_id, void (*fn)(), DispatchMode mode = DispatchMode::IMMEDIATE);
    template <RailPayload TArg> bool bind(uint16_t fn_id, void (*fn)(const TArg&), DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bindRaw(fn_id, &detail::trampolineVoidArg<TArg, void (*)(const TArg&)>, reinterpret_cast<void*>(fn), mode);
    }
    template <RailPayload TArg> bool bind(uint16_t fn_id, void (*fn)(TArg), DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bindRaw(fn_id, &detail::trampolineVoidArg<TArg, void (*)(TArg)>, reinterpret_cast<void*>(fn), mode);
    }
    template <RailPayload TRet> bool bind(uint16_t fn_id, TRet (*fn)(), DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bindRaw(fn_id, &detail::trampolineRetVoid<TRet>, reinterpret_cast<void*>(fn), mode);
    }
    template <RailPayload TRet, RailPayload TArg> bool bind(uint16_t fn_id, TRet (*fn)(const TArg&), DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bindRaw(fn_id, &detail::trampolineRetArg<TRet, TArg, TRet (*)(const TArg&)>, reinterpret_cast<void*>(fn), mode);
    }
    template <RailPayload TRet, RailPayload TArg> bool bind(uint16_t fn_id, TRet (*fn)(TArg), DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bindRaw(fn_id, &detail::trampolineRetArg<TRet, TArg, TRet (*)(TArg)>, reinterpret_cast<void*>(fn), mode);
    }
    template <typename TLambda> requires requires(TLambda l) { +l; } bool bind(uint16_t fn_id, TLambda lambda, DispatchMode mode = DispatchMode::IMMEDIATE) {
        return bind(fn_id, +lambda, mode);
    }

    //executes queued DEFERRED incoming MPU -> MCU RPC calls
    bool dispatch();
    size_t dispatchAll();

    //fire-and-forget MCU -> MPU call
    bool triggerRaw(uint16_t fn_id, std::span<const uint8_t> args = {});
    bool trigger(uint16_t fn_id);
    template <RailPayload TArg> bool trigger(uint16_t fn_id, const TArg& arg) {
        return triggerRaw(fn_id, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg)));
    }

    //blocking MCU -> MPU call
    bool callRaw(uint16_t fn_id, std::span<const uint8_t> args, std::span<uint8_t> ret_buf, size_t& out_ret_len, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool callVoid(uint16_t fn_id, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    template <RailPayload TArg> bool callVoid(uint16_t fn_id, const TArg& arg, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) {
        uint8_t dummy[1]{};
        size_t len = 0U;
        return callRaw(fn_id, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg)), dummy, len, timeout_ms);
    }
    template <RailPayload TRet> bool call(uint16_t fn_id, TRet& out_ret, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) {
        uint8_t buf[sizeof(TRet)]{};
        size_t len = 0U;
        if (!callRaw(fn_id, {}, buf, len, timeout_ms) || len != sizeof(TRet)) return false;
        std::memcpy(&out_ret, buf, sizeof(TRet));
        return true;
    }
    template <RailPayload TArg, RailPayload TRet> bool call(uint16_t fn_id, const TArg& arg, TRet& out_ret, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) {
        uint8_t buf[sizeof(TRet)]{};
        size_t len = 0U;
        if (!callRaw(fn_id, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg)), buf, len, timeout_ms) || len != sizeof(TRet)) return false;
        std::memcpy(&out_ret, buf, sizeof(TRet));
        return true;
    }

    //async MCU -> MPU call + non-blocking collect()
    CallToken callAsyncRaw(uint16_t fn_id, std::span<const uint8_t> args = {});
    CallToken callAsync(uint16_t fn_id);
    template <RailPayload TArg> CallToken callAsync(uint16_t fn_id, const TArg& arg) {
        return callAsyncRaw(fn_id, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg)));
    }

    bool collectRaw(CallToken& token, std::span<uint8_t> ret_buf, size_t& out_ret_len);
    bool collectVoid(CallToken& token);
    template <RailPayload TRet> bool collect(CallToken& token, TRet& out_ret) {
        uint8_t buf[sizeof(TRet)]{};
        size_t len = 0U;
        if (!collectRaw(token, buf, len) || len != sizeof(TRet)) return false;
        std::memcpy(&out_ret, buf, sizeof(TRet));
        return true;
    }
    void cancel(CallToken& token);
}

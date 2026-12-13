#pragma once

#include "qno_msgpack.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

namespace QNO::Bridge {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 1000U;
    inline constexpr size_t MAX_FRAME_SIZE = 512U;

    using RawHandler = bool (*)(MsgPack::Reader& args, MsgPack::Writer& result, void* ctx);

    void init();
    bool isReady();
    void poll();

    bool isMonitorConnected();
    size_t monitorWrite(std::span<const uint8_t> data);
    size_t monitorRead(std::span<uint8_t> out_buf);
    void monitorReset();

    bool provideRaw(std::string_view method, RawHandler handler, void* ctx = nullptr);
    bool unprovide(std::string_view method);

    bool callRaw(std::string_view method, std::span<const uint8_t> packed_args, std::span<uint8_t> reply_buf, size_t& reply_len, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);

    bool notifyRaw(std::string_view method, std::span<const uint8_t> packed_args);

    namespace detail {
        template <typename Tuple, size_t... I>
        bool readTupleArgs(MsgPack::Reader& r, Tuple& tup, std::index_sequence<I...>) {
            return (r.read(std::get<I>(tup)) && ...);
        }

        template <typename TRet, typename... TArgs>
        bool typedTrampoline(MsgPack::Reader& args, MsgPack::Writer& result, void* ctx) {
            using FnPtr = TRet (*)(TArgs...);
            auto fn = reinterpret_cast<FnPtr>(ctx);

            uint32_t arg_count = 0;
            if (!args.readArrayHeader(arg_count) || arg_count != sizeof...(TArgs)) {
                return false;
            }

            std::tuple<std::decay_t<TArgs>...> unpacked{};
            if constexpr (sizeof...(TArgs) > 0) {
                if (!readTupleArgs(args, unpacked, std::index_sequence_for<TArgs...>{})) {
                    return false;
                }
            }

            if constexpr (std::is_void_v<TRet>) {
                std::apply(fn, unpacked);
                return result.writeNil();
            } else {
                const TRet ret = std::apply(fn, unpacked);
                return result.write(ret);
            }
        }

        template <typename... TArgs>
        bool packArgsArray(std::span<uint8_t> buf, size_t& out_len, const TArgs&... args) {
            MsgPack::Writer w(buf);
            if (!w.writeArrayHeader(static_cast<uint32_t>(sizeof...(TArgs)))) {
                return false;
            }
            if constexpr (sizeof...(TArgs) > 0) {
                if (!(w.write(args) && ...)) {
                    return false;
                }
            }
            out_len = w.size();
            return w.ok();
        }
    }

    template <typename TRet, typename... TArgs>
    bool provide(std::string_view method, TRet (*fn)(TArgs...)) {
        return provideRaw(method, &detail::typedTrampoline<TRet, TArgs...>, reinterpret_cast<void*>(fn));
    }

    template <typename TLambda> requires requires(TLambda l) { +l; }
    bool provide(std::string_view method, TLambda lambda) {
        return provide(method, +lambda);
    }

    template <typename TRet, typename... TArgs>
    bool callWithTimeout(std::string_view method, uint32_t timeout_ms, TRet& out_result, const TArgs&... args) {
        static_assert(!std::is_same_v<TRet, std::string_view> && !std::is_same_v<TRet, std::span<const uint8_t>>, "String/binary returns cannot use a non-owning view; use callRaw() or copy into a caller buffer");

        std::array<uint8_t, 256U> arg_buf{};
        size_t arg_len = 0;
        if (!detail::packArgsArray(arg_buf, arg_len, args...)) {
            return false;
        }

        std::array<uint8_t, 32U> reply_buf{};
        size_t reply_len = 0;
        if (!callRaw(method, std::span<const uint8_t>(arg_buf.data(), arg_len), reply_buf, reply_len, timeout_ms)) {
            return false;
        }

        MsgPack::Reader r(std::span<const uint8_t>(reply_buf.data(), reply_len));
        return r.read(out_result);
    }

    template <typename TRet, typename... TArgs>
    bool call(std::string_view method, TRet& out_result, const TArgs&... args) {
        return callWithTimeout(method, DEFAULT_TIMEOUT_MS, out_result, args...);
    }

    template <typename... TArgs>
    bool callVoid(std::string_view method, const TArgs&... args) {
        std::array<uint8_t, 256U> arg_buf{};
        size_t arg_len = 0;
        if (!detail::packArgsArray(arg_buf, arg_len, args...)) {
            return false;
        }

        std::array<uint8_t, 32U> reply_buf{};
        size_t reply_len = 0;
        return callRaw(method, std::span<const uint8_t>(arg_buf.data(), arg_len), reply_buf, reply_len, DEFAULT_TIMEOUT_MS);
    }

    template <typename... TArgs>
    bool notify(std::string_view method, const TArgs&... args) {
        std::array<uint8_t, 256U> arg_buf{};
        size_t arg_len = 0;
        if (!detail::packArgsArray(arg_buf, arg_len, args...)) {
            return false;
        }
        return notifyRaw(method, std::span<const uint8_t>(arg_buf.data(), arg_len));
    }
}

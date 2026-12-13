#pragma once

#include "rail_protocol.hpp"
#include "qno_rail_c.h"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

//C++ client library wrapping libqnorail.so over /run/qno-rail/rail.sock
namespace qno::rail {
    template <typename T>
    concept RailPayload =
        std::is_trivially_copyable_v<T> &&
        !std::is_pointer_v<T> &&
        !std::is_array_v<std::remove_cvref_t<T>> &&
        !std::same_as<std::remove_cvref_t<T>, std::string_view> &&
        !std::same_as<std::remove_cvref_t<T>, std::span<const uint8_t>> &&
        (sizeof(T) > 0U);

    class Client {
    public:
        Client() = default;
        ~Client() { disconnect(); }

        Client(const Client&) = delete;
        Client& operator=(const Client&) = delete;

        bool connect(std::string_view sock_path = proto::DEFAULT_SOCK_PATH) {
            disconnect();
            const std::string p(sock_path);
            raw_ = qno_rail_connect(p.c_str());
            return raw_ != nullptr;
        }

        void disconnect() {
            if (raw_ != nullptr) {
                qno_rail_disconnect(raw_);
                raw_ = nullptr;
            }
        }

        bool isConnected() const { return raw_ != nullptr; }
        QnoRailClient* native() const { return raw_; }

        bool subscribe(uint16_t pid) const { return raw_ != nullptr && qno_rail_subscribe(raw_, pid) != 0; }
        bool unsubscribe(uint16_t pid) const { return raw_ != nullptr && qno_rail_unsubscribe(raw_, pid) != 0; }

        bool notify(uint16_t pid, std::span<const uint8_t> data, uint8_t flags = proto::FLAG_NONE) const {
            return raw_ != nullptr && qno_rail_notify(raw_, pid, data.data(), data.size(), flags) != 0;
        }
        bool notify(uint16_t pid, std::string_view msg) const {
            return notify(pid, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(msg.data()), msg.size()), proto::FLAG_STRING);
        }
        template <RailPayload T> bool notify(uint16_t pid, const T& data) const {
            return notify(pid, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&data), sizeof(T)), proto::FLAG_NONE);
        }

        bool poll(uint16_t pid, std::span<uint8_t> dst, size_t& out_len, QnoRailMeta* meta = nullptr) const {
            return raw_ != nullptr && qno_rail_poll(raw_, pid, dst.data(), dst.size(), &out_len, meta) != 0;
        }
        template <RailPayload T> bool poll(uint16_t pid, T& out, QnoRailMeta* meta = nullptr) const {
            uint8_t buf[sizeof(T)]{};
            size_t len = 0U;
            if (!poll(pid, buf, len, meta) || len != sizeof(T)) return false;
            std::memcpy(&out, buf, sizeof(T));
            return true;
        }

        bool wait(uint16_t pid, std::span<uint8_t> dst, size_t& out_len, int32_t timeout_ms = -1, QnoRailMeta* meta = nullptr) const {
            return raw_ != nullptr && qno_rail_wait(raw_, pid, dst.data(), dst.size(), &out_len, timeout_ms, meta) != 0;
        }
        template <RailPayload T> bool wait(uint16_t pid, T& out, int32_t timeout_ms = -1, QnoRailMeta* meta = nullptr) const {
            uint8_t buf[sizeof(T)]{};
            size_t len = 0U;
            if (!wait(pid, buf, len, timeout_ms, meta) || len != sizeof(T)) return false;
            std::memcpy(&out, buf, sizeof(T));
            return true;
        }

        template <RailPayload TReq, RailPayload TRes>
        bool transmit(uint16_t pid, const TReq& req, TRes& res, uint32_t timeout_ms = 200U) const {
            if (raw_ == nullptr) return false;
            uint8_t buf[sizeof(TRes)]{};
            size_t len = 0U;
            if (qno_rail_transmit(raw_, pid, reinterpret_cast<const uint8_t*>(&req), sizeof(TReq), buf, sizeof(TRes), &len, timeout_ms, proto::FLAG_NONE) == 0 || len != sizeof(TRes)) {
                return false;
            }
            std::memcpy(&res, buf, sizeof(TRes));
            return true;
        }

        bool bindRaw(uint16_t fn_id, QnoRailRpcCb cb, void* ctx = nullptr) const {
            return raw_ != nullptr && qno_rail_bind(raw_, fn_id, cb, ctx) != 0;
        }
        bool unbind(uint16_t fn_id) const { return raw_ != nullptr && qno_rail_unbind(raw_, fn_id) != 0; }

        bool trigger(uint16_t fn_id, std::span<const uint8_t> args = {}) const {
            return raw_ != nullptr && qno_rail_trigger(raw_, fn_id, args.data(), args.size()) != 0;
        }
        template <RailPayload TArg> bool trigger(uint16_t fn_id, const TArg& arg) const {
            return trigger(fn_id, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg)));
        }

        template <RailPayload TArg, RailPayload TRet>
        bool call(uint16_t fn_id, const TArg& arg, TRet& out_ret, uint32_t timeout_ms = 200U) const {
            if (raw_ == nullptr) return false;
            uint8_t buf[sizeof(TRet)]{};
            size_t len = 0U;
            if (qno_rail_call(raw_, fn_id, reinterpret_cast<const uint8_t*>(&arg), sizeof(TArg), buf, sizeof(TRet), &len, timeout_ms) == 0 || len != sizeof(TRet)) {
                return false;
            }
            std::memcpy(&out_ret, buf, sizeof(TRet));
            return true;
        }

    private:
        QnoRailClient* raw_ = nullptr;
    };
}

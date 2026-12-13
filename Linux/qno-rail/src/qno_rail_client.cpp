#include "qno_rail.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

namespace proto = qno::rail::proto;

namespace {
    inline constexpr size_t MAX_PENDING = 32U;
    inline constexpr size_t MAX_PAY = proto::DEFAULT_SLOT_SIZE - proto::HEADER_SIZE - proto::CRC_SIZE;

    bool writeAll(int fd, const uint8_t* data, size_t len) {
        size_t sent = 0U;
        while (sent < len) {
            const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
            if (n <= 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    bool readExact(int fd, uint8_t* dst, size_t len) {
        size_t got = 0U;
        while (got < len) {
            const ssize_t n = ::recv(fd, dst + got, len - got, 0);
            if (n <= 0) return false;
            got += static_cast<size_t>(n);
        }
        return true;
    }

    struct QueuedMsg {
        uint8_t flags = 0U;
        uint8_t seq = 0U;
        std::vector<uint8_t> data;
    };

    struct PendingSlot {
        bool in_use = false;
        bool completed = false;
        bool ok = false;
        bool is_rpc = false;
        bool is_async = false;
        uint16_t id = 0U;
        uint8_t seq = 0U;
        std::vector<uint8_t> reply;
    };

    struct RpcBinding {
        QnoRailRpcCb cb = nullptr;
        void* ctx = nullptr;
    };
}

struct QnoRailClient {
    int fd = -1;
    std::atomic<bool> running{false};
    std::atomic<uint32_t> next_seq{1U};
    std::thread rx_thread;

    std::mutex tx_mutex;

    std::mutex ack_mutex;
    std::condition_variable ack_cv;
    bool ack_ready = false;
    bool ack_ok = false;

    std::mutex data_mutex;
    std::condition_variable data_cv;
    std::unordered_map<uint16_t, std::deque<QueuedMsg>> rx_queues;
    std::unordered_map<uint16_t, QueuedMsg> rx_reasm;

    std::mutex pending_mutex;
    std::condition_variable pending_cv;
    PendingSlot pending[MAX_PENDING]{};

    std::mutex rpc_mutex;
    std::unordered_map<uint16_t, RpcBinding> rpc_handlers;

    uint8_t allocSeq() {
        uint8_t s = static_cast<uint8_t>(next_seq.fetch_add(1U, std::memory_order_relaxed) & 0xFFU);
        if (s == 0U) s = static_cast<uint8_t>(next_seq.fetch_add(1U, std::memory_order_relaxed) & 0xFFU);
        return s;
    }

    bool sendIpc(proto::IpcOp op, uint16_t id, const uint8_t* payload, size_t len) {
        if (fd < 0) return false;
        const proto::IpcHeader hdr{
            .op = static_cast<uint8_t>(op),
            .reserved = 0U,
            .id = id,
            .length = static_cast<uint32_t>(len)
        };
        std::lock_guard<std::mutex> lock(tx_mutex);
        if (!writeAll(fd, reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr))) return false;
        if (len > 0U && !writeAll(fd, payload, len)) return false;
        return true;
    }

    bool sendControlAndWaitAck(proto::IpcOp op, uint16_t id) {
        std::unique_lock<std::mutex> lk(ack_mutex);
        ack_ready = false;
        ack_ok = false;
        lk.unlock();

        if (!sendIpc(op, id, nullptr, 0U)) return false;

        lk.lock();
        if (!ack_cv.wait_for(lk, std::chrono::milliseconds(500), [this]() { return ack_ready || !running.load(); })) {
            return false;
        }
        return ack_ready && ack_ok;
    }

    bool sendRailFrame(uint16_t id, uint8_t flags, uint8_t seq, const uint8_t* data, size_t len) {
        if (len > MAX_PAY) return false;
        uint8_t buf[proto::DEFAULT_SLOT_SIZE]{};
        const proto::FrameHeader fh{
            .magic = proto::FRAME_MAGIC,
            .id = id,
            .flags = flags,
            .seq = seq,
            .length = static_cast<uint16_t>(len)
        };
        std::memcpy(buf, &fh, proto::HEADER_SIZE);
        if (len > 0U && data != nullptr) {
            std::memcpy(buf + proto::HEADER_SIZE, data, len);
        }
        return sendIpc(proto::IpcOp::FRAME, id, buf, proto::HEADER_SIZE + len);
    }

    void handleIncomingFrame(const uint8_t* buf, size_t len) {
        if (len < proto::HEADER_SIZE) return;
        proto::FrameHeader fh{};
        std::memcpy(&fh, buf, proto::HEADER_SIZE);
        if (fh.magic != proto::FRAME_MAGIC || proto::HEADER_SIZE + fh.length > len) return;

        const uint8_t* pay = buf + proto::HEADER_SIZE;
        const bool is_rpc = (fh.flags & proto::FLAG_RPC) != 0U;
        const bool is_resp = (fh.flags & proto::FLAG_RESPONSE) != 0U;

        if (is_resp) {
            bool matched = false;
            {
                std::lock_guard<std::mutex> lock(pending_mutex);
                for (auto& s : pending) {
                    if (s.in_use && !s.completed && s.is_rpc == is_rpc && s.id == fh.id && s.seq == fh.seq) {
                        s.ok = (fh.flags & proto::FLAG_ERROR) == 0U;
                        if (s.ok && fh.length > 0U) {
                            s.reply.assign(pay, pay + fh.length);
                        } else {
                            s.reply.clear();
                        }
                        s.completed = true;
                        matched = true;
                        break;
                    }
                }
            }
            if (matched) {
                pending_cv.notify_all();
                return;
            }
            if (is_rpc) return;
        }

        if (is_rpc) {
            RpcBinding b{};
            {
                std::lock_guard<std::mutex> lock(rpc_mutex);
                auto it = rpc_handlers.find(fh.id);
                if (it != rpc_handlers.end()) b = it->second;
            }
            const bool wants_reply = (fh.flags & proto::FLAG_REQUEST) != 0U;
            if (b.cb == nullptr) {
                if (wants_reply) {
                    sendRailFrame(fh.id, static_cast<uint8_t>(proto::FLAG_RPC | proto::FLAG_RESPONSE | proto::FLAG_ERROR | proto::FLAG_FIRST | proto::FLAG_LAST), fh.seq, nullptr, 0U);
                }
                return;
            }

            //run callback on a short worker thread so callbacks can safely make re-entrant calls without deadlocking rx_thread
            std::vector<uint8_t> args_copy(pay, pay + fh.length);
            const uint16_t fn_id = fh.id;
            const uint8_t seq = fh.seq;
            std::thread([this, b, args_copy = std::move(args_copy), fn_id, seq, wants_reply]() {
                uint8_t rep_buf[MAX_PAY]{};
                size_t rep_len = 0U;
                const int rc = b.cb(args_copy.empty() ? nullptr : args_copy.data(), args_copy.size(), rep_buf, MAX_PAY, &rep_len, b.ctx);
                if (wants_reply) {
                    const bool ok = (rc != 0) && (rep_len <= MAX_PAY);
                    const uint8_t rf = static_cast<uint8_t>(proto::FLAG_RPC | proto::FLAG_RESPONSE | proto::FLAG_FIRST | proto::FLAG_LAST | (ok ? 0U : proto::FLAG_ERROR));
                    sendRailFrame(fn_id, rf, seq, ok ? rep_buf : nullptr, ok ? rep_len : 0U);
                }
            }).detach();
            return;
        }

        //Data plane: assemble multi-chunk messages atomically before waking poll()/wait()
        bool ready = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex);
            const bool is_first = (fh.flags & proto::FLAG_FIRST) != 0U;
            const bool is_last = (fh.flags & proto::FLAG_LAST) != 0U;

            if (is_first && is_last) {
                rx_reasm.erase(fh.id);
                auto& q = rx_queues[fh.id];
                if (q.size() < 256U) {
                    q.push_back(QueuedMsg{ .flags = fh.flags, .seq = fh.seq, .data = std::vector<uint8_t>(pay, pay + fh.length) });
                    ready = true;
                }
            } else if (is_first) {
                rx_reasm[fh.id] = QueuedMsg{ .flags = fh.flags, .seq = fh.seq, .data = std::vector<uint8_t>(pay, pay + fh.length) };
            } else {
                auto it = rx_reasm.find(fh.id);
                if (it != rx_reasm.end()) {
                    it->second.data.insert(it->second.data.end(), pay, pay + fh.length);
                    if (is_last) {
                        it->second.flags |= proto::FLAG_LAST;
                        auto& q = rx_queues[fh.id];
                        if (q.size() < 256U) {
                            q.push_back(std::move(it->second));
                            ready = true;
                        }
                        rx_reasm.erase(it);
                    }
                }
            }
        }
        if (ready) {
            data_cv.notify_all();
        }
    }

    void rxLoop() {
        std::vector<uint8_t> body;
        while (running.load(std::memory_order_relaxed)) {
            proto::IpcHeader hdr{};
            if (!readExact(fd, reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr))) break;
            if (hdr.length > proto::DEFAULT_SLOT_SIZE + 64U) break;

            body.resize(hdr.length);
            if (hdr.length > 0U && !readExact(fd, body.data(), hdr.length)) break;

            const auto op = static_cast<proto::IpcOp>(hdr.op);
            if (op == proto::IpcOp::ACK) {
                {
                    std::lock_guard<std::mutex> lock(ack_mutex);
                    ack_ok = (!body.empty() && body[0] != 0U);
                    ack_ready = true;
                }
                ack_cv.notify_all();
            } else if (op == proto::IpcOp::FRAME) {
                handleIncomingFrame(body.data(), body.size());
            }
        }
        running.store(false, std::memory_order_relaxed);
        ack_cv.notify_all();
        pending_cv.notify_all();
        data_cv.notify_all();
    }

    bool popDataUnlocked(uint16_t pid, uint8_t* dst, size_t dst_cap, size_t* out_len, QnoRailMeta* out_meta) {
        auto it = rx_queues.find(pid);
        if (it == rx_queues.end() || it->second.empty()) return false;
        auto& q = it->second;

        const auto& first = q.front();
        if (first.data.size() > dst_cap) {
            q.pop_front();
            return false;
        }

        size_t total = first.data.size();
        if (total > 0U && dst != nullptr) std::memcpy(dst, first.data.data(), total);
        uint8_t flags = first.flags;
        const uint8_t seq = first.seq;
        q.pop_front();

        while ((flags & proto::FLAG_LAST) == 0U && !q.empty()) {
            const auto& nxt = q.front();
            if ((nxt.flags & proto::FLAG_FIRST) != 0U || (total + nxt.data.size()) > dst_cap) break;
            if (!nxt.data.empty() && dst != nullptr) std::memcpy(dst + total, nxt.data.data(), nxt.data.size());
            total += nxt.data.size();
            flags |= (nxt.flags & proto::FLAG_LAST);
            q.pop_front();
        }

        if (out_len != nullptr) *out_len = total;
        if (out_meta != nullptr) {
            out_meta->id = pid;
            out_meta->flags = flags;
            out_meta->seq = seq;
        }
        return true;
    }

    bool blockingReq(uint16_t id, uint8_t req_flags, const uint8_t* req, size_t req_len, uint8_t* res_buf, size_t res_cap, size_t* out_len, uint32_t timeout_ms) {
        if (out_len != nullptr) *out_len = 0U;
        if (req_len > MAX_PAY) return false;

        int slot_idx = -1;
        const uint8_t seq = allocSeq();
        const bool is_rpc = (req_flags & proto::FLAG_RPC) != 0U;
        {
            std::lock_guard<std::mutex> lock(pending_mutex);
            for (size_t i = 0U; i < MAX_PENDING; ++i) {
                if (!pending[i].in_use) {
                    pending[i] = { .in_use = true, .completed = false, .ok = false, .is_rpc = is_rpc, .is_async = false, .id = id, .seq = seq, .reply = {} };
                    slot_idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (slot_idx < 0) return false;

        const uint8_t wf = static_cast<uint8_t>(req_flags | proto::FLAG_REQUEST | proto::FLAG_FIRST | proto::FLAG_LAST);
        bool ok = false;
        if (sendRailFrame(id, wf, seq, req, req_len)) {
            std::unique_lock<std::mutex> lock(pending_mutex);
            auto& s = pending[static_cast<size_t>(slot_idx)];
            if (pending_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() { return s.completed || !running.load(); })) {
                if (s.completed && s.ok && s.reply.size() <= res_cap) {
                    if (!s.reply.empty() && res_buf != nullptr) std::memcpy(res_buf, s.reply.data(), s.reply.size());
                    if (out_len != nullptr) *out_len = s.reply.size();
                    ok = true;
                }
            }
            s.in_use = false;
            s.completed = false;
            s.reply.clear();
        } else {
            std::lock_guard<std::mutex> lock(pending_mutex);
            pending[static_cast<size_t>(slot_idx)].in_use = false;
        }
        return ok;
    }
};

extern "C" {
    QnoRailClient* qno_rail_connect(const char* sock_path) {
        const char* path = (sock_path != nullptr && sock_path[0] != '\0') ? sock_path : proto::DEFAULT_SOCK_PATH;
        int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0) return nullptr;

        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (std::strlen(path) >= sizeof(addr.sun_path)) {
            ::close(fd);
            return nullptr;
        }
        std::strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1U);

        if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(fd);
            return nullptr;
        }

        auto* c = new QnoRailClient();
        c->fd = fd;
        c->running.store(true, std::memory_order_relaxed);
        c->rx_thread = std::thread(&QnoRailClient::rxLoop, c);
        return c;
    }

    void qno_rail_disconnect(QnoRailClient* client) {
        if (client == nullptr) return;
        client->running.store(false, std::memory_order_relaxed);
        if (client->fd >= 0) {
            ::shutdown(client->fd, SHUT_RDWR);
            ::close(client->fd);
            client->fd = -1;
        }
        if (client->rx_thread.joinable()) client->rx_thread.join();
        delete client;
    }

    int qno_rail_subscribe(QnoRailClient* client, uint16_t pid) {
        return (client != nullptr && client->sendControlAndWaitAck(proto::IpcOp::SUB_PID, pid)) ? 1 : 0;
    }

    int qno_rail_unsubscribe(QnoRailClient* client, uint16_t pid) {
        return (client != nullptr && client->sendControlAndWaitAck(proto::IpcOp::UNSUB_PID, pid)) ? 1 : 0;
    }

    int qno_rail_notify(QnoRailClient* client, uint16_t pid, const uint8_t* data, size_t len, uint8_t flags) {
        if (client == nullptr) return 0;
        const uint8_t base = static_cast<uint8_t>(flags & ~(proto::FLAG_RPC | proto::FLAG_REQUEST | proto::FLAG_RESPONSE));
        if (len <= MAX_PAY) {
            return client->sendRailFrame(pid, static_cast<uint8_t>(base | proto::FLAG_FIRST | proto::FLAG_LAST), client->allocSeq(), data, len) ? 1 : 0;
        }
        size_t off = 0U;
        while (off < len) {
            const size_t chunk = ((len - off) > MAX_PAY) ? MAX_PAY : (len - off);
            uint8_t f = base;
            if (off == 0U) f |= proto::FLAG_FIRST;
            if (off + chunk >= len) f |= proto::FLAG_LAST;
            else f |= proto::FLAG_MORE;
            if (!client->sendRailFrame(pid, f, client->allocSeq(), data + off, chunk)) return 0;
            off += chunk;
        }
        return 1;
    }

    int qno_rail_poll(QnoRailClient* client, uint16_t pid, uint8_t* dst, size_t dst_cap, size_t* out_len, QnoRailMeta* out_meta) {
        if (out_len != nullptr) *out_len = 0U;
        if (client == nullptr) return 0;
        std::lock_guard<std::mutex> lock(client->data_mutex);
        return client->popDataUnlocked(pid, dst, dst_cap, out_len, out_meta) ? 1 : 0;
    }

    int qno_rail_wait(QnoRailClient* client, uint16_t pid, uint8_t* dst, size_t dst_cap, size_t* out_len, int32_t timeout_ms, QnoRailMeta* out_meta) {
        if (out_len != nullptr) *out_len = 0U;
        if (client == nullptr) return 0;
        std::unique_lock<std::mutex> lock(client->data_mutex);
        auto has_data = [&]() {
            auto it = client->rx_queues.find(pid);
            return (it != client->rx_queues.end() && !it->second.empty()) || !client->running.load();
        };
        if (timeout_ms < 0) {
            client->data_cv.wait(lock, has_data);
        } else {
            client->data_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), has_data);
        }
        return client->popDataUnlocked(pid, dst, dst_cap, out_len, out_meta) ? 1 : 0;
    }

    int qno_rail_transmit(QnoRailClient* client, uint16_t pid, const uint8_t* req, size_t req_len, uint8_t* res_buf, size_t res_cap, size_t* out_len, uint32_t timeout_ms, uint8_t req_flags) {
        if (client == nullptr) return 0;
        return client->blockingReq(pid, static_cast<uint8_t>(req_flags & ~proto::FLAG_RPC), req, req_len, res_buf, res_cap, out_len, timeout_ms) ? 1 : 0;
    }

    int qno_rail_respond(QnoRailClient* client, uint16_t pid, uint8_t req_seq, const uint8_t* reply, size_t reply_len, uint8_t flags) {
        if (client == nullptr || reply_len > MAX_PAY) return 0;
        const uint8_t f = static_cast<uint8_t>((flags & ~proto::FLAG_RPC) | proto::FLAG_RESPONSE | proto::FLAG_FIRST | proto::FLAG_LAST);
        return client->sendRailFrame(pid, f, req_seq, reply, reply_len) ? 1 : 0;
    }

    int qno_rail_bind(QnoRailClient* client, uint16_t fn_id, QnoRailRpcCb cb, void* ctx) {
        if (client == nullptr || cb == nullptr) return 0;
        {
            std::lock_guard<std::mutex> lock(client->rpc_mutex);
            client->rpc_handlers[fn_id] = { .cb = cb, .ctx = ctx };
        }
        if (!client->sendControlAndWaitAck(proto::IpcOp::BIND_RPC, fn_id)) {
            std::lock_guard<std::mutex> lock(client->rpc_mutex);
            client->rpc_handlers.erase(fn_id);
            return 0;
        }
        return 1;
    }

    int qno_rail_unbind(QnoRailClient* client, uint16_t fn_id) {
        if (client == nullptr) return 0;
        {
            std::lock_guard<std::mutex> lock(client->rpc_mutex);
            client->rpc_handlers.erase(fn_id);
        }
        return client->sendControlAndWaitAck(proto::IpcOp::UNBIND_RPC, fn_id) ? 1 : 0;
    }

    int qno_rail_trigger(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len) {
        if (client == nullptr || args_len > MAX_PAY) return 0;
        return client->sendRailFrame(fn_id, static_cast<uint8_t>(proto::FLAG_RPC | proto::FLAG_FIRST | proto::FLAG_LAST), client->allocSeq(), args, args_len) ? 1 : 0;
    }

    int qno_rail_call(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len, uint8_t* ret_buf, size_t ret_cap, size_t* out_ret_len, uint32_t timeout_ms) {
        if (client == nullptr) return 0;
        return client->blockingReq(fn_id, proto::FLAG_RPC, args, args_len, ret_buf, ret_cap, out_ret_len, timeout_ms) ? 1 : 0;
    }

    QnoRailCallToken qno_rail_call_async(QnoRailClient* client, uint16_t fn_id, const uint8_t* args, size_t args_len) {
        QnoRailCallToken invalid{ -1, 0U, 0U };
        if (client == nullptr || args_len > MAX_PAY) return invalid;

        int slot_idx = -1;
        const uint8_t seq = client->allocSeq();
        {
            std::lock_guard<std::mutex> lock(client->pending_mutex);
            for (size_t i = 0U; i < MAX_PENDING; ++i) {
                if (!client->pending[i].in_use) {
                    client->pending[i] = { .in_use = true, .completed = false, .ok = false, .is_rpc = true, .is_async = true, .id = fn_id, .seq = seq, .reply = {} };
                    slot_idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (slot_idx < 0) return invalid;

        const uint8_t wf = static_cast<uint8_t>(proto::FLAG_RPC | proto::FLAG_REQUEST | proto::FLAG_FIRST | proto::FLAG_LAST);
        if (!client->sendRailFrame(fn_id, wf, seq, args, args_len)) {
            std::lock_guard<std::mutex> lock(client->pending_mutex);
            client->pending[static_cast<size_t>(slot_idx)].in_use = false;
            return invalid;
        }
        return QnoRailCallToken{ slot_idx, seq, fn_id };
    }

    int qno_rail_collect(QnoRailClient* client, QnoRailCallToken* token, uint8_t* ret_buf, size_t ret_cap, size_t* out_ret_len) {
        if (out_ret_len != nullptr) *out_ret_len = 0U;
        if (client == nullptr || token == nullptr || token->slot < 0 || static_cast<size_t>(token->slot) >= MAX_PENDING) return 0;

        std::lock_guard<std::mutex> lock(client->pending_mutex);
        auto& s = client->pending[static_cast<size_t>(token->slot)];
        if (!s.in_use || !s.is_async || s.seq != token->seq || s.id != token->fn_id) {
            token->slot = -1;
            return 0;
        }
        if (!s.completed) return 0;

        const bool ok = s.ok && (s.reply.size() <= ret_cap);
        if (ok && !s.reply.empty() && ret_buf != nullptr) {
            std::memcpy(ret_buf, s.reply.data(), s.reply.size());
        }
        if (ok && out_ret_len != nullptr) *out_ret_len = s.reply.size();

        s.in_use = false;
        s.completed = false;
        s.reply.clear();
        token->slot = -1;
        return ok ? 1 : 0;
    }

    void qno_rail_cancel(QnoRailClient* client, QnoRailCallToken* token) {
        if (token == nullptr) return;
        if (client != nullptr && token->slot >= 0 && static_cast<size_t>(token->slot) < MAX_PENDING) {
            std::lock_guard<std::mutex> lock(client->pending_mutex);
            auto& s = client->pending[static_cast<size_t>(token->slot)];
            if (s.in_use && s.is_async && s.seq == token->seq && s.id == token->fn_id) {
                s.in_use = false;
                s.completed = false;
                s.reply.clear();
            }
        }
        token->slot = -1;
    }
}

#include "rail_router.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

namespace {
    bool writeAll(int fd, const uint8_t* data, size_t len) {
        size_t sent = 0U;
        while (sent < len) {
            const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
            if (n <= 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }
}

namespace qno::rail {
    RailRouter::RailRouter(const DaemonConfig& cfg) : cfg_(cfg) {}

    RailRouter::~RailRouter() {
        stop();
    }

    bool RailRouter::start() {
        if (!spi_.open(cfg_.spi_dev, cfg_.spi_speed_hz, cfg_.slot_size)) {
            std::fprintf(stderr, "[qno-raild] failed to open SPI device %s\n", cfg_.spi_dev.c_str());
            return false;
        }

        //ensure parent directory exists for Unix socket
        const auto slash = cfg_.sock_path.rfind('/');
        if (slash != std::string::npos && slash > 0U) {
            const std::string dir = cfg_.sock_path.substr(0U, slash);
            ::mkdir(dir.c_str(), 0775);
        }
        ::unlink(cfg_.sock_path.c_str());

        listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (listen_fd_ < 0) {
            std::fprintf(stderr, "[qno-raild] failed to create Unix socket\n");
            return false;
        }

        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        if (cfg_.sock_path.size() >= sizeof(addr.sun_path)) {
            std::fprintf(stderr, "[qno-raild] socket path too long\n");
            stop();
            return false;
        }
        std::strncpy(addr.sun_path, cfg_.sock_path.c_str(), sizeof(addr.sun_path) - 1U);

        if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
            ::listen(listen_fd_, 32) < 0) {
            std::fprintf(stderr, "[qno-raild] failed to bind/listen on %s\n", cfg_.sock_path.c_str());
            stop();
            return false;
        }

        //allow non-root processes in the service group (arduino) to connect
        ::chmod(cfg_.sock_path.c_str(), 0666);

        std::printf("[qno-raild] SPI=%s @ %u Hz (slot=%zu B) | sock=%s\n",
                    cfg_.spi_dev.c_str(), cfg_.spi_speed_hz, cfg_.slot_size, cfg_.sock_path.c_str());
        std::fflush(stdout);
        return true;
    }

    void RailRouter::stop() {
        for (auto& [fd, _] : clients_) {
            ::close(fd);
        }
        clients_.clear();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
            ::unlink(cfg_.sock_path.c_str());
        }
        spi_.close();
    }

    void RailRouter::run(std::atomic<bool>& running) {
        std::thread spi_thread(&RailRouter::spiLoop, this, std::ref(running));

        while (running.load(std::memory_order_relaxed)) {
            std::vector<pollfd> fds;
            fds.reserve(clients_.size() + 1U);
            fds.push_back({ .fd = listen_fd_, .events = POLLIN, .revents = 0 });
            for (const auto& [fd, _] : clients_) {
                fds.push_back({ .fd = fd, .events = POLLIN, .revents = 0 });
            }

            const int ret = ::poll(fds.data(), fds.size(), 50);
            if (ret <= 0) continue;

            if ((fds[0].revents & POLLIN) != 0) {
                acceptClient();
            }

            std::vector<int> dead;
            for (size_t i = 1U; i < fds.size(); ++i) {
                if ((fds[i].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                    dead.push_back(fds[i].fd);
                    continue;
                }
                if ((fds[i].revents & POLLIN) != 0) {
                    auto it = clients_.find(fds[i].fd);
                    if (it != clients_.end() && !readClientData(it->second)) {
                        dead.push_back(fds[i].fd);
                    }
                }
            }
            for (int fd : dead) {
                dropClient(fd);
            }
        }

        spi_tx_cv_.notify_all();
        if (spi_thread.joinable()) spi_thread.join();
    }

    void RailRouter::acceptClient() {
        for (;;) {
            int cfd = ::accept4(listen_fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (cfd < 0) break;
            clients_.emplace(cfd, ClientConn{ .fd = cfd, .rx_buf = {} });
        }
    }

    void RailRouter::dropClient(int fd) {
        {
            std::lock_guard<std::mutex> lock(route_mutex_);
            for (auto it = pid_subs_.begin(); it != pid_subs_.end();) {
                auto& vec = it->second;
                vec.erase(std::remove(vec.begin(), vec.end(), fd), vec.end());
                if (vec.empty()) it = pid_subs_.erase(it);
                else ++it;
            }
            for (auto it = rpc_owners_.begin(); it != rpc_owners_.end();) {
                if (it->second == fd) it = rpc_owners_.erase(it);
                else ++it;
            }
            for (auto it = pending_routes_.begin(); it != pending_routes_.end();) {
                if (it->second == fd) it = pending_routes_.erase(it);
                else ++it;
            }
        }
        clients_.erase(fd);
        ::close(fd);
    }

    bool RailRouter::readClientData(ClientConn& conn) {
        uint8_t tmp[4096];
        for (;;) {
            const ssize_t n = ::recv(conn.fd, tmp, sizeof(tmp), 0);
            if (n > 0) {
                conn.rx_buf.insert(conn.rx_buf.end(), tmp, tmp + n);
            } else if (n == 0) {
                return false;
            } else {
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                return false;
            }
        }

        while (conn.rx_buf.size() >= sizeof(proto::IpcHeader)) {
            proto::IpcHeader hdr{};
            std::memcpy(&hdr, conn.rx_buf.data(), sizeof(hdr));
            const size_t total = sizeof(hdr) + hdr.length;
            if (hdr.length > cfg_.slot_size + 64U) return false;
            if (conn.rx_buf.size() < total) break;

            const std::span<const uint8_t> payload(conn.rx_buf.data() + sizeof(hdr), hdr.length);
            handleClientPacket(conn.fd, hdr, payload);
            conn.rx_buf.erase(conn.rx_buf.begin(), conn.rx_buf.begin() + static_cast<ptrdiff_t>(total));
        }
        return true;
    }

    bool RailRouter::sendIpcPacket(int fd, proto::IpcOp op, uint16_t id, std::span<const uint8_t> payload) {
        const proto::IpcHeader hdr{
            .op = static_cast<uint8_t>(op),
            .reserved = 0U,
            .id = id,
            .length = static_cast<uint32_t>(payload.size())
        };
        std::lock_guard<std::mutex> lock(client_tx_mutex_);
        if (!writeAll(fd, reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr))) return false;
        if (!payload.empty() && !writeAll(fd, payload.data(), payload.size())) return false;
        return true;
    }

    void RailRouter::handleClientPacket(int fd, const proto::IpcHeader& hdr, std::span<const uint8_t> payload) {
        const auto op = static_cast<proto::IpcOp>(hdr.op);
        uint8_t ok_byte = 1U;

        if (op == proto::IpcOp::SUB_PID) {
            std::lock_guard<std::mutex> lock(route_mutex_);
            auto& subs = pid_subs_[hdr.id];
            if (!cfg_.allow_shared_channels && !subs.empty() && std::find(subs.begin(), subs.end(), fd) == subs.end()) {
                ok_byte = 0U;
            } else if (std::find(subs.begin(), subs.end(), fd) == subs.end()) {
                subs.push_back(fd);
            }
            sendIpcPacket(fd, proto::IpcOp::ACK, hdr.id, std::span<const uint8_t>(&ok_byte, 1U));
            return;
        }

        if (op == proto::IpcOp::UNSUB_PID) {
            std::lock_guard<std::mutex> lock(route_mutex_);
            auto it = pid_subs_.find(hdr.id);
            if (it != pid_subs_.end()) {
                auto& subs = it->second;
                subs.erase(std::remove(subs.begin(), subs.end(), fd), subs.end());
                if (subs.empty()) pid_subs_.erase(it);
            }
            sendIpcPacket(fd, proto::IpcOp::ACK, hdr.id, std::span<const uint8_t>(&ok_byte, 1U));
            return;
        }

        if (op == proto::IpcOp::BIND_RPC) {
            std::lock_guard<std::mutex> lock(route_mutex_);
            rpc_owners_[hdr.id] = fd;
            sendIpcPacket(fd, proto::IpcOp::ACK, hdr.id, std::span<const uint8_t>(&ok_byte, 1U));
            return;
        }

        if (op == proto::IpcOp::UNBIND_RPC) {
            std::lock_guard<std::mutex> lock(route_mutex_);
            auto it = rpc_owners_.find(hdr.id);
            if (it != rpc_owners_.end() && it->second == fd) {
                rpc_owners_.erase(it);
            }
            sendIpcPacket(fd, proto::IpcOp::ACK, hdr.id, std::span<const uint8_t>(&ok_byte, 1U));
            return;
        }

        if (op == proto::IpcOp::FRAME && payload.size() >= proto::HEADER_SIZE) {
            proto::FrameHeader fh{};
            std::memcpy(&fh, payload.data(), proto::HEADER_SIZE);
            const size_t max_pay = cfg_.slot_size - proto::HEADER_SIZE - proto::CRC_SIZE;
            if (fh.length > max_pay || payload.size() < proto::HEADER_SIZE + fh.length) return;

            if ((fh.flags & proto::FLAG_REQUEST) != 0U) {
                std::lock_guard<std::mutex> lock(route_mutex_);
                pending_routes_[PendingKey{ .is_rpc = (fh.flags & proto::FLAG_RPC) != 0U, .id = fh.id, .seq = fh.seq }] = fd;
            }
            enqueueSpiFrame(fh, payload.subspan(proto::HEADER_SIZE, fh.length));
        }
    }

    void RailRouter::enqueueSpiFrame(const proto::FrameHeader& hdr, std::span<const uint8_t> payload) {
        std::vector<uint8_t> slot(cfg_.slot_size, 0U);
        proto::FrameHeader wire = hdr;
        wire.magic = proto::FRAME_MAGIC;
        wire.length = static_cast<uint16_t>(payload.size());
        std::memcpy(slot.data(), &wire, proto::HEADER_SIZE);
        if (!payload.empty()) {
            std::memcpy(slot.data() + proto::HEADER_SIZE, payload.data(), payload.size());
        }
        const size_t crc_off = proto::HEADER_SIZE + payload.size();
        const uint16_t crc = proto::crc16(std::span<const uint8_t>(slot.data(), crc_off));
        slot[crc_off] = static_cast<uint8_t>(crc & 0xFFU);
        slot[crc_off + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);

        {
            std::lock_guard<std::mutex> lock(spi_tx_mutex_);
            if (spi_tx_queue_.size() < 256U) {
                spi_tx_queue_.push_back(std::move(slot));
            }
        }
        spi_tx_cv_.notify_one();
    }

    void RailRouter::handleSpiRxSlot(std::span<const uint8_t> rx_slot) {
        proto::FrameHeader hdr{};
        std::memcpy(&hdr, rx_slot.data(), proto::HEADER_SIZE);
        if (hdr.magic != proto::FRAME_MAGIC) return;

        const size_t max_pay = cfg_.slot_size - proto::HEADER_SIZE - proto::CRC_SIZE;
        if (hdr.length > max_pay) return;

        const size_t crc_off = proto::HEADER_SIZE + hdr.length;
        const uint16_t rx_crc = static_cast<uint16_t>(rx_slot[crc_off]) | (static_cast<uint16_t>(rx_slot[crc_off + 1U]) << 8U);
        if (rx_crc != proto::crc16(rx_slot.subspan(0U, crc_off))) {
            crc_errors_.fetch_add(1U, std::memory_order_relaxed);
            return;
        }

        rx_frames_.fetch_add(1U, std::memory_order_relaxed);
        const std::span<const uint8_t> frame_bytes = rx_slot.subspan(0U, crc_off);
        const bool is_rpc = (hdr.flags & proto::FLAG_RPC) != 0U;

        //1. Route responses directly to the pending requesting client
        if ((hdr.flags & proto::FLAG_RESPONSE) != 0U) {
            int target_fd = -1;
            {
                std::lock_guard<std::mutex> lock(route_mutex_);
                const PendingKey key{ .is_rpc = is_rpc, .id = hdr.id, .seq = hdr.seq };
                auto it = pending_routes_.find(key);
                if (it != pending_routes_.end()) {
                    target_fd = it->second;
                    pending_routes_.erase(it);
                }
            }
            if (target_fd >= 0) {
                sendIpcPacket(target_fd, proto::IpcOp::FRAME, hdr.id, frame_bytes);
                return;
            }
            if (is_rpc) return;
        }

        //2. Route incoming MCU -> MPU RPC calls by fn_id
        if (is_rpc) {
            int owner_fd = -1;
            {
                std::lock_guard<std::mutex> lock(route_mutex_);
                auto it = rpc_owners_.find(hdr.id);
                if (it != rpc_owners_.end()) owner_fd = it->second;
            }
            if (owner_fd >= 0) {
                sendIpcPacket(owner_fd, proto::IpcOp::FRAME, hdr.id, frame_bytes);
            } else if ((hdr.flags & proto::FLAG_REQUEST) != 0U) {
                //no Linux handler bound -> return FLAG_ERROR immediately so STM32 doesn't stall
                const proto::FrameHeader err{
                    .magic = proto::FRAME_MAGIC,
                    .id = hdr.id,
                    .flags = static_cast<uint8_t>(proto::FLAG_RPC | proto::FLAG_RESPONSE | proto::FLAG_ERROR | proto::FLAG_FIRST | proto::FLAG_LAST),
                    .seq = hdr.seq,
                    .length = 0U
                };
                enqueueSpiFrame(err, {});
            }
            return;
        }

        //3. Route incoming Data frames to every client subscribed to hdr.id
        std::vector<int> targets;
        {
            std::lock_guard<std::mutex> lock(route_mutex_);
            auto it = pid_subs_.find(hdr.id);
            if (it != pid_subs_.end()) targets = it->second;
        }
        for (int cfd : targets) {
            sendIpcPacket(cfd, proto::IpcOp::FRAME, hdr.id, frame_bytes);
        }
    }

    void RailRouter::spiLoop(std::atomic<bool>& running) {
        const std::vector<uint8_t> idle_tx(cfg_.slot_size, 0U);
        std::vector<uint8_t> rx_slot(cfg_.slot_size, 0U);
        auto last_active = std::chrono::steady_clock::now();

        while (running.load(std::memory_order_relaxed)) {
            std::vector<uint8_t> tx_slot;
            bool has_tx = false;
            {
                std::unique_lock<std::mutex> lock(spi_tx_mutex_);
                const auto now = std::chrono::steady_clock::now();
                const bool in_burst = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_active).count() < 10;
                if (spi_tx_queue_.empty() && !in_burst) {
                    spi_tx_cv_.wait_for(lock, std::chrono::microseconds(cfg_.idle_poll_us));
                }
                if (!spi_tx_queue_.empty()) {
                    tx_slot = std::move(spi_tx_queue_.front());
                    spi_tx_queue_.pop_front();
                    has_tx = true;
                }
            }

            if (!running.load(std::memory_order_relaxed)) break;

            const auto& out = has_tx ? tx_slot : idle_tx;
            if (!spi_.transfer(out, rx_slot)) {
                spi_errors_.fetch_add(1U, std::memory_order_relaxed);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            if (has_tx) {
                tx_frames_.fetch_add(1U, std::memory_order_relaxed);
                last_active = std::chrono::steady_clock::now();
            }

            const uint16_t rx_magic = static_cast<uint16_t>(rx_slot[0]) | (static_cast<uint16_t>(rx_slot[1]) << 8U);
            if (rx_magic == proto::FRAME_MAGIC) {
                last_active = std::chrono::steady_clock::now();
                handleSpiRxSlot(rx_slot);
            }

            //brief CS-high gap during active bursts so STM32 SPI3 DMA ISR always finishes re-arming
            std::this_thread::sleep_for(std::chrono::microseconds(cfg_.burst_gap_us));
        }
    }
}

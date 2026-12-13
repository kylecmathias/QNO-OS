#pragma once

#include "rail_protocol.hpp"
#include "spi_transport.hpp"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

//Unix-socket router multiplexing Linux clients onto /dev/spidev0.0
namespace qno::rail {
    struct DaemonConfig {
        std::string spi_dev = proto::DEFAULT_SPI_DEV;
        uint32_t spi_speed_hz = proto::DEFAULT_SPI_SPEED_HZ;
        std::string sock_path = proto::DEFAULT_SOCK_PATH;
        size_t slot_size = proto::DEFAULT_SLOT_SIZE;
        uint32_t burst_gap_us = 60U; //CS-high gap between active SPI slots so STM32 DMA re-arms cleanly
        uint32_t idle_poll_us = 1000U; //idle SPI poll interval when no TX is queued
        bool allow_shared_channels = false;
    };

    class RailRouter {
    public:
        explicit RailRouter(const DaemonConfig& cfg);
        ~RailRouter();

        bool start();
        void run(std::atomic<bool>& running);
        void stop();

    private:
        struct ClientConn {
            int fd = -1;
            std::vector<uint8_t> rx_buf;
        };

        struct PendingKey {
            bool is_rpc = false;
            uint16_t id = 0U;
            uint8_t seq = 0U;
            bool operator==(const PendingKey&) const = default;
        };

        struct PendingKeyHash {
            size_t operator()(const PendingKey& k) const noexcept {
                return (static_cast<size_t>(k.is_rpc) << 24U) | (static_cast<size_t>(k.id) << 8U) | k.seq;
            }
        };

        void spiLoop(std::atomic<bool>& running);
        void acceptClient();
        void dropClient(int fd);
        bool readClientData(ClientConn& conn);
        void handleClientPacket(int fd, const proto::IpcHeader& hdr, std::span<const uint8_t> payload);
        bool sendIpcPacket(int fd, proto::IpcOp op, uint16_t id, std::span<const uint8_t> payload);
        void enqueueSpiFrame(const proto::FrameHeader& hdr, std::span<const uint8_t> payload);
        void handleSpiRxSlot(std::span<const uint8_t> rx_slot);

        DaemonConfig cfg_;
        SpiTransport spi_;
        int listen_fd_ = -1;

        std::mutex client_tx_mutex_;
        std::unordered_map<int, ClientConn> clients_;

        //routing tables protected by route_mutex_
        std::mutex route_mutex_;
        std::unordered_map<uint16_t, std::vector<int>> pid_subs_;
        std::unordered_map<uint16_t, int> rpc_owners_;
        std::unordered_map<PendingKey, int, PendingKeyHash> pending_routes_;

        //SPI outbound queue protected by spi_tx_mutex_
        std::mutex spi_tx_mutex_;
        std::condition_variable spi_tx_cv_;
        std::deque<std::vector<uint8_t>> spi_tx_queue_;

        std::atomic<uint32_t> tx_frames_{0U};
        std::atomic<uint32_t> rx_frames_{0U};
        std::atomic<uint32_t> crc_errors_{0U};
        std::atomic<uint32_t> spi_errors_{0U};
    };
}

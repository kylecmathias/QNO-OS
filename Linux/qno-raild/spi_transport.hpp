#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

//full-duplex Linux spidev master transport for STM32 SPI3
namespace qno::rail {
    class SpiTransport {
    public:
        SpiTransport() = default;
        ~SpiTransport();

        SpiTransport(const SpiTransport&) = delete;
        SpiTransport& operator=(const SpiTransport&) = delete;

        bool open(const std::string& device, uint32_t speed_hz, size_t slot_size);
        void close();
        bool isOpen() const { return fd_ >= 0; }
        size_t slotSize() const { return slot_size_; }

        bool transfer(std::span<const uint8_t> tx_slot, std::span<uint8_t> rx_slot);

    private:
        int fd_ = -1;
        uint32_t speed_hz_ = 0U;
        size_t slot_size_ = 0U;
    };
}

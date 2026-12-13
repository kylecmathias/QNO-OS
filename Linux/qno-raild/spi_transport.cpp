#include "spi_transport.hpp"

#include <cstring>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace qno::rail {
    SpiTransport::~SpiTransport() {
        close();
    }

    bool SpiTransport::open(const std::string& device, uint32_t speed_hz, size_t slot_size) {
        close();
        int fd = ::open(device.c_str(), O_RDWR);
        if (fd < 0) return false;

        uint8_t mode = SPI_MODE_0;
        uint8_t bits = 8U;
        if (::ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0 ||
            ::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
            ::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) < 0) {
            ::close(fd);
            return false;
        }

        fd_ = fd;
        speed_hz_ = speed_hz;
        slot_size_ = slot_size;
        return true;
    }

    void SpiTransport::close() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool SpiTransport::transfer(std::span<const uint8_t> tx_slot, std::span<uint8_t> rx_slot) {
        if (fd_ < 0 || tx_slot.size() != slot_size_ || rx_slot.size() != slot_size_) return false;

        spi_ioc_transfer tr{};
        tr.tx_buf = reinterpret_cast<uintptr_t>(tx_slot.data());
        tr.rx_buf = reinterpret_cast<uintptr_t>(rx_slot.data());
        tr.len = static_cast<uint32_t>(slot_size_);
        tr.speed_hz = speed_hz_;
        tr.bits_per_word = 8U;
        tr.cs_change = 0U;

        return ::ioctl(fd_, SPI_IOC_MESSAGE(1), &tr) >= 0;
    }
}

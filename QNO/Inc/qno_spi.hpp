#pragma once

#include "qno_gpio.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace QNO::SPI {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t DMA_THRESHOLD_BYTES = 16U; //transfers > this size yield via GPDMA1

    enum class Mode : uint8_t {
        MODE0, //CPOL=0, CPHA=0
        MODE1, //CPOL=0, CPHA=1
        MODE2, //CPOL=1, CPHA=0
        MODE3 //CPOL=1, CPHA=1
    };

    enum class Prescaler : uint8_t {
        DIV2,
        DIV4,
        DIV8,
        DIV16,
        DIV32,
        DIV64,
        DIV128,
        DIV256
    };

    enum class BitOrder : uint8_t {
        MSB_FIRST,
        LSB_FIRST
    };

    struct Config {
        Mode mode = Mode::MODE0;
        Prescaler prescaler = Prescaler::DIV16;
        BitOrder bit_order = BitOrder::MSB_FIRST;
        bool cs_active_low = true;
    };

    //single step inside Device::transact() (tx-only, rx-only, or full-duplex)
    struct Segment {
        std::span<const uint8_t> tx{};
        std::span<uint8_t> rx{};
        uint8_t fill_byte = 0xFFU;
    };

    //invoked from DMA completion/error ISR when an async transfer finishes
    using AsyncCallback = void (*)(bool ok, void* ctx);

    void init(); //initializes internal SPI2 sync primitives and bus defaults (called by qno_boot)
    bool isBusy(); //true while a non-blocking async DMA transfer is in flight
    bool waitDone(uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //waits for in-flight async transfer and returns its success status
    void abort(); //aborts an in-flight async DMA transfer and releases CS + bus

    class Device {
    public:
        Device() = default;
        explicit Device(QNO::Pins cs, Config cfg = {});
        ~Device();

        Device(const Device&) = delete;
        Device(Device&&) = delete;
        Device& operator=(const Device&) = delete;
        Device& operator=(Device&&) = delete;

        bool open(QNO::Pins cs, Config cfg = {}); //claims CS pin and stores bus config
        void close(); //releases CS pin
        bool isOpen() const;
        QNO::Pins csPin() const;
        const Config& config() const;

        //blocking transfers (yield via GPDMA1 Ch6/Ch7 when size > DMA_THRESHOLD_BYTES)
        bool transact(std::span<const Segment> segments, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //runs segments under one bus lock and CS assertion
        bool transfer(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //full duplex tx+rx
        bool write(std::span<const uint8_t> tx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //tx only
        bool read(std::span<uint8_t> rx, uint8_t fill_byte = 0xFFU, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //rx only clocking fill_byte
        bool writeThenRead(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //tx cmd then rx data under one CS
        bool writeThenWrite(std::span<const uint8_t> first, std::span<const uint8_t> second, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //tx header then payload under one CS
        bool transferByte(uint8_t tx, uint8_t& rx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const; //single byte full duplex

        //non-blocking GPDMA1 transfers (caller must keep buffers alive until callback or waitDone(); max 65535 B)
        bool transferAsync(std::span<const uint8_t> tx, std::span<uint8_t> rx, AsyncCallback cb = nullptr, void* ctx = nullptr) const;
        bool writeAsync(std::span<const uint8_t> tx, AsyncCallback cb = nullptr, void* ctx = nullptr) const;
        bool readAsync(std::span<uint8_t> rx, AsyncCallback cb = nullptr, void* ctx = nullptr) const;

    private:
        QNO::Pins cs_ = QNO::Pins::COUNT;
        Config cfg_{};
        bool open_ = false;
    };
}

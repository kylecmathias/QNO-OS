#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace QNO::I2C {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t DMA_THRESHOLD_BYTES = 8U; //transfers > this size yield via GPDMA1

    enum class Bus : uint8_t {
        BUS2 = 0U, //I2C2: D20 (SDA) / D21 (SCL)
        BUS4 = 1U //I2C4: PD13 (SDA) / PD12 (SCL)
    };

    enum class Speed : uint8_t {
        STANDARD_100K, //100 kHz standard mode
        FAST_400K, //400 kHz fast mode
        FAST_PLUS_1M //1 MHz fast mode plus
    };

    enum class RegSize : uint8_t {
        BITS_8, //8-bit register address
        BITS_16 //16-bit register address
    };

    //invoked from I2C/DMA completion or error ISR when an async transfer finishes
    using AsyncCallback = void (*)(bool ok, void* ctx);

    void init(); //initializes internal I2C2/I2C4 sync primitives (called by qno_boot)

    bool setSpeed(Bus bus, Speed speed, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //reconfigures bus SCL clock speed
    bool probe(Bus bus, uint8_t addr7, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //returns true if 7-bit address ACKs
    size_t scan(Bus bus, std::span<uint8_t> out_addrs, uint32_t timeout_ms = 20U); //scans 0x08..0x77, returns count found
    bool recover(Bus bus); //clocks 9 SCL pulses + STOP to unstick a slave holding SDA low

    bool isBusy(Bus bus); //true while an async DMA transfer is in flight on bus
    bool waitDone(Bus bus, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //waits for in-flight async transfer and returns status
    void abort(Bus bus); //aborts in-flight async DMA transfer and releases bus

    //blocking bus-level ops (automatically yield via GPDMA1 when size > DMA_THRESHOLD_BYTES)
    bool write(Bus bus, uint8_t addr7, std::span<const uint8_t> data, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool read(Bus bus, uint8_t addr7, std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool writeRead(Bus bus, uint8_t addr7, std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool writeReg(Bus bus, uint8_t addr7, uint16_t reg, std::span<const uint8_t> data, RegSize reg_size = RegSize::BITS_8, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool readReg(Bus bus, uint8_t addr7, uint16_t reg, std::span<uint8_t> out, RegSize reg_size = RegSize::BITS_8, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool writeReg8(Bus bus, uint8_t addr7, uint8_t reg, uint8_t val, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool readReg8(Bus bus, uint8_t addr7, uint8_t reg, uint8_t& out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);

    //non-blocking GPDMA1 bus-level ops (caller must keep buffers alive until callback or waitDone(); max 65535 B)
    bool writeAsync(Bus bus, uint8_t addr7, std::span<const uint8_t> data, AsyncCallback cb = nullptr, void* ctx = nullptr);
    bool readAsync(Bus bus, uint8_t addr7, std::span<uint8_t> out, AsyncCallback cb = nullptr, void* ctx = nullptr);
    bool writeRegAsync(Bus bus, uint8_t addr7, uint16_t reg, std::span<const uint8_t> data, RegSize reg_size = RegSize::BITS_8, AsyncCallback cb = nullptr, void* ctx = nullptr);
    bool readRegAsync(Bus bus, uint8_t addr7, uint16_t reg, std::span<uint8_t> out, RegSize reg_size = RegSize::BITS_8, AsyncCallback cb = nullptr, void* ctx = nullptr);

    //lightweight handle bound to a (bus, 7-bit address) device
    class Device {
    public:
        Device() = default;
        Device(Bus bus, uint8_t addr7, RegSize reg_size = RegSize::BITS_8);

        bool open(Bus bus, uint8_t addr7, RegSize reg_size = RegSize::BITS_8);
        void close();
        bool isOpen() const;
        Bus bus() const;
        uint8_t address() const;
        RegSize regSize() const;

        bool probe(uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool write(std::span<const uint8_t> data, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool read(std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool writeRead(std::span<const uint8_t> tx, std::span<uint8_t> rx, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool writeReg(uint16_t reg, std::span<const uint8_t> data, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool readReg(uint16_t reg, std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool writeReg8(uint8_t reg, uint8_t val, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;
        bool readReg8(uint8_t reg, uint8_t& out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS) const;

        bool writeAsync(std::span<const uint8_t> data, AsyncCallback cb = nullptr, void* ctx = nullptr) const;
        bool readAsync(std::span<uint8_t> out, AsyncCallback cb = nullptr, void* ctx = nullptr) const;
        bool writeRegAsync(uint16_t reg, std::span<const uint8_t> data, AsyncCallback cb = nullptr, void* ctx = nullptr) const;
        bool readRegAsync(uint16_t reg, std::span<uint8_t> out, AsyncCallback cb = nullptr, void* ctx = nullptr) const;

    private:
        Bus bus_ = Bus::BUS2;
        uint8_t addr7_ = 0U;
        RegSize reg_size_ = RegSize::BITS_8;
        bool open_ = false;
    };
}

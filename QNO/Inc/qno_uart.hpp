#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace QNO::UART {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t DMA_THRESHOLD_BYTES = 16U; //tx payloads > this size yield via GPDMA1
    inline constexpr size_t RX_RING_SIZE = 512U; //background DMA+IDLE receive ring capacity

    enum class Parity : uint8_t {
        NONE,
        EVEN,
        ODD
    };

    enum class StopBits : uint8_t {
        ONE,
        TWO
    };

    struct Config {
        uint32_t baud = 115200U;
        Parity parity = Parity::NONE;
        StopBits stop_bits = StopBits::ONE;
    };

    //invoked from TX DMA completion or error ISR when an async write finishes
    using AsyncCallback = void (*)(bool ok, void* ctx);

    void init(); //initializes USART1 sync primitives and starts background DMA+IDLE RX (called by qno_boot)
    bool configure(const Config& cfg); //reconfigures baud rate, parity, and stop bits
    uint32_t baudRate(); //returns current configured baud rate

    size_t available(); //bytes currently waiting in the RX ring buffer
    void flushRx(); //clears buffered RX bytes
    uint32_t rxOverruns(); //count of RX bytes dropped due to full ring buffer

    bool isTxBusy(); //true while an async TX DMA transfer is in flight
    bool waitTxDone(uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //waits for in-flight async TX and returns status
    void abortTx(); //aborts in-flight async TX DMA transfer and releases TX lock

    //blocking TX (automatically yields via GPDMA1 when size > DMA_THRESHOLD_BYTES)
    bool write(std::span<const uint8_t> data, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool write(std::string_view text, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool writeByte(uint8_t byte, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);

    //non-blocking GPDMA1 TX (caller must keep data alive until callback or waitTxDone(); max 65535 B)
    bool writeAsync(std::span<const uint8_t> data, AsyncCallback cb = nullptr, void* ctx = nullptr);

    //RX reads from the continuous background DMA+IDLE ring buffer
    size_t read(std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //waits for >=1 byte then drains available
    bool readExact(std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //blocks until full buffer is filled or timeout
    bool readByte(uint8_t& out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    size_t readLine(std::span<char> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS, char delim = '\n'); //null-terminated line read
}

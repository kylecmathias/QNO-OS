#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace QNO::Pssi {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t DMA_THRESHOLD_BYTES = 16U; //4-byte-aligned transfers > this size yield via GPDMA1 Ch15
    inline constexpr size_t MAX_DMA_BYTES = 65532U; //max single-block WORD-aligned GPDMA1 transfer

    enum class ClockEdge : uint8_t {
        FALLING,
        RISING
    };

    enum class ControlMode : uint8_t {
        DE_RDY_ALT, //both DE and RDY active
        DE_ONLY,
        RDY_ONLY,
        DISABLED
    };

    struct Config {
        ClockEdge clock_edge = ClockEdge::FALLING;
        ControlMode control = ControlMode::DE_RDY_ALT;
        bool de_active_high = false;
        bool rdy_active_high = false;
    };

    //invoked from PSSI/DMA completion or error ISR when an async transfer finishes
    using AsyncCallback = void (*)(bool ok, void* ctx);

    void init(); //initializes PSSI sync primitives (called by qno_boot)
    bool configure(const Config& cfg); //reconfigures clock edge and DE/RDY control polarities

    bool isBusy(); //true while an async DMA transfer is in flight
    bool waitDone(uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //waits for in-flight async transfer and returns status
    void abort(); //aborts in-flight async DMA transfer and releases bus

    //blocking 8-bit parallel transfers (auto-yield via GPDMA1 Ch15 when 4-byte aligned, multiple of 4, and > DMA_THRESHOLD_BYTES)
    bool receive(std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);
    bool transmit(std::span<const uint8_t> data, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);

    //non-blocking WORD-aligned GPDMA1 transfers (caller must keep buffer alive until callback or waitDone(); max 16383 words)
    bool receiveAsync(std::span<uint32_t> out_words, AsyncCallback cb = nullptr, void* ctx = nullptr);
    bool transmitAsync(std::span<const uint32_t> words, AsyncCallback cb = nullptr, void* ctx = nullptr);
}

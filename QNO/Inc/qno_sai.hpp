#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace QNO::SAI {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;

    enum class SampleRate : uint32_t {
        HZ_8K = 8000U,
        HZ_16K = 16000U,
        HZ_32K = 32000U,
        HZ_44K = 44100U,
        HZ_48K = 48000U,
        HZ_96K = 96000U
    };

    //invoked from GPDMA1 Ch14 half/full transfer ISR with the freshly captured half of the ping-pong ring buffer
    using StreamCallback = void (*)(std::span<const uint8_t> half_buf, bool second_half, void* ctx);
    using ErrorCallback = void (*)(void* ctx);

    void init(); //initializes SAI1_Block_A sync primitives and links GPDMA1 Ch14 circular queue (called by qno_boot)
    bool setSampleRate(SampleRate rate); //updates SAI1 audio frequency (stops active stream if running)
    SampleRate sampleRate(); //returns current configured sample rate

    //starts continuous double-buffered circular GPDMA1 capture (ring_buf must stay alive until stopStream(); even size <= 65534)
    bool startStream(std::span<uint8_t> ring_buf, StreamCallback cb, void* ctx = nullptr, ErrorCallback err_cb = nullptr);
    bool stopStream(); //stops circular DMA capture
    bool pauseStream(); //pauses DMA requests without releasing ring buffer
    bool resumeStream(); //resumes a paused DMA capture
    bool isStreaming();

    //blocking one-shot capture via SAI1_Block_A polling (cannot run while stream is active)
    bool read(std::span<uint8_t> out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS);

    uint32_t rxHalfCount(); //number of first-half DMA completions since startStream()
    uint32_t rxFullCount(); //number of second-half DMA completions since startStream()
    uint32_t errorCount(); //number of SAI/DMA error interrupts since init()
}

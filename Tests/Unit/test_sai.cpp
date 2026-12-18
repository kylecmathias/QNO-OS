#include "doctest.h"
#include "fake_state.hpp"
#include "qno_sai.hpp"
#include "gpdma.h"
#include "sai.h"

#include <array>
#include <vector>

using namespace QNO::SAI;

namespace {
    void resetAndInit() {
        fake_hw.reset();
        init();
    }
}

TEST_CASE("SAI::startStream links circular GPDMA1 Ch14 and delivers double-buffered halves") {
    resetAndInit();

    std::array<uint8_t, 64> ring{};
    struct StreamState {
        std::vector<uint8_t> first_half;
        std::vector<uint8_t> second_half;
        int errors = 0;
    } st;

    auto on_half = [](std::span<const uint8_t> half, bool second_half, void* ctx) {
        auto* s = static_cast<StreamState*>(ctx);
        if (!second_half) s->first_half.assign(half.begin(), half.end());
        else s->second_half.assign(half.begin(), half.end());
    };
    auto on_err = [](void* ctx) {
        ++static_cast<StreamState*>(ctx)->errors;
    };

    CHECK(startStream(ring, on_half, &st, on_err));
    CHECK(isStreaming());
    CHECK(hsai_BlockA1.hdmarx == &handle_GPDMA1_Channel14);
    CHECK(handle_GPDMA1_Channel14.linked_queue != nullptr);
    CHECK(handle_GPDMA1_Channel14.linked_queue->circular);

    //cannot start a second stream or do blocking read while streaming
    CHECK_FALSE(startStream(ring, on_half, &st));
    uint8_t tmp[8]{};
    CHECK_FALSE(read(tmp, 10U));

    std::array<uint8_t, 32> h0{};
    std::array<uint8_t, 32> h1{};
    for (size_t i = 0U; i < 32U; ++i) {
        h0[i] = static_cast<uint8_t>(0x10U + i);
        h1[i] = static_cast<uint8_t>(0x80U + i);
    }

    fake_hw.triggerSaiHalf(h0);
    fake_hw.triggerSaiFull(h1);
    fake_hw.triggerSaiError();

    CHECK(rxHalfCount() == 1U);
    CHECK(rxFullCount() == 1U);
    CHECK(errorCount() == 1U);
    CHECK(st.errors == 1);
    REQUIRE(st.first_half.size() == 32U);
    REQUIRE(st.second_half.size() == 32U);
    CHECK(st.first_half[0] == 0x10U);
    CHECK(st.second_half[0] == 0x80U);

    CHECK(pauseStream());
    CHECK(resumeStream());
    CHECK(fake_hw.sai_dma_pause_calls == 1);
    CHECK(fake_hw.sai_dma_resume_calls == 1);

    CHECK(stopStream());
    CHECK_FALSE(isStreaming());
}

TEST_CASE("SAI::setSampleRate, blocking read, and odd buffer guard") {
    resetAndInit();
    CHECK(sampleRate() == SampleRate::HZ_48K);

    //odd buffer size rejected for double-buffered stream
    std::array<uint8_t, 15> odd{};
    CHECK_FALSE(startStream(odd, nullptr));

    CHECK(setSampleRate(SampleRate::HZ_16K));
    CHECK(sampleRate() == SampleRate::HZ_16K);
    CHECK(hsai_BlockA1.Init.AudioFrequency == SAI_AUDIO_FREQUENCY_16K);

    fake_hw.sai_rx_queue = { 0xAA, 0xBB, 0xCC, 0xDD };
    uint8_t out[4]{};
    CHECK(read(out, 20U));
    CHECK(fake_hw.sai_poll_read_calls == 1);
    CHECK(out[0] == 0xAA);
    CHECK(out[3] == 0xDD);
}

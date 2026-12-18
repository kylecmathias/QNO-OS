#include "doctest.h"
#include "fake_state.hpp"
#include "qno_pssi.hpp"
#include "pssi.h"

#include <array>

using namespace QNO::Pssi;

namespace {
    void resetAndInit() {
        fake_hw.reset();
        init();
    }
}

TEST_CASE("Pssi::configure updates clock edge and DE/RDY polarities") {
    resetAndInit();

    CHECK(configure({
        .clock_edge = ClockEdge::RISING,
        .control = ControlMode::DE_ONLY,
        .de_active_high = true,
        .rdy_active_high = true
    }));
    CHECK(fake_hw.pssi_init_calls == 1);
    CHECK(hpssi.Init.ClockPolarity == HAL_PSSI_RISING_EDGE);
    CHECK(hpssi.Init.ControlSignal == HAL_PSSI_DE_ENABLE);
    CHECK(hpssi.Init.DataEnablePolarity == HAL_PSSI_DEPOL_ACTIVE_HIGH);
    CHECK(hpssi.Init.ReadyPolarity == HAL_PSSI_RDYPOL_ACTIVE_HIGH);
}

TEST_CASE("Pssi blocking receive/transmit auto-selects polling vs GPDMA1 Ch15 and flips direction") {
    resetAndInit();

    //small or unaligned transfer -> polling
    fake_hw.pssi_rx_queue = { 1, 2, 3, 4, 5, 6 };
    uint8_t small_rx[6]{};
    CHECK(receive(small_rx));
    CHECK(fake_hw.pssi_poll_rx_calls == 1);
    CHECK(fake_hw.pssi_dma_rx_calls == 0);
    CHECK(small_rx[5] == 6);

    //aligned, multiple of 4, > 16 B -> auto-DMA RX (already RX direction -> 0 re-inits)
    fake_hw.pssi_dma_auto_complete = true;
    fake_hw.pssi_rx_queue.assign(32U, 0x5AU);
    fake_hw.pssi_rx_pos = 0U;
    alignas(4) std::array<uint8_t, 32> dma_rx{};
    CHECK(receive(dma_rx));
    CHECK(fake_hw.pssi_dma_rx_calls == 1);
    CHECK(fake_hw.pssi_dma_reinit_calls == 0);
    CHECK(dma_rx[0] == 0x5AU);
    CHECK(dma_rx[31] == 0x5AU);

    //aligned, multiple of 4, > 16 B TX -> switches Ch15 direction to MEMORY_TO_PERIPH
    alignas(4) std::array<uint8_t, 32> dma_tx{};
    dma_tx.fill(0xA5U);
    CHECK(transmit(dma_tx));
    CHECK(fake_hw.pssi_dma_tx_calls == 1);
    CHECK(fake_hw.pssi_dma_reinit_calls == 1);
    CHECK(hpssi.hdmatx != nullptr);
    CHECK(hpssi.hdmarx == nullptr);
    CHECK(fake_hw.pssi_tx_log.size() == 32U);
    CHECK(fake_hw.pssi_tx_log[0] == 0xA5U);

    //back to DMA RX -> flips direction back once
    fake_hw.pssi_rx_pos = 0U;
    CHECK(receive(dma_rx));
    CHECK(fake_hw.pssi_dma_reinit_calls == 2);
    CHECK(hpssi.hdmarx != nullptr);
    CHECK(hpssi.hdmatx == nullptr);
}

TEST_CASE("Pssi::receiveAsync and transmitAsync support callback, busy lock, error, and abort") {
    resetAndInit();

    struct CbState { int calls = 0; bool ok = false; } cb_st;
    auto cb = [](bool ok, void* ctx) {
        auto* s = static_cast<CbState*>(ctx);
        ++s->calls;
        s->ok = ok;
    };

    std::array<uint32_t, 8> words{};
    CHECK(receiveAsync(words, cb, &cb_st));
    CHECK(isBusy());
    CHECK_FALSE(transmitAsync(words, cb, &cb_st)); //bus busy

    fake_hw.completePssiDma(true);
    CHECK_FALSE(isBusy());
    CHECK(cb_st.calls == 1);
    CHECK(cb_st.ok);
    CHECK(waitDone(10U));

    //transmitAsync + error ISR
    CHECK(transmitAsync(words, cb, &cb_st));
    CHECK(isBusy());
    fake_hw.completePssiDma(false);
    CHECK_FALSE(isBusy());
    CHECK(cb_st.calls == 2);
    CHECK_FALSE(cb_st.ok);
    CHECK_FALSE(waitDone(10U));

    //abort
    CHECK(receiveAsync(words, cb, &cb_st));
    CHECK(isBusy());
    QNO::Pssi::abort();
    CHECK_FALSE(isBusy());
    CHECK(fake_hw.pssi_abort_calls == 1);
    CHECK_FALSE(waitDone(10U));
}

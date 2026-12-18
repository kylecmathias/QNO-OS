#include "doctest.h"
#include "fake_state.hpp"
#include "qno_uart.hpp"
#include "usart.h"

#include <array>
#include <cstring>
#include <string>
#include <vector>

using namespace QNO::UART;

namespace {
    void resetAndInit() {
        fake_hw.reset();
        init();
    }
}

TEST_CASE("UART::configure updates baud, parity word length, and stop bits") {
    resetAndInit();
    CHECK(baudRate() == 115200U);
    CHECK(fake_hw.usart1_rx_armed);

    CHECK(configure({ .baud = 921600U, .parity = Parity::EVEN, .stop_bits = StopBits::TWO }));
    CHECK(baudRate() == 921600U);
    CHECK(huart1.Init.BaudRate == 921600U);
    CHECK(huart1.Init.Parity == UART_PARITY_EVEN);
    CHECK(huart1.Init.WordLength == UART_WORDLENGTH_9B);
    CHECK(huart1.Init.StopBits == UART_STOPBITS_2);
    CHECK(fake_hw.usart1_rx_armed);

    //invalid baud rejected
    CHECK_FALSE(configure({ .baud = 50U }));
    CHECK(baudRate() == 921600U);
}

TEST_CASE("UART::write uses polling for small payloads and auto-DMA above threshold") {
    resetAndInit();

    CHECK(write("hello"));
    CHECK(fake_hw.usart1_poll_tx_calls == 1);
    CHECK(fake_hw.usart1_dma_tx_calls == 0);
    CHECK(fake_hw.usart1_tx_log.size() == 5U);

    //large payload > 16 B uses GPDMA1 Ch9
    fake_hw.usart1_tx_dma_auto_complete = true;
    std::array<uint8_t, 32> big{};
    for (size_t i = 0U; i < big.size(); ++i) big[i] = static_cast<uint8_t>(i);
    CHECK(write(big));
    CHECK(fake_hw.usart1_dma_tx_calls == 1);
    CHECK(fake_hw.usart1_tx_log.size() == 37U);
}

TEST_CASE("UART::writeAsync supports callback, busy lock, error, and abort") {
    resetAndInit();

    struct CbState { int calls = 0; bool ok = false; } cb_st;
    auto cb = [](bool ok, void* ctx) {
        auto* s = static_cast<CbState*>(ctx);
        ++s->calls;
        s->ok = ok;
    };

    const uint8_t msg[8] = { 'A', 'S', 'Y', 'N', 'C', '_', 'T', 'X' };
    CHECK(writeAsync(msg, cb, &cb_st));
    CHECK(isTxBusy());
    CHECK_FALSE(writeAsync(msg, cb, &cb_st)); //bus busy

    fake_hw.completeUsart1TxDma(true);
    CHECK_FALSE(isTxBusy());
    CHECK(cb_st.calls == 1);
    CHECK(cb_st.ok);
    CHECK(waitTxDone(10U));

    //error ISR path
    CHECK(writeAsync(msg, cb, &cb_st));
    fake_hw.completeUsart1TxDma(false);
    CHECK_FALSE(isTxBusy());
    CHECK(cb_st.calls == 2);
    CHECK_FALSE(cb_st.ok);
    CHECK_FALSE(waitTxDone(10U));

    //abort path
    CHECK(writeAsync(msg, cb, &cb_st));
    CHECK(isTxBusy());
    abortTx();
    CHECK_FALSE(isTxBusy());
    CHECK(fake_hw.usart1_abort_tx_calls == 1);
    CHECK_FALSE(waitTxDone(10U));
}

TEST_CASE("UART background DMA+IDLE RX ring feeds read, readExact, readLine, and tracks overruns") {
    resetAndInit();

    const char* line1 = "hello world\nsecond line\n";
    fake_hw.feedUsart1Rx(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(line1), std::strlen(line1)));
    CHECK(available() == std::strlen(line1));

    char buf[32]{};
    const size_t n1 = readLine(buf, 10U);
    CHECK(n1 == 11U);
    CHECK(std::string(buf) == "hello world");

    const size_t n2 = readLine(buf, 10U);
    CHECK(n2 == 11U);
    CHECK(std::string(buf) == "second line");
    CHECK(available() == 0U);

    //multi-chunk RX > 64B DMA chunk
    std::vector<uint8_t> burst(150U);
    for (size_t i = 0U; i < burst.size(); ++i) burst[i] = static_cast<uint8_t>(i & 0xFFU);
    fake_hw.feedUsart1Rx(burst);
    CHECK(available() == 150U);

    std::vector<uint8_t> got(150U);
    CHECK(readExact(got, 10U));
    CHECK(got == burst);

    //ring overflow tracking
    std::vector<uint8_t> flood(RX_RING_SIZE + 20U, 0x5AU);
    fake_hw.feedUsart1Rx(flood);
    CHECK(rxOverruns() > 0U);
    flushRx();
    CHECK(available() == 0U);
}

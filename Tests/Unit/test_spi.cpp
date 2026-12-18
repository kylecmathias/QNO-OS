#include "doctest.h"
#include "fake_state.hpp"
#include "qno_gpio.hpp"
#include "qno_spi.hpp"
#include "spi.h"

#include <array>
#include <vector>

namespace {
    void resetSpiEnv() {
        fake_hw.reset();
        fake_hw.spi2_dma_auto_complete = true; //sync DMA tests auto-complete via ISR
        QNO::GPIO::init();
        QNO::SPI::init();
    }

    bool pinLevel(QNO::Pins pin) {
        const auto raw = QNO::GPIO::getRaw(pin);
        return (raw.port->ODR & raw.mask) != 0U;
    }
}

TEST_CASE("SPI::init overrides CubeMX 4-bit default to 8-bit master soft-NSS") {
    resetSpiEnv();

    CHECK(fake_hw.spi2_init_calls == 1);
    CHECK(hspi2.Init.Mode == SPI_MODE_MASTER);
    CHECK(hspi2.Init.Direction == SPI_DIRECTION_2LINES);
    CHECK(hspi2.Init.DataSize == SPI_DATASIZE_8BIT);
    CHECK(hspi2.Init.NSS == SPI_NSS_SOFT);
    CHECK(hspi2.Init.NSSPMode == SPI_NSS_PULSE_DISABLE);
    CHECK(hspi2.Init.CLKPolarity == SPI_POLARITY_LOW);
    CHECK(hspi2.Init.CLKPhase == SPI_PHASE_1EDGE);
    CHECK(hspi2.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_16);
    CHECK(hspi2.Init.FirstBit == SPI_FIRSTBIT_MSB);
}

TEST_CASE("SPI::Device open/close manages CS idle polarity and rejects invalid or bus pins") {
    resetSpiEnv();

    QNO::SPI::Device bad{};
    CHECK_FALSE(bad.open(QNO::Pins::D11));
    CHECK_FALSE(bad.open(QNO::Pins::D12));
    CHECK_FALSE(bad.open(QNO::Pins::D13));
    CHECK_FALSE(bad.open(QNO::Pins::COUNT));
    CHECK_FALSE(bad.isOpen());
    CHECK(fake_hw.criticals.size() == 4U);

    {
        QNO::SPI::Device dev(QNO::Pins::D10);
        CHECK(dev.isOpen());
        CHECK(dev.csPin() == QNO::Pins::D10);
        CHECK(pinLevel(QNO::Pins::D10) == true);
    }

    QNO::SPI::Device ah(QNO::Pins::D9, { .cs_active_low = false });
    CHECK(ah.isOpen());
    CHECK(pinLevel(QNO::Pins::D9) == false);
    ah.close();
    CHECK_FALSE(ah.isOpen());
}

TEST_CASE("SPI::Device caches bus config and only re-inits when wire settings change") {
    resetSpiEnv();

    QNO::SPI::Device d1(QNO::Pins::D10, { .mode = QNO::SPI::Mode::MODE0, .prescaler = QNO::SPI::Prescaler::DIV16 });
    QNO::SPI::Device d2(QNO::Pins::D9, { .mode = QNO::SPI::Mode::MODE3, .prescaler = QNO::SPI::Prescaler::DIV64, .bit_order = QNO::SPI::BitOrder::LSB_FIRST });

    const uint8_t tx[2] = { 0xAA, 0x55 };
    CHECK(d1.write(tx));
    CHECK(fake_hw.spi2_init_calls == 1);

    CHECK(d1.write(tx));
    CHECK(fake_hw.spi2_init_calls == 1);

    CHECK(d2.write(tx));
    CHECK(fake_hw.spi2_init_calls == 2);
    CHECK(hspi2.Init.CLKPolarity == SPI_POLARITY_HIGH);
    CHECK(hspi2.Init.CLKPhase == SPI_PHASE_2EDGE);
    CHECK(hspi2.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_64);
    CHECK(hspi2.Init.FirstBit == SPI_FIRSTBIT_LSB);

    CHECK(d2.write(tx));
    CHECK(fake_hw.spi2_init_calls == 2);

    CHECK(d1.write(tx));
    CHECK(fake_hw.spi2_init_calls == 3);
}

TEST_CASE("SPI::Device uses polling for <= 16B and GPDMA1 yielding for > 16B") {
    resetSpiEnv();

    QNO::SPI::Device dev(QNO::Pins::D10);

    // Small transfer (4 B <= DMA_THRESHOLD_BYTES) uses polling, not DMA
    fake_hw.spi2_rx_queue = { 0xDE, 0xAD, 0xBE, 0xEF };
    const uint8_t tx4[4] = { 0x01, 0x02, 0x03, 0x04 };
    uint8_t rx4[4]{};
    CHECK(dev.transfer(tx4, rx4));
    CHECK(fake_hw.spi2_dma_calls == 0);
    CHECK(rx4[0] == 0xDE);
    CHECK(rx4[3] == 0xEF);

    // Large transfer (100 B > DMA_THRESHOLD_BYTES) uses GPDMA1 Ch6/Ch7
    fake_hw.spi2_tx_log.clear();
    fake_hw.spi2_rx_queue.assign(100U, 0x3C);
    fake_hw.spi2_rx_pos = 0U;
    std::array<uint8_t, 100> big_rx{};
    CHECK(dev.read(big_rx, 0xA5));
    CHECK(fake_hw.spi2_dma_calls == 1);
    CHECK(fake_hw.spi2_tx_log.size() == 100U);
    for (uint8_t b : fake_hw.spi2_tx_log) CHECK(b == 0xA5);
    for (uint8_t b : big_rx) CHECK(b == 0x3C);

    // Large TX-only write (64 B) also routes through DMA
    std::array<uint8_t, 64> big_tx{};
    big_tx.fill(0x5A);
    CHECK(dev.write(big_tx));
    CHECK(fake_hw.spi2_dma_calls == 2);
}

TEST_CASE("SPI::Device transact, writeThenRead, and writeThenWrite hold CS across all segments") {
    resetSpiEnv();

    QNO::SPI::Device dev(QNO::Pins::D10);
    std::vector<bool> cs_during;
    fake_hw.on_spi2_xfer = [&](std::span<const uint8_t>, std::span<uint8_t>) {
        cs_during.push_back(pinLevel(QNO::Pins::D10));
    };

    const uint8_t cmd[2] = { 0x02, 0x10 };
    const uint8_t payload[3] = { 0x11, 0x22, 0x33 };
    uint8_t status[2]{};
    fake_hw.spi2_rx_queue = { 0x00, 0x81 };
    const QNO::SPI::Segment ops[3] = {
        { .tx = cmd },
        { .tx = payload },
        { .rx = status, .fill_byte = 0xFF }
    };

    CHECK(dev.transact(ops));
    REQUIRE(cs_during.size() == 3U);
    CHECK(cs_during[0] == false);
    CHECK(cs_during[1] == false);
    CHECK(cs_during[2] == false);
    CHECK(pinLevel(QNO::Pins::D10) == true);
    CHECK(status[0] == 0x00);
    CHECK(status[1] == 0x81);
}

TEST_CASE("SPI::Device non-blocking async write/read/transfer manages CS, bus lock, callback, and abort") {
    resetSpiEnv();
    fake_hw.spi2_dma_auto_complete = false; //drive DMA ISR completion explicitly

    QNO::SPI::Device d1(QNO::Pins::D10);
    QNO::SPI::Device d2(QNO::Pins::D9);

    struct CbState { int calls = 0; bool last_ok = false; };
    CbState cb_state{};
    auto on_done = [](bool ok, void* ctx) {
        auto* s = static_cast<CbState*>(ctx);
        ++s->calls;
        s->last_ok = ok;
    };

    // 1. writeAsync asserts CS LOW, marks busy, rejects concurrent second async, then completes cleanly in ISR
    const uint8_t frame[32] = { 1, 2, 3, 4 };
    CHECK(d1.writeAsync(frame, on_done, &cb_state));
    CHECK(QNO::SPI::isBusy());
    CHECK(pinLevel(QNO::Pins::D10) == false); // CS held LOW while DMA runs
    CHECK_FALSE(d2.writeAsync(frame));        // Bus busy -> non-blocking false

    fake_hw.completeSpi2Dma(true);
    CHECK_FALSE(QNO::SPI::isBusy());
    CHECK(pinLevel(QNO::Pins::D10) == true);  // ISR deasserted CS HIGH
    CHECK(cb_state.calls == 1);
    CHECK(cb_state.last_ok == true);
    CHECK(QNO::SPI::waitDone());

    // 2. transferAsync with DMA error notifies callback(false) and still deasserts CS + releases bus
    const uint8_t tx[8] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7 };
    uint8_t rx[8]{};
    CHECK(d2.transferAsync(tx, rx, on_done, &cb_state));
    CHECK(QNO::SPI::isBusy());
    CHECK(pinLevel(QNO::Pins::D9) == false);

    fake_hw.completeSpi2Dma(false);
    CHECK_FALSE(QNO::SPI::isBusy());
    CHECK(pinLevel(QNO::Pins::D9) == true);
    CHECK(cb_state.calls == 2);
    CHECK(cb_state.last_ok == false);
    CHECK_FALSE(QNO::SPI::waitDone());

    // 3. readAsync + explicit QNO::SPI::abort() deasserts CS, calls HAL_SPI_Abort, and unlocks bus
    uint8_t rbuf[16]{};
    CHECK(d1.readAsync(rbuf));
    CHECK(QNO::SPI::isBusy());
    CHECK(pinLevel(QNO::Pins::D10) == false);

    QNO::SPI::abort();
    CHECK_FALSE(QNO::SPI::isBusy());
    CHECK(fake_hw.spi2_abort_calls == 1);
    CHECK(pinLevel(QNO::Pins::D10) == true);
    CHECK_FALSE(QNO::SPI::waitDone());

    // Bus is usable again immediately after abort
    fake_hw.spi2_dma_auto_complete = true;
    uint8_t got = 0U;
    CHECK(d2.transferByte(0x55, got));
}

TEST_CASE("SPI::Device error handling deasserts CS on mid-transaction failure and guards bad args") {
    resetSpiEnv();

    QNO::SPI::Device closed{};
    const uint8_t b[1] = { 0x00 };
    CHECK_FALSE(closed.write(b));
    CHECK_FALSE(closed.writeAsync(b));
    CHECK(fake_hw.criticals.size() == 2U);

    QNO::SPI::Device dev(QNO::Pins::D10);
    uint8_t rx2[2]{};
    CHECK_FALSE(dev.transfer(b, rx2));
    CHECK_FALSE(dev.transferAsync(b, rx2));
    CHECK(pinLevel(QNO::Pins::D10) == true);

    fake_hw.spi2_xfer_calls = 0;
    fake_hw.spi2_fail_after = 1;
    const uint8_t s0[2] = { 0xAA, 0xBB };
    const uint8_t s1[2] = { 0xCC, 0xDD };
    CHECK_FALSE(dev.writeThenWrite(s0, s1));
    CHECK(pinLevel(QNO::Pins::D10) == true);
}

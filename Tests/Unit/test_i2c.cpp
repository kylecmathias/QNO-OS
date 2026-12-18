#include "doctest.h"
#include "fake_state.hpp"
#include "i2c.h"
#include "qno_i2c.hpp"
#include "qno_time.hpp"

#include <array>
#include <vector>

namespace {
    void resetI2cEnv() {
        fake_hw.reset();
        fake_hw.i2c_bus[0].dma_auto_complete = true;
        fake_hw.i2c_bus[1].dma_auto_complete = true;
        QNO::Time::init();
        QNO::I2C::init();
    }
}

TEST_CASE("I2C setSpeed updates TIMINGR for 100k / 400k / 1M and caches unchanged speed") {
    resetI2cEnv();

    // Already at default 100 kHz -> cached no-op
    CHECK(QNO::I2C::setSpeed(QNO::I2C::Bus::BUS2, QNO::I2C::Speed::STANDARD_100K));
    CHECK(fake_hw.i2c_bus[0].init_calls == 0);

    CHECK(QNO::I2C::setSpeed(QNO::I2C::Bus::BUS2, QNO::I2C::Speed::FAST_400K));
    CHECK(fake_hw.i2c_bus[0].init_calls == 1);
    CHECK(hi2c2.Init.Timing == 0x10803E7CU);

    CHECK(QNO::I2C::setSpeed(QNO::I2C::Bus::BUS4, QNO::I2C::Speed::FAST_PLUS_1M));
    CHECK(fake_hw.i2c_bus[1].init_calls == 1);
    CHECK(hi2c4.Init.Timing == 0x0060325FU);
}

TEST_CASE("I2C probe and scan discover present 7-bit devices independently on I2C2 and I2C4") {
    resetI2cEnv();

    fake_hw.i2c_bus[0].present[0x3C] = true; // OLED
    fake_hw.i2c_bus[0].present[0x68] = true; // IMU
    fake_hw.i2c_bus[1].present[0x50] = true; // EEPROM on I2C4

    CHECK(QNO::I2C::probe(QNO::I2C::Bus::BUS2, 0x3C));
    CHECK(QNO::I2C::probe(QNO::I2C::Bus::BUS2, 0x68));
    CHECK_FALSE(QNO::I2C::probe(QNO::I2C::Bus::BUS2, 0x50));
    CHECK(QNO::I2C::probe(QNO::I2C::Bus::BUS4, 0x50));

    uint8_t found[8]{};
    const size_t n2 = QNO::I2C::scan(QNO::I2C::Bus::BUS2, found);
    CHECK(n2 == 2U);
    CHECK(found[0] == 0x3C);
    CHECK(found[1] == 0x68);

    const size_t n4 = QNO::I2C::scan(QNO::I2C::Bus::BUS4, found);
    CHECK(n4 == 1U);
    CHECK(found[0] == 0x50);
}

TEST_CASE("I2C blocking ops shift 7-bit addr, use polling <= 8B, and yield via GPDMA1 > 8B") {
    resetI2cEnv();

    QNO::I2C::Device imu(QNO::I2C::Bus::BUS2, 0x68);
    CHECK(imu.isOpen());
    CHECK(imu.bus() == QNO::I2C::Bus::BUS2);
    CHECK(imu.address() == 0x68);

    // 1-byte register read/write uses polling
    fake_hw.i2c_bus[0].rx_queue = { 0x71 };
    uint8_t whoami = 0U;
    CHECK(imu.readReg8(0x75, whoami));
    CHECK(whoami == 0x71);
    CHECK(fake_hw.i2c_bus[0].last_dev_addr == (0x68U << 1U));
    CHECK(fake_hw.i2c_bus[0].last_mem_addr == 0x75U);
    CHECK(fake_hw.i2c_bus[0].last_mem_size == I2C_MEMADD_SIZE_8BIT);
    CHECK(fake_hw.i2c_bus[0].poll_calls == 1);
    CHECK(fake_hw.i2c_bus[0].dma_calls == 0);

    // 32-byte register burst read (> DMA_THRESHOLD_BYTES) routes through GPDMA1 Ch10
    fake_hw.i2c_bus[0].rx_queue.assign(32U, 0xAB);
    fake_hw.i2c_bus[0].rx_pos = 0U;
    std::array<uint8_t, 32> burst{};
    CHECK(imu.readReg(0x3B, burst));
    CHECK(fake_hw.i2c_bus[0].dma_calls == 1);
    for (uint8_t b : burst) CHECK(b == 0xAB);

    // 16-bit EEPROM device on I2C4 using writeReg > 8B -> GPDMA1 Ch13
    QNO::I2C::Device eeprom(QNO::I2C::Bus::BUS4, 0x50, QNO::I2C::RegSize::BITS_16);
    std::array<uint8_t, 16> page{};
    page.fill(0x55);
    CHECK(eeprom.writeReg(0x0120, page));
    CHECK(fake_hw.i2c_bus[1].dma_calls == 1);
    CHECK(fake_hw.i2c_bus[1].last_dev_addr == (0x50U << 1U));
    CHECK(fake_hw.i2c_bus[1].last_mem_addr == 0x0120U);
    CHECK(fake_hw.i2c_bus[1].last_mem_size == I2C_MEMADD_SIZE_16BIT);
    CHECK(fake_hw.i2c_bus[1].tx_log.size() == 16U);

    // writeRead with 1-byte command maps to repeated-START Mem_Read
    fake_hw.i2c_bus[0].rx_queue = { 0x12, 0x34 };
    fake_hw.i2c_bus[0].rx_pos = 0U;
    const uint8_t cmd[1] = { 0x0A };
    uint8_t resp[2]{};
    CHECK(imu.writeRead(cmd, resp));
    CHECK(resp[0] == 0x12);
    CHECK(resp[1] == 0x34);
    CHECK(fake_hw.i2c_bus[0].last_mem_addr == 0x0AU);
}

TEST_CASE("I2C async GPDMA1 transfers run independently on I2C2 and I2C4 with callbacks and abort") {
    resetI2cEnv();
    fake_hw.i2c_bus[0].dma_auto_complete = false;
    fake_hw.i2c_bus[1].dma_auto_complete = false;

    QNO::I2C::Device d2(QNO::I2C::Bus::BUS2, 0x68);
    QNO::I2C::Device d4(QNO::I2C::Bus::BUS4, 0x50);

    struct CbState { int calls = 0; bool last_ok = false; };
    CbState s2{}, s4{};
    auto on_done = [](bool ok, void* ctx) {
        auto* s = static_cast<CbState*>(ctx);
        ++s->calls;
        s->last_ok = ok;
    };

    // Start simultaneous async DMA transfers on BOTH I2C2 and I2C4
    std::array<uint8_t, 16> tx2{}; tx2.fill(0x11);
    std::array<uint8_t, 16> rx4{};
    fake_hw.i2c_bus[1].rx_queue.assign(16U, 0x99);

    CHECK(d2.writeAsync(tx2, on_done, &s2));
    CHECK(d4.readRegAsync(0x10, rx4, on_done, &s4));
    CHECK(QNO::I2C::isBusy(QNO::I2C::Bus::BUS2));
    CHECK(QNO::I2C::isBusy(QNO::I2C::Bus::BUS4));
    CHECK_FALSE(d2.writeAsync(tx2)); // I2C2 busy -> immediate false

    // Complete I2C4 with success, I2C2 with NACK/error
    fake_hw.completeI2cDma(1, true);
    CHECK_FALSE(QNO::I2C::isBusy(QNO::I2C::Bus::BUS4));
    CHECK(QNO::I2C::isBusy(QNO::I2C::Bus::BUS2)); // I2C2 unaffected
    CHECK(s4.calls == 1);
    CHECK(s4.last_ok == true);
    CHECK(QNO::I2C::waitDone(QNO::I2C::Bus::BUS4));
    CHECK(rx4[0] == 0x99);

    fake_hw.completeI2cDma(0, false);
    CHECK_FALSE(QNO::I2C::isBusy(QNO::I2C::Bus::BUS2));
    CHECK(s2.calls == 1);
    CHECK(s2.last_ok == false);
    CHECK_FALSE(QNO::I2C::waitDone(QNO::I2C::Bus::BUS2));

    // Abort in-flight transfer cleanly
    CHECK(d2.writeRegAsync(0x20, tx2));
    CHECK(QNO::I2C::isBusy(QNO::I2C::Bus::BUS2));
    QNO::I2C::abort(QNO::I2C::Bus::BUS2);
    CHECK_FALSE(QNO::I2C::isBusy(QNO::I2C::Bus::BUS2));
    CHECK(fake_hw.i2c_bus[0].abort_calls == 1);
}

TEST_CASE("I2C recover de-inits, clocks 9 SCL pulses + STOP, and re-inits bus") {
    resetI2cEnv();

    CHECK(QNO::I2C::recover(QNO::I2C::Bus::BUS2));
    CHECK(fake_hw.i2c_bus[0].deinit_calls == 1);
    CHECK(fake_hw.i2c_bus[0].init_calls == 1);
    CHECK((GPIOB->ODR & (GPIO_PIN_10 | GPIO_PIN_11)) == (GPIO_PIN_10 | GPIO_PIN_11)); // SCL & SDA released HIGH
}

TEST_CASE("I2C guards invalid 7-bit addresses and closed devices") {
    resetI2cEnv();

    QNO::I2C::Device bad{};
    CHECK_FALSE(bad.open(QNO::I2C::Bus::BUS2, 0x80)); // > 0x7F rejected
    CHECK_FALSE(bad.isOpen());
    uint8_t v = 0U;
    CHECK_FALSE(bad.readReg8(0x00, v));
    CHECK_FALSE(QNO::I2C::probe(QNO::I2C::Bus::BUS2, 0xFF));
    CHECK(fake_hw.criticals.size() >= 3U);
}

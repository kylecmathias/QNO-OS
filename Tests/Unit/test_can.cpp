#include "doctest.h"
#include "fake_state.hpp"
#include "qno_can.hpp"
#include "fdcan.h"

using namespace QNO::CAN;

namespace {
    void resetAndInit() {
        fake_hw.reset();
        init();
    }
}

TEST_CASE("CAN::configure applies 80 MHz bit timing, FD flags, and start/stop lifecycle") {
    resetAndInit();
    CHECK_FALSE(isRunning());

    CHECK(configure({
        .bitrate = Bitrate::KBPS_500,
        .data_bitrate = DataBitrate::MBPS_4,
        .mode = Mode::LOOPBACK_INTERNAL,
        .fd = true,
        .brs = true,
        .auto_retransmit = true,
        .accept_non_matching = false
    }));
    CHECK(hfdcan1.Init.NominalPrescaler == 10U);
    CHECK(hfdcan1.Init.NominalTimeSeg1 == 13U);
    CHECK(hfdcan1.Init.NominalTimeSeg2 == 2U);
    CHECK(hfdcan1.Init.DataPrescaler == 1U);
    CHECK(hfdcan1.Init.DataTimeSeg1 == 15U);
    CHECK(hfdcan1.Init.DataTimeSeg2 == 4U);
    CHECK(hfdcan1.Init.FrameFormat == FDCAN_FRAME_FD_BRS);
    CHECK(hfdcan1.Init.Mode == FDCAN_MODE_INTERNAL_LOOPBACK);
    CHECK(fake_hw.fdcan_non_match_std == FDCAN_REJECT);

    CHECK(start());
    CHECK(isRunning());
    CHECK(stop());
    CHECK_FALSE(isRunning());
}

TEST_CASE("CAN::send and receive round-trip Classic & CAN-FD frames via internal loopback") {
    resetAndInit();
    CHECK(configure({ .bitrate = Bitrate::MBPS_1, .mode = Mode::LOOPBACK_INTERNAL, .fd = true, .brs = true }));
    CHECK(start());

    //Classic 11-bit frame
    Frame tx{};
    tx.id = 0x123U;
    tx.len = 4U;
    tx.data = { 0xDE, 0xAD, 0xBE, 0xEF };
    CHECK(send(tx));
    CHECK(available() == 1U);

    Frame rx{};
    CHECK(receive(rx, 10U));
    CHECK(rx.id == 0x123U);
    CHECK(rx.len == 4U);
    CHECK_FALSE(rx.extended);
    CHECK_FALSE(rx.fd);
    CHECK(rx.data[0] == 0xDE);
    CHECK(rx.data[3] == 0xEF);

    //CAN-FD 29-bit extended 32-byte frame with BRS
    Frame fd_tx{};
    fd_tx.id = 0x18DAF110U;
    fd_tx.extended = true;
    fd_tx.fd = true;
    fd_tx.brs = true;
    fd_tx.len = 32U;
    for (uint8_t i = 0U; i < 32U; ++i) fd_tx.data[i] = static_cast<uint8_t>(i + 1U);
    CHECK(send(fd_tx));

    Frame fd_rx{};
    CHECK(receive(fd_rx, 10U));
    CHECK(fd_rx.id == 0x18DAF110U);
    CHECK(fd_rx.extended);
    CHECK(fd_rx.fd);
    CHECK(fd_rx.brs);
    CHECK(fd_rx.len == 32U);
    CHECK(fd_rx.data[0] == 1U);
    CHECK(fd_rx.data[31] == 32U);
}

TEST_CASE("CAN filters, RX FIFO1 callback, status counters, and validation") {
    resetAndInit();
    CHECK(configure({ .bitrate = Bitrate::KBPS_250, .mode = Mode::NORMAL }));
    CHECK(addFilter({ .index = 0U, .extended = false, .type = FilterType::MASK, .id1 = 0x100U, .id2 = 0x7F0U, .fifo = 1U }));
    CHECK(fake_hw.fdcan_filters.size() == 1U);
    CHECK(fake_hw.fdcan_filters[0].FilterConfig == FDCAN_FILTER_TO_RXFIFO1);

    //invalid filter index & invalid ID rejected
    CHECK_FALSE(addFilter({ .index = MAX_STD_FILTERS, .extended = false }));
    CHECK_FALSE(addFilter({ .index = 0U, .extended = false, .id1 = 0x800U }));

    CHECK(start());

    //invalid classic length (> 8) and invalid FD DLC (e.g., 10) rejected
    Frame bad_len{};
    bad_len.id = 0x10U;
    bad_len.len = 12U;
    bad_len.fd = false;
    CHECK_FALSE(send(bad_len));

    bad_len.fd = true;
    bad_len.len = 10U;
    CHECK_FALSE(send(bad_len));

    //ISR RX callback + FIFO1 injection
    uint32_t seen_id = 0U;
    setRxCallback([](const Frame& f, void* ctx) {
        *static_cast<uint32_t*>(ctx) = f.id;
    }, &seen_id);

    FDCAN_RxHeaderTypeDef hdr{};
    hdr.Identifier = 0x105U;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.RxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = FDCAN_DLC_BYTES_2;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    const uint8_t payload[2] = { 0xAB, 0xCD };
    fake_hw.injectCanRx(FDCAN_RX_FIFO1, hdr, payload);
    CHECK(seen_id == 0x105U);
    CHECK(available() == 1U);

    fake_hw.fdcan_err_counters = { .TxErrorCnt = 12U, .RxErrorCnt = 3U };
    fake_hw.fdcan_proto_status = { .ErrorPassive = 0U, .Warning = 1U, .BusOff = 0U };
    const Status st = status();
    CHECK(st.tx_errors == 12U);
    CHECK(st.rx_errors == 3U);
    CHECK(st.warning);
    CHECK_FALSE(st.bus_off);
}

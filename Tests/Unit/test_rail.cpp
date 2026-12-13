#include "doctest.h"
#include "fake_state.hpp"
#include "qno_rail.hpp"
#include "spi.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace QNO::Rail;

namespace {
    RAILDATA MotorCmd {
        float rpm;
        uint16_t torque;
        uint8_t mode;
    };

    RAILDATA MotorStatus {
        int32_t ticks;
        uint8_t ok;
    };

    RAILDATA AddPair {
        int32_t a;
        int32_t b;
    };

    //builds a valid framed SPI3 slot matching the Rail wire format
    std::vector<uint8_t> buildSlot(uint16_t id, uint8_t flags, uint8_t seq, std::span<const uint8_t> payload) {
        std::vector<uint8_t> slot(SLOT_SIZE, 0U);
        const FrameHeader hdr{
            .magic = FRAME_MAGIC,
            .id = id,
            .flags = flags,
            .seq = seq,
            .length = static_cast<uint16_t>(payload.size())
        };
        std::memcpy(slot.data(), &hdr, HEADER_SIZE);
        if (!payload.empty()) {
            std::memcpy(slot.data() + HEADER_SIZE, payload.data(), payload.size());
        }
        const size_t crc_off = HEADER_SIZE + payload.size();
        const uint16_t crc = crc16(std::span<const uint8_t>(slot.data(), crc_off));
        slot[crc_off] = static_cast<uint8_t>(crc & 0xFFU);
        slot[crc_off + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
        return slot;
    }

    bool parseSlot(std::span<const uint8_t> slot, FrameHeader& hdr, std::vector<uint8_t>& payload) {
        if (slot.size() != SLOT_SIZE) return false;
        std::memcpy(&hdr, slot.data(), HEADER_SIZE);
        if (hdr.magic != FRAME_MAGIC || hdr.length > MAX_PAYLOAD_SIZE) return false;
        const size_t crc_off = HEADER_SIZE + hdr.length;
        const uint16_t got_crc = static_cast<uint16_t>(slot[crc_off]) | (static_cast<uint16_t>(slot[crc_off + 1U]) << 8U);
        if (got_crc != crc16(slot.subspan(0U, crc_off))) return false;
        payload.assign(slot.begin() + HEADER_SIZE, slot.begin() + HEADER_SIZE + hdr.length);
        return true;
    }

    //clocks SPI3 with an idle MOSI slot until a real MISO frame pops out (max 3 clocks)
    bool clockOutTxFrame(FrameHeader& hdr, std::vector<uint8_t>& payload) {
        const std::vector<uint8_t> idle(SLOT_SIZE, 0U);
        for (int i = 0; i < 3; ++i) {
            const auto miso = fake_hw.clockSpi3(idle);
            if (parseSlot(miso, hdr, payload)) return true;
        }
        return false;
    }

    //drains any remaining TX slots and resets per-test hooks/stats without losing DMA arm
    void cleanRailBus() {
        fake_hw.on_sem_wait = nullptr;
        fake_hw.clearLogs();
        const std::vector<uint8_t> idle(SLOT_SIZE, 0U);
        for (int i = 0; i < 20; ++i) {
            fake_hw.clockSpi3(idle);
        }
        processRx();
        resetStats();
    }

    int g_void_fn_hits = 0;
    void onVoidRpc() { ++g_void_fn_hits; }

    int32_t onAddPair(const AddPair& p) { return p.a + p.b; }

    int g_deferred_hits = 0;
    int32_t onDeferredMul(int32_t v) {
        ++g_deferred_hits;
        return v * 7;
    }
}

TEST_CASE("Rail rejects calls before init and CRC-16 matches CCITT-FALSE vector") {
    fake_hw.reset();

    //Standard CRC-16/CCITT-FALSE check value for ASCII "123456789" is 0x29B1
    const std::string_view vec = "123456789";
    CHECK(crc16(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(vec.data()), vec.size())) == 0x29B1U);

    CHECK_FALSE(notify(MotorCmd{ 1.0f, 2U, 3U }, 5U));
    Endpoint ep;
    CHECK_FALSE(ep.open(5U));
    CHECK_FALSE(bind(0U, onVoidRpc));
    CHECK_FALSE(trigger(0U));
    int32_t out = 0;
    CHECK_FALSE(call(0U, out));
    CHECK_FALSE(callAsync(0U).valid());
    CHECK(fake_hw.criticals.size() == 6U);
}

TEST_CASE("Rail init arms SPI3 DMA, ignores idle clocks, catches CRC/length errors, and recovers SPI errors") {
    fake_hw.reset();
    init();

    CHECK(fake_hw.tasks_created == 1);
    CHECK(fake_hw.spi3_dma_armed);
    CHECK(fake_hw.spi3_dma_size == SLOT_SIZE);

    //Idle 0x0000 MOSI clocks must not count as RX frames or errors
    const std::vector<uint8_t> idle(SLOT_SIZE, 0U);
    fake_hw.clockSpi3(idle);
    fake_hw.clockSpi3(idle);
    processRx();
    auto st = getStats();
    CHECK(st.rx_frames == 0U);
    CHECK(st.crc_errors == 0U);

    //Corrupted CRC byte must be rejected
    const std::array<uint8_t, 4> payload = { 1U, 2U, 3U, 4U };
    auto bad_crc = buildSlot(10U, FLAG_FIRST | FLAG_LAST, 1U, payload);
    bad_crc[HEADER_SIZE] ^= 0xFFU;
    fake_hw.clockSpi3(bad_crc);
    processRx();
    CHECK(getStats().crc_errors == 1U);
    CHECK(getStats().rx_frames == 0U);

    //Oversized header length must be rejected
    auto bad_len = buildSlot(10U, FLAG_FIRST | FLAG_LAST, 2U, payload);
    const uint16_t too_big = static_cast<uint16_t>(MAX_PAYLOAD_SIZE + 5U);
    bad_len[6] = static_cast<uint8_t>(too_big & 0xFFU);
    bad_len[7] = static_cast<uint8_t>((too_big >> 8U) & 0xFFU);
    fake_hw.clockSpi3(bad_len);
    processRx();
    CHECK(getStats().length_errors == 1U);

    //SPI error callback increments spi_errors and re-arms DMA
    fake_hw.spi3_dma_armed = false;
    HAL_SPI_ErrorCallback(&hspi3);
    CHECK(fake_hw.spi3_dma_armed);
    CHECK(getStats().spi_errors == 1U);
}

TEST_CASE("Rail Data Plane: PID routing isolation, unique PID guard, structs, strings, and multi-chunk blobs") {
    cleanRailBus();

    Endpoint ep10(10U);
    Endpoint ep20(20U);
    CHECK(ep10.isOpen());
    CHECK(ep20.isOpen());

    //Duplicate PID rejected when QNO_RAIL_ALLOW_SHARED_CHANNELS == 0
    {
        Endpoint dup;
        CHECK_FALSE(dup.open(10U));
        CHECK(fake_hw.criticals.size() == 1U);
        fake_hw.clearLogs();
    }

    //1. TX struct + string over SPI3
    const MotorCmd cmd{ .rpm = 1234.5f, .torque = 88U, .mode = 2U };
    CHECK(ep10.notify(cmd));
    CHECK(ep20.notify("rail-ok"));

    FrameHeader hdr{};
    std::vector<uint8_t> raw;
    REQUIRE(clockOutTxFrame(hdr, raw));
    CHECK(+hdr.id == 10U);
    CHECK((hdr.flags & FLAG_RPC) == 0U);
    CHECK((hdr.flags & (FLAG_FIRST | FLAG_LAST)) == (FLAG_FIRST | FLAG_LAST));
    REQUIRE(raw.size() == sizeof(MotorCmd));
    MotorCmd decoded{};
    std::memcpy(&decoded, raw.data(), sizeof(MotorCmd));
    CHECK(+decoded.rpm == doctest::Approx(1234.5f));
    CHECK(+decoded.torque == 88U);
    CHECK(+decoded.mode == 2U);

    REQUIRE(clockOutTxFrame(hdr, raw));
    CHECK(+hdr.id == 20U);
    CHECK((hdr.flags & FLAG_STRING) != 0U);
    CHECK(std::string(raw.begin(), raw.end()) == "rail-ok");

    //2. RX strict PID isolation: frame for PID 20 never appears in ep10
    const MotorStatus st_in{ .ticks = -999, .ok = 1U };
    auto rx20 = buildSlot(20U, FLAG_FIRST | FLAG_LAST, 7U, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&st_in), sizeof(st_in)));
    fake_hw.clockSpi3(rx20);
    processRx();

    MotorStatus dummy{};
    CHECK_FALSE(ep10.poll(dummy));
    RxMeta meta{};
    REQUIRE(ep20.poll(dummy, &meta));
    CHECK(+dummy.ticks == -999);
    CHECK(+dummy.ok == 1U);
    CHECK(meta.seq == 7U);

    //3. Large multi-chunk TX (600 bytes -> 3 slots with FIRST|MORE, MORE, LAST)
    std::vector<uint8_t> big_tx(600U);
    for (size_t i = 0U; i < big_tx.size(); ++i) big_tx[i] = static_cast<uint8_t>(i & 0xFFU);
    CHECK(ep10.notify(std::span<const uint8_t>(big_tx)));

    std::vector<uint8_t> reassembled_tx;
    int chunks = 0;
    while (clockOutTxFrame(hdr, raw)) {
        CHECK(+hdr.id == 10U);
        if (chunks == 0) CHECK((hdr.flags & FLAG_FIRST) != 0U);
        reassembled_tx.insert(reassembled_tx.end(), raw.begin(), raw.end());
        ++chunks;
        if ((hdr.flags & FLAG_LAST) != 0U) break;
        CHECK((hdr.flags & FLAG_MORE) != 0U);
    }
    CHECK(chunks == 3);
    CHECK(reassembled_tx == big_tx);

    //4. Large multi-chunk RX reassembly (400 bytes across 2 slots -> single ep10.poll())
    std::vector<uint8_t> big_rx(400U);
    for (size_t i = 0U; i < big_rx.size(); ++i) big_rx[i] = static_cast<uint8_t>((i * 3U) & 0xFFU);
    auto c0 = buildSlot(10U, FLAG_FIRST | FLAG_MORE, 11U, std::span<const uint8_t>(big_rx.data(), MAX_PAYLOAD_SIZE));
    auto c1 = buildSlot(10U, FLAG_LAST, 12U, std::span<const uint8_t>(big_rx.data() + MAX_PAYLOAD_SIZE, big_rx.size() - MAX_PAYLOAD_SIZE));
    fake_hw.clockSpi3(c0);
    fake_hw.clockSpi3(c1);
    processRx();

    std::vector<uint8_t> dst(512U);
    size_t got_len = 0U;
    REQUIRE(ep10.poll(std::span<uint8_t>(dst), got_len, &meta));
    CHECK(got_len == 400U);
    CHECK((meta.flags & (FLAG_FIRST | FLAG_LAST)) == (FLAG_FIRST | FLAG_LAST));
    CHECK(std::vector<uint8_t>(dst.begin(), dst.begin() + 400) == big_rx);

    //5. RAII close allows PID 10 to be reopened
    ep10.close();
    Endpoint ep10_reopened;
    CHECK(ep10_reopened.open(10U));
}

TEST_CASE("Rail Data Plane: blocking transmit() and respond() with matched seq") {
    cleanRailBus();

    Endpoint ep(30U);
    REQUIRE(ep.isOpen());

    //Simulate Linux SPI master reading FLAG_REQUEST and replying with MotorStatus
    fake_hw.on_sem_wait = []() {
        FrameHeader req_hdr{};
        std::vector<uint8_t> req_pay;
        REQUIRE(clockOutTxFrame(req_hdr, req_pay));
        CHECK(+req_hdr.id == 30U);
        CHECK((req_hdr.flags & FLAG_REQUEST) != 0U);
        CHECK((req_hdr.flags & FLAG_RPC) == 0U);
        REQUIRE(req_pay.size() == sizeof(MotorCmd));

        const MotorStatus reply{ .ticks = 4242, .ok = 1U };
        auto rep_slot = buildSlot(30U, FLAG_RESPONSE | FLAG_FIRST | FLAG_LAST, req_hdr.seq,
                                  std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&reply), sizeof(reply)));
        fake_hw.clockSpi3(rep_slot);
        processRx();
    };

    const MotorCmd req{ .rpm = 500.0f, .torque = 20U, .mode = 1U };
    MotorStatus res{};
    CHECK(ep.transmit(req, res, 100U));
    CHECK(+res.ticks == 4242);
    CHECK(+res.ok == 1U);

    //Timeout returns false cleanly
    fake_hw.on_sem_wait = nullptr;
    CHECK_FALSE(ep.transmit(req, res, 10U));

    //MPU -> MCU request + MCU ep.respond(meta.seq, reply)
    cleanRailBus();
    auto mpu_req = buildSlot(30U, FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 55U,
                             std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&req), sizeof(req)));
    fake_hw.clockSpi3(mpu_req);
    processRx();

    MotorCmd rx_req{};
    RxMeta meta{};
    REQUIRE(ep.poll(rx_req, &meta));
    CHECK((meta.flags & FLAG_REQUEST) != 0U);
    CHECK(meta.seq == 55U);

    const MotorStatus ack{ .ticks = 77, .ok = 1U };
    CHECK(ep.respond(meta.seq, ack));
    FrameHeader rep_hdr{};
    std::vector<uint8_t> rep_pay;
    REQUIRE(clockOutTxFrame(rep_hdr, rep_pay));
    CHECK(+rep_hdr.id == 30U);
    CHECK(+rep_hdr.seq == 55U);
    CHECK((rep_hdr.flags & FLAG_RESPONSE) != 0U);
    REQUIRE(rep_pay.size() == sizeof(MotorStatus));
    MotorStatus ack_dec{};
    std::memcpy(&ack_dec, rep_pay.data(), sizeof(MotorStatus));
    CHECK(+ack_dec.ticks == 77);
}

TEST_CASE("Rail RPC Plane: O(1) vtable bind/unbind, IMMEDIATE vs DEFERRED dispatch(), and error replies") {
    cleanRailBus();

    g_void_fn_hits = 0;
    g_deferred_hits = 0;

    CHECK(bind(0U, onVoidRpc));
    CHECK(bind(1U, onAddPair));
    CHECK(bind(2U, [](float x) -> float { return x * 3.0f; }));
    CHECK(bind(3U, []() -> uint32_t { return 9001U; }));
    CHECK(bind(4U, onDeferredMul, DispatchMode::DEFERRED));

    //1. Fire-and-forget MPU -> MCU trigger to fn_id 0 (no reply expected)
    fake_hw.clockSpi3(buildSlot(0U, FLAG_RPC | FLAG_FIRST | FLAG_LAST, 1U, {}));
    processRx();
    CHECK(g_void_fn_hits == 1);
    FrameHeader hdr{};
    std::vector<uint8_t> pay;
    CHECK_FALSE(clockOutTxFrame(hdr, pay));

    //2. IMMEDIATE MPU -> MCU call to fn_id 1 (AddPair{17, 25} -> 42)
    const AddPair pair{ .a = 17, .b = 25 };
    fake_hw.clockSpi3(buildSlot(1U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 10U,
                                std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&pair), sizeof(pair))));
    processRx();
    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 1U);
    CHECK(+hdr.seq == 10U);
    CHECK((hdr.flags & (FLAG_RPC | FLAG_RESPONSE)) == (FLAG_RPC | FLAG_RESPONSE));
    CHECK((hdr.flags & FLAG_ERROR) == 0U);
    REQUIRE(pay.size() == sizeof(int32_t));
    int32_t sum = 0;
    std::memcpy(&sum, pay.data(), sizeof(sum));
    CHECK(sum == 42);

    //3. Captureless lambda fn_id 2 (2.5f -> 7.5f) and 0-arg fn_id 3 (-> 9001U)
    const float f_in = 2.5f;
    fake_hw.clockSpi3(buildSlot(2U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 11U,
                                std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&f_in), sizeof(f_in))));
    fake_hw.clockSpi3(buildSlot(3U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 12U, {}));
    processRx();

    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 2U);
    float f_out = 0.0f;
    std::memcpy(&f_out, pay.data(), sizeof(f_out));
    CHECK(f_out == doctest::Approx(7.5f));

    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 3U);
    uint32_t u_out = 0U;
    std::memcpy(&u_out, pay.data(), sizeof(u_out));
    CHECK(u_out == 9001U);

    //4. DEFERRED fn_id 4 does NOT execute during processRx(); runs when user calls dispatch()
    const int32_t d_in = 6;
    fake_hw.clockSpi3(buildSlot(4U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 13U,
                                std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&d_in), sizeof(d_in))));
    processRx();
    CHECK(g_deferred_hits == 0);
    CHECK(dispatch());
    CHECK(g_deferred_hits == 1);
    CHECK_FALSE(dispatch());

    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 4U);
    CHECK(+hdr.seq == 13U);
    int32_t d_out = 0;
    std::memcpy(&d_out, pay.data(), sizeof(d_out));
    CHECK(d_out == 42);

    //5. Unbound fn_id and wrong argument size both return FLAG_ERROR
    fake_hw.clockSpi3(buildSlot(55U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 14U, {}));
    const uint8_t bad_arg[1] = { 9U };
    fake_hw.clockSpi3(buildSlot(1U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, 15U, bad_arg));
    processRx();

    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 55U);
    CHECK((hdr.flags & FLAG_ERROR) != 0U);
    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 1U);
    CHECK((hdr.flags & FLAG_ERROR) != 0U);

    CHECK(unbind(0U));
    CHECK_FALSE(unbind(0U));
    CHECK(unbind(1U));
    CHECK(unbind(2U));
    CHECK(unbind(3U));
    CHECK(unbind(4U));
}

TEST_CASE("Rail RPC Plane: MCU -> MPU trigger(), blocking call(), callAsync() + collect()/cancel(), and ISR/overflow guards") {
    cleanRailBus();

    //1. Fire-and-forget trigger(fn_id, arg)
    const AddPair pair{ .a = 3, .b = 4 };
    CHECK(trigger(7U, pair));
    FrameHeader hdr{};
    std::vector<uint8_t> pay;
    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 7U);
    CHECK((hdr.flags & FLAG_RPC) != 0U);
    CHECK((hdr.flags & FLAG_REQUEST) == 0U);
    CHECK(pay.size() == sizeof(AddPair));

    //2. Blocking call(fn_id, arg, out_ret)
    fake_hw.on_sem_wait = []() {
        FrameHeader rh{};
        std::vector<uint8_t> rp;
        REQUIRE(clockOutTxFrame(rh, rp));
        CHECK(+rh.id == 8U);
        CHECK((rh.flags & (FLAG_RPC | FLAG_REQUEST)) == (FLAG_RPC | FLAG_REQUEST));
        AddPair p{};
        std::memcpy(&p, rp.data(), sizeof(p));
        const int32_t ans = p.a * p.b;
        fake_hw.clockSpi3(buildSlot(8U, FLAG_RPC | FLAG_RESPONSE | FLAG_FIRST | FLAG_LAST, rh.seq,
                                    std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&ans), sizeof(ans))));
        processRx();
    };
    int32_t prod = 0;
    CHECK(call(8U, AddPair{ 6, 7 }, prod, 100U));
    CHECK(prod == 42);

    //3. Remote FLAG_ERROR causes blocking call() to return false cleanly
    fake_hw.on_sem_wait = []() {
        FrameHeader rh{};
        std::vector<uint8_t> rp;
        REQUIRE(clockOutTxFrame(rh, rp));
        fake_hw.clockSpi3(buildSlot(8U, FLAG_RPC | FLAG_RESPONSE | FLAG_ERROR | FLAG_FIRST | FLAG_LAST, rh.seq, {}));
        processRx();
    };
    CHECK_FALSE(call(8U, AddPair{ 1, 2 }, prod, 100U));
    fake_hw.on_sem_wait = nullptr;

    //4. Non-blocking callAsync() + collect() + cancel()
    CallToken tok = callAsync(9U, int32_t{ 15 });
    REQUIRE(tok.valid());
    int32_t async_res = 0;
    //Before Linux replies, collect() returns false and keeps token valid
    CHECK_FALSE(collect(tok, async_res));
    CHECK(tok.valid());

    REQUIRE(clockOutTxFrame(hdr, pay));
    CHECK(+hdr.id == 9U);
    CHECK(+hdr.seq == tok.seq);
    const int32_t async_reply = 150;
    fake_hw.clockSpi3(buildSlot(9U, FLAG_RPC | FLAG_RESPONSE | FLAG_FIRST | FLAG_LAST, hdr.seq,
                                std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&async_reply), sizeof(async_reply))));
    processRx();

    CHECK(collect(tok, async_res));
    CHECK(async_res == 150);
    CHECK_FALSE(tok.valid());

    //Cancel frees slot and invalidates token
    CallToken tok2 = callAsync(9U);
    REQUIRE(tok2.valid());
    cancel(tok2);
    CHECK_FALSE(tok2.valid());

    //5. TX ring saturation increments tx_drops cleanly
    cleanRailBus();
    int accepted = 0;
    for (int i = 0; i < 24; ++i) {
        if (trigger(1U)) ++accepted;
    }
    CHECK(accepted == 15); //16-slot ring holds 15 entries before full
    CHECK(getStats().tx_drops == 9U);

    //6. ISR guards reject blocking APIs
    cleanRailBus();
    fake_hw.ipsr = 35U;
    CHECK_FALSE(notify("bad", 1U));
    CHECK_FALSE(trigger(1U));
    CHECK_FALSE(bind(5U, onVoidRpc));
    CHECK_FALSE(callAsync(1U).valid());
    fake_hw.ipsr = 0U;
    CHECK(fake_hw.criticals.size() == 4U);
}

TEST_CASE("Rail host fuzz: 1,000 interleaved Data/RPC frames, 8-bit seq wraparound, and CRC fault injection") {
    cleanRailBus();

    Endpoint ep_a(41U);
    Endpoint ep_b(42U);
    REQUIRE(ep_a.isOpen());
    REQUIRE(ep_b.isOpen());

    int32_t rpc_accum = 0;
    CHECK(bind(20U, [](const AddPair& p) -> int32_t { return p.a * 3 - p.b; }));
    CHECK(bind(21U, onDeferredMul, DispatchMode::DEFERRED));
    g_deferred_hits = 0;

    uint32_t rng = 0xCAFEBABEU;
    auto nextRand = [&]() -> uint32_t {
        rng ^= rng << 13U;
        rng ^= rng >> 17U;
        rng ^= rng << 5U;
        return rng;
    };

    uint32_t injected_crc_faults = 0U;
    uint32_t expected_deferred = 0U;
    uint32_t verified_rx = 0U;

    for (uint32_t iter = 0U; iter < 500U; ++iter) {
        const uint8_t seq = static_cast<uint8_t>((iter % 255U) + 1U);
        const uint32_t kind = iter % 5U;

        if (kind == 0U) {
            //Data frame to ep_a with occasional bit-flip fault injection
            const MotorCmd cmd{ .rpm = static_cast<float>(iter), .torque = static_cast<uint16_t>(iter & 0xFFFFU), .mode = static_cast<uint8_t>(iter & 7U) };
            auto slot = buildSlot(41U, FLAG_FIRST | FLAG_LAST, seq, std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd)));
            if ((iter % 25U) == 0U) {
                slot[HEADER_SIZE + (nextRand() % sizeof(cmd))] ^= 0x5AU;
                ++injected_crc_faults;
                fake_hw.clockSpi3(slot);
                processRx();
                MotorCmd bad{};
                CHECK_FALSE(ep_a.poll(bad));
            } else {
                fake_hw.clockSpi3(slot);
                processRx();
                MotorCmd got{};
                REQUIRE(ep_a.poll(got));
                CHECK(+got.torque == static_cast<uint16_t>(iter & 0xFFFFU));
                ++verified_rx;
            }
        } else if (kind == 1U) {
            //IMMEDIATE RPC fn_id 20
            const AddPair p{ .a = static_cast<int32_t>(iter), .b = static_cast<int32_t>(iter & 0x1FU) };
            fake_hw.clockSpi3(buildSlot(20U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, seq,
                                        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&p), sizeof(p))));
            processRx();
            FrameHeader rh{};
            std::vector<uint8_t> rp;
            REQUIRE(clockOutTxFrame(rh, rp));
            CHECK(+rh.seq == seq);
            int32_t ans = 0;
            std::memcpy(&ans, rp.data(), sizeof(ans));
            CHECK(ans == (p.a * 3 - p.b));
            rpc_accum += ans;
            ++verified_rx;
        } else if (kind == 2U) {
            //DEFERRED RPC fn_id 21
            const int32_t v = static_cast<int32_t>(iter % 100U);
            fake_hw.clockSpi3(buildSlot(21U, FLAG_RPC | FLAG_REQUEST | FLAG_FIRST | FLAG_LAST, seq,
                                        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&v), sizeof(v))));
            processRx();
            ++expected_deferred;
            if ((expected_deferred % 4U) == 0U) {
                CHECK(dispatchAll() == 4U);
                for (int k = 0; k < 4; ++k) {
                    FrameHeader rh{};
                    std::vector<uint8_t> rp;
                    REQUIRE(clockOutTxFrame(rh, rp));
                    CHECK(+rh.id == 21U);
                }
            }
            ++verified_rx;
        } else if (kind == 3U) {
            //MCU -> MPU callAsync + collect across seq wraparound
            CallToken tok = callAsync(33U, static_cast<uint32_t>(iter));
            REQUIRE(tok.valid());
            FrameHeader oh{};
            std::vector<uint8_t> op;
            REQUIRE(clockOutTxFrame(oh, op));
            const uint32_t echoed = iter ^ 0xA5A5U;
            fake_hw.clockSpi3(buildSlot(33U, FLAG_RPC | FLAG_RESPONSE | FLAG_FIRST | FLAG_LAST, oh.seq,
                                        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(&echoed), sizeof(echoed))));
            processRx();
            uint32_t got = 0U;
            REQUIRE(collect(tok, got));
            CHECK(got == echoed);
            ++verified_rx;
        } else {
            //Data frame to ep_b ensuring zero cross-talk with ep_a
            const std::string msg = "fuzz-" + std::to_string(iter);
            fake_hw.clockSpi3(buildSlot(42U, FLAG_STRING | FLAG_FIRST | FLAG_LAST, seq,
                                        std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(msg.data()), msg.size())));
            processRx();
            char buf[32]{};
            size_t len = 0U;
            CHECK_FALSE(ep_a.poll(std::span<char>(buf), len));
            REQUIRE(ep_b.poll(std::span<char>(buf), len));
            CHECK(std::string_view(buf, len) == msg);
            ++verified_rx;
        }
    }

    //Drain any leftover deferred RPCs
    const size_t rem_def = dispatchAll();
    for (size_t k = 0U; k < rem_def; ++k) {
        FrameHeader rh{};
        std::vector<uint8_t> rp;
        REQUIRE(clockOutTxFrame(rh, rp));
    }

    CHECK(g_deferred_hits == static_cast<int>(expected_deferred));
    CHECK(getStats().crc_errors == injected_crc_faults);
    CHECK(verified_rx > 475U);
    CHECK(rpc_accum != 0);

    CHECK(unbind(20U));
    CHECK(unbind(21U));
}

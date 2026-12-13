#include "doctest.h"
#include "fake_state.hpp"
#include "qno_bridge.hpp"
#include "usart.h"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

using namespace QNO;

namespace {
    // Helper: build a MessagePack-RPC Request [0, msgid, method, [args...]]
    template <typename... TArgs>
    std::vector<uint8_t> makeRpcRequest(uint32_t msgid, std::string_view method, const TArgs&... args) {
        std::array<uint8_t, 256> buf{};
        MsgPack::Writer w(buf);
        CHECK(w.writeArrayHeader(4U));
        CHECK(w.writeUint(0U));
        CHECK(w.writeUint(msgid));
        CHECK(w.writeString(method));
        CHECK(w.writeArrayHeader(static_cast<uint32_t>(sizeof...(TArgs))));
        if constexpr (sizeof...(TArgs) > 0) {
            CHECK((w.write(args) && ...));
        }
        REQUIRE(w.ok());
        return std::vector<uint8_t>(w.written().begin(), w.written().end());
    }

    // Helper: build a MessagePack-RPC Notification [2, method, [args...]]
    template <typename... TArgs>
    std::vector<uint8_t> makeRpcNotification(std::string_view method, const TArgs&... args) {
        std::array<uint8_t, 256> buf{};
        MsgPack::Writer w(buf);
        CHECK(w.writeArrayHeader(3U));
        CHECK(w.writeUint(2U));
        CHECK(w.writeString(method));
        CHECK(w.writeArrayHeader(static_cast<uint32_t>(sizeof...(TArgs))));
        if constexpr (sizeof...(TArgs) > 0) {
            CHECK((w.write(args) && ...));
        }
        REQUIRE(w.ok());
        return std::vector<uint8_t>(w.written().begin(), w.written().end());
    }

    // Helper: build a MessagePack-RPC Response [1, msgid, nil, result]
    template <typename TRes>
    std::vector<uint8_t> makeRpcOkResponse(uint32_t msgid, const TRes& res) {
        std::array<uint8_t, 256> buf{};
        MsgPack::Writer w(buf);
        CHECK(w.writeArrayHeader(4U));
        CHECK(w.writeUint(1U));
        CHECK(w.writeUint(msgid));
        CHECK(w.writeNil());
        CHECK(w.write(res));
        REQUIRE(w.ok());
        return std::vector<uint8_t>(w.written().begin(), w.written().end());
    }

    std::vector<uint8_t> makeRpcErrorResponse(uint32_t msgid, std::string_view err) {
        std::array<uint8_t, 256> buf{};
        MsgPack::Writer w(buf);
        CHECK(w.writeArrayHeader(4U));
        CHECK(w.writeUint(1U));
        CHECK(w.writeUint(msgid));
        CHECK(w.writeString(err));
        CHECK(w.writeNil());
        REQUIRE(w.ok());
        return std::vector<uint8_t>(w.written().begin(), w.written().end());
    }

    // Helper: simulate arduino-router auto-ACKing "$/reset", "$/register", "$/unregister"
    void installRouterAckResponder() {
        fake_hw.on_lpuart_tx = [](std::span<const uint8_t> tx) {
            MsgPack::Reader r(tx);
            uint32_t n = 0;
            uint64_t type = 0, msgid = 0;
            std::string_view method{};
            if (r.readArrayHeader(n) && n == 4U && r.readUint(type) && type == 0U &&
                r.readUint(msgid) && r.readString(method)) {
                if (method == "$/reset" || method == "$/register" || method == "$/unregister") {
                    const auto resp = makeRpcOkResponse(static_cast<uint32_t>(msgid), true);
                    fake_hw.feedLpuartRx(resp);
                    Bridge::poll();
                }
            }
        };
    }

    void clearBridgeLogsAndTx() {
        fake_hw.clearLogs();
        fake_hw.lpuart_tx_frames.clear();
        fake_hw.on_lpuart_tx = nullptr;
        fake_hw.lpuart_tx_status = HAL_OK;
    }

    int addNumbers(int a, int b) {
        return a + b;
    }

    int g_notify_hits = 0;
    int g_last_notify_val = 0;
    void onNotifyEvent(int v) {
        ++g_notify_hits;
        g_last_notify_val = v;
    }
}

TEST_CASE("Bridge rejects calls before init") {
    fake_hw.reset();
    CHECK_FALSE(Bridge::isReady());

    CHECK_FALSE(Bridge::provide("add", addNumbers));
    CHECK_FALSE(Bridge::unprovide("add"));
    int out = 0;
    CHECK_FALSE(Bridge::call("ping", out));
    CHECK_FALSE(Bridge::notify("hello", 1));
    CHECK(fake_hw.criticals.size() == 4U);
}

TEST_CASE("Bridge init spawns RX task, arms LPUART1 RX, and syncs with router via $/reset") {
    fake_hw.reset();
    installRouterAckResponder();

    Bridge::init();

    CHECK(fake_hw.tasks_created == 1);
    CHECK(fake_hw.lpuart_rx_armed);
    CHECK(Bridge::isReady());
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);

    // Verify exact $/reset request frame: [0, 1, "$/reset", []]
    MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
    uint32_t n = 0, arg_n = 99;
    uint64_t type = 99, msgid = 0;
    std::string_view method{};
    CHECK(r.readArrayHeader(n));
    CHECK(n == 4U);
    CHECK(r.readUint(type));
    CHECK(type == 0U);
    CHECK(r.readUint(msgid));
    CHECK(msgid == 1U);
    CHECK(r.readString(method));
    CHECK(method == "$/reset");
    CHECK(r.readArrayHeader(arg_n));
    CHECK(arg_n == 0U);
}

TEST_CASE("Bridge provide() dispatches free functions and captureless lambdas and replies over LPUART1") {
    clearBridgeLogsAndTx();
    installRouterAckResponder();

    CHECK(Bridge::provide("math/add", addNumbers));
    CHECK(Bridge::provide("math/scale", [](float x, int factor) -> float {
        return x * static_cast<float>(factor);
    }));
    CHECK(Bridge::provide("evt/ping", onNotifyEvent));

    // Confirm $/register frames were sent for all 3 methods
    CHECK(fake_hw.lpuart_tx_frames.size() == 3U);
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;

    // 1. Incoming RPC Request: [0, 42, "math/add", [17, 25]] -> [1, 42, nil, 42]
    fake_hw.feedLpuartRx(makeRpcRequest(42U, "math/add", 17, 25));
    Bridge::poll();

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        int64_t res = 0;
        CHECK(r.readArrayHeader(n));
        CHECK(n == 4U);
        CHECK(r.readUint(type));
        CHECK(type == 1U);
        CHECK(r.readUint(msgid));
        CHECK(msgid == 42U);
        CHECK(r.readNil());
        CHECK(r.readInt(res));
        CHECK(res == 42);
    }

    // 2. Incoming RPC Request to lambda with Python double -> float arg coercion
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.feedLpuartRx(makeRpcRequest(43U, "math/scale", 2.5, 4));
    Bridge::poll();

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        float res = 0.0f;
        CHECK(r.readArrayHeader(n));
        CHECK(n == 4U);
        CHECK(r.readUint(type));
        CHECK(type == 1U);
        CHECK(r.readUint(msgid));
        CHECK(msgid == 43U);
        CHECK(r.readNil());
        CHECK(r.readFloat(res));
        CHECK(res == doctest::Approx(10.0f));
    }

    // 3. Incoming Notification: [2, "evt/ping", [77]] -> invokes handler, sends NO reply
    fake_hw.lpuart_tx_frames.clear();
    g_notify_hits = 0;
    g_last_notify_val = 0;
    fake_hw.feedLpuartRx(makeRpcNotification("evt/ping", 77));
    Bridge::poll();

    CHECK(g_notify_hits == 1);
    CHECK(g_last_notify_val == 77);
    CHECK(fake_hw.lpuart_tx_frames.empty());

    // 4. Unknown method returns error response [1, 44, "method not found", nil]
    fake_hw.feedLpuartRx(makeRpcRequest(44U, "does/not/exist", 1));
    Bridge::poll();

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view err{};
        CHECK(r.readArrayHeader(n));
        CHECK(n == 4U);
        CHECK(r.readUint(type));
        CHECK(type == 1U);
        CHECK(r.readUint(msgid));
        CHECK(msgid == 44U);
        CHECK(r.readString(err));
        CHECK(err == "method not found");
        CHECK(r.readNil());
    }

    // 5. Wrong argument count returns "handler error"
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.feedLpuartRx(makeRpcRequest(45U, "math/add", 1)); // expects 2 args, got 1
    Bridge::poll();

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view err{};
        CHECK(r.readArrayHeader(n));
        CHECK(n == 4U);
        CHECK(r.readUint(type));
        CHECK(type == 1U);
        CHECK(r.readUint(msgid));
        CHECK(msgid == 45U);
        CHECK(r.readString(err));
        CHECK(err == "handler error");
        CHECK(r.readNil());
    }

    // 6. unprovide removes method and sends $/unregister
    installRouterAckResponder();
    fake_hw.lpuart_tx_frames.clear();
    CHECK(Bridge::unprovide("math/add"));
    CHECK_FALSE(Bridge::unprovide("math/add")); // already removed

    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;
    fake_hw.feedLpuartRx(makeRpcRequest(46U, "math/add", 1, 2));
    Bridge::poll();
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view err{};
        CHECK(r.readArrayHeader(n));
        CHECK(r.readUint(type));
        CHECK(r.readUint(msgid));
        CHECK(r.readString(err));
        CHECK(err == "method not found");
    }

    // Cleanup remaining methods
    installRouterAckResponder();
    CHECK(Bridge::unprovide("math/scale"));
    CHECK(Bridge::unprovide("evt/ping"));
}

TEST_CASE("Bridge outbound call(), callVoid(), notify(), error reply, and timeout") {
    clearBridgeLogsAndTx();

    // Simulate Linux MPU handler returning arg0 * 10
    fake_hw.on_lpuart_tx = [](std::span<const uint8_t> tx) {
        MsgPack::Reader r(tx);
        uint32_t n = 0, arg_n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view method{};
        if (!r.readArrayHeader(n) || n != 4U || !r.readUint(type) || type != 0U ||
            !r.readUint(msgid) || !r.readString(method) || !r.readArrayHeader(arg_n)) {
            return;
        }
        if (method == "mpu/mul10" && arg_n == 1U) {
            int64_t val = 0;
            REQUIRE(r.readInt(val));
            fake_hw.feedLpuartRx(makeRpcOkResponse(static_cast<uint32_t>(msgid), val * 10));
            Bridge::poll();
        } else if (method == "mpu/fail") {
            fake_hw.feedLpuartRx(makeRpcErrorResponse(static_cast<uint32_t>(msgid), "boom"));
            Bridge::poll();
        } else if (method == "mpu/void") {
            fake_hw.feedLpuartRx(makeRpcOkResponse(static_cast<uint32_t>(msgid), true));
            Bridge::poll();
        }
    };

    int result = 0;
    CHECK(Bridge::call("mpu/mul10", result, 12));
    CHECK(result == 120);

    CHECK(Bridge::callVoid("mpu/void", "hello", 99));

    // Error response returns false
    int fail_out = -1;
    CHECK_FALSE(Bridge::call("mpu/fail", fail_out));

    // No response -> timeout returns false cleanly without leaking pending slot
    int timeout_out = -1;
    CHECK_FALSE(Bridge::callWithTimeout("mpu/silent", 50U, timeout_out));

    // Outbound notify sends [2, "mpu/log", ["hi", 5]] without waiting for reply
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;
    CHECK(Bridge::notify("mpu/log", "hi", 5));
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0, arg_n = 0;
        uint64_t type = 0;
        std::string_view method{}, s{};
        int64_t num = 0;
        CHECK(r.readArrayHeader(n));
        CHECK(n == 3U);
        CHECK(r.readUint(type));
        CHECK(type == 2U);
        CHECK(r.readString(method));
        CHECK(method == "mpu/log");
        CHECK(r.readArrayHeader(arg_n));
        CHECK(arg_n == 2U);
        CHECK(r.readString(s));
        CHECK(s == "hi");
        CHECK(r.readInt(num));
        CHECK(num == 5);
    }
}

TEST_CASE("Bridge handles byte-by-byte fragmentation, corrupt-byte resync, and UART error recovery") {
    clearBridgeLogsAndTx();
    installRouterAckResponder();
    CHECK(Bridge::provide("frag/echo", [](int v) -> int { return v + 1; }));
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;

    // Prepend 2 invalid 0xC1 bytes before a valid request, then drip 1 byte at a time
    std::vector<uint8_t> stream = { 0xC1U, 0xC1U };
    const auto req = makeRpcRequest(99U, "frag/echo", 500);
    stream.insert(stream.end(), req.begin(), req.end());

    for (uint8_t byte : stream) {
        fake_hw.feedLpuartRx(std::span<const uint8_t>(&byte, 1U));
        Bridge::poll();
    }

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        int64_t res = 0;
        CHECK(r.readArrayHeader(n));
        CHECK(r.readUint(type));
        CHECK(type == 1U);
        CHECK(r.readUint(msgid));
        CHECK(msgid == 99U);
        CHECK(r.readNil());
        CHECK(r.readInt(res));
        CHECK(res == 501);
    }

    // Simulate UART overrun error clearing RX arm -> HAL_UART_ErrorCallback must re-arm it
    fake_hw.lpuart_rx_armed = false;
    HAL_UART_ErrorCallback(&hlpuart1);
    CHECK(fake_hw.lpuart_rx_armed);

    installRouterAckResponder();
    CHECK(Bridge::unprovide("frag/echo"));
}

TEST_CASE("Bridge virtual monitor supports mon/reset, mon/write, mon/read (bin & str), mon/connected, and callback-safe writes") {
    clearBridgeLogsAndTx();

    // 0. monitorReset emits [2, "mon/reset", []]
    Bridge::monitorReset();
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0, arg_n = 99;
        uint64_t type = 99;
        std::string_view method{};
        CHECK(r.readArrayHeader(n));
        CHECK(n == 3U);
        CHECK(r.readUint(type));
        CHECK(type == 2U);
        CHECK(r.readString(method));
        CHECK(method == "mon/reset");
        CHECK(r.readArrayHeader(arg_n));
        CHECK(arg_n == 0U);
    }
    fake_hw.lpuart_tx_frames.clear();

    // 1. monitorWrite chunks payloads > 256 bytes into fire-and-forget mon/write notifications
    const std::string big(300, 'X');
    const size_t written = Bridge::monitorWrite(std::span<const uint8_t>(
        reinterpret_cast<const uint8_t*>(big.data()), big.size()));
    CHECK(written == 300U);
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 2U);

    size_t total_mon_bytes = 0U;
    for (const auto& frame : fake_hw.lpuart_tx_frames) {
        MsgPack::Reader r(frame);
        uint32_t n = 0, arg_n = 0;
        uint64_t type = 99;
        std::string_view method{}, payload{};
        CHECK(r.readArrayHeader(n));
        CHECK(n == 3U);
        CHECK(r.readUint(type));
        CHECK(type == 2U);
        CHECK(r.readString(method));
        CHECK(method == "mon/write");
        CHECK(r.readArrayHeader(arg_n));
        CHECK(arg_n == 1U);
        CHECK(r.readString(payload));
        total_mon_bytes += payload.size();
    }
    CHECK(total_mon_bytes == 300U);

    // 2. monitorWrite called inside a Bridge::provide() callback does not deadlock
    clearBridgeLogsAndTx();
    installRouterAckResponder();
    CHECK(Bridge::provide("mon/cb_test", [](int x) -> int {
        const std::string_view msg = "inside_cb\n";
        Bridge::monitorWrite(std::span<const uint8_t>(
            reinterpret_cast<const uint8_t*>(msg.data()), msg.size()));
        return x * 2;
    }));
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;

    fake_hw.feedLpuartRx(makeRpcRequest(77U, "mon/cb_test", 21));
    Bridge::poll();
    // Expect 2 frames: first the mon/write notification, then the RPC response [1, 77, nil, 42]
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 2U);

    // 3. isMonitorConnected queries mon/connected
    clearBridgeLogsAndTx();
    fake_hw.on_lpuart_tx = [](std::span<const uint8_t> tx) {
        MsgPack::Reader r(tx);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view method{};
        if (r.readArrayHeader(n) && n == 4U && r.readUint(type) && type == 0U &&
            r.readUint(msgid) && r.readString(method) && method == "mon/connected") {
            fake_hw.feedLpuartRx(makeRpcOkResponse(static_cast<uint32_t>(msgid), true));
            Bridge::poll();
        }
    };
    CHECK(Bridge::isMonitorConnected());

    // 4. monitorRead accepts MsgPack bin and buffers leftover bytes across reads
    clearBridgeLogsAndTx();
    int mon_read_calls = 0;
    fake_hw.on_lpuart_tx = [&mon_read_calls](std::span<const uint8_t> tx) {
        MsgPack::Reader r(tx);
        uint32_t n = 0;
        uint64_t type = 0, msgid = 0;
        std::string_view method{};
        if (r.readArrayHeader(n) && n == 4U && r.readUint(type) && type == 0U &&
            r.readUint(msgid) && r.readString(method) && method == "mon/read") {
            ++mon_read_calls;
            if (mon_read_calls == 1) {
                const std::array<uint8_t, 5> bytes = { 'h', 'e', 'l', 'l', 'o' };
                fake_hw.feedLpuartRx(makeRpcOkResponse(static_cast<uint32_t>(msgid),
                                                       std::span<const uint8_t>(bytes)));
            } else {
                fake_hw.feedLpuartRx(makeRpcOkResponse(static_cast<uint32_t>(msgid),
                                                       std::string_view("OK")));
            }
            Bridge::poll();
        }
    };

    std::array<uint8_t, 2> small_buf{};
    CHECK(Bridge::monitorRead(small_buf) == 2U);
    CHECK(small_buf[0] == 'h');
    CHECK(small_buf[1] == 'e');
    CHECK(mon_read_calls == 1);

    // Next read drains leftover "llo" from local buffer without issuing another RPC
    std::array<uint8_t, 8> rest_buf{};
    CHECK(Bridge::monitorRead(rest_buf) == 3U);
    CHECK(rest_buf[0] == 'l');
    CHECK(rest_buf[1] == 'l');
    CHECK(rest_buf[2] == 'o');
    CHECK(mon_read_calls == 1);

    // Subsequent read issues a 2nd mon/read and accepts MsgPack str ("OK")
    CHECK(Bridge::monitorRead(rest_buf) == 2U);
    CHECK(rest_buf[0] == 'O');
    CHECK(rest_buf[1] == 'K');
    CHECK(mon_read_calls == 2);

    installRouterAckResponder();
    CHECK(Bridge::unprovide("mon/cb_test"));
}

TEST_CASE("Bridge handles glued multi-frame RX bursts, multi-type signatures, and RawHandler") {
    clearBridgeLogsAndTx();
    installRouterAckResponder();

    CHECK(Bridge::provide("t/zero", []() -> int { return 777; }));
    CHECK(Bridge::provide("t/multi", [](int64_t a, uint32_t b, float c, bool flag) -> double {
        return flag ? (static_cast<double>(a) + static_cast<double>(b) * static_cast<double>(c)) : -1.0;
    }));
    CHECK(Bridge::provide("t/str_len", [](std::string_view s) -> uint32_t {
        return static_cast<uint32_t>(s.size());
    }));
    CHECK(Bridge::provideRaw("t/raw_pair", [](MsgPack::Reader& args, MsgPack::Writer& res, void* ctx) -> bool {
        uint32_t n = 0;
        int64_t v = 0;
        if (!args.readArrayHeader(n) || n != 1U || !args.readInt(v)) return false;
        const int bias = *static_cast<int*>(ctx);
        return res.writeArrayHeader(2U) && res.writeInt(v + bias) && res.writeBool(v > 0);
    }, []() -> void* { static int bias = 10; return &bias; }()));

    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;

    // Concatenate 4 requests into one single UART burst
    std::vector<uint8_t> burst;
    auto append = [&](const std::vector<uint8_t>& v) { burst.insert(burst.end(), v.begin(), v.end()); };
    append(makeRpcRequest(100U, "t/zero"));
    append(makeRpcRequest(101U, "t/multi", -10, 4U, 2.5, true));
    append(makeRpcRequest(102U, "t/str_len", "QNO-OS"));
    append(makeRpcRequest(103U, "t/raw_pair", 5));

    fake_hw.feedLpuartRx(burst);
    Bridge::poll();

    REQUIRE(fake_hw.lpuart_tx_frames.size() == 4U);

    // Reply 0: 777
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0; uint64_t t = 0, id = 0; int64_t out = 0;
        CHECK(r.readArrayHeader(n)); CHECK(r.readUint(t)); CHECK(t == 1U);
        CHECK(r.readUint(id)); CHECK(id == 100U); CHECK(r.readNil());
        CHECK(r.readInt(out)); CHECK(out == 777);
    }
    // Reply 1: -10 + 4 * 2.5 = 0.0
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[1]);
        uint32_t n = 0; uint64_t t = 0, id = 0; double out = 99.0;
        CHECK(r.readArrayHeader(n)); CHECK(r.readUint(t)); CHECK(r.readUint(id)); CHECK(id == 101U);
        CHECK(r.readNil()); CHECK(r.readDouble(out)); CHECK(out == doctest::Approx(0.0));
    }
    // Reply 2: 6
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[2]);
        uint32_t n = 0; uint64_t t = 0, id = 0; uint64_t out = 0;
        CHECK(r.readArrayHeader(n)); CHECK(r.readUint(t)); CHECK(r.readUint(id)); CHECK(id == 102U);
        CHECK(r.readNil()); CHECK(r.readUint(out)); CHECK(out == 6U);
    }
    // Reply 3: [15, true]
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[3]);
        uint32_t n = 0, rn = 0; uint64_t t = 0, id = 0; int64_t v0 = 0; bool v1 = false;
        CHECK(r.readArrayHeader(n)); CHECK(r.readUint(t)); CHECK(r.readUint(id)); CHECK(id == 103U);
        CHECK(r.readNil()); CHECK(r.readArrayHeader(rn)); CHECK(rn == 2U);
        CHECK(r.readInt(v0)); CHECK(v0 == 15); CHECK(r.readBool(v1)); CHECK(v1 == true);
    }

    installRouterAckResponder();
    CHECK(Bridge::unprovide("t/zero"));
    CHECK(Bridge::unprovide("t/multi"));
    CHECK(Bridge::unprovide("t/str_len"));
    CHECK(Bridge::unprovide("t/raw_pair"));
}

TEST_CASE("Bridge registry saturation, in-place overwrite, TX error handling, and ISR guards") {
    clearBridgeLogsAndTx();
    installRouterAckResponder();

    // Fill all 32 method slots
    std::vector<std::string> names;
    for (int i = 0; i < 32; ++i) {
        names.push_back("slot/m" + std::to_string(i));
        CHECK(Bridge::provide(names.back(), [](int v) -> int { return v; }));
    }

    // 33rd unique method fails with CRITICAL
    fake_hw.clearLogs();
    CHECK_FALSE(Bridge::provide("slot/overflow", [](int v) -> int { return v; }));
    CHECK(fake_hw.criticals.size() == 1U);

    // Overwriting an existing method in-place still succeeds when table is full
    CHECK(Bridge::provide("slot/m0", [](int v) -> int { return v + 100; }));

    // Verify overwritten handler is active
    fake_hw.lpuart_tx_frames.clear();
    fake_hw.on_lpuart_tx = nullptr;
    fake_hw.feedLpuartRx(makeRpcRequest(200U, "slot/m0", 5));
    Bridge::poll();
    REQUIRE(fake_hw.lpuart_tx_frames.size() == 1U);
    {
        MsgPack::Reader r(fake_hw.lpuart_tx_frames[0]);
        uint32_t n = 0; uint64_t t = 0, id = 0; int64_t out = 0;
        CHECK(r.readArrayHeader(n)); CHECK(r.readUint(t)); CHECK(r.readUint(id));
        CHECK(r.readNil()); CHECK(r.readInt(out)); CHECK(out == 105);
    }

    // Freeing one slot allows a new registration
    installRouterAckResponder();
    CHECK(Bridge::unprovide("slot/m31"));
    CHECK(Bridge::provide("slot/reclaimed", [](int v) -> int { return v; }));
    CHECK(Bridge::unprovide("slot/reclaimed"));
    for (int i = 0; i < 31; ++i) {
        CHECK(Bridge::unprovide(names[static_cast<size_t>(i)]));
    }

    // TX failure cleanly returns false / 0 without leaking pending call slots
    clearBridgeLogsAndTx();
    fake_hw.lpuart_tx_status = HAL_ERROR;
    int out = 0;
    CHECK_FALSE(Bridge::call("mpu/tx_fail", out));
    CHECK_FALSE(Bridge::notify("mpu/tx_fail", 1));
    const std::array<uint8_t, 3> msg = { 'a', 'b', 'c' };
    CHECK(Bridge::monitorWrite(msg) == 0U);
    fake_hw.lpuart_tx_status = HAL_OK;

    // ISR-context guard rejects blocking Bridge APIs cleanly
    fake_hw.clearLogs();
    fake_hw.ipsr = 16U;
    CHECK_FALSE(Bridge::provide("isr/bad", [](int v) -> int { return v; }));
    CHECK_FALSE(Bridge::unprovide("isr/bad"));
    CHECK_FALSE(Bridge::call("isr/bad", out));
    CHECK_FALSE(Bridge::notify("isr/bad", 1));
    CHECK(Bridge::monitorWrite(msg) == 0U);
    std::array<uint8_t, 4> rbuf{};
    CHECK(Bridge::monitorRead(rbuf) == 0U);
    CHECK_FALSE(Bridge::isMonitorConnected());
    fake_hw.ipsr = 0U;
    CHECK(fake_hw.criticals.size() == 4U);
}

#include "doctest.h"
#include "qno_msgpack.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace QNO::MsgPack;

TEST_CASE("MsgPack encodes and decodes nil and booleans") {
    std::array<uint8_t, 16> buf{};
    Writer w(buf);
    CHECK(w.writeNil());
    CHECK(w.writeBool(true));
    CHECK(w.writeBool(false));
    REQUIRE(w.ok());
    CHECK(w.size() == 3U);
    CHECK(buf[0] == 0xC0U);
    CHECK(buf[1] == 0xC3U);
    CHECK(buf[2] == 0xC2U);

    Reader r(w.written());
    CHECK(r.isNil());
    CHECK(r.readNil());

    bool b1 = false, b2 = true;
    CHECK(r.readBool(b1));
    CHECK(r.readBool(b2));
    CHECK(b1 == true);
    CHECK(b2 == false);
    CHECK(r.remaining() == 0U);
}

TEST_CASE("MsgPack encodes and decodes full integer range") {
    std::array<uint8_t, 256> buf{};
    Writer w(buf);

    const std::vector<int64_t> signed_vals = {
        0, 1, 127,
        -1, -32,
        -33, -128,
        -129, -32768,
        -32769, -2147483648LL,
        std::numeric_limits<int64_t>::min(),
        128, 255, 256, 65535, 65536, 0x7FFFFFFFLL,
        std::numeric_limits<int64_t>::max()
    };

    for (int64_t v : signed_vals) {
        CHECK(w.writeInt(v));
    }
    const uint64_t big_u64 = 0xFEDCBA9876543210ULL;
    CHECK(w.writeUint(big_u64));
    REQUIRE(w.ok());

    Reader r(w.written());
    for (int64_t expected : signed_vals) {
        int64_t got = 0;
        CHECK(r.readInt(got));
        CHECK(got == expected);
    }

    uint64_t got_u64 = 0;
    CHECK(r.readUint(got_u64));
    CHECK(got_u64 == big_u64);
    CHECK(r.remaining() == 0U);

    // Negative value must be rejected by readUint()
    std::array<uint8_t, 8> neg_buf{};
    Writer nw(neg_buf);
    CHECK(nw.writeInt(-5));
    Reader nr(nw.written());
    uint64_t u_out = 99;
    CHECK_FALSE(nr.readUint(u_out));
}

TEST_CASE("MsgPack floats, doubles, and Python float64 -> MCU float32 coercion") {
    std::array<uint8_t, 64> buf{};
    Writer w(buf);
    CHECK(w.writeFloat(3.25f));
    CHECK(w.writeDouble(-1234.56789));
    CHECK(w.writeInt(42));
    CHECK(w.writeDouble(2.5));
    REQUIRE(w.ok());

    Reader r(w.written());
    float f1 = 0.0f;
    double d1 = 0.0;
    double d_from_int = 0.0;
    float f_from_double = 0.0f;

    CHECK(r.readFloat(f1));
    CHECK(f1 == doctest::Approx(3.25f));

    CHECK(r.readDouble(d1));
    CHECK(d1 == doctest::Approx(-1234.56789));

    // Integer values should cleanly coerce when read as double/float
    CHECK(r.readDouble(d_from_int));
    CHECK(d_from_int == doctest::Approx(42.0));

    // Python sends float64 for floats; readFloat() must accept float64
    CHECK(r.readFloat(f_from_double));
    CHECK(f_from_double == doctest::Approx(2.5f));
    CHECK(r.remaining() == 0U);
}

TEST_CASE("MsgPack strings (fixstr, str8, str16) and binary blobs (bin8, bin16)") {
    std::array<uint8_t, 1024> buf{};
    Writer w(buf);

    const std::string short_str = "hello";
    const std::string med_str(40, 'A');
    const std::string long_str(300, 'B');
    const std::array<uint8_t, 4> short_bin = { 0xDE, 0xAD, 0xBE, 0xEF };
    std::vector<uint8_t> long_bin(270);
    for (size_t i = 0; i < long_bin.size(); ++i) {
        long_bin[i] = static_cast<uint8_t>(i & 0xFFU);
    }

    CHECK(w.writeString(short_str));
    CHECK(w.writeString(med_str));
    CHECK(w.writeString(long_str));
    CHECK(w.writeBin(short_bin));
    CHECK(w.writeBin(long_bin));
    REQUIRE(w.ok());

    Reader r(w.written());
    std::string_view sv1{}, sv2{}, sv3{};
    std::span<const uint8_t> b1{}, b2{};

    CHECK(r.readString(sv1));
    CHECK(sv1 == short_str);
    CHECK(r.readString(sv2));
    CHECK(sv2 == med_str);
    CHECK(r.readString(sv3));
    CHECK(sv3 == long_str);

    CHECK(r.readBin(b1));
    REQUIRE(b1.size() == short_bin.size());
    CHECK(b1[0] == 0xDEU);
    CHECK(b1[3] == 0xEFU);

    CHECK(r.readBin(b2));
    REQUIRE(b2.size() == long_bin.size());
    CHECK(b2[0] == 0U);
    CHECK(b2[269] == static_cast<uint8_t>(269U & 0xFFU));
    CHECK(r.remaining() == 0U);
}

TEST_CASE("MsgPack arrays, maps, skipValue, and readRawValue") {
    std::array<uint8_t, 256> buf{};
    Writer w(buf);

    // Outer array: [ "meta", { "k1": [1, 2], "k2": true }, 999 ]
    CHECK(w.writeArrayHeader(3U));
    CHECK(w.writeString("meta"));
    CHECK(w.writeMapHeader(2U));
    CHECK(w.writeString("k1"));
    CHECK(w.writeArrayHeader(2U));
    CHECK(w.writeInt(1));
    CHECK(w.writeInt(2));
    CHECK(w.writeString("k2"));
    CHECK(w.writeBool(true));
    CHECK(w.writeInt(999));
    REQUIRE(w.ok());

    Reader r(w.written());
    uint32_t outer_n = 0;
    CHECK(r.readArrayHeader(outer_n));
    CHECK(outer_n == 3U);

    std::string_view tag{};
    CHECK(r.readString(tag));
    CHECK(tag == "meta");

    // Capture the entire nested map raw, then verify we can parse it standalone
    std::span<const uint8_t> raw_map{};
    CHECK(r.readRawValue(raw_map));
    CHECK(!raw_map.empty());

    int64_t tail = 0;
    CHECK(r.readInt(tail));
    CHECK(tail == 999);
    CHECK(r.remaining() == 0U);

    Reader mr(raw_map);
    uint32_t map_n = 0;
    CHECK(mr.readMapHeader(map_n));
    CHECK(map_n == 2U);
    CHECK(mr.skipValue()); // "k1"
    CHECK(mr.skipValue()); // [1, 2]
    std::string_view k2{};
    bool v2 = false;
    CHECK(mr.readString(k2));
    CHECK(k2 == "k2");
    CHECK(mr.readBool(v2));
    CHECK(v2 == true);
    CHECK(mr.remaining() == 0U);
}

TEST_CASE("MsgPack measureFrame handles incomplete prefixes, complete frames, trailing bytes, and invalid tags") {
    std::array<uint8_t, 128> buf{};
    Writer w(buf);
    // [0, 7, "ping", [1, "ok"]]
    CHECK(w.writeArrayHeader(4U));
    CHECK(w.writeUint(0U));
    CHECK(w.writeUint(7U));
    CHECK(w.writeString("ping"));
    CHECK(w.writeArrayHeader(2U));
    CHECK(w.writeInt(1));
    CHECK(w.writeString("ok"));
    REQUIRE(w.ok());

    const size_t full_len = w.size();
    size_t measured = 0;

    // Empty and every strict prefix must report INCOMPLETE
    CHECK(measureFrame({}, measured) == FrameStatus::INCOMPLETE);
    for (size_t prefix = 1; prefix < full_len; ++prefix) {
        CHECK(measureFrame(std::span<const uint8_t>(buf.data(), prefix), measured) == FrameStatus::INCOMPLETE);
    }

    // Exact frame returns COMPLETE with exact length
    CHECK(measureFrame(w.written(), measured) == FrameStatus::COMPLETE);
    CHECK(measured == full_len);

    // Frame followed by extra bytes returns length of first frame only
    buf[full_len] = 0xC0U;
    CHECK(measureFrame(std::span<const uint8_t>(buf.data(), full_len + 1U), measured) == FrameStatus::COMPLETE);
    CHECK(measured == full_len);

    // Reserved 0xC1 tag is INVALID
    const std::array<uint8_t, 2> bad_tag = { 0xC1U, 0x00U };
    CHECK(measureFrame(bad_tag, measured) == FrameStatus::INVALID);

    // Excessive nesting depth (> 16) returns INVALID instead of blowing the stack
    std::array<uint8_t, 20> deep{};
    deep.fill(0x91U); // fixarray(1) nested 20 times
    CHECK(measureFrame(deep, measured) == FrameStatus::INVALID);
}

TEST_CASE("MsgPack Writer fails cleanly on buffer overflow without writing past end") {
    std::array<uint8_t, 4> tiny{};
    Writer w(tiny);
    CHECK(w.writeString("abc")); // 1 header + 3 chars = 4 bytes -> fits
    CHECK(w.ok());
    CHECK_FALSE(w.writeNil());   // 5th byte -> must fail
    CHECK_FALSE(w.ok());
    CHECK(w.size() == 4U);
}

TEST_CASE("MsgPack boundary lengths, array16, map16, empty containers, and special IEEE floats") {
    std::array<uint8_t, 2048> buf{};
    Writer w(buf);

    // Empty string, empty bin, empty array, empty map
    CHECK(w.writeString(""));
    CHECK(w.writeBin({}));
    CHECK(w.writeArrayHeader(0U));
    CHECK(w.writeMapHeader(0U));

    // Exact str/bin format boundaries: 31 (fixstr), 32 (str8), 255 (str8), 256 (str16)
    const std::string s31(31, 'a');
    const std::string s32(32, 'b');
    const std::string s255(255, 'c');
    const std::string s256(256, 'd');
    CHECK(w.writeString(s31));
    CHECK(w.writeString(s32));
    CHECK(w.writeString(s255));
    CHECK(w.writeString(s256));

    // array16 (16 elements -> switches from fixarray to 0xDC)
    CHECK(w.writeArrayHeader(16U));
    for (int i = 0; i < 16; ++i) {
        CHECK(w.writeInt(i * -3));
    }

    // map16 (16 pairs -> switches from fixmap to 0xDE)
    CHECK(w.writeMapHeader(16U));
    for (uint32_t i = 0; i < 16U; ++i) {
        CHECK(w.writeUint(i));
        CHECK(w.writeBool((i & 1U) != 0U));
    }

    // Special IEEE-754 floats: +Inf, -Inf, NaN
    CHECK(w.writeFloat(std::numeric_limits<float>::infinity()));
    CHECK(w.writeDouble(-std::numeric_limits<double>::infinity()));
    CHECK(w.writeDouble(std::numeric_limits<double>::quiet_NaN()));
    REQUIRE(w.ok());

    Reader r(w.written());
    std::string_view sv{};
    std::span<const uint8_t> bin{};
    uint32_t cnt = 99;

    CHECK(r.readString(sv)); CHECK(sv.empty());
    CHECK(r.readBin(bin));   CHECK(bin.empty());
    CHECK(r.readArrayHeader(cnt)); CHECK(cnt == 0U);
    CHECK(r.readMapHeader(cnt));   CHECK(cnt == 0U);

    CHECK(r.readString(sv)); CHECK(sv == s31);
    CHECK(r.readString(sv)); CHECK(sv == s32);
    CHECK(r.readString(sv)); CHECK(sv == s255);
    CHECK(r.readString(sv)); CHECK(sv == s256);

    CHECK(r.readArrayHeader(cnt)); CHECK(cnt == 16U);
    for (int i = 0; i < 16; ++i) {
        int64_t v = 0;
        CHECK(r.readInt(v));
        CHECK(v == i * -3);
    }

    CHECK(r.readMapHeader(cnt)); CHECK(cnt == 16U);
    for (uint32_t i = 0; i < 16U; ++i) {
        uint64_t k = 999;
        bool v = false;
        CHECK(r.readUint(k)); CHECK(k == i);
        CHECK(r.readBool(v)); CHECK(v == ((i & 1U) != 0U));
    }

    float f_inf = 0.0f;
    double d_ninf = 0.0, d_nan = 0.0;
    CHECK(r.readFloat(f_inf));  CHECK(std::isinf(f_inf)); CHECK(f_inf > 0.0f);
    CHECK(r.readDouble(d_ninf)); CHECK(std::isinf(d_ninf)); CHECK(d_ninf < 0.0);
    CHECK(r.readDouble(d_nan)); CHECK(std::isnan(d_nan));
    CHECK(r.remaining() == 0U);
}

TEST_CASE("MsgPack rejects uint64 > INT64_MAX in readInt and walks concatenated multi-frame streams") {
    // uint64 above INT64_MAX must fail readInt()
    std::array<uint8_t, 16> big_buf{};
    Writer bw(big_buf);
    CHECK(bw.writeUint(0x8000000000000000ULL));
    Reader br(bw.written());
    int64_t s_out = 0;
    CHECK_FALSE(br.readInt(s_out));

    // Concatenate 8 varied frames back-to-back and verify measureFrame splits all 8 cleanly
    std::array<uint8_t, 512> stream{};
    Writer sw(stream);
    std::array<size_t, 8> ends{};
    for (size_t i = 0; i < 8U; ++i) {
        CHECK(sw.writeArrayHeader(3U));
        CHECK(sw.writeUint(2U));
        CHECK(sw.writeString("ev"));
        CHECK(sw.writeUint(i * 1000U));
        ends[i] = sw.size();
    }
    REQUIRE(sw.ok());

    size_t offset = 0U;
    for (size_t i = 0; i < 8U; ++i) {
        size_t flen = 0U;
        const auto rem = sw.written().subspan(offset);
        CHECK(measureFrame(rem, flen) == FrameStatus::COMPLETE);
        CHECK(offset + flen == ends[i]);
        offset += flen;
    }
    CHECK(offset == sw.size());
}

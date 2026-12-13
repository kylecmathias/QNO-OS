#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

//shared wire protocol between STM32 QNO::Rail and Linux qno-raild / libqnorail
namespace qno::rail::proto {
    inline constexpr size_t DEFAULT_SLOT_SIZE = 256U;
    inline constexpr size_t HEADER_SIZE = 8U;
    inline constexpr size_t CRC_SIZE = 2U;
    inline constexpr uint16_t FRAME_MAGIC = 0x524CU; //"RL"
    inline constexpr const char* DEFAULT_SPI_DEV = "/dev/spidev0.0";
    inline constexpr uint32_t DEFAULT_SPI_SPEED_HZ = 12000000U;
    inline constexpr const char* DEFAULT_SOCK_PATH = "/run/qno-rail/rail.sock";

    //frame header flags (must match QNO/Inc/qno_rail.hpp)
    inline constexpr uint8_t FLAG_NONE = 0x00U;
    inline constexpr uint8_t FLAG_MORE = 0x01U;
    inline constexpr uint8_t FLAG_FIRST = 0x02U;
    inline constexpr uint8_t FLAG_LAST = 0x04U;
    inline constexpr uint8_t FLAG_REQUEST = 0x08U;
    inline constexpr uint8_t FLAG_RESPONSE = 0x10U;
    inline constexpr uint8_t FLAG_STRING = 0x20U;
    inline constexpr uint8_t FLAG_RPC = 0x40U;
    inline constexpr uint8_t FLAG_ERROR = 0x80U;

    //8-byte SPI wire header: [FrameHeader][payload][uint16_t crc16][zero pad...]
    struct [[gnu::packed]] FrameHeader {
        uint16_t magic;
        uint16_t id; //endpoint pid or RPC fn_id
        uint8_t flags;
        uint8_t seq;
        uint16_t length;
    };
    static_assert(sizeof(FrameHeader) == HEADER_SIZE, "FrameHeader must be 8 bytes");

    //local Unix-socket control opcodes between libqnorail clients and qno-raild
    enum class IpcOp : uint8_t {
        FRAME = 0x01U, //payload is a raw Rail frame: [FrameHeader][bytes]
        SUB_PID = 0x02U, //subscribe client to data pid
        UNSUB_PID = 0x03U,
        BIND_RPC = 0x04U, //bind client as owner of RPC fn_id
        UNBIND_RPC = 0x05U,
        ACK = 0x06U, //control reply: payload[0] = 1 (ok) or 0 (error)
        GET_STATS = 0x07U
    };

    //header prefixed to every Unix-socket IPC packet
    struct [[gnu::packed]] IpcHeader {
        uint8_t op;
        uint8_t reserved;
        uint16_t id;
        uint32_t length;
    };
    static_assert(sizeof(IpcHeader) == 8U, "IpcHeader must be 8 bytes");

    //CRC-16-CCITT (poly 0x1021, init 0xFFFF) matching STM32 qno_rail.cpp
    inline uint16_t crc16(std::span<const uint8_t> data) {
        static constexpr uint16_t NIBBLE_LUT[16] = {
            0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
            0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU
        };
        uint16_t crc = 0xFFFFU;
        for (uint8_t b : data) {
            crc = static_cast<uint16_t>((crc << 4U) ^ NIBBLE_LUT[((crc >> 12U) ^ (b >> 4U)) & 0x0FU]);
            crc = static_cast<uint16_t>((crc << 4U) ^ NIBBLE_LUT[((crc >> 12U) ^ (b & 0x0FU)) & 0x0FU]);
        }
        return crc;
    }
}

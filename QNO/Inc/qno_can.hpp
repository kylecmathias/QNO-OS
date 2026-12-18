#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace QNO::CAN {
    inline constexpr uint32_t DEFAULT_TIMEOUT_MS = 100U;
    inline constexpr size_t RX_RING_SIZE = 32U; //software RX frame ring fed by FDCAN1 FIFO0/1 ISRs
    inline constexpr uint8_t MAX_STD_FILTERS = 28U;
    inline constexpr uint8_t MAX_EXT_FILTERS = 8U;

    enum class Bitrate : uint8_t {
        KBPS_125,
        KBPS_250,
        KBPS_500,
        MBPS_1
    };

    enum class DataBitrate : uint8_t {
        MBPS_1,
        MBPS_2,
        MBPS_4,
        MBPS_5
    };

    enum class Mode : uint8_t {
        NORMAL,
        LOOPBACK_INTERNAL,
        LOOPBACK_EXTERNAL,
        BUS_MONITOR
    };

    enum class FilterType : uint8_t {
        MASK, //id1 = filter ID, id2 = mask
        RANGE, //matches [id1 .. id2]
        DUAL //matches exact id1 or id2
    };

    struct Config {
        Bitrate bitrate = Bitrate::KBPS_500;
        DataBitrate data_bitrate = DataBitrate::MBPS_2;
        Mode mode = Mode::NORMAL;
        bool fd = false; //enable CAN-FD frames (up to 64 B)
        bool brs = false; //enable bit-rate switching during FD data phase
        bool auto_retransmit = true;
        bool accept_non_matching = true; //route non-matching frames to RX FIFO0
    };

    struct Frame {
        uint32_t id = 0U; //11-bit standard or 29-bit extended identifier
        uint8_t len = 0U; //payload bytes (0..8 classic, or valid FD DLC up to 64)
        bool extended = false;
        bool rtr = false; //remote transmission request (classic frames only)
        bool fd = false;
        bool brs = false;
        uint16_t timestamp = 0U;
        std::array<uint8_t, 64> data{};
    };

    struct Filter {
        uint8_t index = 0U; //0..27 std, 0..7 ext
        bool extended = false;
        FilterType type = FilterType::MASK;
        uint32_t id1 = 0U;
        uint32_t id2 = 0U;
        uint8_t fifo = 0U; //0 = RX FIFO0, 1 = RX FIFO1
        bool enable = true;
    };

    struct Status {
        uint32_t tx_errors = 0U;
        uint32_t rx_errors = 0U;
        bool error_passive = false;
        bool warning = false;
        bool bus_off = false;
        uint32_t rx_overruns = 0U;
    };

    //optional ISR callback fired on every received frame (if set, frame is still pushed to RX ring unless user drains in cb)
    using RxCallback = void (*)(const Frame& frame, void* ctx);

    void init(); //initializes FDCAN1 sync primitives (called by qno_boot; call configure/start to go on-bus)
    bool configure(const Config& cfg); //applies bit timing, mode, and filter slots (stops bus if running)
    bool start(); //enables RX/TX interrupts and joins the CAN bus
    bool stop(); //leaves the CAN bus
    bool isRunning();

    bool addFilter(const Filter& filter); //programs a hardware standard or extended acceptance filter
    void setRxCallback(RxCallback cb, void* ctx = nullptr);

    bool send(const Frame& frame, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //enqueues frame in TX FIFO/Queue
    bool receive(Frame& out, uint32_t timeout_ms = DEFAULT_TIMEOUT_MS); //pops next received frame or blocks up to timeout
    size_t available(); //frames currently queued in software RX ring
    void flushRx();
    uint32_t txFreeSlots(); //free hardware TX FIFO slots (0..3)
    Status status(); //reads live hardware error counters and bus status
}

#include "qno_can.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <climits>
#include <cstring>

#include "stm32u5xx_hal.h"
#include "fdcan.h"

namespace {
    static_assert((QNO::CAN::RX_RING_SIZE & (QNO::CAN::RX_RING_SIZE - 1U)) == 0U, "RX_RING_SIZE must be power of 2");
    inline constexpr size_t RX_RING_MASK = QNO::CAN::RX_RING_SIZE - 1U;

    QNO::Mutex g_ctrl_mutex{};
    QNO::Semaphore g_rx_sem{};
    QNO::Semaphore g_tx_sem{};

    bool g_initialized = false;
    std::atomic<bool> g_running{false};
    QNO::CAN::Config g_cfg{};

    QNO::CAN::Frame g_rx_ring[QNO::CAN::RX_RING_SIZE]{};
    std::atomic<size_t> g_rx_head{0U};
    std::atomic<size_t> g_rx_tail{0U};
    std::atomic<uint32_t> g_rx_overruns{0U};

    std::atomic<QNO::CAN::RxCallback> g_rx_cb{nullptr};
    std::atomic<void*> g_rx_ctx{nullptr};

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    uint32_t toHalMode(QNO::CAN::Mode mode) {
        switch (mode) {
            case QNO::CAN::Mode::LOOPBACK_INTERNAL: return FDCAN_MODE_INTERNAL_LOOPBACK;
            case QNO::CAN::Mode::LOOPBACK_EXTERNAL: return FDCAN_MODE_EXTERNAL_LOOPBACK;
            case QNO::CAN::Mode::BUS_MONITOR: return FDCAN_MODE_BUS_MONITORING;
            default: return FDCAN_MODE_NORMAL;
        }
    }

    uint32_t toHalFilterType(QNO::CAN::FilterType type) {
        switch (type) {
            case QNO::CAN::FilterType::RANGE: return FDCAN_FILTER_RANGE;
            case QNO::CAN::FilterType::DUAL: return FDCAN_FILTER_DUAL;
            default: return FDCAN_FILTER_MASK;
        }
    }

    bool lenToHalDlc(uint8_t len, bool fd, uint32_t& dlc_out) {
        if (!fd && len > 8U) return false;
        switch (len) {
            case 0U: dlc_out = FDCAN_DLC_BYTES_0; return true;
            case 1U: dlc_out = FDCAN_DLC_BYTES_1; return true;
            case 2U: dlc_out = FDCAN_DLC_BYTES_2; return true;
            case 3U: dlc_out = FDCAN_DLC_BYTES_3; return true;
            case 4U: dlc_out = FDCAN_DLC_BYTES_4; return true;
            case 5U: dlc_out = FDCAN_DLC_BYTES_5; return true;
            case 6U: dlc_out = FDCAN_DLC_BYTES_6; return true;
            case 7U: dlc_out = FDCAN_DLC_BYTES_7; return true;
            case 8U: dlc_out = FDCAN_DLC_BYTES_8; return true;
            case 12U: dlc_out = FDCAN_DLC_BYTES_12; return true;
            case 16U: dlc_out = FDCAN_DLC_BYTES_16; return true;
            case 20U: dlc_out = FDCAN_DLC_BYTES_20; return true;
            case 24U: dlc_out = FDCAN_DLC_BYTES_24; return true;
            case 32U: dlc_out = FDCAN_DLC_BYTES_32; return true;
            case 48U: dlc_out = FDCAN_DLC_BYTES_48; return true;
            case 64U: dlc_out = FDCAN_DLC_BYTES_64; return true;
            default: return false;
        }
    }

    uint8_t halDlcToLen(uint32_t dlc) {
        switch (dlc) {
            case FDCAN_DLC_BYTES_0: return 0U;
            case FDCAN_DLC_BYTES_1: return 1U;
            case FDCAN_DLC_BYTES_2: return 2U;
            case FDCAN_DLC_BYTES_3: return 3U;
            case FDCAN_DLC_BYTES_4: return 4U;
            case FDCAN_DLC_BYTES_5: return 5U;
            case FDCAN_DLC_BYTES_6: return 6U;
            case FDCAN_DLC_BYTES_7: return 7U;
            case FDCAN_DLC_BYTES_8: return 8U;
            case FDCAN_DLC_BYTES_12: return 12U;
            case FDCAN_DLC_BYTES_16: return 16U;
            case FDCAN_DLC_BYTES_20: return 20U;
            case FDCAN_DLC_BYTES_24: return 24U;
            case FDCAN_DLC_BYTES_32: return 32U;
            case FDCAN_DLC_BYTES_48: return 48U;
            case FDCAN_DLC_BYTES_64: return 64U;
            default: return 0U;
        }
    }

    //80 MHz PLL1Q kernel clock -> 16 TQ nominal bit (87.5% sample point: 1 + 13 + 2)
    void applyNominalTiming(FDCAN_InitTypeDef& init, QNO::CAN::Bitrate bitrate) {
        init.ClockDivider = FDCAN_CLOCK_DIV1;
        init.NominalSyncJumpWidth = 2U;
        init.NominalTimeSeg1 = 13U;
        init.NominalTimeSeg2 = 2U;
        switch (bitrate) {
            case QNO::CAN::Bitrate::KBPS_125: init.NominalPrescaler = 40U; break;
            case QNO::CAN::Bitrate::KBPS_250: init.NominalPrescaler = 20U; break;
            case QNO::CAN::Bitrate::KBPS_500: init.NominalPrescaler = 10U; break;
            case QNO::CAN::Bitrate::MBPS_1: init.NominalPrescaler = 5U; break;
            default: init.NominalPrescaler = 10U; break;
        }
    }

    //80 MHz PLL1Q kernel clock -> 80% sample point for CAN-FD data phase
    void applyDataTiming(FDCAN_InitTypeDef& init, QNO::CAN::DataBitrate bitrate) {
        switch (bitrate) {
            case QNO::CAN::DataBitrate::MBPS_1:
                init.DataPrescaler = 4U;
                init.DataTimeSeg1 = 15U;
                init.DataTimeSeg2 = 4U;
                init.DataSyncJumpWidth = 4U;
                break;
            case QNO::CAN::DataBitrate::MBPS_2:
                init.DataPrescaler = 2U;
                init.DataTimeSeg1 = 15U;
                init.DataTimeSeg2 = 4U;
                init.DataSyncJumpWidth = 4U;
                break;
            case QNO::CAN::DataBitrate::MBPS_4:
                init.DataPrescaler = 1U;
                init.DataTimeSeg1 = 15U;
                init.DataTimeSeg2 = 4U;
                init.DataSyncJumpWidth = 4U;
                break;
            case QNO::CAN::DataBitrate::MBPS_5:
                init.DataPrescaler = 1U;
                init.DataTimeSeg1 = 12U;
                init.DataTimeSeg2 = 3U;
                init.DataSyncJumpWidth = 3U;
                break;
            default:
                init.DataPrescaler = 2U;
                init.DataTimeSeg1 = 15U;
                init.DataTimeSeg2 = 4U;
                init.DataSyncJumpWidth = 4U;
                break;
        }
    }

    void drainFifoFromISR(FDCAN_HandleTypeDef* hfdcan, uint32_t fifo) {
        if (hfdcan == nullptr || hfdcan->Instance != FDCAN1) return;

        bool pushed_any = false;
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo) > 0U) {
            FDCAN_RxHeaderTypeDef hdr{};
            QNO::CAN::Frame frame{};
            if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &hdr, frame.data.data()) != HAL_OK) {
                break;
            }
            frame.id = hdr.Identifier;
            frame.extended = (hdr.IdType == FDCAN_EXTENDED_ID);
            frame.rtr = (hdr.RxFrameType == FDCAN_REMOTE_FRAME);
            frame.fd = (hdr.FDFormat == FDCAN_FD_CAN);
            frame.brs = (hdr.BitRateSwitch == FDCAN_BRS_ON);
            frame.len = halDlcToLen(hdr.DataLength);
            frame.timestamp = static_cast<uint16_t>(hdr.RxTimestamp);

            const size_t head = g_rx_head.load(std::memory_order_relaxed);
            const size_t next = (head + 1U) & RX_RING_MASK;
            if (next != g_rx_tail.load(std::memory_order_acquire)) {
                g_rx_ring[head] = frame;
                g_rx_head.store(next, std::memory_order_release);
                pushed_any = true;
            } else {
                g_rx_overruns.fetch_add(1U, std::memory_order_relaxed);
            }

            const auto cb = g_rx_cb.load(std::memory_order_acquire);
            if (cb != nullptr) {
                cb(frame, g_rx_ctx.load(std::memory_order_relaxed));
            }
        }
        if (pushed_any) g_rx_sem.postFromISR();
    }
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U) {
        drainFifoFromISR(hfdcan, FDCAN_RX_FIFO0);
    }
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
        g_rx_overruns.fetch_add(1U, std::memory_order_relaxed);
    }
}

extern "C" void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo1ITs) {
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U) {
        drainFifoFromISR(hfdcan, FDCAN_RX_FIFO1);
    }
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U) {
        g_rx_overruns.fetch_add(1U, std::memory_order_relaxed);
    }
}

extern "C" void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef* hfdcan) {
    if (hfdcan != nullptr && hfdcan->Instance == FDCAN1) {
        g_tx_sem.postFromISR();
    }
}

extern "C" void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t) {
    if (hfdcan != nullptr && hfdcan->Instance == FDCAN1) {
        g_tx_sem.postFromISR();
    }
}

namespace QNO::CAN {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::init: cannot be called from ISR");
        g_ctrl_mutex.init();
        g_rx_sem.init(1U, 0U);
        g_tx_sem.init(1U, 0U);

        g_cfg = Config{};
        g_running.store(false, std::memory_order_relaxed);
        g_rx_head.store(0U, std::memory_order_relaxed);
        g_rx_tail.store(0U, std::memory_order_relaxed);
        g_rx_overruns.store(0U, std::memory_order_relaxed);
        g_rx_cb.store(nullptr, std::memory_order_relaxed);
        g_rx_ctx.store(nullptr, std::memory_order_relaxed);
        g_initialized = true;
    }

    bool configure(const Config& cfg) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::configure: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::configure: CAN not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;

        if (g_running.load(std::memory_order_acquire)) {
            HAL_FDCAN_Stop(&hfdcan1);
            g_running.store(false, std::memory_order_release);
        }

        hfdcan1.Init.FrameFormat = cfg.fd
            ? (cfg.brs ? FDCAN_FRAME_FD_BRS : FDCAN_FRAME_FD_NO_BRS)
            : FDCAN_FRAME_CLASSIC;
        hfdcan1.Init.Mode = toHalMode(cfg.mode);
        hfdcan1.Init.AutoRetransmission = cfg.auto_retransmit ? ENABLE : DISABLE;
        hfdcan1.Init.TransmitPause = DISABLE;
        hfdcan1.Init.ProtocolException = DISABLE;
        hfdcan1.Init.StdFiltersNbr = MAX_STD_FILTERS;
        hfdcan1.Init.ExtFiltersNbr = MAX_EXT_FILTERS;
        hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

        applyNominalTiming(hfdcan1.Init, cfg.bitrate);
        applyDataTiming(hfdcan1.Init, cfg.data_bitrate);

        if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) return false;

        const uint32_t non_match = cfg.accept_non_matching ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
        if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, non_match, non_match, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
            return false;
        }

        g_cfg = cfg;
        return true;
    }

    bool start() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::start: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::start: CAN not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;
        if (g_running.load(std::memory_order_acquire)) return true;

        const uint32_t its = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                             FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST |
                             FDCAN_IT_TX_FIFO_EMPTY;
        if (HAL_FDCAN_ActivateNotification(&hfdcan1, its, 0U) != HAL_OK) return false;
        if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return false;

        g_running.store(true, std::memory_order_release);
        return true;
    }

    bool stop() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::stop: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::stop: CAN not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;
        if (!g_running.load(std::memory_order_acquire)) return true;

        const bool ok = (HAL_FDCAN_Stop(&hfdcan1) == HAL_OK);
        if (ok) g_running.store(false, std::memory_order_release);
        return ok;
    }

    bool isRunning() {
        return g_running.load(std::memory_order_acquire);
    }

    bool addFilter(const Filter& filter) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::addFilter: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::addFilter: CAN not initialized", false);
        if (!g_initialized) return false;

        const uint8_t max_idx = filter.extended ? MAX_EXT_FILTERS : MAX_STD_FILTERS;
        const uint32_t max_id = filter.extended ? 0x1FFFFFFFU : 0x7FFU;
        QNO_CHECK_CRITICAL(filter.index < max_idx, "CAN::addFilter: filter index out of range", false);
        QNO_CHECK_CRITICAL(filter.id1 <= max_id && filter.id2 <= max_id, "CAN::addFilter: ID out of range", false);
        QNO_CHECK_CRITICAL(filter.fifo <= 1U, "CAN::addFilter: invalid FIFO index", false);
        if (filter.index >= max_idx || filter.id1 > max_id || filter.id2 > max_id || filter.fifo > 1U) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;

        FDCAN_FilterTypeDef cfg = {
            .IdType = filter.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
            .FilterIndex = filter.index,
            .FilterType = toHalFilterType(filter.type),
            .FilterConfig = !filter.enable ? FDCAN_FILTER_DISABLE
                : ((filter.fifo == 1U) ? FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0),
            .FilterID1 = filter.id1,
            .FilterID2 = filter.id2
        };
        return HAL_FDCAN_ConfigFilter(&hfdcan1, &cfg) == HAL_OK;
    }

    void setRxCallback(RxCallback cb, void* ctx) {
        g_rx_ctx.store(ctx, std::memory_order_relaxed);
        g_rx_cb.store(cb, std::memory_order_release);
    }

    bool send(const Frame& frame, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::send: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::send: CAN not initialized", false);
        QNO_CHECK_CRITICAL(g_running.load(std::memory_order_acquire), "CAN::send: CAN not started", false);
        if (!g_initialized || !g_running.load(std::memory_order_acquire)) return false;

        const uint32_t max_id = frame.extended ? 0x1FFFFFFFU : 0x7FFU;
        QNO_CHECK_CRITICAL(frame.id <= max_id, "CAN::send: ID out of range", false);
        if (frame.id > max_id) return false;

        uint32_t dlc = FDCAN_DLC_BYTES_0;
        const bool valid_len = lenToHalDlc(frame.len, frame.fd, dlc);
        QNO_CHECK_CRITICAL(valid_len, "CAN::send: invalid payload length for frame format", false);
        if (!valid_len) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(timeout_ms));
        if (!guard) return false;

        if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
            if (timeout_ms == 0U) return false;
            (void)g_tx_sem.wait(QNO::NO_WAIT);
            if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) {
                if (!g_tx_sem.wait(clampTimeout(timeout_ms))) return false;
                if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) return false;
            }
        }

        FDCAN_TxHeaderTypeDef hdr = {
            .Identifier = frame.id,
            .IdType = frame.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
            .TxFrameType = (frame.rtr && !frame.fd) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME,
            .DataLength = dlc,
            .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
            .BitRateSwitch = (frame.fd && frame.brs) ? FDCAN_BRS_ON : FDCAN_BRS_OFF,
            .FDFormat = frame.fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN,
            .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
            .MessageMarker = 0U
        };
        return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, frame.data.data()) == HAL_OK;
    }

    bool receive(Frame& out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "CAN::receive: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "CAN::receive: CAN not initialized", false);
        if (!g_initialized) return false;

        if (available() == 0U) {
            if (timeout_ms == 0U) return false;
            if (!g_rx_sem.wait(clampTimeout(timeout_ms))) return false;
        }

        const size_t tail = g_rx_tail.load(std::memory_order_relaxed);
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        if (tail == head) return false;

        out = g_rx_ring[tail];
        g_rx_tail.store((tail + 1U) & RX_RING_MASK, std::memory_order_release);
        return true;
    }

    size_t available() {
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        const size_t tail = g_rx_tail.load(std::memory_order_acquire);
        return (head - tail) & RX_RING_MASK;
    }

    void flushRx() {
        const size_t head = g_rx_head.load(std::memory_order_acquire);
        g_rx_tail.store(head, std::memory_order_release);
    }

    uint32_t txFreeSlots() {
        if (!g_initialized) return 0U;
        return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
    }

    Status status() {
        Status s{};
        s.rx_overruns = g_rx_overruns.load(std::memory_order_relaxed);
        if (!g_initialized) return s;

        FDCAN_ProtocolStatusTypeDef ps{};
        FDCAN_ErrorCountersTypeDef ec{};
        if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps) == HAL_OK) {
            s.error_passive = (ps.ErrorPassive != 0U);
            s.warning = (ps.Warning != 0U);
            s.bus_off = (ps.BusOff != 0U);
        }
        if (HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec) == HAL_OK) {
            s.tx_errors = ec.TxErrorCnt;
            s.rx_errors = ec.RxErrorCnt;
        }
        return s;
    }
}

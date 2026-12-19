#include "qno_sai.hpp"
#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include <atomic>
#include <climits>

#include "stm32u5xx_hal.h"
#include "gpdma.h"
#include "sai.h"

namespace {
    QNO::Mutex g_ctrl_mutex{};
    bool g_initialized = false;
    bool g_dma_linked = false;
    QNO::SAI::SampleRate g_rate = QNO::SAI::SampleRate::HZ_48K;

    DMA_NodeTypeDef g_sai_dma_node{};
    DMA_QListTypeDef g_sai_dma_queue{};

    std::atomic<bool> g_streaming{false};
    std::atomic<bool> g_paused{false};
    uint8_t* g_ring_ptr = nullptr;
    size_t g_ring_half = 0U;
    QNO::SAI::StreamCallback g_stream_cb = nullptr;
    QNO::SAI::ErrorCallback g_err_cb = nullptr;
    void* g_cb_ctx = nullptr;

    std::atomic<uint32_t> g_half_count{0U};
    std::atomic<uint32_t> g_full_count{0U};
    std::atomic<uint32_t> g_err_count{0U};

    int32_t clampTimeout(uint32_t timeout_ms) {
        return (timeout_ms > static_cast<uint32_t>(INT32_MAX)) ? INT32_MAX : static_cast<int32_t>(timeout_ms);
    }

    uint32_t toHalAudioFreq(QNO::SAI::SampleRate rate) {
        switch (rate) {
            case QNO::SAI::SampleRate::HZ_8K: return SAI_AUDIO_FREQUENCY_8K;
            case QNO::SAI::SampleRate::HZ_16K: return SAI_AUDIO_FREQUENCY_16K;
            case QNO::SAI::SampleRate::HZ_32K: return SAI_AUDIO_FREQUENCY_32K;
            case QNO::SAI::SampleRate::HZ_44K: return SAI_AUDIO_FREQUENCY_44K;
            case QNO::SAI::SampleRate::HZ_96K: return SAI_AUDIO_FREQUENCY_96K;
            default: return SAI_AUDIO_FREQUENCY_48K;
        }
    }

    bool ensureCircularDmaLinked() {
        if (g_dma_linked) return true;

        g_sai_dma_queue = {};
        DMA_NodeConfTypeDef node_cfg{};
        node_cfg.NodeType = DMA_GPDMA_LINEAR_NODE;
        node_cfg.Init.Request = GPDMA1_REQUEST_SAI1_A;
        node_cfg.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
        node_cfg.Init.Direction = DMA_PERIPH_TO_MEMORY;
        node_cfg.Init.SrcInc = DMA_SINC_FIXED;
        node_cfg.Init.DestInc = DMA_DINC_INCREMENTED;
        node_cfg.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_BYTE;
        node_cfg.Init.DestDataWidth = DMA_DEST_DATAWIDTH_BYTE;
        node_cfg.Init.SrcBurstLength = 1U;
        node_cfg.Init.DestBurstLength = 1U;
        node_cfg.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0;
        node_cfg.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
        node_cfg.Init.Mode = DMA_NORMAL;
        node_cfg.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
        node_cfg.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
        node_cfg.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
        node_cfg.SrcAddress = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&hsai_BlockA1.Instance->DR));
        node_cfg.DstAddress = 0U;
        node_cfg.DataSize = 64U;

        if (HAL_DMAEx_List_BuildNode(&node_cfg, &g_sai_dma_node) != HAL_OK) return false;
        if (HAL_DMAEx_List_InsertNode_Tail(&g_sai_dma_queue, &g_sai_dma_node) != HAL_OK) return false;
        if (HAL_DMAEx_List_SetCircularMode(&g_sai_dma_queue) != HAL_OK) return false;
        if (HAL_DMAEx_List_LinkQ(&handle_GPDMA1_Channel14, &g_sai_dma_queue) != HAL_OK) return false;

        __HAL_LINKDMA(&hsai_BlockA1, hdmarx, handle_GPDMA1_Channel14);
        g_dma_linked = true;
        return true;
    }
}

extern "C" void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef* hsai) {
    if (hsai == nullptr || hsai->Instance != SAI1_Block_A) return;
    if (!g_streaming.load(std::memory_order_acquire)) return;
    g_half_count.fetch_add(1U, std::memory_order_relaxed);
    if (g_stream_cb != nullptr && g_ring_ptr != nullptr) {
        g_stream_cb(std::span<const uint8_t>(g_ring_ptr, g_ring_half), false, g_cb_ctx);
    }
}

extern "C" void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef* hsai) {
    if (hsai == nullptr || hsai->Instance != SAI1_Block_A) return;
    if (!g_streaming.load(std::memory_order_acquire)) return;
    g_full_count.fetch_add(1U, std::memory_order_relaxed);
    if (g_stream_cb != nullptr && g_ring_ptr != nullptr) {
        g_stream_cb(std::span<const uint8_t>(g_ring_ptr + g_ring_half, g_ring_half), true, g_cb_ctx);
    }
}

extern "C" void HAL_SAI_ErrorCallback(SAI_HandleTypeDef* hsai) {
    if (hsai == nullptr || hsai->Instance != SAI1_Block_A) return;
    g_err_count.fetch_add(1U, std::memory_order_relaxed);
    if (g_err_cb != nullptr) {
        g_err_cb(g_cb_ctx);
    }
}

namespace QNO::SAI {
    void init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::init: cannot be called from ISR");
        g_ctrl_mutex.init();
        g_dma_linked = false;
        g_rate = SampleRate::HZ_48K;
        g_streaming.store(false, std::memory_order_relaxed);
        g_paused.store(false, std::memory_order_relaxed);
        g_ring_ptr = nullptr;
        g_ring_half = 0U;
        g_stream_cb = nullptr;
        g_err_cb = nullptr;
        g_cb_ctx = nullptr;
        g_half_count.store(0U, std::memory_order_relaxed);
        g_full_count.store(0U, std::memory_order_relaxed);
        g_err_count.store(0U, std::memory_order_relaxed);
        if (hsai_BlockA1.SlotInit.SlotActive == 0U) {
            hsai_BlockA1.SlotInit.SlotActive = SAI_SLOTACTIVE_0;
            (void)HAL_SAI_Init(&hsai_BlockA1);
        }
        g_initialized = true;
    }

    bool setSampleRate(SampleRate rate) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::setSampleRate: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::setSampleRate: SAI not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;

        if (g_streaming.load(std::memory_order_acquire)) {
            HAL_SAI_DMAStop(&hsai_BlockA1);
            g_streaming.store(false, std::memory_order_release);
            g_paused.store(false, std::memory_order_release);
        }

        if (hsai_BlockA1.SlotInit.SlotActive == 0U) {
            hsai_BlockA1.SlotInit.SlotActive = SAI_SLOTACTIVE_0;
        }
        hsai_BlockA1.Init.AudioFrequency = toHalAudioFreq(rate);
        if (HAL_SAI_Init(&hsai_BlockA1) != HAL_OK) return false;
        g_rate = rate;
        return true;
    }

    SampleRate sampleRate() {
        return g_rate;
    }

    bool startStream(std::span<uint8_t> ring_buf, StreamCallback cb, void* ctx, ErrorCallback err_cb) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::startStream: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::startStream: SAI not initialized", false);
        QNO_CHECK_CRITICAL(!ring_buf.empty() && (ring_buf.size() & 1U) == 0U && ring_buf.size() <= 65534U,
                           "SAI::startStream: ring_buf must have non-zero even size <= 65534", false);
        if (!g_initialized || ring_buf.empty() || (ring_buf.size() & 1U) != 0U || ring_buf.size() > 65534U) {
            return false;
        }

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;
        if (g_streaming.load(std::memory_order_acquire)) return false;

        if (!ensureCircularDmaLinked()) return false;

        g_ring_ptr = ring_buf.data();
        g_ring_half = ring_buf.size() / 2U;
        g_stream_cb = cb;
        g_err_cb = err_cb;
        g_cb_ctx = ctx;
        g_half_count.store(0U, std::memory_order_relaxed);
        g_full_count.store(0U, std::memory_order_relaxed);
        g_paused.store(false, std::memory_order_relaxed);
        g_streaming.store(true, std::memory_order_release);

        if (HAL_SAI_Receive_DMA(&hsai_BlockA1, ring_buf.data(), static_cast<uint16_t>(ring_buf.size())) != HAL_OK) {
            g_streaming.store(false, std::memory_order_release);
            g_ring_ptr = nullptr;
            g_ring_half = 0U;
            g_stream_cb = nullptr;
            g_err_cb = nullptr;
            g_cb_ctx = nullptr;
            return false;
        }
        return true;
    }

    bool stopStream() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::stopStream: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::stopStream: SAI not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard) return false;
        if (!g_streaming.load(std::memory_order_acquire)) return true;

        g_streaming.store(false, std::memory_order_release);
        g_paused.store(false, std::memory_order_release);
        const bool ok = (HAL_SAI_DMAStop(&hsai_BlockA1) == HAL_OK);
        g_ring_ptr = nullptr;
        g_ring_half = 0U;
        g_stream_cb = nullptr;
        g_err_cb = nullptr;
        g_cb_ctx = nullptr;
        return ok;
    }

    bool pauseStream() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::pauseStream: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::pauseStream: SAI not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard || !g_streaming.load(std::memory_order_acquire)) return false;
        if (g_paused.load(std::memory_order_acquire)) return true;

#if defined(__arm__) || defined(__thumb__)
        __HAL_SAI_DISABLE_IT(&hsai_BlockA1, SAI_IT_OVRUDR);
#endif
        const bool ok = (HAL_SAI_DMAPause(&hsai_BlockA1) == HAL_OK);
        if (ok) g_paused.store(true, std::memory_order_release);
        return ok;
    }

    bool resumeStream() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::resumeStream: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::resumeStream: SAI not initialized", false);
        if (!g_initialized) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(DEFAULT_TIMEOUT_MS));
        if (!guard || !g_streaming.load(std::memory_order_acquire)) return false;
        if (!g_paused.load(std::memory_order_acquire)) return true;

#if defined(__arm__) || defined(__thumb__)
        SET_BIT(hsai_BlockA1.Instance->CR2, SAI_xCR2_FFLUSH);
        __HAL_SAI_CLEAR_FLAG(&hsai_BlockA1, SAI_FLAG_OVRUDR);
        __HAL_SAI_ENABLE_IT(&hsai_BlockA1, SAI_IT_OVRUDR);
#endif
        const bool ok = (HAL_SAI_DMAResume(&hsai_BlockA1) == HAL_OK);
        if (ok) g_paused.store(false, std::memory_order_release);
        return ok;
    }

    bool isStreaming() {
        return g_streaming.load(std::memory_order_acquire);
    }

    bool read(std::span<uint8_t> out, uint32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "SAI::read: cannot be called from ISR");
        QNO_CHECK_CRITICAL(g_initialized, "SAI::read: SAI not initialized", false);
        if (!g_initialized) return false;
        if (out.empty()) return true;
        QNO_CHECK_CRITICAL(out.size() <= 0xFFFFU, "SAI::read: buffer exceeds 65535 B", false);
        if (out.size() > 0xFFFFU) return false;

        QNO::LockGuard guard(g_ctrl_mutex, clampTimeout(timeout_ms));
        if (!guard) return false;
        if (g_streaming.load(std::memory_order_acquire)) return false;

        return HAL_SAI_Receive(&hsai_BlockA1, out.data(), static_cast<uint16_t>(out.size()), timeout_ms) == HAL_OK;
    }

    uint32_t rxHalfCount() { return g_half_count.load(std::memory_order_relaxed); }
    uint32_t rxFullCount() { return g_full_count.load(std::memory_order_relaxed); }
    uint32_t errorCount() { return g_err_count.load(std::memory_order_relaxed); }
}

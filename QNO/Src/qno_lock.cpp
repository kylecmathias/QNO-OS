#include "qno_lock.hpp"
#include "qno_logging.hpp"

#include "FreeRTOS.h"
#include "stm32u5xx_hal.h"

namespace {
    static_assert(QNO::NO_WAIT == 0, "QNO::NO_WAIT must be 0");
    static_assert(QNO::WAIT_FOREVER < 0, "QNO::WAIT_FOREVER must be negative");

    constexpr TickType_t toTicks(int32_t timeout) {
        if (timeout < 0) return portMAX_DELAY;
        return timeout == 0 ? 0 : pdMS_TO_TICKS(static_cast<uint32_t>(timeout));
    }
}

namespace QNO {
    void Mutex::init() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Mutex::init: cannot be called from ISR");
        if (handle != nullptr) return;
        handle = xSemaphoreCreateMutexStatic(&storage);
        QNO_CHECK_FATAL(handle != nullptr, "Mutex::init: creation failed");
    }

    bool Mutex::lock(int32_t timeout) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Mutex::lock: cannot be called from ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Mutex::lock: mutex not initialized");
        if (handle == nullptr) return false;
        return xSemaphoreTake(handle, toTicks(timeout)) == pdTRUE;
    }

    bool Mutex::unlock() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Mutex::unlock: cannot be called from ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Mutex::unlock: mutex not initialized");
        if (handle == nullptr) return false;
        return xSemaphoreGive(handle) == pdTRUE;
    }

    Mutex::~Mutex() {
        if (handle != nullptr) {
            vSemaphoreDelete(handle);
            handle = nullptr;
        }
    }

    void Semaphore::init(uint32_t max_count, uint32_t initial_count) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Semaphore::init: cannot be called from ISR");
        QNO_CHECK_FATAL(max_count >= 1U, "Semaphore::init: max_count must be >= 1");
        if (max_count < 1U) return;
        if (handle != nullptr) return;

        if (max_count > 1U) {
            QNO_CHECK_WARN(initial_count <= max_count, "Semaphore::init: initial_count clamped to max_count");
            if (initial_count > max_count) initial_count = max_count;
            handle = xSemaphoreCreateCountingStatic(max_count, initial_count, &storage);
            QNO_CHECK_FATAL(handle != nullptr, "Semaphore::init: counting semaphore creation failed");
            return;
        }

        QNO_CHECK_WARN(initial_count <= 1U, "Semaphore::init: binary initial_count clamped to 1");
        handle = xSemaphoreCreateBinaryStatic(&storage);
        QNO_CHECK_FATAL(handle != nullptr, "Semaphore::init: binary semaphore creation failed");
        if (handle != nullptr && initial_count > 0U) {
            xSemaphoreGive(handle);
        }
    }

    bool Semaphore::wait(int32_t timeout) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Semaphore::wait: use waitFromISR inside ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Semaphore::wait: semaphore not initialized");
        if (handle == nullptr) return false;
        return xSemaphoreTake(handle, toTicks(timeout)) == pdTRUE;
    }

    bool Semaphore::post() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Semaphore::post: use postFromISR inside ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Semaphore::post: semaphore not initialized");
        if (handle == nullptr) return false;
        return xSemaphoreGive(handle) == pdTRUE;
    }

    bool Semaphore::waitFromISR() {
        QNO_CHECK_FATAL(__get_IPSR() != 0U, "Semaphore::waitFromISR: called outside ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Semaphore::waitFromISR: semaphore not initialized");
        if (handle == nullptr) return false;

        BaseType_t woken = pdFALSE;
        if (!xSemaphoreTakeFromISR(handle, &woken)) return false;
        portYIELD_FROM_ISR(woken);
        return true;
    }

    bool Semaphore::postFromISR() {
        QNO_CHECK_FATAL(__get_IPSR() != 0U, "Semaphore::postFromISR: called outside ISR");
        QNO_CHECK_FATAL(handle != nullptr, "Semaphore::postFromISR: semaphore not initialized");
        if (handle == nullptr) return false;

        BaseType_t woken = pdFALSE;
        if (!xSemaphoreGiveFromISR(handle, &woken)) return false;
        portYIELD_FROM_ISR(woken);
        return true;
    }

    Semaphore::~Semaphore() {
        if (handle != nullptr) {
            vSemaphoreDelete(handle);
            handle = nullptr;
        }
    }
}

#include "qno_lock.hpp"

#include "FreeRTOS.h"

namespace {
    constexpr TickType_t toTicks(int32_t timeout) {
        if (timeout < 0) return portMAX_DELAY;
        return timeout == 0 ? 0 : pdMS_TO_TICKS(static_cast<uint32_t>(timeout));
    }
}

namespace QNO {
    void Mutex::init() {
        if (handle != nullptr) return;
        handle = xSemaphoreCreateMutexStatic(&storage);
    }

    bool Mutex::lock(int32_t timeout) {
        if (handle == nullptr) return false;
        return xSemaphoreTake(handle, toTicks(timeout)) == pdTRUE;
    }

    bool Mutex::unlock() {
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
        if (max_count < 1) return;
        if (handle != nullptr) return;
        if (max_count > 1) {
            if (initial_count > max_count) initial_count = max_count;
            handle = xSemaphoreCreateCountingStatic(max_count, initial_count, &storage);
            return;
        }
        handle = xSemaphoreCreateBinaryStatic(&storage);
        if (initial_count > 0) {
            xSemaphoreGive(handle);
        }
    }

    bool Semaphore::wait(int32_t timeout) {
        if (handle == nullptr) return false;
        return xSemaphoreTake(handle, toTicks(timeout)) == pdTRUE;
    }

    bool Semaphore::post() {
        if (handle == nullptr) return false;
        return xSemaphoreGive(handle) == pdTRUE;
    }

    bool Semaphore::waitFromISR() {
        if (handle == nullptr) return false;

        BaseType_t woken = pdFALSE;
        if (!xSemaphoreTakeFromISR(handle, &woken)) return false;
        portYIELD_FROM_ISR(woken);
        return true;
    }

    bool Semaphore::postFromISR() {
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
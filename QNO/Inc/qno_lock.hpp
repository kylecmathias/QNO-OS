#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "semphr.h"

namespace QNO {
    inline constexpr int32_t NO_WAIT = 0;
    inline constexpr int32_t WAIT_FOREVER = -1;

    class Mutex {
        private:
            StaticSemaphore_t storage{};
            SemaphoreHandle_t handle = nullptr;
        public:
            constexpr Mutex() = default;
            ~Mutex();

            Mutex(const Mutex&) = delete;
            Mutex(Mutex&&) = delete;
            Mutex& operator=(const Mutex&) = delete;
            Mutex& operator=(Mutex&&) = delete;

            void init();

            bool lock(int32_t timeout = WAIT_FOREVER); //lets you lock and hold a mutex, waits for timeout and returns whether the mutex was successfully taken
            bool unlock(); //unlocks a locked mutex, returns false if mutex not held

            //wraps a critical section and attempts to take a mutex and releases automatically after
            template <typename TFunc>
            bool access(TFunc&& cb, int32_t timeout = WAIT_FOREVER) {
                if (!lock(timeout)) return false;

                cb(); //critical section

                unlock();
                return true;
            }
    };

    class Semaphore {
        private:
            StaticSemaphore_t storage{};
            SemaphoreHandle_t handle = nullptr;
        public:
            constexpr Semaphore() = default;
            ~Semaphore();

            Semaphore(const Semaphore&) = delete;
            Semaphore(Semaphore&&) = delete;
            Semaphore& operator=(const Semaphore&) = delete;
            Semaphore& operator=(Semaphore&&) = delete;

            void init(uint32_t max_count = 1, uint32_t initial_count = 0);

            bool wait(int32_t timeout = WAIT_FOREVER); //attempt to decrement the semaphore
            bool post(); //attempt to increment the semaphore
            bool waitFromISR(); //attempt to decrement from an isr (almost never used)
            bool postFromISR(); //attempt to increment from an isr
    };

    class LockGuard {
        private:
            Mutex& mtx;
            bool locked = false;
        public:
            explicit LockGuard(Mutex& mutex, int32_t timeout = WAIT_FOREVER) : mtx(mutex), locked(mtx.lock(timeout)) {}
            ~LockGuard() { if (locked) mtx.unlock(); }

            LockGuard(const LockGuard&) = delete;
            LockGuard(LockGuard&&) = delete;
            LockGuard& operator=(LockGuard&) = delete;
            LockGuard& operator=(LockGuard&&) = delete;

            explicit operator bool() const { return locked; }
            bool isLocked() const { return locked; }
    };
}
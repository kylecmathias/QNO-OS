#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#include "qno_config.hpp"
#include "qno_lock.hpp"

namespace QNO {
    inline constexpr size_t DEFAULT_TASK_STACK_BYTES = TASK_STACK_DEPTH * sizeof(StackType_t);
    inline constexpr int32_t DEFAULT_STOP_TIMEOUT_MS = 500;

    enum class TaskPriority : UBaseType_t {
        IDLE = tskIDLE_PRIORITY,
        LOW = tskIDLE_PRIORITY + 1U,
        NORMAL = tskIDLE_PRIORITY + 2U,
        HIGH = tskIDLE_PRIORITY + 3U,
        REALTIME = tskIDLE_PRIORITY + 4U
    };

    using TaskFn = void (*)(void* arg);

    namespace detail {
        class TaskImpl {
        public:
            TaskImpl(const TaskImpl&) = delete;
            TaskImpl(TaskImpl&&) = delete;
            TaskImpl& operator=(const TaskImpl&) = delete;
            TaskImpl& operator=(TaskImpl&&) = delete;

            bool start(void* arg = nullptr); //spawns the static FreeRTOS task; returns false if already running
            bool stop(int32_t timeout_ms = DEFAULT_STOP_TIMEOUT_MS); //signals shouldStop(), waits for exit, force-deletes on timeout
            bool join(int32_t timeout_ms = WAIT_FOREVER); //blocks until task returns naturally

            bool isRunning() const;
            void suspend();
            void resume();
            size_t stackHighWaterMark() const; //minimum ever free stack headroom in bytes
            TaskHandle_t nativeHandle() const;

            static bool currentShouldStop(); //used by QNO::ThisTask::shouldStop()

        protected:
            TaskImpl(const char* name, TaskFn fn, TaskPriority prio, StaticTask_t* tcb, StackType_t* stack, size_t stack_depth);
            ~TaskImpl() = default;

            void teardown(); //called by ~Task() before derived stack/tcb storage is destroyed

        private:
            static void trampoline(void* param);
            void registerActive();
            void unregisterActive();
            void reap(); //synchronously deletes finished/parked TCB so stack/tcb can be reused or destroyed immediately

            const char* name_ = "qno_task";
            TaskFn fn_ = nullptr;
            void* arg_ = nullptr;
            UBaseType_t priority_ = TASK_PRIORITY;

            StaticTask_t* tcb_ = nullptr;
            StackType_t* stack_ = nullptr;
            size_t stack_depth_ = 0U;

            TaskHandle_t handle_ = nullptr;
            Semaphore done_sem_{};
            bool sem_init_ = false;
            std::atomic<bool> running_{false};
            std::atomic<bool> stop_requested_{false};
            TaskImpl* next_active_ = nullptr;
        };
    }

    //statically allocated RAII FreeRTOS task (zero heap usage; stack lives inside object)
    template <size_t StackBytes = DEFAULT_TASK_STACK_BYTES>
    class Task : public detail::TaskImpl {
        static_assert(StackBytes >= configMINIMAL_STACK_SIZE * sizeof(StackType_t), "Task stack smaller than configMINIMAL_STACK_SIZE");
        static_assert((StackBytes % sizeof(StackType_t)) == 0U, "Task stack bytes must be a multiple of sizeof(StackType_t)");

    public:
        static constexpr size_t STACK_DEPTH = StackBytes / sizeof(StackType_t);

        Task(const char* name, TaskFn fn, TaskPriority prio = TaskPriority::LOW) : detail::TaskImpl(name, fn, prio, &tcb_storage_, stack_storage_, STACK_DEPTH) {}
        ~Task() { teardown(); }

    private:
        StaticTask_t tcb_storage_{};
        StackType_t stack_storage_[STACK_DEPTH]{};
    };

    //helpers for code running inside a task
    namespace ThisTask {
        void sleep(uint32_t ms); //blocks current task for ms milliseconds
        void yield(); //voluntarily yields CPU
        bool shouldStop(); //true once stop() has been requested on this QNO::Task
        size_t stackHighWaterMark(); //current task minimum ever free stack in bytes
    }
}

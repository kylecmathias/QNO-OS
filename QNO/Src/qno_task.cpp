#include "qno_task.hpp"
#include "qno_logging.hpp"

#include "stm32u5xx_hal.h"

namespace {
    QNO::detail::TaskImpl* g_active_head = nullptr;
}

namespace QNO::detail {
    TaskImpl::TaskImpl(const char* name, TaskFn fn, TaskPriority prio, StaticTask_t* tcb, StackType_t* stack, size_t stack_depth)
        : name_(name ? name : "qno_task"),
          fn_(fn),
          priority_(static_cast<UBaseType_t>(prio)),
          tcb_(tcb),
          stack_(stack),
          stack_depth_(stack_depth) {}

    void TaskImpl::registerActive() {
        taskENTER_CRITICAL();
        next_active_ = g_active_head;
        g_active_head = this;
        taskEXIT_CRITICAL();
    }

    void TaskImpl::unregisterActive() {
        taskENTER_CRITICAL();
        TaskImpl** cur = &g_active_head;
        while (*cur != nullptr) {
            if (*cur == this) {
                *cur = next_active_;
                next_active_ = nullptr;
                break;
            }
            cur = &((*cur)->next_active_);
        }
        taskEXIT_CRITICAL();
    }

    //deletes finished or stopped TCB from caller context so FreeRTOS never defers cleanup to Idle task
    void TaskImpl::reap() {
        TaskHandle_t victim = nullptr;
        taskENTER_CRITICAL();
        victim = handle_;
        handle_ = nullptr;
        running_.store(false, std::memory_order_release);
        taskEXIT_CRITICAL();

        if (victim != nullptr) {
            unregisterActive();
            vTaskDelete(victim);
        }
    }

    bool TaskImpl::currentShouldStop() {
        const TaskHandle_t cur_handle = xTaskGetCurrentTaskHandle();
        if (cur_handle == nullptr) return false;

        bool stop = false;
        taskENTER_CRITICAL();
        for (TaskImpl* n = g_active_head; n != nullptr; n = n->next_active_) {
            if (n->handle_ == cur_handle) {
                stop = n->stop_requested_.load(std::memory_order_acquire);
                break;
            }
        }
        taskEXIT_CRITICAL();
        return stop;
    }

    void TaskImpl::trampoline(void* param) {
        auto* self = static_cast<TaskImpl*>(param);
        if (self != nullptr && self->fn_ != nullptr) {
            self->fn_(self->arg_);
        }

        if (self != nullptr) {
            self->running_.store(false, std::memory_order_release);
            self->unregisterActive();
            self->done_sem_.post();
        }
        //park on suspended list until join()/stop()/start()/~Task() calls reap() -> vTaskDelete(victim)
        vTaskSuspend(nullptr);
    }

    bool TaskImpl::start(void* arg) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Task::start: cannot be called from ISR");
        QNO_CHECK_CRITICAL(fn_ != nullptr, "Task::start: task function is null", false);
        QNO_CHECK_CRITICAL(tcb_ != nullptr && stack_ != nullptr && stack_depth_ >= configMINIMAL_STACK_SIZE,
                           "Task::start: invalid static task storage", false);
        QNO_CHECK_CRITICAL(priority_ < configMAX_PRIORITIES, "Task::start: priority exceeds configMAX_PRIORITIES", false);
        if (fn_ == nullptr || tcb_ == nullptr || stack_ == nullptr || stack_depth_ < configMINIMAL_STACK_SIZE || priority_ >= configMAX_PRIORITIES) {
            return false;
        }

        if (running_.load(std::memory_order_acquire)) return false;

        //reap any previously finished parked TCB before reusing static tcb_/stack_
        reap();

        if (!sem_init_) {
            done_sem_.init(1U, 0U);
            sem_init_ = true;
        } else {
            (void)done_sem_.wait(NO_WAIT);
        }

        arg_ = arg;
        stop_requested_.store(false, std::memory_order_release);
        running_.store(true, std::memory_order_release);

        vTaskSuspendAll();
        TaskHandle_t h = xTaskCreateStatic(
            trampoline,
            name_,
            static_cast<uint32_t>(stack_depth_),
            this,
            priority_,
            stack_,
            tcb_
        );
        if (h != nullptr) {
            handle_ = h;
            registerActive();
        } else {
            running_.store(false, std::memory_order_release);
        }
        (void)xTaskResumeAll();

        return h != nullptr;
    }

    bool TaskImpl::join(int32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Task::join: cannot be called from ISR");
        if (handle_ == xTaskGetCurrentTaskHandle() && handle_ != nullptr) return false;

        if (running_.load(std::memory_order_acquire)) {
            if (!sem_init_ || !done_sem_.wait(timeout_ms)) return false;
        }
        reap();
        return true;
    }

    bool TaskImpl::stop(int32_t timeout_ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Task::stop: cannot be called from ISR");
        if (handle_ == xTaskGetCurrentTaskHandle() && handle_ != nullptr) {
            stop_requested_.store(true, std::memory_order_release);
            return false;
        }

        if (running_.load(std::memory_order_acquire)) {
            stop_requested_.store(true, std::memory_order_release);
            if (timeout_ms > 0 && sem_init_) {
                (void)done_sem_.wait(timeout_ms);
            }
        }
        reap();
        return true;
    }

    void TaskImpl::teardown() {
        if (handle_ != nullptr || running_.load(std::memory_order_acquire)) {
            (void)stop(DEFAULT_STOP_TIMEOUT_MS);
        }
    }

    bool TaskImpl::isRunning() const {
        return running_.load(std::memory_order_acquire);
    }

    void TaskImpl::suspend() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Task::suspend: cannot be called from ISR");
        TaskHandle_t h = nullptr;
        taskENTER_CRITICAL();
        h = handle_;
        taskEXIT_CRITICAL();
        if (h != nullptr) vTaskSuspend(h);
    }

    void TaskImpl::resume() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "Task::resume: cannot be called from ISR");
        TaskHandle_t h = nullptr;
        taskENTER_CRITICAL();
        h = handle_;
        taskEXIT_CRITICAL();
        if (h != nullptr) vTaskResume(h);
    }

    size_t TaskImpl::stackHighWaterMark() const {
        TaskHandle_t h = nullptr;
        taskENTER_CRITICAL();
        h = handle_;
        taskEXIT_CRITICAL();
        if (h == nullptr) return 0U;
        return static_cast<size_t>(uxTaskGetStackHighWaterMark(h)) * sizeof(StackType_t);
    }

    TaskHandle_t TaskImpl::nativeHandle() const {
        TaskHandle_t h = nullptr;
        taskENTER_CRITICAL();
        h = handle_;
        taskEXIT_CRITICAL();
        return h;
    }
}

namespace QNO::ThisTask {
    void sleep(uint32_t ms) {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "ThisTask::sleep: cannot be called from ISR");
        vTaskDelay(pdMS_TO_TICKS(ms));
    }

    void yield() {
        QNO_CHECK_FATAL(__get_IPSR() == 0U, "ThisTask::yield: cannot be called from ISR");
        taskYIELD();
    }

    bool shouldStop() {
        return detail::TaskImpl::currentShouldStop();
    }

    size_t stackHighWaterMark() {
        return static_cast<size_t>(uxTaskGetStackHighWaterMark(nullptr)) * sizeof(StackType_t);
    }
}

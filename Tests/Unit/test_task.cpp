#include "doctest.h"
#include "fake_state.hpp"
#include "qno_task.hpp"

using namespace QNO;

TEST_CASE("Task::start runs one-shot function via trampoline, signals join, and allows restart") {
    fake_hw.reset();

    int counter = 0;
    Task<1024> job("oneshot", [](void* arg) {
        *static_cast<int*>(arg) += 42;
    }, TaskPriority::NORMAL);

    CHECK_FALSE(job.isRunning());
    CHECK(job.start(&counter));
    CHECK(job.isRunning());
    CHECK(fake_hw.tasks_created == 1);
    CHECK_FALSE(job.start(&counter)); //already running

    //simulate scheduler running the spawned task trampoline to completion
    fake_hw.on_sem_wait = []() {
        fake_hw.on_sem_wait = nullptr;
        fake_hw.runLastTask();
    };
    CHECK(job.join(100));
    CHECK_FALSE(job.isRunning());
    CHECK(counter == 42);
    CHECK(fake_hw.tasks_deleted == 1);

    //restartable after clean exit
    CHECK(job.start(&counter));
    fake_hw.runLastTask();
    CHECK(counter == 84);
    CHECK_FALSE(job.isRunning());
}

TEST_CASE("Task::stop triggers ThisTask::shouldStop() for cooperative exit") {
    fake_hw.reset();

    bool saw_stop_flag = false;
    Task<2048> worker("coop", [](void* arg) {
        *static_cast<bool*>(arg) = ThisTask::shouldStop();
    });

    CHECK(worker.start(&saw_stop_flag));

    //when stop() waits on done_sem_, run worker; it should observe shouldStop() == true and exit cleanly
    fake_hw.on_sem_wait = []() {
        fake_hw.on_sem_wait = nullptr;
        fake_hw.runLastTask();
    };
    CHECK(worker.stop(100));
    CHECK(saw_stop_flag);
    CHECK_FALSE(worker.isRunning());
    CHECK(fake_hw.tasks_deleted == 1); //deleted itself in trampoline, not double-deleted
}

TEST_CASE("Task::stop force-deletes uncooperative task and ~Task() cleans up via RAII") {
    fake_hw.reset();

    {
        Task<> stuck("stuck", [](void*) {});
        CHECK(stuck.start());
        CHECK(stuck.isRunning());
        CHECK(stuck.stackHighWaterMark() == fake_hw.stack_high_water_words * sizeof(StackType_t));

        stuck.suspend();
        stuck.resume();
        CHECK(fake_hw.tasks_suspended == 1);
        CHECK(fake_hw.tasks_resumed == 1);
        //goes out of scope while still running -> ~Task() calls stop() -> force-deletes victim
    }

    CHECK(fake_hw.tasks_deleted == 1);
}

TEST_CASE("ThisTask helpers forward sleep, yield, and stackHighWaterMark") {
    fake_hw.reset();

    ThisTask::sleep(25U);
    CHECK(fake_hw.last_delay_ticks == 25U);

    ThisTask::yield();
    CHECK(fake_hw.task_yield_calls == 1);

    fake_hw.stack_high_water_words = 128U;
    CHECK(ThisTask::stackHighWaterMark() == 128U * sizeof(StackType_t));
    CHECK_FALSE(ThisTask::shouldStop());
}

#include "doctest.h"
#include "fake_state.hpp"
#include "qno_lock.hpp"

TEST_CASE("Mutex basic lifecycle, LockGuard, and access helper") {
    fake_hw.reset();

    QNO::Mutex mtx{};
    mtx.init();

    CHECK(mtx.lock(QNO::NO_WAIT));
    CHECK_FALSE(mtx.lock(QNO::NO_WAIT));
    CHECK(mtx.unlock());

    {
        QNO::LockGuard guard(mtx);
        CHECK(static_cast<bool>(guard));
        CHECK_FALSE(mtx.lock(QNO::NO_WAIT));
    }
    // Automatically unlocked on scope exit
    CHECK(mtx.lock(QNO::NO_WAIT));
    CHECK(mtx.unlock());

    int counter = 0;
    CHECK(mtx.access([&]() { counter = 42; }));
    CHECK(counter == 42);
    CHECK(mtx.lock(QNO::NO_WAIT));
    CHECK(mtx.unlock());
    CHECK(fake_hw.warnings.empty());
    CHECK(fake_hw.criticals.empty());
}

TEST_CASE("Mutex runtime checks catch uninitialized and ISR misuse") {
    fake_hw.reset();

    QNO::Mutex uninit{};
    CHECK_THROWS_AS(uninit.lock(), FakeFatalException);
    CHECK_THROWS_AS(uninit.unlock(), FakeFatalException);

    QNO::Mutex mtx{};
    mtx.init();

    fake_hw.ipsr = 16U; // simulate ISR context
    CHECK_THROWS_AS(mtx.lock(), FakeFatalException);
    CHECK_THROWS_AS(mtx.unlock(), FakeFatalException);

    QNO::Mutex isr_mtx{};
    CHECK_THROWS_AS(isr_mtx.init(), FakeFatalException);
}

TEST_CASE("Semaphore binary, counting, clamping, and ISR guards") {
    fake_hw.reset();

    // Binary semaphore starting empty
    QNO::Semaphore bin{};
    bin.init(1U, 0U);
    CHECK_FALSE(bin.wait(QNO::NO_WAIT));
    CHECK(bin.post());
    CHECK(bin.wait(QNO::NO_WAIT));
    CHECK_FALSE(bin.wait(QNO::NO_WAIT));

    // Counting semaphore with clamped initial_count
    QNO::Semaphore cnt{};
    cnt.init(3U, 5U);
    CHECK(fake_hw.warnings.size() == 1U);
    CHECK(cnt.wait(QNO::NO_WAIT));
    CHECK(cnt.wait(QNO::NO_WAIT));
    CHECK(cnt.wait(QNO::NO_WAIT));
    CHECK_FALSE(cnt.wait(QNO::NO_WAIT));

    // ISR-only methods outside ISR must trigger FATAL
    CHECK_THROWS_AS(cnt.postFromISR(), FakeFatalException);
    CHECK_THROWS_AS(cnt.waitFromISR(), FakeFatalException);

    // Inside ISR: FromISR succeeds, task-only wait/post triggers FATAL
    fake_hw.ipsr = 20U;
    CHECK(cnt.postFromISR());
    CHECK(cnt.waitFromISR());
    CHECK_FALSE(cnt.waitFromISR());
    CHECK_THROWS_AS(cnt.wait(), FakeFatalException);
    CHECK_THROWS_AS(cnt.post(), FakeFatalException);

    // Invalid max_count == 0
    fake_hw.ipsr = 0U;
    QNO::Semaphore bad{};
    CHECK_THROWS_AS(bad.init(0U, 0U), FakeFatalException);
}

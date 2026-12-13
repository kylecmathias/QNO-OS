#include "doctest.h"
#include "fake_state.hpp"
#include "qno_sys.hpp"

struct QnoFaultFrame {
    uint32_t r0, r1, r2, r3, r12, lr, pc, xpsr;
};

extern "C" [[noreturn]] void qno_fault_dump(const QnoFaultFrame* frame, uint32_t exc_return);

TEST_CASE("Sys getResetReason warns before init, init decodes RCC->CSR and enables fault traps") {
    fake_hw.reset();

    CHECK(QNO::Sys::getResetReason() == QNO::Sys::ResetReason::UNKNOWN);
    CHECK(fake_hw.warnings.size() == 1U);

    // Simulate software reset (STM32 sets PINRSTF alongside SFTRSTF; SFTRSTF must win)
    fake_hw.clearLogs();
    RCC->CSR = RCC_CSR_SFTRSTF | RCC_CSR_PINRSTF;

    QNO::Sys::init();

    CHECK(QNO::Sys::getResetReason() == QNO::Sys::ResetReason::SOFTWARE);
    CHECK((RCC->CSR & RCC_CSR_RMVF) != 0U);
    CHECK((SCB->SHCSR & SCB_SHCSR_MEMFAULTENA_Msk) != 0U);
    CHECK((SCB->SHCSR & SCB_SHCSR_BUSFAULTENA_Msk) != 0U);
    CHECK((SCB->SHCSR & SCB_SHCSR_USGFAULTENA_Msk) != 0U);
    CHECK((SCB->CCR & SCB_CCR_DIV_0_TRP_Msk) != 0U);
    CHECK(fake_hw.warnings.empty());
}

TEST_CASE("Sys heap stats, stack high-water mark, unique ID, and reset") {
    fake_hw.reset();
    QNO::Sys::init();

    fake_hw.free_heap_bytes = 40960U;
    fake_hw.min_ever_heap_bytes = 24576U;
    const auto heap = QNO::Sys::getHeapStats();
    CHECK(heap.free_bytes == 40960U);
    CHECK(heap.min_ever_free_bytes == 24576U);

    // 256 words * 4 bytes = 1024 bytes
    fake_hw.stack_high_water_words = 256U;
    CHECK(QNO::Sys::getCurrentTaskStackHighWaterMark() == 1024U);

    // Rejects ISR and pre-scheduler calls
    fake_hw.ipsr = 12U;
    CHECK(QNO::Sys::getCurrentTaskStackHighWaterMark() == 0U);
    fake_hw.ipsr = 0U;
    fake_hw.scheduler_state = taskSCHEDULER_NOT_STARTED;
    CHECK(QNO::Sys::getCurrentTaskStackHighWaterMark() == 0U);
    CHECK(fake_hw.criticals.size() == 2U);

    const auto uid = QNO::Sys::getUniqueID();
    CHECK(uid[0] == 0x11223344U);
    CHECK(uid[1] == 0x55667788U);
    CHECK(uid[2] == 0x99AABBCCU);

    CHECK_THROWS_AS(QNO::Sys::reset(), FakeResetException);
    CHECK(fake_hw.reset_called);
}

TEST_CASE("Sys qno_fault_dump formats UsageFault frame, BFAR, task name, and halts") {
    fake_hw.reset();
    QNO::Sys::init();

    fake_hw.current_task_name = "motor_ctrl";
    SCB->ICSR = 6U; // UsageFault
    SCB->CFSR = SCB_CFSR_DIVBYZERO_Msk | SCB_CFSR_BFARVALID_Msk;
    SCB->HFSR = 0x40000000U;
    SCB->BFAR = 0xDEADBEEFU;

    const QnoFaultFrame frame{
        .r0 = 0x11111111U,
        .r1 = 0x22222222U,
        .r2 = 0x33333333U,
        .r3 = 0x44444444U,
        .r12 = 0x55555555U,
        .lr = 0x08005678U,
        .pc = 0x08001234U,
        .xpsr = 0x61000000U
    };

    // EXC_RETURN bit 2 set (0xFFFFFFFD) -> PSP
    CHECK_THROWS_AS(qno_fault_dump(&frame, 0xFFFFFFFDU), FakeHaltException);
    CHECK(fake_hw.irq_disabled);
    CHECK(fake_hw.panic_output.find("UsageFault") != std::string::npos);
    CHECK(fake_hw.panic_output.find("(PSP)") != std::string::npos);
    CHECK(fake_hw.panic_output.find("motor_ctrl") != std::string::npos);
    CHECK(fake_hw.panic_output.find("0x08001234") != std::string::npos);
    CHECK(fake_hw.panic_output.find("0x08005678") != std::string::npos);
    CHECK(fake_hw.panic_output.find("0xDEADBEEF") != std::string::npos);
    CHECK(fake_hw.panic_output.find("DIVBYZERO") != std::string::npos);
}

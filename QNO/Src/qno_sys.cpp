#include "qno_sys.hpp"
#include "qno_hooks.hpp"
#include "qno_logging.hpp"

#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#include "stm32u5xx_hal.h"

namespace {
    QNO::Sys::ResetReason boot_reset_reason = QNO::Sys::ResetReason::UNKNOWN;
    bool initialized = false;

    const char* faultNameFromVect(uint32_t vect_active) {
        switch (vect_active) {
            case 3U: return "HardFault";
            case 4U: return "MemManage";
            case 5U: return "BusFault";
            case 6U: return "UsageFault";
            default: return "Fault";
        }
    }

    void printCfsrReasons(uint32_t cfsr) {
        if (cfsr == 0U) return;

        QNO::Panic::puts("[QNO FAULT] Flags:");
        if (cfsr & SCB_CFSR_IACCVIOL_Msk)   QNO::Panic::puts(" IACCVIOL");
        if (cfsr & SCB_CFSR_DACCVIOL_Msk)   QNO::Panic::puts(" DACCVIOL");
        if (cfsr & SCB_CFSR_MUNSTKERR_Msk)  QNO::Panic::puts(" MUNSTKERR");
        if (cfsr & SCB_CFSR_MSTKERR_Msk)    QNO::Panic::puts(" MSTKERR");
        if (cfsr & SCB_CFSR_IBUSERR_Msk)    QNO::Panic::puts(" IBUSERR");
        if (cfsr & SCB_CFSR_PRECISERR_Msk)  QNO::Panic::puts(" PRECISERR");
        if (cfsr & SCB_CFSR_IMPRECISERR_Msk) QNO::Panic::puts(" IMPRECISERR");
        if (cfsr & SCB_CFSR_UNSTKERR_Msk)   QNO::Panic::puts(" UNSTKERR");
        if (cfsr & SCB_CFSR_STKERR_Msk)     QNO::Panic::puts(" STKERR");
        if (cfsr & SCB_CFSR_UNDEFINSTR_Msk) QNO::Panic::puts(" UNDEFINSTR");
        if (cfsr & SCB_CFSR_INVSTATE_Msk)   QNO::Panic::puts(" INVSTATE");
        if (cfsr & SCB_CFSR_INVPC_Msk)      QNO::Panic::puts(" INVPC");
        if (cfsr & SCB_CFSR_NOCP_Msk)       QNO::Panic::puts(" NOCP");
        if (cfsr & SCB_CFSR_STKOF_Msk)      QNO::Panic::puts(" STKOF");
        if (cfsr & SCB_CFSR_UNALIGNED_Msk)  QNO::Panic::puts(" UNALIGNED");
        if (cfsr & SCB_CFSR_DIVBYZERO_Msk)  QNO::Panic::puts(" DIVBYZERO");
        QNO::Panic::puts("\n");
    }

    QNO::Sys::ResetReason decodeResetReason(uint32_t csr) {
        if (csr & RCC_CSR_LPWRRSTF)                      return QNO::Sys::ResetReason::LOW_POWER;
        if (csr & (RCC_CSR_WWDGRSTF | RCC_CSR_IWDGRSTF)) return QNO::Sys::ResetReason::WATCHDOG;
        if (csr & RCC_CSR_SFTRSTF)                       return QNO::Sys::ResetReason::SOFTWARE;
        if (csr & RCC_CSR_BORRSTF)                       return QNO::Sys::ResetReason::POWER_ON;
        if (csr & RCC_CSR_PINRSTF)                       return QNO::Sys::ResetReason::PIN;
        return QNO::Sys::ResetReason::UNKNOWN;
    }
}

struct QnoFaultFrame {
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t lr;
    uint32_t pc;
    uint32_t xpsr;
};

static_assert(sizeof(QnoFaultFrame) == 32U, "QnoFaultFrame must match 8-word Cortex-M exception frame");

extern "C" __attribute__((used, noreturn)) void qno_fault_dump(const QnoFaultFrame* frame, uint32_t exc_return) {
    __disable_irq();

    const uint32_t vect_active = SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk;
    const uint32_t cfsr = SCB->CFSR;
    const uint32_t hfsr = SCB->HFSR;
    const uint32_t bfar = SCB->BFAR;
    const uint32_t mmfar = SCB->MMFAR;

    QNO::Panic::puts("\n[QNO FAULT] ");
    QNO::Panic::puts(faultNameFromVect(vect_active));
    QNO::Panic::puts(" (");
    QNO::Panic::puts(((exc_return & 0x4U) != 0U) ? "PSP" : "MSP");
    QNO::Panic::puts(")");

    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        QNO::Panic::puts(" in task: ");
        QNO::Panic::putsBounded(pcTaskGetName(nullptr), configMAX_TASK_NAME_LEN);
    }
    QNO::Panic::puts("\n");

    if (frame != nullptr) {
        QNO::Panic::puts("  PC   = "); QNO::Panic::putHex(frame->pc);
        QNO::Panic::puts("  LR   = "); QNO::Panic::putHex(frame->lr);
        QNO::Panic::puts("  xPSR = "); QNO::Panic::putHex(frame->xpsr);
        QNO::Panic::puts("\n");

        QNO::Panic::puts("  R0   = "); QNO::Panic::putHex(frame->r0);
        QNO::Panic::puts("  R1   = "); QNO::Panic::putHex(frame->r1);
        QNO::Panic::puts("  R2   = "); QNO::Panic::putHex(frame->r2);
        QNO::Panic::puts("\n");

        QNO::Panic::puts("  R3   = "); QNO::Panic::putHex(frame->r3);
        QNO::Panic::puts("  R12  = "); QNO::Panic::putHex(frame->r12);
        QNO::Panic::puts("  SP   = "); QNO::Panic::putHex(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(frame)));
        QNO::Panic::puts("\n");
    }

    QNO::Panic::puts("  CFSR = "); QNO::Panic::putHex(cfsr);
    QNO::Panic::puts("  HFSR = "); QNO::Panic::putHex(hfsr);
    QNO::Panic::puts("\n");

    if ((cfsr & SCB_CFSR_BFARVALID_Msk) != 0U) {
        QNO::Panic::puts("  BFAR = "); QNO::Panic::putHex(bfar);
        QNO::Panic::puts("\n");
    }
    if ((cfsr & SCB_CFSR_MMARVALID_Msk) != 0U) {
        QNO::Panic::puts("  MMFAR= "); QNO::Panic::putHex(mmfar);
        QNO::Panic::puts("\n");
    }

    printCfsrReasons(cfsr);
    QNO::Panic::halt();
}

#if defined(__arm__) || defined(__thumb__)
extern "C" __attribute__((naked)) void HardFault_Handler(void) {
    __asm volatile(
        "tst lr, #4         \n"
        "ite eq             \n"
        "mrseq r0, msp      \n"
        "mrsne r0, psp      \n"
        "mov r1, lr         \n"
        "b qno_fault_dump   \n"
    );
}

extern "C" void MemManage_Handler(void)  __attribute__((alias("HardFault_Handler")));
extern "C" void BusFault_Handler(void)   __attribute__((alias("HardFault_Handler")));
extern "C" void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler")));
#endif /* #if defined(__arm__) || defined(__thumb__) */

namespace QNO::Sys {
    void init() {
        if (initialized) return;

        boot_reset_reason = decodeResetReason(RCC->CSR);
        RCC->CSR |= RCC_CSR_RMVF;

        SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
        SCB->CCR   |= SCB_CCR_DIV_0_TRP_Msk;

        // FreeRTOS heap_4 lazily initializes xFreeBytesRemaining on the first pvPortMalloc().
        // Prime it once here so getHeapStats() reports real free bytes even for static-only boots.
        if (void* probe = pvPortMalloc(1U); probe != nullptr) {
            vPortFree(probe);
            xPortResetHeapMinimumEverFreeHeapSize();
        }

        initialized = true;
    }

    HeapStats getHeapStats() {
        return {
            .free_bytes = xPortGetFreeHeapSize(),
            .min_ever_free_bytes = xPortGetMinimumEverFreeHeapSize()
        };
    }

    size_t getCurrentTaskStackHighWaterMark() {
        QNO_CHECK_CRITICAL(__get_IPSR() == 0U, "Sys::getCurrentTaskStackHighWaterMark: cannot be called from ISR", 0U);
        QNO_CHECK_CRITICAL(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED, "Sys::getCurrentTaskStackHighWaterMark: scheduler not started", 0U);
        return static_cast<size_t>(uxTaskGetStackHighWaterMark(nullptr)) * sizeof(StackType_t);
    }

    ResetReason getResetReason() {
        QNO_CHECK_WARN(initialized, "Sys::getResetReason: called before Sys::init");
        return boot_reset_reason;
    }

    std::array<uint32_t, 3> getUniqueID() {
        return { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };
    }

    [[noreturn]] void reset() {
        NVIC_SystemReset();
        for (;;) {}
    }
}

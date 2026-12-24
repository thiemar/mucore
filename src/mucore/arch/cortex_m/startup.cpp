// Cortex-M23, Cortex-M4F and Cortex-M7 reset startup and vector table.
#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"

extern "C" {
extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
#if (__CORTEX_M == 7)
extern uint32_t _sbss_axi, _ebss_axi;
extern uint32_t _sitcm, _stext_itcm, _etext_itcm;
extern uint32_t _sdma, _edma;
#endif
extern void (*__preinit_array_start[])();
extern void (*__preinit_array_end[])();
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();
int main();
[[noreturn]] void Reset_Handler();
void Default_Handler();
}

namespace {

void copy(uint32_t* dst, const uint32_t* end, const uint32_t* src) {
  while (dst < end) *dst++ = *src++;
}

void zero(uint32_t* dst, const uint32_t* end) {
  while (dst < end) *dst++ = 0U;
}

#if (__CORTEX_M == 7)
// GCC makes calls to memcpy() and memset() of the loops above, and an
// application may have put both in ITCM. So ITCM is filled before them, by a
// loop that stays one: its accesses are volatile.
void fill_itcm() {
  const volatile uint32_t* src = &_sitcm;
  for (volatile uint32_t* dst = &_stext_itcm; dst < &_etext_itcm; dst++) {
    *dst = *src++;
  }
  __DSB();
  __ISB();
}
#endif

#if (__CORTEX_M == 7)
// Mark the .dma section as Normal, Non-cacheable, Shareable so DMA/IDMA
// buffers require no explicit cache maintenance.
void mpu_dma_region() {
  const auto base = reinterpret_cast<uint32_t>(&_sdma);
  const auto size = reinterpret_cast<uint32_t>(&_edma) - base;
  if (size == 0U) return;
  uint32_t log2 = 5U;
  while ((1U << log2) < size) log2++;
  MPU->CTRL = 0U;
  MPU->RNR = 0U;
  MPU->RBAR = base;
  MPU->RASR = (0U << MPU_RASR_XN_Pos) | (3U << MPU_RASR_AP_Pos) |
              (1U << MPU_RASR_TEX_Pos) | (1U << MPU_RASR_S_Pos) |
              (0U << MPU_RASR_C_Pos) | (0U << MPU_RASR_B_Pos) |
              ((log2 - 1U) << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk;
  MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
  __DSB();
  __ISB();
}
#endif

}  // namespace

extern "C" [[noreturn]] void Reset_Handler() {
#if (__FPU_PRESENT == 1)
  SCB->CPACR |= (3UL << 20) | (3UL << 22);
  __DSB();
  __ISB();
#endif
#if (__CORTEX_M == 7)
  fill_itcm();
#endif
  copy(&_sdata, &_edata, &_sidata);
  zero(&_sbss, &_ebss);
#if (__CORTEX_M == 7)
  zero(&_sbss_axi, &_ebss_axi);
#endif

  mucore::fault::check_previous();
  mucore::irq::init();

#if (__CORTEX_M != 23)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if (__CORTEX_M == 7)
  DWT->LAR = 0xC5ACCE55U;
#endif
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

#if (__CORTEX_M == 7)
  mpu_dma_region();
  SCB_EnableICache();
  SCB_EnableDCache();
#endif

#if (__CORTEX_M != 23)
  SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                SCB_SHCSR_USGFAULTENA_Msk;
  SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;
#endif

  for (auto f = __preinit_array_start; f < __preinit_array_end; f++) (*f)();
  for (auto f = __init_array_start; f < __init_array_end; f++) (*f)();
  main();
  NVIC_SystemReset();
}

#if (__CORTEX_M == 23)
extern "C" __attribute__((naked)) void Default_Handler() {
  __asm volatile("ldr r0, =hard_fault_entry\n bx r0");
}
#else
extern "C" void Default_Handler() {
  __disable_irq();
  mucore::fault::mucore_on_fault();
  NVIC_SystemReset();
}
#endif

extern "C" void NMI_Handler()
    __attribute__((weak, nothrow, alias("Default_Handler")));
extern "C" void SVC_Handler()
    __attribute__((weak, nothrow, alias("Default_Handler")));
extern "C" void DebugMon_Handler()
    __attribute__((weak, nothrow, alias("Default_Handler")));
extern "C" void PendSV_Handler()
    __attribute__((weak, nothrow, alias("Default_Handler")));
extern "C" void SysTick_Handler()
    __attribute__((weak, nothrow, alias("Default_Handler")));

using Vector = void (*)();

extern "C" __attribute__((section(".isr_vector"), used))
const Vector vector_table[16] = {
    reinterpret_cast<Vector>(&_estack),
    Reset_Handler,
    NMI_Handler,
    mucore::fault::hard_fault_entry,
#if (__CORTEX_M == 23)
    nullptr,
    nullptr,
    nullptr,
#else
    mucore::fault::mem_manage_entry,
    mucore::fault::bus_fault_entry,
    mucore::fault::usage_fault_entry,
#endif
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    SVC_Handler,
#if (__CORTEX_M == 23)
    nullptr,
#else
    DebugMon_Handler,
#endif
    nullptr,
    PendSV_Handler,
    SysTick_Handler,
};

// No heap allocation: fail _sbrk so accidental malloc cannot collide with the
// stack.
extern "C" void* _sbrk(int) { return reinterpret_cast<void*>(-1); }

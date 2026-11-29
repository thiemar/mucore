#include "mucore/arch/cortex_m/fault.hpp"

#include "cmsis_device.h"

namespace mucore::fault {

namespace {

constexpr uint32_t magic_value = 0xFA017EC0U;
__attribute__((section(".noinit"))) Record retained;
Record previous;
bool have_previous = false;

}  // namespace

extern "C" __attribute__((weak)) void mucore_on_fault() {}

extern "C" [[noreturn]] __attribute__((used)) void fault_record(
    const uint32_t* frame, uint32_t type) {
  mucore_on_fault();
  const uint32_t count =
      retained.magic == magic_value ? retained.count + 1U : 1U;
  const uint32_t pc = frame != nullptr ? frame[6] : 0U;
  const uint32_t lr = frame != nullptr ? frame[5] : 0U;
  const uint32_t psr = frame != nullptr ? frame[7] : 0U;
  retained = Record{magic_value, type,      pc,
                    lr,          psr,       reinterpret_cast<uint32_t>(frame),
                    SCB->CFSR,   SCB->HFSR, SCB->MMFAR,
                    SCB->BFAR,   count};
  __DSB();
#if (__CORTEX_M == 7)
  SCB_CleanDCache();
#endif
  NVIC_SystemReset();
}

#define MUCORE_FAULT_ENTRY(name, type)            \
  extern "C" __attribute__((naked)) void name() { \
    __asm volatile(                               \
        "cpsid i\n"                               \
        "tst lr, #4\n"                            \
        "ite eq\n"                                \
        "mrseq r0, msp\n"                         \
        "mrsne r0, psp\n"                         \
        "mov r1, #" #type                         \
        "\n"                                      \
        "ldr r2, =_ebss\n"                        \
        "cmp r0, r2\n"                            \
        "blo 1f\n"                                \
        "ldr r2, =_estack\n"                      \
        "sub r2, r2, #32\n"                       \
        "cmp r0, r2\n"                            \
        "bls 2f\n"                                \
        "1:\n"                                    \
        "ldr r2, =_estack\n"                      \
        "mov sp, r2\n"                            \
        "movs r0, #0\n"                           \
        "2:\n"                                    \
        "b fault_record\n"                        \
        ".ltorg\n");                              \
  }

MUCORE_FAULT_ENTRY(hard_fault_entry, 3)
MUCORE_FAULT_ENTRY(mem_manage_entry, 4)
MUCORE_FAULT_ENTRY(bus_fault_entry, 5)
MUCORE_FAULT_ENTRY(usage_fault_entry, 6)

void check_previous() {
  if (retained.magic == magic_value && retained.type != 0U) {
    previous = retained;
    have_previous = true;
    retained.type = 0U;
  } else if (retained.magic != magic_value) {
    retained = Record{magic_value, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  }
}

const Record* last() { return have_previous ? &previous : nullptr; }

}  // namespace mucore::fault

extern "C" [[noreturn]] __attribute__((used, noinline)) void __assert_func(
    const char*, int, const char*, const char*) {
  __builtin_trap();
}

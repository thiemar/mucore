#include "mucore/arch/cortex_m/fault.hpp"

#include "cmsis_device.h"

namespace mucore::fault {

namespace {

constexpr uint32_t magic_value = 0xFA017EC0U;
__attribute__((section(".noinit"))) Record retained;
Record previous;
bool have_previous = false;
volatile uint32_t g_guard_active = 0U;
volatile uint32_t g_guard_faulted = 0U;
volatile uint32_t g_recorded = 0U;  // magic_value once `retained` is valid

}  // namespace

extern "C" {
uint32_t mucore_guarded_load_u32_asm(const volatile uint32_t* addr,
                                     uint32_t* out);
extern const uint8_t mucore_guarded_load_start[];
extern const uint8_t mucore_guarded_load_end[];
extern const uint8_t mucore_guarded_load_recover[];
}

__asm__(
    ".syntax unified\n"
    ".thumb\n"
    ".section .text.mucore_guarded_load_u32_asm,\"ax\",%progbits\n"
    ".global mucore_guarded_load_u32_asm\n"
    ".type mucore_guarded_load_u32_asm, %function\n"
    ".global mucore_guarded_load_start\n"
    ".global mucore_guarded_load_end\n"
    ".global mucore_guarded_load_recover\n"
    "mucore_guarded_load_u32_asm:\n"
    "  dsb\n"
    "mucore_guarded_load_start:\n"
    "  ldr r2, [r0]\n"
    "  dsb\n"
    "  isb\n"
    "mucore_guarded_load_end:\n"
    "  str r2, [r1]\n"
    "  movs r0, #1\n"
    "  bx lr\n"
    "mucore_guarded_load_recover:\n"
    "  movs r0, #0\n"
    "  bx lr\n"
    ".size mucore_guarded_load_u32_asm, .-mucore_guarded_load_u32_asm\n");

extern "C" __attribute__((used)) uint32_t
mucore_try_recover_guarded_fault(uint32_t* frame, uint32_t type) {
  if (frame == nullptr || g_guard_active == 0U) {
    return 0U;
  }
  const uintptr_t pc = static_cast<uintptr_t>(frame[6]) & ~uintptr_t{1U};
  const uintptr_t lo =
      reinterpret_cast<uintptr_t>(mucore_guarded_load_start) & ~uintptr_t{1U};
#if (__CORTEX_M == 23)
  // Baseline has no configurable fault status. Only the exact guarded load
  // can recover, and only from a synchronous HardFault on that instruction.
  if (type != 3U || pc != lo) return 0U;
#else
  const uint32_t cfsr = SCB->CFSR;
  const uint32_t bus_err_mask =
      SCB_CFSR_PRECISERR_Msk | SCB_CFSR_IMPRECISERR_Msk;
  if ((cfsr & bus_err_mask) == 0U) {
    return 0U;
  }
  if (type == 3U && (SCB->HFSR & SCB_HFSR_FORCED_Msk) == 0U) {
    return 0U;
  }
  const uintptr_t hi =
      reinterpret_cast<uintptr_t>(mucore_guarded_load_end) & ~uintptr_t{1U};
  if (pc < lo || pc > hi) {
    return 0U;
  }
  SCB->CFSR = cfsr & SCB_CFSR_BUSFAULTSR_Msk;
  if (type == 3U) {
    SCB->HFSR = SCB_HFSR_FORCED_Msk;
  }
#endif
  g_guard_faulted = 1U;
  frame[6] = static_cast<uint32_t>(
      reinterpret_cast<uintptr_t>(mucore_guarded_load_recover) &
      ~uintptr_t{1U});
  __DSB();
  __ISB();
  return 1U;
}

bool guarded_read_u32(const volatile uint32_t* addr, uint32_t& out) {
  out = 0U;
  if (addr == nullptr) {
    return false;
  }
  g_guard_faulted = 0U;
  g_guard_active = 1U;
  __DSB();
  const uint32_t ok = mucore_guarded_load_u32_asm(addr, &out);
  g_guard_active = 0U;
  __DSB();
  if (ok == 0U || g_guard_faulted != 0U) {
    out = 0U;
    return false;
  }
  return true;
}

extern "C" __attribute__((weak)) void mucore_on_fault() {}

extern "C" [[noreturn]] __attribute__((used)) void fault_record(
    const uint32_t* frame, uint32_t type) {
  // A second fault, from the hook below: keep the first record.
  if (g_recorded == magic_value) NVIC_SystemReset();
  const uint32_t count =
      retained.magic == magic_value ? retained.count + 1U : 1U;
  const uint32_t pc = frame != nullptr ? frame[6] : 0U;
  const uint32_t lr = frame != nullptr ? frame[5] : 0U;
  const uint32_t psr = frame != nullptr ? frame[7] : 0U;
  retained =
      Record{magic_value, type, pc, lr, psr,  reinterpret_cast<uint32_t>(frame),
             0U,          0U,   0U, 0U, count};
#if (__CORTEX_M != 23)
  retained.cfsr = SCB->CFSR;
  retained.hfsr = SCB->HFSR;
  retained.mmfar = SCB->MMFAR;
  retained.bfar = SCB->BFAR;
#endif
  g_recorded = magic_value;
  __DSB();
#if (__CORTEX_M == 7)
  SCB_CleanDCache_by_Addr(&retained, sizeof(retained));
#endif
  mucore_on_fault();
#if (__CORTEX_M == 7)
  SCB_CleanDCache();
#endif
  NVIC_SystemReset();
}

#if (__CORTEX_M == 23)
extern "C" __attribute__((naked)) void hard_fault_entry() {
  // M23 stacks an eight-word basic frame. Exception handlers always run on
  // MSP, but the faulting context may have stacked its frame on PSP.
  __asm volatile(
      ".syntax unified\n"
      "mov r1, lr\n"
      "movs r2, #4\n"
      "tst r1, r2\n"
      "bne 1f\n"
      "mrs r0, msp\n"
      "b 2f\n"
      "1: mrs r0, psp\n"
      "2: ldr r2, =_ebss\n"
      "cmp r0, r2\n"
      "blo 3f\n"
      "ldr r3, =_estack\n"
      "mov r1, r3\n"
      "subs r1, #32\n"
      "cmp r0, r1\n"
      "bhi 3f\n"
      "movs r1, #3\n"
      "tst r0, r1\n"
      "bne 3f\n"
      "mrs r1, msp\n"
      "adds r2, #128\n"  // Reserve room for the C handler and recovery call.
      "cmp r1, r2\n"
      "blo 3f\n"
      "cmp r1, r3\n"
      "bhi 3f\n"
      "mrs r1, ipsr\n"
      "push {r0, lr}\n"
      "bl mucore_try_recover_guarded_fault\n"
      "cmp r0, #0\n"
      "pop {r0, r2}\n"
      "beq 4f\n"
      "bx r2\n"  // EXC_RETURN. Leave the interrupted context's PRIMASK intact.
      "3: ldr r2, =_estack\n"
      "mov sp, r2\n"
      "movs r0, #0\n"
      "4: cpsid i\n"
      "mrs r1, ipsr\n"
      "bl fault_record\n"
      ".ltorg\n");
}
#else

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

#define MUCORE_RECOVERABLE_FAULT_ENTRY(name, type) \
  extern "C" __attribute__((naked)) void name() {  \
    __asm volatile(                                \
        "tst lr, #4\n"                             \
        "ite eq\n"                                 \
        "mrseq r0, msp\n"                          \
        "mrsne r0, psp\n"                          \
        "ldr r2, =_ebss\n"                         \
        "cmp r0, r2\n"                             \
        "blo 1f\n"                                 \
        "ldr r2, =_estack\n"                       \
        "sub r2, r2, #32\n"                        \
        "cmp r0, r2\n"                             \
        "bhi 1f\n"                                 \
        "push {r0, lr}\n"                          \
        "mov r1, #" #type                          \
        "\n"                                       \
        "bl mucore_try_recover_guarded_fault\n"    \
        "cmp r0, #0\n"                             \
        "pop {r0, lr}\n"                           \
        "it ne\n"                                  \
        "bxne lr\n"                                \
        "cpsid i\n"                                \
        "mov r1, #" #type                          \
        "\n"                                       \
        "b fault_record\n"                         \
        "1:\n"                                     \
        "cpsid i\n"                                \
        "ldr r2, =_estack\n"                       \
        "mov sp, r2\n"                             \
        "movs r0, #0\n"                            \
        "mov r1, #" #type                          \
        "\n"                                       \
        "b fault_record\n"                         \
        ".ltorg\n");                               \
  }

MUCORE_RECOVERABLE_FAULT_ENTRY(hard_fault_entry, 3)
MUCORE_FAULT_ENTRY(mem_manage_entry, 4)
MUCORE_RECOVERABLE_FAULT_ENTRY(bus_fault_entry, 5)
MUCORE_FAULT_ENTRY(usage_fault_entry, 6)
#endif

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

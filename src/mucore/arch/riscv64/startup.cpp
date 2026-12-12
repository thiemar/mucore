// C906 (RV64) start-up after µBL (trap.S Reset_Handler has set the stack and
// turned the FPU on): copy .data, clear .bss, pick up the last fault, set up
// interrupts, run the constructors.
#include <cstdint>

#include "mucore/arch/riscv64/fault.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/hal/platform.hpp"

extern "C" {
extern uint64_t _sidata, _sdata, _edata;
extern uint64_t _sbss, _ebss;
// The linker script's names for the constructor tables (an ABI convention).
// NOLINTBEGIN(bugprone-reserved-identifier)
extern void (*__preinit_array_start[])();
extern void (*__preinit_array_end[])();
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();
// NOLINTEND(bugprone-reserved-identifier)
void mucore_riscv64_init();
[[noreturn]] void mucore_riscv64_main_returned();
}

namespace {

// Volatile, so these loops are never turned into calls to memcpy/memset before
// .data exists.
void copy_words(volatile uint64_t* dst, const uint64_t* end,
                const volatile uint64_t* src) {
  while (dst < end) *dst++ = *src++;
}

void zero_words(volatile uint64_t* dst, const uint64_t* end) {
  while (dst < end) *dst++ = 0U;
}

}  // namespace

extern "C" void mucore_riscv64_init() {
  copy_words(&_sdata, &_edata, &_sidata);
  zero_words(&_sbss, &_ebss);
  __asm volatile("fence rw, rw" ::: "memory");

  mucore::fault::check_previous();
  mucore::irq::init();

  for (auto f = __preinit_array_start; f < __preinit_array_end; f++) (*f)();
  for (auto f = __init_array_start; f < __init_array_end; f++) (*f)();
}

extern "C" [[noreturn]] void mucore_riscv64_main_returned() {
  mucore::platform::reset();
}

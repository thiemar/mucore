// C906 (RV64) runtime initialization (invoked by Reset_Handler in trap.S after
// stack and FPU setup): enables L1 D-cache, copies .data, clears .bss, checks
// previous fault state, initializes interrupts, and runs static constructors.
#include <cstdint>

#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/arch/riscv64/fault.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/hal/platform.hpp"

extern "C" {
extern uint64_t _sidata, _sdata, _edata;
extern uint64_t _sbss, _ebss;
// Linker-defined constructor array symbols (standard ABI).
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

// Volatile accesses prevent the compiler from replacing these loops with
// memcpy/memset calls before .data is initialized.
void copy_words(volatile uint64_t* dst, const uint64_t* end,
                const volatile uint64_t* src) {
  while (dst < end) *dst++ = *src++;
}

void zero_words(volatile uint64_t* dst, const uint64_t* end) {
  while (dst < end) *dst++ = 0U;
}

}  // namespace

extern "C" void mucore_riscv64_init() {
  mucore::cache::dcache_enable();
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

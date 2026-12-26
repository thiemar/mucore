#include "mucore/arch/riscv64/fault.hpp"

#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::fault {

namespace {

constexpr uint32_t kMagicValue = 0xFA017EC0U;
// Retained across small-core resets, and often across chip resets too.
__attribute__((section(".noinit"))) Record retained;
Record previous;
bool have_previous = false;
// Set by the first fault since startup.
volatile bool recording = false;

}  // namespace

extern "C" __attribute__((weak)) void mucore_on_fault() {}

// Called from trap.S exception_entry with interrupts masked and a valid stack.
// A second fault, in the hook or on the way to the reset, only resets: the
// record of the first one stands.
extern "C" [[noreturn]] __attribute__((used)) void mucore_riscv64_fault_record(
    uint64_t fault_sp, uint64_t fault_ra, uint64_t mepc, uint64_t mcause,
    uint64_t mtval, uint64_t mstatus) {
  if (recording) platform::reset();
  recording = true;
  const uint32_t count =
      retained.magic == kMagicValue ? retained.count + 1U : 1U;
  retained = Record{
      kMagicValue, static_cast<uint32_t>(mcause & 0x3FU) + 1U,
      mepc,        fault_ra,
      mstatus,     fault_sp,
      mcause,      mtval,
      count,
  };
  cache::dcache_clean(&retained, sizeof(retained));
  mucore_on_fault();
  platform::reset();
}

void check_previous() {
  if (retained.magic == kMagicValue && retained.type != 0U) {
    previous = retained;
    have_previous = true;
    retained.type = 0U;
  } else if (retained.magic != kMagicValue) {
    retained = Record{kMagicValue, 0, 0, 0, 0, 0, 0, 0, 0};
  }
  // A chip reset drops the D-cache but can leave the DDR as it was: without
  // this, the next start would report the same fault again.
  cache::dcache_clean(&retained, sizeof(retained));
}

const Record* last() { return have_previous ? &previous : nullptr; }

}  // namespace mucore::fault

// newlib's assert() hook (the name is the C library's).
// NOLINTBEGIN(bugprone-reserved-identifier)
extern "C" [[noreturn]] __attribute__((used, noinline)) void __assert_func(
    const char*, int, const char*, const char*) {
  __builtin_trap();
}
// NOLINTEND(bugprone-reserved-identifier)

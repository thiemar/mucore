#include "mucore/arch/riscv64/fault.hpp"

#include "mucore/hal/platform.hpp"

namespace mucore::fault {

namespace {

constexpr uint32_t kMagicValue = 0xFA017EC0U;
// .noinit: kept across the reset that follows a fault (the chip's reset keeps
// the RAM).
__attribute__((section(".noinit"))) Record retained;
Record previous;
bool have_previous = false;

}  // namespace

extern "C" __attribute__((weak)) void mucore_on_fault() {}

// trap.S exception_entry: interrupts off, a valid stack.
extern "C" [[noreturn]] __attribute__((used)) void mucore_riscv64_fault_record(
    uint64_t fault_sp, uint64_t fault_ra) {
  mucore_on_fault();
  uint64_t mepc = 0;
  uint64_t mcause = 0;
  uint64_t mtval = 0;
  uint64_t mstatus = 0;
  __asm volatile("csrr %0, mepc" : "=r"(mepc));
  __asm volatile("csrr %0, mcause" : "=r"(mcause));
  __asm volatile("csrr %0, mtval" : "=r"(mtval));
  __asm volatile("csrr %0, mstatus" : "=r"(mstatus));

  const uint32_t count =
      retained.magic == kMagicValue ? retained.count + 1U : 1U;
  retained = Record{
      kMagicValue, static_cast<uint32_t>(mcause & 0x3FU) + 1U,
      mepc,        fault_ra,
      mstatus,     fault_sp,
      mcause,      mtval,
      count,
  };
  __asm volatile("fence rw, rw" ::: "memory");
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

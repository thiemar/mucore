// Host test for the RV64 fault path (arch/riscv64/fault.cpp): the record is
// complete before mucore_on_fault() runs, and a fault in that hook resets at
// once and leaves the record alone.
#include <csetjmp>
#include <cstdint>

#include "check.hpp"
#include "mucore/arch/riscv64/fault.hpp"
#include "mucore/hal/platform.hpp"

namespace fault = mucore::fault;

// Called by exception_entry in trap.S.
extern "C" [[noreturn]] void mucore_riscv64_fault_record(
    uint64_t fault_sp, uint64_t fault_ra, uint64_t mepc, uint64_t mcause,
    uint64_t mtval, uint64_t mstatus);

namespace {

std::jmp_buf reset_vector;
unsigned hooks = 0;

bool first_fault_is_last() {
  const fault::Record* const r = fault::last();
  return r != nullptr && r->type == 6U && r->pc == 0x80001234U &&
         r->lr == 0x80005678U && r->psr == 0x1880U && r->sp == 0x8FFFF000U &&
         r->mcause == 5U && r->mtval == 0x44U && r->count == 1U;
}

}  // namespace

extern "C" void mucore_on_fault() {
  hooks++;
  // What the next start would find if the chip were reset now.
  fault::check_previous();
  CHECK(first_fault_is_last());
  mucore_riscv64_fault_record(1U, 2U, 3U, 4U, 5U, 6U);
}

void mucore::platform::reset() { std::longjmp(reset_vector, 1); }

int main() {
  fault::check_previous();
  CHECK(fault::last() == nullptr);
  if (setjmp(reset_vector) == 0) {
    mucore_riscv64_fault_record(0x8FFFF000U, 0x80005678U, 0x80001234U, 5U,
                                0x44U, 0x1880U);
  }
  CHECK(hooks == 1U);
  fault::check_previous();
  CHECK(first_fault_is_last());
  return test::result();
}

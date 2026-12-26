// C906 (RV64) synchronous fault capture stored in .noinit RAM across resets.
#pragma once

#include <cstdint>

namespace mucore::fault {

struct Record {
  uint32_t magic;
  uint32_t type;    // mcause exception code + 1 (0 = no fault)
  uint64_t pc;      // mepc
  uint64_t lr;      // ra
  uint64_t psr;     // mstatus
  uint64_t sp;      // interrupted sp
  uint64_t mcause;  // raw mcause
  uint64_t mtval;   // faulting address or instruction
  uint32_t count;
};

void check_previous();
const Record* last();

extern "C" {
// Optional application hook invoked on synchronous faults (interrupts masked,
// valid stack) once the fault record is complete, before the reset. A fault in
// the hook resets at once and leaves the record as it is.
void mucore_on_fault();

void exception_entry();
}

}  // namespace mucore::fault

// C906 (RV64) fault capture: a record in .noinit RAM that survives the reset
// after a fault.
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
// Optional application hook, called at the start of every synchronous fault
// (interrupts off, a valid stack) before the fault is recorded and the core
// resets.
void mucore_on_fault();

void exception_entry();
}

}  // namespace mucore::fault

// RISC-V (ESP32-C3) fault capture retained in RTC FAST RAM (.rtc_noinit)
// across reset.
#pragma once

#include <cstdint>

namespace mucore::fault {

struct Record {
  uint32_t magic;
  uint32_t type;    // mcause exception code + 1 (0 = no fault)
  uint32_t pc;      // mepc
  uint32_t lr;      // ra
  uint32_t psr;     // mstatus
  uint32_t sp;      // interrupted sp
  uint32_t mcause;  // raw mcause
  uint32_t mtval;   // faulting address or instruction
  uint32_t count;
};

void check_previous();
const Record* last();

extern "C" {
// Optional application hook invoked on every RISC-V synchronous fault or
// unhandled trap (interrupts masked, valid stack guaranteed), then the chip
// resets. The fault is already recorded, and a fault inside the hook resets at
// once.
void mucore_on_fault();

void exception_entry();
}

}  // namespace mucore::fault

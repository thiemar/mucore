// Cortex-M fault capture retained in .noinit RAM across reset.
#pragma once

#include <cstdint>

namespace mucore::fault {

struct Record {
  uint32_t magic;
  uint32_t type;  // Architectural exception number (e.g. 3 = HardFault).
  uint32_t pc;
  uint32_t lr;
  uint32_t psr;
  uint32_t sp;
  // Cortex-M23 has no configurable fault status/address registers. These four
  // fields are zero in its retained records.
  uint32_t cfsr;
  uint32_t hfsr;
  uint32_t mmfar;
  uint32_t bfar;
  uint32_t count;
};

void check_previous();
const Record* last();

// Perform a guarded 32-bit read that traps a synchronous/precise BusFault
// (including BusFault escalated to HardFault when PRIMASK=1, e.g. STM32H743
// double-bit flash ECC read error) without invoking mucore_on_fault() or
// resetting the MCU. Returns true and stores the read word in `out` on
// success, or false and zeroes `out` if the access faults. Cortex-M23 can
// recover only when the HardFault frame identifies the load instruction.
bool guarded_read_u32(const volatile uint32_t* addr, uint32_t& out);

extern "C" {
// Optional application hook invoked on every Cortex-M fault or unhandled core
// exception (interrupts masked, valid stack guaranteed), then the MCU resets.
// The fault is already recorded, which takes well under a microsecond, so a
// hook that faults loses nothing: MemManage, BusFault and UsageFault contexts
// reset at once, while a second fault inside a HardFault locks the core up and
// needs a running watchdog. Override in safety-critical firmware (e.g. motor
// controllers) to immediately place power outputs in a safe state.
void mucore_on_fault();

void hard_fault_entry();
void mem_manage_entry();
void bus_fault_entry();
void usage_fault_entry();
}

}  // namespace mucore::fault

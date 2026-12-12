// Register access for the RV64 C906 targets (SG2002).
//
// A C906 store can stay in its core's store buffer while the core goes on: on
// the SG2002 a store to SRAM with no barrier after it stayed invisible to the
// other core for 0.2 s and more.  So a write that must take effect now (an
// interrupt threshold, a pending bit, a timer compare, a value the other core
// polls) goes through write_now(), which fences after the store.
#pragma once

#include <cstdint>

namespace mucore::mmio {

// Registers live at fixed addresses: these casts are the point.
// NOLINTBEGIN(performance-no-int-to-ptr)
inline uint32_t read(uintptr_t addr) {
  return *reinterpret_cast<volatile uint32_t*>(addr);
}

inline void write(uintptr_t addr, uint32_t val) {
  *reinterpret_cast<volatile uint32_t*>(addr) = val;
}
// NOLINTEND(performance-no-int-to-ptr)

inline void fence() { __asm volatile("fence rw, rw" ::: "memory"); }

inline void write_now(uintptr_t addr, uint32_t val) {
  write(addr, val);
  fence();
}

inline void set_bits(uintptr_t addr, uint32_t mask) {
  write(addr, read(addr) | mask);
}

inline void clear_bits(uintptr_t addr, uint32_t mask) {
  write(addr, read(addr) & ~mask);
}

}  // namespace mucore::mmio

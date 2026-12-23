// MMIO register helpers for RV64 C906 targets (SG2002).
//
// Because C906 store buffers can delay store visibility indefinitely without a
// barrier, write_now() follows the volatile store with a fence for writes that
// must take effect immediately (PLIC thresholds, CLINT registers, cross-core
// handoffs).
#pragma once

#include <cstdint>

namespace mucore::mmio {

// Fixed hardware register addresses require integer-to-pointer casts.
// NOLINTBEGIN(performance-no-int-to-ptr)
inline uint32_t read(uintptr_t addr) {
  return *reinterpret_cast<volatile uint32_t*>(addr);
}

inline void write(uintptr_t addr, uint32_t val) {
  *reinterpret_cast<volatile uint32_t*>(addr) = val;
}
// NOLINTEND(performance-no-int-to-ptr)

inline void fence() {
#if defined(__riscv)
  __asm volatile("fence iorw, iorw" ::: "memory");
#endif
}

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

// Host stand-in for src/mucore/arch/riscv32/mmio.hpp. Put ahead of src/ on the
// include path, it lets an ESP32-C3 driver be compiled and run unmodified
// against a register model: each test defines read() and write().
#pragma once

#include <cstdint>

namespace mucore::mmio {

uint32_t read(uint32_t addr);
void write(uint32_t addr, uint32_t val);

inline void set_bits(uint32_t addr, uint32_t mask) {
  write(addr, read(addr) | mask);
}

inline void clear_bits(uint32_t addr, uint32_t mask) {
  write(addr, read(addr) & ~mask);
}

}  // namespace mucore::mmio

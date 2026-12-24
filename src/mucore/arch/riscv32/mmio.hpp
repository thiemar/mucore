// Pure ISO C++17 MMIO accessors for ESP32-C3 registers.
// Replaces Espressif's REG_READ/REG_GET_FIELD statement-expression macros so
// drivers build cleanly with -Wall -Wextra -Wpedantic without GNU extensions.
#pragma once

#include <cstdint>

namespace mucore::mmio {

inline uint32_t read(uint32_t addr) {
  return *reinterpret_cast<volatile uint32_t*>(addr);
}

inline void write(uint32_t addr, uint32_t val) {
  *reinterpret_cast<volatile uint32_t*>(addr) = val;
}

inline void set_bits(uint32_t addr, uint32_t mask) {
  write(addr, read(addr) | mask);
}

inline void clear_bits(uint32_t addr, uint32_t mask) {
  write(addr, read(addr) & ~mask);
}

inline void set_field(uint32_t addr, uint32_t field_v, uint32_t field_s,
                      uint32_t val) {
  write(addr,
        (read(addr) & ~(field_v << field_s)) | ((val & field_v) << field_s));
}

inline uint32_t get_field(uint32_t addr, uint32_t field_v, uint32_t field_s) {
  return (read(addr) >> field_s) & field_v;
}

}  // namespace mucore::mmio

#define MUCORE_REG_SET_FIELD(r, f, v) \
  ::mucore::mmio::set_field((r), (f##_V), (f##_S), (v))

#define MUCORE_REG_GET_FIELD(r, f) \
  ::mucore::mmio::get_field((r), (f##_V), (f##_S))

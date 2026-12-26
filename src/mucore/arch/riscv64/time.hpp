// RV64 time CSR. On the host, a test that links code reading it supplies the
// clock.
#pragma once

#include <cstdint>

#if !defined(__riscv)
extern "C" uint64_t mucore_riscv64_host_time();
#endif

namespace mucore::riscv64 {

inline uint64_t time() {
#if defined(__riscv)
  uint64_t t = 0;
  __asm volatile("rdtime %0" : "=r"(t));
  return t;
#else
  return mucore_riscv64_host_time();
#endif
}

}  // namespace mucore::riscv64

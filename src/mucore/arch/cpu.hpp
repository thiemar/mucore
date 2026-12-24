// Architecture-neutral CPU barrier and idle helpers.
#pragma once

#include <atomic>

#if defined(__ARM_ARCH)
#include "cmsis_device.h"
#endif

namespace mucore::arch {

inline void wait_for_interrupt() {
#if defined(__ARM_ARCH) || defined(__riscv)
  __asm volatile("wfi");
#endif
}

inline void memory_barrier() {
#if defined(__ARM_ARCH)
  __DSB();
#elif defined(__riscv)
  __asm volatile("fence rw, rw" ::: "memory");
#else
  std::atomic_thread_fence(std::memory_order_seq_cst);
#endif
}

inline void instruction_barrier() {
#if defined(__ARM_ARCH)
  __ISB();
#elif defined(__riscv)
  __asm volatile("fence.i" ::: "memory");
#endif
}

}  // namespace mucore::arch

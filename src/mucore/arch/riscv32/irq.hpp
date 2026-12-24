// ESP32-C3 RISC-V Interrupt Matrix & priority helpers.
// Preserves µcore's Cortex-M priority convention (1 highest .. 14 lowest) by
// mapping onto ESP32-C3 hardware priorities (14 highest .. 1 lowest) so
// CPU_INT_THRESH = hw_prio + 1 (2..15) cleanly masks equal-or-lower levels.
#pragma once

#include <cstdint>

#if defined(__riscv)
#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/interrupt_core0_reg.h"
#endif

namespace mucore::irq {

using Handler = void (*)();

// Baseline peripheral priority conventions (applications assign rate-group
// priorities >= 4, matching Cortex-M).
inline constexpr uint8_t prio_timebase = 1;
inline constexpr uint8_t prio_tick = 2;
inline constexpr uint8_t prio_device = 3;
inline constexpr uint8_t prio_group_base = 4;

// Map µcore priority (1 highest .. 14 lowest) to ESP32-C3 hardware priority
// (14 highest .. 1 lowest). Leaving level 15 unused lets threshold = hw + 1
// (up to 15) mask every normal priority level without overflowing 4 bits.
constexpr uint32_t to_hw_priority(uint8_t prio) {
  if (prio <= 1U) return 14U;
  if (prio >= 14U) return 1U;
  return 15U - static_cast<uint32_t>(prio);
}

void init();
void set_handler(int source, Handler handler);
void enable(int source, uint8_t priority);
void attach(int source, Handler handler, uint8_t priority);
void disable(int source);
uint32_t unexpected_count();

// Run f with interrupts at or below `level` (numerically >= level in µcore
// convention) masked via ESP32-C3's CPU_INT_THRESH priority ceiling register.
template <typename F>
void with_ceiling(uint8_t level, F&& f) {
#if defined(__riscv)
  if (level == 0U) {
    uint32_t mstatus = 0;
    __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
    f();
    if ((mstatus & 8U) != 0U) {
      __asm volatile("csrsi mstatus, 8" ::: "memory");
    }
    return;
  }
  const uint32_t want = to_hw_priority(level) + 1U;
  const uint32_t old = mmio::read(INTERRUPT_CORE0_CPU_INT_THRESH_REG) & 0xFU;
  if (want > old) {
    mmio::write(INTERRUPT_CORE0_CPU_INT_THRESH_REG, want);
    __asm volatile("fence rw, rw" ::: "memory");
  }
  f();
  if (want > old) {
    mmio::write(INTERRUPT_CORE0_CPU_INT_THRESH_REG, old);
    __asm volatile("fence rw, rw" ::: "memory");
  }
#else
  (void)level;
  f();
#endif
}

}  // namespace mucore::irq

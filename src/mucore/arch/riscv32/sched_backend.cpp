// ESP32-C3 RISC-V rate-group scheduler backend.
// Groups 1..4 use SYSTEM_CPU_INTR_FROM_CPU_{0..3}_REG software interrupts;
// group 5 uses SYSTIMER_TARGET2 (armed at target=0 so enabling it immediately
// asserts ETS_SYSTIMER_TARGET2_INTR_SOURCE). Timestamps use the fixed 16 MHz
// SYSTIMER_UNIT0 counter so WFI idle sleep never pauses latency measurement.
#include <atomic>
#include <cstdint>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/core/scheduler.hpp"
#include "soc/interrupts.h"
#include "soc/system_reg.h"
#include "soc/systimer_reg.h"

namespace mucore::sched::backend {

namespace {

constexpr int kGroupSources[max_groups - 1] = {
    ETS_FROM_CPU_INTR0_SOURCE,        ETS_FROM_CPU_INTR1_SOURCE,
    ETS_FROM_CPU_INTR2_SOURCE,        ETS_FROM_CPU_INTR3_SOURCE,
    ETS_SYSTIMER_TARGET2_INTR_SOURCE,
};

constexpr uint32_t kSoftIntRegs[4] = {
    SYSTEM_CPU_INTR_FROM_CPU_0_REG,
    SYSTEM_CPU_INTR_FROM_CPU_1_REG,
    SYSTEM_CPU_INTR_FROM_CPU_2_REG,
    SYSTEM_CPU_INTR_FROM_CPU_3_REG,
};

// Track pending + active bits in software since ESP32-C3 has no NVIC_GetActive.
std::atomic<uint32_t> pending_mask{0};
std::atomic<uint32_t> active_mask{0};

__attribute__((section(".iram.text"))) void clear_hw_pending(unsigned g) {
  if (g >= 1U && g <= 4U) {
    mmio::write(kSoftIntRegs[g - 1U], 0U);
  } else if (g == 5U) {
    mmio::clear_bits(SYSTIMER_CONF_REG, SYSTIMER_TARGET2_WORK_EN);
    mmio::write(SYSTIMER_INT_CLR_REG, SYSTIMER_TARGET2_INT_CLR);
  }
}

template <unsigned G>
void group_isr() {
  const uint32_t bit = 1U << G;
  active_mask.fetch_or(bit, std::memory_order_acq_rel);
  clear_hw_pending(G);
  pending_mask.fetch_and(~bit, std::memory_order_release);
  scheduler().run_group(G);
  active_mask.fetch_and(~bit, std::memory_order_release);
}

constexpr irq::Handler kHandlers[max_groups] = {
    nullptr,      group_isr<1>, group_isr<2>,
    group_isr<3>, group_isr<4>, group_isr<5>,
};

}  // namespace

void attach(unsigned g, uint8_t priority) {
  if (g == 0U || g >= max_groups) return;
  clear_hw_pending(g);
  if (g == 5U) {
    // Configure SYSTIMER_TARGET2 in one-shot target mode at value 0 so enabling
    // TARGET2_WORK_EN immediately triggers ETS_SYSTIMER_TARGET2_INTR_SOURCE.
    mmio::set_bits(SYSTIMER_CONF_REG,
                   SYSTIMER_CLK_EN | SYSTIMER_TIMER_UNIT0_WORK_EN);
    mmio::clear_bits(SYSTIMER_CONF_REG, SYSTIMER_TARGET2_WORK_EN);
    mmio::write(SYSTIMER_TARGET2_CONF_REG, 0U);
    mmio::write(SYSTIMER_TARGET2_HI_REG, 0U);
    mmio::write(SYSTIMER_TARGET2_LO_REG, 0U);
    mmio::write(SYSTIMER_COMP2_LOAD_REG, SYSTIMER_TIMER_COMP2_LOAD);
    mmio::write(SYSTIMER_INT_CLR_REG, SYSTIMER_TARGET2_INT_CLR);
    mmio::set_bits(SYSTIMER_INT_ENA_REG, SYSTIMER_TARGET2_INT_ENA);
  }
  irq::attach(kGroupSources[g - 1U], kHandlers[g], priority);
}

void pend(unsigned g) {
  if (g == 0U || g >= max_groups) return;
  pending_mask.fetch_or(1U << g, std::memory_order_release);
  if (g <= 4U) {
    mmio::write(kSoftIntRegs[g - 1U], 1U);
  } else {
    mmio::set_bits(SYSTIMER_CONF_REG, SYSTIMER_TARGET2_WORK_EN);
  }
  __asm volatile("fence rw, rw" ::: "memory");
}

bool busy(unsigned g) {
  if (g == 0U || g >= max_groups) return false;
  const uint32_t bit = 1U << g;
  return ((pending_mask.load(std::memory_order_acquire) |
           active_mask.load(std::memory_order_acquire)) &
          bit) != 0U;
}

uint32_t cycles() {
  uint32_t lo = 0U;
  irq::with_ceiling(0U, [&]() {
    mmio::write(SYSTIMER_UNIT0_OP_REG, SYSTIMER_TIMER_UNIT0_UPDATE);
    while ((mmio::read(SYSTIMER_UNIT0_OP_REG) &
            SYSTIMER_TIMER_UNIT0_VALUE_VALID) == 0U) {
    }
    lo = mmio::read(SYSTIMER_UNIT0_VALUE_LO_REG);
  });
  return lo;
}

uint32_t cycles_per_us() { return 16U; }

}  // namespace mucore::sched::backend

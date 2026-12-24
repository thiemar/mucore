// C906 scheduler backend using the CLINT software interrupt.
//
// Rate groups 1..5 run at their mapped PLIC priority levels (irq::level_of)
// with the PLIC threshold raised to match, enabling preemption by higher-
// priority groups and devices without writing PLIC pending registers (see
// irq.hpp). Execution durations use the 25 MHz time CSR, which continues
// counting during wfi.
#include <atomic>
#include <cstdint>

#include "chip_defs.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/core/scheduler.hpp"

namespace mucore::sched::backend {

namespace {

// Pending and active group bitmasks, modified only with interrupts masked so
// busy() never observes a gap between pend() and run_group() entry.
std::atomic<uint32_t> pending_mask{0};
std::atomic<uint32_t> active_mask{0};
uint32_t level[max_groups]{};

template <unsigned G>
void run_group() {
  scheduler().run_group(G);
}

constexpr irq::Handler kRun[max_groups] = {
    nullptr,      run_group<1>, run_group<2>,
    run_group<3>, run_group<4>, run_group<5>,
};

// CLINT software interrupt callback (interrupts masked): run all pending
// groups strictly above `threshold`, highest level first (lowest group index on
// ties), and return the bitmask of levels still pending.
uint32_t run_groups(uint32_t threshold) {
  for (;;) {
    const uint32_t pending = pending_mask.load(std::memory_order_relaxed);
    unsigned best = 0;
    uint32_t best_level = threshold;
    for (unsigned g = 1; g < max_groups; g++) {
      if ((pending & (1U << g)) != 0U && level[g] > best_level) {
        best = g;
        best_level = level[g];
      }
    }
    if (best == 0U) break;
    const uint32_t bit = 1U << best;
    active_mask.store(active_mask.load(std::memory_order_relaxed) | bit,
                      std::memory_order_release);
    pending_mask.store(pending & ~bit, std::memory_order_release);
    irq::run_at(best_level, threshold, kRun[best]);
    active_mask.store(active_mask.load(std::memory_order_relaxed) & ~bit,
                      std::memory_order_release);
  }
  uint32_t levels = 0;
  const uint32_t pending = pending_mask.load(std::memory_order_relaxed);
  for (unsigned g = 1; g < max_groups; g++) {
    if ((pending & (1U << g)) != 0U) levels |= 1U << level[g];
  }
  return levels;
}

}  // namespace

void attach(unsigned g, uint8_t priority) {
  if (g == 0U || g >= max_groups) return;
  level[g] = irq::level_of(priority);
  irq::set_soft_handler(run_groups);
}

void pend(unsigned g) {
  if (g == 0U || g >= max_groups || level[g] == 0U) return;
  uint64_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  pending_mask.store(pending_mask.load(std::memory_order_relaxed) | (1U << g),
                     std::memory_order_relaxed);
  irq::soft_pend(level[g]);
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

bool busy(unsigned g) {
  if (g == 0U || g >= max_groups) return false;
  const uint32_t bit = 1U << g;
  return ((pending_mask.load(std::memory_order_acquire) |
           active_mask.load(std::memory_order_acquire)) &
          bit) != 0U;
}

uint32_t cycles() {
  uint64_t t = 0;
  __asm volatile("rdtime %0" : "=r"(t));
  return static_cast<uint32_t>(t);
}

uint32_t cycles_per_us() { return chip::time_hz / 1000000U; }

}  // namespace mucore::sched::backend

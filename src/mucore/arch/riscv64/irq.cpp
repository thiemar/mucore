// C906 machine-mode PLIC (context 0) and T-Head CLINT (msip at +0, mtimecmp
// at +0x4000) interrupt dispatcher. Base addresses come from chip_defs.hpp.
//
// PLIC pending words are never written by software (see irq.hpp). Software-
// pended work and PLIC sources claimed while masked by a rising threshold are
// dispatched from the CLINT software interrupt once the threshold drops below
// their level.
#include "mucore/arch/riscv64/irq.hpp"

#include <atomic>

#include "chip_defs.hpp"
#include "mucore/arch/riscv64/mmio.hpp"

namespace mucore::irq {

namespace {

constexpr uintptr_t kPriority = chip::plic_base;
constexpr uintptr_t kPending = chip::plic_base + 0x1000U;
constexpr uintptr_t kEnable = chip::plic_base + 0x2000U;
constexpr uintptr_t kThreshold = chip::plic_base + 0x200000U;
constexpr uintptr_t kClaim = chip::plic_base + 0x200004U;
constexpr uintptr_t kMsip = chip::clint_base;
constexpr uintptr_t kMtimecmpLo = chip::clint_base + 0x4000U;
constexpr uintptr_t kMtimecmpHi = chip::clint_base + 0x4004U;
constexpr int kWords = (chip::plic_sources + 31) / 32;

constexpr uint64_t kInterrupt = 1ULL << 63U;
constexpr uint64_t kSoftwareCause = kInterrupt | 3U;
constexpr uint64_t kTimerCause = kInterrupt | 7U;
constexpr uint64_t kExternalCause = kInterrupt | 11U;
constexpr uint64_t kMsie = 1ULL << 3U;
constexpr uint64_t kMtie = 1ULL << 7U;
constexpr uint64_t kMeie = 1ULL << 11U;

static_assert(chip::plic_priority_max >= 2U && chip::plic_priority_max <= 30U,
              "a level for devices and one for groups, and a level mask that "
              "fits in 32 bits");

Handler handlers[chip::plic_sources]{};
Handler timer_handler = nullptr;
SoftHandler soft_handler = nullptr;
std::atomic<uint32_t> unexpected{0};

// Bitmask of PLIC levels with pending software work or deferred claims
// (bit n = level n). Modified only with interrupts masked.
std::atomic<uint32_t> soft_levels{0};
// PLIC sources claimed while masked by a concurrent threshold raise. Kept
// claimed (preventing re-assertion) until run_soft() executes and completes
// them. Modified only with interrupts masked.
uint32_t deferred[kWords]{};

// The PLIC threshold and source priorities as last written, so that they need
// not be read over the bus. Only this file writes either; each copy is written
// together with its register, with interrupts masked.
std::atomic<uint32_t> plic_threshold{0};
std::atomic<uint8_t> plic_priority[chip::plic_sources]{};

uint32_t threshold_now() {
  return plic_threshold.load(std::memory_order_relaxed);
}

bool valid(int source) { return source > 0 && source < chip::plic_sources; }

uintptr_t priority_reg(uint32_t source) {
  return kPriority + 4U * static_cast<uintptr_t>(source);
}

uint32_t priority_of(uint32_t source) {
  return plic_priority[source].load(std::memory_order_relaxed);
}

void put_priority(uint32_t source, uint32_t priority) {
  plic_priority[source].store(static_cast<uint8_t>(priority),
                              std::memory_order_relaxed);
  mmio::write(priority_reg(source), priority);
}

uintptr_t word_reg(uintptr_t base, int source) {
  return base +
         4U * static_cast<uintptr_t>(static_cast<uint32_t>(source) / 32U);
}

uint32_t bit(int source) { return 1U << (static_cast<uint32_t>(source) % 32U); }

uint64_t irq_save() {
  uint64_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  return mstatus;
}

void irq_restore(uint64_t mstatus) {
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

void interrupts_on() { __asm volatile("csrsi mstatus, 8" ::: "memory"); }
void interrupts_off() { __asm volatile("csrci mstatus, 8" ::: "memory"); }

void count_unexpected() { unexpected.fetch_add(1U, std::memory_order_relaxed); }

// Write PLIC threshold. A higher one is read back to ensure that it takes
// effect before interrupts are re-enabled; a lower one that takes effect late
// only delays an interrupt. Must be called with interrupts masked.
void put_threshold(uint32_t threshold) {
  const bool raised = threshold > threshold_now();
  plic_threshold.store(threshold, std::memory_order_relaxed);
  mmio::write_now(kThreshold, threshold);
  if (raised) (void)mmio::read(kThreshold);
}

// Lower PLIC threshold and pend the CLINT software interrupt if deferred or
// software work is waiting above the new threshold. Interrupts must be masked.
void lower_threshold(uint32_t threshold) {
  put_threshold(threshold);
  if ((soft_levels.load(std::memory_order_relaxed) >> (threshold + 1U)) != 0U) {
    mmio::write_now(kMsip, 1U);
  }
}

// Execute a claimed PLIC source's handler at its priority threshold with
// interrupts enabled, then mask interrupts and complete the claim. Caller
// restores the previous threshold. Must be entered with interrupts masked.
void run_claimed(uint32_t source, uint32_t priority) {
  const Handler h = handlers[source];
  if (h == nullptr) {
    // Silence and complete while still enabled so the PLIC accepts the
    // completion and frees the gateway, then disable.
    silence(static_cast<int>(source));
    mmio::write_now(kClaim, source);
    disable(static_cast<int>(source));
    count_unexpected();
    return;
  }
  put_threshold(priority);
  interrupts_on();
  h();
  interrupts_off();
  mmio::write_now(kClaim, source);
}

// Return highest-priority deferred PLIC source strictly above `threshold`
// (or 0 if none). Interrupts must be masked.
uint32_t next_deferred(uint32_t threshold, uint32_t& priority) {
  uint32_t best = 0;
  priority = threshold;
  for (int w = 0; w < kWords; w++) {
    uint32_t b = 32U * static_cast<uint32_t>(w);
    for (uint32_t bits = deferred[w]; bits != 0U; bits >>= 1U, b++) {
      if ((bits & 1U) == 0U) continue;
      const uint32_t p = priority_of(b);
      if (p > priority) {
        best = b;
        priority = p;
      }
    }
  }
  return best;
}

// Return bitmask of priority levels occupied by deferred sources. Interrupts
// must be masked.
uint32_t deferred_levels() {
  uint32_t levels = 0;
  for (int w = 0; w < kWords; w++) {
    uint32_t b = 32U * static_cast<uint32_t>(w);
    for (uint32_t bits = deferred[w]; bits != 0U; bits >>= 1U, b++) {
      if ((bits & 1U) != 0U) levels |= 1U << priority_of(b);
    }
  }
  return levels;
}

// CLINT software interrupt handler (entered with interrupts masked): dispatch
// all deferred PLIC sources and software work above the interrupted threshold.
void run_soft() {
  mmio::write_now(kMsip, 0U);
  const uint32_t threshold = threshold_now();
  for (;;) {
    uint32_t priority = 0;
    for (uint32_t source = next_deferred(threshold, priority); source != 0U;
         source = next_deferred(threshold, priority)) {
      deferred[source / 32U] &= ~bit(static_cast<int>(source));
      run_claimed(source, priority);
      put_threshold(threshold);
    }
    uint32_t levels = soft_handler != nullptr ? soft_handler(threshold) : 0U;
    // Include any deferred sources or work pended while nested handlers ran.
    levels |= deferred_levels();
    soft_levels.store(levels, std::memory_order_relaxed);
    if ((levels >> (threshold + 1U)) == 0U) break;
  }
}

}  // namespace

extern "C" void _vector_table();

void init() {
  __asm volatile("csrci mstatus, 8" ::: "memory");
  __asm volatile("csrw mie, zero" ::: "memory");

  // Clear all priorities, complete any lingering PLIC claims from a previous
  // run while sources are enabled at priority 0, then disable all sources.
  for (int s = 1; s < chip::plic_sources; s++) {
    put_priority(static_cast<uint32_t>(s), 0U);
    handlers[s] = nullptr;
  }
  for (int w = 0; w < kWords; w++) {
    mmio::write(kEnable + 4U * static_cast<uintptr_t>(w), 0xFFFFFFFFU);
  }
  mmio::fence();
  for (int s = 1; s < chip::plic_sources; s++) {
    mmio::write(kClaim, static_cast<uint32_t>(s));
  }
  for (int w = 0; w < kWords; w++) {
    mmio::write(kEnable + 4U * static_cast<uintptr_t>(w), 0U);
    deferred[w] = 0;
  }
  put_threshold(0U);

  // Disarm CLINT timer compare and clear any pending software interrupt.
  mmio::write(kMtimecmpHi, 0xFFFFFFFFU);
  mmio::write(kMtimecmpLo, 0xFFFFFFFFU);
  mmio::write_now(kMsip, 0U);
  timer_handler = nullptr;
  soft_handler = nullptr;
  soft_levels.store(0U, std::memory_order_relaxed);

  // Vectored mode: synchronous exceptions at entry 0, interrupt cause n at n.
  const uintptr_t mtvec = reinterpret_cast<uintptr_t>(&_vector_table) | 1U;
  __asm volatile("csrw mtvec, %0" ::"r"(mtvec) : "memory");
  __asm volatile("csrs mie, %0" ::"r"(kMeie | kMsie) : "memory");
  mmio::fence();
  __asm volatile("csrsi mstatus, 8" ::: "memory");
}

// Map µcore logical priority to PLIC level 1..plic_priority_max (for SG2002
// max 7: <=3 -> 7, 4 -> 6, 5 -> 5, 6 -> 4, 7 -> 3, 8 -> 2, >=9 -> 1).
uint32_t level_of(uint8_t prio) {
  constexpr uint32_t top = chip::plic_priority_max;
  if (prio <= prio_device) return top;
  const uint32_t below = static_cast<uint32_t>(prio) - prio_device;
  return below >= top ? 1U : top - below;
}

void set_handler(int source, Handler handler) {
  if (!valid(source)) return;
  handlers[source] = handler;
  mmio::fence();
}

void enable(int source, uint8_t priority) {
  if (!valid(source)) return;
  const uint64_t m = irq_save();
  put_priority(static_cast<uint32_t>(source), level_of(priority));
  const uintptr_t reg = word_reg(kEnable, source);
  mmio::write_now(reg, mmio::read(reg) | bit(source));
  irq_restore(m);
}

void attach(int source, Handler handler, uint8_t priority) {
  set_handler(source, handler);
  enable(source, priority);
}

void disable(int source) {
  if (!valid(source)) return;
  const uint64_t m = irq_save();
  const uint32_t mask = bit(source);
  const int w = source / 32;
  if ((deferred[w] & mask) != 0U) {
    // Complete any deferred claim while the source is still enabled so the PLIC
    // accepts the completion and frees the gateway before disabling.
    deferred[w] &= ~mask;
    mmio::write_now(kClaim, static_cast<uint32_t>(source));
  }
  const uintptr_t reg = word_reg(kEnable, source);
  mmio::write_now(reg, mmio::read(reg) & ~mask);
  irq_restore(m);
}

void silence(int source) {
  if (!valid(source)) return;
  const uint64_t m = irq_save();
  put_priority(static_cast<uint32_t>(source), 0U);
  mmio::fence();
  (void)mmio::read(priority_reg(static_cast<uint32_t>(source)));
  const uintptr_t reg = word_reg(kEnable, source);
  mmio::write_now(reg, mmio::read(reg) | bit(source));
  irq_restore(m);
}

bool is_pending(int source) {
  return valid(source) &&
         (mmio::read(word_reg(kPending, source)) & bit(source)) != 0U;
}

uint32_t unexpected_count() {
  return unexpected.load(std::memory_order_relaxed);
}

void set_timer_handler(Handler handler) {
  timer_handler = handler;
  mmio::fence();
}

void timer_set_compare(uint64_t time) {
  // Set high word to max first to prevent a spurious compare during the update.
  mmio::write(kMtimecmpHi, 0xFFFFFFFFU);
  mmio::write(kMtimecmpLo, static_cast<uint32_t>(time));
  mmio::write_now(kMtimecmpHi, static_cast<uint32_t>(time >> 32U));
}

void timer_enable(bool on) {
  if (on) {
    __asm volatile("csrs mie, %0" ::"r"(kMtie) : "memory");
  } else {
    __asm volatile("csrc mie, %0" ::"r"(kMtie) : "memory");
  }
}

void wait_masked(uint64_t max_ticks) {
  uint64_t mie = 0;
  __asm volatile("csrr %0, mie" : "=r"(mie));
  const bool timer_on = (mie & kMtie) != 0U;
  if (!timer_on) {
    uint64_t now = 0;
    __asm volatile("rdtime %0" : "=r"(now));
    timer_set_compare(now + max_ticks);
    timer_enable(true);
  }
  __asm volatile("wfi" ::: "memory");
  if (!timer_on) {
    timer_enable(false);
    timer_set_compare(~uint64_t{0});
  }
}

void set_soft_handler(SoftHandler handler) {
  soft_handler = handler;
  mmio::fence();
}

void soft_pend(uint32_t level) {
  if (level == 0U || level > chip::plic_priority_max) return;
  const uint64_t m = irq_save();
  soft_levels.store(soft_levels.load(std::memory_order_relaxed) | (1U << level),
                    std::memory_order_relaxed);
  if (level > threshold_now()) {
    mmio::write_now(kMsip, 1U);
  }
  irq_restore(m);
}

void run_at(uint32_t level, uint32_t threshold, Handler f) {
  put_threshold(level);
  interrupts_on();
  f();
  interrupts_off();
  // Restore threshold without re-pending msip; the enclosing run_soft() loop
  // re-evaluates pending work.
  put_threshold(threshold);
}

namespace detail {

uint32_t threshold() { return threshold_now(); }

void set_threshold(uint32_t threshold) {
  const uint64_t m = irq_save();
  lower_threshold(threshold);  // raising it starts nothing
  irq_restore(m);
}

}  // namespace detail

// Entry point from trap.S with caller-saved registers stacked and interrupts
// masked. Dispatches timer, software, and PLIC external interrupts.
extern "C" __attribute__((used)) void mucore_riscv64_irq_dispatch(
    uint64_t mcause) {
  if (mcause == kTimerCause) {
    if (timer_handler != nullptr) {
      timer_handler();
    } else {
      timer_enable(false);
      count_unexpected();
    }
    return;
  }
  if (mcause == kSoftwareCause) {
    run_soft();
    return;
  }
  if (mcause != kExternalCause) {
    count_unexpected();
    return;
  }

  const uint32_t source = mmio::read(kClaim);
  if (source == 0U) return;  // spurious or already claimed
  if (source >= static_cast<uint32_t>(chip::plic_sources)) {
    mmio::write_now(kClaim, source);
    count_unexpected();
    return;
  }
  const uint32_t priority = priority_of(source);
  if (priority == 0U) {
    // Source was silenced while in flight: complete immediately so the gateway
    // is released instead of parking at priority 0 in deferred[].
    mmio::write_now(kClaim, source);
    return;
  }
  const uint32_t threshold = threshold_now();
  if (priority <= threshold) {
    // Claimed while racing with a threshold raise: defer execution and
    // completion to run_soft() once the threshold drops below `priority`.
    deferred[source / 32U] |= bit(static_cast<int>(source));
    soft_levels.store(
        soft_levels.load(std::memory_order_relaxed) | (1U << priority),
        std::memory_order_relaxed);
    return;
  }
  run_claimed(source, priority);
  lower_threshold(threshold);
}

}  // namespace mucore::irq

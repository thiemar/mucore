// C906 PLIC and CLINT (machine mode, context 0 of the core's own PLIC).  The
// register layout is the RISC-V PLIC's (priority, pending, enable, threshold,
// claim/complete) and T-Head's CLINT (msip at +0, mtimecmp at +0x4000); the
// bases come from the chip (chip_defs.hpp).
//
// Nothing here writes a PLIC pending word (irq.hpp says why).  Work pended in
// software, and a source claimed while the threshold masked it, wait for the
// CLINT software interrupt, which runs them once the threshold is below their
// level.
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

// Levels with software work pending (bit n: PLIC level n), the deferred
// sources' included.  Changed with interrupts off.
std::atomic<uint32_t> soft_levels{0};
// Sources claimed while the threshold masked them (dispatch): still claimed,
// so their gateways take no new request, until the software interrupt runs
// and completes them.  Changed with interrupts off.
uint32_t deferred[kWords]{};

bool valid(int source) { return source > 0 && source < chip::plic_sources; }

uintptr_t priority_reg(uint32_t source) {
  return kPriority + 4U * static_cast<uintptr_t>(source);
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

// Interrupts off.  The threshold, read back so that the PLIC has it before
// interrupts come back on: a request it now masks is not taken.
void put_threshold(uint32_t threshold) {
  mmio::write_now(kThreshold, threshold);
  (void)mmio::read(kThreshold);
}

// Interrupts off.  Lower the threshold and start any software work now above
// it.
void lower_threshold(uint32_t threshold) {
  put_threshold(threshold);
  if ((soft_levels.load(std::memory_order_relaxed) >> (threshold + 1U)) != 0U) {
    mmio::write_now(kMsip, 1U);
  }
}

// Interrupts off: run a claimed source's handler with the threshold at its
// priority and interrupts on, and complete it.  The caller puts the threshold
// back.
void run_claimed(uint32_t source, uint32_t priority) {
  const Handler h = handlers[source];
  if (h == nullptr) {
    // Completed while still enabled (silent), so that the completion counts
    // and a later attach() finds the gateway free; then disabled.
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

// Interrupts off: the deferred source above `threshold` with the highest
// priority (0 if none, and `priority` is then `threshold`).
uint32_t next_deferred(uint32_t threshold, uint32_t& priority) {
  uint32_t best = 0;
  priority = threshold;
  for (int w = 0; w < kWords; w++) {
    uint32_t b = 32U * static_cast<uint32_t>(w);
    for (uint32_t bits = deferred[w]; bits != 0U; bits >>= 1U, b++) {
      if ((bits & 1U) == 0U) continue;
      const uint32_t p = mmio::read(priority_reg(b));
      if (p > priority) {
        best = b;
        priority = p;
      }
    }
  }
  return best;
}

// Interrupts off: the levels of the deferred sources.
uint32_t deferred_levels() {
  uint32_t levels = 0;
  for (int w = 0; w < kWords; w++) {
    uint32_t b = 32U * static_cast<uint32_t>(w);
    for (uint32_t bits = deferred[w]; bits != 0U; bits >>= 1U, b++) {
      if ((bits & 1U) != 0U) levels |= 1U << mmio::read(priority_reg(b));
    }
  }
  return levels;
}

// The CLINT software interrupt (interrupts off): run the deferred sources and
// the software work above the interrupted context's threshold, until none is
// left above it, and note the levels still waiting.
void run_soft() {
  mmio::write_now(kMsip, 0U);
  const uint32_t threshold = mmio::read(kThreshold);
  for (;;) {
    uint32_t priority = 0;
    for (uint32_t source = next_deferred(threshold, priority); source != 0U;
         source = next_deferred(threshold, priority)) {
      deferred[source / 32U] &= ~bit(static_cast<int>(source));
      run_claimed(source, priority);
      put_threshold(threshold);  // the loop looks again
    }
    uint32_t levels = soft_handler != nullptr ? soft_handler(threshold) : 0U;
    // Sources deferred, or work pended, while the work above ran (each
    // masked by that work's own level, not by ours).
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

  // No source may interrupt; finish any claim an earlier run left open
  // (completion counts only for an enabled source, and priority 0 keeps them
  // silent meanwhile).
  for (int s = 1; s < chip::plic_sources; s++) {
    mmio::write(priority_reg(static_cast<uint32_t>(s)), 0U);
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

  // The timer far away and its interrupt off until a tick starts; no software
  // work.
  mmio::write(kMtimecmpHi, 0xFFFFFFFFU);
  mmio::write(kMtimecmpLo, 0xFFFFFFFFU);
  mmio::write_now(kMsip, 0U);
  timer_handler = nullptr;
  soft_handler = nullptr;
  soft_levels.store(0U, std::memory_order_relaxed);

  // Vectored: exceptions at the table's entry 0, interrupt cause n at entry n.
  const uintptr_t mtvec = reinterpret_cast<uintptr_t>(&_vector_table) | 1U;
  __asm volatile("csrw mtvec, %0" ::"r"(mtvec) : "memory");
  __asm volatile("csrs mie, %0" ::"r"(kMeie | kMsie) : "memory");
  mmio::fence();
  __asm volatile("csrsi mstatus, 8" ::: "memory");
}

// µcore priority as a PLIC level, 1..chip::plic_priority_max.  With the
// SG2002's 7 levels: prio_device and above 7, 4 -> 6, 5 -> 5, 6 -> 4, 7 -> 3,
// 8 -> 2, and 9..14 share 1.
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
  mmio::write(priority_reg(static_cast<uint32_t>(source)), level_of(priority));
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
  const uintptr_t reg = word_reg(kEnable, source);
  mmio::write_now(reg, mmio::read(reg) & ~bit(source));
  irq_restore(m);
}

void silence(int source) {
  if (!valid(source)) return;
  const uint64_t m = irq_save();
  mmio::write(priority_reg(static_cast<uint32_t>(source)), 0U);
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
  // The high word first parked far away, so the pair never compares early while
  // it changes.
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

void set_soft_handler(SoftHandler handler) {
  soft_handler = handler;
  mmio::fence();
}

void soft_pend(uint32_t level) {
  if (level == 0U || level > chip::plic_priority_max) return;
  const uint64_t m = irq_save();
  soft_levels.store(soft_levels.load(std::memory_order_relaxed) | (1U << level),
                    std::memory_order_relaxed);
  if (level > mmio::read(kThreshold)) mmio::write_now(kMsip, 1U);
  irq_restore(m);
}

void run_at(uint32_t level, uint32_t threshold, Handler f) {
  put_threshold(level);
  interrupts_on();
  f();
  interrupts_off();
  // No software interrupt for what is now above `threshold`: the soft handler
  // that called this looks again.
  put_threshold(threshold);
}

namespace detail {

uint32_t threshold() { return mmio::read(kThreshold); }

void set_threshold(uint32_t threshold) {
  const uint64_t m = irq_save();
  lower_threshold(threshold);  // raising it starts nothing
  irq_restore(m);
}

}  // namespace detail

// trap.S: every interrupt, with the interrupted code's caller-saved registers
// on the stack and interrupts off.  A handler runs with interrupts back on
// above its own level.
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
  if (source == 0U) return;  // another context took it, or it went away
  if (source >= static_cast<uint32_t>(chip::plic_sources)) {
    mmio::write_now(kClaim, source);
    count_unexpected();
    return;
  }
  const uint32_t priority = mmio::read(priority_reg(source));
  const uint32_t threshold = mmio::read(kThreshold);
  if (priority <= threshold) {
    // Taken as the threshold rose past it: keep it claimed (its gateway takes
    // no new request meanwhile) and run it from the software interrupt once
    // the threshold is below its priority again.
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

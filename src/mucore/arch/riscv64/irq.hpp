// C906 (RV64) machine-mode interrupt controller interface: PLIC for external
// peripherals, CLINT timer for the scheduler tick, and CLINT software interrupt
// for deferred software-pended work (scheduler rate groups).
//
// µcore logical priorities run from 1 (highest) to 14 (lowest), matching
// Cortex-M conventions. Hardware delivers a PLIC source only when its priority
// strictly exceeds the PLIC threshold; handlers execute with the threshold set
// to their own level to allow preemption by higher-priority sources. Because
// the SG2002 PLIC implements 3-bit priorities (1..7), prio_device maps to level
// 7, lower priorities step down through level 2, and remaining priorities share
// level 1 (priorities sharing a level do not preempt each other). The CLINT
// timer preempts all PLIC handlers and drives prio_tick.
//
// The SG2002 small-core PLIC latches requests on rising edges, and writes to a
// pending register overwrite the entire 32-bit word, which would race with and
// drop concurrent hardware interrupts. Pending registers are therefore never
// written by software; software-pended work runs through the CLINT software
// interrupt (soft_pend), gated against the current PLIC threshold.
//
// The threshold and the source priorities are kept in RAM as well, so that an
// interrupt does not read them over the bus. Change them only through these
// functions, or put them back before unmasking interrupts.
#pragma once

#include <cstdint>

namespace mucore::irq {

using Handler = void (*)();

// Baseline priority conventions, as on Cortex-M (rate groups use priorities >=
// 4).
inline constexpr uint8_t prio_timebase = 1;
inline constexpr uint8_t prio_tick = 2;
inline constexpr uint8_t prio_device = 3;
inline constexpr uint8_t prio_group_base = 4;

// Mask all PLIC sources, configure vectored mtvec, and enable machine
// interrupts (called during startup).
void init();
void set_handler(int source, Handler handler);
void enable(int source, uint8_t priority);
void attach(int source, Handler handler, uint8_t priority);
// The PLIC ignores completion writes for disabled sources, leaving a claimed
// source permanently latched. Do not call disable() from within the source's
// own handler; use silence() instead.
void disable(int source);
// Keep the source enabled at priority 0 so an active claim can still be
// completed while suppressing further interrupts. Pending requests remain
// latched until enable() restores a non-zero priority. Used by handlers for
// level-triggered sources whose line is cleared outside the ISR.
void silence(int source);
bool is_pending(int source);
uint32_t unexpected_count();

// Map µcore logical priority `prio` to PLIC level 1..plic_priority_max.
uint32_t level_of(uint8_t prio);

// CLINT machine timer: handler runs with interrupts masked and must advance
// the compare register (timer_set_compare) or disable the timer interrupt.
void set_timer_handler(Handler handler);
// Arm compare interrupt for `time` (25 MHz time CSR ticks).
void timer_set_compare(uint64_t time);
void timer_enable(bool on);

// Wait for an interrupt with machine interrupts masked by the caller
// (mstatus.MIE clear): wfi returns once an interrupt enabled in mie is pending,
// to be taken when the caller unmasks. With the CLINT timer interrupt off (no
// scheduler tick), a one-shot compare `max_ticks` ahead bounds the wait; it is
// disarmed again before returning, so it is never taken.
void wait_masked(uint64_t max_ticks);

// Software-pended work dispatched via the CLINT software interrupt. The handler
// executes with interrupts masked, receives the interrupted PLIC threshold,
// runs pending items above that threshold via run_at(), and returns a bitmask
// of levels still pending (bit n = level n). soft_pend(level) triggers the
// software interrupt immediately if `level` exceeds the current threshold.
using SoftHandler = uint32_t (*)(uint32_t threshold);
void set_soft_handler(SoftHandler handler);
void soft_pend(uint32_t level);
// Execute `f` with interrupts enabled at PLIC threshold `level`, then mask
// interrupts and restore `threshold`.
void run_at(uint32_t level, uint32_t threshold, Handler f);

namespace detail {
uint32_t threshold();
// Update PLIC threshold and trigger pending software work above the new level.
void set_threshold(uint32_t threshold);
}  // namespace detail

// Execute `f` with interrupts at or below `level` (numerically >= level)
// masked, including priorities sharing the same PLIC hardware level. Levels at
// or above prio_tick mask all machine interrupts because the CLINT timer is not
// gated by the PLIC threshold.
template <typename F>
void with_ceiling(uint8_t level, F&& f) {
#if defined(__riscv)
  if (level <= prio_tick) {
    uint64_t mstatus = 0;
    __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
    f();
    if ((mstatus & 8U) != 0U) {
      __asm volatile("csrsi mstatus, 8" ::: "memory");
    }
    return;
  }
  const uint32_t want = level_of(level);
  const uint32_t old = detail::threshold();
  if (want > old) detail::set_threshold(want);
  f();
  if (want > old) detail::set_threshold(old);
#else
  (void)level;
  f();
#endif
}

}  // namespace mucore::irq

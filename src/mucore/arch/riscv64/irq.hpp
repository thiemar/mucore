// C906 (RV64) machine-mode interrupts: the core's PLIC for peripheral sources,
// its CLINT timer for the scheduler tick, and its CLINT software interrupt for
// work pended in software (the rate groups).
//
// µcore priorities run 1 (highest) .. 14 (lowest), as on Cortex-M.  A PLIC
// source interrupts only when its priority is above the threshold, and a
// handler runs with the threshold at its own priority, so that only higher
// priorities preempt it.  The PLIC has fewer levels than µcore
// (chip::plic_priority_max, 7 on the SG2002's small core): devices
// (prio_device) take the top level, each lower µcore priority the next level
// down, and the priorities left when the levels run out share the lowest one
// (level_of).  Priorities that share a level do not preempt each other.  The
// CLINT timer is not a PLIC source: it preempts every PLIC handler and nothing
// preempts it, which makes it the scheduler tick (prio_tick); nothing runs at
// prio_timebase.
//
// Measured on the SG2002's small core: the PLIC takes a request on the rising
// edge of a source's line, level sources included, and a write to a pending
// word replaces the whole word.  A software write to a pending word therefore
// clears any request the hardware raised since the word was read, and a level
// source whose request is cleared stays silent until its line falls and rises
// again.  So nothing here writes a pending word: work pended in software runs
// from the CLINT software interrupt at a PLIC level (soft_pend), gated by the
// threshold as a PLIC source of that priority would be.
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

// Masks every PLIC source, sets vectored mtvec and turns interrupts on (startup
// does this).
void init();
void set_handler(int source, Handler handler);
void enable(int source, uint8_t priority);
void attach(int source, Handler handler, uint8_t priority);
// The PLIC ignores the completion of a source that is not enabled, so a
// source disabled while claimed stays claimed, and silent, for good.  Never
// disable a source from its own handler: silence it.
void disable(int source);
// Enabled at priority 0: it requests nothing, but a claim of it can still be
// completed, and a request its line makes meanwhile stays pending until
// enable() gives it a priority again.  For a handler that cannot lower its
// line (a level source cleared elsewhere), so that its completion does not
// bring it straight back.
void silence(int source);
bool is_pending(int source);
uint32_t unexpected_count();

// The PLIC level of µcore priority `prio`: 1 .. chip::plic_priority_max.
uint32_t level_of(uint8_t prio);

// The machine timer (CLINT): the handler runs with interrupts off and must move
// the compare value on (timer_set_compare) or turn the timer interrupt off.
void set_timer_handler(Handler handler);
// Interrupt when the time CSR reaches `time` (the timer interrupt must be
// enabled).
void timer_set_compare(uint64_t time);
void timer_enable(bool on);

// Work pended in software, run from the CLINT software interrupt.  The soft
// handler runs with interrupts off and is given the threshold of the context
// it interrupted; it runs the work above that threshold, each piece through
// run_at(), and returns the levels that still have work pending (bit n: level
// n).  soft_pend(level) asks for it to run once the threshold is below
// `level`: at once if it is already.
using SoftHandler = uint32_t (*)(uint32_t threshold);
void set_soft_handler(SoftHandler handler);
void soft_pend(uint32_t level);
// From a soft handler: run f with the threshold at `level` and interrupts on,
// then put the threshold back to `threshold` with interrupts off.
void run_at(uint32_t level, uint32_t threshold, Handler f);

namespace detail {
uint32_t threshold();
// Interrupts on or off.  Lowering it starts any software work now above it.
void set_threshold(uint32_t threshold);
}  // namespace detail

// Run f with interrupts at or below `level` (numerically >= level) masked, and
// any priority that shares level's PLIC level.  At the tick's level and above
// every interrupt is masked, as the tick is not a PLIC source.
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

#include "mucore/core/scheduler.hpp"

namespace mucore::sched {

namespace {
Scheduler g_scheduler;
}

Scheduler& scheduler() { return g_scheduler; }

void Scheduler::reset() {
  count_ = 0;
  ticks_lo_.store(0, std::memory_order_relaxed);
  ticks_hi_.store(0, std::memory_order_relaxed);
  started_ = false;
  hard_overrun_.store(false, std::memory_order_relaxed);
  for (unsigned i = 0; i < max_groups; i++) {
    cfg_[i] = Slot{};
    rt_[i].runs.store(0, std::memory_order_relaxed);
    rt_[i].overruns.store(0, std::memory_order_relaxed);
    rt_[i].release_cycles.store(0, std::memory_order_relaxed);
    rt_[i].last_us.store(0, std::memory_order_relaxed);
    rt_[i].max_us.store(0, std::memory_order_relaxed);
    rt_[i].periodic.store(false, std::memory_order_relaxed);
  }
}

uint64_t Scheduler::ticks() const {
  for (;;) {
    const uint32_t hi = ticks_hi_.load(std::memory_order_acquire);
    const uint32_t lo = ticks_lo_.load(std::memory_order_acquire);
    if (hi == ticks_hi_.load(std::memory_order_acquire)) {
      return (static_cast<uint64_t>(hi) << 32) | lo;
    }
  }
}

bool Scheduler::add(const GroupConfig& cfg) {
  if (started_ || count_ >= max_groups || cfg.divider == 0 || cfg.fn == nullptr)
    return false;
  static_cast<GroupConfig&>(cfg_[count_]) = cfg;
  cfg_[count_].countdown = static_cast<uint16_t>(cfg.phase % cfg.divider);
  count_++;
  return true;
}

void Scheduler::start() {
  for (unsigned g = 1; g < count_; g++) {
    backend::attach(g, cfg_[g].priority);
  }
  started_ = true;
}

// Counting down takes a few instructions per group; `tick % divider` would be a
// 64-bit division, in software on every supported core but RV64.
bool Scheduler::due(unsigned g) {
  Slot& s = cfg_[g];
  if (s.countdown != 0U) {
    s.countdown--;
    return false;
  }
  s.countdown = static_cast<uint16_t>(s.divider - 1U);
  return true;
}

void Scheduler::release(unsigned g, uint32_t now) {
  Runtime& r = rt_[g];
  // Latency counts from the first of the releases that one run serves.
  if (r.release_cycles.load(std::memory_order_relaxed) == 0U) {
    r.release_cycles.store(now != 0U ? now : 1U, std::memory_order_relaxed);
  }
  backend::pend(g);
}

void Scheduler::on_tick() {
  if (!started_) return;
  const uint32_t next = ticks_lo_.load(std::memory_order_relaxed) + 1U;
  if (next == 0U) {
    ticks_hi_.store(ticks_hi_.load(std::memory_order_relaxed) + 1U,
                    std::memory_order_relaxed);
  }
  ticks_lo_.store(next, std::memory_order_release);
  const uint32_t now = backend::cycles();

  // Release lower-rate groups first so a long tick group cannot delay their
  // release timestamp.
  for (unsigned g = 1; g < count_; g++) {
    if (!due(g)) continue;
    if (rt_[g].periodic.load(std::memory_order_acquire)) {
      rt_[g].overruns.fetch_add(1, std::memory_order_relaxed);
      if (cfg_[g].deadline == Deadline::hard) {
        hard_overrun_.store(true, std::memory_order_relaxed);
      }
      continue;
    }
    rt_[g].periodic.store(true, std::memory_order_relaxed);
    release(g, now);
  }

  if (count_ > 0 && due(0)) {
    rt_[0].release_cycles.store(now, std::memory_order_relaxed);
    run_group(0);
  }
}

void Scheduler::wake(unsigned g) {
  if (!started_ || g == 0 || g >= count_) return;
  release(g, backend::cycles());
}

void Scheduler::hold(unsigned g, bool held) {
  if (g < max_groups) rt_[g].periodic.store(held, std::memory_order_relaxed);
}

void Scheduler::run_group(unsigned g) {
  if (g >= count_ || cfg_[g].fn == nullptr) return;
  // From here a wake or a tick asks for another run and stamps its own release.
  // Taking the stamp is one step, so that neither run can get the other's.
  uint32_t start =
      rt_[g].release_cycles.exchange(0U, std::memory_order_relaxed);
  // A wake just before that step was served by the run that took the stamp, but
  // has asked for this one too.
  if (start == 0U) start = backend::cycles();
  const bool periodic = rt_[g].periodic.load(std::memory_order_relaxed);
  cfg_[g].fn();
  if (periodic) rt_[g].periodic.store(false, std::memory_order_release);
  const uint32_t elapsed = backend::cycles() - start;
  const uint32_t cpu = backend::cycles_per_us();
  const uint32_t us = cpu > 0 ? elapsed / cpu : 0;
  rt_[g].runs.fetch_add(1, std::memory_order_relaxed);
  rt_[g].last_us.store(us, std::memory_order_relaxed);
  uint32_t prev = rt_[g].max_us.load(std::memory_order_relaxed);
  while (us > prev && !rt_[g].max_us.compare_exchange_weak(
                          prev, us, std::memory_order_relaxed)) {
  }
  if (g == 0 && us >= 1000U * cfg_[0].divider) {
    rt_[0].overruns.fetch_add(1, std::memory_order_relaxed);
    if (cfg_[0].deadline == Deadline::hard) {
      hard_overrun_.store(true, std::memory_order_relaxed);
    }
  }
}

GroupStats Scheduler::stats(unsigned g) const {
  if (g >= count_) return GroupStats{};
  return GroupStats{
      rt_[g].runs.load(std::memory_order_relaxed),
      rt_[g].overruns.load(std::memory_order_relaxed),
      rt_[g].last_us.load(std::memory_order_relaxed),
      rt_[g].max_us.load(std::memory_order_relaxed),
  };
}

void Scheduler::reset_max() {
  for (unsigned g = 0; g < count_; g++) {
    rt_[g].max_us.store(0, std::memory_order_relaxed);
  }
}

}  // namespace mucore::sched

// NVIC rate-group scheduler.
// Group 0 runs inside the 1 kHz tick; groups 1..max_groups-1 each own a spare
// NVIC line pended by the tick (or by wake()) at descending priority.
//
// A periodic release overruns when the group has not yet finished the run that
// serves its previous periodic release. Runs caused only by wake() never count
// as overruns: a tick that lands during one pends the group again.
#pragma once

#include <atomic>
#include <cstdint>

namespace mucore::sched {

inline constexpr unsigned max_groups = 6;

enum class Deadline : uint8_t { hard, soft };

struct GroupConfig {
  const char* name = "";
  uint16_t divider =
      1;  // tick divider (1 = 1 kHz, 2 = 500 Hz, 5 = 200 Hz, 100 = 10 Hz)
  uint8_t priority = 0;  // NVIC priority (lower number = higher priority)
  Deadline deadline = Deadline::hard;
  void (*fn)() = nullptr;
  uint16_t phase = 0;  // tick offset within divider to stagger releases
};

struct GroupStats {
  uint32_t runs = 0;
  uint32_t overruns = 0;
  uint32_t last_us = 0;
  uint32_t max_us = 0;
};

class Scheduler {
 public:
  void reset();
  bool add(const GroupConfig& cfg);
  void start();
  void on_tick();
  // Run group g as soon as its priority allows. A wake while the group is
  // running runs it once more afterwards, so an event that the current run has
  // already passed is still served; wakes before a run starts coalesce.
  void wake(unsigned g);
  void run_group(unsigned g);
  // Test backends only: mark g's periodic release as unfinished, as if its run
  // were in progress, or clear the mark.
  void hold(unsigned g, bool held);

  unsigned count() const { return count_; }
  // Safe to call from any context, including ones the tick can preempt.
  uint64_t ticks() const;
  // g must be below count().
  const GroupConfig& config(unsigned g) const { return cfg_[g]; }
  GroupStats stats(unsigned g) const;
  bool hard_overrun() const {
    return hard_overrun_.load(std::memory_order_relaxed);
  }
  void reset_max();

 private:
  // The initial value is all zeros, so that the scheduler needs no initialiser
  // in flash.
  struct Slot : GroupConfig {
    constexpr Slot() : GroupConfig{nullptr, 0, 0, Deadline::hard, nullptr, 0} {}
    uint16_t countdown = 0;  // ticks until the next periodic release
  };

  struct Runtime {
    std::atomic<uint32_t> runs{0};
    std::atomic<uint32_t> overruns{0};
    std::atomic<uint32_t> release_cycles{0};
    std::atomic<uint32_t> last_us{0};
    std::atomic<uint32_t> max_us{0};
    // Set by the tick that releases the group, cleared when the run that serves
    // that release ends.
    std::atomic<bool> periodic{false};
    // release_cycles holds the release time of a run that has not started.
    std::atomic<bool> stamped{false};
  };

  // Count one tick for group g; true if it is due for release on this one.
  bool due(unsigned g);
  void release(unsigned g, uint32_t now);

  Slot cfg_[max_groups]{};
  Runtime rt_[max_groups]{};
  unsigned count_ = 0;
  std::atomic<uint32_t> ticks_lo_{0};
  std::atomic<uint32_t> ticks_hi_{0};
  bool started_ = false;
  std::atomic<bool> hard_overrun_{false};
};

Scheduler& scheduler();

// Implemented by mucore/arch/cortex_m/sched_backend.cpp (or
// mucore/chip/host/platform.cpp on host).
namespace backend {
void attach(unsigned g, uint8_t priority);
// Request a run of g. Must hold while g is running, so that g then runs again.
void pend(unsigned g);
uint32_t cycles();
uint32_t cycles_per_us();
}  // namespace backend

}  // namespace mucore::sched

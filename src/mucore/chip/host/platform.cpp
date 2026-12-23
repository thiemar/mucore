// Deterministic simulated clock and scheduler backend for host unit tests.
#include "mucore/chip/host/platform.hpp"

#include <cstdlib>
#include <cstring>

#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::host {

namespace {

uint64_t g_time_us = 0;
bool g_busy[sched::max_groups]{};
bool g_pending[sched::max_groups]{};
uint8_t g_prio[sched::max_groups]{};
bool g_auto_run = true;
bool g_abnormal_reset = false;

// Run g until no request for it is left, as its interrupt line would.
void run_now(unsigned g) {
  g_busy[g] = true;
  while (g_pending[g]) {
    g_pending[g] = false;
    sched::scheduler().run_group(g);
  }
  g_busy[g] = false;
}

}  // namespace

void set_time_us(uint64_t t) { g_time_us = t; }
void advance_us(uint64_t dt) { g_time_us += dt; }
void set_abnormal_reset(bool abnormal) { g_abnormal_reset = abnormal; }

void set_group_busy(unsigned g, bool b) {
  if (g >= sched::max_groups) return;
  g_busy[g] = b;
  sched::scheduler().hold(g, b);
  if (!b && g_auto_run) run_now(g);
}

void set_auto_run_groups(bool enable) { g_auto_run = enable; }

void drain_pending_groups(uint8_t below) {
  for (;;) {
    unsigned best = sched::max_groups;
    for (unsigned g = 1; g < sched::max_groups; g++) {
      if (g_pending[g] && !g_busy[g] && g_prio[g] < below &&
          (best == sched::max_groups || g_prio[g] < g_prio[best])) {
        best = g;
      }
    }
    if (best == sched::max_groups) break;
    g_pending[best] = false;
    g_busy[best] = true;
    sched::scheduler().run_group(best);
    g_busy[best] = false;
  }
}

}  // namespace mucore::host

namespace mucore::platform {

uint64_t time_us() { return host::g_time_us; }
void delay_us(uint32_t us) { host::g_time_us += us; }

size_t unique_id(uint8_t* out, size_t max) {
  static constexpr uint8_t uid[12] = {0x54, 0x48, 0x4D, 0x52, 0x55, 0x43,
                                      0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
  const size_t n = max < sizeof(uid) ? max : sizeof(uid);
  std::memcpy(out, uid, n);
  return n;
}

void watchdog_start(uint32_t) {}
void watchdog_kick() {}
[[noreturn]] void reset() { std::abort(); }
const char* reset_cause() {
  return host::g_abnormal_reset ? "watchdog" : "power-on";
}
bool reset_was_abnormal() { return host::g_abnormal_reset; }

}  // namespace mucore::platform

namespace mucore::sched::backend {

void attach(unsigned g, uint8_t priority) {
  if (g < max_groups) {
    host::g_prio[g] = priority;
    host::g_busy[g] = false;
    host::g_pending[g] = false;
  }
}

void pend(unsigned g) {
  if (g >= max_groups) return;
  host::g_pending[g] = true;
  if (host::g_auto_run && !host::g_busy[g]) host::run_now(g);
}
uint32_t cycles() { return static_cast<uint32_t>(host::g_time_us); }
uint32_t cycles_per_us() { return 1U; }

}  // namespace mucore::sched::backend

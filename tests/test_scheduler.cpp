#include "check.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/core/scheduler.hpp"

namespace {

int g0 = 0;
int g1 = 0;
int g2 = 0;
int g3 = 0;
int g4 = 0;
int g5 = 0;

void fn0() {
  g0++;
  mucore::host::advance_us(10);
}
void fn1() {
  g1++;
  mucore::host::advance_us(25);
}
void fn2() {
  g2++;
  mucore::host::advance_us(40);
}
void fn3() {
  g3++;
  mucore::host::advance_us(15);
}
void fn4() {
  g4++;
  mucore::host::advance_us(5);
}
void fn5() {
  g5++;
  mucore::host::advance_us(8);
}

void test_validation_and_limits() {
  using namespace mucore;

  auto& s = sched::scheduler();
  s.reset();
  CHECK(s.count() == 0);
  CHECK(s.ticks() == 0);
  CHECK(!s.hard_overrun());

  // Calls before start() are no-ops.
  s.on_tick();
  s.wake(1);

  // Invalid configurations rejected.
  CHECK(!s.add({"zero_div", 0, 1, sched::Deadline::hard, fn0}));
  CHECK(!s.add({"null_fn", 1, 1, sched::Deadline::hard, nullptr}));
  CHECK(s.count() == 0);

  // Fill all max_groups slots (6 groups: 0..5).
  CHECK(s.add({"g0", 1, 2, sched::Deadline::hard, fn0}));
  CHECK(s.add({"g1", 2, 4, sched::Deadline::hard, fn1}));
  CHECK(s.add({"g2", 5, 6, sched::Deadline::soft, fn2}));
  CHECK(s.add({"g3", 10, 8, sched::Deadline::soft, fn3}));
  CHECK(s.add({"g4", 20, 10, sched::Deadline::soft, fn4}));
  CHECK(s.add({"g5", 50, 12, sched::Deadline::soft, fn5}));
  CHECK(s.count() == sched::max_groups);

  // Beyond max_groups rejected.
  CHECK(!s.add({"overflow", 1, 14, sched::Deadline::soft, fn0}));

  s.start();
  CHECK(!s.add({"after_start", 1, 14, sched::Deadline::soft, fn0}));

  // Out-of-range stats return zeroed struct; invalid wake indices are ignored.
  const auto oob = s.stats(sched::max_groups);
  CHECK(oob.runs == 0 && oob.overruns == 0 && oob.last_us == 0 &&
        oob.max_us == 0);
  s.wake(0);
  s.wake(sched::max_groups);
  s.run_group(sched::max_groups);
}

void test_dividers_overruns_and_stats() {
  using namespace mucore;

  g0 = g1 = g2 = g3 = g4 = g5 = 0;
  host::set_time_us(0);
  host::set_auto_run_groups(true);

  auto& s = sched::scheduler();
  s.reset();
  CHECK(s.add({"tick", 1, 2, sched::Deadline::hard, fn0}));
  CHECK(s.add({"fast", 2, 4, sched::Deadline::hard, fn1}));
  CHECK(s.add({"slow", 5, 6, sched::Deadline::soft, fn2}));
  CHECK(s.count() == 3);
  s.start();

  for (int i = 0; i < 10; i++) {
    s.on_tick();
  }
  CHECK(s.ticks() == 10);
  CHECK(g0 == 10);
  CHECK(g1 == 5);
  CHECK(g2 == 2);
  CHECK(!s.hard_overrun());
  CHECK(s.stats(0).runs == 10);
  CHECK(s.stats(1).runs == 5);
  CHECK(s.stats(2).runs == 2);
  CHECK(s.stats(1).max_us >= 25);
  CHECK(s.stats(2).max_us >= 40);

  // reset_max clears max_us without clearing run counts.
  s.reset_max();
  CHECK(s.stats(1).max_us == 0);
  CHECK(s.stats(1).runs == 5);

  // Wake triggers an immediate out-of-band run of group 2.
  s.wake(2);
  CHECK(g2 == 3);
  CHECK(s.stats(2).runs == 3);

  // Soft deadline overrun increments overruns but does NOT latch hard_overrun.
  host::set_group_busy(2, true);
  for (int i = 0; i < 5; i++) {
    s.on_tick();
  }
  CHECK(s.stats(2).overruns == 1);
  CHECK(!s.hard_overrun());
  host::set_group_busy(2, false);

  // Hard deadline overrun increments overruns AND latches hard_overrun.
  host::set_group_busy(1, true);
  s.on_tick();
  s.on_tick();
  CHECK(s.stats(1).overruns >= 1);
  CHECK(s.hard_overrun());
  host::set_group_busy(1, false);
}

void test_phase_and_group0_overrun() {
  using namespace mucore;

  static int phase_ticks[4];
  static int phase_n;
  phase_n = 0;

  host::set_time_us(0);
  host::set_auto_run_groups(true);

  auto& s = sched::scheduler();
  s.reset();
  CHECK(s.add(
      {"tick", 1, 2, sched::Deadline::hard, []() { host::advance_us(1200); }}));
  CHECK(s.add({"phased", 4, 4, sched::Deadline::soft,
               []() {
                 if (phase_n < 4) {
                   phase_ticks[phase_n++] =
                       static_cast<int>(sched::scheduler().ticks() - 1);
                 }
               },
               2}));
  s.start();

  for (int i = 0; i < 8; i++) {
    s.on_tick();
  }
  CHECK(phase_n == 2);
  CHECK(phase_ticks[0] == 2);
  CHECK(phase_ticks[1] == 6);
  // Group 0 ran 1200 us > 1000 us period -> hard overrun detected.
  CHECK(s.stats(0).overruns == 8);
  CHECK(s.hard_overrun());
}

// Each group runs on exactly the ticks with tick % divider == phase % divider.
void test_release_ticks_match_divider_and_phase() {
  using namespace mucore;

  static uint32_t runs[sched::max_groups];
  static constexpr uint16_t dividers[sched::max_groups] = {1,  2,   5,
                                                           10, 100, 65535};
  static constexpr uint16_t phases[sched::max_groups] = {0,  1,  7,
                                                         10, 99, 65534};
  host::set_time_us(0);
  host::set_auto_run_groups(true);
  auto& s = sched::scheduler();
  s.reset();
  static void (*const fns[sched::max_groups])() = {
      [] { runs[0]++; }, [] { runs[1]++; }, [] { runs[2]++; },
      [] { runs[3]++; }, [] { runs[4]++; }, [] { runs[5]++; }};
  for (unsigned g = 0; g < sched::max_groups; g++) {
    runs[g] = 0;
    CHECK(
        s.add({"g", dividers[g], 2, sched::Deadline::hard, fns[g], phases[g]}));
  }
  s.start();

  uint32_t expected[sched::max_groups] = {};
  bool match = true;
  for (uint32_t tick = 0; tick < 140000U; tick++) {
    s.on_tick();
    for (unsigned g = 0; g < sched::max_groups; g++) {
      if (tick % dividers[g] == phases[g] % dividers[g]) expected[g]++;
      match = match && runs[g] == expected[g];
    }
  }
  CHECK(match);
  CHECK(runs[5] == 2);  // the longest divider, at its last phase
  CHECK(s.ticks() == 140000U);
}

void test_deferred_priority_ordering() {
  using namespace mucore;

  host::set_time_us(0);
  host::set_auto_run_groups(false);

  auto& s = sched::scheduler();
  s.reset();
  static int order[3];
  static int idx;
  order[0] = order[1] = order[2] = 0;
  idx = 0;

  CHECK(s.add({"t", 1, 2, sched::Deadline::hard, []() {}}));
  CHECK(s.add(
      {"low", 1, 10, sched::Deadline::soft, []() { order[idx++] = 10; }}));
  CHECK(
      s.add({"high", 1, 4, sched::Deadline::hard, []() { order[idx++] = 4; }}));
  CHECK(
      s.add({"mid", 1, 6, sched::Deadline::soft, []() { order[idx++] = 6; }}));
  s.start();

  s.on_tick();
  // Drain only groups more urgent than priority 8 -> high(4), mid(6), NOT low.
  host::drain_pending_groups(8);
  CHECK(idx == 2);
  CHECK(order[0] == 4);
  CHECK(order[1] == 6);
  host::drain_pending_groups();
  CHECK(idx == 3);
  CHECK(order[2] == 10);

  host::set_auto_run_groups(true);
}

// A wake that lands while the group runs must run it again: the run may already
// have passed the point where it looks for the event.
void test_wake_during_run_runs_again() {
  using namespace mucore;

  host::set_time_us(0);
  host::set_auto_run_groups(false);

  auto& s = sched::scheduler();
  s.reset();
  static int runs;
  runs = 0;
  CHECK(s.add({"tick", 1, 2, sched::Deadline::hard, []() {}}));
  CHECK(s.add({"rx", 100, 6, sched::Deadline::soft,
               []() {
                 host::advance_us(30);
                 if (++runs == 1) sched::scheduler().wake(1);
                 host::advance_us(20);
               },
               50}));
  s.start();

  s.wake(1);
  s.wake(1);  // coalesces with the wake that has not started yet
  host::drain_pending_groups();
  CHECK(runs == 2);
  CHECK(s.stats(1).runs == 2);
  CHECK(s.stats(1).overruns == 0);
  // The second run counts from its own wake (30 us into the first run), so its
  // latency is the 20 us left of that run plus its own 50 us.
  CHECK(s.stats(1).last_us == 70);

  // The same applies when groups run as soon as they are pended.
  host::set_auto_run_groups(true);
  runs = 0;
  s.wake(1);
  CHECK(runs == 2);
}

// A wake that comes after a run has been entered, but before it takes its
// release time, is served by that run and still asks for another. That one has
// no release time of its own, and must not count from the one already taken.
void test_run_without_release_time_counts_from_its_start() {
  using namespace mucore;

  host::set_time_us(1000);
  host::set_auto_run_groups(false);

  auto& s = sched::scheduler();
  s.reset();
  CHECK(s.add({"tick", 1, 2, sched::Deadline::hard, []() {}}));
  CHECK(s.add({"rx", 100, 6, sched::Deadline::soft,
               []() { host::advance_us(10); }, 50}));
  s.start();

  s.wake(1);
  host::advance_us(100);
  host::drain_pending_groups();
  CHECK(s.stats(1).last_us == 110);
  s.run_group(1);
  CHECK(s.stats(1).last_us == 10);
  CHECK(s.stats(1).max_us == 110);

  host::set_auto_run_groups(true);
}

void test_tick_during_woken_run_is_not_an_overrun() {
  using namespace mucore;

  host::set_time_us(0);
  host::set_auto_run_groups(false);

  auto& s = sched::scheduler();
  s.reset();
  static int ticks_in_run;
  static int runs;
  ticks_in_run = 0;
  runs = 0;
  CHECK(s.add({"tick", 1, 2, sched::Deadline::hard, []() {}}));
  CHECK(s.add({"loop", 1, 6, sched::Deadline::hard, []() {
                 runs++;
                 const int n = ticks_in_run;
                 ticks_in_run = 0;
                 for (int i = 0; i < n; i++) sched::scheduler().on_tick();
               }}));
  s.start();

  // The tick preempts a run that only a wake asked for: the periodic run
  // follows, and nothing was missed.
  ticks_in_run = 1;
  s.wake(1);
  host::drain_pending_groups();
  CHECK(runs == 2);
  CHECK(s.stats(1).overruns == 0);
  CHECK(!s.hard_overrun());

  // The next release finds the periodic run finished.
  s.on_tick();
  host::drain_pending_groups();
  CHECK(runs == 3);
  CHECK(s.stats(1).overruns == 0);

  // A second periodic release during that same woken run is a real overrun.
  ticks_in_run = 2;
  s.wake(1);
  host::drain_pending_groups();
  CHECK(s.stats(1).overruns == 1);
  CHECK(s.hard_overrun());

  host::set_auto_run_groups(true);
}

}  // namespace

int main() {
  test_validation_and_limits();
  test_dividers_overruns_and_stats();
  test_phase_and_group0_overrun();
  test_release_ticks_match_divider_and_phase();
  test_deferred_priority_ordering();
  test_wake_during_run_runs_again();
  test_run_without_release_time_counts_from_its_start();
  test_tick_during_woken_run_is_not_an_overrun();
  return test::result();
}

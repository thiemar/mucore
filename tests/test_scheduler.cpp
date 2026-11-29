#include "check.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/core/scheduler.hpp"

namespace {

int g0 = 0, g1 = 0, g2 = 0;

void fn0() { g0++; mucore::host::advance_us(10); }
void fn1() { g1++; mucore::host::advance_us(25); }
void fn2() { g2++; mucore::host::advance_us(40); }

}  // namespace

int main()
{
    using namespace mucore;

    host::set_time_us(0);
    host::set_auto_run_groups(true);

    auto& s = sched::scheduler();
    s.reset();
    CHECK(!s.add({"bad", 0, 1, sched::Deadline::hard, fn0}));
    CHECK(!s.add({"bad", 1, 1, sched::Deadline::hard, nullptr}));
    CHECK(s.add({"tick",   1, 2, sched::Deadline::hard, fn0}));
    CHECK(s.add({"fast",   2, 4, sched::Deadline::hard, fn1}));
    CHECK(s.add({"slow",   5, 6, sched::Deadline::soft, fn2}));
    CHECK(s.count() == 3);
    s.start();

    for (int i = 0; i < 10; i++) {
        s.on_tick();
    }
    CHECK(g0 == 10);
    CHECK(g1 == 5);
    CHECK(g2 == 2);
    CHECK(!s.hard_overrun());
    CHECK(s.stats(1).max_us >= 25);

    // Wake triggers an immediate out-of-band run of group 2.
    s.wake(2);
    CHECK(g2 == 3);

    // Busy group on deadline records an overrun and flags hard_overrun for hard groups.
    host::set_group_busy(1, true);
    s.on_tick();
    CHECK(s.stats(1).overruns == 1);
    CHECK(s.hard_overrun());
    host::set_group_busy(1, false);

    // Priority ordering when deferred.
    host::set_auto_run_groups(false);
    s.reset();
    int order[2] = {0, 0};
    int idx = 0;
    static int* ord_ptr = order;
    static int* idx_ptr = &idx;
    CHECK(s.add({"t", 1, 2, sched::Deadline::hard, []() {}}));
    CHECK(s.add({"low", 1, 10, sched::Deadline::soft, []() { ord_ptr[(*idx_ptr)++] = 10; }}));
    CHECK(s.add({"high", 1, 4, sched::Deadline::hard, []() { ord_ptr[(*idx_ptr)++] = 4; }}));
    s.start();
    s.on_tick();
    host::drain_pending_groups();
    CHECK(idx == 2);
    CHECK(order[0] == 4);
    CHECK(order[1] == 10);

    return test::result();
}

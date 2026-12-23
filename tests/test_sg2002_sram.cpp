// Host tests for the SG2002 SRAM handover and big-core jobs (chip/sg2002/
// sram.cpp). The SRAM is host memory at its own address. The big core is a
// thread that runs µBL's park loop and, once moved, µcore's DDR loop. The two
// cores take turns on a simulated clock, so every run is the same.
#include <pthread.h>
#include <sys/mman.h>

#include <csetjmp>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "check.hpp"
#include "mubl/board.h"
#include "mucore/chip/sg2002/sram.hpp"

namespace sram = mucore::sg2002::sram;
namespace big = mucore::sg2002::big;

extern "C" {
// sram.cpp, called by big_core.S.
void mucore_sg2002_big_loop(volatile void* ctl);
void mucore_sg2002_big_trapped(volatile void* ctl, uint64_t mcause,
                               uint64_t mepc, uint64_t mtval);
// Stand-ins for big_core.S and the time CSR, called by sram.cpp.
uint64_t mucore_sg2002_big_run_cached(uint64_t park_job);
uint64_t mucore_sg2002_big_enter(uint64_t ctl);
uint64_t mucore_riscv64_host_time();
}

namespace {

constexpr uintptr_t kSram = 0x0C000000U;
constexpr size_t kSramWords = 0x40000U / 8U;
constexpr uint64_t kTicksPerUs = 25U;
constexpr uint64_t kRejoined = 0x4E494F4A52U;  // REJOINED in big_core.S

using Job = uint64_t (*)(uint64_t);

// ---- Clock ------------------------------------------------------------------

// Only the core whose turn it is runs. Reading the clock takes 0.2 us (more
// during a long job) and passes the turn to the other core.
pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t turned = PTHREAD_COND_INITIALIZER;
bool big_turn = false;
uint64_t ticks = 0;
uint64_t ticks_per_read = 5U;
thread_local bool on_big = false;

uint64_t read_clock() {
  pthread_mutex_lock(&mutex);
  ticks += ticks_per_read;
  big_turn = !on_big;
  pthread_cond_broadcast(&turned);
  while (big_turn != on_big) pthread_cond_wait(&turned, &mutex);
  const uint64_t t = ticks;
  pthread_mutex_unlock(&mutex);
  return t;
}

void wait_us(uint64_t us) {
  const uint64_t until = read_clock() + us * kTicksPerUs;
  while (read_clock() < until) {
  }
}

// ---- The big core -----------------------------------------------------------

std::jmp_buf trap_vector;
uint64_t big_stall_us = 0;  // before µBL's loop takes the next job

// End the running big-core job with a trap.
[[noreturn]] void trap() { std::longjmp(trap_vector, 1); }

// Function addresses pass through 64-bit fields.
Job job_at(uint64_t entry) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<Job>(static_cast<uintptr_t>(entry));
}

// µBL's wait_for_jobs() and its trap vector.
void* big_core(void* /*arg*/) {
  on_big = true;
  volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  for (;;) {
    wait_us(2U);
    if (p->state != MUBL_SG2002_BIG_POSTED) continue;
    if (big_stall_us != 0U) {
      wait_us(big_stall_us);
      big_stall_us = 0U;
    }
    p->state = MUBL_SG2002_BIG_BUSY;
    if (setjmp(trap_vector) == 0) {
      p->result = job_at(p->entry)(p->arg);
      p->jobs = p->jobs + 1U;
      p->state = MUBL_SG2002_BIG_DONE_;
    } else {
      p->mcause = 2U;
      p->mepc = 0xB1U;
      p->jobs = p->jobs + 1U;
      p->state = MUBL_SG2002_BIG_FAULT_;
    }
  }
  return nullptr;
}

// ---- Jobs -------------------------------------------------------------------

uint64_t add_one(uint64_t n) { return n + 1U; }

uint64_t run_for_us(uint64_t us) {
  if (us > 10000U) ticks_per_read = 250U;
  wait_us(us);
  ticks_per_read = 5U;
  return us;
}

uint64_t trapping(uint64_t /*arg*/) { trap(); }

// Wait for the last job, for at most `us`.
big::Poll finish(uint64_t* result, uint64_t us = 1000U) {
  const uint64_t until = read_clock() + us * kTicksPerUs;
  big::Poll p = big::Poll::running;
  while ((p = big::poll(result)) == big::Poll::running &&
         read_clock() < until) {
  }
  return p;
}

bool job_runs() {
  uint64_t result = 0;
  return big::ready() && big::run(add_one, 41U) &&
         finish(&result) == big::Poll::done && result == 42U;
}

// ---- The SRAM ---------------------------------------------------------------

volatile uint64_t* sram_word(size_t i) {
  // Mapped by main() at the chip's own address.
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<volatile uint64_t*>(kSram) + i;
}

uint64_t ubl_word(size_t i) { return (i * 0x9E3779B97F4A7C15U) ^ 0x5AU; }

// The user (the TPU) overwrites all of the SRAM.
void scribble() {
  for (size_t i = 0; i < kSramWords; i++) *sram_word(i) = ~uint64_t{i};
}

// µBL and its handoff block are as they were at the start. (The park block is
// in use; job_runs() tests it.)
bool ubl_intact() {
  for (size_t i = 0; i < MUBL_BL_SIZE / 8U; i++) {
    if (*sram_word(i) != ubl_word(i)) return false;
  }
  constexpr size_t kHandoff = (MUBL_RAM_BASE - kSram) / 8U;
  for (size_t i = kHandoff; i < kHandoff + 8U; i++) {
    if (*sram_word(i) != ubl_word(i)) return false;
  }
  return true;
}

void test_handover() {
  CHECK(!sram::vacated() && !big::in_ddr());
  CHECK(sram::ddr() && job_runs());
  CHECK(sram::restore());  // nothing to do

  for (int i = 0; i < 2; i++) {
    CHECK(sram::vacate(1000U) == sram::Status::ok);
    CHECK(sram::vacated() && big::in_ddr());
    CHECK(sram::vacate(1000U) == sram::Status::ok);  // again: no change
    scribble();
    CHECK(sram::ddr().bytes == uint64_t{256U} << 20U);
    CHECK(job_runs() && job_runs());
    CHECK(big::run(trapping, 0U) && finish(nullptr) == big::Poll::fault);
    CHECK(big::last_trap().mepc == 0xDDU);
    CHECK(job_runs());
    CHECK(sram::restore());
    CHECK(!sram::vacated() && !big::in_ddr() && ubl_intact());
    CHECK(job_runs());
  }
}

// What a job returned, or how it trapped, can still be read after its queue has
// been given up.
void test_outcomes() {
  uint64_t result = 0;
  CHECK(big::run(run_for_us, 20U) && finish(&result) == big::Poll::done);
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  result = 0;
  CHECK(big::poll(&result) == big::Poll::done && result == 20U);
  CHECK(big::ready());

  CHECK(big::run(run_for_us, 30U) && finish(&result) == big::Poll::done);
  scribble();
  CHECK(sram::restore());
  result = 0;
  CHECK(big::poll(&result) == big::Poll::done && result == 30U);

  // From the DDR queue, across a restore() and another vacate().
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  result = 0;
  CHECK(big::poll(&result) == big::Poll::done && result == 30U);
  CHECK(big::run(trapping, 0U) && finish(nullptr) == big::Poll::fault);
  CHECK(sram::restore());
  CHECK(big::poll(nullptr) == big::Poll::fault);
  CHECK(big::last_trap().mepc == 0xDDU);
  CHECK(big::run(trapping, 0U) && finish(nullptr) == big::Poll::fault);
  CHECK(big::last_trap().mepc == 0xB1U);
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  CHECK(big::poll(nullptr) == big::Poll::fault);
  CHECK(big::last_trap().mepc == 0xB1U);
  CHECK(job_runs() && big::last_trap().mepc == 0xB1U);
  CHECK(sram::restore());

  // A job still running when restore() is called is waited for.
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  CHECK(big::run(run_for_us, 500U));
  wait_us(50U);
  CHECK(big::poll(nullptr) == big::Poll::running);
  CHECK(sram::restore());
  result = 0;
  CHECK(big::poll(&result) == big::Poll::done && result == 500U);

  // One that has not been started is reported, not left "running".
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  CHECK(big::run(add_one, 1U));
  CHECK(sram::restore());
  CHECK(big::poll(nullptr) == big::Poll::fault);
  CHECK(job_runs());
}

// A vacate() that gives up on a slow big core can be repeated, and does not
// stop restore() from working.
void test_vacate_timeout() {
  // No time to spare for the big core's current job, but it has none.
  CHECK(sram::vacate(0U) == sram::Status::ok);
  CHECK(sram::restore() && job_runs());
  CHECK(big::run(run_for_us, 100U));
  CHECK(sram::vacate(0U) == sram::Status::big_busy);
  CHECK(finish(nullptr) == big::Poll::done);

  // Slow, but back before vacate() returns.
  big_stall_us = 1500U;
  CHECK(sram::vacate(0U) == sram::Status::big_timeout);
  CHECK(!sram::vacated() && !big::in_ddr() && big::ready());
  CHECK(sram::vacate(0U) == sram::Status::ok);
  CHECK(sram::restore() && ubl_intact() && job_runs());

  // Slower: the next vacate() waits for it, for as long as it may.
  big_stall_us = 5000U;
  CHECK(sram::vacate(0U) == sram::Status::big_timeout);
  CHECK(!big::ready());
  CHECK(sram::vacate(100U) == sram::Status::big_timeout);
  CHECK(sram::vacate(10000U) == sram::Status::ok);
  CHECK(sram::restore() && ubl_intact() && job_runs());

  // Back later, and its result replaced by another job's.
  big_stall_us = 5000U;
  CHECK(sram::vacate(0U) == sram::Status::big_timeout);
  wait_us(5000U);
  CHECK(job_runs());
  CHECK(sram::restore() && ubl_intact() && job_runs());
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  CHECK(sram::restore() && job_runs());

  // restore() waits for it too.
  big_stall_us = 5000U;
  CHECK(sram::vacate(0U) == sram::Status::big_timeout);
  CHECK(sram::restore() && big::ready());
}

bool user_stops = false;
bool stop_user(void* /*ctx*/, bool /*wait*/) { return user_stops; }

// After a restore() that failed half way, nobody gets the SRAM until another
// one succeeds.
void test_unfinished_restore() {
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  scribble();

  // The user did not stop: it keeps the SRAM.
  sram::set_user(stop_user, nullptr);
  CHECK(!sram::restore());
  CHECK(sram::vacated() && !sram::restore_unfinished());
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  CHECK(*sram_word(0) == ~uint64_t{0});
  user_stops = true;

  // The big core is busy for longer than restore() waits. µBL is back in the
  // SRAM by then, and the big core returns to it when its job ends.
  CHECK(big::run(run_for_us, 150000U));
  wait_us(50U);
  CHECK(!sram::restore());
  CHECK(ubl_intact());
  CHECK(!sram::vacated() && sram::restore_unfinished());
  CHECK(sram::vacate(0U) == sram::Status::restoring);
  CHECK(!big::ready());
  uint64_t result = 0;
  CHECK(finish(&result, 100000U) == big::Poll::done && result == 150000U);
  wait_us(10U);
  CHECK(job_runs());  // on µBL's queue
  CHECK(!sram::vacated());
  CHECK(sram::vacate(1000U) == sram::Status::restoring);
  CHECK(sram::restore());
  CHECK(ubl_intact() && !sram::restore_unfinished());
  CHECK(job_runs());

  sram::set_user(nullptr, nullptr);
  CHECK(sram::vacate(1000U) == sram::Status::ok);
  scribble();
  CHECK(job_runs());
  CHECK(sram::restore() && ubl_intact() && job_runs());
}

}  // namespace

uint64_t mucore_riscv64_host_time() { return read_clock(); }

uint64_t mucore_sg2002_big_run_cached(uint64_t park_job) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  const auto* job = reinterpret_cast<const volatile uint64_t*>(
      static_cast<uintptr_t>(park_job));
  return job_at(job[0])(job[1]);
}

// big_core.S: serve jobs from the DDR until asked to rejoin. A trap is recorded
// and the loop restarted.
uint64_t mucore_sg2002_big_enter(uint64_t ctl) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  auto* c = reinterpret_cast<volatile void*>(static_cast<uintptr_t>(ctl));
  if (setjmp(trap_vector) != 0) mucore_sg2002_big_trapped(c, 2U, 0xDDU, 0U);
  mucore_sg2002_big_loop(c);
  return kRejoined;
}

int main() {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  void* const at = reinterpret_cast<void*>(kSram);
  if (mmap(at, kSramWords * 8U, PROT_READ | PROT_WRITE,
           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != at) {
    std::perror("mapping the SRAM");
    return 1;
  }
  for (size_t i = 0; i < kSramWords; i++) *sram_word(i) = ubl_word(i);
  volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  p->magic = MUBL_SG2002_PARK_MAGIC;
  p->state = MUBL_SG2002_BIG_IDLE;
  p->jobs = 0U;
  p->ddr_magic = MUBL_SG2002_DDR_MAGIC;
  p->ddr_status = MUBL_SG2002_DDR_READY;
  p->ddr_size_word = 8U;  // 256 MiB

  pthread_t thread{};
  if (pthread_create(&thread, nullptr, big_core, nullptr) != 0) return 1;
  test_handover();
  test_outcomes();
  test_vacate_timeout();
  test_unfinished_restore();
  return test::result();
}

// SG2002: vacating the SRAM for the TPU and putting µBL back (sram.hpp), and
// the big core's job queue in the DDR (big_core.S runs its loop).
//
// Both cores run with their data caches off, so what one writes to the DDR or
// the SRAM the other reads there once a fence has pushed it out of the
// writer's store buffer.  Each field of the control block is written by one
// core only, except state, which passes between them as in µBL's park block.

// clang-format off
// board.h first: mubl_config.h and mubl_sg2002.h read its settings, and
// sram.hpp's mucore/mubl/sg2002.hpp then finds them set.
#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_sg2002.h"
#include "mucore/chip/sg2002/sram.hpp"
// clang-format on

#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"

namespace {

// The control block big_core.S and the loop below share with the small core.
// Offsets up to stack_top are big_core.S's CTL_*.
struct BigCtl {
  uint64_t ra;         // µBL's loop: saved by big_core.S on entry
  uint64_t sp;         //
  uint64_t s[12];      //
  uint64_t gp;         //
  uint64_t tp;         //
  uint64_t mtvec;      //
  uint64_t stack_top;  // the loop's stack, in the DDR
  uint32_t cmd;        // small core: kCmdRejoin
  uint32_t loop;       // big core: kLoopServing, then kLoopLeaving
  uint32_t state;      // MUBL_SG2002_BIG_IDLE ..., as in µBL's park block
  uint32_t jobs;       // big core: jobs finished or ended by a trap
  uint64_t entry;      // small core: the job
  uint64_t arg;        //
  uint64_t result;     // big core
  uint64_t mcause;     // big core: the trap that ended a job
  uint64_t mepc;       //
  uint64_t mtval;      //
  uint32_t traps;      // big core: every trap here, jobs' or not
  uint32_t reserved;
};

static_assert(offsetof(BigCtl, ra) == 0, "big_core.S CTL_RA");
static_assert(offsetof(BigCtl, sp) == 8, "big_core.S CTL_SP");
static_assert(offsetof(BigCtl, s) == 16, "big_core.S CTL_S0");
static_assert(offsetof(BigCtl, gp) == 112, "big_core.S CTL_GP");
static_assert(offsetof(BigCtl, tp) == 120, "big_core.S CTL_TP");
static_assert(offsetof(BigCtl, mtvec) == 128, "big_core.S CTL_MTVEC");
static_assert(offsetof(BigCtl, stack_top) == 136, "big_core.S CTL_STACK");

constexpr uint32_t kCmdRejoin = 0x4E494F4AU;    // "JOIN"
constexpr uint32_t kLoopServing = 0x56524553U;  // "SERV"
constexpr uint32_t kLoopLeaving = 0x45564145U;  // "EAVE"
// What big_core.S returns to µBL's loop when it rejoins (REJOINED, "RJOIN").
constexpr uint64_t kRejoined = 0x4E494F4A52ULL;

constexpr uint64_t kTicksPerUs = mucore::chip::time_hz / 1000000U;
constexpr uint64_t kPollTicks = 2U * kTicksPerUs;         // as µBL's loop: 2 us
constexpr uint64_t kRejoinTicks = 100000U * kTicksPerUs;  // 100 ms

}  // namespace

extern "C" {
// The control block and the loop's stack: in the DDR, as all of µcore.
BigCtl mucore_sg2002_big_ctl{};
alignas(16) uint8_t mucore_sg2002_big_stack[16384];

// big_core.S
uint64_t mucore_sg2002_big_enter(uint64_t ctl);
}

namespace {

volatile BigCtl* ctl() { return &mucore_sg2002_big_ctl; }

uint64_t now() {
  uint64_t t = 0;
  __asm volatile("rdtime %0" : "=r"(t));
  return t;
}

void fence() { __asm volatile("fence rw, rw" ::: "memory"); }

}  // namespace

// ---- The big core's side ----------------------------------------------------

// big_core.S, on the big core and its DDR stack: serve µcore's queue until
// told to rejoin µBL's loop.  Only the control block is touched here.
extern "C" __attribute__((used)) void mucore_sg2002_big_loop(
    volatile BigCtl* c) {
  c->loop = kLoopServing;
  fence();
  for (;;) {
    if (c->cmd == kCmdRejoin) {
      c->loop = kLoopLeaving;
      fence();
      return;
    }
    if (c->state == MUBL_SG2002_BIG_POSTED) {
      c->state = MUBL_SG2002_BIG_BUSY;
      fence();
      __asm volatile(
          "fence.i\n"
          ".4byte 0x0100000b\n"  // th.icache.iall: the job may be new code
          ".4byte 0x01a0000b\n"  // th.sync.i
          ::
              : "memory");
      // The job's address, as posted: the queue's point.
      // NOLINTNEXTLINE(performance-no-int-to-ptr)
      const auto job = reinterpret_cast<uint64_t (*)(uint64_t)>(
          static_cast<uintptr_t>(c->entry));
      const uint64_t result = job(c->arg);
      c->result = result;
      c->jobs = c->jobs + 1U;
      fence();
      c->state = MUBL_SG2002_BIG_DONE_;
      fence();
    }
    const uint64_t until = now() + kPollTicks;
    while (now() < until) {
    }
  }
}

// big_core.S's trap vector, on a fresh stack: a job (or the loop) trapped.
extern "C" __attribute__((used)) void mucore_sg2002_big_trapped(
    volatile BigCtl* c, uint64_t mcause, uint64_t mepc, uint64_t mtval) {
  c->traps = c->traps + 1U;
  if (c->state != MUBL_SG2002_BIG_BUSY) return;  // not a job's: carry on
  c->mcause = mcause;
  c->mepc = mepc;
  c->mtval = mtval;
  c->jobs = c->jobs + 1U;
  fence();
  c->state = MUBL_SG2002_BIG_FAULT_;
  fence();
}

// ---- The small core's side --------------------------------------------------

namespace mucore::sg2002 {

namespace {

// µBL's parts of the SRAM, each copied whole to the DDR.
struct Part {
  uintptr_t base;
  size_t words;
  uint64_t* copy;
  uint64_t sum;  // of the copy, to catch the DDR changing under it
};

constexpr uintptr_t kSramBase = 0x0C000000U;
constexpr uintptr_t kSramEnd = kSramBase + 0x40000U;
constexpr size_t kLowBytes = (MUBL_RAM_RESERVED + 7U) & ~size_t{7U};

static_assert(MUBL_FLASH_BASE == kSramBase && MUBL_BL_SIZE % 8U == 0U,
              "µBL is the first part of the SRAM");
static_assert(MUBL_RAM_BASE % 8U == 0U &&
                  MUBL_RAM_BASE >= MUBL_FLASH_BASE + MUBL_BL_SIZE &&
                  MUBL_RAM_BASE + kLowBytes <= MUBL_SG2002_PARK_ADDR,
              "the handoff block lies between µBL and the park block");
static_assert(MUBL_SG2002_PARK_ADDR % 8U == 0U &&
                  MUBL_SG2002_PARK_SIZE % 8U == 0U &&
                  MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE <= kSramEnd,
              "the park block lies in the SRAM");

uint64_t g_bl_copy[MUBL_BL_SIZE / 8U];
uint64_t g_low_copy[kLowBytes / 8U];
uint64_t g_park_copy[MUBL_SG2002_PARK_SIZE / 8U];

Part g_parts[] = {
    {MUBL_FLASH_BASE, MUBL_BL_SIZE / 8U, g_bl_copy, 0},
    {MUBL_RAM_BASE, kLowBytes / 8U, g_low_copy, 0},
    {MUBL_SG2002_PARK_ADDR, MUBL_SG2002_PARK_SIZE / 8U, g_park_copy, 0},
};
Part& g_low = g_parts[1];

bool g_moved = false;    // the big core was sent to the DDR loop
bool g_vacated = false;  // ... and µBL's parts are copied: the SRAM is free
bool g_restoring = false;
mubl::Sg2002Ddr g_ddr{};  // the DDR record, kept from before vacate()
sram::ParkCounts g_counts{};
sram::Quiesce g_quiesce = nullptr;
void* g_quiesce_ctx = nullptr;

// The parts' fixed addresses are the point.
// NOLINTBEGIN(performance-no-int-to-ptr)
volatile uint64_t* sram_words(const Part& p) {
  return reinterpret_cast<volatile uint64_t*>(p.base);
}
// NOLINTEND(performance-no-int-to-ptr)

uint64_t checksum(const uint64_t* w, size_t n) {
  uint64_t h = 0xCBF29CE484222325ULL;  // FNV-1a over words
  for (size_t i = 0; i < n; i++) {
    h ^= w[i];
    h *= 0x100000001B3ULL;
  }
  return h;
}

void take_copy(Part& p) {
  const volatile uint64_t* s = sram_words(p);
  for (size_t i = 0; i < p.words; i++) p.copy[i] = s[i];
  p.sum = checksum(p.copy, p.words);
}

void put_back(const Part& p) {
  volatile uint64_t* s = sram_words(p);
  for (size_t i = 0; i < p.words; i++) s[i] = p.copy[i];
  fence();
}

bool same(const Part& p) {
  const volatile uint64_t* s = sram_words(p);
  for (size_t i = 0; i < p.words; i++) {
    if (s[i] != p.copy[i]) return false;
  }
  return true;
}

bool stop_user(bool wait) {
  return g_quiesce == nullptr || g_quiesce(g_quiesce_ctx, wait);
}

sram::ParkCounts live_counts() {
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  sram::ParkCounts c;
  c.jobs = p->jobs;
  c.little_faults = p->little_faults;
  return c;
}

}  // namespace

namespace sram {

const char* status_name(Status s) {
  switch (s) {
    case Status::ok:
      return "ok";
    case Status::no_ddr:
      return "no usable DDR";
    case Status::big_busy:
      return "the big core is busy";
    case Status::big_fault:
      return "the move trapped on the big core";
    case Status::big_timeout:
      return "the big core did not move";
    case Status::copy_error:
      return "the copy of µBL did not read back";
  }
  return "?";
}

Status vacate(uint32_t timeout_us) {
  if (g_vacated) return Status::ok;
  if (g_moved) return Status::big_timeout;  // an earlier move never started
  const mubl::Sg2002Ddr d = mubl::sg2002_ddr();
  if (!d) return Status::no_ddr;
  const uint64_t until = now() + uint64_t{timeout_us} * kTicksPerUs;
  while (!mubl_sg2002_big_ready()) {
    if (now() >= until) return Status::big_busy;
  }
  g_ddr = d;
  g_counts = live_counts();

  volatile BigCtl* c = ctl();
  c->cmd = 0U;
  c->loop = 0U;
  c->state = MUBL_SG2002_BIG_IDLE;
  c->jobs = 0U;
  c->traps = 0U;
  c->stack_top = reinterpret_cast<uintptr_t>(mucore_sg2002_big_stack) +
                 sizeof(mucore_sg2002_big_stack);
  fence();
  g_moved = true;  // from here a reset must bring the big core back
  if (!mubl_sg2002_big_run(mucore_sg2002_big_enter,
                           reinterpret_cast<uintptr_t>(c))) {
    g_moved = false;
    return Status::big_busy;
  }
  while (c->loop != kLoopServing) {
    if (mubl_sg2002_big_poll(nullptr) == MUBL_SG2002_BIG_FAULT) {
      g_moved = false;  // it trapped on entry: µBL's loop has it again
      return Status::big_fault;
    }
    if (now() >= until) {
      c->cmd = kCmdRejoin;  // should it start after all, it comes back
      fence();
      return Status::big_timeout;
    }
  }
  // The big core runs from the DDR now and leaves the SRAM alone: copy µBL.
  for (Part& p : g_parts) {
    take_copy(p);
    if (!same(p)) return Status::copy_error;
  }
  g_vacated = true;
  return Status::ok;
}

bool vacated() { return g_vacated; }

void set_user(Quiesce quiesce, void* ctx) {
  g_quiesce = quiesce;
  g_quiesce_ctx = ctx;
}

bool restore() {
  if (!g_moved) return true;
  if (g_restoring) return false;
  g_restoring = true;
  if (g_vacated) {
    if (!stop_user(false)) return false;
    for (const Part& p : g_parts) {
      if (checksum(p.copy, p.words) != p.sum) return false;
    }
    for (const Part& p : g_parts) put_back(p);
    for (const Part& p : g_parts) {
      if (!same(p)) {
        put_back(p);  // once more: a late write of the user's
        if (!same(p)) return false;
      }
    }
  }
  volatile BigCtl* c = ctl();
  c->cmd = kCmdRejoin;
  fence();
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  const uint64_t until = now() + kRejoinTicks;
  for (;;) {
    const uint32_t s = p->state;
    fence();
    if (s == MUBL_SG2002_BIG_FAULT_) break;  // in µBL's loop all the same
    if (s == MUBL_SG2002_BIG_DONE_ && p->result == kRejoined) break;
    if (now() >= until) return false;
  }
  g_vacated = false;
  g_moved = false;
  return true;
}

mubl::Sg2002Ddr ddr() { return g_vacated ? g_ddr : mubl::sg2002_ddr(); }

ParkCounts park_counts() { return g_vacated ? g_counts : live_counts(); }

}  // namespace sram

namespace big {

bool in_ddr() { return g_vacated; }

bool ready() {
  if (!g_vacated) return mubl_sg2002_big_ready();
  const volatile BigCtl* c = ctl();
  const uint32_t s = c->state;
  return c->loop == kLoopServing &&
         (s == MUBL_SG2002_BIG_IDLE || s == MUBL_SG2002_BIG_DONE_ ||
          s == MUBL_SG2002_BIG_FAULT_);
}

bool run(Job job, uint64_t arg) {
  if (!g_vacated) return mubl_sg2002_big_run(job, arg);
  if (!ready()) return false;
  volatile BigCtl* c = ctl();
  c->entry = reinterpret_cast<uintptr_t>(job);
  c->arg = arg;
  fence();
  c->state = MUBL_SG2002_BIG_POSTED;
  fence();
  return true;
}

Poll poll(uint64_t* result) {
  if (!g_vacated) {
    switch (mubl_sg2002_big_poll(result)) {
      case MUBL_SG2002_BIG_DONE:
        return Poll::done;
      case MUBL_SG2002_BIG_FAULT:
        return Poll::fault;
      default:
        return Poll::running;
    }
  }
  const volatile BigCtl* c = ctl();
  const uint32_t s = c->state;
  fence();
  if (s == MUBL_SG2002_BIG_DONE_) {
    if (result != nullptr) *result = c->result;
    return Poll::done;
  }
  return s == MUBL_SG2002_BIG_FAULT_ ? Poll::fault : Poll::running;
}

Trap last_trap() {
  Trap t;
  if (!g_vacated) {
    const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    t.mcause = p->mcause;
    t.mepc = p->mepc;
    t.mtval = p->mtval;
  } else {
    const volatile BigCtl* c = ctl();
    t.mcause = c->mcause;
    t.mepc = c->mepc;
    t.mtval = c->mtval;
  }
  return t;
}

uint32_t jobs() { return g_vacated ? ctl()->jobs : live_counts().jobs; }

}  // namespace big

}  // namespace mucore::sg2002

// ---- The handoff block while the SRAM is lent (mucore/mubl/mubl.cpp) --------
//
// Its own copy goes in before each access and comes back after, with the
// SRAM's user stopped in between; restore() puts the last copy back for µBL.

namespace mucore::sg2002 {
namespace {

bool handoff_begin() {
  if (!g_vacated) return true;
  if (!stop_user(true)) return false;
  put_back(g_low);
  return true;
}

void handoff_end() {
  if (!g_vacated) return;
  fence();
  take_copy(g_low);
}

}  // namespace
}  // namespace mucore::sg2002

extern "C" bool mucore_mubl_handoff_begin() {
  return mucore::sg2002::handoff_begin();
}

extern "C" void mucore_mubl_handoff_end() { mucore::sg2002::handoff_end(); }

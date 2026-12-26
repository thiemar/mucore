// SG2002 SRAM vacation/restoration for the TPU (sram.hpp) and DDR-resident
// big-core job queue (big_core.S).
//
// Both C906 cores run with D-cache enabled (non-coherent 64-byte lines). BigCtl
// partitions small-core-written fields (Line 3) and big-core-written fields
// (Line 4) onto separate cache lines so neither core's write-backs can clobber
// the other's state. All cross-core and SRAM-handoff transfers use explicit
// per-line cache maintenance (mucore/arch/riscv64/cache.hpp).

// clang-format off
// Include board.h first so mubl_config.h, mubl_sg2002.h, and
// mucore/mubl/sg2002.hpp see the board memory-map macros.
#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_sg2002.h"
#include "mucore/chip/sg2002/sram.hpp"
// clang-format on

#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/arch/riscv64/time.hpp"
#include "mucore/chip/sg2002/chip.hpp"

namespace {

// Shared control block between big_core.S / big-core loop and small core.
// Offsets through stack_top must match CTL_* in big_core.S.
struct alignas(64) BigCtl {
  // Lines 0..2 (0..191): µBL context saved/restored by big_core.S with D-cache
  // disabled, plus immutable DDR stack_top initialized before vacate().
  uint64_t ra;
  uint64_t sp;
  uint64_t s[12];
  uint64_t gp;
  uint64_t tp;
  uint64_t mtvec;
  uint64_t mstatus;
  uint64_t mhcr;
  uint64_t mhint;
  uint64_t stack_top;
  uint64_t pad_ctx[3];

  // Line 3 (192..255): written exclusively by the small core.
  alignas(64) uint32_t cmd;  // 0 or kCmdRejoin
  uint32_t req_seq;          // incremented by small core per posted job
  uint64_t entry;            // job function address
  uint64_t arg;
  uint64_t pad_req[5];

  // Line 4 (256..319): written exclusively by the big core after init.
  alignas(64) uint32_t loop;  // kLoopServing / kLoopLeaving
  uint32_t ack_seq;           // matches req_seq when job finishes or traps
  uint32_t state;             // MUBL_SG2002_BIG_* state
  uint32_t jobs;              // completed or faulted job count
  uint64_t result;            // job return value
  uint64_t mcause;            // fault CSRs from trapped job
  uint64_t mepc;
  uint64_t mtval;
  uint32_t traps;  // total trap count in DDR loop
  uint32_t reserved;
};

static_assert(offsetof(BigCtl, ra) == 0, "big_core.S CTL_RA");
static_assert(offsetof(BigCtl, sp) == 8, "big_core.S CTL_SP");
static_assert(offsetof(BigCtl, s) == 16, "big_core.S CTL_S0");
static_assert(offsetof(BigCtl, gp) == 112, "big_core.S CTL_GP");
static_assert(offsetof(BigCtl, tp) == 120, "big_core.S CTL_TP");
static_assert(offsetof(BigCtl, mtvec) == 128, "big_core.S CTL_MTVEC");
static_assert(offsetof(BigCtl, mstatus) == 136, "big_core.S CTL_MSTATUS");
static_assert(offsetof(BigCtl, mhcr) == 144, "big_core.S CTL_MHCR");
static_assert(offsetof(BigCtl, mhint) == 152, "big_core.S CTL_MHINT");
static_assert(offsetof(BigCtl, stack_top) == 160, "big_core.S CTL_STACK");
static_assert(offsetof(BigCtl, cmd) == 192, "request line alignment");
static_assert(offsetof(BigCtl, loop) == 256, "response line alignment");
static_assert(sizeof(BigCtl) == 320, "BigCtl spans five 64-byte lines");

// Single-line job descriptor passed to mucore_sg2002_big_run_cached when SRAM
// is not vacated (written by small core, read by big core with D-cache off).
struct alignas(64) ParkJob {
  uint64_t entry;
  uint64_t arg;
  uint64_t pad[6];
};
static_assert(sizeof(ParkJob) == 64, "ParkJob spans one cache line");

constexpr uint32_t kCmdRejoin = 0x4E494F4AU;    // "JOIN"
constexpr uint32_t kLoopServing = 0x56524553U;  // "SERV"
constexpr uint32_t kLoopLeaving = 0x45564145U;  // "EAVE"

constexpr uint64_t kTicksPerUs = mucore::chip::time_hz / 1000000U;
constexpr uint64_t kPollTicks = 2U * kTicksPerUs;         // 2 us poll interval
constexpr uint64_t kEnterTicks = 1000U * kTicksPerUs;     // 1 ms
constexpr uint64_t kRejoinTicks = 100000U * kTicksPerUs;  // 100 ms

}  // namespace

extern "C" {
// Control block, park-job descriptor, and stack for big-core execution.
// Aligned to 64-byte cache lines to avoid sharing lines with small-core .bss.
BigCtl mucore_sg2002_big_ctl{};
ParkJob mucore_sg2002_park_job{};
alignas(64) uint8_t mucore_sg2002_big_stack[16384];

// big_core.S
uint64_t mucore_sg2002_big_run_cached(uint64_t park_job_ptr);
uint64_t mucore_sg2002_big_enter(uint64_t ctl);
}

namespace {

volatile BigCtl* ctl() { return &mucore_sg2002_big_ctl; }

uint64_t now() { return mucore::riscv64::time(); }

}  // namespace

// ---- Big-core side ----------------------------------------------------------

// Called from big_core.S on the big core with DDR stack and D-cache enabled.
// Serves µcore's job queue until kCmdRejoin is requested.
extern "C" __attribute__((used)) void mucore_sg2002_big_loop(
    volatile BigCtl* c) {
  uint32_t last_seq = c->ack_seq;
  c->loop = kLoopServing;
  mucore::cache::dcache_clean(&c->loop, mucore::cache::kLineBytes);
  for (;;) {
    mucore::cache::dcache_invalidate(&c->cmd, mucore::cache::kLineBytes);
    if (c->cmd == kCmdRejoin) {
      if (c->req_seq != last_seq) {  // posted too late to start: not run
        c->state = MUBL_SG2002_BIG_FAULT_;
        c->ack_seq = c->req_seq;
      }
      c->loop = kLoopLeaving;
      mucore::cache::dcache_clean(&c->loop, mucore::cache::kLineBytes);
      return;
    }
    const uint32_t seq = c->req_seq;
    if (seq != last_seq) {
      const uintptr_t entry = static_cast<uintptr_t>(c->entry);
      const uint64_t arg = c->arg;
      c->state = MUBL_SG2002_BIG_BUSY;
      mucore::cache::dcache_clean(&c->loop, mucore::cache::kLineBytes);
      mucore::cache::icache_invalidate_all();
      // Convert posted job entry address back to a function pointer.
      // NOLINTNEXTLINE(performance-no-int-to-ptr)
      const auto job = reinterpret_cast<uint64_t (*)(uint64_t)>(entry);
      const uint64_t result = job(arg);
      c->result = result;
      c->jobs = c->jobs + 1U;
      c->state = MUBL_SG2002_BIG_DONE_;
      c->ack_seq = seq;
      last_seq = seq;
      mucore::cache::dcache_clean(&c->loop, mucore::cache::kLineBytes);
    }
    const uint64_t until = now() + kPollTicks;
    while (now() < until) {
    }
  }
}

// Invoked from big_core.S's trap handler on a fresh stack, which then restarts
// the job loop. A job still outstanding when the core trapped (running, or
// posted and not yet started when the loop itself trapped) is reported to the
// small core as faulted rather than run again; a trap with none outstanding is
// only recorded.
extern "C" __attribute__((used)) void mucore_sg2002_big_trapped(
    volatile BigCtl* c, uint64_t mcause, uint64_t mepc, uint64_t mtval) {
  c->traps = c->traps + 1U;
  c->mcause = mcause;
  c->mepc = mepc;
  c->mtval = mtval;
  mucore::cache::dcache_invalidate(&c->cmd, mucore::cache::kLineBytes);
  if (c->state == MUBL_SG2002_BIG_BUSY || c->ack_seq != c->req_seq) {
    c->jobs = c->jobs + 1U;
    c->state = MUBL_SG2002_BIG_FAULT_;
    c->ack_seq = c->req_seq;
  }
  mucore::cache::dcache_clean(&c->loop, mucore::cache::kLineBytes);
}

// ---- Small-core side --------------------------------------------------------

namespace mucore::sg2002 {

namespace {

// µBL SRAM region descriptor backed up to DDR while SRAM is vacated.
struct Part {
  uintptr_t base;
  size_t words;
  uint64_t* copy;
  uint64_t sum;  // FNV-1a checksum of DDR backup copy
};

constexpr uintptr_t kSramBase = 0x0C000000U;
constexpr uintptr_t kSramEnd = kSramBase + 0x40000U;
constexpr size_t kLowBytes = (MUBL_RAM_RESERVED + 63U) & ~size_t{63U};

static_assert(MUBL_FLASH_BASE == kSramBase && MUBL_BL_SIZE % 64U == 0U,
              "µBL is the first part of the SRAM and cache-line sized");
static_assert(MUBL_RAM_BASE % 64U == 0U &&
                  MUBL_RAM_BASE >= MUBL_FLASH_BASE + MUBL_BL_SIZE &&
                  MUBL_RAM_BASE + kLowBytes <= MUBL_SG2002_PARK_ADDR,
              "the handoff block lies between µBL and the park block");
static_assert(MUBL_SG2002_PARK_ADDR % 64U == 0U &&
                  MUBL_SG2002_PARK_SIZE % 64U == 0U &&
                  MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE <= kSramEnd,
              "the park block lies in the SRAM and is cache-line aligned");

uint64_t g_bl_copy[MUBL_BL_SIZE / 8U];
uint64_t g_low_copy[kLowBytes / 8U];
uint64_t g_park_copy[MUBL_SG2002_PARK_SIZE / 8U];

Part g_parts[] = {
    {MUBL_FLASH_BASE, MUBL_BL_SIZE / 8U, g_bl_copy, 0},
    {MUBL_RAM_BASE, kLowBytes / 8U, g_low_copy, 0},
    {MUBL_SG2002_PARK_ADDR, MUBL_SG2002_PARK_SIZE / 8U, g_park_copy, 0},
};
Part& g_low = g_parts[1];

bool g_moved = false;    // big core migrated to DDR loop
bool g_vacated = false;  // µBL SRAM regions backed up; SRAM available for user
bool g_restoring = false;   // in restore(), which a fault may re-enter
bool g_unfinished = false;  // restore() failed after the SRAM user had stopped
uint32_t g_req_seq = 0;     // last job sequence posted to DDR queue
mubl::Sg2002Ddr g_ddr{};    // DDR descriptor cached prior to vacate()
sram::ParkCounts g_counts{};
sram::Quiesce g_quiesce = nullptr;
void* g_quiesce_ctx = nullptr;

// Where the last job's outcome is. It outlives the queue the job was posted to:
// BigCtl keeps it after restore(), and vacate(), which reuses both queues,
// saves it first.
enum class Outcome : uint8_t { ubl, ddr, saved };
Outcome g_outcome = Outcome::ubl;
big::Poll g_saved_poll = big::Poll::running;
uint64_t g_saved_result = 0;
big::Trap g_saved_trap{};

// Fixed physical SRAM region base addresses.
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
  cache::dcache_invalidate(p.base, p.words * 8U);
  const volatile uint64_t* s = sram_words(p);
  for (size_t i = 0; i < p.words; i++) p.copy[i] = s[i];
  p.sum = checksum(p.copy, p.words);
}

void put_back(const Part& p) {
  volatile uint64_t* s = sram_words(p);
  for (size_t i = 0; i < p.words; i++) s[i] = p.copy[i];
  cache::dcache_clean_invalidate(p.base, p.words * 8U);
}

bool same(const Part& p) {
  cache::dcache_invalidate(p.base, p.words * 8U);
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
  mubl_sg2002_park_sync();
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  sram::ParkCounts c;
  c.jobs = p->jobs;
  c.little_faults = p->little_faults;
  return c;
}

big::Trap ubl_trap() {
  mubl_sg2002_park_sync();
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  big::Trap t;
  t.mcause = p->mcause;
  t.mepc = p->mepc;
  t.mtval = p->mtval;
  return t;
}

void save_outcome() {
  g_saved_poll = big::poll(&g_saved_result);
  g_saved_trap = big::last_trap();
  g_outcome = Outcome::saved;
}

// True if µBL's queue can take a job, for use while µBL is in the SRAM. The job
// that moved the big core has then ended, whatever has replaced its result
// since, so a big core that was leaving the DDR loop is back.
bool ubl_ready() {
  if (!mubl_sg2002_big_ready()) return false;
  g_moved = false;
  return true;
}

// Signal the DDR big-core loop to rejoin µBL's SRAM loop and wait until it has.
bool rejoin_big(uint64_t wait_ticks) {
  volatile BigCtl* c = ctl();
  c->cmd = kCmdRejoin;
  cache::dcache_clean(&c->cmd, cache::kLineBytes);
  const uint64_t until = now() + wait_ticks;
  while (!ubl_ready()) {
    if (now() >= until) return false;
  }
  return true;
}

// Stop the SRAM user and write µBL's regions back. g_vacated ends here: a later
// restore() must not write them again, as the big core may be running from
// them.
bool put_ubl_back() {
  if (g_vacated && !stop_user(false)) return false;  // the user keeps the SRAM
  g_unfinished = true;
  if (!g_vacated) return true;
  for (const Part& p : g_parts) {
    if (checksum(p.copy, p.words) != p.sum) return false;
  }
  for (const Part& p : g_parts) put_back(p);
  for (const Part& p : g_parts) {
    if (!same(p)) {
      put_back(p);  // retry once in case of a trailing write from SRAM user
      if (!same(p)) return false;
    }
  }
  g_vacated = false;
  return true;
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
    case Status::restoring:
      return "a restore has not finished";
  }
  return "?";
}

Status vacate(uint32_t timeout_us) {
  if (g_unfinished) return Status::restoring;
  if (g_vacated) return Status::ok;
  const mubl::Sg2002Ddr d = mubl::sg2002_ddr();
  if (!d) return Status::no_ddr;
  const uint64_t until = now() + uint64_t{timeout_us} * kTicksPerUs;
  while (!ubl_ready()) {
    // Still moved: an earlier vacate() gave up on it and asked it to return.
    if (now() >= until) return g_moved ? Status::big_timeout : Status::big_busy;
  }
  g_ddr = d;
  g_counts = live_counts();
  save_outcome();

  volatile BigCtl* c = ctl();
  c->cmd = 0U;
  c->req_seq = 0U;
  c->entry = 0U;
  c->arg = 0U;
  c->loop = 0U;
  c->ack_seq = 0U;
  c->state = MUBL_SG2002_BIG_IDLE;
  c->jobs = 0U;
  c->traps = 0U;
  c->stack_top = reinterpret_cast<uintptr_t>(mucore_sg2002_big_stack) +
                 sizeof(mucore_sg2002_big_stack);
  g_req_seq = 0U;
  // Flush and evict BigCtl so small core retains no dirty lines in Lines 0..4
  // and big core reads fresh state directly from DDR.
  cache::dcache_clean_invalidate(&mucore_sg2002_big_ctl, sizeof(BigCtl));
  g_moved = true;  // restore() must return the big core from this point onward
  if (!mubl_sg2002_big_run(mucore_sg2002_big_enter,
                           reinterpret_cast<uintptr_t>(c))) {
    g_moved = false;
    return Status::big_busy;
  }
  // The wait for an idle big core may have used up the caller's time.
  const uint64_t least = now() + kEnterTicks;
  const uint64_t enter_until = until > least ? until : least;
  for (;;) {
    cache::dcache_invalidate(&c->loop, cache::kLineBytes);
    if (c->loop == kLoopServing) break;
    if (mubl_sg2002_big_poll(nullptr) == MUBL_SG2002_BIG_FAULT) {
      g_moved = false;  // trapped on entry; big core remains in µBL's loop
      g_saved_trap = ubl_trap();
      return Status::big_fault;
    }
    if (now() >= enter_until) {
      rejoin_big(kEnterTicks);  // it leaves at once if it starts late
      return Status::big_timeout;
    }
  }
  // Big core now executes from DDR without touching SRAM; back up µBL.
  for (Part& p : g_parts) {
    take_copy(p);
    if (!same(p)) {
      rejoin_big(kRejoinTicks);
      return Status::copy_error;
    }
  }
  g_vacated = true;
  return Status::ok;
}

bool vacated() { return g_vacated && !g_unfinished; }

bool restore_unfinished() { return g_unfinished; }

void set_user(Quiesce quiesce, void* ctx) {
  g_quiesce = quiesce;
  g_quiesce_ctx = ctx;
}

bool restore() {
  if (!g_moved && !g_unfinished) return true;
  if (g_restoring) return false;
  g_restoring = true;
  const bool done = put_ubl_back() && (!g_moved || rejoin_big(kRejoinTicks));
  g_restoring = false;
  if (!done) return false;
  g_unfinished = false;
  return true;
}

mubl::Sg2002Ddr ddr() { return g_vacated ? g_ddr : mubl::sg2002_ddr(); }

ParkCounts park_counts() { return g_vacated ? g_counts : live_counts(); }

}  // namespace sram

namespace big {

bool in_ddr() { return g_vacated; }

bool ready() {
  if (!g_vacated) return ubl_ready();
  const volatile BigCtl* c = ctl();
  cache::dcache_invalidate(&c->loop, cache::kLineBytes);
  return c->loop == kLoopServing && c->ack_seq == g_req_seq;
}

bool run(Job job, uint64_t arg) {
  if (!g_vacated) {
    if (!ubl_ready()) return false;
    mucore_sg2002_park_job.entry = reinterpret_cast<uintptr_t>(job);
    mucore_sg2002_park_job.arg = arg;
    cache::dcache_clean(&mucore_sg2002_park_job, sizeof(ParkJob));
    if (!mubl_sg2002_big_run(
            mucore_sg2002_big_run_cached,
            reinterpret_cast<uintptr_t>(&mucore_sg2002_park_job))) {
      return false;
    }
    g_outcome = Outcome::ubl;
    return true;
  }
  if (!ready()) return false;
  volatile BigCtl* c = ctl();
  const uint32_t next = g_req_seq + 1U;
  c->entry = reinterpret_cast<uintptr_t>(job);
  c->arg = arg;
  c->req_seq = next;
  cache::dcache_clean(&c->cmd, cache::kLineBytes);
  g_req_seq = next;
  g_outcome = Outcome::ddr;
  return true;
}

Poll poll(uint64_t* result) {
  if (g_outcome == Outcome::saved) {
    if (g_saved_poll == Poll::done && result != nullptr) {
      *result = g_saved_result;
    }
    return g_saved_poll;
  }
  if (g_outcome == Outcome::ubl) {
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
  cache::dcache_invalidate(&c->loop, cache::kLineBytes);
  if (c->ack_seq != g_req_seq) return Poll::running;
  const uint32_t s = c->state;
  if (s == MUBL_SG2002_BIG_DONE_) {
    if (result != nullptr) *result = c->result;
    return Poll::done;
  }
  return s == MUBL_SG2002_BIG_FAULT_ ? Poll::fault : Poll::running;
}

Trap last_trap() {
  if (g_outcome == Outcome::ubl) return ubl_trap();
  // The DDR loop also records traps outside any job.
  const volatile BigCtl* c = ctl();
  cache::dcache_invalidate(&c->loop, cache::kLineBytes);
  if (c->traps == 0U) return g_saved_trap;
  Trap t;
  t.mcause = c->mcause;
  t.mepc = c->mepc;
  t.mtval = c->mtval;
  return t;
}

uint32_t jobs() {
  if (!g_vacated) return live_counts().jobs;
  const volatile BigCtl* c = ctl();
  cache::dcache_invalidate(&c->loop, cache::kLineBytes);
  return c->jobs;
}

}  // namespace big

}  // namespace mucore::sg2002

// ---- Handoff-block access while SRAM is vacated (mucore/mubl/mubl.cpp) ------
//
// Quiesce the SRAM user, copy the handoff region back to SRAM before access,
// and re-snapshot it afterward so restore() preserves any updates. When SRAM is
// not vacated, maintain D-cache coherency for the SRAM handoff block directly.

namespace mucore::sg2002 {
namespace {

bool handoff_begin() {
  if (!g_vacated) {
    cache::dcache_invalidate(MUBL_HANDOFF_ADDR, MUBL_HANDOFF_SIZE);
    return true;
  }
  if (!stop_user(true)) return false;
  if (checksum(g_low.copy, g_low.words) != g_low.sum) return false;
  put_back(g_low);
  return true;
}

void handoff_end() {
  if (!g_vacated) {
    cache::dcache_clean_invalidate(MUBL_HANDOFF_ADDR, MUBL_HANDOFF_SIZE);
    return;
  }
  cache::dcache_clean_invalidate(g_low.base, g_low.words * 8U);
  take_copy(g_low);
}

}  // namespace
}  // namespace mucore::sg2002

extern "C" bool mucore_mubl_handoff_begin() {
  return mucore::sg2002::handoff_begin();
}

extern "C" void mucore_mubl_handoff_end() { mucore::sg2002::handoff_end(); }

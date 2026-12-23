// SG2002 TPU driver platform layer for the small C906 (see tpu_port.hpp).

#include "mucore/chip/sg2002/tpu_port.hpp"

#include <atomic>
#include <cstdint>

#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/arch/riscv64/time.hpp"
#include "mucore/chip/sg2002/sram.hpp"

namespace mucore::sg2002::tpu {

namespace {

// Shared SoC clock-gate and reset registers (read-modify-write preserves
// unrelated peripheral bits).
constexpr uintptr_t kClockGates = 0x03002000U;
constexpr uint32_t kGateAxi = 1U << 4U;     // TPU/AXI clock gate
constexpr uint32_t kGateFabric = 1U << 5U;  // TPU fabric clock gate
constexpr uint32_t kGates = kGateAxi | kGateFabric;
constexpr uintptr_t kResets = 0x03003000U;  // active-low peripheral resets
constexpr uint32_t kResetTdma = 1U << 7U;
constexpr uint32_t kResetTpu = 1U << 8U;
constexpr uint32_t kResetSubsystem = 1U << 9U;
constexpr uint32_t kResetAll = kResetTdma | kResetTpu | kResetSubsystem;
constexpr uint32_t kResetOrder[3] = {kResetTdma, kResetTpu, kResetSubsystem};
// TDMA status register read for post-reset diagnostics.
constexpr uintptr_t kTdmaStatus = TPU_TDMA_BASE + 0x0ecU;
// Small-core PLIC source ID for TDMA completion.
constexpr int kTdmaIrq = 52;
// Wait window in arm() for a previously latched request to reach on_tdma_irq()
// (measured interrupt latency is ~2.2 us on the small C906).
constexpr uint32_t kStaleWaitUs = 10U;
// Longest armed wfi in idle() when the scheduler tick is off (one tick).
constexpr uint64_t kIdleWakeTicks = uint64_t{1000U} * ticks_per_us;

struct Port {
  Options options;
  bool open = false;
  bool clocked = false;    // clock gates on since prepare(); to be restored
  bool primed = false;     // keep_clocked: clocked and reset for later claims
  bool in_flight = false;  // claimed by prepare(), not yet released
  bool request_at_open = false;
  uint32_t initial_gates = 0;
  Counts counts;
};

Port g;
// Shared with on_tdma_irq(), which exclusively increments the two counters.
// Main loop sets g_armed only while source 52 is silenced; ISR clears it.
std::atomic<bool> g_armed{false};
std::atomic<uint32_t> g_interrupts{0};
std::atomic<uint32_t> g_stale{0};

uint64_t now() { return riscv64::time(); }

void wait_us(uint32_t us) {
  const uint64_t until = now() + uint64_t{us} * ticks_per_us;
  while (now() < until) {
  }
}

void sync() { cache::sync(); }

void update_reg(uintptr_t addr, uint32_t clear_mask, uint32_t set_mask) {
  irq::with_ceiling(0U, [&]() {
    const uint32_t v = (mmio::read(addr) & ~clear_mask) | set_mask;
    mmio::write_now(addr, v);
  });
}

void gates_on() {
  // Enable AXI clock gate before fabric clock gate.
  update_reg(kClockGates, 0U, kGateAxi);
  update_reg(kClockGates, 0U, kGateFabric);
}

void gates_restore() {
  // Restore AXI and fabric clock gates to the values captured in open().
  update_reg(kClockGates, kGateAxi, g.initial_gates & kGateAxi);
  update_reg(kClockGates, kGateFabric, g.initial_gates & kGateFabric);
}

// Assert resets 7, 8, 9 sequentially, then deassert in the same order, and set
// up what the driver expects of a freshly reset TDMA. Returns true if all three
// reset bits read back deasserted.
bool reset_pulse() {
  for (const uint32_t bit : kResetOrder) {
    update_reg(kResets, bit, 0U);
  }
  for (const uint32_t bit : kResetOrder) {
    update_reg(kResets, 0U, bit);
  }
  ++g.counts.resets;
  const bool released = (mmio::read(kResets) & kResetAll) == kResetAll;
  if (released) {
    g.counts.reset_status = mmio::read(kTdmaStatus);
    const tpu_platform p = platform();
    tpu_clear_bases(&p);
  }
  return released;
}

void hold_reset() {
  for (const uint32_t bit : kResetOrder) {
    update_reg(kResets, bit, 0U);
  }
}

bool prepare(void* /*user*/) {
  if (!g.open || !sram::vacated()) return false;
  if (g.in_flight) {  // active job owns the TPU
    ++g.counts.refused;
    return false;
  }
  if (!g.options.keep_clocked || !g.primed) {
    gates_on();
    g.clocked = true;
    if (!reset_pulse()) {
      gates_restore();
      g.clocked = false;
      return false;
    }
    g.primed = true;
  }
  g.in_flight = true;
  ++g.counts.claims;
  return true;
}

// Silence rather than disable so an in-progress PLIC claim can still complete.
void disarm() {
  irq::silence(kTdmaIrq);
  g_armed.store(false, std::memory_order_relaxed);
}

// Source 52 is silenced already unless a group is armed whose interrupt has not
// come yet, so a job without one leaves the PLIC alone.
void disarm_if_armed() {
  if (g_armed.load(std::memory_order_relaxed)) disarm();
}

void disarm_cb(void* /*user*/) { disarm_if_armed(); }

void release(void* /*user*/) {
  disarm_if_armed();
  g.in_flight = false;
  if (!g.options.keep_clocked) {
    gates_restore();
    g.clocked = false;
    g.primed = false;
  }
}

bool recover(void* /*user*/) {
  disarm();
  ++g.counts.recoveries;
  // Pulse resets with clocks running; do not gate clocks to abort transfers.
  const bool reset = reset_pulse();
  if (g.options.recovery != Recovery::reset_and_settle || !reset) return false;
  wait_us(g.options.settle_us);
  sync();
  return true;
}

uint32_t read32(void* /*user*/, uintptr_t physical) {
  return mmio::read(physical);
}

void write32(void* /*user*/, uintptr_t physical, uint32_t value) {
  mmio::write(physical, value);
}

void barrier(void* /*user*/) { mmio::fence(); }

void cache(void* /*user*/, tpu_cache_op op, const tpu_buffer* range) {
  if (range == nullptr || range->bytes == 0U) {
    sync();
    return;
  }
  const auto addr = reinterpret_cast<uintptr_t>(range->cpu);
  switch (op) {
    case TPU_CLEAN:
      cache::dcache_clean(addr, range->bytes);
      break;
    case TPU_CLEAN_INVALIDATE:
      cache::dcache_clean_invalidate(addr, range->bytes);
      break;
    case TPU_INVALIDATE:
      cache::dcache_invalidate(addr, range->bytes);
      break;
  }
}

uint32_t ticks(void* /*user*/) { return static_cast<uint32_t>(now()); }

void idle(void* /*user*/) {
  if (g.options.irq && g_armed.load(std::memory_order_relaxed)) {
    // Mask interrupts around the g_armed check so a completion IRQ cannot slip
    // in before wfi, which still wakes on the TDMA completion, on the 1 kHz
    // scheduler tick or, with the tick off, on a one-shot compare a tick
    // ahead, so tpu_wait() keeps checking its deadline if TDMA never finishes.
    irq::with_ceiling(0U, []() {
      if (g_armed.load(std::memory_order_relaxed)) {
        irq::wait_masked(kIdleWakeTicks);
      }
    });
    return;
  }
  wait_us(1U);
}

// One-shot ISR (see tpu_port.hpp): silence source 52 before PLIC completion
// because the TDMA line stays high until polling acknowledges it. Do not
// disable the source, or PLIC completion is ignored.
void on_tdma_irq() {
  irq::silence(kTdmaIrq);
  if (g_armed.load(std::memory_order_relaxed)) {
    g_armed.store(false, std::memory_order_relaxed);
    g_interrupts.store(g_interrupts.load(std::memory_order_relaxed) + 1U,
                       std::memory_order_relaxed);
  } else {
    g_stale.store(g_stale.load(std::memory_order_relaxed) + 1U,
                  std::memory_order_relaxed);
  }
}

// Arm PLIC source 52 before starting a group (with engines idle and prior
// events acknowledged). Drain any previously latched request unarmed first;
// if the pending bit does not clear, run the group unarmed.
void arm(void* /*user*/) {
  if (!g.options.irq) return;
  g_armed.store(false, std::memory_order_relaxed);
  if (irq::is_pending(kTdmaIrq)) {
    irq::enable(kTdmaIrq, irq::prio_device);
    const uint64_t until = now() + uint64_t{kStaleWaitUs} * ticks_per_us;
    while (irq::is_pending(kTdmaIrq) && now() < until) {
    }
    irq::silence(kTdmaIrq);
    if (irq::is_pending(kTdmaIrq)) {
      ++g.counts.unarmed;
      return;
    }
  }
  g_armed.store(true, std::memory_order_relaxed);
  ++g.counts.arms;
  irq::enable(kTdmaIrq, irq::prio_device);
}

// SRAM quiesce hook (sram.hpp): drain TDMA before resetting engines so SRAM
// can be safely accessed by µBL or restored on reset. Returns false if TDMA
// fails to drain, leaving the hardware untouched.
bool quiesce(void* /*ctx*/, bool wait) {
  if (!g.in_flight) return true;
  disarm();
  const tpu_platform p = platform();
  if (tpu_drain(&p, g.options.drain_us, nullptr) == 0U) {
    ++g.counts.stuck;
    return false;
  }
  ++g.counts.aborts;
  hold_reset();
  // Allow any final SRAM writes to settle before handing SRAM back.
  wait_us(20U);
  sync();
  // Force full clock/reset setup on the next claim; the gates stay on, so
  // release() or close() still restores them.
  g.primed = false;
  // For temporary handoff accesses (wait == true), release resets so polls
  // observe idle engines; before platform reset (wait == false), hold reset.
  if (wait) {
    for (const uint32_t bit : kResetOrder) {
      update_reg(kResets, 0U, bit);
    }
    ++g.counts.resets;
    const bool released = (mmio::read(kResets) & kResetAll) == kResetAll;
    if (!released) return false;
    g.counts.reset_status = mmio::read(kTdmaStatus);
  }
  return true;
}

}  // namespace

const char* status_name(Status s) {
  switch (s) {
    case Status::ok:
      return "ok";
    case Status::no_ddr:
      return "no DDR";
    case Status::sram_busy:
      return "SRAM not vacated";
    case Status::invalid_options:
      return "invalid options";
    case Status::already_open:
      return "already open";
  }
  return "?";
}

Status open(const Options& options) {
  if (g.open) return Status::already_open;
  if (options.drain_us < TPU_DRAIN_READS) return Status::invalid_options;
  if (!sram::ddr()) return Status::no_ddr;
  if (sram::vacate(options.vacate_us) != sram::Status::ok) {
    return Status::sram_busy;
  }
  g.options = options;
  g.initial_gates = mmio::read(kClockGates) & kGates;
  g.clocked = false;
  g.primed = false;
  g.in_flight = false;
  sram::set_user(quiesce, nullptr);
  // Keep source 52 silenced until arm(); the line may already be pending.
  g.request_at_open = irq::is_pending(kTdmaIrq);
  irq::set_handler(kTdmaIrq, on_tdma_irq);
  disarm();
  g.open = true;
  return Status::ok;
}

bool is_open() { return g.open; }

bool close() {
  // An earlier close() may have released the TPU but not finished the restore.
  if (!g.open) return !sram::restore_unfinished() || sram::restore();
  if (g.in_flight) return false;
  disarm();
  irq::disable(kTdmaIrq);
  irq::set_handler(kTdmaIrq, nullptr);
  if (g.clocked) {
    gates_restore();
    g.clocked = false;
  }
  g.primed = false;
  sram::set_user(nullptr, nullptr);
  g.open = false;
  return sram::restore();
}

bool set_options(const Options& options) {
  if (!g.open || g.in_flight || options.drain_us < TPU_DRAIN_READS) {
    return false;
  }
  // Restore clock gates kept on by keep_clocked as soon as it is disabled.
  if (g.clocked && !options.keep_clocked) {
    gates_restore();
    g.clocked = false;
  }
  const uint32_t vacate_us = g.options.vacate_us;
  g.options = options;
  g.options.vacate_us = vacate_us;  // applies to open() only
  // Force clock/reset setup on the next claim. Gates still kept on stay owned
  // (clocked), so close() restores them.
  g.primed = false;
  return true;
}

tpu_platform platform() {
  tpu_platform p{};
  p.user = nullptr;
  p.prepare = prepare;
  p.release = release;
  p.recover = recover;
  p.read32 = read32;
  p.write32 = write32;
  p.barrier = barrier;
  p.cache = cache;
  p.ticks = ticks;
  p.idle = idle;
  p.arm = arm;
  p.disarm = disarm_cb;
  return p;
}

tpu_window dram() {
  const mubl::Sg2002Ddr d = sram::ddr();
  tpu_window w{};
  w.base = d.base;
  w.bytes = d.bytes;
  return w;
}

Counts counts() {
  Counts c = g.counts;
  c.interrupts = g_interrupts.load(std::memory_order_relaxed);
  c.stale = g_stale.load(std::memory_order_relaxed);
  return c;
}

bool tdma_request_at_open() { return g.request_at_open; }

uint32_t clock_gates() { return mmio::read(kClockGates) & kGates; }

uint32_t resets_word() { return mmio::read(kResets) & kResetAll; }

}  // namespace mucore::sg2002::tpu

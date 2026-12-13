// SG2002: the TPU driver's platform on the small C906 (tpu_port.hpp).

#include "mucore/chip/sg2002/tpu_port.hpp"

#include <atomic>
#include <cstdint>

#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/sram.hpp"

namespace mucore::sg2002::tpu {

namespace {

// Shared controller words: serialized read-modify-writes that keep every
// other bit (the reference's external clock and reset registers).
constexpr uintptr_t kClockGates = 0x03002000U;
constexpr uint32_t kGateAxi = 1U << 4U;     // TPU/AXI gate
constexpr uint32_t kGateFabric = 1U << 5U;  // TPU fabric gate
constexpr uint32_t kGates = kGateAxi | kGateFabric;
constexpr uintptr_t kResets = 0x03003000U;  // active low
constexpr uint32_t kResetTdma = 1U << 7U;
constexpr uint32_t kResetTpu = 1U << 8U;
constexpr uint32_t kResetSubsystem = 1U << 9U;
constexpr uint32_t kResetAll = kResetTdma | kResetTpu | kResetSubsystem;
constexpr uint32_t kResetOrder[3] = {kResetTdma, kResetTpu, kResetSubsystem};
// The TDMA's status word (tpu_drain), read for the counts only.
constexpr uintptr_t kTdmaStatus = TPU_TDMA_BASE + 0x0ecU;
// The small core's PLIC source for the TDMA's interrupt.
constexpr int kTdmaIrq = 52;
// How long arm() lets a latched request reach its handler: the small core
// takes a device interrupt within about 2.2 us.
constexpr uint32_t kStaleWaitUs = 10U;
// mhcr (T-Head): bit 1 enables the data cache.
constexpr uint64_t kMhcrDe = 1U << 1U;

struct Port {
  Options options;
  bool open = false;
  bool clocked = false;    // keep_clocked: the first claim has run
  bool in_flight = false;  // claimed and not released
  bool request_at_open = false;
  uint32_t initial_gates = 0;
  Counts counts;
};

Port g;
// Shared with the interrupt handler, which alone writes the two counts.  The
// main loop sets g_armed only with the source masked; the handler clears it.
std::atomic<bool> g_armed{false};
std::atomic<uint32_t> g_interrupts{0};
std::atomic<uint32_t> g_stale{0};

uint64_t now() {
  uint64_t t = 0;
  __asm volatile("rdtime %0" : "=r"(t));
  return t;
}

void wait_us(uint32_t us) {
  const uint64_t until = now() + uint64_t{us} * ticks_per_us;
  while (now() < until) {
  }
}

uint64_t mhcr() {
  uint64_t v = 0;
  __asm volatile("csrr %0, 0x7c1" : "=r"(v));
  return v;
}

// Orders this core's loads and stores to the DDR and the device pages around
// a handover.  With the data cache off, nothing more is needed than the store
// buffer drained; th.sync.s also waits for the bus to finish them.
void sync() {
  __asm volatile(
      "fence iorw, iorw\n"
      ".4byte 0x0190000b\n"  // th.sync.s
      ::
          : "memory");
}

void gates_on() {
  // AXI then fabric, each ordered before the next access.
  mmio::write_now(kClockGates, mmio::read(kClockGates) | kGateAxi);
  mmio::write_now(kClockGates, mmio::read(kClockGates) | kGateFabric);
}

void gates_restore() {
  // AXI first, then fabric: back to what open() found.
  uint32_t v = mmio::read(kClockGates);
  v = (v & ~kGateAxi) | (g.initial_gates & kGateAxi);
  mmio::write_now(kClockGates, v);
  v = (v & ~kGateFabric) | (g.initial_gates & kGateFabric);
  mmio::write_now(kClockGates, v);
}

// Clear 7, 8 and 9 in that order, one at a time, then set them in the same
// order; true if all three read back set.
bool reset_pulse() {
  for (const uint32_t bit : kResetOrder) {
    mmio::write_now(kResets, mmio::read(kResets) & ~bit);
  }
  for (const uint32_t bit : kResetOrder) {
    mmio::write_now(kResets, mmio::read(kResets) | bit);
  }
  ++g.counts.resets;
  const bool released = (mmio::read(kResets) & kResetAll) == kResetAll;
  if (released) g.counts.reset_status = mmio::read(kTdmaStatus);
  return released;
}

void hold_reset() {
  for (const uint32_t bit : kResetOrder) {
    mmio::write_now(kResets, mmio::read(kResets) & ~bit);
  }
}

bool prepare(void* /*user*/) {
  if (!sram::vacated()) return false;
  if (g.in_flight) {  // a job holds the TPU: its engines may be busy
    ++g.counts.refused;
    return false;
  }
  if (!g.options.keep_clocked || !g.clocked) {
    gates_on();
    if (!reset_pulse()) return false;
    g.clocked = true;
  }
  g.in_flight = true;
  ++g.counts.claims;
  return true;
}

// Silenced, never disabled: a claim must stay completable (irq.hpp).
void disarm() {
  irq::silence(kTdmaIrq);
  g_armed.store(false, std::memory_order_relaxed);
}

void release(void* /*user*/) {
  disarm();
  g.in_flight = false;
  if (!g.options.keep_clocked) {
    gates_restore();
    g.clocked = false;
  }
}

bool recover(void* /*user*/) {
  disarm();
  ++g.counts.recoveries;
  // With clocks live; never gate them as an abort.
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

void barrier(void* /*user*/) {
  __asm volatile("fence iorw, iorw" ::: "memory");
}

void cache(void* /*user*/, tpu_cache_op /*op*/, const tpu_buffer* /*range*/) {
  // open() refused a data cache, so every operation is the same.
  sync();
}

uint32_t ticks(void* /*user*/) { return static_cast<uint32_t>(now()); }

void idle(void* /*user*/) { wait_us(1U); }

// One-shot (tpu_port.hpp): silenced before the completion, because the line
// stays high until the driver's poll acknowledges the event.  Not disabled:
// the PLIC would ignore the completion and leave the source claimed.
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

// The driver's arm call: both engines stopped and their events acknowledged,
// so the line is low.  A request latched since the source was last armed (the
// last interrupt's completion, made with its line still high) is taken first,
// unarmed: the line being low now, its completion latches nothing.  One that
// is still latched after that means the line is high, or this context masks
// the interrupt; the group then runs unarmed.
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

// The SRAM's user hook (sram.hpp): stop the engines at once.  A job in
// flight is lost; its poll will time out and its recovery follows options.
// The SRAM's user stopping (sram.hpp): true once the TPU no longer touches
// the SRAM.  A job in flight is stopped, and its engines reset, only once its
// TDMA has drained; otherwise they are left alone and the SRAM stays the
// TPU's.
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
  // The engines' last writes into the SRAM land before it is taken.
  wait_us(20U);
  sync();
  g.clocked = false;  // keep_clocked: the next claim resets again
  // After a handoff access µcore carries on: release the resets so that the
  // job's polls read quiet engines.  Before a reset, leave them held.
  if (wait) {
    for (const uint32_t bit : kResetOrder) {
      mmio::write_now(kResets, mmio::read(kResets) | bit);
    }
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
    case Status::dcache_on:
      return "data cache on";
    case Status::already_open:
      return "already open";
  }
  return "?";
}

Status open(const Options& options) {
  if (g.open) return Status::already_open;
  if ((mhcr() & kMhcrDe) != 0U) return Status::dcache_on;
  if (!sram::ddr()) return Status::no_ddr;
  if (!sram::vacated() && sram::vacate(options.vacate_us) != sram::Status::ok) {
    return Status::sram_busy;
  }
  g.options = options;
  g.initial_gates = mmio::read(kClockGates) & kGates;
  g.clocked = false;
  g.in_flight = false;
  sram::set_user(quiesce, nullptr);
  // Silent until arm(): the line may be high already (tpu_port.hpp).
  g.request_at_open = irq::is_pending(kTdmaIrq);
  irq::set_handler(kTdmaIrq, on_tdma_irq);
  disarm();
  g.open = true;
  return Status::ok;
}

bool is_open() { return g.open; }

bool set_options(const Options& options) {
  if (!g.open || g.in_flight) return false;
  // Leaving keep_clocked: hand the gates back now, not at the next release.
  if (g.options.keep_clocked && !options.keep_clocked) gates_restore();
  const uint32_t vacate_us = g.options.vacate_us;
  g.options = options;
  g.options.vacate_us = vacate_us;  // applies at open() only
  g.clocked = false;                // the next claim gates and resets afresh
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

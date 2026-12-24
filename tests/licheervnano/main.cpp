// Sipeed LicheeRV Nano (Sophgo SG2002) bring-up and verification application
// running µcore on the small C906 from DDR after µBL.
//
// Board hardware (from Sipeed LicheeRV-Nano-Build and mubl/board.h):
//   USB-C  SG2002 USB 2.0 device port using µBL's CDC-ACM driver (console)
//   LED    GPIOA14, active high, PINMUX + 0x38 = 3 (shared with optional
//          ST7789 display reset)
//
// Console keys:
//   i  print status report (reset cause, fault record, scheduler, float
//      checks, big core, trained DDR geometry)
//   j  run a job on the big C906 (via µBL park block or µcore DDR queue)
//   k  big-core trap test on µcore's DDR queue (after 'm' or 't'): a job that
//      traps, then a trap in the loop itself, each followed by a normal job
//   l  restore the SRAM while a 300 ms big-core job runs: the restore must
//      give up, keep the SRAM from everybody, and succeed once the job ends
//   m  vacate SRAM for the TPU (migrate big core to DDR, back up µBL)
//   x  overwrite all 256 KiB of SRAM (after 'm') to verify reset restoration
//   p  PLIC pending-register write semantics test
//   q  PLIC register width and source capability probe
//   u  PLIC level-triggered source test (UART0 TX-empty, source 30)
//   f  trigger an illegal-instruction fault (recorded, then small-core reset)
//   r  reset small C906 into µBL
//   b  request bootloader entry via handoff block and reset into µBL
//   w  start watchdog 0 (2 s), kicked from the main loop
//   h  hang the main loop (with watchdog active) to force a chip reset
//   t  run the TPU hardware suite (tpu_suite.cpp); vacates SRAM and starts a
//      4 s watchdog if not already running
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iterator>

// clang-format off
// Include board.h first so mubl_config.h, mubl_sg2002.h, and pin macros see it.
#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_sg2002.h"
// clang-format on
#include "mucore/arch/cpu.hpp"
#include "mucore/arch/fault.hpp"
#include "mucore/arch/irq.hpp"
#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"
#include "mucore/chip/sg2002/sram.hpp"
#include "mucore/chip/sg2002/tpu_port.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/platform.hpp"
#include "mucore/mubl/mubl.hpp"
#include "mucore/mubl/sg2002.hpp"
#include "tpu_suite.hpp"

namespace {

namespace sg = mucore::sg2002;
namespace irq = mucore::irq;
namespace mmio = mucore::mmio;
namespace sched = mucore::sched;
namespace platform = mucore::platform;

constexpr sg::Pin kLedPin = sg::pin_from_mubl(MUBL_LED_PIN);

sg::UsbSerial g_usb;
sg::OutputPin g_led(kLedPin);

// Console TX buffer; main-loop access only (µBL USB driver is non-reentrant).
mucore::ByteRing<4096> g_out;

__attribute__((format(printf, 1, 2))) void out(const char* fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  const int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  const size_t len = static_cast<size_t>(n) < sizeof(buf)
                         ? static_cast<size_t>(n)
                         : sizeof(buf) - 1U;
  (void)g_out.write(reinterpret_cast<const uint8_t*>(buf), len);
}

void send_output() {
  if (!g_usb.configured()) return;
  const uint8_t* p = nullptr;
  size_t n = g_out.peek(&p);
  while (n > 0U) {
    const size_t w = g_usb.write(p, n);
    if (w == 0U) break;
    g_out.consume(w);
    n = g_out.peek(&p);
  }
}

// Flush all queued output while polling USB until the host drains it (500 ms
// stall timeout if no host is reading).
void flush_output() {
  const uint8_t* p = nullptr;
  size_t left = g_out.peek(&p);
  const uint8_t* at = p;
  uint64_t since = platform::time_us();
  while (left > 0U || (g_usb.configured() && !g_usb.sent())) {
    g_usb.poll();
    send_output();
    left = g_out.peek(&p);
    if (p != at) {
      at = p;
      since = platform::time_us();
    } else if (platform::time_us() - since > 500000U) {
      return;
    }
  }
}

// ---- Concurrent FPU stress: main loop vs. rate groups -----------------------
//
// Main loop repeatedly evaluates float_sequence() while FPU-using rate groups
// preempt it; any mismatch indicates corrupted FP context save/restore.

volatile float g_seed = 1.0f;

__attribute__((noinline)) float float_sequence() {
  float a = g_seed, b = 0.5f * a, c = 0.25f * a, d = 2.0f * a;
  float e = 3.0f * a, f = 0.75f * a, g = 1.5f * a, h = 0.125f * a;
  for (int i = 0; i < 200; i++) {
    a = a * 0.99f + b;
    b = b * 0.98f + c;
    c = c * 0.97f + d * 0.01f;
    d = d * 0.96f + e * 0.01f;
    e = e * 0.95f + f;
    f = f * 0.94f + g * 0.1f;
    g = g * 0.93f + h;
    h = h * 0.92f + std::sqrt(a);
  }
  return a + b + c + d + e + f + g + h;
}

uint32_t bits(float x) {
  uint32_t u = 0;
  std::memcpy(&u, &x, sizeof(u));
  return u;
}

// ---- Hardware device IRQ test: UART0 TX-empty (PLIC source 30) --------------
//
// The 500 Hz group asserts UART0 IER bit 1 (THRE), which immediately raises
// PLIC source 30 at prio_device to preempt the group; the ISR clears IER bit 1.
// UART0 (0x04140000) is unused after boot ROM and transmits no characters here.

constexpr int kUart0Irq = 30;
constexpr uintptr_t kUart0Ier = 0x04140000U + 0x04U;
constexpr uintptr_t kUart0Lcr = 0x04140000U + 0x0CU;
constexpr uint32_t kUartTxEmpty = 0x02U;  // IER
constexpr uint32_t kUartDlab = 0x80U;     // LCR
constexpr uint64_t kDeviceWait =
    uint64_t{5U} * (mucore::chip::time_hz / 1000000U);
bool g_dev_on = false;
uint32_t g_dev_ier0 = 0;
std::atomic<uint32_t> g_dev_raised{0};
std::atomic<uint32_t> g_dev_handled{0};
std::atomic<uint32_t> g_dev_slow{0};  // not handled within kDeviceWait
uint64_t g_dev_raise_time = 0;
uint32_t g_dev_latency_max = 0;  // time ticks

void uart0_isr() {
  mmio::write_now(kUart0Ier, g_dev_ier0);  // drop line before PLIC completion
  const auto latency =
      static_cast<uint32_t>(sg::timebase::now() - g_dev_raise_time);
  if (latency > g_dev_latency_max) g_dev_latency_max = latency;
  g_dev_handled.fetch_add(1U, std::memory_order_relaxed);
}

void device_raise() {
  if (!g_dev_on) return;
  const uint32_t before = g_dev_handled.load(std::memory_order_relaxed);
  g_dev_raised.fetch_add(1U, std::memory_order_relaxed);
  g_dev_raise_time = sg::timebase::now();
  mmio::write_now(kUart0Ier, g_dev_ier0 | kUartTxEmpty);
  const uint64_t until = g_dev_raise_time + kDeviceWait;
  while (g_dev_handled.load(std::memory_order_relaxed) == before &&
         sg::timebase::now() < until) {
  }
  if (g_dev_handled.load(std::memory_order_relaxed) == before) {
    g_dev_slow.fetch_add(1U, std::memory_order_relaxed);
  }
}

void device_start() {
  if ((mmio::read(kUart0Lcr) & kUartDlab) != 0U) return;  // no IER to reach
  g_dev_ier0 = mmio::read(kUart0Ier) & ~kUartTxEmpty;
  irq::attach(kUart0Irq, uart0_isr, irq::prio_device);
  g_dev_on = true;
}

// ---- Rate groups ------------------------------------------------------------

std::atomic<uint32_t> g_fast_state{0};
float g_group1_state = 1.0f;
float g_group2_state = 2.0f;
float g_slow_state = 0.0f;
std::atomic<uint32_t> g_led_phase{0};
std::atomic<uint32_t> g_group1_bits{0};

void group_fast() {  // 1 kHz, in the tick (interrupts off)
  g_fast_state.fetch_add(1U, std::memory_order_relaxed);
}

void group_1() {  // 500 Hz
  float x = g_group1_state;
  for (int i = 0; i < 64; i++) x = x * 0.999f + std::sqrt(x + 1.0f) * 0.001f;
  g_group1_state = x;
  g_group1_bits.store(bits(x), std::memory_order_relaxed);
  device_raise();
}

void group_2() {  // 100 Hz
  float x = g_group2_state;
  for (int i = 0; i < 256; i++) x = x * 0.998f + std::sqrt(x + 2.0f) * 0.002f;
  g_group2_state = x;
}

void group_led() {  // 10 Hz: the LED blinks at 1 Hz
  const uint32_t n = g_led_phase.fetch_add(1U, std::memory_order_relaxed);
  g_led.write((n % 10U) < 5U);
}

void group_slow() {  // 1 Hz soft group (~3 ms workload, preempted by 500 Hz)
  const uint64_t until =
      sg::timebase::now() + uint64_t{3U} * (mucore::chip::time_hz / 1000U);
  float x = g_slow_state;
  while (sg::timebase::now() < until) x = x * 0.5f + std::sqrt(x + 3.0f);
  g_slow_state = x;
}

// ---- Big core ---------------------------------------------------------------

// Big-core jobs executed on the big C906 (with big-core D-cache and FPU on).
uint64_t big_job(uint64_t n) {
  uint64_t sum = 0;
  for (uint64_t i = 0; i < n; i++) sum += i * i;
  return sum;
}

uint64_t big_dcache_job(uint64_t /*arg*/) {
  return mucore::cache::dcache_enabled() ? 1ULL : 0ULL;
}

void run_big_job() {
  constexpr uint64_t kN = 100000U;
  const char* queue = sg::big::in_ddr() ? "µcore's, in the DDR" : "µBL's";
  if (!sg::big::ready()) {
    out("big core: not ready (%s queue)\r\n", queue);
    return;
  }
  const uint64_t t0 = sg::timebase::now();
  if (!sg::big::run(big_job, kN)) {
    out("big core: the job was not taken\r\n");
    return;
  }
  uint64_t result = 0;
  sg::big::Poll status = sg::big::Poll::running;
  while ((status = sg::big::poll(&result)) == sg::big::Poll::running) {
    if (sg::timebase::now() - t0 > mucore::chip::time_hz) break;  // 1 s
  }
  const uint64_t us =
      (sg::timebase::now() - t0) / (mucore::chip::time_hz / 1000000U);
  if (status == sg::big::Poll::done) {
    const uint64_t want = big_job(kN);
    uint64_t big_dc = 0;
    if (sg::big::run(big_dcache_job, 0U)) {
      const uint64_t td = sg::timebase::now();
      while (sg::big::poll(&big_dc) == sg::big::Poll::running &&
             sg::timebase::now() - td < mucore::chip::time_hz) {
      }
    }
    out("big core (%s queue, dcache %s): sum of squares below %lu = %lu in "
        "%lu us (here: %lu, %s)\r\n",
        queue, big_dc != 0U ? "on" : "off", static_cast<unsigned long>(kN),
        static_cast<unsigned long>(result), static_cast<unsigned long>(us),
        static_cast<unsigned long>(want),
        result == want ? "match" : "MISMATCH");
  } else if (status == sg::big::Poll::fault) {
    const sg::big::Trap t = sg::big::last_trap();
    out("big core: FAULT mcause %lx mepc %lx mtval %lx\r\n",
        static_cast<unsigned long>(t.mcause),
        static_cast<unsigned long>(t.mepc),
        static_cast<unsigned long>(t.mtval));
  } else {
    out("big core: no answer after %lu us\r\n", static_cast<unsigned long>(us));
  }
}

// Jobs for big_traps(): one that traps on an illegal instruction, and one that
// turns off the big core's T-Head instructions (MXSTATUS.THEADISAEE, bit 22)
// and returns, so that the DDR loop's next cache operation, after it has
// marked the job done, traps outside any job.
uint64_t big_trap_job(uint64_t /*arg*/) {
  __asm volatile("unimp");
  return 0U;
}

uint64_t big_loop_trap_job(uint64_t value) {
  __asm volatile("csrc 0x7c0, %0" ::"r"(uint64_t{1} << 22U) : "memory");
  return value;
}

// Wait up to 1 s for the big core's job.
sg::big::Poll wait_big(uint64_t* result) {
  const uint64_t t0 = sg::timebase::now();
  sg::big::Poll status = sg::big::Poll::running;
  while ((status = sg::big::poll(result)) == sg::big::Poll::running &&
         sg::timebase::now() - t0 < mucore::chip::time_hz) {
  }
  return status;
}

bool next_job_runs() {
  constexpr uint64_t kN = 1000U;
  uint64_t sum = 0;
  return sg::big::ready() && sg::big::run(big_job, kN) &&
         wait_big(&sum) == sg::big::Poll::done && sum == big_job(kN);
}

// µcore's DDR loop must survive a trap in a job (reported as a fault) and a
// trap in the loop itself after a job (recorded, the job's result kept), and
// take the next job each time.
void big_traps() {
  if (!sg::big::in_ddr()) {
    out("big core traps: vacate the SRAM first (m)\r\n");
    return;
  }
  unsigned failed = 0;
  const auto check = [&failed](bool ok, const char* what) {
    out("big core traps: %s %s\r\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failed++;
  };
  uint64_t result = 0;
  check(sg::big::ready() && sg::big::run(big_trap_job, 0U) &&
            wait_big(&result) == sg::big::Poll::fault,
        "a job that traps is reported as a fault");
  const sg::big::Trap in_job = sg::big::last_trap();
  check(in_job.mcause == 2U, "it trapped on the illegal instruction");
  check(next_job_runs(), "the next job runs");
  constexpr uint64_t kValue = 0x600DU;
  check(sg::big::run(big_loop_trap_job, kValue) &&
            wait_big(&result) == sg::big::Poll::done && result == kValue,
        "a job followed by a trap in the loop keeps its result");
  const sg::big::Trap in_loop = sg::big::last_trap();
  check(in_loop.mcause == 2U && in_loop.mepc != in_job.mepc,
        "the trap in the loop is recorded");
  check(next_job_runs(), "the next job runs");
  out("big core traps: %u failed; mepc %lx in the job, %lx in the loop\r\n",
      failed, static_cast<unsigned long>(in_job.mepc),
      static_cast<unsigned long>(in_loop.mepc));
}

// Keeps the big core busy for `us` and returns it.
uint64_t big_wait_job(uint64_t us) {
  const uint64_t ticks = us * (mucore::chip::time_hz / 1000000U);
  const uint64_t t0 = sg::timebase::now();
  while (sg::timebase::now() - t0 < ticks) {
  }
  return us;
}

// A big-core job that outlasts restore()'s 100 ms wait: the restore must fail,
// leave the SRAM to nobody, and be finished by a later call. Before that, a
// vacate() that runs out of time while µBL's loop is busy must leave no trace.
void long_jobs() {
  unsigned failed = 0;
  const auto check = [&failed](bool ok, const char* what) {
    out("long jobs: %s %s\r\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failed++;
  };
  uint64_t result = 0;
  check(sg::tpu::close() && sg::sram::restore() && !sg::sram::vacated(),
        "µBL is in the SRAM to begin with");

  constexpr uint64_t kShortUs = 20000U;
  check(sg::big::ready() && sg::big::run(big_wait_job, kShortUs) &&
            sg::sram::vacate(1000U) == sg::sram::Status::big_busy,
        "vacate() gives up on a busy big core");
  check(wait_big(&result) == sg::big::Poll::done && result == kShortUs,
        "the job ends with its result");
  check(sg::sram::vacate(100000U) == sg::sram::Status::ok,
        "vacate() then works");
  check(sg::big::poll(&result) == sg::big::Poll::done && result == kShortUs,
        "the job's result outlives vacate()");

  constexpr uint64_t kLongUs = 300000U;
  check(sg::big::ready() && sg::big::run(big_wait_job, kLongUs),
        "a 300 ms job starts");
  const uint64_t t0 = platform::time_us();
  const bool early = sg::sram::restore();
  const uint64_t waited_us = platform::time_us() - t0;
  check(!early && sg::sram::restore_unfinished(), "restore() gives up on it");
  check(!sg::sram::vacated() &&
            sg::sram::vacate(0U) == sg::sram::Status::restoring &&
            sg::tpu::open(sg::tpu::Options{}) == sg::tpu::Status::sram_busy,
        "the SRAM is refused meanwhile");
  check(wait_big(&result) == sg::big::Poll::done && result == kLongUs,
        "the job ends with its result");
  check(sg::sram::restore() && !sg::sram::restore_unfinished(),
        "restore() then works");
  check(sg::big::poll(&result) == sg::big::Poll::done && result == kLongUs,
        "the job's result outlives restore()");
  check(next_job_runs(), "µBL's loop runs the next job");
  check(sg::sram::vacate(100000U) == sg::sram::Status::ok && next_job_runs(),
        "so does µcore's after another vacate()");
  out("long jobs: %u failed; the first restore() took %lu us\r\n", failed,
      static_cast<unsigned long>(waited_us));
}

// ---- SRAM vacation and overwrite test ---------------------------------------

void vacate_sram() {
  const uint64_t t0 = sg::timebase::now();
  const sg::sram::Status st = sg::sram::vacate(100000U);
  const uint64_t us =
      (sg::timebase::now() - t0) / (mucore::chip::time_hz / 1000000U);
  out("SRAM: vacate %s in %lu us; big core %s\r\n", sg::sram::status_name(st),
      static_cast<unsigned long>(us),
      sg::big::in_ddr() ? "in the DDR" : "in µBL's loop");
}

// Fill all 256 KiB of SRAM with inverted word addresses to verify that a
// subsequent small-core reset cleanly restores µBL from DDR.
void scribble_sram() {
  if (!sg::sram::vacated()) {
    out("SRAM: vacate it first (m)\r\n");
    return;
  }
  constexpr uintptr_t kBase = 0x0C000000U;
  constexpr uintptr_t kEnd = kBase + 0x40000U;
  const uint64_t t0 = sg::timebase::now();
  // Direct access to the fixed physical SRAM range.
  // NOLINTBEGIN(performance-no-int-to-ptr)
  for (uintptr_t a = kBase; a < kEnd; a += 8U) {
    *reinterpret_cast<volatile uint64_t*>(a) = ~static_cast<uint64_t>(a);
  }
  mucore::cache::dcache_clean_invalidate(kBase, kEnd - kBase);
  uint32_t bad = 0;
  for (uintptr_t a = kBase; a < kEnd; a += 8U) {
    if (*reinterpret_cast<volatile uint64_t*>(a) != ~static_cast<uint64_t>(a)) {
      bad++;
    }
  }
  // NOLINTEND(performance-no-int-to-ptr)
  const uint64_t us =
      (sg::timebase::now() - t0) / (mucore::chip::time_hz / 1000000U);
  out("SRAM: 256 KiB overwritten and read back in %lu us, %u words wrong; "
      "µBL is gone until a reset puts it back\r\n",
      static_cast<unsigned long>(us), static_cast<unsigned>(bad));
}

// ---- PLIC pending-register semantics ----------------------------------------
//
// Determine whether writing a PLIC pending register sets bits or overwrites
// the entire word (overwriting would make software RMW race with hardware).
// Uses idle video sources 19 (VC SBM) and 24 (LDC).

void plic_pending_test() {
  constexpr uintptr_t kPrio = mucore::chip::plic_base;
  constexpr uintptr_t kPending = mucore::chip::plic_base + 0x1000U;  // 0..31
  constexpr uintptr_t kEnable = mucore::chip::plic_base + 0x2000U;   // 0..31
  constexpr uintptr_t kClaim = mucore::chip::plic_base + 0x200004U;
  constexpr uintptr_t kA = 19U;
  constexpr uintptr_t kB = 24U;
  constexpr uint32_t a = 1U << kA;
  constexpr uint32_t b = 1U << kB;
  uint32_t p0 = 0, p1 = 0, p2 = 0, p3 = 0, p4 = 0;
  uint32_t claimed = 0;
  irq::with_ceiling(irq::prio_tick, [&]() {
    p0 = mmio::read(kPending);
    mmio::write_now(kPending, p0 | a);
    p1 = mmio::read(kPending);
    mmio::write_now(kPending, b);  // B alone: does A stay pending?
    p2 = mmio::read(kPending);
    mmio::write_now(kPending, 0U);  // does a zero clear?
    p3 = mmio::read(kPending);
    mmio::write_now(kPending, p0);  // put back what was pending
    // Claim A and B where still pending: at a priority above every group, with
    // interrupts off.
    mmio::write(kPrio + 4U * kA, mucore::chip::plic_priority_max);
    mmio::write(kPrio + 4U * kB, mucore::chip::plic_priority_max);
    const uint32_t enabled = mmio::read(kEnable);
    mmio::write_now(kEnable, enabled | a | b);
    for (int i = 0; i < 2; i++) {
      const uint32_t id = mmio::read(kClaim);
      if (id == 0U) break;
      if (id == kA || id == kB) claimed |= 1U << id;
      mmio::write_now(kClaim, id);
    }
    mmio::write_now(kEnable, enabled);
    mmio::write(kPrio + 4U * kA, 0U);
    mmio::write_now(kPrio + 4U * kB, 0U);
    p4 = mmio::read(kPending);
  });
  out("plic: pending word 0: before %08x, +A %08x, B alone %08x, zero %08x, "
      "after %08x\r\n",
      static_cast<unsigned>(p0), static_cast<unsigned>(p1),
      static_cast<unsigned>(p2), static_cast<unsigned>(p3),
      static_cast<unsigned>(p4));
  out("plic: claimed%s%s\r\n", (claimed & a) != 0U ? " A" : "",
      (claimed & b) != 0U ? " B" : "");
  if ((p1 & a) == 0U) {
    out("plic: a software write does not set a pending bit\r\n");
  } else if ((p2 & a) != 0U && (p3 & a) != 0U) {
    out("plic: a software write sets bits only (zeros change nothing)\r\n");
  } else if ((p2 & a) == 0U && (p2 & b) != 0U) {
    out("plic: a software write replaces the word (read-modify-write races "
        "with the hardware)\r\n");
  } else {
    out("plic: no clear answer\r\n");
  }
}

// Probe PLIC priority/threshold register widths and implemented source bits
// with interrupts disabled. The small C906 PLIC implements 64 sources; reading
// source 64 (plic_base + 0x100) raises a load access fault.
void plic_probe() {
  constexpr uintptr_t kPrio = mucore::chip::plic_base;
  constexpr uintptr_t kPending = mucore::chip::plic_base + 0x1000U;
  constexpr uintptr_t kEnable = mucore::chip::plic_base + 0x2000U;
  constexpr uintptr_t kThreshold = mucore::chip::plic_base + 0x200000U;
  constexpr uint32_t kSources = mucore::chip::plic_sources;
  constexpr uint32_t kWords = kSources / 32U;
  uint32_t has_prio[kWords] = {};
  uint32_t pending[kWords] = {};
  uint32_t enable[kWords] = {};
  uint32_t prio_max = 0;
  uint32_t threshold_max = 0;
  irq::with_ceiling(irq::prio_tick, [&]() {
    for (uint32_t s = 1; s < kSources; s++) {
      const uintptr_t r = kPrio + 4U * static_cast<uintptr_t>(s);
      const uint32_t old = mmio::read(r);
      mmio::write_now(r, 0xFFFFFFFFU);
      const uint32_t v = mmio::read(r);
      mmio::write_now(r, old);
      if (v != 0U) has_prio[s / 32U] |= 1U << (s % 32U);
      if (v > prio_max) prio_max = v;
    }
    for (uint32_t w = 0; w < kWords; w++) {
      pending[w] = mmio::read(kPending + 4U * static_cast<uintptr_t>(w));
      enable[w] = mmio::read(kEnable + 4U * static_cast<uintptr_t>(w));
    }
    const uint32_t old = mmio::read(kThreshold);
    mmio::write_now(kThreshold, 0xFFFFFFFFU);
    threshold_max = mmio::read(kThreshold);
    mmio::write_now(kThreshold, old);
  });
  out("plic: priority reads back %u, threshold %u (all ones written)\r\n",
      static_cast<unsigned>(prio_max), static_cast<unsigned>(threshold_max));
  for (uint32_t w = 0; w < kWords; w++) {
    out("plic: sources %2u..%2u: priority register %08x, pending %08x, enable "
        "%08x\r\n",
        static_cast<unsigned>(32U * w), static_cast<unsigned>(32U * w + 31U),
        static_cast<unsigned>(has_prio[w]), static_cast<unsigned>(pending[w]),
        static_cast<unsigned>(enable[w]));
  }
}

// ---- PLIC level-triggered source behavior -----------------------------------
//
// Test PLIC behavior on a level-triggered source using UART0 TX-empty (source
// 30): software pending clear while asserted, deassert/reassert edge behavior,
// and PLIC completion while the line remains high. Runs with interrupts
// disabled and restores PLIC/UART0 state on exit.

void plic_level_test() {
  constexpr uintptr_t kUart0 = 0x04140000U;
  constexpr uintptr_t kIer = kUart0 + 0x04U;
  constexpr uintptr_t kLcr = kUart0 + 0x0CU;
  constexpr uint32_t kTxEmpty = 0x02U;  // IER: transmit holding register empty
  constexpr uint32_t kDlab = 0x80U;     // LCR: divisor latch selected
  constexpr uint32_t kSource = 30U;
  constexpr uint32_t bit = 1U << kSource;
  constexpr uintptr_t kPrio =
      mucore::chip::plic_base + 4U * static_cast<uintptr_t>(kSource);
  constexpr uintptr_t kPending = mucore::chip::plic_base + 0x1000U;
  constexpr uintptr_t kEnable = mucore::chip::plic_base + 0x2000U;
  constexpr uintptr_t kClaim = mucore::chip::plic_base + 0x200004U;
  constexpr uint32_t kSettleUs = 20U;
  uint32_t lcr = 0;
  uint32_t ier0 = 0;
  uint32_t q[9] = {};
  uint32_t first_claim = 0;
  bool ran = false;
  irq::with_ceiling(irq::prio_tick, [&]() {
    const auto line = [&](bool high) {
      mmio::write_now(kIer, high ? (ier0 | kTxEmpty) : ier0);
      platform::delay_us(kSettleUs);
    };
    lcr = mmio::read(kLcr);
    if ((lcr & kDlab) != 0U) return;  // IER is the divisor's high byte now
    ran = true;
    ier0 = mmio::read(kIer) & ~kTxEmpty;
    const uint32_t enabled = mmio::read(kEnable);
    const uint32_t prio0 = mmio::read(kPrio);
    mmio::write(kPrio, mucore::chip::plic_priority_max);
    mmio::write_now(kEnable, enabled | bit);
    q[0] = mmio::read(kPending);  // line low
    line(true);
    q[1] = mmio::read(kPending);  // line high: pending?
    mmio::write_now(kPending, q[1] & ~bit);
    q[2] = mmio::read(kPending);  // cleared by software
    platform::delay_us(kSettleUs);
    q[3] = mmio::read(kPending);  // line still high: pending again?
    line(false);
    q[4] = mmio::read(kPending);  // line low
    line(true);
    q[5] = mmio::read(kPending);  // line high again: pending again?
    first_claim = mmio::read(kClaim);
    q[6] = mmio::read(kPending);  // claimed
    if (first_claim != 0U) mmio::write_now(kClaim, first_claim);
    platform::delay_us(kSettleUs);
    q[7] = mmio::read(kPending);  // completed, line still high: pending?
    line(false);
    q[8] = mmio::read(kPending);  // line low
    // Put it all back: the line low, no request left, the gateway free.
    const uint32_t id = mmio::read(kClaim);
    if (id != 0U) mmio::write_now(kClaim, id);
    mmio::write_now(kPending, mmio::read(kPending) & ~bit);
    mmio::write_now(kClaim, kSource);
    mmio::write_now(kEnable, enabled);
    mmio::write_now(kPrio, prio0);
  });
  if (!ran) {
    out("plic level: UART0 has its divisor latch selected (LCR %02x): no "
        "test\r\n",
        static_cast<unsigned>(lcr));
    return;
  }
  out("plic level: UART0 LCR %02x IER %02x; source 30 pending (word 0 bit "
      "30): low %u, high %u, cleared %u, %u us on %u, low %u, high %u, "
      "claimed (id %u) %u, completed with the line high %u, low %u\r\n",
      static_cast<unsigned>(lcr), static_cast<unsigned>(ier0),
      static_cast<unsigned>(q[0] >> kSource),
      static_cast<unsigned>(q[1] >> kSource),
      static_cast<unsigned>(q[2] >> kSource), static_cast<unsigned>(kSettleUs),
      static_cast<unsigned>(q[3] >> kSource),
      static_cast<unsigned>(q[4] >> kSource),
      static_cast<unsigned>(q[5] >> kSource),
      static_cast<unsigned>(first_claim),
      static_cast<unsigned>(q[6] >> kSource),
      static_cast<unsigned>(q[7] >> kSource),
      static_cast<unsigned>(q[8] >> kSource));
  if ((q[1] & bit) == 0U) {
    out("plic level: the line did not make source 30 pending: no answer\r\n");
    return;
  }
  if ((q[2] & bit) != 0U || (q[3] & bit) != 0U) {
    out("plic level: a software clear does not hold while the line is high: "
        "the level is sampled\r\n");
  } else if ((q[5] & bit) != 0U) {
    out("plic level: a software clear holds until the line falls and rises "
        "again: requests are taken on the rising edge\r\n");
  } else {
    out("plic level: a software clear holds even across a new rising "
        "edge\r\n");
  }
  if (first_claim == kSource && (q[7] & bit) != 0U) {
    out("plic level: a completion with the line still high is a new request: "
        "a handler may leave work behind\r\n");
  } else if (first_claim == kSource) {
    out("plic level: a completion with the line still high is no new request: "
        "a handler must leave its line low\r\n");
  } else {
    out("plic level: the claim found no source 30 (id %u)\r\n",
        static_cast<unsigned>(first_claim));
  }
}

// ---- Report -----------------------------------------------------------------

uint64_t g_tick_start_us = 0;
uint32_t g_float_checks = 0;
uint32_t g_float_mismatches = 0;
uint32_t g_float_ref = 0;
uint32_t g_watchdog_ms = 0;
mucore::mubl::HandoffInfo g_handoff{};

const char* link_name(uint8_t link) {
  switch (link) {
    case MUBL_LINK_DRONECAN:
      return "DroneCAN";
    case MUBL_LINK_SERIAL:
      return "serial";
    case MUBL_LINK_SRXL2:
      return "SRXL2";
    case MUBL_LINK_USB:
      return "USB";
    default:
      return "none";
  }
}

const char* ddr_status_name(uint32_t status) {
  switch (status) {
    case MUBL_SG2002_DDR_OFF:
      return "off (µBL built without it)";
    case MUBL_SG2002_DDR_READY:
      return "ready";
    case MUBL_SG2002_DDR_TYPE_ERROR:
      return "a memory µBL cannot drive";
    case MUBL_SG2002_DDR_SIZE_ERROR:
      return "not the board's size";
    case MUBL_SG2002_DDR_TRAINING:
      return "still training";
    case MUBL_SG2002_DDR_TEST_ERROR:
      return "failed its final test";
    case MUBL_SG2002_DDR_TRAPPED:
      return "the big core trapped while training";
    default:
      return "unknown status";
  }
}

void report() {
  const uint64_t now_us = platform::time_us();
  out("\r\n[mucore] LicheeRV Nano bring-up %u.%u, small C906 (dcache %s), "
      "start: %s\r\n",
      static_cast<unsigned>(mucore::mubl::sw_version_major()),
      static_cast<unsigned>(mucore::mubl::sw_version_minor()),
      mucore::cache::dcache_enabled() ? "on" : "off", platform::reset_cause());
  if (const auto* f = mucore::fault::last()) {
    out("fault: %u so far, the last: mcause %lx mepc %lx mtval %lx ra %lx sp "
        "%lx\r\n",
        static_cast<unsigned>(f->count), static_cast<unsigned long>(f->mcause),
        static_cast<unsigned long>(f->pc), static_cast<unsigned long>(f->mtval),
        static_cast<unsigned long>(f->lr), static_cast<unsigned long>(f->sp));
  } else {
    out("fault: none recorded\r\n");
  }
  uint8_t uid[16]{};
  const size_t n = platform::unique_id(uid, sizeof(uid));
  out("uid:");
  for (size_t i = 0; i < n; i++) out("%02x", uid[i]);
  out(", image crc %016lx\r\n",
      static_cast<unsigned long>(mucore::mubl::image_crc()));
  out("µBL handoff: %s, link %s, boot attempts %u\r\n",
      g_handoff.valid ? "valid" : "none", link_name(g_handoff.link),
      static_cast<unsigned>(g_handoff.boot_attempts));

  auto& s = sched::scheduler();
  const uint64_t ticks = s.ticks();
  const uint64_t expect = (now_us - g_tick_start_us) / 1000U;
  out("uptime %lu ms, ticks %lu (time says %lu), late %u, unexpected irqs "
      "%u%s\r\n",
      static_cast<unsigned long>(now_us / 1000U),
      static_cast<unsigned long>(ticks), static_cast<unsigned long>(expect),
      static_cast<unsigned>(sg::timebase::late_ticks()),
      static_cast<unsigned>(irq::unexpected_count()),
      s.hard_overrun() ? ", HARD OVERRUN" : "");
  for (unsigned g = 0; g < s.count(); g++) {
    const auto st = s.stats(g);
    out("  group %u %-6s /%-4u runs %-8u overruns %-4u last %4u us, max %4u "
        "us\r\n",
        g, s.config(g).name, static_cast<unsigned>(s.config(g).divider),
        static_cast<unsigned>(st.runs), static_cast<unsigned>(st.overruns),
        static_cast<unsigned>(st.last_us), static_cast<unsigned>(st.max_us));
  }
  out("float: main loop %u checks, %u mismatches (ref %08x), 500 Hz group "
      "%08x\r\n",
      static_cast<unsigned>(g_float_checks),
      static_cast<unsigned>(g_float_mismatches),
      static_cast<unsigned>(g_float_ref),
      static_cast<unsigned>(g_group1_bits.load(std::memory_order_relaxed)));
  if (g_dev_on) {
    out("device irq (UART0 transmit-empty, source 30, raised by the 500 Hz "
        "group): raised %u, handled %u, not within 5 us %u, latency max %u "
        "ns\r\n",
        static_cast<unsigned>(g_dev_raised.load(std::memory_order_relaxed)),
        static_cast<unsigned>(g_dev_handled.load(std::memory_order_relaxed)),
        static_cast<unsigned>(g_dev_slow.load(std::memory_order_relaxed)),
        static_cast<unsigned>(g_dev_latency_max * 40U));
  } else {
    out("device irq: off (UART0 has its divisor latch selected)\r\n");
  }
  const sg::sram::ParkCounts park = sg::sram::park_counts();
  out("big core: %s, in %s, %u jobs there; µBL's loop ran %u, %u small-core "
      "faults seen by µBL\r\n",
      sg::big::ready() ? "ready" : "not ready",
      sg::big::in_ddr() ? "µcore's loop in the DDR (SRAM vacated)"
                        : "µBL's loop in the SRAM",
      static_cast<unsigned>(sg::big::jobs()), static_cast<unsigned>(park.jobs),
      static_cast<unsigned>(park.little_faults));
  const auto ddr = sg::sram::ddr();
  out("DDR: %s", ddr_status_name(ddr.status));
  if (ddr) {
    out(", %lu MiB at %08lx", static_cast<unsigned long>(ddr.bytes >> 20U),
        static_cast<unsigned long>(ddr.base));
  }
  if (ddr.status != MUBL_SG2002_DDR_OFF &&
      ddr.status != MUBL_SG2002_DDR_TRAINING) {
    out(", %u MT/s, vendor %u, chip %05x, trained in %u us",
        static_cast<unsigned>(ddr.rate_mt_s), static_cast<unsigned>(ddr.vendor),
        static_cast<unsigned>(ddr.chip_id),
        static_cast<unsigned>(ddr.train_us));
  }
  out("\r\n");
  if (g_watchdog_ms != 0U) {
    out("watchdog: running (%u ms)\r\n", static_cast<unsigned>(g_watchdog_ms));
  } else {
    out("watchdog: off\r\n");
  }
  out("keys: i report, j big-core job, k big-core traps, l long big-core jobs, "
      "m vacate SRAM, x overwrite SRAM, p PLIC test, q PLIC probe, u PLIC "
      "level test, t TPU suite, f fault, r reset, b µBL, w watchdog, h "
      "hang\r\n");
}

[[noreturn]] void take_fault() {
  __asm volatile("unimp");
  for (;;) {
  }
}

void on_key(int c) {
  switch (c) {
    case 'i':
      report();
      break;
    case 'j':
      run_big_job();
      break;
    case 'k':
      big_traps();
      break;
    case 'l':
      long_jobs();
      break;
    case 'm':
      vacate_sram();
      break;
    case 'x':
      scribble_sram();
      break;
    case 'p':
      plic_pending_test();
      break;
    case 'q':
      plic_probe();
      break;
    case 'u':
      plic_level_test();
      break;
    case 't': {
      // Ensure a bus/TPU hang triggers a watchdog chip reset into boot ROM.
      if (g_watchdog_ms == 0U) {
        platform::watchdog_start(4000U);
        g_watchdog_ms = 4000U;
        out("watchdog 0 started: 4 s, kicked by the suite and the main "
            "loop\r\n");
      }
      static const tpu_suite::Io io = {
          [](const char* text, size_t length) {
            (void)g_out.write(reinterpret_cast<const uint8_t*>(text), length);
          },
          flush_output,
          [] {
            if (g_watchdog_ms != 0U) platform::watchdog_kick();
          }};
      tpu_suite::run(io);
      break;
    }
    case 'f':
      out("taking an illegal-instruction fault\r\n");
      flush_output();
      g_usb.stop();
      take_fault();
    case 'r':
      out("resetting the small core\r\n");
      flush_output();
      g_usb.stop();
      platform::reset();
    case 'b':
      out("resetting into µBL\r\n");
      flush_output();
      g_usb.stop();
      mucore::mubl::request_bootloader(MUBL_LINK_USB);
      platform::reset();
    case 'w':
      platform::watchdog_start(2000U);
      g_watchdog_ms = 2000U;
      out("watchdog 0 started: 2 s, kicked from the main loop\r\n");
      break;
    case 'h':
      if (g_watchdog_ms == 0U) {
        out("start the watchdog first (w)\r\n");
        break;
      }
      out("hanging the main loop: the chip resets into the boot ROM\r\n");
      flush_output();
      for (;;) {
        mucore::arch::wait_for_interrupt();
      }
    default:
      break;
  }
}

}  // namespace

int main() {
  g_handoff = mucore::mubl::read_handoff();
  mucore::mubl::confirm();

  g_led.init(false);
  g_float_ref = bits(float_sequence());
  // A small-core reset does not stop watchdog 0: go on kicking one started
  // before it.
  if ((mmio::read(sg::regs::wdt0 + sg::regs::wdt_cr) & 1U) != 0U) {
    const uint32_t top = mmio::read(sg::regs::wdt0 + sg::regs::wdt_torr) & 15U;
    g_watchdog_ms = static_cast<uint32_t>((uint64_t{1} << (16U + top)) /
                                          (mucore::chip::time_hz / 1000U));
  }
  g_usb.start();

  auto& s = sched::scheduler();
  s.reset();
  s.add({"tick", 1, irq::prio_tick, sched::Deadline::hard, group_fast});
  s.add({"500hz", 2, irq::prio_group_base, sched::Deadline::hard, group_1});
  s.add(
      {"100hz", 10, irq::prio_group_base + 1, sched::Deadline::hard, group_2});
  s.add(
      {"led", 100, irq::prio_group_base + 2, sched::Deadline::soft, group_led});
  s.add({"slow", 1000, irq::prio_group_base + 3, sched::Deadline::soft,
         group_slow});
  device_start();
  s.start();
  g_tick_start_us = platform::time_us();
  sg::timebase::start_tick();

  report();

  for (;;) {
    g_usb.poll();
    uint8_t c = 0;
    while (g_usb.read(&c, 1U) == 1U) on_key(c);
    send_output();
    if (g_watchdog_ms != 0U) platform::watchdog_kick();
    if (bits(float_sequence()) != g_float_ref) g_float_mismatches++;
    g_float_checks++;
  }
}

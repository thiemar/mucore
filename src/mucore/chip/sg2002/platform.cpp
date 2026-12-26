// SG2002 platform primitives on the small C906: 25 MHz time CSR timebase,
// 1 kHz CLINT scheduler tick, watchdog 0, eFuse serial number, and reset.
//
// platform::reset() resets the small core via SOFT_CPUAC_RSTN so µBL restarts
// from SRAM while DDR retains the application and .noinit. If SRAM was vacated
// for the TPU, sram::restore() stops the TPU, restores µBL to SRAM, and
// returns the big core to µBL's poll loop; if restore fails, reset escalates
// to a full-chip reset via watchdog 0. Watchdog 0 resets the entire SoC: the
// boot ROM reloads fip.bin from SD or USB, and µBL retrains DDR, whose contents
// may or may not survive.
#include "mucore/hal/platform.hpp"

#include <atomic>
#include <cstdint>

#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/arch/riscv64/fault.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"
#include "mucore/chip/sg2002/sram.hpp"
#include "mucore/core/scheduler.hpp"

namespace mucore::sg2002::timebase {

namespace {

constexpr uint64_t kTickPeriod = chip::time_hz / 1000U;  // 1 kHz

uint64_t due = 0;  // compare value for next tick
std::atomic<uint32_t> late{0};

// Runs with interrupts disabled at higher priority than PLIC sources. The
// timer interrupt remains asserted while mtime >= mtimecmp, so a delayed tick
// re-enters immediately until caught up.
void tick_isr() {
  const uint64_t t = now();
  if (t < due) {  // prior compare write had not yet taken effect
    irq::timer_set_compare(due);
    return;
  }
  if (t - due >= kTickPeriod) late.fetch_add(1U, std::memory_order_relaxed);
  due += kTickPeriod;
  irq::timer_set_compare(due);
  sched::scheduler().on_tick();
}

}  // namespace

uint64_t now() {
  uint64_t t = 0;
  __asm volatile("rdtime %0" : "=r"(t));
  return t;
}

void start_tick() {
  due = now() + kTickPeriod;
  irq::set_timer_handler(tick_isr);
  irq::timer_set_compare(due);
  irq::timer_enable(true);
}

uint32_t late_ticks() { return late.load(std::memory_order_relaxed); }

}  // namespace mucore::sg2002::timebase

namespace mucore::platform {

namespace {

namespace regs = sg2002::regs;

constexpr uint32_t kTicksPerUs = chip::time_hz / 1000000U;
constexpr uint32_t kSoftwareReset = 0x52535754U;  // "SWRS"
constexpr uint32_t kStarted = 0x53545254U;        // "STRT"

// .noinit marker preserving reset cause across small-core resets.
__attribute__((section(".noinit"))) uint32_t next_start;

enum class Cause : uint8_t { power_on, software, restart };

Cause start_cause = Cause::power_on;

// Capture the cause of this boot and arm next_start before main().
struct NoteStartCause {
  NoteStartCause() {
    if (next_start == kSoftwareReset) {
      start_cause = Cause::software;
    } else if (next_start == kStarted) {
      // DDR remained intact, but platform::reset() did not run: the small core
      // re-entered µBL (e.g., µBL restart or fault), or the chip was reset
      // (e.g., by watchdog 0).
      start_cause = Cause::restart;
    } else {
      start_cause = Cause::power_on;
    }
    next_start = kStarted;
    // A chip reset drops the D-cache but can leave the DDR as it was.
    cache::dcache_clean(&next_start, sizeof(next_start));
  }
};
NoteStartCause note_start_cause;

}  // namespace

uint64_t time_us() { return sg2002::timebase::now() / kTicksPerUs; }

void delay_us(uint32_t us) {
  const uint64_t start = sg2002::timebase::now();
  const uint64_t ticks = static_cast<uint64_t>(us) * kTicksPerUs;
  while (sg2002::timebase::now() - start < ticks) {
  }
}

size_t unique_id(uint8_t* out, size_t max) {
  if (out == nullptr || max == 0U) return 0U;
  // FTSN1..FTSN4 in little-endian order, matching µBL's USB serial number.
  size_t n = 0;
  for (uintptr_t w = 0; w < 4U && n < max; w++) {
    const uint32_t v = mmio::read(regs::efuse_ftsn1 + 4U * w);
    for (uint32_t b = 0; b < 4U && n < max; b++) {
      out[n++] = static_cast<uint8_t>(v >> (8U * b));
    }
  }
  return n;
}

void watchdog_start(uint32_t timeout_ms) {
  // Timeout period is 2^(16 + TOP) crystal cycles (2.6 ms..86 s); pick the
  // smallest TOP meeting timeout_ms.
  const uint64_t want =
      static_cast<uint64_t>(timeout_ms) * (chip::time_hz / 1000U);
  uint32_t top = 0;
  while (top < 15U && (1ULL << (16U + top)) < want) top++;
  mmio::set_bits(regs::top_sys_ctrl, regs::sys_ctrl_wdt0_reset);
  mmio::write(regs::wdt0 + regs::wdt_torr, top | (top << 4U));
  mmio::write(regs::wdt0 + regs::wdt_cr,
              (7U << 2U) | 1U);  // immediate system reset, 256-cycle pulse
  mmio::write_now(regs::wdt0 + regs::wdt_crr, regs::wdt_kick);
}

void watchdog_kick() {
  mmio::write_now(regs::wdt0 + regs::wdt_crr, regs::wdt_kick);
}

namespace {

// Trigger a full-chip reset using watchdog 0 at its shortest period
// (2^16 crystal cycles, ~2.6 ms).
[[noreturn]] void chip_reset() {
  mmio::set_bits(regs::top_sys_ctrl, regs::sys_ctrl_wdt0_reset);
  mmio::write(regs::wdt0 + regs::wdt_torr, 0U);
  mmio::write(regs::wdt0 + regs::wdt_cr, (7U << 2U) | 1U);
  mmio::write_now(regs::wdt0 + regs::wdt_crr, regs::wdt_kick);
  for (;;) {
    __asm volatile("wfi");
  }
}

}  // namespace

[[noreturn]] void reset() {
  __asm volatile("csrci mstatus, 8" ::: "memory");
  watchdog_kick();  // prevent watchdog expiry while restoring SRAM
  if (!sg2002::sram::restore()) chip_reset();
  next_start = kSoftwareReset;
  // Flush all dirty lines (.noinit next_start, fault::retained) to DDR and
  // disable D-cache before resetting the small core into µBL.
  cache::dcache_disable();
  mmio::write_now(regs::soft_cpuac_rstn,
                  regs::cpu_rst_all & ~regs::cpu_rst_small_c906);
  for (;;) {
    __asm volatile("wfi");
  }
}

const char* reset_cause() {
  if (fault::last() != nullptr) return "fault";
  switch (start_cause) {
    case Cause::software:
      return "software";
    case Cause::restart:
      return "restart";
    default:
      return "power-on";
  }
}

bool reset_was_abnormal() {
  if (fault::last() != nullptr) return true;
  return start_cause != Cause::power_on;
}

}  // namespace mucore::platform

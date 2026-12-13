// SG2002 platform primitives on the small C906: the time CSR as the time base,
// the 1 kHz scheduler tick on the CLINT timer, watchdog 0, the eFuse serial
// number, and the reset.
//
// The reset is the small core's own: it resets itself (SOFT_CPUAC_RSTN) and µBL
// starts again from the SRAM, while the DDR keeps the application and its
// .noinit.  If the SRAM was lent to the TPU, sram::restore() first stops the
// TPU, puts µBL back and returns the big core to µBL's loop; should that fail,
// the reset is a chip reset by watchdog 0.  µBL boots the application after
// its boot delay unless asked to stay, or while a USB host is attached
// (MUBL_USB_STAY: a host then sends the protocol's BOOT).  Watchdog 0 resets
// the whole chip instead: the boot ROM then loads fip.bin from the SD card, or
// waits for a host over USB, µBL trains the DDR again (which clears it), and
// only an application that travels in fip.bin comes back.
#include "mucore/hal/platform.hpp"

#include <atomic>
#include <cstdint>

#include "mucore/arch/riscv64/fault.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"
#include "mucore/chip/sg2002/sram.hpp"
#include "mucore/core/scheduler.hpp"

namespace mucore::sg2002::timebase {

namespace {

constexpr uint64_t kTickPeriod = chip::time_hz / 1000U;  // 1 kHz

uint64_t due = 0;  // the compare value set for the next tick
std::atomic<uint32_t> late{0};

// Interrupts off, above every PLIC source.  The timer interrupt stays asserted
// while the time is at or past the compare value, so a tick that ran late by
// more than a period is followed at once by the next: the scheduler sees every
// tick.
void tick_isr() {
  const uint64_t t = now();
  if (t < due) {  // the compare write had not reached the timer yet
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

// .noinit: the reason for the next start, kept across the small core's reset.
__attribute__((section(".noinit"))) uint32_t next_start;

enum class Cause : uint8_t { power_on, software, restart };

Cause start_cause = Cause::power_on;

// Read the reason for this start and arm the one for the next (a constructor:
// before main).
struct NoteStartCause {
  NoteStartCause() {
    if (next_start == kSoftwareReset) {
      start_cause = Cause::software;
    } else if (next_start == kStarted) {
      // µBL ran again without a reset of ours (its own restart, or a fault
      // of µBL's): the DDR kept its contents.  A chip reset clears the DDR.
      start_cause = Cause::restart;
    } else {
      start_cause = Cause::power_on;
    }
    next_start = kStarted;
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
  // FTSN1..FTSN4 in order, each little-endian: the bytes µBL's USB serial
  // number shows.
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
  // The period is 2^(16 + TOP) crystal cycles: the first at least timeout_ms
  // (2.6 ms .. 86 s).
  const uint64_t want =
      static_cast<uint64_t>(timeout_ms) * (chip::time_hz / 1000U);
  uint32_t top = 0;
  while (top < 15U && (1ULL << (16U + top)) < want) top++;
  mmio::set_bits(regs::top_sys_ctrl, regs::sys_ctrl_wdt0_reset);
  mmio::write(regs::wdt0 + regs::wdt_torr, top | (top << 4U));
  mmio::write(regs::wdt0 + regs::wdt_cr,
              (7U << 2U) | 1U);  // reset at once, 256-cycle pulse
  mmio::write_now(regs::wdt0 + regs::wdt_crr, regs::wdt_kick);
}

void watchdog_kick() {
  mmio::write_now(regs::wdt0 + regs::wdt_crr, regs::wdt_kick);
}

namespace {

// Watchdog 0 at its shortest period (2^16 crystal cycles, 2.6 ms): the chip
// resets.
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
  watchdog_kick();  // a running watchdog waits for the restore
  if (!sg2002::sram::restore()) chip_reset();
  next_start = kSoftwareReset;
  mmio::fence();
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

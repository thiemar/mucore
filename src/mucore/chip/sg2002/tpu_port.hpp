// SG2002 platform integration for the TPU C driver (tpu/tpu.h) on small C906.
//
// TPU local memory is the 256 KiB SRAM occupied by µBL, so open() calls
// sram::vacate() and registers this port as the SRAM user. Each job enables
// TPU clock gates (AXI, then fabric) and pulses the three TPU resets in order.
// With keep_clocked, gating and reset occur only on the first claim, while the
// driver still resets engine IDs before each group.
//
// Resetting the TPU while TDMA transfers are active can hang the SoC bus
// (documented in the TRM and observed on hardware). Every reset therefore
// drains TDMA first via tpu_drain().
//
// On fault, recovery drains TDMA and pulses resets with clocks enabled.
// Recovery::offline keeps buffers quarantined (recover returns false), whereas
// Recovery::reset_and_settle waits settle_us and releases ownership for
// bring-up and testing.
//
// When a µBL handoff access or platform reset requires SRAM while a job is in
// flight, quiesce() drains TDMA (bounded by drain_us) and resets the engines
// (causing the aborted job's poll to time out). If TDMA does not drain, the
// engines are left untouched (counted in stuck), handoff access is refused,
// and platform reset escalates to a watchdog chip reset.
//
// The TDMA interrupt (small-core PLIC source 52) is optional (Options::irq);
// completion detection always uses polling. Because the interrupt line stays
// asserted until completion is acknowledged and the SG2002 PLIC re-latches
// level-high sources on completion, source 52 is kept silenced at priority 0
// (irq::silence) except between arm() and the first interrupt. A pending
// request re-latched during ISR completion is drained unarmed on the next
// arm() and counted in stale. While armed, the idle hook sleeps in wfi for at
// most 1 ms at a time: the scheduler tick wakes it, or, with the tick off, a
// one-shot timer compare (irq::wait_masked), so tpu_wait() still times out.
//
// Main-loop use only, single context, with interrupts enabled.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/chip/sg2002/tpu/tpu.h"

namespace mucore::sg2002::tpu {

enum class Recovery : uint8_t {
  offline,           // keep faulted job buffers quarantined
  reset_and_settle,  // pulse resets, wait settle_us, and release buffers
};

struct Options {
  bool keep_clocked = false;  // gate clocks and reset only on the first claim
  bool irq = false;           // arm PLIC source 52 per group
  Recovery recovery = Recovery::offline;
  uint32_t settle_us = 1000;    // post-reset delay for reset_and_settle
  uint32_t vacate_us = 100000;  // timeout passed to sram::vacate()
  // Drain poll budget passed to tpu_drain() when quiescing an in-flight job
  // (must be >= TPU_DRAIN_READS; a 256 MiB transfer completes in ~160 ms).
  uint32_t drain_us = 200000;
};

enum class Status : uint8_t {
  ok,
  no_ddr,           // µBL reported no usable DDR
  sram_busy,        // sram::vacate() failed, or a restore is unfinished
  invalid_options,  // invalid option value (e.g. drain_us < TPU_DRAIN_READS)
  already_open,     // open() already called
};

const char* status_name(Status s);

// Vacate SRAM if needed and register this port as the SRAM user. Supports
// small-core execution with D-cache enabled or disabled. Returns sram_busy
// while an earlier restore of the SRAM is unfinished (see close()).
Status open(const Options& options);
bool is_open();
// Release the TPU, restore clock gates, unregister the SRAM user, and restore
// µBL's SRAM regions and big-core loop. Returns false if a job is in flight or
// sram::restore() fails, for example because a big-core job runs for longer
// than 100 ms. In the latter case the port is closed but the restore is
// unfinished: open() is refused, and close() tries again and keeps returning
// false, until it succeeds.
bool close();
// Update keep_clocked, irq, recovery, settle_us, and drain_us between jobs
// (vacate_us applies only to open()). Returns false before open(), while a
// job is active, or if drain_us < TPU_DRAIN_READS. Forces fresh clock gating
// and reset on the next claim.
bool set_options(const Options& options);

// Platform callbacks for tpu_config.port and the DMA-accessible DDR window.
// When D-cache is enabled, cache maintenance executes per-line C906
// clean/invalidate instructions followed by fence + th.sync.s; when disabled,
// it executes fence + th.sync.s. cache_line matches the C906 64-byte line size.
tpu_platform platform();
tpu_window dram();
inline constexpr size_t cache_line = 64U;
// ticks() reads the 25 MHz time CSR.
inline constexpr uint32_t ticks_per_us = 25U;

struct Counts {
  uint32_t claims = 0;        // prepare() acquisitions
  uint32_t resets = 0;        // 3-line subsystem reset pulses
  uint32_t recoveries = 0;    // recover() invocations
  uint32_t aborts = 0;        // in-flight jobs aborted by SRAM quiesce
  uint32_t stuck = 0;         // quiesce attempts where TDMA failed to drain
  uint32_t refused = 0;       // prepare() calls rejected while a job is active
  uint32_t reset_status = 0;  // TDMA status read immediately after reset
  // Populated when Options::irq is enabled:
  uint32_t arms = 0;        // groups armed with PLIC source 52
  uint32_t interrupts = 0;  // armed TDMA interrupts taken
  uint32_t stale = 0;       // latched requests drained unarmed in arm()
  uint32_t unarmed = 0;     // groups left unarmed due to pending IRQ line
};
Counts counts();

// True if PLIC source 52 was already pending when open() ran.
bool tdma_request_at_open();

// Readback helpers for TPU clock-gate and reset bits (diagnostic/test use).
uint32_t clock_gates();  // 0x03002000 bits [5:4]
uint32_t resets_word();  // 0x03003000 bits [9:7]

}  // namespace mucore::sg2002::tpu

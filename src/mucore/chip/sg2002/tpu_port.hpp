// SG2002: the platform under the TPU driver (tpu/tpu.h) on the small C906.
//
// The TPU's local memory is the 256 KiB SRAM that µBL lives in, so open()
// first has µBL's parts moved out (sram::vacate) and registers the port as
// the SRAM's user.  Each job then claims the TPU: its clock gates on (AXI,
// then fabric) and its three resets pulsed in order, as the reference's
// per-job sequence.  With keep_clocked, only the first claim does that and
// the gates stay on; the driver's ID resets still run before every group.
//
// Never reset a busy TDMA: the TRM warns that resetting a block whose DMA is
// busy can hang the system, and a reset in the middle of a transfer hung this
// board.  So every reset of a job's engines waits first for the TDMA to drain
// (tpu_drain: asked to stop, then its status word read idle).
//
// A fault leaves the job's memory with the device.  The driver's recovery
// waits for the drain, then recover() resets the engines with clocks live;
// Recovery::offline then keeps the memory quarantined (recover fails) because
// no interconnect guarantee says the engines' last writes have landed, and
// Recovery::reset_and_settle waits settle_us and releases it, for bring-up
// and tests.
//
// While the SRAM is lent, a µBL handoff-block access (mubl.cpp) or a reset
// stops the TPU: a job in flight is asked to stop and, once its TDMA has
// drained (within drain_us), the engines are reset and the job is lost (its
// poll times out).  A TDMA that does not drain is left alone (counted as
// stuck): the handoff access is refused and a reset becomes a chip reset.
// Between jobs nothing in local memory survives, so those accesses cost
// nothing then.
//
// The TDMA's interrupt (the small core's PLIC source 52) is off unless
// Options::irq asks for it, and the driver never needs it: it learns of
// completion by polling.  The line goes high at the end of a group's TDMA
// list and stays high until the driver's poll acknowledges the event, and
// this PLIC takes a new request at every completion with the line still high
// (the bring-up app's PLIC level test).  A handler that left the line high
// would therefore run again at once, forever, starving everything below it.
// So the source stays silent (enabled at priority 0: irq::silence) except
// between the driver's arm call, made as each group starts with the engines
// quiet, and the first interrupt, whose handler silences it again.  That
// interrupt's completion latches one more request while the line is still
// high; the next arm takes it at once, unarmed, and counts it as stale.
//
// Main-loop use only, one context at a time, with interrupts on.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/chip/sg2002/tpu/tpu.h"

namespace mucore::sg2002::tpu {

enum class Recovery : uint8_t {
  offline,           // a faulted job's memory stays quarantined
  reset_and_settle,  // reset, wait settle_us, release the memory
};

struct Options {
  bool keep_clocked = false;  // gates and resets on the first claim only
  bool irq = false;           // arm the TDMA interrupt for each group
  Recovery recovery = Recovery::offline;
  uint32_t settle_us = 1000;    // reset_and_settle's wait after the reset
  uint32_t vacate_us = 100000;  // sram::vacate's timeout
  // How long stopping a job for the SRAM waits for its TDMA to drain: a
  // 256 MiB copy takes about 160 ms.
  uint32_t drain_us = 200000;
};

enum class Status : uint8_t {
  ok,
  no_ddr,        // µBL reports no usable DDR
  sram_busy,     // µBL's parts could not be moved out of the SRAM
  dcache_on,     // the small core's data cache is on: per-line upkeep unknown
  already_open,  // open() twice
};

const char* status_name(Status s);

// Vacates the SRAM if needed and makes the port the SRAM's user.  The data
// cache must be off (as µBL leaves it): the C906's per-address cache
// operations have no silicon evidence here, and whole-cache ones would do for
// correctness but not for speed.
Status open(const Options& options);
bool is_open();
// Changes keep_clocked, irq, recovery, settle_us and drain_us between jobs;
// false while a job holds the TPU or before open().  vacate_us applies at
// open() only.
// The next claim gates the clocks and pulses the resets afresh.
bool set_options(const Options& options);

// The callbacks for tpu_config.port, and what the engines can reach: µBL's
// trained DDR.  The data cache being off, maintenance is a store fence and
// th.sync.s, and any line size is correct: cache_line is the C906's 64.
tpu_platform platform();
tpu_window dram();
inline constexpr size_t cache_line = 64U;
// ticks() counts the 25 MHz time CSR.
inline constexpr uint32_t ticks_per_us = 25U;

struct Counts {
  uint32_t claims = 0;        // prepare() calls
  uint32_t resets = 0;        // three-line reset pulses
  uint32_t recoveries = 0;    // recover() calls
  uint32_t aborts = 0;        // jobs stopped by an SRAM access or a reset
  uint32_t stuck = 0;         // stops given up: the TDMA did not drain
  uint32_t refused = 0;       // claims refused while a job held the TPU
  uint32_t reset_status = 0;  // the TDMA's status word just after a reset
  // With Options::irq:
  uint32_t arms = 0;        // groups started with the interrupt armed
  uint32_t interrupts = 0;  // armed interrupts taken: one per group's end
  uint32_t stale = 0;       // requests left latched, taken unarmed by arm
  uint32_t unarmed = 0;     // groups started unarmed: a request stayed latched
};
Counts counts();

// Whether source 52 held a request when open() ran, before any job: the
// line had risen since the chip's reset.
bool tdma_request_at_open();

// The gate and reset words, read back (for the suite's ownership checks).
uint32_t clock_gates();  // 0x03002000 bits 4 and 5
uint32_t resets_word();  // 0x03003000 bits 7 to 9

}  // namespace mucore::sg2002::tpu

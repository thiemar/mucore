// SG2002: the SRAM µBL keeps, and handing it to the TPU.
//
// The 256 KiB SRAM at 0x0C000000 is the TPU's local memory and also where µBL
// lives: µBL's code (which the small core starts from at every reset), its
// handoff block, and the park block where the big C906 waits for jobs in a
// loop of µBL's code.  µcore itself runs from the DDR.  Before the TPU may
// write the SRAM, vacate() moves the big core to a loop in the DDR
// (big_core.S) and copies µBL's three parts to the DDR; restore() puts them
// back, returns the big core to µBL's loop and lets the small core reset into
// µBL.  platform::reset() calls it (and makes the reset a chip reset by
// watchdog 0 if it fails), so every reset path keeps µBL.
//
// The handoff block keeps working while the SRAM is lent: µcore's mubl.cpp
// brackets each access with mucore_mubl_handoff_begin/end, which stop the
// SRAM's user (its quiesce function, waiting for work in flight), put the
// block's own copy in place, and take the copy back after.  If the user
// cannot stop, the access is refused.
//
// Main-loop use only: none of this is safe from an interrupt handler.
#pragma once

#include <cstdint>

#include "mucore/mubl/sg2002.hpp"

namespace mucore::sg2002 {

namespace sram {

enum class Status : uint8_t {
  ok,
  no_ddr,       // µBL reports no usable DDR
  big_busy,     // the big core did not come free for the move in time
  big_fault,    // the move trapped on the big core
  big_timeout,  // the big core did not start the move in time
  copy_error,   // the copy of µBL's parts did not read back the same
};

const char* status_name(Status s);

// Moves the big core to the DDR and copies µBL's parts out of the SRAM.  Once
// it returns ok the SRAM is free for one user (the TPU) until restore().
Status vacate(uint32_t timeout_us);
bool vacated();

// The SRAM's user: quiesce(ctx, wait) stops its access to the SRAM, at once or
// (wait) when the work in flight ends or its own deadline passes, and is true
// once it has; false if it could not stop safely, the SRAM still in use.
// wait: the user carries on after (a handoff access), not a reset.  Called
// before µBL's parts go back and around each handoff-block access.
using Quiesce = bool (*)(void* ctx, bool wait);
void set_user(Quiesce quiesce, void* ctx);

// Stops the user, puts µBL's parts back and returns the big core to µBL's loop
// (waiting for any job it runs).  True if the small core may now reset into
// µBL; false if µBL could not be restored or the user could not stop (only a
// chip reset is safe).  At most once: a second call (a fault while restoring)
// returns false.
bool restore();

// The DDR µBL trained: from its park block, as it was before vacate().
mubl::Sg2002Ddr ddr();

// µBL's own counts from its park block (frozen while the SRAM is lent).
struct ParkCounts {
  uint32_t jobs = 0;           // jobs µBL's loop ran
  uint32_t little_faults = 0;  // traps in µBL on the small core
};
ParkCounts park_counts();

}  // namespace sram

// Jobs on the big C906: through µBL's queue (app/mubl_sg2002.h) until the SRAM
// is vacated, then through µcore's own in the DDR.  A job is a function
// uint64_t job(uint64_t) in machine mode, interrupts off, instruction cache on
// (invalidated before each job) and data cache off; integer only.  A job that
// traps is abandoned (poll() says fault).  A job still running delays a reset
// by up to 100 ms, after which the reset is a chip reset.
namespace big {

enum class Poll : uint8_t { running, done, fault };

struct Trap {
  uint64_t mcause = 0;
  uint64_t mepc = 0;
  uint64_t mtval = 0;
};

using Job = uint64_t (*)(uint64_t);

bool ready();  // free for a job
bool run(Job job, uint64_t arg);
Poll poll(uint64_t* result);
Trap last_trap();
uint32_t jobs();  // jobs run by the queue in use
bool in_ddr();    // µcore's queue (the SRAM is vacated)

}  // namespace big

}  // namespace mucore::sg2002

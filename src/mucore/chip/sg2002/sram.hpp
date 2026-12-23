// SG2002 SRAM management for TPU handoff and big-core job dispatch.
//
// The 256 KiB SRAM at 0x0C000000 serves as TPU local memory and also holds µBL
// (code booted on small-core reset, handoff block, and big-core park block).
// µcore executes from DDR. Before the TPU accesses SRAM, vacate() migrates the
// big core to a DDR poll loop (big_core.S) and saves µBL's three SRAM regions
// to DDR. restore() quiesces the SRAM user, copies µBL back to SRAM, and
// returns the big core to µBL's poll loop so the small core can safely reset
// into µBL. platform::reset() calls restore() and falls back to a watchdog
// chip reset on failure.
//
// While SRAM is vacated, mubl.cpp brackets handoff-block accesses with
// mucore_mubl_handoff_begin/end, which quiesce the active SRAM user, restore
// the handoff region temporarily, and save it back afterward. Access is
// refused if the user cannot quiesce.
//
// Main-loop use only; not ISR-safe.
#pragma once

#include <cstdint>

#include "mucore/mubl/sg2002.hpp"

namespace mucore::sg2002 {

namespace sram {

enum class Status : uint8_t {
  ok,
  no_ddr,       // µBL reported no usable DDR
  big_busy,     // big core did not become idle before timeout
  big_fault,    // migration job trapped on the big core
  big_timeout,  // big core did not enter the DDR loop before timeout; it will
                // return to µBL's loop, and vacate() may be tried again
  copy_error,   // SRAM backup readback verification failed
  restoring,    // a failed restore() must be finished first
};

const char* status_name(Status s);

// Migrate the big core to DDR and back up µBL's SRAM regions. Once this
// returns Status::ok, SRAM is available to a single user (TPU) until restore().
// timeout_us covers the wait for the big core's current job. Moving the big
// core, which takes microseconds, has at least 1 ms of its own, and up to 1 ms
// more to be called off if it fails.
Status vacate(uint32_t timeout_us);
bool vacated();  // true while SRAM is available to its user

// Registered SRAM user quiesce hook. quiesce(ctx, wait) stops SRAM accesses
// immediately or (when wait is true) waits for in-flight work up to its
// timeout, returning true once SRAM is idle and false if stopping failed.
// wait is true for temporary handoff-block accesses and false before reset.
using Quiesce = bool (*)(void* ctx, bool wait);
void set_user(Quiesce quiesce, void* ctx);

// Quiesce the SRAM user, restore µBL's regions to SRAM, and return the big
// core to µBL's poll loop (waiting for any running job). Returns true if the
// small core may reset into µBL, or false if restore failed or the user could
// not stop (requiring a full-chip reset). Re-entrant calls (e.g., on fault
// during restore) return false.
//
// If the user could not stop, nothing has changed and it keeps the SRAM. After
// any other failure SRAM belongs to nobody: vacated() is false and vacate()
// returns Status::restoring until a further restore() succeeds, as it does once
// a big-core job that outlasted the 100 ms wait has ended.
bool restore();
bool restore_unfinished();

// Trained DDR descriptor cached from µBL's park block prior to vacate().
mubl::Sg2002Ddr ddr();

// µBL park-block counters (cached while SRAM is vacated).
struct ParkCounts {
  uint32_t jobs = 0;           // jobs executed by µBL's big-core loop
  uint32_t little_faults = 0;  // small-core faults recorded by µBL
};
ParkCounts park_counts();

}  // namespace sram

// Big C906 job dispatch via µBL's park block (app/mubl_sg2002.h) before
// vacate(), and via µcore's DDR control block afterward. Jobs run as
// uint64_t job(uint64_t) in M-mode with interrupts disabled, I-cache enabled
// (invalidated per job), D-cache enabled (64-byte lines), and single-precision
// FPU enabled. Because the two C906 cores are not hardware cache-coherent, any
// DDR buffers passed through `arg` must be cleaned/invalidated explicitly using
// mucore::cache helpers. Trapping jobs are aborted and reported as Poll::fault.
// A trap in µcore's DDR loop itself, outside any job, is recorded for
// last_trap() and the loop restarts; a job posted but not yet started by then
// is reported as Poll::fault. A running job delays restore() by up to 100 ms
// before escalating to a chip reset. A job that restore() overtakes before it
// has started is not run and is reported as Poll::fault, with no new trap.
namespace big {

enum class Poll : uint8_t { running, done, fault };

struct Trap {
  uint64_t mcause = 0;
  uint64_t mepc = 0;
  uint64_t mtval = 0;
};

using Job = uint64_t (*)(uint64_t);

bool ready();  // true if the big core can accept a job
bool run(Job job, uint64_t arg);
// The outcome of the last job and the last trap. Both stay available across
// vacate() and restore() until the next job is posted.
Poll poll(uint64_t* result);
Trap last_trap();
uint32_t jobs();  // jobs completed on the active queue
bool in_ddr();    // true when using µcore's DDR queue (SRAM vacated)

}  // namespace big

}  // namespace mucore::sg2002

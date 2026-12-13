// On-target hardware verification suite for the SG2002 TPU driver
// (src/mucore/chip/sg2002/tpu), invoked from the bring-up console via key 't'.
#pragma once

#include <cstddef>

namespace tpu_suite {

// Bring-up console hooks (main-loop context only).
struct Io {
  void (*write)(const char* text, size_t length);  // enqueue output bytes
  void (*flush)();  // transmit queued output while polling USB
  void (*kick)();   // kick watchdog if active
};

// Open the TPU port on first call (vacating SRAM), run all hardware checks and
// probes, and print a summary. The final check exercises timeout drain and
// recovery mid-transfer.
void run(const Io& io);

}  // namespace tpu_suite

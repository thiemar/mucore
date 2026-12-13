// The TPU driver (src/mucore/chip/sg2002/tpu) on silicon: the bring-up app's
// console key t.
#pragma once

#include <cstddef>

namespace tpu_suite {

// The app's console, main-loop context only.
struct Io {
  void (*write)(const char* text, size_t length);  // queue output
  void (*flush)();  // send what is queued, polling the USB stack
  void (*kick)();   // feed the watchdog if it runs
};

// Opens the TPU port on first use (which vacates the SRAM), then runs every
// check, one line each, and a summary.  The last check times a job out and
// resets the engines mid-transfer.
void run(const Io& io);

}  // namespace tpu_suite

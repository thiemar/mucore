// Host stand-in for src/mucore/arch/riscv32/irq.hpp (see mmio.hpp beside it).
// Records the priority ceiling, so a register model can tell whether an access
// is protected, and leaves attach()/disable() to the test.
#pragma once

#include <cstdint>

namespace mucore::irq {

using Handler = void (*)();

inline constexpr uint8_t prio_timebase = 1;
inline constexpr uint8_t prio_tick = 2;
inline constexpr uint8_t prio_device = 3;
inline constexpr uint8_t prio_group_base = 4;

// Numerically lowest level masked at present; 255 when nothing is.
inline uint8_t model_ceiling = 255U;

// Called whenever everything is unmasked again, which is where an interrupt
// that had to wait would run.
inline void (*model_on_unmask)() = nullptr;

void attach(int source, Handler handler, uint8_t priority);
void disable(int source);

template <typename F>
void with_ceiling(uint8_t level, F&& f) {
  const uint8_t old = model_ceiling;
  if (level < old) model_ceiling = level;
  f();
  model_ceiling = old;
  if (old == 255U && model_on_unmask != nullptr) model_on_unmask();
}

}  // namespace mucore::irq

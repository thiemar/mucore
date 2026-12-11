// RAM vector table and NVIC priority helpers (priority zero is highest).
#pragma once

#include <cstdint>

#if defined(__ARM_ARCH)
#include "cmsis_device.h"
#endif

namespace mucore::irq {

using Handler = void (*)();

// The two-bit NVIC on Cortex-M23 provides one level for each role.
#if defined(__ARM_ARCH_8M_BASE__)
inline constexpr uint8_t prio_timebase = 0;
inline constexpr uint8_t prio_tick = 1;
inline constexpr uint8_t prio_device = 2;
inline constexpr uint8_t prio_group_base = 3;
#else
inline constexpr uint8_t prio_timebase =
    1;                                   // 1 MHz monotonic timer / 1PPS capture
inline constexpr uint8_t prio_tick = 2;  // 1 kHz scheduler tick
inline constexpr uint8_t prio_device = 3;  // CAN / UART / SPI / USB device ISRs
inline constexpr uint8_t prio_group_base = 4;  // first rate-group priority
#endif

void init();
void set_handler(int irqn, Handler handler);
void enable(int irqn, uint8_t priority);
void attach(int irqn, Handler handler, uint8_t priority);
void disable(int irqn);
uint32_t unexpected_count();

// Run f with interrupts at or below `level` masked via BASEPRI (priority
// ceiling critical section). Armv8-M Baseline masks all configurable interrupts
// with PRIMASK. Nested sections restore the incoming mask on both
// architectures. On host builds this invokes f directly.
template <typename F>
void with_ceiling(uint8_t level, F&& f) {
#if defined(__ARM_ARCH_8M_BASE__)
  (void)level;
  const uint32_t old = __get_PRIMASK();
  __disable_irq();
  __ISB();
  f();
  __set_PRIMASK(old);
#elif defined(__ARM_ARCH)
  const uint32_t old = __get_BASEPRI();
  __set_BASEPRI_MAX(static_cast<uint32_t>(level) << (8U - __NVIC_PRIO_BITS));
  __ISB();
  f();
  __set_BASEPRI(old);
#else
  (void)level;
  f();
#endif
}

}  // namespace mucore::irq

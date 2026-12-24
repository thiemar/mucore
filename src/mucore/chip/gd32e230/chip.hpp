#pragma once

#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"

namespace mucore::gd32e230::clock {

// This port uses IRC8M directly, with AHB, APB1 and APB2 undivided.
void init();
inline constexpr uint32_t sysclk_hz() { return 8000000U; }
inline constexpr uint32_t hclk_hz() { return sysclk_hz(); }
inline constexpr uint32_t pclk1_hz() { return hclk_hz(); }
inline constexpr uint32_t pclk2_hz() { return hclk_hz(); }

}  // namespace mucore::gd32e230::clock

namespace mucore::gd32e230::timebase {

// TIMER2 runs at 1 MHz. Its overflow interrupt or a time_us() call must run
// at least once per 65.536 ms to extend the 16-bit counter without loss.
void init(uint8_t priority = irq::prio_timebase);
// TIMER5 provides the independent 1 kHz scheduler tick.
void start_tick(uint8_t priority = irq::prio_tick);

}  // namespace mucore::gd32e230::timebase

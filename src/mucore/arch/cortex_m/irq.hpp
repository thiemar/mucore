// RAM vector table and NVIC priority helpers (4-bit priority on STM32 Cortex-M:
// 0 highest .. 15 lowest).
#pragma once

#include <cstdint>

namespace mucore::irq {

using Handler = void (*)();

// Baseline peripheral priority conventions (applications assign rate-group
// priorities >= 4):
inline constexpr uint8_t prio_timebase =
    1;                                   // 1 MHz monotonic timer / 1PPS capture
inline constexpr uint8_t prio_tick = 2;  // 1 kHz scheduler tick
inline constexpr uint8_t prio_device = 3;  // CAN / UART / SPI device ISRs

void init();
void set_handler(int irqn, Handler handler);
void enable(int irqn, uint8_t priority);
void attach(int irqn, Handler handler, uint8_t priority);
void disable(int irqn);
uint32_t unexpected_count();

}  // namespace mucore::irq

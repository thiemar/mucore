// STM32F4 (RM0390 F446) chip layer: clocks, pins, GPIO, and spare NVIC lines
// for the rate-group scheduler. Register access is via ST's CMSIS header.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/scheduler.hpp"

#define MUCORE_IRQ_COUNT 97

namespace mucore::chip {

// Spare NVIC lines on STM32F446 for scheduler rate groups 1..5.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
    DCMI_IRQn, SAI1_IRQn, SAI2_IRQn, CEC_IRQn, SPDIF_RX_IRQn,
};

}  // namespace mucore::chip

namespace mucore::stm32f4 {

struct Pin {
  uint8_t port;  // 0 = A
  uint8_t num;
  uint8_t af;
  constexpr bool valid() const { return port != 0xFF; }
};

constexpr Pin pin(char port, uint8_t num, uint8_t af = 0) {
  return Pin{static_cast<uint8_t>(port - 'A'), num, af};
}

inline constexpr Pin no_pin{0xFF, 0, 0};

namespace gpio {
enum class Pull : uint8_t { none, up, down };
enum class Speed : uint8_t { low, medium, high, very_high };
void output(Pin p, bool level, Speed speed = Speed::low);
void alternate(Pin p, Pull pull = Pull::none, Speed speed = Speed::very_high,
               bool open_drain = false);
void input(Pin p, Pull pull = Pull::none);
void analog(Pin p);
void write(Pin p, bool level);
bool read(Pin p);
}  // namespace gpio

// Main PLL configuration. When HSE fails to start, clock::init falls back to
// 16 MHz HSI with pll_m scaled proportionally so bus and CAN/timer clocks stay
// nominal.
struct ClockConfig {
  uint32_t hse_hz;
  bool hse_bypass;        // true for active CMOS/MEMS oscillator on OSC_IN
  uint32_t pll_m;         // HSE divider for 1-2 MHz VCO input
  uint32_t pll_n;         // VCO multiplier (192..432 MHz)
  uint32_t pll_p;         // SYSCLK divider (2, 4, 6 or 8)
  uint32_t pll_q;         // 48 MHz domain divider
  uint32_t pll_r;         // I2S/SAI divider (2..7 on F446)
  uint8_t apb1_div;       // 1, 2, 4, 8 or 16 (<= 45 MHz on F446)
  uint8_t apb2_div;       // 1, 2, 4, 8 or 16 (<= 90 MHz on F446)
  uint8_t flash_latency;  // wait states (5 for 180 MHz at 2.7-3.6 V)
  bool overdrive;         // required above 168 MHz on STM32F446
};

namespace clock {
void init(const ClockConfig& config);
uint32_t cpu_hz();
uint32_t hclk_hz();
uint32_t pclk1_hz();
uint32_t pclk2_hz();
uint32_t apb1_timer_hz();
bool hse_fallback();
}  // namespace clock

namespace tick {
void start(uint8_t irq_priority = irq::prio_tick);
}  // namespace tick

}  // namespace mucore::stm32f4

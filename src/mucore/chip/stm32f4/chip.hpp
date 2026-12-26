// STM32F4 chip layer for the parts with bxCAN: clocks, pins, GPIO, and spare
// NVIC lines for the rate-group scheduler. Written against the STM32F446
// (RM0390); register access is via ST's CMSIS header.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/scheduler.hpp"

#if defined(STM32F413xx) || defined(STM32F423xx)
#define MUCORE_IRQ_COUNT 102
#else
#define MUCORE_IRQ_COUNT 97
#endif

namespace mucore::chip {

// Spare NVIC lines for scheduler rate groups 1..5. The STM32F446 has five
// peripherals that µcore never drives; the other parts lack most of them and
// lend their I2C2, I2C3 and RTC alarm lines instead.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
#if defined(STM32F446xx)
    DCMI_IRQn, SAI1_IRQn, SAI2_IRQn, CEC_IRQn, SPDIF_RX_IRQn,
#else
    I2C2_EV_IRQn, I2C2_ER_IRQn, I2C3_EV_IRQn, I2C3_ER_IRQn, RTC_Alarm_IRQn,
#endif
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
// Set up the pin first: until then its port has no clock and ignores writes.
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
  uint32_t pll_r;         // I2S/SAI divider (2..7); ignored without PLLR
  uint8_t apb1_div;       // 1, 2, 4, 8 or 16 (<= 45 MHz on F446)
  uint8_t apb2_div;       // 1, 2, 4, 8 or 16 (<= 90 MHz on F446)
  uint8_t flash_latency;  // wait states (5 for 180 MHz at 2.7-3.6 V)
  bool overdrive;         // required above 168 MHz; ignored without it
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
// Start the free-running 1 MHz counter behind platform::time_us(). Called by
// clock::init(), so TIM5 is not available to the application.
void start_us_clock();
// Start the 1 kHz scheduler tick (TIM7).
void start(uint8_t irq_priority = irq::prio_tick);
}  // namespace tick

}  // namespace mucore::stm32f4

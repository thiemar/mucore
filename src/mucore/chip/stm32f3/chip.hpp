// STM32F3 chip definitions: clock configuration, GPIO descriptor, and spare
// NVIC lines for the rate-group scheduler.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/scheduler.hpp"

// STM32F302x8 / STM32F303 highest IRQ number is FPU_IRQn (81) -> 82 external
// IRQs.
#define MUCORE_IRQ_COUNT 82

namespace mucore::chip {

// Spare NVIC lines on STM32F302/F303 used by the scheduler for rate
// groups 1..5.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
    I2C1_EV_IRQn, I2C1_ER_IRQn, I2C2_EV_IRQn, I2C2_ER_IRQn, RTC_Alarm_IRQn,
};

}  // namespace mucore::chip

namespace mucore::stm32f3 {

struct ClockConfig {
  uint32_t hse_hz = 8000000U;
  bool hse_bypass =
      true;  // true for active external CMOS/MEMS oscillator on PF0/OSC_IN
  uint8_t prediv = 1;   // 1..16
  uint8_t pll_mul = 9;  // 2..16 (8 MHz / 1 * 9 = 72 MHz)
};

struct Pin {
  GPIO_TypeDef* port = nullptr;
  uint8_t num = 0;  // 0..15
  uint8_t af = 0;   // 0..15 alternate function

  constexpr bool valid() const { return port != nullptr; }
};

namespace clock {
void init(const ClockConfig& cfg);
uint32_t sysclk_hz();
uint32_t hclk_hz();
uint32_t pclk1_hz();
uint32_t pclk2_hz();
uint32_t tim_apb1_hz();
uint32_t tim_apb2_hz();
bool hse_active();
}  // namespace clock

namespace gpio {
enum class Pull : uint8_t { none = 0, up = 1, down = 2 };
enum class Speed : uint8_t { low = 0, medium = 1, high = 3 };

void enable_port(GPIO_TypeDef* port);
void output(Pin p, bool initial_high, bool open_drain = false,
            Pull pull = Pull::none, Speed speed = Speed::low);
void input(Pin p, Pull pull = Pull::none);
void analog(Pin p);
void alternate(Pin p, Pull pull = Pull::none, Speed speed = Speed::high,
               bool open_drain = false);
void write(Pin p, bool high);
bool read(Pin p);
}  // namespace gpio

namespace timebase {
// Initialize TIM2 as a 1 MHz monotonic 64-bit clock (optional TIM2_CH1
// rising-edge 1PPS capture).
void init(uint8_t irq_priority = irq::prio_timebase);
void init(Pin pps_pin, uint8_t irq_priority = irq::prio_timebase);
// Start the 1 kHz scheduler tick timer (TIM6).
void start_tick(uint8_t irq_priority = irq::prio_tick);
}  // namespace timebase

}  // namespace mucore::stm32f3

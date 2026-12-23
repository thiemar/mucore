// STM32G4 clocks, pins, EXTI, USB setup, and 1 kHz scheduler tick.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/scheduler.hpp"

#define MUCORE_IRQ_COUNT 102

namespace mucore::chip {

// Spare NVIC lines for scheduler rate groups 1..5. The STM32G411/G414 have no
// SAI1 and lend LPTIM1's line. COMP4_5_6_IRQn is COMP4's line on every STM32G4.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
#if defined(SAI1)
    SAI1_IRQn,
#else
    LPTIM1_IRQn,
#endif
    COMP1_2_3_IRQn, COMP4_5_6_IRQn, CORDIC_IRQn, FMAC_IRQn,
};

}  // namespace mucore::chip

namespace mucore::stm32g4 {

struct Pin {
  GPIO_TypeDef* port = nullptr;
  uint8_t num = 0;
  uint8_t af = 0;
  constexpr bool valid() const { return port != nullptr; }
};

struct ClockConfig {
  uint32_t hse_hz;
  bool hse_bypass;
  uint8_t pll_m;          // 1..16
  uint8_t pll_n;          // 8..127
  uint8_t pll_r;          // 2, 4, 6, 8
  uint8_t pll_q;          // 2, 4, 6, 8
  uint8_t flash_latency;  // wait states (4 for 170 MHz in VOS1 Boost)
  bool boost_mode;        // true for SYSCLK > 150 MHz
};

namespace clock {
void init(const ClockConfig& cfg);
bool usb_clock();
uint32_t sysclk_hz();
uint32_t hclk_hz();
uint32_t pclk1_hz();
uint32_t pclk2_hz();
// True when the external oscillator did not start and the PLL runs from HSI16.
bool hse_fallback();
}  // namespace clock

namespace gpio {
enum class Pull : uint8_t { none = 0, up = 1, down = 2 };
enum class Speed : uint8_t { low = 0, medium = 1, high = 2, very_high = 3 };
enum class Edge : uint8_t { rising = 1, falling = 2, both = 3 };

void enable_port(GPIO_TypeDef* port);
void output(Pin p, bool initial_high = false, Speed speed = Speed::medium);
void input(Pin p, Pull pull = Pull::none);
void analog(Pin p);
void alternate(Pin p, Pull pull = Pull::none, Speed speed = Speed::very_high,
               bool open_drain = false);
void write(Pin p, bool high);
bool read(Pin p);
void attach_exti(Pin p, Edge edge, void (*callback)(), uint8_t nvic_priority);
}  // namespace gpio

namespace tick {
// Start the free-running 1 MHz counter behind platform::time_us(). Called by
// clock::init(), so TIM2 is not available to the application.
void start_us_clock();
// Start the 1 kHz scheduler tick (TIM7).
void start(uint8_t irq_priority = irq::prio_tick);
}  // namespace tick

namespace usb {
uint8_t init(void (*on_event)() = nullptr,
             uint8_t irq_priority = irq::prio_device);
}  // namespace usb

}  // namespace mucore::stm32g4

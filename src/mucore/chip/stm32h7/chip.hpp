// STM32H7 (RM0433 H74x/H75x, RM0468 H72x/H73x) chip layer: clocks, pins, GPIO,
// and spare NVIC lines for the rate-group scheduler.
#pragma once

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/scheduler.hpp"

#define MUCORE_IRQ_COUNT 150

namespace mucore::chip {

// Spare NVIC lines on STM32H72x/H73x/H74x/H75x for scheduler rate groups 1..5.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
    SAI1_IRQn, SPDIF_RX_IRQn, SWPMI1_IRQn, COMP_IRQn, LPTIM2_IRQn,
};

}  // namespace mucore::chip

namespace mucore::stm32h7 {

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

enum class Supply : uint8_t { ldo, direct_smps };

// PLL1 from the crystal; P is the CPU clock, Q the kernel clock of SPI1-3 and
// SDMMC. The AHB runs at half the CPU clock and every APB at half the AHB.
struct ClockConfig {
  uint32_t hse_hz;
  bool hse_bypass;
  Supply supply;
  uint32_t pll_m, pll_n, pll_p, pll_q, pll_r;
  uint32_t flash_latency;  // wait states at the AHB clock in VOS0
  uint32_t flash_wrhighfreq;
};

namespace clock {
void init(const ClockConfig& config);
uint32_t cpu_hz();
uint32_t hclk_hz();
uint32_t pclk_hz();  // every APB (APB1-4 run at the same rate)
uint32_t pll1_q_hz();
uint32_t hse_hz();  // 0 when the PLL runs from HSI
uint32_t fdcan_hz();
// True when the external oscillator did not start and the PLL runs from HSI.
bool hse_fallback();
// Start HSI48 and the CRS (synchronised to the OTG core's SOF): false if
// VDD33USB is absent.
bool usb_clock();
}  // namespace clock

namespace usb {
// Clocks, pins and the interrupt for the OTG core with its full-speed PHY;
// returns TinyUSB's port number for it. `otg` is 1 for OTG_HS (USB1) or 2 for
// OTG_FS (USB2, H74x/H75x).
uint8_t init(uint8_t otg, Pin dm, Pin dp,
             uint8_t irq_priority = irq::prio_device);
}  // namespace usb

namespace tick {
// Start the free-running 1 MHz counter behind platform::time_us(). Called by
// clock::init(), so TIM5 is not available to the application, or, with
// US_CLOCK_16BIT of mucore_add_firmware, TIM12 and TIM13 are not.
void start_us_clock();
// Start the 1 kHz scheduler tick (TIM7).
void start(uint8_t irq_priority = irq::prio_tick);
}  // namespace tick

}  // namespace mucore::stm32h7

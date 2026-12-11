// GD32E23x User Manual Rev 2.6 §§1.6, 4.3, 12.1, 14: electronic
// signature, reset flags, free watchdog, general and basic timers.
#include <algorithm>

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/chip/gd32e230/chip.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"
#include "registers.hpp"

namespace {
using mucore::gd32e230::detail::rcu_base;
using mucore::gd32e230::detail::reg32;

constexpr uintptr_t timer2 = 0x40000400U;
constexpr uintptr_t timer5 = 0x40001000U;
constexpr uintptr_t timer_ctl0 = 0x00U, timer_dmainten = 0x0cU;
constexpr uintptr_t timer_intf = 0x10U, timer_swevg = 0x14U;
constexpr uintptr_t timer_cnt = 0x24U, timer_psc = 0x28U, timer_car = 0x2cU;
constexpr uintptr_t reset_status = 0x24U;
constexpr uintptr_t fwdgt = 0x40003000U;

uint64_t elapsed_wraps_us = 0;
uint32_t reset_flags = 0;
bool reset_flags_captured = false;

uint32_t capture_reset_flags() {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (!reset_flags_captured) {
    reset_flags = reg32<rcu_base>(reset_status);
    reg32<rcu_base>(reset_status) = reset_flags | (1U << 24);
    reset_flags_captured = true;
  }
  __set_PRIMASK(mask);
  return reset_flags;
}

// Both the ISR and callers can account for a wrap. Mask interrupts while
// acknowledging it so higher-priority callers never see a partially updated
// 64-bit epoch. Reread CNT if it rolled during the first sample.
uint64_t sample_counter() {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint32_t count = reg32<timer2>(timer_cnt);
  if ((reg32<timer2>(timer_intf) & 1U) != 0U) {
    reg32<timer2>(timer_intf) = 0U;
    elapsed_wraps_us += 0x10000U;
    count = reg32<timer2>(timer_cnt);
  }
  const uint64_t timestamp = elapsed_wraps_us + count;
  __set_PRIMASK(mask);
  return timestamp;
}

void overflow_isr() { (void)sample_counter(); }

void tick_isr() {
  if ((reg32<timer5>(timer_intf) & 1U) != 0U) {
    reg32<timer5>(timer_intf) = 0U;
    mucore::sched::scheduler().on_tick();
  }
}

template <uintptr_t base>
void start_timer(uint32_t clock_bit, uint16_t reload, int irqn,
                 mucore::irq::Handler handler, uint8_t priority) {
  constexpr uint32_t overflow_only = 1U << 2;  // UPS
  mucore::gd32e230::detail::reset_apb(false, clock_bit);
  reg32<base>(timer_ctl0) = overflow_only;
  reg32<base>(timer_psc) = mucore::gd32e230::clock::pclk1_hz() / 1000000U - 1U;
  reg32<base>(timer_car) = reload;
  reg32<base>(timer_swevg) = 1U;  // Load buffered prescaler and reload.
  reg32<base>(timer_intf) = 0U;
  reg32<base>(timer_dmainten) = 1U;
  mucore::irq::attach(irqn, handler, priority);
  reg32<base>(timer_ctl0) = overflow_only | 1U;  // CEN
}
}  // namespace

namespace mucore::gd32e230::timebase {

void init(uint8_t priority) {
  capture_reset_flags();
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  elapsed_wraps_us = 0;
  start_timer<timer2>(1U << 1, 0xFFFFU, TIMER2_IRQn, overflow_isr, priority);
  __set_PRIMASK(mask);
}

void start_tick(uint8_t priority) {
  start_timer<timer5>(1U << 4, 999U, TIMER5_IRQn, tick_isr, priority);
}

}  // namespace mucore::gd32e230::timebase

namespace mucore::platform {

uint64_t time_us() { return sample_counter(); }

void delay_us(uint32_t us) {
  const uint64_t start = time_us();
  while (time_us() - start < us) {
  }
}

size_t unique_id(uint8_t* out, size_t max) {
  // The 96-bit electronic signature supports aligned 32-bit accesses only.
  constexpr uintptr_t uid = 0x1FFFF7ACU;
  const size_t n = std::min<size_t>(12U, max);
  for (size_t offset = 0; offset < n; offset += 4) {
    uint32_t word = reg32<uid>(offset);
    for (size_t i = offset; i < std::min(offset + 4U, n); ++i) {
      out[i] = static_cast<uint8_t>(word);
      word >>= 8;
    }
  }
  return n;
}

void watchdog_start(uint32_t timeout_ms) {
  // Table 12-1: timeout is (RLD * divisor + 1) IRC40K cycles.
  const uint32_t cycles =
      std::clamp<uint32_t>(timeout_ms, 1U, 26208U) * 40U - 1U;
  uint32_t prescaler = 0;
  uint32_t divisor = 4;
  while (cycles > 4095U * divisor) {
    divisor *= 2U;
    ++prescaler;
  }
  reg32<fwdgt>() = 0xCCCCU;  // Start FWDGT, which also enables IRC40K.
  reg32<fwdgt>() = 0x5555U;  // Enable writes to PSC and RLD.
  reg32<fwdgt>(0x04U) = prescaler;
  reg32<fwdgt>(0x08U) = (cycles + divisor - 1U) / divisor;
  for (unsigned i = 0; i < 100000U; ++i) {
    if ((reg32<fwdgt>(0x0cU) & 3U) == 0U) {
      watchdog_kick();
      return;
    }
  }
  reset();
}

// Hardware requires seven low-speed oscillator cycles between reload commands.
// A periodic scheduler job (the scaffold uses a 100 ms period) satisfies this.
void watchdog_kick() { reg32<fwdgt>() = 0xAAAAU; }

[[noreturn]] void reset() { NVIC_SystemReset(); }

const char* reset_cause() {
  const uint32_t flags = capture_reset_flags();
  if (flags & (1U << 27)) return "power-on";
  if (flags & (1U << 29)) return "free watchdog";
  if (flags & (1U << 30)) return "window watchdog";
  if (flags & (1U << 31)) return "low-power";
  if (flags & (1U << 28)) return "software";
  if (flags & (1U << 26)) return "reset pin";
  if (flags & (1U << 25)) return "option-byte";
  if (flags & (1U << 23)) return "V12 domain";
  return "none";
}

bool reset_was_abnormal() {
  constexpr uint32_t abnormal = 0xf0000000U;  // low-power, watchdogs, software
  return (capture_reset_flags() & abnormal) != 0U || fault::last() != nullptr;
}

}  // namespace mucore::platform

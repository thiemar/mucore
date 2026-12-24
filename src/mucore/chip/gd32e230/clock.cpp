// GD32E23x User Manual Rev 2.6 §4.3: IRC8M is the reset system clock.
#include "mucore/chip/gd32e230/chip.hpp"
#include "registers.hpp"

uint32_t SystemCoreClock = mucore::gd32e230::clock::sysclk_hz();

namespace mucore::gd32e230::clock {

namespace {
void wait_clock(volatile uint32_t& reg, uint32_t mask, uint32_t wanted) {
  for (unsigned i = 0; i < 100000U; ++i) {
    if ((reg & mask) == wanted) return;
  }
  NVIC_SystemReset();
}
}  // namespace

void init() {
  auto& ctl = detail::reg32<detail::rcu_base>();
  auto& cfg0 = detail::reg32<detail::rcu_base>(0x04U);
  auto& cfg2 = detail::reg32<detail::rcu_base>(0x30U);
  ctl = ctl | 1U;  // IRC8MEN
  wait_clock(ctl, 1U << 1, 1U << 1);
  cfg0 = cfg0 & ~3U;  // SCS: select IRC8M before removing any bus dividers.
  wait_clock(cfg0, 3U << 2, 0U);
  cfg0 = cfg0 & ~(0x3FFU << 4);  // AHBPSC, APB1PSC, APB2PSC
  cfg2 = cfg2 & ~3U;             // USART0SEL: APB2
  SystemCoreClock = sysclk_hz();
}

}  // namespace mucore::gd32e230::clock

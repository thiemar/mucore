// STM32G4 time base and platform services. TIM2 runs freely at 1 MHz (32 bits;
// the only such timer on every STM32G4), so time_us() keeps counting while a
// flash erase stalls the core. TIM7's 1 kHz update interrupt is the scheduler
// tick.
#include "mucore/hal/platform.hpp"

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32_common/wide_clock.hpp"
#include "mucore/chip/stm32g4/chip.hpp"
#include "mucore/core/scheduler.hpp"

uint32_t SystemCoreClock = 16000000;

namespace mucore::stm32g4::tick {

namespace {

stm32_common::WideClock us_clock;

void tim7_isr() {
  TIM7->SR = ~TIM_SR_UIF;
  us_clock.track(TIM2->CNT);
  sched::scheduler().on_tick();
}

}  // namespace

void start_us_clock() {
  RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
  (void)RCC->APB1ENR1;
  TIM2->CR1 = 0;
  TIM2->PSC = clock::pclk1_hz() / 1000000U - 1U;
  TIM2->ARR = 0xFFFFFFFFU;
  TIM2->EGR = TIM_EGR_UG;  // load PSC and restart from zero
  TIM2->CR1 = TIM_CR1_CEN;
}

void start(uint8_t irq_priority) {
  RCC->APB1ENR1 |= RCC_APB1ENR1_TIM7EN;
  (void)RCC->APB1ENR1;
  // APB1 prescaler = 1 so TIM7 clock = PCLK1 = HCLK (170 MHz).
  TIM7->PSC = static_cast<uint16_t>(clock::pclk1_hz() / 1000000U - 1U);
  TIM7->ARR = 999;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  TIM7->DIER = TIM_DIER_UIE;
  // TIM7's line on every STM32G4; parts with DAC2/DAC4 share it with them.
  irq::attach(TIM7_DAC_IRQn, tim7_isr, irq_priority);
  TIM7->CR1 = TIM_CR1_CEN;
}

}  // namespace mucore::stm32g4::tick

namespace mucore::platform {

namespace {

uint32_t read_csr_once() {
  static uint32_t csr = 0;
  static bool read = false;
  if (!read) {
    csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    read = true;
  }
  return csr;
}

}  // namespace

uint64_t time_us() {
  return mucore::stm32g4::tick::us_clock.now([] { return TIM2->CNT; });
}

void delay_us(uint32_t us) {
  const uint32_t start = DWT->CYCCNT;
  const uint32_t cycles = us * (SystemCoreClock / 1000000U);
  while (DWT->CYCCNT - start < cycles) {
  }
}

size_t unique_id(uint8_t* out, size_t max) {
  const auto* uid = reinterpret_cast<const volatile uint8_t*>(UID_BASE);
  size_t n = 0;
  for (; n < 12 && n < max; n++) out[n] = uid[n];
  return n;
}

[[noreturn]] void reset() {
  __DSB();
  NVIC_SystemReset();
}

const char* reset_cause() {
  const uint32_t csr = read_csr_once();
  if (csr & RCC_CSR_BORRSTF) return "brown-out/power-on";
  if (csr & RCC_CSR_IWDGRSTF) return "independent watchdog";
  if (csr & RCC_CSR_WWDGRSTF) return "window watchdog";
  if (csr & RCC_CSR_LPWRRSTF) return "low-power";
  if (csr & RCC_CSR_SFTRSTF) return "software";
  if (csr & RCC_CSR_PINRSTF) return "reset pin";
  if (csr & RCC_CSR_OBLRSTF) return "option-byte";
  return "none recorded";
}

bool reset_was_abnormal() {
  const uint32_t csr = read_csr_once();
  if (fault::last() != nullptr) return true;
  if (csr & RCC_CSR_BORRSTF) return false;
  return (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF |
                 RCC_CSR_SFTRSTF)) != 0U;
}

void watchdog_start(uint32_t timeout_ms) {
  // Freeze IWDG when a debugger halts the core.
  DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
  // LSI ~32 kHz, prescaler /64 -> ~500 Hz tick (2 ms/count, up to 8.19 s).
  uint32_t reload = (timeout_ms + 1U) / 2U;
  if (reload == 0U) reload = 1U;
  if (reload > 4095U) reload = 4095U;
  // Start IWDG first: PR and RLR only take effect once LSI is running.
  IWDG->KR = 0xCCCCU;
  IWDG->KR = 0x5555U;
  IWDG->PR = 4U;  // /64
  IWDG->RLR = reload;
  uint32_t wait = 100000U;
  while (IWDG->SR != 0U && wait-- > 0U) {
  }
  IWDG->KR = 0xAAAAU;
}

void watchdog_kick() { IWDG->KR = 0xAAAAU; }

}  // namespace mucore::platform

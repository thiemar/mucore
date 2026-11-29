// Time base and platform services for STM32H7. TIM7 counts microseconds and
// overflows every millisecond: its update interrupt is the scheduler tick.
#include "mucore/hal/platform.hpp"

#include <atomic>

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32h7/chip.hpp"
#include "mucore/core/scheduler.hpp"

uint32_t SystemCoreClock = 64000000;
uint32_t SystemD2Clock = 64000000;

namespace mucore::stm32h7::tick {

namespace {

std::atomic<uint32_t> ms_lo{0};
std::atomic<uint32_t> ms_hi{0};

__attribute__((section(".itcm_text"))) void tim7_isr() {
  TIM7->SR = ~TIM_SR_UIF;
  const uint32_t lo = ms_lo.load(std::memory_order_relaxed) + 1;
  if (lo == 0)
    ms_hi.store(ms_hi.load(std::memory_order_relaxed) + 1,
                std::memory_order_relaxed);
  ms_lo.store(lo, std::memory_order_release);
  sched::scheduler().on_tick();
}

}  // namespace

void start(uint8_t irq_priority) {
  RCC->APB1LENR |= RCC_APB1LENR_TIM7EN;
  (void)RCC->APB1LENR;
  // Timer clock: twice the APB clock (APB prescaler 2, TIMPRE 0) = AHB clock.
  TIM7->PSC = clock::hclk_hz() / 1000000U - 1U;
  TIM7->ARR = 999;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  TIM7->DIER = TIM_DIER_UIE;
  irq::attach(TIM7_IRQn, tim7_isr, irq_priority);
  TIM7->CR1 = TIM_CR1_CEN;
}

}  // namespace mucore::stm32h7::tick

namespace mucore::platform {

namespace {

uint32_t read_rsr_once() {
  static uint32_t rsr = 0;
  static bool read = false;
  if (!read) {
    rsr = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    read = true;
  }
  return rsr;
}

}  // namespace

uint64_t time_us() {
  if ((RCC->APB1LENR & RCC_APB1LENR_TIM7EN) == 0U) return 0;
  using namespace mucore::stm32h7::tick;
  for (;;) {
    const uint32_t lo1 = ms_lo.load(std::memory_order_acquire);
    const uint32_t hi = ms_hi.load(std::memory_order_relaxed);
    const uint32_t cnt = TIM7->CNT;
    const bool wrapped = (TIM7->SR & TIM_SR_UIF) != 0;
    const uint32_t lo2 = ms_lo.load(std::memory_order_acquire);
    if (lo1 != lo2) continue;
    uint64_t ms = (static_cast<uint64_t>(hi) << 32) | lo1;
    if (wrapped && cnt < 500) ms++;
    return ms * 1000U + cnt;
  }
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
  const uint32_t rsr = read_rsr_once();
  if (rsr & RCC_RSR_PORRSTF) return "power-on";
  if (rsr & RCC_RSR_BORRSTF) return "brown-out";
  if (rsr & RCC_RSR_IWDG1RSTF) return "independent watchdog";
  if (rsr & RCC_RSR_WWDG1RSTF) return "window watchdog";
  if (rsr & RCC_RSR_LPWRRSTF) return "low-power";
  if (rsr & RCC_RSR_SFTRSTF) return "software";
  if (rsr & RCC_RSR_PINRSTF) return "reset pin";
  return "none recorded";
}

bool reset_was_abnormal() {
  const uint32_t rsr = read_rsr_once();
  if (fault::last() != nullptr) return true;
  if (rsr & (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF)) return false;
  return (rsr & (RCC_RSR_IWDG1RSTF | RCC_RSR_WWDG1RSTF | RCC_RSR_LPWRRSTF |
                 RCC_RSR_SFTRSTF)) != 0U;
}

void watchdog_start(uint32_t) {}
void watchdog_kick() {}

}  // namespace mucore::platform

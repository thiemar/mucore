// Time base, watchdog and platform services for STM32F4. TIM7 counts
// microseconds and overflows every millisecond: its update interrupt is the
// scheduler tick.
#include "mucore/hal/platform.hpp"

#include <atomic>

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32f4/chip.hpp"
#include "mucore/core/scheduler.hpp"

uint32_t SystemCoreClock = 16000000;

namespace mucore::stm32f4::tick {

namespace {

std::atomic<uint32_t> ms_lo{0};
std::atomic<uint32_t> ms_hi{0};

void tim7_isr() {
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
  RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
  (void)RCC->APB1ENR;
  TIM7->PSC = clock::apb1_timer_hz() / 1000000U - 1U;
  TIM7->ARR = 999U;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  TIM7->DIER = TIM_DIER_UIE;
  irq::attach(TIM7_IRQn, tim7_isr, irq_priority);
  TIM7->CR1 = TIM_CR1_CEN;
}

}  // namespace mucore::stm32f4::tick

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
  if ((RCC->APB1ENR & RCC_APB1ENR_TIM7EN) == 0U) return 0;
  using namespace mucore::stm32f4::tick;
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

const char* reset_cause() {
  const uint32_t csr = read_csr_once();
  if (csr & RCC_CSR_PORRSTF) return "power-on";
  if (csr & RCC_CSR_BORRSTF) return "brown-out";
  if (csr & RCC_CSR_IWDGRSTF) return "independent watchdog";
  if (csr & RCC_CSR_WWDGRSTF) return "window watchdog";
  if (csr & RCC_CSR_LPWRRSTF) return "low-power";
  if (csr & RCC_CSR_SFTRSTF) return "software";
  if (csr & RCC_CSR_PINRSTF) return "reset pin";
  return "none recorded";
}

bool reset_was_abnormal() {
  const uint32_t csr = read_csr_once();
  if (fault::last() != nullptr) return true;
  if (csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) return false;
  return (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF |
                 RCC_CSR_SFTRSTF)) != 0U;
}

[[noreturn]] void reset() {
  __DSB();
  NVIC_SystemReset();
}

void watchdog_start(uint32_t timeout_ms) {
  // Freeze IWDG when a debugger halts the core.
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  // LSI ~32 kHz, prescaler /64 -> ~500 Hz tick (2 ms/count, up to 8.19 s).
  uint32_t reload = (timeout_ms + 1U) / 2U;
  if (reload == 0U) reload = 1U;
  if (reload > 4095U) reload = 4095U;
  // Start IWDG first so LSI is running before syncing PR/RLR.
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

// Time base and platform services for STM32H7. TIM5 runs freely at 1 MHz (32
// bits), so time_us() keeps counting while the core is stalled. TIM7's 1 kHz
// update interrupt is the scheduler tick.
#include "mucore/hal/platform.hpp"

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32_common/wide_clock.hpp"
#include "mucore/chip/stm32h7/chip.hpp"
#include "mucore/core/scheduler.hpp"

uint32_t SystemCoreClock = 64000000;
uint32_t SystemD2Clock = 64000000;

namespace mucore::stm32h7::tick {

namespace {

stm32_common::WideClock us_clock;

__attribute__((section(".itcm_text"))) void tim7_isr() {
  TIM7->SR = ~TIM_SR_UIF;
  us_clock.track(TIM5->CNT);
  sched::scheduler().on_tick();
}

}  // namespace

// The kernel clock of every APB1 timer: twice the APB clock (APB prescaler 2,
// TIMPRE 0), which is the AHB clock.
void start_us_clock() {
  RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
  (void)RCC->APB1LENR;
  TIM5->CR1 = 0;
  TIM5->PSC = clock::hclk_hz() / 1000000U - 1U;
  TIM5->ARR = 0xFFFFFFFFU;
  TIM5->EGR = TIM_EGR_UG;  // load PSC and restart from zero
  TIM5->CR1 = TIM_CR1_CEN;
}

void start(uint8_t irq_priority) {
  RCC->APB1LENR |= RCC_APB1LENR_TIM7EN;
  (void)RCC->APB1LENR;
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
  return mucore::stm32h7::tick::us_clock.now([] { return TIM5->CNT; });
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

void watchdog_start(uint32_t timeout_ms) {
  // If the bootloader or IWDG1_SW=0 option byte already started IWDG1,
  // refresh immediately before reconfiguring so an inherited short timeout
  // cannot fire while waiting for register sync.
  IWDG1->KR = 0xAAAAU;

  // Freeze IWDG1 when a debugger halts the Cortex-M7 core.
  DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;

  // LSI ~32 kHz, prescaler /64 -> ~500 Hz tick (2 ms/count, up to 8.19 s).
  uint32_t reload = (timeout_ms + 1U) / 2U;
  if (reload == 0U) reload = 1U;
  if (reload > 4095U) reload = 4095U;

  // Start IWDG1 first so LSI is running before syncing PR/RLR (benign if
  // already running from bootloader / hardware option bytes).
  IWDG1->KR = 0xCCCCU;

  auto wait_sync = []() {
    constexpr uint32_t kSyncFlags = IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU;
    for (uint32_t wait = 0U; wait < 2000000U && (IWDG1->SR & kSyncFlags) != 0U;
         wait++) {
    }
  };
  wait_sync();

  IWDG1->KR = 0x5555U;
  IWDG1->PR = 4U;  // /64
  IWDG1->RLR = reload;
  wait_sync();

  // If an inherited bootloader configuration narrowed the window register,
  // re-open it so arbitrary-interval kicks cannot trigger a window reset.
  if (IWDG1->WINR != 0x0FFFU) {
    IWDG1->KR = 0x5555U;
    IWDG1->WINR = 0x0FFFU;
    wait_sync();
  }

  IWDG1->KR = 0xAAAAU;
}

void watchdog_kick() { IWDG1->KR = 0xAAAAU; }

}  // namespace mucore::platform

// STM32G4 clock tree: VOS1 Boost + HSE PLL up to 170 MHz, HSI48 + CRS for USB
// FS.
#include "mucore/chip/stm32_common/pll.hpp"
#include "mucore/chip/stm32g4/chip.hpp"

extern uint32_t SystemCoreClock;

namespace mucore::stm32g4::clock {

namespace {

uint32_t g_sysclk = 16000000;
uint32_t g_hclk = 16000000;
uint32_t g_pclk1 = 16000000;
uint32_t g_pclk2 = 16000000;
bool g_hse_fallback = false;
constexpr uint32_t hsi_hz = 16000000U;

bool wait(volatile uint32_t& reg, uint32_t mask, uint32_t value,
          uint32_t limit = 10000000U) {
  while ((reg & mask) != value) {
    if (limit-- == 0U) return false;
  }
  return true;
}

// Reached only when an on-chip block (regulator, PLL, flash interface) does not
// respond. Without a debugger, bkpt escalates to a HardFault: it is recorded
// and the MCU resets.
[[noreturn]] void fail() {
  for (;;) __asm volatile("bkpt #0");
}

}  // namespace

void init(const ClockConfig& c) {
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
  (void)RCC->APB1ENR1;

  // Disable UCPD dead-battery pull-down resistors (affects PB6/PA9 on
  // STM32G431), on the parts that have UCPD.
#if defined(PWR_CR3_UCPD_DBDIS)
  PWR->CR3 |= PWR_CR3_UCPD_DBDIS;
#endif

  // Voltage scaling Range 1 (and Range 1 Boost when SYSCLK > 150 MHz).
  PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS) | PWR_CR1_VOS_0;
  if (c.boost_mode) {
    PWR->CR5 &= ~PWR_CR5_R1MODE;
  } else {
    PWR->CR5 |= PWR_CR5_R1MODE;
  }
  if (!wait(PWR->SR2, PWR_SR2_VOSF, 0)) fail();

  // External crystal / oscillator, or HSI16 if it does not start.
  bool hse_ok = false;
  if (c.hse_hz != 0U) {
    if (c.hse_bypass) RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    hse_ok = wait(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 200000U);
    if (!hse_ok) RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);
  }
  g_hse_fallback = c.hse_hz != 0U && !hse_ok;
  if (!hse_ok) {
    RCC->CR |= RCC_CR_HSION;
    if (!wait(RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY)) fail();
  }

  // Main PLL. PLLM is scaled for HSI so that every clock stays the same, or
  // lower where the ratio is not exact.
  const uint32_t src_hz = hse_ok ? c.hse_hz : hsi_hz;
  const uint32_t m =
      hse_ok ? c.pll_m
             : stm32_common::fallback_pll_m(hsi_hz, c.hse_hz, c.pll_m);
  const uint32_t pllm = (m - 1U) << RCC_PLLCFGR_PLLM_Pos;
  const uint32_t plln = static_cast<uint32_t>(c.pll_n) << RCC_PLLCFGR_PLLN_Pos;
  const uint32_t pllr = static_cast<uint32_t>((c.pll_r / 2U) - 1U)
                        << RCC_PLLCFGR_PLLR_Pos;
  const uint32_t pllq = static_cast<uint32_t>((c.pll_q / 2U) - 1U)
                        << RCC_PLLCFGR_PLLQ_Pos;
  RCC->PLLCFGR = (hse_ok ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI) |
                 pllm | plln | pllr | RCC_PLLCFGR_PLLREN | pllq |
                 RCC_PLLCFGR_PLLQEN;
  RCC->CR |= RCC_CR_PLLON;
  if (!wait(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) fail();

  // Flash wait states and caches before increasing SYSCLK.
  const uint32_t lat = static_cast<uint32_t>(c.flash_latency)
                       << FLASH_ACR_LATENCY_Pos;
  FLASH->ACR = lat | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
  if (!wait(FLASH->ACR, FLASH_ACR_LATENCY, lat)) fail();

  // RM0440 §6.1.5: when transitioning to Range 1 boost (> 150 MHz), step
  // through AHB /2 for at least 1 us before selecting AHB /1.
  RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) |
              (c.boost_mode ? RCC_CFGR_HPRE_DIV2 : RCC_CFGR_HPRE_DIV1);
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
  if (!wait(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL)) fail();

  if (c.boost_mode) {
    for (volatile int i = 0; i < 200; i++) __NOP();
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV1;
  }

  const uint32_t vco = (src_hz / m) * c.pll_n;
  g_sysclk = vco / c.pll_r;
  g_hclk = g_sysclk;
  g_pclk1 = g_hclk;
  g_pclk2 = g_hclk;
  SystemCoreClock = g_sysclk;
  tick::start_us_clock();
}

bool usb_clock() {
  RCC->CRRCR |= RCC_CRRCR_HSI48ON;
  if (!wait(RCC->CRRCR, RCC_CRRCR_HSI48RDY, RCC_CRRCR_HSI48RDY)) return false;
  // CLK48SEL = 00 selects HSI48.
  RCC->CCIPR &= ~RCC_CCIPR_CLK48SEL;
  RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN;
  (void)RCC->APB1ENR1;
  // Trim HSI48 automatically from USB SOF packets (SYNCSRC = 10).
  CRS->CFGR = (CRS->CFGR & ~CRS_CFGR_SYNCSRC) | CRS_CFGR_SYNCSRC_1;
  CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
  return true;
}

uint32_t sysclk_hz() { return g_sysclk; }
uint32_t hclk_hz() { return g_hclk; }
uint32_t pclk1_hz() { return g_pclk1; }
uint32_t pclk2_hz() { return g_pclk2; }
bool hse_fallback() { return g_hse_fallback; }

}  // namespace mucore::stm32g4::clock

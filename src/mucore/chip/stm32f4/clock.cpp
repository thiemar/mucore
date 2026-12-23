#include "mucore/chip/stm32_common/pll.hpp"
#include "mucore/chip/stm32f4/chip.hpp"

extern uint32_t SystemCoreClock;

namespace mucore::stm32f4::clock {

namespace {

uint32_t cpu_freq = 16000000;
uint32_t pclk1_freq = 16000000;
uint32_t pclk2_freq = 16000000;
uint32_t apb1_tim_freq = 16000000;
bool used_hse_fallback = false;

uint32_t apb_bits(uint8_t div) {
  switch (div) {
    case 1:
      return 0U;
    case 2:
      return 4U;
    case 4:
      return 5U;
    case 8:
      return 6U;
    case 16:
      return 7U;
    default:
      return 5U;
  }
}

bool wait_flag(volatile uint32_t& reg, uint32_t mask, uint32_t expect,
               uint32_t limit = 500000U) {
  while ((reg & mask) != expect) {
    if (limit-- == 0U) return false;
  }
  return true;
}

}  // namespace

void init(const ClockConfig& cfg) {
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  (void)RCC->APB1ENR;

  // Scale 1 (required for 168-180 MHz operation): all VOS bits set, whether
  // the part has one (F405/F407) or two.
  PWR->CR |= PWR_CR_VOS_Msk;
  (void)PWR->CR;

  // Ensure HSI is on and selected while reconfiguring HSE and PLL.
  RCC->CR |= RCC_CR_HSION;
  (void)wait_flag(RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY);
  RCC->CFGR &= ~RCC_CFGR_SW_Msk;
  (void)wait_flag(RCC->CFGR, RCC_CFGR_SWS_Msk, 0U);
  RCC->CR &= ~RCC_CR_PLLON;
  (void)wait_flag(RCC->CR, RCC_CR_PLLRDY, 0U);

  // Start HSE (bypass mode for active external oscillator).
  bool hse_ok = false;
  if (cfg.hse_hz != 0U) {
    RCC->CR &= ~RCC_CR_HSEON;
    (void)wait_flag(RCC->CR, RCC_CR_HSERDY, 0U);
    if (cfg.hse_bypass)
      RCC->CR |= RCC_CR_HSEBYP;
    else
      RCC->CR &= ~RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    hse_ok = wait_flag(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 200000U);
    if (!hse_ok) {
      RCC->CR &= ~RCC_CR_HSEON;
      (void)wait_flag(RCC->CR, RCC_CR_HSERDY, 0U);
      RCC->CR &= ~RCC_CR_HSEBYP;
    }
  }
  used_hse_fallback = (cfg.hse_hz != 0U) && !hse_ok;

  const uint32_t src_hz = hse_ok ? cfg.hse_hz : 16000000U;
  // Scale PLLM on HSI fallback so that the VCO input frequency stays the same,
  // or lower where the ratio is not exact.
  const uint32_t pll_m =
      hse_ok ? cfg.pll_m
             : stm32_common::fallback_pll_m(src_hz, cfg.hse_hz, cfg.pll_m);
  const uint32_t pll_p_bits = (cfg.pll_p / 2U) - 1U;

  RCC->PLLCFGR = (pll_m << RCC_PLLCFGR_PLLM_Pos) |
                 (cfg.pll_n << RCC_PLLCFGR_PLLN_Pos) |
                 (pll_p_bits << RCC_PLLCFGR_PLLP_Pos) |
                 (cfg.pll_q << RCC_PLLCFGR_PLLQ_Pos) |
#if defined(RCC_PLLCFGR_PLLR_Pos)
                 (cfg.pll_r << RCC_PLLCFGR_PLLR_Pos) |
#endif
                 (hse_ok ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI);

  RCC->CR |= RCC_CR_PLLON;
  (void)wait_flag(RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

#if defined(PWR_CR_ODEN)
  if (cfg.overdrive) {
    PWR->CR |= PWR_CR_ODEN;
    (void)wait_flag(PWR->CSR, PWR_CSR_ODRDY, PWR_CSR_ODRDY);
    PWR->CR |= PWR_CR_ODSWEN;
    (void)wait_flag(PWR->CSR, PWR_CSR_ODSWRDY, PWR_CSR_ODSWRDY);
  }
#endif

  FLASH->ACR =
      (static_cast<uint32_t>(cfg.flash_latency) & FLASH_ACR_LATENCY_Msk) |
      FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
  (void)FLASH->ACR;

  RCC->CFGR = (apb_bits(cfg.apb1_div) << RCC_CFGR_PPRE1_Pos) |
              (apb_bits(cfg.apb2_div) << RCC_CFGR_PPRE2_Pos);
  RCC->CFGR |= RCC_CFGR_SW_PLL;
  (void)wait_flag(RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_PLL);

  cpu_freq = (src_hz / pll_m) * cfg.pll_n / cfg.pll_p;
  pclk1_freq = cpu_freq / cfg.apb1_div;
  pclk2_freq = cpu_freq / cfg.apb2_div;
  apb1_tim_freq = (cfg.apb1_div == 1U) ? pclk1_freq : (pclk1_freq * 2U);
  SystemCoreClock = cpu_freq;
  tick::start_us_clock();
}

uint32_t cpu_hz() { return cpu_freq; }
uint32_t hclk_hz() { return cpu_freq; }
uint32_t pclk1_hz() { return pclk1_freq; }
uint32_t pclk2_hz() { return pclk2_freq; }
uint32_t apb1_timer_hz() { return apb1_tim_freq; }
bool hse_fallback() { return used_hse_fallback; }

}  // namespace mucore::stm32f4::clock

#include "mucore/chip/stm32h7/chip.hpp"

extern uint32_t SystemCoreClock;
extern uint32_t SystemD2Clock;

namespace mucore::stm32h7::clock {

namespace {

uint32_t g_cpu = 64000000;
uint32_t g_hclk = 64000000;
uint32_t g_pclk = 64000000;
uint32_t g_pll1_q = 0;
uint32_t g_hse = 0;

bool wait(volatile uint32_t& reg, uint32_t mask, uint32_t value,
          uint32_t limit = 10000000U) {
  while ((reg & mask) != value) {
    if (limit-- == 0) return false;
  }
  return true;
}

[[noreturn]] void fail() {
  for (;;) __asm volatile("bkpt #0");
}

}  // namespace

void init(const ClockConfig& c) {
  PWR->CR3 = c.supply == Supply::ldo ? PWR_CR3_LDOEN :
#if defined(PWR_CR3_SMPSEN)
                                     PWR_CR3_SMPSEN;
#else
                                     PWR_CR3_LDOEN;
#endif
  if (!wait(PWR->CSR1, PWR_CSR1_ACTVOSRDY, PWR_CSR1_ACTVOSRDY)) {
    fail();
  }

  // VOS0: H74x/H75x step via VOS1 + SYSCFG overdrive; H72x/H73x select it.
#if defined(SYSCFG_PWRCR_ODEN)
  PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS) | PWR_D3CR_VOS;  // VOS1
  if (!wait(PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY)) {
    fail();
  }
  RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
  (void)RCC->APB4ENR;
  SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN;
#else
  PWR->D3CR = PWR->D3CR & ~PWR_D3CR_VOS;  // VOS0
#endif
  if (!wait(PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY)) {
    fail();
  }

  if (c.hse_bypass) RCC->CR |= RCC_CR_HSEBYP;
  RCC->CR |= RCC_CR_HSEON;
  if (!wait(RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) fail();
  g_hse = c.hse_hz;

  const uint32_t ref = c.hse_hz / c.pll_m;
  const uint32_t range = ref < 2000000U   ? 0U
                         : ref < 4000000U ? 1U
                         : ref < 8000000U ? 2U
                                          : 3U;
  RCC->PLLCKSELR =
      (RCC->PLLCKSELR & ~(RCC_PLLCKSELR_PLLSRC | RCC_PLLCKSELR_DIVM1)) |
      RCC_PLLCKSELR_PLLSRC_HSE | (c.pll_m << RCC_PLLCKSELR_DIVM1_Pos);
  RCC->PLLCFGR =
      (RCC->PLLCFGR & ~(RCC_PLLCFGR_PLL1RGE | RCC_PLLCFGR_PLL1VCOSEL |
                        RCC_PLLCFGR_PLL1FRACEN)) |
      (range << RCC_PLLCFGR_PLL1RGE_Pos) | RCC_PLLCFGR_DIVP1EN |
      RCC_PLLCFGR_DIVQ1EN | RCC_PLLCFGR_DIVR1EN;
  RCC->PLL1DIVR = ((c.pll_n - 1U) << RCC_PLL1DIVR_N1_Pos) |
                  ((c.pll_p - 1U) << RCC_PLL1DIVR_P1_Pos) |
                  ((c.pll_q - 1U) << RCC_PLL1DIVR_Q1_Pos) |
                  ((c.pll_r - 1U) << RCC_PLL1DIVR_R1_Pos);
  RCC->CR |= RCC_CR_PLL1ON;
  if (!wait(RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY)) fail();

  FLASH->ACR = (c.flash_latency << FLASH_ACR_LATENCY_Pos) |
               (c.flash_wrhighfreq << FLASH_ACR_WRHIGHFREQ_Pos);
  if ((FLASH->ACR & FLASH_ACR_LATENCY) !=
      (c.flash_latency << FLASH_ACR_LATENCY_Pos))
    fail();

  RCC->D1CFGR = RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
  RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
  RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
  if (!wait(RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1)) fail();

  const uint32_t vco = ref * c.pll_n;
  g_cpu = vco / c.pll_p;
  g_hclk = g_cpu / 2U;
  g_pclk = g_hclk / 2U;
  g_pll1_q = vco / c.pll_q;
  SystemCoreClock = g_cpu;
  SystemD2Clock = g_hclk;
}

bool usb_clock() {
  PWR->CR3 |= PWR_CR3_USB33DEN;
  if (!wait(PWR->CR3, PWR_CR3_USB33RDY, PWR_CR3_USB33RDY, 1000000U))
    return false;
  RCC->CR |= RCC_CR_HSI48ON;
  if (!wait(RCC->CR, RCC_CR_HSI48RDY, RCC_CR_HSI48RDY)) return false;
  RCC->D2CCIP2R =
      (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | RCC_D2CCIP2R_USBSEL;  // 3: HSI48
  RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
  (void)RCC->APB1HENR;
#if defined(USB2_OTG_FS)
  constexpr uint32_t sync_usb = 3U;
#else
  constexpr uint32_t sync_usb = 2U;
#endif
  CRS->CFGR =
      (CRS->CFGR & ~CRS_CFGR_SYNCSRC) | (sync_usb << CRS_CFGR_SYNCSRC_Pos);
  CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
  return true;
}

uint32_t cpu_hz() { return g_cpu; }
uint32_t hclk_hz() { return g_hclk; }
uint32_t pclk_hz() { return g_pclk; }
uint32_t pll1_q_hz() { return g_pll1_q; }
uint32_t hse_hz() { return g_hse; }

}  // namespace mucore::stm32h7::clock

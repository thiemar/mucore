// STM32H7 OTG core setup for TinyUSB (dcd_dwc2).
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32h7/chip.hpp"
#include "tusb.h"

namespace mucore::stm32h7::usb {

namespace {

uint8_t g_rhport = 0;

void otg_isr() { tusb_int_handler(g_rhport, true); }

}  // namespace

uint8_t init(uint8_t otg, Pin dm, Pin dp, uint8_t irq_priority) {
  (void)clock::usb_clock();
  gpio::alternate(dm, gpio::Pull::none, gpio::Speed::very_high);
  gpio::alternate(dp, gpio::Pull::none, gpio::Speed::very_high);
  int irqn = 0;
#if defined(USB2_OTG_FS)
  if (otg == 2) {
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;
    irqn = OTG_FS_IRQn;
    g_rhport = 0;
  } else {
    RCC->AHB1ENR |= RCC_AHB1ENR_USB1OTGHSEN;
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB1OTGHSULPILPEN;
    irqn = OTG_HS_IRQn;
    g_rhport = 1;
  }
#else
  (void)otg;
  RCC->AHB1ENR |= RCC_AHB1ENR_USB1OTGHSEN;
  RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB1OTGHSULPILPEN;
  irqn = OTG_HS_IRQn;
  g_rhport = 0;
#endif
  __DSB();
  irq::set_handler(irqn, otg_isr);
  NVIC_SetPriority(static_cast<IRQn_Type>(irqn), irq_priority);
  return g_rhport;
}

}  // namespace mucore::stm32h7::usb

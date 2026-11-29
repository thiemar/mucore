// STM32G4 USB FS device controller setup for TinyUSB (dcd_stm32_fsdev).
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/chip.hpp"
#include "mucore/hal/platform.hpp"
#include "tusb.h"

namespace mucore::stm32g4::usb {

namespace {

void (*g_on_event)() = nullptr;

void usb_isr() {
  // RM0440 §45.6.1: ensure the USB macrocell leaves low-power suspend if Bus
  // Reset arrives while suspended (TinyUSB's dcd_int_handler returns early on
  // ISTR_RESET before checking WKUP).
  if (USB->ISTR & USB_ISTR_RESET) {
    USB->CNTR &= ~USB_CNTR_LPMODE;
    USB->CNTR &= ~USB_CNTR_FSUSP;
  }
  tusb_int_handler(0, true);
  if (g_on_event && tud_task_event_ready()) {
    g_on_event();
  }
}

}  // namespace

uint8_t init(void (*on_event)(), uint8_t irq_priority) {
  g_on_event = on_event;
  (void)clock::usb_clock();
  // PA11/PA12 are dedicated USB pads when USB is enabled; leave analog to
  // prevent input leakage.
  gpio::analog({GPIOA, 11, 0});
  gpio::analog({GPIOA, 12, 0});

  RCC->APB1ENR1 |= RCC_APB1ENR1_USBEN;
  RCC->APB1RSTR1 |= RCC_APB1RSTR1_USBRST;
  RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_USBRST;
  (void)RCC->APB1ENR1;
  __DSB();
  // Leave D+ detached >100 ms (USB 2.0 T_ATTDB) so the host always sees a crisp
  // disconnect when rebooting out of µBL before TinyUSB attaches.
  platform::delay_ms(150);

  irq::set_handler(USB_HP_IRQn, usb_isr);
  irq::set_handler(USB_LP_IRQn, usb_isr);
  NVIC_SetPriority(USB_HP_IRQn, irq_priority);
  NVIC_SetPriority(USB_LP_IRQn, irq_priority);
  return 0;
}

}  // namespace mucore::stm32g4::usb

// STM32F3 bxCAN glue wrapping the shared stm32_common::BxCanCore driver.
#include "mucore/chip/stm32f3/peripherals.hpp"

namespace mucore::stm32f3 {

namespace {

BxCan* g_can = nullptr;

void can_rx0_isr() {
  if (g_can) g_can->on_rx_irq(0);
}
void can_rx1_isr() {
  if (g_can) g_can->on_rx_irq(1);
}
void can_tx_isr() {
  if (g_can) g_can->on_tx_irq();
}
void can_sce_isr() {
  if (g_can) g_can->on_sce_irq();
}

void enable_clock_and_reset() {
  RCC->APB1ENR |= RCC_APB1ENR_CANEN;
  (void)RCC->APB1ENR;
  RCC->APB1RSTR |= RCC_APB1RSTR_CANRST;
  RCC->APB1RSTR &= ~RCC_APB1RSTR_CANRST;
}

stm32_common::BxCanHw f3_can_hw() {
  return stm32_common::BxCanHw{
      CAN,
      enable_clock_and_reset,
      clock::pclk1_hz,
      can_rx0_isr,
      can_rx1_isr,
      can_tx_isr,
      can_sce_isr,
      USB_LP_CAN_RX0_IRQn,
      CAN_RX1_IRQn,
      USB_HP_CAN_TX_IRQn,
      CAN_SCE_IRQn,
      BxCan::max_filter_banks,
  };
}

}  // namespace

BxCan::BxCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high,
             uint8_t irq_priority, bool tx_open_drain)
    : stm32_common::BxCanCore<32>(f3_can_hw(), irq_priority),
      rx_pin_(rx),
      tx_pin_(tx),
      silent_pin_(silent_pin),
      silent_active_high_(silent_active_high),
      tx_open_drain_(tx_open_drain) {}

bool BxCan::open(uint32_t bitrate, hal::CanMode mode) {
  g_can = this;
  if (silent_pin_.valid()) {
    gpio::output(silent_pin_, silent_active_high_, false, gpio::Pull::none,
                 gpio::Speed::low);
  }
  gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);
  gpio::alternate(tx_pin_, gpio::Pull::none, gpio::Speed::high, tx_open_drain_);

  if (!stm32_common::BxCanCore<32>::open(bitrate, mode)) {
    return false;
  }
  if (mode != hal::CanMode::listen_only && silent_pin_.valid()) {
    gpio::write(silent_pin_, !silent_active_high_);
  }
  return true;
}

void BxCan::close() {
  stm32_common::BxCanCore<32>::close();
  if (silent_pin_.valid()) {
    gpio::write(silent_pin_, silent_active_high_);
  }
}

}  // namespace mucore::stm32f3

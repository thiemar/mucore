// STM32F4 bxCAN1 glue wrapping the shared stm32_common::BxCanCore driver.
#include "mucore/chip/stm32f4/peripherals.hpp"

namespace mucore::stm32f4 {

namespace {

BxCan* g_can1 = nullptr;

void can1_rx0_isr() {
  if (g_can1) g_can1->on_rx_irq(0);
}
void can1_rx1_isr() {
  if (g_can1) g_can1->on_rx_irq(1);
}
void can1_tx_isr() {
  if (g_can1) g_can1->on_tx_irq();
}
void can1_sce_isr() {
  if (g_can1) g_can1->on_sce_irq();
}

void enable_clock_and_reset() {
  RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
  (void)RCC->APB1ENR;
  RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
  RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;
}

stm32_common::BxCanHw f4_can1_hw() {
  return stm32_common::BxCanHw{
      CAN1,         enable_clock_and_reset, clock::pclk1_hz,
      can1_rx0_isr, can1_rx1_isr,           can1_tx_isr,
      can1_sce_isr, CAN1_RX0_IRQn,          CAN1_RX1_IRQn,
      CAN1_TX_IRQn, CAN1_SCE_IRQn,          BxCan::max_filter_banks,
  };
}

}  // namespace

BxCan::BxCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high,
             uint8_t irq_priority)
    : stm32_common::BxCanCore<64>(f4_can1_hw(), irq_priority),
      rx_pin_(rx),
      tx_pin_(tx),
      silent_pin_(silent_pin),
      silent_active_high_(silent_active_high) {}

bool BxCan::open(uint32_t bitrate, hal::CanMode mode) {
  g_can1 = this;
  if (silent_pin_.valid()) {
    gpio::output(silent_pin_, silent_active_high_, gpio::Speed::low);
  }
  gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);
  gpio::alternate(tx_pin_, gpio::Pull::none, gpio::Speed::high);

  if (!stm32_common::BxCanCore<64>::open(bitrate, mode)) {
    return false;
  }
  if (mode != hal::CanMode::listen_only && silent_pin_.valid()) {
    gpio::write(silent_pin_, !silent_active_high_);
  }
  return true;
}

void BxCan::close() {
  stm32_common::BxCanCore<64>::close();
  if (silent_pin_.valid()) {
    gpio::write(silent_pin_, silent_active_high_);
  }
}

}  // namespace mucore::stm32f4

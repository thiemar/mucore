#include "mucore/chip/stm32h7/peripherals.hpp"

namespace mucore::stm32h7 {

namespace {

USART_TypeDef* const usarts[] = {nullptr, USART1, USART2, USART3, UART4,
                                 UART5,   USART6, UART7,  UART8};

}  // namespace

USART_TypeDef* DebugUart::regs() const { return usarts[instance_]; }

void DebugUart::init() {
  if (instance_ < 1 || instance_ > 8) return;
  switch (instance_) {
    case 1:
      RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
      break;
    case 6:
      RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
      break;
    case 2:
      RCC->APB1LENR |= RCC_APB1LENR_USART2EN;
      break;
    case 3:
      RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
      break;
    case 4:
      RCC->APB1LENR |= RCC_APB1LENR_UART4EN;
      break;
    case 5:
      RCC->APB1LENR |= RCC_APB1LENR_UART5EN;
      break;
    case 7:
      RCC->APB1LENR |= RCC_APB1LENR_UART7EN;
      break;
    case 8:
      RCC->APB1LENR |= RCC_APB1LENR_UART8EN;
      break;
    default:
      break;
  }
  __DSB();
  gpio::alternate(tx_, gpio::Pull::up, gpio::Speed::medium);
  USART_TypeDef* u = regs();
  u->CR1 = 0;
  u->BRR = (clock::pclk_hz() + baud_ / 2U) / baud_;
  u->CR1 = USART_CR1_TE | USART_CR1_UE;
  ok_ = true;
}

void DebugUart::write(const uint8_t* data, size_t n) {
  if (!ok_) return;
  USART_TypeDef* u = regs();
  for (size_t i = 0; i < n; i++) {
    for (uint32_t k = 0; (u->ISR & USART_ISR_TXE_TXFNF) == 0 && k < 100000U;
         k++) {
    }
    u->TDR = data[i];
  }
}

void DebugUart::write(const char* s) {
  size_t n = 0;
  while (s[n]) n++;
  write(reinterpret_cast<const uint8_t*>(s), n);
}

}  // namespace mucore::stm32h7

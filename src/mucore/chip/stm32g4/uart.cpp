// STM32G4 interrupt-driven UART driver supporting USART1, USART2, and LPUART1.
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"

namespace mucore::stm32g4 {

namespace {

Uart* g_usart1 = nullptr;
Uart* g_usart2 = nullptr;
Uart* g_lpuart1 = nullptr;

void usart1_isr() {
  if (g_usart1) g_usart1->on_irq();
}
void usart2_isr() {
  if (g_usart2) g_usart2->on_irq();
}
void lpuart1_isr() {
  if (g_lpuart1) g_lpuart1->on_irq();
}

}  // namespace

Uart::Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
           uint8_t irq_priority)
    : reg_(reg),
      tx_pin_(tx),
      rx_pin_(rx),
      baud_(baud),
      irq_priority_(irq_priority) {}

void Uart::init() {
  int irqn = USART1_IRQn;
  irq::Handler isr = usart1_isr;
  if (reg_ == USART1) {
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    g_usart1 = this;
    irqn = USART1_IRQn;
    isr = usart1_isr;
  } else if (reg_ == USART2) {
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    g_usart2 = this;
    irqn = USART2_IRQn;
    isr = usart2_isr;
  } else if (reg_ == LPUART1) {
    RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
    (void)RCC->APB1ENR2;
    g_lpuart1 = this;
    irqn = LPUART1_IRQn;
    isr = lpuart1_isr;
  }

  gpio::alternate(tx_pin_, gpio::Pull::up, gpio::Speed::high);
  gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);

  reg_->CR1 = 0;
  reg_->CR2 = 0;
  reg_->CR3 = 0;
  apply_baud(baud_);
  reg_->ICR =
      USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  reg_->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

  irq::attach(irqn, isr, irq_priority_);
}

void Uart::apply_baud(uint32_t baud) {
  if (baud == 0) return;
  if (is_lpuart()) {
    const uint64_t brr = (256ULL * clock::pclk1_hz() + baud / 2U) / baud;
    reg_->BRR = static_cast<uint32_t>(brr & 0xFFFFFU);
  } else {
    const uint32_t pclk =
        (reg_ == USART1) ? clock::pclk2_hz() : clock::pclk1_hz();
    reg_->BRR = (pclk + baud / 2U) / baud;
  }
}

bool Uart::set_baud(uint32_t baud) {
  if (baud < 1200U || baud > 4000000U) return false;
  baud_ = baud;
  reg_->CR1 &= ~USART_CR1_UE;
  apply_baud(baud);
  reg_->CR1 |= USART_CR1_UE;
  return true;
}

size_t Uart::write(const uint8_t* data, size_t n) {
  const size_t written = tx_.write(data, n);
  if (written > 0) reg_->CR1 |= USART_CR1_TXEIE;
  return written;
}

size_t Uart::read(uint8_t* data, size_t max) { return rx_.read(data, max); }

void Uart::on_irq() {
  const uint32_t isr = reg_->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    reg_->ICR =
        USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  }
  if (isr & USART_ISR_RXNE) {
    const auto b = static_cast<uint8_t>(reg_->RDR & 0xFFU);
    (void)rx_.push(b);
  }
  if ((reg_->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE)) {
    uint8_t b = 0;
    if (tx_.pop(b)) {
      reg_->TDR = b;
    } else {
      reg_->CR1 &= ~USART_CR1_TXEIE;
    }
  }
}

}  // namespace mucore::stm32g4

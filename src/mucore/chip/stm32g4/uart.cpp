// STM32G4 interrupt-driven UART driver supporting USART1, USART2, and LPUART1,
// and what the DMA driver in uart_dma.cpp shares with it.
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"
#include "mucore/chip/stm32g4/uart_divider.hpp"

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

UartBase::UartBase(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
                   uint8_t irq_priority)
    : reg_(reg),
      baud_(baud),
      irq_priority_(irq_priority),
      tx_pin_(tx),
      rx_pin_(rx) {}

int UartBase::open() {
  int irqn = LPUART1_IRQn;
  if (reg_ == USART1) {
    irqn = USART1_IRQn;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
  } else if (reg_ == USART2) {
    irqn = USART2_IRQn;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
  } else {
    RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
    (void)RCC->APB1ENR2;
  }

  gpio::alternate(tx_pin_, gpio::Pull::up, gpio::Speed::high);
  gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);

  reg_->CR1 = 0;
  reg_->CR2 = 0;
  reg_->CR3 = 0;
  (void)apply_baud(baud_);
  return irqn;
}

// PRESC and BRR can only be written while the port is disabled. The errors that
// it flagged at the old rate go with it.
bool UartBase::apply_baud(uint32_t baud) {
  reg_->ICR = error_flags;
  const uint32_t pclk =
      (reg_ == USART1) ? clock::pclk2_hz() : clock::pclk1_hz();
  const UartDivider divider = uart_divider(pclk, baud, reg_ == LPUART1);
  if (divider.brr == 0U) return false;
  reg_->PRESC = divider.presc;
  reg_->BRR = divider.brr;
  return true;
}

bool UartBase::tx_idle() const {
  return tx_.empty() && (reg_->ISR & USART_ISR_TC) != 0U;
}

// Wait for the ring and the shift register to empty, for at most the time that
// the queued bytes need at the present rate plus two characters.
bool UartBase::drain_tx() const {
  if (baud_ == 0U) return true;  // the port never ran
  const uint32_t bits = (static_cast<uint32_t>(tx_.size()) + 3U) * 10U;
  const uint32_t budget = bits * (SystemCoreClock / baud_ + 1U);
  const uint32_t start = DWT->CYCCNT;
  while (!tx_idle()) {
    if (DWT->CYCCNT - start > budget) return false;
  }
  return true;
}

bool UartBase::change_baud(uint32_t baud) {
  reg_->CR1 &= ~USART_CR1_UE;
  const bool ok = apply_baud(baud);
  if (ok) baud_ = baud;
  return ok;
}

bool UartBase::set_baud(uint32_t baud) {
  if (baud == baud_) return true;
  if (!baud_in_range(baud) || !drain_tx()) return false;
  const bool ok = change_baud(baud);
  reg_->CR1 |= USART_CR1_UE;
  return ok;
}

Uart::Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
           uint8_t irq_priority)
    : UartBase(reg, tx, rx, baud, irq_priority) {}

void Uart::init() {
  const int irqn = open();
  irq::Handler isr = usart1_isr;
  if (reg_ == USART1) {
    g_usart1 = this;
  } else if (reg_ == USART2) {
    g_usart2 = this;
    isr = usart2_isr;
  } else {
    g_lpuart1 = this;
    isr = lpuart1_isr;
  }
  reg_->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
  irq::attach(irqn, isr, irq_priority_);
}

size_t Uart::write(const uint8_t* data, size_t n) {
  const size_t written = tx_.write(data, n);
  if (written > 0) reg_->CR1 |= USART_CR1_TXEIE;
  return written;
}

size_t Uart::read(uint8_t* data, size_t max) { return rx_.read(data, max); }

void Uart::on_irq() {
  const uint32_t isr = reg_->ISR;
  clear_errors(isr);
  if (isr & USART_ISR_RXNE) {
    const auto b = static_cast<uint8_t>(reg_->RDR & 0xFFU);
    if (!rx_.push(b)) {
      overruns_.fetch_add(1, std::memory_order_relaxed);
    }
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

// STM32G4 UART driver by DMA, supporting USART1, USART2, and LPUART1 (RM0440
// sections 12 and 40).
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"
#include "mucore/chip/stm32g4/ring_position.hpp"

namespace mucore::stm32g4 {

namespace {

DmaUart* uarts[3] = {};

unsigned port_index(const USART_TypeDef* reg) {
  if (reg == USART1) return 0;
  if (reg == USART2) return 1;
  return 2;
}

template <unsigned index>
void error_isr() {
  if (uarts[index]) uarts[index]->on_error_irq();
}
template <unsigned index>
void rx_isr() {
  if (uarts[index]) uarts[index]->on_rx_irq();
}
template <unsigned index>
void tx_isr() {
  if (uarts[index]) uarts[index]->on_tx_irq();
}

struct Port {
  uint8_t rx_request;  // RM0440 table 93; the TX request is the next one
  irq::Handler error;
  irq::Handler rx;
  irq::Handler tx;
};

constexpr Port ports[3] = {
    {24, error_isr<0>, rx_isr<0>, tx_isr<0>},  // USART1
    {26, error_isr<1>, rx_isr<1>, tx_isr<1>},  // USART2
    {34, error_isr<2>, rx_isr<2>, tx_isr<2>},  // LPUART1
};

}  // namespace

DmaUart::DmaUart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
                 DmaChannel rx_dma, DmaChannel tx_dma, uint8_t irq_priority)
    : UartBase(reg, tx, rx, baud, irq_priority),
      rx_dma_(rx_dma),
      tx_dma_(tx_dma) {}

void DmaUart::init() {
  const int irqn = open();
  const unsigned index = port_index(reg_);
  const Port& p = ports[index];
  uarts[index] = this;
  dma::open(rx_dma_, p.rx_request);
  dma::open(tx_dma_, p.rx_request + 1U);
  dma::regs(tx_dma_)->CPAR = dma::address(&reg_->TDR);
  // Without the interrupt for each byte, errors have one of their own (EIE).
  reg_->CR3 = USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE;
  irq::attach(irqn, p.error, irq_priority_);
  irq::attach(dma::irqn(rx_dma_), p.rx, irq_priority_);
  irq::attach(dma::irqn(tx_dma_), p.tx, irq_priority_);
  start_rx();
  reg_->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

// Receive into rx_buf_ from its beginning.
void DmaUart::start_rx() {
  DMA_Channel_TypeDef* ch = dma::regs(rx_dma_);
  ch->CPAR = dma::address(&reg_->RDR);
  ch->CMAR = dma::address(rx_buf_);
  ch->CNDTR = rx_size;
  ch->CCR =
      DMA_CCR_PL_0 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_TCIE | DMA_CCR_EN;
}

void DmaUart::on_rx_irq() {
  if ((dma::flags(rx_dma_) & dma::flag_complete) == 0U) return;
  dma::clear_flags(rx_dma_, dma::flag_complete);
  rx_turns_.fetch_add(1U, std::memory_order_release);
}

void DmaUart::on_error_irq() { clear_errors(reg_->ISR); }

uint32_t DmaUart::rx_position() const {
  for (;;) {
    const uint32_t turns = rx_turns_.load(std::memory_order_acquire);
    const uint32_t left = dma::regs(rx_dma_)->CNDTR;
    const bool uncounted = (dma::flags(rx_dma_) & dma::flag_complete) != 0U;
    if (turns == rx_turns_.load(std::memory_order_acquire)) {
      return ring_position(turns, left, uncounted, rx_size);
    }
  }
}

// The position, and the first byte at the rate that it was reached at. The rate
// may change at any point of this, from a higher priority.
uint32_t DmaUart::rx_position(uint32_t& from) const {
  from = rx_from_.load(std::memory_order_acquire);
  for (;;) {
    const uint32_t position = rx_position();
    const uint32_t now = rx_from_.load(std::memory_order_acquire);
    if (now == from) return position;
    from = now;
  }
}

size_t DmaUart::available() const {
  uint32_t from = 0;
  const uint32_t position = rx_position(from);
  const uint32_t unread = position - (from == rx_read_from_ ? rx_read_ : from);
  return unread < rx_size ? unread : rx_size - 1U;
}

size_t DmaUart::read(uint8_t* data, size_t max) {
  uint32_t from = 0;
  const uint32_t position = rx_position(from);
  // Leave out what came before a change of rate.
  if (from != rx_read_from_) {
    rx_read_from_ = from;
    rx_read_ = from;
  }
  const uint32_t unread = position - rx_read_;
  // The channel may be writing the byte after the last one it counted, so the
  // ring is full with one byte fewer than it holds.
  if (unread >= rx_size) {
    overruns_.fetch_add(unread, std::memory_order_relaxed);
    rx_read_ = position;
    return 0;
  }
  const size_t n = max < unread ? max : unread;
  const size_t at = rx_read_ % rx_size;
  const size_t first = (rx_size - at < n) ? (rx_size - at) : n;
  __DMB();  // the channel's bytes, not what the compiler remembers of them
  if (first != 0U) std::memcpy(data, &rx_buf_[at], first);
  if (first < n) std::memcpy(data + first, &rx_buf_[0], n - first);
  __DMB();
  // Reception went on meanwhile, and may have come round to these bytes.
  uint32_t after_from = 0;
  const uint32_t after = rx_position(after_from);
  if (after_from != from) return 0;  // the rate changed, which drops them
  if (after - rx_read_ >= rx_size) {
    overruns_.fetch_add(after - rx_read_, std::memory_order_relaxed);
    rx_read_ = after;
    return 0;
  }
  rx_read_ += static_cast<uint32_t>(n);
  return n;
}

bool DmaUart::set_baud(uint32_t baud) {
  if (baud == baud_) return true;
  if (!baud_in_range(baud) || !drain_tx()) return false;
  bool ok = false;
  // The channel must be stopped before the port is, but not while the port may
  // ask it for a byte (RM0440 section 12.4.5). It starts again at the beginning
  // of its buffer: count from the next whole turn.
  irq::with_ceiling(irq_priority_, [&] {
    reg_->CR3 &= ~USART_CR3_DMAR;
    (void)reg_->CR3;  // which has now taken effect
    const uint32_t next = (rx_position() + rx_size - 1U) / rx_size;
    dma::stop(rx_dma_);
    ok = change_baud(baud);
    rx_turns_.store(next, std::memory_order_relaxed);
    rx_from_.store(next * rx_size, std::memory_order_release);
    start_rx();
    reg_->CR3 |= USART_CR3_DMAR;
    reg_->CR1 |= USART_CR1_UE;
  });
  return ok;
}

// The interrupt alone runs the TX channel, so ask for one: that is safe from
// any priority.
size_t DmaUart::write(const uint8_t* data, size_t n) {
  const size_t written = tx_.write(data, n);
  if (written > 0) {
    NVIC_SetPendingIRQ(static_cast<IRQn_Type>(dma::irqn(tx_dma_)));
  }
  return written;
}

void DmaUart::on_tx_irq() {
  if (tx_sending_ != 0U) {
    if (dma::flags(tx_dma_) == 0U) return;  // still sending
    dma::stop(tx_dma_);
    tx_.consume(tx_sending_);
    tx_sending_ = 0;
  }
  const uint8_t* data = nullptr;
  const size_t n = tx_.peek(&data);
  if (n == 0U) return;
  tx_sending_ = static_cast<uint16_t>(n);
  DMA_Channel_TypeDef* ch = dma::regs(tx_dma_);
  ch->CMAR = dma::address(data);
  ch->CNDTR = static_cast<uint32_t>(n);
  reg_->ICR = USART_ICR_TCCF;  // as RM0440 asks before each transmission
  __DMB();
  ch->CCR =
      DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
}

}  // namespace mucore::stm32g4

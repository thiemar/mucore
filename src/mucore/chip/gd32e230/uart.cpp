// GD32E23x user manual, section 16.4. Interrupt-driven 8N1 USART.
#include "mucore/chip/gd32e230/peripherals.hpp"
#include "mucore/chip/gd32e230/registers.hpp"

namespace mucore::gd32e230 {
namespace {

struct Registers {
  volatile uint32_t ctl0, ctl1, ctl2, baud;
  uint32_t reserved[3];
  volatile uint32_t stat, intc, rdata, tdata;
};
static_assert(offsetof(Registers, stat) == 0x1CU);

Registers& registers(Usart port) {
  return port == Usart::usart0 ? *reinterpret_cast<Registers*>(0x40013800U)
                               : *reinterpret_cast<Registers*>(0x40004400U);
}

constexpr uint32_t usarten = 1U << 0;
constexpr uint32_t ren = 1U << 2;
constexpr uint32_t ten = 1U << 3;
constexpr uint32_t rbne = 1U << 5;
constexpr uint32_t tc = 1U << 6;
constexpr uint32_t tbe = 1U << 7;
constexpr uint32_t rbneie = 1U << 5;
constexpr uint32_t tbeie = 1U << 7;
constexpr uint32_t ovsmod = 1U << 15;
constexpr uint32_t errors = 0xFU;  // ORERR, NERR, FERR, PERR, also in INTC.
constexpr uint32_t orerr = 1U << 3;

Uart* usart0 = nullptr;
Uart* usart1 = nullptr;
void usart0_irq() { usart0->on_irq(); }
void usart1_irq() { usart1->on_irq(); }

uint32_t clocks_per_bit(Usart port, uint32_t baud) {
  const uint32_t pclk =
      port == Usart::usart0 ? clock::pclk2_hz() : clock::pclk1_hz();
  if (baud == 0U || baud > pclk / 8U) return 0U;
  const uint32_t divisor = (pclk + baud / 2U) / baud;
  return divisor <= 0xFFFFU ? divisor : 0U;
}

void configure(Registers& regs, uint32_t divisor) {
  regs.ctl0 = 0U;  // Disable USART to change the oversampling mode and baud.
  const bool by8 = divisor < 16U;
  if (by8) regs.ctl0 = ovsmod;
  // With 8x oversampling BRR[3] stays zero and BRR[2:0] is the fraction.
  regs.baud = by8 ? ((divisor / 8U) << 4U) | (divisor % 8U) : divisor;
  regs.intc = errors;
  regs.ctl0 |= rbneie | ten | ren | usarten;
}

}  // namespace

Uart::Uart(Usart port, Pin tx, Pin rx, uint32_t baud, uint8_t irq_priority)
    : port_(port),
      tx_pin_(tx),
      rx_pin_(rx),
      baud_(baud),
      irq_priority_(irq_priority) {}

bool Uart::init() {
  const uint32_t divisor = clocks_per_bit(port_, baud_);
  if (divisor == 0U || !tx_pin_.valid() || !rx_pin_.valid()) return false;
  const bool apb2 = port_ == Usart::usart0;
  const int irqn = apb2 ? USART0_IRQn : USART1_IRQn;
  irq::disable(irqn);
  detail::reset_apb(apb2, apb2 ? 1U << 14 : 1U << 17);
  gpio::alternate(tx_pin_, gpio::Pull::up);
  gpio::alternate(rx_pin_, gpio::Pull::up);
  rx_.clear();
  tx_.clear();
  configure(registers(port_), divisor);
  (apb2 ? usart0 : usart1) = this;
  irq::attach(irqn, apb2 ? usart0_irq : usart1_irq, irq_priority_);
  initialized_ = true;
  return true;
}

bool Uart::set_baud(uint32_t baud) {
  const uint32_t divisor = clocks_per_bit(port_, baud);
  if (divisor == 0U || (initialized_ && !tx_idle())) return false;
  if (initialized_) {
    irq::with_ceiling(irq_priority_,
                      [&] { configure(registers(port_), divisor); });
  }
  baud_ = baud;
  return true;
}

bool Uart::tx_idle() const {
  return initialized_ && tx_.empty() && (registers(port_).stat & tc) != 0U;
}

size_t Uart::write(const uint8_t* data, size_t n) {
  if (!initialized_) return 0U;
  const size_t written = tx_.write(data, n);
  if (written != 0U) registers(port_).ctl0 |= tbeie;
  return written;
}

size_t Uart::read(uint8_t* data, size_t max) { return rx_.read(data, max); }

void Uart::on_irq() {
  auto& regs = registers(port_);
  const uint32_t status = regs.stat;
  if ((status & errors) != 0U) {
    if ((status & orerr) != 0U)
      overruns_.fetch_add(1U, std::memory_order_relaxed);
    regs.intc = status & errors;
  }
  if ((status & rbne) != 0U) rx_.push(static_cast<uint8_t>(regs.rdata));
  if ((status & tbe) != 0U && (regs.ctl0 & tbeie) != 0U) {
    uint8_t byte;
    if (tx_.pop(byte))
      regs.tdata = byte;
    else
      regs.ctl0 &= ~tbeie;
  }
}

}  // namespace mucore::gd32e230

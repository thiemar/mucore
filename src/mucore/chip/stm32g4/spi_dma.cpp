// STM32G4 SPI transfers by DMA (RM0440 section 42.5.9).
#include "mucore/chip/stm32g4/peripherals.hpp"

namespace mucore::stm32g4 {

namespace {

// Polls of a transfer that moves no byte before it is given up. Each poll takes
// well over ten cycles, and a byte at PCLK/256 takes 2048 cycles of PCLK.
constexpr uint32_t stall_polls = 20000U;

// What the unused half of a one-way transfer sends and receives.
const uint8_t zero = 0;
uint8_t sink;

DmaSpiBus* buses[3] = {};

template <unsigned index>
void dma_isr() {
  if (buses[index]) buses[index]->on_irq();
}

constexpr irq::Handler isrs[3] = {dma_isr<0>, dma_isr<1>, dma_isr<2>};

unsigned bus_index(const SPI_TypeDef* reg) {
  if (reg == SPI1) return 0;
  if (reg == SPI2) return 1;
  return 2;
}

}  // namespace

DmaSpiBus::DmaSpiBus(SPI_TypeDef* reg, Pin sck, Pin miso, Pin mosi,
                     uint32_t initial_hz, DmaChannel rx_dma, DmaChannel tx_dma,
                     uint8_t irq_priority)
    : SpiBus(reg, sck, miso, mosi, initial_hz),
      rx_dma_(rx_dma),
      tx_dma_(tx_dma),
      irq_priority_(irq_priority) {}

void DmaSpiBus::init() {
  SpiBus::init();
  const unsigned index = bus_index(reg_);
  buses[index] = this;
  // SPI1_RX is request 10 and SPI1_TX 11; SPI2's and SPI3's follow in turn.
  dma::open(rx_dma_, 10U + 2U * index);
  dma::open(tx_dma_, 11U + 2U * index);
  irq::attach(dma::irqn(rx_dma_), isrs[index], irq_priority_);
  irq::attach(dma::irqn(tx_dma_), isrs[index], irq_priority_);
}

void DmaSpiBus::set_clock_hz(uint32_t hz) {
  wait();
  SpiBus::set_clock_hz(hz);
}

bool DmaSpiBus::transfer(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
                         uint32_t min_gap_us) {
  wait();
  return SpiBus::transfer(cs, tx, rx, n, min_gap_us);
}

bool DmaSpiBus::start(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
                      uint32_t min_gap_us, hal::SpiDevice::Done done,
                      void* context) {
  if (n == 0U || n > 0xFFFFU) return false;
  wait();
  prepare(min_gap_us);
  cs_ = cs;
  done_ = done;
  context_ = context;

  // Both ways always run, and the transfer ends with the last byte received:
  // the TX channel is done while bytes still wait in the FIFO.
  DMA_Channel_TypeDef* in = dma::regs(rx_dma_);
  in->CPAR = dma::address(&reg_->DR);
  in->CMAR = dma::address(rx ? rx : &sink);
  in->CNDTR = static_cast<uint32_t>(n);
  DMA_Channel_TypeDef* out = dma::regs(tx_dma_);
  out->CPAR = dma::address(&reg_->DR);
  out->CMAR = dma::address(tx ? tx : &zero);
  out->CNDTR = static_cast<uint32_t>(n);

  gpio::write(cs, false);
  active_.store(true, std::memory_order_release);
  // The caller's bytes must be in memory before the channel reads them.
  __DMB();
  reg_->CR2 |= SPI_CR2_RXDMAEN;
  in->CCR = DMA_CCR_PL | (rx ? DMA_CCR_MINC : 0U) | DMA_CCR_TCIE |
            DMA_CCR_TEIE | DMA_CCR_EN;
  out->CCR = DMA_CCR_PL_1 | (tx ? DMA_CCR_MINC : 0U) | DMA_CCR_DIR |
             DMA_CCR_TEIE | DMA_CCR_EN;
  reg_->CR2 |= SPI_CR2_TXDMAEN;
  return true;
}

void DmaSpiBus::on_irq() {
  // Nothing under way: a wait() has already seen to this event.
  if (!active_.load(std::memory_order_acquire)) return;
  const uint32_t in = dma::flags(rx_dma_);
  if (((in | dma::flags(tx_dma_)) & dma::flag_error) != 0U) {
    finish(false);
  } else if ((in & dma::flag_complete) != 0U) {
    finish(true);
  }
}

void DmaSpiBus::finish(bool ok) {
  // One that is cut short may still ask the channels for bytes, and they must
  // not be stopped while it does (RM0440 section 12.4.5).
  if (!ok) reg_->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
  dma::stop(rx_dma_);
  dma::stop(tx_dma_);
  ok = release(cs_) && ok;
  reg_->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
  __DMB();
  const hal::SpiDevice::Done done = done_;
  void* const context = context_;
  active_.store(false, std::memory_order_release);
  if (done) done(context, ok);
}

// Looks at the channels itself, so that it also works for a caller that the
// interrupt cannot preempt.
void DmaSpiBus::wait() {
  uint32_t left = 0;
  uint32_t polls = 0;
  while (active_.load(std::memory_order_acquire)) {
    const uint32_t now = dma::regs(rx_dma_)->CNDTR;
    polls = (now == left) ? polls + 1U : 0U;
    left = now;
    irq::with_ceiling(irq_priority_, [&] {
      on_irq();
      if (polls >= stall_polls && active_.load(std::memory_order_acquire)) {
        finish(false);
      }
    });
  }
}

DmaSpiDevice::DmaSpiDevice(DmaSpiBus& bus, Pin cs, uint32_t hz)
    : bus_(bus), cs_(cs), hz_(hz) {}

void DmaSpiDevice::init() { gpio::output(cs_, true, gpio::Speed::very_high); }

bool DmaSpiDevice::transfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  bus_.set_clock_hz(hz_);
  return bus_.transfer(cs_, tx, rx, n, min_gap_us_);
}

bool DmaSpiDevice::start(const uint8_t* tx, uint8_t* rx, size_t n, Done done,
                         void* context) {
  bus_.set_clock_hz(hz_);
  return bus_.start(cs_, tx, rx, n, min_gap_us_, done, context);
}

void DmaSpiDevice::set_max_hz(uint32_t hz) {
  hz_ = hz;
  bus_.set_clock_hz(hz);
}

}  // namespace mucore::stm32g4

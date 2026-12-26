#include "mucore/chip/stm32h7/peripherals.hpp"

namespace mucore::stm32h7 {

namespace {

constexpr uintptr_t spi_base[] = {0,         SPI1_BASE, SPI2_BASE, SPI3_BASE,
                                  SPI4_BASE, SPI5_BASE, SPI6_BASE};

void enable_clock(uint8_t instance) {
  switch (instance) {
    case 1:
      RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
      break;
    case 2:
      RCC->APB1LENR |= RCC_APB1LENR_SPI2EN;
      break;
    case 3:
      RCC->APB1LENR |= RCC_APB1LENR_SPI3EN;
      break;
    case 4:
      RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
      break;
    case 5:
      RCC->APB2ENR |= RCC_APB2ENR_SPI5EN;
      break;
    case 6:
      RCC->APB4ENR |= RCC_APB4ENR_SPI6EN;
      break;
    default:
      break;
  }
  __DSB();
}

}  // namespace

SPI_TypeDef* SpiBus::regs() const {
  return reinterpret_cast<SPI_TypeDef*>(spi_base[instance_]);
}

uint32_t SpiBus::kernel_hz() const {
  return instance_ <= 3 ? clock::pll1_q_hz() : clock::pclk_hz();
}

bool SpiBus::init() {
  if (instance_ < 1 || instance_ > 6) return false;
  enable_clock(instance_);
  gpio::alternate(pins_.sck, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(pins_.miso, gpio::Pull::up, gpio::Speed::high);
  gpio::alternate(pins_.mosi, gpio::Pull::none, gpio::Speed::high);
  mode_ = 0xFF;
  return true;
}

void SpiBus::configure(uint8_t mode, uint32_t max_hz) {
  if (mode == mode_ && max_hz == hz_) return;
  SPI_TypeDef* s = regs();
  s->CR1 = SPI_CR1_SSI;
  uint32_t mbr = 0;
  while (mbr < 7 && kernel_hz() / (2U << mbr) > max_hz) mbr++;
  s->CFG1 = (mbr << SPI_CFG1_MBR_Pos) | (7U << SPI_CFG1_DSIZE_Pos);
  s->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_AFCNTR |
            ((mode & 2U) ? SPI_CFG2_CPOL : 0U) |
            ((mode & 1U) ? SPI_CFG2_CPHA : 0U);
  s->CR1 = SPI_CR1_SSI;
  mode_ = mode;
  hz_ = max_hz;
}

bool SpiBus::transfer(uint8_t mode, uint32_t max_hz, const uint8_t* tx,
                      uint8_t* rx, size_t n) {
  if (n == 0) return true;
  if (n > 0xFFFF) return false;
  configure(mode, max_hz);
  SPI_TypeDef* s = regs();
  s->CR2 = n;
  s->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
  s->CR1 = SPI_CR1_SSI | SPI_CR1_SPE | SPI_CR1_CSTART;
  size_t sent = 0;
  size_t got = 0;
  uint32_t limit = static_cast<uint32_t>(n) * 20000U;
  bool ok = true;
  // TX and RX FIFOs are the same size. Bytes on their way count against the RX
  // FIFO from the moment they are queued, so that an interrupt in this loop
  // cannot make it overflow.
  const size_t fifo_bytes = instance_ <= 3 ? 16U : 8U;
  while (got < n) {
    const uint32_t sr = s->SR;
    if ((sr & (SPI_SR_OVR | SPI_SR_MODF)) != 0) {
      ok = false;
      break;
    }
    if (sent < n && sent - got < fifo_bytes && (sr & SPI_SR_TXP) != 0) {
      *reinterpret_cast<volatile uint8_t*>(&s->TXDR) = tx ? tx[sent] : 0;
      sent++;
    }
    if ((sr & SPI_SR_RXP) != 0) {
      const uint8_t b = *reinterpret_cast<volatile uint8_t*>(&s->RXDR);
      if (rx) rx[got] = b;
      got++;
    }
    if (--limit == 0) {
      ok = false;
      break;
    }
  }
  while (ok && (s->SR & SPI_SR_EOT) == 0) {
    if (--limit == 0) ok = false;
  }
  s->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_UDRC |
            SPI_IFCR_MODFC;
  s->CR1 = SPI_CR1_SSI;
  return ok;
}

void SpiDevice::set_min_gap_us(uint32_t us) {
  gap_cycles_ = us * (clock::cpu_hz() / 1000000U);
  released_at_ = DWT->CYCCNT - gap_cycles_;
}

bool SpiDevice::transfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  while (DWT->CYCCNT - released_at_ < gap_cycles_) {
  }
  gpio::write(cs_, false);
  const bool ok = bus_.transfer(mode_, max_hz_, tx, rx, n);
  gpio::write(cs_, true);
  released_at_ = DWT->CYCCNT;
  return ok;
}

}  // namespace mucore::stm32h7

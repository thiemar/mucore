#include "mucore/chip/stm32f4/peripherals.hpp"

namespace mucore::stm32f4 {

namespace {

constexpr uintptr_t spi_base[] = {
    0,         SPI1_BASE, SPI2_BASE, SPI3_BASE,
#if defined(SPI4_BASE)
    SPI4_BASE,
#endif
};
constexpr uint8_t spi_count = sizeof(spi_base) / sizeof(spi_base[0]) - 1U;

void enable_clock(uint8_t instance) {
  switch (instance) {
    case 1:
      RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
      break;
    case 2:
      RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
      break;
    case 3:
      RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
      break;
#if defined(SPI4_BASE)
    case 4:
      RCC->APB2ENR |= RCC_APB2ENR_SPI4EN;
      break;
#endif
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
  return (instance_ == 1 || instance_ == 4) ? clock::pclk2_hz()
                                            : clock::pclk1_hz();
}

bool SpiBus::init() {
  if (instance_ < 1 || instance_ > spi_count) return false;
  enable_clock(instance_);
  unpark();
  mode_ = 0xFF;
  hz_ = 0;
  return true;
}

void SpiBus::park() {
  if (instance_ >= 1 && instance_ <= spi_count) {
    regs()->CR1 = 0;
  }
  gpio::output(pins_.sck, false, gpio::Speed::low);
  gpio::output(pins_.mosi, false, gpio::Speed::low);
  gpio::input(pins_.miso, gpio::Pull::down);
  mode_ = 0xFF;
}

void SpiBus::unpark() {
  gpio::alternate(pins_.sck, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(pins_.miso, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(pins_.mosi, gpio::Pull::none, gpio::Speed::high);
}

void SpiBus::configure(uint8_t mode, uint32_t max_hz) {
  if (mode == mode_ && max_hz == hz_) return;
  SPI_TypeDef* s = regs();
  s->CR1 = 0;
  uint32_t br = 0;
  while (br < 7U && kernel_hz() / (2U << br) > max_hz) br++;
  s->CR2 = 0;
  s->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (br << SPI_CR1_BR_Pos) |
           ((mode & 2U) ? SPI_CR1_CPOL : 0U) |
           ((mode & 1U) ? SPI_CR1_CPHA : 0U);
  s->CR1 |= SPI_CR1_SPE;
  while ((s->SR & SPI_SR_RXNE) != 0U)
    (void)*reinterpret_cast<volatile uint8_t*>(&s->DR);
  (void)s->SR;
  mode_ = mode;
  hz_ = max_hz;
}

bool SpiBus::transfer(uint8_t mode, uint32_t max_hz, const uint8_t* tx,
                      uint8_t* rx, size_t n) {
  if (n == 0) return true;
  configure(mode, max_hz);
  SPI_TypeDef* s = regs();
  auto* dr8 = reinterpret_cast<volatile uint8_t*>(&s->DR);

  while ((s->SR & SPI_SR_RXNE) != 0U) (void)*dr8;
  (void)s->SR;

  uint32_t limit = static_cast<uint32_t>(n) * 20000U;
  for (size_t i = 0; i < n; i++) {
    while ((s->SR & SPI_SR_TXE) == 0U) {
      if (--limit == 0U) return false;
    }
    *dr8 = tx ? tx[i] : 0U;
    while ((s->SR & SPI_SR_RXNE) == 0U) {
      if (--limit == 0U) return false;
    }
    const uint8_t b = *dr8;
    if (rx) rx[i] = b;
  }
  while ((s->SR & SPI_SR_BSY) != 0U) {
    if (--limit == 0U) return false;
  }
  return true;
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

}  // namespace mucore::stm32f4

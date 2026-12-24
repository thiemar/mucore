// STM32G4 SPI master driver (8-bit FIFO mode, CPOL=0 CPHA=0).
#include "mucore/chip/stm32g4/peripherals.hpp"

namespace mucore::stm32g4 {

namespace {

uint32_t spi_clock_hz(SPI_TypeDef* reg) {
  if (reg == SPI1) return clock::pclk2_hz();
  return clock::pclk1_hz();
}

void enable_spi_clock(SPI_TypeDef* reg) {
  if (reg == SPI1) {
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;
  } else if (reg == SPI2) {
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN;
    (void)RCC->APB1ENR1;
  }
#if defined(SPI3)
  if (reg == SPI3) {
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI3EN;
    (void)RCC->APB1ENR1;
  }
#endif
}

uint32_t compute_br(uint32_t pclk, uint32_t max_hz) {
  for (uint32_t br = 0; br < 7; br++) {
    if ((pclk >> (br + 1U)) <= max_hz) return br;
  }
  return 7;
}

// Longer than any byte takes: 8 bits at PCLK/256 is 2048 core clocks.
constexpr uint32_t flag_guard = 1000000U;

bool wait_flag(const SPI_TypeDef* reg, uint32_t mask, uint32_t expect) {
  uint32_t guard = flag_guard;
  while ((reg->SR & mask) != expect) {
    if (--guard == 0U) return false;
  }
  return true;
}

}  // namespace

SpiBus::SpiBus(SPI_TypeDef* reg, Pin sck, Pin miso, Pin mosi,
               uint32_t initial_hz)
    : reg_(reg), sck_(sck), miso_(miso), mosi_(mosi), hz_(initial_hz) {}

void SpiBus::init() {
  enable_spi_clock(reg_);
  gpio::alternate(sck_, gpio::Pull::none, gpio::Speed::very_high);
  gpio::alternate(miso_, gpio::Pull::none, gpio::Speed::very_high);
  gpio::alternate(mosi_, gpio::Pull::none, gpio::Speed::very_high);

  reg_->CR1 = 0;
  // 8-bit frames (DS=7), RXNE threshold = 1 byte (FRXTH=1).
  reg_->CR2 = (7U << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
  const uint32_t br = compute_br(spi_clock_hz(reg_), hz_);
  reg_->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (br << SPI_CR1_BR_Pos);
  reg_->CR1 |= SPI_CR1_SPE;
}

void SpiBus::set_clock_hz(uint32_t hz) {
  if (hz == hz_ || hz == 0) return;
  hz_ = hz;
  (void)wait_flag(reg_, SPI_SR_BSY, 0U);
  reg_->CR1 &= ~SPI_CR1_SPE;
  const uint32_t br = compute_br(spi_clock_hz(reg_), hz_);
  reg_->CR1 = (reg_->CR1 & ~SPI_CR1_BR) | (br << SPI_CR1_BR_Pos);
  reg_->CR1 |= SPI_CR1_SPE;
}

void SpiBus::prepare(uint32_t min_gap_us) {
  if (min_gap_us > 0) {
    const uint32_t need = min_gap_us * (SystemCoreClock / 1000000U);
    while (DWT->CYCCNT - last_done_cycles_ < need) {
    }
  }
  auto* dr8 = reinterpret_cast<volatile uint8_t*>(&reg_->DR);
  while (reg_->SR & SPI_SR_RXNE) {
    (void)*dr8;
  }
}

bool SpiBus::release(Pin cs) {
  const bool ok = wait_flag(reg_, SPI_SR_BSY, 0U);
  gpio::write(cs, true);
  last_done_cycles_ = DWT->CYCCNT;
  return ok;
}

bool SpiBus::transfer(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
                      uint32_t min_gap_us) {
  prepare(min_gap_us);
  auto* dr8 = reinterpret_cast<volatile uint8_t*>(&reg_->DR);
  gpio::write(cs, false);
  bool ok = true;
  for (size_t i = 0; i < n; i++) {
    ok = wait_flag(reg_, SPI_SR_TXE, SPI_SR_TXE);
    if (!ok) break;
    *dr8 = tx ? tx[i] : 0x00U;
    ok = wait_flag(reg_, SPI_SR_RXNE, SPI_SR_RXNE);
    if (!ok) break;
    const uint8_t b = *dr8;
    if (rx) rx[i] = b;
  }
  return release(cs) && ok;
}

SpiDevice::SpiDevice(SpiBus& bus, Pin cs, uint32_t hz)
    : bus_(bus), cs_(cs), hz_(hz) {}

void SpiDevice::init() { gpio::output(cs_, true, gpio::Speed::very_high); }

bool SpiDevice::transfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  bus_.set_clock_hz(hz_);
  return bus_.transfer(cs_, tx, rx, n, min_gap_us_);
}

void SpiDevice::set_max_hz(uint32_t hz) {
  hz_ = hz;
  bus_.set_clock_hz(hz);
}

}  // namespace mucore::stm32g4

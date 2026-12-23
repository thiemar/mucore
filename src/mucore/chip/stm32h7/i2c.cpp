#include "mucore/chip/stm32h7/peripherals.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32h7 {

namespace {

constexpr uintptr_t i2c_base[] = {0, I2C1_BASE, I2C2_BASE, I2C3_BASE,
                                  I2C4_BASE};

uint32_t kernel_hz(uint8_t) { return clock::pclk_hz(); }

uint32_t timing_400k(uint32_t hz) {
  uint32_t presc = (hz + 4000000U) / 8000000U;
  if (presc < 1) presc = 1;
  if (presc > 16) presc = 16;
  return ((presc - 1U) << I2C_TIMINGR_PRESC_Pos) |
         (3U << I2C_TIMINGR_SCLDEL_Pos) | (2U << I2C_TIMINGR_SDADEL_Pos) |
         (3U << I2C_TIMINGR_SCLH_Pos) | (9U << I2C_TIMINGR_SCLL_Pos);
}

}  // namespace

I2C_TypeDef* I2cBus::regs() const {
  return reinterpret_cast<I2C_TypeDef*>(i2c_base[instance_]);
}

bool I2cBus::init() {
  if (instance_ < 1 || instance_ > 4) return false;
  if (instance_ == 4) {
    RCC->APB4ENR |= RCC_APB4ENR_I2C4EN;
  } else {
    RCC->APB1LENR |= RCC_APB1LENR_I2C1EN << (instance_ - 1);
  }
  __DSB();
  I2C_TypeDef* i = regs();
  i->CR1 = 0;
  clear_bus();
  i->TIMINGR = timing_400k(kernel_hz(instance_));
  i->CR1 = I2C_CR1_PE;
  return true;
}

// A device that was interrupted halfway through a byte (by a reset of this MCU,
// for example) holds SDA low until it has been clocked to the end of that byte.
// Give it up to nine clocks and a STOP by hand, then return the pins to the
// peripheral, which must be disabled.
void I2cBus::clear_bus() {
  constexpr uint32_t half_period_us = 5;  // 100 kHz
  const auto release = [](Pin p) { gpio::input(p, gpio::Pull::up); };
  const auto drive_low = [](Pin p) { gpio::output(p, false); };
  release(scl_);
  release(sda_);
  platform::delay_us(half_period_us);
  if (!gpio::read(sda_)) {
    for (int n = 0; n < 9 && !gpio::read(sda_); n++) {
      drive_low(scl_);
      platform::delay_us(half_period_us);
      release(scl_);
      platform::delay_us(half_period_us);
    }
    drive_low(scl_);
    platform::delay_us(half_period_us);
    drive_low(sda_);
    platform::delay_us(half_period_us);
    release(scl_);
    platform::delay_us(half_period_us);
    release(sda_);  // STOP: SDA rises while SCL is high
    platform::delay_us(half_period_us);
  }
  gpio::alternate(scl_, gpio::Pull::up, gpio::Speed::medium, true);
  gpio::alternate(sda_, gpio::Pull::up, gpio::Speed::medium, true);
}

void I2cBus::recover() {
  errors_++;
  I2C_TypeDef* i = regs();
  i->CR1 = 0;
  (void)i->CR1;
  (void)i->CR1;
  (void)i->CR1;
  clear_bus();
  i->CR1 = I2C_CR1_PE;
}

// After a NACK the peripheral sends a STOP by itself. Let it finish, or its
// flag would end the next transfer early, and drop the byte that was waiting.
void I2cBus::finish_nack() {
  errors_++;
  I2C_TypeDef* i = regs();
  uint32_t guard = 100000U;
  while ((i->ISR & I2C_ISR_STOPF) == 0U) {
    if (--guard == 0U) {
      errors_--;  // recover() counts it
      recover();
      return;
    }
  }
  i->ISR = I2C_ISR_TXE;  // writing 1 flushes TXDR
  i->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
}

bool I2cBus::wait_flag(uint32_t flag) {
  I2C_TypeDef* i = regs();
  for (uint32_t n = 0; n < 400000U; n++) {
    const uint32_t isr = i->ISR;
    // Errors first: a NACK of the last byte sets STOPF as well.
    if (isr & (I2C_ISR_BERR | I2C_ISR_ARLO)) {
      i->ICR =
          I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_STOPCF;
      recover();
      return false;
    }
    if (isr & I2C_ISR_NACKF) {
      finish_nack();
      return false;
    }
    if (isr & flag) return true;
  }
  recover();
  return false;
}

bool I2cBus::transfer(uint8_t addr, const uint8_t* tx, size_t ntx, uint8_t* rx,
                      size_t nrx) {
  if (ntx > 255 || nrx > 255 || (ntx == 0 && nrx == 0)) return false;
  I2C_TypeDef* i = regs();
  i->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
  const uint32_t sadd = static_cast<uint32_t>(addr) << 1;
  if (ntx > 0) {
    i->CR2 = sadd | (ntx << I2C_CR2_NBYTES_Pos) |
             (nrx == 0 ? I2C_CR2_AUTOEND : 0U) | I2C_CR2_START;
    for (size_t k = 0; k < ntx; k++) {
      if (!wait_flag(I2C_ISR_TXIS)) return false;
      i->TXDR = tx[k];
    }
    if (!wait_flag(nrx == 0 ? I2C_ISR_STOPF : I2C_ISR_TC)) return false;
  }
  if (nrx > 0) {
    i->CR2 = sadd | I2C_CR2_RD_WRN | (nrx << I2C_CR2_NBYTES_Pos) |
             I2C_CR2_AUTOEND | I2C_CR2_START;
    for (size_t k = 0; k < nrx; k++) {
      if (!wait_flag(I2C_ISR_RXNE)) return false;
      rx[k] = static_cast<uint8_t>(i->RXDR);
    }
    if (!wait_flag(I2C_ISR_STOPF)) return false;
  }
  i->ICR = I2C_ICR_STOPCF;
  return true;
}

}  // namespace mucore::stm32h7

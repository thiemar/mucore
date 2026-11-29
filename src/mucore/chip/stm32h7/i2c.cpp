#include "mucore/chip/stm32h7/peripherals.hpp"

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
  gpio::alternate(scl_, gpio::Pull::up, gpio::Speed::medium, true);
  gpio::alternate(sda_, gpio::Pull::up, gpio::Speed::medium, true);
  I2C_TypeDef* i = regs();
  i->CR1 = 0;
  i->TIMINGR = timing_400k(kernel_hz(instance_));
  i->CR1 = I2C_CR1_PE;
  return true;
}

void I2cBus::recover() {
  errors_++;
  I2C_TypeDef* i = regs();
  i->CR1 = 0;
  (void)i->CR1;
  (void)i->CR1;
  (void)i->CR1;
  i->CR1 = I2C_CR1_PE;
}

bool I2cBus::wait_flag(uint32_t flag) {
  I2C_TypeDef* i = regs();
  for (uint32_t n = 0; n < 400000U; n++) {
    const uint32_t isr = i->ISR;
    if (isr & flag) return true;
    if (isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) {
      i->ICR =
          I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_STOPCF;
      if ((isr & I2C_ISR_NACKF) == 0)
        recover();
      else
        errors_++;
      return false;
    }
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

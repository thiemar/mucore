// ESP32-C3 GPIO & IO_MUX driver with GPIO Matrix signal routing and flash-pin
// safety guards (GPIO12..17).
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/io_mux_reg.h"

namespace mucore::esp32c3::gpio {

namespace {

uint32_t iomux_reg(Pin p) {
  return REG_IO_MUX_BASE + 4U + static_cast<uint32_t>(p.num) * 4U;
}

uint32_t pin_reg(Pin p) {
  return GPIO_PIN0_REG + static_cast<uint32_t>(p.num) * 4U;
}

uint32_t out_sel_reg(Pin p) {
  return GPIO_FUNC0_OUT_SEL_CFG_REG + static_cast<uint32_t>(p.num) * 4U;
}

uint32_t in_sel_reg(uint32_t sig) {
  return GPIO_FUNC0_IN_SEL_CFG_REG + sig * 4U;
}

void configure_pad(Pin p, bool input_en, Pull pull, Drive drive) {
  uint32_t v = (1U << MCU_SEL_S);  // IO_MUX function 1 = GPIO matrix
  if (input_en) v |= FUN_IE;
  if (pull == Pull::up) v |= FUN_PU;
  if (pull == Pull::down) v |= FUN_PD;
  v |= (static_cast<uint32_t>(drive) & FUN_DRV_V) << FUN_DRV_S;
  mmio::write(iomux_reg(p), v);
}

}  // namespace

void output(Pin p, bool initial_high, bool open_drain, Pull pull, Drive drive) {
  if (!p.valid() || is_flash_pin(p)) return;
  const uint32_t mask = 1U << p.num;
  if (initial_high) {
    mmio::write(GPIO_OUT_W1TS_REG, mask);
  } else {
    mmio::write(GPIO_OUT_W1TC_REG, mask);
  }
  configure_pad(p, true, pull, drive);
  if (open_drain) {
    mmio::set_bits(pin_reg(p), GPIO_PIN_PAD_DRIVER_MASK);
  } else {
    mmio::clear_bits(pin_reg(p), GPIO_PIN_PAD_DRIVER_MASK);
  }
  mmio::write(out_sel_reg(p), SIG_GPIO_OUT_IDX);
  mmio::write(GPIO_ENABLE_W1TS_REG, mask);
}

void input(Pin p, Pull pull) {
  if (!p.valid() || is_flash_pin(p)) return;
  mmio::write(GPIO_ENABLE_W1TC_REG, 1U << p.num);
  mmio::write(out_sel_reg(p), SIG_GPIO_OUT_IDX);
  configure_pad(p, true, pull, Drive::ma10);
}

void route_output(Pin p, uint32_t periph_out_sig, bool open_drain, Pull pull,
                  Drive drive) {
  if (!p.valid() || is_flash_pin(p)) return;
  configure_pad(p, true, pull, drive);
  if (open_drain) {
    mmio::set_bits(pin_reg(p), GPIO_PIN_PAD_DRIVER_MASK);
  } else {
    mmio::clear_bits(pin_reg(p), GPIO_PIN_PAD_DRIVER_MASK);
  }
  mmio::write(out_sel_reg(p), periph_out_sig & GPIO_FUNC0_OUT_SEL_M);
  mmio::write(GPIO_ENABLE_W1TS_REG, 1U << p.num);
}

void route_input(Pin p, uint32_t periph_in_sig, Pull pull) {
  if (!p.valid() || is_flash_pin(p)) return;
  mmio::write(GPIO_ENABLE_W1TC_REG, 1U << p.num);
  configure_pad(p, true, pull, Drive::ma10);
  mmio::write(in_sel_reg(periph_in_sig),
              GPIO_SIG0_IN_SEL | (static_cast<uint32_t>(p.num) & 0x1FU));
}

void route_input_shared(Pin p, uint32_t periph_in_sig) {
  if (!p.valid() || is_flash_pin(p)) return;
  mmio::set_bits(iomux_reg(p), FUN_IE);
  mmio::write(in_sel_reg(periph_in_sig),
              GPIO_SIG0_IN_SEL | (static_cast<uint32_t>(p.num) & 0x1FU));
}

void write(Pin p, bool high) {
  if (!p.valid() || is_flash_pin(p)) return;
  const uint32_t mask = 1U << p.num;
  if (high) {
    mmio::write(GPIO_OUT_W1TS_REG, mask);
  } else {
    mmio::write(GPIO_OUT_W1TC_REG, mask);
  }
}

bool read(Pin p) {
  if (!p.valid()) return false;
  return (mmio::read(GPIO_IN_REG) & (1U << p.num)) != 0U;
}

}  // namespace mucore::esp32c3::gpio

namespace mucore::esp32c3 {

GpioOutput::GpioOutput(Pin pin, bool initial_high, bool open_drain,
                       gpio::Pull pull, gpio::Drive drive)
    : pin_(pin),
      initial_(initial_high),
      open_drain_(open_drain),
      pull_(pull),
      drive_(drive) {}

void GpioOutput::init() {
  gpio::output(pin_, initial_, open_drain_, pull_, drive_);
}

void GpioOutput::write(bool high) { gpio::write(pin_, high); }

GpioInput::GpioInput(Pin pin, gpio::Pull pull) : pin_(pin), pull_(pull) {}

void GpioInput::init() { gpio::input(pin_, pull_); }

bool GpioInput::read() const { return gpio::read(pin_); }

}  // namespace mucore::esp32c3

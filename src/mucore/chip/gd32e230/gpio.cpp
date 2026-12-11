// GD32E23x user manual, section 6.4.
#include "mucore/chip/gd32e230/peripherals.hpp"
#include "mucore/chip/gd32e230/registers.hpp"

namespace mucore::gd32e230::gpio {
namespace {

struct Registers {
  volatile uint32_t ctl, omode, ospd, pud, istat, octl, bop, lock, afsel[2];
};
static_assert(offsetof(Registers, afsel) == 0x20U);

Registers& registers(Port port) {
  auto* banks = reinterpret_cast<uint8_t*>(0x48000000U);
  return *reinterpret_cast<Registers*>(banks +
                                       0x400U * static_cast<uint32_t>(port));
}

void set_field(volatile uint32_t& reg, uint32_t shift, uint32_t mask,
               uint32_t value) {
  reg = (reg & ~(mask << shift)) | ((value & mask) << shift);
}

void set_mode(Pin pin, uint32_t mode, Pull pull) {
  auto& regs = registers(pin.port);
  const uint32_t shift = 2U * pin.num;
  set_field(regs.pud, shift, 3U, static_cast<uint32_t>(pull));
  set_field(regs.ctl, shift, 3U, mode);
}

void set_driver(Pin pin, Speed speed, bool open_drain) {
  auto& regs = registers(pin.port);
  set_field(regs.omode, pin.num, 1U, open_drain ? 1U : 0U);
  set_field(regs.ospd, 2U * pin.num, 3U, static_cast<uint32_t>(speed));
}

}  // namespace

void enable_port(Port port) {
  if (port == Port::none) return;
  // GPIOA..F occupy AHBEN bits 17..22 in port order.
  auto& ahben = detail::reg32<detail::rcu_base>(0x14U);
  ahben |= 1UL << (17U + static_cast<uint32_t>(port));
  (void)static_cast<uint32_t>(ahben);
}

void output(Pin pin, bool initial_high, bool open_drain, Pull pull,
            Speed speed) {
  if (!pin.valid()) return;
  irq::with_ceiling(irq::prio_device, [&] {
    enable_port(pin.port);
    write(pin, initial_high);  // Set the latch before enabling the driver.
    set_driver(pin, speed, open_drain);
    set_mode(pin, 1U, pull);
  });
}

void input(Pin pin, Pull pull) {
  if (!pin.valid()) return;
  irq::with_ceiling(irq::prio_device, [&] {
    enable_port(pin.port);
    set_mode(pin, 0U, pull);
  });
}

void analog(Pin pin) {
  if (!pin.valid()) return;
  irq::with_ceiling(irq::prio_device, [&] {
    enable_port(pin.port);
    set_mode(pin, 3U, Pull::none);
  });
}

void alternate(Pin pin, Pull pull, Speed speed, bool open_drain) {
  if (!pin.valid() || pin.port == Port::c) return;
  irq::with_ceiling(irq::prio_device, [&] {
    enable_port(pin.port);
    auto& afsel = registers(pin.port).afsel[pin.num / 8U];
    set_field(afsel, 4U * (pin.num % 8U), 0xFU, pin.af);
    set_driver(pin, speed, open_drain);
    set_mode(pin, 2U, pull);
  });
}

void write(Pin pin, bool high) {
  if (pin.valid())
    registers(pin.port).bop = 1UL << (pin.num + (high ? 0U : 16U));
}

bool read(Pin pin) {
  return pin.valid() && (registers(pin.port).istat & (1UL << pin.num)) != 0U;
}

}  // namespace mucore::gd32e230::gpio

namespace mucore::gd32e230 {

GpioOutput::GpioOutput(Pin pin, bool initial_high, bool open_drain,
                       gpio::Pull pull, gpio::Speed speed)
    : pin_(pin),
      initial_high_(initial_high),
      open_drain_(open_drain),
      pull_(pull),
      speed_(speed) {}

void GpioOutput::init() {
  gpio::output(pin_, initial_high_, open_drain_, pull_, speed_);
}

void GpioOutput::write(bool high) { gpio::write(pin_, high); }

GpioInput::GpioInput(Pin pin, gpio::Pull pull) : pin_(pin), pull_(pull) {}
void GpioInput::init() { gpio::input(pin_, pull_); }
bool GpioInput::read() const { return gpio::read(pin_); }

}  // namespace mucore::gd32e230

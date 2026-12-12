// SG2002 GPIO ports A-D (DesignWare GPIO) and the pad multiplexer.
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"

namespace mucore::sg2002::gpio {

namespace {

uintptr_t port(Pin p) {
  return regs::gpio_base + 0x1000U * static_cast<uintptr_t>(p.port);
}

uint32_t bit(Pin p) { return 1U << p.num; }

// The data and direction registers hold a whole port: change one bit at a time.
void update(uintptr_t reg, uint32_t mask, bool set) {
  irq::with_ceiling(0U, [&]() {
    const uint32_t v = mmio::read(reg);
    mmio::write_now(reg, set ? (v | mask) : (v & ~mask));
  });
}

}  // namespace

void output(Pin p, bool initial_high) {
  if (!p.valid()) return;
  write(p, initial_high);
  update(port(p) + regs::gpio_ddr, bit(p), true);
  mmio::write_now(regs::pinmux + p.mux, p.fn);
}

void input(Pin p) {
  if (!p.valid()) return;
  update(port(p) + regs::gpio_ddr, bit(p), false);
  mmio::write_now(regs::pinmux + p.mux, p.fn);
}

void write(Pin p, bool high) {
  if (!p.valid()) return;
  update(port(p) + regs::gpio_dr, bit(p), high);
}

bool read(Pin p) {
  return p.valid() && (mmio::read(port(p) + regs::gpio_ext) & bit(p)) != 0U;
}

}  // namespace mucore::sg2002::gpio

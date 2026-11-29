#include "mucore/chip/stm32f4/chip.hpp"

namespace mucore::stm32f4::gpio {

namespace {

GPIO_TypeDef* port(Pin p) {
  return reinterpret_cast<GPIO_TypeDef*>(GPIOA_BASE + 0x400U * p.port);
}

void enable_clock(Pin p) {
  RCC->AHB1ENR |= 1U << p.port;
  (void)RCC->AHB1ENR;
}

void set_mode(Pin p, uint32_t mode, Pull pull, Speed speed, bool open_drain) {
  enable_clock(p);
  GPIO_TypeDef* g = port(p);
  const uint32_t s2 = p.num * 2U;
  g->OSPEEDR =
      (g->OSPEEDR & ~(3U << s2)) | (static_cast<uint32_t>(speed) << s2);
  g->OTYPER = (g->OTYPER & ~(1U << p.num)) | (open_drain ? 1U << p.num : 0U);
  g->PUPDR = (g->PUPDR & ~(3U << s2)) | (static_cast<uint32_t>(pull) << s2);
  if (mode == 2U) {
    volatile uint32_t& afr = g->AFR[p.num >> 3];
    const uint32_t s4 = (p.num & 7U) * 4U;
    afr = (afr & ~(0xFU << s4)) | (static_cast<uint32_t>(p.af) << s4);
  }
  g->MODER = (g->MODER & ~(3U << s2)) | (mode << s2);
}

}  // namespace

void output(Pin p, bool level, Speed speed) {
  if (!p.valid()) return;
  write(p, level);
  set_mode(p, 1U, Pull::none, speed, false);
}

void alternate(Pin p, Pull pull, Speed speed, bool open_drain) {
  if (p.valid()) set_mode(p, 2U, pull, speed, open_drain);
}

void input(Pin p, Pull pull) {
  if (p.valid()) set_mode(p, 0U, pull, Speed::low, false);
}

void analog(Pin p) {
  if (p.valid()) set_mode(p, 3U, Pull::none, Speed::low, false);
}

void write(Pin p, bool level) {
  if (!p.valid()) return;
  enable_clock(p);
  port(p)->BSRR = level ? (1U << p.num) : (1U << (p.num + 16U));
}

bool read(Pin p) { return p.valid() && (port(p)->IDR & (1U << p.num)) != 0; }

}  // namespace mucore::stm32f4::gpio

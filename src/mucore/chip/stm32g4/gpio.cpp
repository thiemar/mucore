// STM32G4 GPIO, EXTI, and HAL GPIO wrappers.
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"

namespace mucore::stm32g4::gpio {

namespace {

void (*exti_callbacks[16])() = {};

uint32_t port_index(GPIO_TypeDef* port) {
  if (port == GPIOA) return 0;
  if (port == GPIOB) return 1;
  if (port == GPIOC) return 2;
  if (port == GPIOD) return 3;
  if (port == GPIOE) return 4;
  if (port == GPIOF) return 5;
#if defined(GPIOG)
  if (port == GPIOG) return 6;
#endif
  return 0;
}

void dispatch_exti(uint8_t first, uint8_t last) {
  const uint32_t pr = EXTI->PR1;
  for (uint8_t line = first; line <= last; line++) {
    const uint32_t bit = 1U << line;
    if (pr & bit) {
      EXTI->PR1 = bit;
      if (exti_callbacks[line]) exti_callbacks[line]();
    }
  }
}

void exti0_isr() { dispatch_exti(0, 0); }
void exti1_isr() { dispatch_exti(1, 1); }
void exti2_isr() { dispatch_exti(2, 2); }
void exti3_isr() { dispatch_exti(3, 3); }
void exti4_isr() { dispatch_exti(4, 4); }
void exti9_5_isr() { dispatch_exti(5, 9); }
void exti15_10_isr() { dispatch_exti(10, 15); }

void set_mode(Pin p, uint32_t mode, Pull pull, Speed speed, bool open_drain) {
  enable_port(p.port);
  const uint32_t shift2 = static_cast<uint32_t>(p.num) * 2U;
  p.port->PUPDR = (p.port->PUPDR & ~(3U << shift2)) |
                  (static_cast<uint32_t>(pull) << shift2);
  p.port->OSPEEDR = (p.port->OSPEEDR & ~(3U << shift2)) |
                    (static_cast<uint32_t>(speed) << shift2);
  if (open_drain) {
    p.port->OTYPER |= (1U << p.num);
  } else {
    p.port->OTYPER &= ~(1U << p.num);
  }
  // Last, so that an open-drain pin never drives push-pull for a moment.
  p.port->MODER = (p.port->MODER & ~(3U << shift2)) | (mode << shift2);
}

}  // namespace

void enable_port(GPIO_TypeDef* port) {
  RCC->AHB2ENR |= (1U << port_index(port));
  (void)RCC->AHB2ENR;
}

void output(Pin p, bool initial_high, Speed speed) {
  if (!p.valid()) return;
  enable_port(p.port);
  write(p, initial_high);
  set_mode(p, 1U, Pull::none, speed, false);
}

void input(Pin p, Pull pull) {
  if (p.valid()) set_mode(p, 0U, pull, Speed::low, false);
}

void analog(Pin p) {
  if (p.valid()) set_mode(p, 3U, Pull::none, Speed::low, false);
}

void alternate(Pin p, Pull pull, Speed speed, bool open_drain) {
  if (!p.valid()) return;
  enable_port(p.port);
  const uint32_t reg = p.num >> 3;
  const uint32_t shift4 = (p.num & 7U) * 4U;
  p.port->AFR[reg] = (p.port->AFR[reg] & ~(0xFU << shift4)) |
                     (static_cast<uint32_t>(p.af) << shift4);
  set_mode(p, 2U, pull, speed, open_drain);
}

void write(Pin p, bool high) {
  if (!p.valid()) return;
  p.port->BSRR = high ? (1U << p.num) : (1U << (p.num + 16U));
}

bool read(Pin p) { return p.valid() && (p.port->IDR & (1U << p.num)) != 0; }

void attach_exti(Pin p, Edge edge, void (*callback)(), uint8_t nvic_priority) {
  if (!p.valid() || p.num >= 16) return;
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
  (void)RCC->APB2ENR;

  const uint32_t idx = p.num / 4U;
  const uint32_t shift = (p.num % 4U) * 4U;
  SYSCFG->EXTICR[idx] =
      (SYSCFG->EXTICR[idx] & ~(0xFU << shift)) | (port_index(p.port) << shift);

  const uint32_t bit = 1U << p.num;
  EXTI->IMR1 &= ~bit;
  EXTI->EMR1 &= ~bit;
  if (edge == Edge::rising || edge == Edge::both)
    EXTI->RTSR1 |= bit;
  else
    EXTI->RTSR1 &= ~bit;
  if (edge == Edge::falling || edge == Edge::both)
    EXTI->FTSR1 |= bit;
  else
    EXTI->FTSR1 &= ~bit;

  exti_callbacks[p.num] = callback;
  EXTI->PR1 = bit;
  EXTI->IMR1 |= bit;

  int irqn = EXTI15_10_IRQn;
  irq::Handler isr = exti15_10_isr;
  if (p.num == 0) {
    irqn = EXTI0_IRQn;
    isr = exti0_isr;
  } else if (p.num == 1) {
    irqn = EXTI1_IRQn;
    isr = exti1_isr;
  } else if (p.num == 2) {
    irqn = EXTI2_IRQn;
    isr = exti2_isr;
  } else if (p.num == 3) {
    irqn = EXTI3_IRQn;
    isr = exti3_isr;
  } else if (p.num == 4) {
    irqn = EXTI4_IRQn;
    isr = exti4_isr;
  } else if (p.num <= 9) {
    irqn = EXTI9_5_IRQn;
    isr = exti9_5_isr;
  }

  irq::attach(irqn, isr, nvic_priority);
}

}  // namespace mucore::stm32g4::gpio

namespace mucore::stm32g4 {

GpioOutput::GpioOutput(Pin pin, bool initial_high, gpio::Speed speed)
    : pin_(pin), initial_(initial_high), speed_(speed) {}

void GpioOutput::init() { gpio::output(pin_, initial_, speed_); }
void GpioOutput::write(bool high) { gpio::write(pin_, high); }

GpioInput::GpioInput(Pin pin, gpio::Pull pull) : pin_(pin), pull_(pull) {}
void GpioInput::init() { gpio::input(pin_, pull_); }
bool GpioInput::read() const { return gpio::read(pin_); }

}  // namespace mucore::stm32g4

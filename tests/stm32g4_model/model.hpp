// A model of the STM32G431's DMA, DMAMUX, SPI1, USART1, GPIOA and NVIC, enough
// to run the STM32G4 drivers on the host as they are. Every register access
// lets it advance by a step, in which each unit may do one thing and a pending
// interrupt may be taken, so interrupts and DMA fall between any two accesses.
//
// It aborts on accesses that RM0440 rules out: a channel set up while enabled,
// steps out of order, a baud rate changed while the port runs, or CS released
// before the last bit.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <random>
#include <vector>

#include "mucore/chip/stm32g4/chip.hpp"

namespace model {

struct Frame {
  unsigned cs = 0;  // the PA pin that selected the device
  std::vector<uint8_t> mosi;
};

struct State {
  std::mt19937 rng{1};
  uint64_t steps = 0;
  // One step in this many takes a pending interrupt.
  unsigned irq_latency = 3;
  // A DMA request is served after fewer steps than this.
  unsigned dma_latency = 2;
  // Steps that a memory barrier takes, for a driver interrupted in between.
  unsigned barrier_steps = 1;

  // SPI1: what the devices send back, and what each frame sent them.
  unsigned spi_byte_steps = 6;
  bool spi_stalled = false;
  std::deque<uint8_t> miso;
  std::vector<Frame> frames;
  uint32_t cs_pins = 0;    // PA pins that are chip selects
  bool may_abort = false;  // a transfer may be cut off, and lose bytes

  // USART1: bytes on their way in, and all that went out.
  unsigned uart_byte_steps = 8;
  std::deque<uint8_t> uart_in;
  std::vector<uint8_t> uart_out;
  bool uart_shifting = false;

  // The DMA request whose next transfer fails, or 0.
  uint32_t dma_fault = 0;

  uint32_t interrupts = 0;
  unsigned priority = 256;  // of what runs now; 256 is main()
};

extern State state;

// Fresh registers and state.
void reset(uint32_t seed);
void run(uint32_t steps);
// What irq::attach() gave an interrupt line, or nullptr.
void (*handler(int irqn))();
// Run f as an interrupt of this priority would run.
template <typename F>
void at_priority(unsigned priority, F&& f) {
  const unsigned old = state.priority;
  state.priority = priority;
  f();
  state.priority = old;
}
[[noreturn]] void fail(const char* what);

}  // namespace model

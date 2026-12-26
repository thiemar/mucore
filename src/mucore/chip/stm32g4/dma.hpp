// STM32G4 DMA channels, and the peripheral requests that DMAMUX routes to them
// (RM0440 sections 12 and 13).
#pragma once

#include <cstdint>

#include "mucore/chip/stm32g4/chip.hpp"

namespace mucore::stm32g4 {

// One channel of DMA1 or DMA2, both counted from 1. Every channel can serve
// every peripheral, but only one at a time.
struct DmaChannel {
  uint8_t controller;
  uint8_t channel;
};

namespace dma {

// The STM32G411xB, G431 and G441 have six channels in each controller.
#if defined(DMA1_Channel8)
inline constexpr uint8_t channels = 8;
#else
inline constexpr uint8_t channels = 6;
#endif

constexpr bool exists(DmaChannel c) {
  return (c.controller == 1U || c.controller == 2U) && c.channel >= 1U &&
         c.channel <= channels;
}

constexpr uint32_t channel_base(DmaChannel c) {
  const uint32_t base = c.controller == 1U ? DMA1_BASE : DMA2_BASE;
  return base + 0x08U + 0x14U * (c.channel - 1U);
}

// DMA2's part of DMAMUX begins at the same address on every device, although
// its channels are numbered from 6 on some and from 8 on others.
constexpr uint32_t mux_base(DmaChannel c) {
  const uint32_t base = DMAMUX1_BASE;
  return base + (c.controller == 1U ? 0U : 0x20U) + 0x04U * (c.channel - 1U);
}

constexpr int irqn(DmaChannel c) {
  if (c.controller == 1U) return c.channel <= 7U ? 10 + c.channel : 96;
  return c.channel <= 5U ? 55 + c.channel : 91 + c.channel;
}

// A channel's events, as flags() returns them.
inline constexpr uint32_t flag_complete = DMA_ISR_TCIF1;
inline constexpr uint32_t flag_error = DMA_ISR_TEIF1;

inline DMA_Channel_TypeDef* regs(DmaChannel c) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<DMA_Channel_TypeDef*>(uintptr_t{channel_base(c)});
}

// Turn the controller on and give the channel to a request (RM0440 table 93).
void open(DmaChannel c, uint32_t request);
uint32_t flags(DmaChannel c);
// Leaves the channel's global flag alone: clearing that one can keep an error
// from stopping the channel (ES0431 section 2.3.1).
void clear_flags(DmaChannel c, uint32_t which);
// Disable the channel and clear its flags, as setting it up again requires.
void stop(DmaChannel c);

// A register's or a buffer's address as the DMA registers take it.
inline uint32_t address(const volatile void* p) {
  return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p));
}

}  // namespace dma

}  // namespace mucore::stm32g4

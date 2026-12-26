#include "mucore/chip/stm32g4/dma.hpp"

namespace mucore::stm32g4::dma {

static_assert(channel_base({1, 1}) == DMA1_Channel1_BASE &&
              channel_base({1, 6}) == DMA1_Channel6_BASE &&
              channel_base({2, 1}) == DMA2_Channel1_BASE &&
              channel_base({2, 6}) == DMA2_Channel6_BASE);
static_assert(mux_base({1, 1}) == DMAMUX1_Channel0_BASE &&
              mux_base({1, 6}) == DMAMUX1_Channel5_BASE);
static_assert(irqn({1, 1}) == DMA1_Channel1_IRQn &&
              irqn({1, 6}) == DMA1_Channel6_IRQn &&
              irqn({2, 1}) == DMA2_Channel1_IRQn &&
              irqn({2, 5}) == DMA2_Channel5_IRQn &&
              irqn({2, 6}) == DMA2_Channel6_IRQn);
#if defined(DMA1_Channel8)
static_assert(channel_base({1, 8}) == DMA1_Channel8_BASE &&
              channel_base({2, 8}) == DMA2_Channel8_BASE);
static_assert(mux_base({2, 1}) == DMAMUX1_Channel8_BASE &&
              mux_base({2, 8}) == DMAMUX1_Channel15_BASE);
static_assert(irqn({1, 7}) == DMA1_Channel7_IRQn &&
              irqn({1, 8}) == DMA1_Channel8_IRQn &&
              irqn({2, 7}) == DMA2_Channel7_IRQn &&
              irqn({2, 8}) == DMA2_Channel8_IRQn);
#else
static_assert(mux_base({2, 1}) == DMAMUX1_Channel6_BASE &&
              mux_base({2, 6}) == DMAMUX1_Channel11_BASE);
#endif

namespace {

DMA_TypeDef* controller(DmaChannel c) {
  return c.controller == 1U ? DMA1 : DMA2;
}

// Each channel has four flags in ISR and IFCR.
uint32_t shift(DmaChannel c) { return 4U * (c.channel - 1U); }

}  // namespace

void open(DmaChannel c, uint32_t request) {
  RCC->AHB1ENR |=
      RCC_AHB1ENR_DMAMUX1EN |
      (c.controller == 1U ? RCC_AHB1ENR_DMA1EN : RCC_AHB1ENR_DMA2EN);
  (void)RCC->AHB1ENR;
  stop(c);
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  auto* mux = reinterpret_cast<DMAMUX_Channel_TypeDef*>(uintptr_t{mux_base(c)});
  mux->CCR = request;
}

uint32_t flags(DmaChannel c) {
  return (controller(c)->ISR >> shift(c)) & (flag_complete | flag_error);
}

void clear_flags(DmaChannel c, uint32_t which) {
  controller(c)->IFCR = which << shift(c);
}

void stop(DmaChannel c) {
  regs(c)->CCR = 0;
  clear_flags(c, DMA_IFCR_CTCIF1 | DMA_IFCR_CHTIF1 | DMA_IFCR_CTEIF1);
}

}  // namespace mucore::stm32g4::dma

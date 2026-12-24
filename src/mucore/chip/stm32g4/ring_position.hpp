// How far a circular DMA channel has come, kept free of register access so that
// it can be tested on the host.
#pragma once

#include <cstdint>

namespace mucore::stm32g4 {

// Items moved since the channel started, modulo 2^32, round a ring of `size`
// (a power of two). `turns` is the number of completed turns counted so far,
// `left` the channel's CNDTR, and `uncounted` whether the channel has flagged a
// turn that `turns` leaves out. Read `left` before the flag. If the ring turned
// between the two, `left` still belongs to the end of the flagged turn.
constexpr uint32_t ring_position(uint32_t turns, uint32_t left, bool uncounted,
                                 uint32_t size) {
  const uint32_t in_turn = size - left;
  const uint32_t extra = (uncounted && in_turn < size / 2U) ? 1U : 0U;
  return (turns + extra) * size + in_turn;
}

}  // namespace mucore::stm32g4

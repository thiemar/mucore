// PLL settings shared by the STM32 clock drivers.
#pragma once

#include <cstdint>

namespace mucore::stm32_common {

// Input divider that keeps the PLL's reference at or below the one planned for
// the external oscillator when the internal one has to stand in for it. Rounds
// up, so that a ratio with a remainder slows the core down and never overclocks
// it.
constexpr uint32_t fallback_pll_m(uint32_t internal_hz, uint32_t hse_hz,
                                  uint32_t pll_m) {
  if (hse_hz == 0U) return pll_m;
  const uint64_t scaled = static_cast<uint64_t>(internal_hz) * pll_m;
  return static_cast<uint32_t>((scaled + hse_hz - 1U) / hse_hz);
}

}  // namespace mucore::stm32_common

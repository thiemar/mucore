// GD32E23x user manual, section 4.3 (reset and clock control registers).
#pragma once

#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"

namespace mucore::gd32e230::detail {

template <uintptr_t Base>
inline volatile uint32_t& reg32(uintptr_t byte_offset = 0U) {
  static_assert((Base & 3U) == 0U);
  // Base is a fixed hardware address from the GD32E23x memory map.
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<volatile uint32_t*>(Base)[byte_offset / 4U];
}

inline constexpr uintptr_t rcu_base = 0x40021000U;

inline void reset_apb(bool apb2, uint32_t mask) {
  auto& enable = reg32<rcu_base>(apb2 ? 0x18U : 0x1CU);
  auto& reset = reg32<rcu_base>(apb2 ? 0x0CU : 0x10U);
  irq::with_ceiling(irq::prio_device, [&] {
    enable |= mask;
    (void)static_cast<uint32_t>(enable);
    reset |= mask;
    reset &= ~mask;
  });
}

}  // namespace mucore::gd32e230::detail

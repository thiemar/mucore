// STM32G4 flash page numbering (RM0440, flash memory organization), kept free
// of register access so that it can be tested on the host.
#pragma once

#include <cstdint>

namespace mucore::stm32g4 {

struct FlashPage {
  uint32_t number;  // FLASH_CR.PNB
  bool bank2;       // FLASH_CR.BKER
};

// `index` counts 2 KiB pages from 0x08000000. On dual-bank parts bank 2 starts
// at 0x08040000 (index 128) whatever the flash size, so smaller parts have a
// gap before it, and numbers its pages from zero.
constexpr FlashPage flash_page(uint32_t index, bool dual_bank) {
  constexpr uint32_t bank2_index = 0x40000U / 2048U;
  if (dual_bank && index >= bank2_index) return {index - bank2_index, true};
  return {index, false};
}

}  // namespace mucore::stm32g4

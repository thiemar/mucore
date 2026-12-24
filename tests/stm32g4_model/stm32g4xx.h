// Stands in for ST's stm32g4xx.h so that the STM32G4 drivers run on the host.
// stm32g431xx_model.h is ST's stm32g431xx.h with every 32-bit register turned
// into a ModelReg (see tests/CMakeLists.txt); it includes core_cm4.h below.
#pragma once

#include <cstdint>

// A register that tells the model of every access.
class ModelReg {
 public:
  operator uint32_t() const;  // NOLINT(google-explicit-constructor)
  void operator=(uint32_t v);
  void operator|=(uint32_t v) { *this = *this | v; }
  void operator&=(uint32_t v) { *this = *this & v; }

  uint32_t raw;  // for the model itself
};
static_assert(sizeof(ModelReg) == 4);

#include "stm32g431xx_model.h"

extern uint32_t SystemCoreClock;

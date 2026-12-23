// STM32G4 USART and LPUART baud rate divider (RM0440), kept free of register
// access so that it can be tested on the host.
#pragma once

#include <cstdint>

namespace mucore::stm32g4 {

struct UartDivider {
  uint32_t presc;  // USART_PRESC.PRESCALER
  uint32_t brr;    // USART_BRR; 0 when the rate is out of range
};

// The smallest prescaler whose divider fits BRR: 16 bits on a USART (16x
// oversampling), 20 bits on an LPUART, which counts in 1/256 of a clock.
constexpr UartDivider uart_divider(uint32_t pclk_hz, uint32_t baud,
                                   bool lpuart) {
  constexpr uint32_t prescalers[] = {1U,  2U,  4U,  6U,  8U,   10U,
                                     12U, 16U, 32U, 64U, 128U, 256U};
  const uint32_t min_brr = lpuart ? 0x300U : 16U;
  const uint32_t max_brr = lpuart ? 0xFFFFFU : 0xFFFFU;
  if (baud == 0U) return {0U, 0U};
  const uint64_t scaled = static_cast<uint64_t>(pclk_hz) * (lpuart ? 256U : 1U);
  uint32_t code = 0;
  for (const uint32_t div : prescalers) {
    const uint64_t clocks = static_cast<uint64_t>(div) * baud;
    const uint64_t brr = (scaled + clocks / 2U) / clocks;
    if (brr < min_brr) break;
    if (brr <= max_brr) return {code, static_cast<uint32_t>(brr)};
    code++;
  }
  return {0U, 0U};
}

}  // namespace mucore::stm32g4

// Exact CAN nominal bit-timing solver shared across STM32 CAN drivers (bxCAN
// and FDCAN).
#pragma once

#include <cstdint>

namespace mucore::can {

struct BitTiming {
  uint16_t brp = 1;  // prescaler (1..1024 for bxCAN, 1..512 for FDCAN)
  uint8_t ts1 = 1;  // time segment 1 in time quanta (1..16 bxCAN, 1..256 FDCAN)
  uint8_t ts2 = 1;  // time segment 2 in time quanta (1..8 bxCAN, 1..128 FDCAN)
  uint8_t sjw = 1;  // synchronization jump width (1..4 bxCAN, 1..128 FDCAN)
};

// Find the largest time-quanta count in [min_tq..max_tq] dividing kernel_clk_hz
// exactly, placing the sample point as close as possible to 87.5%.
constexpr bool compute_bit_timing(uint32_t kernel_clk_hz, uint32_t bitrate,
                                  BitTiming& out, uint32_t min_tq = 8U,
                                  uint32_t max_tq = 25U,
                                  uint32_t max_brp = 1024U,
                                  uint32_t max_ts1 = 16U, uint32_t max_ts2 = 8U,
                                  uint32_t max_sjw = 1U) {
  if (bitrate == 0U || kernel_clk_hz == 0U || min_tq < 3U || max_tq < min_tq ||
      max_sjw == 0U) {
    return false;
  }
  for (uint32_t tq = max_tq; tq >= min_tq; tq--) {
    const uint32_t per = bitrate * tq;
    if (per == 0U || (kernel_clk_hz % per) != 0U) continue;
    const uint32_t brp = kernel_clk_hz / per;
    if (brp == 0U || brp > max_brp) continue;
    uint32_t ts1 = (tq * 7U + 4U) / 8U - 1U;
    if (ts1 < 1U) ts1 = 1U;
    if (ts1 > max_ts1) ts1 = max_ts1;
    uint32_t ts2 = tq - 1U - ts1;
    if (ts2 < 1U) {
      ts2 = 1U;
      ts1 = tq - 2U;
    }
    if (ts1 < 1U || ts1 > max_ts1 || ts2 > max_ts2) continue;
    const uint32_t sjw = ts2 < max_sjw ? ts2 : max_sjw;
    out.brp = static_cast<uint16_t>(brp);
    out.ts1 = static_cast<uint8_t>(ts1);
    out.ts2 = static_cast<uint8_t>(ts2);
    out.sjw = static_cast<uint8_t>(sjw);
    return true;
  }
  return false;
}

}  // namespace mucore::can

// Portable SJA1000 PeliCAN / ESP32-C3 TWAI frame, bit-timing, and acceptance
// filter encoding helpers (host-testable without target headers).
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "mucore/core/can_timing.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::esp32c3::twai_codec {

struct RawFrame {
  uint8_t bytes[13]{};
  uint8_t count = 0;  // 3..11 (std) or 5..13 (ext)
};

struct RawFilter {
  uint8_t acr[4]{};
  uint8_t amr[4]{};  // SJA1000 polarity: 0 = must match, 1 = don't care
};

// Encode a CanFrame into SJA1000 PeliCAN TX buffer bytes [0..12].
constexpr RawFrame encode_frame(const hal::CanFrame& f) {
  RawFrame r{};
  const uint8_t dlc = f.len > 8U ? 8U : f.len;
  uint8_t fi = dlc & 0x0FU;
  if (f.extended) fi |= 0x80U;
  if (f.remote) fi |= 0x40U;
  r.bytes[0] = fi;

  uint8_t data_off = 0U;
  if (f.extended) {
    const uint32_t id = f.id & 0x1FFFFFFFU;
    r.bytes[1] = static_cast<uint8_t>((id >> 21) & 0xFFU);
    r.bytes[2] = static_cast<uint8_t>((id >> 13) & 0xFFU);
    r.bytes[3] = static_cast<uint8_t>((id >> 5) & 0xFFU);
    r.bytes[4] = static_cast<uint8_t>((id & 0x1FU) << 3);
    data_off = 5U;
  } else {
    const uint32_t id = f.id & 0x7FFU;
    r.bytes[1] = static_cast<uint8_t>((id >> 3) & 0xFFU);
    r.bytes[2] = static_cast<uint8_t>((id & 0x07U) << 5);
    data_off = 3U;
  }

  const uint8_t payload_len = f.remote ? 0U : dlc;
  for (uint8_t i = 0; i < payload_len; i++) {
    r.bytes[data_off + i] = f.data[i];
  }
  r.count = static_cast<uint8_t>(data_off + payload_len);
  return r;
}

// Decode SJA1000 PeliCAN RX buffer bytes [0..12] into a CanFrame.
constexpr hal::CanFrame decode_frame(const uint8_t bytes[13], uint64_t ts_us) {
  hal::CanFrame f{};
  const uint8_t fi = bytes[0];
  f.extended = (fi & 0x80U) != 0U;
  f.remote = (fi & 0x40U) != 0U;
  const uint8_t dlc = fi & 0x0FU;
  f.len = dlc > 8U ? 8U : dlc;
  f.ts_us = ts_us;

  uint8_t data_off = 0U;
  if (f.extended) {
    f.id = (static_cast<uint32_t>(bytes[1]) << 21) |
           (static_cast<uint32_t>(bytes[2]) << 13) |
           (static_cast<uint32_t>(bytes[3]) << 5) |
           (static_cast<uint32_t>(bytes[4]) >> 3);
    data_off = 5U;
  } else {
    f.id = (static_cast<uint32_t>(bytes[1]) << 3) |
           (static_cast<uint32_t>(bytes[2]) >> 5);
    data_off = 3U;
  }

  if (!f.remote) {
    for (uint8_t i = 0; i < f.len; i++) {
      f.data[i] = bytes[data_off + i];
    }
  }
  return f;
}

// Compute ESP32-C3 TWAI bit timing from APB clock (TWAI prescaler divides
// APB/2 by brp in [1..8192], with tseg1 in [1..16], tseg2 in [1..8], sjw in
// [1..4]).
constexpr bool compute_timing(uint32_t apb_hz, uint32_t bitrate,
                              can::BitTiming& out) {
  return can::compute_bit_timing(apb_hz / 2U, bitrate, out, 8U, 25U, 8192U, 16U,
                                 8U, 4U);
}

// Encode ESP32-C3 TWAI BTR0 register (bits 12:0 = brp-1, bits 15:14 = sjw-1).
constexpr uint32_t encode_btr0(const can::BitTiming& t) {
  return ((static_cast<uint32_t>(t.sjw - 1U) & 0x3U) << 14) |
         (static_cast<uint32_t>(t.brp - 1U) & 0x1FFFU);
}

// Encode ESP32-C3 TWAI BTR1 register (bits 3:0 = ts1-1, bits 6:4 = ts2-1).
constexpr uint32_t encode_btr1(const can::BitTiming& t) {
  return ((static_cast<uint32_t>(t.ts2 - 1U) & 0x7U) << 4) |
         (static_cast<uint32_t>(t.ts1 - 1U) & 0xFU);
}

// Compute the tightest SJA1000 single 32-bit extended-ID hardware acceptance
// filter covering all entries in filters[0..count-1].
// Passing count == 0 accepts all frames.
constexpr RawFilter encode_covering_filter(const hal::CanFilter* filters,
                                           size_t count) {
  RawFilter rf{};
  if (filters == nullptr || count == 0U) {
    rf.amr[0] = 0xFFU;
    rf.amr[1] = 0xFFU;
    rf.amr[2] = 0xFFU;
    rf.amr[3] = 0xFFU;
    return rf;
  }

  // A bit position can only be enforced in hardware if every filter constrains
  // it AND every filter requires the same bit value.
  uint32_t common_mask = 0x1FFFFFFFU;
  for (size_t i = 0; i < count; i++) {
    common_mask &= (filters[i].mask & 0x1FFFFFFFU);
  }
  uint32_t diff_bits = 0U;
  const uint32_t ref_id = filters[0].id & 0x1FFFFFFFU;
  for (size_t i = 1; i < count; i++) {
    diff_bits |= ((filters[i].id & 0x1FFFFFFFU) ^ ref_id) & common_mask;
  }
  const uint32_t must_match = common_mask & ~diff_bits;
  const uint32_t code = ref_id & must_match;
  // SJA1000 AMR: 0 = must match, 1 = don't care.
  const uint32_t amr_id = (~must_match) & 0x1FFFFFFFU;

  rf.acr[0] = static_cast<uint8_t>((code >> 21) & 0xFFU);
  rf.acr[1] = static_cast<uint8_t>((code >> 13) & 0xFFU);
  rf.acr[2] = static_cast<uint8_t>((code >> 5) & 0xFFU);
  // Bit 2 = RTR (0 for data frames), bits 1:0 unused -> masked as don't care.
  rf.acr[3] = static_cast<uint8_t>((code & 0x1FU) << 3);

  rf.amr[0] = static_cast<uint8_t>((amr_id >> 21) & 0xFFU);
  rf.amr[1] = static_cast<uint8_t>((amr_id >> 13) & 0xFFU);
  rf.amr[2] = static_cast<uint8_t>((amr_id >> 5) & 0xFFU);
  // Require RTR == 0 (bit 2 = 0 in AMR) for extended DroneCAN data filters;
  // bits 1:0 = don't care (0x03).
  rf.amr[3] = static_cast<uint8_t>(((amr_id & 0x1FU) << 3) | 0x03U);
  return rf;
}

// Exact software post-filter for multi-filter configurations (count == 0
// accepts all frames).
constexpr bool matches_filters(const hal::CanFrame& f,
                               const hal::CanFilter* filters, size_t count) {
  if (filters == nullptr || count == 0U) return true;
  if (!f.extended || f.remote) return false;
  for (size_t i = 0; i < count; i++) {
    if ((f.id & filters[i].mask) == (filters[i].id & filters[i].mask)) {
      return true;
    }
  }
  return false;
}

}  // namespace mucore::esp32c3::twai_codec

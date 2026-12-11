// Host unit tests for ESP32-C3 TWAI (SJA1000 PeliCAN) frame codec, 13-bit BRP
// bit-timing encoder, and single-32-bit covering acceptance filter.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mucore/chip/esp32c3/twai_codec.hpp"

using namespace mucore::esp32c3::twai_codec;
using mucore::hal::CanFilter;
using mucore::hal::CanFrame;

namespace {

bool hw_filter_accepts_ext(const RawFilter& rf, uint32_t id, bool rtr = false) {
  const uint8_t bytes[4] = {
      static_cast<uint8_t>((id >> 21) & 0xFFU),
      static_cast<uint8_t>((id >> 13) & 0xFFU),
      static_cast<uint8_t>((id >> 5) & 0xFFU),
      static_cast<uint8_t>(((id & 0x1FU) << 3) | (rtr ? 0x04U : 0x00U)),
  };
  for (int i = 0; i < 4; i++) {
    if (((bytes[i] ^ rf.acr[i]) & static_cast<uint8_t>(~rf.amr[i])) != 0U) {
      return false;
    }
  }
  return true;
}

void test_frame_roundtrip() {
  // Extended 29-bit data frame (DroneCAN style).
  CanFrame ext{};
  ext.id = 0x1ABCDEF5U;
  ext.extended = true;
  ext.remote = false;
  ext.len = 8U;
  for (uint8_t i = 0; i < 8U; i++)
    ext.data[i] = static_cast<uint8_t>(0xA0U + i);

  const RawFrame r_ext = encode_frame(ext);
  assert(r_ext.count == 13U);
  assert((r_ext.bytes[0] & 0x80U) != 0U);
  assert((r_ext.bytes[0] & 0x40U) == 0U);
  assert((r_ext.bytes[0] & 0x0FU) == 8U);

  const CanFrame dec_ext = decode_frame(r_ext.bytes, 123456ULL);
  assert(dec_ext.extended);
  assert(!dec_ext.remote);
  assert(dec_ext.id == ext.id);
  assert(dec_ext.len == 8U);
  assert(dec_ext.ts_us == 123456ULL);
  assert(std::memcmp(dec_ext.data, ext.data, 8U) == 0);

  // Standard 11-bit frame with 3-byte payload.
  CanFrame std_f{};
  std_f.id = 0x7E5U;
  std_f.extended = false;
  std_f.remote = false;
  std_f.len = 3U;
  std_f.data[0] = 0x11U;
  std_f.data[1] = 0x22U;
  std_f.data[2] = 0x33U;

  const RawFrame r_std = encode_frame(std_f);
  assert(r_std.count == 6U);
  const CanFrame dec_std = decode_frame(r_std.bytes, 99ULL);
  assert(!dec_std.extended);
  assert(!dec_std.remote);
  assert(dec_std.id == 0x7E5U);
  assert(dec_std.len == 3U);
  assert(dec_std.data[0] == 0x11U && dec_std.data[1] == 0x22U &&
         dec_std.data[2] == 0x33U);

  // Remote frame carries DLC without payload bytes.
  CanFrame rtr{};
  rtr.id = 0x12345U;
  rtr.extended = true;
  rtr.remote = true;
  rtr.len = 4U;
  const RawFrame r_rtr = encode_frame(rtr);
  assert(r_rtr.count == 5U);
  const CanFrame dec_rtr = decode_frame(r_rtr.bytes, 7ULL);
  assert(dec_rtr.extended && dec_rtr.remote && dec_rtr.len == 4U &&
         dec_rtr.id == 0x12345U);
}

void test_bit_timing_and_btr_encoding() {
  constexpr uint32_t kApbHz = 80000000U;
  const uint32_t rates[] = {1000000U, 500000U, 250000U, 125000U, 50000U};
  for (uint32_t rate : rates) {
    mucore::can::BitTiming t{};
    assert(compute_timing(kApbHz, rate, t));
    const uint32_t tq = 1U + t.ts1 + t.ts2;
    assert((kApbHz / 2U) / (t.brp * tq) == rate);
    assert(t.brp >= 1U && t.brp <= 8192U);
    assert(t.ts1 >= 1U && t.ts1 <= 16U);
    assert(t.ts2 >= 1U && t.ts2 <= 8U);
    assert(t.sjw >= 1U && t.sjw <= 4U);

    const uint32_t btr0 = encode_btr0(t);
    const uint32_t btr1 = encode_btr1(t);
    assert((btr0 & 0x1FFFU) == static_cast<uint32_t>(t.brp - 1U));
    assert(((btr0 >> 14) & 0x3U) == static_cast<uint32_t>(t.sjw - 1U));
    assert((btr1 & 0xFU) == static_cast<uint32_t>(t.ts1 - 1U));
    assert(((btr1 >> 4) & 0x7U) == static_cast<uint32_t>(t.ts2 - 1U));
  }

  mucore::can::BitTiming bad{};
  assert(!compute_timing(kApbHz, 0U, bad));
  assert(!compute_timing(kApbHz, 10000000U, bad));
}

void test_covering_and_software_filters() {
  // Empty filter accepts everything.
  const RawFilter all = encode_covering_filter(nullptr, 0U);
  assert(all.amr[0] == 0xFFU && all.amr[1] == 0xFFU && all.amr[2] == 0xFFU &&
         all.amr[3] == 0xFFU);
  assert(hw_filter_accepts_ext(all, 0x0U));
  assert(hw_filter_accepts_ext(all, 0x1FFFFFFFU, true));

  // Two DroneCAN-style extended filters sharing common upper bits.
  const CanFilter filters[2] = {
      {0x10123400U, 0x1FFFFF00U},
      {0x10123500U, 0x1FFFFF00U},
  };
  const RawFilter cov = encode_covering_filter(filters, 2U);
  assert(hw_filter_accepts_ext(cov, 0x10123455U, false));
  assert(hw_filter_accepts_ext(cov, 0x101235AAU, false));
  // Unrelated ID rejected in hardware; RTR also rejected in hardware.
  assert(!hw_filter_accepts_ext(cov, 0x18123400U, false));
  assert(!hw_filter_accepts_ext(cov, 0x10123400U, true));

  // Exact software match check.
  CanFrame f1{};
  f1.extended = true;
  f1.id = 0x1012347FU;
  assert(matches_filters(f1, filters, 2U));

  CanFrame f2{};
  f2.extended = true;
  f2.id = 0x10123600U;  // differs outside the 2 exact filter IDs
  assert(!matches_filters(f2, filters, 2U));

  // Standard or remote frames rejected when extended filters are active.
  CanFrame f_std{};
  f_std.extended = false;
  f_std.id = 0x123U;
  assert(!matches_filters(f_std, filters, 2U));
}

}  // namespace

int main() {
  test_frame_roundtrip();
  test_bit_timing_and_btr_encoding();
  test_covering_and_software_filters();
  std::printf("test_esp32c3_twai_codec: OK\n");
  return 0;
}

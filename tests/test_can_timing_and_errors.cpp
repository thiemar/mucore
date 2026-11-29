#include "check.hpp"
#include "mucore/chip/stm32_common/bxcan_core.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/interfaces.hpp"

namespace {

class MockCanBus : public mucore::hal::CanBus {
 public:
  bool open(uint32_t rate, mucore::hal::CanMode mode) override {
    rate_ = rate;
    mode_ = mode;
    open_ = true;
    return true;
  }
  void close() override { open_ = false; }
  bool is_open() const override { return open_; }
  bool receive(mucore::hal::CanFrame&) override { return false; }
  bool send(const mucore::hal::CanFrame& frame, bool track_ts) override {
    last_tx_ = frame;
    last_track_ts_ = track_ts;
    tx_count_++;
    return true;
  }
  bool tx_idle() const override { return true; }
  uint32_t rx_dropped() const override { return dropped_; }
  bool error_warning() const override { return warning_; }
  uint32_t bitrate() const override { return rate_; }

  bool open_ = false;
  uint32_t rate_ = 1000000U;
  mucore::hal::CanMode mode_ = mucore::hal::CanMode::normal;
  uint32_t dropped_ = 0;
  bool warning_ = false;
  mucore::hal::CanFrame last_tx_{};
  bool last_track_ts_ = false;
  uint32_t tx_count_ = 0;
};

void test_can_bit_timing() {
  using namespace mucore;

  // STM32F3 (36/32 MHz) and STM32F4 (42/45/48 MHz) bxCAN timing.
  const uint32_t pclks[] = {36000000U, 32000000U, 42000000U, 45000000U,
                            48000000U};
  const uint32_t rates[] = {1000000U, 500000U, 250000U, 125000U};
  for (uint32_t pclk : pclks) {
    for (uint32_t rate : rates) {
      can::BitTiming t{};
      CHECK(
          can::compute_bit_timing(pclk, rate, t, 8U, 20U, 1024U, 16U, 8U, 1U));
      const uint32_t tq = 1U + t.ts1 + t.ts2;
      CHECK(static_cast<uint32_t>(t.brp) * tq * rate == pclk);
      CHECK(tq >= 8U && tq <= 20U);
      CHECK(t.ts1 >= 1U && t.ts1 <= 16U);
      CHECK(t.ts2 >= 1U && t.ts2 <= 8U);
      CHECK(t.sjw == 1U);
      const uint32_t sp_permille = ((1U + t.ts1) * 1000U) / tq;
      CHECK(sp_permille >= 750U && sp_permille <= 900U);
    }
  }

  // STM32H7 FDCAN kernel clocks: 25 MHz (H735G-DK -> 25 TQ @ 1M) & 8 MHz (Lucid
  // H7 -> 8 TQ @ 1M).
  const uint32_t hses[] = {25000000U, 8000000U};
  for (uint32_t hse : hses) {
    for (uint32_t rate : rates) {
      can::BitTiming t{};
      CHECK(can::compute_bit_timing(hse, rate, t, 8U, 25U, 512U, 256U, 128U,
                                    128U));
      const uint32_t tq = 1U + t.ts1 + t.ts2;
      CHECK(static_cast<uint32_t>(t.brp) * tq * rate == hse);
      CHECK(tq >= 8U && tq <= 25U);
      CHECK(t.sjw == t.ts2);
    }
  }

  // Invalid / unachievable inputs rejected cleanly.
  can::BitTiming bad{};
  CHECK(!can::compute_bit_timing(36000000U, 0U, bad));
  CHECK(!can::compute_bit_timing(0U, 1000000U, bad));
  CHECK(!can::compute_bit_timing(36000000U, 1000000U, bad, 2U, 20U));
  CHECK(!can::compute_bit_timing(36000000U, 1000000U, bad, 16U, 8U));
  CHECK(!can::compute_bit_timing(13000000U, 1000000U, bad, 8U, 12U));
}

void test_bxcan_register_encoding() {
  using namespace mucore;
  using namespace mucore::stm32_common::bxcan;

  // Extended data frame round-trip through TIR/RIR format.
  const uint32_t ext_id = 0x107D5501U;
  const uint32_t tir_ext = encode_tir(ext_id, true, false);
  CHECK((tir_ext & kTirTxrq) != 0U);
  CHECK((tir_ext & kTirIde) != 0U);
  CHECK((tir_ext & kTirRtr) == 0U);
  uint32_t dec_id = 0;
  bool dec_ext = false;
  bool dec_rtr = false;
  decode_rir(tir_ext & ~kTirTxrq, dec_id, dec_ext, dec_rtr);
  CHECK(dec_id == ext_id);
  CHECK(dec_ext);
  CHECK(!dec_rtr);

  // Standard remote frame round-trip.
  const uint32_t std_id = 0x5A3U;
  const uint32_t tir_std = encode_tir(std_id, false, true);
  CHECK((tir_std & kTirIde) == 0U);
  CHECK((tir_std & kTirRtr) != 0U);
  decode_rir(tir_std & ~kTirTxrq, dec_id, dec_ext, dec_rtr);
  CHECK(dec_id == std_id);
  CHECK(!dec_ext);
  CHECK(dec_rtr);

  // Filter register encoding requires IDE=1 and RTR=0.
  const auto f = hal::CanFilter::dronecan_service_request(42U, 1U);
  const uint32_t fr1 = encode_filter_id(f.id);
  const uint32_t fr2 = encode_filter_mask(f.mask);
  const uint32_t match_rir = encode_tir((16U << 24) | (1U << 16) | (1U << 15) |
                                            (42U << 8) | 0x80U | 127U,
                                        true, false) &
                             ~kTirTxrq;
  const uint32_t std_rir = encode_tir(0x123U, false, false) & ~kTirTxrq;
  const uint32_t rtr_rir = match_rir | kTirRtr;
  CHECK((match_rir & fr2) == (fr1 & fr2));
  CHECK((std_rir & fr2) != (fr1 & fr2));
  CHECK((rtr_rir & fr2) != (fr1 & fr2));

  // BTR encoding for normal, listen_only, and loopback modes.
  can::BitTiming t{};
  CHECK(can::compute_bit_timing(45000000U, 1000000U, t, 8U, 20U, 1024U, 16U, 8U,
                                1U));
  const uint32_t btr_norm = encode_btr(t, hal::CanMode::normal);
  const uint32_t btr_silm = encode_btr(t, hal::CanMode::listen_only);
  const uint32_t btr_lbkm = encode_btr(t, hal::CanMode::loopback);
  CHECK((btr_norm & (kBtrSilm | kBtrLbkm)) == 0U);
  CHECK((btr_silm & kBtrSilm) != 0U && (btr_silm & kBtrLbkm) == 0U);
  CHECK((btr_lbkm & kBtrLbkm) != 0U && (btr_lbkm & kBtrSilm) == 0U);
}

void test_can_filters_and_wrappers() {
  using namespace mucore::hal;

  const auto svc = CanFilter::dronecan_service_request(42U, 1U);
  CHECK(svc.fifo == 1U);
  const uint32_t svc_req_id =
      (16U << 24) | (1U << 16) | (1U << 15) | (42U << 8) | 0x80U | 127U;
  const uint32_t svc_resp_id =
      (16U << 24) | (1U << 16) | (0U << 15) | (42U << 8) | 0x80U | 127U;
  const uint32_t other_dst_id =
      (16U << 24) | (1U << 16) | (1U << 15) | (43U << 8) | 0x80U | 127U;
  const uint32_t msg_same_bits =
      (16U << 24) | (1U << 16) | (1U << 15) | (42U << 8) | 127U;
  CHECK((svc_req_id & svc.mask) == (svc.id & svc.mask));
  CHECK((svc_resp_id & svc.mask) != (svc.id & svc.mask));
  CHECK((other_dst_id & svc.mask) != (svc.id & svc.mask));
  CHECK((msg_same_bits & svc.mask) != (svc.id & svc.mask));

  const auto msg = CanFilter::dronecan_message(1028U, 0U);
  CHECK(msg.fifo == 0U);
  const uint32_t sp_id = (16U << 24) | (1028U << 8) | 55U;
  const uint32_t st_id = (16U << 24) | (1029U << 8) | 55U;
  const uint32_t svc_with_1028 = (16U << 24) | (1028U << 8) | 0x80U | 55U;
  CHECK((sp_id & msg.mask) == (msg.id & msg.mask));
  CHECK((st_id & msg.mask) != (msg.id & msg.mask));
  CHECK((svc_with_1028 & msg.mask) != (msg.id & msg.mask));

  const auto any = CanFilter::accept_all(0U);
  CHECK((svc_req_id & any.mask) == (any.id & any.mask));
  CHECK((sp_id & any.mask) == (any.id & any.mask));
  CHECK((0x1FFFFFFFU & any.mask) == (any.id & any.mask));

  // Verify init() and transmit() convenience wrappers delegate to
  // open()/send().
  MockCanBus bus;
  CHECK(bus.init(500000U, true));
  CHECK(bus.is_open());
  CHECK(bus.bitrate() == 500000U);
  CHECK(bus.mode_ == CanMode::listen_only);
  const uint8_t payload[4] = {1, 2, 3, 4};
  CHECK(bus.transmit(sp_id, payload, 4, true));
  CHECK(bus.tx_count_ == 1U);
  CHECK(bus.last_tx_.id == sp_id);
  CHECK(bus.last_tx_.extended);
  CHECK(!bus.last_tx_.remote);
  CHECK(bus.last_tx_.len == 4U);
  CHECK(bus.last_tx_.data[3] == 4U);
  CHECK(bus.last_track_ts_);
  bus.close();
  CHECK(!bus.is_open());
}

void test_can_error_tracker() {
  using namespace mucore::hal;

  CanErrorTracker tracker(2000000ULL);
  tracker.reset(0U);
  CHECK(!tracker.poll(false, 0U, 100000ULL));

  CHECK(tracker.poll(true, 0U, 200000ULL));
  CHECK(!tracker.poll(false, 0U, 205000ULL));

  CHECK(tracker.poll(false, 1U, 1000000ULL));
  CHECK(tracker.poll(false, 1U, 2999999ULL));
  CHECK(!tracker.poll(false, 1U, 3000000ULL));

  CHECK(tracker.poll(false, 2U, 5000000ULL));
  CHECK(tracker.poll(false, 2U, 6500000ULL));
  CHECK(!tracker.poll(false, 2U, 7000000ULL));

  tracker.reset(0xFFFFFFFFU);
  CHECK(!tracker.poll(false, 0xFFFFFFFFU, 8000000ULL));
  CHECK(tracker.poll(false, 0U, 8100000ULL));
  CHECK(!tracker.poll(false, 0U, 10100000ULL));

  MockCanBus bus;
  bus.dropped_ = 5U;
  tracker.reset(bus.rx_dropped());
  CHECK(!tracker.poll(bus, 1000ULL));
  bus.warning_ = true;
  CHECK(tracker.poll(bus, 2000ULL));
  bus.warning_ = false;
  CHECK(!tracker.poll(bus, 3000ULL));
  bus.dropped_ = 6U;
  CHECK(tracker.poll(bus, 4000ULL));
  CHECK(!tracker.poll(bus, 2004000ULL));
}

}  // namespace

int main() {
  test_can_bit_timing();
  test_bxcan_register_encoding();
  test_can_filters_and_wrappers();
  test_can_error_tracker();
  return test::result();
}

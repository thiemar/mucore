#include "check.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/interfaces.hpp"

namespace {

class MockCanBus : public mucore::hal::CanBus {
 public:
  bool init(uint32_t rate, bool) override {
    rate_ = rate;
    return true;
  }
  bool receive(mucore::hal::CanFrame&) override { return false; }
  bool transmit(uint32_t, const uint8_t*, uint8_t, bool) override {
    return true;
  }
  bool tx_idle() const override { return true; }
  uint32_t rx_dropped() const override { return dropped_; }
  bool error_warning() const override { return warning_; }
  uint32_t bitrate() const override { return rate_; }

  uint32_t rate_ = 1000000U;
  uint32_t dropped_ = 0;
  bool warning_ = false;
};

void test_can_bit_timing() {
  using namespace mucore;

  // STM32F3 PCLK1 = 36 MHz (HSE), 32 MHz (HSI fallback), and STM32F4 42 MHz.
  const uint32_t pclks[] = {36000000U, 32000000U, 42000000U, 48000000U};
  const uint32_t rates[] = {1000000U, 500000U, 250000U, 125000U};
  for (uint32_t pclk : pclks) {
    for (uint32_t rate : rates) {
      can::BitTiming t{};
      CHECK(can::compute_bit_timing(pclk, rate, t));
      const uint32_t tq = 1U + t.ts1 + t.ts2;
      CHECK(static_cast<uint32_t>(t.brp) * tq * rate == pclk);
      CHECK(tq >= 8U && tq <= 20U);
      CHECK(t.ts1 >= 1U && t.ts1 <= 16U);
      CHECK(t.ts2 >= 1U && t.ts2 <= 8U);
      CHECK(t.sjw == 1U);
      // Sample point (1 + ts1) / tq should sit near 87.5% (within [75%, 90%]).
      const uint32_t sp_permille = ((1U + t.ts1) * 1000U) / tq;
      CHECK(sp_permille >= 750U && sp_permille <= 900U);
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

void test_can_filters() {
  using namespace mucore::hal;

  // Service request filter: matches only service=1, request=1, dst=node_id.
  const auto svc = CanFilter::dronecan_service_request(42U, 1U);
  CHECK(svc.fifo == 1U);
  const uint32_t svc_req_id =
      (16U << 24) | (1U << 16) | (1U << 15) | (42U << 8) | 0x80U | 127U;
  const uint32_t svc_resp_id =
      (16U << 24) | (1U << 16) | (0U << 15) | (42U << 8) | 0x80U | 127U;
  const uint32_t other_dst_id =
      (16U << 24) | (1U << 16) | (1U << 15) | (43U << 8) | 0x80U | 127U;
  const uint32_t msg_same_bits =
      (16U << 24) | (1U << 16) | (1U << 15) | (42U << 8) | 127U;  // service=0
  CHECK((svc_req_id & svc.mask) == (svc.id & svc.mask));
  CHECK((svc_resp_id & svc.mask) != (svc.id & svc.mask));
  CHECK((other_dst_id & svc.mask) != (svc.id & svc.mask));
  CHECK((msg_same_bits & svc.mask) != (svc.id & svc.mask));

  // Broadcast message filter: matches only service=0 and exact 16-bit DTID.
  const auto msg = CanFilter::dronecan_message(1028U, 0U);
  CHECK(msg.fifo == 0U);
  const uint32_t sp_id = (16U << 24) | (1028U << 8) | 55U;
  const uint32_t st_id = (16U << 24) | (1029U << 8) | 55U;
  const uint32_t svc_with_1028 = (16U << 24) | (1028U << 8) | 0x80U | 55U;
  CHECK((sp_id & msg.mask) == (msg.id & msg.mask));
  CHECK((st_id & msg.mask) != (msg.id & msg.mask));
  CHECK((svc_with_1028 & msg.mask) != (msg.id & msg.mask));

  // accept_all matches every 29-bit extended ID.
  const auto any = CanFilter::accept_all(0U);
  CHECK((svc_req_id & any.mask) == (any.id & any.mask));
  CHECK((sp_id & any.mask) == (any.id & any.mask));
  CHECK((0x1FFFFFFFU & any.mask) == (any.id & any.mask));
}

void test_can_error_tracker() {
  using namespace mucore::hal;

  CanErrorTracker tracker(2000000ULL);
  tracker.reset(0U);
  CHECK(!tracker.poll(false, 0U, 100000ULL));

  // Live controller error warning shows immediately and clears on recovery.
  CHECK(tracker.poll(true, 0U, 200000ULL));
  CHECK(!tracker.poll(false, 0U, 205000ULL));

  // A single RX drop flags error for 2 s, then clears cleanly.
  CHECK(tracker.poll(false, 1U, 1000000ULL));
  CHECK(tracker.poll(false, 1U, 2999999ULL));
  CHECK(!tracker.poll(false, 1U, 3000000ULL));

  // A second RX drop refreshes the hold window.
  CHECK(tracker.poll(false, 2U, 5000000ULL));
  CHECK(tracker.poll(false, 2U, 6500000ULL));
  CHECK(!tracker.poll(false, 2U, 7000000ULL));

  // reset() with non-zero baseline ignores historical drops prior to init.
  tracker.reset(0xFFFFFFFFU);
  CHECK(!tracker.poll(false, 0xFFFFFFFFU, 8000000ULL));
  // 32-bit wraparound from 0xFFFFFFFF -> 0 still triggers transient warning.
  CHECK(tracker.poll(false, 0U, 8100000ULL));
  CHECK(!tracker.poll(false, 0U, 10100000ULL));

  // CanBus overload delegates cleanly.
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
  test_can_filters();
  test_can_error_tracker();
  return test::result();
}

#include "check.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/interfaces.hpp"

int main()
{
    using namespace mucore;

    // STM32F3 PCLK1 = 36 MHz (HSE) and 32 MHz (HSI fallback) across all DroneCAN standard rates.
    const uint32_t pclks[] = {36000000U, 32000000U, 42000000U};
    const uint32_t rates[] = {1000000U, 500000U, 250000U, 125000U};
    for (uint32_t pclk : pclks) {
        for (uint32_t rate : rates) {
            can::BitTiming t{};
            CHECK(can::compute_bit_timing(pclk, rate, t));
            const uint32_t tq = 1U + t.ts1 + t.ts2;
            CHECK(static_cast<uint32_t>(t.brp) * tq * rate == pclk);
            CHECK(tq >= 8U && tq <= 20U);
        }
    }
    can::BitTiming bad{};
    CHECK(!can::compute_bit_timing(36000000U, 0U, bad));

    // DroneCAN acceptance filter bit layouts.
    const auto svc = hal::CanFilter::dronecan_service_request(42U, 1U);
    CHECK(svc.fifo == 1U);
    // Request (bit 15 = 1), dst = 42 (bits 14..8), service = 1 (bit 7 = 1).
    const uint32_t svc_req_id = (16U << 24) | (1U << 16) | (1U << 15) | (42U << 8) | 0x80U | 127U;
    const uint32_t svc_resp_id = (16U << 24) | (1U << 16) | (0U << 15) | (42U << 8) | 0x80U | 127U;
    const uint32_t other_dst_id = (16U << 24) | (1U << 16) | (1U << 15) | (43U << 8) | 0x80U | 127U;
    CHECK((svc_req_id & svc.mask) == (svc.id & svc.mask));
    CHECK((svc_resp_id & svc.mask) != (svc.id & svc.mask));
    CHECK((other_dst_id & svc.mask) != (svc.id & svc.mask));

    const auto msg = hal::CanFilter::dronecan_message(1028U, 0U);
    const uint32_t sp_id = (16U << 24) | (1028U << 8) | 55U;
    const uint32_t st_id = (16U << 24) | (1029U << 8) | 55U;
    CHECK((sp_id & msg.mask) == (msg.id & msg.mask));
    CHECK((st_id & msg.mask) != (msg.id & msg.mask));

    // CanErrorTracker: transient RX drops hold for 2 s and clear instead of permanently latching.
    hal::CanErrorTracker tracker(2000000ULL);
    tracker.reset(0U);
    CHECK(!tracker.poll(false, 0U, 100000ULL));

    // Live controller error warning shows immediately and clears immediately when bus recovers.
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

    return test::result();
}

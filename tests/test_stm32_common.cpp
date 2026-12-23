// Host tests for the register-free parts of the STM32 chip layers.
#include <cstdint>
#include <deque>
#include <initializer_list>

#include "check.hpp"
#include "mucore/chip/stm32_common/pll.hpp"
#include "mucore/chip/stm32_common/wide_clock.hpp"
#include "mucore/chip/stm32g4/flash_page.hpp"
#include "mucore/chip/stm32g4/uart_divider.hpp"
#include "mucore/chip/stm32h7/fdcan_codec.hpp"

namespace {

using mucore::stm32_common::WideClock;

void test_wide_clock_counts_wraps() {
  WideClock clock;
  uint64_t truth = 0;
  // Ticks 0.7e9 counts apart, so that they fall at varying distances from each
  // half-wrap. Check either side of every tick.
  for (int i = 0; i < 100; i++) {
    truth += 700000000U;
    const auto count = static_cast<uint32_t>(truth);
    CHECK(clock.now([&] { return count; }) == truth);
    clock.track(count);
    CHECK(clock.now([&] { return count; }) == truth);
  }
}

// The tick may preempt a reader at any point, and the counter may cross a
// half-wrap before the tick has seen it.
void test_wide_clock_reader_is_preempted() {
  for (const uint64_t edge : {0x80000000ULL, 0x100000000ULL, 0x180000000ULL}) {
    for (int tick_at = -3; tick_at <= 3; tick_at++) {
      for (int read_at = tick_at; read_at <= 3; read_at++) {
        WideClock clock;
        for (uint64_t t = 0; t < edge; t += 0x40000000U) {
          clock.track(static_cast<uint32_t>(t));
        }
        const uint64_t tick = edge + static_cast<uint64_t>(tick_at);
        const uint64_t read = edge + static_cast<uint64_t>(read_at);
        // The tick runs after now() has loaded its state.
        CHECK(clock.now([&] {
          clock.track(static_cast<uint32_t>(tick));
          return static_cast<uint32_t>(read);
        }) == read);
        CHECK(clock.now([&] { return static_cast<uint32_t>(read); }) == read);
      }
    }
  }
}

// Flash erases stall the core, and with it the tick, for tens of milliseconds.
void test_wide_clock_with_late_ticks() {
  WideClock clock;
  clock.track(0x80000000U);
  uint32_t reads = 0;
  for (uint64_t t = 0xFFFF0000ULL; t < 0x100020000ULL; t += 997U) {
    CHECK(clock.now([&] { return static_cast<uint32_t>(t); }) == t);
    if (++reads % 40U == 0U) clock.track(static_cast<uint32_t>(t));
  }
}

void test_pll_fallback_never_overclocks() {
  using mucore::stm32_common::fallback_pll_m;
  constexpr uint32_t hsi = 16000000U;
  CHECK(fallback_pll_m(hsi, 8000000U, 4U) == 8U);
  CHECK(fallback_pll_m(hsi, 24000000U, 6U) == 4U);
  CHECK(fallback_pll_m(hsi, 25000000U, 25U) == 16U);
  // 12 MHz / 5 = 2.4 MHz: HSI / 6 would be faster than planned.
  CHECK(fallback_pll_m(hsi, 12000000U, 5U) == 7U);
  CHECK(fallback_pll_m(hsi, 0U, 4U) == 4U);
  for (uint32_t hse = 4000000U; hse <= 48000000U; hse += 500000U) {
    for (uint32_t m = 1U; m <= 63U; m++) {
      const uint32_t scaled = fallback_pll_m(hsi, hse, m);
      CHECK(scaled >= 1U);
      CHECK(static_cast<uint64_t>(hsi) * m <=
            static_cast<uint64_t>(hse) * scaled);
    }
  }
}

void test_g4_flash_pages() {
  using mucore::stm32g4::flash_page;
  CHECK(flash_page(0U, true).number == 0U && !flash_page(0U, true).bank2);
  CHECK(flash_page(127U, true).number == 127U && !flash_page(127U, true).bank2);
  CHECK(flash_page(128U, true).number == 0U && flash_page(128U, true).bank2);
  CHECK(flash_page(255U, true).number == 127U && flash_page(255U, true).bank2);
  // Single-bank parts number straight through (STM32G491: 256 pages).
  CHECK(flash_page(255U, false).number == 255U &&
        !flash_page(255U, false).bank2);
}

void test_g4_uart_divider() {
  using mucore::stm32g4::uart_divider;
  constexpr uint32_t pclk = 170000000U;
  CHECK(uart_divider(pclk, 115200U, false).presc == 0U);
  CHECK(uart_divider(pclk, 115200U, false).brr == 1476U);
  CHECK(uart_divider(pclk, 0U, false).brr == 0U);
  CHECK(uart_divider(pclk, 20000000U, false).brr == 0U);

  constexpr uint32_t divisors[] = {1U,  2U,  4U,  6U,  8U,   10U,
                                   12U, 16U, 32U, 64U, 128U, 256U};
  for (const bool lpuart : {false, true}) {
    for (const uint32_t baud :
         {1200U, 2400U, 9600U, 38400U, 115200U, 921600U, 4000000U}) {
      const auto d = uart_divider(pclk, baud, lpuart);
      CHECK(d.brr >= (lpuart ? 0x300U : 16U));
      CHECK(d.brr <= (lpuart ? 0xFFFFFU : 0xFFFFU));
      if (d.brr == 0U) continue;
      const uint64_t clock = static_cast<uint64_t>(pclk) * (lpuart ? 256U : 1U);
      const auto actual = static_cast<int64_t>(
          clock / (static_cast<uint64_t>(divisors[d.presc]) * d.brr));
      const int64_t error = actual - static_cast<int64_t>(baud);
      // Worst case is 4 Mbaud on a USART: 170 / 43 = 3.95 Mbaud, 1.2% slow.
      CHECK(error * 50 <= static_cast<int64_t>(baud) &&
            error * 50 >= -static_cast<int64_t>(baud));
    }
  }
}

// What the FDCAN does with one classic-mask extended filter element.
bool h7_accepts(const mucore::stm32h7::fdcan::ExtendedFilter& e, uint32_t id) {
  const bool to_fifo0 = (e.f0 >> 29) == 1U;
  const bool classic = (e.f1 >> 30) == 2U;
  const uint32_t mask = e.f1 & 0x1FFFFFFFU;
  return to_fifo0 && classic && (id & mask) == (e.f0 & mask);
}

void test_h7_filter_elements() {
  using mucore::hal::CanFilter;
  using namespace mucore::stm32h7::fdcan;
  const auto request = extended_filter(CanFilter::dronecan_service_request(42));
  // GetNodeInfo request (service 1) from node 127 to node 42, then to node 43.
  CHECK(h7_accepts(request, 0x1E01AAFFU));
  CHECK(!h7_accepts(request, 0x1E01ABFFU));
  const auto status = extended_filter(CanFilter::dronecan_message(341));
  CHECK(h7_accepts(status, 0x1801550AU));
  CHECK(!h7_accepts(status, 0x1801560AU));
  CHECK(h7_accepts(extended_filter(CanFilter::accept_all()), 0x1FFFFFFFU));
  CHECK(!h7_accepts(disabled_filter, 0U));

  CHECK(standard_filter(true) == 0x88000000U);  // SFT 2, SFEC 1, ID 0, mask 0
  CHECK(standard_filter(false) == 0U);
}

void test_h7_fifo_stamps() {
  constexpr uint32_t depth = 8;
  mucore::stm32h7::fdcan::FifoStamps<depth> stamps;
  std::deque<uint32_t> model;
  uint32_t get = 0;
  uint32_t now = 0xFFFFFF00U;  // the times wrap during the test
  uint32_t random = 1;
  for (int step = 0; step < 20000; step++) {
    random = random * 1664525U + 1013904223U;
    now += (random >> 8) & 7U;
    // Several frames may arrive before the interrupt runs, up to a full FIFO.
    const uint32_t arrivals = (random >> 16) % (depth + 1U);
    for (uint32_t i = 0; i < arrivals && model.size() < depth; i++) {
      model.push_back(now);
    }
    stamps.stamp(get, static_cast<uint32_t>(model.size()), now);
    for (uint32_t n = (random >> 24) % (depth + 1U); n > 0U && !model.empty();
         n--) {
      CHECK(stamps.take(get) == model.front());
      model.pop_front();
      get = (get + 1U) % depth;
    }
  }

  using mucore::stm32h7::fdcan::extend_time;
  CHECK(extend_time(0x500000010ULL, 0x00000008U) == 0x500000008ULL);
  CHECK(extend_time(0x500000010ULL, 0xFFFFFFF0U) == 0x4FFFFFFF0ULL);
  CHECK(extend_time(7U, 7U) == 7U);
}

}  // namespace

int main() {
  test_wide_clock_counts_wraps();
  test_wide_clock_reader_is_preempted();
  test_wide_clock_with_late_ticks();
  test_pll_fallback_never_overclocks();
  test_g4_flash_pages();
  test_g4_uart_divider();
  test_h7_filter_elements();
  test_h7_fifo_stamps();
  return test::result();
}

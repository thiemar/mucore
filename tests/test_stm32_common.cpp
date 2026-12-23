// Host tests for the register-free parts of the STM32 chip layers.
#include <cstdint>
#include <initializer_list>

#include "check.hpp"
#include "mucore/chip/stm32_common/pll.hpp"
#include "mucore/chip/stm32_common/wide_clock.hpp"
#include "mucore/chip/stm32g4/flash_page.hpp"
#include "mucore/chip/stm32g4/uart_divider.hpp"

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

}  // namespace

int main() {
  test_wide_clock_counts_wraps();
  test_wide_clock_reader_is_preempted();
  test_wide_clock_with_late_ticks();
  test_pll_fallback_never_overclocks();
  test_g4_flash_pages();
  test_g4_uart_divider();
  return test::result();
}

#include <cstdint>
#include <cstring>

#include "check.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/hal/platform.hpp"

namespace {

void test_clock_and_reset_cause() {
  using namespace mucore;

  host::set_time_us(12345ULL);
  CHECK(platform::time_us() == 12345ULL);

  host::advance_us(55ULL);
  CHECK(platform::time_us() == 12400ULL);

  platform::delay_us(600U);
  CHECK(platform::time_us() == 13000ULL);

  host::set_abnormal_reset(false);
  CHECK(!platform::reset_was_abnormal());
  CHECK(std::strcmp(platform::reset_cause(), "power-on") == 0);

  host::set_abnormal_reset(true);
  CHECK(platform::reset_was_abnormal());
  CHECK(std::strcmp(platform::reset_cause(), "watchdog") == 0);
  host::set_abnormal_reset(false);

  // Watchdog stubs are callable without side effects on host.
  platform::watchdog_start(2000U);
  platform::watchdog_kick();
}

void test_unique_id() {
  using namespace mucore;

  uint8_t full[16]{};
  CHECK(platform::unique_id(full, sizeof(full)) == 12U);
  CHECK(full[0] == 0x54U && full[11] == 0x06U);
  CHECK(full[12] == 0x00U && full[15] == 0x00U);

  // Truncated buffer copies only max bytes.
  uint8_t small[4]{};
  CHECK(platform::unique_id(small, sizeof(small)) == 4U);
  CHECK(std::memcmp(small, full, 4U) == 0);
}

void test_memory_flash_nor_semantics() {
  using namespace mucore::host;

  MemoryFlash flash(64, 2);
  CHECK(flash.page_size() == 64U);
  CHECK(flash.page_count() == 2U);

  // Erased state is 0xFF.
  uint8_t buf[8]{};
  CHECK(flash.read(0, 0, buf, sizeof(buf)));
  for (uint8_t b : buf) {
    CHECK(b == 0xFFU);
  }

  // Programming clears bits 1 -> 0 only.
  const uint8_t p1[4] = {0xF0U, 0xAAU, 0x55U, 0x0FU};
  CHECK(flash.program(0, 0, p1, sizeof(p1)));
  const uint8_t p2[4] = {0x0FU, 0xFFU, 0xFFU, 0xF0U};
  CHECK(flash.program(0, 0, p2, sizeof(p2)));
  CHECK(flash.read(0, 0, buf, 4));
  CHECK(buf[0] == 0x00U && buf[1] == 0xAAU && buf[2] == 0x55U &&
        buf[3] == 0x00U);

  // Bounds checks reject out-of-range page/offset.
  CHECK(!flash.read(2, 0, buf, 4));
  CHECK(!flash.read(0, 62, buf, 4));
  CHECK(!flash.program(2, 0, p1, 4));
  CHECK(!flash.program(0, 62, p1, 4));
  CHECK(!flash.erase_page(2));

  // Erase resets page back to 0xFF.
  CHECK(flash.erase_page(0));
  CHECK(flash.read(0, 0, buf, 4));
  CHECK(buf[0] == 0xFFU && buf[3] == 0xFFU);
}

}  // namespace

int main() {
  test_clock_and_reset_cause();
  test_unique_id();
  test_memory_flash_nor_semantics();
  return test::result();
}

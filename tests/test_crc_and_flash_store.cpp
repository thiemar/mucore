#include <cstddef>
#include <cstdint>
#include <cstring>

#include "check.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/core/flash_store.hpp"

namespace {

struct TestRecord {
  uint32_t magic = 0;
  uint16_t version = 0;
  uint16_t reserved = 0;
  uint32_t seq = 0;
  int32_t value = 0;
  uint32_t crc32_val = 0;

  static constexpr uint32_t kMagic = 0x54535431U;
  static constexpr uint16_t kVersion = 1;

  static TestRecord defaults() {
    TestRecord r{};
    r.magic = kMagic;
    r.version = kVersion;
    r.value = 10;
    r.update_crc();
    return r;
  }

  void clamp() {
    if (value < 0) value = 0;
    if (value > 100) value = 100;
  }

  void update_crc() {
    magic = kMagic;
    version = kVersion;
    reserved = 0;
    crc32_val = mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                              offsetof(TestRecord, crc32_val));
  }

  bool valid() const {
    if (magic != kMagic || version != kVersion) return false;
    return crc32_val == mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                                      offsetof(TestRecord, crc32_val));
  }
};

void test_crc32_vectors() {
  using namespace mucore;

  // Empty buffer yields 0x00000000.
  CHECK(crc32(nullptr, 0) == 0x00000000U);

  // Standard IEEE 802.3 CRC-32 test vector "123456789" == 0xCBF43926.
  const char* vec = "123456789";
  CHECK(crc32(reinterpret_cast<const uint8_t*>(vec), 9) == 0xCBF43926U);

  // Single-byte and multi-byte sanity checks.
  const uint8_t zero = 0x00U;
  CHECK(crc32(&zero, 1) == 0xD202EF8DU);

  const uint8_t ff4[4] = {0xFFU, 0xFFU, 0xFFU, 0xFFU};
  CHECK(crc32(ff4, sizeof(ff4)) == 0xFFFFFFFFU);
}

void test_crc32_matches_bitwise_definition() {
  uint8_t data[300];
  uint32_t random = 7;
  for (uint8_t& b : data) {
    random = random * 1664525U + 1013904223U;
    b = static_cast<uint8_t>(random >> 24);
  }
  bool match = true;
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t n = 0; n <= sizeof(data); n++) {
    match = match && mucore::crc32(data, n) == ~crc;
    if (n == sizeof(data)) break;
    crc ^= data[n];
    for (int b = 0; b < 8; b++) {
      crc = (crc >> 1) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
    }
  }
  CHECK(match);
}

void test_unchanged_save_does_not_erase() {
  using namespace mucore;

  host::MemoryFlash flash(2048, 2);
  TestRecord rec = TestRecord::defaults();
  CHECK(flash_store::save(flash, rec));  // the first save always writes
  rec.value = 20;
  CHECK(flash_store::save(flash, rec));
  CHECK(rec.seq == 2);
  CHECK(flash.erase_count == 2);

  CHECK(flash_store::save(flash, rec));
  rec.seq = 1234;  // seq says nothing about the settings
  CHECK(flash_store::save(flash, rec));
  CHECK(rec.seq == 2);
  CHECK(rec.valid());
  CHECK(flash.erase_count == 2);
  CHECK(flash.program_count == 2);

  // Settings that only an older page holds are written again.
  rec.value = 10;
  CHECK(flash_store::save(flash, rec));
  CHECK(rec.seq == 3);
  CHECK(flash.erase_count == 3);

  // So are the current ones if their page has gone bad.
  flash.raw_page(0)[13] ^= 1U;
  CHECK(flash_store::save(flash, rec));
  CHECK(flash.erase_count == 4);
  TestRecord loaded{};
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.value == 10);
}

void test_ping_pong_and_fault_injection() {
  using namespace mucore;

  host::MemoryFlash flash(2048, 2);
  TestRecord rec{};
  CHECK(!flash_store::load(flash, rec));
  CHECK(rec.value == 10);

  // Ping-pong save across page 0 -> page 1 -> page 0, with clamping on save.
  rec.value = 999;  // should clamp to 100
  CHECK(flash_store::save(flash, rec));
  CHECK(rec.seq == 1);
  CHECK(rec.value == 100);
  CHECK(flash.erase_count == 1);

  rec.value = 77;
  CHECK(flash_store::save(flash, rec));
  CHECK(rec.seq == 2);
  CHECK(flash.erase_count == 2);

  TestRecord loaded{};
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 2);
  CHECK(loaded.value == 77);

  // Corrupting the newer page (page 1) falls back cleanly to page 0 (seq 1).
  flash.raw_page(1)[0] ^= 0xFFU;
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 1);
  CHECK(loaded.value == 100);

  // Erase failure leaves old valid page intact and returns false.
  flash.fail_erase = true;
  rec.value = 55;
  CHECK(!flash_store::save(flash, rec));
  flash.fail_erase = false;
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 1);
  CHECK(loaded.value == 100);

  // Program failure returns false and leaves page 0 untouched.
  flash.fail_program = true;
  rec.value = 66;
  CHECK(!flash_store::save(flash, rec));
  flash.fail_program = false;
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 1);
  CHECK(loaded.value == 100);

  // Erase restores defaults and wipes all pages.
  CHECK(flash_store::erase(flash, loaded));
  CHECK(loaded.value == 10);
  CHECK(!flash_store::load(flash, loaded));
}

// Fails every erase after the first `budget`, as a power loss would, and every
// read of page `unreadable`.
class FlakyFlash : public mucore::host::MemoryFlash {
 public:
  using MemoryFlash::MemoryFlash;
  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override {
    return page != unreadable && MemoryFlash::read(page, offset, out, n);
  }
  bool erase_page(size_t page) override {
    if (budget == 0) return false;
    budget--;
    return MemoryFlash::erase_page(page);
  }
  unsigned budget = 1000;
  size_t unreadable = SIZE_MAX;
};

void test_interrupted_erase_keeps_current_settings() {
  using namespace mucore;

  for (size_t pages = 2; pages <= 4; pages++) {
    // Leave the newest record on each page in turn.
    for (int saves = static_cast<int>(pages);
         saves < 2 * static_cast<int>(pages); saves++) {
      for (unsigned budget = 0; budget < pages; budget++) {
        FlakyFlash flash(2048, pages);
        TestRecord rec = TestRecord::defaults();
        for (int i = 0; i < saves; i++) {
          rec.value = 20 + i;
          CHECK(flash_store::save(flash, rec));
        }
        const int current = rec.value;

        flash.budget = budget;
        CHECK(!flash_store::erase(flash, rec));
        CHECK(rec.value == current);
        TestRecord loaded{};
        CHECK(flash_store::load(flash, loaded));
        CHECK(loaded.value == current);

        flash.budget = 1000;
        CHECK(flash_store::erase(flash, rec));
        CHECK(rec.value == TestRecord::defaults().value);
        CHECK(!flash_store::load(flash, loaded));
      }
    }
  }
}

// A page that cannot be read may hold the current settings. Neither save() nor
// erase() may guess which page to erase then.
void test_failed_read_erases_nothing() {
  using namespace mucore;

  for (size_t page = 0; page < 2; page++) {
    FlakyFlash flash(2048, 2);
    TestRecord rec = TestRecord::defaults();
    for (int value : {21, 22}) {
      rec.value = value;
      CHECK(flash_store::save(flash, rec));
    }
    const unsigned erases = flash.erase_count;

    flash.unreadable = page;
    rec.value = 23;
    CHECK(!flash_store::save(flash, rec));
    CHECK(!flash_store::erase(flash, rec));
    CHECK(rec.value == 23);
    CHECK(flash.erase_count == erases);

    flash.unreadable = SIZE_MAX;
    TestRecord loaded{};
    CHECK(flash_store::load(flash, loaded));
    CHECK(loaded.value == 22);
    CHECK(flash_store::save(flash, rec));
    CHECK(flash_store::load(flash, loaded));
    CHECK(loaded.value == 23);
  }
}

void test_seq_wraparound_and_multi_page() {
  using namespace mucore;

  // Test 32-bit sequence wraparound across 0xFFFFFFFF -> 0 -> 1.
  host::MemoryFlash flash(2048, 3);
  TestRecord r = TestRecord::defaults();
  r.seq = 0xFFFFFFFEU;
  r.value = 31;
  r.update_crc();
  CHECK(flash.erase_page(0));
  CHECK(flash.program(0, 0, reinterpret_cast<const uint8_t*>(&r), sizeof(r)));

  // Next save lands on page 1 with seq 0xFFFFFFFF.
  r.value = 32;
  CHECK(flash_store::save(flash, r));
  CHECK(r.seq == 0xFFFFFFFFU);

  // Next save lands on page 2 with seq 0 (newer than 0xFFFFFFFF via signed
  // diff).
  r.value = 33;
  CHECK(flash_store::save(flash, r));
  CHECK(r.seq == 0U);

  TestRecord loaded{};
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 0U);
  CHECK(loaded.value == 33);

  // Next save wraps back to page 0 with seq 1.
  r.value = 34;
  CHECK(flash_store::save(flash, r));
  CHECK(r.seq == 1U);
  CHECK(flash_store::load(flash, loaded));
  CHECK(loaded.seq == 1U);
  CHECK(loaded.value == 34);

  // Reject undersized flash pages or zero-page flash.
  host::MemoryFlash too_small(8, 2);
  CHECK(!flash_store::save(too_small, r));
  host::MemoryFlash zero_pages(2048, 0);
  CHECK(!flash_store::save(zero_pages, r));
  CHECK(!flash_store::load(zero_pages, loaded));
}

}  // namespace

int main() {
  test_crc32_vectors();
  test_crc32_matches_bitwise_definition();
  test_unchanged_save_does_not_erase();
  test_ping_pong_and_fault_injection();
  test_interrupted_erase_keeps_current_settings();
  test_failed_read_erases_nothing();
  test_seq_wraparound_and_multi_page();
  return test::result();
}

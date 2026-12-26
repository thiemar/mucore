// Host tests of the ESP32-C3 AES accelerator driver, and of CCMP and AES Key
// Wrap on top of it. aes.cpp and crypto.cpp are compiled as they are for the
// chip, against a model of the accelerator's registers (see
// tests/esp32c3_model), with the software cipher standing in for the silicon.
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <new>

#include "check.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/aes.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/wifi/crypto.hpp"

namespace {

constexpr uint32_t kAesBase = 0x6003A000U;
constexpr uint32_t kKey = kAesBase + 0x00U;
constexpr uint32_t kTextIn = kAesBase + 0x20U;
constexpr uint32_t kTextOut = kAesBase + 0x30U;
constexpr uint32_t kMode = kAesBase + 0x40U;
constexpr uint32_t kTrigger = kAesBase + 0x48U;

constexpr uint8_t kKeyA[16] = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
                               0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};
constexpr uint8_t kPlainA[16] = {0x32, 0x43, 0xF6, 0xA8, 0x88, 0x5A,
                                 0x30, 0x8D, 0x31, 0x31, 0x98, 0xA2,
                                 0xE0, 0x37, 0x07, 0x34};
constexpr uint8_t kCipherA[16] = {0x39, 0x25, 0x84, 0x1D, 0x02, 0xDC,
                                  0x09, 0xFB, 0xDC, 0x11, 0x85, 0x97,
                                  0x19, 0x6A, 0x0B, 0x32};
constexpr uint8_t kKeyB[16] = {0x11, 0x22, 0x33};
constexpr uint8_t kPlainB[16] = {0x44, 0x55, 0x66};

uint32_t g_aes[0x100 / 4]{};
uint32_t g_other = 0U;

// When this many more accesses have been made, another rate group preempts the
// driver and uses the accelerator itself, unless the driver has masked it.
int g_preempt_after = -1;
void (*g_preempt)() = nullptr;

uint32_t& reg(uint32_t addr) {
  if (addr < kAesBase || addr >= kAesBase + sizeof(g_aes)) return g_other;
  if (g_preempt_after >= 0) {
    const bool now = g_preempt_after == 0;
    g_preempt_after--;
    if (now && mucore::irq::model_ceiling > mucore::irq::prio_group_base) {
      g_preempt();
    }
  }
  return g_aes[(addr - kAesBase) / 4U];
}

uint8_t* aes_bytes(uint32_t addr) {
  return reinterpret_cast<uint8_t*>(&g_aes[(addr - kAesBase) / 4U]);
}

void test_known_answers() {
  uint8_t out[16]{};
  mucore::esp32c3::aes::encrypt_block_128(kKeyA, kPlainA, out);
  CHECK(std::memcmp(out, kCipherA, 16U) == 0);
  mucore::esp32c3::aes::decrypt_block_128(kKeyA, kCipherA, out);
  CHECK(std::memcmp(out, kPlainA, 16U) == 0);
}

uint8_t g_nested_out[16]{};
void nested_encrypt() {
  mucore::esp32c3::aes::encrypt_block_128(kKeyB, kPlainB, g_nested_out);
}

// Two priorities share one accelerator. Whichever register access the higher
// one arrives at, both must get their own answer.
void test_preemption_at_every_access() {
  uint8_t want_b[16]{};
  mucore::wifi::crypto::aes128_encrypt_block_sw(kKeyB, kPlainB, want_b);
  g_preempt = nested_encrypt;
  for (int at = 0; at < 40; at++) {
    uint8_t out[16]{};
    g_preempt_after = at;
    mucore::esp32c3::aes::encrypt_block_128(kKeyA, kPlainA, out);
    CHECK(std::memcmp(out, kCipherA, 16U) == 0);
  }
  g_preempt_after = -1;
  nested_encrypt();
  CHECK(std::memcmp(g_nested_out, want_b, 16U) == 0);
}

// The same for whole operations: something else takes the accelerator, with
// another key and direction, each time that interrupts are let in. The software
// cipher gives the right answers.
unsigned g_steals = 0U;
void steal_accelerator() {
  static bool nested = false;
  if (nested) return;
  nested = true;
  uint8_t out[16];
  if ((g_steals++ & 1U) != 0U) {
    mucore::esp32c3::aes::encrypt_block_128(kKeyB, kPlainB, out);
  } else {
    mucore::esp32c3::aes::decrypt_block_128(kKeyB, kPlainB, out);
  }
  nested = false;
}

void test_ccmp_and_key_wrap() {
  namespace crypto = mucore::wifi::crypto;
  // IEEE 802.11-2020 Annex J.6.4, with the payload repeated to 10 blocks and a
  // bit, and the tag that Python's `cryptography` gives for that.
  constexpr uint8_t kTk[16] = {0xC9, 0x7C, 0x1F, 0x67, 0xCE, 0x37, 0x11, 0x85,
                               0x51, 0x4A, 0x8A, 0x19, 0xF2, 0xBD, 0xD5, 0x2F};
  constexpr uint8_t kHdr[24] = {0x08, 0x48, 0xC3, 0x2C, 0x0F, 0xD2, 0xE1, 0x28,
                                0xA5, 0x7C, 0x50, 0x30, 0xF1, 0x84, 0x44, 0x08,
                                0xAB, 0xAE, 0xA5, 0xB8, 0xFC, 0xBA, 0x80, 0x33};
  constexpr uint8_t kPt[20] = {0xF8, 0xBA, 0x1A, 0x55, 0xD0, 0x2F, 0x85,
                               0xAE, 0x96, 0x7B, 0xB6, 0x2F, 0xB6, 0xCD,
                               0xA8, 0xEB, 0x7E, 0x78, 0xA0, 0x50};
  constexpr uint8_t kWantTag[8] = {0x40, 0x7B, 0x2D, 0x5F,
                                   0xA8, 0xFD, 0xD5, 0xDD};
  uint8_t pt[165];
  for (size_t i = 0U; i < sizeof(pt); i++) pt[i] = kPt[i % sizeof(kPt)];

  for (const bool steal : {false, true}) {
    g_steals = 0U;
    mucore::irq::model_on_unmask = steal ? steal_accelerator : nullptr;
    uint8_t mpdu[256];
    const size_t len =
        crypto::ccmp_encrypt(kTk, 0U, 0xB5039776E70CULL, kHdr, 24U, pt,
                             sizeof(pt), mpdu, sizeof(mpdu));
    CHECK(len == 32U + sizeof(pt) + 8U);
    CHECK(std::memcmp(mpdu + 32U + sizeof(pt), kWantTag, 8U) == 0);
    uint8_t back[165];
    size_t back_len = 0U;
    uint64_t pn = 0U;
    uint8_t key_id = 0U;
    CHECK(crypto::ccmp_decrypt(kTk, mpdu, len, back, sizeof(back), back_len, pn,
                               key_id));
    CHECK(back_len == sizeof(pt) && std::memcmp(back, pt, sizeof(pt)) == 0);

    // RFC 3394 section 4.1.
    constexpr uint8_t kKek[16] = {0, 1, 2,  3,  4,  5,  6,  7,
                                  8, 9, 10, 11, 12, 13, 14, 15};
    constexpr uint8_t kData[16] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55,
                                   0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB,
                                   0xCC, 0xDD, 0xEE, 0xFF};
    constexpr uint8_t kWrapped[24] = {
        0x1F, 0xA6, 0x8B, 0x0A, 0x81, 0x12, 0xB4, 0x47, 0xAE, 0xF3, 0x4B, 0xD8,
        0xFB, 0x5A, 0x7B, 0x82, 0x9D, 0x3E, 0x86, 0x23, 0x71, 0xD2, 0xCF, 0xE5};
    uint8_t wrapped[24];
    size_t n = 0U;
    CHECK(crypto::aes_key_wrap(kKek, kData, 16U, wrapped, 24U, n));
    CHECK(n == 24U && std::memcmp(wrapped, kWrapped, 24U) == 0);
    uint8_t data[16];
    CHECK(crypto::aes_key_unwrap(kKek, kWrapped, 24U, data, 16U, n));
    CHECK(n == 16U && std::memcmp(data, kData, 16U) == 0);
    CHECK(steal ? g_steals > 20U : g_steals == 0U);
  }
  mucore::irq::model_on_unmask = nullptr;
}

// Two Engines and a thief take turns, batch by batch.
void test_engines_share() {
  using mucore::esp32c3::aes::Direction;
  using mucore::esp32c3::aes::Engine;
  mucore::irq::model_on_unmask = steal_accelerator;
  Engine enc(kKeyA);
  Engine dec(kKeyA, Direction::decrypt);
  uint32_t w[4];
  std::memcpy(w, kPlainA, sizeof(w));
  for (int i = 0; i < 6; i++) {
    enc.batch([&]() { enc.block(w, w); });
    CHECK(std::memcmp(w, kCipherA, sizeof(w)) == 0);
    if (i == 3) mucore::irq::model_on_unmask = nullptr;
    dec.batch([&]() { dec.block(w, w); });
    CHECK(std::memcmp(w, kPlainA, sizeof(w)) == 0);
  }
}

// An Engine may be built where a dead one was, with a different key.
void test_engine_reuses_address() {
  using mucore::esp32c3::aes::Engine;
  for (int i = 0; i < 4; i++) {
    const uint8_t* const key = (i & 1) == 0 ? kKeyA : kKeyB;
    uint8_t want[16];
    mucore::wifi::crypto::aes128_encrypt_block_sw(key, kPlainA, want);
    alignas(Engine) static uint8_t place[sizeof(Engine)];
    Engine* const engine = new (place) Engine(key);
    uint32_t w[4];
    std::memcpy(w, kPlainA, sizeof(w));
    engine->batch([&]() { engine->block(w, w); });
    CHECK(std::memcmp(w, want, sizeof(w)) == 0);
  }
}

}  // namespace

namespace mucore::mmio {

uint32_t read(uint32_t addr) { return reg(addr); }

void write(uint32_t addr, uint32_t val) {
  if (addr == kTrigger) {
    const uint32_t mode = reg(kMode);
    CHECK(mode == 0U || mode == 4U);
    (mode == 0U ? mucore::wifi::crypto::aes128_encrypt_block_sw
                : mucore::wifi::crypto::aes128_decrypt_block_sw)(
        aes_bytes(kKey), aes_bytes(kTextIn), aes_bytes(kTextOut));
    return;  // done at once: AES_STATE stays idle
  }
  reg(addr) = val;
}

}  // namespace mucore::mmio

int main() {
  test_known_answers();
  test_preemption_at_every_access();
  test_ccmp_and_key_wrap();
  test_engines_share();
  test_engine_reuses_address();
  return test::result();
}

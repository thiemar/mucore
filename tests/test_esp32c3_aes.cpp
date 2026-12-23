// Host tests of the ESP32-C3 AES accelerator driver. aes.cpp is compiled as is
// against a model of the accelerator's registers (see tests/esp32c3_model),
// with the software cipher standing in for the silicon.
#include <cstdint>
#include <cstring>

#include "check.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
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

void test_encrypt_known_answer() {
  uint8_t out[16]{};
  mucore::esp32c3::aes::encrypt_block_128(kKeyA, kPlainA, out);
  CHECK(std::memcmp(out, kCipherA, 16U) == 0);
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

}  // namespace

namespace mucore::mmio {

uint32_t read(uint32_t addr) { return reg(addr); }

void write(uint32_t addr, uint32_t val) {
  if (addr == kTrigger) {
    CHECK(reg(kMode) == 0U);
    mucore::wifi::crypto::aes128_encrypt_block_sw(
        aes_bytes(kKey), aes_bytes(kTextIn), aes_bytes(kTextOut));
    return;  // done at once: AES_STATE stays idle
  }
  reg(addr) = val;
}

}  // namespace mucore::mmio

int main() {
  test_encrypt_known_answer();
  test_preemption_at_every_access();
  return test::result();
}

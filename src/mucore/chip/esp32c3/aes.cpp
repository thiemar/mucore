// ESP32-C3 hardware AES-128 block encryption accelerator (0x6003A000).
#include <cstdint>
#include <cstring>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "soc/hwcrypto_reg.h"
#include "soc/system_reg.h"

namespace mucore::esp32c3::aes {

namespace {

bool g_aes_clocked = false;

void ensure_init() {
  if (g_aes_clocked) return;
  mmio::set_bits(SYSTEM_PERIP_CLK_EN1_REG, SYSTEM_CRYPTO_AES_CLK_EN);
  mmio::set_bits(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_CRYPTO_AES_RST);
  mmio::clear_bits(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_CRYPTO_AES_RST);
  // ESP32-C3 TRM / aes_ll.h: Digital Signature reset must also be cleared,
  // otherwise the AES block remains held in reset.
  mmio::clear_bits(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_CRYPTO_DS_RST);
  mmio::write(AES_DMA_ENABLE_REG, 0U);
  g_aes_clocked = true;
}

void write_words(uint32_t addr, const uint8_t bytes[16]) {
  uint32_t w[4];
  std::memcpy(w, bytes, sizeof(w));
  for (uint32_t i = 0; i < 4U; i++) mmio::write(addr + i * 4U, w[i]);
}

void run_block(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
  ensure_init();
  mmio::write(AES_DMA_ENABLE_REG, 0U);
  mmio::write(AES_MODE_REG, 0U);  // 0 = AES-128 encrypt
  write_words(AES_KEY_BASE, key);
  write_words(AES_TEXT_IN_BASE, in);

  mmio::write(AES_TRIGGER_REG, 1U);
  while (mmio::read(AES_STATE_REG) != AES_STATE_IDLE) {
  }

  uint32_t w[4];
  for (uint32_t i = 0; i < 4U; i++)
    w[i] = mmio::read(AES_TEXT_OUT_BASE + i * 4U);
  std::memcpy(out, w, sizeof(w));
}

}  // namespace

void encrypt_block_128(const uint8_t key[16], const uint8_t in[16],
                       uint8_t out[16]) {
  // One set of key and text registers serves every caller, so a block must not
  // be interrupted by another.
  irq::with_ceiling(irq::prio_device, [&]() { run_block(key, in, out); });
}

}  // namespace mucore::esp32c3::aes

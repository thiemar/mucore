// ESP32-C3 hardware AES-128 block accelerator (0x6003A000).
#include "mucore/chip/esp32c3/aes.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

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
  g_aes_clocked = true;
}

void load_words(uint32_t w[4], const uint8_t bytes[16]) {
  for (size_t i = 0; i < 4U; i++) std::memcpy(&w[i], bytes + i * 4U, 4U);
}

void run_block(const uint8_t key[16], const uint8_t in[16], uint8_t out[16],
               Direction dir) {
  uint32_t w[4];
  load_words(w, in);
  Engine engine(key, dir);
  engine.batch([&]() { engine.block(w, w); });
  for (size_t i = 0; i < 4U; i++) std::memcpy(out + i * 4U, &w[i], 4U);
}

}  // namespace

const Engine* Engine::owner_ = nullptr;

// Runs with interrupts masked. The mode and the key stay in their registers
// from block to block (TRM, "typical AES working mode"). Decryption takes the
// same key as encryption.
void Engine::load_key() {
  ensure_init();
  mmio::write(AES_DMA_ENABLE_REG, 0U);
  mmio::write(AES_MODE_REG, static_cast<uint32_t>(dir_));
  uint32_t w[4];
  load_words(w, key_);
  for (uint32_t i = 0; i < 4U; i++) mmio::write(AES_KEY_BASE + i * 4U, w[i]);
  owner_ = this;
}

void encrypt_block_128(const uint8_t key[16], const uint8_t in[16],
                       uint8_t out[16]) {
  run_block(key, in, out, Direction::encrypt);
}

void decrypt_block_128(const uint8_t key[16], const uint8_t in[16],
                       uint8_t out[16]) {
  run_block(key, in, out, Direction::decrypt);
}

}  // namespace mucore::esp32c3::aes

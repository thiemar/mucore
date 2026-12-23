// ESP32-C3 AES-128 accelerator for callers with several blocks to process under
// one key. See peripherals.hpp for one block at a time.
#pragma once

#include <cstdint>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/hwcrypto_reg.h"

namespace mucore::esp32c3::aes {

enum class Direction : uint32_t { encrypt = 0U, decrypt = 4U };  // AES_MODE_REG

// Loads its key once and keeps it loaded from one batch() to the next, unless
// another Engine has used the accelerator in between. Any number of Engines may
// exist at once, in any rate group and in interrupt handlers at prio_device or
// below.
class Engine {
 public:
  // `key` is not copied: it must outlive the Engine.
  explicit Engine(const uint8_t key[16], Direction dir = Direction::encrypt)
      : key_(key), dir_(dir) {
    // Load now, even if owner_ matches: that may be a dead Engine which had the
    // same address.
    irq::with_ceiling(irq::prio_device, [this]() { load_key(); });
  }
  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  // Run `f`, which may call block(), with the accelerator to ourselves.
  // Interrupts at prio_device and below wait, so keep it to a few blocks.
  template <typename F>
  void batch(F&& f) {
    irq::with_ceiling(irq::prio_device, [&]() {
      if (owner_ != this) load_key();
      f();
    });
  }

  // Encrypt or decrypt one block, its 16 bytes held in 4 words in memory order.
  // `in` and `out` may be the same. Only for use inside batch().
  void block(const uint32_t in[4], uint32_t out[4]) const {
    mmio::write(AES_TEXT_IN_BASE + 0U, in[0]);
    mmio::write(AES_TEXT_IN_BASE + 4U, in[1]);
    mmio::write(AES_TEXT_IN_BASE + 8U, in[2]);
    mmio::write(AES_TEXT_IN_BASE + 12U, in[3]);
    mmio::write(AES_TRIGGER_REG, 1U);
    while (mmio::read(AES_STATE_REG) != AES_STATE_IDLE) {
    }
    out[0] = mmio::read(AES_TEXT_OUT_BASE + 0U);
    out[1] = mmio::read(AES_TEXT_OUT_BASE + 4U);
    out[2] = mmio::read(AES_TEXT_OUT_BASE + 8U);
    out[3] = mmio::read(AES_TEXT_OUT_BASE + 12U);
  }

 private:
  void load_key();

  static const Engine* owner_;  // whose key is loaded; only used when masked
  const uint8_t* const key_;
  const Direction dir_;
};

}  // namespace mucore::esp32c3::aes

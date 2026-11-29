// Concrete STM32F4 peripheral drivers implementing mucore/hal/interfaces.hpp.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32_common/bxcan_core.hpp"
#include "mucore/chip/stm32f4/chip.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32f4 {

class GpioOutput final : public hal::GpioOut {
 public:
  constexpr GpioOutput(Pin p, bool active_high = true)
      : pin_(p), active_high_(active_high) {}
  void init(bool on) { gpio::output(pin_, on == active_high_); }
  void write(bool on) override { gpio::write(pin_, on == active_high_); }

 private:
  Pin pin_;
  bool active_high_;
};

struct SpiPins {
  Pin sck, miso, mosi;
};

class SpiBus {
 public:
  SpiBus(uint8_t instance, SpiPins pins) : instance_(instance), pins_(pins) {}
  bool init();
  // Park all SPI bus pins low as outputs (prevents back-powering an unpowered
  // sensor rail).
  void park();
  void unpark();
  bool transfer(uint8_t mode, uint32_t max_hz, const uint8_t* tx, uint8_t* rx,
                size_t n);

 private:
  SPI_TypeDef* regs() const;
  uint32_t kernel_hz() const;
  void configure(uint8_t mode, uint32_t max_hz);

  uint8_t instance_;
  SpiPins pins_;
  uint8_t mode_ = 0xFF;
  uint32_t hz_ = 0;
};

class SpiDevice final : public hal::SpiDevice {
 public:
  SpiDevice(SpiBus& bus, Pin cs, uint8_t mode, uint32_t max_hz)
      : bus_(bus), cs_(cs), mode_(mode), max_hz_(max_hz) {}
  void init() { gpio::output(cs_, true, gpio::Speed::high); }
  void park() { gpio::output(cs_, false, gpio::Speed::low); }
  void unpark() { gpio::output(cs_, true, gpio::Speed::high); }
  bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
  void set_max_hz(uint32_t hz) override { max_hz_ = hz; }
  void set_min_gap_us(uint32_t us) override;

 private:
  SpiBus& bus_;
  Pin cs_;
  uint8_t mode_;
  uint32_t max_hz_;
  uint32_t gap_cycles_ = 0;
  uint32_t released_at_ = 0;
};

// STM32F4 bxCAN1 interrupt-driven controller built on
// mucore::stm32_common::BxCanCore.
class BxCan final : public stm32_common::BxCanCore<64> {
 public:
  static constexpr size_t max_filter_banks = 14;

  BxCan(Pin rx, Pin tx, Pin silent_pin = no_pin, bool silent_active_high = true,
        uint8_t irq_priority = irq::prio_device);

  bool open(uint32_t bitrate,
            hal::CanMode mode = hal::CanMode::normal) override;
  void close() override;

 private:
  Pin rx_pin_;
  Pin tx_pin_;
  Pin silent_pin_;
  bool silent_active_high_;
};

// Internal STM32F4 flash sector range (e.g. sectors 1 and 2, 16 KiB each) for
// ping-pong config.
class FlashStorage final : public hal::FlashStorage {
 public:
  constexpr FlashStorage(uint32_t base_addr, uint8_t first_sector,
                         size_t sector_bytes, size_t sector_count)
      : base_addr_(base_addr),
        first_sector_(first_sector),
        sector_bytes_(sector_bytes),
        sector_count_(sector_count) {}

  size_t page_size() const override { return sector_bytes_; }
  size_t page_count() const override { return sector_count_; }
  bool read(size_t page, size_t offset, uint8_t* dst,
            size_t len) const override;
  bool erase_page(size_t page) override;
  bool program(size_t page, size_t offset, const uint8_t* src,
               size_t len) override;

 private:
  uint32_t base_addr_;
  uint8_t first_sector_;
  size_t sector_bytes_;
  size_t sector_count_;
};

}  // namespace mucore::stm32f4

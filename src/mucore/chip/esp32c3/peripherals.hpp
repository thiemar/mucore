// Concrete ESP32-C3 peripheral implementations behind mucore/hal/interfaces.hpp
// and mucore/hal/wifi.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/chip/esp32c3/chip.hpp"
#include "mucore/chip/esp32c3/twai_codec.hpp"
#include "mucore/core/isr_mailbox.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::esp32c3 {

class GpioOutput final : public hal::GpioOut {
 public:
  GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
             gpio::Pull pull = gpio::Pull::none,
             gpio::Drive drive = gpio::Drive::ma20);
  void init();
  void write(bool high) override;

 private:
  Pin pin_;
  bool initial_;
  bool open_drain_;
  gpio::Pull pull_;
  gpio::Drive drive_;
};

class GpioInput final : public hal::GpioIn {
 public:
  explicit GpioInput(Pin pin, gpio::Pull pull = gpio::Pull::none);
  void init();
  bool read() const override;

 private:
  Pin pin_;
  gpio::Pull pull_;
};

// Fixed-function USB Serial/JTAG controller (GPIO18/19) exposed as a UartPort.
class UsbSerialJtag final : public hal::UartPort {
 public:
  explicit UsbSerialJtag(uint8_t irq_priority = irq::prio_device);
  void init();
  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  size_t write_space() const override { return tx_.free(); }
  uint32_t rx_overruns() const override { return rx_.dropped_bytes(); }
  void on_irq();

 private:
  void drain_rx();
  void pump_tx();

  uint8_t irq_priority_;
  ByteRing<512> rx_;
  ByteRing<512> tx_;
  bool initialized_ = false;
  bool full_packet_sent_ = false;
};

// ESP32-C3 TWAI (SJA1000 PeliCAN classic CAN 2.0B) driver implementing CanBus.
// Supports optional transceiver silent pin (e.g. TJA1051 pin 8, active-HIGH),
// chronological software TX queue, hardware covering acceptance filter + exact
// ISR software post-filter, TX completion timestamps, and automatic bus-off
// recovery.
class TwaiCan final : public hal::CanBus {
 public:
  static constexpr size_t max_filters = 16;

  TwaiCan(Pin rx, Pin tx, Pin silent_pin = no_pin,
          bool silent_active_high = true,
          uint8_t irq_priority = irq::prio_device);

  bool open(uint32_t bitrate,
            hal::CanMode mode = hal::CanMode::normal) override;
  void close() override;
  bool is_open() const override { return open_; }
  // The filter registers can only be written off the bus, so a frame that is
  // being sent or received at that moment is lost. Queued frames are kept.
  bool set_filters(const hal::CanFilter* filters, size_t count) override;
  bool send(const hal::CanFrame& frame, bool track_ts = false) override;
  bool receive(hal::CanFrame& out) override;
  uint8_t status(bool clear) override;
  bool tx_idle() const override;
  void abort_tx() override;
  bool take_tx_timestamp(uint64_t& ts_us) override;
  bool take_bus_error() override;
  uint32_t rx_dropped() const override {
    return rx_dropped_.load(std::memory_order_relaxed);
  }
  bool error_warning() const override;
  uint32_t bitrate() const override { return bitrate_; }
  void set_wakeup(void (*fn)()) override { wakeup_ = fn; }

  void on_irq();

 private:
  struct TxItem {
    hal::CanFrame frame{};
    bool track_ts = false;
  };

  bool load_tx_buffer(const TxItem& item);
  void kick_tx();
  void forget_tx();
  void on_rx();
  void rearm_bus_error();
  bool set_mode_and_wait(uint32_t mode);
  void apply_hw_filter();
  void recover_bus_off();

  Pin rx_pin_;
  Pin tx_pin_;
  Pin silent_pin_;
  bool silent_active_high_;
  uint8_t irq_priority_;
  bool open_ = false;
  bool listen_only_ = false;
  bool loopback_ = false;
  uint32_t bitrate_ = 1000000U;

  SpscRing<hal::CanFrame, 32> rx_ring_;
  SpscRing<TxItem, 16> tx_ring_;
  hal::CanFilter filters_[max_filters]{};
  size_t filter_count_ = 0U;

  std::atomic<bool> tx_in_flight_{false};
  std::atomic<bool> tx_track_ts_{false};
  IsrMailbox<uint64_t> tx_ts_;

  std::atomic<uint8_t> sticky_status_{0};
  std::atomic<uint32_t> rx_dropped_{0};
  std::atomic<bool> bus_error_latched_{false};
  void (*wakeup_)() = nullptr;
};

// IRAM-safe external SPI NOR flash storage (4 KiB sectors) using ESP32-C3 ROM
// SPI flash primitives with ICache suspension and interrupt masking.
class SpiFlashStorage final : public hal::FlashStorage {
 public:
  // base_offset is a 4 KiB-aligned byte offset in external SPI flash
  // (e.g. 0x3F0000 near the top of 4 MiB flash, outside the application image).
  SpiFlashStorage(uint32_t base_offset, size_t sector_count);

  size_t page_size() const override { return 4096U; }
  size_t page_count() const override { return sectors_; }
  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
  bool erase_page(size_t page) override;
  bool program(size_t page, size_t offset, const uint8_t* data,
               size_t n) override;

 private:
  uint32_t base_offset_;
  size_t sectors_;
};

// Documented ESP32-C3 hardware AES-128 block accelerator (0x6003A000).
// May be called from any rate group and from interrupt handlers at prio_device
// or below: each block runs with those masked (about 200 instructions). For
// more than one block under the same key, aes::Engine in aes.hpp is faster.
namespace aes {
void encrypt_block_128(const uint8_t key[16], const uint8_t in[16],
                       uint8_t out[16]);
void decrypt_block_128(const uint8_t key[16], const uint8_t in[16],
                       uint8_t out[16]);
}  // namespace aes

}  // namespace mucore::esp32c3

#if defined(MUCORE_HAS_WIFI)
#include "mucore/chip/esp32c3/phy.hpp"
#include "mucore/chip/esp32c3/wifi_mac.hpp"
#endif

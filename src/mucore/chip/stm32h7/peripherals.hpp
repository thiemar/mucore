// STM32H7 peripheral drivers implementing mucore/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32h7/chip.hpp"
#include "mucore/chip/stm32h7/fdcan_codec.hpp"
#include "mucore/core/isr_mailbox.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32h7 {

// ---- SPI (SPI1-6, polled) --------------------------------------------------

struct SpiPins {
  Pin sck, miso, mosi;
};

class SpiBus {
 public:
  SpiBus(uint8_t instance, SpiPins pins) : instance_(instance), pins_(pins) {}
  bool init();
  bool transfer(uint8_t mode, uint32_t max_hz, const uint8_t* tx, uint8_t* rx,
                size_t n);
  uint32_t kernel_hz() const;

 private:
  SPI_TypeDef* regs() const;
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

// ---- I2C (I2C1-4, polled, 400 kHz) -----------------------------------------

class I2cBus {
 public:
  I2cBus(uint8_t instance, Pin scl, Pin sda)
      : instance_(instance), scl_(scl), sda_(sda) {}
  bool init();
  bool transfer(uint8_t addr, const uint8_t* tx, size_t ntx, uint8_t* rx,
                size_t nrx);
  uint32_t errors() const { return errors_; }

 private:
  I2C_TypeDef* regs() const;
  bool wait_flag(uint32_t flag);
  void recover();
  void finish_nack();
  void clear_bus();

  uint8_t instance_;
  Pin scl_, sda_;
  uint32_t errors_ = 0;
};

class I2cDevice final : public hal::I2cDevice {
 public:
  I2cDevice(I2cBus& bus, uint8_t addr) : bus_(bus), addr_(addr) {}
  bool write(const uint8_t* data, size_t n) override {
    return bus_.transfer(addr_, data, n, nullptr, 0);
  }
  bool write_read(const uint8_t* tx, size_t ntx, uint8_t* rx,
                  size_t nrx) override {
    return bus_.transfer(addr_, tx, ntx, rx, nrx);
  }

 private:
  I2cBus& bus_;
  uint8_t addr_;
};

// ---- SDMMC (SD card, 4-bit, IDMA through a bounce buffer in .dma) ----------

struct SdmmcPins {
  Pin ck, cmd, d0, d1, d2, d3;
  Pin detect;         // no_pin if the slot has no card-detect switch
  bool detect_level;  // pin level with a card inserted
};

class Sdmmc final : public hal::BlockDevice {
 public:
  Sdmmc(uint8_t instance, SdmmcPins pins) : instance_(instance), pins_(pins) {}
  bool present() override;
  bool init() override;
  bool ready() const override { return ready_; }
  uint32_t sector_count() const override { return sectors_; }
  bool read(uint32_t sector, uint8_t* buf, uint32_t count) override;
  bool write(uint32_t sector, const uint8_t* buf, uint32_t count) override;
  bool sync() override;

  uint32_t errors() const { return errors_; }
  uint32_t clock_hz() const { return clock_hz_; }
  bool high_capacity() const { return high_capacity_; }
  const uint32_t* cid() const { return cid_; }

 private:
  SDMMC_TypeDef* regs() const;
  bool command(uint32_t index, uint32_t arg, uint32_t resp, uint32_t extra = 0);
  bool app_command(uint32_t index, uint32_t arg, uint32_t resp);
  bool wait_ready(uint32_t timeout_ms);
  bool transfer(uint32_t sector, uint32_t count, bool write);
  void set_clock(uint32_t hz, bool wide);
  bool fail();

  uint8_t instance_;
  SdmmcPins pins_;
  bool ready_ = false;
  bool high_capacity_ = false;
  uint32_t rca_ = 0;
  uint32_t sectors_ = 0;
  uint32_t clock_hz_ = 0;
  uint32_t cid_[4] = {};
  uint32_t errors_ = 0;
};

// ---- FDCAN (classic CAN) ---------------------------------------------------

// open() accepts every frame, standard ones and remote requests included.
// set_filters() then narrows that to the listed extended IDs, with no standard
// frames, without leaving the bus.
class Fdcan final : public hal::CanBus {
 public:
  static constexpr uint32_t rx_fifo_depth = 64;
  static constexpr uint32_t max_filters = 32;

  Fdcan(uint8_t instance, Pin rx, Pin tx,
        uint8_t irq_priority = irq::prio_device)
      : instance_(instance), rx_(rx), tx_(tx), irq_priority_(irq_priority) {}
  bool open(uint32_t bitrate,
            hal::CanMode mode = hal::CanMode::normal) override;
  void close() override;
  bool is_open() const override { return open_; }
  bool set_filters(const hal::CanFilter* filters, size_t count) override;
  bool send(const hal::CanFrame& frame, bool track_ts = false) override;
  bool receive(hal::CanFrame& frame) override;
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
  FDCAN_GlobalTypeDef* regs() const;
  volatile uint32_t* ram() const;
  int irqn() const;
  uint32_t read_psr() const;
  bool read_fifo(hal::CanFrame& frame);
  void write_filters(const hal::CanFilter* filters, size_t count,
                     bool standard);
  void recover_bus_off(FDCAN_GlobalTypeDef* c);

  uint8_t instance_;
  Pin rx_, tx_;
  uint8_t irq_priority_;
  bool open_ = false;
  bool clocked_ = false;
  bool listen_only_ = false;
  bool data_only_ = false;
  uint32_t bitrate_ = 0;
  std::atomic<uint32_t> rx_dropped_{0};
  // Reading PSR clears its error code, so const queries have to latch it.
  mutable std::atomic<uint8_t> sticky_{0};
  mutable std::atomic<bool> bus_error_{false};
  fdcan::FifoStamps<rx_fifo_depth> stamps_;
  IsrMailbox<uint64_t> tx_ts_;
  void (*wakeup_)() = nullptr;
};

// ---- USART, transmit only (bring-up debug console) -------------------------

class DebugUart {
 public:
  DebugUart(uint8_t instance, Pin tx, uint32_t baud)
      : instance_(instance), tx_(tx), baud_(baud) {}
  void init();
  void write(const char* s);
  void write(const uint8_t* data, size_t n);

 private:
  USART_TypeDef* regs() const;
  uint8_t instance_;
  Pin tx_;
  uint32_t baud_;
  bool ok_ = false;
};

}  // namespace mucore::stm32h7

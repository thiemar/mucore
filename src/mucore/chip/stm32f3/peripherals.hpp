// Concrete STM32F3 peripheral implementations behind mucore/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32_common/bxcan_core.hpp"
#include "mucore/chip/stm32f3/chip.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32f3 {

class GpioOutput : public hal::GpioOut {
 public:
  GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
             gpio::Pull pull = gpio::Pull::none,
             gpio::Speed speed = gpio::Speed::low);
  void init();
  void write(bool high) override;

 private:
  Pin pin_;
  bool initial_;
  bool open_drain_;
  gpio::Pull pull_;
  gpio::Speed speed_;
};

// Hardware rising-edge 1PPS capture backed by TIM2_CH1 (requires
// timebase::init(pps_pin)).
class PpsTimerCapture : public hal::PpsCapture {
 public:
  bool take_pulse(uint64_t& ts_us) override;
  uint32_t pulse_count() const override;
};

// STM32F3 interrupt-driven USART driver (USART1, USART2, USART3).
class Uart : public hal::UartPort {
 public:
  Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
       uint8_t irq_priority = irq::prio_device);
  void init();
  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  size_t write_space() const override { return tx_.free(); }
  // Waits for queued TX bytes to leave: up to a second at 1200 baud.
  bool set_baud(uint32_t baud) override;
  bool tx_idle() const override;
  uint32_t rx_overruns() const override {
    return overruns_.load(std::memory_order_relaxed);
  }

  void on_irq();

 private:
  void apply_baud(uint32_t baud);
  bool drain_tx() const;

  USART_TypeDef* reg_;
  Pin tx_pin_;
  Pin rx_pin_;
  uint32_t baud_;
  uint8_t irq_priority_;
  ByteRing<512> rx_;
  ByteRing<128> tx_;
  std::atomic<uint32_t> overruns_{0};
};

// STM32F3 SPI master (8-bit FIFO mode, Mode 0, software CS, optional power-off
// pin parking and CS setup / inter-transfer timing guards).
class SpiMaster : public hal::SpiDevice {
 public:
  SpiMaster(SPI_TypeDef* reg, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
            uint32_t cs_setup_us = 0U, uint32_t min_gap_us = 0U,
            Pin mosi = Pin{});

  void init();
  bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
  void set_bus_powered(bool powered) override;
  void set_max_hz(uint32_t hz) override;
  void set_min_gap_us(uint32_t us) override { min_gap_us_ = us; }

 private:
  void configure_peripheral();

  SPI_TypeDef* reg_;
  Pin sck_;
  Pin miso_;
  Pin cs_;
  Pin mosi_;
  uint32_t max_hz_;
  uint32_t cs_setup_us_;
  uint32_t min_gap_us_;
  uint32_t last_done_cycles_ = 0;
  bool powered_ = false;
};

// STM32F3 bxCAN interrupt-driven driver built on
// mucore::stm32_common::BxCanCore.
class BxCan final : public stm32_common::BxCanCore<32> {
 public:
  static constexpr size_t max_filter_banks = 14;

  BxCan(Pin rx, Pin tx, Pin silent_pin = Pin{}, bool silent_active_high = true,
        uint8_t irq_priority = irq::prio_device, bool tx_open_drain = false);

  bool open(uint32_t bitrate,
            hal::CanMode mode = hal::CanMode::normal) override;
  void close() override;

  // Backward-compatible alias for set_wakeup().
  void set_rx_wakeup(void (*fn)()) { set_wakeup(fn); }

 private:
  Pin rx_pin_;
  Pin tx_pin_;
  Pin silent_pin_;
  bool silent_active_high_;
  bool tx_open_drain_;
};

class InternalFlash : public hal::FlashStorage {
 public:
  InternalFlash(uint32_t base_addr, size_t page_count);
  size_t page_size() const override { return 2048U; }
  size_t page_count() const override { return pages_; }
  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
  bool erase_page(size_t page) override;
  bool program(size_t page, size_t offset, const uint8_t* data,
               size_t n) override;

 private:
  uint32_t base_addr_;
  size_t pages_;
};

}  // namespace mucore::stm32f3

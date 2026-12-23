// Concrete STM32G4 peripheral classes implementing mucore/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/chip.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32g4 {

class GpioOutput final : public hal::GpioOut {
 public:
  GpioOutput(Pin pin, bool initial_high = false,
             gpio::Speed speed = gpio::Speed::very_high);
  void init();
  void write(bool high) override;

 private:
  Pin pin_;
  bool initial_;
  gpio::Speed speed_;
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

class SpiBus {
 public:
  SpiBus(SPI_TypeDef* reg, Pin sck, Pin miso, Pin mosi, uint32_t initial_hz);
  void init();
  void set_clock_hz(uint32_t hz);
  bool transfer(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
                uint32_t min_gap_us);

 private:
  SPI_TypeDef* reg_;
  Pin sck_;
  Pin miso_;
  Pin mosi_;
  uint32_t hz_;
  uint32_t last_done_cycles_ = 0;
};

class SpiDevice final : public hal::SpiDevice {
 public:
  SpiDevice(SpiBus& bus, Pin cs, uint32_t hz);
  void init();
  bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
  void set_max_hz(uint32_t hz) override;
  void set_min_gap_us(uint32_t us) override { min_gap_us_ = us; }

 private:
  SpiBus& bus_;
  Pin cs_;
  uint32_t hz_;
  uint32_t min_gap_us_ = 0;
};

// Interrupt-driven UART supporting USART1, USART2, and LPUART1.
class Uart final : public hal::UartPort {
 public:
  Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
       uint8_t irq_priority = irq::prio_device);
  void init();
  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  size_t write_space() const override { return tx_.free(); }
  // Waits for queued TX bytes to leave: up to 4.3 seconds at 1200 baud.
  bool set_baud(uint32_t baud) override;
  bool tx_idle() const override;
  uint32_t rx_overruns() const override {
    return overruns_.load(std::memory_order_relaxed);
  }
  void on_irq();

 private:
  bool apply_baud(uint32_t baud);
  bool drain_tx() const;
  bool is_lpuart() const { return reg_ == LPUART1; }

  USART_TypeDef* reg_;
  Pin tx_pin_;
  Pin rx_pin_;
  uint32_t baud_;
  uint8_t irq_priority_;
  ByteRing<512> rx_;
  ByteRing<512> tx_;
  std::atomic<uint32_t> overruns_{0};
};

// Internal STM32G4 flash storage over a contiguous range of 2 KiB pages.
class InternalFlash final : public hal::FlashStorage {
 public:
  InternalFlash(uint32_t base_addr, size_t first_page, size_t pages);
  size_t page_size() const override { return 2048; }
  size_t page_count() const override { return pages_; }
  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
  bool erase_page(size_t page) override;
  bool program(size_t page, size_t offset, const uint8_t* data,
               size_t n) override;

 private:
  uint32_t base_addr_;
  size_t first_page_;
  size_t pages_;
};

}  // namespace mucore::stm32g4

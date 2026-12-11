// GD32E230 GPIO, interrupt-driven USART and software chip-select SPI master.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/chip/gd32e230/chip.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::gd32e230 {

// Package pinout and peripheral availability depend on the part number.
enum class Port : uint8_t { a = 0, b = 1, c = 2, f = 5, none = 0xFF };
struct Pin {
  Port port = Port::none;
  uint8_t num = 0;
  uint8_t af = 0;
  constexpr bool valid() const { return port != Port::none && num < 16U; }
};

namespace gpio {
enum class Pull : uint8_t { none = 0, up = 1, down = 2 };
enum class Speed : uint8_t { low = 0, medium = 1, high = 3 };

void enable_port(Port port);
void output(Pin pin, bool initial_high, bool open_drain = false,
            Pull pull = Pull::none, Speed speed = Speed::low);
void input(Pin pin, Pull pull = Pull::none);
void analog(Pin pin);
void alternate(Pin pin, Pull pull = Pull::none, Speed speed = Speed::high,
               bool open_drain = false);
void write(Pin pin, bool high);
bool read(Pin pin);
}  // namespace gpio

class GpioOutput final : public hal::GpioOut {
 public:
  GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
             gpio::Pull pull = gpio::Pull::none,
             gpio::Speed speed = gpio::Speed::low);
  void init();
  void write(bool high) override;

 private:
  Pin pin_;
  bool initial_high_;
  bool open_drain_;
  gpio::Pull pull_;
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

// USART1 is available on x6/x8 parts.
enum class Usart : uint8_t { usart0, usart1 };
class Uart final : public hal::UartPort {
 public:
  Uart(Usart port, Pin tx, Pin rx, uint32_t baud,
       uint8_t irq_priority = irq::prio_device);
  bool init();
  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  size_t write_space() const override { return initialized_ ? tx_.free() : 0U; }
  bool set_baud(uint32_t baud) override;
  bool tx_idle() const override;
  uint32_t rx_overruns() const override {
    return overruns_.load(std::memory_order_relaxed) + rx_.dropped_bytes();
  }
  void on_irq();

 private:
  Usart port_;
  Pin tx_pin_;
  Pin rx_pin_;
  uint32_t baud_;
  uint8_t irq_priority_;
  bool initialized_ = false;
  ByteRing<128> rx_;
  ByteRing<128> tx_;
  std::atomic<uint32_t> overruns_{0};
};

// SPI1 is available on x8 parts. Each master owns its bus and active-low CS.
enum class Spi : uint8_t { spi0, spi1 };
class SpiMaster final : public hal::SpiDevice {
 public:
  SpiMaster(Spi port, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
            uint32_t cs_setup_us = 0U, uint32_t min_gap_us = 0U,
            Pin mosi = Pin{});
  // Park the bus until the board signals the slave is powered.
  void init();
  bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
  void set_bus_powered(bool powered) override;
  void set_max_hz(uint32_t hz) override;
  void set_min_gap_us(uint32_t us) override { min_gap_us_ = us; }

 private:
  void configure();
  Spi port_;
  Pin sck_;
  Pin miso_;
  Pin cs_;
  Pin mosi_;
  uint32_t max_hz_;
  uint32_t cs_setup_us_;
  uint32_t min_gap_us_;
  uint64_t last_done_us_ = 0;
  bool powered_ = false;
};

}  // namespace mucore::gd32e230

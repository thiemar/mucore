// Concrete STM32G4 peripheral classes implementing mucore/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32g4/chip.hpp"
#include "mucore/chip/stm32g4/dma.hpp"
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

 protected:
  // Wait out the quiet interval and drop what the RX FIFO still holds.
  void prepare(uint32_t min_gap_us);
  // Wait for the last bit and deassert CS. False if the bus stays busy.
  bool release(Pin cs);

  SPI_TypeDef* reg_;

 private:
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

// An SPI bus whose devices can also transfer by DMA, on two channels of its
// own. It is not an SpiBus: every device on it must know to wait for a transfer
// that is under way, which DmaSpiDevice does. Use the devices from priorities
// below irq_priority, or from `done`: a caller that interrupted the end of one
// transfer would end it again.
class DmaSpiBus : private SpiBus {
 public:
  DmaSpiBus(SPI_TypeDef* reg, Pin sck, Pin miso, Pin mosi, uint32_t initial_hz,
            DmaChannel rx_dma, DmaChannel tx_dma,
            uint8_t irq_priority = irq::prio_device);
  void init();
  void set_clock_hz(uint32_t hz);
  bool transfer(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
                uint32_t min_gap_us);
  bool start(Pin cs, const uint8_t* tx, uint8_t* rx, size_t n,
             uint32_t min_gap_us, hal::SpiDevice::Done done, void* context);
  void wait();
  void on_irq();

 private:
  void finish(bool ok);

  DmaChannel rx_dma_;
  DmaChannel tx_dma_;
  uint8_t irq_priority_;
  std::atomic<bool> active_{false};  // owned by the interrupt while set
  Pin cs_{};
  hal::SpiDevice::Done done_ = nullptr;
  void* context_ = nullptr;
};

// transfer() polls, which is quicker for a command of a few bytes; start() is
// for the long ones. It moves up to 65,535 bytes from flash or RAM, though not
// from the CCM SRAM's address at 0x10000000, which the DMA does not reach.
class DmaSpiDevice final : public hal::SpiDevice {
 public:
  DmaSpiDevice(DmaSpiBus& bus, Pin cs, uint32_t hz);
  void init();
  bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
  bool start(const uint8_t* tx, uint8_t* rx, size_t n, Done done,
             void* context) override;
  void wait() override { bus_.wait(); }
  void set_max_hz(uint32_t hz) override;
  void set_min_gap_us(uint32_t us) override { min_gap_us_ = us; }

 private:
  DmaSpiBus& bus_;
  Pin cs_;
  uint32_t hz_;
  uint32_t min_gap_us_ = 0;
};

// What the UART drivers share: the port's clock, pins and bit rate, and the
// ring of bytes to send.
class UartBase : public hal::UartPort {
 public:
  size_t write_space() const override { return tx_.free(); }
  // Waits for queued TX bytes to leave, up to 4.3 seconds at 1200 baud, unless
  // the port has this rate already.
  bool set_baud(uint32_t baud) override;
  bool tx_idle() const override;
  uint32_t rx_overruns() const override {
    return overruns_.load(std::memory_order_relaxed);
  }

 protected:
  UartBase(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
           uint8_t irq_priority);
  ~UartBase() = default;

  // The ISR flags of errors, which have the same places in ICR.
  static constexpr uint32_t error_flags =
      USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE;
  static_assert(error_flags == (USART_ICR_ORECF | USART_ICR_FECF |
                                USART_ICR_NECF | USART_ICR_PECF));

  // Leaves the port set up and disabled, and returns its interrupt.
  int open();
  bool drain_tx() const;
  // Change the rate of a port that has nothing left to send, and leave it
  // disabled.
  bool change_baud(uint32_t baud);
  void clear_errors(uint32_t isr) {
    if ((isr & error_flags) == 0U) return;
    if ((isr & USART_ISR_ORE) != 0U) {
      overruns_.fetch_add(1, std::memory_order_relaxed);
    }
    reg_->ICR = error_flags;
  }
  static bool baud_in_range(uint32_t baud) {
    return baud >= 1200U && baud <= 4000000U;
  }

  USART_TypeDef* reg_;
  uint32_t baud_;
  uint8_t irq_priority_;
  ByteRing<512> tx_;
  std::atomic<uint32_t> overruns_{0};

 private:
  bool apply_baud(uint32_t baud);

  Pin tx_pin_;
  Pin rx_pin_;
};

// Interrupt-driven UART supporting USART1, USART2, and LPUART1.
class Uart final : public UartBase {
 public:
  Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
       uint8_t irq_priority = irq::prio_device);
  void init();
  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  void on_irq();

 private:
  ByteRing<512> rx_;
};

// The same ports served by two DMA channels each, for one interrupt in 512
// bytes received and two for each write, or three if it wraps round the ring.
// No interrupt has to be served within a byte's time. The object must not lie
// at the CCM SRAM's address at 0x10000000, which the DMA does not reach.
class DmaUart final : public UartBase {
 public:
  DmaUart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud, DmaChannel rx_dma,
          DmaChannel tx_dma, uint8_t irq_priority = irq::prio_device);
  void init();
  size_t write(const uint8_t* data, size_t n) override;
  // Call read() and available() below irq_priority. A reader that falls more
  // than 511 bytes behind loses all that it has not read: available() stays at
  // 511 until the next read(), which returns 0 and adds them to rx_overruns().
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override;
  // Also drops the bytes received and not yet read.
  bool set_baud(uint32_t baud) override;
  void on_error_irq();
  void on_rx_irq();
  void on_tx_irq();

 private:
  static constexpr uint32_t rx_size = 512;  // a power of two

  void start_rx();
  uint32_t rx_position() const;
  uint32_t rx_position(uint32_t& from) const;

  DmaChannel rx_dma_;
  DmaChannel tx_dma_;
  uint16_t tx_sending_ = 0;  // bytes that the TX channel has been given
  // Bytes are counted from the start of reception, modulo 2^32.
  std::atomic<uint32_t> rx_turns_{0};  // times round rx_buf_
  std::atomic<uint32_t> rx_from_{0};   // the first byte at the present rate
  uint32_t rx_read_ = 0;               // the reader's place
  uint32_t rx_read_from_ = 0;          // the rx_from_ that it has seen
  uint8_t rx_buf_[rx_size]{};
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

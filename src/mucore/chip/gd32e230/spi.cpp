// GD32E23x user manual, section 18.5. Motorola mode 0, 8-bit, MSB first.
#include "mucore/chip/gd32e230/peripherals.hpp"
#include "mucore/chip/gd32e230/registers.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::gd32e230 {
namespace {

struct Registers {
  volatile uint32_t ctl0, ctl1, stat, data;
};

Registers& registers(Spi port) {
  return port == Spi::spi0 ? *reinterpret_cast<Registers*>(0x40013000U)
                           : *reinterpret_cast<Registers*>(0x40003800U);
}

constexpr uint32_t enable = 1U << 6;
constexpr uint32_t master = (1U << 2) | (1U << 8) | (1U << 9);
constexpr uint32_t rbne = 1U << 0;
constexpr uint32_t tbe = 1U << 1;
constexpr uint32_t trans = 1U << 7;
constexpr uint32_t errors = (1U << 5) | (1U << 6);  // CONFERR, RXORERR.

// SPI1's FIFO takes a half-word or word access as more than one 8-bit frame
// (section 18.11.4), so its data register needs byte accesses. SPI0 has no FIFO
// and allows half-word and word accesses only.
void write_data(Spi port, Registers& regs, uint8_t value) {
  if (port == Spi::spi0)
    regs.data = value;
  else
    *reinterpret_cast<volatile uint8_t*>(&regs.data) = value;
}

uint8_t read_data(Spi port, const Registers& regs) {
  if (port == Spi::spi0) return static_cast<uint8_t>(regs.data);
  return *reinterpret_cast<const volatile uint8_t*>(&regs.data);
}

bool wait_status(const Registers& regs, uint32_t mask, uint32_t expected) {
  // A byte takes at most 2048 peripheral clocks with the /256 prescaler.
  for (uint32_t i = 0; i < 100000U; ++i) {
    const uint32_t status = regs.stat;
    if ((status & errors) != 0U) return false;
    if ((status & mask) == expected) return true;
  }
  return false;
}

}  // namespace

SpiMaster::SpiMaster(Spi port, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
                     uint32_t cs_setup_us, uint32_t min_gap_us, Pin mosi)
    : port_(port),
      sck_(sck),
      miso_(miso),
      cs_(cs),
      mosi_(mosi),
      max_hz_(max_hz),
      cs_setup_us_(cs_setup_us),
      min_gap_us_(min_gap_us) {}

void SpiMaster::configure() {
  const bool apb2 = port_ == Spi::spi0;
  detail::reset_apb(apb2, apb2 ? 1U << 12 : 1U << 14);
  auto& regs = registers(port_);
  // SPI1 has a FIFO. DZ=7 selects eight bits and BYTEN makes one byte
  // sufficient to assert RBNE. SPI0 uses the reset frame size in CTL0.
  if (!apb2) regs.ctl1 = (7U << 8) | (1U << 12);
  const uint32_t pclk = apb2 ? clock::pclk2_hz() : clock::pclk1_hz();
  for (uint32_t div = 0; div <= 7U; ++div) {
    if ((pclk >> (div + 1U)) <= max_hz_) {
      regs.ctl0 = master | (div << 3);
      regs.ctl0 |= enable;
      return;
    }
  }
  // The requested frequency is below PCLK/256. Leave SPI disabled.
}

void SpiMaster::init() { set_bus_powered(false); }

void SpiMaster::set_bus_powered(bool powered) {
  if (!powered) {
    if (powered_) registers(port_).ctl0 &= ~enable;
    gpio::output(cs_, false);
    gpio::output(sck_, false);
    gpio::output(mosi_, false);
    gpio::input(miso_);
    powered_ = false;
    return;
  }
  gpio::output(cs_, true);
  gpio::alternate(sck_);
  gpio::alternate(miso_);
  gpio::alternate(mosi_);
  configure();
  last_done_us_ = platform::time_us();
  powered_ = true;
}

void SpiMaster::set_max_hz(uint32_t hz) {
  if (hz == max_hz_) return;
  max_hz_ = hz;
  if (powered_) configure();
}

bool SpiMaster::transfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  if (!powered_ || n == 0U) return false;
  auto& regs = registers(port_);
  if ((regs.ctl0 & enable) == 0U) return false;

  if (min_gap_us_ != 0U) {
    const uint64_t elapsed = platform::time_us() - last_done_us_;
    if (elapsed < min_gap_us_)
      platform::delay_us(min_gap_us_ - static_cast<uint32_t>(elapsed));
  }
  gpio::write(cs_, false);
  if (cs_setup_us_ != 0U) platform::delay_us(cs_setup_us_);

  bool ok = true;
  for (size_t i = 0; i < n; ++i) {
    if (!wait_status(regs, tbe, tbe)) {
      ok = false;
      break;
    }
    write_data(port_, regs, tx != nullptr ? tx[i] : 0U);
    if (!wait_status(regs, rbne, rbne)) {
      ok = false;
      break;
    }
    const uint8_t byte = read_data(port_, regs);
    if (rx != nullptr) rx[i] = byte;
  }
  ok = ok && wait_status(regs, trans, 0U);
  gpio::write(cs_, true);
  last_done_us_ = platform::time_us();
  if (!ok) configure();  // Discard partial frames before the next transaction.
  return ok;
}

}  // namespace mucore::gd32e230

// Sophgo SG2002 chip layer for µcore on the small C906, running from the DDR
// after µBL (which sets the clocks, starts the small core, trains the DDR on
// the big core and keeps the big core waiting for jobs in the SRAM; sram.hpp
// hands the SRAM to the TPU).
//
// Addresses and interrupt numbers are from the SG200X Technical Reference
// Manual (github.com/sophgo/sophgo-doc, SG200X/TRM): the small ("slave") C906's
// interrupt table, the memory map and the peripheral chapters; what was
// measured on a LicheeRV Nano says so.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::chip {

// The small C906's own interrupt controllers (the big core has its own at the
// same addresses).
inline constexpr uintptr_t plic_base = 0x70000000U;
inline constexpr uintptr_t clint_base = 0x74000000U;
// PLIC source numbers stay below this: the small C906's wired sources
// are 16..61.
inline constexpr int plic_sources = 64;
// The small C906's PLIC priority and threshold registers hold 3 bits
// (measured: all ones reads back as 7), so sources take priorities 1..7 and a
// source at 0 never interrupts.
inline constexpr uint32_t plic_priority_max = 7U;

// The time CSR and the CLINT timer count the 25 MHz crystal on both cores,
// whatever the clocks.
inline constexpr uint32_t time_hz = 25000000U;

// The rate groups use no PLIC source: they run from the CLINT software
// interrupt (arch/riscv64/sched_backend.cpp).

}  // namespace mucore::chip

namespace mucore::sg2002 {

namespace regs {
inline constexpr uintptr_t top_sys_ctrl =
    0x03000008U;  // reg_sw_root_reset_en [5:2]
inline constexpr uint32_t sys_ctrl_wdt0_reset = 1U << 2U;
inline constexpr uintptr_t top_usb_phy_ctrl = 0x03000048U;
inline constexpr uint32_t usb_phy_vbus_valid = 1U << 0U;  // external VBUS valid
inline constexpr uint32_t usb_phy_id_override =
    1U << 6U;  // ID pad from the register
inline constexpr uint32_t usb_phy_id_device = 1U << 7U;  // ID high: B-device
inline constexpr uintptr_t pinmux = 0x03001000U;
inline constexpr uintptr_t soft_cpuac_rstn =
    0x03003020U;  // write 0: that CPU resets briefly
inline constexpr uint32_t cpu_rst_all = 0x7FU;
inline constexpr uint32_t cpu_rst_small_c906 = 1U << 6U;  // CPUSYS2
inline constexpr uintptr_t wdt0 =
    0x03010000U;  // DesignWare WDT, counts the 25 MHz crystal
inline constexpr uintptr_t wdt_cr = 0x00U;
inline constexpr uintptr_t wdt_torr = 0x04U;
inline constexpr uintptr_t wdt_crr = 0x0CU;
inline constexpr uint32_t wdt_kick = 0x76U;
inline constexpr uintptr_t gpio_base =
    0x03020000U;  // ports A-D, 0x1000 apart (DesignWare)
inline constexpr uintptr_t gpio_dr = 0x00U;
inline constexpr uintptr_t gpio_ddr = 0x04U;
inline constexpr uintptr_t gpio_ext = 0x50U;
// FTSN1-FTSN4, the factory serial number (as Sophgo's FSBL reads it for its USB
// serial number).
inline constexpr uintptr_t efuse_ftsn1 = 0x03050104U;
}  // namespace regs

// A GPIO pin: port A..D (0..3) and bit, with the pad's PINMUX register offset
// and the function that makes the pad that GPIO (from the SG2002 pin table).
struct Pin {
  uint8_t port = 0xFFU;
  uint8_t num = 0U;
  uint16_t mux = 0U;
  uint8_t fn = 0U;

  constexpr bool valid() const { return port <= 3U && num <= 31U; }
};

inline constexpr Pin no_pin{};

// A pin as µBL's board.h gives it: MUBL_SG_PIN(port, pin, mux, fn).
constexpr Pin pin_from_mubl(uint32_t p) {
  return Pin{static_cast<uint8_t>((p >> 8U) & 0xFU),
             static_cast<uint8_t>(p & 31U),
             static_cast<uint16_t>((p >> 16U) & 0xFFFU),
             static_cast<uint8_t>((p >> 12U) & 7U)};
}

namespace gpio {
// Drives the pin (level first, then direction, then the pad's function).
void output(Pin p, bool initial_high);
void input(Pin p);
void write(Pin p, bool high);
bool read(Pin p);
}  // namespace gpio

class OutputPin : public hal::GpioOut {
 public:
  explicit constexpr OutputPin(Pin p) : pin_(p) {}
  void init(bool initial_high) { gpio::output(pin_, initial_high); }
  void write(bool high) override { gpio::write(pin_, high); }

 private:
  Pin pin_;
};

namespace timebase {
// The time CSR: 25 MHz since the chip started.
uint64_t now();
// Start the 1 kHz scheduler tick on the CLINT timer
// (sched::scheduler().on_tick()).
void start_tick();
// Ticks the timer interrupt ran late for by a whole period or more (caught up
// one by one).
uint32_t late_ticks();
}  // namespace timebase

// USB serial port: µBL's CDC-ACM device driver (third_party/mubl/src/hal/usb),
// built into the application with its own product string (MUCORE_USB_PRODUCT).
// The USB core has no interrupt on the small C906, so poll() runs the device:
// call it every millisecond or so, from the one context that also writes (µBL's
// driver is not reentrant).  Received bytes wait in a ring; when it is full the
// driver holds the host off.
class UsbSerial : public hal::UartPort {
 public:
  void start();
  void stop();
  void poll();
  bool configured() const { return configured_; }
  // Nothing left to send: every byte written has gone out and been taken.
  bool sent() const;

  size_t write(const uint8_t* data, size_t n) override;
  size_t read(uint8_t* data, size_t max) override;
  size_t available() const override { return rx_.size(); }
  size_t write_space() const override;

 private:
  ByteRing<512> rx_;
  bool configured_ = false;
};

}  // namespace mucore::sg2002

// Sophgo SG2002 chip layer for µcore on the small C906, executing from DDR
// after µBL initializes clocks, starts the small core, trains DDR on the big
// core, and parks the big core in SRAM (sram.hpp manages SRAM handoff to the
// TPU).
//
// Register addresses and interrupt numbers follow the SG200X Technical
// Reference Manual (github.com/sophgo/sophgo-doc, SG200X/TRM); values measured
// on a LicheeRV Nano are noted explicitly.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::chip {

// Small C906 interrupt controller base addresses (the big core maps its own
// instances at the same addresses).
inline constexpr uintptr_t plic_base = 0x70000000U;
inline constexpr uintptr_t clint_base = 0x74000000U;
// Upper bound on PLIC source IDs (wired small-C906 sources are 16..61).
inline constexpr int plic_sources = 64;
// Small C906 PLIC priority/threshold registers are 3 bits wide (measured on
// silicon: writing all ones reads back 7), giving active priorities 1..7 and
// disabled priority 0.
inline constexpr uint32_t plic_priority_max = 7U;

// time CSR and CLINT mtime tick at the 25 MHz crystal frequency on both cores.
inline constexpr uint32_t time_hz = 25000000U;

// Rate groups use the CLINT software interrupt rather than a PLIC source
// (see arch/riscv64/sched_backend.cpp).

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
inline constexpr uintptr_t clk_en_1 = 0x03002004U;
inline constexpr uint32_t clk_en1_axi4_usb = 1U << 28U;
inline constexpr uint32_t clk_en1_apb_usb = 1U << 29U;
inline constexpr uintptr_t soft_cpuac_rstn =
    0x03003020U;  // active-low per-CPU soft reset
inline constexpr uint32_t cpu_rst_all = 0x7FU;
inline constexpr uint32_t cpu_rst_small_c906 = 1U << 6U;  // CPUSYS2
inline constexpr uintptr_t wdt0 =
    0x03010000U;  // DesignWare WDT, clocked at 25 MHz
inline constexpr uintptr_t wdt_cr = 0x00U;
inline constexpr uintptr_t wdt_torr = 0x04U;
inline constexpr uintptr_t wdt_crr = 0x0CU;
inline constexpr uint32_t wdt_kick = 0x76U;
inline constexpr uintptr_t gpio_base =
    0x03020000U;  // DesignWare GPIO ports A-D, 0x1000 stride
inline constexpr uintptr_t gpio_dr = 0x00U;
inline constexpr uintptr_t gpio_ddr = 0x04U;
inline constexpr uintptr_t gpio_ext = 0x50U;
// FTSN1-FTSN4 factory serial number registers in eFuse.
inline constexpr uintptr_t efuse_ftsn1 = 0x03050104U;
}  // namespace regs

// GPIO pin descriptor: port A..D (0..3), pin index, PINMUX offset, and
// alternate function value.
struct Pin {
  uint8_t port = 0xFFU;
  uint8_t num = 0U;
  uint16_t mux = 0U;
  uint8_t fn = 0U;

  constexpr bool valid() const { return port <= 3U && num <= 31U; }
};

inline constexpr Pin no_pin{};

// Decode a packed µBL board.h pin descriptor: MUBL_SG_PIN(port, pin, mux, fn).
constexpr Pin pin_from_mubl(uint32_t p) {
  return Pin{static_cast<uint8_t>((p >> 8U) & 0xFU),
             static_cast<uint8_t>(p & 31U),
             static_cast<uint16_t>((p >> 16U) & 0xFFFU),
             static_cast<uint8_t>((p >> 12U) & 7U)};
}

namespace gpio {
// Configure pin as output (level, then direction, then pinmux).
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
// Monotonic 25 MHz time CSR counter since reset.
uint64_t now();
// Start the 1 kHz CLINT timer tick driving sched::scheduler().on_tick().
void start_tick();
// Count of timer ticks delayed by at least one full period.
uint32_t late_ticks();
}  // namespace timebase

// Polled USB CDC-ACM serial port backed by µBL's USB device driver
// (third_party/mubl/src/hal/usb) with an application-specific product string
// (MUCORE_USB_PRODUCT). The USB OTG interrupt is not routed to the small C906,
// so poll() must be called periodically from the same context that calls
// write() (the underlying driver is not reentrant). Received bytes are buffered
// in rx_; when full, OUT packets are NAKed for flow control.
class UsbSerial : public hal::UartPort {
 public:
  void start();
  void stop();
  void poll();
  bool configured() const { return configured_; }
  // True when all queued transmit data has been sent and acknowledged.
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

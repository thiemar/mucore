// ESP32-C3 fixed-function USB Serial/JTAG controller (GPIO18/19) implementing
// mucore::hal::UartPort with IRQ-driven SPSC rings and automatic packet flush.
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "soc/interrupts.h"
#include "soc/system_reg.h"
#include "soc/usb_serial_jtag_reg.h"

namespace mucore::esp32c3 {

namespace {

UsbSerialJtag* g_usj = nullptr;

void usj_isr() {
  if (g_usj != nullptr) g_usj->on_irq();
}

}  // namespace

UsbSerialJtag::UsbSerialJtag(uint8_t irq_priority)
    : irq_priority_(irq_priority) {}

void UsbSerialJtag::init() {
  g_usj = this;
  mmio::set_bits(SYSTEM_PERIP_CLK_EN0_REG, SYSTEM_USB_DEVICE_CLK_EN);
  mmio::clear_bits(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_USB_DEVICE_RST);

  // Clear pending RX/TX interrupts and enable RX packet-received interrupt.
  mmio::write(USB_SERIAL_JTAG_INT_CLR_REG,
              USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_CLR |
                  USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR);
  mmio::write(USB_SERIAL_JTAG_INT_ENA_REG,
              USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ENA);

  irq::attach(ETS_USB_SERIAL_JTAG_INTR_SOURCE, usj_isr, irq_priority_);

  // The host may have sent a packet before the interrupt was set up, and the
  // endpoint takes no more until that one has been read. Resetting the chip
  // over USB does not clear it.
  irq::with_ceiling(irq_priority_, [this]() { drain_rx(); });
  initialized_ = true;
}

void UsbSerialJtag::drain_rx() {
  while ((mmio::read(USB_SERIAL_JTAG_EP1_CONF_REG) &
          USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL) != 0U) {
    const auto b =
        static_cast<uint8_t>(mmio::read(USB_SERIAL_JTAG_EP1_REG) & 0xFFU);
    (void)rx_.push(b);
  }
}

// Fill one full-speed USB IN packet of up to 64 bytes. The controller sends a
// full packet by itself and a shorter one on WR_DONE. The host takes only a
// short packet as the end of the data, so when a full packet empties the ring,
// an empty one has to follow it.
void UsbSerialJtag::pump_tx() {
  constexpr uint32_t packet_bytes = 64U;
  const auto fifo_writable = [] {
    return (mmio::read(USB_SERIAL_JTAG_EP1_CONF_REG) &
            USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE) != 0U;
  };
  uint32_t count = 0U;
  uint8_t b = 0;
  while (count < packet_bytes && fifo_writable() && tx_.pop(b)) {
    mmio::write(USB_SERIAL_JTAG_EP1_REG, b);
    count++;
  }
  if (count == packet_bytes) {
    full_packet_sent_ = true;
  } else if (count > 0U || (full_packet_sent_ && fifo_writable())) {
    mmio::write(USB_SERIAL_JTAG_EP1_CONF_REG, USB_SERIAL_JTAG_WR_DONE);
    full_packet_sent_ = false;
  }
  if (!tx_.empty() || full_packet_sent_) {
    mmio::set_bits(USB_SERIAL_JTAG_INT_ENA_REG,
                   USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
  } else {
    mmio::clear_bits(USB_SERIAL_JTAG_INT_ENA_REG,
                     USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
  }
}

size_t UsbSerialJtag::write(const uint8_t* data, size_t n) {
  if (!initialized_ || data == nullptr || n == 0U) return 0U;
  const size_t written = tx_.write(data, n);
  if (written > 0U) {
    irq::with_ceiling(irq_priority_, [this]() { pump_tx(); });
  }
  return written;
}

size_t UsbSerialJtag::read(uint8_t* data, size_t max) {
  if (!initialized_ || data == nullptr || max == 0U) return 0U;
  return rx_.read(data, max);
}

void UsbSerialJtag::on_irq() {
  const uint32_t st = mmio::read(USB_SERIAL_JTAG_INT_ST_REG);
  if ((st & USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ST) != 0U) {
    mmio::write(USB_SERIAL_JTAG_INT_CLR_REG,
                USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_CLR);
    drain_rx();
  }
  if ((st & USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ST) != 0U) {
    mmio::write(USB_SERIAL_JTAG_INT_CLR_REG,
                USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR);
    pump_tx();
  }
}

}  // namespace mucore::esp32c3

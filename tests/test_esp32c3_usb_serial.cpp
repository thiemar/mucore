// Host ASan+UBSan tests of the ESP32-C3 USB Serial/JTAG driver, compiled as is
// against a model of the IN endpoint (see tests/esp32c3_model).
#include <cstdint>
#include <initializer_list>
#include <vector>

#include "check.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "soc/usb_serial_jtag_reg.h"

namespace {

struct Model {
  mucore::irq::Handler isr = nullptr;
  uint32_t irq_enable = 0;
  std::vector<uint8_t> fifo;
  bool packet_ready = false;  // waiting for the host to collect it

  std::vector<uint8_t> transfer;   // packets since the last short one
  std::vector<uint8_t> delivered;  // what the host application has seen
};

Model g_hw;

// The host polls the endpoint. It passes data on when a short packet ends the
// transfer. Returns false if there was nothing to collect.
bool host_poll() {
  if (!g_hw.packet_ready) return false;
  g_hw.transfer.insert(g_hw.transfer.end(), g_hw.fifo.begin(), g_hw.fifo.end());
  if (g_hw.fifo.size() < 64U) {
    g_hw.delivered.insert(g_hw.delivered.end(), g_hw.transfer.begin(),
                          g_hw.transfer.end());
    g_hw.transfer.clear();
  }
  g_hw.fifo.clear();
  g_hw.packet_ready = false;
  if ((g_hw.irq_enable & USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA) != 0U) {
    g_hw.isr();
  }
  return true;
}

void test_every_length_reaches_the_host() {
  for (const size_t n : {1U, 63U, 64U, 65U, 127U, 128U, 129U, 192U, 500U}) {
    g_hw = Model{};
    mucore::esp32c3::UsbSerialJtag usb;
    usb.init();
    std::vector<uint8_t> data(n);
    for (size_t i = 0; i < n; i++) data[i] = static_cast<uint8_t>(i * 7U);
    CHECK(usb.write(data.data(), n) == n);
    int polls = 0;
    while (host_poll() && polls < 100) polls++;
    CHECK(polls < 100);
    CHECK(g_hw.delivered == data);
    CHECK((g_hw.irq_enable & USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA) == 0U);
  }
}

void test_more_data_after_a_full_packet() {
  g_hw = Model{};
  mucore::esp32c3::UsbSerialJtag usb;
  usb.init();
  const std::vector<uint8_t> data(64U, 0x5AU);
  std::vector<uint8_t> expected;
  for (int i = 0; i < 3; i++) {
    CHECK(usb.write(data.data(), data.size()) == data.size());
    expected.insert(expected.end(), data.begin(), data.end());
    if (i == 1) CHECK(host_poll());
  }
  while (host_poll()) {
  }
  CHECK(g_hw.delivered == expected);
}

}  // namespace

namespace mucore {

uint32_t mmio::read(uint32_t addr) {
  if (addr == USB_SERIAL_JTAG_EP1_CONF_REG) {
    return g_hw.packet_ready ? 0U : USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE;
  }
  if (addr == USB_SERIAL_JTAG_INT_ENA_REG) return g_hw.irq_enable;
  if (addr == USB_SERIAL_JTAG_INT_ST_REG) {
    return USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ST;
  }
  return 0U;
}

void mmio::write(uint32_t addr, uint32_t val) {
  if (addr == USB_SERIAL_JTAG_EP1_REG) {
    CHECK(!g_hw.packet_ready);
    g_hw.fifo.push_back(static_cast<uint8_t>(val));
    if (g_hw.fifo.size() == 64U) g_hw.packet_ready = true;
  } else if (addr == USB_SERIAL_JTAG_EP1_CONF_REG) {
    if ((val & USB_SERIAL_JTAG_WR_DONE) != 0U) g_hw.packet_ready = true;
  } else if (addr == USB_SERIAL_JTAG_INT_ENA_REG) {
    g_hw.irq_enable = val;
  }
}

void irq::attach(int, Handler handler, uint8_t) { g_hw.isr = handler; }

}  // namespace mucore

int main() {
  test_every_length_reaches_the_host();
  test_more_data_after_a_full_packet();
  return test::result();
}

// Host ASan+UBSan tests of the ESP32-C3 USB Serial/JTAG driver, compiled as is
// against a model of both endpoints (see tests/esp32c3_model).
#include <cstdint>
#include <initializer_list>
#include <string>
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

  // OUT endpoint. It holds one packet, and refuses the next until that one has
  // been read. A chip reset over USB does not empty it.
  std::vector<uint8_t> out;
  bool out_flag = false;  // the "packet received" interrupt flag
};

Model g_hw;

// When the host sends a packet, relative to what init() does.
enum class Arrival {
  before_init,
  flag_cleared,
  handler_attached,
  after_init,
  done
};
Arrival g_arrival = Arrival::done;

void raise_out_irq() {
  if (g_hw.isr != nullptr && g_hw.out_flag &&
      (g_hw.irq_enable & USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ENA) != 0U) {
    g_hw.isr();
  }
}

// Returns false if the endpoint is still full.
bool host_send(const std::vector<uint8_t>& packet) {
  if (!g_hw.out.empty()) return false;
  g_hw.out = packet;
  g_hw.out_flag = true;
  raise_out_irq();
  return true;
}

const std::vector<uint8_t> kFirstPacket = {'f', 'i', 'r', 's', 't'};

void arrive_at(Arrival now) {
  if (g_arrival != now) return;
  g_arrival = Arrival::done;
  CHECK(host_send(kFirstPacket));
}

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

// The host may send a packet at any time while the chip starts. Left unread, it
// would keep every later one out.
void test_input_during_start_up() {
  for (const Arrival arrival :
       {Arrival::before_init, Arrival::flag_cleared, Arrival::handler_attached,
        Arrival::after_init}) {
    g_hw = Model{};
    g_arrival = arrival;
    arrive_at(Arrival::before_init);
    mucore::esp32c3::UsbSerialJtag usb;
    usb.init();
    arrive_at(Arrival::after_init);
    CHECK(host_send({'n', 'e', 'x', 't'}));

    uint8_t got[16]{};
    const size_t n = usb.read(got, sizeof(got));
    CHECK(std::string(got, got + n) == "firstnext");
    CHECK(usb.rx_overruns() == 0U);
  }
}

}  // namespace

namespace mucore {

uint32_t mmio::read(uint32_t addr) {
  if (addr == USB_SERIAL_JTAG_EP1_CONF_REG) {
    return (g_hw.packet_ready ? 0U : USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE) |
           (g_hw.out.empty() ? 0U : USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL);
  }
  if (addr == USB_SERIAL_JTAG_EP1_REG) {
    CHECK(!g_hw.out.empty());
    const uint8_t b = g_hw.out.front();
    g_hw.out.erase(g_hw.out.begin());
    return b;
  }
  if (addr == USB_SERIAL_JTAG_INT_ENA_REG) return g_hw.irq_enable;
  if (addr == USB_SERIAL_JTAG_INT_ST_REG) {
    return USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ST |
           (g_hw.out_flag ? USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_ST : 0U);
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
    raise_out_irq();
  } else if (addr == USB_SERIAL_JTAG_INT_CLR_REG &&
             (val & USB_SERIAL_JTAG_SERIAL_OUT_RECV_PKT_INT_CLR) != 0U) {
    g_hw.out_flag = false;
    arrive_at(Arrival::flag_cleared);
  }
}

void irq::attach(int, Handler handler, uint8_t) {
  g_hw.isr = handler;
  raise_out_irq();
  arrive_at(Arrival::handler_attached);
}

}  // namespace mucore

int main() {
  test_every_length_reaches_the_host();
  test_more_data_after_a_full_packet();
  test_input_during_start_up();
  return test::result();
}

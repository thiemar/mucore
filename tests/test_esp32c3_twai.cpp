// Host ASan+UBSan tests of the ESP32-C3 TWAI driver. twai.cpp is compiled as
// is, with tests/esp32c3_model ahead of src/ on the include path, and runs
// against the model below. Where the TRM is silent, the model follows the
// SJA1000 data sheet, whose core the controller implements.
#include <cstdint>
#include <deque>
#include <vector>

#include "check.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/chip/host/platform.hpp"
#include "soc/reg_base.h"

using mucore::esp32c3::TwaiCan;
using mucore::hal::CanFrame;
using mucore::hal::CanMode;
namespace can_status = mucore::hal::can_status;

namespace {

constexpr uint32_t kIrqRi = 1U << 0;
constexpr uint32_t kIrqTi = 1U << 1;
constexpr uint32_t kIrqEi = 1U << 2;
constexpr uint32_t kIrqDoi = 1U << 3;
constexpr uint32_t kIrqBei = 1U << 7;

struct RxEntry {
  mucore::esp32c3::twai_codec::RawFrame raw;
  bool missed = false;
};

struct Model {
  mucore::irq::Handler isr = nullptr;
  bool attached = false;

  bool reset_mode = true;
  uint32_t mode_flags = 0;
  uint32_t irq_enable = 0;
  uint32_t irq_pending = 0;
  uint8_t buffer[13]{};
  std::deque<RxEntry> rx;
  bool overrun = false;

  bool tx_pending = false;  // requested, not finished (TBS == 0)
  bool tx_on_bus = false;   // past the point where it can be cancelled
  bool tx_complete = true;  // TCS
  std::vector<uint32_t> sent;
  uint32_t tx_id = 0;

  bool bus_off = false;
  bool error_status = false;
  bool bus_error_armed = true;
  uint32_t isr_runs = 0;
};

Model g_hw;

uint32_t extended_id(const uint8_t* b) {
  return static_cast<uint32_t>(b[1]) << 21 | static_cast<uint32_t>(b[2]) << 13 |
         static_cast<uint32_t>(b[3]) << 5 | static_cast<uint32_t>(b[4]) >> 3;
}

// Run the handler while an enabled interrupt is pending and nothing masks it.
void deliver() {
  while (g_hw.attached && g_hw.isr != nullptr &&
         mucore::irq::model_ceiling > mucore::irq::prio_device &&
         (g_hw.irq_pending & g_hw.irq_enable) != 0U) {
    mucore::irq::model_ceiling = mucore::irq::prio_device;
    g_hw.isr_runs++;
    g_hw.isr();
    mucore::irq::model_ceiling = 255U;
  }
}

void raise_irq(uint32_t cause) {
  g_hw.irq_pending |= cause & g_hw.irq_enable;
  deliver();
}

void release_tx_buffer(bool complete) {
  g_hw.tx_pending = false;
  g_hw.tx_on_bus = false;
  g_hw.tx_complete = complete;
  if (complete) g_hw.sent.push_back(g_hw.tx_id);
}

// The frame in the transmit buffer has been sent.
void finish_tx() {
  CHECK(g_hw.tx_pending);
  release_tx_buffer(true);
  raise_irq(kIrqTi);
}

void rx_frame(uint32_t id, bool missed = false) {
  CanFrame f{};
  f.id = id;
  f.len = 1;
  g_hw.rx.push_back({mucore::esp32c3::twai_codec::encode_frame(f), missed});
  if (missed) g_hw.overrun = true;
  raise_irq(kIrqRi | (missed ? kIrqDoi : 0U));
}

void bus_error() {
  if (!g_hw.bus_error_armed) return;
  g_hw.bus_error_armed = false;
  raise_irq(kIrqBei);
}

void enter_reset_mode() {
  if (g_hw.reset_mode) return;
  g_hw.reset_mode = true;
  g_hw.rx.clear();
  if (g_hw.tx_pending) release_tx_buffer(false);
}

void command(uint32_t value) {
  if ((value & (1U << 2)) != 0U && !g_hw.rx.empty()) g_hw.rx.pop_front();
  if ((value & (1U << 3)) != 0U) g_hw.overrun = false;
  if ((value & ((1U << 0) | (1U << 4))) != 0U) {
    CHECK(!g_hw.tx_pending && !g_hw.reset_mode);
    g_hw.tx_pending = true;
    g_hw.tx_complete = false;
    g_hw.tx_id = extended_id(g_hw.buffer);
  }
  if ((value & (1U << 1)) != 0U && g_hw.tx_pending && !g_hw.tx_on_bus) {
    release_tx_buffer(false);
    g_hw.irq_pending |= kIrqTi & g_hw.irq_enable;
  }
}

uint32_t read_twai(uint32_t offset) {
  switch (offset) {
    case 0x00:
      return g_hw.mode_flags | (g_hw.reset_mode ? 1U : 0U);
    case 0x08:
      return (g_hw.rx.empty() ? 0U : 1U << 0) | (g_hw.overrun ? 1U << 1 : 0U) |
             (g_hw.tx_pending ? 0U : 1U << 2) |
             (g_hw.tx_complete ? 1U << 3 : 0U) |
             (g_hw.error_status ? 1U << 6 : 0U) |
             (g_hw.bus_off ? 1U << 7 : 0U) |
             (!g_hw.rx.empty() && g_hw.rx.front().missed ? 1U << 8 : 0U);
    case 0x0C: {
      const uint32_t ir = g_hw.irq_pending;
      g_hw.irq_pending = 0U;
      return ir;
    }
    case 0x10:
      return g_hw.irq_enable;
    case 0x30:
      g_hw.bus_error_armed = true;
      return 0U;
    default:
      break;
  }
  if (offset >= 0x40U && offset <= 0x70U && !g_hw.rx.empty()) {
    CHECK(!g_hw.rx.front().missed);
    return g_hw.rx.front().raw.bytes[(offset - 0x40U) / 4U];
  }
  return 0U;
}

void write_twai(uint32_t offset, uint32_t value) {
  if (offset == 0x00U) {
    if ((value & 1U) != 0U) {
      enter_reset_mode();
    } else {
      g_hw.reset_mode = false;
    }
    g_hw.mode_flags = value & ~1U;
  } else if (offset == 0x04U) {
    command(value);
  } else if (offset == 0x10U) {
    g_hw.irq_enable = value;
  } else if (offset >= 0x40U && offset <= 0x70U && !g_hw.reset_mode) {
    CHECK(!g_hw.tx_pending);
    g_hw.buffer[(offset - 0x40U) / 4U] = static_cast<uint8_t>(value);
  }
}

CanFrame frame(uint32_t id) {
  CanFrame f{};
  f.id = id;
  f.len = 8;
  return f;
}

struct Bus {
  TwaiCan can{mucore::esp32c3::Pin{4}, mucore::esp32c3::Pin{5}};
  explicit Bus(CanMode mode = CanMode::normal) {
    g_hw = Model{};
    mucore::host::set_time_us(1000U);
    CHECK(can.open(1000000U, mode));
  }
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
};

void test_sends_in_order_and_timestamps() {
  Bus bus;
  for (uint32_t id = 1; id <= 4; id++) CHECK(bus.can.send(frame(id), id == 2U));
  CHECK(!bus.can.tx_idle());
  uint64_t ts = 0;
  for (uint32_t id = 1; id <= 4; id++) {
    mucore::host::set_time_us(1000U + id);
    finish_tx();
    CHECK(bus.can.take_tx_timestamp(ts) == (id == 2U));
  }
  CHECK(ts == 1002U);
  CHECK((g_hw.sent == std::vector<uint32_t>{1, 2, 3, 4}));
  CHECK(bus.can.tx_idle());
}

void test_abort_tx_drops_everything_not_on_the_bus() {
  {
    Bus bus;
    for (uint32_t id = 1; id <= 4; id++) CHECK(bus.can.send(frame(id), true));
    bus.can.abort_tx();
    CHECK(g_hw.sent.empty());
    CHECK(bus.can.tx_idle());
    uint64_t ts = 0;
    CHECK(!bus.can.take_tx_timestamp(ts));
    CHECK(bus.can.send(frame(9)));
    finish_tx();
    CHECK((g_hw.sent == std::vector<uint32_t>{9}));
  }
  {
    Bus bus;
    for (uint32_t id = 1; id <= 4; id++) CHECK(bus.can.send(frame(id)));
    g_hw.tx_on_bus = true;
    bus.can.abort_tx();
    CHECK(!bus.can.tx_idle());
    finish_tx();
    CHECK((g_hw.sent == std::vector<uint32_t>{1}));
    CHECK(bus.can.tx_idle());
  }
}

void test_overrun_frames_are_counted_not_delivered() {
  Bus bus;
  rx_frame(0x101);
  // Interrupts were off while the FIFO ran over.
  g_hw.attached = false;
  rx_frame(0x102);
  rx_frame(0x7FF, true);
  rx_frame(0x7FF, true);
  rx_frame(0x103);
  g_hw.attached = true;
  deliver();
  CanFrame f{};
  for (const uint32_t id : {0x101U, 0x102U, 0x103U}) {
    CHECK(bus.can.receive(f) && f.id == id);
  }
  CHECK(!bus.can.receive(f));
  CHECK(bus.can.rx_dropped() == 2U);
  CHECK((bus.can.status(true) & can_status::rx_overrun) != 0U);
  CHECK((bus.can.status(true) & can_status::rx_overrun) == 0U);
}

void test_set_filters_keeps_the_queue_moving() {
  Bus bus;
  for (uint32_t id = 1; id <= 3; id++) CHECK(bus.can.send(frame(id)));
  const auto filter = mucore::hal::CanFilter::dronecan_message(341);
  CHECK(bus.can.set_filters(&filter, 1));
  // Frame 1 was cancelled by reset mode, without an interrupt.
  CHECK(g_hw.tx_pending);
  finish_tx();
  finish_tx();
  CHECK((g_hw.sent == std::vector<uint32_t>{2, 3}));
  CHECK(bus.can.tx_idle());
}

void test_late_tx_interrupt_does_not_release_a_new_frame() {
  Bus bus;
  CHECK(bus.can.send(frame(1), true));
  CHECK(bus.can.send(frame(2)));
  raise_irq(kIrqTi);
  CHECK(!bus.can.tx_idle());
  finish_tx();
  uint64_t ts = 0;
  CHECK(bus.can.take_tx_timestamp(ts));
  finish_tx();
  CHECK((g_hw.sent == std::vector<uint32_t>{1, 2}));
}

// Error counters do not move in listen-only mode: ES stays 0.
void test_wrong_bit_rate_is_seen_while_listening() {
  Bus bus(CanMode::listen_only);
  CHECK(!bus.can.take_bus_error());
  for (int poll = 0; poll < 3; poll++) {
    const uint32_t before = g_hw.isr_runs;
    for (int i = 0; i < 100; i++) bus_error();
    CHECK(g_hw.isr_runs == before + 1U);  // no interrupt storm
    CHECK(bus.can.take_bus_error());
    CHECK(!bus.can.take_bus_error());
  }
  bus_error();
  CHECK((bus.can.status(true) & can_status::bus_error) != 0U);
  CHECK((bus.can.status(true) & can_status::bus_error) == 0U);
  bus_error();
  CHECK((bus.can.status(false) & can_status::bus_error) != 0U);
}

void test_bus_off_recovery_resumes_sending() {
  Bus bus;
  for (uint32_t id = 1; id <= 3; id++) CHECK(bus.can.send(frame(id)));
  g_hw.bus_off = true;
  g_hw.error_status = true;
  enter_reset_mode();
  raise_irq(kIrqEi);
  CHECK(!g_hw.reset_mode);  // recovery has been started
  CHECK(bus.can.error_warning());
  g_hw.bus_off = false;
  g_hw.error_status = false;
  raise_irq(kIrqEi);
  finish_tx();
  finish_tx();
  CHECK((g_hw.sent == std::vector<uint32_t>{2, 3}));
  CHECK(!bus.can.error_warning());
}

}  // namespace

namespace mucore {

uint32_t mmio::read(uint32_t addr) {
  return addr >= DR_REG_TWAI_BASE && addr < DR_REG_TWAI_BASE + 0x80U
             ? read_twai(addr - DR_REG_TWAI_BASE)
             : 0U;
}

void mmio::write(uint32_t addr, uint32_t val) {
  if (addr >= DR_REG_TWAI_BASE && addr < DR_REG_TWAI_BASE + 0x80U) {
    write_twai(addr - DR_REG_TWAI_BASE, val);
  }
}

void irq::attach(int, Handler handler, uint8_t) {
  g_hw.isr = handler;
  g_hw.attached = true;
}
void irq::disable(int) { g_hw.attached = false; }

namespace esp32c3 {
uint32_t clock::apb_hz() { return 80000000U; }
void gpio::output(Pin, bool, bool, Pull, Drive) {}
void gpio::input(Pin, Pull) {}
void gpio::route_output(Pin, uint32_t, bool, Pull, Drive) {}
void gpio::route_input(Pin, uint32_t, Pull) {}
void gpio::route_input_shared(Pin, uint32_t) {}
void gpio::write(Pin, bool) {}
}  // namespace esp32c3

}  // namespace mucore

int main() {
  mucore::irq::model_on_unmask = deliver;
  test_sends_in_order_and_timestamps();
  test_abort_tx_drops_everything_not_on_the_bus();
  test_overrun_frames_are_counted_not_delivered();
  test_set_filters_keeps_the_queue_moving();
  test_late_tx_interrupt_does_not_release_a_new_frame();
  test_wrong_bit_rate_is_seen_while_listening();
  test_bus_off_recovery_resumes_sending();
  return test::result();
}

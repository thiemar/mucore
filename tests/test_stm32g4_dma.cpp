// The STM32G4 DMA drivers, run as they are against a register model
// (tests/stm32g4_model/) in which DMA and interrupts fall between any two
// register accesses. The DMA registers hold 32-bit addresses, so everything
// that the drivers point them at is static and the test is linked low (see
// tests/CMakeLists.txt).
#include <algorithm>
#include <cstring>
#include <new>
#include <random>
#include <vector>

#include "check.hpp"
#include "model.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"
#include "mucore/chip/stm32g4/ring_position.hpp"

using namespace mucore::stm32g4;

namespace {

const Pin sck = {GPIOA, 5, 5};
const Pin miso = {GPIOA, 6, 5};
const Pin mosi = {GPIOA, 7, 5};
const Pin cs_a = {GPIOA, 4, 0};
const Pin cs_b = {GPIOA, 3, 0};
constexpr uint8_t isr_priority = 3;
constexpr uint8_t reader_priority = 5;
constexpr unsigned task_priority = 6;

class Rng {
 public:
  explicit Rng(uint32_t seed) : engine_(seed) {}
  uint32_t operator()() { return static_cast<uint32_t>(engine_()); }

 private:
  std::mt19937 engine_;
};

uint8_t buf_a[600];
uint8_t buf_b[600];

struct Ended {
  int count = 0;
  bool ok = false;
  bool cs_was_high = false;
};
Ended ended;

void on_done(void* context, bool ok) {
  auto& e = *static_cast<Ended*>(context);
  e.count++;
  e.ok = ok;
  e.cs_was_high = (GPIOA->ODR.raw & (1U << cs_a.num)) != 0U;
}

struct SpiSetup {
  explicit SpiSetup(uint32_t seed)
      : bus(SPI1, sck, miso, mosi, 12000000U, {1, 1}, {1, 2}, isr_priority),
        a(bus, cs_a, 12000000U),
        b(bus, cs_b, 6000000U) {
    model::reset(seed);
    model::state.cs_pins = (1U << cs_a.num) | (1U << cs_b.num);
    bus.init();
    a.init();
    b.init();
    model::state.frames.clear();
    model::state.priority = task_priority;
    ended = Ended{};
  }
  DmaSpiBus bus;
  DmaSpiDevice a;
  DmaSpiDevice b;
};

std::vector<uint8_t> random_bytes(Rng& rng, size_t n) {
  std::vector<uint8_t> v(n);
  for (uint8_t& x : v) x = static_cast<uint8_t>(rng());
  return v;
}

void vary_timing(Rng& rng) {
  model::state.irq_latency = 1U + rng() % 12U;
  model::state.dma_latency = 1U + rng() % 3U;
  model::state.spi_byte_steps = 3U + rng() % 12U;
  model::state.uart_byte_steps = 4U + rng() % 12U;
}

// Both directions, one of them, and both in one buffer.
void test_spi_transfers() {
  Rng rng(1);
  SpiSetup s(1);
  for (int i = 0; i < 400; i++) {
    vary_timing(rng);
    const size_t n = 1U + rng() % 300U;
    const auto out = random_bytes(rng, n);
    const auto in = random_bytes(rng, n);
    const bool send = i % 4 != 1;
    const bool receive = i % 4 != 2;
    uint8_t* const rx = i % 4 == 3 ? buf_a : buf_b;
    std::memset(buf_b, 0xEE, sizeof(buf_b));
    std::copy(out.begin(), out.end(), buf_a);
    model::state.miso.assign(in.begin(), in.end());
    model::state.frames.clear();
    ended = Ended{};
    CHECK(s.a.start(send ? buf_a : nullptr, receive ? rx : nullptr, n, on_done,
                    &ended));
    while (ended.count == 0) model::run(1);
    model::run(50);
    CHECK(ended.count == 1 && ended.ok && ended.cs_was_high);
    CHECK(model::state.frames.size() == 1);
    CHECK(model::state.frames[0].cs == cs_a.num);
    CHECK(model::state.frames[0].mosi ==
          (send ? out : std::vector<uint8_t>(n, 0U)));
    if (receive) CHECK(std::equal(in.begin(), in.end(), rx));
    CHECK(receive || buf_b[0] == 0xEE);
    CHECK(rx == buf_a || buf_b[n] == 0xEE);
  }
  CHECK(!s.a.start(buf_a, nullptr, 0, on_done, &ended));
  CHECK(!s.a.start(buf_a, nullptr, 65536, on_done, &ended));
}

// A command on the same bus, from the same device or another, comes after the
// transfer that is under way, also where the interrupt cannot end it.
void test_spi_waits_for_transfer() {
  Rng rng(2);
  SpiSetup s(2);
  for (int i = 0; i < 300; i++) {
    vary_timing(rng);
    model::state.priority = (i % 3 == 0) ? isr_priority - 1U : task_priority;
    const size_t n = 1U + rng() % 100U;
    const auto out = random_bytes(rng, n);
    std::copy(out.begin(), out.end(), buf_a);
    model::state.frames.clear();
    ended = Ended{};
    CHECK(s.a.start(buf_a, nullptr, n, on_done, &ended));
    model::run(rng() % 400U);
    const uint8_t command[3] = {0x12, 0x34, static_cast<uint8_t>(i)};
    uint8_t echo[3]{};
    DmaSpiDevice& next = (i % 2 == 0) ? s.a : s.b;
    CHECK(next.transfer(command, echo, 3));
    CHECK(ended.count == 1 && ended.ok);
    CHECK(model::state.frames.size() == 2);
    CHECK(model::state.frames[0].mosi == out);
    CHECK(model::state.frames[1].cs == (i % 2 == 0 ? cs_a.num : cs_b.num));
    CHECK(model::state.frames[1].mosi ==
          std::vector<uint8_t>(command, command + 3));
    CHECK(std::memcmp(echo, command, 3) == 0);
    s.a.wait();  // nothing to wait for
    CHECK(ended.count == 1);
  }
}

// A transfer whose completion begins the next one, as a driver's queue would.
struct Chain {
  DmaSpiDevice* device;
  int left;
};
void next_in_chain(void* context, bool ok) {
  auto& c = *static_cast<Chain*>(context);
  CHECK(ok);
  if (--c.left > 0) {
    CHECK(c.device->start(buf_a, nullptr, 5, next_in_chain, &c));
  }
}
void test_spi_chained() {
  SpiSetup s(3);
  static Chain chain;
  chain = {&s.a, 20};
  CHECK(s.a.start(buf_a, nullptr, 5, next_in_chain, &chain));
  while (chain.left > 0) model::run(1);
  CHECK(model::state.frames.size() == 20);
  for (const auto& f : model::state.frames) CHECK(f.mosi.size() == 5);
}

void test_spi_failures() {
  Rng rng(4);
  SpiSetup s(4);
  model::state.may_abort = true;
  const auto works_again = [&] {
    model::state.miso.clear();
    model::state.frames.clear();
    ended = Ended{};
    std::memset(buf_a, 0x5A, 20);
    CHECK(s.a.start(buf_a, buf_b, 20, on_done, &ended));
    s.a.wait();
    CHECK(ended.count == 1 && ended.ok);
    CHECK(model::state.frames.back().mosi == std::vector<uint8_t>(20, 0x5A));
  };
  // A bus error on either channel ends the transfer and says so.
  for (int i = 0; i < 60; i++) {
    vary_timing(rng);
    ended = Ended{};
    CHECK(s.a.start(buf_a, buf_b, 40, on_done, &ended));
    model::run(rng() % 200U);
    model::state.dma_fault = (i % 2 == 0) ? 10U : 11U;
    const uint64_t before = model::state.steps;
    s.a.wait();
    CHECK(ended.count == 1);
    CHECK(model::state.steps - before < 2000U);  // not by giving up on it
    CHECK(ended.ok == (model::state.dma_fault != 0U));
    model::state.dma_fault = 0;
    works_again();
  }
  // So does a clock that stops, whether or not the interrupt can run.
  for (const unsigned priority : {task_priority, isr_priority - 1U}) {
    model::state.priority = priority;
    ended = Ended{};
    CHECK(s.a.start(buf_a, buf_b, 40, on_done, &ended));
    model::run(60);
    model::state.spi_stalled = true;
    s.a.wait();
    CHECK(ended.count == 1 && !ended.ok);
    model::state.spi_stalled = false;
    model::run(500);
    works_again();
  }
}

alignas(DmaUart) uint8_t uart_storage[sizeof(DmaUart)];

DmaUart& make_uart(uint32_t seed) {
  auto* uart =
      new (uart_storage) DmaUart(USART1, {GPIOA, 9, 7}, {GPIOA, 10, 7}, 921600U,
                                 {1, 3}, {2, 6}, isr_priority);
  model::reset(seed);
  uart->init();
  model::state.priority = task_priority;
  return *uart;
}

void test_uart_tx() {
  Rng rng(5);
  DmaUart& uart = make_uart(5);
  std::vector<uint8_t> sent;
  const uint32_t before = model::state.interrupts;
  uint32_t writes = 0;
  while (sent.size() < 60000U) {
    vary_timing(rng);
    // From below the interrupt's priority, or from above it.
    model::state.priority = (rng() % 4U == 0U) ? 1U : task_priority;
    const auto chunk = random_bytes(rng, 1U + rng() % 200U);
    const size_t n = uart.write(chunk.data(), chunk.size());
    CHECK(n <= chunk.size());
    CHECK(!uart.tx_idle() || n == 0U);
    writes++;
    sent.insert(sent.end(), chunk.begin(),
                chunk.begin() + static_cast<ptrdiff_t>(n));
    model::state.priority = task_priority;
    model::run(rng() % 3000U);
    if (uart.tx_idle()) {
      CHECK(model::state.uart_out.size() == sent.size());
    }
  }
  while (!uart.tx_idle()) model::run(1);
  CHECK(model::state.uart_out == sent);
  CHECK(uart.write_space() == 511U);
  // At most: one to start each write, and one at the end of each stretch that
  // the ring does not split.
  CHECK(model::state.interrupts - before <= 3U * writes);
}

void test_uart_rx() {
  Rng rng(6);
  DmaUart& uart = make_uart(6);
  std::vector<uint8_t> sent;
  std::vector<uint8_t> got;
  uint8_t buf[700];
  while (sent.size() < 100000U) {
    vary_timing(rng);
    model::state.barrier_steps = 1U + rng() % 20U;
    const auto chunk = random_bytes(rng, rng() % 200U);
    model::state.uart_in.insert(model::state.uart_in.end(), chunk.begin(),
                                chunk.end());
    sent.insert(sent.end(), chunk.begin(), chunk.end());
    // Never more than 400 bytes behind.
    while (model::state.uart_in.size() > 100U) {
      model::run(rng() % 800U);
      const size_t available = uart.available();
      const size_t max = 1U + rng() % sizeof(buf);
      const size_t n = uart.read(buf, max);
      CHECK(n >= std::min(available, max));
      got.insert(got.end(), buf, buf + n);
    }
  }
  while (!model::state.uart_in.empty()) model::run(1);
  model::run(100);
  while (const size_t n = uart.read(buf, 7))
    got.insert(got.end(), buf, buf + n);
  CHECK(got == sent);
  CHECK(uart.rx_overruns() == 0);
  CHECK(uart.available() == 0);
}

// A reader that falls behind loses whole stretches, is told how much, and gets
// nothing that is out of order or half overwritten.
void test_uart_rx_overrun() {
  Rng rng(7);
  DmaUart& uart = make_uart(7);
  uint8_t buf[600];
  uint32_t next = 0;      // each byte says its place, modulo 251
  uint32_t expected = 0;  // the place of the next byte to read
  uint32_t lost = 0;
  int overruns = 0;
  for (int i = 0; i < 1500; i++) {
    vary_timing(rng);
    model::state.barrier_steps = (rng() % 4U == 0U) ? 4000U : 1U;
    for (uint32_t k = rng() % 900U; k > 0U; k--) {
      model::state.uart_in.push_back(static_cast<uint8_t>(next++ % 251U));
    }
    model::run(rng() % 12000U);
    const size_t n = uart.read(buf, sizeof(buf));
    if (uart.rx_overruns() != lost) {
      CHECK(n == 0U);
      expected += uart.rx_overruns() - lost;
      lost = uart.rx_overruns();
      overruns++;
    }
    bool in_order = true;
    for (size_t k = 0; k < n; k++) {
      in_order = in_order && buf[k] == expected++ % 251U;
    }
    CHECK(in_order);
  }
  CHECK(overruns > 50);
  // 511 bytes unread are all still there; one more is too many.
  model::state.barrier_steps = 1;
  for (const uint32_t unread : {511U, 512U}) {
    while (!model::state.uart_in.empty()) model::run(1);
    model::run(200);
    while (uart.read(buf, sizeof(buf)) != 0U) {
    }
    model::state.uart_in.assign(unread, 0x42);
    while (!model::state.uart_in.empty()) model::run(1);
    model::run(200);
    // Which a reader that asks first must also find out.
    CHECK(uart.available() == 511U);
    CHECK(uart.read(buf, sizeof(buf)) == (unread == 511U ? 511U : 0U));
  }
}

// A reader of a higher priority than the one that changes the rate, which runs
// again and again meanwhile.
struct Reader {
  DmaUart* uart = nullptr;
  bool stop = false;
  std::vector<uint8_t> got;
} reader;
void reader_isr() {
  if (reader.stop) return;
  uint8_t buf[600];
  const size_t n = reader.uart->read(buf, sizeof(buf));
  reader.got.insert(reader.got.end(), buf, buf + n);
  NVIC_SetPendingIRQ(TIM7_DAC_IRQn);
}

void test_uart_set_baud_under_reader() {
  Rng rng(10);
  DmaUart& uart = make_uart(10);
  reader.uart = &uart;
  mucore::irq::attach(TIM7_DAC_IRQn, reader_isr, reader_priority);
  uint8_t buf[600]{};
  uint32_t total = 0;
  for (int i = 0; i < 400; i++) {
    vary_timing(rng);
    // It gets bytes from before the change and from after it, each in order,
    // and only what came between is missing.
    const std::vector<uint8_t> old = random_bytes(rng, 1U + rng() % 500U);
    model::state.uart_in.assign(old.begin(), old.end());
    model::run(rng() % 4000U);
    reader.got.clear();
    reader.stop = false;
    CHECK(uart.write(buf, rng() % 4U) < 4U);
    NVIC_SetPendingIRQ(TIM7_DAC_IRQn);
    CHECK(uart.set_baud(i % 2 == 0 ? 115200U : 921600U));
    reader.stop = true;
    model::state.uart_in.clear();
    model::run(40);
    CHECK(reader.got.size() <= old.size());
    const auto gap = std::mismatch(reader.got.begin(), reader.got.end(),
                                   old.begin(), old.end());
    CHECK(gap.first == reader.got.end() ||
          std::search(gap.second, old.end(), gap.first, reader.got.end()) !=
              old.end());
    total += static_cast<uint32_t>(reader.got.size());
    (void)uart.read(buf, sizeof(buf));
  }
  CHECK(total > 10000U);
  CHECK(uart.rx_overruns() == 0);
}

// A change of rate from a higher priority than the reader's, at any point of
// its read(). Each rate's bytes have a value of their own, one more than the
// last.
struct Changer {
  DmaUart* uart = nullptr;
  uint32_t baud = 921600;
  uint32_t left = 0;  // bytes to receive at the new rate
  uint8_t value = 0;
} changer;
void changer_isr() {
  changer.baud = changer.baud == 921600U ? 115200U : 921600U;
  CHECK(changer.uart->set_baud(changer.baud));
  changer.value++;
  model::state.uart_in.assign(changer.left, changer.value);
}

void test_uart_read_under_set_baud() {
  Rng rng(11);
  DmaUart& uart = make_uart(11);
  changer = {};
  changer.uart = &uart;
  mucore::irq::attach(TIM7_DAC_IRQn, changer_isr, reader_priority);
  uint8_t buf[600];
  uint8_t last = 0;
  uint32_t total = 0;
  uint32_t received[256]{};
  for (int i = 0; i < 2500; i++) {
    vary_timing(rng);
    model::state.barrier_steps = 1U + rng() % 20U;
    const uint32_t before = changer.left;
    model::run(rng() % 6000U);
    changer.left = 1U + rng() % 500U;
    const uint8_t value = changer.value;
    NVIC_SetPendingIRQ(TIM7_DAC_IRQn);
    CHECK(uart.available() <= before + changer.left);
    const size_t n = uart.read(buf, 1U + rng() % sizeof(buf));
    while (changer.value == value) model::run(1);
    for (size_t k = 0; k < n; k++) {
      // In order, and from the rate before the change or the one after it. The
      // last bytes meant for an earlier rate can still arrive at the next.
      CHECK(static_cast<uint8_t>(buf[k] - value + 1U) <= 2U);
      CHECK(k == 0U || static_cast<uint8_t>(buf[k] - last) <= 2U);
      if (buf[k] != last) received[buf[k]] = 0;
      last = buf[k];
      received[last]++;
    }
    // And no more than there was.
    if (n != 0U && last == value) CHECK(received[last] <= before);
    total += static_cast<uint32_t>(n);
  }
  CHECK(total > 10000U);
  CHECK(uart.rx_overruns() == 0);
}

void test_uart_set_baud() {
  Rng rng(8);
  DmaUart& uart = make_uart(8);
  uint8_t buf[600];
  CHECK(!uart.set_baud(300U));
  CHECK(!uart.set_baud(5000000U));
  for (int i = 0; i < 300; i++) {
    vary_timing(rng);
    // What was queued before the change leaves before it.
    model::state.uart_out.clear();
    const auto out = random_bytes(rng, 1U + rng() % 100U);
    CHECK(uart.write(out.data(), out.size()) == out.size());
    // Bytes from before the change are dropped, and none counts as lost.
    const auto old = random_bytes(rng, rng() % 300U);
    model::state.uart_in.assign(old.begin(), old.end());
    model::run(rng() % 2000U);
    if (rng() % 2U == 0U) (void)uart.read(buf, 1U + rng() % 50U);
    const uint32_t brr = USART1->BRR.raw;
    CHECK(uart.set_baud(i % 2 == 0 ? 115200U : 921600U));
    CHECK(USART1->BRR.raw != brr);
    CHECK(model::state.uart_out == out);
    model::state.uart_in.clear();
    model::run(rng() % 40U);
    (void)uart.read(buf, sizeof(buf));
    const auto in = random_bytes(rng, 1U + rng() % 500U);
    model::state.uart_in.assign(in.begin(), in.end());
    while (!model::state.uart_in.empty()) model::run(1);
    model::run(200);
    CHECK(uart.available() == in.size());
    CHECK(uart.read(buf, sizeof(buf)) == in.size());
    CHECK(std::equal(in.begin(), in.end(), buf));
  }
  CHECK(uart.rx_overruns() == 0);
  // The rate that it has already: nothing is waited for or dropped.
  model::state.uart_in.assign(3, 0x11);
  model::run(200);
  CHECK(uart.write(buf, 100) == 100);
  CHECK(uart.set_baud(921600U));
  CHECK(!uart.tx_idle());
  CHECK(uart.available() == 3);
}

void test_uart_errors() {
  DmaUart& uart = make_uart(9);
  uint8_t buf[600];
  // Bytes faster than the DMA takes them are overruns, and reception goes on.
  model::state.uart_byte_steps = 2;
  model::state.dma_latency = 12;
  model::state.uart_in.assign(200, 0x33);
  model::run(3000);
  CHECK(uart.rx_overruns() > 0);
  const size_t n = uart.read(buf, sizeof(buf));
  CHECK(n > 0 && n < 200);
  model::state.uart_byte_steps = 20;
  model::state.dma_latency = 1;
  const uint32_t before = uart.rx_overruns();
  model::state.uart_in.assign(200, 0x44);
  model::run(5000);
  CHECK(uart.read(buf, sizeof(buf)) == 200);
  CHECK(uart.rx_overruns() == before);
}

// Every pin's edge interrupt is on the line that serves it.
int edges;
void test_exti_lines() {
  constexpr int lines[16] = {
      EXTI0_IRQn,     EXTI1_IRQn,     EXTI2_IRQn,     EXTI3_IRQn,
      EXTI4_IRQn,     EXTI9_5_IRQn,   EXTI9_5_IRQn,   EXTI9_5_IRQn,
      EXTI9_5_IRQn,   EXTI9_5_IRQn,   EXTI15_10_IRQn, EXTI15_10_IRQn,
      EXTI15_10_IRQn, EXTI15_10_IRQn, EXTI15_10_IRQn, EXTI15_10_IRQn,
  };
  for (uint8_t pin = 0; pin < 16; pin++) {
    model::reset(pin);
    edges = 0;
    gpio::attach_exti({GPIOA, pin, 0}, gpio::Edge::rising, [] { edges++; }, 1);
    CHECK((EXTI->IMR1.raw & (1U << pin)) != 0U);
    EXTI->PR1.raw = 1U << pin;
    CHECK(model::handler(lines[pin]) != nullptr);
    if (model::handler(lines[pin])) model::handler(lines[pin])();
    CHECK(edges == 1);
  }
}

void test_ring_position() {
  CHECK(ring_position(0, 512, false, 512) == 0);
  CHECK(ring_position(0, 1, false, 512) == 511);
  CHECK(ring_position(0, 512, true, 512) == 512);  // turned, not yet counted
  CHECK(ring_position(1, 512, false, 512) == 512);
  CHECK(ring_position(0, 1, true, 512) == 511);  // turned after CNDTR was read
  CHECK(ring_position(0x7FFFFFU, 1, false, 512) == 0xFFFFFFFFU);
  CHECK(ring_position(0x800000U, 512, false, 512) == 0U);
}

}  // namespace

int main() {
  test_spi_transfers();
  test_spi_waits_for_transfer();
  test_spi_chained();
  test_spi_failures();
  test_uart_tx();
  test_uart_rx();
  test_uart_rx_overrun();
  test_uart_set_baud();
  test_uart_set_baud_under_reader();
  test_uart_read_under_set_baud();
  test_uart_errors();
  test_ring_position();
  test_exti_lines();
  return test::result();
}

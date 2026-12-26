// Host ASan+UBSan tests of the ESP32-C3 Wi-Fi MAC driver. wifi_mac.cpp is
// compiled as is, with tests/esp32c3_model ahead of src/ on the include path,
// and runs against the register and DMA model below. The model covers what the
// driver relies on; where the silicon's behaviour is not known, the test says
// which behaviour it assumes.
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <new>

#include "check.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/phy.hpp"
#include "mucore/chip/esp32c3/wifi_mac.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/hal/platform.hpp"

using mucore::esp32c3::WifiMac;
using mucore::hal::WifiRxMeta;
using mucore::hal::WifiTxRate;

namespace {

constexpr uint32_t kRxCtrl = 0x60033084U;
constexpr uint32_t kRxBase = 0x60033088U;
constexpr uint32_t kRxNext = 0x6003308CU;
constexpr uint32_t kRxLast = 0x60033090U;
constexpr uint32_t kDmaAddrHigh = 0x60033C64U;
constexpr uint32_t kIntStatus = 0x60033C3CU;
constexpr uint32_t kIntClear = 0x60033C40U;
constexpr uint32_t kTxErrorClear = 0x60033CA4U;
constexpr uint32_t kTxErrorStatus = 0x60033CA8U;
constexpr uint32_t kTxDoneClear = 0x60033CACU;
constexpr uint32_t kTxDoneStatus = 0x60033CB0U;
constexpr uint32_t kTxSlotCfg = 0x60033D04U;  // slot 4
constexpr uint32_t kTxPlcp0 = 0x60033D08U;    // slot 4
constexpr uint32_t kTxPmd = 0x60034320U;      // slot 4

constexpr uint32_t kRxIrq = 0x00004000U;
constexpr uint32_t kTxDoneIrq = 0x00000080U;
constexpr uint32_t kTxTimeoutIrq = 0x00080000U;

constexpr uint32_t kDescEof = 1U << 30;
constexpr uint32_t kDescOwner = 1U << 31;
constexpr size_t kRxHeaderBytes = 48U;

struct Desc {
  uint32_t flags;
  uint32_t buf;
  uint32_t next;
};

// The driver under test lives at a 1 MiB boundary, so that rebuilding its
// addresses from the registers' 20-bit fields is exact on a 64-bit host too.
constexpr size_t kMiB = 1U << 20;
alignas(16) uint8_t g_arena[2U * kMiB];

uint8_t* arena() {
  const uintptr_t base = reinterpret_cast<uintptr_t>(g_arena);
  return g_arena + ((kMiB - (base & (kMiB - 1U))) & (kMiB - 1U));
}

template <typename T>
T* from_bus(uint32_t addr) {
  return reinterpret_cast<T*>(arena() + (addr & (kMiB - 1U)));
}

struct Model {
  uint32_t regs[0x3000 / 4]{};  // 0x60033000 .. 0x60035FFF
  mucore::irq::Handler isr = nullptr;
  bool irq_enabled = false;

  // RX DMA: the descriptor that takes the next frame, or 0 once the chain has
  // run out. It then stays idle until RX_DESCR_BASE is rewritten.
  uint32_t rx_cur = 0U;
  uint32_t rx_last = 0U;
  bool rx_base_written = false;

  // TX slot 4.
  bool tx_active = false;
  uint32_t tx_starts = 0U;
  uint32_t tx_acked = 0U;
  uint64_t tx_auto_done_us = 0U;  // if set, ACK every frame this long after
  uint64_t tx_start_us = 0U;      // it starts, as seen by an interrupt poll
  size_t tx_len = 0U;
  uint8_t tx_frame[2048]{};
};

Model g_hw;

uint32_t& reg(uint32_t addr) {
  static uint32_t other = 0U;  // clock, reset and coexistence registers
  if (addr < 0x60033000U || addr >= 0x60036000U) return other;
  return g_hw.regs[(addr - 0x60033000U) / 4U];
}

void raise_irq(uint32_t cause) {
  reg(kIntStatus) |= cause;
  if (g_hw.irq_enabled && g_hw.isr != nullptr) g_hw.isr();
}

// Receive one MPDU of `len` bytes, each `fill`. `chain` selects how the DMA
// treats a frame larger than one buffer: spread over several descriptors with
// EOF on the last, or cut off at the first with EOF there. `rx_state` other
// than 0 is a reception error.
bool rx_frame(size_t len, uint8_t fill, bool chain = true, bool irq = true,
              uint8_t rx_state = 0U) {
  const size_t padded = kRxHeaderBytes + ((len + 3U) & ~size_t{3});
  size_t left = padded;
  bool first = true;
  while (left > 0U) {
    if (g_hw.rx_cur == 0U || (reg(kRxCtrl) & (1U << 31)) == 0U) return false;
    Desc* d = from_bus<Desc>(g_hw.rx_cur);
    CHECK((d->flags & kDescOwner) != 0U);
    uint8_t* buf = from_bus<uint8_t>(d->buf);
    const size_t cap = d->flags & 0xFFFU;
    const size_t n = left < cap ? left : cap;
    left -= n;
    const bool end = left == 0U || !chain;
    std::memset(buf, fill, n);
    if (first) {
      const uint32_t sig_len = static_cast<uint32_t>(len + 4U) |
                               (static_cast<uint32_t>(rx_state) << 24);
      std::memset(buf, 0, kRxHeaderBytes);
      std::memcpy(buf + 44U, &sig_len, sizeof(sig_len));
      first = false;
    }
    d->flags = static_cast<uint32_t>(cap | (n << 12)) | kDescOwner |
               (end ? kDescEof : 0U);
    g_hw.rx_last = g_hw.rx_cur;
    g_hw.rx_cur = d->next;
    if (end) break;
  }
  if (irq) raise_irq(kRxIrq);
  return true;
}

// Finish the frame on air: acknowledged, or not.
void tx_finish(bool acked) {
  CHECK(g_hw.tx_active);
  g_hw.tx_active = false;
  if (acked) {
    g_hw.tx_acked++;
    reg(kTxDoneStatus) |= 1U;
    reg(kTxPmd) = 0U;
    raise_irq(kTxDoneIrq);
  } else {
    reg(kTxErrorStatus) |= 1U;
    raise_irq(kTxTimeoutIrq);
  }
}

WifiMac& fresh_mac() {
  g_hw = Model{};
  mucore::host::set_time_us(1000000ULL);
  auto* mac = new (arena()) WifiMac();
  const uint8_t addr[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
  CHECK(mac->open(addr));
  return *mac;
}

size_t receive(WifiMac& mac, uint8_t* first_byte = nullptr) {
  uint8_t buf[WifiMac::max_mpdu_bytes]{};
  WifiRxMeta meta{};
  const size_t n = mac.receive(buf, sizeof(buf), meta);
  if (first_byte != nullptr) *first_byte = buf[0];
  return n;
}

bool send(WifiMac& mac, uint8_t tag, bool wait_for_ack = true) {
  uint8_t frame[40]{};
  frame[0] = 0x08U;  // Data; A1 unicast
  frame[39] = tag;
  return mac.transmit(frame, sizeof(frame), WifiTxRate::g_24m, wait_for_ack);
}

void test_rx_recycles_descriptors() {
  WifiMac& mac = fresh_mac();
  for (unsigned i = 0; i < 40U; i++) {
    CHECK(rx_frame(100U + i, static_cast<uint8_t>(i)));
    uint8_t tag = 0U;
    CHECK(receive(mac, &tag) == 100U + i);
    CHECK(tag == static_cast<uint8_t>(i));
  }
  CHECK(receive(mac) == 0U);

  // An interrupt held off for a whole ring's worth of frames loses none of
  // those that fit, and reception carries on afterwards.
  g_hw.irq_enabled = false;
  unsigned taken = 0U;
  while (rx_frame(60U, 0x11U)) taken++;
  CHECK(taken == WifiMac::kRxDmaCount);
  g_hw.irq_enabled = true;
  raise_irq(kRxIrq);
  unsigned got = 0U;
  while (receive(mac) == 60U) got++;
  CHECK(got + mac.rx_dropped() == taken);
  for (unsigned i = 0; i < 20U; i++) {
    CHECK(rx_frame(70U, 0x22U));
    CHECK(receive(mac) == 70U);
  }

  // Noise is neither delivered nor counted as a frame that was lost.
  const uint32_t dropped = mac.rx_dropped();
  for (unsigned i = 0; i < 20U; i++) {
    CHECK(rx_frame(80U, 0x33U, true, true, 0x41U));
  }
  CHECK(receive(mac) == 0U);
  CHECK(mac.rx_dropped() == dropped);
  CHECK(rx_frame(90U, 0x44U));
  CHECK(receive(mac) == 90U);
  mac.close();
}

// Frames wait for receive() in the DMA buffers they arrived in. However far
// receive() falls behind, those frames stay intact and in order, the hardware
// keeps enough buffers to go on, and it is the newest frames that are lost.
void test_rx_backlog() {
  constexpr unsigned kBacklog = WifiMac::kRxDmaCount - WifiMac::kRxDmaReserve;
  WifiMac& mac = fresh_mac();
  uint32_t dropped = 0U;
  uint8_t next = 0U;
  for (unsigned round = 0U; round < 30U; round++) {
    const uint8_t first = next;
    const unsigned burst = 1U + round % 20U;
    for (unsigned i = 0U; i < burst; i++) {
      CHECK(rx_frame(200U + i, next));
      next++;
    }
    const unsigned kept = burst < kBacklog ? burst : kBacklog;
    dropped += burst - kept;
    CHECK(mac.rx_dropped() == dropped);
    if (round % 3U == 0U) {
      // A quiet spell restarts the DMA, which must leave the backlog alone.
      mucore::host::advance_us(2100000ULL);
      mac.poll();
      for (unsigned i = 0U; i < WifiMac::kRxDmaReserve; i++) {
        CHECK(rx_frame(1500U, 0xEEU));
        if (kept + i >= kBacklog) dropped++;
      }
    }
    for (unsigned i = 0U; i < kept; i++) {
      uint8_t tag = 0U;
      CHECK(receive(mac, &tag) == 200U + i);
      CHECK(tag == static_cast<uint8_t>(first + i));
    }
    while (receive(mac) == 1500U) {
    }
    CHECK(mac.rx_dropped() == dropped);
  }

  // Reopening takes back the buffers of frames that nobody collected.
  for (unsigned i = 0U; i < kBacklog; i++) CHECK(rx_frame(80U, 0x33U));
  mac.close();
  CHECK(receive(mac) == 0U);
  const uint8_t addr[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
  CHECK(mac.open(addr));
  CHECK(receive(mac) == 0U);
  for (unsigned i = 0U; i < kBacklog; i++) CHECK(rx_frame(90U, 0x44U));
  for (unsigned i = 0U; i < kBacklog; i++) CHECK(receive(mac) == 90U);
  CHECK(mac.rx_dropped() == 0U);
  mac.close();
}

void test_tx_in_order() {
  WifiMac& mac = fresh_mac();
  for (uint8_t tag = 1U; tag <= 5U; tag++) CHECK(send(mac, tag));
  for (uint8_t tag = 1U; tag <= 5U; tag++) {
    CHECK(g_hw.tx_active);
    CHECK(g_hw.tx_len == 40U && g_hw.tx_frame[39] == tag);
    tx_finish(true);
  }
  CHECK(!g_hw.tx_active);
  CHECK(mac.tx_done_count() == 5U);
  CHECK(mac.tx_fail_count() == 0U);
  mac.close();
}

// Unicast frames that are not acknowledged are sent again, marked as retries,
// up to a limit; the frames behind them wait their turn.
void test_tx_retries_until_acked() {
  WifiMac& mac = fresh_mac();
  CHECK(send(mac, 1U));
  CHECK(send(mac, 2U));
  uint32_t backoff_seen = 0U;
  for (int i = 0; i < 3; i++) {
    CHECK(g_hw.tx_frame[39] == 1U);
    CHECK((g_hw.tx_frame[1] & 0x08U) == (i == 0 ? 0x00U : 0x08U));
    const uint32_t backoff = (reg(kTxSlotCfg) >> 12) & 0x3FFU;
    if (i == 0) CHECK(backoff == 7U);
    if (i > 0) CHECK(backoff < (16U << (i - 1)));
    backoff_seen |= backoff;
    tx_finish(false);
  }
  CHECK(backoff_seen != 0U);
  CHECK(mac.tx_fail_count() == 0U);
  CHECK(g_hw.tx_frame[39] == 1U);
  tx_finish(true);
  CHECK(mac.tx_done_count() == 1U);

  // The next frame starts afresh. Nobody acknowledges it: given up on after
  // kTxMaxAttempts, and counted once.
  const uint32_t before = g_hw.tx_starts;
  CHECK(g_hw.tx_frame[39] == 2U && (g_hw.tx_frame[1] & 0x08U) == 0U);
  unsigned attempts = 0U;
  while (g_hw.tx_active && attempts < 20U) {
    tx_finish(false);
    attempts++;
  }
  CHECK(attempts == WifiMac::kTxMaxAttempts);
  CHECK(g_hw.tx_starts == before + WifiMac::kTxMaxAttempts - 1U);
  CHECK(mac.tx_fail_count() == 1U);

  // Frames that expect no ACK are not repeated.
  CHECK(send(mac, 3U, false));
  tx_finish(false);
  CHECK(!g_hw.tx_active);
  CHECK(mac.tx_fail_count() == 2U);
  mac.close();
}

// The hardware never reports on a frame: a missed interrupt, or a channel
// change that stopped the MAC in the middle of it.
void test_tx_stall_recovers() {
  WifiMac& mac = fresh_mac();
  unsigned queued = 0U;
  while (queued < 20U && send(mac, static_cast<uint8_t>(queued))) queued++;
  CHECK(queued < 20U);
  g_hw.tx_active = false;  // lost
  mucore::host::advance_us(90000ULL);
  mac.poll();
  CHECK(!send(mac, 0xFFU));
  mucore::host::advance_us(10000ULL);
  mac.poll();
  CHECK(mac.tx_fail_count() == 1U);
  for (unsigned tag = 1U; tag < queued; tag++) {
    CHECK(g_hw.tx_active && g_hw.tx_frame[39] == tag);
    mucore::host::advance_us(90000ULL);  // slow, but reported on
    mac.poll();
    tx_finish(true);
  }
  CHECK(mac.tx_done_count() == queued - 1U);
  CHECK(!g_hw.tx_active);

  // Idle for longer than the timeout is not a stall.
  mucore::host::advance_us(500000ULL);
  mac.poll();
  CHECK(mac.tx_fail_count() == 1U);

  // Nor does a report that comes with nothing in the slot upset the queue.
  for (const bool acked : {false, true}) {
    g_hw.tx_active = true;
    tx_finish(acked);
  }
  CHECK(!g_hw.tx_active);
  for (uint8_t tag = 0x50U; tag < 0x55U; tag++) CHECK(send(mac, tag));
  for (uint8_t tag = 0x50U; tag < 0x55U; tag++) {
    CHECK(g_hw.tx_active && g_hw.tx_frame[39] == tag);
    tx_finish(true);
  }
  CHECK(!g_hw.tx_active);
  mac.close();
}

// close() lets the frames queued before it reach the air. WifiSta::shutdown()
// relies on this to tell the AP that we are leaving.
void test_close_sends_queued_frames() {
  for (const bool irq_masked : {false, true}) {
    WifiMac& mac = fresh_mac();
    g_hw.tx_auto_done_us = 400U;
    CHECK(send(mac, 1U));
    CHECK(send(mac, 2U));
    if (irq_masked) g_hw.irq_enabled = false;
    mac.close();
    CHECK(g_hw.tx_acked == 2U);
    CHECK(g_hw.tx_frame[39] == 2U);
  }

  // With a dead channel it gives up after 20 ms.
  WifiMac& mac = fresh_mac();
  CHECK(send(mac, 1U));
  const uint64_t start = mucore::platform::time_us();
  mac.close();
  CHECK(!mac.is_open());
  CHECK(mucore::platform::time_us() - start < 21000U);
}

// A frame larger than one DMA buffer, which anyone on the channel can send. If
// the DMA spreads it over descriptors, its first one never gets EOF; if the DMA
// cuts it off instead, what is left is not a frame either.
void test_oversized_rx_frame_is_dropped() {
  for (const bool chain : {true, false}) {
    WifiMac& mac = fresh_mac();
    const size_t sizes[] = {1600U, 1700U, 3200U, 7000U};
    uint32_t dropped = 0U;
    for (const size_t size : sizes) {
      CHECK(rx_frame(100U, 0x01U));
      CHECK(rx_frame(size, 0xEEU, chain));
      CHECK(rx_frame(101U, 0x02U));
      uint8_t tag = 0U;
      CHECK(receive(mac, &tag) == 100U && tag == 0x01U);
      CHECK(receive(mac, &tag) == 101U && tag == 0x02U);
      CHECK(receive(mac) == 0U);
      dropped++;
      CHECK(mac.rx_dropped() == dropped);
    }
    mac.close();
  }
}

// A frame that uses up the whole chain before it ends leaves no EOF anywhere.
// poll() notices that nothing arrives any more and rebuilds the chain.
void test_rx_stall_recovers() {
  WifiMac& mac = fresh_mac();
  CHECK(!rx_frame(WifiMac::kRxDmaCount * WifiMac::kRxDmaBufBytes, 0xEEU));
  raise_irq(kRxIrq);
  CHECK(!rx_frame(100U, 0x01U));
  mucore::host::advance_us(1900000ULL);
  mac.poll();
  CHECK(!rx_frame(100U, 0x01U));
  mucore::host::advance_us(200000ULL);
  mac.poll();
  for (unsigned i = 0; i < 20U; i++) {
    CHECK(rx_frame(100U + i, 0x02U));
    CHECK(receive(mac) == 100U + i);
  }

  // Frames whose interrupt was lost are delivered, not thrown away.
  CHECK(rx_frame(200U, 0x03U, true, false));
  mucore::host::advance_us(2100000ULL);
  mac.poll();
  CHECK(receive(mac) == 200U);

  // On a quiet channel the restarts are harmless.
  for (int i = 0; i < 5; i++) {
    mucore::host::advance_us(2100000ULL);
    mac.poll();
  }
  CHECK(rx_frame(300U, 0x04U));
  CHECK(receive(mac) == 300U);
  mac.close();
}

}  // namespace

namespace mucore::mmio {

uint32_t read(uint32_t addr) {
  switch (addr) {
    case kIntStatus:
      if (g_hw.tx_active && g_hw.tx_auto_done_us != 0U &&
          mucore::platform::time_us() - g_hw.tx_start_us >=
              g_hw.tx_auto_done_us) {
        const bool enabled = g_hw.irq_enabled;
        g_hw.irq_enabled = false;  // already looking
        tx_finish(true);
        g_hw.irq_enabled = enabled;
      }
      return reg(addr);
    case kRxNext:
      return g_hw.rx_cur;
    case kRxLast:
      return g_hw.rx_last & 0x000FFFFFU;
    case kDmaAddrHigh:
      return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arena())) &
             0xFFF00000U;
    default:
      return reg(addr);
  }
}

void write(uint32_t addr, uint32_t val) {
  switch (addr) {
    case kIntClear:
      reg(kIntStatus) &= ~val;
      return;
    case kTxDoneClear:
      reg(kTxDoneStatus) &= ~val;
      return;
    case kTxErrorClear:
      reg(kTxErrorStatus) &= ~val;
      return;
    case kRxBase:
      g_hw.rx_base_written = true;
      break;
    case kRxCtrl:
      if ((val & 1U) != 0U && g_hw.rx_base_written) {
        g_hw.rx_cur = reg(kRxBase);
        g_hw.rx_base_written = false;
      }
      val &= ~1U;  // the reload bit clears itself
      break;
    case kTxPlcp0:
      g_hw.tx_active = (val >> 30) == 3U;  // valid | enabled
      if (g_hw.tx_active) {
        const Desc* d = from_bus<const Desc>(val);
        g_hw.tx_len = ((d->flags >> 12) & 0xFFFU) - 4U;
        std::memcpy(g_hw.tx_frame, from_bus<const uint8_t>(d->buf),
                    g_hw.tx_len);
        g_hw.tx_starts++;
        g_hw.tx_start_us = mucore::platform::time_us();
      }
      break;
    default:
      break;
  }
  reg(addr) = val;
}

}  // namespace mucore::mmio

namespace mucore::irq {

void attach(int, Handler handler, uint8_t) {
  g_hw.isr = handler;
  g_hw.irq_enabled = true;
}
void disable(int) { g_hw.irq_enabled = false; }

}  // namespace mucore::irq

namespace mucore::esp32c3::phy {

bool init(hal::FlashStorage*, int8_t) { return true; }
void deinit() {}
bool set_channel(uint8_t, uint8_t) { return true; }
void track_pll() {}
void tx_pwctrl_step() {}
void disable_agc() {}
void enable_agc() {}
void disable_low_rate() {}

}  // namespace mucore::esp32c3::phy

int main() {
  test_rx_recycles_descriptors();
  test_rx_backlog();
  test_tx_in_order();
  test_tx_retries_until_acked();
  test_tx_stall_recovers();
  test_close_sends_queued_frames();
  test_oversized_rx_frame_is_dropped();
  test_rx_stall_recovers();
  return test::result();
}

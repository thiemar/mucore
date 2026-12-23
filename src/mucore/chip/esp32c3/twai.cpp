// ESP32-C3 TWAI (SJA1000 PeliCAN classic CAN 2.0B) interrupt-driven driver.
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/hal/platform.hpp"
#include "soc/gpio_sig_map.h"
#include "soc/interrupts.h"
#include "soc/reg_base.h"
#include "soc/system_reg.h"

namespace mucore::esp32c3 {

namespace {

// Register map (ESP32-C3 TRM, TWAI; the names are the SJA1000's).
constexpr uint32_t reg_mode = DR_REG_TWAI_BASE + 0x00U;
constexpr uint32_t reg_command = DR_REG_TWAI_BASE + 0x04U;
constexpr uint32_t reg_status = DR_REG_TWAI_BASE + 0x08U;
constexpr uint32_t reg_interrupt = DR_REG_TWAI_BASE + 0x0CU;
constexpr uint32_t reg_interrupt_enable = DR_REG_TWAI_BASE + 0x10U;
constexpr uint32_t reg_bus_timing_0 = DR_REG_TWAI_BASE + 0x18U;
constexpr uint32_t reg_bus_timing_1 = DR_REG_TWAI_BASE + 0x1CU;
constexpr uint32_t reg_arbitration_lost = DR_REG_TWAI_BASE + 0x2CU;
constexpr uint32_t reg_error_code = DR_REG_TWAI_BASE + 0x30U;
constexpr uint32_t reg_warning_limit = DR_REG_TWAI_BASE + 0x34U;
constexpr uint32_t reg_rx_errors = DR_REG_TWAI_BASE + 0x38U;
constexpr uint32_t reg_tx_errors = DR_REG_TWAI_BASE + 0x3CU;
constexpr uint32_t reg_buffer = DR_REG_TWAI_BASE + 0x40U;
constexpr uint32_t reg_clock_divider = DR_REG_TWAI_BASE + 0x7CU;

constexpr uint32_t mode_rm = 1U << 0;   // reset mode
constexpr uint32_t mode_lom = 1U << 1;  // listen only
constexpr uint32_t mode_stm = 1U << 2;  // self test
constexpr uint32_t mode_afm = 1U << 3;  // single acceptance filter

constexpr uint32_t command_tr = 1U << 0;   // transmission request
constexpr uint32_t command_at = 1U << 1;   // abort transmission
constexpr uint32_t command_rrb = 1U << 2;  // release receive buffer
constexpr uint32_t command_cdo = 1U << 3;  // clear data overrun
constexpr uint32_t command_srr = 1U << 4;  // self reception request

constexpr uint32_t status_rbs = 1U << 0;  // a received frame is waiting
constexpr uint32_t status_tbs = 1U << 2;  // the transmit buffer is free
constexpr uint32_t status_tcs = 1U << 3;  // the last transmission succeeded
constexpr uint32_t status_es = 1U << 6;   // an error counter is at the limit
constexpr uint32_t status_bs = 1U << 7;   // bus-off
constexpr uint32_t status_ms = 1U << 8;   // the waiting frame was overrun

constexpr uint32_t irq_ri = 1U << 0;   // receive
constexpr uint32_t irq_ti = 1U << 1;   // transmit buffer released
constexpr uint32_t irq_ei = 1U << 2;   // error warning or bus-off change
constexpr uint32_t irq_doi = 1U << 3;  // data overrun
constexpr uint32_t irq_epi = 1U << 5;  // error passive change
constexpr uint32_t irq_ali = 1U << 6;  // arbitration lost
constexpr uint32_t irq_bei = 1U << 7;  // bus error

TwaiCan* g_twai = nullptr;

bool error_passive() {
  return mmio::read(reg_rx_errors) >= 128U || mmio::read(reg_tx_errors) >= 128U;
}

void twai_isr() {
  if (g_twai != nullptr) g_twai->on_irq();
}

}  // namespace

TwaiCan::TwaiCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high,
                 uint8_t irq_priority)
    : rx_pin_(rx),
      tx_pin_(tx),
      silent_pin_(silent_pin),
      silent_active_high_(silent_active_high),
      irq_priority_(irq_priority) {}

void TwaiCan::apply_hw_filter() {
  const twai_codec::RawFilter rf =
      twai_codec::encode_covering_filter(filters_, filter_count_);
  for (uint32_t i = 0; i < 4U; i++) {
    mmio::write(reg_buffer + 4U * i, rf.acr[i]);
    mmio::write(reg_buffer + 16U + 4U * i, rf.amr[i]);
  }
}

// Forget the frame in the transmit buffer. Reset mode and bus-off drop it
// without an interrupt.
void TwaiCan::forget_tx() {
  tx_in_flight_.store(false, std::memory_order_release);
  tx_track_ts_.store(false, std::memory_order_relaxed);
}

void TwaiCan::recover_bus_off() {
  if (open_ && (mmio::read(reg_status) & status_bs) != 0U &&
      (mmio::read(reg_mode) & mode_rm) != 0U) {
    // Clearing RM while BS == 1 initiates standard 128 x 11 recessive-bit
    // bus-off recovery on SJA1000/TWAI.
    forget_tx();
    mmio::clear_bits(reg_mode, mode_rm);
  }
}

// A bus error interrupt comes only once: the next one needs the error code
// register to be read first (SJA1000 data sheet, error code capture). on_irq()
// leaves that to the functions that report the error, so a wrong bit rate
// causes one interrupt per poll and not one per error frame.
void TwaiCan::rearm_bus_error() { (void)mmio::read(reg_error_code); }

bool TwaiCan::set_mode_and_wait(uint32_t mode) {
  mmio::write(reg_mode, mode);
  uint32_t wait = 100000U;
  while (((mmio::read(reg_mode) ^ mode) & mode_rm) != 0U) {
    if (--wait == 0U) return false;
  }
  return true;
}

bool TwaiCan::open(uint32_t bitrate, hal::CanMode mode) {
  close();
  g_twai = this;
  listen_only_ = (mode == hal::CanMode::listen_only);
  loopback_ = (mode == hal::CanMode::loopback);
  rx_ring_.clear();
  tx_ring_.clear();
  tx_in_flight_.store(false, std::memory_order_relaxed);
  tx_track_ts_.store(false, std::memory_order_relaxed);
  tx_ts_.clear();
  sticky_status_.store(0U, std::memory_order_relaxed);
  bus_error_latched_.store(false, std::memory_order_relaxed);

  can::BitTiming t{};
  if (!twai_codec::compute_timing(clock::apb_hz(), bitrate, t)) {
    return false;
  }
  bitrate_ = bitrate;

  // Configure transceiver silent pin (e.g. TJA1051 pin 8: HIGH = silent,
  // LOW = normal) before driving CAN TX.
  if (silent_pin_.valid()) {
    const bool silent_level =
        listen_only_ ? silent_active_high_ : !silent_active_high_;
    gpio::output(silent_pin_, silent_level);
  }
  if (tx_pin_.valid()) {
    gpio::route_output(tx_pin_, TWAI_TX_IDX, false, gpio::Pull::none,
                       gpio::Drive::ma20);
  }
  if (loopback_ && tx_pin_.valid()) {
    // Route TWAI_RX back from the TX pad inside the GPIO matrix so self-test
    // loopback works identically with or without an external CAN transceiver.
    if (rx_pin_.valid()) gpio::input(rx_pin_, gpio::Pull::up);
    gpio::route_input_shared(tx_pin_, TWAI_RX_IDX);
  } else if (rx_pin_.valid()) {
    gpio::route_input(rx_pin_, TWAI_RX_IDX, gpio::Pull::up);
  }

  // Enable and reset TWAI peripheral clock.
  mmio::set_bits(SYSTEM_PERIP_CLK_EN0_REG, SYSTEM_TWAI_CLK_EN);
  mmio::set_bits(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_TWAI_RST);
  mmio::clear_bits(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_TWAI_RST);

  // Enter reset mode so timing and acceptance filter registers are writable.
  if (!set_mode_and_wait(mode_rm)) return false;

  mmio::write(reg_clock_divider, 1U << 8);  // disable CLKOUT
  mmio::write(reg_bus_timing_0, twai_codec::encode_btr0(t));
  mmio::write(reg_bus_timing_1, twai_codec::encode_btr1(t));
  mmio::write(reg_warning_limit, 96U);
  mmio::write(reg_rx_errors, 0U);
  mmio::write(reg_tx_errors, 0U);

  // Single 32-bit acceptance filter mode (AFM = 1).
  const uint32_t run_mode =
      mode_afm | (listen_only_ ? mode_lom : 0U) | (loopback_ ? mode_stm : 0U);
  mmio::write(reg_mode, run_mode | mode_rm);
  apply_hw_filter();

  // Clear any pending interrupts by reading IR, then enable them.
  (void)mmio::read(reg_interrupt);
  rearm_bus_error();
  mmio::write(reg_interrupt_enable,
              irq_ri | irq_ti | irq_ei | irq_doi | irq_epi | irq_ali | irq_bei);

  // Leave reset mode.
  if (!set_mode_and_wait(run_mode)) return false;

  irq::attach(ETS_TWAI_INTR_SOURCE, twai_isr, irq_priority_);
  open_ = true;
  return true;
}

void TwaiCan::close() {
  if (!open_) return;
  irq::disable(ETS_TWAI_INTR_SOURCE);
  mmio::write(reg_interrupt_enable, 0U);
  mmio::set_bits(reg_mode, mode_rm);
  if (silent_pin_.valid()) {
    gpio::write(silent_pin_, silent_active_high_);
  }
  open_ = false;
}

bool TwaiCan::set_filters(const hal::CanFilter* filters, size_t count) {
  if (count > max_filters) return false;
  if (filters == nullptr) count = 0U;

  irq::with_ceiling(irq_priority_, [&]() {
    filter_count_ = count;
    for (size_t i = 0; i < count; i++) {
      filters_[i] = filters[i];
    }
    if (open_) {
      mmio::set_bits(reg_mode, mode_rm);
      apply_hw_filter();
      mmio::clear_bits(reg_mode, mode_rm);
      forget_tx();
      kick_tx();
    }
  });
  return true;
}

bool TwaiCan::load_tx_buffer(const TxItem& item) {
  if ((mmio::read(reg_status) & status_tbs) == 0U) return false;
  const twai_codec::RawFrame rf = twai_codec::encode_frame(item.frame);
  for (uint32_t i = 0; i < rf.count; i++) {
    mmio::write(reg_buffer + 4U * i, rf.bytes[i]);
  }
  tx_track_ts_.store(item.track_ts, std::memory_order_relaxed);
  tx_in_flight_.store(true, std::memory_order_release);
  // In loopback (Self Test Mode), SRR transmits without requiring external ACK.
  mmio::write(reg_command, loopback_ ? command_srr : command_tr);
  return true;
}

void TwaiCan::kick_tx() {
  if (tx_in_flight_.load(std::memory_order_acquire) ||
      (mmio::read(reg_status) & status_tbs) == 0U) {
    return;
  }
  TxItem next{};
  if (tx_ring_.pop(next)) (void)load_tx_buffer(next);
}

bool TwaiCan::send(const hal::CanFrame& frame, bool track_ts) {
  if (!open_ || listen_only_) return false;
  bool ok = false;
  irq::with_ceiling(irq_priority_, [&]() {
    recover_bus_off();
    const TxItem item{frame, track_ts};
    const bool idle =
        !tx_in_flight_.load(std::memory_order_acquire) && tx_ring_.empty();
    ok = (idle && load_tx_buffer(item)) || tx_ring_.push(item);
    kick_tx();
    if (!ok) {
      sticky_status_.fetch_or(hal::can_status::tx_full,
                              std::memory_order_relaxed);
    }
  });
  return ok;
}

void TwaiCan::abort_tx() {
  if (!open_) return;
  irq::with_ceiling(irq_priority_, [&]() {
    tx_ring_.clear();
    // The transmit interrupt follows, whether the frame was cancelled or was
    // already on the bus and completes.
    if (tx_in_flight_.load(std::memory_order_acquire)) {
      mmio::write(reg_command, command_at);
    }
  });
}

bool TwaiCan::receive(hal::CanFrame& out) { return rx_ring_.pop(out); }

uint8_t TwaiCan::status(bool clear) {
  if (!open_) return 0U;
  irq::with_ceiling(irq_priority_, [&]() { recover_bus_off(); });
  uint8_t s = clear ? sticky_status_.exchange(0U, std::memory_order_relaxed)
                    : sticky_status_.load(std::memory_order_relaxed);
  if (clear && (s & hal::can_status::bus_error) != 0U) rearm_bus_error();
  const uint32_t sr = mmio::read(reg_status);
  if ((sr & status_es) != 0U) s |= hal::can_status::error_warning;
  if (error_passive()) s |= hal::can_status::error_passive;
  if ((sr & status_bs) != 0U) s |= hal::can_status::bus_error;
  if (tx_ring_.free() == 0U) s |= hal::can_status::tx_full;
  return s;
}

bool TwaiCan::tx_idle() const {
  if (!open_) return true;
  return !tx_in_flight_.load(std::memory_order_acquire) && tx_ring_.empty() &&
         (mmio::read(reg_status) & status_tbs) != 0U;
}

bool TwaiCan::take_tx_timestamp(uint64_t& ts_us) { return tx_ts_.take(ts_us); }

// Error counters stand still in listen-only mode, so this must not depend on
// them: autobaud detection listens passively.
bool TwaiCan::take_bus_error() {
  if (!open_) return false;
  if (!bus_error_latched_.exchange(false, std::memory_order_relaxed)) {
    return false;
  }
  rearm_bus_error();
  return true;
}

bool TwaiCan::error_warning() const {
  if (!open_) return false;
  return (mmio::read(reg_status) & (status_es | status_bs)) != 0U;
}

void TwaiCan::on_rx() {
  uint32_t lost = 0U;
  bool wake = false;
  for (;;) {
    const uint32_t sr = mmio::read(reg_status);
    if ((sr & status_rbs) == 0U) break;
    if ((sr & status_ms) != 0U) {
      // The FIFO ran out of room for this frame. It still takes a place in the
      // queue, but what the buffer shows is not a frame.
      mmio::write(reg_command, command_rrb);
      lost++;
      continue;
    }
    const uint64_t now = platform::time_us();
    uint8_t raw[13]{};
    for (uint32_t i = 0; i < 13U; i++) {
      raw[i] = static_cast<uint8_t>(mmio::read(reg_buffer + 4U * i));
    }
    mmio::write(reg_command, command_rrb);
    const hal::CanFrame f = twai_codec::decode_frame(raw, now);
    if (!twai_codec::matches_filters(f, filters_, filter_count_)) continue;
    if (rx_ring_.push(f)) {
      wake = true;
    } else {
      rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
      sticky_status_.fetch_or(hal::can_status::rx_overflow,
                              std::memory_order_relaxed);
    }
  }
  if (lost != 0U) {
    rx_dropped_.fetch_add(lost, std::memory_order_relaxed);
    sticky_status_.fetch_or(hal::can_status::rx_overrun,
                            std::memory_order_relaxed);
  }
  if (wake && wakeup_ != nullptr) wakeup_();
}

void TwaiCan::on_irq() {
  const uint32_t ir = mmio::read(reg_interrupt);  // reading IR clears flags

  if ((ir & (irq_ri | irq_doi)) != 0U) on_rx();
  if ((ir & irq_doi) != 0U) {
    // on_rx() has counted the frames that were lost.
    mmio::write(reg_command, command_cdo);
    sticky_status_.fetch_or(hal::can_status::rx_overrun,
                            std::memory_order_relaxed);
  }

  // Leaving reset mode can raise TI after a new frame has been loaded. The
  // buffer is free again only if the frame in it is finished.
  const uint32_t sr = mmio::read(reg_status);
  if ((ir & irq_ti) != 0U && (sr & status_tbs) != 0U) {
    const uint64_t now = platform::time_us();
    tx_in_flight_.store(false, std::memory_order_release);
    if (tx_track_ts_.exchange(false, std::memory_order_relaxed) &&
        (sr & status_tcs) != 0U) {
      tx_ts_.post(now);
    }
    kick_tx();
    if (wakeup_ != nullptr) wakeup_();
  }

  if ((ir & irq_ali) != 0U) {
    (void)mmio::read(reg_arbitration_lost);
    sticky_status_.fetch_or(hal::can_status::arbitration_lost,
                            std::memory_order_relaxed);
  }

  if ((ir & (irq_ei | irq_epi | irq_bei)) != 0U) {
    uint8_t flags = 0U;
    if ((sr & status_es) != 0U) flags |= hal::can_status::error_warning;
    if (error_passive()) flags |= hal::can_status::error_passive;
    if ((sr & status_bs) != 0U || (ir & irq_bei) != 0U) {
      flags |= hal::can_status::bus_error;
      bus_error_latched_.store(true, std::memory_order_relaxed);
    }
    if (flags != 0U) {
      sticky_status_.fetch_or(flags, std::memory_order_relaxed);
    }
    if ((sr & status_bs) != 0U) {
      recover_bus_off();
    } else {
      kick_tx();  // resume after a completed bus-off recovery
    }
  }
}

}  // namespace mucore::esp32c3

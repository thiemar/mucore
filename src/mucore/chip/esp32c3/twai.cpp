// ESP32-C3 TWAI (SJA1000 PeliCAN classic CAN 2.0B) interrupt-driven driver.
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/hal/platform.hpp"
#include "soc/gpio_sig_map.h"
#include "soc/interrupts.h"
#include "soc/reg_base.h"
#include "soc/system_reg.h"
#include "soc/twai_struct.h"

namespace mucore::esp32c3 {

namespace {

TwaiCan* g_twai = nullptr;

inline twai_dev_t* twai_regs() {
  return reinterpret_cast<twai_dev_t*>(DR_REG_TWAI_BASE);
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
  twai_dev_t* c = twai_regs();
  const twai_codec::RawFilter rf =
      twai_codec::encode_covering_filter(filters_, filter_count_);
  for (int i = 0; i < 4; i++) {
    c->acceptance_filter.acr[i].val = rf.acr[i];
    c->acceptance_filter.amr[i].val = rf.amr[i];
  }
}

void TwaiCan::recover_bus_off() {
  twai_dev_t* c = twai_regs();
  if (open_ && c->status_reg.bs != 0U && c->mode_reg.rm != 0U) {
    // Clearing RM while BS == 1 initiates standard 128 x 11 recessive-bit
    // bus-off recovery on SJA1000/TWAI. Any frame that was in flight before
    // bus-off will never raise a TI interrupt, so clear tx_in_flight_ here.
    tx_in_flight_.store(false, std::memory_order_release);
    tx_track_ts_.store(false, std::memory_order_relaxed);
    c->mode_reg.rm = 0U;
  }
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
  tx_ts_ready_.store(false, std::memory_order_relaxed);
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

  twai_dev_t* c = twai_regs();

  // Enter reset mode so timing and acceptance filter registers are writable.
  c->mode_reg.val = 0U;
  c->mode_reg.rm = 1U;
  uint32_t wait = 100000U;
  while (c->mode_reg.rm == 0U && wait-- > 0U) {
  }
  if (c->mode_reg.rm == 0U) return false;

  // Disable CLKOUT.
  c->clock_divider_reg.val = (1U << 8);
  c->bus_timing_0_reg.val = twai_codec::encode_btr0(t);
  c->bus_timing_1_reg.val = twai_codec::encode_btr1(t);
  c->error_warning_limit_reg.val = 96U;
  c->rx_error_counter_reg.val = 0U;
  c->tx_error_counter_reg.val = 0U;

  // Single 32-bit acceptance filter mode (AFM = 1).
  c->mode_reg.afm = 1U;
  c->mode_reg.lom = listen_only_ ? 1U : 0U;
  c->mode_reg.stm = loopback_ ? 1U : 0U;
  apply_hw_filter();

  // Clear any pending interrupts by reading IR, then enable RX, TX, Error,
  // Data Overrun, Error Passive, Arbitration Lost, and Bus Error interrupts.
  (void)c->interrupt_reg.val;
  // Leave BEIE off during listen-only/normal autobaud to prevent IRQ storms on
  // mismatched bitrates; bus errors are still checked via status/take_bus_error
  // and EIE/EPIE.
  c->interrupt_enable_reg.val = 0U;
  c->interrupt_enable_reg.rie = 1U;
  c->interrupt_enable_reg.tie = 1U;
  c->interrupt_enable_reg.eie = 1U;
  c->interrupt_enable_reg.doie = 1U;
  c->interrupt_enable_reg.epie = 1U;
  c->interrupt_enable_reg.alie = 1U;

  // Leave reset mode.
  c->mode_reg.rm = 0U;
  wait = 100000U;
  while (c->mode_reg.rm != 0U && wait-- > 0U) {
  }
  if (c->mode_reg.rm != 0U) return false;

  irq::attach(ETS_TWAI_INTR_SOURCE, twai_isr, irq_priority_);
  open_ = true;
  return true;
}

void TwaiCan::close() {
  if (!open_) return;
  irq::disable(ETS_TWAI_INTR_SOURCE);
  twai_dev_t* c = twai_regs();
  c->interrupt_enable_reg.val = 0U;
  c->mode_reg.rm = 1U;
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
      twai_dev_t* c = twai_regs();
      c->mode_reg.rm = 1U;
      apply_hw_filter();
      c->mode_reg.rm = 0U;
    }
  });
  return true;
}

bool TwaiCan::load_tx_buffer(const TxItem& item) {
  twai_dev_t* c = twai_regs();
  if (c->status_reg.tbs == 0U) return false;
  const twai_codec::RawFrame rf = twai_codec::encode_frame(item.frame);
  for (uint8_t i = 0; i < rf.count; i++) {
    c->tx_rx_buffer[i].val = rf.bytes[i];
  }
  tx_track_ts_.store(item.track_ts, std::memory_order_relaxed);
  tx_in_flight_.store(true, std::memory_order_release);
  // In loopback (Self Test Mode), SRR transmits without requiring external ACK.
  c->command_reg.val = loopback_ ? (1U << 4) : (1U << 0);
  return true;
}

void TwaiCan::kick_tx() {
  if (tx_in_flight_.load(std::memory_order_acquire)) return;
  TxItem next{};
  if (tx_ring_.pop(next)) {
    if (!load_tx_buffer(next)) {
      sticky_status_.fetch_or(hal::can_status::tx_full,
                              std::memory_order_relaxed);
    }
  }
}

bool TwaiCan::send(const hal::CanFrame& frame, bool track_ts) {
  if (!open_ || listen_only_) return false;
  recover_bus_off();
  bool ok = false;
  irq::with_ceiling(irq_priority_, [&]() {
    const TxItem item{frame, track_ts};
    if (!tx_in_flight_.load(std::memory_order_acquire) && tx_ring_.empty()) {
      ok = load_tx_buffer(item);
    } else {
      ok = tx_ring_.push(item);
    }
    if (!ok) {
      sticky_status_.fetch_or(hal::can_status::tx_full,
                              std::memory_order_relaxed);
    }
  });
  return ok;
}

bool TwaiCan::receive(hal::CanFrame& out) { return rx_ring_.pop(out); }

uint8_t TwaiCan::status(bool clear) {
  if (!open_) return 0U;
  recover_bus_off();
  uint8_t s = clear ? sticky_status_.exchange(0U, std::memory_order_relaxed)
                    : sticky_status_.load(std::memory_order_relaxed);
  twai_dev_t* c = twai_regs();
  if (c->status_reg.es != 0U) s |= hal::can_status::error_warning;
  if (c->rx_error_counter_reg.rxerr >= 128U ||
      c->tx_error_counter_reg.txerr >= 128U) {
    s |= hal::can_status::error_passive;
  }
  if (c->status_reg.bs != 0U) s |= hal::can_status::bus_error;
  if (tx_ring_.free() == 0U) s |= hal::can_status::tx_full;
  return s;
}

bool TwaiCan::tx_idle() const {
  if (!open_) return true;
  return !tx_in_flight_.load(std::memory_order_acquire) && tx_ring_.empty() &&
         (twai_regs()->status_reg.tcs != 0U);
}

bool TwaiCan::take_tx_timestamp(uint64_t& ts_us) {
  if (!tx_ts_ready_.load(std::memory_order_acquire)) return false;
  ts_us = last_tx_ts_us_;
  tx_ts_ready_.store(false, std::memory_order_release);
  return true;
}

bool TwaiCan::take_bus_error() {
  if (!open_) return false;
  const bool latched =
      bus_error_latched_.exchange(false, std::memory_order_relaxed);
  twai_dev_t* c = twai_regs();
  const uint32_t ecc = c->error_code_capture_reg.val;
  return latched || (ecc != 0U && c->status_reg.es != 0U);
}

bool TwaiCan::error_warning() const {
  if (!open_) return false;
  const twai_dev_t* c = twai_regs();
  return c->status_reg.es != 0U || c->status_reg.bs != 0U;
}

void TwaiCan::on_irq() {
  twai_dev_t* c = twai_regs();
  const uint32_t ir = c->interrupt_reg.val;  // reading IR clears flags
  bool wake = false;

  if ((ir & (1U << 0)) != 0U) {  // RI: receive interrupt
    while (c->status_reg.rbs != 0U) {
      const uint64_t now = platform::time_us();
      uint8_t raw[13]{};
      for (int i = 0; i < 13; i++) {
        raw[i] = static_cast<uint8_t>(c->tx_rx_buffer[i].val & 0xFFU);
      }
      c->command_reg.val = (1U << 2);  // RRB: release receive buffer
      const hal::CanFrame f = twai_codec::decode_frame(raw, now);
      if (twai_codec::matches_filters(f, filters_, filter_count_)) {
        if (!rx_ring_.push(f)) {
          rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
          sticky_status_.fetch_or(hal::can_status::rx_overflow,
                                  std::memory_order_relaxed);
        } else {
          wake = true;
        }
      }
    }
  }

  if ((ir & (1U << 1)) != 0U) {  // TI: transmit complete
    const uint64_t now = platform::time_us();
    tx_in_flight_.store(false, std::memory_order_release);
    if (tx_track_ts_.exchange(false, std::memory_order_relaxed) &&
        c->status_reg.tcs != 0U) {
      last_tx_ts_us_ = now;
      tx_ts_ready_.store(true, std::memory_order_release);
    }
    kick_tx();
    wake = true;
  }

  if ((ir & (1U << 3)) != 0U) {      // DOI: data overrun
    c->command_reg.val = (1U << 3);  // CDO: clear data overrun
    rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
    sticky_status_.fetch_or(hal::can_status::rx_overrun,
                            std::memory_order_relaxed);
  }

  if ((ir & (1U << 6)) != 0U) {  // ALI: arbitration lost
    (void)c->arbitration_lost_captue_reg.val;
    sticky_status_.fetch_or(hal::can_status::arbitration_lost,
                            std::memory_order_relaxed);
  }

  if ((ir & ((1U << 2) | (1U << 5) | (1U << 7))) != 0U) {  // EI / EPI / BEI
    (void)c->error_code_capture_reg.val;
    uint8_t flags = 0U;
    if (c->status_reg.es != 0U) flags |= hal::can_status::error_warning;
    if (c->rx_error_counter_reg.rxerr >= 128U ||
        c->tx_error_counter_reg.txerr >= 128U) {
      flags |= hal::can_status::error_passive;
    }
    if (c->status_reg.bs != 0U || (ir & (1U << 7)) != 0U) {
      flags |= hal::can_status::bus_error;
      bus_error_latched_.store(true, std::memory_order_relaxed);
      recover_bus_off();
    } else if (c->status_reg.tbs != 0U &&
               !tx_in_flight_.load(std::memory_order_acquire)) {
      // Bus-off recovery completed (BS cleared, TX buffer free): resume TX.
      kick_tx();
    }
    if (flags != 0U) {
      sticky_status_.fetch_or(flags, std::memory_order_relaxed);
    }
  }

  if (wake && wakeup_ != nullptr) {
    wakeup_();
  }
}

}  // namespace mucore::esp32c3

// Shared STM32 bxCAN core driver (STM32F3 CAN and STM32F4 CAN1 share an
// identical register layout and programming model).
//
// Portable register encode/decode helpers in mucore::stm32_common::bxcan are
// always available (including on host for unit tests). The register-level
// BxCanCore<RxRingSize> controller is enabled whenever a CMSIS bxCAN device
// header is included before this file.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "mucore/core/can_timing.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

#if defined(__ARM_ARCH) && __has_include("cmsis_device.h")
#include "cmsis_device.h"
#endif

namespace mucore::stm32_common::bxcan {

// Bit masks shared across STM32F3/F4 bxCAN registers (RM0316 / RM0390).
inline constexpr uint32_t kTirTxrq = 1U << 0;
inline constexpr uint32_t kTirRtr = 1U << 1;
inline constexpr uint32_t kTirIde = 1U << 2;
inline constexpr uint32_t kTirExidPos = 3U;
inline constexpr uint32_t kTirStidPos = 21U;

inline constexpr uint32_t kBtrSjwPos = 24U;
inline constexpr uint32_t kBtrTs2Pos = 20U;
inline constexpr uint32_t kBtrTs1Pos = 16U;
inline constexpr uint32_t kBtrLbkm = 1U << 30;
inline constexpr uint32_t kBtrSilm = 1U << 31;

// Encode a CAN frame header into a bxCAN TX mailbox identifier register (TIxR)
// with TXRQ set.
constexpr uint32_t encode_tir(uint32_t id, bool extended, bool remote) {
  uint32_t tir = kTirTxrq;
  if (extended) {
    tir |= ((id & 0x1FFFFFFFU) << kTirExidPos) | kTirIde;
  } else {
    tir |= (id & 0x7FFU) << kTirStidPos;
  }
  if (remote) tir |= kTirRtr;
  return tir;
}

// Decode a bxCAN RX FIFO identifier register (RIxR) into ID and flags.
constexpr void decode_rir(uint32_t rir, uint32_t& id, bool& extended,
                          bool& remote) {
  extended = (rir & kTirIde) != 0U;
  remote = (rir & kTirRtr) != 0U;
  id = extended ? ((rir >> kTirExidPos) & 0x1FFFFFFFU)
                : ((rir >> kTirStidPos) & 0x7FFU);
}

// Encode a 32-bit scale extended data-frame acceptance filter (FR1 = ID, FR2 =
// mask). Matches IDE == 1 and RTR == 0.
constexpr uint32_t encode_filter_id(uint32_t id) {
  return ((id & 0x1FFFFFFFU) << kTirExidPos) | kTirIde;
}

constexpr uint32_t encode_filter_mask(uint32_t mask) {
  return ((mask & 0x1FFFFFFFU) << kTirExidPos) | kTirIde | kTirRtr;
}

// Encode bxCAN BTR register value from nominal timing and controller mode.
constexpr uint32_t encode_btr(const can::BitTiming& t, hal::CanMode mode) {
  uint32_t btr = ((static_cast<uint32_t>(t.sjw - 1U) & 0x3U) << kBtrSjwPos) |
                 ((static_cast<uint32_t>(t.ts2 - 1U) & 0x7U) << kBtrTs2Pos) |
                 ((static_cast<uint32_t>(t.ts1 - 1U) & 0xFU) << kBtrTs1Pos) |
                 (static_cast<uint32_t>(t.brp - 1U) & 0x3FFU);
  if (mode == hal::CanMode::listen_only) btr |= kBtrSilm;
  if (mode == hal::CanMode::loopback) btr |= kBtrLbkm;
  return btr;
}

}  // namespace mucore::stm32_common::bxcan

#if defined(CAN_MCR_INRQ)

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32_common {

// Chip-specific peripheral descriptors supplied by stm32f3::BxCan /
// stm32f4::BxCan.
struct BxCanHw {
  CAN_TypeDef* regs = nullptr;
  void (*enable_clock_and_reset)() = nullptr;
  uint32_t (*pclk_hz)() = nullptr;
  irq::Handler rx0_isr = nullptr;
  irq::Handler rx1_isr = nullptr;
  irq::Handler tx_isr = nullptr;
  irq::Handler sce_isr = nullptr;
  int rx0_irqn = 0;
  int rx1_irqn = 0;
  int tx_irqn = 0;
  int sce_irqn = 0;
  size_t max_filter_banks = 14;
};

// Interrupt-driven STM32 bxCAN controller implementing mucore::hal::CanBus.
// Shared between STM32F3 (CAN) and STM32F4 (CAN1).
template <size_t RxRingSize>
class BxCanCore : public hal::CanBus {
 public:
  BxCanCore(const BxCanHw& hw, uint8_t irq_priority = irq::prio_device)
      : hw_(hw), irq_priority_(irq_priority) {}

  bool open(uint32_t bitrate,
            hal::CanMode mode = hal::CanMode::normal) override {
    close();
    listen_only_ = (mode == hal::CanMode::listen_only);
    rx_ring_.clear();
    sticky_status_.store(0, std::memory_order_relaxed);
    track_ts_mask_.store(0, std::memory_order_relaxed);
    tx_ts_ready_.store(false, std::memory_order_relaxed);
    bus_error_latched_.store(false, std::memory_order_relaxed);

    hw_.enable_clock_and_reset();

    can::BitTiming t{};
    if (!can::compute_bit_timing(hw_.pclk_hz(), bitrate, t, 8U, 20U, 1024U, 16U,
                                 8U, 1U)) {
      return false;
    }
    bitrate_ = bitrate;

    CAN_TypeDef* c = hw_.regs;
    // Leave sleep mode and enter initialization mode.
    c->MCR = CAN_MCR_INRQ;
    if (!wait_flag(c->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;

    // TXFP: chronological TX mailbox ordering (required for DroneCAN
    // multi-frame transfers). ABOM: automatic bus-off recovery.
    c->MCR = CAN_MCR_INRQ | CAN_MCR_TXFP | CAN_MCR_ABOM;
    c->BTR = bxcan::encode_btr(t, mode);

    // Default acceptance filter: accept all 29-bit extended data frames into
    // FIFO 0. Applications may narrow this via set_filters().
    c->FMR |= CAN_FMR_FINIT;
    c->FA1R = 0U;
    c->FMR &= ~CAN_FMR_FINIT;
    set_filter_bank(0, 0, 0U, 0U);

    // Leave initialization mode (waits for 11 recessive bits).
    c->MCR &= ~CAN_MCR_INRQ;
    if (!wait_flag(c->MSR, CAN_MSR_INAK, 0U)) return false;

    // Reset LEC to "no change" (7) so error polling starts clean.
    c->ESR = CAN_ESR_LEC_Msk;

    // Enable RX FIFO, TX mailbox empty, and error state-change interrupts.
    // Intentionally leave LECIE disabled so wrong-baud autobaud or un-ACK'd TX
    // cannot cause an interrupt storm; LEC is still latched in hardware and
    // polled by status() / take_bus_error().
    c->IER = CAN_IER_FMPIE0 | CAN_IER_FMPIE1 | CAN_IER_TMEIE | CAN_IER_ERRIE |
             CAN_IER_EWGIE | CAN_IER_EPVIE | CAN_IER_BOFIE;

    irq::attach(hw_.rx0_irqn, hw_.rx0_isr, irq_priority_);
    irq::attach(hw_.rx1_irqn, hw_.rx1_isr, irq_priority_);
    irq::attach(hw_.tx_irqn, hw_.tx_isr, irq_priority_);
    irq::attach(hw_.sce_irqn, hw_.sce_isr, irq_priority_);
    open_ = true;
    return true;
  }

  void close() override {
    if (!open_) return;
    irq::disable(hw_.rx0_irqn);
    irq::disable(hw_.rx1_irqn);
    irq::disable(hw_.tx_irqn);
    irq::disable(hw_.sce_irqn);
    hw_.regs->IER = 0U;
    hw_.regs->MCR = CAN_MCR_SLEEP;
    open_ = false;
  }

  bool is_open() const override { return open_; }

  bool set_filters(const hal::CanFilter* filters, size_t count) override {
    if (!open_ || listen_only_) return false;
    if (count > hw_.max_filter_banks) return false;

    CAN_TypeDef* c = hw_.regs;
    c->FMR |= CAN_FMR_FINIT;
    c->FA1R = 0U;
    c->FMR &= ~CAN_FMR_FINIT;

    if (filters == nullptr || count == 0U) {
      set_filter_bank(0, 0, 0U, 0U);
      return true;
    }

    for (size_t i = 0; i < count; i++) {
      set_filter_bank(static_cast<uint8_t>(i), filters[i].fifo, filters[i].id,
                      filters[i].mask);
    }
    return true;
  }

  bool send(const hal::CanFrame& frame, bool track_ts = false) override {
    if (!open_ || listen_only_) return false;
    CAN_TypeDef* c = hw_.regs;
    const uint32_t tsr = c->TSR;
    if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) {
      sticky_status_.fetch_or(hal::can_status::tx_full,
                              std::memory_order_relaxed);
      return false;
    }
    const uint32_t mb = (tsr & CAN_TSR_CODE_Msk) >> CAN_TSR_CODE_Pos;
    if (mb > 2U) return false;

    uint32_t lo = 0;
    uint32_t hi = 0;
    const uint8_t n = frame.len > 8U ? 8U : frame.len;
    if (n > 0U) {
      uint8_t buf[8]{};
      std::memcpy(buf, frame.data, n);
      std::memcpy(&lo, buf, 4);
      std::memcpy(&hi, buf + 4, 4);
    }

    if (track_ts) {
      track_ts_mask_.fetch_or(static_cast<uint8_t>(1U << mb),
                              std::memory_order_relaxed);
    } else {
      track_ts_mask_.fetch_and(static_cast<uint8_t>(~(1U << mb)),
                               std::memory_order_relaxed);
    }

    c->sTxMailBox[mb].TDTR = n;
    c->sTxMailBox[mb].TDLR = lo;
    c->sTxMailBox[mb].TDHR = hi;
    c->sTxMailBox[mb].TIR =
        bxcan::encode_tir(frame.id, frame.extended, frame.remote);
    return true;
  }

  bool receive(hal::CanFrame& out) override { return rx_ring_.pop(out); }

  uint8_t status(bool clear) override {
    if (!open_) return 0U;
    uint8_t s = clear ? sticky_status_.exchange(0, std::memory_order_relaxed)
                      : sticky_status_.load(std::memory_order_relaxed);
    const uint32_t esr = hw_.regs->ESR;
    const uint32_t lec = (esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
    if (esr & CAN_ESR_EWGF) s |= hal::can_status::error_warning;
    if (esr & CAN_ESR_EPVF) s |= hal::can_status::error_passive;
    if ((esr & CAN_ESR_BOFF) || (lec != 0U && lec != 7U)) {
      s |= hal::can_status::bus_error;
    }
    if (clear) {
      hw_.regs->ESR = CAN_ESR_LEC_Msk;
    }
    return s;
  }

  bool tx_idle() const override {
    if (!open_) return true;
    constexpr uint32_t all_empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (hw_.regs->TSR & all_empty) == all_empty;
  }

  void abort_tx() override {
    if (!open_) return;
    hw_.regs->TSR = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
  }

  bool take_tx_timestamp(uint64_t& ts_us) override {
    if (!tx_ts_ready_.load(std::memory_order_acquire)) return false;
    ts_us = last_tx_ts_us_;
    tx_ts_ready_.store(false, std::memory_order_release);
    return true;
  }

  bool take_bus_error() override {
    if (!open_) return false;
    const bool latched =
        bus_error_latched_.exchange(false, std::memory_order_relaxed);
    const uint32_t lec = (hw_.regs->ESR & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
    hw_.regs->ESR = CAN_ESR_LEC_Msk;
    return latched || (lec != 0U && lec != 7U);
  }

  uint32_t rx_dropped() const override {
    return rx_dropped_.load(std::memory_order_relaxed);
  }

  bool error_warning() const override {
    if (!open_) return false;
    return (hw_.regs->ESR & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0U;
  }

  uint32_t bitrate() const override { return bitrate_; }

  void set_wakeup(void (*fn)()) override { wakeup_ = fn; }

  void on_rx_irq(uint8_t fifo) {
    CAN_TypeDef* c = hw_.regs;
    volatile uint32_t& rfr = (fifo == 0U) ? c->RF0R : c->RF1R;
    const uint32_t fmp_mask = (fifo == 0U) ? CAN_RF0R_FMP0 : CAN_RF1R_FMP1;
    const uint32_t rfom_bit = (fifo == 0U) ? CAN_RF0R_RFOM0 : CAN_RF1R_RFOM1;
    const uint32_t fovr_bit = (fifo == 0U) ? CAN_RF0R_FOVR0 : CAN_RF1R_FOVR1;

    bool got_frame = false;
    while ((rfr & fmp_mask) != 0U) {
      const uint64_t now = platform::time_us();
      const uint32_t rir = c->sFIFOMailBox[fifo].RIR;
      const uint32_t rdtr = c->sFIFOMailBox[fifo].RDTR;
      const uint32_t lo = c->sFIFOMailBox[fifo].RDLR;
      const uint32_t hi = c->sFIFOMailBox[fifo].RDHR;
      rfr = rfom_bit;
      uint32_t wait = 64U;
      while ((rfr & rfom_bit) != 0U && wait-- > 0U) {
      }

      hal::CanFrame f{};
      bxcan::decode_rir(rir, f.id, f.extended, f.remote);
      const uint8_t dlc = static_cast<uint8_t>(rdtr & CAN_RDT0R_DLC_Msk);
      f.len = dlc > 8U ? 8U : dlc;
      f.ts_us = now;
      std::memcpy(f.data, &lo, 4);
      std::memcpy(f.data + 4, &hi, 4);
      if (!rx_ring_.push(f)) {
        rx_dropped_.fetch_add(1, std::memory_order_relaxed);
        sticky_status_.fetch_or(hal::can_status::rx_overflow,
                                std::memory_order_relaxed);
      } else {
        got_frame = true;
      }
    }

    if ((rfr & fovr_bit) != 0U) {
      rfr = fovr_bit;
      rx_dropped_.fetch_add(1, std::memory_order_relaxed);
      sticky_status_.fetch_or(hal::can_status::rx_overrun,
                              std::memory_order_relaxed);
    }

    if (got_frame && wakeup_ != nullptr) {
      wakeup_();
    }
  }

  void on_tx_irq() {
    const uint64_t now = platform::time_us();
    CAN_TypeDef* c = hw_.regs;
    const uint32_t tsr = c->TSR;
    uint32_t clear_bits = 0U;

    static constexpr uint32_t rqcp_bits[3] = {CAN_TSR_RQCP0, CAN_TSR_RQCP1,
                                              CAN_TSR_RQCP2};
    static constexpr uint32_t txok_bits[3] = {CAN_TSR_TXOK0, CAN_TSR_TXOK1,
                                              CAN_TSR_TXOK2};

    for (uint8_t mb = 0; mb < 3U; mb++) {
      if ((tsr & rqcp_bits[mb]) != 0U) {
        clear_bits |= rqcp_bits[mb];
        const uint8_t mask = static_cast<uint8_t>(1U << mb);
        if ((track_ts_mask_.fetch_and(static_cast<uint8_t>(~mask),
                                      std::memory_order_relaxed) &
             mask) != 0U &&
            (tsr & txok_bits[mb]) != 0U) {
          last_tx_ts_us_ = now;
          tx_ts_ready_.store(true, std::memory_order_release);
        }
      }
    }

    if (clear_bits != 0U) {
      if ((tsr & (CAN_TSR_ALST0 | CAN_TSR_ALST1 | CAN_TSR_ALST2)) != 0U) {
        sticky_status_.fetch_or(hal::can_status::arbitration_lost,
                                std::memory_order_relaxed);
      }
      c->TSR = clear_bits;
      if (wakeup_ != nullptr) {
        wakeup_();
      }
    }
  }

  void on_sce_irq() {
    CAN_TypeDef* c = hw_.regs;
    const uint32_t esr = c->ESR;
    uint8_t flags = 0U;
    if (esr & CAN_ESR_EWGF) flags |= hal::can_status::error_warning;
    if (esr & CAN_ESR_EPVF) flags |= hal::can_status::error_passive;
    const uint32_t lec = (esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
    if ((esr & CAN_ESR_BOFF) || (lec != 0U && lec != 7U)) {
      flags |= hal::can_status::bus_error;
      bus_error_latched_.store(true, std::memory_order_relaxed);
    }
    if (flags != 0U) {
      sticky_status_.fetch_or(flags, std::memory_order_relaxed);
    }
    c->MSR = CAN_MSR_ERRI;
  }

 private:
  static bool wait_flag(volatile uint32_t& reg, uint32_t mask,
                        uint32_t expect) {
    uint32_t limit = 500000U;
    while ((reg & mask) != expect) {
      if (limit-- == 0U) return false;
    }
    return true;
  }

  void set_filter_bank(uint8_t bank, uint8_t fifo, uint32_t id, uint32_t mask) {
    CAN_TypeDef* c = hw_.regs;
    const uint32_t bit = 1U << bank;
    c->FMR |= CAN_FMR_FINIT;
    c->FA1R &= ~bit;
    c->FS1R |= bit;   // 32-bit scale
    c->FM1R &= ~bit;  // mask mode
    if (fifo != 0U) {
      c->FFA1R |= bit;
    } else {
      c->FFA1R &= ~bit;
    }
    c->sFilterRegister[bank].FR1 = bxcan::encode_filter_id(id);
    c->sFilterRegister[bank].FR2 = bxcan::encode_filter_mask(mask);
    c->FA1R |= bit;
    c->FMR &= ~CAN_FMR_FINIT;
  }

  BxCanHw hw_;
  uint8_t irq_priority_;
  bool open_ = false;
  bool listen_only_ = false;
  uint32_t bitrate_ = 1000000U;
  SpscRing<hal::CanFrame, RxRingSize> rx_ring_;
  std::atomic<uint8_t> sticky_status_{0};
  std::atomic<uint32_t> rx_dropped_{0};
  std::atomic<uint8_t> track_ts_mask_{0};
  std::atomic<bool> tx_ts_ready_{false};
  std::atomic<bool> bus_error_latched_{false};
  uint64_t last_tx_ts_us_ = 0;
  void (*wakeup_)() = nullptr;
};

}  // namespace mucore::stm32_common

#endif  // defined(CAN_MCR_INRQ)

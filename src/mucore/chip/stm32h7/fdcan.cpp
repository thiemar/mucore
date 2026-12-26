// STM32H7 FDCAN as a classic CAN controller with automatic bus-off recovery.
// Frames stay in the hardware FIFOs until receive() reads them. The interrupt
// only records arrival and completion times, counts losses and calls the
// wakeup.
#include <cstring>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32h7/peripherals.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32h7 {

namespace {

// Message RAM layout for FDCAN1 (words from the start of the shared 10 KiB RAM;
// FDCAN2 gets the next block). Elements are 4 words: 2 header words + 8 bytes.
constexpr uint32_t element_words = 4;
constexpr uint32_t rx_count = Fdcan::rx_fifo_depth;
constexpr uint32_t tx_count = 16;
constexpr uint32_t rx_offset_words = 0;
constexpr uint32_t tx_offset_words = rx_count * element_words;
constexpr uint32_t std_filter_offset_words =
    tx_offset_words + tx_count * element_words;
constexpr uint32_t ext_filter_offset_words = std_filter_offset_words + 1U;
constexpr uint32_t block_words =
    ext_filter_offset_words + Fdcan::max_filters * 2U;  // 385 words
static_assert(2U * block_words <= 2560U, "message RAM is 10 KiB");

Fdcan* g_fdcan1 = nullptr;
Fdcan* g_fdcan2 = nullptr;

void fdcan1_isr() {
  if (g_fdcan1) g_fdcan1->on_irq();
}
void fdcan2_isr() {
  if (g_fdcan2) g_fdcan2->on_irq();
}

}  // namespace

FDCAN_GlobalTypeDef* Fdcan::regs() const {
  return instance_ == 2 ? FDCAN2 : FDCAN1;
}

volatile uint32_t* Fdcan::ram() const {
  return reinterpret_cast<volatile uint32_t*>(SRAMCAN_BASE) +
         (instance_ == 2 ? block_words : 0U);
}

// A bus-off sets CCCR.INIT and takes the controller off the bus until software
// clears INIT, which starts standard bus-off recovery (128 x 11 recessive
// bits).
int Fdcan::irqn() const {
  return instance_ == 2 ? FDCAN2_IT0_IRQn : FDCAN1_IT0_IRQn;
}

void Fdcan::recover_bus_off(FDCAN_GlobalTypeDef* c) {
  if (open_ && (c->CCCR & FDCAN_CCCR_INIT) != 0U) {
    c->CCCR &= ~FDCAN_CCCR_INIT;
  }
}

bool Fdcan::open(uint32_t bitrate, hal::CanMode mode) {
  FDCAN_GlobalTypeDef* c = regs();
  close();
  if (!clocked_) {
    RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
    __DSB();
    gpio::alternate(rx_, gpio::Pull::up, gpio::Speed::high);
    gpio::alternate(tx_, gpio::Pull::none, gpio::Speed::high);
    clocked_ = true;
  }
  // The controller needs a kernel clock no faster than its bus clock.
  can::BitTiming t{};
  if (clock::fdcan_hz() > clock::pclk_hz() ||
      !can::compute_bit_timing(clock::fdcan_hz(), bitrate, t, 8U, 25U, 512U,
                               256U, 128U, 128U))
    return false;

  c->CCCR |= FDCAN_CCCR_INIT;
  for (uint32_t n = 0; (c->CCCR & FDCAN_CCCR_INIT) == 0; n++) {
    if (n > 100000U) return false;
  }
  c->CCCR |= FDCAN_CCCR_CCE;
  c->CCCR &= ~(FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_MON |
               FDCAN_CCCR_TEST | FDCAN_CCCR_DAR | FDCAN_CCCR_ASM);
  c->TEST = 0;
  listen_only_ = mode == hal::CanMode::listen_only;
  if (mode == hal::CanMode::listen_only) {
    c->CCCR |= FDCAN_CCCR_MON;
  } else if (mode == hal::CanMode::loopback) {
    c->CCCR |= FDCAN_CCCR_TEST | FDCAN_CCCR_MON;
    c->TEST = FDCAN_TEST_LBCK;
  }
  c->NBTP = ((static_cast<uint32_t>(t.sjw) - 1U) << FDCAN_NBTP_NSJW_Pos) |
            ((static_cast<uint32_t>(t.brp) - 1U) << FDCAN_NBTP_NBRP_Pos) |
            ((static_cast<uint32_t>(t.ts1) - 1U) << FDCAN_NBTP_NTSEG1_Pos) |
            ((static_cast<uint32_t>(t.ts2) - 1U) << FDCAN_NBTP_NTSEG2_Pos);

  // Reject what no filter element matches. The elements live in message RAM,
  // which can be written while the controller runs, so set_filters() does not
  // have to leave the bus and lose queued frames.
  c->GFC = (2U << FDCAN_GFC_ANFE_Pos) | (2U << FDCAN_GFC_ANFS_Pos);
  c->XIDAM = 0x1FFFFFFFU;
  const uint32_t base = (instance_ == 2 ? block_words : 0U) * 4U;
  c->SIDFC = ((base + std_filter_offset_words * 4U) & 0xFFFCU) |
             (1U << FDCAN_SIDFC_LSS_Pos);
  c->XIDFC = ((base + ext_filter_offset_words * 4U) & 0xFFFCU) |
             (max_filters << FDCAN_XIDFC_LSE_Pos);
  write_filters(nullptr, 0U, true);
  data_only_ = false;
  c->RXF0C = ((base + rx_offset_words * 4U) & 0xFFFCU) |
             (rx_count << FDCAN_RXF0C_F0S_Pos);
  c->RXESC = 0;
  c->TXBC = ((base + tx_offset_words * 4U) & 0xFFFCU) |
            (tx_count << FDCAN_TXBC_TFQS_Pos);
  c->TXESC = 0;
  c->TXBTIE = 0;
  c->ILS = 0;
  c->IE = FDCAN_IE_RF0NE | FDCAN_IE_RF0LE | FDCAN_IE_TCE | FDCAN_IE_TFEE;
  c->ILE = FDCAN_ILE_EINT0;
  c->IR = 0xFFFFFFFFU;
  sticky_.store(0, std::memory_order_relaxed);
  bus_error_.store(false, std::memory_order_relaxed);
  tx_ts_.clear();
  stamps_.reset();
  bitrate_ = bitrate;

  c->CCCR &= ~FDCAN_CCCR_INIT;
  for (uint32_t n = 0; (c->CCCR & FDCAN_CCCR_INIT) != 0; n++) {
    if (n > 1000000U) return false;
  }
  open_ = true;
  (instance_ == 2 ? g_fdcan2 : g_fdcan1) = this;
  irq::attach(irqn(), instance_ == 2 ? fdcan2_isr : fdcan1_isr, irq_priority_);
  return true;
}

void Fdcan::close() {
  if (!open_) return;
  irq::disable(irqn());
  FDCAN_GlobalTypeDef* c = regs();
  c->IE = 0;
  c->CCCR |= FDCAN_CCCR_INIT;
  open_ = false;
}

void Fdcan::write_filters(const hal::CanFilter* filters, size_t count,
                          bool standard) {
  volatile uint32_t* r = ram();
  r[std_filter_offset_words] = fdcan::standard_filter(standard);
  const hal::CanFilter all = hal::CanFilter::accept_all();
  if (count == 0U) {
    filters = &all;
    count = 1U;
  }
  volatile uint32_t* e = r + ext_filter_offset_words;
  for (size_t i = 0; i < max_filters; i++, e += 2) {
    const fdcan::ExtendedFilter f =
        i < count ? fdcan::extended_filter(filters[i]) : fdcan::disabled_filter;
    e[0] = 0U;  // disabled while the mask changes
    e[1] = f.f1;
    e[0] = f.f0;
  }
  __DSB();
}

bool Fdcan::set_filters(const hal::CanFilter* filters, size_t count) {
  if (!open_ || count > max_filters || (filters == nullptr && count != 0U))
    return false;
  write_filters(filters, count, false);
  data_only_ = true;
  return true;
}

bool Fdcan::send(const hal::CanFrame& f, bool track_ts) {
  FDCAN_GlobalTypeDef* c = regs();
  if (!open_ || listen_only_) return false;
  recover_bus_off(c);
  if (c->TXFQS & FDCAN_TXFQS_TFQF) {
    sticky_.fetch_or(hal::can_status::tx_full, std::memory_order_relaxed);
    return false;
  }
  const uint32_t index =
      (c->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
  volatile uint32_t* e = ram() + tx_offset_words + index * element_words;
  const uint32_t id =
      f.extended ? (f.id & 0x1FFFFFFFU) | (1U << 30) : (f.id & 0x7FFU) << 18;
  e[0] = id | (f.remote ? 1U << 29 : 0U);
  e[1] = static_cast<uint32_t>(f.len > 8 ? 8 : f.len) << 16;
  e[2] = static_cast<uint32_t>(f.data[0] | f.data[1] << 8 | f.data[2] << 16 |
                               f.data[3] << 24);
  e[3] = static_cast<uint32_t>(f.data[4] | f.data[5] << 8 | f.data[6] << 16 |
                               f.data[7] << 24);
  __DSB();
  const uint32_t bit = 1U << index;
  // TXBAR clears the buffer's flag in TXBTO. The interrupt must not see the old
  // flag together with the new enable bit.
  irq::with_ceiling(irq_priority_, [&] {
    c->TXBAR = bit;
    if (track_ts) {
      c->TXBTIE |= bit;
    } else {
      c->TXBTIE &= ~bit;
    }
  });
  return true;
}

bool Fdcan::read_fifo(hal::CanFrame& f) {
  FDCAN_GlobalTypeDef* c = regs();
  uint32_t e[element_words] = {};
  uint32_t stamp = 0;
  bool got = false;
  // About a dozen bus accesses. The interrupt must not run between releasing a
  // frame and forgetting its time.
  irq::with_ceiling(irq_priority_, [&] {
    const uint32_t s = c->RXF0S;
    const uint32_t fill = (s & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;
    if (fill == 0U) return;
    const uint32_t index = (s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    stamps_.stamp(index, fill, static_cast<uint32_t>(platform::time_us()));
    const volatile uint32_t* src =
        ram() + rx_offset_words + index * element_words;
    for (uint32_t i = 0; i < element_words; i++) e[i] = src[i];
    stamp = stamps_.take(index);
    c->RXF0A = index;
    got = true;
  });
  if (!got) return false;
  f.extended = (e[0] & (1U << 30)) != 0;
  f.remote = (e[0] & (1U << 29)) != 0;
  f.id = f.extended ? (e[0] & 0x1FFFFFFFU) : ((e[0] >> 18) & 0x7FFU);
  const uint32_t dlc = (e[1] >> 16) & 0xFU;
  f.len = static_cast<uint8_t>(dlc > 8 ? 8 : dlc);
  f.ts_us = fdcan::extend_time(platform::time_us(), stamp);
  std::memcpy(f.data, &e[2], sizeof(f.data));
  return true;
}

bool Fdcan::receive(hal::CanFrame& f) {
  if (!open_) return false;
  recover_bus_off(regs());
  while (read_fifo(f)) {
    // The filter elements cannot tell remote requests from data frames.
    if (!f.remote || !data_only_) return true;
  }
  return false;
}

void Fdcan::on_irq() {
  const uint64_t now = platform::time_us();
  FDCAN_GlobalTypeDef* c = regs();
  const uint32_t ir = c->IR & c->IE;
  c->IR = ir;
  const uint32_t s = c->RXF0S;
  stamps_.stamp((s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos,
                (s & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos,
                static_cast<uint32_t>(now));
  if ((ir & FDCAN_IR_RF0L) != 0U) {
    rx_dropped_.fetch_add(1, std::memory_order_relaxed);
    sticky_.fetch_or(hal::can_status::rx_overflow, std::memory_order_relaxed);
  }
  // Only the buffers of tracked frames are enabled in TXBTIE.
  const uint32_t done = c->TXBTO & c->TXBTIE;
  if (done != 0U) {
    c->TXBTIE &= ~done;
    tx_ts_.post(now);
  }
  if (wakeup_ != nullptr) wakeup_();
}

// Reading PSR resets its last error code, so every reader has to come through
// here. IR.PEA also catches an error that a good frame has since overwritten.
uint32_t Fdcan::read_psr() const {
  FDCAN_GlobalTypeDef* c = regs();
  const uint32_t psr = c->PSR;
  const uint32_t lec = psr & FDCAN_PSR_LEC;
  const uint32_t protocol_error = c->IR & FDCAN_IR_PEA;
  if (protocol_error != 0U) c->IR = protocol_error;
  if ((psr & FDCAN_PSR_BO) != 0U || (lec != 0U && lec != 7U) ||
      protocol_error != 0U) {
    bus_error_.store(true, std::memory_order_relaxed);
    sticky_.fetch_or(hal::can_status::bus_error, std::memory_order_relaxed);
  }
  return psr;
}

uint8_t Fdcan::status(bool clear) {
  if (!open_) return 0;
  FDCAN_GlobalTypeDef* c = regs();
  const uint32_t psr = read_psr();
  recover_bus_off(c);
  uint8_t flags = clear ? sticky_.exchange(0, std::memory_order_relaxed)
                        : sticky_.load(std::memory_order_relaxed);
  if (c->TXFQS & FDCAN_TXFQS_TFQF) flags |= hal::can_status::tx_full;
  if (psr & FDCAN_PSR_EW) flags |= hal::can_status::error_warning;
  if (psr & FDCAN_PSR_EP) flags |= hal::can_status::error_passive;
  return flags;
}

bool Fdcan::take_bus_error() {
  if (!open_) return false;
  (void)read_psr();
  return bus_error_.exchange(false, std::memory_order_relaxed);
}

bool Fdcan::take_tx_timestamp(uint64_t& ts_us) { return tx_ts_.take(ts_us); }

bool Fdcan::tx_idle() const {
  if (!open_) return true;
  return regs()->TXBRP == 0U;
}

void Fdcan::abort_tx() {
  if (!open_) return;
  FDCAN_GlobalTypeDef* c = regs();
  const uint32_t pending = c->TXBRP;
  if (pending != 0U) {
    c->TXBCR = pending;
  }
}

bool Fdcan::error_warning() const {
  if (!open_) return false;
  return (read_psr() & (FDCAN_PSR_EW | FDCAN_PSR_EP | FDCAN_PSR_BO)) != 0U;
}

}  // namespace mucore::stm32h7

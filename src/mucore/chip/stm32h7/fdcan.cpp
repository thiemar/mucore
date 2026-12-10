// STM32H7 FDCAN as a classic CAN controller (polled FIFOs with automatic
// bus-off recovery).
#include "mucore/chip/stm32h7/peripherals.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32h7 {

namespace {

// Message RAM layout for FDCAN1 (words from the start of the shared 10 KiB RAM;
// FDCAN2 gets the next block). Elements are 4 words: 2 header words + 8 bytes.
constexpr uint32_t element_words = 4;
constexpr uint32_t rx_count = 64;
constexpr uint32_t tx_count = 16;
constexpr uint32_t rx_offset_words = 0;
constexpr uint32_t tx_offset_words = rx_count * element_words;
constexpr uint32_t block_words =
    tx_offset_words + tx_count * element_words;  // 320 words

}  // namespace

FDCAN_GlobalTypeDef* Fdcan::regs() const {
  return instance_ == 2 ? FDCAN2 : FDCAN1;
}

uint32_t* Fdcan::ram() const {
  return reinterpret_cast<uint32_t*>(SRAMCAN_BASE) +
         (instance_ == 2 ? block_words : 0U);
}

// A bus-off sets CCCR.INIT and takes the controller off the bus until software
// clears INIT, which starts standard bus-off recovery (128 x 11 recessive
// bits).
void Fdcan::recover_bus_off(FDCAN_GlobalTypeDef* c) {
  if (open_ && (c->CCCR & FDCAN_CCCR_INIT) != 0U) {
    c->CCCR &= ~FDCAN_CCCR_INIT;
  }
}

bool Fdcan::open(uint32_t bitrate, hal::CanMode mode) {
  FDCAN_GlobalTypeDef* c = regs();
  if (!clocked_) {
    RCC->APB1HENR |=
        RCC_APB1HENR_FDCANEN;  // kernel clock: HSE (reset selection)
    __DSB();
    gpio::alternate(rx_, gpio::Pull::up, gpio::Speed::high);
    gpio::alternate(tx_, gpio::Pull::none, gpio::Speed::high);
    clocked_ = true;
  }
  can::BitTiming t{};
  if (!can::compute_bit_timing(clock::hse_hz(), bitrate, t, 8U, 25U, 512U, 256U,
                               128U, 128U))
    return false;

  c->CCCR |= FDCAN_CCCR_INIT;
  for (uint32_t n = 0; (c->CCCR & FDCAN_CCCR_INIT) == 0; n++) {
    if (n > 100000U) return false;
  }
  c->CCCR |= FDCAN_CCCR_CCE;
  c->CCCR &= ~(FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_MON |
               FDCAN_CCCR_TEST | FDCAN_CCCR_DAR | FDCAN_CCCR_ASM);
  c->TEST = 0;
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

  c->GFC = 0;
  c->SIDFC = 0;
  c->XIDFC = 0;
  const uint32_t base = (instance_ == 2 ? block_words : 0U) * 4U;
  c->RXF0C = ((base + rx_offset_words * 4U) & 0xFFFCU) |
             (rx_count << FDCAN_RXF0C_F0S_Pos);
  c->RXESC = 0;
  c->TXBC = ((base + tx_offset_words * 4U) & 0xFFFCU) |
            (tx_count << FDCAN_TXBC_TFQS_Pos);
  c->TXESC = 0;
  c->IE = 0;
  c->IR = 0xFFFFFFFFU;
  sticky_ = 0;
  bitrate_ = bitrate;

  c->CCCR &= ~FDCAN_CCCR_INIT;
  for (uint32_t n = 0; (c->CCCR & FDCAN_CCCR_INIT) != 0; n++) {
    if (n > 1000000U) return false;
  }
  open_ = true;
  return true;
}

void Fdcan::close() {
  if (!clocked_) return;
  regs()->CCCR |= FDCAN_CCCR_INIT;
  open_ = false;
}

bool Fdcan::send(const hal::CanFrame& f, bool) {
  FDCAN_GlobalTypeDef* c = regs();
  if (!open_) return false;
  recover_bus_off(c);
  if (c->TXFQS & FDCAN_TXFQS_TFQF) {
    sticky_ |= hal::can_status::tx_full;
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
  c->TXBAR = 1U << index;
  return true;
}

bool Fdcan::receive(hal::CanFrame& f) {
  FDCAN_GlobalTypeDef* c = regs();
  if (!open_) return false;
  recover_bus_off(c);
  const uint32_t s = c->RXF0S;
  if ((s & FDCAN_RXF0S_F0FL) == 0) return false;
  const uint32_t index = (s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  const volatile uint32_t* e = ram() + rx_offset_words + index * element_words;
  const uint32_t w0 = e[0];
  const uint32_t w1 = e[1];
  f.extended = (w0 & (1U << 30)) != 0;
  f.remote = (w0 & (1U << 29)) != 0;
  f.id = f.extended ? (w0 & 0x1FFFFFFFU) : ((w0 >> 18) & 0x7FFU);
  const uint32_t dlc = (w1 >> 16) & 0xFU;
  f.len = static_cast<uint8_t>(dlc > 8 ? 8 : dlc);
  f.ts_us = platform::time_us();
  const uint32_t d0 = e[2];
  const uint32_t d1 = e[3];
  for (int i = 0; i < 4; i++) {
    f.data[i] = static_cast<uint8_t>(d0 >> (8 * i));
    f.data[4 + i] = static_cast<uint8_t>(d1 >> (8 * i));
  }
  c->RXF0A = index;
  return true;
}

uint8_t Fdcan::status(bool clear) {
  if (!clocked_) return 0;
  FDCAN_GlobalTypeDef* c = regs();
  const uint32_t ir = c->IR;
  const uint32_t psr = c->PSR;
  recover_bus_off(c);
  uint8_t flags = sticky_;
  if (ir & FDCAN_IR_RF0L) {
    flags |= hal::can_status::rx_overflow;
    rx_dropped_++;
  }
  if (c->TXFQS & FDCAN_TXFQS_TFQF) flags |= hal::can_status::tx_full;
  if (psr & FDCAN_PSR_EW) flags |= hal::can_status::error_warning;
  if (psr & FDCAN_PSR_EP) flags |= hal::can_status::error_passive;
  const uint32_t lec = psr & FDCAN_PSR_LEC;
  if ((psr & FDCAN_PSR_BO) || (lec != 0U && lec != 7U))
    flags |= hal::can_status::bus_error;
  if (clear) {
    c->IR = FDCAN_IR_RF0L;
    sticky_ = 0;
  } else {
    // Reading PSR resets hardware LEC back to 7; preserve transient error bits
    // until a clearing poll so a non-clearing peek does not silently discard
    // them.
    sticky_ |= static_cast<uint8_t>(
        flags & (hal::can_status::bus_error | hal::can_status::rx_overflow));
  }
  return flags;
}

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
  return (regs()->PSR & (FDCAN_PSR_EW | FDCAN_PSR_EP | FDCAN_PSR_BO)) != 0U;
}

}  // namespace mucore::stm32h7

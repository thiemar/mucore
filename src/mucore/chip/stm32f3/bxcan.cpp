// Unified STM32F3 bxCAN interrupt-driven driver (DroneCAN 29-bit extended frames).
// - Hardware 32-bit mask acceptance filters routed to FIFO 0 and FIFO 1.
// - 3 TX mailboxes in chronological request order (TXFP) + automatic bus-off recovery (ABOM).
// - Optional transceiver silent/standby pin control (e.g. TJA1051T/3 S pin).
// - Optional hardware TX completion timestamp capture (via TMEIE) for GlobalTimeSync.
// - Listen-only mode and bus-error polling for standalone autobaud.
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32f3/peripherals.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/hal/platform.hpp"

#include <cstring>

namespace mucore::stm32f3 {

namespace {

BxCan* g_can = nullptr;

void can_rx0_isr() { if (g_can) g_can->on_rx_irq(0); }
void can_rx1_isr() { if (g_can) g_can->on_rx_irq(1); }
void can_tx_isr()  { if (g_can) g_can->on_tx_irq(); }

bool wait_flag(volatile uint32_t& reg, uint32_t mask, uint32_t expect)
{
    uint32_t limit = 500000U;
    while ((reg & mask) != expect) {
        if (limit-- == 0U) return false;
    }
    return true;
}

}  // namespace

BxCan::BxCan(Pin rx, Pin tx, Pin silent_pin, bool silent_active_high, uint8_t irq_priority)
    : rx_pin_(rx), tx_pin_(tx), silent_pin_(silent_pin),
      silent_active_high_(silent_active_high), irq_priority_(irq_priority)
{}

void BxCan::set_filter_bank(uint8_t bank, uint8_t fifo, uint32_t id, uint32_t mask)
{
    const uint32_t bit = 1U << bank;
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R &= ~bit;
    CAN->FS1R |= bit;   // 32-bit scale
    CAN->FM1R &= ~bit;  // mask mode
    if (fifo != 0U) CAN->FFA1R |= bit;
    else CAN->FFA1R &= ~bit;
    CAN->sFilterRegister[bank].FR1 = ((id & 0x1FFFFFFFU) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE;
    CAN->sFilterRegister[bank].FR2 = ((mask & 0x1FFFFFFFU) << CAN_RI0R_EXID_Pos) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    CAN->FA1R |= bit;
    CAN->FMR &= ~CAN_FMR_FINIT;
}

bool BxCan::init(uint32_t bitrate, bool listen_only)
{
    g_can = this;
    listen_only_ = listen_only;
    rx_ring_.clear();
    track_ts_mask_.store(0, std::memory_order_relaxed);
    tx_ts_ready_.store(false, std::memory_order_relaxed);

    // Put transceiver in silent mode while reconfiguring CAN peripheral (if wired).
    if (silent_pin_.valid()) {
        gpio::output(silent_pin_, silent_active_high_, false, gpio::Pull::none, gpio::Speed::low);
    }
    gpio::alternate(rx_pin_, gpio::Pull::up, gpio::Speed::high);
    gpio::alternate(tx_pin_, gpio::Pull::none, gpio::Speed::high);

    RCC->APB1ENR |= RCC_APB1ENR_CANEN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_CANRST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CANRST;

    can::BitTiming t{};
    if (!can::compute_bit_timing(clock::pclk1_hz(), bitrate, t)) {
        return false;
    }
    bitrate_ = bitrate;

    // Leave sleep mode and enter initialization mode.
    CAN->MCR = CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;

    // TXFP: transmit mailboxes in FIFO request order (required for DroneCAN multi-frame).
    // ABOM: automatic bus-off recovery.
    CAN->MCR = CAN_MCR_INRQ | CAN_MCR_TXFP | CAN_MCR_ABOM;
    CAN->BTR = (listen_only ? CAN_BTR_SILM : 0U) |
               ((static_cast<uint32_t>(t.ts2 - 1U)) << CAN_BTR_TS2_Pos) |
               ((static_cast<uint32_t>(t.ts1 - 1U)) << CAN_BTR_TS1_Pos) |
               (static_cast<uint32_t>(t.brp - 1U));

    // Default acceptance filter: accept all 29-bit extended data frames into FIFO 0.
    // Applications in normal mode may narrow this via set_filters().
    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R = 0U;
    CAN->FMR &= ~CAN_FMR_FINIT;
    set_filter_bank(0, 0, 0U, 0U);

    // Leave initialization mode (waits for 11 recessive bits).
    CAN->MCR &= ~CAN_MCR_INRQ;
    if (!wait_flag(CAN->MSR, CAN_MSR_INAK, 0U)) return false;

    // Release transceiver from silent mode when entering normal operation.
    if (!listen_only && silent_pin_.valid()) {
        gpio::write(silent_pin_, !silent_active_high_);
    }

    // Reset last error code to "no change" (7) so bus-error polling starts clean.
    (void)take_bus_error();

    CAN->IER = CAN_IER_FMPIE0 | CAN_IER_FMPIE1 | CAN_IER_TMEIE;
    irq::attach(USB_LP_CAN_RX0_IRQn, can_rx0_isr, irq_priority_);
    irq::attach(CAN_RX1_IRQn, can_rx1_isr, irq_priority_);
    irq::attach(USB_HP_CAN_TX_IRQn, can_tx_isr, irq_priority_);
    return true;
}

bool BxCan::set_filters(const hal::CanFilter* filters, size_t count)
{
    if (listen_only_) return false;
    if (count > max_filter_banks) return false;

    CAN->FMR |= CAN_FMR_FINIT;
    CAN->FA1R = 0U;
    CAN->FMR &= ~CAN_FMR_FINIT;

    if (filters == nullptr || count == 0U) {
        set_filter_bank(0, 0, 0U, 0U);
        return true;
    }

    for (size_t i = 0; i < count; i++) {
        set_filter_bank(static_cast<uint8_t>(i), filters[i].fifo, filters[i].id, filters[i].mask);
    }
    return true;
}

bool BxCan::receive(hal::CanFrame& out)
{
    return rx_ring_.pop(out);
}

bool BxCan::transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts)
{
    if (listen_only_) return false;
    const uint32_t tsr = CAN->TSR;
    if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0U) {
        return false;
    }
    const uint32_t mb = (tsr & CAN_TSR_CODE_Msk) >> CAN_TSR_CODE_Pos;
    if (mb > 2U) return false;

    uint32_t lo = 0;
    uint32_t hi = 0;
    const uint8_t n = len > 8U ? 8U : len;
    if (n > 0U && data != nullptr) {
        uint8_t buf[8]{};
        std::memcpy(buf, data, n);
        std::memcpy(&lo, buf, 4);
        std::memcpy(&hi, buf + 4, 4);
    }

    if (track_ts) {
        track_ts_mask_.fetch_or(static_cast<uint8_t>(1U << mb), std::memory_order_relaxed);
    } else {
        track_ts_mask_.fetch_and(static_cast<uint8_t>(~(1U << mb)), std::memory_order_relaxed);
    }

    CAN->sTxMailBox[mb].TDTR = n;
    CAN->sTxMailBox[mb].TDLR = lo;
    CAN->sTxMailBox[mb].TDHR = hi;
    CAN->sTxMailBox[mb].TIR = ((id & 0x1FFFFFFFU) << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE | CAN_TI0R_TXRQ;
    return true;
}

bool BxCan::tx_idle() const
{
    constexpr uint32_t all_empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (CAN->TSR & all_empty) == all_empty;
}

bool BxCan::take_tx_timestamp(uint64_t& ts_us)
{
    if (!tx_ts_ready_.load(std::memory_order_acquire)) return false;
    ts_us = last_tx_ts_us_;
    tx_ts_ready_.store(false, std::memory_order_release);
    return true;
}

bool BxCan::take_bus_error()
{
    const uint32_t lec = (CAN->ESR & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
    CAN->ESR = CAN_ESR_LEC_Msk;  // write 0b111 so any subsequent bus error updates LEC
    return lec != 0U && lec != 7U;
}

bool BxCan::error_warning() const
{
    return (CAN->ESR & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0U;
}

void BxCan::on_rx_irq(uint8_t fifo)
{
    volatile uint32_t& rfr = (fifo == 0U) ? CAN->RF0R : CAN->RF1R;
    const uint32_t fmp_mask = (fifo == 0U) ? CAN_RF0R_FMP0 : CAN_RF1R_FMP1;
    const uint32_t rfom_bit = (fifo == 0U) ? CAN_RF0R_RFOM0 : CAN_RF1R_RFOM1;
    const uint32_t fovr_bit = (fifo == 0U) ? CAN_RF0R_FOVR0 : CAN_RF1R_FOVR1;

    bool got_frame = false;
    while ((rfr & fmp_mask) != 0U) {
        const uint64_t now = platform::time_us();
        const uint32_t rir = CAN->sFIFOMailBox[fifo].RIR;
        const uint32_t rdtr = CAN->sFIFOMailBox[fifo].RDTR;
        const uint32_t lo = CAN->sFIFOMailBox[fifo].RDLR;
        const uint32_t hi = CAN->sFIFOMailBox[fifo].RDHR;
        rfr = rfom_bit;
        uint32_t wait = 64U;
        while ((rfr & rfom_bit) != 0U && wait-- > 0U) {
        }

        if ((rir & CAN_RI0R_IDE) != 0U && (rir & CAN_RI0R_RTR) == 0U) {
            hal::CanFrame f{};
            // RIxR packs STID[10:0] (bits 31:21) and EXID[17:0] (bits 20:3) contiguously at >> 3.
            f.id = rir >> CAN_RI0R_EXID_Pos;
            const uint8_t dlc = static_cast<uint8_t>(rdtr & CAN_RDT0R_DLC_Msk);
            f.len = dlc > 8U ? 8U : dlc;
            f.ts_us = now;
            std::memcpy(f.data, &lo, 4);
            std::memcpy(f.data + 4, &hi, 4);
            if (!rx_ring_.push(f)) {
                rx_dropped_.fetch_add(1, std::memory_order_relaxed);
            } else {
                got_frame = true;
            }
        }
    }

    if ((rfr & fovr_bit) != 0U) {
        rfr = fovr_bit;
        rx_dropped_.fetch_add(1, std::memory_order_relaxed);
    }

    if (got_frame && rx_wakeup_ != nullptr) {
        rx_wakeup_();
    }
}

void BxCan::on_tx_irq()
{
    const uint64_t now = platform::time_us();
    const uint32_t tsr = CAN->TSR;
    uint32_t clear_bits = 0;

    static constexpr uint32_t rqcp_bits[3] = {CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2};
    static constexpr uint32_t txok_bits[3] = {CAN_TSR_TXOK0, CAN_TSR_TXOK1, CAN_TSR_TXOK2};

    for (uint8_t mb = 0; mb < 3U; mb++) {
        if ((tsr & rqcp_bits[mb]) != 0U) {
            clear_bits |= rqcp_bits[mb];
            const uint8_t mask = static_cast<uint8_t>(1U << mb);
            if ((track_ts_mask_.fetch_and(static_cast<uint8_t>(~mask), std::memory_order_relaxed) & mask) != 0U &&
                (tsr & txok_bits[mb]) != 0U) {
                last_tx_ts_us_ = now;
                tx_ts_ready_.store(true, std::memory_order_release);
            }
        }
    }

    if (clear_bits != 0U) {
        CAN->TSR = clear_bits;
        if (rx_wakeup_ != nullptr) {
            rx_wakeup_();
        }
    }
}

}  // namespace mucore::stm32f3

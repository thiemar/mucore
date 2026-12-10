// ESP32-C3 open Wi-Fi MAC DMA driver (register map verified against
// esp-pacs/esp32c3 WIFI peripheral @ 0x60033000 & esp32-open-mac).
#include "mucore/chip/esp32c3/wifi_mac.hpp"

#include <cstdint>
#include <cstring>

#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/phy.hpp"
#include "mucore/hal/platform.hpp"
#include "soc/interrupts.h"
#include "soc/syscon_reg.h"

namespace mucore::esp32c3 {

namespace {

// ESP32-C3 Wi-Fi MAC MMIO registers (base 0x60033000).
constexpr uint32_t kWifiBase = 0x60033000U;

// Filter banks: bank 0 = BSSID, bank 1 = RA; 4 interfaces per bank.
constexpr uint32_t kFilterBankStride = 0x40U;
constexpr uint32_t filter_addr_lo(uint32_t bank, uint32_t iface) {
  return kWifiBase + bank * kFilterBankStride + iface * 8U + 0x00U;
}
constexpr uint32_t filter_addr_hi(uint32_t bank, uint32_t iface) {
  return kWifiBase + bank * kFilterBankStride + iface * 8U + 0x04U;
}
constexpr uint32_t filter_mask_lo(uint32_t bank, uint32_t iface) {
  return kWifiBase + bank * kFilterBankStride + 0x20U + iface * 8U + 0x00U;
}
constexpr uint32_t filter_mask_hi(uint32_t bank, uint32_t iface) {
  return kWifiBase + bank * kFilterBankStride + 0x20U + iface * 8U + 0x04U;
}
constexpr uint32_t kFilterEnableBit = (1U << 16);

// RX control and DMA list registers.
constexpr uint32_t kRxCtrlReg = kWifiBase + 0x084U;
constexpr uint32_t kRxDescrReloadBit = (1U << 0);
constexpr uint32_t kRxEnableBit = (1U << 31);
constexpr uint32_t kRxDescrBaseReg = kWifiBase + 0x088U;
constexpr uint32_t kRxDescrNextReg = kWifiBase + 0x08CU;
constexpr uint32_t kRxDescrLastReg = kWifiBase + 0x090U;

// Per-interface RX filter controls.
constexpr uint32_t filter_ctrl_reg(uint32_t iface) {
  return kWifiBase + 0x0D8U + iface * 4U;
}
constexpr uint32_t kFilterBlockUnicast = (1U << 0);
constexpr uint32_t kFilterBssidCheck = (1U << 1);
constexpr uint32_t kFilterBlockMulticast = (1U << 2);
constexpr uint32_t kFilterScanMode = (1U << 4);
constexpr uint32_t kFilterDataAndMgmt = (1U << 8);

constexpr uint32_t rx_ctrl_filter_reg(uint32_t iface) {
  return kWifiBase + 0x100U + iface * 4U;
}

// Hardware crypto control (disabled here; software/HW-AES CCMP is used).
constexpr uint32_t kCryptoGeneralCtrlReg = kWifiBase + 0x814U;

// MAC interrupt status and clear registers.
constexpr uint32_t kMacIntStatusReg = kWifiBase + 0xC3CU;
constexpr uint32_t kMacIntClearReg = kWifiBase + 0xC40U;
constexpr uint32_t kMacIntRxMask = 0x00100024U;
constexpr uint32_t kMacIntTxDoneBit = 0x00000080U;
constexpr uint32_t kMacIntTxCollisionBit = 0x00000100U;
constexpr uint32_t kMacIntTxTimeoutBit = 0x00080000U;
constexpr uint32_t kMacIntTxMask =
    kMacIntTxDoneBit | kMacIntTxCollisionBit | kMacIntTxTimeoutBit;

// MAC state / power control.
constexpr uint32_t kMacCtrlReg = kWifiBase + 0xCA0U;
constexpr uint32_t kMacCtrlInitMask = 0xFF00EFFFU;
constexpr uint32_t kMacCtrlReadyMask = 0x00006000U;

// TX queue completion / error status & clear (slot bit b maps to HW slot 4 -
// b).
constexpr uint32_t kTxErrorClearReg = kWifiBase + 0xCA4U;
constexpr uint32_t kTxErrorStatusReg = kWifiBase + 0xCA8U;
constexpr uint32_t kTxCompleteClearReg = kWifiBase + 0xCACU;
constexpr uint32_t kTxCompleteStatusReg = kWifiBase + 0xCB0U;

// Hardware TX slot 4 (BestEffort/Voice high-priority slot; TXQ_STATE bit 0).
constexpr uint32_t kTxSlot = 4U;
constexpr uint32_t kTxSlotBit = (1U << (4U - kTxSlot));  // bit 0
constexpr uint32_t kTxSlotStride = 0x4CU;                // ESP32-C3 stride

constexpr uint32_t tx_slot_cfg_reg(uint32_t slot) {
  return kWifiBase + 0xCE4U + slot * 8U;
}
constexpr uint32_t tx_slot_plcp0_reg(uint32_t slot) {
  return kWifiBase + 0xCE8U + slot * 8U;
}
constexpr uint32_t tx_slot_plcp1_reg(uint32_t slot) {
  return kWifiBase + 0x11C8U + slot * kTxSlotStride;
}
constexpr uint32_t tx_slot_ht_sig_reg(uint32_t slot) {
  return kWifiBase + 0x11D0U + slot * kTxSlotStride;
}
constexpr uint32_t tx_slot_ht_unk_reg(uint32_t slot) {
  return kWifiBase + 0x11E0U + slot * kTxSlotStride;
}
constexpr uint32_t tx_slot_plcp2_reg(uint32_t slot) {
  return kWifiBase + 0x11E4U + slot * kTxSlotStride;
}
constexpr uint32_t tx_slot_duration_reg(uint32_t slot) {
  return kWifiBase + 0x11E8U + slot * kTxSlotStride;
}
constexpr uint32_t tx_slot_pmd_reg(uint32_t slot) {
  return kWifiBase + 0x11F0U + slot * kTxSlotStride;
}

constexpr uint32_t kPlcp0DmaAddrMask = 0x000FFFFFU;
constexpr uint32_t kPlcp0WaitAckBit = (1U << 24);
constexpr uint32_t kPlcp0SlotValidBit = (1U << 30);
constexpr uint32_t kPlcp0SlotEnabledBit = (1U << 31);

constexpr uint32_t kPlcp1Is80211nBit = (1U << 25);
constexpr uint32_t kPlcp1BandwidthBit = (1U << 28);

constexpr uint32_t kPlcp2EnableBit = (1U << 5);

// DMA descriptor flags (ESP32 lldesc_t layout).
constexpr uint32_t kDmaSizeMask = 0x00000FFFU;
constexpr uint32_t kDmaLenShift = 12U;
constexpr uint32_t kDmaLenMask = 0x00FFF000U;
constexpr uint32_t kDmaSucEofBit = (1U << 30);
constexpr uint32_t kDmaOwnerBit = (1U << 31);  // 1 = DMA owns, 0 = CPU owns

// ESP32-C3 hardware prepends a 48-byte (12-word) wifi_pkt_rx_ctrl_t header
// ahead of every received MPDU in the DMA buffer.
constexpr size_t kEsp32c3RxCtrlBytes = 48U;

WifiMac* g_wifi_mac = nullptr;

void wifi_mac_isr() {
  if (g_wifi_mac != nullptr) g_wifi_mac->on_irq();
}

void write_filter_addr(uint32_t bank, uint32_t iface, const uint8_t addr[6],
                       const uint8_t mask[6], bool enable) {
  uint32_t alo = 0;
  uint16_t ahi = 0;
  uint32_t mlo = 0;
  uint16_t mhi = 0;
  std::memcpy(&alo, addr, 4U);
  std::memcpy(&ahi, addr + 4U, 2U);
  std::memcpy(&mlo, mask, 4U);
  std::memcpy(&mhi, mask + 4U, 2U);
  mmio::write(filter_addr_lo(bank, iface), alo);
  mmio::write(filter_addr_hi(bank, iface), ahi);
  mmio::write(filter_mask_lo(bank, iface), mlo);
  mmio::write(filter_mask_hi(bank, iface),
              static_cast<uint32_t>(mhi) | (enable ? kFilterEnableBit : 0U));
}

}  // namespace

WifiMac::WifiMac(hal::FlashStorage* phy_cal_flash, int8_t max_tx_power_qdbm,
                 uint8_t irq_priority)
    : phy_cal_flash_(phy_cal_flash),
      max_tx_power_qdbm_(max_tx_power_qdbm),
      irq_priority_(irq_priority) {}

void WifiMac::reset_mac() {
  mmio::set_bits(SYSCON_WIFI_RST_EN_REG, SYSTEM_WIFIMAC_RST);
  __asm volatile("fence rw, rw" ::: "memory");
  mmio::clear_bits(SYSCON_WIFI_RST_EN_REG, SYSTEM_WIFIMAC_RST);
  mmio::clear_bits(kRxCtrlReg, kRxEnableBit);
}

void WifiMac::set_mac_state(bool active) {
  if (!active) {
    uint32_t wait = 100000U;
    while ((mmio::read(kMacCtrlReg) & kMacCtrlReadyMask) != 0U && wait-- > 0U) {
    }
    mmio::set_bits(kMacCtrlReg, ~kMacCtrlInitMask);
    wait = 100000U;
    while ((mmio::read(kMacCtrlReg) & kMacCtrlReadyMask) != 0U && wait-- > 0U) {
    }
  } else {
    mmio::clear_bits(kMacCtrlReg, ~kMacCtrlInitMask);
  }
}

void WifiMac::reload_rx_descriptors() {
  mmio::set_bits(kRxCtrlReg, kRxDescrReloadBit);
  uint32_t wait = 100000U;
  while ((mmio::read(kRxCtrlReg) & kRxDescrReloadBit) != 0U && wait-- > 0U) {
  }
}

void WifiMac::init_rx_dma() {
  for (size_t i = 0; i < kRxDmaCount; i++) {
    rx_descs_[i].flags =
        (static_cast<uint32_t>(kRxDmaBufBytes) & kDmaSizeMask) | kDmaOwnerBit;
    rx_descs_[i].buf = reinterpret_cast<uintptr_t>(rx_dma_bufs_[i]);
    rx_descs_[i].next = (i + 1U < kRxDmaCount)
                            ? static_cast<uint32_t>(reinterpret_cast<uintptr_t>(
                                  &rx_descs_[i + 1U]))
                            : 0U;
  }
  rx_head_ = &rx_descs_[0];
  rx_tail_ = &rx_descs_[kRxDmaCount - 1U];
  __asm volatile("fence rw, rw" ::: "memory");
  mmio::write(kRxDescrBaseReg,
              static_cast<uint32_t>(reinterpret_cast<uintptr_t>(rx_head_)));
  reload_rx_descriptors();
}

bool WifiMac::open(const uint8_t mac_addr[6]) {
  if (open_) close();
  g_wifi_mac = this;

  if (mac_addr != nullptr) {
    std::memcpy(mac_addr_, mac_addr, 6U);
  } else {
    (void)platform::unique_id(mac_addr_, sizeof(mac_addr_));
  }

  if (!phy::init(phy_cal_flash_, max_tx_power_qdbm_)) {
    return false;
  }

  rx_ring_.clear();
  tx_ring_.clear();
  tx_in_flight_.store(false, std::memory_order_relaxed);
  tx_since_pwctrl_.store(0U, std::memory_order_relaxed);
  rx_dropped_.store(0U, std::memory_order_relaxed);
  tx_done_.store(0U, std::memory_order_relaxed);
  tx_fail_.store(0U, std::memory_order_relaxed);

  reset_mac();
  set_mac_state(true);

  // Disable hardware crypto slots (WPA2 AES-CCMP runs in software using the
  // dedicated ESP32-C3 HW AES-128 block accelerator).
  mmio::write(kCryptoGeneralCtrlReg, 0U);

  // Clear all 4 interfaces' filters, then program interface 0 RA = our MAC.
  constexpr uint8_t kZeroMac[6] = {0, 0, 0, 0, 0, 0};
  constexpr uint8_t kExactMask[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  for (uint32_t iface = 0; iface < 4U; iface++) {
    write_filter_addr(0U, iface, kZeroMac, kZeroMac, false);
    write_filter_addr(1U, iface, kZeroMac, kZeroMac, false);
    mmio::write(filter_ctrl_reg(iface), kFilterBlockUnicast |
                                            kFilterBssidCheck |
                                            kFilterBlockMulticast);
    mmio::write(rx_ctrl_filter_reg(iface), 0U);
  }
  write_filter_addr(1U, 0U, mac_addr_, kExactMask, true);
  // Start with BSSID check off and beacon reception enabled for scanning.
  mmio::write(filter_ctrl_reg(0U), kFilterBlockUnicast | kFilterScanMode);

  // Clear all pending TX slot status/error bits and MAC interrupts.
  mmio::write(kTxCompleteClearReg, 0x1FU);
  mmio::write(kTxErrorClearReg, 0x001F001FU);
  mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
  const uint32_t pending = mmio::read(kMacIntStatusReg);
  mmio::write(kMacIntClearReg, pending);

  // Tune initial channel and start RX DMA ring.
  channel_ = 1U;
  (void)set_channel(1U, 0U);
  init_rx_dma();
  mmio::set_bits(kRxCtrlReg, kRxEnableBit);

  irq::attach(ETS_WIFI_MAC_INTR_SOURCE, wifi_mac_isr, irq_priority_);
  open_ = true;
  return true;
}

void WifiMac::close() {
  if (!open_) return;
  irq::disable(ETS_WIFI_MAC_INTR_SOURCE);
  mmio::clear_bits(kRxCtrlReg, kRxEnableBit);
  mmio::write(kRxDescrBaseReg, 0U);
  reload_rx_descriptors();
  mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
  set_mac_state(false);
  phy::deinit();
  open_ = false;
}

bool WifiMac::set_channel(uint8_t channel, uint8_t secondary) {
  if (channel < 1U || channel > 14U || secondary > 2U) return false;
  bool ok = false;
  irq::with_ceiling(irq_priority_, [&]() {
    set_mac_state(false);
    ok = phy::set_channel(channel, secondary);
    phy::disable_agc();
    set_mac_state(true);
    phy::enable_agc();
    if (ok) channel_ = channel;
  });
  return ok;
}

void WifiMac::set_bssid_filter(const uint8_t bssid[6], bool enable) {
  if (!open_) return;
  constexpr uint8_t kZeroMac[6] = {0, 0, 0, 0, 0, 0};
  constexpr uint8_t kExactMask[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  irq::with_ceiling(irq_priority_, [&]() {
    if (enable && bssid != nullptr) {
      write_filter_addr(0U, 0U, bssid, kExactMask, true);
      mmio::set_bits(filter_ctrl_reg(0U), kFilterBssidCheck);
    } else {
      write_filter_addr(0U, 0U, kZeroMac, kZeroMac, false);
      mmio::clear_bits(filter_ctrl_reg(0U), kFilterBssidCheck);
    }
  });
}

void WifiMac::set_scan_filter(bool beacons, bool mgmt_and_data) {
  if (!open_) return;
  irq::with_ceiling(irq_priority_, [&]() {
    uint32_t v = mmio::read(filter_ctrl_reg(0U));
    v &= ~(kFilterScanMode | kFilterDataAndMgmt);
    if (beacons) v |= kFilterScanMode;
    if (mgmt_and_data) v |= kFilterDataAndMgmt;
    mmio::write(filter_ctrl_reg(0U), v);
  });
}

void WifiMac::start_tx_slot(const TxPacket& pkt) {
  // Copy MPDU into dedicated active TX DRAM buffer; hardware appends 4-byte
  // FCS.
  std::memcpy(tx_active_buf_, pkt.data, pkt.len);
  const uint32_t frame_len = static_cast<uint32_t>(pkt.len) + 4U;

  tx_desc_.flags = (frame_len & kDmaSizeMask) |
                   ((frame_len << kDmaLenShift) & kDmaLenMask) | kDmaSucEofBit |
                   kDmaOwnerBit;
  tx_desc_.buf =
      static_cast<uint32_t>(reinterpret_cast<uintptr_t>(tx_active_buf_));
  tx_desc_.next = 0U;
  __asm volatile("fence rw, rw" ::: "memory");

  const uint16_t dur = static_cast<uint16_t>(pkt.data[2]) |
                       (static_cast<uint16_t>(pkt.data[3]) << 8);
  const bool is_unicast = (pkt.data[4] & 0x01U) == 0U;
  const bool ack = pkt.wait_for_ack && is_unicast;

  // Channel access: timeout=10, backoff=7 slots, AIFSN=2 (Voice/mgmt).
  mmio::write(tx_slot_cfg_reg(kTxSlot),
              (10U & 0xFFFU) | ((7U & 0x3FFU) << 12) | ((2U & 0xFU) << 24));

  const uint32_t desc_addr =
      static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&tx_desc_)) &
      kPlcp0DmaAddrMask;
  const uint32_t plcp0 = desc_addr | (ack ? kPlcp0WaitAckBit : 0U);
  mmio::write(tx_slot_plcp0_reg(kTxSlot), plcp0);

  const uint8_t hw_rate = static_cast<uint8_t>(pkt.rate);
  const bool ht = hal::is_ht_rate(pkt.rate);
  const uint32_t plcp1 = (frame_len & 0xFFFU) |
                         ((static_cast<uint32_t>(hw_rate) & 0x1FU) << 12) |
                         (ht ? kPlcp1Is80211nBit : 0U) | kPlcp1BandwidthBit;
  mmio::write(tx_slot_plcp1_reg(kTxSlot), plcp1);
  mmio::write(tx_slot_plcp2_reg(kTxSlot), kPlcp2EnableBit);
  mmio::write(tx_slot_duration_reg(kTxSlot),
              static_cast<uint32_t>(dur) | (static_cast<uint32_t>(dur) << 16));

  if (ht) {
    const uint32_t mcs = static_cast<uint32_t>(hw_rate - 0x10U) & 0x7U;
    mmio::write(tx_slot_ht_sig_reg(kTxSlot),
                mcs | ((frame_len & 0xFFFFU) << 8) | (0x7U << 24));
    mmio::write(tx_slot_ht_unk_reg(kTxSlot), frame_len | 0x50000U);
  }

  tx_in_flight_.store(true, std::memory_order_release);
  __asm volatile("fence rw, rw" ::: "memory");
  mmio::write(tx_slot_plcp0_reg(kTxSlot),
              plcp0 | kPlcp0SlotValidBit | kPlcp0SlotEnabledBit);
}

void WifiMac::kick_tx() {
  if (tx_in_flight_.load(std::memory_order_acquire)) return;
  TxPacket pkt{};
  if (tx_ring_.pop(pkt)) {
    start_tx_slot(pkt);
  }
}

bool WifiMac::transmit(const uint8_t* mpdu, size_t len, hal::WifiTxRate rate,
                       bool wait_for_ack) {
  if (!open_ || mpdu == nullptr || len < 10U || len > max_mpdu_bytes) {
    return false;
  }
  TxPacket pkt{};
  pkt.len = static_cast<uint16_t>(len);
  pkt.rate = rate;
  pkt.wait_for_ack = wait_for_ack;
  std::memcpy(pkt.data, mpdu, len);

  bool ok = false;
  irq::with_ceiling(irq_priority_, [&]() {
    if (!tx_in_flight_.load(std::memory_order_acquire) && tx_ring_.empty()) {
      start_tx_slot(pkt);
      ok = true;
    } else {
      ok = tx_ring_.push(pkt);
    }
  });
  return ok;
}

size_t WifiMac::receive(uint8_t* out, size_t max_len, hal::WifiRxMeta& meta) {
  if (!open_ || out == nullptr || max_len == 0U) return 0U;
  RxPacket pkt{};
  if (!rx_ring_.pop(pkt)) return 0U;
  meta = pkt.meta;
  const size_t n = pkt.len < max_len ? pkt.len : max_len;
  std::memcpy(out, pkt.data, n);
  return n;
}

void WifiMac::poll() {
  if (!open_) return;
  phy::track_pll();
  if (tx_since_pwctrl_.load(std::memory_order_relaxed) >= 4U) {
    tx_since_pwctrl_.store(0U, std::memory_order_relaxed);
    phy::tx_pwctrl_step();
  }
}

void WifiMac::drain_rx_dma(bool& wake) {
  while (rx_head_ != nullptr) {
    const uint32_t flags = rx_head_->flags;
    if ((flags & kDmaSucEofBit) == 0U || (flags & kDmaOwnerBit) != 0U) {
      break;
    }
    DmaDesc* desc = rx_head_;
    DmaDesc* next = reinterpret_cast<DmaDesc*>(desc->next);
    const size_t dma_len = (flags & kDmaLenMask) >> kDmaLenShift;

    if (dma_len > kEsp32c3RxCtrlBytes && dma_len <= kRxDmaBufBytes) {
      const auto* buf = reinterpret_cast<const uint8_t*>(desc->buf);
      uint32_t w[12]{};
      std::memcpy(w, buf, kEsp32c3RxCtrlBytes);

      const uint32_t sig_len = w[11] & 0xFFFU;
      const uint8_t rx_state = static_cast<uint8_t>((w[11] >> 24) & 0xFFU);
      const size_t padded_mpdu = dma_len - kEsp32c3RxCtrlBytes;
      // Hardware pads DMA length to 4-byte boundary and strips FCS/trailer;
      // compute exact unpadded MPDU length matching esp-wifi-hal.
      size_t mpdu_len = padded_mpdu;
      if (sig_len >= padded_mpdu) {
        const size_t delta = sig_len - padded_mpdu;
        const size_t trailer =
            ((delta & 3U) == 0U) ? delta : ((delta & ~3U) + 4U);
        if (sig_len > trailer) {
          mpdu_len = sig_len - trailer;
        }
      } else if (sig_len > 4U) {
        mpdu_len = sig_len - 4U;
      }

      if (rx_state == 0U && mpdu_len >= 10U && mpdu_len <= max_mpdu_bytes) {
        RxPacket pkt{};
        pkt.meta.timestamp_us = platform::time_us();
        pkt.meta.rssi_dbm = static_cast<int8_t>(w[0] & 0xFFU);
        pkt.meta.rate = static_cast<uint8_t>((w[0] >> 8) & 0x1FU);
        pkt.meta.sig_mode = static_cast<uint8_t>((w[0] >> 14) & 0x3U);
        pkt.meta.mcs = static_cast<uint8_t>(w[1] & 0x7FU);
        pkt.meta.channel = static_cast<uint8_t>((w[2] >> 16) & 0xFU);
        pkt.meta.noise_floor_dbm = static_cast<int8_t>(w[5] & 0xFFU);
        pkt.meta.rx_state = rx_state;
        pkt.len = static_cast<uint16_t>(mpdu_len);
        std::memcpy(pkt.data, buf + kEsp32c3RxCtrlBytes, mpdu_len);
        if (rx_ring_.push(pkt)) {
          wake = true;
        } else {
          rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
        }
      }
    }

    // Recycle descriptor to the tail of the hardware RX DMA chain.
    desc->flags =
        (static_cast<uint32_t>(kRxDmaBufBytes) & kDmaSizeMask) | kDmaOwnerBit;
    desc->next = 0U;
    __asm volatile("fence rw, rw" ::: "memory");

    if (next != nullptr) {
      rx_head_ = next;
      rx_tail_->next = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(desc));
      rx_tail_ = desc;
      mmio::write(kRxDescrBaseReg,
                  static_cast<uint32_t>(reinterpret_cast<uintptr_t>(rx_head_)));
      reload_rx_descriptors();
    } else {
      rx_head_ = desc;
      rx_tail_ = desc;
      mmio::write(kRxDescrBaseReg,
                  static_cast<uint32_t>(reinterpret_cast<uintptr_t>(rx_head_)));
      reload_rx_descriptors();
      break;
    }
  }
}

void WifiMac::handle_tx_irq(uint32_t cause, bool& wake) {
  bool finished = false;
  bool ok = false;

  if ((cause & kMacIntTxDoneBit) != 0U) {
    const uint32_t st = mmio::read(kTxCompleteStatusReg);
    if ((st & kTxSlotBit) != 0U) {
      mmio::write(kTxCompleteClearReg, kTxSlotBit);
      const uint32_t pmd = mmio::read(tx_slot_pmd_reg(kTxSlot));
      const uint32_t err = (pmd >> 12) & 0xFU;
      ok = (err == 0U);
      finished = true;
    }
  }
  if ((cause & (kMacIntTxTimeoutBit | kMacIntTxCollisionBit)) != 0U) {
    const uint32_t err_st = mmio::read(kTxErrorStatusReg);
    const uint32_t clear_mask = err_st & (kTxSlotBit | (kTxSlotBit << 16));
    if (clear_mask != 0U) {
      mmio::write(kTxErrorClearReg, clear_mask);
      ok = false;
      finished = true;
    }
  }

  if (finished) {
    mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
    tx_in_flight_.store(false, std::memory_order_release);
    if (ok) {
      tx_done_.fetch_add(1U, std::memory_order_relaxed);
      tx_since_pwctrl_.fetch_add(1U, std::memory_order_relaxed);
    } else {
      tx_fail_.fetch_add(1U, std::memory_order_relaxed);
    }
    kick_tx();
    wake = true;
  }
}

void WifiMac::on_irq() {
  const uint32_t cause = mmio::read(kMacIntStatusReg);
  if (cause == 0U) return;
  mmio::write(kMacIntClearReg, cause);

  bool wake = false;
  if ((cause & kMacIntRxMask) != 0U) {
    drain_rx_dma(wake);
  }
  if ((cause & kMacIntTxMask) != 0U) {
    handle_tx_irq(cause, wake);
  }
  if (wake && wakeup_ != nullptr) {
    wakeup_();
  }
}

}  // namespace mucore::esp32c3

// ESP32-C3 open Wi-Fi MAC DMA driver (register map verified against
// esp-pacs/esp32c3 WIFI peripheral @ 0x60033000 & esp32-open-mac).
#include "mucore/chip/esp32c3/wifi_mac.hpp"

#include <atomic>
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
constexpr uint32_t kRxBufCfgReg = kWifiBase + 0x080U;
constexpr uint32_t kRxCtrlReg = kWifiBase + 0x084U;
constexpr uint32_t kRxDescrReloadBit = (1U << 0);
constexpr uint32_t kRxEnableBit = (1U << 31);
constexpr uint32_t kRxDescrBaseReg = kWifiBase + 0x088U;
constexpr uint32_t kRxDescrNextReg = kWifiBase + 0x08CU;
constexpr uint32_t kRxDescrLastReg = kWifiBase + 0x090U;
constexpr uint32_t kRxPolicyCtrlReg = kWifiBase + 0x09CU;

// Per-interface RX filter controls.
constexpr uint32_t filter_ctrl_reg(uint32_t iface) {
  return kWifiBase + 0x0D8U + iface * 4U;
}
constexpr uint32_t kFilterBlockUnicast = (1U << 0);
constexpr uint32_t kFilterBssidCheck = (1U << 1);
constexpr uint32_t kFilterBlockMulticast = (1U << 2);
constexpr uint32_t kFilterScanMode = (1U << 4);
constexpr uint32_t kFilterDataAndMgmt = (1U << 8);
constexpr uint32_t kFilterPolicyMask = 0x00000917U;

constexpr uint32_t rx_ctrl_filter_reg(uint32_t iface) {
  return kWifiBase + 0x100U + iface * 4U;
}

// Hardware crypto control (key slots stay disabled; software/HW-AES CCMP).
constexpr uint32_t kCryptoIface0CtrlReg = kWifiBase + 0x800U;
constexpr uint32_t kCryptoIface1CtrlReg = kWifiBase + 0x804U;
constexpr uint32_t kCryptoIface2CtrlReg = kWifiBase + 0x808U;
constexpr uint32_t kCryptoIface3CtrlReg = kWifiBase + 0x80CU;
constexpr uint32_t kCryptoKeySlotStateReg = kWifiBase + 0x810U;
constexpr uint32_t kCryptoGeneralCtrlReg = kWifiBase + 0x814U;
constexpr uint32_t kCryptoAuxCtrlReg = kWifiBase + 0x840U;

// MAC interrupt enable, status, and clear registers.
constexpr uint32_t kMacIntEnableReg = kWifiBase + 0xC34U;
constexpr uint32_t kMacIntStatusReg = kWifiBase + 0xC3CU;
constexpr uint32_t kMacIntClearReg = kWifiBase + 0xC40U;
constexpr uint32_t kMacIntEnableMask = 0x19A849E0U;
constexpr uint32_t kMacIntRxMask = 0x01204060U;
constexpr uint32_t kMacIntTxDoneBit = 0x00000080U;
constexpr uint32_t kMacIntTxCollisionBit = 0x00000100U;
constexpr uint32_t kMacIntTxTimeoutBit = 0x00080000U;
constexpr uint32_t kMacIntTxMask =
    kMacIntTxDoneBit | kMacIntTxCollisionBit | kMacIntTxTimeoutBit;

// MAC state / power control & init handshake.
constexpr uint32_t kMacCtrlReg = kWifiBase + 0xCA0U;
constexpr uint32_t kMacCtrlInitMask = 0xFF00EFFFU;
constexpr uint32_t kMacCtrlReadyMask = 0x00006000U;
constexpr uint32_t kMacInitHandshakeReg = kWifiBase + 0xD14U;

// MAC DMA upper address prefix (0x3FC00000 for ESP32-C3 DRAM).
constexpr uint32_t kMacDmaCfg0Reg = kWifiBase + 0xC5CU;
constexpr uint32_t kMacDmaCfg1Reg = kWifiBase + 0xC60U;
constexpr uint32_t kMacDmaAddrHighReg = kWifiBase + 0xC64U;
constexpr uint32_t kEsp32c3DramBaseHigh = 0x3FC00000U;

// MAC timer / coex registers (base 0x60035000).
constexpr uint32_t kWifiPwrBase = 0x60035000U;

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
constexpr uint32_t tx_slot_pti_reg(uint32_t slot) {
  return kWifiBase + 0x11CCU + slot * kTxSlotStride;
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
constexpr uint32_t kPlcp0BaseBit = (1U << 21);
constexpr uint32_t kPlcp0WaitAckBit = (1U << 24);
constexpr uint32_t kPlcp0SlotValidBit = (1U << 30);
constexpr uint32_t kPlcp0SlotEnabledBit = (1U << 31);

constexpr uint32_t kPlcp1Is80211nBit = (1U << 25);

constexpr uint32_t kPlcp2EnableBit = (1U << 5);

// DMA descriptor flags (ESP32 lldesc_t layout).
constexpr uint32_t kDmaSizeMask = 0x00000FFFU;
constexpr uint32_t kDmaLenShift = 12U;
constexpr uint32_t kDmaLenMask = 0x00FFF000U;
constexpr uint32_t kDmaSucEofBit = (1U << 30);
constexpr uint32_t kDmaOwnerBit = (1U << 31);  // 1 = DMA owns, 0 = CPU owns

// ESP32-C3 Wi-Fi RX DMA requires both size[11:0] and len[23:12] to be seeded
// with the available buffer capacity when handing a descriptor to hardware.
constexpr uint32_t kRxDescReadyFlags =
    (static_cast<uint32_t>(WifiMac::kRxDmaBufBytes) & kDmaSizeMask) |
    ((static_cast<uint32_t>(WifiMac::kRxDmaBufBytes) << kDmaLenShift) &
     kDmaLenMask) |
    kDmaOwnerBit;

// ESP32-C3 hardware prepends a 48-byte (12-word) wifi_pkt_rx_ctrl_t header
// ahead of every received MPDU in the DMA buffer.
constexpr size_t kEsp32c3RxCtrlBytes = 48U;

// FCS (4 bytes) plus the longest cipher trailer (TKIP MIC + ICV, 12 bytes).
constexpr size_t kMaxRxTrailerBytes = 16U;

// An associated station hears a beacon every 102.4 ms, so 2 s without a frame
// means a stalled chain or an empty channel. It is well inside WifiSta's 5 s
// beacon timeout, so a stall need not cost the link.
constexpr uint64_t kRxStallUs = 2000000ULL;

// Longest wait for the hardware to report on one transmission. The longest
// frame at 1 Mbit/s takes 13 ms; the rest is for a busy channel.
constexpr uint64_t kTxStallUs = 100000ULL;

constexpr uint32_t kCloseFlushUs = 20000U;
constexpr uint32_t kCloseFlushStepUs = 50U;

WifiMac* g_wifi_mac = nullptr;

// Order normal-memory accesses against the DMA engine's (fence rw, rw).
inline void dma_fence() { std::atomic_thread_fence(std::memory_order_seq_cst); }

// Address of a DRAM object as the DMA engine sees it.
inline uint32_t bus_addr(const void* p) {
  return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p));
}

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
  dma_fence();
  mmio::clear_bits(SYSCON_WIFI_RST_EN_REG, SYSTEM_WIFIMAC_RST);
  mmio::clear_bits(kRxCtrlReg, kRxEnableBit);
}

void WifiMac::set_mac_state(bool active) {
  if (!active) {
    mmio::set_bits(kMacCtrlReg, ~kMacCtrlInitMask);
    platform::delay_us(20U);
    uint32_t wait = 100000U;
    while ((mmio::read(kMacCtrlReg) & kMacCtrlReadyMask) != 0U && wait-- > 0U) {
    }
    platform::delay_us(5U);
  } else {
    mmio::clear_bits(kMacCtrlReg, ~kMacCtrlInitMask);
  }
}

void WifiMac::init_mac_hw() {
  // MAC hardware initialization handshake (ESP32-C3 Wi-Fi MAC block).
  mmio::set_bits(kMacInitHandshakeReg, (1U << 1));
  uint32_t wait = 100000U;
  while ((mmio::read(kMacInitHandshakeReg) & 1U) == 0U && wait-- > 0U) {
  }

  // Mask and clear all MAC interrupts while programming hardware blocks.
  mmio::write(kMacIntEnableReg, 0U);
  mmio::write(kMacIntClearReg, 0xFFFFFFFFU);

  // TX/RX core engine timing, IFS, and control-frame baseline registers.
  mmio::set_bits(kWifiBase + 0xC6CU, 0x8080A100U);
  for (uint32_t iface = 0; iface < 4U; iface++) {
    mmio::set_bits(filter_ctrl_reg(iface), 0x00000060U);
  }
  mmio::set_bits(kWifiBase + 0xC74U, 0x00000008U);
  for (uint32_t iface = 0; iface < 4U; iface++) {
    mmio::clear_bits(rx_ctrl_filter_reg(iface), 0xFFFF0000U);
  }
  mmio::set_bits(rx_ctrl_filter_reg(0U), 0x05000000U);
  mmio::set_bits(rx_ctrl_filter_reg(1U), 0x05000000U);

  mmio::set_bits(kWifiBase + 0xC6CU, 0x00000200U);
  mmio::clear_bits(kWifiBase + 0x114U, 0x000000F0U);
  mmio::set_bits(kWifiBase + 0x118U, 0x80000000U);
  mmio::write(kWifiBase + 0x118U,
              (mmio::read(kWifiBase + 0x118U) & 0xF00FFFFFU) | 0x01B00000U);
  mmio::set_bits(kWifiBase + 0xC78U, 0x00000003U);
  mmio::write(kWifiBase + 0xC10U,
              (mmio::read(kWifiBase + 0xC10U) & 0xFFFFF000U) | 0xC00000F0U);
  mmio::write(kWifiBase + 0xC14U,
              (mmio::read(kWifiBase + 0xC14U) & 0xFFFFF000U) | 0x000000F0U);
  mmio::write(kWifiBase + 0xC18U,
              (mmio::read(kWifiBase + 0xC18U) & 0xFFFFF000U) | 0x000000F0U);
  mmio::write(kWifiBase + 0xC94U,
              (mmio::read(kWifiBase + 0xC94U) & ~0x000000F0U) | 0x00000040U);
  mmio::set_bits(kWifiBase + 0xC54U, 0xFFFF0000U);
  mmio::clear_bits(kWifiBase + 0xC88U, 0x0F000000U);
  mmio::set_bits(kWifiBase + 0x2B8U, 0x00000002U);
  mmio::clear_bits(kRxCtrlReg, kRxEnableBit);

  // Configure DMA descriptor FIFO thresholds and upper DRAM address prefix
  // (0x3FC00000) used to expand 20-bit TX PLCP0 and RX last-descriptor offsets.
  mmio::write(kMacDmaCfg0Reg,
              (mmio::read(kMacDmaCfg0Reg) & 0xFFF00000U) | 0x000E0000U);
  mmio::write(kMacDmaCfg1Reg,
              (mmio::read(kMacDmaCfg1Reg) & 0xFFF00000U) | 0x00080000U);
  mmio::write(
      kMacDmaAddrHighReg,
      (mmio::read(kMacDmaAddrHighReg) & 0x000FFFFFU) | kEsp32c3DramBaseHigh);
  mmio::clear_bits(kRxBufCfgReg, 0x000000FFU);

  // RX frame-classification table (ARP/IP/EAPOL/DHCP priority match entries).
  mmio::write(kWifiBase + 0x120U, 0x00023006U);
  mmio::write(kWifiBase + 0x13CU, 0x00000608U);
  mmio::write(kWifiBase + 0x158U, 0x0000FFFFU);
  mmio::write(kWifiBase + 0x124U, 0x00023006U);
  mmio::write(kWifiBase + 0x140U, 0x00000808U);
  mmio::write(kWifiBase + 0x15CU, 0x0000FFFFU);
  mmio::write(kWifiBase + 0x128U, 0x00023006U);
  mmio::write(kWifiBase + 0x144U, 0x00008E88U);
  mmio::write(kWifiBase + 0x160U, 0x0000FFFFU);
  mmio::write(kWifiBase + 0x12CU, 0x0002301CU);
  mmio::write(kWifiBase + 0x148U, 0x44004300U);
  mmio::write(kWifiBase + 0x164U, 0xFFFFFFFFU);
  mmio::write(kWifiBase + 0x130U, 0x0002301CU);
  mmio::write(kWifiBase + 0x14CU, 0x43004400U);
  mmio::write(kWifiBase + 0x168U, 0xFFFFFFFFU);
  mmio::write(kWifiBase + 0x134U, 0x00023011U);
  mmio::write(kWifiBase + 0x150U, 0x00000001U);
  mmio::write(kWifiBase + 0x16CU, 0x000000FFU);
  mmio::set_bits(kWifiBase + 0x11CU, 0x00003F7EU);
  mmio::set_bits(kRxPolicyCtrlReg, 0x08000000U);

  // Auto-ACK rate tables and disable legacy sub-1 Mbps low-rate mode.
  mmio::write(kWifiBase + 0x418U, 0U);
  mmio::write(kWifiBase + 0x40CU, 0x19191919U);
  phy::disable_low_rate();
  mmio::write(kWifiBase + 0x410U, 0x00090A0BU);
  mmio::write(kWifiBase + 0x414U, 0x00050100U);
  mmio::write(kWifiBase + 0x404U, 0x00090A0BU);
  mmio::write(kWifiBase + 0x408U, 0x00050100U);

  // Disable hardware MAC crypto filtering across all 4 interfaces and key slots
  // so Protected=1 frames enter RX DMA intact for software/HW-AES-128 CCMP.
  mmio::write(kCryptoIface0CtrlReg, 0U);
  mmio::write(kCryptoIface1CtrlReg, 0U);
  mmio::write(kCryptoIface2CtrlReg, 0U);
  mmio::write(kCryptoIface3CtrlReg, 0U);
  mmio::write(kCryptoKeySlotStateReg, 0U);
  mmio::write(kCryptoGeneralCtrlReg, 0U);
  mmio::clear_bits(kCryptoAuxCtrlReg, 0x00000019U);

  // Antenna / TX slot PLCP2 baseline configuration across all 8 HW TX slots.
  for (uint32_t addr = kWifiBase + 0x1314U; addr > kWifiBase + 0x10B4U;
       addr -= kTxSlotStride) {
    mmio::write(addr, (mmio::read(addr) & ~0x0000001FU) | kPlcp2EnableBit);
  }
  mmio::write(kWifiBase + 0x2A8U,
              (mmio::read(kWifiBase + 0x2A8U) & ~0x00000007U) | 0x00000020U);

  // Enable MAC RX/TX hardware interrupts, RX timing, RTC timer & coex PTI.
  mmio::write(kMacIntEnableReg, kMacIntEnableMask);
  mmio::set_bits(kWifiBase + 0xC6CU, 0x10000000U);
  uint32_t pol = mmio::read(kRxPolicyCtrlReg);
  pol = (pol & ~0x0000FFFFU) | 0x00000201U | 0x00100000U;
  mmio::write(kRxPolicyCtrlReg, pol);
  mmio::set_bits(kWifiPwrBase + 0x024U, 0x02000000U);
  mmio::write(kWifiPwrBase + 0x058U,
              (mmio::read(kWifiPwrBase + 0x058U) & 0xFFFC0000U) | 28639U);
  mmio::set_bits(kWifiPwrBase + 0x084U, 0x00000002U);
  mmio::clear_bits(kWifiBase + 0x2ACU, 0x000000FFU);
  mmio::clear_bits(kWifiPwrBase + 0x094U, 0x00000F00U);
}

void WifiMac::reload_rx_descriptors() {
  mmio::set_bits(kRxCtrlReg, kRxDescrReloadBit);
  uint32_t wait = 100000U;
  while ((mmio::read(kRxCtrlReg) & kRxDescrReloadBit) != 0U && wait-- > 0U) {
  }
}

// Chain every descriptor that receive() is not holding and give the chain to
// the hardware.
//
// The hardware only takes a new base when it has run out of descriptors. Until
// then it goes on from RX_DESCR_NEXT, so the chain has to start there. With
// another head, the next frame would look like the end of an oversized one, or
// its descriptor would never be looked at.
void WifiMac::init_rx_dma() {
  rx_head_ = kNoDesc;
  rx_tail_ = kNoDesc;
  rx_chained_ = 0U;
  const uint8_t hw_next = rx_desc_at(kRxDescrNextReg);
  const uint8_t first = hw_next == kNoDesc ? uint8_t{0U} : hw_next;
  for (uint8_t n = 0U; n < kRxDmaCount; n++) {
    const uint8_t i = static_cast<uint8_t>((first + n) % kRxDmaCount);
    if (!rx_slots_[i].in_chain) continue;
    rx_descs_[i].flags = kRxDescReadyFlags;
    rx_descs_[i].buf = bus_addr(rx_dma_bufs_[i]);
    rx_descs_[i].next = 0U;
    rx_slots_[i].next = kNoDesc;
    if (rx_tail_ == kNoDesc) {
      rx_head_ = i;
    } else {
      rx_descs_[rx_tail_].next = bus_addr(&rx_descs_[i]);
      rx_slots_[rx_tail_].next = i;
    }
    rx_tail_ = i;
    rx_chained_++;
  }
  dma_fence();
  mmio::write(kRxDescrBaseReg, bus_addr(&rx_descs_[rx_head_]));
  reload_rx_descriptors();
}

void WifiMac::restart_rx_dma() {
  mmio::clear_bits(kRxCtrlReg, kRxEnableBit);
  init_rx_dma();
  mmio::set_bits(kRxCtrlReg, kRxEnableBit);
  last_rx_us_ = platform::time_us();
}

// Rebuild the RX chain if nothing has come off it for kRxStallUs, in case the
// driver has lost its place. A quiet channel looks the same from here, so this
// must not cost the next frame, unless that one is coming in at this moment. It
// is not what ends a frame that found too few free descriptors: the hardware
// waits in the middle of that one until receive() returns a buffer. Runs with
// the MAC interrupt masked.
void WifiMac::check_rx_stall() {
  if (platform::time_us() - last_rx_us_ < kRxStallUs) return;
  bool wake = false;
  drain_rx_dma(wake);  // in case only the interrupt was lost
  if (platform::time_us() - last_rx_us_ >= kRxStallUs) restart_rx_dma();
  if (wake && wakeup_ != nullptr) wakeup_();
}

// Index of the descriptor that an RX pointer register holds the address of, or
// kNoDesc if that is not one of ours. The register has the low 20 bits.
uint8_t WifiMac::rx_desc_at(uint32_t pointer_reg) const {
  const uint32_t high = mmio::read(kMacDmaAddrHighReg) & 0xFFF00000U;
  const uint32_t addr = high | (mmio::read(pointer_reg) & 0x000FFFFFU);
  const uint32_t off = addr - bus_addr(&rx_descs_[0]);
  if (off >= sizeof(rx_descs_) || (off % sizeof(DmaDesc)) != 0U) return kNoDesc;
  return static_cast<uint8_t>(off / sizeof(DmaDesc));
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

  rx_ready_.clear();
  for (RxSlot& slot : rx_slots_) slot.in_chain = true;
  tx_ring_.clear();
  tx_in_flight_.store(false, std::memory_order_relaxed);
  tx_since_pwctrl_.store(0U, std::memory_order_relaxed);
  std::memcpy(&tx_rng_, mac_addr_ + 2U, sizeof(tx_rng_));
  tx_rng_ |= 1U;
  rx_dropped_.store(0U, std::memory_order_relaxed);
  tx_done_.store(0U, std::memory_order_relaxed);
  tx_fail_.store(0U, std::memory_order_relaxed);

  reset_mac();
  set_mac_state(true);
  init_mac_hw();

  // Clear all 4 interfaces' filters, then program interface 0 RA = our MAC.
  // Preserve hardware bits [6:5] in filter_ctrl and [26,24] in rx_ctrl_filter.
  constexpr uint8_t kZeroMac[6] = {0, 0, 0, 0, 0, 0};
  constexpr uint8_t kExactMask[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  for (uint32_t iface = 0; iface < 4U; iface++) {
    write_filter_addr(0U, iface, kZeroMac, kZeroMac, false);
    write_filter_addr(1U, iface, kZeroMac, kZeroMac, false);
    const uint32_t fc = mmio::read(filter_ctrl_reg(iface)) & ~kFilterPolicyMask;
    mmio::write(filter_ctrl_reg(iface), fc | kFilterBlockUnicast |
                                            kFilterBssidCheck |
                                            kFilterBlockMulticast);
    mmio::clear_bits(rx_ctrl_filter_reg(iface), 0x0000FFFFU);
  }
  write_filter_addr(1U, 0U, mac_addr_, kExactMask, true);
  // Start with BSSID check and scan mode off; caller enables scan/BSSID filter.
  mmio::write(filter_ctrl_reg(0U),
              (mmio::read(filter_ctrl_reg(0U)) & ~kFilterPolicyMask) |
                  kFilterBlockUnicast);

  // Clear all pending TX slot status/error bits and MAC interrupts.
  mmio::write(kTxCompleteClearReg, 0x1FU);
  mmio::write(kTxErrorClearReg, 0x001F001FU);
  mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
  const uint32_t pending = mmio::read(kMacIntStatusReg);
  mmio::write(kMacIntClearReg, pending);

  // Tune initial channel and start RX DMA ring.
  channel_ = 1U;
  (void)set_channel(1U, 0U);
  restart_rx_dma();

  irq::attach(ETS_WIFI_MAC_INTR_SOURCE, wifi_mac_isr, irq_priority_);
  open_ = true;
  return true;
}

void WifiMac::close() {
  if (!open_) return;
  // WifiSta::shutdown() queues a deauth and closes at once. Serve the MAC from
  // here as well, in case the caller's own priority masks its interrupt.
  for (uint32_t waited_us = 0U; waited_us < kCloseFlushUs && !tx_ring_.empty();
       waited_us += kCloseFlushStepUs) {
    platform::delay_us(kCloseFlushStepUs);
    irq::with_ceiling(irq_priority_, [this]() { on_irq(); });
  }
  irq::disable(ETS_WIFI_MAC_INTR_SOURCE);
  mmio::write(kMacIntEnableReg, 0U);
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

// Hand the packet at the front of tx_ring_ to the hardware for one more
// transmission. The hardware appends the 4-byte FCS.
void WifiMac::arm_tx_slot(const TxPacket& pkt) {
  const uint32_t frame_len = static_cast<uint32_t>(pkt.len) + 4U;
  tx_desc_.flags = (frame_len & kDmaSizeMask) |
                   ((frame_len << kDmaLenShift) & kDmaLenMask) | kDmaSucEofBit |
                   kDmaOwnerBit;
  tx_desc_.buf = bus_addr(pkt.data);
  tx_desc_.next = 0U;
  dma_fence();

  // Channel access: timeout=10, AIFSN=2 (Voice/mgmt), backoff=7 slots for the
  // first transmission. Each retry draws from a contention window that starts
  // at 15 slots and doubles, so two stations that collided part ways.
  uint32_t backoff = 7U;
  if (tx_attempts_ > 0U) {
    tx_rng_ ^= tx_rng_ << 13;
    tx_rng_ ^= tx_rng_ >> 17;
    tx_rng_ ^= tx_rng_ << 5;
    static_assert((16U << (kTxMaxAttempts - 2U)) <= 1024U,
                  "the backoff field is 10 bits wide");
    backoff = tx_rng_ & ((16U << (tx_attempts_ - 1U)) - 1U);
  }
  tx_attempts_++;
  mmio::write(tx_slot_cfg_reg(kTxSlot),
              (10U & 0xFFFU) | (backoff << 12) | ((2U & 0xFU) << 24));

  const uint32_t dur = static_cast<uint32_t>(pkt.data[2]) |
                       (static_cast<uint32_t>(pkt.data[3]) << 8);
  const uint32_t desc_addr = bus_addr(&tx_desc_) & kPlcp0DmaAddrMask;
  const uint32_t plcp0 =
      desc_addr | kPlcp0BaseBit | (pkt.wait_for_ack ? kPlcp0WaitAckBit : 0U);
  mmio::write(tx_slot_plcp0_reg(kTxSlot), plcp0);

  const uint8_t hw_rate = static_cast<uint8_t>(pkt.rate);
  const bool ht = hal::is_ht_rate(pkt.rate);
  uint32_t ack_rate = 11U;  // Default 6 Mbps OFDM ACK rate
  if (hw_rate <= 7U) {
    ack_rate = hw_rate;
  } else if (ht) {
    ack_rate = ((hw_rate & 7U) <= 2U) ? 11U : 9U;
  }

  // PLCP1: 20 MHz channel width (bandwidth bit 28 = 0).
  const uint32_t plcp1 = (frame_len & 0xFFFU) |
                         ((static_cast<uint32_t>(hw_rate) & 0x1FU) << 12) |
                         (ht ? kPlcp1Is80211nBit : 0U);
  mmio::write(tx_slot_plcp1_reg(kTxSlot), plcp1);
  mmio::write(tx_slot_pti_reg(kTxSlot), 0U);

  // PLCP2: keep antenna bit 5, set ACK rate [13:6] and TX format [23:22] = 1.
  uint32_t plcp2 = mmio::read(tx_slot_plcp2_reg(kTxSlot));
  plcp2 &= ~0x00C03FD0U;
  plcp2 |= kPlcp2EnableBit | (ack_rate << 6) | (1U << 22);
  mmio::write(tx_slot_plcp2_reg(kTxSlot), plcp2);

  mmio::write(tx_slot_duration_reg(kTxSlot), dur | (dur << 16));

  // HT/length metadata register (programmed for both legacy and HT frames).
  mmio::write(tx_slot_ht_unk_reg(kTxSlot),
              (1U << 22) | (frame_len & 0x7FFFFU) |
                  ((static_cast<uint32_t>(hw_rate) & 7U) << 28));
  if (ht) {
    const uint32_t mcs = static_cast<uint32_t>(hw_rate - 0x10U) & 0x7U;
    mmio::write(tx_slot_ht_sig_reg(kTxSlot),
                mcs | ((frame_len & 0xFFFFU) << 8) | (0x7U << 24));
  }

  tx_armed_us_ = platform::time_us();
  tx_in_flight_.store(true, std::memory_order_release);
  dma_fence();
  mmio::write(tx_slot_plcp0_reg(kTxSlot),
              plcp0 | kPlcp0SlotValidBit | kPlcp0SlotEnabledBit);
}

void WifiMac::kick_tx() {
  if (tx_in_flight_.load(std::memory_order_acquire)) return;
  const TxPacket* const pkt = tx_ring_.peek();
  if (pkt == nullptr) return;
  tx_attempts_ = 0U;
  arm_tx_slot(*pkt);
}

bool WifiMac::transmit(const uint8_t* mpdu, size_t len, hal::WifiTxRate rate,
                       bool wait_for_ack) {
  if (!open_ || mpdu == nullptr || len < 10U || len > max_mpdu_bytes) {
    return false;
  }
  bool ok = false;
  irq::with_ceiling(irq_priority_, [&]() {
    TxPacket* const pkt = tx_ring_.reserve();
    if (pkt == nullptr) return;
    pkt->len = static_cast<uint16_t>(len);
    pkt->rate = rate;
    pkt->wait_for_ack = wait_for_ack && (mpdu[4] & 0x01U) == 0U;  // unicast
    std::memcpy(pkt->data, mpdu, len);
    tx_ring_.commit();
    kick_tx();
    ok = true;
  });
  return ok;
}

size_t WifiMac::receive(uint8_t* out, size_t max_len, hal::WifiRxMeta& meta) {
  uint8_t index = 0U;
  if (!open_ || out == nullptr || max_len == 0U || !rx_ready_.pop(index)) {
    return 0U;
  }
  const RxSlot& slot = rx_slots_[index];
  const uint8_t* buf = rx_dma_bufs_[index];
  uint32_t w[6];
  std::memcpy(w, buf, sizeof(w));
  meta.timestamp_us = slot.timestamp_us;
  meta.rssi_dbm = static_cast<int8_t>(w[0] & 0xFFU);
  meta.rate = static_cast<uint8_t>((w[0] >> 8) & 0x1FU);
  meta.sig_mode = static_cast<uint8_t>((w[0] >> 14) & 0x3U);
  meta.mcs = static_cast<uint8_t>(w[1] & 0x7FU);
  meta.channel = slot.channel;
  meta.noise_floor_dbm = static_cast<int8_t>(w[5] & 0xFFU);
  meta.rx_state = 0U;  // frames with a hardware error are not queued
  const size_t n = slot.len < max_len ? slot.len : max_len;
  std::memcpy(out, buf + kEsp32c3RxCtrlBytes, n);
  irq::with_ceiling(irq_priority_, [&]() { append_rx_desc(index); });
  return n;
}

void WifiMac::poll() {
  if (!open_) return;
  irq::with_ceiling(irq_priority_, [&]() {
    check_rx_stall();
    check_tx_stall();
  });
  phy::track_pll();
  if (tx_since_pwctrl_.load(std::memory_order_relaxed) >= 4U) {
    tx_since_pwctrl_.store(0U, std::memory_order_relaxed);
    phy::tx_pwctrl_step();
  }
}

// Descriptor that completes the oldest frame in the chain, or kNoDesc if no
// frame is complete. ESP32-C3 Wi-Fi RX DMA signals completion by setting EOF
// (bit 30) while leaving OWNER (bit 31) intact.
//
// A frame larger than one buffer fills several descriptors and only the last
// has EOF, so a head without EOF must not be waited on once a later descriptor
// has it: DMA fills the chain in order, so that head is finished.
uint8_t WifiMac::find_rx_frame_end() const {
  dma_fence();
  for (uint8_t i = rx_head_; i != kNoDesc; i = rx_slots_[i].next) {
    const uint32_t flags =
        *static_cast<const volatile uint32_t*>(&rx_descs_[i].flags);
    if ((flags & kDmaSucEofBit) != 0U) return i;
  }
  return kNoDesc;
}

// Length of the MPDU in a completed descriptor's buffer; 0 if there is no
// usable frame in it.
size_t WifiMac::rx_mpdu_len(uint8_t index) {
  const size_t dma_len = (rx_descs_[index].flags & kDmaLenMask) >> kDmaLenShift;
  if (dma_len <= kEsp32c3RxCtrlBytes || dma_len > kRxDmaBufBytes) return 0U;

  uint32_t w11 = 0U;
  std::memcpy(&w11, rx_dma_bufs_[index] + 44U, sizeof(w11));
  const uint32_t sig_len = w11 & 0xFFFU;
  const uint32_t rx_state = w11 >> 24;
  const size_t padded_mpdu = dma_len - kEsp32c3RxCtrlBytes;
  // Hardware pads DMA length to 4-byte boundary and strips FCS/trailer;
  // compute exact unpadded MPDU length matching esp-wifi-hal.
  size_t mpdu_len = padded_mpdu;
  if (sig_len >= padded_mpdu) {
    const size_t delta = sig_len - padded_mpdu;
    const size_t trailer = ((delta & 3U) == 0U) ? delta : ((delta & ~3U) + 4U);
    if (trailer > kMaxRxTrailerBytes) {
      // Far more missing than any trailer: the frame was cut off at the end of
      // the buffer.
      rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
      return 0U;
    }
    if (sig_len > trailer) {
      mpdu_len = sig_len - trailer;
    }
  } else if (sig_len > 4U) {
    mpdu_len = sig_len - 4U;
  }
  if (rx_state != 0U || mpdu_len < 10U || mpdu_len > max_mpdu_bytes) return 0U;
  return mpdu_len;
}

// Take the oldest descriptor out of the chain. Its `next` stays as the hardware
// read it. kRxDmaReserve keeps the chain from ever being emptied.
uint8_t WifiMac::take_rx_head() {
  const uint8_t index = rx_head_;
  rx_head_ = rx_slots_[index].next;
  rx_chained_--;
  rx_slots_[index].in_chain = false;
  return index;
}

// Give a descriptor back to the tail of the hardware RX DMA chain (matching
// ESP32-C3 wDev_AppendRxBlocks: reload tail, and only rewrite RX_DESCR_BASE if
// hardware exhausted RX_DESCR_NEXT). Runs with the MAC interrupt masked.
void WifiMac::append_rx_desc(uint8_t index) {
  DmaDesc& desc = rx_descs_[index];
  desc.flags = kRxDescReadyFlags;
  desc.next = 0U;
  rx_slots_[index].next = kNoDesc;
  rx_slots_[index].in_chain = true;
  rx_chained_++;
  dma_fence();

  rx_descs_[rx_tail_].next = bus_addr(&desc);
  rx_slots_[rx_tail_].next = index;
  dma_fence();
  rx_tail_ = index;
  reload_rx_descriptors();
  if (mmio::read(kRxDescrNextReg) == 0U) {
    const uint8_t last = rx_desc_at(kRxDescrLastReg);
    if (last != kNoDesc && last != index && rx_descs_[last].next != 0U) {
      mmio::write(kRxDescrBaseReg, rx_descs_[last].next);
      reload_rx_descriptors();
    }
  }
}

void WifiMac::drain_rx_dma(bool& wake) {
  for (;;) {
    const uint8_t end = find_rx_frame_end();
    if (end == kNoDesc) return;
    last_rx_us_ = platform::time_us();

    if (end != rx_head_) {
      // Spread over several descriptors, so longer than max_mpdu_bytes.
      rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
      for (bool more = true; more;) {
        more = rx_head_ != end;
        append_rx_desc(take_rx_head());
      }
      continue;
    }

    const size_t mpdu_len = rx_mpdu_len(end);
    const uint8_t index = take_rx_head();
    if (mpdu_len == 0U || rx_chained_ < kRxDmaReserve) {
      // Only a good frame that there is no room for counts as dropped here.
      if (mpdu_len != 0U) rx_dropped_.fetch_add(1U, std::memory_order_relaxed);
      append_rx_desc(index);
      continue;
    }
    rx_slots_[index].timestamp_us = last_rx_us_;
    rx_slots_[index].len = static_cast<uint16_t>(mpdu_len);
    rx_slots_[index].channel = channel_;
    (void)rx_ready_.push(index);  // it holds every descriptor there is
    wake = true;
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

  if (!finished) return;
  mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
  // A report that comes after check_tx_stall() gave up on it is for no frame.
  TxPacket* const pkt = tx_ring_.peek();
  if (pkt == nullptr) return;
  if (!ok && pkt->wait_for_ack && tx_attempts_ < kTxMaxAttempts) {
    // Retry (FC bit 11) tells the receiver that it may have this frame already.
    // CCMP leaves the bit out of the AAD, so the MIC still holds.
    pkt->data[1] |= 0x08U;
    arm_tx_slot(*pkt);
    return;
  }
  finish_tx(ok);
  wake = true;
}

// Take the slot back from a transmission that the hardware never reported on.
// Only that report lets the next frame start, so a missed one would otherwise
// block transmission until the MAC is reopened. Runs with the MAC interrupt
// masked.
void WifiMac::check_tx_stall() {
  if (!tx_in_flight_.load(std::memory_order_acquire) ||
      platform::time_us() - tx_armed_us_ < kTxStallUs) {
    return;
  }
  mmio::write(tx_slot_plcp0_reg(kTxSlot), 0U);
  // A late report on the old frame must not be taken for the next one's.
  mmio::write(kTxCompleteClearReg, kTxSlotBit);
  mmio::write(kTxErrorClearReg, kTxSlotBit | (kTxSlotBit << 16));
  finish_tx(false);
}

// Done with the current frame, one way or the other: start the next.
void WifiMac::finish_tx(bool ok) {
  tx_ring_.consume();
  tx_in_flight_.store(false, std::memory_order_release);
  if (ok) {
    tx_done_.fetch_add(1U, std::memory_order_relaxed);
    tx_since_pwctrl_.fetch_add(1U, std::memory_order_relaxed);
  } else {
    tx_fail_.fetch_add(1U, std::memory_order_relaxed);
  }
  kick_tx();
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

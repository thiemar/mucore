// Static-memory, zero-heap open Wi-Fi MAC DMA driver for ESP32-C3 (0x60033000)
// implementing mucore::hal::WifiMac on top of bare-metal libphy.a.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"
#include "mucore/hal/wifi.hpp"

namespace mucore::esp32c3 {

class WifiMac : public hal::WifiMac {
 public:
  // Static RX/TX pool sizing (all DRAM-resident, zero dynamic allocation).
  // A received frame stays in its DMA buffer until receive() has copied it out.
  // The last kRxDmaReserve buffers are never kept waiting like that, so the
  // hardware always has somewhere to put the next frame.
  static constexpr size_t kRxDmaCount = 9;
  static constexpr size_t kRxDmaReserve = 2;
  static constexpr size_t kRxDmaBufBytes = 1600;
  static constexpr size_t kTxQueueDepth = 8;
  // Transmissions of a unicast frame before it counts as failed (802.11's
  // default short retry limit).
  static constexpr uint8_t kTxMaxAttempts = 7;

  explicit WifiMac(hal::FlashStorage* phy_cal_flash = nullptr,
                   int8_t max_tx_power_qdbm = 80,
                   uint8_t irq_priority = irq::prio_device);

  bool open(const uint8_t mac_addr[6]) override;
  // Waits up to 20 ms for frames already queued to be sent, then powers down.
  void close() override;
  bool is_open() const override { return open_; }

  bool set_channel(uint8_t channel, uint8_t secondary = 0) override;
  uint8_t channel() const override { return channel_; }

  void set_bssid_filter(const uint8_t bssid[6], bool enable) override;
  void set_scan_filter(bool beacons, bool mgmt_and_data) override;

  bool transmit(const uint8_t* mpdu, size_t len,
                hal::WifiTxRate rate = hal::WifiTxRate::g_6m,
                bool wait_for_ack = true) override;

  size_t receive(uint8_t* out, size_t max_len, hal::WifiRxMeta& meta) override;

  void poll() override;

  uint32_t rx_dropped() const override {
    return rx_dropped_.load(std::memory_order_relaxed);
  }
  uint32_t tx_done_count() const override {
    return tx_done_.load(std::memory_order_relaxed);
  }
  uint32_t tx_fail_count() const override {
    return tx_fail_.load(std::memory_order_relaxed);
  }
  void set_wakeup(void (*fn)()) override { wakeup_ = fn; }

  // Called by WIFI_MAC interrupt trampoline.
  void on_irq();

 private:
  struct alignas(4) DmaDesc {
    uint32_t flags;
    uint32_t buf;
    uint32_t next;
  };

  static constexpr uint8_t kNoDesc = 0xFFU;

  // What the driver knows about one RX descriptor and its buffer.
  struct RxSlot {
    uint64_t timestamp_us = 0;
    uint16_t len = 0;  // MPDU bytes, once received
    uint8_t channel = 0;
    uint8_t next = kNoDesc;  // next in the hardware's chain
    bool in_chain = false;   // false while receive() owes us the buffer
  };

  struct TxPacket {
    uint16_t len = 0;
    hal::WifiTxRate rate = hal::WifiTxRate::g_6m;
    bool wait_for_ack = true;
    alignas(4) uint8_t data[max_mpdu_bytes + 4]{};
  };

  void reset_mac();
  void set_mac_state(bool active);
  void init_mac_hw();
  void init_rx_dma();
  void restart_rx_dma();
  void check_rx_stall();
  void reload_rx_descriptors();
  uint8_t rx_desc_at(uint32_t bus_addr) const;
  uint8_t find_rx_frame_end() const;
  size_t rx_mpdu_len(uint8_t index);
  uint8_t take_rx_head();
  void append_rx_desc(uint8_t index);
  void drain_rx_dma(bool& wake);
  void kick_tx();
  void start_tx(const TxPacket& pkt);
  void arm_tx_slot();
  void finish_tx(bool ok);
  void check_tx_stall();
  void handle_tx_irq(uint32_t cause, bool& wake);

  hal::FlashStorage* phy_cal_flash_;
  int8_t max_tx_power_qdbm_;
  uint8_t irq_priority_;
  bool open_ = false;
  uint8_t channel_ = 1U;
  uint8_t mac_addr_[6]{};
  void (*wakeup_)() = nullptr;

  // RX DMA linked list. Descriptors are named by index; those in the hardware's
  // chain run head -> tail, and the others wait in rx_ready_ for receive().
  DmaDesc rx_descs_[kRxDmaCount]{};
  RxSlot rx_slots_[kRxDmaCount]{};
  alignas(4) uint8_t rx_dma_bufs_[kRxDmaCount][kRxDmaBufBytes]{};
  uint8_t rx_head_ = kNoDesc;
  uint8_t rx_tail_ = kNoDesc;
  uint8_t rx_chained_ = 0;
  uint64_t last_rx_us_ = 0;  // last time a frame came off the chain

  // Single active TX DMA descriptor + static buffer for hardware TX slot 4.
  DmaDesc tx_desc_{};
  alignas(4) uint8_t tx_active_buf_[max_mpdu_bytes + 4]{};
  uint16_t tx_len_ = 0;
  hal::WifiTxRate tx_rate_ = hal::WifiTxRate::g_6m;
  bool tx_wait_ack_ = false;
  uint8_t tx_attempts_ = 0;
  uint64_t tx_armed_us_ = 0;
  uint32_t tx_rng_ = 1U;  // backoff generator state, never 0
  std::atomic<bool> tx_in_flight_{false};
  std::atomic<uint32_t> tx_since_pwctrl_{0};

  // Lock-free SPSC queues between ISR and application/STA task.
  SpscRing<uint8_t, 16> rx_ready_{};
  static_assert(kRxDmaCount <= 15U, "rx_ready_ must hold every descriptor");
  static_assert(kRxDmaReserve >= 2U, "one to take off the chain, one to stay");
  SpscRing<TxPacket, kTxQueueDepth> tx_ring_{};

  std::atomic<uint32_t> rx_dropped_{0};
  std::atomic<uint32_t> tx_done_{0};
  std::atomic<uint32_t> tx_fail_{0};
};

}  // namespace mucore::esp32c3

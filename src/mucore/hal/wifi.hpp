// Hardware-abstracted 802.11 MAC layer (raw MPDU TX/RX, channel & filter
// control). Zero dynamic allocation; implementations use static DMA/ring pools.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore::hal {

// Hardware PHY TX rate encodings matching IEEE 802.11b/g/n (ESP32-C3 PLCP1).
enum class WifiTxRate : uint8_t {
  b_1m = 0x00,
  b_2m = 0x01,
  b_5_5m = 0x02,
  b_11m = 0x03,
  g_6m = 0x0B,
  g_9m = 0x0F,
  g_12m = 0x0A,
  g_18m = 0x0E,
  g_24m = 0x09,
  g_36m = 0x0D,
  g_48m = 0x08,
  g_54m = 0x0C,
  n_mcs0 = 0x10,
  n_mcs1 = 0x11,
  n_mcs2 = 0x12,
  n_mcs3 = 0x13,
  n_mcs4 = 0x14,
  n_mcs5 = 0x15,
  n_mcs6 = 0x16,
  n_mcs7 = 0x17,
};

constexpr bool is_ht_rate(WifiTxRate r) {
  return static_cast<uint8_t>(r) >= 0x10U;
}

struct WifiRxMeta {
  uint64_t timestamp_us = 0;
  int8_t rssi_dbm = 0;
  int8_t noise_floor_dbm = -95;
  uint8_t channel = 0;
  uint8_t rate = 0;
  uint8_t sig_mode = 0;  // 0 = 11b/g, 1 = 11n HT
  uint8_t mcs = 0;
  uint8_t rx_state = 0;  // 0 = no hardware error
};

class WifiMac {
 public:
  static constexpr size_t max_mpdu_bytes = 1560;

  virtual bool open(const uint8_t mac_addr[6]) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;

  virtual bool set_channel(uint8_t channel, uint8_t secondary = 0) = 0;
  virtual uint8_t channel() const = 0;

  // Configure hardware BSSID filter (interface 0). When disabled, STA receives
  // frames across BSSIDs according to promiscuous/scan settings.
  virtual void set_bssid_filter(const uint8_t bssid[6], bool enable) = 0;

  // Control hardware scan/promiscuous bypass for beacons and mgmt/data frames.
  virtual void set_scan_filter(bool beacons, bool mgmt_and_data) = 0;

  // Enqueue a raw 802.11 MPDU (excluding 4-byte FCS, which hardware appends).
  virtual bool transmit(const uint8_t* mpdu, size_t len,
                        WifiTxRate rate = WifiTxRate::g_6m,
                        bool wait_for_ack = true) = 0;

  // Pop one received 802.11 MPDU (excluding FCS). Returns byte length or 0 if
  // the RX ring is empty.
  virtual size_t receive(uint8_t* out, size_t max_len, WifiRxMeta& meta) = 0;

  // Periodic housekeeping (e.g. PHY PLL tracking and TX power control) called
  // from a low-rate scheduler task (1..10 Hz).
  virtual void poll() {}

  virtual uint32_t rx_dropped() const { return 0; }
  virtual uint32_t tx_done_count() const { return 0; }
  virtual uint32_t tx_fail_count() const { return 0; }

  // Optional ISR wakeup hook (e.g. scheduler().pend(group)).
  virtual void set_wakeup(void (*fn)()) { (void)fn; }

 protected:
  ~WifiMac() = default;
};

}  // namespace mucore::hal

// Zero-heap portable 802.11g/n WPA2-PSK Station (STA) state machine running
// over any mucore::hal::WifiMac and exposing an L2 Ethernet II frame interface.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/crypto.hpp"
#include "mucore/wifi/frame.hpp"

namespace mucore::wifi {

enum class StaState : uint8_t {
  idle = 0,
  scanning,
  authenticating,
  associating,
  handshake_4way,
  connected,
};

struct StaConfig {
  const char* ssid = nullptr;
  const char* passphrase = nullptr;  // nullptr or "" = open network
  // Optional pre-derived 32-byte PMK (skips 4096-iter PBKDF2 when set).
  bool has_pmk = false;
  uint8_t pmk[32]{};
  // Optional channel hint (1..13); 0 = scan channels 1..13.
  uint8_t channel = 0;
  // Data frame TX rate once associated (default 802.11g 24 Mbps; HT MCS0..7
  // supported when AP advertises HT Capabilities).
  hal::WifiTxRate data_rate = hal::WifiTxRate::g_24m;
  bool auto_reconnect = true;
};

struct StaStats {
  uint32_t beacons_rx = 0;
  uint32_t data_rx = 0;
  uint32_t data_tx = 0;
  uint32_t decrypt_fail = 0;
  uint32_t replay_drop = 0;
  uint32_t fragment_drop = 0;  // fragments that never made a whole frame
  uint32_t duplicate_drop = 0;
  uint32_t disconnects = 0;
  uint32_t gtk_rotations = 0;
  uint32_t ptk_rekeys = 0;
  uint32_t reassembled = 0;  // frames put together from fragments
  uint32_t queue_drop = 0;   // frames that recv_eth() was too late for
};

// Execution contexts (single core, priority-preemptive rate groups):
//   - poll(), send_eth(), send_vendor_action(), start_scan(), connect() and
//     disconnect() share the TX buffer, the keys and the CCMP packet counter.
//     Call them from one context if you can, such as the rate group that runs
//     poll(). They may be called from several priorities: one that preempts
//     another does nothing and returns false, because going ahead could send
//     two frames under one packet number. A poll() in that position returns at
//     once and the next one carries on. With a passphrase, connect() keeps
//     poll() out for the whole PBKDF2 derivation (about a second on ESP32-C3).
//   - recv_eth() may run in one other context, at any priority.
//   - init() and shutdown() may only run while none of the above can.
//   - The vendor action callback runs inside poll() and may call any of the
//     functions in the first group except poll().
//   - None of these may be called from an interrupt handler at or above the
//     MAC's own interrupt priority.
class WifiSta {
 public:
  static constexpr size_t kMaxScanResults = 16;
  static constexpr size_t kMaxEthFrameBytes = 1522;
  static constexpr size_t kEthRxQueueDepth = 8;

  using VendorActionCb = void (*)(const uint8_t src_mac[6],
                                  const uint8_t oui[3], const uint8_t* body,
                                  size_t len, int8_t rssi_dbm);

  explicit WifiSta(hal::WifiMac& mac);

  // Open underlying MAC with `sta_mac` (6 bytes). Must be called before scan
  // or connect.
  bool init(const uint8_t sta_mac[6]);
  void shutdown();

  // Start an active + passive scan across channels 1..13 (results accumulate
  // in scan_results() as poll() runs).
  bool start_scan(uint64_t now_us);
  size_t scan_count() const { return scan_count_; }
  const BeaconInfo* scan_results() const { return scan_results_; }

  // Begin connecting to the configured SSID (open or WPA2-PSK CCMP).
  bool connect(const StaConfig& cfg, uint64_t now_us);
  bool disconnect();

  // Drive state machine, RX processing, timeouts, and underlying MAC/PHY poll.
  void poll(uint64_t now_us);

  StaState state() const { return state_; }
  bool is_connected() const { return state_ == StaState::connected; }
  const uint8_t* mac_addr() const { return sta_mac_; }
  const uint8_t* bssid() const { return bssid_; }
  uint8_t channel() const { return channel_; }
  int8_t last_rssi_dbm() const { return last_rssi_dbm_; }
  uint16_t assoc_id() const { return aid_; }
  const StaStats& stats() const { return stats_; }

  // L2 Ethernet II interface (available once state() == StaState::connected).
  // `eth_frame` = [dst6][src6][ethertype2][payload]. recv_eth() returns 0 when
  // no frame of the current connection is waiting.
  bool send_eth(const uint8_t* eth_frame, size_t len);
  size_t recv_eth(uint8_t* out, size_t max_len);

  // Raw 802.11 Vendor Action frame helper (ESP-NOW compatible when oui =
  // {0x18, 0xFE, 0x34}).
  bool send_vendor_action(const uint8_t dst[6], const uint8_t oui[3],
                          const uint8_t* body, size_t body_len,
                          hal::WifiTxRate rate = hal::WifiTxRate::g_6m);
  void set_vendor_action_callback(VendorActionCb cb) { vendor_cb_ = cb; }

 private:
  // Held by whichever call owns the TX buffer, keys and packet counters.
  // A preempting context always finishes before the one it preempted resumes,
  // so a load and a store are enough here; no atomic exchange is needed.
  class Guard {
   public:
    explicit Guard(std::atomic<bool>& busy)
        : busy_(busy), owned_(!busy.load(std::memory_order_acquire)) {
      if (owned_) busy_.store(true, std::memory_order_release);
    }
    ~Guard() {
      if (owned_) busy_.store(false, std::memory_order_release);
    }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
    explicit operator bool() const { return owned_; }

   private:
    std::atomic<bool>& busy_;
    const bool owned_;
  };

  struct EthSlot {
    uint16_t len = 0;
    uint16_t epoch = 0;
    uint8_t data[kMaxEthFrameBytes]{};
  };

  // An 802.11 data frame body (LLC/SNAP header and payload) arriving in
  // fragments.
  struct FragSlot {
    uint64_t start_us = 0;  // 0 if the slot is free
    uint64_t pn = 0;        // CCMP packet number of the last fragment
    uint16_t seq = 0;
    uint16_t len = 0;
    uint8_t next = 0;  // fragment number expected next; 0 if the slot is free
    uint8_t tid_slot = 0;
    bool encrypted = false;
    uint8_t src_mac[6]{};
    uint8_t data[8U + kMaxEthFrameBytes - 14U]{};
  };

  void reset_connection_state();
  void drop_link(uint64_t now_us);
  void record_scan_result(const BeaconInfo& info);
  void enter_auth(const BeaconInfo& target, uint64_t now_us);
  void send_probe_on_channel(uint8_t ch);
  void send_auth();
  void send_assoc();
  void handle_rx_frame(uint8_t* mpdu, size_t len, const hal::WifiRxMeta& meta,
                       uint64_t now_us);
  void handle_mgmt_frame(const MacHeader& hdr, const uint8_t* mpdu, size_t len,
                         const hal::WifiRxMeta& meta, uint64_t now_us);
  void handle_data_frame(const MacHeader& hdr, uint8_t* mpdu, size_t len,
                         uint64_t now_us);
  // Add a fragment's decrypted body to its frame. Once that is complete,
  // returns true with `body` and `len` set to the whole of it, which stays
  // valid until the next fragment arrives.
  bool add_fragment(const MacHeader& hdr, size_t tid_slot, uint64_t pn,
                    uint64_t now_us, const uint8_t*& body, size_t& len);
  void drop_fragments(FragSlot& slot);
  void handle_eapol(const uint8_t* eapol, size_t eapol_len, bool was_encrypted,
                    uint64_t now_us);
  bool install_gtk_if_changed(const GtkInfo& gtk, const uint8_t key_rsc[8]);
  bool send_eapol_frame(const uint8_t* eapol, size_t eapol_len, bool encrypt);
  bool send_data_mpdu(size_t llc_len, bool encrypt, hal::WifiTxRate rate);
  // Where the payload of a data frame goes in tx_mpdu_buf_: behind the MAC
  // header and, if it will be encrypted, the 8-byte CCMP header.
  uint8_t* tx_llc(bool encrypt) {
    return tx_mpdu_buf_ + kDataHdrBytes + (encrypt ? 8U : 0U);
  }
  void generate_snonce(uint64_t now_us, uint8_t out[32]);

  hal::WifiMac& mac_;
  std::atomic<bool> busy_{false};
  // Held by poll() throughout, also while the vendor action callback runs and
  // busy_ is free: the callback reads from rx_mpdu_buf_.
  std::atomic<bool> polling_{false};
  bool initialized_ = false;
  StaState state_ = StaState::idle;

  uint8_t sta_mac_[6]{};
  char target_ssid_[33]{};
  size_t target_ssid_len_ = 0U;
  bool use_wpa2_ = false;
  uint8_t pmk_[32]{};
  uint8_t hint_channel_ = 0U;
  hal::WifiTxRate data_rate_ = hal::WifiTxRate::g_24m;
  bool auto_reconnect_ = true;
  bool connect_requested_ = false;

  // Active BSS state.
  uint8_t bssid_[6]{};
  uint8_t channel_ = 1U;
  uint8_t rsn_group_cipher_ = 4U;
  bool ap_has_ht_ = false;
  uint16_t aid_ = 0U;
  int8_t last_rssi_dbm_ = 0;
  uint16_t tx_seq_ = 0U;

  // WPA2 4-way & group handshake state.
  // Active keys stay untouched during a connected-state pairwise rekey until
  // the replacement M3 is verified and M4 is transmitted.
  uint8_t active_anonce_[32]{};
  uint8_t kck_[16]{};
  uint8_t kek_[16]{};
  uint8_t tk_[16]{};
  bool ptk_installed_ = false;
  uint8_t pending_anonce_[32]{};
  uint8_t pending_snonce_[32]{};
  uint8_t pending_kck_[16]{};
  uint8_t pending_kek_[16]{};
  uint8_t pending_tk_[16]{};
  bool pending_ptk_valid_ = false;
  uint8_t gtk_[4][16]{};
  bool gtk_valid_[4]{};
  // IEEE 802.11i §12.5.3.4.4 per-TID CCMP receive replay counters: slots 0..15
  // for QoS TID 0..15 and slot 16 for non-QoS Data frames.
  static constexpr size_t kNumReplaySlots = 17U;
  uint64_t tx_pn_ = 1ULL;
  uint64_t rx_pn_ptk_[kNumReplaySlots]{};
  uint64_t rx_pn_gtk_[4][kNumReplaySlots]{};
  // Sequence Control of the last unicast data frame per TID (same slots), for
  // discarding MAC-level retries that were already received. kNoSeqCtrl cannot
  // match a 16-bit field.
  static constexpr uint32_t kNoSeqCtrl = 0x10000U;
  uint32_t last_seq_ctrl_[kNumReplaySlots]{};
  // IEEE 802.11-2020 §10.5 asks for three frames at a time.
  static constexpr size_t kNumFragSlots = 3U;
  FragSlot frag_slots_[kNumFragSlots]{};
  uint64_t last_eapol_replay_ = 0ULL;
  bool have_eapol_replay_ = false;
  uint32_t nonce_counter_ = 1U;

  // Timing & retries.
  uint64_t state_enter_us_ = 0ULL;
  uint64_t last_tx_retry_us_ = 0ULL;
  uint64_t last_beacon_us_ = 0ULL;
  uint8_t scan_channel_ = 1U;
  bool restart_dwell_ = false;  // first poll() after connect() derived a PMK
  uint8_t retry_count_ = 0U;

  BeaconInfo scan_results_[kMaxScanResults]{};
  size_t scan_count_ = 0U;
  SpscRing<EthSlot, kEthRxQueueDepth> eth_rx_{};
  // Frames queued under an earlier epoch belong to a connection that has ended.
  // recv_eth() skips them: only the consumer may take slots off the ring, so a
  // reset inside poll() cannot clear it.
  std::atomic<uint16_t> eth_epoch_{0};
  StaStats stats_{};
  VendorActionCb vendor_cb_ = nullptr;

  // One frame in each direction. Payloads are encrypted and decrypted in place,
  // which is fastest if they are word-aligned: MAC header and CCMP header come
  // to 32 bytes.
  static constexpr size_t kDataHdrBytes = 24U;
  static constexpr size_t kMaxTxLlcBytes =
      hal::WifiMac::max_mpdu_bytes - kDataHdrBytes - 16U;
  alignas(4) uint8_t rx_mpdu_buf_[hal::WifiMac::max_mpdu_bytes]{};
  alignas(4) uint8_t tx_mpdu_buf_[hal::WifiMac::max_mpdu_bytes]{};
};

}  // namespace mucore::wifi

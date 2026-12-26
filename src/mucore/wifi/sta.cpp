// Zero-heap portable 802.11g/n WPA2-PSK STA state machine.
#include "mucore/wifi/sta.hpp"

#include <cstring>

#if defined(MUCORE_ESP32C3)
#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/wdev_reg.h"
#endif

namespace mucore::wifi {

namespace {

constexpr uint64_t kScanDwellUs = 120000ULL;   // 120 ms per channel
constexpr uint64_t kAuthRetryUs = 250000ULL;   // 250 ms retry
constexpr uint64_t kAssocRetryUs = 250000ULL;  // 250 ms retry
constexpr uint64_t kHandshakeTimeoutUs = 4000000ULL;
constexpr uint64_t kBeaconTimeoutUs = 5000000ULL;  // 5 s beacon loss watchdog
// aMaxReceiveLifetime (512 TU): how long the rest of a fragmented frame may
// take.
constexpr uint64_t kFragmentLifetimeUs = 512ULL * 1024ULL;
constexpr uint8_t kMaxRetries = 5U;

bool mac_equal(const uint8_t a[6], const uint8_t b[6]) {
  return std::memcmp(a, b, 6U) == 0;
}

bool is_multicast_mac(const uint8_t a[6]) { return (a[0] & 0x01U) != 0U; }

// Last packet number the AP had used with the GTK, from the Key RSC field: a
// 48-bit little-endian PN in 8 bytes. Some APs fill the field in the wrong byte
// order or leave junk in the spare bytes; as in wpa_supplicant, such values
// (which would need more than 2^40 frames sent) count as 0, because taking them
// at face value would reject every broadcast frame until the next GTK.
uint64_t group_rsc_to_pn(const uint8_t key_rsc[8]) {
  if (key_rsc[6] != 0U || key_rsc[7] != 0U ||
      (key_rsc[5] != 0U && key_rsc[0] == 0U)) {
    return 0ULL;
  }
  uint64_t pn = 0ULL;
  for (size_t i = 6U; i-- > 0U;) pn = (pn << 8) | key_rsc[i];
  return pn;
}

}  // namespace

WifiSta::WifiSta(hal::WifiMac& mac) : mac_(mac) {}

bool WifiSta::init(const uint8_t sta_mac[6]) {
  if (sta_mac == nullptr) return false;
  std::memcpy(sta_mac_, sta_mac, 6U);
  reset_connection_state();
  scan_count_ = 0U;
  eth_rx_.clear();
  stats_ = StaStats{};
  state_ = StaState::idle;
  connect_requested_ = false;
  initialized_ = mac_.open(sta_mac_);
  return initialized_;
}

void WifiSta::shutdown() {
  if (!initialized_) return;
  (void)disconnect();
  mac_.close();
  initialized_ = false;
}

void WifiSta::reset_connection_state() {
  std::memset(bssid_, 0, sizeof(bssid_));
  std::memset(active_anonce_, 0, sizeof(active_anonce_));
  std::memset(kck_, 0, sizeof(kck_));
  std::memset(kek_, 0, sizeof(kek_));
  std::memset(tk_, 0, sizeof(tk_));
  std::memset(pending_anonce_, 0, sizeof(pending_anonce_));
  std::memset(pending_snonce_, 0, sizeof(pending_snonce_));
  std::memset(pending_kck_, 0, sizeof(pending_kck_));
  std::memset(pending_kek_, 0, sizeof(pending_kek_));
  std::memset(pending_tk_, 0, sizeof(pending_tk_));
  std::memset(gtk_, 0, sizeof(gtk_));
  for (int i = 0; i < 4; i++) {
    gtk_valid_[i] = false;
  }
  ptk_installed_ = false;
  pending_ptk_valid_ = false;
  tx_pn_ = 1ULL;
  std::memset(rx_pn_ptk_, 0, sizeof(rx_pn_ptk_));
  std::memset(rx_pn_gtk_, 0, sizeof(rx_pn_gtk_));
  for (uint32_t& seq_ctrl : last_seq_ctrl_) seq_ctrl = kNoSeqCtrl;
  // Fragments of an earlier connection must not end up in a frame of the next
  // (CVE-2020-24586).
  for (FragSlot& slot : frag_slots_) drop_fragments(slot);
  last_eapol_replay_ = 0ULL;
  have_eapol_replay_ = false;
  aid_ = 0U;
  retry_count_ = 0U;
  restart_dwell_ = false;
  eth_epoch_.store(
      static_cast<uint16_t>(eth_epoch_.load(std::memory_order_relaxed) + 1U),
      std::memory_order_release);
}

bool WifiSta::install_gtk_if_changed(const GtkInfo& gtk,
                                     const uint8_t key_rsc[8]) {
  if (gtk.key_id >= 4U) return false;
  if (gtk_valid_[gtk.key_id] &&
      crypto::ct_equal(gtk_[gtk.key_id], gtk.key, 16U)) {
    return false;
  }
  std::memcpy(gtk_[gtk.key_id], gtk.key, 16U);
  gtk_valid_[gtk.key_id] = true;
  // Broadcasts sent under this GTK before we got it are replays to us.
  const uint64_t pn = group_rsc_to_pn(key_rsc);
  for (uint64_t& last_pn : rx_pn_gtk_[gtk.key_id]) last_pn = pn;
  return true;
}

void WifiSta::generate_snonce(uint64_t now_us, uint8_t out[32]) {
  uint8_t seed[48]{};
  std::memcpy(seed, sta_mac_, 6U);
  std::memcpy(seed + 6U, bssid_, 6U);
  std::memcpy(seed + 12U, &now_us, sizeof(now_us));
  const uint32_t ctr = nonce_counter_++;
  std::memcpy(seed + 20U, &ctr, sizeof(ctr));
#if defined(MUCORE_ESP32C3)
  for (size_t i = 0U; i < 6U; i++) {
    const uint32_t r = mmio::read(WDEV_RND_REG);
    std::memcpy(seed + 24U + i * 4U, &r, 4U);
  }
#else
  for (size_t i = 24U; i < sizeof(seed); i++) {
    seed[i] = static_cast<uint8_t>((now_us >> (i & 31U)) ^
                                   (static_cast<size_t>(ctr) * 37U + i));
  }
#endif
  uint8_t h1[20];
  uint8_t h2[20];
  crypto::sha1(seed, sizeof(seed), h1);
  seed[0] ^= 0x5AU;
  crypto::sha1(seed, sizeof(seed), h2);
  std::memcpy(out, h1, 20U);
  std::memcpy(out + 20U, h2, 12U);
}

void WifiSta::send_probe_on_channel(uint8_t ch) {
  (void)mac_.set_channel(ch, 0U);
  channel_ = ch;
  const char* ssid = connect_requested_ ? target_ssid_ : "";
  const size_t slen = connect_requested_ ? target_ssid_len_ : 0U;
  const size_t n = build_probe_req(tx_mpdu_buf_, sizeof(tx_mpdu_buf_), sta_mac_,
                                   ssid, slen, tx_seq_++);
  if (n > 0U) {
    (void)mac_.transmit(tx_mpdu_buf_, n, hal::WifiTxRate::b_1m, false);
  }
}

bool WifiSta::start_scan(uint64_t now_us) {
  const Guard guard(busy_);
  if (!guard || !initialized_) return false;
  reset_connection_state();
  connect_requested_ = false;
  scan_count_ = 0U;
  state_ = StaState::scanning;
  state_enter_us_ = now_us;
  last_tx_retry_us_ = now_us;
  scan_channel_ = 1U;
  mac_.set_bssid_filter(nullptr, false);
  mac_.set_scan_filter(true, false);
  send_probe_on_channel(scan_channel_);
  return true;
}

bool WifiSta::connect(const StaConfig& cfg, uint64_t now_us) {
  const Guard guard(busy_);
  if (!guard || !initialized_ || cfg.ssid == nullptr) return false;
  const size_t slen = std::strlen(cfg.ssid);
  if (slen == 0U || slen > 32U) return false;

  // Validate complete configuration before mutating any active connection.
  size_t plen = 0U;
  const bool has_pass =
      !cfg.has_pmk && cfg.passphrase != nullptr && cfg.passphrase[0] != '\0';
  if (has_pass) {
    plen = std::strlen(cfg.passphrase);
    if (plen < 8U || plen > 63U) return false;
  }

  reset_connection_state();
  std::memcpy(target_ssid_, cfg.ssid, slen);
  target_ssid_[slen] = '\0';
  target_ssid_len_ = slen;
  hint_channel_ = (cfg.channel >= 1U && cfg.channel <= 13U) ? cfg.channel : 0U;
  data_rate_ = cfg.data_rate;
  auto_reconnect_ = cfg.auto_reconnect;
  connect_requested_ = true;

  if (cfg.has_pmk) {
    use_wpa2_ = true;
    std::memcpy(pmk_, cfg.pmk, 32U);
  } else if (has_pass) {
    use_wpa2_ = true;
    crypto::derive_pmk(cfg.passphrase, plen,
                       reinterpret_cast<const uint8_t*>(target_ssid_),
                       target_ssid_len_, pmk_);
    restart_dwell_ = true;  // that took long enough to make now_us stale
  } else {
    use_wpa2_ = false;
    std::memset(pmk_, 0, sizeof(pmk_));
  }

  scan_count_ = 0U;
  state_ = StaState::scanning;
  state_enter_us_ = now_us;
  last_tx_retry_us_ = now_us;
  scan_channel_ = hint_channel_ != 0U ? hint_channel_ : 1U;
  mac_.set_bssid_filter(nullptr, false);
  mac_.set_scan_filter(true, false);
  send_probe_on_channel(scan_channel_);
  return true;
}

bool WifiSta::disconnect() {
  const Guard guard(busy_);
  if (!guard) return false;
  if (initialized_ &&
      (state_ == StaState::associating || state_ == StaState::handshake_4way ||
       state_ == StaState::connected)) {
    const size_t n = build_deauth(tx_mpdu_buf_, sizeof(tx_mpdu_buf_), bssid_,
                                  sta_mac_, bssid_, tx_seq_++, 3U);
    if (n > 0U) {
      (void)mac_.transmit(tx_mpdu_buf_, n, hal::WifiTxRate::g_6m, false);
    }
  }
  connect_requested_ = false;
  reset_connection_state();
  if (initialized_) {
    mac_.set_bssid_filter(nullptr, false);
    mac_.set_scan_filter(false, false);
  }
  state_ = StaState::idle;
  return true;
}

void WifiSta::record_scan_result(const BeaconInfo& info) {
  for (size_t i = 0U; i < scan_count_; i++) {
    if (mac_equal(scan_results_[i].bssid, info.bssid)) {
      scan_results_[i] = info;
      return;
    }
  }
  if (scan_count_ < kMaxScanResults) {
    scan_results_[scan_count_++] = info;
  }
}

void WifiSta::send_auth() {
  const size_t n = build_auth_open(tx_mpdu_buf_, sizeof(tx_mpdu_buf_), bssid_,
                                   sta_mac_, tx_seq_++, 1U, 0U);
  if (n > 0U) {
    (void)mac_.transmit(tx_mpdu_buf_, n, hal::WifiTxRate::g_6m, true);
  }
}

void WifiSta::send_assoc() {
  const size_t n = build_assoc_req(tx_mpdu_buf_, sizeof(tx_mpdu_buf_), bssid_,
                                   sta_mac_, target_ssid_, target_ssid_len_,
                                   tx_seq_++, use_wpa2_, rsn_group_cipher_);
  if (n > 0U) {
    (void)mac_.transmit(tx_mpdu_buf_, n, hal::WifiTxRate::g_6m, true);
  }
}

void WifiSta::enter_auth(const BeaconInfo& target, uint64_t now_us) {
  std::memcpy(bssid_, target.bssid, 6U);
  const uint8_t ch = (target.channel >= 1U && target.channel <= 14U)
                         ? target.channel
                         : channel_;
  if (ch != channel_) {
    (void)mac_.set_channel(ch, 0U);
    channel_ = ch;
  }
  rsn_group_cipher_ =
      target.rsn_group_cipher != 0U ? target.rsn_group_cipher : 4U;
  ap_has_ht_ = target.has_ht;
  last_rssi_dbm_ = target.rssi_dbm;
  last_beacon_us_ = now_us;

  mac_.set_scan_filter(false, false);
  mac_.set_bssid_filter(bssid_, true);

  state_ = StaState::authenticating;
  state_enter_us_ = now_us;
  last_tx_retry_us_ = now_us;
  retry_count_ = 0U;
  send_auth();
}

// Send the data MPDU whose MAC header is at the start of tx_mpdu_buf_ and whose
// `llc_len` bytes of payload are at tx_llc(encrypt), encrypting it if asked.
bool WifiSta::send_data_mpdu(size_t llc_len, bool encrypt,
                             hal::WifiTxRate rate) {
  uint8_t* const llc = tx_llc(encrypt);
  size_t mpdu_len = kDataHdrBytes + llc_len;
  if (encrypt) {
    mpdu_len =
        crypto::ccmp_encrypt(tk_, 0U, tx_pn_++, tx_mpdu_buf_, kDataHdrBytes,
                             llc, llc_len, tx_mpdu_buf_, sizeof(tx_mpdu_buf_));
    if (mpdu_len == 0U) return false;
  }
  return mac_.transmit(tx_mpdu_buf_, mpdu_len, rate, true);
}

bool WifiSta::send_eapol_frame(const uint8_t* eapol, size_t eapol_len,
                               bool encrypt) {
  encrypt = encrypt && ptk_installed_;
  if (build_data_header(tx_mpdu_buf_, kDataHdrBytes, true, false, bssid_,
                        sta_mac_, bssid_, tx_seq_++) != kDataHdrBytes) {
    return false;
  }
  const size_t llc_len = build_llc_snap(tx_llc(encrypt), kMaxTxLlcBytes,
                                        kEtherTypeEapol, eapol, eapol_len);
  return llc_len != 0U &&
         send_data_mpdu(llc_len, encrypt, hal::WifiTxRate::g_6m);
}

void WifiSta::handle_eapol(const uint8_t* eapol, size_t eapol_len,
                           bool was_encrypted, uint64_t now_us) {
  EapolKeyFrame kf{};
  if (!parse_eapol_key(eapol, eapol_len, kf)) return;
  if (kf.descriptor_type != 0x02U) return;  // RSN only
  if ((kf.key_info & kKeyInfoVersionMask) != kKeyInfoVersionAes) return;

  const bool pairwise = (kf.key_info & kKeyInfoPairwise) != 0U;
  const bool ack = (kf.key_info & kKeyInfoAck) != 0U;
  const bool mic = (kf.key_info & kKeyInfoMic) != 0U;
  const bool install = (kf.key_info & kKeyInfoInstall) != 0U;
  const bool secure = (kf.key_info & kKeyInfoSecure) != 0U;
  const bool enc_kd = (kf.key_info & kKeyInfoEncrypted) != 0U;

  // Replay counter must strictly increase once handshake has started (except
  // retransmitted M1 when not yet connected).
  if (have_eapol_replay_ && kf.replay_counter <= last_eapol_replay_) {
    if (!(pairwise && ack && !mic && state_ == StaState::handshake_4way)) {
      return;
    }
  }

  // Message 1 of 4-way handshake (initial or connected-state pairwise rekey):
  // Pairwise=1, Ack=1, Mic=0, Install=0.
  // Keep any active installed keys and replay watermark untouched until M3 is
  // authenticated with the derived pending KCK.
  if (pairwise && ack && !mic && !install &&
      (state_ == StaState::handshake_4way ||
       (state_ == StaState::connected && use_wpa2_ && ptk_installed_))) {
    // M1 has no MIC. The AP protects it like any other frame once a PTK is
    // installed, so a cleartext M1 then is forged: answering it would replace
    // the pending PTK and break a genuine rekey.
    if (ptk_installed_ && !was_encrypted) return;

    // A repeated M1 (our M2 was late or lost) must get the same SNonce again.
    // The AP may already have derived the PTK from our earlier M2, and a new
    // SNonce would make every M3 it sends fail the MIC check.
    if (!pending_ptk_valid_ ||
        std::memcmp(kf.key_nonce, pending_anonce_, 32U) != 0) {
      std::memcpy(pending_anonce_, kf.key_nonce, 32U);
      generate_snonce(now_us, pending_snonce_);
      uint8_t ptk[48];
      crypto::derive_ptk_384(pmk_, bssid_, sta_mac_, pending_anonce_,
                             pending_snonce_, ptk);
      std::memcpy(pending_kck_, ptk, 16U);
      std::memcpy(pending_kek_, ptk + 16U, 16U);
      std::memcpy(pending_tk_, ptk + 32U, 16U);
      pending_ptk_valid_ = true;
    }

    uint8_t rsn_ie[22];
    const size_t rsn_len =
        build_wpa2_rsn_ie(rsn_ie, sizeof(rsn_ie), rsn_group_cipher_);

    uint8_t m2[256];
    const uint16_t m2_info = static_cast<uint16_t>(
        kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoMic);
    const size_t m2_len = build_eapol_key(
        m2, sizeof(m2), m2_info, 0U, kf.replay_counter, pending_snonce_, rsn_ie,
        static_cast<uint16_t>(rsn_len), pending_kck_);
    if (m2_len > 0U) {
      // Unencrypted on initial handshake; encrypted under the active old PTK
      // during a connected-state pairwise rekey.
      (void)send_eapol_frame(m2, m2_len, ptk_installed_);
    }
    return;
  }

  // Message 3 of 4-way handshake: Pairwise=1, Ack=1, Mic=1, Secure=1, Enc=1.
  if (pairwise && ack && mic && secure && enc_kd &&
      (state_ == StaState::handshake_4way || state_ == StaState::connected)) {
    // Path A: Pending initial handshake or pairwise rekey.
    if (pending_ptk_valid_ &&
        verify_eapol_mic(pending_kck_, eapol, eapol_len) &&
        crypto::ct_equal(kf.key_nonce, pending_anonce_, 32U)) {
      uint8_t unwrapped[256];
      size_t unwrapped_len = 0U;
      if (!crypto::aes_key_unwrap(pending_kek_, kf.key_data, kf.key_data_len,
                                  unwrapped, sizeof(unwrapped),
                                  unwrapped_len)) {
        return;
      }

      GtkInfo gtk{};
      if (extract_gtk_kde(unwrapped, unwrapped_len, gtk)) {
        (void)install_gtk_if_changed(gtk, kf.key_rsc);
      }

      last_eapol_replay_ = kf.replay_counter;
      have_eapol_replay_ = true;

      uint8_t m4[160];
      const uint16_t m4_info = static_cast<uint16_t>(
          kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoMic | kKeyInfoSecure);
      const size_t m4_len =
          build_eapol_key(m4, sizeof(m4), m4_info, 0U, kf.replay_counter,
                          nullptr, nullptr, 0U, pending_kck_);
      if (m4_len > 0U) {
        // M4 is sent unencrypted before installing PTK on the initial
        // handshake, or encrypted under the active old PTK during a rekey.
        (void)send_eapol_frame(m4, m4_len, ptk_installed_);
      }

      if (install) {
        const bool was_rekey =
            (state_ == StaState::connected && ptk_installed_);
        std::memcpy(active_anonce_, pending_anonce_, 32U);
        std::memcpy(kck_, pending_kck_, 16U);
        std::memcpy(kek_, pending_kek_, 16U);
        std::memcpy(tk_, pending_tk_, 16U);
        std::memset(pending_anonce_, 0, sizeof(pending_anonce_));
        std::memset(pending_snonce_, 0, sizeof(pending_snonce_));
        std::memset(pending_kck_, 0, sizeof(pending_kck_));
        std::memset(pending_kek_, 0, sizeof(pending_kek_));
        std::memset(pending_tk_, 0, sizeof(pending_tk_));
        pending_ptk_valid_ = false;
        ptk_installed_ = true;
        tx_pn_ = 1ULL;
        std::memset(rx_pn_ptk_, 0, sizeof(rx_pn_ptk_));
        // All fragments of a frame must come under one key (CVE-2020-24587).
        for (FragSlot& slot : frag_slots_) drop_fragments(slot);
        if (was_rekey) {
          stats_.ptk_rekeys++;
        } else {
          state_ = StaState::connected;
          state_enter_us_ = now_us;
          last_beacon_us_ = now_us;
        }
      }
      return;
    }

    // Path B: Authenticated M3 retransmission after PTK installation (e.g.
    // prior M4 was lost). Re-acknowledge with M4 matching the AP's protection
    // mode without reinstalling keys or resetting packet numbers (KRACK-safe).
    if (ptk_installed_ && state_ == StaState::connected &&
        verify_eapol_mic(kck_, eapol, eapol_len) &&
        crypto::ct_equal(kf.key_nonce, active_anonce_, 32U)) {
      uint8_t unwrapped[256];
      size_t unwrapped_len = 0U;
      if (!crypto::aes_key_unwrap(kek_, kf.key_data, kf.key_data_len, unwrapped,
                                  sizeof(unwrapped), unwrapped_len)) {
        return;
      }

      GtkInfo gtk{};
      if (extract_gtk_kde(unwrapped, unwrapped_len, gtk)) {
        (void)install_gtk_if_changed(gtk, kf.key_rsc);
      }

      last_eapol_replay_ = kf.replay_counter;
      have_eapol_replay_ = true;

      uint8_t m4[160];
      const uint16_t m4_info = static_cast<uint16_t>(
          kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoMic | kKeyInfoSecure);
      const size_t m4_len =
          build_eapol_key(m4, sizeof(m4), m4_info, 0U, kf.replay_counter,
                          nullptr, nullptr, 0U, kck_);
      if (m4_len > 0U) {
        (void)send_eapol_frame(m4, m4_len, was_encrypted);
      }
    }
    return;
  }

  // Group Key Handshake Message 1 (GTK rotation): Pairwise=0, Ack=1, Mic=1,
  // Secure=1, Encrypted=1.
  if (!pairwise && ack && mic && secure && enc_kd && ptk_installed_ &&
      state_ == StaState::connected) {
    if (!verify_eapol_mic(kck_, eapol, eapol_len)) return;

    uint8_t unwrapped[256];
    size_t unwrapped_len = 0U;
    if (!crypto::aes_key_unwrap(kek_, kf.key_data, kf.key_data_len, unwrapped,
                                sizeof(unwrapped), unwrapped_len)) {
      return;
    }
    GtkInfo gtk{};
    if (!extract_gtk_kde(unwrapped, unwrapped_len, gtk)) return;

    // Preserve the GTK receive replay watermark when acknowledging a Group M1
    // retry carrying an already-installed GTK (KRACK-safe).
    if (install_gtk_if_changed(gtk, kf.key_rsc)) {
      stats_.gtk_rotations++;
    }
    last_eapol_replay_ = kf.replay_counter;
    have_eapol_replay_ = true;

    uint8_t gm2[160];
    const uint16_t gm2_info = static_cast<uint16_t>(
        kKeyInfoVersionAes | kKeyInfoMic | kKeyInfoSecure);
    const size_t gm2_len =
        build_eapol_key(gm2, sizeof(gm2), gm2_info, 0U, kf.replay_counter,
                        nullptr, nullptr, 0U, kck_);
    if (gm2_len > 0U) {
      (void)send_eapol_frame(gm2, gm2_len, true);
    }
  }
}

// Lost or gave up on the current BSS: forget its keys, then scan for the
// network again or go idle.
void WifiSta::drop_link(uint64_t now_us) {
  stats_.disconnects++;
  reset_connection_state();
  const bool rescan = auto_reconnect_ && connect_requested_;
  mac_.set_bssid_filter(nullptr, false);
  mac_.set_scan_filter(rescan, false);
  if (!rescan) {
    state_ = StaState::idle;
    return;
  }
  state_ = StaState::scanning;
  state_enter_us_ = now_us;
  last_tx_retry_us_ = now_us;
  scan_channel_ = hint_channel_ != 0U ? hint_channel_ : 1U;
  send_probe_on_channel(scan_channel_);
}

void WifiSta::handle_mgmt_frame(const MacHeader& hdr, const uint8_t* mpdu,
                                size_t len, const hal::WifiRxMeta& meta,
                                uint64_t now_us) {
  if (hdr.subtype == kMgmtBeacon || hdr.subtype == kMgmtProbeResp) {
    BeaconInfo info{};
    if (!parse_beacon_or_probe_resp(mpdu, len, meta.rssi_dbm, info)) return;
    if (info.channel == 0U) info.channel = channel_;

    if (state_ == StaState::scanning) {
      record_scan_result(info);
      if (connect_requested_ && info.ssid_len == target_ssid_len_ &&
          std::memcmp(info.ssid, target_ssid_, target_ssid_len_) == 0) {
        const bool ap_privacy = (info.capability & 0x0010U) != 0U;
        if (use_wpa2_ ? info.has_wpa2_ccmp_psk : !ap_privacy) {
          enter_auth(info, now_us);
        }
      }
    } else if (mac_equal(info.bssid, bssid_)) {
      last_beacon_us_ = now_us;
      last_rssi_dbm_ = meta.rssi_dbm;
      stats_.beacons_rx++;
    }
    return;
  }

  if (hdr.subtype == kMgmtAction) {
    if (vendor_cb_ != nullptr) {
      uint8_t src[6]{};
      uint8_t oui[3]{};
      const uint8_t* body = nullptr;
      size_t body_len = 0U;
      if (parse_vendor_action(mpdu, len, src, oui, body, body_len)) {
        // Nothing is half-done here, so let the callback transmit a reply.
        busy_.store(false, std::memory_order_release);
        vendor_cb_(src, oui, body, body_len, meta.rssi_dbm);
        busy_.store(true, std::memory_order_release);
      }
    }
    return;
  }

  // Remaining management frames require an active BSS context and must come
  // from our target BSSID and address us. An AP that restarts or shuts down
  // may send one broadcast deauth/disassoc for all of its stations.
  if (state_ == StaState::idle || state_ == StaState::scanning) return;
  if (!mac_equal(hdr.addr3, bssid_)) return;
  const bool is_teardown =
      hdr.subtype == kMgmtDeauth || hdr.subtype == kMgmtDisassoc;
  if (!mac_equal(hdr.addr1, sta_mac_) &&
      !(is_teardown && is_multicast_mac(hdr.addr1))) {
    return;
  }

  if (hdr.subtype == kMgmtAuth && state_ == StaState::authenticating) {
    uint16_t alg = 0U;
    uint16_t seq = 0U;
    uint16_t status = 0U;
    if (parse_auth_resp(mpdu, len, alg, seq, status) && alg == 0U &&
        seq == 2U && status == 0U) {
      state_ = StaState::associating;
      state_enter_us_ = now_us;
      last_tx_retry_us_ = now_us;
      retry_count_ = 0U;
      send_assoc();
    }
    return;
  }

  if (hdr.subtype == kMgmtAssocResp && state_ == StaState::associating) {
    uint16_t status = 0U;
    uint16_t aid = 0U;
    if (parse_assoc_resp(mpdu, len, status, aid) && status == 0U) {
      aid_ = aid;
      last_beacon_us_ = now_us;
      if (use_wpa2_) {
        state_ = StaState::handshake_4way;
        state_enter_us_ = now_us;
      } else {
        state_ = StaState::connected;
        state_enter_us_ = now_us;
      }
    }
    return;
  }

  if (is_teardown) {
    drop_link(now_us);
  }
}

void WifiSta::drop_fragments(FragSlot& slot) {
  stats_.fragment_drop += slot.next;
  slot.next = 0U;
  slot.start_us = 0ULL;
}

bool WifiSta::add_fragment(const MacHeader& hdr, size_t tid_slot, uint64_t pn,
                           uint64_t now_us, const uint8_t*& body, size_t& len) {
  const auto seq = static_cast<uint16_t>(hdr.seq_ctrl >> 4);
  const auto number = static_cast<uint8_t>(hdr.seq_ctrl & 0x0FU);
  FragSlot* slot = nullptr;

  if (number == 0U) {
    // The AP sends the frames of one TID in turn, so a new one means that the
    // rest of the one before it will not come. Otherwise take a free slot, or
    // the oldest.
    slot = &frag_slots_[0];
    for (FragSlot& s : frag_slots_) {
      if (s.next != 0U && s.tid_slot == tid_slot) {
        slot = &s;
        break;
      }
      if (s.start_us < slot->start_us) slot = &s;
    }
    drop_fragments(*slot);
    slot->start_us = now_us;
    slot->seq = seq;
    slot->len = 0U;
    slot->tid_slot = static_cast<uint8_t>(tid_slot);
    slot->encrypted = hdr.protected_frame;
    std::memcpy(slot->src_mac, hdr.addr3, 6U);
  } else {
    // Take only what the sender of the first fragment can have sent: encrypted
    // like it (CVE-2020-26147), and under the very next packet number
    // (CVE-2020-26146).
    for (FragSlot& s : frag_slots_) {
      if (s.next == number && s.seq == seq && s.tid_slot == tid_slot &&
          s.encrypted == hdr.protected_frame &&
          (!s.encrypted || pn == s.pn + 1U) &&
          mac_equal(s.src_mac, hdr.addr3) &&
          now_us - s.start_us <= kFragmentLifetimeUs) {
        slot = &s;
        break;
      }
    }
    if (slot == nullptr) {
      stats_.fragment_drop++;
      return false;
    }
  }

  slot->next++;
  if (len > sizeof(slot->data) - slot->len) {
    drop_fragments(*slot);
    return false;
  }
  std::memcpy(slot->data + slot->len, body, len);
  slot->len = static_cast<uint16_t>(slot->len + len);
  slot->pn = pn;
  if (hdr.more_fragments) return false;

  body = slot->data;
  len = slot->len;
  slot->next = 0U;
  slot->start_us = 0ULL;
  stats_.reassembled++;
  return true;
}

void WifiSta::handle_data_frame(const MacHeader& hdr, uint8_t* mpdu, size_t len,
                                uint64_t now_us) {
  if (state_ != StaState::handshake_4way && state_ != StaState::connected) {
    return;
  }
  // Ignore Null-Data frames (subtype bit 2 set: Null=4, QoS-Null=12).
  if ((hdr.subtype & 0x04U) != 0U) return;
  // Require FromDS=1, ToDS=0 and matching BSSID (A2).
  if (!hdr.from_ds || hdr.to_ds || !mac_equal(hdr.addr2, bssid_)) return;

  const bool mcast = is_multicast_mac(hdr.addr1);
  if (!mcast && !mac_equal(hdr.addr1, sta_mac_)) return;
  // The AP repeats our own broadcasts (SA = A3) to the whole BSS, us included.
  if (mcast && mac_equal(hdr.addr3, sta_mac_)) return;
  const bool fragment = hdr.more_fragments || (hdr.seq_ctrl & 0x000FU) != 0U;
  // Only unicast frames are ever fragmented (CVE-2020-26145).
  if (mcast && fragment) {
    stats_.fragment_drop++;
    return;
  }

  // TID 0..15 for QoS Data, 16 for non-QoS Data.
  const size_t tid_slot =
      hdr.is_qos ? static_cast<size_t>(hdr.qos_tid & 0x0FU) : 16U;

  // The AP's MAC resends a frame, with Retry set, when our ACK was lost.
  if (!mcast) {
    if (hdr.retry && hdr.seq_ctrl == last_seq_ctrl_[tid_slot]) {
      stats_.duplicate_drop++;
      return;
    }
    last_seq_ctrl_[tid_slot] = hdr.seq_ctrl;
  }

  uint8_t* llc_body = mpdu + hdr.header_len;
  size_t llc_len = len - hdr.header_len;
  uint64_t pn = 0ULL;

  if (hdr.protected_frame) {
    uint8_t key_id = 0U;
    if (!crypto::ccmp_peek_header(mpdu, len, pn, key_id)) {
      stats_.decrypt_fail++;
      return;
    }
    const uint8_t* key = nullptr;
    uint64_t* last_pn = nullptr;
    if (mcast) {
      if (key_id >= 4U || !gtk_valid_[key_id]) {
        stats_.decrypt_fail++;
        return;
      }
      key = gtk_[key_id];
      last_pn = &rx_pn_gtk_[key_id][tid_slot];
    } else {
      if (!ptk_installed_ || key_id != 0U) {
        stats_.decrypt_fail++;
        return;
      }
      key = tk_;
      last_pn = &rx_pn_ptk_[tid_slot];
    }

    if (pn <= *last_pn) {
      stats_.replay_drop++;
      return;
    }

    // Decrypt in place, past the 8-byte CCMP header.
    llc_body += 8U;
    if (!crypto::ccmp_decrypt(key, mpdu, len, llc_body, len, llc_len, pn,
                              key_id)) {
      stats_.decrypt_fail++;
      return;
    }
    *last_pn = pn;
  }

  // From here on a fragment must not be taken for a whole frame: the first
  // would arrive truncated, and the body of a later one is sender-chosen bytes
  // that could pass for an LLC/SNAP header (CVE-2020-26142).
  const uint8_t* body = llc_body;
  if (fragment && !add_fragment(hdr, tid_slot, pn, now_us, body, llc_len)) {
    return;
  }

  uint16_t ethertype = 0U;
  const uint8_t* payload = nullptr;
  size_t payload_len = 0U;
  if (!parse_llc_snap(body, llc_len, ethertype, payload, payload_len)) {
    return;
  }

  if (ethertype == kEtherTypeEapol) {
    if (!mcast) handle_eapol(payload, payload_len, hdr.protected_frame, now_us);
    return;
  }

  // Drop cleartext non-EAPOL data when WPA2 is required. Cleartext EAPOL stays
  // acceptable after PTK installation because an AP that never got our M4
  // retransmits M3 in the clear; handle_eapol() requires a valid MIC or
  // encryption from then on.
  if (use_wpa2_ && !hdr.protected_frame) return;
  if (state_ != StaState::connected) return;

  EthSlot* const slot = eth_rx_.reserve();
  if (slot == nullptr) {
    stats_.queue_drop++;
    return;
  }
  const size_t eth_len =
      llc_to_eth(hdr, body, llc_len, slot->data, sizeof(slot->data));
  if (eth_len == 0U) return;
  slot->len = static_cast<uint16_t>(eth_len);
  slot->epoch = eth_epoch_.load(std::memory_order_relaxed);
  eth_rx_.commit();
  stats_.data_rx++;
}

void WifiSta::handle_rx_frame(uint8_t* mpdu, size_t len,
                              const hal::WifiRxMeta& meta, uint64_t now_us) {
  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return;
  if (hdr.type == kFrameTypeMgmt) {
    // The management frames used here are short; fragments of others are not
    // reassembled.
    if (hdr.more_fragments || (hdr.seq_ctrl & 0x000FU) != 0U) {
      stats_.fragment_drop++;
      return;
    }
    handle_mgmt_frame(hdr, mpdu, len, meta, now_us);
  } else if (hdr.type == kFrameTypeData) {
    handle_data_frame(hdr, mpdu, len, now_us);
  }
}

void WifiSta::poll(uint64_t now_us) {
  const Guard polling(polling_);
  const Guard guard(busy_);
  if (!polling || !guard || !initialized_) return;
  mac_.poll();

  // Take the received frames from the MAC. Once the queue for recv_eth() is
  // full, leave the rest in the MAC's buffers until the caller has had a chance
  // to read. If it read nothing since the last poll(), go on regardless: the
  // link needs its beacons and key updates.
  hal::WifiRxMeta meta{};
  const bool reading = eth_rx_.free() > 0U;
  for (int i = 0; i < 16; i++) {
    if (reading && eth_rx_.free() == 0U) break;
    const size_t n = mac_.receive(rx_mpdu_buf_, sizeof(rx_mpdu_buf_), meta);
    if (n == 0U) break;
    handle_rx_frame(rx_mpdu_buf_, n, meta, now_us);
  }

  // State timers & retries.
  switch (state_) {
    case StaState::idle:
      break;

    case StaState::scanning:
      if (restart_dwell_) {
        restart_dwell_ = false;
        last_tx_retry_us_ = now_us;
      }
      if ((now_us - last_tx_retry_us_) >= kScanDwellUs) {
        last_tx_retry_us_ = now_us;
        if (connect_requested_ && hint_channel_ != 0U) {
          send_probe_on_channel(hint_channel_);
        } else if (scan_channel_ < 13U) {
          scan_channel_++;
          send_probe_on_channel(scan_channel_);
        } else if (connect_requested_) {
          scan_channel_ = 1U;
          send_probe_on_channel(scan_channel_);
        } else {
          // One-shot passive/active scan finished.
          mac_.set_scan_filter(false, false);
          state_ = StaState::idle;
        }
      }
      break;

    case StaState::authenticating:
      if ((now_us - last_tx_retry_us_) >= kAuthRetryUs) {
        last_tx_retry_us_ = now_us;
        if (++retry_count_ <= kMaxRetries) {
          send_auth();
        } else {
          drop_link(now_us);
        }
      }
      break;

    case StaState::associating:
      if ((now_us - last_tx_retry_us_) >= kAssocRetryUs) {
        last_tx_retry_us_ = now_us;
        if (++retry_count_ <= kMaxRetries) {
          send_assoc();
        } else {
          drop_link(now_us);
        }
      }
      break;

    case StaState::handshake_4way:
      if ((now_us - state_enter_us_) >= kHandshakeTimeoutUs) {
        drop_link(now_us);
      }
      break;

    case StaState::connected:
      if ((now_us - last_beacon_us_) >= kBeaconTimeoutUs) {
        drop_link(now_us);
      }
      break;
  }
}

bool WifiSta::send_eth(const uint8_t* eth_frame, size_t len) {
  const Guard guard(busy_);
  if (!guard || !initialized_ || state_ != StaState::connected ||
      eth_frame == nullptr || len < 14U || len > kMaxEthFrameBytes) {
    return false;
  }
  if (use_wpa2_ && !ptk_installed_) return false;
  size_t llc_len = 0U;
  if (!eth_to_80211_parts(eth_frame, len, bssid_, tx_seq_++, tx_mpdu_buf_,
                          tx_llc(use_wpa2_), kMaxTxLlcBytes, llc_len)) {
    return false;
  }
  hal::WifiTxRate rate = data_rate_;
  if (hal::is_ht_rate(rate) && !ap_has_ht_) {
    rate = hal::WifiTxRate::g_24m;
  }
  if (!send_data_mpdu(llc_len, use_wpa2_, rate)) return false;
  stats_.data_tx++;
  return true;
}

size_t WifiSta::recv_eth(uint8_t* out, size_t max_len) {
  if (out == nullptr || max_len == 0U) return 0U;
  size_t n = 0U;
  while (n == 0U) {
    const EthSlot* const slot = eth_rx_.peek();
    if (slot == nullptr) break;
    if (slot->epoch == eth_epoch_.load(std::memory_order_acquire)) {
      n = slot->len < max_len ? slot->len : max_len;
      std::memcpy(out, slot->data, n);
    }
    eth_rx_.consume();
  }
  return n;
}

bool WifiSta::send_vendor_action(const uint8_t dst[6], const uint8_t oui[3],
                                 const uint8_t* body, size_t body_len,
                                 hal::WifiTxRate rate) {
  const Guard guard(busy_);
  if (!guard || !initialized_ || dst == nullptr || oui == nullptr) return false;
  static constexpr uint8_t kBcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  const uint8_t* bssid_use = (state_ == StaState::connected) ? bssid_ : kBcast;
  const size_t n =
      build_vendor_action(tx_mpdu_buf_, sizeof(tx_mpdu_buf_), dst, sta_mac_,
                          bssid_use, tx_seq_++, oui, body, body_len);
  if (n == 0U) return false;
  return mac_.transmit(tx_mpdu_buf_, n, rate, !is_multicast_mac(dst));
}

}  // namespace mucore::wifi

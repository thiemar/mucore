// Host ASan+UBSan end-to-end simulation of mucore::wifi::WifiSta against an
// in-memory IEEE 802.11g/n WPA2-PSK AP over a mock hal::WifiMac:
//   - Active channel scan & RSN/HT beacon parsing
//   - Open System Auth + Assoc + full 4-way handshake (M1..M4 + RFC 3394 GTK)
//   - Bidirectional AES-128-CCMP unicast + GTK broadcast Ethernet II frames
//   - Replay & tamper rejection, cleartext drop under WPA2
//   - GTK group key rotation (Group M1 -> Group M2)
//   - Vendor Action (ESP-NOW) frame TX/RX
//   - Deauth & beacon-loss automatic reconnect
//   - Open (non-WPA2) association & data exchange
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/crypto.hpp"
#include "mucore/wifi/frame.hpp"
#include "mucore/wifi/sta.hpp"

using namespace mucore::wifi;

namespace {

struct SimFrame {
  uint16_t len = 0;
  mucore::hal::WifiRxMeta meta{};
  uint8_t data[mucore::hal::WifiMac::max_mpdu_bytes]{};
};

// In-memory mock WifiMac connecting WifiSta to a simulated AP.
class MockWifiMac final : public mucore::hal::WifiMac {
 public:
  bool open(const uint8_t mac_addr[6]) override {
    std::memcpy(mac_, mac_addr, 6U);
    open_ = true;
    rx_.clear();
    tx_.clear();
    return true;
  }
  void close() override { open_ = false; }
  bool is_open() const override { return open_; }

  bool set_channel(uint8_t ch, uint8_t) override {
    channel_ = ch;
    return true;
  }
  uint8_t channel() const override { return channel_; }

  void set_bssid_filter(const uint8_t bssid[6], bool enable) override {
    bssid_filter_en_ = enable;
    if (enable && bssid != nullptr) std::memcpy(bssid_filter_, bssid, 6U);
  }
  void set_scan_filter(bool beacons, bool mgmt_and_data) override {
    scan_beacons_ = beacons;
    scan_all_ = mgmt_and_data;
  }

  bool transmit(const uint8_t* mpdu, size_t len, mucore::hal::WifiTxRate,
                bool) override {
    if (!open_ || len > max_mpdu_bytes) return false;
    SimFrame f{};
    f.len = static_cast<uint16_t>(len);
    f.meta.channel = channel_;
    std::memcpy(f.data, mpdu, len);
    tx_done_++;
    return tx_.push(f);
  }

  size_t receive(uint8_t* out, size_t max_len,
                 mucore::hal::WifiRxMeta& meta) override {
    SimFrame f{};
    if (!rx_.pop(f)) return 0U;
    meta = f.meta;
    const size_t n = f.len < max_len ? f.len : max_len;
    std::memcpy(out, f.data, n);
    return n;
  }

  // Test harness helpers: inject air -> STA and pop STA -> air.
  bool inject_rx(const uint8_t* mpdu, size_t len, uint8_t ch,
                 int8_t rssi = -48) {
    if (ch != channel_) return false;
    SimFrame f{};
    f.len = static_cast<uint16_t>(len);
    f.meta.channel = ch;
    f.meta.rssi_dbm = rssi;
    std::memcpy(f.data, mpdu, len);
    return rx_.push(f);
  }

  bool pop_tx(SimFrame& out) { return tx_.pop(out); }

  uint32_t tx_done_count() const override { return tx_done_; }
  bool bssid_filter_enabled() const { return bssid_filter_en_; }

 private:
  bool open_ = false;
  uint8_t mac_[6]{};
  uint8_t channel_ = 1U;
  uint8_t bssid_filter_[6]{};
  bool bssid_filter_en_ = false;
  bool scan_beacons_ = false;
  bool scan_all_ = false;
  uint32_t tx_done_ = 0U;
  mucore::SpscRing<SimFrame, 16> rx_{};
  mucore::SpscRing<SimFrame, 16> tx_{};
};

// Minimal simulated IEEE 802.11g/n WPA2-PSK AP.
class SimAp {
 public:
  SimAp(const uint8_t bssid[6], const char* ssid, const char* pass,
        uint8_t channel)
      : ssid_(ssid), channel_(channel), wpa2_(pass != nullptr && pass[0] != 0) {
    std::memcpy(bssid_, bssid, 6U);
    if (wpa2_) {
      crypto::derive_pmk(pass, std::strlen(pass),
                         reinterpret_cast<const uint8_t*>(ssid),
                         std::strlen(ssid), pmk_);
    }
    for (uint8_t i = 0; i < 32U; i++)
      anonce_[i] = static_cast<uint8_t>(0xA0U + i);
    for (uint8_t i = 0; i < 16U; i++) gtk_[i] = static_cast<uint8_t>(0x30U + i);
  }

  void send_beacon(MockWifiMac& mac) {
    uint8_t buf[256]{};
    static constexpr uint8_t kBcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    buf[0] = static_cast<uint8_t>(kMgmtBeacon << 4);
    std::memcpy(buf + 4U, kBcast, 6U);
    std::memcpy(buf + 10U, bssid_, 6U);
    std::memcpy(buf + 16U, bssid_, 6U);
    // 12-byte fixed beacon body: timestamp(8) + interval(2) + cap(2).
    buf[32] = 0x64U;                  // 100 TU
    buf[34] = wpa2_ ? 0x11U : 0x01U;  // ESS | Privacy
    size_t pos = 36U;
    // SSID IE (0)
    const size_t slen = std::strlen(ssid_);
    buf[pos++] = 0U;
    buf[pos++] = static_cast<uint8_t>(slen);
    std::memcpy(buf + pos, ssid_, slen);
    pos += slen;
    // DS Param Set IE (3)
    buf[pos++] = 3U;
    buf[pos++] = 1U;
    buf[pos++] = channel_;
    // HT Caps IE (45)
    buf[pos++] = 45U;
    buf[pos++] = 26U;
    buf[pos] = 0x2CU;
    pos += 26U;
    if (wpa2_) {
      pos += build_wpa2_rsn_ie(buf + pos, sizeof(buf) - pos, 4U);
    }
    (void)mac.inject_rx(buf, pos, channel_, -42);
  }

  void send_deauth(MockWifiMac& mac, const uint8_t sta_mac[6]) {
    uint8_t buf[64]{};
    const size_t n =
        build_deauth(buf, sizeof(buf), sta_mac, bssid_, bssid_, seq_++, 7U);
    (void)mac.inject_rx(buf, n, channel_);
    ptk_ready_ = false;
  }

  // Send an AP -> STA Ethernet II frame (encrypted with PTK if unicast, GTK if
  // multicast/broadcast, or cleartext on open network). When qos_tid >= 0,
  // encodes a 26-byte QoS Data header with the given TID (0..15).
  void send_eth_to_sta(MockWifiMac& mac, const uint8_t* eth, size_t eth_len,
                       bool force_cleartext = false, uint64_t override_pn = 0,
                       int qos_tid = -1) {
    assert(eth_len >= 14U);
    const uint8_t* dst = eth;
    const uint8_t* src = eth + 6U;
    const uint16_t et = static_cast<uint16_t>((eth[12] << 8) | eth[13]);
    uint8_t hdr[26]{};
    build_data_header(hdr, 24U, false, true, dst, bssid_, src, seq_++);
    size_t hdr_len = 24U;
    if (qos_tid >= 0) {
      hdr[0] = 0x88U;  // QoS Data
      hdr[24] = static_cast<uint8_t>(qos_tid & 0x0FU);
      hdr[25] = 0x00U;
      hdr_len = 26U;
    }
    uint8_t llc[1600]{};
    const size_t llc_len =
        build_llc_snap(llc, sizeof(llc), et, eth + 14U, eth_len - 14U);
    uint8_t mpdu[1600]{};
    if (wpa2_ && !force_cleartext) {
      const bool mcast = (dst[0] & 1U) != 0U;
      const uint64_t pn = override_pn != 0ULL
                              ? override_pn
                              : (mcast ? tx_pn_gtk_++ : tx_pn_ptk_++);
      const uint8_t* key = mcast ? gtk_ : (ptk_ + 32U);
      const uint8_t kid = mcast ? gtk_id_ : 0U;
      const size_t n = crypto::ccmp_encrypt(key, kid, pn, hdr, hdr_len, llc,
                                            llc_len, mpdu, sizeof(mpdu));
      assert(n > 0U);
      (void)mac.inject_rx(mpdu, n, channel_);
    } else {
      std::memcpy(mpdu, hdr, hdr_len);
      std::memcpy(mpdu + hdr_len, llc, llc_len);
      (void)mac.inject_rx(mpdu, hdr_len + llc_len, channel_);
    }
  }

  // Initiate WPA2 Pairwise PTK rekey while already connected (encrypted under
  // the currently active PTK until M4 completes).
  void start_ptk_rekey(MockWifiMac& mac, const uint8_t sta_mac[6]) {
    assert(ptk_ready_);
    for (uint8_t i = 0; i < 32U; i++) {
      pending_anonce_[i] = static_cast<uint8_t>(anonce_[i] ^ 0x5AU);
    }
    rekey_in_progress_ = true;
    uint8_t m1[160]{};
    const uint16_t ki = static_cast<uint16_t>(kKeyInfoVersionAes |
                                              kKeyInfoPairwise | kKeyInfoAck);
    const size_t m1_len =
        build_eapol_key(m1, sizeof(m1), ki, 16U, ++replay_, pending_anonce_,
                        nullptr, 0U, nullptr);
    send_eapol(mac, sta_mac, m1, m1_len, true);
  }

  // Retransmit M3 for the currently installed PTK (e.g. simulating a lost M4).
  void retransmit_m3(MockWifiMac& mac, const uint8_t sta_mac[6],
                     bool encrypted) {
    assert(ptk_ready_);
    uint8_t kd[48]{};
    size_t pos = build_wpa2_rsn_ie(kd, sizeof(kd), 4U);
    kd[pos++] = 0xDDU;
    kd[pos++] = 22U;
    kd[pos++] = 0x00U;
    kd[pos++] = 0x0FU;
    kd[pos++] = 0xACU;
    kd[pos++] = 0x01U;
    kd[pos++] = gtk_id_;
    kd[pos++] = 0x00U;
    std::memcpy(kd + pos, gtk_, 16U);
    pos += 16U;
    kd[pos++] = 0xDDU;
    kd[pos++] = 0x00U;
    assert(pos == 48U);

    uint8_t wrapped[64]{};
    size_t wlen = 0U;
    assert(crypto::aes_key_wrap(ptk_ + 16U, kd, pos, wrapped, sizeof(wrapped),
                                wlen));
    uint8_t m3[256]{};
    const uint16_t ki = static_cast<uint16_t>(
        kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoInstall | kKeyInfoAck |
        kKeyInfoMic | kKeyInfoSecure | kKeyInfoEncrypted);
    const size_t m3_len =
        build_eapol_key(m3, sizeof(m3), ki, 16U, ++replay_, anonce_, wrapped,
                        static_cast<uint16_t>(wlen), ptk_);
    send_eapol(mac, sta_mac, m3, m3_len, encrypted);
  }

  // Send a stale-replay M1 while connected (must be ignored by STA).
  void send_stale_m1(MockWifiMac& mac, const uint8_t sta_mac[6]) {
    uint8_t stale_anonce[32]{};
    std::memset(stale_anonce, 0xEE, sizeof(stale_anonce));
    uint8_t m1[160]{};
    const uint16_t ki = static_cast<uint16_t>(kKeyInfoVersionAes |
                                              kKeyInfoPairwise | kKeyInfoAck);
    const size_t m1_len = build_eapol_key(m1, sizeof(m1), ki, 16U, replay_,
                                          stale_anonce, nullptr, 0U, nullptr);
    send_eapol(mac, sta_mac, m1, m1_len, true);
  }

  // Initiate WPA2 Group Key Handshake (rotate GTK to a new key & key_id).
  void rotate_gtk(MockWifiMac& mac, const uint8_t sta_mac[6], uint8_t new_id,
                  const uint8_t new_gtk[16]) {
    gtk_id_ = new_id;
    std::memcpy(gtk_, new_gtk, 16U);
    tx_pn_gtk_ = 1ULL;

    // Build GTK KDE (24 bytes = multiple of 8).
    uint8_t kde[24]{};
    kde[0] = 0xDDU;
    kde[1] = 22U;
    kde[2] = 0x00U;
    kde[3] = 0x0FU;
    kde[4] = 0xACU;
    kde[5] = 0x01U;
    kde[6] = static_cast<uint8_t>(gtk_id_ & 0x03U);
    kde[7] = 0x00U;
    std::memcpy(kde + 8U, gtk_, 16U);

    uint8_t wrapped[64]{};
    size_t wlen = 0U;
    assert(crypto::aes_key_wrap(ptk_ + 16U, kde, sizeof(kde), wrapped,
                                sizeof(wrapped), wlen));
    uint8_t eapol[256]{};
    const uint16_t ki =
        static_cast<uint16_t>(kKeyInfoVersionAes | kKeyInfoAck | kKeyInfoMic |
                              kKeyInfoSecure | kKeyInfoEncrypted);
    const size_t elen =
        build_eapol_key(eapol, sizeof(eapol), ki, 16U, ++replay_, nullptr,
                        wrapped, static_cast<uint16_t>(wlen), ptk_);
    send_eapol(mac, sta_mac, eapol, elen, true);
  }

  // Process all pending frames sent by the STA.
  void step(MockWifiMac& mac) {
    SimFrame f{};
    while (mac.pop_tx(f)) {
      if (f.meta.channel != channel_) continue;
      MacHeader hdr{};
      if (!parse_mac_header(f.data, f.len, hdr)) continue;

      if (hdr.type == kFrameTypeMgmt) {
        if (hdr.subtype == kMgmtProbeReq) {
          send_beacon(mac);
        } else if (hdr.subtype == kMgmtAuth) {
          uint8_t resp[64]{};
          const size_t n = build_auth_open(resp, sizeof(resp), hdr.addr2,
                                           bssid_, seq_++, 2U, 0U);
          // Fix BSSID (addr3 = bssid_) and addr1 = sta_mac.
          std::memcpy(resp + 4U, hdr.addr2, 6U);
          std::memcpy(resp + 10U, bssid_, 6U);
          std::memcpy(resp + 16U, bssid_, 6U);
          (void)mac.inject_rx(resp, n, channel_);
        } else if (hdr.subtype == kMgmtAssocReq) {
          uint8_t resp[64]{};
          resp[0] = static_cast<uint8_t>(kMgmtAssocResp << 4);
          std::memcpy(resp + 4U, hdr.addr2, 6U);
          std::memcpy(resp + 10U, bssid_, 6U);
          std::memcpy(resp + 16U, bssid_, 6U);
          resp[24] = 0x11U;  // cap
          resp[26] = 0x00U;  // status = 0
          resp[28] = 0x07U;  // AID = 7
          resp[29] = 0xC0U;
          (void)mac.inject_rx(resp, 30U, channel_);

          if (wpa2_) {
            // Send 4-way handshake M1.
            uint8_t m1[160]{};
            const uint16_t ki = static_cast<uint16_t>(
                kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoAck);
            const size_t m1_len =
                build_eapol_key(m1, sizeof(m1), ki, 16U, ++replay_, anonce_,
                                nullptr, 0U, nullptr);
            send_eapol(mac, hdr.addr2, m1, m1_len, false);
          }
        }
      } else if (hdr.type == kFrameTypeData) {
        uint8_t pt_buf[1600]{};
        const uint8_t* body = f.data + hdr.header_len;
        size_t body_len = f.len - hdr.header_len;
        if (hdr.protected_frame) {
          size_t pt_len = 0U;
          uint64_t pn = 0ULL;
          uint8_t kid = 0U;
          assert(ptk_ready_);
          assert(crypto::ccmp_decrypt(ptk_ + 32U, f.data, f.len, pt_buf,
                                      sizeof(pt_buf), pt_len, pn, kid));
          body = pt_buf;
          body_len = pt_len;
        }
        uint16_t et = 0U;
        const uint8_t* pl = nullptr;
        size_t pl_len = 0U;
        if (!parse_llc_snap(body, body_len, et, pl, pl_len)) continue;
        if (et == kEtherTypeEapol) {
          handle_sta_eapol(mac, hdr.addr2, pl, pl_len);
        } else {
          // Record received STA -> AP Ethernet II frame.
          std::memcpy(last_rx_eth_, hdr.addr3, 6U);
          std::memcpy(last_rx_eth_ + 6U, hdr.addr2, 6U);
          last_rx_eth_[12] = static_cast<uint8_t>(et >> 8);
          last_rx_eth_[13] = static_cast<uint8_t>(et & 0xFFU);
          std::memcpy(last_rx_eth_ + 14U, pl, pl_len);
          last_rx_eth_len_ = 14U + pl_len;
          rx_eth_count_++;
        }
      }
    }
  }

  uint32_t rx_eth_count() const { return rx_eth_count_; }
  size_t last_rx_eth_len() const { return last_rx_eth_len_; }
  const uint8_t* last_rx_eth() const { return last_rx_eth_; }
  uint32_t m4_count() const { return m4_count_; }
  uint32_t group_m2_count() const { return group_m2_count_; }

 private:
  void send_eapol(MockWifiMac& mac, const uint8_t sta_mac[6],
                  const uint8_t* eapol, size_t elen, bool encrypt) {
    uint8_t hdr[24]{};
    build_data_header(hdr, sizeof(hdr), false, true, sta_mac, bssid_, bssid_,
                      seq_++);
    uint8_t llc[512]{};
    const size_t llc_len =
        build_llc_snap(llc, sizeof(llc), kEtherTypeEapol, eapol, elen);
    uint8_t mpdu[600]{};
    if (encrypt) {
      const size_t n =
          crypto::ccmp_encrypt(ptk_ + 32U, 0U, tx_pn_ptk_++, hdr, 24U, llc,
                               llc_len, mpdu, sizeof(mpdu));
      assert(n > 0U);
      (void)mac.inject_rx(mpdu, n, channel_);
    } else {
      std::memcpy(mpdu, hdr, 24U);
      std::memcpy(mpdu + 24U, llc, llc_len);
      (void)mac.inject_rx(mpdu, 24U + llc_len, channel_);
    }
  }

  void handle_sta_eapol(MockWifiMac& mac, const uint8_t sta_mac[6],
                        const uint8_t* eapol, size_t elen) {
    EapolKeyFrame kf{};
    assert(parse_eapol_key(eapol, elen, kf));
    const bool pairwise = (kf.key_info & kKeyInfoPairwise) != 0U;
    const bool secure = (kf.key_info & kKeyInfoSecure) != 0U;

    if (pairwise && !secure) {
      // M2 from STA: derive PTK (pending if rekeying), verify MIC, send M3.
      const uint8_t* anonce = rekey_in_progress_ ? pending_anonce_ : anonce_;
      uint8_t* target_ptk = rekey_in_progress_ ? pending_ptk_ : ptk_;
      crypto::derive_ptk_384(pmk_, bssid_, sta_mac, anonce, kf.key_nonce,
                             target_ptk);
      assert(verify_eapol_mic(target_ptk, eapol, elen));
      if (!rekey_in_progress_) {
        ptk_ready_ = true;
      }

      // Key Data = RSN IE (22 B) + GTK KDE (24 B) + 0xDD pad (2 B) = 48 B.
      uint8_t kd[48]{};
      size_t pos = build_wpa2_rsn_ie(kd, sizeof(kd), 4U);
      kd[pos++] = 0xDDU;
      kd[pos++] = 22U;
      kd[pos++] = 0x00U;
      kd[pos++] = 0x0FU;
      kd[pos++] = 0xACU;
      kd[pos++] = 0x01U;
      kd[pos++] = gtk_id_;
      kd[pos++] = 0x00U;
      std::memcpy(kd + pos, gtk_, 16U);
      pos += 16U;
      kd[pos++] = 0xDDU;  // RFC 3394 padding to 48 B
      kd[pos++] = 0x00U;
      assert(pos == 48U);

      uint8_t wrapped[64]{};
      size_t wlen = 0U;
      assert(crypto::aes_key_wrap(target_ptk + 16U, kd, pos, wrapped,
                                  sizeof(wrapped), wlen));

      uint8_t m3[256]{};
      const uint16_t ki = static_cast<uint16_t>(
          kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoInstall |
          kKeyInfoAck | kKeyInfoMic | kKeyInfoSecure | kKeyInfoEncrypted);
      const size_t m3_len =
          build_eapol_key(m3, sizeof(m3), ki, 16U, ++replay_, anonce, wrapped,
                          static_cast<uint16_t>(wlen), target_ptk);
      send_eapol(mac, sta_mac, m3, m3_len, rekey_in_progress_);
    } else if (pairwise && secure) {
      if (rekey_in_progress_) {
        assert(verify_eapol_mic(pending_ptk_, eapol, elen));
        std::memcpy(ptk_, pending_ptk_, sizeof(ptk_));
        std::memcpy(anonce_, pending_anonce_, sizeof(anonce_));
        tx_pn_ptk_ = 1ULL;
        rekey_in_progress_ = false;
      } else {
        assert(verify_eapol_mic(ptk_, eapol, elen));
      }
      m4_count_++;
    } else if (!pairwise && secure) {
      assert(verify_eapol_mic(ptk_, eapol, elen));
      group_m2_count_++;
    }
  }

  uint8_t bssid_[6]{};
  const char* ssid_;
  uint8_t channel_;
  bool wpa2_;
  uint8_t pmk_[32]{};
  uint8_t anonce_[32]{};
  uint8_t ptk_[48]{};
  uint8_t pending_anonce_[32]{};
  uint8_t pending_ptk_[48]{};
  bool rekey_in_progress_ = false;
  uint8_t gtk_[16]{};
  uint8_t gtk_id_ = 1U;
  bool ptk_ready_ = false;
  uint64_t replay_ = 0ULL;
  uint64_t tx_pn_ptk_ = 1ULL;
  uint64_t tx_pn_gtk_ = 1ULL;
  uint16_t seq_ = 1U;
  uint32_t m4_count_ = 0U;
  uint32_t group_m2_count_ = 0U;
  uint32_t rx_eth_count_ = 0U;
  uint8_t last_rx_eth_[1600]{};
  size_t last_rx_eth_len_ = 0U;
};

int g_vendor_rx_count = 0;
void on_vendor_rx(const uint8_t*, const uint8_t oui[3], const uint8_t* body,
                  size_t len, int8_t) {
  if (oui[0] == 0x18U && oui[1] == 0xFEU && oui[2] == 0x34U && len == 4U &&
      std::memcmp(body, "PING", 4U) == 0) {
    g_vendor_rx_count++;
  }
}

void test_wpa2_full_lifecycle() {
  const uint8_t sta_mac[6] = {0x02, 0xCA, 0xFE, 0x00, 0x00, 0x01};
  const uint8_t ap_bssid[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x06};

  MockWifiMac mac;
  WifiSta sta(mac);
  SimAp ap(ap_bssid, "MucoreLab", "supersecret123", 6U);

  assert(sta.init(sta_mac));
  sta.set_vendor_action_callback(on_vendor_rx);

  StaConfig cfg{};
  cfg.ssid = "MucoreLab";
  cfg.passphrase = "supersecret123";
  cfg.channel = 0U;  // force full channel scan until ch 6
  uint64_t now = 1000000ULL;
  assert(sta.connect(cfg, now));

  // Step time across channels 1..6 until handshake completes.
  for (int step = 0; step < 30 && !sta.is_connected(); step++) {
    ap.step(mac);
    now += 130000ULL;  // > 120 ms dwell
    sta.poll(now);
    ap.step(mac);
    sta.poll(now);
  }
  assert(sta.is_connected());
  assert(sta.channel() == 6U);
  assert(sta.assoc_id() == 7U);
  assert(mac.bssid_filter_enabled());
  assert(ap.m4_count() == 1U);

  // 1. STA -> AP encrypted unicast Ethernet II frame.
  uint8_t eth_tx[14 + 12]{};
  std::memcpy(eth_tx, ap_bssid, 6U);
  std::memcpy(eth_tx + 6U, sta_mac, 6U);
  eth_tx[12] = 0x08U;
  eth_tx[13] = 0x00U;
  std::memcpy(eth_tx + 14U, "Hello fromC3", 12U);
  assert(sta.send_eth(eth_tx, sizeof(eth_tx)));
  ap.step(mac);
  assert(ap.rx_eth_count() == 1U);
  assert(ap.last_rx_eth_len() == sizeof(eth_tx));
  assert(std::memcmp(ap.last_rx_eth(), eth_tx, sizeof(eth_tx)) == 0);

  // 2. AP -> STA encrypted unicast Ethernet II frame.
  uint8_t eth_rx_in[14 + 10]{};
  std::memcpy(eth_rx_in, sta_mac, 6U);
  std::memcpy(eth_rx_in + 6U, ap_bssid, 6U);
  eth_rx_in[12] = 0x08U;
  eth_rx_in[13] = 0x06U;
  std::memcpy(eth_rx_in + 14U, "ARP_REPLY!", 10U);
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in));
  sta.poll(now);
  uint8_t eth_out[128]{};
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(eth_rx_in));
  assert(std::memcmp(eth_out, eth_rx_in, sizeof(eth_rx_in)) == 0);

  // 3. Replay attack (reusing non-QoS PN=1) must be dropped!
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in), false, 1ULL);
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);
  assert(sta.stats().replay_drop == 1U);

  // 3b. Per-TID CCMP replay tracking: authenticated QoS TID-5 frame at PN=1
  // must be accepted even after non-QoS PN=1 was received, while replaying
  // TID-5 PN=1 must be dropped.
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in), false, 1ULL, 5);
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(eth_rx_in));
  assert(std::memcmp(eth_out, eth_rx_in, sizeof(eth_rx_in)) == 0);
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in), false, 1ULL, 5);
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);
  assert(sta.stats().replay_drop == 2U);

  // 4. Cleartext non-EAPOL data under WPA2 must be dropped!
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in), true);
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);

  // 5. AP -> STA encrypted broadcast Ethernet II frame (GTK key_id=1).
  uint8_t bcast_eth[14 + 8]{};
  std::memset(bcast_eth, 0xFF, 6U);
  std::memcpy(bcast_eth + 6U, ap_bssid, 6U);
  bcast_eth[12] = 0x08U;
  bcast_eth[13] = 0x06U;
  std::memcpy(bcast_eth + 14U, "WHO_HAS?", 8U);
  ap.send_eth_to_sta(mac, bcast_eth, sizeof(bcast_eth));
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(bcast_eth));
  assert(std::memcmp(eth_out, bcast_eth, sizeof(bcast_eth)) == 0);

  // 6. GTK group key rotation to key_id=2.
  uint8_t new_gtk[16]{};
  for (uint8_t i = 0; i < 16U; i++)
    new_gtk[i] = static_cast<uint8_t>(0x90U + i);
  ap.rotate_gtk(mac, sta_mac, 2U, new_gtk);
  sta.poll(now);
  ap.step(mac);
  assert(sta.stats().gtk_rotations == 1U);
  assert(ap.group_m2_count() == 1U);

  // Broadcast frame encrypted with new GTK key_id=2 decrypts cleanly!
  ap.send_eth_to_sta(mac, bcast_eth, sizeof(bcast_eth));
  sta.poll(now);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(bcast_eth));

  // QoS TID-5 broadcast with PN=1 uses its own GTK replay slot and succeeds,
  // while replaying QoS TID-5 broadcast PN=1 is dropped.
  {
    const uint32_t replay_before = sta.stats().replay_drop;
    ap.send_eth_to_sta(mac, bcast_eth, sizeof(bcast_eth), false, 1ULL, 5);
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(bcast_eth));
    ap.send_eth_to_sta(mac, bcast_eth, sizeof(bcast_eth), false, 1ULL, 5);
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);
    assert(sta.stats().replay_drop == replay_before + 1U);
  }

  // 6a. Retransmitted Group M1 with the same GTK (newer EAPOL replay counter)
  // must acknowledge with Group M2 WITHOUT resetting rx_pn_gtk_ or double-
  // counting gtk_rotations (KRACK-safe).
  {
    const uint32_t replay_before = sta.stats().replay_drop;
    ap.rotate_gtk(mac, sta_mac, 2U, new_gtk);
    sta.poll(now);
    ap.step(mac);
    assert(ap.group_m2_count() == 2U);
    assert(sta.stats().gtk_rotations == 1U);

    // Replaying broadcast PN=1 must STILL be dropped!
    ap.send_eth_to_sta(mac, bcast_eth, sizeof(bcast_eth), false, 1ULL);
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);
    assert(sta.stats().replay_drop == replay_before + 1U);
  }

  // 6b. Invalid passphrase passed to connect() while connected must fail
  // without resetting the active connection or installed keys.
  {
    StaConfig bad_short = cfg;
    bad_short.passphrase = "short";  // < 8 bytes
    assert(!sta.connect(bad_short, now));
    assert(sta.is_connected());

    StaConfig bad_long = cfg;
    bad_long.passphrase =
        "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    assert(!sta.connect(bad_long, now));
    assert(sta.is_connected());

    const uint32_t prev_tx = ap.rx_eth_count();
    assert(sta.send_eth(eth_tx, sizeof(eth_tx)));
    ap.step(mac);
    assert(ap.rx_eth_count() == prev_tx + 1U);
    ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in));
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(eth_rx_in));
  }

  // 6c. Connected-state pairwise PTK rekey (M1 -> M2 -> M3 -> M4):
  // active PTK must remain usable between M1 and M3, then swap atomically at
  // M4 without disconnecting.
  {
    // Stale replay M1 while connected must be ignored.
    ap.send_stale_m1(mac, sta_mac);
    sta.poll(now);
    ap.step(mac);
    assert(sta.stats().ptk_rekeys == 0U);
    assert(ap.m4_count() == 1U);

    // Start genuine pairwise rekey: AP sends encrypted M1, STA replies M2.
    ap.start_ptk_rekey(mac, sta_mac);
    sta.poll(now);
    assert(sta.is_connected());

    // Data frames exchanged mid-rekey (before M3/M4) still use the active PTK.
    const uint32_t prev_tx = ap.rx_eth_count();
    assert(sta.send_eth(eth_tx, sizeof(eth_tx)));
    ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in));
    // AP processes STA's M2 (sends M3) and STA's mid-rekey data frame.
    ap.step(mac);
    assert(ap.rx_eth_count() == prev_tx + 1U);
    // STA processes AP's mid-rekey data frame and M3 (sends M4, installs new
    // PTK).
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(eth_rx_in));
    // AP processes STA's M4 (encrypted with old PTK) and switches to new PTK.
    ap.step(mac);
    assert(sta.is_connected());
    assert(sta.stats().ptk_rekeys == 1U);
    assert(ap.m4_count() == 2U);

    // Bidirectional data frames now encrypt/decrypt cleanly under the new PTK.
    assert(sta.send_eth(eth_tx, sizeof(eth_tx)));
    ap.step(mac);
    assert(ap.rx_eth_count() == prev_tx + 2U);
    ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in));
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == sizeof(eth_rx_in));
    assert(std::memcmp(eth_out, eth_rx_in, sizeof(eth_rx_in)) == 0);

    // 6d. Retransmitted M3 after PTK installation (e.g. lost M4) must produce
    // a new M4 without reinstalling keys or resetting RX/TX packet numbers.
    const uint32_t m4_before = ap.m4_count();
    const uint32_t rekeys_before = sta.stats().ptk_rekeys;
    const uint32_t replay_drops_before = sta.stats().replay_drop;
    ap.retransmit_m3(mac, sta_mac, false);
    sta.poll(now);
    ap.step(mac);
    assert(ap.m4_count() == m4_before + 1U);
    assert(sta.stats().ptk_rekeys == rekeys_before);

    ap.retransmit_m3(mac, sta_mac, true);
    sta.poll(now);
    ap.step(mac);
    assert(ap.m4_count() == m4_before + 2U);
    assert(sta.stats().ptk_rekeys == rekeys_before);
    // Replay of PN=1 must STILL be dropped (rx_pn_ptk_ was NOT reset!).
    ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in), false, 1ULL);
    sta.poll(now);
    assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);
    assert(sta.stats().replay_drop == replay_drops_before + 1U);
    // Normal traffic continues seamlessly.
    assert(sta.send_eth(eth_tx, sizeof(eth_tx)));
    ap.step(mac);
    assert(ap.rx_eth_count() == prev_tx + 3U);
  }

  // 7. Vendor Action (ESP-NOW) RX callback.
  const uint8_t oui[3] = {0x18, 0xFE, 0x34};
  uint8_t vbuf[64]{};
  const size_t vlen =
      build_vendor_action(vbuf, sizeof(vbuf), sta_mac, ap_bssid, ap_bssid, 99U,
                          oui, reinterpret_cast<const uint8_t*>("PING"), 4U);
  assert(mac.inject_rx(vbuf, vlen, 6U));
  sta.poll(now);
  assert(g_vendor_rx_count == 1);

  // 8. Unread Ethernet frames must be flushed when connection resets (deauth /
  // disconnect / reconnect) so old network traffic cannot leak into a new
  // session.
  ap.send_eth_to_sta(mac, eth_rx_in, sizeof(eth_rx_in));
  sta.poll(now);  // Frame is now queued unread in eth_rx_.
  ap.send_deauth(mac, sta_mac);
  sta.poll(now);
  assert(!sta.is_connected());
  assert(sta.stats().disconnects == 1U);
  assert(sta.recv_eth(eth_out, sizeof(eth_out)) == 0U);

  for (int step = 0; step < 30 && !sta.is_connected(); step++) {
    ap.step(mac);
    now += 130000ULL;
    sta.poll(now);
    ap.step(mac);
    sta.poll(now);
  }
  assert(sta.is_connected());
  assert(ap.m4_count() == 5U);

  // 9. Beacon timeout (5 s without beacons) triggers disconnect + reconnect.
  now += 5100000ULL;
  sta.poll(now);
  assert(!sta.is_connected());
  assert(sta.stats().disconnects == 2U);

  sta.shutdown();
}

void test_open_network_connect() {
  const uint8_t sta_mac[6] = {0x02, 0x00, 0x00, 0x11, 0x22, 0x33};
  const uint8_t ap_bssid[6] = {0x02, 0x00, 0x00, 0x99, 0x88, 0x77};

  MockWifiMac mac;
  WifiSta sta(mac);
  SimAp ap(ap_bssid, "OpenNet", nullptr, 11U);

  assert(sta.init(sta_mac));
  StaConfig cfg{};
  cfg.ssid = "OpenNet";
  cfg.channel = 11U;
  uint64_t now = 50000ULL;
  assert(sta.connect(cfg, now));

  for (int i = 0; i < 6 && !sta.is_connected(); i++) {
    ap.step(mac);
    now += 20000ULL;
    sta.poll(now);
  }
  assert(sta.is_connected());

  uint8_t eth[14 + 4]{};
  std::memcpy(eth, sta_mac, 6U);
  std::memcpy(eth + 6U, ap_bssid, 6U);
  eth[12] = 0x08U;
  eth[13] = 0x00U;
  std::memcpy(eth + 14U, "OPEN", 4U);
  ap.send_eth_to_sta(mac, eth, sizeof(eth));
  sta.poll(now);
  uint8_t out[64]{};
  assert(sta.recv_eth(out, sizeof(out)) == sizeof(eth));
  assert(std::memcmp(out, eth, sizeof(eth)) == 0);
}

}  // namespace

int main() {
  test_wpa2_full_lifecycle();
  test_open_network_connect();
  std::printf("test_wifi_sta: OK\n");
  return 0;
}

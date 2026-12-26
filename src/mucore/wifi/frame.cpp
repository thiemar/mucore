// Portable zero-heap IEEE 802.11g/n management, data, RSN, EAPOL-Key, and
// Vendor Action frame codecs.
#include "mucore/wifi/frame.hpp"

#include <cstring>

#include "mucore/wifi/crypto.hpp"

namespace mucore::wifi {

namespace {

inline uint16_t load_le16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8));
}

inline void store_le16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline uint16_t load_be16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                               static_cast<uint16_t>(p[1]));
}

inline void store_be16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  p[1] = static_cast<uint8_t>(v & 0xFFU);
}

inline uint64_t load_be64(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 0; i < 8; i++) v = (v << 8) | p[i];
  return v;
}

inline void store_be64(uint8_t* p, uint64_t v) {
  for (int i = 7; i >= 0; i--) {
    p[i] = static_cast<uint8_t>(v & 0xFFU);
    v >>= 8;
  }
}

bool append_ie(uint8_t* buf, size_t cap, size_t& pos, uint8_t id,
               const uint8_t* data, size_t len) {
  if (len > 255U || pos + 2U + len > cap) return false;
  buf[pos++] = id;
  buf[pos++] = static_cast<uint8_t>(len);
  if (len > 0U && data != nullptr) {
    std::memcpy(buf + pos, data, len);
    pos += len;
  }
  return true;
}

void write_mgmt_header(uint8_t* out, uint8_t subtype, const uint8_t addr1[6],
                       const uint8_t addr2[6], const uint8_t addr3[6],
                       uint16_t seq_num) {
  out[0] = static_cast<uint8_t>((subtype & 0x0FU) << 4);  // type 0 (Mgmt)
  out[1] = 0x00U;
  store_le16(out + 2U, 0x003CU);  // 60 us default duration
  std::memcpy(out + 4U, addr1, 6U);
  std::memcpy(out + 10U, addr2, 6U);
  std::memcpy(out + 16U, addr3, 6U);
  store_le16(out + 22U, static_cast<uint16_t>((seq_num & 0x0FFFU) << 4));
}

// Standard 802.11b/g supported rates + extended rates + 20 MHz 1x1 HT caps.
constexpr uint8_t kSupportedRates[8] = {0x82, 0x84, 0x8B, 0x96,
                                        0x0C, 0x12, 0x18, 0x24};
constexpr uint8_t kExtSupportedRates[4] = {0x30, 0x48, 0x60, 0x6C};
// HT Capabilities IE (26 bytes): 20 MHz, Short GI 20 MHz, MCS 0..7 supported.
constexpr uint8_t kHtCaps[26] = {
    0x2C, 0x00,  // HT cap info: HT20, Short GI 20
    0x17,        // A-MPDU params
    0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // Supported MCS Set (MCS 0..7)
    0x00, 0x00,                                // HT Extended Caps
    0x00, 0x00, 0x00, 0x00,                    // TxBF Caps
    0x00                                       // ASEL Caps
};

constexpr uint8_t kOuiRsn[3] = {0x00, 0x0F, 0xAC};
constexpr uint8_t kLlcSnapPrefix[6] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00};

}  // namespace

bool parse_mac_header(const uint8_t* mpdu, size_t len, MacHeader& out) {
  if (mpdu == nullptr || len < 24U) return false;
  const uint8_t fc0 = mpdu[0];
  const uint8_t fc1 = mpdu[1];
  out.type = static_cast<uint8_t>((fc0 >> 2) & 0x03U);
  out.subtype = static_cast<uint8_t>((fc0 >> 4) & 0x0FU);
  out.to_ds = (fc1 & 0x01U) != 0U;
  out.from_ds = (fc1 & 0x02U) != 0U;
  out.more_fragments = (fc1 & 0x04U) != 0U;
  out.retry = (fc1 & 0x08U) != 0U;
  out.protected_frame = (fc1 & 0x40U) != 0U;
  out.is_qos = (out.type == kFrameTypeData) && ((out.subtype & 0x08U) != 0U);
  out.duration = load_le16(mpdu + 2U);
  std::memcpy(out.addr1, mpdu + 4U, 6U);
  std::memcpy(out.addr2, mpdu + 10U, 6U);
  std::memcpy(out.addr3, mpdu + 16U, 6U);
  out.seq_ctrl = load_le16(mpdu + 22U);

  size_t hlen = 24U;
  if (out.type == kFrameTypeData) {
    if (out.to_ds && out.from_ds) hlen += 6U;
    if (out.is_qos) hlen += 2U;
  }
  if (hlen > len) return false;
  if (out.is_qos) {
    const size_t qos_off = (out.to_ds && out.from_ds) ? 30U : 24U;
    out.qos_tid = static_cast<uint8_t>(mpdu[qos_off] & 0x0FU);
  } else {
    out.qos_tid = 0U;
  }
  out.header_len = hlen;
  return true;
}

bool parse_beacon_or_probe_resp(const uint8_t* mpdu, size_t len,
                                int8_t rssi_dbm, BeaconInfo& out) {
  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return false;
  if (hdr.type != kFrameTypeMgmt ||
      (hdr.subtype != kMgmtBeacon && hdr.subtype != kMgmtProbeResp)) {
    return false;
  }
  // Fixed body: Timestamp (8) + Beacon Interval (2) + Capability (2) = 12 B.
  if (len < hdr.header_len + 12U) return false;

  out = BeaconInfo{};
  std::memcpy(out.bssid, hdr.addr3, 6U);
  out.beacon_interval_tu = load_le16(mpdu + hdr.header_len + 8U);
  out.capability = load_le16(mpdu + hdr.header_len + 10U);
  out.rssi_dbm = rssi_dbm;

  size_t pos = hdr.header_len + 12U;
  while (pos + 2U <= len) {
    const uint8_t id = mpdu[pos];
    const uint8_t ie_len = mpdu[pos + 1U];
    pos += 2U;
    if (pos + ie_len > len) break;
    const uint8_t* val = mpdu + pos;

    if (id == 0U && ie_len <= 32U) {  // SSID
      out.ssid_len = ie_len;
      if (ie_len > 0U) std::memcpy(out.ssid, val, ie_len);
      out.ssid[ie_len] = '\0';
    } else if (id == 3U && ie_len == 1U) {  // DS Parameter Set (channel)
      out.channel = val[0];
    } else if (id == 45U && ie_len >= 26U) {  // HT Capabilities
      out.has_ht = true;
    } else if (id == 48U && ie_len >= 18U) {  // RSN IE (WPA2)
      const uint16_t ver = load_le16(val);
      if (ver == 1U && std::memcmp(val + 2U, kOuiRsn, 3U) == 0) {
        out.rsn_group_cipher = val[5];
        size_t rpos = 6U;
        if (rpos + 2U <= ie_len) {
          const uint16_t pw_cnt = load_le16(val + rpos);
          rpos += 2U;
          bool has_ccmp = false;
          for (uint16_t i = 0; i < pw_cnt && rpos + 4U <= ie_len; i++) {
            if (std::memcmp(val + rpos, kOuiRsn, 3U) == 0 &&
                val[rpos + 3U] == 4U) {
              has_ccmp = true;
            }
            rpos += 4U;
          }
          if (rpos + 2U <= ie_len) {
            const uint16_t akm_cnt = load_le16(val + rpos);
            rpos += 2U;
            bool has_psk = false;
            for (uint16_t i = 0; i < akm_cnt && rpos + 4U <= ie_len; i++) {
              if (std::memcmp(val + rpos, kOuiRsn, 3U) == 0 &&
                  val[rpos + 3U] == 2U) {
                has_psk = true;
              }
              rpos += 4U;
            }
            // Only CCMP-128 (suite type 4) is supported for both pairwise and
            // group encryption in our receive path.
            if (out.rsn_group_cipher == 4U && has_ccmp && has_psk) {
              out.has_wpa2_ccmp_psk = true;
            }
          }
        }
      }
    }
    pos += ie_len;
  }
  return true;
}

size_t build_wpa2_rsn_ie(uint8_t* out, size_t cap, uint8_t group_cipher) {
  if (out == nullptr || cap < 22U) return 0U;
  const uint8_t rsn[22] = {
      0x30U, 0x14U,                       // IE 48, len 20
      0x01U, 0x00U,                       // Version 1
      0x00U, 0x0FU, 0xACU, group_cipher,  // Group cipher (4=CCMP, 2=TKIP)
      0x01U, 0x00U,                       // Pairwise count = 1
      0x00U, 0x0FU, 0xACU, 0x04U,         // Pairwise = CCMP-128
      0x01U, 0x00U,                       // AKM count = 1
      0x00U, 0x0FU, 0xACU, 0x02U,         // AKM = PSK (SHA-1)
      0x00U, 0x00U,                       // RSN Capabilities
  };
  std::memcpy(out, rsn, sizeof(rsn));
  return sizeof(rsn);
}

size_t build_probe_req(uint8_t* out, size_t cap, const uint8_t sta_mac[6],
                       const char* ssid, size_t ssid_len, uint16_t seq_num) {
  if (out == nullptr || sta_mac == nullptr || cap < 24U || ssid_len > 32U) {
    return 0U;
  }
  static constexpr uint8_t kBcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  write_mgmt_header(out, kMgmtProbeReq, kBcast, sta_mac, kBcast, seq_num);
  size_t pos = 24U;
  if (!append_ie(out, cap, pos, 0U, reinterpret_cast<const uint8_t*>(ssid),
                 ssid_len)) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 1U, kSupportedRates, sizeof(kSupportedRates))) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 50U, kExtSupportedRates,
                 sizeof(kExtSupportedRates))) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 45U, kHtCaps, sizeof(kHtCaps))) {
    return 0U;
  }
  return pos;
}

size_t build_auth_open(uint8_t* out, size_t cap, const uint8_t bssid[6],
                       const uint8_t sta_mac[6], uint16_t seq_num,
                       uint16_t auth_seq, uint16_t status_code) {
  if (out == nullptr || bssid == nullptr || sta_mac == nullptr || cap < 30U) {
    return 0U;
  }
  write_mgmt_header(out, kMgmtAuth, bssid, sta_mac, bssid, seq_num);
  store_le16(out + 24U, 0U);  // Algorithm = Open System (0)
  store_le16(out + 26U, auth_seq);
  store_le16(out + 28U, status_code);
  return 30U;
}

size_t build_assoc_req(uint8_t* out, size_t cap, const uint8_t bssid[6],
                       const uint8_t sta_mac[6], const char* ssid,
                       size_t ssid_len, uint16_t seq_num, bool wpa2_psk,
                       uint8_t group_cipher) {
  if (out == nullptr || bssid == nullptr || sta_mac == nullptr ||
      ssid == nullptr || ssid_len > 32U || cap < 28U) {
    return 0U;
  }
  write_mgmt_header(out, kMgmtAssocReq, bssid, sta_mac, bssid, seq_num);
  // Capability: ESS (0x0001) | Short Preamble (0x0020) | Short Slot (0x0400) |
  // Privacy (0x0010 when WPA2).
  const uint16_t cap_info =
      static_cast<uint16_t>(0x0421U | (wpa2_psk ? 0x0010U : 0x0000U));
  store_le16(out + 24U, cap_info);
  store_le16(out + 26U, 10U);  // Listen Interval = 10 beacons
  size_t pos = 28U;

  if (!append_ie(out, cap, pos, 0U, reinterpret_cast<const uint8_t*>(ssid),
                 ssid_len)) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 1U, kSupportedRates, sizeof(kSupportedRates))) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 50U, kExtSupportedRates,
                 sizeof(kExtSupportedRates))) {
    return 0U;
  }
  if (wpa2_psk) {
    const size_t rsn_len =
        build_wpa2_rsn_ie(out + pos, cap - pos, group_cipher);
    if (rsn_len == 0U) return 0U;
    pos += rsn_len;
  }
  if (!append_ie(out, cap, pos, 45U, kHtCaps, sizeof(kHtCaps))) {
    return 0U;
  }
  return pos;
}

size_t build_deauth(uint8_t* out, size_t cap, const uint8_t dst[6],
                    const uint8_t src[6], const uint8_t bssid[6],
                    uint16_t seq_num, uint16_t reason_code) {
  if (out == nullptr || dst == nullptr || src == nullptr || bssid == nullptr ||
      cap < 26U) {
    return 0U;
  }
  write_mgmt_header(out, kMgmtDeauth, dst, src, bssid, seq_num);
  store_le16(out + 24U, reason_code);
  return 26U;
}

bool parse_auth_resp(const uint8_t* mpdu, size_t len, uint16_t& auth_alg,
                     uint16_t& auth_seq, uint16_t& status_code) {
  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return false;
  if (hdr.type != kFrameTypeMgmt || hdr.subtype != kMgmtAuth ||
      len < hdr.header_len + 6U) {
    return false;
  }
  auth_alg = load_le16(mpdu + hdr.header_len);
  auth_seq = load_le16(mpdu + hdr.header_len + 2U);
  status_code = load_le16(mpdu + hdr.header_len + 4U);
  return true;
}

bool parse_assoc_resp(const uint8_t* mpdu, size_t len, uint16_t& status_code,
                      uint16_t& aid) {
  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return false;
  if (hdr.type != kFrameTypeMgmt || hdr.subtype != kMgmtAssocResp ||
      len < hdr.header_len + 6U) {
    return false;
  }
  status_code = load_le16(mpdu + hdr.header_len + 2U);
  aid = static_cast<uint16_t>(load_le16(mpdu + hdr.header_len + 4U) & 0x3FFFU);
  return true;
}

size_t build_data_header(uint8_t* out, size_t cap, bool to_ds, bool from_ds,
                         const uint8_t addr1[6], const uint8_t addr2[6],
                         const uint8_t addr3[6], uint16_t seq_num) {
  if (out == nullptr || cap < 24U) return 0U;
  out[0] = 0x08U;  // Type=2 (Data), Subtype=0 (Data)
  out[1] =
      static_cast<uint8_t>((to_ds ? 0x01U : 0x00U) | (from_ds ? 0x02U : 0x00U));
  store_le16(out + 2U, 0x003CU);
  std::memcpy(out + 4U, addr1, 6U);
  std::memcpy(out + 10U, addr2, 6U);
  std::memcpy(out + 16U, addr3, 6U);
  store_le16(out + 22U, static_cast<uint16_t>((seq_num & 0x0FFFU) << 4));
  return 24U;
}

size_t build_llc_snap(uint8_t* out, size_t cap, uint16_t ethertype,
                      const uint8_t* payload, size_t payload_len) {
  if (out == nullptr || cap < 8U + payload_len) return 0U;
  std::memcpy(out, kLlcSnapPrefix, 6U);
  store_be16(out + 6U, ethertype);
  if (payload_len > 0U && payload != nullptr) {
    std::memcpy(out + 8U, payload, payload_len);
  }
  return 8U + payload_len;
}

bool parse_llc_snap(const uint8_t* body, size_t body_len, uint16_t& ethertype,
                    const uint8_t*& payload, size_t& payload_len) {
  if (body == nullptr || body_len < 8U) return false;
  if (std::memcmp(body, kLlcSnapPrefix, 6U) != 0) return false;
  ethertype = load_be16(body + 6U);
  payload = body + 8U;
  payload_len = body_len - 8U;
  return true;
}

bool eth_to_80211_parts(const uint8_t* eth_frame, size_t eth_len,
                        const uint8_t bssid[6], uint16_t seq_num,
                        uint8_t out_hdr[24], uint8_t* out_llc,
                        size_t out_llc_cap, size_t& out_llc_len) {
  if (eth_frame == nullptr || bssid == nullptr || eth_len < 14U) return false;
  const uint8_t* dst = eth_frame;
  const uint8_t* src = eth_frame + 6U;
  const uint16_t et = load_be16(eth_frame + 12U);
  const uint8_t* payload = eth_frame + 14U;
  const size_t payload_len = eth_len - 14U;

  // ToDS=1, FromDS=0: A1=BSSID, A2=SA, A3=DA.
  if (build_data_header(out_hdr, 24U, true, false, bssid, src, dst, seq_num) !=
      24U) {
    return false;
  }
  out_llc_len = build_llc_snap(out_llc, out_llc_cap, et, payload, payload_len);
  return out_llc_len != 0U;
}

size_t llc_to_eth(const MacHeader& hdr, const uint8_t* llc_body, size_t llc_len,
                  uint8_t* out_eth, size_t out_eth_cap) {
  uint16_t et = 0U;
  const uint8_t* payload = nullptr;
  size_t payload_len = 0U;
  if (!parse_llc_snap(llc_body, llc_len, et, payload, payload_len)) return 0U;
  if (out_eth == nullptr || out_eth_cap < 14U + payload_len) return 0U;

  // FromDS=1, ToDS=0: A1=DA, A2=BSSID, A3=SA.
  // ToDS=0, FromDS=0: A1=DA, A2=SA, A3=BSSID.
  const uint8_t* dst = hdr.addr1;
  const uint8_t* src = hdr.from_ds ? hdr.addr3 : hdr.addr2;
  std::memcpy(out_eth, dst, 6U);
  std::memcpy(out_eth + 6U, src, 6U);
  store_be16(out_eth + 12U, et);
  if (payload_len > 0U) {
    std::memcpy(out_eth + 14U, payload, payload_len);
  }
  return 14U + payload_len;
}

bool parse_eapol_key(const uint8_t* data, size_t len, EapolKeyFrame& out) {
  if (data == nullptr || len < 99U) return false;
  if (data[1] != 0x03U) return false;  // EAPOL Type must be 3 (Key)
  const uint16_t body_len = load_be16(data + 2U);
  if (body_len < 95U || static_cast<size_t>(body_len) + 4U > len) return false;

  const uint8_t* body = data + 4U;
  const uint16_t kd_len = load_be16(body + 93U);
  if (95U + static_cast<size_t>(kd_len) > body_len) return false;

  out.eapol_version = data[0];
  out.descriptor_type = body[0];
  out.key_info = load_be16(body + 1U);
  out.key_len = load_be16(body + 3U);
  out.replay_counter = load_be64(body + 5U);
  std::memcpy(out.key_nonce, body + 13U, 32U);
  std::memcpy(out.key_iv, body + 45U, 16U);
  std::memcpy(out.key_rsc, body + 61U, 8U);
  std::memcpy(out.key_mic, body + 77U, 16U);
  out.key_data = body + 95U;
  out.key_data_len = kd_len;
  return true;
}

bool verify_eapol_mic(const uint8_t kck[16], const uint8_t* eapol_bytes,
                      size_t eapol_len) {
  if (kck == nullptr || eapol_bytes == nullptr || eapol_len < 99U) return false;
  const uint16_t body_len = load_be16(eapol_bytes + 2U);
  const size_t total = static_cast<size_t>(body_len) + 4U;
  if (total < 99U || total > eapol_len || total > 512U) return false;

  uint8_t copy[512];
  std::memcpy(copy, eapol_bytes, total);
  std::memset(copy + 4U + 77U, 0, 16U);  // zero MIC field

  uint8_t hmac[20];
  crypto::hmac_sha1(kck, 16U, copy, total, hmac);
  return crypto::ct_equal(hmac, eapol_bytes + 4U + 77U, 16U);
}

size_t build_eapol_key(uint8_t* out, size_t cap, uint16_t key_info,
                       uint16_t key_len, uint64_t replay_counter,
                       const uint8_t nonce[32], const uint8_t* key_data,
                       uint16_t key_data_len, const uint8_t* kck_for_mic) {
  const size_t total = 99U + static_cast<size_t>(key_data_len);
  if (out == nullptr || total > cap) return 0U;

  std::memset(out, 0, total);
  out[0] = 0x01U;  // 802.1X-2001
  out[1] = 0x03U;  // EAPOL-Key
  store_be16(out + 2U, static_cast<uint16_t>(95U + key_data_len));

  uint8_t* body = out + 4U;
  body[0] = 0x02U;  // RSN Key Descriptor
  store_be16(body + 1U, key_info);
  store_be16(body + 3U, key_len);
  store_be64(body + 5U, replay_counter);
  if (nonce != nullptr) std::memcpy(body + 13U, nonce, 32U);
  store_be16(body + 93U, key_data_len);
  if (key_data_len > 0U && key_data != nullptr) {
    std::memcpy(body + 95U, key_data, key_data_len);
  }

  if (kck_for_mic != nullptr && (key_info & kKeyInfoMic) != 0U) {
    uint8_t hmac[20];
    crypto::hmac_sha1(kck_for_mic, 16U, out, total, hmac);
    std::memcpy(body + 77U, hmac, 16U);
  }
  return total;
}

bool extract_gtk_kde(const uint8_t* key_data, size_t key_data_len,
                     GtkInfo& out) {
  if (key_data == nullptr) return false;
  size_t pos = 0U;
  while (pos + 2U <= key_data_len) {
    const uint8_t tag = key_data[pos];
    const uint8_t len = key_data[pos + 1U];
    if (tag == 0xDDU && len == 0U) break;  // RFC 3394 padding sentinel
    pos += 2U;
    if (pos + len > key_data_len) break;
    // IEEE 802.11i GTK KDE for CCMP-128: tag=0xDD, OUI=00:0F:AC, type=0x01,
    // flags(1), rsv(1), GTK(16) -> exact len == 22.
    if (tag == 0xDDU && len == 22U &&
        std::memcmp(key_data + pos, kOuiRsn, 3U) == 0 &&
        key_data[pos + 3U] == 0x01U) {
      out.key_id = static_cast<uint8_t>(key_data[pos + 4U] & 0x03U);
      out.tx = (key_data[pos + 4U] & 0x04U) != 0U;
      std::memcpy(out.key, key_data + pos + 6U, 16U);
      return true;
    }
    pos += len;
  }
  return false;
}

size_t build_vendor_action(uint8_t* out, size_t cap, const uint8_t dst[6],
                           const uint8_t src[6], const uint8_t bssid[6],
                           uint16_t seq_num, const uint8_t oui[3],
                           const uint8_t* body, size_t body_len) {
  if (out == nullptr || dst == nullptr || src == nullptr || bssid == nullptr ||
      oui == nullptr || cap < 28U + body_len) {
    return 0U;
  }
  write_mgmt_header(out, kMgmtAction, dst, src, bssid, seq_num);
  out[24] = 127U;  // Category = Vendor-Specific (0x7F)
  std::memcpy(out + 25U, oui, 3U);
  if (body_len > 0U && body != nullptr) {
    std::memcpy(out + 28U, body, body_len);
  }
  return 28U + body_len;
}

bool parse_vendor_action(const uint8_t* mpdu, size_t len, uint8_t out_src[6],
                         uint8_t out_oui[3], const uint8_t*& out_body,
                         size_t& out_body_len) {
  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return false;
  if (hdr.type != kFrameTypeMgmt || hdr.subtype != kMgmtAction ||
      len < hdr.header_len + 4U || mpdu[hdr.header_len] != 127U) {
    return false;
  }
  if (out_src != nullptr) std::memcpy(out_src, hdr.addr2, 6U);
  if (out_oui != nullptr) std::memcpy(out_oui, mpdu + hdr.header_len + 1U, 3U);
  out_body = mpdu + hdr.header_len + 4U;
  out_body_len = len - (hdr.header_len + 4U);
  return true;
}

}  // namespace mucore::wifi

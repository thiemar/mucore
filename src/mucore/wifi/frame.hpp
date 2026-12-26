// Portable zero-heap IEEE 802.11g/n management, data (LLC/SNAP <-> Ethernet
// II), RSN IE, EAPOL-Key (WPA2-PSK), and Vendor Action (ESP-NOW) framing
// helpers.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore::wifi {

inline constexpr uint16_t kEtherTypeEapol = 0x888EU;
inline constexpr uint16_t kEtherTypeIpv4 = 0x0800U;
inline constexpr uint16_t kEtherTypeArp = 0x0806U;
inline constexpr uint16_t kEtherTypeIpv6 = 0x86DDU;

inline constexpr uint8_t kFrameTypeMgmt = 0U;
inline constexpr uint8_t kFrameTypeCtrl = 1U;
inline constexpr uint8_t kFrameTypeData = 2U;

inline constexpr uint8_t kMgmtAssocReq = 0U;
inline constexpr uint8_t kMgmtAssocResp = 1U;
inline constexpr uint8_t kMgmtProbeReq = 4U;
inline constexpr uint8_t kMgmtProbeResp = 5U;
inline constexpr uint8_t kMgmtBeacon = 8U;
inline constexpr uint8_t kMgmtDisassoc = 10U;
inline constexpr uint8_t kMgmtAuth = 11U;
inline constexpr uint8_t kMgmtDeauth = 12U;
inline constexpr uint8_t kMgmtAction = 13U;

// EAPOL-Key Key Info bitmasks (IEEE 802.11i).
inline constexpr uint16_t kKeyInfoVersionMask = 0x0007U;
inline constexpr uint16_t kKeyInfoVersionAes = 0x0002U;
inline constexpr uint16_t kKeyInfoPairwise = 0x0008U;
inline constexpr uint16_t kKeyInfoInstall = 0x0040U;
inline constexpr uint16_t kKeyInfoAck = 0x0080U;
inline constexpr uint16_t kKeyInfoMic = 0x0100U;
inline constexpr uint16_t kKeyInfoSecure = 0x0200U;
inline constexpr uint16_t kKeyInfoEncrypted = 0x1000U;

struct MacHeader {
  uint8_t type = 0;
  uint8_t subtype = 0;
  bool to_ds = false;
  bool from_ds = false;
  bool more_fragments = false;
  bool retry = false;
  bool protected_frame = false;
  bool is_qos = false;
  uint8_t qos_tid = 0;
  uint16_t duration = 0;
  uint16_t seq_ctrl = 0;
  uint8_t addr1[6]{};
  uint8_t addr2[6]{};
  uint8_t addr3[6]{};
  size_t header_len = 0;
};

struct BeaconInfo {
  uint8_t bssid[6]{};
  char ssid[33]{};
  uint8_t ssid_len = 0;
  uint8_t channel = 0;
  uint16_t beacon_interval_tu = 100;
  uint16_t capability = 0;
  int8_t rssi_dbm = 0;
  bool has_wpa2_ccmp_psk = false;
  bool has_ht = false;
  uint8_t rsn_group_cipher = 4;  // 4 = CCMP, 2 = TKIP
};

struct EapolKeyFrame {
  uint8_t eapol_version = 1;
  uint8_t descriptor_type = 2;
  uint16_t key_info = 0;
  uint16_t key_len = 16;
  uint64_t replay_counter = 0;
  uint8_t key_nonce[32]{};
  uint8_t key_iv[16]{};
  uint8_t key_rsc[8]{};
  uint8_t key_mic[16]{};
  const uint8_t* key_data = nullptr;
  uint16_t key_data_len = 0;
};

struct GtkInfo {
  uint8_t key_id = 0;
  bool tx = false;
  uint8_t key[16]{};
};

// Parse common 802.11 MAC header fields (supports 24/26/30/32-byte headers).
bool parse_mac_header(const uint8_t* mpdu, size_t len, MacHeader& out);

// Parse a Beacon or Probe Response frame body (after 24-byte MAC header).
bool parse_beacon_or_probe_resp(const uint8_t* mpdu, size_t len,
                                int8_t rssi_dbm, BeaconInfo& out);

// Build standard 22-byte WPA2-PSK CCMP RSN Information Element (ID 48).
size_t build_wpa2_rsn_ie(uint8_t* out, size_t cap, uint8_t group_cipher = 4U);

// Management frame builders (return MPDU byte length, or 0 on overflow).
size_t build_probe_req(uint8_t* out, size_t cap, const uint8_t sta_mac[6],
                       const char* ssid, size_t ssid_len, uint16_t seq_num);

size_t build_auth_open(uint8_t* out, size_t cap, const uint8_t bssid[6],
                       const uint8_t sta_mac[6], uint16_t seq_num,
                       uint16_t auth_seq = 1U, uint16_t status_code = 0U);

size_t build_assoc_req(uint8_t* out, size_t cap, const uint8_t bssid[6],
                       const uint8_t sta_mac[6], const char* ssid,
                       size_t ssid_len, uint16_t seq_num, bool wpa2_psk,
                       uint8_t group_cipher = 4U);

size_t build_deauth(uint8_t* out, size_t cap, const uint8_t dst[6],
                    const uint8_t src[6], const uint8_t bssid[6],
                    uint16_t seq_num, uint16_t reason_code = 3U);

// Parse Authentication / Association Response status codes.
bool parse_auth_resp(const uint8_t* mpdu, size_t len, uint16_t& auth_alg,
                     uint16_t& auth_seq, uint16_t& status_code);
bool parse_assoc_resp(const uint8_t* mpdu, size_t len, uint16_t& status_code,
                      uint16_t& aid);

// Build an unencrypted 24-byte 802.11 Data MAC header (ToDS for STA -> AP, or
// FromDS for AP -> STA).
size_t build_data_header(uint8_t* out, size_t cap, bool to_ds, bool from_ds,
                         const uint8_t addr1[6], const uint8_t addr2[6],
                         const uint8_t addr3[6], uint16_t seq_num);

// Wrap payload with 8-byte RFC 1042 LLC/SNAP header (AA AA 03 00 00 00 <et>).
size_t build_llc_snap(uint8_t* out, size_t cap, uint16_t ethertype,
                      const uint8_t* payload, size_t payload_len);

// Unwrap 8-byte LLC/SNAP header; sets `ethertype` and returns pointer+length of
// payload. Returns false if header is absent or malformed.
bool parse_llc_snap(const uint8_t* body, size_t body_len, uint16_t& ethertype,
                    const uint8_t*& payload, size_t& payload_len);

// Convert an Ethernet II frame (`dst[6] || src[6] || ethertype[2] || payload`)
// into an 802.11 ToDS MAC header (24 B) + LLC/SNAP payload (`out_hdr`,
// `out_llc`). Useful before optional CCMP encryption.
bool eth_to_80211_parts(const uint8_t* eth_frame, size_t eth_len,
                        const uint8_t bssid[6], uint16_t seq_num,
                        uint8_t out_hdr[24], uint8_t* out_llc,
                        size_t out_llc_cap, size_t& out_llc_len);

// Convert a decrypted 802.11 Data frame (header + LLC/SNAP body) into an
// Ethernet II frame (`dst[6] || src[6] || ethertype[2] || payload`).
size_t llc_to_eth(const MacHeader& hdr, const uint8_t* llc_body, size_t llc_len,
                  uint8_t* out_eth, size_t out_eth_cap);

// EAPOL-Key parse/build & HMAC-SHA1-128 MIC verify/compute.
bool parse_eapol_key(const uint8_t* data, size_t len, EapolKeyFrame& out);
bool verify_eapol_mic(const uint8_t kck[16], const uint8_t* eapol_bytes,
                      size_t eapol_len);
size_t build_eapol_key(uint8_t* out, size_t cap, uint16_t key_info,
                       uint16_t key_len, uint64_t replay_counter,
                       const uint8_t nonce[32], const uint8_t* key_data,
                       uint16_t key_data_len, const uint8_t* kck_for_mic);

// Scan unwrapped EAPOL Key Data KDEs for a CCMP-128 GTK KDE (OUI 00:0F:AC:01).
bool extract_gtk_kde(const uint8_t* key_data, size_t key_data_len,
                     GtkInfo& out);

// Raw Vendor-Specific Action frame builder/parser (ESP-NOW compatible when
// oui = {0x18, 0xFE, 0x34}).
size_t build_vendor_action(uint8_t* out, size_t cap, const uint8_t dst[6],
                           const uint8_t src[6], const uint8_t bssid[6],
                           uint16_t seq_num, const uint8_t oui[3],
                           const uint8_t* body, size_t body_len);
bool parse_vendor_action(const uint8_t* mpdu, size_t len, uint8_t out_src[6],
                         uint8_t out_oui[3], const uint8_t*& out_body,
                         size_t& out_body_len);

}  // namespace mucore::wifi

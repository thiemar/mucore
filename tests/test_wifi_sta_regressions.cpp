// Host ASan+UBSan regression tests for mucore::wifi::WifiSta against a scripted
// AP that builds every frame byte by byte, so each test controls sequence
// numbers, replay counters, packet numbers and header bits exactly.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "check.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/crypto.hpp"
#include "mucore/wifi/frame.hpp"
#include "mucore/wifi/sta.hpp"

using namespace mucore::wifi;

namespace {

constexpr uint8_t kSta[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
constexpr uint8_t kAp[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
constexpr uint8_t kPeer[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x09};
constexpr uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint8_t kPmk[32] = {0x01, 0x02, 0x03};
constexpr uint8_t kChannel = 1U;
constexpr uint8_t kGtkId = 1U;

constexpr uint8_t kFcMoreFrag = 0x04U;
constexpr uint8_t kFcRetry = 0x08U;

constexpr uint16_t kM1Info = 0x008AU;       // AES | Pairwise | Ack
constexpr uint16_t kM3Info = 0x13CAU;       // M1 | Install | Mic | Secure | Enc
constexpr uint16_t kGroupM1Info = 0x1382U;  // AES | Ack | Mic | Secure | Enc

struct Frame {
  size_t len = 0;
  uint8_t data[mucore::hal::WifiMac::max_mpdu_bytes]{};
};

// Records what the STA transmits and hands it the received frames.
class ScriptedMac final : public mucore::hal::WifiMac {
 public:
  static constexpr size_t kMaxTx = 32;
  static constexpr size_t kMaxChannelLog = 32;

  bool open(const uint8_t*) override {
    open_ = true;
    return true;
  }
  void close() override { open_ = false; }
  bool is_open() const override { return open_; }

  bool set_channel(uint8_t ch, uint8_t) override {
    channel_ = ch;
    if (channel_log_len < kMaxChannelLog) channel_log[channel_log_len++] = ch;
    return true;
  }
  uint8_t channel() const override { return channel_; }
  void set_bssid_filter(const uint8_t*, bool) override {}
  void set_scan_filter(bool, bool) override {}

  bool transmit(const uint8_t* mpdu, size_t len, mucore::hal::WifiTxRate,
                bool) override {
    preempt();
    if (len > max_mpdu_bytes || tx_len == kMaxTx) return false;
    tx[tx_len].len = len;
    std::memcpy(tx[tx_len].data, mpdu, len);
    tx_len++;
    return true;
  }

  size_t receive(uint8_t* out, size_t max_len,
                 mucore::hal::WifiRxMeta& meta) override {
    preempt();
    if (rx == nullptr || rx->len > max_len) return 0U;
    const size_t n = rx->len;
    meta = mucore::hal::WifiRxMeta{};
    std::memcpy(out, rx->data, n);
    rx_count--;
    rx = rx_count > 0U ? rx + 1 : nullptr;
    return n;
  }

  // Runs once inside the next transmit() or receive(), as a higher-priority
  // rate group would.
  void (*on_preempt)(WifiSta&) = nullptr;
  WifiSta* preempt_sta = nullptr;

  const Frame* rx = nullptr;  // the next of rx_count received frames
  size_t rx_count = 0;
  Frame tx[kMaxTx]{};
  size_t tx_len = 0;
  uint8_t channel_log[kMaxChannelLog]{};
  size_t channel_log_len = 0;

 private:
  void preempt() {
    void (*const fn)(WifiSta&) = on_preempt;
    on_preempt = nullptr;
    if (fn != nullptr) fn(*preempt_sta);
  }

  bool open_ = false;
  uint8_t channel_ = 0U;
};

// One STA plus the AP side of its association. Methods build and deliver
// frames; nothing is answered unless the test asks for it.
struct Link {
  ScriptedMac mac{};
  WifiSta sta{mac};
  uint64_t now = 1000000ULL;
  uint8_t anonce[32] = {0x09};
  uint8_t gtk[16] = {0x07, 0x07, 0x07};
  uint8_t ptk[48]{};

  void deliver(const Frame& f) {
    mac.rx = &f;
    mac.rx_count = 1U;
    sta.poll(now);
  }

  size_t recv() {
    uint8_t eth[1600]{};
    return sta.recv_eth(eth, sizeof(eth));
  }

  // Cleartext FromDS data frame carrying an LLC/SNAP payload.
  static Frame data(const uint8_t dst[6], const uint8_t src[6],
                    uint16_t ethertype, const uint8_t* payload, size_t len,
                    uint16_t seq, uint8_t fc1_bits = 0U, uint8_t frag = 0U) {
    Frame f{};
    CHECK(build_data_header(f.data, sizeof(f.data), false, true, dst, kAp, src,
                            seq) == 24U);
    f.data[1] = static_cast<uint8_t>(f.data[1] | fc1_bits);
    f.data[22] = static_cast<uint8_t>(f.data[22] | frag);
    f.len = 24U + build_llc_snap(f.data + 24U, sizeof(f.data) - 24U, ethertype,
                                 payload, len);
    return f;
  }

  static Frame encrypt(const Frame& clear, const uint8_t key[16],
                       uint8_t key_id, uint64_t pn) {
    Frame f{};
    const size_t hdr = (clear.data[0] & 0x80U) != 0U ? 26U : 24U;
    f.len =
        crypto::ccmp_encrypt(key, key_id, pn, clear.data, hdr, clear.data + hdr,
                             clear.len - hdr, f.data, sizeof(f.data));
    CHECK(f.len > 0U);
    return f;
  }
  // Fragment `number` of a cleartext frame, whose body is cut every `chunk`
  // bytes. With a TID it is sent as QoS Data.
  static Frame fragment(const Frame& whole, size_t chunk, uint8_t number,
                        int tid = -1) {
    const size_t body = whole.len - 24U;
    const size_t at = chunk * number;
    CHECK(at < body);
    const size_t n = body - at < chunk ? body - at : chunk;
    Frame f{};
    std::memcpy(f.data, whole.data, 24U);
    f.data[22] = static_cast<uint8_t>(f.data[22] | number);
    if (at + n < body)
      f.data[1] = static_cast<uint8_t>(f.data[1] | kFcMoreFrag);
    size_t hdr = 24U;
    if (tid >= 0) {
      f.data[0] = static_cast<uint8_t>(f.data[0] | 0x80U);
      f.data[24] = static_cast<uint8_t>(tid);
      hdr = 26U;
    }
    std::memcpy(f.data + hdr, whole.data + 24U + at, n);
    f.len = hdr + n;
    return f;
  }

  Frame encrypt_ptk(const Frame& clear, uint64_t pn) const {
    return encrypt(clear, ptk + 32U, 0U, pn);
  }
  Frame encrypt_gtk(const Frame& clear, uint64_t pn) const {
    return encrypt(clear, gtk, kGtkId, pn);
  }

  static Frame beacon(bool wpa2) {
    Frame f{};
    f.data[0] = static_cast<uint8_t>(kMgmtBeacon << 4);
    std::memcpy(f.data + 4U, kBroadcast, 6U);
    std::memcpy(f.data + 10U, kAp, 6U);
    std::memcpy(f.data + 16U, kAp, 6U);
    f.data[34] = wpa2 ? 0x11U : 0x01U;  // ESS | Privacy
    size_t pos = 36U;
    f.data[pos++] = 0U;
    f.data[pos++] = 1U;
    f.data[pos++] = 'x';
    if (wpa2) pos += build_wpa2_rsn_ie(f.data + pos, sizeof(f.data) - pos, 4U);
    f.len = pos;
    return f;
  }

  void start(bool wpa2, uint8_t channel_hint) {
    CHECK(sta.init(kSta));
    StaConfig cfg{};
    cfg.ssid = "x";
    cfg.has_pmk = wpa2;
    std::memcpy(cfg.pmk, kPmk, sizeof(kPmk));
    cfg.channel = channel_hint;
    CHECK(sta.connect(cfg, now));
  }

  void associate(bool wpa2, uint8_t channel_hint = kChannel) {
    start(wpa2, channel_hint);
    deliver(beacon(wpa2));
    CHECK(sta.state() == StaState::authenticating);

    Frame auth{};
    auth.len = build_auth_open(auth.data, sizeof(auth.data), kAp, kAp, 1U, 2U);
    std::memcpy(auth.data + 4U, kSta, 6U);
    deliver(auth);
    CHECK(sta.state() == StaState::associating);

    Frame assoc{};
    assoc.data[0] = static_cast<uint8_t>(kMgmtAssocResp << 4);
    std::memcpy(assoc.data + 4U, kSta, 6U);
    std::memcpy(assoc.data + 10U, kAp, 6U);
    std::memcpy(assoc.data + 16U, kAp, 6U);
    assoc.data[28] = 0x01U;  // AID
    assoc.data[29] = 0xC0U;
    assoc.len = 30U;
    deliver(assoc);
    CHECK(sta.state() ==
          (wpa2 ? StaState::handshake_4way : StaState::connected));
    mac.tx_len = 0U;
  }

  // EAPOL-Key frame from the AP; `kck` signs it when non-null.
  static Frame eapol(uint16_t info, uint64_t replay, const uint8_t* nonce,
                     const uint8_t* key_data, size_t key_data_len,
                     const uint8_t* kck, uint16_t seq, uint64_t rsc = 0ULL) {
    uint8_t buf[256]{};
    const size_t n =
        build_eapol_key(buf, sizeof(buf), info, 16U, replay, nonce, key_data,
                        static_cast<uint16_t>(key_data_len), nullptr);
    CHECK(n > 0U);
    for (size_t i = 0; i < 6U; i++) {
      buf[4U + 61U + i] = static_cast<uint8_t>(rsc >> (8U * i));
    }
    if (kck != nullptr) {
      uint8_t mic[20]{};
      crypto::hmac_sha1(kck, 16U, buf, n, mic);
      std::memcpy(buf + 4U + 77U, mic, 16U);
    }
    return data(kSta, kAp, kEtherTypeEapol, buf, n, seq);
  }

  Frame m1(uint64_t replay, uint16_t seq, const uint8_t* nonce) const {
    return eapol(kM1Info, replay, nonce, nullptr, 0U, nullptr, seq);
  }
  Frame m1(uint64_t replay, uint16_t seq) const {
    return m1(replay, seq, anonce);
  }

  // Key Data = RSN IE (when `with_rsn`) + GTK KDE + padding, wrapped with KEK.
  Frame key_message(uint16_t info, uint64_t replay, const uint8_t* nonce,
                    const uint8_t keys[48], uint16_t seq, uint64_t rsc) const {
    uint8_t kd[48]{};
    size_t pos = build_wpa2_rsn_ie(kd, sizeof(kd), 4U);
    const uint8_t kde_hdr[8] = {0xDDU, 22U,   0x00U,  0x0FU,
                                0xACU, 0x01U, kGtkId, 0x00U};
    std::memcpy(kd + pos, kde_hdr, sizeof(kde_hdr));
    pos += sizeof(kde_hdr);
    std::memcpy(kd + pos, gtk, sizeof(gtk));
    pos += sizeof(gtk);
    kd[pos] = 0xDDU;
    uint8_t wrapped[56]{};
    size_t wrapped_len = 0U;
    CHECK(crypto::aes_key_wrap(keys + 16U, kd, sizeof(kd), wrapped,
                               sizeof(wrapped), wrapped_len));
    return eapol(info, replay, nonce, wrapped, wrapped_len, keys, seq, rsc);
  }
  Frame m3(uint64_t replay, uint16_t seq, uint64_t rsc = 0ULL) const {
    return key_message(kM3Info, replay, anonce, ptk, seq, rsc);
  }

  // Derive the PTK from the SNonce of a cleartext M2.
  void derive_from_m2(const Frame& m2, const uint8_t* nonce, uint8_t out[48]) {
    CHECK(m2.len >= 24U + 8U + 99U);
    crypto::derive_ptk_384(kPmk, kAp, kSta, nonce,
                           m2.data + 24U + 8U + 4U + 13U, out);
  }

  void connect_wpa2(uint64_t rsc = 0ULL) {
    associate(true);
    deliver(m1(1U, 10U));
    CHECK(mac.tx_len == 1U);
    derive_from_m2(mac.tx[0], anonce, ptk);
    deliver(m3(2U, 11U, rsc));
    CHECK(sta.is_connected());
    mac.tx_len = 0U;
  }

  // Send M1 of a pairwise rekey and get the PTK it leads to from our M2, which
  // is encrypted under the old one.
  void start_rekey(uint16_t seq, const uint8_t new_anonce[32], uint64_t m1_pn,
                   uint8_t new_ptk[48]) {
    deliver(encrypt_ptk(m1(3U, seq, new_anonce), m1_pn));
    CHECK(mac.tx_len == 1U);
    Frame m2{};
    std::memcpy(m2.data, mac.tx[0].data, 24U);
    uint64_t pn = 0ULL;
    uint8_t key_id = 0U;
    CHECK(crypto::ccmp_decrypt(ptk + 32U, mac.tx[0].data, mac.tx[0].len,
                               m2.data + 24U, sizeof(m2.data) - 24U, m2.len, pn,
                               key_id));
    m2.len += 24U;
    derive_from_m2(m2, new_anonce, new_ptk);
  }
};

// The AP retransmits M1 when M2 is slow to arrive, and may act on either M2.
// Every M2 for one ANonce must carry the same SNonce, or the PTK that the AP
// derives no longer matches ours and each M3 fails its MIC.
void test_repeated_m1_keeps_snonce() {
  Link l;
  l.associate(true);
  l.deliver(l.m1(1U, 10U));
  l.deliver(l.m1(2U, 11U));
  CHECK(l.mac.tx_len == 2U);
  const uint8_t* m2_a = l.mac.tx[0].data + 24U + 8U + 4U;
  const uint8_t* m2_b = l.mac.tx[1].data + 24U + 8U + 4U;
  CHECK(std::memcmp(m2_a + 13U, m2_b + 13U, 32U) == 0);  // same SNonce
  CHECK(m2_a[12] == 1U && m2_b[12] == 2U);               // own replay counter

  l.derive_from_m2(l.mac.tx[0], l.anonce, l.ptk);
  l.deliver(l.m3(3U, 12U));
  CHECK(l.sta.is_connected());

  // A new ANonce is a new handshake and does get a new SNonce.
  Link n;
  n.associate(true);
  n.deliver(n.m1(1U, 10U));
  const uint8_t other[32] = {0x55};
  n.deliver(n.m1(2U, 11U, other));
  CHECK(n.mac.tx_len == 2U);
  CHECK(std::memcmp(n.mac.tx[0].data + 49U, n.mac.tx[1].data + 49U, 32U) != 0);
}

// M1 carries no MIC. Once a PTK is installed the AP sends it encrypted, so a
// cleartext one is forged and must not disturb a rekey in progress.
void test_forged_cleartext_m1_during_rekey() {
  for (int forge = 0; forge < 2; forge++) {
    Link l;
    l.connect_wpa2();
    const uint8_t new_anonce[32] = {0x77};
    uint8_t new_ptk[48]{};
    l.start_rekey(20U, new_anonce, 50U, new_ptk);

    if (forge == 1) {
      const uint8_t evil[32] = {0x66};
      l.deliver(l.m1(~0ULL, 21U, evil));
      CHECK(l.mac.tx_len == 1U);  // not answered
    }
    l.deliver(l.encrypt_ptk(
        l.key_message(kM3Info, 4U, new_anonce, new_ptk, 22U, 0U), 51U));
    CHECK(l.sta.stats().ptk_rekeys == 1U);
    CHECK(l.sta.is_connected());
  }
}

// A frame that recv_eth() must return as `want` was sent: same length, same
// bytes after the addresses.
bool received(Link& l, const Frame& want) {
  uint8_t got[1600]{};
  const size_t n = l.sta.recv_eth(got, sizeof(got));
  const size_t len = want.len - 24U - 8U;  // without MAC and LLC/SNAP headers
  return n == 14U + len && std::memcmp(got, kSta, 6U) == 0 &&
         std::memcmp(got + 6U, kPeer, 6U) == 0 &&
         std::memcmp(got + 12U, want.data + 24U + 6U, len + 2U) == 0;
}

Frame test_frame(size_t payload_len, uint16_t seq) {
  uint8_t payload[WifiSta::kMaxEthFrameBytes - 14U];
  CHECK(payload_len <= sizeof(payload));
  for (size_t i = 0; i < payload_len; i++) {
    payload[i] = static_cast<uint8_t>(i * 13U + (i >> 8) + seq);
  }
  return Link::data(kSta, kPeer, kEtherTypeIpv4, payload, payload_len, seq);
}

// Every station must put fragments back together (IEEE 802.11-2020 §10.5).
void test_fragments_are_reassembled() {
  constexpr size_t kLongest = WifiSta::kMaxEthFrameBytes - 14U;
  for (const bool wpa2 : {false, true}) {
    for (const int tid : {-1, 0, 6}) {
      Link l;
      if (wpa2) {
        l.connect_wpa2();
      } else {
        l.associate(false);
      }
      uint64_t pn = 50U;
      uint16_t seq = 4090U;  // wraps on the way
      uint32_t frames = 0U;
      const auto send = [&](const Frame& f) {
        l.deliver(wpa2 ? l.encrypt_ptk(f, pn++) : f);
      };
      // Two halves, as a home router sent a 200-byte ping reply; an odd split;
      // the longest frame in two, and in all 16 fragments there can be.
      const size_t cases[][2] = {
          {228U, 118U}, {40U, 7U}, {kLongest, 1000U}, {kLongest, 95U}};
      for (const auto& c : cases) {
        const Frame whole = test_frame(c[0], seq & 0x0FFFU);
        seq += 5U;
        const size_t count = (whole.len - 24U + c[1] - 1U) / c[1];
        CHECK(count <= 16U);
        for (size_t i = 0; i < count; i++) {
          CHECK(l.recv() == 0U);  // nothing before the last one is in
          send(Link::fragment(whole, c[1], static_cast<uint8_t>(i), tid));
        }
        CHECK(received(l, whole));
        CHECK(l.sta.stats().reassembled == ++frames);
      }
      CHECK(l.recv() == 0U);
      CHECK(l.sta.stats().fragment_drop == 0U);
      CHECK(l.sta.stats().decrypt_fail == 0U);
    }
  }

  // The AP repeats a fragment whose ACK was lost, under the same packet number.
  Link l;
  l.connect_wpa2();
  const Frame whole = test_frame(200U, 30U);
  Frame first = Link::fragment(whole, 104U, 0U);
  Frame last = Link::fragment(whole, 104U, 1U);
  l.deliver(l.encrypt_ptk(first, 50U));
  first.data[1] = static_cast<uint8_t>(first.data[1] | kFcRetry);
  l.deliver(l.encrypt_ptk(first, 50U));
  l.deliver(l.encrypt_ptk(last, 51U));
  last.data[1] = static_cast<uint8_t>(last.data[1] | kFcRetry);
  l.deliver(l.encrypt_ptk(last, 51U));
  CHECK(received(l, whole));
  CHECK(l.recv() == 0U);
  CHECK(l.sta.stats().duplicate_drop == 2U);

  // An AP may fragment the handshake as well, which is not encrypted yet.
  Link h;
  h.associate(true);
  h.deliver(h.m1(1U, 10U));
  h.derive_from_m2(h.mac.tx[0], h.anonce, h.ptk);
  const Frame m3 = h.m3(2U, 11U);
  h.deliver(Link::fragment(m3, 100U, 0U));
  CHECK(!h.sta.is_connected());
  h.deliver(Link::fragment(m3, 100U, 1U));
  CHECK(h.sta.is_connected());
}

// Frames of different priorities may arrive interleaved, three at a time.
void test_interleaved_fragments() {
  Link l;
  l.connect_wpa2();
  uint64_t pn = 50U;
  Frame whole[4];
  for (uint8_t i = 0; i < 4U; i++) {
    whole[i] = test_frame(100U + i, static_cast<uint16_t>(30U + i));
  }
  // The packet numbers of each frame are consecutive, whatever is sent between.
  const auto send = [&](uint8_t i, uint8_t number) {
    l.deliver(l.encrypt_ptk(Link::fragment(whole[i], 60U, number, i),
                            pn + uint64_t{2} * i + number));
    l.now += 1000U;
  };
  for (uint8_t i = 0; i < 3U; i++) send(i, 0U);
  const Frame other = test_frame(20U, 40U);
  l.deliver(l.encrypt_ptk(other, 90U));
  CHECK(received(l, other));
  for (const uint8_t i : {uint8_t{1}, uint8_t{2}, uint8_t{0}}) {
    send(i, 1U);
    CHECK(received(l, whole[i]));
  }
  CHECK(l.sta.stats().fragment_drop == 0U);

  // A fourth takes the place of the oldest.
  pn = 100U;
  for (uint8_t i = 0; i < 4U; i++) send(i, 0U);
  for (uint8_t i = 0; i < 4U; i++) {
    send(i, 1U);
    CHECK(i == 0U ? l.recv() == 0U : received(l, whole[i]));
  }
  CHECK(l.sta.stats().fragment_drop == 2U);
}

// Fragments that do not make up one frame, by accident or because somebody
// mixed their own with ours, must not reach recv_eth() in any form, nor keep
// the next frame from arriving.
void test_stray_fragments_are_dropped() {
  const Frame whole = test_frame(300U, 30U);
  const auto part = [&](uint8_t number) {
    return Link::fragment(whole, 110U, number);
  };
  const auto finish = [](Link& l, uint32_t dropped, uint64_t pn) {
    CHECK(l.recv() == 0U);
    CHECK(l.sta.stats().reassembled == 0U);
    CHECK(l.sta.stats().fragment_drop == dropped);
    const Frame next = test_frame(300U, 31U);
    for (uint8_t i = 0; i < 3U; i++) {
      l.deliver(l.encrypt_ptk(Link::fragment(next, 110U, i), pn + i));
    }
    CHECK(received(l, next));
  };

  {  // Bodies that each look like a whole frame (CVE-2020-26142).
    Link l;
    l.connect_wpa2();
    const uint8_t payload[40] = "attacker-chosen fragment body";
    l.deliver(l.encrypt_ptk(Link::data(kSta, kPeer, kEtherTypeIpv4, payload,
                                       sizeof(payload), 29U, kFcMoreFrag, 0U),
                            50U));
    l.deliver(l.encrypt_ptk(Link::data(kSta, kPeer, kEtherTypeIpv4, payload,
                                       sizeof(payload), 28U, 0U, 1U),
                            51U));
    finish(l, 1U, 60U);
    CHECK(l.sta.stats().fragment_drop == 2U);  // the next frame displaced one
  }
  {  // The middle one is missing.
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.deliver(l.encrypt_ptk(part(2U), 51U));
    finish(l, 1U, 60U);
  }
  {  // Another TID.
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.deliver(l.encrypt_ptk(Link::fragment(whole, 110U, 1U, 5), 51U));
    l.deliver(l.encrypt_ptk(part(2U), 52U));
    finish(l, 2U, 60U);
  }
  {  // Packet numbers with a gap (CVE-2020-26146).
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.deliver(l.encrypt_ptk(part(1U), 52U));
    l.deliver(l.encrypt_ptk(part(2U), 53U));
    finish(l, 2U, 60U);
  }
  {  // A cleartext one among encrypted ones (CVE-2020-26147).
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.deliver(part(1U));
    l.deliver(l.encrypt_ptk(part(2U), 52U));
    finish(l, 2U, 60U);
  }
  {  // The first in cleartext, the rest encrypted.
    Link l;
    l.connect_wpa2();
    l.deliver(part(0U));
    l.deliver(l.encrypt_ptk(part(1U), 1U));
    l.deliver(l.encrypt_ptk(part(2U), 2U));
    finish(l, 2U, 60U);
  }
  {  // Another source address.
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    Frame f = part(1U);
    std::memcpy(f.data + 16U, kAp, 6U);
    l.deliver(l.encrypt_ptk(f, 51U));
    l.deliver(l.encrypt_ptk(part(2U), 52U));
    finish(l, 2U, 60U);
  }
  {  // Broadcasts are never fragmented (CVE-2020-26145).
    Link l;
    l.connect_wpa2();
    for (uint8_t i = 0; i < 3U; i++) {
      Frame f = part(i);
      std::memcpy(f.data + 4U, kBroadcast, 6U);
      l.deliver(l.encrypt_gtk(f, 50U + i));
    }
    finish(l, 3U, 60U);
  }
  {  // The rest comes too late.
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.now += 600000U;
    l.deliver(l.encrypt_ptk(part(1U), 51U));
    l.deliver(l.encrypt_ptk(part(2U), 52U));
    finish(l, 2U, 60U);
  }
  {  // More than any frame may hold.
    Link l;
    l.connect_wpa2();
    const Frame big = test_frame(1400U, 30U);
    for (uint8_t i = 0; i < 15U; i++) {
      Frame f = Link::fragment(big, 700U, i == 0U ? 0U : 1U);
      f.data[1] = static_cast<uint8_t>(f.data[1] | kFcMoreFrag);
      f.data[22] = static_cast<uint8_t>((f.data[22] & 0xF0U) | i);
      l.deliver(l.encrypt_ptk(f, 50U + i));
    }
    finish(l, 15U, 70U);
  }
  {  // One fragment from before a reconnection (CVE-2020-24586).
    Link l;
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(0U), 50U));
    l.connect_wpa2();
    l.deliver(l.encrypt_ptk(part(1U), 51U));
    l.deliver(l.encrypt_ptk(part(2U), 52U));
    finish(l, 2U, 60U);  // init() has reset the count of the first
  }
  {  // Fragments under two keys (CVE-2020-24587).
    Link l;
    l.connect_wpa2();
    const uint8_t new_anonce[32] = {0x77};
    uint8_t new_ptk[48]{};
    l.start_rekey(20U, new_anonce, 50U, new_ptk);
    const Frame m3 = l.key_message(kM3Info, 4U, new_anonce, new_ptk, 22U, 0U);
    // On another TID than M3, so that M3 does not push the fragment out.
    l.deliver(l.encrypt_ptk(Link::fragment(whole, 110U, 0U, 5), 60U));
    l.deliver(l.encrypt_ptk(m3, 61U));
    CHECK(l.sta.stats().ptk_rekeys == 1U);
    std::memcpy(l.ptk, new_ptk, sizeof(new_ptk));
    l.deliver(l.encrypt_ptk(Link::fragment(whole, 110U, 1U, 5), 61U));
    l.deliver(l.encrypt_ptk(Link::fragment(whole, 110U, 2U, 5), 62U));
    finish(l, 3U, 70U);
  }
}

// When our ACK is lost the AP's MAC sends the same frame again with Retry set.
void test_mac_retries_are_deduplicated() {
  // Open network: no CCMP packet number to catch the copy.
  Link l;
  l.associate(false);
  const uint8_t payload[8] = "DUP";
  const auto frame = [&](uint16_t seq, uint8_t fc1_bits) {
    return Link::data(kSta, kPeer, kEtherTypeIpv4, payload, sizeof(payload),
                      seq, fc1_bits);
  };
  l.deliver(frame(100U, 0U));
  l.deliver(frame(100U, kFcRetry));
  CHECK(l.recv() == 14U + sizeof(payload));
  CHECK(l.recv() == 0U);
  CHECK(l.sta.stats().duplicate_drop == 1U);

  // A retry of a frame we never received is new, and so is a sequence number
  // reused without Retry.
  l.deliver(frame(101U, kFcRetry));
  CHECK(l.recv() == 14U + sizeof(payload));
  l.deliver(frame(101U, 0U));
  CHECK(l.recv() == 14U + sizeof(payload));

  // Broadcasts are never retried.
  const Frame bcast = Link::data(kBroadcast, kPeer, kEtherTypeArp, payload,
                                 sizeof(payload), 101U, kFcRetry);
  l.deliver(bcast);
  CHECK(l.recv() == 14U + sizeof(payload));

  // A duplicated M1 is answered once.
  Link w;
  w.associate(true);
  Frame m1 = w.m1(1U, 10U);
  w.deliver(m1);
  m1.data[1] = static_cast<uint8_t>(m1.data[1] | kFcRetry);
  w.deliver(m1);
  CHECK(w.mac.tx_len == 1U);
}

// Broadcasts captured before we joined must not be accepted afterwards: the Key
// RSC sent with the GTK is where its replay window starts.
void test_group_replay_window_starts_at_rsc() {
  Link l;
  l.connect_wpa2(1000ULL);
  const uint8_t payload[8] = "ARP";
  const auto bcast = [&](uint64_t pn) {
    return l.encrypt_gtk(Link::data(kBroadcast, kPeer, kEtherTypeArp, payload,
                                    sizeof(payload), 40U),
                         pn);
  };
  l.deliver(bcast(5U));
  l.deliver(bcast(1000U));
  CHECK(l.recv() == 0U);
  CHECK(l.sta.stats().replay_drop == 2U);
  l.deliver(bcast(1001U));
  CHECK(l.recv() == 14U + sizeof(payload));

  // Group Key Handshake: a new GTK starts from the RSC sent with it, and a
  // repeat of the message with the same GTK leaves the window alone.
  l.gtk[0] = 0x70U;
  l.deliver(l.encrypt_ptk(
      l.key_message(kGroupM1Info, 3U, nullptr, l.ptk, 41U, 50U), 60U));
  CHECK(l.sta.stats().gtk_rotations == 1U);
  l.deliver(bcast(50U));
  CHECK(l.recv() == 0U);
  l.deliver(bcast(55U));
  CHECK(l.recv() == 14U + sizeof(payload));
  l.deliver(l.encrypt_ptk(
      l.key_message(kGroupM1Info, 4U, nullptr, l.ptk, 42U, 50U), 61U));
  CHECK(l.sta.stats().gtk_rotations == 1U);
  l.deliver(bcast(55U));
  CHECK(l.recv() == 0U);

  // An RSC in the wrong byte order must not leave us deaf to broadcasts.
  Link swapped;
  swapped.connect_wpa2(0x050000000000ULL);
  swapped.deliver(
      swapped.encrypt_gtk(Link::data(kBroadcast, kPeer, kEtherTypeArp, payload,
                                     sizeof(payload), 40U),
                          6U));
  CHECK(swapped.recv() == 14U + sizeof(payload));
}

// An AP that restarts deauthenticates all of its stations with one broadcast.
void test_broadcast_deauth_disconnects() {
  for (const uint8_t subtype : {kMgmtDeauth, kMgmtDisassoc}) {
    Link l;
    l.connect_wpa2();
    Frame f{};
    f.len = build_deauth(f.data, sizeof(f.data), kBroadcast, kPeer, kPeer, 50U);
    f.data[0] = static_cast<uint8_t>(subtype << 4);
    l.deliver(f);
    CHECK(l.sta.is_connected());  // another BSS

    f.len = build_deauth(f.data, sizeof(f.data), kPeer, kAp, kAp, 51U);
    f.data[0] = static_cast<uint8_t>(subtype << 4);
    l.deliver(f);
    CHECK(l.sta.is_connected());  // another station

    f.len = build_deauth(f.data, sizeof(f.data), kBroadcast, kAp, kAp, 52U);
    f.data[0] = static_cast<uint8_t>(subtype << 4);
    l.deliver(f);
    CHECK(l.sta.state() == StaState::scanning);
    CHECK(l.sta.stats().disconnects == 1U);
  }
}

// The AP relays our broadcasts to the whole BSS. Seeing our own ARP come back
// would look like an address conflict to an IP stack.
void test_own_broadcast_echo_is_dropped() {
  Link l;
  l.connect_wpa2();
  const uint8_t payload[8] = "WHOHAS";
  l.deliver(l.encrypt_gtk(Link::data(kBroadcast, kSta, kEtherTypeArp, payload,
                                     sizeof(payload), 60U),
                          5U));
  CHECK(l.recv() == 0U);
  l.deliver(l.encrypt_gtk(Link::data(kBroadcast, kPeer, kEtherTypeArp, payload,
                                     sizeof(payload), 61U),
                          6U));
  CHECK(l.recv() == 14U + sizeof(payload));
}

// Every scan gives its first channel a full dwell, however stale the timer was
// when the scan began.
void test_scan_dwells_on_first_channel() {
  // Rescan after a handshake timeout.
  Link l;
  l.associate(true, 0U);
  l.mac.channel_log_len = 0U;
  l.now += 4000000ULL;
  l.sta.poll(l.now);
  CHECK(l.sta.state() == StaState::scanning);
  CHECK(l.sta.stats().disconnects == 1U);
  l.now += 119000ULL;
  l.sta.poll(l.now);
  CHECK(l.mac.channel_log_len == 1U && l.mac.channel_log[0] == 1U);
  l.now += 1000ULL;
  l.sta.poll(l.now);
  CHECK(l.mac.channel_log_len == 2U && l.mac.channel_log[1] == 2U);

  // connect() with a passphrase: PBKDF2 takes about a second on target, all of
  // it after the caller read the clock.
  Link c;
  CHECK(c.sta.init(kSta));
  StaConfig cfg{};
  cfg.ssid = "x";
  cfg.passphrase = "supersecret123";
  CHECK(c.sta.connect(cfg, c.now));
  c.now += 1000000ULL;
  c.sta.poll(c.now);
  c.now += 119000ULL;
  c.sta.poll(c.now);
  CHECK(c.mac.channel_log_len == 1U && c.mac.channel_log[0] == 1U);
  c.now += 1000ULL;
  c.sta.poll(c.now);
  CHECK(c.mac.channel_log_len == 2U && c.mac.channel_log[1] == 2U);
}

constexpr uint8_t kEthOuter[14 + 5] = {
    0x02, 0, 0, 0, 0, 0x09, 0x02, 0,   0,  // to kPeer
    0,    0, 1, 8, 0, 'o',  'u',  't', 'e', 'r'};
constexpr uint8_t kEthInner[14 + 5] = {
    0x02, 0, 0, 0, 0, 0x09, 0x02, 0,   0,  // to kPeer
    0,    0, 1, 8, 0, 'i',  'n',  'n', 'e', 'r'};

bool g_nested_ok = false;
void nested_send_eth(WifiSta& sta) {
  g_nested_ok = sta.send_eth(kEthInner, sizeof(kEthInner));
}
void nested_controls(WifiSta& sta) {
  StaConfig cfg{};
  cfg.ssid = "y";
  g_nested_ok = sta.connect(cfg, 0U) || sta.start_scan(0U) ||
                sta.disconnect() ||
                sta.send_vendor_action(kPeer, kPeer, kPeer, sizeof(kPeer));
  sta.poll(~0ULL);  // would time the link out if it ran
}

// A higher-priority context that preempts send_eth() or poll() must not touch
// the shared TX buffer or packet counter: the frame it interrupted would go out
// corrupted, or twice under one packet number.
void test_preempting_calls_back_off() {
  for (void (*nested)(WifiSta&) : {nested_send_eth, nested_controls}) {
    Link l;
    l.connect_wpa2();
    l.mac.preempt_sta = &l.sta;

    g_nested_ok = true;
    l.mac.on_preempt = nested;
    CHECK(l.sta.send_eth(kEthOuter, sizeof(kEthOuter)));
    CHECK(!g_nested_ok);
    CHECK(l.sta.is_connected());
    CHECK(l.mac.tx_len == 1U);
    uint8_t clear[64]{};
    size_t clear_len = 0U;
    uint64_t pn = 0ULL;
    uint8_t key_id = 0U;
    CHECK(crypto::ccmp_decrypt(l.ptk + 32U, l.mac.tx[0].data, l.mac.tx[0].len,
                               clear, sizeof(clear), clear_len, pn, key_id));
    CHECK(clear_len == 8U + 5U && std::memcmp(clear + 8U, "outer", 5U) == 0);

    g_nested_ok = true;
    l.mac.on_preempt = nested;
    l.sta.poll(l.now);
    CHECK(!g_nested_ok);
    CHECK(l.sta.is_connected());

    // Once the outer call is done, both work again.
    CHECK(l.sta.send_eth(kEthInner, sizeof(kEthInner)));
    CHECK(l.sta.disconnect());
  }
}

WifiSta* g_callback_sta = nullptr;
int g_callback_replies = 0;
void reply_to_vendor_action(const uint8_t src[6], const uint8_t oui[3],
                            const uint8_t* body, size_t len, int8_t) {
  if (g_callback_sta->send_vendor_action(src, oui, body, len)) {
    g_callback_replies++;
  }
}

// The vendor action callback runs inside poll() and may still transmit.
void test_vendor_callback_may_reply() {
  Link l;
  l.connect_wpa2();
  g_callback_sta = &l.sta;
  l.sta.set_vendor_action_callback(reply_to_vendor_action);
  const uint8_t oui[3] = {0x18, 0xFE, 0x34};
  Frame f{};
  f.len = build_vendor_action(f.data, sizeof(f.data), kSta, kPeer, kBroadcast,
                              70U, oui, oui, sizeof(oui));
  l.deliver(f);
  CHECK(g_callback_replies == 1);
  CHECK(l.mac.tx_len == 1U);
}

Link* g_callback_link = nullptr;
int g_callback_intact = 0;
void vendor_action_preempted_by_poll(const uint8_t* /*src*/,
                                     const uint8_t* /*oui*/,
                                     const uint8_t* body, size_t len, int8_t) {
  uint8_t before[64]{};
  CHECK(len <= sizeof(before));
  std::memcpy(before, body, len);
  uint8_t payload[200];
  std::memset(payload, 0xEE, sizeof(payload));
  static Frame next;
  next = Link::data(kSta, kPeer, kEtherTypeIpv4, payload, sizeof(payload), 71U);
  g_callback_link->deliver(next);
  if (std::memcmp(body, before, len) == 0) g_callback_intact++;
}

// A poll() from a higher priority while the callback runs must not put the next
// frame where the callback is still reading its own.
void test_poll_leaves_the_callback_its_frame() {
  Link l;
  l.associate(false);
  g_callback_link = &l;
  g_callback_intact = 0;
  l.sta.set_vendor_action_callback(vendor_action_preempted_by_poll);
  const uint8_t oui[3] = {0x18, 0xFE, 0x34};
  const uint8_t body[40] = "payload of the vendor action";
  Frame f{};
  f.len = build_vendor_action(f.data, sizeof(f.data), kSta, kPeer, kBroadcast,
                              70U, oui, body, sizeof(body));
  l.deliver(f);
  CHECK(g_callback_intact == 1);
  CHECK(l.recv() == 14U + 200U);  // the poll() that was interrupted takes it
}

// recv_eth() skips frames left over from a connection that has ended, without
// losing the ones that follow them in the queue.
void test_stale_eth_frames_are_skipped() {
  Link l;
  l.associate(false);
  const uint8_t payload[8] = "OLD";
  const auto send = [&](uint16_t seq, size_t len) {
    l.deliver(Link::data(kSta, kPeer, kEtherTypeIpv4, payload, len, seq));
  };
  send(80U, 3U);
  send(81U, 3U);
  l.associate(false);
  send(82U, 4U);
  CHECK(l.recv() == 14U + 4U);
  CHECK(l.recv() == 0U);
}

// The MAC may hold more frames than fit the queue for recv_eth(). A caller that
// reads after every poll() must get them all; one that never reads must not
// keep the link from being served.
void test_full_queue_leaves_frames_in_the_mac() {
  constexpr size_t kFits = WifiSta::kEthRxQueueDepth - 1U;
  constexpr size_t kBurst = 2U * kFits + 3U;
  static Frame burst[kBurst];
  const uint8_t payload[kBurst] = "BURST";
  for (size_t i = 0; i < kBurst; i++) {
    burst[i] = Link::data(kSta, kPeer, kEtherTypeIpv4, payload, 1U + i,
                          static_cast<uint16_t>(100U + i));
  }

  Link l;
  l.associate(false);
  l.mac.rx = burst;
  l.mac.rx_count = kBurst;
  size_t got = 0U;
  for (const size_t left : {kBurst - kFits, kBurst - 2U * kFits, size_t{0}}) {
    l.sta.poll(l.now);
    CHECK(l.mac.rx_count == left);
    while (l.recv() == 14U + 1U + got) got++;
  }
  CHECK(got == kBurst);
  CHECK(l.sta.stats().queue_drop == 0U);

  // Nobody reads: the queue fills up, and from then on everything is taken.
  Link idle;
  idle.associate(false);
  idle.mac.rx = burst;
  idle.mac.rx_count = kBurst;
  idle.sta.poll(idle.now);
  CHECK(idle.mac.rx_count == kBurst - kFits);
  idle.sta.poll(idle.now);
  CHECK(idle.mac.rx_count == 0U);
  CHECK(idle.sta.stats().queue_drop == kBurst - kFits);
  const uint32_t beacons = idle.sta.stats().beacons_rx;
  idle.deliver(Link::beacon(false));
  CHECK(idle.sta.stats().beacons_rx == beacons + 1U);
  for (size_t i = 0; i < kFits; i++) CHECK(idle.recv() == 14U + 1U + i);
  CHECK(idle.recv() == 0U);
}

// Payloads are built, encrypted, decrypted and queued where they lie. Every
// size of Ethernet frame up to the largest must come through both ways
// unchanged, and frames that no longer fit the queue must not disturb those
// that did.
void test_eth_round_trip() {
  uint8_t eth[WifiSta::kMaxEthFrameBytes];
  std::memcpy(eth, kPeer, 6U);
  std::memcpy(eth + 6U, kSta, 6U);
  eth[12] = 0x08U;
  eth[13] = 0x00U;
  for (size_t i = 14U; i < sizeof(eth); i++) {
    eth[i] = static_cast<uint8_t>(i * 13U + (i >> 8));
  }
  for (const bool wpa2 : {false, true}) {
    Link l;
    if (wpa2) {
      l.connect_wpa2();
    } else {
      l.associate(false);
    }
    uint16_t seq = 100U;
    uint64_t pn = 1U;
    for (size_t len = 14U; len <= sizeof(eth); len += len < 80U ? 1U : 103U) {
      const size_t payload_len = len - 14U;
      l.mac.tx_len = 0U;
      CHECK(l.sta.send_eth(eth, len));
      CHECK(l.mac.tx_len == 1U);
      const Frame& sent = l.mac.tx[0];
      const Frame want =
          Link::data(kPeer, kSta, kEtherTypeIpv4, eth + 14U, payload_len, 0U);
      uint8_t clear[1600]{};
      size_t clear_len = sent.len - 24U;
      if (wpa2) {
        uint64_t got_pn = 0U;
        uint8_t key_id = 0U;
        CHECK(crypto::ccmp_decrypt(l.ptk + 32U, sent.data, sent.len, clear,
                                   sizeof(clear), clear_len, got_pn, key_id));
      } else {
        std::memcpy(clear, sent.data + 24U, clear_len);
      }
      CHECK(clear_len == want.len - 24U);
      CHECK(std::memcmp(clear, want.data + 24U, clear_len) == 0);

      const Frame rx =
          Link::data(kSta, kPeer, kEtherTypeIpv4, eth + 14U, payload_len, seq);
      seq++;
      l.deliver(wpa2 ? l.encrypt_ptk(rx, pn++) : rx);
      uint8_t got[1600]{};
      CHECK(l.sta.recv_eth(got, sizeof(got)) == len);
      CHECK(std::memcmp(got, kSta, 6U) == 0);
      CHECK(std::memcmp(got + 6U, kPeer, 6U) == 0);
      CHECK(std::memcmp(got + 12U, eth + 12U, payload_len + 2U) == 0);
    }

    size_t queued = 0U;
    for (size_t len = 1U; len <= 12U; len++) {
      const Frame rx =
          Link::data(kSta, kPeer, kEtherTypeIpv4, eth + 14U, len, seq);
      seq++;
      l.deliver(wpa2 ? l.encrypt_ptk(rx, pn++) : rx);
    }
    while (l.recv() == 14U + queued + 1U) queued++;
    CHECK(queued == WifiSta::kEthRxQueueDepth - 1U);
    CHECK(l.recv() == 0U);
  }
}

}  // namespace

int main() {
  test_repeated_m1_keeps_snonce();
  test_forged_cleartext_m1_during_rekey();
  test_fragments_are_reassembled();
  test_interleaved_fragments();
  test_stray_fragments_are_dropped();
  test_mac_retries_are_deduplicated();
  test_group_replay_window_starts_at_rsc();
  test_broadcast_deauth_disconnects();
  test_own_broadcast_echo_is_dropped();
  test_scan_dwells_on_first_channel();
  test_preempting_calls_back_off();
  test_vendor_callback_may_reply();
  test_poll_leaves_the_callback_its_frame();
  test_stale_eth_frames_are_skipped();
  test_full_queue_leaves_frames_in_the_mac();
  test_eth_round_trip();
  return test::result();
}

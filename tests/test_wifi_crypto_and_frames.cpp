// Host ASan+UBSan known-answer tests for mucore::wifi::crypto and 802.11 frame
// codecs (FIPS-197 AES-128, FIPS 180-4 SHA-1, RFC 2202 HMAC-SHA1, RFC 6070 /
// IEEE 802.11i PBKDF2-SHA1 PMK, PRF-384 PTK, RFC 3394 AES-KW, IEEE 802.11i
// AES-128-CCMP, and 802.11 <-> Ethernet II / EAPOL / Vendor Action framing).
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mucore/wifi/crypto.hpp"
#include "mucore/wifi/frame.hpp"

using namespace mucore::wifi;

namespace {

void test_aes128_fips197() {
  // FIPS-197 Appendix B test vector.
  constexpr uint8_t kKey[16] = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
                                0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};
  constexpr uint8_t kPt[16] = {0x32, 0x43, 0xF6, 0xA8, 0x88, 0x5A, 0x30, 0x8D,
                               0x31, 0x31, 0x98, 0xA2, 0xE0, 0x37, 0x07, 0x34};
  constexpr uint8_t kCt[16] = {0x39, 0x25, 0x84, 0x1D, 0x02, 0xDC, 0x09, 0xFB,
                               0xDC, 0x11, 0x85, 0x97, 0x19, 0x6A, 0x0B, 0x32};
  uint8_t out[16]{};
  uint8_t dec[16]{};
  crypto::aes128_encrypt_block_sw(kKey, kPt, out);
  assert(std::memcmp(out, kCt, 16U) == 0);
  crypto::aes128_decrypt_block_sw(kKey, out, dec);
  assert(std::memcmp(dec, kPt, 16U) == 0);
}

void test_sha1_hmac_pbkdf2() {
  // FIPS 180-4 SHA-1("abc").
  constexpr uint8_t kAbcHash[20] = {0xA9, 0x99, 0x3E, 0x36, 0x47, 0x06, 0x81,
                                    0x6A, 0xBA, 0x3E, 0x25, 0x71, 0x78, 0x50,
                                    0xC2, 0x6C, 0x9C, 0xD0, 0xD8, 0x9D};
  uint8_t digest[20]{};
  crypto::sha1(reinterpret_cast<const uint8_t*>("abc"), 3U, digest);
  assert(std::memcmp(digest, kAbcHash, 20U) == 0);

  // Multi-block SHA-1 (56 bytes crosses the 56-byte padding threshold).
  const char* msg56 =
      "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
  constexpr uint8_t kHash56[20] = {0x84, 0x98, 0x3E, 0x44, 0x1C, 0x3B, 0xD2,
                                   0x6E, 0xBA, 0xAE, 0x4A, 0xA1, 0xF9, 0x51,
                                   0x29, 0xE5, 0xE5, 0x46, 0x70, 0xF1};
  crypto::sha1(reinterpret_cast<const uint8_t*>(msg56), 56U, digest);
  assert(std::memcmp(digest, kHash56, 20U) == 0);

  // RFC 2202 Test Case 2: HMAC-SHA1("Jefe", "what do ya want for nothing?").
  constexpr uint8_t kHmac2[20] = {0xEF, 0xFC, 0xDF, 0x6A, 0xE5, 0xEB, 0x2F,
                                  0xA2, 0xD2, 0x74, 0x16, 0xD5, 0xF1, 0x84,
                                  0xDF, 0x9C, 0x25, 0x9A, 0x7C, 0x79};
  crypto::hmac_sha1(
      reinterpret_cast<const uint8_t*>("Jefe"), 4U,
      reinterpret_cast<const uint8_t*>("what do ya want for nothing?"), 28U,
      digest);
  assert(std::memcmp(digest, kHmac2, 20U) == 0);

  // IEEE 802.11i WPA2-PSK official test vector (RFC 6070 / 802.11-2012 M.4.3):
  // passphrase = "password", SSID = "IEEE" -> 4096 iter PBKDF2-SHA1.
  constexpr uint8_t kWantPmk[32] = {
      0xF4, 0x2C, 0x6F, 0xC5, 0x2D, 0xF0, 0xEB, 0xEF, 0x9E, 0xBB, 0x4B,
      0x90, 0xB3, 0x8A, 0x5F, 0x90, 0x2E, 0x83, 0xFE, 0x1B, 0x13, 0x5A,
      0x70, 0xE2, 0x3A, 0xED, 0x76, 0x2E, 0x97, 0x10, 0xA1, 0x2E};
  uint8_t pmk[32]{};
  crypto::derive_pmk("password", 8U, reinterpret_cast<const uint8_t*>("IEEE"),
                     4U, pmk);
  assert(std::memcmp(pmk, kWantPmk, 32U) == 0);

  // RFC 6070 Test Case 5: two output blocks, the second one cut short.
  constexpr uint8_t kDk5[25] = {0x3D, 0x2E, 0xEC, 0x4F, 0xE4, 0x1C, 0x84,
                                0x9B, 0x80, 0xC8, 0xD8, 0x36, 0x62, 0xC0,
                                0xE4, 0x4A, 0x8B, 0x29, 0x1A, 0x96, 0x4C,
                                0xF2, 0xF0, 0x70, 0x38};
  uint8_t dk[25]{};
  crypto::pbkdf2_sha1(
      reinterpret_cast<const uint8_t*>("passwordPASSWORDpassword"), 24U,
      reinterpret_cast<const uint8_t*>("saltSALTsaltSALTsaltSALTsaltSALTsalt"),
      36U, 4096U, dk, sizeof(dk));
  assert(std::memcmp(dk, kDk5, sizeof(dk)) == 0);
}

// Every message length around the block boundaries, and keys from empty to
// longer than a block. Each result is folded into one digest, to compare with
// the same calculation by Python's hashlib and hmac.
void test_sha1_hmac_all_lengths() {
  uint8_t buf[200];
  for (size_t i = 0U; i < sizeof(buf); i++) {
    buf[i] = static_cast<uint8_t>(i * 7U + 3U);
  }
  uint8_t digest[20];

  crypto::Sha1Ctx all{};
  crypto::sha1_init(all);
  for (size_t n = 0U; n < sizeof(buf); n++) {
    crypto::sha1(buf, n, digest);
    crypto::sha1_update(all, digest, sizeof(digest));
  }
  crypto::sha1_final(all, digest);
  constexpr uint8_t kWantSha1[20] = {0x8B, 0x12, 0xEE, 0x1D, 0x73, 0xDE, 0x52,
                                     0x87, 0xDB, 0x7F, 0xC3, 0xD8, 0x64, 0xD1,
                                     0xC7, 0x32, 0xAC, 0x69, 0x9E, 0x94};
  assert(std::memcmp(digest, kWantSha1, 20U) == 0);

  crypto::sha1_init(all);
  for (size_t key_len = 0U; key_len < 131U; key_len += 13U) {
    for (size_t n = 0U; n < 150U; n++) {
      const size_t at = key_len + n <= 200U ? key_len : 200U - n;
      crypto::hmac_sha1(buf, key_len, buf + at, n, digest);
      crypto::sha1_update(all, digest, sizeof(digest));
    }
  }
  crypto::sha1_final(all, digest);
  constexpr uint8_t kWantHmac[20] = {0x88, 0xB2, 0xFF, 0xA4, 0xBE, 0x6A, 0xFA,
                                     0x3B, 0xEE, 0x6A, 0x4C, 0xFA, 0x52, 0x59,
                                     0x95, 0x27, 0xAB, 0xEF, 0xFE, 0xA9};
  assert(std::memcmp(digest, kWantHmac, 20U) == 0);
}

void test_prf384_and_aes_kw() {
  // PRF-384 must be symmetric with respect to (ap_mac, sta_mac) and (anonce,
  // snonce) ordering.
  uint8_t pmk[32]{};
  uint8_t anonce[32]{};
  uint8_t snonce[32]{};
  for (uint8_t i = 0; i < 32U; i++) {
    pmk[i] = static_cast<uint8_t>(i + 1U);
    anonce[i] = static_cast<uint8_t>(0x10U + i);
    snonce[i] = static_cast<uint8_t>(0x80U + i);
  }
  const uint8_t mac_a[6] = {0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x03};
  const uint8_t mac_b[6] = {0x11, 0x22, 0x33, 0x04, 0x05, 0x06};
  uint8_t ptk1[48]{};
  uint8_t ptk2[48]{};
  crypto::derive_ptk_384(pmk, mac_a, mac_b, anonce, snonce, ptk1);
  crypto::derive_ptk_384(pmk, mac_b, mac_a, snonce, anonce, ptk2);
  assert(std::memcmp(ptk1, ptk2, 48U) == 0);

  // RFC 3394 Section 4.1: Wrap 128-bit Key Data with a 128-bit KEK.
  constexpr uint8_t kKek[16] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                                0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};
  constexpr uint8_t kData[16] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55,
                                 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB,
                                 0xCC, 0xDD, 0xEE, 0xFF};
  constexpr uint8_t kWantWrap[24] = {
      0x1F, 0xA6, 0x8B, 0x0A, 0x81, 0x12, 0xB4, 0x47, 0xAE, 0xF3, 0x4B, 0xD8,
      0xFB, 0x5A, 0x7B, 0x82, 0x9D, 0x3E, 0x86, 0x23, 0x71, 0xD2, 0xCF, 0xE5};

  uint8_t wrapped[32]{};
  size_t wlen = 0U;
  assert(
      crypto::aes_key_wrap(kKek, kData, 16U, wrapped, sizeof(wrapped), wlen));
  assert(wlen == 24U);
  assert(std::memcmp(wrapped, kWantWrap, 24U) == 0);

  uint8_t unwrapped[32]{};
  size_t ulen = 0U;
  assert(crypto::aes_key_unwrap(kKek, wrapped, wlen, unwrapped,
                                sizeof(unwrapped), ulen));
  assert(ulen == 16U);
  assert(std::memcmp(unwrapped, kData, 16U) == 0);

  // Tampering with wrapped key data must fail RFC 3394 integrity check.
  wrapped[5] ^= 0x01U;
  assert(!crypto::aes_key_unwrap(kKek, wrapped, wlen, unwrapped,
                                 sizeof(unwrapped), ulen));
  // Nothing of the rejected key is left behind.
  for (size_t i = 0U; i < 16U; i++) assert(unwrapped[i] == 0U);
}

// Key data of every length up to that of an M3 with several KDEs. The wrapped
// results are folded into one digest, to compare with the same calculation by
// Python's `cryptography`.
void test_aes_kw_all_lengths() {
  constexpr uint8_t kKek[16] = {0xC9, 0x7C, 0x1F, 0x67, 0xCE, 0x37, 0x11, 0x85,
                                0x51, 0x4A, 0x8A, 0x19, 0xF2, 0xBD, 0xD5, 0x2F};
  uint8_t plain[200];
  for (size_t i = 0U; i < sizeof(plain); i++) {
    plain[i] = static_cast<uint8_t>(i * 7U + 3U);
  }
  crypto::Sha1Ctx all{};
  crypto::sha1_init(all);
  for (size_t n = 16U; n < sizeof(plain); n += 8U) {
    uint8_t wrapped[208]{};
    size_t wrapped_len = 0U;
    assert(crypto::aes_key_wrap(kKek, plain, n, wrapped, sizeof(wrapped),
                                wrapped_len));
    crypto::sha1_update(all, wrapped, wrapped_len);
    uint8_t back[200]{};
    size_t back_len = 0U;
    assert(crypto::aes_key_unwrap(kKek, wrapped, wrapped_len, back,
                                  sizeof(back), back_len));
    assert(back_len == n && std::memcmp(back, plain, n) == 0);
  }
  uint8_t digest[20];
  crypto::sha1_final(all, digest);
  constexpr uint8_t kWant[20] = {0x5F, 0x66, 0xE8, 0x63, 0xAC, 0xDE, 0x9B,
                                 0xED, 0xA7, 0xC9, 0x49, 0xB2, 0x51, 0xE1,
                                 0x6A, 0x69, 0xDD, 0xCE, 0xAB, 0x1A};
  assert(std::memcmp(digest, kWant, 20U) == 0);
}

void test_ccmp_encrypt_decrypt_and_aad() {
  constexpr uint8_t kTk[16] = {0xC9, 0x7C, 0x1F, 0x67, 0xCE, 0x37, 0x11, 0x85,
                               0x51, 0x4A, 0x8A, 0x19, 0xF2, 0xBD, 0xD5, 0x2F};
  const uint8_t a1[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
  const uint8_t a2[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
  const uint8_t a3[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x03};

  uint8_t hdr[24]{};
  assert(build_data_header(hdr, sizeof(hdr), true, false, a1, a2, a3, 42U) ==
         24U);
  const uint8_t pt[37] = "Hello IEEE 802.11i AES-128-CCMP test";

  uint8_t mpdu[128]{};
  const uint64_t pn_in = 0x000012345678ULL;
  const size_t mpdu_len = crypto::ccmp_encrypt(kTk, 1U, pn_in, hdr, 24U, pt,
                                               sizeof(pt), mpdu, sizeof(mpdu));
  assert(mpdu_len == 24U + 8U + sizeof(pt) + 8U);
  assert((mpdu[1] & 0x40U) != 0U);  // Protected bit set

  uint8_t dec[128]{};
  size_t dec_len = 0U;
  uint64_t pn_out = 0ULL;
  uint8_t key_id = 0U;
  assert(crypto::ccmp_decrypt(kTk, mpdu, mpdu_len, dec, sizeof(dec), dec_len,
                              pn_out, key_id));
  assert(dec_len == sizeof(pt));
  assert(pn_out == pn_in);
  assert(key_id == 1U);
  assert(std::memcmp(dec, pt, sizeof(pt)) == 0);

  // Mutable header bits (Retry, PwrMgmt, MoreData, Sequence Number) are masked
  // out of CCMP AAD per IEEE 802.11 §12.5.3.3.3 and must still verify.
  uint8_t retrans[128]{};
  std::memcpy(retrans, mpdu, mpdu_len);
  retrans[1] |= 0x38U;   // set Retry | PwrMgmt | MoreData
  retrans[23] ^= 0x55U;  // mutate upper sequence number bits
  assert(crypto::ccmp_decrypt(kTk, retrans, mpdu_len, dec, sizeof(dec), dec_len,
                              pn_out, key_id));
  assert(std::memcmp(dec, pt, sizeof(pt)) == 0);

  // Tampering with A2, ciphertext, or MIC MUST fail and zero output buffer.
  uint8_t bad[128]{};
  std::memcpy(bad, mpdu, mpdu_len);
  bad[12] ^= 0x01U;  // flip bit in A2
  assert(!crypto::ccmp_decrypt(kTk, bad, mpdu_len, dec, sizeof(dec), dec_len,
                               pn_out, key_id));

  std::memcpy(bad, mpdu, mpdu_len);
  bad[34] ^= 0x80U;  // flip bit in ciphertext
  assert(!crypto::ccmp_decrypt(kTk, bad, mpdu_len, dec, sizeof(dec), dec_len,
                               pn_out, key_id));

  std::memcpy(bad, mpdu, mpdu_len);
  bad[mpdu_len - 1U] ^= 0x01U;  // flip bit in MIC
  assert(!crypto::ccmp_decrypt(kTk, bad, mpdu_len, dec, sizeof(dec), dec_len,
                               pn_out, key_id));

  // QoS Data frame (26-byte MAC header) round-trip.
  uint8_t qos_hdr[26]{};
  std::memcpy(qos_hdr, hdr, 24U);
  qos_hdr[0] = 0x88U;   // QoS Data
  qos_hdr[24] = 0x05U;  // TID 5
  qos_hdr[25] = 0x00U;
  const size_t qlen = crypto::ccmp_encrypt(kTk, 0U, 99ULL, qos_hdr, 26U, pt,
                                           sizeof(pt), mpdu, sizeof(mpdu));
  assert(qlen == 26U + 8U + sizeof(pt) + 8U);
  assert(crypto::ccmp_decrypt(kTk, mpdu, qlen, dec, sizeof(dec), dec_len,
                              pn_out, key_id));
  assert(dec_len == sizeof(pt) && pn_out == 99ULL && key_id == 0U);
  assert(std::memcmp(dec, pt, sizeof(pt)) == 0);
}

// IEEE 802.11-2020 Annex J.6.4 CCMP test vector, then every payload length up
// to 10 blocks, at every alignment, in place and not. The ciphertexts are
// folded into one digest, to compare with the same calculation by Python's
// `cryptography`.
void test_ccmp_vector_and_all_lengths() {
  constexpr uint8_t kTk[16] = {0xC9, 0x7C, 0x1F, 0x67, 0xCE, 0x37, 0x11, 0x85,
                               0x51, 0x4A, 0x8A, 0x19, 0xF2, 0xBD, 0xD5, 0x2F};
  constexpr uint8_t kHdr[24] = {0x08, 0x48, 0xC3, 0x2C, 0x0F, 0xD2, 0xE1, 0x28,
                                0xA5, 0x7C, 0x50, 0x30, 0xF1, 0x84, 0x44, 0x08,
                                0xAB, 0xAE, 0xA5, 0xB8, 0xFC, 0xBA, 0x80, 0x33};
  constexpr uint64_t kPn = 0xB5039776E70CULL;
  constexpr uint8_t kPt[20] = {0xF8, 0xBA, 0x1A, 0x55, 0xD0, 0x2F, 0x85,
                               0xAE, 0x96, 0x7B, 0xB6, 0x2F, 0xB6, 0xCD,
                               0xA8, 0xEB, 0x7E, 0x78, 0xA0, 0x50};
  constexpr uint8_t kWantCt[28] = {0xF3, 0xD0, 0xA2, 0xFE, 0x9A, 0x3D, 0xBF,
                                   0x23, 0x42, 0xA6, 0x43, 0xE4, 0x32, 0x46,
                                   0xE8, 0x0C, 0x3C, 0x04, 0xD0, 0x19, 0x78,
                                   0x45, 0xCE, 0x0B, 0x16, 0xF9, 0x76, 0x23};
  constexpr size_t kHead = 24U + 8U;

  uint8_t mpdu[256];
  size_t len = crypto::ccmp_encrypt(kTk, 0U, kPn, kHdr, 24U, kPt, sizeof(kPt),
                                    mpdu, sizeof(mpdu));
  assert(len == kHead + sizeof(kWantCt));
  assert(std::memcmp(mpdu + kHead, kWantCt, sizeof(kWantCt)) == 0);

  uint8_t plain[161];
  for (size_t i = 0U; i < sizeof(plain); i++) {
    plain[i] = static_cast<uint8_t>(i * 7U + 3U);
  }
  constexpr uint8_t kWant[20] = {0x49, 0x6F, 0x71, 0xE6, 0x90, 0xC3, 0xB4,
                                 0x63, 0x74, 0x87, 0xE9, 0x3A, 0x28, 0xB4,
                                 0x23, 0xF7, 0x12, 0xDE, 0x60, 0xDC};
  for (size_t shift = 0U; shift < 4U; shift++) {
    crypto::Sha1Ctx all{};
    crypto::sha1_init(all);
    for (size_t n = 0U; n < sizeof(plain); n++) {
      alignas(4) uint8_t src_buf[168];
      alignas(4) uint8_t mpdu_buf[232];
      uint8_t* const src = src_buf + shift;
      uint8_t* const out = mpdu_buf + (shift ^ (n & 1U));
      std::memcpy(src, plain, n);
      len = crypto::ccmp_encrypt(kTk, 0U, kPn, kHdr, 24U, src, n, out, 228U);
      assert(len == kHead + n + 8U);
      crypto::sha1_update(all, out + kHead, n + 8U);

      uint8_t copy[232];
      std::memcpy(copy + shift, kHdr, 24U);
      std::memcpy(copy + shift + kHead, plain, n);
      assert(crypto::ccmp_encrypt(kTk, 0U, kPn, copy + shift, 24U,
                                  copy + shift + kHead, n, copy + shift,
                                  228U) == len);
      assert(std::memcmp(copy + shift, out, len) == 0);

      size_t pt_len = 0U;
      uint64_t pn = 0ULL;
      uint8_t key_id = 9U;
      std::memset(src, 0xEE, n);
      assert(crypto::ccmp_decrypt(kTk, out, len, src, n, pt_len, pn, key_id));
      assert(pt_len == n && pn == kPn && key_id == 0U);
      assert(std::memcmp(src, plain, n) == 0);

      // In place, and with one bit wrong in turn everywhere.
      out[kHead + (n * 5U) % (n + 8U)] ^= 0x10U;
      assert(!crypto::ccmp_decrypt(kTk, out, len, out + kHead, n, pt_len, pn,
                                   key_id));
      for (size_t i = 0U; i < n; i++) assert(out[kHead + i] == 0U);
      assert(crypto::ccmp_decrypt(kTk, copy + shift, len, copy + shift + kHead,
                                  n, pt_len, pn, key_id));
      assert(std::memcmp(copy + shift + kHead, plain, n) == 0);
    }
    uint8_t digest[20];
    crypto::sha1_final(all, digest);
    assert(std::memcmp(digest, kWant, 20U) == 0);
  }
}

void test_ethernet_llc_and_vendor_action() {
  const uint8_t bssid[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
  const uint8_t dst[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
  const uint8_t src[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
  uint8_t eth_in[14 + 6]{};
  std::memcpy(eth_in, dst, 6U);
  std::memcpy(eth_in + 6U, src, 6U);
  eth_in[12] = 0x08U;
  eth_in[13] = 0x00U;
  std::memcpy(eth_in + 14U, "mucore", 6U);

  uint8_t hdr[24]{};
  uint8_t llc[64]{};
  size_t llc_len = 0U;
  assert(eth_to_80211_parts(eth_in, sizeof(eth_in), bssid, 7U, hdr, llc,
                            sizeof(llc), llc_len));
  assert(llc_len == 8U + 6U);

  // Convert FromDS view back to Ethernet II.
  uint8_t from_ds_hdr[24]{};
  assert(build_data_header(from_ds_hdr, sizeof(from_ds_hdr), false, true, dst,
                           bssid, src, 7U) == 24U);
  MacHeader parsed{};
  assert(parse_mac_header(from_ds_hdr, sizeof(from_ds_hdr), parsed));
  uint8_t eth_out[64]{};
  const size_t eth_out_len =
      llc_to_eth(parsed, llc, llc_len, eth_out, sizeof(eth_out));
  assert(eth_out_len == sizeof(eth_in));
  assert(std::memcmp(eth_out, eth_in, sizeof(eth_in)) == 0);

  // Vendor Action (ESP-NOW OUI 18:FE:34) round-trip.
  const uint8_t oui[3] = {0x18, 0xFE, 0x34};
  const uint8_t body[5] = {1, 2, 3, 4, 5};
  uint8_t act[64]{};
  const size_t act_len =
      build_vendor_action(act, sizeof(act), dst, src, bssid, 3U, oui, body, 5U);
  assert(act_len == 28U + 5U);
  uint8_t out_src[6]{};
  uint8_t out_oui[3]{};
  const uint8_t* out_body = nullptr;
  size_t out_body_len = 0U;
  assert(parse_vendor_action(act, act_len, out_src, out_oui, out_body,
                             out_body_len));
  assert(std::memcmp(out_src, src, 6U) == 0);
  assert(std::memcmp(out_oui, oui, 3U) == 0);
  assert(out_body_len == 5U && std::memcmp(out_body, body, 5U) == 0);
}

void test_beacon_rsn_group_cipher_validation() {
  static constexpr uint8_t kBcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  static constexpr uint8_t kBssid[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
  auto build_beacon = [&](uint8_t group_cipher, uint8_t* buf, size_t cap) {
    std::memset(buf, 0, cap);
    buf[0] = static_cast<uint8_t>(kMgmtBeacon << 4);
    std::memcpy(buf + 4U, kBcast, 6U);
    std::memcpy(buf + 10U, kBssid, 6U);
    std::memcpy(buf + 16U, kBssid, 6U);
    buf[32] = 0x64U;
    buf[34] = 0x11U;
    size_t pos = 36U;
    buf[pos++] = 0U;  // SSID
    buf[pos++] = 4U;
    std::memcpy(buf + pos, "Test", 4U);
    pos += 4U;
    buf[pos++] = 3U;  // DS Param
    buf[pos++] = 1U;
    buf[pos++] = 6U;
    pos += build_wpa2_rsn_ie(buf + pos, cap - pos, group_cipher);
    return pos;
  };

  uint8_t buf[128]{};
  BeaconInfo info{};

  // CCMP-128 group cipher (4) with CCMP pairwise + PSK is supported.
  const size_t ccmp_len = build_beacon(4U, buf, sizeof(buf));
  assert(parse_beacon_or_probe_resp(buf, ccmp_len, -45, info));
  assert(info.rsn_group_cipher == 4U);
  assert(info.has_wpa2_ccmp_psk);

  // TKIP group cipher (2) with CCMP pairwise + PSK must NOT be marked
  // supported because the STA receive path only decrypts CCMP-128.
  const size_t tkip_len = build_beacon(2U, buf, sizeof(buf));
  assert(parse_beacon_or_probe_resp(buf, tkip_len, -45, info));
  assert(info.rsn_group_cipher == 2U);
  assert(!info.has_wpa2_ccmp_psk);
}

}  // namespace

int main() {
  test_aes128_fips197();
  test_sha1_hmac_pbkdf2();
  test_sha1_hmac_all_lengths();
  test_prf384_and_aes_kw();
  test_aes_kw_all_lengths();
  test_ccmp_encrypt_decrypt_and_aad();
  test_ccmp_vector_and_all_lengths();
  test_ethernet_llc_and_vendor_action();
  test_beacon_rsn_group_cipher_validation();
  std::printf("test_wifi_crypto_and_frames: OK\n");
  return 0;
}

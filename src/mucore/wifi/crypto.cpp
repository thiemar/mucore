// Portable zero-heap IEEE 802.11i WPA2-PSK / AES-128-CCMP cryptography.
#include "mucore/wifi/crypto.hpp"

#include <cstring>
#include <initializer_list>

#if defined(MUCORE_ESP32C3)
#include "mucore/chip/esp32c3/aes.hpp"
#endif

namespace mucore::wifi::crypto {

namespace {

inline uint32_t rotl32(uint32_t x, uint32_t n) {
  return (x << n) | (x >> (32U - n));
}

inline uint32_t load_be32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) |
         (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline void store_be32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v >> 24);
  p[1] = static_cast<uint8_t>(v >> 16);
  p[2] = static_cast<uint8_t>(v >> 8);
  p[3] = static_cast<uint8_t>(v & 0xFFU);
}

inline uint64_t load_be64(const uint8_t* p) {
  return (static_cast<uint64_t>(load_be32(p)) << 32) | load_be32(p + 4U);
}

inline void store_be64(uint8_t* p, uint64_t v) {
  store_be32(p, static_cast<uint32_t>(v >> 32));
  store_be32(p + 4U, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
}

// FIPS-197 AES S-box and inverse S-box.
constexpr uint8_t kSbox[256] = {
    0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b,
    0xfe, 0xd7, 0xab, 0x76, 0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0,
    0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0, 0xb7, 0xfd, 0x93, 0x26,
    0x36, 0x3f, 0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
    0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07, 0x12, 0x80, 0xe2,
    0xeb, 0x27, 0xb2, 0x75, 0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0,
    0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84, 0x53, 0xd1, 0x00, 0xed,
    0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
    0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f,
    0x50, 0x3c, 0x9f, 0xa8, 0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5,
    0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2, 0xcd, 0x0c, 0x13, 0xec,
    0x5f, 0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
    0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88, 0x46, 0xee, 0xb8, 0x14,
    0xde, 0x5e, 0x0b, 0xdb, 0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c,
    0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79, 0xe7, 0xc8, 0x37, 0x6d,
    0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
    0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f,
    0x4b, 0xbd, 0x8b, 0x8a, 0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e,
    0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e, 0xe1, 0xf8, 0x98, 0x11,
    0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
    0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68, 0x41, 0x99, 0x2d, 0x0f,
    0xb0, 0x54, 0xbb, 0x16};

constexpr uint8_t kInvSbox[256] = {
    0x52, 0x09, 0x6a, 0xd5, 0x30, 0x36, 0xa5, 0x38, 0xbf, 0x40, 0xa3, 0x9e,
    0x81, 0xf3, 0xd7, 0xfb, 0x7c, 0xe3, 0x39, 0x82, 0x9b, 0x2f, 0xff, 0x87,
    0x34, 0x8e, 0x43, 0x44, 0xc4, 0xde, 0xe9, 0xcb, 0x54, 0x7b, 0x94, 0x32,
    0xa6, 0xc2, 0x23, 0x3d, 0xee, 0x4c, 0x95, 0x0b, 0x42, 0xfa, 0xc3, 0x4e,
    0x08, 0x2e, 0xa1, 0x66, 0x28, 0xd9, 0x24, 0xb2, 0x76, 0x5b, 0xa2, 0x49,
    0x6d, 0x8b, 0xd1, 0x25, 0x72, 0xf8, 0xf6, 0x64, 0x86, 0x68, 0x98, 0x16,
    0xd4, 0xa4, 0x5c, 0xcc, 0x5d, 0x65, 0xb6, 0x92, 0x6c, 0x70, 0x48, 0x50,
    0xfd, 0xed, 0xb9, 0xda, 0x5e, 0x15, 0x46, 0x57, 0xa7, 0x8d, 0x9d, 0x84,
    0x90, 0xd8, 0xab, 0x00, 0x8c, 0xbc, 0xd3, 0x0a, 0xf7, 0xe4, 0x58, 0x05,
    0xb8, 0xb3, 0x45, 0x06, 0xd0, 0x2c, 0x1e, 0x8f, 0xca, 0x3f, 0x0f, 0x02,
    0xc1, 0xaf, 0xbd, 0x03, 0x01, 0x13, 0x8a, 0x6b, 0x3a, 0x91, 0x11, 0x41,
    0x4f, 0x67, 0xdc, 0xea, 0x97, 0xf2, 0xcf, 0xce, 0xf0, 0xb4, 0xe6, 0x73,
    0x96, 0xac, 0x74, 0x22, 0xe7, 0xad, 0x35, 0x85, 0xe2, 0xf9, 0x37, 0xe8,
    0x1c, 0x75, 0xdf, 0x6e, 0x47, 0xf1, 0x1a, 0x71, 0x1d, 0x29, 0xc5, 0x89,
    0x6f, 0xb7, 0x62, 0x0e, 0xaa, 0x18, 0xbe, 0x1b, 0xfc, 0x56, 0x3e, 0x4b,
    0xc6, 0xd2, 0x79, 0x20, 0x9a, 0xdb, 0xc0, 0xfe, 0x78, 0xcd, 0x5a, 0xf4,
    0x1f, 0xdd, 0xa8, 0x33, 0x88, 0x07, 0xc7, 0x31, 0xb1, 0x12, 0x10, 0x59,
    0x27, 0x80, 0xec, 0x5f, 0x60, 0x51, 0x7f, 0xa9, 0x19, 0xb5, 0x4a, 0x0d,
    0x2d, 0xe5, 0x7a, 0x9f, 0x93, 0xc9, 0x9c, 0xef, 0xa0, 0xe0, 0x3b, 0x4d,
    0xae, 0x2a, 0xf5, 0xb0, 0xc8, 0xeb, 0xbb, 0x3c, 0x83, 0x53, 0x99, 0x61,
    0x17, 0x2b, 0x04, 0x7e, 0xba, 0x77, 0xd6, 0x26, 0xe1, 0x69, 0x14, 0x63,
    0x55, 0x21, 0x0c, 0x7d};

constexpr uint8_t kRcon[10] = {0x01, 0x02, 0x04, 0x08, 0x10,
                               0x20, 0x40, 0x80, 0x1b, 0x36};

inline uint8_t gf_xtime(uint8_t x) {
  return static_cast<uint8_t>((x << 1) ^ (((x & 0x80U) != 0U) ? 0x1BU : 0x00U));
}

inline uint8_t gf_mul(uint8_t a, uint8_t b) {
  uint8_t res = 0U;
  for (int i = 0; i < 8; i++) {
    if ((b & 1U) != 0U) res ^= a;
    a = gf_xtime(a);
    b >>= 1;
  }
  return res;
}

void aes128_expand_key(const uint8_t key[16], uint8_t rk[176]) {
  std::memcpy(rk, key, 16U);
  for (size_t i = 16U; i < 176U; i += 4U) {
    uint8_t t[4] = {rk[i - 4U], rk[i - 3U], rk[i - 2U], rk[i - 1U]};
    if ((i & 15U) == 0U) {
      const uint8_t tmp = t[0];
      t[0] = static_cast<uint8_t>(kSbox[t[1]] ^ kRcon[i / 16U - 1U]);
      t[1] = kSbox[t[2]];
      t[2] = kSbox[t[3]];
      t[3] = kSbox[tmp];
    }
    for (size_t j = 0; j < 4U; j++) {
      rk[i + j] = static_cast<uint8_t>(rk[i - 16U + j] ^ t[j]);
    }
  }
}

void aes128_encrypt_state(const uint8_t rk[176], uint8_t s[16]) {
  for (int i = 0; i < 16; i++) s[i] ^= rk[i];

  for (int round = 1; round <= 10; round++) {
    for (int i = 0; i < 16; i++) s[i] = kSbox[s[i]];

    // ShiftRows (column-major state).
    uint8_t t = s[1];
    s[1] = s[5];
    s[5] = s[9];
    s[9] = s[13];
    s[13] = t;
    t = s[2];
    s[2] = s[10];
    s[10] = t;
    t = s[6];
    s[6] = s[14];
    s[14] = t;
    t = s[15];
    s[15] = s[11];
    s[11] = s[7];
    s[7] = s[3];
    s[3] = t;

    if (round < 10) {
      for (int c = 0; c < 4; c++) {
        const int i = c * 4;
        const uint8_t a0 = s[i];
        const uint8_t a1 = s[i + 1];
        const uint8_t a2 = s[i + 2];
        const uint8_t a3 = s[i + 3];
        const uint8_t x = static_cast<uint8_t>(a0 ^ a1 ^ a2 ^ a3);
        s[i] = static_cast<uint8_t>(a0 ^ x ^ gf_xtime(a0 ^ a1));
        s[i + 1] = static_cast<uint8_t>(a1 ^ x ^ gf_xtime(a1 ^ a2));
        s[i + 2] = static_cast<uint8_t>(a2 ^ x ^ gf_xtime(a2 ^ a3));
        s[i + 3] = static_cast<uint8_t>(a3 ^ x ^ gf_xtime(a3 ^ a0));
      }
    }

    const uint8_t* rkp = rk + static_cast<size_t>(round) * 16U;
    for (int i = 0; i < 16; i++) s[i] ^= rkp[i];
  }
}

void aes128_decrypt_state(const uint8_t rk[176], uint8_t s[16]) {
  for (int i = 0; i < 16; i++) s[i] ^= rk[160 + i];

  for (int round = 9; round >= 0; round--) {
    // InvShiftRows.
    uint8_t t = s[13];
    s[13] = s[9];
    s[9] = s[5];
    s[5] = s[1];
    s[1] = t;
    t = s[2];
    s[2] = s[10];
    s[10] = t;
    t = s[6];
    s[6] = s[14];
    s[14] = t;
    t = s[3];
    s[3] = s[7];
    s[7] = s[11];
    s[11] = s[15];
    s[15] = t;

    for (int i = 0; i < 16; i++) s[i] = kInvSbox[s[i]];

    const uint8_t* rkp = rk + static_cast<size_t>(round) * 16U;
    for (int i = 0; i < 16; i++) s[i] ^= rkp[i];

    if (round > 0) {
      for (int c = 0; c < 4; c++) {
        const int i = c * 4;
        const uint8_t a0 = s[i];
        const uint8_t a1 = s[i + 1];
        const uint8_t a2 = s[i + 2];
        const uint8_t a3 = s[i + 3];
        s[i] = static_cast<uint8_t>(gf_mul(a0, 14) ^ gf_mul(a1, 11) ^
                                    gf_mul(a2, 13) ^ gf_mul(a3, 9));
        s[i + 1] = static_cast<uint8_t>(gf_mul(a0, 9) ^ gf_mul(a1, 14) ^
                                        gf_mul(a2, 11) ^ gf_mul(a3, 13));
        s[i + 2] = static_cast<uint8_t>(gf_mul(a0, 13) ^ gf_mul(a1, 9) ^
                                        gf_mul(a2, 14) ^ gf_mul(a3, 11));
        s[i + 3] = static_cast<uint8_t>(gf_mul(a0, 11) ^ gf_mul(a1, 13) ^
                                        gf_mul(a2, 9) ^ gf_mul(a3, 14));
      }
    }
  }
}

constexpr uint32_t kSha1Init[5] = {0x67452301U, 0xEFCDAB89U, 0x98BADCFEU,
                                   0x10325476U, 0xC3D2E1F0U};

// Hash one block, given as 16 big-endian words. The message schedule overwrites
// them: each new word depends only on the 16 before it.
void sha1_compress(uint32_t state[5], uint32_t w[16]) {
  uint32_t a = state[0];
  uint32_t b = state[1];
  uint32_t c = state[2];
  uint32_t d = state[3];
  uint32_t e = state[4];

  const auto schedule = [w](uint32_t i) {
    const uint32_t next = rotl32(
        w[(i + 13U) & 15U] ^ w[(i + 8U) & 15U] ^ w[(i + 2U) & 15U] ^ w[i & 15U],
        1U);
    w[i & 15U] = next;
    return next;
  };
  const auto round = [&](uint32_t f, uint32_t k, uint32_t word) {
    const uint32_t next = rotl32(a, 5U) + f + e + k + word;
    e = d;
    d = c;
    c = rotl32(b, 30U);
    b = a;
    a = next;
  };

  uint32_t i = 0U;
  for (; i < 16U; i++) round(d ^ (b & (c ^ d)), 0x5A827999U, w[i]);
  for (; i < 20U; i++) round(d ^ (b & (c ^ d)), 0x5A827999U, schedule(i));
  for (; i < 40U; i++) round(b ^ c ^ d, 0x6ED9EBA1U, schedule(i));
  for (; i < 60U; i++) {
    round((b & c) | (d & (b | c)), 0x8F1BBCDCU, schedule(i));
  }
  for (; i < 80U; i++) round(b ^ c ^ d, 0xCA62C1D6U, schedule(i));

  state[0] += a;
  state[1] += b;
  state[2] += c;
  state[3] += d;
  state[4] += e;
}

void sha1_compress_bytes(uint32_t state[5], const uint8_t block[64]) {
  uint32_t w[16];
  for (size_t i = 0U; i < 16U; i++) w[i] = load_be32(block + i * 4U);
  sha1_compress(state, w);
}

// Hash the padding, which leaves the digest in ctx.state.
void sha1_pad(Sha1Ctx& ctx) {
  ctx.buf[ctx.buf_len++] = 0x80U;
  if (ctx.buf_len > 56U) {
    std::memset(ctx.buf + ctx.buf_len, 0, 64U - ctx.buf_len);
    sha1_compress_bytes(ctx.state, ctx.buf);
    ctx.buf_len = 0U;
  }
  std::memset(ctx.buf + ctx.buf_len, 0, 56U - ctx.buf_len);
  store_be64(ctx.buf + 56U, ctx.bit_count);
  sha1_compress_bytes(ctx.state, ctx.buf);
}

// An HMAC-SHA1 key in the form that hashing needs: the SHA-1 state after the
// block of key ^ ipad, and after the block of key ^ opad.
struct HmacKey {
  uint32_t inner[5];
  uint32_t outer[5];
};

void hmac_set_key(HmacKey& hk, const uint8_t* key, size_t key_len) {
  uint8_t kblock[64]{};
  if (key_len > 64U) {
    sha1(key, key_len, kblock);
  } else if (key_len > 0U) {
    std::memcpy(kblock, key, key_len);
  }
  uint32_t w[16];
  for (size_t i = 0U; i < 16U; i++) {
    w[i] = load_be32(kblock + i * 4U) ^ 0x36363636U;
  }
  std::memcpy(hk.inner, kSha1Init, sizeof(hk.inner));
  sha1_compress(hk.inner, w);
  for (size_t i = 0U; i < 16U; i++) {
    w[i] = load_be32(kblock + i * 4U) ^ 0x5C5C5C5CU;
  }
  std::memcpy(hk.outer, kSha1Init, sizeof(hk.outer));
  sha1_compress(hk.outer, w);
}

// digest = SHA-1(one block with state `mid` || digest), in words. Both halves
// of an HMAC over a 20-byte message have this form, so each takes one block.
void sha1_rehash(const uint32_t mid[5], uint32_t digest[5]) {
  uint32_t w[16]{};
  for (size_t i = 0U; i < 5U; i++) {
    w[i] = digest[i];
    digest[i] = mid[i];
  }
  w[5] = 0x80000000U;
  w[15] = (64U + 20U) * 8U;
  sha1_compress(digest, w);
}

void hmac(const HmacKey& hk, const uint8_t* data, size_t len,
          uint32_t digest[5]) {
  Sha1Ctx ctx;
  std::memcpy(ctx.state, hk.inner, sizeof(ctx.state));
  ctx.bit_count = 512U;
  ctx.buf_len = 0U;
  if (len > 0U) sha1_update(ctx, data, len);
  sha1_pad(ctx);
  std::memcpy(digest, ctx.state, sizeof(ctx.state));
  sha1_rehash(hk.outer, digest);
}

void store_digest(uint8_t out[20], const uint32_t digest[5]) {
  for (size_t i = 0U; i < 5U; i++) store_be32(out + i * 4U, digest[i]);
}

// Compute 802.11 MAC header length (24, 26, 30, or 32 bytes) from FC bytes.
size_t ieee80211_hdr_len(const uint8_t* hdr, size_t max_len) {
  if (max_len < 24U) return 0U;
  const uint8_t fc0 = hdr[0];
  const uint8_t fc1 = hdr[1];
  const uint8_t type = (fc0 >> 2) & 0x03U;
  size_t len = 24U;
  if (type == 2U) {                         // Data frame
    if ((fc1 & 0x03U) == 0x03U) len += 6U;  // ToDS && FromDS -> Addr4
    if ((fc0 & 0x80U) != 0U) len += 2U;     // QoS Data -> QoS Control
  }
  return len <= max_len ? len : 0U;
}

// Build IEEE 802.11-2020 §12.5.3.3.3 CCMP AAD (22..30 bytes) and 13-byte nonce.
size_t build_ccmp_aad_and_nonce(const uint8_t* hdr, size_t hdr_len, uint64_t pn,
                                uint8_t aad[30], uint8_t nonce[13]) {
  const uint8_t fc0 = hdr[0];
  const uint8_t fc1 = hdr[1];
  const bool is_data = ((fc0 & 0x0CU) == 0x08U);
  const bool is_mgmt = ((fc0 & 0x0CU) == 0x00U);
  const bool is_qos = is_data && ((fc0 & 0x80U) != 0U);
  const bool has_a4 = is_data && ((fc1 & 0x03U) == 0x03U);

  size_t pos = 0U;
  // Masked Frame Control (2 B).
  aad[pos++] = is_data ? static_cast<uint8_t>(fc0 & 0x8FU) : fc0;
  aad[pos++] = static_cast<uint8_t>((fc1 & (is_qos ? 0x47U : 0xC7U)) | 0x40U);
  // A1, A2, A3 (18 B).
  std::memcpy(aad + pos, hdr + 4U, 18U);
  pos += 18U;
  // Masked Sequence Control (2 B): keep fragment bits [3:0], zero seq [15:4].
  aad[pos++] = static_cast<uint8_t>(hdr[22] & 0x0FU);
  aad[pos++] = 0x00U;

  size_t off = 24U;
  if (has_a4 && off + 6U <= hdr_len) {
    std::memcpy(aad + pos, hdr + off, 6U);
    pos += 6U;
    off += 6U;
  }
  uint8_t tid = 0U;
  if (is_qos && off + 2U <= hdr_len) {
    tid = static_cast<uint8_t>(hdr[off] & 0x0FU);
    aad[pos++] = tid;
    aad[pos++] = 0x00U;
  }

  // Nonce (13 B): Priority(1) || A2(6) || PN5..PN0(6).
  nonce[0] = static_cast<uint8_t>(tid | (is_mgmt ? 0x10U : 0x00U));
  std::memcpy(nonce + 1U, hdr + 10U, 6U);
  nonce[7] = static_cast<uint8_t>((pn >> 40) & 0xFFU);
  nonce[8] = static_cast<uint8_t>((pn >> 32) & 0xFFU);
  nonce[9] = static_cast<uint8_t>((pn >> 24) & 0xFFU);
  nonce[10] = static_cast<uint8_t>((pn >> 16) & 0xFFU);
  nonce[11] = static_cast<uint8_t>((pn >> 8) & 0xFFU);
  nonce[12] = static_cast<uint8_t>(pn & 0xFFU);
  return pos;
}

// RFC 3394 initial value, which unwrapping must bring back.
constexpr uint32_t kKeyWrapIv = 0xA6A6A6A6U;

#if defined(MUCORE_ESP32C3)
using Aes = esp32c3::aes::Engine;
using AesDirection = esp32c3::aes::Direction;
#else
enum class AesDirection : uint8_t { encrypt, decrypt };

// Software stand-in for esp32c3::aes::Engine, which describes the interface.
class Aes {
 public:
  explicit Aes(const uint8_t key[16], AesDirection dir = AesDirection::encrypt)
      : dir_(dir) {
    aes128_expand_key(key, rk_);
  }

  template <typename F>
  void batch(F&& f) {
    f();
  }

  void block(const uint32_t in[4], uint32_t out[4]) const {
    uint8_t s[16];
    std::memcpy(s, in, sizeof(s));
    if (dir_ == AesDirection::encrypt) {
      aes128_encrypt_state(rk_, s);
    } else {
      aes128_decrypt_state(rk_, s);
    }
    std::memcpy(out, s, sizeof(s));
  }

 private:
  uint8_t rk_[176];
  const AesDirection dir_;
};
#endif

// Aes::block() out of line, for where size matters more than speed.
[[gnu::noinline]] void aes_block(const Aes& aes, const uint32_t in[4],
                                 uint32_t out[4]) {
  aes.block(in, out);
}

inline bool is_word_aligned(const void* p) {
  return (reinterpret_cast<uintptr_t>(p) & 3U) == 0U;
}

inline void xor_block(uint32_t x[4], const uint32_t y[4]) {
  x[0] ^= y[0];
  x[1] ^= y[1];
  x[2] ^= y[2];
  x[3] ^= y[3];
}

// CCM with an 8-byte tag and a 2-byte length field, as CCMP uses it. Blocks are
// held as 4 words in memory order.
struct CcmState {
  uint32_t mac[4];
  uint32_t ctr[4];
  uint32_t ctr_end;  // the last word of ctr, with a counter of 0
  uint32_t count;    // the counter
};

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "ccm_next_ctr() places the counter for a little-endian CPU");

// The counter is the last 2 bytes of its block, high byte first.
inline void ccm_next_ctr(CcmState& s) {
  s.count++;
  s.ctr[3] = s.ctr_end | ((s.count & 0xFF00U) << 8) | (s.count << 24);
}

// Encrypt or decrypt whole blocks and add the plaintext to the CBC-MAC. Runs
// inside a batch. `in` and `out` may be the same.
void ccm_blocks(const Aes& aes, CcmState& state, bool encrypt,
                const uint8_t* in, uint8_t* out, size_t blocks) {
  CcmState s = state;  // a local copy can live in registers
  const bool aligned = is_word_aligned(in) && is_word_aligned(out);
  for (; blocks > 0U; blocks--) {
    uint32_t text[4];
    if (aligned) {
      std::memcpy(text, __builtin_assume_aligned(in, 4), 16U);
    } else {
      std::memcpy(text, in, 16U);
    }
    if (encrypt) xor_block(s.mac, text);
    uint32_t stream[4];
    ccm_next_ctr(s);
    aes.block(s.ctr, stream);
    xor_block(text, stream);
    if (!encrypt) xor_block(s.mac, text);
    aes.block(s.mac, s.mac);
    if (aligned) {
      std::memcpy(__builtin_assume_aligned(out, 4), text, 16U);
    } else {
      std::memcpy(out, text, 16U);
    }
    in += 16U;
    out += 16U;
  }
  state = s;
}

// Encrypt or decrypt `len` bytes, and compute the encrypted tag over nonce, AAD
// and plaintext. `in` and `out` may be the same.
void ccm_crypt(const uint8_t tk[16], bool encrypt, const uint8_t nonce[13],
               const uint8_t* aad, size_t aad_len, const uint8_t* in,
               size_t len, uint8_t* out, uint8_t mic[8]) {
  CcmState s;
  uint8_t block[16];
  // First CBC-MAC block. Flags 0x59: AAD present, 8-byte tag, 2-byte length.
  block[0] = 0x59U;
  std::memcpy(block + 1U, nonce, 13U);
  block[14] = static_cast<uint8_t>((len >> 8) & 0xFFU);
  block[15] = static_cast<uint8_t>(len & 0xFFU);
  std::memcpy(s.mac, block, sizeof(s.mac));
  // Counter block 0, whose keystream encrypts the tag. Flags 0x01: 2-byte
  // counter.
  block[0] = 0x01U;
  block[14] = 0U;
  block[15] = 0U;
  std::memcpy(s.ctr, block, sizeof(s.ctr));
  s.ctr_end = s.ctr[3];
  s.count = 0U;

  // AAD: 2-byte big-endian length, then the data, zero-padded.
  uint8_t aad_bytes[32]{};
  aad_bytes[1] = static_cast<uint8_t>(aad_len);  // at most 30
  std::memcpy(aad_bytes + 2U, aad, aad_len);
  uint32_t aad_words[8];
  std::memcpy(aad_words, aad_bytes, sizeof(aad_words));

  Aes aes(tk);
  uint32_t tag_stream[4];
  aes.batch([&]() {
    aes_block(aes, s.ctr, tag_stream);
    aes_block(aes, s.mac, s.mac);
    xor_block(s.mac, aad_words);
    aes_block(aes, s.mac, s.mac);
    if (aad_len + 2U > 16U) {
      xor_block(s.mac, aad_words + 4U);
      aes_block(aes, s.mac, s.mac);
    }
  });

  constexpr size_t kBatchBlocks = 4U;
  while (len >= 16U) {
    const size_t n = len / 16U < kBatchBlocks ? len / 16U : kBatchBlocks;
    aes.batch([&]() { ccm_blocks(aes, s, encrypt, in, out, n); });
    in += n * 16U;
    out += n * 16U;
    len -= n * 16U;
  }
  if (len > 0U) {
    aes.batch([&]() {
      // The tag covers the last block padded with zeros. To make the padding
      // decrypt to zeros, it has to be the keystream.
      uint32_t pad[4]{};
      if (!encrypt) {
        CcmState next = s;
        ccm_next_ctr(next);
        aes_block(aes, next.ctr, pad);
      }
      uint8_t* const last = reinterpret_cast<uint8_t*>(pad);
      std::memcpy(last, in, len);
      ccm_blocks(aes, s, encrypt, last, last, 1U);
      std::memcpy(out, last, len);
    });
  }

  xor_block(s.mac, tag_stream);
  std::memcpy(mic, s.mac, 8U);
}

}  // namespace

bool ct_equal(const uint8_t* a, const uint8_t* b, size_t n) {
  uint8_t diff = 0U;
  for (size_t i = 0U; i < n; i++) {
    diff |= static_cast<uint8_t>(a[i] ^ b[i]);
  }
  return diff == 0U;
}

void aes128_encrypt_block_sw(const uint8_t key[16], const uint8_t in[16],
                             uint8_t out[16]) {
  uint8_t rk[176];
  aes128_expand_key(key, rk);
  uint8_t s[16];
  std::memcpy(s, in, sizeof(s));
  aes128_encrypt_state(rk, s);
  std::memcpy(out, s, sizeof(s));
}

void aes128_decrypt_block_sw(const uint8_t key[16], const uint8_t in[16],
                             uint8_t out[16]) {
  uint8_t rk[176];
  aes128_expand_key(key, rk);
  uint8_t s[16];
  std::memcpy(s, in, sizeof(s));
  aes128_decrypt_state(rk, s);
  std::memcpy(out, s, sizeof(s));
}

void sha1_init(Sha1Ctx& ctx) {
  std::memcpy(ctx.state, kSha1Init, sizeof(ctx.state));
  ctx.bit_count = 0ULL;
  ctx.buf_len = 0U;
}

void sha1_update(Sha1Ctx& ctx, const uint8_t* data, size_t len) {
  ctx.bit_count += static_cast<uint64_t>(len) * 8ULL;
  size_t off = 0U;
  if (ctx.buf_len > 0U) {
    const size_t take = (64U - ctx.buf_len) < len ? (64U - ctx.buf_len) : len;
    std::memcpy(ctx.buf + ctx.buf_len, data, take);
    ctx.buf_len += take;
    off += take;
    if (ctx.buf_len == 64U) {
      sha1_compress_bytes(ctx.state, ctx.buf);
      ctx.buf_len = 0U;
    }
  }
  while (off + 64U <= len) {
    sha1_compress_bytes(ctx.state, data + off);
    off += 64U;
  }
  if (off < len) {
    ctx.buf_len = len - off;
    std::memcpy(ctx.buf, data + off, ctx.buf_len);
  }
}

void sha1_final(Sha1Ctx& ctx, uint8_t out[20]) {
  sha1_pad(ctx);
  store_digest(out, ctx.state);
}

void sha1(const uint8_t* data, size_t len, uint8_t out[20]) {
  Sha1Ctx ctx{};
  sha1_init(ctx);
  if (len > 0U) sha1_update(ctx, data, len);
  sha1_final(ctx, out);
}

void hmac_sha1(const uint8_t* key, size_t key_len, const uint8_t* data,
               size_t data_len, uint8_t out[20]) {
  HmacKey hk;
  hmac_set_key(hk, key, key_len);
  uint32_t digest[5];
  hmac(hk, data, data_len, digest);
  store_digest(out, digest);
}

void pbkdf2_sha1(const uint8_t* password, size_t pass_len, const uint8_t* salt,
                 size_t salt_len, uint32_t iterations, uint8_t* out,
                 size_t out_len) {
  uint8_t salt_block[68];  // max 32-byte SSID + 4-byte index (supports up to 64
                           // B salt)
  const size_t use_salt = salt_len > 64U ? 64U : salt_len;
  if (use_salt > 0U) std::memcpy(salt_block, salt, use_salt);

  // Every iteration uses the same key, so prepare it once.
  HmacKey hk;
  hmac_set_key(hk, password, pass_len);

  size_t produced = 0U;
  uint32_t block_idx = 1U;
  while (produced < out_len) {
    store_be32(salt_block + use_salt, block_idx);
    uint32_t u[5];
    uint32_t t[5];
    hmac(hk, salt_block, use_salt + 4U, u);
    std::memcpy(t, u, sizeof(t));
    for (uint32_t c = 1U; c < iterations; c++) {
      for (const uint32_t* const mid : {hk.inner, hk.outer}) {
        sha1_rehash(mid, u);
      }
      for (size_t i = 0U; i < 5U; i++) t[i] ^= u[i];
    }
    uint8_t block[20];
    store_digest(block, t);
    const size_t take = (out_len - produced) < 20U ? (out_len - produced) : 20U;
    std::memcpy(out + produced, block, take);
    produced += take;
    block_idx++;
  }
}

void derive_pmk(const char* passphrase, size_t pass_len, const uint8_t* ssid,
                size_t ssid_len, uint8_t pmk[32]) {
  pbkdf2_sha1(reinterpret_cast<const uint8_t*>(passphrase), pass_len, ssid,
              ssid_len, 4096U, pmk, 32U);
}

void derive_ptk_384(const uint8_t pmk[32], const uint8_t ap_mac[6],
                    const uint8_t sta_mac[6], const uint8_t anonce[32],
                    const uint8_t snonce[32], uint8_t ptk[48]) {
  // Label: "Pairwise key expansion" + 0x00 (23 B)
  // Data: min(AA, SPA) || max(AA, SPA) || min(ANonce, SNonce) || max(ANonce,
  // SNonce) (76 B) Counter byte: 0, 1, 2 (1 B) -> 100 bytes total.
  static constexpr char kLabel[] = "Pairwise key expansion";
  uint8_t msg[23 + 76 + 1]{};
  std::memcpy(msg, kLabel, 23U);  // includes NUL terminator

  const bool ap_first = (std::memcmp(ap_mac, sta_mac, 6U) < 0);
  std::memcpy(msg + 23U, ap_first ? ap_mac : sta_mac, 6U);
  std::memcpy(msg + 29U, ap_first ? sta_mac : ap_mac, 6U);

  const bool anonce_first = (std::memcmp(anonce, snonce, 32U) < 0);
  std::memcpy(msg + 35U, anonce_first ? anonce : snonce, 32U);
  std::memcpy(msg + 67U, anonce_first ? snonce : anonce, 32U);

  HmacKey hk;
  hmac_set_key(hk, pmk, 32U);
  size_t produced = 0U;
  for (uint8_t ctr = 0U; produced < 48U; ctr++) {
    msg[99] = ctr;
    uint32_t digest[5];
    hmac(hk, msg, sizeof(msg), digest);
    uint8_t block[20];
    store_digest(block, digest);
    const size_t take = (48U - produced) < 20U ? (48U - produced) : 20U;
    std::memcpy(ptk + produced, block, take);
    produced += take;
  }
}

bool aes_key_wrap(const uint8_t kek[16], const uint8_t* plain, size_t plain_len,
                  uint8_t* out, size_t out_cap, size_t& out_len) {
  if (plain == nullptr || out == nullptr || plain_len < 16U ||
      (plain_len & 7U) != 0U || plain_len > 256U || out_cap < plain_len + 8U) {
    return false;
  }
  const size_t n = plain_len / 8U;
  std::memmove(out + 8U, plain, plain_len);

  Aes aes(kek);
  uint32_t blk[4] = {kKeyWrapIv, kKeyWrapIv, 0U, 0U};
  uint8_t t = 0U;  // step number: at most 6 * 32
  for (size_t j = 0U; j < 6U; j++) {
    for (size_t i = 1U; i <= n; i++) {
      std::memcpy(blk + 2U, out + i * 8U, 8U);
      aes.batch([&]() { aes_block(aes, blk, blk); });
      reinterpret_cast<uint8_t*>(blk)[7] ^= ++t;
      std::memcpy(out + i * 8U, blk + 2U, 8U);
    }
  }
  std::memcpy(out, blk, 8U);
  out_len = plain_len + 8U;
  return true;
}

bool aes_key_unwrap(const uint8_t kek[16], const uint8_t* wrapped,
                    size_t wrapped_len, uint8_t* out, size_t out_cap,
                    size_t& out_len) {
  if (wrapped == nullptr || out == nullptr || wrapped_len < 24U ||
      (wrapped_len & 7U) != 0U || wrapped_len > 264U ||
      out_cap < wrapped_len - 8U) {
    return false;
  }

  const size_t n = (wrapped_len / 8U) - 1U;
  uint64_t a = load_be64(wrapped);
  uint8_t r[32 * 8]{};
  std::memcpy(r, wrapped + 8U, n * 8U);

  uint8_t blk_in[16];
  uint8_t blk_out[16];
  for (int j = 5; j >= 0; j--) {
    for (int i = static_cast<int>(n) - 1; i >= 0; i--) {
      const uint64_t t = static_cast<uint64_t>(n) * static_cast<uint64_t>(j) +
                         static_cast<uint64_t>(i) + 1ULL;
      store_be64(blk_in, a ^ t);
      std::memcpy(blk_in + 8U, r + static_cast<size_t>(i) * 8U, 8U);
      aes128_decrypt_block_sw(kek, blk_in, blk_out);
      a = load_be64(blk_out);
      std::memcpy(r + static_cast<size_t>(i) * 8U, blk_out + 8U, 8U);
    }
  }

  uint8_t got_iv[8];
  store_be64(got_iv, a);
  static constexpr uint8_t kDefaultIv[8] = {0xA6, 0xA6, 0xA6, 0xA6,
                                            0xA6, 0xA6, 0xA6, 0xA6};
  if (!ct_equal(got_iv, kDefaultIv, 8U)) {
    return false;
  }

  std::memcpy(out, r, n * 8U);
  out_len = n * 8U;
  return true;
}

size_t ccmp_encrypt(const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                    const uint8_t* hdr, size_t hdr_len, const uint8_t* pt,
                    size_t pt_len, uint8_t* out_mpdu, size_t out_cap) {
  if (hdr == nullptr || out_mpdu == nullptr || hdr_len < 24U ||
      hdr_len != ieee80211_hdr_len(hdr, hdr_len) ||
      out_cap < hdr_len + 8U + pt_len + 8U) {
    return 0U;
  }

  // Copy MAC header and set Protected Frame bit (FC byte 1, bit 6).
  if (hdr != out_mpdu) std::memcpy(out_mpdu, hdr, hdr_len);
  out_mpdu[1] |= 0x40U;

  // Build 8-byte CCMP header.
  uint8_t* ccmp = out_mpdu + hdr_len;
  ccmp[0] = static_cast<uint8_t>(pn & 0xFFU);
  ccmp[1] = static_cast<uint8_t>((pn >> 8) & 0xFFU);
  ccmp[2] = 0x00U;
  ccmp[3] = static_cast<uint8_t>(((key_id & 0x03U) << 6) | 0x20U);  // ExtIV=1
  ccmp[4] = static_cast<uint8_t>((pn >> 16) & 0xFFU);
  ccmp[5] = static_cast<uint8_t>((pn >> 24) & 0xFFU);
  ccmp[6] = static_cast<uint8_t>((pn >> 32) & 0xFFU);
  ccmp[7] = static_cast<uint8_t>((pn >> 40) & 0xFFU);

  uint8_t aad[30]{};
  uint8_t nonce[13]{};
  const size_t aad_len =
      build_ccmp_aad_and_nonce(out_mpdu, hdr_len, pn, aad, nonce);

  uint8_t* const ct = ccmp + 8U;
  ccm_crypt(tk, true, nonce, aad, aad_len, pt, pt_len, ct, ct + pt_len);
  return hdr_len + 8U + pt_len + 8U;
}

bool ccmp_peek_header(const uint8_t* mpdu, size_t mpdu_len, uint64_t& out_pn,
                      uint8_t& out_key_id) {
  const size_t hdr_len = ieee80211_hdr_len(mpdu, mpdu_len);
  if (hdr_len == 0U || (mpdu[1] & 0x40U) == 0U || mpdu_len < hdr_len + 16U) {
    return false;
  }
  const uint8_t* ccmp = mpdu + hdr_len;
  if ((ccmp[3] & 0x20U) == 0U) return false;  // ExtIV must be 1 for CCMP
  out_key_id = static_cast<uint8_t>((ccmp[3] >> 6) & 0x03U);
  out_pn = static_cast<uint64_t>(ccmp[0]) |
           (static_cast<uint64_t>(ccmp[1]) << 8) |
           (static_cast<uint64_t>(ccmp[4]) << 16) |
           (static_cast<uint64_t>(ccmp[5]) << 24) |
           (static_cast<uint64_t>(ccmp[6]) << 32) |
           (static_cast<uint64_t>(ccmp[7]) << 40);
  return true;
}

bool ccmp_decrypt(const uint8_t tk[16], const uint8_t* mpdu, size_t mpdu_len,
                  uint8_t* out_pt, size_t out_pt_cap, size_t& out_pt_len,
                  uint64_t& out_pn, uint8_t& out_key_id) {
  if (mpdu == nullptr || out_pt == nullptr) return false;
  if (!ccmp_peek_header(mpdu, mpdu_len, out_pn, out_key_id)) return false;

  const size_t hdr_len = ieee80211_hdr_len(mpdu, mpdu_len);
  const size_t pt_len = mpdu_len - hdr_len - 16U;
  if (pt_len > out_pt_cap) return false;

  uint8_t aad[30]{};
  uint8_t nonce[13]{};
  const size_t aad_len =
      build_ccmp_aad_and_nonce(mpdu, hdr_len, out_pn, aad, nonce);

  const uint8_t* ct = mpdu + hdr_len + 8U;
  const uint8_t* rx_mic = ct + pt_len;

  uint8_t calc_mic[8];
  ccm_crypt(tk, false, nonce, aad, aad_len, ct, pt_len, out_pt, calc_mic);
  if (!ct_equal(calc_mic, rx_mic, 8U)) {
    std::memset(out_pt, 0, pt_len);
    return false;
  }

  out_pt_len = pt_len;
  return true;
}

}  // namespace mucore::wifi::crypto

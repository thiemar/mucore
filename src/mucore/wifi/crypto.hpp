// Portable zero-heap IEEE 802.11i (WPA2-PSK / AES-128-CCMP) cryptography:
//   - FIPS-197 AES-128 block encrypt/decrypt (with HW accelerator hook)
//   - FIPS 180-4 SHA-1, RFC 2104 HMAC-SHA1, RFC 6070 PBKDF2-SHA1 (PMK)
//   - IEEE 802.11i PRF-384 (PTK), RFC 3394 AES Key Wrap / Unwrap (GTK)
//   - IEEE 802.11-2020 §12.5.3 AES-128-CCMP MPDU encrypt & decrypt
#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore::wifi::crypto {

using Aes128BlockFn = void (*)(const uint8_t key[16], const uint8_t in[16],
                               uint8_t out[16]);

// Constant-time byte comparison (returns true iff a[0..n-1] == b[0..n-1]).
bool ct_equal(const uint8_t* a, const uint8_t* b, size_t n);

// Portable FIPS-197 software AES-128 single-block encrypt & decrypt.
void aes128_encrypt_block_sw(const uint8_t key[16], const uint8_t in[16],
                             uint8_t out[16]);
void aes128_decrypt_block_sw(const uint8_t key[16], const uint8_t in[16],
                             uint8_t out[16]);

// Default AES-128 encrypt block function (ESP32-C3 HW AES accelerator when
// compiled with MUCORE_ESP32C3, portable software AES-128 otherwise).
Aes128BlockFn default_aes128_encrypt_fn();

// SHA-1 (FIPS 180-4).
struct Sha1Ctx {
  uint32_t state[5];
  uint64_t bit_count;
  uint8_t buf[64];
  size_t buf_len;
};

void sha1_init(Sha1Ctx& ctx);
void sha1_update(Sha1Ctx& ctx, const uint8_t* data, size_t len);
void sha1_final(Sha1Ctx& ctx, uint8_t out[20]);
void sha1(const uint8_t* data, size_t len, uint8_t out[20]);

// HMAC-SHA1 (RFC 2104).
void hmac_sha1(const uint8_t* key, size_t key_len, const uint8_t* data,
               size_t data_len, uint8_t out[20]);

// PBKDF2-HMAC-SHA1 (RFC 6070). For WPA2-PSK, iterations=4096 and out_len=32.
void pbkdf2_sha1(const uint8_t* password, size_t pass_len, const uint8_t* salt,
                 size_t salt_len, uint32_t iterations, uint8_t* out,
                 size_t out_len);

// Derive 32-byte WPA2-PSK Pairwise Master Key (PMK).
void derive_pmk(const char* passphrase, size_t pass_len, const uint8_t* ssid,
                size_t ssid_len, uint8_t pmk[32]);

// Derive 48-byte WPA2-PSK Pairwise Transient Key (PTK = KCK[16] || KEK[16] ||
// TK[16]) using IEEE 802.11i PRF-384 (HMAC-SHA1).
void derive_ptk_384(const uint8_t pmk[32], const uint8_t ap_mac[6],
                    const uint8_t sta_mac[6], const uint8_t anonce[32],
                    const uint8_t snonce[32], uint8_t ptk[48]);

// RFC 3394 AES-128 Key Wrap & Unwrap (plaintext length must be >= 16 and a
// multiple of 8 bytes; wrapped length is plaintext length + 8).
bool aes_key_wrap(const uint8_t kek[16], const uint8_t* plain, size_t plain_len,
                  uint8_t* out, size_t out_cap, size_t& out_len,
                  Aes128BlockFn enc_fn = nullptr);

bool aes_key_unwrap(const uint8_t kek[16], const uint8_t* wrapped,
                    size_t wrapped_len, uint8_t* out, size_t out_cap,
                    size_t& out_len);

// IEEE 802.11-2020 §12.5.3 AES-128-CCMP MPDU encryption.
// `hdr` is an unencrypted 802.11 MAC header (24, 26, 30, or 32 bytes).
// Writes `[hdr with Protected=1][8-byte CCMP header][ciphertext][8-byte MIC]`
// into `out_mpdu` and returns total byte length (hdr_len + pt_len + 16), or 0
// on invalid input/capacity.
size_t ccmp_encrypt(const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                    const uint8_t* hdr, size_t hdr_len, const uint8_t* pt,
                    size_t pt_len, uint8_t* out_mpdu, size_t out_cap,
                    Aes128BlockFn enc_fn = nullptr);

// IEEE 802.11-2020 §12.5.3 AES-128-CCMP MPDU decryption & MIC verification.
// `mpdu` is a Protected 802.11 MPDU (excluding FCS). Verifies the 8-byte MIC
// in constant time and writes decrypted payload to `out_pt`. Returns true on
// success (sets `out_pt_len`, `out_pn`, `out_key_id`).
bool ccmp_decrypt(const uint8_t tk[16], const uint8_t* mpdu, size_t mpdu_len,
                  uint8_t* out_pt, size_t out_pt_cap, size_t& out_pt_len,
                  uint64_t& out_pn, uint8_t& out_key_id,
                  Aes128BlockFn enc_fn = nullptr);

// Parse the 48-bit packet number and 2-bit key ID from a Protected MPDU
// without decrypting (used to check key selection / replay before decrypt).
bool ccmp_peek_header(const uint8_t* mpdu, size_t mpdu_len, uint64_t& out_pn,
                      uint8_t& out_key_id);

}  // namespace mucore::wifi::crypto

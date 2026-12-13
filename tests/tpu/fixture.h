/* Shared pieces of the TPU driver's host tests: a CHECK that counts failures
 * (assert would vanish under NDEBUG) and a valid configuration whose device
 * placement follows the reference's worked example. */
#ifndef MUCORE_TESTS_TPU_FIXTURE_H_
#define MUCORE_TESTS_TPU_FIXTURE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "tpu_internal.h"

static int check_failures, check_count;

static inline void check_at(bool ok, const char *expr, const char *file,
                            int line) {
  ++check_count;
  if (!ok) {
    printf("FAIL %s:%d: %s\n", file, line, expr);
    ++check_failures;
  }
}

#define CHECK(expr) check_at((expr) ? true : false, #expr, __FILE__, __LINE__)
#define FAIL(what) check_at(false, what, __FILE__, __LINE__)

/* Byte loops in place of memset, memcpy and memcmp, which the analyzer's
 * insecure-API check refuses in C. */
static inline void fill_bytes(void *dst, int value, size_t n) {
  unsigned char *d = (unsigned char *)dst;
  for (size_t i = 0; i < n; ++i) d[i] = (unsigned char)value;
}

static inline void copy_bytes(void *dst, const void *src, size_t n) {
  unsigned char *d = (unsigned char *)dst;
  const unsigned char *s = (const unsigned char *)src;
  for (size_t i = 0; i < n; ++i) d[i] = s[i];
}

/* Storage equality.  The tests compare a context with a byte copy of
 * itself, padding included, to show that a refused call wrote nothing, so
 * comparing representations is exact here. */
static inline bool same_bytes(const void *a, const void *b, size_t n) {
  const unsigned char *x = (const unsigned char *)a;
  const unsigned char *y = (const unsigned char *)b;
  for (size_t i = 0; i < n; ++i)
    if (x[i] != y[i]) return false;
  return true;
}

static inline int check_result(const char *name) {
  if (check_failures) {
    printf("%s: %d check(s) failed\n", name, check_failures);
    return 1;
  }
  printf("%s: %d checks passed\n", name, check_count);
  return 0;
}

static inline bool fixture_ready(void *user) {
  (void)user;
  return true;
}

static inline void fixture_noop(void *user) { (void)user; }

static inline uint32_t fixture_read(void *user, uintptr_t address) {
  (void)user;
  (void)address;
  return 0;
}

static inline void fixture_write(void *user, uintptr_t address,
                                 uint32_t value) {
  (void)user;
  (void)address;
  (void)value;
}

static inline void fixture_cache(void *user, tpu_cache_op op,
                                 const tpu_buffer *range) {
  (void)user;
  (void)op;
  (void)range;
}

static inline uint32_t fixture_ticks(void *user) {
  (void)user;
  return 0;
}

/* Little-endian word i of a byte buffer. */
static inline uint32_t le32(const void *buffer, unsigned i) {
  const unsigned char *p = (const unsigned char *)buffer + (size_t)i * 4u;
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

/* Separate host objects, placed on the device as in the worked example.
 * Every fixture() in one test shares this storage.  The DRAM window is the
 * whole 40-bit space, so that the width tests can reach its ends. */
static inline tpu_config fixture(void) {
  _Alignas(256) static unsigned char data[0x4000];
  _Alignas(256) static unsigned char tdma[0x1000];
  _Alignas(256) static unsigned char tiu[0x100];
  const tpu_config config = {.port = {.prepare = fixture_ready,
                                      .release = fixture_noop,
                                      .recover = fixture_ready,
                                      .read32 = fixture_read,
                                      .write32 = fixture_write,
                                      .barrier = fixture_noop,
                                      .cache = fixture_cache,
                                      .ticks = fixture_ticks},
                             .data = {data, 0x82110000u, sizeof(data)},
                             .tdma = {tdma, 0x82000300u, sizeof(tdma)},
                             .tiu = {tiu, 0x82000200u, sizeof(tiu)},
                             .dram = {0, UINT64_C(1) << 40},
                             .cache_line = 64,
                             .poll_limit = 1000};
  return config;
}

#endif /* MUCORE_TESTS_TPU_FIXTURE_H_ */

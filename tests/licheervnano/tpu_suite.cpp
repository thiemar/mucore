// On-target SG2002 TPU hardware verification suite (see tpu_suite.hpp).
//
// Each check fills its DDR arena with a guard byte, writes inputs, executes a
// single job, and compares the entire arena (including guards) against
// expected bytes. Checks cover accepted encodings and rejected requests;
// probes report hardware behavior for unspecified semantics (such as overflow).
#include "tpu_suite.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mucore/arch/irq.hpp"
#include "mucore/arch/riscv64/cache.hpp"
#include "mucore/chip/sg2002/chip.hpp"
#include "mucore/chip/sg2002/tpu/tpu.h"
#include "mucore/chip/sg2002/tpu_port.hpp"
#include "mucore/hal/platform.hpp"
#include "mucore/mubl/mubl.hpp"

namespace tpu_suite {
namespace {

namespace port = mucore::sg2002::tpu;
namespace platform = mucore::platform;

const Io* g_io = nullptr;
port::Options g_options;  // what the suite last gave the port

__attribute__((format(printf, 1, 2))) void out(const char* fmt, ...) {
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  const int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  g_io->write(buf, std::min(static_cast<size_t>(n), sizeof(buf) - 1U));
}

void flush() {
  g_io->flush();
  g_io->kick();
}

// ---- Memory: µcore .bss resides in cached DDR on the small C906 -------------

constexpr size_t kDataBytes = 1U << 20U;
constexpr size_t kWantBytes = 512U << 10U;
alignas(64) uint8_t g_data[kDataBytes];
alignas(64) uint8_t g_want[kWantBytes];
alignas(64) uint8_t g_tdma[64U << 10U];
alignas(256) uint8_t g_tiu[64U << 10U];
tpu_context g_ctx;

// Small-check layout in config.data: inputs at kSrc/kAux, outputs at kDst,
// guard bytes everywhere else below kArea.
constexpr size_t kSrc = 0x1000;
constexpr size_t kAux = 0x9000;
constexpr size_t kDst = 0x11000;
constexpr size_t kArea = 0x19000;
// The large ones: inputs from kBig, outputs from kBig + kBigOut.
constexpr size_t kBig = 0x20000;
constexpr size_t kBigOut = 0x20000;
constexpr size_t kTile = 0x4000;  // (1, 8, 32, 64) U8
constexpr unsigned kTiles = 6;
constexpr size_t kBigArea = kBig + kBigOut + kTiles * kTile;
static_assert(kBigArea <= kWantBytes && kArea <= kWantBytes, "want buffer");
constexpr uint8_t kGuard = 0xa5;

constexpr uint32_t kTimeout = 25000000U;      // 1 s of the 25 MHz time CSR
constexpr uint32_t kShortTimeout = 1250000U;  // 50 ms

unsigned g_pass = 0;
unsigned g_fail = 0;
unsigned g_probe = 0;
// Set if TDMA fails to drain during recovery; remaining tests are skipped.
bool g_offline = false;

const char* rc_name(int rc) {
  switch (rc) {
    case TPU_OK:
      return "OK";
    case TPU_EINVAL:
      return "EINVAL";
    case TPU_ERANGE:
      return "ERANGE";
    case TPU_ENOSPC:
      return "ENOSPC";
    case TPU_ESTATE:
      return "ESTATE";
    case TPU_EBUSY:
      return "EBUSY";
    case TPU_ENOTSUP:
      return "ENOTSUP";
    case TPU_EIO:
      return "EIO";
    case TPU_ETIMEOUT:
      return "ETIMEOUT";
    case TPU_EHAZARD:
      return "EHAZARD";
    default:
      return "?";
  }
}

tpu_buffer buffer(uint8_t* p, size_t n) {
  tpu_buffer b{};
  b.cpu = p;
  b.bus = reinterpret_cast<uintptr_t>(p);
  b.bytes = n;
  return b;
}

bool init(uint32_t flags, uint32_t group_limit = 0U) {
  tpu_config c{};
  c.port = port::platform();
  c.data = buffer(g_data, sizeof(g_data));
  c.tdma = buffer(g_tdma, sizeof(g_tdma));
  c.tiu = buffer(g_tiu, sizeof(g_tiu));
  c.dram = port::dram();
  c.cache_line = port::cache_line;
  c.flags = flags;
  c.poll_limit = 2000000U;  // idle() waits 1 us (>= 2 s total)
  c.drain_limit = 250000U;  // ~1 s, within the 4 s watchdog timeout
  c.group_limit = group_limit;
  const int rc = tpu_init(&g_ctx, &c);
  if (rc != TPU_OK) out("tpu: init: %s\r\n", rc_name(rc));
  return rc == TPU_OK;
}

// Capture the first non-OK status in a sequence of builder calls.
struct Build {
  int rc = TPU_OK;
  void operator()(int r) {
    if (rc == TPU_OK) rc = r;
  }
};

// ---- Data and expectations --------------------------------------------------

size_t g_area = kArea;

void guard(size_t area = kArea) {
  g_area = area;
  std::memset(g_data, kGuard, area);
  std::memset(g_want, kGuard, area);
}

uint8_t u8(int32_t v) {
  return static_cast<uint8_t>(static_cast<uint32_t>(v) & 0xffU);
}
// A byte read as I8.
int32_t s8(uint8_t v) {
  return v < 0x80U ? static_cast<int32_t>(v) : static_cast<int32_t>(v) - 256;
}
void put(size_t at, uint8_t v) {
  g_data[at] = v;
  g_want[at] = v;
}
void want(size_t at, uint8_t v) { g_want[at] = v; }
void put16(size_t at, uint32_t v) {
  put(at, static_cast<uint8_t>(v & 0xffU));
  put(at + 1U, static_cast<uint8_t>((v >> 8U) & 0xffU));
}
void want16(size_t at, uint32_t v) {
  want(at, static_cast<uint8_t>(v & 0xffU));
  want(at + 1U, static_cast<uint8_t>((v >> 8U) & 0xffU));
}
// Element i of a 16-bit tensor: its low byte plane, then `plane` bytes on its
// high one.
void put_planes(size_t base, size_t plane, size_t i, int32_t v) {
  put(base + i, u8(v));
  put(base + plane + i, u8(v >> 8));
}
void want_planes(size_t base, size_t plane, size_t i, int32_t v) {
  want(base + i, u8(v));
  want(base + plane + i, u8(v >> 8));
}
void ramp(size_t at, size_t n, uint32_t mul, uint32_t add, uint32_t mask) {
  for (size_t i = 0; i < n; ++i) {
    put(at + i,
        static_cast<uint8_t>((static_cast<uint32_t>(i) * mul + add) & mask));
  }
}
int32_t top_bit(uint32_t v) {
  int32_t t = -1;
  for (; v != 0U; v >>= 1U) ++t;
  return t;
}

// BF16 encoding of m * 2^e with round-to-nearest-even (exact when m fits in
// 8 significant bits).
uint32_t bf16_of(int32_t m, int32_t e) {
  if (m == 0) return 0U;
  const bool negative = m < 0;
  uint32_t mag =
      negative ? 0U - static_cast<uint32_t>(m) : static_cast<uint32_t>(m);
  int32_t top = top_bit(mag);
  if (top > 7) {
    const auto drop = static_cast<uint32_t>(top - 7);
    const uint32_t rem = mag & ((1U << drop) - 1U);
    const uint32_t half = 1U << (drop - 1U);
    uint32_t q = mag >> drop;
    if (rem > half || (rem == half && (q & 1U) != 0U)) ++q;
    mag = q << drop;
    top = top_bit(mag);
  }
  const uint32_t mantissa = (top >= 7 ? mag >> static_cast<uint32_t>(top - 7)
                                      : mag << static_cast<uint32_t>(7 - top)) &
                            0x7fU;
  return (negative ? 0x8000U : 0U) |
         (static_cast<uint32_t>(127 + top + e) << 7U) | mantissa;
}
// BF16 bits of a small integer (exact below 256 in magnitude).
uint32_t bf16(int32_t v) { return bf16_of(v, 0); }

// A right shift by k under each rounding a result path might use.
constexpr unsigned kFloor = 0;
constexpr unsigned kHalfUp = 1;
constexpr unsigned kHalfEven = 2;
constexpr unsigned kToZero = 3;
constexpr unsigned kRoundings = 5;  // the last: half away from zero
int32_t rounded(int32_t p, int32_t k, unsigned mode) {
  if (k <= 0) return p;
  const int32_t q = p >> k;  // arithmetic: toward minus infinity
  const int32_t half = 1 << (k - 1);
  const int32_t rem = p - q * (1 << k);  // 0 to 2^k - 1
  switch (mode) {
    case kFloor:
      return q;
    case kHalfUp:
      return rem >= half ? q + 1 : q;
    case kHalfEven:
      return rem > half || (rem == half && (q & 1) != 0) ? q + 1 : q;
    case kToZero:
      return p < 0 && rem != 0 ? q + 1 : q;
    default:
      return rem > half || (rem == half && p >= 0) ? q + 1 : q;
  }
}
// Each shifted result before its shift, for rounding_misses.
struct Shifted {
  int32_t value;
  int32_t shift;
};
constexpr size_t kPre = 512;
Shifted g_pre[kPre];
// Notes a result before its shift, when it fits.
void presum(size_t i, int32_t value, int32_t shift) {
  if (i < kPre) g_pre[i] = Shifted{value, shift};
}

bool compare_range(size_t lo, size_t hi, char* detail, size_t n) {
  size_t bad = 0;
  size_t first = 0;
  for (size_t i = lo; i < hi; ++i) {
    if (g_data[i] != g_want[i]) {
      if (bad == 0U) first = i;
      ++bad;
    }
  }
  if (bad != 0U) {
    std::snprintf(detail, n, "%u bytes differ, first +0x%x: got %02x want %02x",
                  static_cast<unsigned>(bad), static_cast<unsigned>(first),
                  g_data[first], g_want[first]);
  }
  return bad == 0U;
}

// ---- Running ----------------------------------------------------------------

void verdict(const char* name, const char* what, uint32_t us,
             const char* detail) {
  out("tpu %-30s %-5s %7u us%s%s\r\n", name, what, static_cast<unsigned>(us),
      detail[0] != '\0' ? "  " : "", detail);
  flush();
}

// Count mismatches under each rounding mode for shifted results stored at
// base + i (with optional high byte plane `plane` bytes later).
void rounding_misses(const char* name, size_t base, size_t plane, size_t n,
                     bool relu) {
  n = std::min(n, kPre);
  unsigned miss[kRoundings] = {};
  for (size_t i = 0; i < n; ++i) {
    for (unsigned m = 0; m < kRoundings; ++m) {
      int32_t v = rounded(g_pre[i].value, g_pre[i].shift, m);
      if (relu) v = std::max(0, v);
      const bool hit = g_data[base + i] == u8(v) &&
                       (plane == 0U || g_data[base + plane + i] == u8(v >> 8));
      miss[m] += hit ? 0U : 1U;
    }
  }
  out("tpu   %s: misses: floor %u, half up %u, half even %u, to zero %u, "
      "half away %u\r\n",
      name, miss[0], miss[1], miss[2], miss[3], miss[4]);
  flush();
}

void describe_fault(int rc, char* s, size_t n) {
  const tpu_diagnostics& d = g_ctx.diag;
  std::snprintf(
      s, n,
      "%s: raw %08x, after ack %08x, dma id %u, tiu %08x, group %u "
      "of %u",
      rc_name(rc), static_cast<unsigned>(d.raw),
      static_cast<unsigned>(d.after_ack), static_cast<unsigned>(d.dma_id),
      static_cast<unsigned>(d.tiu_last), static_cast<unsigned>(d.group),
      static_cast<unsigned>(d.groups));
}

void recover() {
  if (g_ctx.state != TPU_FAULT) return;
  const int rc = tpu_recover(&g_ctx);
  out("tpu   recovery: %s; TDMA status %08x after %u reads\r\n", rc_name(rc),
      static_cast<unsigned>(g_ctx.diag.d_status),
      static_cast<unsigned>(g_ctx.diag.drain_polls));
  if (rc != TPU_OK) g_offline = true;
}

// Waits for a job submitted or started at t0 (rc: the submit or start).
int wait_job(int rc, uint64_t t0, uint32_t* us, char* detail, size_t n) {
  if (rc == TPU_OK) rc = tpu_wait(&g_ctx);
  *us = static_cast<uint32_t>(platform::time_us() - t0);
  if (rc != TPU_OK) {
    describe_fault(rc, detail, n);
    recover();
  }
  return rc;
}

bool finish(const char* name, int rc, uint64_t t0, uint32_t* us_out = nullptr) {
  char detail[120] = "";
  uint32_t us = 0;
  bool ok = wait_job(rc, t0, &us, detail, sizeof(detail)) == TPU_OK &&
            compare_range(0, g_area, detail, sizeof(detail));
  verdict(name, ok ? "PASS" : "FAIL", us, detail);
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
  if (us_out != nullptr) *us_out = us;
  return ok;
}

bool built(const char* name, int build) {
  if (build == TPU_OK) return true;
  char detail[40];
  std::snprintf(detail, sizeof(detail), "building: %s", rc_name(build));
  verdict(name, "FAIL", 0, detail);
  ++g_fail;
  return false;
}

bool run_batch(const char* name, int build, uint32_t* us = nullptr) {
  if (!built(name, build)) return false;
  const uint64_t t0 = platform::time_us();
  return finish(name, tpu_submit(&g_ctx, kTimeout), t0, us);
}

// Execute a characterization probe with per-step tracing and register dumps if
// the job has not completed within kProbeWatchUs, so a hardware stall produces
// diagnostics before the watchdog fires.
constexpr uint32_t kProbeWatchUs = 100000U;

void trace(const char* name, const char* step) {
  out("tpu   %s: %s\r\n", name, step);
  flush();
}

uint32_t traced_read(const char* name, const char* what, uintptr_t address) {
  trace(name, what);
  const tpu_platform p = port::platform();
  const uint32_t v = p.read32(p.user, address);
  out("tpu   %s: %08x\r\n", name, static_cast<unsigned>(v));
  flush();
  return v;
}

bool run_probe(const char* name, int build) {
  if (g_offline || !built(name, build)) return false;
  char detail[120] = "";
  trace(name, "submitting");
  const uint64_t t0 = platform::time_us();
  int rc = tpu_submit(&g_ctx, kTimeout);
  unsigned polls = 0;
  if (rc == TPU_OK) {
    trace(name, "submitted");
    do {
      rc = tpu_poll(&g_ctx);
      ++polls;
    } while (rc == TPU_EBUSY && platform::time_us() - t0 < kProbeWatchUs);
  }
  if (rc == TPU_EBUSY) {
    out("tpu   %s: still running after %u polls\r\n", name, polls);
    flush();
    (void)traced_read(name, "reading D+008", TPU_TDMA_BASE + 0x008U);
    (void)traced_read(name, "reading D+00c", TPU_TDMA_BASE + 0x00cU);
    (void)traced_read(name, "reading T+100", TPU_TIU_BASE + 0x100U);
    (void)traced_read(name, "reading D+0ec", TPU_TDMA_BASE + 0x0ecU);
    trace(name, "waiting for the deadline");
    rc = tpu_wait(&g_ctx);
  }
  const uint32_t us = static_cast<uint32_t>(platform::time_us() - t0);
  if (rc != TPU_OK) {
    describe_fault(rc, detail, sizeof(detail));
    trace(name, "recovering");
    recover();
    verdict(name, "FAIL", us, detail);
    ++g_fail;
    return false;
  }
  return true;
}
void accept(size_t lo, size_t hi) {
  std::memcpy(g_want + lo, g_data + lo, hi - lo);
}
void probe_done(const char* name, const char* observed) {
  char detail[120] = "";
  if (!compare_range(0, g_area, detail, sizeof(detail))) {
    verdict(name, "FAIL", 0, detail);  // a guard or an input changed
    ++g_fail;
    return;
  }
  verdict(name, "probe", 0, observed);
  ++g_probe;
}

// n result bytes from at in hex, to read a failure or a probe offline.
void dump(const char* name, size_t at, size_t n) {
  static const char kHex[] = "0123456789abcdef";
  for (size_t i = 0; i < n; i += 16U) {
    char hex[16 * 3 + 1];
    size_t k = 0;
    for (size_t j = i; j < n && j < i + 16U; ++j) {
      const uint8_t v = g_data[at + j];
      hex[k++] = ' ';
      hex[k++] = kHex[v >> 4U];
      hex[k++] = kHex[v & 15U];
    }
    hex[k] = '\0';
    out("tpu   %s +%03x:%s\r\n", name, static_cast<unsigned>(i), hex);
  }
  flush();
}

// Classify 8- or 16-bit probe outputs against g_pre[i].value (in-range
// accuracy, saturation, or wraparound) and report the summary.
void range_done(const char* name, size_t base, size_t plane, size_t n,
                bool is_signed) {
  const int32_t bits = plane != 0U ? 16 : 8;
  const int32_t span = 1 << bits;
  const int32_t lo = is_signed ? -(span / 2) : 0;
  const int32_t hi = lo + span - 1;
  unsigned saturated = 0;
  unsigned wrapped = 0;
  unsigned other = 0;
  unsigned within = 0;
  unsigned wrong = 0;
  for (size_t i = 0; i < n; ++i) {
    const int32_t p = g_pre[i].value;
    int32_t got = g_data[base + i];
    if (plane != 0U) got |= static_cast<int32_t>(g_data[base + plane + i]) << 8;
    if (got > hi) got -= span;
    const int32_t wrap = ((p - lo) % span + span) % span + lo;
    if (p >= lo && p <= hi) {
      ++within;
      wrong += got != p ? 1U : 0U;
    } else if (got == (p < lo ? lo : hi)) {
      ++saturated;
    } else if (got == wrap) {
      ++wrapped;
    } else {
      ++other;
    }
  }
  char note[120];
  std::snprintf(note, sizeof(note),
                "beyond %s%d: %u saturated, %u wrapped, %u other; %u within, "
                "%u wrong",
                is_signed ? "I" : "U", static_cast<int>(bits), saturated,
                wrapped, other, within, wrong);
  accept(base, base + n);
  if (plane != 0U) accept(base + plane, base + plane + n);
  probe_done(name, note);
}

// ---- Transfers and the reference's commands ---------------------------------

void pio_copies() {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 128, 1, 0, 0xff);
  for (size_t i = 0; i < 64; ++i) want(kDst + i, g_data[kSrc + i]);
  uint64_t t0 = platform::time_us();
  finish("pio copy 64 B", tpu_pio_copy(&g_ctx, kDst, kSrc, 64, kTimeout), t0);

  guard();
  ramp(kSrc, 128, 1, 0, 0xff);
  for (size_t r = 0; r < 3; ++r) {
    for (size_t j = 0; j < 16; ++j) {
      want(kDst + r * 64 + j, g_data[kSrc + r * 32 + j]);
    }
  }
  t0 = platform::time_us();
  finish("pio copy 3 x 16 B, pitches",
         tpu_pio_copy_2d(&g_ctx, kDst, 64, kSrc, 32, 16, 3, kTimeout), t0);
}

void list_copies() {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 0x8000, 7, 3, 0xff);
  for (size_t i = 0; i < 0x8000; ++i) want(kDst + i, g_data[kSrc + i]);
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_memcpy(&g_ctx, kDst, kSrc, 0x8000));
  run_batch("list copy 32 KiB", b.rc);

  guard();
  ramp(kSrc, 2000, 5, 1, 0xff);
  for (size_t r = 0; r < 20; ++r) {
    for (size_t j = 0; j < 80; ++j) {
      want(kDst + r * 200 + j, g_data[kSrc + r * 100 + j]);
    }
  }
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_memcpy_2d(&g_ctx, kDst, 200, kSrc, 100, 80, 20));
  run_batch("list copy 20 x 80 B, pitches", b.rc);
}

void reference(bool twice) {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 128, 1, 0, 0xff);
  for (size_t i = 0; i < 128; ++i) {
    want(kDst + i, u8(static_cast<int32_t>(i) * (twice ? 2 : 1)));
  }
  const tpu_shape s{1, 8, 1, 16};
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_local_at(&g_ctx, TPU_U8, s, 0, &x));
  b(tpu_local_at(&g_ctx, TPU_U8, s, 0x1000, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(twice ? tpu_vector_mul_const(&g_ctx, y, x, 2)
          : tpu_vector_copy(&g_ctx, y, x));
  b(tpu_store(&g_ctx, kDst, y));
  run_batch(twice ? "reference x2 (1,8,1,16)" : "reference copy (1,8,1,16)",
            b.rc);
}

void big_twice() {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 0x8000, 13, 5, 0x7f);
  for (size_t i = 0; i < 0x8000; ++i) {
    want(kDst + i, static_cast<uint8_t>(2U * g_data[kSrc + i]));
  }
  const tpu_shape s{1, 64, 16, 32};  // 8 channels a lane, 4 KiB a lane
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &x));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_vector_mul_const(&g_ctx, y, x, 2));
  b(tpu_store(&g_ctx, kDst, y));
  run_batch("x2 (1,64,16,32), 32 KiB", b.rc);
}

void strided() {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 256, 3, 1, 0xff);
  const tpu_strides in{256, 64, 16};
  const tpu_strides spread{256, 40, 8};
  for (size_t c = 0; c < 4; ++c) {
    for (size_t h = 0; h < 3; ++h) {
      for (size_t w = 0; w < 5; ++w) {
        const uint8_t v = g_data[kSrc + c * 64 + h * 16 + w];
        want(kDst + c * 15 + h * 5 + w, v);
        want(kDst + 0x1000 + c * 40 + h * 8 + w, v);
      }
    }
  }
  tpu_tensor x{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 4, 3, 5}, &x));
  b(tpu_load_strided(&g_ctx, x, kSrc, &in));
  b(tpu_store(&g_ctx, kDst, x));
  b(tpu_store_strided(&g_ctx, kDst + 0x1000, &spread, x));
  run_batch("strided load and store", b.rc);
}

void matrices() {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 36, 5, 1, 0xff);
  ramp(kAux, 160, 3, 2, 0xff);
  for (size_t r = 0; r < 3; ++r) {
    for (size_t j = 0; j < 10; ++j) {
      want(kDst + r * 16 + j, g_data[kSrc + r * 12 + j]);
    }
  }
  for (size_t i = 0; i < 160; ++i) want(kDst + 0x100 + i, g_data[kAux + i]);
  tpu_tensor a{};
  tpu_tensor m{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 3, 10, 0, &a));  // one tile
  b(tpu_load_matrix(&g_ctx, a, kSrc, 12));
  b(tpu_store_matrix(&g_ctx, kDst, 16, a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 4, 40, 0, &m));  // tiles 16, 16, 8
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_store(&g_ctx, kDst + 0x100, m));
  run_batch("matrix mode, pitches and tiles", b.rc);
}

void specials() {
  if (!init(0)) return;
  guard();
  for (size_t i = 0; i < 256; ++i) want(kDst + i, 0x5a);
  for (size_t i = 0; i < 64; ++i) want16(kDst + 0x200 + 2 * i, 0x3f80);
  for (size_t i = 0; i < 240; ++i) want(kDst + 0x400 + i, 0x3c);
  tpu_tensor x{};
  tpu_tensor f{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 2, 16}, &x));
  b(tpu_fill(&g_ctx, x, 0x5a));
  b(tpu_store(&g_ctx, kDst, x));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 1, 8}, &f));
  b(tpu_fill(&g_ctx, f, 0x3f80));
  b(tpu_store(&g_ctx, kDst + 0x200, f));
  b(tpu_fill_global(&g_ctx, kDst + 0x400, TPU_U8, tpu_shape{1, 2, 3, 40},
                    0x3c));
  run_batch("fill local and global", b.rc);

  // Global (C, N, H, W) to local (N, C, H, W).
  guard();
  for (size_t c = 0; c < 3; ++c) {
    for (size_t n = 0; n < 2; ++n) {
      for (size_t i = 0; i < 8; ++i) {
        const uint8_t v = static_cast<uint8_t>(c * 16 + n * 8 + i + 1);
        put(kSrc + c * 16 + n * 8 + i, v);
        want(kDst + n * 24 + c * 8 + i, v);
      }
    }
  }
  tpu_tensor t{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{2, 3, 2, 4}, &t));
  b(tpu_transpose(&g_ctx, t, kSrc));
  b(tpu_store(&g_ctx, kDst, t));
  run_batch("transpose N and C", b.rc);

  // Signed I8 fills (TDMA_INT8_SIGN set) and global BF16 fill.
  guard();
  for (size_t i = 0; i < 64; ++i) want(kDst + i, 0xa7);
  for (size_t i = 0; i < 90; ++i) want(kDst + 0x100 + i, 0x81);
  for (size_t i = 0; i < 40; ++i) want16(kDst + 0x200 + 2 * i, 0xbf80);
  tpu_tensor i8t{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 4, 2, 8}, &i8t));
  b(tpu_fill(&g_ctx, i8t, 0xa7));
  b(tpu_store(&g_ctx, kDst, i8t));
  b(tpu_fill_global(&g_ctx, kDst + 0x100, TPU_I8, tpu_shape{1, 3, 5, 6}, 0x81));
  b(tpu_fill_global(&g_ctx, kDst + 0x200, TPU_BF16, tpu_shape{1, 2, 4, 5},
                    0xbf80));
  run_batch("fill I8 local and global, BF16 global", b.rc);

  // N/C transpose for I8 and BF16.
  guard();
  for (size_t c = 0; c < 3; ++c) {
    for (size_t n = 0; n < 2; ++n) {
      for (size_t i = 0; i < 8; ++i) {
        const size_t from = c * 16 + n * 8 + i;
        const size_t to = n * 24 + c * 8 + i;
        const uint8_t v = static_cast<uint8_t>(0x80U + from * 3U);
        put(kSrc + from, v);
        want(kDst + to, v);
        const uint32_t h = bf16(static_cast<int32_t>(from) - 20);
        put16(kAux + 2 * from, h);
        want16(kDst + 0x100 + 2 * to, h);
      }
    }
  }
  tpu_tensor t8{};
  tpu_tensor tf{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{2, 3, 2, 4}, &t8));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{2, 3, 2, 4}, &tf));
  b(tpu_transpose(&g_ctx, t8, kSrc));
  b(tpu_transpose(&g_ctx, tf, kAux));
  b(tpu_store(&g_ctx, kDst, t8));
  b(tpu_store(&g_ctx, kDst + 0x100, tf));
  run_batch("transpose N and C: I8, BF16", b.rc);
}

void global_raw() {
  if (!init(TPU_GLOBAL_RAW)) return;
  guard();
  ramp(kSrc, 128, 1, 0, 0x7f);
  for (size_t i = 0; i < 128; ++i) {
    want(kDst + 0x1000 + i, static_cast<uint8_t>(2U * g_data[kSrc + i]));
    want(kDst + i, static_cast<uint8_t>(2U * g_data[kSrc + i]));
  }
  const tpu_shape s{1, 8, 1, 16};
  tpu_tensor x{};
  tpu_tensor y{};
  tpu_tensor z{};
  tpu_tensor w{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &x));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &y));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &z));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &w));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_vector_mul_const(&g_ctx, y, x, 2));
  b(tpu_store(&g_ctx, kDst + 0x1000, y));
  b(tpu_load(&g_ctx, z, kDst + 0x1000));  // reads what the store wrote
  b(tpu_vector_copy(&g_ctx, w, z));
  b(tpu_store(&g_ctx, kDst, w));
  run_batch("DDR read after write (RAW)", b.rc);
}

// ---- Vectors ----------------------------------------------------------------

void vectors() {
  if (!init(0)) return;
  const tpu_shape s{1, 8, 1, 16};
  // acc = x * y, then acc += x * y: 4x in U16 planes.
  guard();
  ramp(kSrc, 128, 1, 0, 0xff);
  for (size_t i = 0; i < 128; ++i) {
    want_planes(kDst, 128, i, static_cast<int32_t>(4U * i));
  }
  tpu_tensor x{};
  tpu_tensor y{};
  tpu_tensor acc{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &x));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &y));
  b(tpu_alloc(&g_ctx, TPU_U16, s, &acc));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_fill(&g_ctx, y, 2));
  b(tpu_vector_mul(&g_ctx, acc, x, y));
  b(tpu_vector_mac(&g_ctx, acc, x, y));
  b(tpu_store(&g_ctx, kDst, acc));
  run_batch("mul and mac to U16", b.rc);

  // I16 add, then a subtraction that narrows to I8.
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const int32_t p = static_cast<int32_t>(i % 100U) - 50;
    const int32_t q = 1000 - 17 * static_cast<int32_t>(i);
    put_planes(kSrc, 128, i, p);
    put_planes(kAux, 128, i, q);
    want_planes(kDst, 128, i, p + q);
    want(kDst + 0x400 + i, u8(p));
  }
  tpu_tensor p{};
  tpu_tensor q{};
  tpu_tensor r{};
  tpu_tensor d{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &p));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &q));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &r));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &d));
  b(tpu_load(&g_ctx, p, kSrc));
  b(tpu_load(&g_ctx, q, kAux));
  b(tpu_vector_add(&g_ctx, r, p, q));
  b(tpu_store(&g_ctx, kDst, r));
  b(tpu_vector_sub(&g_ctx, d, r, q));
  b(tpu_store(&g_ctx, kDst + 0x400, d));
  run_batch("I16 add, sub narrowed to I8", b.rc);

  // Max and min (I8), AND, OR and XOR (U8).
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const uint8_t a8 = static_cast<uint8_t>((i * 37U) & 0xffU);
    const uint8_t b8 = static_cast<uint8_t>((i * 91U + 7U) & 0xffU);
    const int32_t as = s8(a8);
    const int32_t bs = s8(b8);
    put(kSrc + i, a8);
    put(kAux + i, b8);
    want(kDst + i, u8(std::max(as, bs)));
    want(kDst + 0x200 + i, u8(std::min(as, bs)));
    want(kDst + 0x400 + i, static_cast<uint8_t>(a8 & b8));
    want(kDst + 0x600 + i, static_cast<uint8_t>(a8 | b8));
    want(kDst + 0x800 + i, static_cast<uint8_t>(a8 ^ b8));
  }
  tpu_tensor a{};
  tpu_tensor c{};
  tpu_tensor ua{};
  tpu_tensor uc{};
  tpu_tensor o[5] = {};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &a));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &c));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &ua));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &uc));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &o[0]));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &o[1]));
  for (unsigned i = 2; i < 5; ++i) b(tpu_alloc(&g_ctx, TPU_U8, s, &o[i]));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, c, kAux));
  b(tpu_load(&g_ctx, ua, kSrc));
  b(tpu_load(&g_ctx, uc, kAux));
  b(tpu_vector_max(&g_ctx, o[0], a, c));
  b(tpu_vector_min(&g_ctx, o[1], a, c));
  b(tpu_vector_and(&g_ctx, o[2], ua, uc));
  b(tpu_vector_or(&g_ctx, o[3], ua, uc));
  b(tpu_vector_xor(&g_ctx, o[4], ua, uc));
  for (size_t i = 0; i < 5; ++i) b(tpu_store(&g_ctx, kDst + 0x200U * i, o[i]));
  run_batch("max, min, and, or, xor", b.rc);

  // Shift I16 by signed I8 counts (positive left, negative right). Values are
  // multiples of 4 within 12 bits so shifts in -2..2 are exact.
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const int32_t v = 4 * (static_cast<int32_t>((i * 29U) % 401U) - 200);
    const int32_t n = static_cast<int32_t>(i % 5U) - 2;
    put_planes(kSrc, 128, i, v);
    put(kAux + i, u8(n));
    want_planes(kDst, 128, i, n >= 0 ? v * (1 << n) : v / (1 << -n));
  }
  tpu_tensor v16{};
  tpu_tensor n8{};
  tpu_tensor r16{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &v16));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &n8));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &r16));
  b(tpu_load(&g_ctx, v16, kSrc));
  b(tpu_load(&g_ctx, n8, kAux));
  b(tpu_vector_shift(&g_ctx, r16, v16, n8));
  b(tpu_store(&g_ctx, kDst, r16));
  run_batch("shift I16 by -2..2", b.rc);

  // Greater-or-equal of U8, equal pairs among them: 1 or 0.
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const uint8_t a8 = static_cast<uint8_t>((i * 37U) & 0xffU);
    const uint8_t b8 =
        i % 8U == 0U ? a8 : static_cast<uint8_t>((i * 91U + 7U) & 0xffU);
    put(kSrc + i, a8);
    put(kAux + i, b8);
    want(kDst + i, static_cast<uint8_t>(a8 >= b8 ? 1U : 0U));
  }
  tpu_tensor ge[3] = {};
  b = Build{};
  b(tpu_begin(&g_ctx));
  for (auto& t : ge) b(tpu_alloc(&g_ctx, TPU_U8, s, &t));
  b(tpu_load(&g_ctx, ge[0], kSrc));
  b(tpu_load(&g_ctx, ge[1], kAux));
  b(tpu_vector_ge(&g_ctx, ge[2], ge[0], ge[1]));
  b(tpu_store(&g_ctx, kDst, ge[2]));
  run_batch("ge (U8): 1 and 0", b.rc);

  // An I8 product shifted right by one: rounds half up.
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const int32_t f = static_cast<int32_t>(i % 23U) - 11;
    const int32_t g = static_cast<int32_t>(i % 7U) - 3;
    put(kSrc + i, u8(f));
    put(kAux + i, u8(g));
    g_pre[i] = Shifted{f * g, 1};
    want(kDst + i, u8(rounded(f * g, 1, kHalfUp)));
  }
  tpu_output half{};
  half.shift = 1;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &a));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &c));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &o[0]));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, c, kAux));
  b(tpu_vector_mul_ex(&g_ctx, o[0], a, c, &half));
  b(tpu_store(&g_ctx, kDst, o[0]));
  if (!run_batch("mul (I8) >> 1, half up", b.rc))
    rounding_misses("mul (I8) >> 1", kDst, 0, 128, false);

  // I16 shifted right by one and two: rounds toward minus infinity.
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const int32_t v = static_cast<int32_t>((i * 37U) % 61U) - 30;
    const int32_t k = i % 2U == 0U ? 1 : 2;
    put_planes(kSrc, 128, i, v);
    put(kAux + i, u8(-k));
    g_pre[i] = Shifted{v, k};
    want_planes(kDst, 128, i, rounded(v, k, kFloor));
  }
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &v16));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &n8));
  b(tpu_alloc(&g_ctx, TPU_I16, s, &r16));
  b(tpu_load(&g_ctx, v16, kSrc));
  b(tpu_load(&g_ctx, n8, kAux));
  b(tpu_vector_shift(&g_ctx, r16, v16, n8));
  b(tpu_store(&g_ctx, kDst, r16));
  if (!run_batch("shift I16 right, floor", b.rc))
    rounding_misses("shift I16 right", kDst, 128, 128, false);
}

// ---- Matrices ---------------------------------------------------------------

int32_t value_a(size_t i, size_t k) {
  return static_cast<int32_t>((i * 7U + k * 3U) % 5U) - 2;
}
int32_t value_b(size_t k, size_t j) {
  return static_cast<int32_t>((k * 5U + j * 11U + 1U) % 3U) - 1;
}
// A (rows x k) at kSrc and B (k x 5) at kAux, row-major; the product in sum.
void matrix_inputs(size_t rows, size_t k, int32_t sum[][5]) {
  for (size_t i = 0; i < rows; ++i) {
    for (size_t kk = 0; kk < k; ++kk)
      put(kSrc + i * k + kk, u8(value_a(i, kk)));
  }
  for (size_t kk = 0; kk < k; ++kk) {
    for (size_t j = 0; j < 5; ++j) put(kAux + kk * 5 + j, u8(value_b(kk, j)));
  }
  for (size_t i = 0; i < rows; ++i) {
    for (size_t j = 0; j < 5; ++j) {
      int32_t acc = 0;
      for (size_t kk = 0; kk < k; ++kk) acc += value_a(i, kk) * value_b(kk, j);
      sum[i][j] = acc;
    }
  }
}

void matmuls() {
  if (!init(0)) return;
  // The original driver's example: plain (rows, 1, 1, cols) tensors.
  guard();
  const uint8_t left[6] = {1, 2, 3, 4, 5, 6};
  const uint8_t right[6] = {2, 0, 0, 1, 1, 2};
  for (size_t i = 0; i < 6; ++i) {
    put(kSrc + i, left[i]);
    put(kAux + i, right[i]);
  }
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 2; ++j) {
      unsigned acc = 0;
      for (size_t k = 0; k < 3; ++k) acc += left[3 * i + k] * right[2 * k + j];
      want(kDst + 2 * i + j, static_cast<uint8_t>(acc));
    }
  }
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{2, 1, 1, 3}, &a));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{3, 1, 1, 2}, &m));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{2, 1, 1, 2}, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_i8(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  run_batch("matmul I8 2x3 . 3x2", b.rc);

  // The same in BF16.
  guard();
  for (size_t i = 0; i < 6; ++i) {
    put16(kSrc + 2 * i, bf16(left[i]));
    put16(kAux + 2 * i, bf16(right[i]));
  }
  const int32_t products[4] = {5, 8, 14, 17};
  for (size_t i = 0; i < 4; ++i) want16(kDst + 2 * i, bf16(products[i]));
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{2, 1, 1, 3}, &a));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{3, 1, 1, 2}, &m));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{2, 1, 1, 2}, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_bf16(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  run_batch("matmul BF16 2x3 . 3x2", b.rc);

  // Tiled: K = 20 in left tiles of 16 and 4, signed values.
  guard();
  int32_t sum[2][5];
  matrix_inputs(2, 20, sum);
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 5; ++j) want(kDst + i * 5 + j, u8(sum[i][j]));
  }
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 5, 5, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_i8(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  run_batch("matmul I8 2x20 . 20x5, tiled", b.rc);

  // With an I16 bias and ReLU.
  guard();
  matrix_inputs(2, 20, sum);
  const int32_t bias[5] = {-30, -7, 0, 9, 30};
  for (size_t j = 0; j < 5; ++j) put_planes(kDst + 0x200, 5, j, bias[j]);
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 5; ++j) {
      want(kDst + i * 5 + j, u8(std::max(0, sum[i][j] + bias[j])));
    }
  }
  tpu_tensor bv{};
  tpu_output o{};
  o.relu = true;
  o.has_bias = true;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 5, 5, &d));
  b(tpu_alloc_matrix(&g_ctx, TPU_I16, 1, 5, 5, &bv));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_load(&g_ctx, bv, kDst + 0x200));
  o.bias = bv;
  b(tpu_matmul_ex(&g_ctx, d, a, m, &o));
  b(tpu_store(&g_ctx, kDst, d));
  run_batch("matmul + I16 bias, ReLU", b.rc);

  // K = 48 in three partial sums: start, middle, finish.
  guard();
  int32_t full[2][5];
  matrix_inputs(2, 48, full);
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 5; ++j) want(kDst + i * 5 + j, u8(full[i][j]));
  }
  tpu_tensor part_a[3] = {};
  tpu_tensor part_b[3] = {};
  tpu_tensor acc{};
  tpu_tensor low{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  for (size_t k = 0; k < 3; ++k) {
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 16, 16, &part_a[k]));
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 16, 5, 5, &part_b[k]));
    b(tpu_load_matrix(&g_ctx, part_a[k], kSrc + 16 * k, 48));
    b(tpu_load_matrix(&g_ctx, part_b[k], kAux + 80 * k, 5));
  }
  b(tpu_alloc_matrix(&g_ctx, TPU_I32, 2, 5, 5, &acc));
  b(tpu_alias(&g_ctx, acc, TPU_I8, &low));
  const tpu_ps32 phase[3] = {TPU_PS32_START, TPU_PS32_MIDDLE, TPU_PS32_FINISH};
  for (size_t k = 0; k < 3; ++k) {
    tpu_output ps{};
    ps.ps32 = phase[k];
    b(tpu_matmul_ex(&g_ctx, k < 2 ? acc : low, part_a[k], part_b[k], &ps));
  }
  b(tpu_store(&g_ctx, kDst, low));
  run_batch("matmul K = 48 in 3 partial sums", b.rc);

  // Eight rows, an I16 bias and a right shift by two, with and without
  // ReLU: the rounding shows on both signs.
  guard();
  int32_t sums[8][5];
  matrix_inputs(8, 20, sums);
  const int32_t lift[5] = {-30, -7, 1, 9, 30};
  for (size_t j = 0; j < 5; ++j) put_planes(kDst + 0x400, 5, j, lift[j]);
  for (size_t i = 0; i < 8; ++i) {
    for (size_t j = 0; j < 5; ++j) {
      const int32_t pre = sums[i][j] + lift[j];
      g_pre[i * 5 + j] = Shifted{pre, 2};
      const int32_t v = rounded(pre, 2, kHalfUp);
      want(kDst + i * 5 + j, u8(std::max(0, v)));
      want(kDst + 0x100 + i * 5 + j, u8(v));
    }
  }
  tpu_tensor e[2] = {};
  tpu_output lifted{};
  lifted.relu = true;
  lifted.has_bias = true;
  lifted.shift = 2;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  for (auto& t : e) b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, 5, 5, &t));
  b(tpu_alloc_matrix(&g_ctx, TPU_I16, 1, 5, 5, &bv));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_load(&g_ctx, bv, kDst + 0x400));
  lifted.bias = bv;
  b(tpu_matmul_ex(&g_ctx, e[0], a, m, &lifted));
  lifted.relu = false;
  b(tpu_matmul_ex(&g_ctx, e[1], a, m, &lifted));
  b(tpu_store(&g_ctx, kDst, e[0]));
  b(tpu_store(&g_ctx, kDst + 0x100, e[1]));
  if (!run_batch("matmul + bias >> 2, ReLU and not", b.rc)) {
    rounding_misses("with ReLU", kDst, 0, 40, true);
    rounding_misses("without", kDst + 0x100, 0, 40, false);
  }
}

// ---- Convolution and pooling ------------------------------------------------

// A convolution, its results worked out here: the input at kSrc, weights
// packed (1, OC, KH*KW, IC) at kAux (one filter a channel, (1, C, KH, KW),
// when depthwise), the bias at kDst + 0x4000 and the results at kDst.  I8
// data runs from -3 to 3 and weights from -2 to 2; U8 adds 3 to the data, 2
// to the weights and 6 to the bias; BF16 holds the I8 values.  Every sum
// stays within the result's range after its shift.
struct ConvCase {
  const char* name;
  uint32_t ic, ih, iw, oc;
  tpu_conv_params p;
  bool depthwise;
  bool bias;
  uint32_t shift;
  bool relu;
  tpu_dtype type;  // the input's, the weights' and the result's
  uint32_t n;      // batches
};

int32_t conv_x(size_t c, size_t h, size_t w) {
  return static_cast<int32_t>((c * 11U + h * 7U + w * 3U) % 7U) - 3;
}
int32_t conv_w(size_t oc, size_t ky, size_t kx, size_t ic) {
  return static_cast<int32_t>((oc * 5U + ky * 3U + kx * 2U + ic * 7U + 1U) %
                              5U) -
         2;
}
int32_t conv_bias(size_t oc) {
  return static_cast<int32_t>((oc * 7U) % 13U) - 6;
}
// A case's values: batch n reads as channels three on.
int32_t case_x(const ConvCase& k, size_t n, size_t c, size_t h, size_t w) {
  return conv_x(c + 3U * n, h, w) + (k.type == TPU_U8 ? 3 : 0);
}
int32_t case_w(const ConvCase& k, size_t oc, size_t ky, size_t kx, size_t ic) {
  return conv_w(oc, ky, kx, ic) + (k.type == TPU_U8 ? 2 : 0);
}
int32_t case_bias(const ConvCase& k, size_t oc) {
  return conv_bias(oc) + (k.type == TPU_U8 ? 6 : 0);
}
// Element i of a case's tensor at base: a byte, or BF16.
void put_case(const ConvCase& k, size_t base, size_t i, int32_t v) {
  if (k.type == TPU_BF16) {
    put16(base + 2U * i, bf16(v));
  } else {
    put(base + i, u8(v));
  }
}

void conv_case(const ConvCase& k) {
  const tpu_conv_params& p = k.p;
  const uint32_t oh =
      (k.ih + p.top + p.bottom - ((p.kh - 1U) * p.dilation_y + 1U)) / p.step_y +
      1U;
  const uint32_t ow =
      (k.iw + p.left + p.right - ((p.kw - 1U) * p.dilation_x + 1U)) / p.step_x +
      1U;
  const bool bf = k.type == TPU_BF16;
  guard();
  for (size_t n = 0; n < k.n; ++n) {
    for (size_t c = 0; c < k.ic; ++c) {
      for (size_t h = 0; h < k.ih; ++h) {
        for (size_t w = 0; w < k.iw; ++w)
          put_case(k, kSrc, ((n * k.ic + c) * k.ih + h) * k.iw + w,
                   case_x(k, n, c, h, w));
      }
    }
  }
  for (size_t oc = 0; oc < k.oc; ++oc) {
    for (size_t ky = 0; ky < p.kh; ++ky) {
      for (size_t kx = 0; kx < p.kw; ++kx) {
        const size_t tap = (oc * p.kh + ky) * p.kw + kx;
        if (k.depthwise) {
          put_case(k, kAux, tap, case_w(k, oc, ky, kx, oc));
        } else {
          for (size_t ic = 0; ic < k.ic; ++ic)
            put_case(k, kAux, tap * k.ic + ic, case_w(k, oc, ky, kx, ic));
        }
      }
    }
    if (k.bias) put_planes(kDst + 0x4000, k.oc, oc, case_bias(k, oc));
  }
  const auto shift = static_cast<int32_t>(k.shift);
  const int32_t lo = k.type == TPU_U8 ? 0 : -128;
  const int32_t hi = k.type == TPU_U8 ? 255 : 127;
  size_t at = 0;
  for (size_t n = 0; n < k.n; ++n) {
    for (size_t oc = 0; oc < k.oc; ++oc) {
      for (uint32_t oy = 0; oy < oh; ++oy) {
        for (uint32_t ox = 0; ox < ow; ++ox) {
          int32_t acc = k.bias ? case_bias(k, oc) : 0;
          for (uint32_t ky = 0; ky < p.kh; ++ky) {
            for (uint32_t kx = 0; kx < p.kw; ++kx) {
              const int32_t iy =
                  static_cast<int32_t>(oy * p.step_y + ky * p.dilation_y) -
                  static_cast<int32_t>(p.top);
              const int32_t ix =
                  static_cast<int32_t>(ox * p.step_x + kx * p.dilation_x) -
                  static_cast<int32_t>(p.left);
              if (iy < 0 || ix < 0 || iy >= static_cast<int32_t>(k.ih) ||
                  ix >= static_cast<int32_t>(k.iw))
                continue;
              const auto y = static_cast<size_t>(iy);
              const auto x = static_cast<size_t>(ix);
              if (k.depthwise) {
                acc += case_x(k, n, oc, y, x) * case_w(k, oc, ky, kx, oc);
              } else {
                for (size_t ic = 0; ic < k.ic; ++ic)
                  acc += case_x(k, n, ic, y, x) * case_w(k, oc, ky, kx, ic);
              }
            }
          }
          presum(at, acc, shift);
          int32_t v = rounded(acc, shift, kHalfUp);
          if (k.relu) v = std::max(0, v);
          if (bf) {
            want16(kDst + 2U * at, bf16(v));
          } else {
            want(kDst + at, u8(std::min(hi, std::max(lo, v))));
          }
          ++at;
        }
      }
    }
  }
  tpu_tensor x{};
  tpu_tensor w{};
  tpu_tensor y{};
  tpu_tensor bv{};
  tpu_output o{};
  o.shift = k.shift;
  o.relu = k.relu;
  o.has_bias = k.bias;
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, k.type, tpu_shape{k.n, k.ic, k.ih, k.iw}, &x));
  b(tpu_alloc_packed(&g_ctx, k.type,
                     k.depthwise ? tpu_shape{1, k.oc, p.kh, p.kw}
                                 : tpu_shape{1, k.oc, p.kh * p.kw, k.ic},
                     &w));
  b(tpu_alloc(&g_ctx, k.type, tpu_shape{k.n, k.oc, oh, ow}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, w, kAux));
  if (k.bias) {
    b(tpu_alloc_packed(&g_ctx, TPU_I16, tpu_shape{1, k.oc, 1, 1}, &bv));
    b(tpu_load(&g_ctx, bv, kDst + 0x4000));
    o.bias = bv;
  }
  b(k.depthwise ? tpu_depthwise_conv_ex(&g_ctx, y, x, w, &p, &o)
                : tpu_conv2d_ex(&g_ctx, y, x, w, &p, &o));
  b(tpu_store(&g_ctx, kDst, y));
  if (!run_batch(k.name, b.rc) && b.rc == TPU_OK) {
    if (k.shift != 0U) rounding_misses(k.name, kDst, 0, at, k.relu);
    dump(k.name, kDst, std::min<size_t>(at * (bf ? 2U : 1U), 64U));
  }
}

void convolutions() {
  if (!init(0)) return;
  // The original driver's example: eight channels, taps 1 2 1.
  guard();
  for (size_t c = 0; c < 8; ++c) {
    for (size_t i = 0; i < 8; ++i)
      put(kSrc + c * 8 + i, static_cast<uint8_t>(c + i));
    for (size_t k = 0; k < 3; ++k) {
      for (size_t ic = 0; ic < 8; ++ic) {
        put(kAux + (3 * c + k) * 8 + ic,
            static_cast<uint8_t>(ic == c ? (k == 1 ? 2 : 1) : 0));
      }
    }
    for (size_t i = 0; i < 6; ++i)
      want(kDst + c * 6 + i, static_cast<uint8_t>(4U * (c + i + 1U)));
  }
  tpu_tensor x{};
  tpu_tensor w{};
  tpu_tensor y{};
  const tpu_conv_params taps{1, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 1, 8}, &x));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 3, 8}, &w));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 1, 6}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, w, kAux));
  b(tpu_conv1d(&g_ctx, y, x, w, &taps));
  b(tpu_store(&g_ctx, kDst, y));
  run_batch("conv1d 8 channels, 3 taps", b.rc);

  // conv2d (1,3,5,5) by 4 filters of 3x3: unpadded, then padded with steps.
  for (int padded = 0; padded < 2; ++padded) {
    guard();
    auto xv = [](size_t c, size_t h, size_t ww) {
      return static_cast<int32_t>((c * 25U + h * 5U + ww) % 5U) - 2;
    };
    auto wv = [](size_t oc, size_t k, size_t ic) {
      return static_cast<int32_t>((oc * 27U + k * 3U + ic) % 5U) - 2;
    };
    for (size_t c = 0; c < 3; ++c) {
      for (size_t i = 0; i < 25; ++i)
        put(kSrc + c * 25 + i, u8(xv(c, i / 5, i % 5)));
    }
    for (size_t oc = 0; oc < 4; ++oc) {
      for (size_t k = 0; k < 9; ++k) {
        for (size_t ic = 0; ic < 3; ++ic)
          put(kAux + (oc * 9 + k) * 3 + ic, u8(wv(oc, k, ic)));
      }
    }
    const int32_t step = padded != 0 ? 2 : 1;
    const int32_t pad = padded;
    for (size_t oc = 0; oc < 4; ++oc) {
      for (int32_t oy = 0; oy < 3; ++oy) {
        for (int32_t ox = 0; ox < 3; ++ox) {
          int32_t acc = 0;
          for (int32_t ky = 0; ky < 3; ++ky) {
            for (int32_t kx = 0; kx < 3; ++kx) {
              const int32_t iy = oy * step + ky - pad;
              const int32_t ix = ox * step + kx - pad;
              if (iy < 0 || iy > 4 || ix < 0 || ix > 4) continue;
              for (size_t ic = 0; ic < 3; ++ic) {
                acc +=
                    xv(ic, static_cast<size_t>(iy), static_cast<size_t>(ix)) *
                    wv(oc,
                       static_cast<size_t>(ky) * 3U + static_cast<size_t>(kx),
                       ic);
              }
            }
          }
          want(kDst + oc * 9 + static_cast<size_t>(oy * 3 + ox), u8(acc));
        }
      }
    }
    const uint32_t s = static_cast<uint32_t>(step);
    const uint32_t p = static_cast<uint32_t>(pad);
    const tpu_conv_params cp{3, 3, s, s, 1, 1, p, p, p, p};
    b = Build{};
    b(tpu_begin(&g_ctx));
    b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 3, 5, 5}, &x));
    b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 4, 9, 3}, &w));
    b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 4, 3, 3}, &y));
    b(tpu_load(&g_ctx, x, kSrc));
    b(tpu_load(&g_ctx, w, kAux));
    b(tpu_conv2d(&g_ctx, y, x, w, &cp));
    b(tpu_store(&g_ctx, kDst, y));
    run_batch(padded != 0 ? "conv2d 3x3, padding 1, step 2" : "conv2d 3x3",
              b.rc);
  }

  // Depthwise (1,8,5,5) by 3x3.
  guard();
  auto dv = [](size_t c, size_t i) {
    return static_cast<int32_t>((c * 3U + i * 7U) % 5U) - 2;
  };
  auto fv = [](size_t c, size_t i) {
    return static_cast<int32_t>((c * 5U + i * 2U + 1U) % 5U) - 2;
  };
  for (size_t c = 0; c < 8; ++c) {
    for (size_t i = 0; i < 25; ++i) put(kSrc + c * 25 + i, u8(dv(c, i)));
    for (size_t i = 0; i < 9; ++i) put(kAux + c * 9 + i, u8(fv(c, i)));
    for (size_t oy = 0; oy < 3; ++oy) {
      for (size_t ox = 0; ox < 3; ++ox) {
        int32_t acc = 0;
        for (size_t ky = 0; ky < 3; ++ky) {
          for (size_t kx = 0; kx < 3; ++kx) {
            acc += dv(c, (oy + ky) * 5 + ox + kx) * fv(c, ky * 3 + kx);
          }
        }
        want(kDst + c * 9 + oy * 3 + ox, u8(acc));
      }
    }
  }
  const tpu_conv_params dp{3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 5, 5}, &x));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 3, 3}, &w));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 3, 3}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, w, kAux));
  b(tpu_depthwise_conv(&g_ctx, y, x, w, &dp));
  b(tpu_store(&g_ctx, kDst, y));
  run_batch("depthwise 8 channels, 3x3", b.rc);

  // Asymmetric kernels, strides, padding, and dilation; output options;
  // multi-channel lanes (12-20 channels with aligned inputs, packed weights,
  // and packed biases); multi-batch and wider spatial shapes.
  // Params: kh, kw, step_y/x, dilation_y/x, pad top/bottom/left/right.
  const tpu_conv_params k3{3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  const ConvCase cases[] = {
      {"conv2d 2x3, step y1 x2, pad 1 0 0 2", 2, 5, 7, 3,
       tpu_conv_params{2, 3, 1, 2, 1, 1, 1, 0, 0, 2}, false, false, 0, false,
       TPU_I8, 1},
      {"conv2d 3x3, dilation y1 x2", 2, 5, 7, 2,
       tpu_conv_params{3, 3, 1, 1, 1, 2, 0, 0, 0, 0}, false, false, 0, false,
       TPU_I8, 1},
      {"depthwise 2x3, y2 x1, pad 0 1 2 0, dil y2", 8, 6, 7, 8,
       tpu_conv_params{2, 3, 2, 1, 2, 1, 0, 1, 2, 0}, true, false, 0, false,
       TPU_I8, 1},
      {"conv2d + bias >> 2", 3, 5, 5, 4, k3, false, true, 2, false, TPU_I8, 1},
      {"conv2d + bias, ReLU >> 2", 3, 5, 5, 4, k3, false, true, 2, true, TPU_I8,
       1},
      {"depthwise + bias >> 1", 8, 5, 5, 8, k3, true, true, 1, false, TPU_I8,
       1},
      {"depthwise + bias, ReLU >> 1", 8, 5, 5, 8, k3, true, true, 1, true,
       TPU_I8, 1},
      {"conv2d 12 to 20 channels + bias >> 2", 12, 5, 5, 20, k3, false, true, 2,
       false, TPU_I8, 1},
      {"depthwise 20 channels + bias >> 1", 20, 5, 5, 20, k3, true, true, 1,
       false, TPU_I8, 1},
      {"conv2d N2, 12 to 20 channels + bias >> 2", 12, 5, 5, 20, k3, false,
       true, 2, false, TPU_I8, 2},
      {"depthwise N2, 20 channels + bias >> 1", 20, 5, 5, 20, k3, true, true, 1,
       false, TPU_I8, 2},
      {"conv2d 4x12x20 by 3x3 >> 2", 4, 12, 20, 6, k3, false, false, 2, false,
       TPU_I8, 1},
  };
  for (const ConvCase& k : cases) conv_case(k);
}

// I8 over 2x3 windows whose steps and padding differ by axis: the maximum,
// and the average times -2 shifted right by two.  Past eight channels a
// lane holds several, 48 bytes apart; batches follow one another.
void pool_i8(const char* name, size_t channels, size_t batches) {
  guard();
  auto pv = [](size_t c, size_t h, size_t w) {
    return static_cast<int32_t>((c * 13U + h * 5U + w * 3U) % 41U) - 20;
  };
  // kh, kw, steps y x, padding top, bottom, left, right
  const tpu_pool_params skew{2, 3, 1, 2, 1, 0, 0, 2};
  const size_t planes = channels * batches;  // (n, c) in DDR order
  for (size_t c = 0; c < planes; ++c) {
    for (size_t h = 0; h < 5; ++h) {
      for (size_t w = 0; w < 7; ++w)
        put(kSrc + (c * 5 + h) * 7 + w, u8(pv(c, h, w)));
    }
    for (int32_t oy = 0; oy < 5; ++oy) {
      for (int32_t ox = 0; ox < 4; ++ox) {
        int32_t hi = -128;
        int32_t total = 0;
        for (int32_t ky = 0; ky < 2; ++ky) {
          for (int32_t kx = 0; kx < 3; ++kx) {
            const int32_t iy = oy + ky - 1;  // step 1, top 1
            const int32_t ix = ox * 2 + kx;  // step 2, left 0
            if (iy < 0 || iy > 4 || ix > 6) continue;
            const int32_t v =
                pv(c, static_cast<size_t>(iy), static_cast<size_t>(ix));
            hi = std::max(hi, v);
            total += v;
          }
        }
        const size_t at = c * 20 + static_cast<size_t>(oy * 4 + ox);
        want(kDst + at, u8(hi));
        presum(at, -2 * total, 2);
        want(kDst + 0x400 + at, u8(rounded(-2 * total, 2, kHalfUp)));
      }
    }
  }
  tpu_output fourth{};
  fourth.shift = 2;
  tpu_tensor sx{};
  tpu_tensor sy[2] = {};
  const auto c = static_cast<uint32_t>(channels);
  const auto n = static_cast<uint32_t>(batches);
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{n, c, 5, 7}, &sx));
  for (auto& t : sy) b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{n, c, 5, 4}, &t));
  b(tpu_load(&g_ctx, sx, kSrc));
  b(tpu_pool_max(&g_ctx, sy[0], sx, &skew));
  b(tpu_pool_avg(&g_ctx, sy[1], sx, &skew, 0xfe, &fourth));
  b(tpu_store(&g_ctx, kDst, sy[0]));
  b(tpu_store(&g_ctx, kDst + 0x400, sy[1]));
  if (!run_batch(name, b.rc))
    rounding_misses("pool I8 avg x-2", kDst + 0x400, 0, planes * 20U, false);
}

void pooling() {
  if (!init(0)) return;
  auto xv = [](size_t c, size_t h, size_t w) {
    return (static_cast<int32_t>(((c * 16U + h * 4U + w) * 7U) % 31U) - 15) * 4;
  };
  guard();
  for (size_t c = 0; c < 8; ++c) {
    for (size_t i = 0; i < 16; ++i)
      put(kSrc + c * 16 + i, u8(xv(c, i / 4, i % 4)));
    for (size_t oy = 0; oy < 2; ++oy) {
      for (size_t ox = 0; ox < 2; ++ox) {
        int32_t hi = -128;
        int32_t lo = 127;
        int32_t total = 0;
        for (size_t k = 0; k < 4; ++k) {
          const int32_t v = xv(c, oy * 2 + k / 2, ox * 2 + k % 2);
          hi = std::max(hi, v);
          lo = std::min(lo, v);
          total += v;
        }
        const size_t at = c * 4 + oy * 2 + ox;
        want(kDst + at, u8(hi));
        want(kDst + 0x100 + at, u8(lo));
        want(kDst + 0x200 + at, u8(total / 4));  // exact: multiples of 16
      }
    }
    // 3x3, step 1, padding 1: the padding never wins.
    for (int32_t oy = 0; oy < 4; ++oy) {
      for (int32_t ox = 0; ox < 4; ++ox) {
        int32_t hi = -128;
        for (int32_t ky = -1; ky <= 1; ++ky) {
          for (int32_t kx = -1; kx <= 1; ++kx) {
            const int32_t iy = oy + ky;
            const int32_t ix = ox + kx;
            if (iy < 0 || iy > 3 || ix < 0 || ix > 3) continue;
            hi = std::max(
                hi, xv(c, static_cast<size_t>(iy), static_cast<size_t>(ix)));
          }
        }
        want(kDst + 0x300 + c * 16 + static_cast<size_t>(oy * 4 + ox), u8(hi));
      }
    }
  }
  const tpu_pool_params two{2, 2, 2, 2, 0, 0, 0, 0};
  const tpu_pool_params three{3, 3, 1, 1, 1, 1, 1, 1};
  tpu_output quarter{};
  quarter.shift = 2;
  tpu_tensor x{};
  tpu_tensor y[3] = {};
  tpu_tensor same{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 4, 4}, &x));
  for (auto& t : y) b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 2, 2}, &t));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 4, 4}, &same));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_pool_max(&g_ctx, y[0], x, &two));
  b(tpu_pool_min(&g_ctx, y[1], x, &two));
  b(tpu_pool_avg(&g_ctx, y[2], x, &two, 1, &quarter));
  b(tpu_pool_max(&g_ctx, same, x, &three));
  for (size_t i = 0; i < 3; ++i) b(tpu_store(&g_ctx, kDst + 0x100 * i, y[i]));
  b(tpu_store(&g_ctx, kDst + 0x300, same));
  run_batch("pool max, min, avg 2x2; max 3x3 pad", b.rc);

  // U8: maximum and minimum over padded 3x3 windows, where a signed padding
  // value would win; the 2x2 average times three, shifted right by three.
  guard();
  for (size_t c = 0; c < 8; ++c) {
    for (size_t i = 0; i < 16; ++i) {
      put(kSrc + c * 16 + i,
          static_cast<uint8_t>(((c * 16U + i) * 37U) & 0xffU));
      put(kAux + c * 16 + i, static_cast<uint8_t>(((c * 16U + i) * 29U) % 81U));
    }
    for (int32_t oy = 0; oy < 4; ++oy) {
      for (int32_t ox = 0; ox < 4; ++ox) {
        uint8_t hi = 0;
        uint8_t lo = 0xff;
        for (int32_t ky = -1; ky <= 1; ++ky) {
          for (int32_t kx = -1; kx <= 1; ++kx) {
            const int32_t iy = oy + ky;
            const int32_t ix = ox + kx;
            if (iy < 0 || iy > 3 || ix < 0 || ix > 3) continue;
            const uint8_t v =
                g_data[kSrc + c * 16 + static_cast<size_t>(iy * 4 + ix)];
            hi = std::max(hi, v);
            lo = std::min(lo, v);
          }
        }
        const size_t at = c * 16 + static_cast<size_t>(oy * 4 + ox);
        want(kDst + at, hi);
        want(kDst + 0x100 + at, lo);
      }
    }
    for (size_t oy = 0; oy < 2; ++oy) {
      for (size_t ox = 0; ox < 2; ++ox) {
        int32_t total = 0;
        for (size_t k = 0; k < 4; ++k)
          total +=
              g_data[kAux + c * 16 + (oy * 2 + k / 2) * 4 + ox * 2 + k % 2];
        const size_t at = c * 4 + oy * 2 + ox;
        g_pre[at] = Shifted{3 * total, 3};
        want(kDst + 0x200 + at, u8(rounded(3 * total, 3, kHalfUp)));
      }
    }
  }
  const tpu_pool_params padded{3, 3, 1, 1, 1, 1, 1, 1};
  tpu_output eighth{};
  eighth.shift = 3;
  tpu_tensor ux{};
  tpu_tensor uv{};
  tpu_tensor uy[3] = {};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 4, 4}, &ux));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 4, 4}, &uv));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 4, 4}, &uy[0]));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 4, 4}, &uy[1]));
  b(tpu_alloc(&g_ctx, TPU_U8, tpu_shape{1, 8, 2, 2}, &uy[2]));
  b(tpu_load(&g_ctx, ux, kSrc));
  b(tpu_load(&g_ctx, uv, kAux));
  b(tpu_pool_max(&g_ctx, uy[0], ux, &padded));
  b(tpu_pool_min(&g_ctx, uy[1], ux, &padded));
  b(tpu_pool_avg(&g_ctx, uy[2], uv, &two, 3, &eighth));
  for (size_t i = 0; i < 3; ++i) b(tpu_store(&g_ctx, kDst + 0x100 * i, uy[i]));
  if (!run_batch("pool U8 max, min 3x3 pad; avg x3 >> 3", b.rc))
    rounding_misses("pool U8 avg", kDst + 0x200, 0, 32, false);

  pool_i8("pool I8 2x3, step y1 x2, pad 1 0 0 2", 8, 1);
  pool_i8("pool I8 20 channels, same windows", 20, 1);
}

// ---- Wider shapes -----------------------------------------------------------

// Element-wise commands over two batches of 20 channels (three on some
// lanes) of 3 x 7: I16 add, I8 maximum, U8 product to U16.
void wide_vectors() {
  constexpr size_t kN = 840;
  guard();
  for (size_t i = 0; i < kN; ++i) {
    const int32_t p = static_cast<int32_t>((i * 37U) % 2001U) - 1000;
    const int32_t q = static_cast<int32_t>((i * 53U) % 1001U) - 500;
    put_planes(kSrc, kN, i, p);
    put_planes(kAux, kN, i, q);
    want_planes(kDst, kN, i, p + q);
    const auto a = static_cast<uint8_t>((i * 37U) & 0xffU);
    const auto b = static_cast<uint8_t>((i * 91U + 7U) & 0xffU);
    put(kSrc + 0x800 + i, a);
    put(kAux + 0x800 + i, b);
    want(kDst + 0x800 + i, u8(std::max(s8(a), s8(b))));
    const auto c = static_cast<uint8_t>((i * 13U) & 0xffU);
    const auto d = static_cast<uint8_t>((i * 29U + 3U) & 0xffU);
    put(kSrc + 0xc00 + i, c);
    put(kAux + 0xc00 + i, d);
    want_planes(kDst + 0xc00, kN, i, c * d);
  }
  const tpu_shape s{2, 20, 3, 7};
  tpu_tensor t[9] = {};
  const tpu_dtype types[9] = {TPU_I16, TPU_I16, TPU_I16, TPU_I8, TPU_I8,
                              TPU_I8,  TPU_U8,  TPU_U8,  TPU_U16};
  Build b;
  b(tpu_begin(&g_ctx));
  for (size_t i = 0; i < 9; ++i) b(tpu_alloc(&g_ctx, types[i], s, &t[i]));
  b(tpu_load(&g_ctx, t[0], kSrc));
  b(tpu_load(&g_ctx, t[1], kAux));
  b(tpu_load(&g_ctx, t[3], kSrc + 0x800));
  b(tpu_load(&g_ctx, t[4], kAux + 0x800));
  b(tpu_load(&g_ctx, t[6], kSrc + 0xc00));
  b(tpu_load(&g_ctx, t[7], kAux + 0xc00));
  b(tpu_vector_add(&g_ctx, t[2], t[0], t[1]));
  b(tpu_vector_max(&g_ctx, t[5], t[3], t[4]));
  b(tpu_vector_mul(&g_ctx, t[8], t[6], t[7]));
  b(tpu_store(&g_ctx, kDst, t[2]));
  b(tpu_store(&g_ctx, kDst + 0x800, t[5]));
  b(tpu_store(&g_ctx, kDst + 0xc00, t[8]));
  if (!run_batch("vectors (2,20,3,7): add, max, mul", b.rc) && b.rc == TPU_OK)
    dump("vectors (2,20,3,7)", kDst, 64);
}

// Global average pooling: 6 x 6 to 1 x 1, the sum times 7 shifted right by
// eight.
void pool_global() {
  guard();
  for (size_t c = 0; c < 8; ++c) {
    int32_t total = 0;
    for (size_t i = 0; i < 36; ++i) {
      const int32_t v = static_cast<int32_t>(((c * 36U + i) * 7U) % 41U) - 20;
      put(kSrc + c * 36 + i, u8(v));
      total += v;
    }
    presum(c, 7 * total, 8);
    want(kDst + c, u8(rounded(7 * total, 8, kHalfUp)));
  }
  const tpu_pool_params all{6, 6, 1, 1, 0, 0, 0, 0};
  tpu_output o{};
  o.shift = 8;
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 6, 6}, &x));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 1, 1}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_pool_avg(&g_ctx, y, x, &all, 7, &o));
  b(tpu_store(&g_ctx, kDst, y));
  if (!run_batch("pool I8 6x6 to 1x1, avg x7 >> 8", b.rc))
    rounding_misses("pool 6x6", kDst, 0, 8, false);
}

// BF16 2 x 20 by 20 x 5: the left matrix in tiles of eight, eight and four.
void matmul_bf16_tiled() {
  guard();
  for (size_t i = 0; i < 2; ++i) {
    for (size_t k = 0; k < 20; ++k)
      put16(kSrc + 2U * (i * 20 + k), bf16(value_a(i, k)));
  }
  for (size_t k = 0; k < 20; ++k) {
    for (size_t j = 0; j < 5; ++j)
      put16(kAux + 2U * (k * 5 + j), bf16(value_b(k, j)));
  }
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 5; ++j) {
      int32_t acc = 0;
      for (size_t k = 0; k < 20; ++k) acc += value_a(i, k) * value_b(k, j);
      want16(kDst + 2U * (i * 5 + j), bf16(acc));
    }
  }
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 2, 5, 5, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_bf16(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  if (!run_batch("matmul BF16 2x20 . 20x5, tiled", b.rc) && b.rc == TPU_OK)
    dump("matmul BF16 tiled", kDst, 20);
}

void wider_shapes() {
  if (!init(0)) return;
  wide_vectors();
  pool_i8("pool I8 N2, 20 channels, same windows", 20, 2);
  pool_global();
  matmul_bf16_tiled();
}

// ---- Extended vector, convolution, pooling, and matmul coverage -------------

const tpu_shape kVec{1, 8, 1, 16};    // 128 elements, one channel a lane
constexpr tpu_dtype kNone = TPU_I32;  // no second operand

int32_t as_int(size_t i) { return static_cast<int32_t>(i); }
// Bytes over the whole range, in two unrelated orders (unsigned).
int32_t byte_a(size_t i) { return as_int((i * 37U) & 0xffU); }
int32_t byte_b(size_t i) { return as_int((i * 91U + 7U) & 0xffU); }
int32_t signed_a(size_t i) { return s8(u8(byte_a(i))); }
int32_t signed_b(size_t i) { return s8(u8(byte_b(i))); }

// Element i of a (1, 8, 1, 16) tensor of type t at base: a byte, BF16 bits,
// or a low byte with its high byte a plane (128 bytes) on.
void put_as(size_t base, tpu_dtype t, size_t i, int32_t v) {
  if (t == TPU_BF16) {
    put16(base + 2U * i, static_cast<uint32_t>(v));
  } else if (t == TPU_U16 || t == TPU_I16) {
    put_planes(base, 128, i, v);
  } else {
    put(base + i, u8(v));
  }
}
void want_as(size_t base, tpu_dtype t, size_t i, int32_t v) {
  if (t == TPU_BF16) {
    want16(base + 2U * i, static_cast<uint32_t>(v));
  } else if (t == TPU_U16 || t == TPU_I16) {
    want_planes(base, 128, i, v);
  } else {
    want(base + i, u8(v));
  }
}

struct Element {
  int32_t a, b, r;  // BF16 as its bits
};

// Inputs at kSrc (a) and kAux (b) and results at kDst, element by element;
// f may put more.
template <typename F>
void elements(tpu_dtype ta, tpu_dtype tb, tpu_dtype tr, F f) {
  guard();
  for (size_t i = 0; i < 128; ++i) {
    const Element e = f(i);
    put_as(kSrc, ta, i, e.a);
    if (tb != kNone) put_as(kAux, tb, i, e.b);
    want_as(kDst, tr, i, e.r);
  }
}

// One command, op(a, b, r), on (1, 8, 1, 16) operands loaded from kSrc (a)
// and kAux (b, unless kNone); its result is stored at kDst, and loaded first
// from kSrc + 0x400 when the command accumulates.
template <typename Op>
int vector_job(tpu_dtype ta, tpu_dtype tb, tpu_dtype tr, Op op,
               bool accumulates = false) {
  tpu_tensor a{};
  tpu_tensor b{};
  tpu_tensor r{};
  Build bb;
  bb(tpu_begin(&g_ctx));
  bb(tpu_alloc(&g_ctx, ta, kVec, &a));
  if (tb != kNone) bb(tpu_alloc(&g_ctx, tb, kVec, &b));
  bb(tpu_alloc(&g_ctx, tr, kVec, &r));
  bb(tpu_load(&g_ctx, a, kSrc));
  if (tb != kNone) bb(tpu_load(&g_ctx, b, kAux));
  if (accumulates) bb(tpu_load(&g_ctx, r, kSrc + 0x400));
  if (bb.rc == TPU_OK) bb(op(a, b, r));
  bb(tpu_store(&g_ctx, kDst, r));
  return bb.rc;
}

// A one-command check: on a failure the first bytes of the result, and
// how each rounding fares if it shifts (shift: the plane, or 0 for bytes).
bool check(const char* name, int build, size_t bytes, int shifted = -1,
           bool relu = false) {
  if (run_batch(name, build)) return true;
  if (build != TPU_OK) return false;
  if (shifted >= 0)
    rounding_misses(name, kDst, static_cast<size_t>(shifted), 128, relu);
  dump(name, kDst, std::min<size_t>(bytes, 64U));
  return false;
}

int op_copy(tpu_tensor a, tpu_tensor /*b*/, tpu_tensor r) {
  return tpu_vector_copy(&g_ctx, r, a);
}
int op_and(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_and(&g_ctx, r, a, b);
}
int op_or(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_or(&g_ctx, r, a, b);
}
int op_xor(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_xor(&g_ctx, r, a, b);
}
int op_ge(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_ge(&g_ctx, r, a, b);
}
int op_max(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_max(&g_ctx, r, a, b);
}
int op_min(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_min(&g_ctx, r, a, b);
}
int op_add(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_add(&g_ctx, r, a, b);
}
int op_sub(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_sub(&g_ctx, r, a, b);
}
int op_mul(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_mul(&g_ctx, r, a, b);
}
int op_mac(tpu_tensor a, tpu_tensor b, tpu_tensor r) {
  return tpu_vector_mac(&g_ctx, r, a, b);
}

// A shifted 16-bit product: MAC into an accumulator zeroed by a product by
// 0, of (1, 8, 1, 16) operands from kSrc and kAux, stored at kDst.
int mac_into_zeros(tpu_dtype ta, tpu_dtype tr, const tpu_output* o) {
  tpu_tensor a{};
  tpu_tensor b{};
  tpu_tensor r{};
  Build bb;
  bb(tpu_begin(&g_ctx));
  bb(tpu_alloc(&g_ctx, ta, kVec, &a));
  bb(tpu_alloc(&g_ctx, ta, kVec, &b));
  bb(tpu_alloc(&g_ctx, tr, kVec, &r));
  bb(tpu_load(&g_ctx, a, kSrc));
  bb(tpu_load(&g_ctx, b, kAux));
  bb(tpu_vector_mul_const(&g_ctx, r, a, 0));
  bb(tpu_vector_mac_ex(&g_ctx, r, a, b, o));
  bb(tpu_store(&g_ctx, kDst, r));
  return bb.rc;
}

// Copy, the bitwise commands and greater-or-equal of I8; maximum and
// minimum of U8, where an unsigned comparison differs from a signed one.
void vector_bytes() {
  elements(TPU_I8, kNone, TPU_I8,
           [](size_t i) { return Element{byte_a(i), 0, byte_a(i)}; });
  check("copy (I8)", vector_job(TPU_I8, kNone, TPU_I8, op_copy), 128);
  elements(TPU_I8, TPU_I8, TPU_I8, [](size_t i) {
    return Element{byte_a(i), byte_b(i), byte_a(i) & byte_b(i)};
  });
  check("and (I8)", vector_job(TPU_I8, TPU_I8, TPU_I8, op_and), 128);
  elements(TPU_I8, TPU_I8, TPU_I8, [](size_t i) {
    return Element{byte_a(i), byte_b(i), byte_a(i) | byte_b(i)};
  });
  check("or (I8)", vector_job(TPU_I8, TPU_I8, TPU_I8, op_or), 128);
  elements(TPU_I8, TPU_I8, TPU_I8, [](size_t i) {
    return Element{byte_a(i), byte_b(i), byte_a(i) ^ byte_b(i)};
  });
  check("xor (I8)", vector_job(TPU_I8, TPU_I8, TPU_I8, op_xor), 128);
  elements(TPU_I8, TPU_I8, TPU_I8, [](size_t i) {
    const int32_t b = i % 8U == 0U ? byte_a(i) : byte_b(i);
    return Element{byte_a(i), b, signed_a(i) >= s8(u8(b)) ? 1 : 0};
  });
  check("ge (I8): 1 and 0", vector_job(TPU_I8, TPU_I8, TPU_I8, op_ge), 128);
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    return Element{byte_a(i), byte_b(i), std::max(byte_a(i), byte_b(i))};
  });
  check("max (U8)", vector_job(TPU_U8, TPU_U8, TPU_U8, op_max), 128);
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    return Element{byte_a(i), byte_b(i), std::min(byte_a(i), byte_b(i))};
  });
  check("min (U8)", vector_job(TPU_U8, TPU_U8, TPU_U8, op_min), 128);
}

// Sums and differences of 16-bit pairs to 16 and 8 bits, all within range.
int32_t small_p(size_t i) { return as_int(i % 100U) - 50; }
int32_t small_q(size_t i) { return as_int((i * 7U) % 60U) - 30; }
int32_t wide_p(size_t i) { return 1000 + 230 * as_int(i); }
int32_t wide_q(size_t i) { return 17 * as_int(i); }

void vector_sums() {
  elements(TPU_I16, TPU_I16, TPU_I8, [](size_t i) {
    return Element{small_p(i), small_q(i), small_p(i) + small_q(i)};
  });
  check("add I16 to I8", vector_job(TPU_I16, TPU_I16, TPU_I8, op_add), 128);
  elements(TPU_I16, TPU_I16, TPU_I16, [](size_t i) {
    return Element{small_p(i), small_q(i), small_p(i) - small_q(i)};
  });
  check("sub I16 to I16", vector_job(TPU_I16, TPU_I16, TPU_I16, op_sub), 64);
  elements(TPU_U16, TPU_U16, TPU_U16, [](size_t i) {
    return Element{wide_p(i), wide_q(i), wide_p(i) + wide_q(i)};
  });
  check("add U16 to U16", vector_job(TPU_U16, TPU_U16, TPU_U16, op_add), 64);
  elements(TPU_U16, TPU_U16, TPU_U16, [](size_t i) {
    return Element{wide_p(i), wide_q(i), wide_p(i) - wide_q(i)};
  });
  check("sub U16 to U16", vector_job(TPU_U16, TPU_U16, TPU_U16, op_sub), 64);
  elements(TPU_U16, TPU_U16, TPU_U8, [](size_t i) {
    return Element{as_int(i), as_int(i / 2U), as_int(i + i / 2U)};
  });
  check("add U16 to U8", vector_job(TPU_U16, TPU_U16, TPU_U8, op_add), 128);
  elements(TPU_U16, TPU_U16, TPU_U8, [](size_t i) {
    return Element{as_int(i), as_int(i / 2U), as_int(i - i / 2U)};
  });
  check("sub U16 to U8", vector_job(TPU_U16, TPU_U16, TPU_U8, op_sub), 128);
  // Unsigned subtraction underflow saturates to the unsigned maximum on SG2002.
  elements(TPU_U16, TPU_U16, TPU_U16, [](size_t i) {
    const int32_t p = as_int((i * 3711U) % 65536U);
    const int32_t q = as_int((i * 4567U + 999U) % 65536U);
    return Element{p, q, p >= q ? p - q : 0xffff};
  });
  check("sub U16 below zero: ffff",
        vector_job(TPU_U16, TPU_U16, TPU_U16, op_sub), 64);
  elements(TPU_U16, TPU_U16, TPU_U8, [](size_t i) {
    const int32_t q = as_int((i * 7U) % 200U);
    return Element{as_int(i), q, as_int(i) >= q ? as_int(i) - q : 0xff};
  });
  check("sub U16 to U8 below zero: ff",
        vector_job(TPU_U16, TPU_U16, TPU_U8, op_sub), 128);
}

// Products: two operands, immediates (the driver widens an I8 immediate's
// sign) and MAC, within range.
void vector_products() {
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    const int32_t a = as_int(i % 16U);
    const int32_t b = as_int((i * 5U) % 16U);
    return Element{a, b, a * b};
  });
  check("mul U8 to U8", vector_job(TPU_U8, TPU_U8, TPU_U8, op_mul), 128);
  elements(TPU_I8, TPU_I8, TPU_I16, [](size_t i) {
    return Element{signed_a(i), signed_b(i), signed_a(i) * signed_b(i)};
  });
  check("mul I8 to I16", vector_job(TPU_I8, TPU_I8, TPU_I16, op_mul), 64);
  elements(TPU_U8, kNone, TPU_U16,
           [](size_t i) { return Element{byte_a(i), 0, 3 * byte_a(i)}; });
  check("mul U8 by 3 to U16",
        vector_job(TPU_U8, kNone, TPU_U16,
                   [](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const(&g_ctx, r, a, 3);
                   }),
        64);
  elements(TPU_I8, kNone, TPU_I8, [](size_t i) {
    const int32_t a = as_int(i % 85U) - 42;
    return Element{a, 0, -3 * a};
  });
  check("mul I8 by -3",
        vector_job(TPU_I8, kNone, TPU_I8,
                   [](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const(&g_ctx, r, a, 0xfd);
                   }),
        128);
  elements(TPU_I8, kNone, TPU_I16,
           [](size_t i) { return Element{signed_a(i), 0, -3 * signed_a(i)}; });
  check("mul I8 by -3 to I16",
        vector_job(TPU_I8, kNone, TPU_I16,
                   [](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const(&g_ctx, r, a, 0xfd);
                   }),
        64);
  elements(TPU_I8, TPU_I8, TPU_I16, [](size_t i) {
    const int32_t acc = as_int((i * 131U) % 20001U) - 10000;
    put_planes(kSrc + 0x400, 128, i, acc);
    return Element{signed_a(i), signed_b(i), acc + signed_a(i) * signed_b(i)};
  });
  check("mac I8 to I16", vector_job(TPU_I8, TPU_I8, TPU_I16, op_mac, true), 64);
}

// Right shifts (rounding half up, as elsewhere) and ReLU on products.
void vector_options() {
  // Widened 16-bit multiply ignores shift/ReLU on hardware; verify MAC into a
  // zeroed accumulator instead (widened mul with shift/ReLU is in refusals()).
  tpu_output o{};
  o.shift = 3;
  elements(TPU_U8, TPU_U8, TPU_U16, [](size_t i) {
    const int32_t p = byte_a(i) * byte_b(i);
    presum(i, p, 3);
    return Element{byte_a(i), byte_b(i), rounded(p, 3, kHalfUp)};
  });
  check("mac U8 to U16 >> 3, into zeros", mac_into_zeros(TPU_U8, TPU_U16, &o),
        64, 128);
  o.shift = 2;
  o.relu = true;
  elements(TPU_I8, TPU_I8, TPU_I16, [](size_t i) {
    const int32_t p = signed_a(i) * signed_b(i);
    presum(i, p, 2);
    return Element{signed_a(i), signed_b(i),
                   std::max(0, rounded(p, 2, kHalfUp))};
  });
  check("mac I8 to I16 >> 2, ReLU, into zeros",
        mac_into_zeros(TPU_I8, TPU_I16, &o), 64, 128, true);
  o.shift = 0;
  elements(TPU_I8, TPU_I8, TPU_I8, [](size_t i) {
    const int32_t f = as_int(i % 23U) - 11;
    const int32_t g = as_int(i % 7U) - 3;
    return Element{f, g, std::max(0, f * g)};
  });
  check("mul I8, ReLU",
        vector_job(TPU_I8, TPU_I8, TPU_I8,
                   [&o](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
                     return tpu_vector_mul_ex(&g_ctx, r, a, b, &o);
                   }),
        128);
  o.relu = false;
  o.shift = 2;
  elements(TPU_U8, kNone, TPU_U8, [](size_t i) {
    presum(i, 5 * as_int(i), 2);
    return Element{as_int(i), 0, rounded(5 * as_int(i), 2, kHalfUp)};
  });
  check("mul U8 by 5 >> 2",
        vector_job(TPU_U8, kNone, TPU_U8,
                   [&o](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const_ex(&g_ctx, r, a, 5, &o);
                   }),
        128, 0);
  o.relu = true;
  elements(TPU_I8, kNone, TPU_I8, [](size_t i) {
    presum(i, -3 * signed_a(i), 2);
    return Element{signed_a(i), 0,
                   std::max(0, rounded(-3 * signed_a(i), 2, kHalfUp))};
  });
  check("mul I8 by -3 >> 2, ReLU",
        vector_job(TPU_I8, kNone, TPU_I8,
                   [&o](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const_ex(&g_ctx, r, a, 0xfd, &o);
                   }),
        128, 0, true);
  o.shift = 0;
  elements(TPU_I8, TPU_I8, TPU_I16, [](size_t i) {
    const int32_t acc = as_int((i * 131U) % 20001U) - 10000;
    put_planes(kSrc + 0x400, 128, i, acc);
    return Element{signed_a(i), signed_b(i),
                   std::max(0, acc + signed_a(i) * signed_b(i))};
  });
  check("mac I8 to I16, ReLU",
        vector_job(
            TPU_I8, TPU_I8, TPU_I16,
            [&o](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
              return tpu_vector_mac_ex(&g_ctx, r, a, b, &o);
            },
            true),
        64);
}

// BF16 values that every command keeps exact and never zero: a in odd
// halves, b in odd quarters, an accumulator in even eighths.
int32_t half_a(size_t i) { return 2 * as_int(i % 8U) - 7; }
int32_t quarter_b(size_t i) { return 2 * as_int((i * 5U) % 7U) - 7; }
int32_t eighth_c(size_t i) { return 2 * as_int((i * 3U) % 9U) - 8; }
int32_t bf_a(size_t i) { return static_cast<int32_t>(bf16_of(half_a(i), -1)); }
int32_t bf_b(size_t i) {
  return static_cast<int32_t>(bf16_of(quarter_b(i), -2));
}
int32_t bf_bits(int32_t m, int32_t e) {
  return static_cast<int32_t>(bf16_of(m, e));
}

void vector_bf16() {
  elements(TPU_BF16, kNone, TPU_BF16,
           [](size_t i) { return Element{bf_a(i), 0, bf_a(i)}; });
  check("copy (BF16)", vector_job(TPU_BF16, kNone, TPU_BF16, op_copy), 64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), bf_b(i), bf_bits(2 * half_a(i) + quarter_b(i), -2)};
  });
  check("add (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_add), 64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), bf_b(i), bf_bits(2 * half_a(i) - quarter_b(i), -2)};
  });
  check("sub (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_sub), 64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), bf_b(i), bf_bits(half_a(i) * quarter_b(i), -3)};
  });
  check("mul (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_mul), 64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), bf_b(i),
                   bf_bits(std::max(2 * half_a(i), quarter_b(i)), -2)};
  });
  check("max (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_max), 64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), bf_b(i),
                   bf_bits(std::min(2 * half_a(i), quarter_b(i)), -2)};
  });
  check("min (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_min), 64);
  elements(TPU_BF16, kNone, TPU_BF16, [](size_t i) {
    return Element{bf_a(i), 0, bf_bits(3 * half_a(i), -3)};
  });
  check("mul (BF16) by 0.75",
        vector_job(TPU_BF16, kNone, TPU_BF16,
                   [](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const(&g_ctx, r, a, bf16_of(3, -2));
                   }),
        64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    put16(kSrc + 0x400 + 2U * i, bf16_of(eighth_c(i), -3));
    return Element{bf_a(i), bf_b(i),
                   bf_bits(eighth_c(i) + half_a(i) * quarter_b(i), -3)};
  });
  check("mac (BF16)", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_mac, true),
        64);
  tpu_output relu{};
  relu.relu = true;
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    const int32_t p = half_a(i) * quarter_b(i);
    return Element{bf_a(i), bf_b(i), p > 0 ? bf_bits(p, -3) : 0};
  });
  check("mul (BF16), ReLU",
        vector_job(TPU_BF16, TPU_BF16, TPU_BF16,
                   [&relu](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
                     return tpu_vector_mul_ex(&g_ctx, r, a, b, &relu);
                   }),
        64);
}

// conv2d of 12 input channels in three partial sums of four: the start and
// the middle into an I32 sum, the finish adding the bias, shifting right by
// three and applying ReLU, into I8.
void conv_partial_sums(tpu_dtype type) {
  guard();
  constexpr size_t kIc = 12;
  constexpr size_t kOc = 8;
  constexpr size_t kPart = 4;
  // U8: the same values made positive, and a shift that keeps them in range.
  const bool bytes = type == TPU_U8;
  const int32_t dx = bytes ? 3 : 0;
  const int32_t dw = bytes ? 2 : 0;
  const int32_t db = bytes ? 6 : 0;
  const int32_t shift = bytes ? 4 : 3;
  for (size_t c = 0; c < kIc; ++c) {
    for (size_t i = 0; i < 25; ++i)
      put(kSrc + c * 25 + i, u8(conv_x(c, i / 5, i % 5) + dx));
  }
  for (size_t part = 0; part < 3; ++part) {
    for (size_t oc = 0; oc < kOc; ++oc) {
      for (size_t tap = 0; tap < 9; ++tap) {
        for (size_t ic = 0; ic < kPart; ++ic) {
          put(kAux + part * 288 + (oc * 9 + tap) * kPart + ic,
              u8(conv_w(oc, tap / 3, tap % 3, part * kPart + ic) + dw));
        }
      }
    }
  }
  for (size_t oc = 0; oc < kOc; ++oc) {
    put_planes(kDst + 0x4000, kOc, oc, conv_bias(oc) + db);
    for (size_t o = 0; o < 9; ++o) {
      int32_t acc = conv_bias(oc) + db;
      for (size_t tap = 0; tap < 9; ++tap) {
        for (size_t ic = 0; ic < kIc; ++ic) {
          acc += (conv_x(ic, o / 3 + tap / 3, o % 3 + tap % 3) + dx) *
                 (conv_w(oc, tap / 3, tap % 3, ic) + dw);
        }
      }
      presum(oc * 9 + o, acc, shift);
      want(kDst + oc * 9 + o, u8(std::max(0, rounded(acc, shift, kHalfUp))));
    }
  }
  const tpu_conv_params k3{3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  tpu_tensor x[3] = {};
  tpu_tensor w[3] = {};
  tpu_tensor acc{};
  tpu_tensor low{};
  tpu_tensor bias{};
  Build b;
  b(tpu_begin(&g_ctx));
  for (size_t part = 0; part < 3; ++part) {
    b(tpu_alloc(&g_ctx, type, tpu_shape{1, kPart, 5, 5}, &x[part]));
    b(tpu_alloc_packed(&g_ctx, type, tpu_shape{1, kOc, 9, kPart}, &w[part]));
    b(tpu_load(&g_ctx, x[part], kSrc + part * kPart * 25));
    b(tpu_load(&g_ctx, w[part], kAux + part * 288));
  }
  b(tpu_alloc_packed(&g_ctx, TPU_I16, tpu_shape{1, kOc, 1, 1}, &bias));
  b(tpu_load(&g_ctx, bias, kDst + 0x4000));
  b(tpu_alloc(&g_ctx, TPU_I32, tpu_shape{1, kOc, 3, 3}, &acc));
  b(tpu_alias(&g_ctx, acc, type, &low));
  const tpu_ps32 phase[3] = {TPU_PS32_START, TPU_PS32_MIDDLE, TPU_PS32_FINISH};
  for (size_t part = 0; part < 3; ++part) {
    tpu_output o{};
    o.ps32 = phase[part];
    if (part == 2) {
      o.shift = static_cast<uint32_t>(shift);
      o.relu = true;
      o.has_bias = true;
      o.bias = bias;
    }
    b(tpu_conv2d_ex(&g_ctx, part < 2 ? acc : low, x[part], w[part], &k3, &o));
  }
  b(tpu_store(&g_ctx, kDst, low));
  if (!run_batch(bytes ? "conv2d U8 12 channels in 3 partial sums"
                       : "conv2d 12 channels in 3 partial sums",
                 b.rc) &&
      b.rc == TPU_OK) {
    rounding_misses("conv partial sums", kDst, 0, 72, true);
    dump("conv partial sums", kDst, 72);
  }
}

void conv_candidates() {
  const tpu_conv_params k3{3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  const ConvCase cases[] = {
      {"conv2d U8 + bias >> 3", 3, 5, 5, 4, k3, false, true, 3, false, TPU_U8,
       1},
      {"depthwise U8 >> 1, ReLU", 8, 5, 5, 8, k3, true, false, 1, true, TPU_U8,
       1},
      {"conv2d U8 N2, 12 to 20 channels + bias >> 4", 12, 5, 5, 20, k3, false,
       true, 4, false, TPU_U8, 2},
      {"conv2d BF16", 3, 5, 5, 4, k3, false, false, 0, false, TPU_BF16, 1},
      {"conv2d BF16, ReLU, pad 1 step 2", 3, 5, 5, 4,
       tpu_conv_params{3, 3, 2, 2, 1, 1, 1, 1, 1, 1}, false, false, 0, true,
       TPU_BF16, 1},
      {"conv2d BF16 N2, 12 to 20 channels", 12, 5, 5, 20, k3, false, false, 0,
       false, TPU_BF16, 2},
      {"depthwise BF16 N2, 20 channels", 20, 5, 5, 20, k3, true, false, 0,
       false, TPU_BF16, 2},
  };
  for (const ConvCase& k : cases) conv_case(k);
  conv_partial_sums(TPU_I8);
  conv_partial_sums(TPU_U8);
}

// The first pooling test's windows in BF16, with ReLU on an average; then
// ReLU on the I8 and U8 averages.
void pool_candidates() {
  auto xv = [](size_t c, size_t h, size_t w) {
    return (static_cast<int32_t>(((c * 16U + h * 4U + w) * 7U) % 31U) - 15) * 4;
  };
  guard();
  for (size_t c = 0; c < 8; ++c) {
    for (size_t i = 0; i < 16; ++i) {
      put16(kSrc + 2U * (c * 16 + i), bf16(xv(c, i / 4, i % 4)));
      put(kAux + c * 16 + i, u8(xv(c, i / 4, i % 4)));
    }
    for (size_t oy = 0; oy < 2; ++oy) {
      for (size_t ox = 0; ox < 2; ++ox) {
        int32_t hi = -128;
        int32_t lo = 127;
        int32_t total = 0;
        for (size_t k = 0; k < 4; ++k) {
          const int32_t v = xv(c, oy * 2 + k / 2, ox * 2 + k % 2);
          hi = std::max(hi, v);
          lo = std::min(lo, v);
          total += v;
        }
        const size_t at = c * 4 + oy * 2 + ox;
        want16(kDst + 2U * at, bf16(hi));
        want16(kDst + 0x100 + 2U * at, bf16(lo));
        want16(kDst + 0x200 + 2U * at, bf16(total / 4));  // exact
        want16(kDst + 0x300 + 2U * at, bf16(std::max(0, total / 4)));
        want(kDst + 0x600 + at, u8(std::max(0, total / 4)));
      }
    }
    for (int32_t oy = 0; oy < 4; ++oy) {
      for (int32_t ox = 0; ox < 4; ++ox) {
        int32_t hi = -128;
        int32_t lo = 127;
        for (int32_t ky = -1; ky <= 1; ++ky) {
          for (int32_t kx = -1; kx <= 1; ++kx) {
            const int32_t iy = oy + ky;
            const int32_t ix = ox + kx;
            if (iy < 0 || iy > 3 || ix < 0 || ix > 3) continue;
            const int32_t v =
                xv(c, static_cast<size_t>(iy), static_cast<size_t>(ix));
            hi = std::max(hi, v);
            lo = std::min(lo, v);
          }
        }
        const size_t at = c * 16 + static_cast<size_t>(oy * 4 + ox);
        want16(kDst + 0x400 + 2U * at, bf16(hi));
        want16(kDst + 0x800 + 2U * at, bf16(lo));
      }
    }
  }
  const tpu_pool_params two{2, 2, 2, 2, 0, 0, 0, 0};
  const tpu_pool_params three{3, 3, 1, 1, 1, 1, 1, 1};
  tpu_output relu{};
  relu.relu = true;
  tpu_output quarter{};
  quarter.shift = 2;
  quarter.relu = true;
  const uint32_t a_quarter = bf16_of(1, -2);
  tpu_tensor x{};
  tpu_tensor y[4] = {};
  tpu_tensor same{};
  tpu_tensor same_min{};
  tpu_tensor x8{};
  tpu_tensor y8{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 4, 4}, &x));
  for (auto& t : y) b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 2, 2}, &t));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 4, 4}, &same));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 4, 4}, &same_min));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 4, 4}, &x8));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 2, 2}, &y8));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, x8, kAux));
  b(tpu_pool_max(&g_ctx, y[0], x, &two));
  b(tpu_pool_min(&g_ctx, y[1], x, &two));
  b(tpu_pool_avg(&g_ctx, y[2], x, &two, a_quarter, nullptr));
  b(tpu_pool_avg(&g_ctx, y[3], x, &two, a_quarter, &relu));
  b(tpu_pool_max(&g_ctx, same, x, &three));
  b(tpu_pool_min(&g_ctx, same_min, x, &three));
  b(tpu_pool_avg(&g_ctx, y8, x8, &two, 1, &quarter));
  for (size_t i = 0; i < 4; ++i) b(tpu_store(&g_ctx, kDst + 0x100 * i, y[i]));
  b(tpu_store(&g_ctx, kDst + 0x400, same));
  b(tpu_store(&g_ctx, kDst + 0x600, y8));
  b(tpu_store(&g_ctx, kDst + 0x800, same_min));
  if (!run_batch("pool BF16 max, min, avg, ReLU, pads; I8 avg ReLU", b.rc) &&
      b.rc == TPU_OK) {
    dump("pool BF16 max", kDst, 64);
    dump("pool BF16 max, pad 1", kDst + 0x400, 64);
    dump("pool BF16 min, pad 1", kDst + 0x800, 64);
    dump("pool BF16 avg", kDst + 0x200, 64);
    dump("pool BF16 avg ReLU", kDst + 0x300, 64);
    dump("pool I8 avg ReLU", kDst + 0x600, 32);
  }
}

// BF16 2 x 3 by 3 x 2 with negative sums: ReLU.
void matmul_candidates() {
  guard();
  const int32_t left[6] = {1, -2, 3, -4, 5, -6};
  const int32_t right[6] = {2, 0, 0, 1, 1, 2};
  for (size_t i = 0; i < 6; ++i) {
    put16(kSrc + 2U * i, bf16(left[i]));
    put16(kAux + 2U * i, bf16(right[i]));
  }
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < 2; ++j) {
      int32_t acc = 0;
      for (size_t k = 0; k < 3; ++k) acc += left[3 * i + k] * right[2 * k + j];
      want16(kDst + 2U * (2 * i + j), bf16(std::max(0, acc)));
    }
  }
  tpu_output relu{};
  relu.relu = true;
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{2, 1, 1, 3}, &a));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{3, 1, 1, 2}, &m));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{2, 1, 1, 2}, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_ex(&g_ctx, d, a, m, &relu));
  b(tpu_store(&g_ctx, kDst, d));
  if (!run_batch("matmul BF16, ReLU", b.rc) && b.rc == TPU_OK)
    dump("matmul BF16, ReLU", kDst, 8);
}

// Shifts and ReLU on the products the first candidates leave out, and MAC
// with a right shift, rounding half up.
void vector_more() {
  tpu_output o{};
  o.shift = 2;
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    const int32_t a = as_int(i % 32U);
    const int32_t b = as_int((i * 5U) % 32U);
    presum(i, a * b, 2);
    return Element{a, b, rounded(a * b, 2, kHalfUp)};
  });
  check("mul U8 >> 2",
        vector_job(TPU_U8, TPU_U8, TPU_U8,
                   [&o](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
                     return tpu_vector_mul_ex(&g_ctx, r, a, b, &o);
                   }),
        128, 0);
  tpu_output relu{};
  relu.relu = true;
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    const int32_t a = as_int(i % 16U);
    const int32_t b = as_int((i * 5U) % 16U);
    return Element{a, b, a * b};
  });
  check("mul U8, ReLU",
        vector_job(TPU_U8, TPU_U8, TPU_U8,
                   [&relu](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
                     return tpu_vector_mul_ex(&g_ctx, r, a, b, &relu);
                   }),
        128);
  for (int pass = 0; pass < 2; ++pass) {
    o.relu = pass == 1;
    const bool clamp = o.relu;
    elements(TPU_I8, TPU_I8, TPU_I16, [clamp](size_t i) {
      const int32_t acc = as_int((i * 131U) % 20001U) - 10000;
      const int32_t sum = acc + signed_a(i) * signed_b(i);
      put_planes(kSrc + 0x400, 128, i, acc);
      presum(i, sum, 2);
      const int32_t r = rounded(sum, 2, kHalfUp);
      return Element{signed_a(i), signed_b(i), clamp ? std::max(0, r) : r};
    });
    check(clamp ? "mac I8 to I16 >> 2, ReLU" : "mac I8 to I16 >> 2",
          vector_job(
              TPU_I8, TPU_I8, TPU_I16,
              [&o](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
                return tpu_vector_mac_ex(&g_ctx, r, a, b, &o);
              },
              true),
          64, 128, clamp);
  }
  o.relu = false;
  o.shift = 3;
  elements(TPU_U8, TPU_U8, TPU_U16, [](size_t i) {
    const int32_t acc = as_int((i * 517U) % 30000U);
    const int32_t a = byte_a(i) & 0x7f;
    const int32_t b = byte_b(i) & 0x7f;
    put_planes(kSrc + 0x400, 128, i, acc);
    presum(i, acc + a * b, 3);
    return Element{a, b, rounded(acc + a * b, 3, kHalfUp)};
  });
  check("mac U8 to U16 >> 3",
        vector_job(
            TPU_U8, TPU_U8, TPU_U16,
            [&o](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
              return tpu_vector_mac_ex(&g_ctx, r, a, b, &o);
            },
            true),
        64, 128);
}

// Greater-or-equal of BF16 gives 1.0 and 0; ReLU on a product by an
// immediate and on MAC; sums and products that round, to nearest even.
void bf16_more() {
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    const int32_t a = as_int(i % 7U) - 3;
    const int32_t b = as_int((i * 5U) % 7U) - 3;
    return Element{static_cast<int32_t>(bf16(a)), static_cast<int32_t>(bf16(b)),
                   a >= b ? 0x3f80 : 0};
  });
  check("ge (BF16): 1.0 and 0", vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_ge),
        64);
  tpu_output relu{};
  relu.relu = true;
  elements(TPU_BF16, kNone, TPU_BF16, [](size_t i) {
    const int32_t p = -3 * half_a(i);  // in eighths, never zero
    return Element{bf_a(i), 0, p > 0 ? bf_bits(p, -3) : 0};
  });
  check("mul (BF16) by -0.75, ReLU",
        vector_job(TPU_BF16, kNone, TPU_BF16,
                   [&relu](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                     return tpu_vector_mul_const_ex(&g_ctx, r, a,
                                                    bf16_of(-3, -2), &relu);
                   }),
        64);
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    const int32_t s = eighth_c(i) + half_a(i) * quarter_b(i);  // odd
    put16(kSrc + 0x400 + 2U * i, bf16_of(eighth_c(i), -3));
    return Element{bf_a(i), bf_b(i), s > 0 ? bf_bits(s, -3) : 0};
  });
  check("mac (BF16), ReLU",
        vector_job(
            TPU_BF16, TPU_BF16, TPU_BF16,
            [&relu](tpu_tensor a, tpu_tensor b, tpu_tensor r) {
              return tpu_vector_mac_ex(&g_ctx, r, a, b, &relu);
            },
            true),
        64);
  // 256 or 384 plus 0.5 to 3.5, either sign: ties and near ties.
  static const int32_t kHalves[6] = {1, 2, 3, 5, 6, 7};
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    const int32_t sign = (i & 1U) != 0U ? -1 : 1;
    const int32_t base = (i & 2U) != 0U ? 384 : 256;
    const int32_t t = kHalves[(i / 4U) % 6U];
    return Element{static_cast<int32_t>(bf16(sign * base)),
                   bf_bits(sign * t, -1), bf_bits(sign * (2 * base + t), -1)};
  });
  check("add (BF16): to nearest even",
        vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_add), 64);
  // Odd numbers past eight bits.
  static const int32_t kOdd[5] = {3, 5, 7, 9, 11};
  elements(TPU_BF16, TPU_BF16, TPU_BF16, [](size_t i) {
    const int32_t a =
        ((i & 1U) != 0U ? -1 : 1) * (129 + 2 * as_int((i / 2U) % 63U));
    const int32_t b = kOdd[i % 5U];
    return Element{static_cast<int32_t>(bf16(a)), static_cast<int32_t>(bf16(b)),
                   bf_bits(a * b, 0)};
  });
  check("mul (BF16): to nearest even",
        vector_job(TPU_BF16, TPU_BF16, TPU_BF16, op_mul), 64);
}

// Lookup: each lane's table of 256 entries (1, 8, 16, 16) and indices on
// every lane in a lane's own order.  An I8 index reads as its byte's bits.
uint8_t lut_entry(size_t lane, size_t j) {
  return static_cast<uint8_t>((j * 7U + lane * 29U + 1U) & 0xffU);
}
uint8_t lut_index(size_t lane, size_t k) {
  return static_cast<uint8_t>((k * 3U + lane) & 0xffU);
}

void lookup_bytes(const char* name, tpu_dtype type) {
  guard();
  for (size_t lane = 0; lane < 8; ++lane) {
    for (size_t j = 0; j < 256; ++j) {
      put(kSrc + lane * 256 + j, lut_entry(lane, j));
      put(kAux + lane * 256 + j, lut_index(lane, j));
      want(kDst + lane * 256 + j, lut_entry(lane, lut_index(lane, j)));
    }
  }
  const tpu_shape s{1, 8, 16, 16};
  tpu_tensor t{};
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, type, s, &t));
  b(tpu_alloc(&g_ctx, type, s, &x));
  b(tpu_alloc(&g_ctx, type, s, &y));
  b(tpu_load(&g_ctx, t, kSrc));
  b(tpu_load(&g_ctx, x, kAux));
  b(tpu_vector_lookup(&g_ctx, y, x, t));
  b(tpu_store(&g_ctx, kDst, y));
  if (!run_batch(name, b.rc) && b.rc == TPU_OK) dump(name, kDst, 32);
}

// BF16 tables (1, 8, 32, 8) whose entry j on lane L reads 0x4000 + 256 L + j,
// and inputs -128 to 127: each element's low byte is its index.
void lookup_bf16() {
  guard();
  for (size_t lane = 0; lane < 8; ++lane) {
    for (size_t j = 0; j < 256; ++j) {
      const uint32_t x = bf16(as_int(j) - 128);
      const auto entry = [lane](uint32_t k) {
        return static_cast<uint32_t>(0x4000U + lane * 256U + (k & 0xffU));
      };
      put16(kSrc + 2U * (lane * 256 + j), entry(static_cast<uint32_t>(j)));
      put16(kAux + 2U * (lane * 256 + j), x);
      want16(kDst + 2U * (lane * 256 + j), entry(x));
    }
  }
  tpu_tensor t{};
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 32, 8}, &t));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 16, 16}, &x));
  b(tpu_alloc(&g_ctx, TPU_BF16, tpu_shape{1, 8, 16, 16}, &y));
  b(tpu_load(&g_ctx, t, kSrc));
  b(tpu_load(&g_ctx, x, kAux));
  b(tpu_vector_lookup(&g_ctx, y, x, t));
  b(tpu_store(&g_ctx, kDst, y));
  if (!run_batch("lookup (BF16): by each element's low byte", b.rc) &&
      b.rc == TPU_OK)
    dump("lookup (BF16)", kDst, 64);
}

void lookups() {
  lookup_bytes("lookup (U8): each lane's table", TPU_U8);
  lookup_bytes("lookup (I8): indices as bytes", TPU_I8);
  lookup_bf16();
}

// Extended vector, lookup, convolution, pooling, and BF16 matmul tests.
void widened() {
  if (!init(0)) return;
  out("tpu: extended encodings\r\n");
  flush();
  vector_bytes();
  vector_sums();
  vector_products();
  vector_options();
  vector_more();
  vector_bf16();
  bf16_more();
  lookups();
  conv_candidates();
  pool_candidates();
  matmul_candidates();
}

// A request built but never submitted that the driver should refuse.
void refused(const char* name, int rc) {
  (void)tpu_begin(&g_ctx);  // drops the unsubmitted batch
  const bool ok = rc == TPU_EINVAL;
  verdict(name, ok ? "PASS" : "FAIL", 0, rc_name(rc));
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
}

// Verify all driver-rejected encodings return TPU_EINVAL.
void refusals() {
  if (!init(0)) return;
  // I8 vector shift stalls the TIU until reset.
  const tpu_shape s{1, 8, 1, 16};
  tpu_tensor d8{};
  tpu_tensor n8{};
  tpu_tensor r8{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &d8));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &n8));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &r8));
  b(tpu_load(&g_ctx, d8, kSrc));  // an operand never written reads ESTATE
  b(tpu_load(&g_ctx, n8, kAux));
  int rc = b.rc == TPU_OK ? tpu_vector_shift(&g_ctx, r8, d8, n8) : b.rc;
  refused("shift of I8 data refused", rc);

  // Non-zero multiplier without per_channel is ignored by hardware.
  tpu_output quant{};
  quant.multiplier = 0x40000000U;
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 5, 5, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  rc = b.rc == TPU_OK ? tpu_matmul_ex(&g_ctx, d, a, m, &quant) : b.rc;
  refused("matmul multiplier alone refused", rc);

  // Widened 16-bit multiply ignores shift and ReLU (use MAC into zeros).
  tpu_output s3{};
  s3.shift = 3;
  refused("mul U8 to U16 >> 3 refused",
          vector_job(TPU_U8, TPU_U8, TPU_U16,
                     [&s3](tpu_tensor x, tpu_tensor y, tpu_tensor r) {
                       return tpu_vector_mul_ex(&g_ctx, r, x, y, &s3);
                     }));
  tpu_output relu{};
  relu.relu = true;
  refused("mul I8 to I16, ReLU refused",
          vector_job(TPU_I8, TPU_I8, TPU_I16,
                     [&relu](tpu_tensor x, tpu_tensor y, tpu_tensor r) {
                       return tpu_vector_mul_ex(&g_ctx, r, x, y, &relu);
                     }));
  tpu_output s1{};
  s1.shift = 1;
  refused("mul I8 by 127 to I16 >> 1 refused",
          vector_job(TPU_I8, kNone, TPU_I16,
                     [&s1](tpu_tensor x, tpu_tensor, tpu_tensor r) {
                       return tpu_vector_mul_const_ex(&g_ctx, r, x, 0x7f, &s1);
                     }));

  // Single-tile left matrix with unused trailing columns corrupts rows > 0
  // and stalls hardware for small K in per-channel mode.
  tpu_tensor spare{};
  tpu_tensor wide{};
  tpu_tensor product{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 2, 16, &spare));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 16, 16, &wide));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 16, 16, &product));
  b(tpu_load(&g_ctx, spare, kSrc));
  b(tpu_load(&g_ctx, wide, kAux));
  rc = b.rc == TPU_OK ? tpu_matmul_i8(&g_ctx, product, spare, wide) : b.rc;
  refused("matmul 2x2 in a left tile of 16 refused", rc);

  // Per-channel mode requires I32 bias (hardware misreads I16 bias).
  tpu_tensor bias16{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 5, 5, &d));
  b(tpu_alloc_matrix(&g_ctx, TPU_I16, 1, 5, 5, &bias16));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_load(&g_ctx, bias16, kDst + 0x400));
  tpu_output chl{};
  chl.per_channel = true;
  chl.multiplier = 0x40000000U;
  chl.has_bias = true;
  chl.bias = bias16;
  rc = b.rc == TPU_OK ? tpu_matmul_ex(&g_ctx, d, a, m, &chl) : b.rc;
  refused("matmul channel mode, I16 bias refused", rc);

  // Convolutions ignore quan_m in per-channel mode.
  const tpu_conv_params k3{3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  tpu_tensor x{};
  tpu_tensor w{};
  tpu_tensor y{};
  tpu_output conv_chl{};
  conv_chl.per_channel = true;
  conv_chl.multiplier = 0x40000000U;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 3, 5, 5}, &x));
  b(tpu_alloc_packed(&g_ctx, TPU_I8, tpu_shape{1, 4, 9, 3}, &w));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 4, 3, 3}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, w, kAux));
  rc = b.rc == TPU_OK ? tpu_conv2d_ex(&g_ctx, y, x, w, &k3, &conv_chl) : b.rc;
  refused("conv2d channel mode refused", rc);

  // Depthwise partial-sum finish stalls the TIU.
  tpu_tensor sum{};
  tpu_output start{};
  start.ps32 = TPU_PS32_START;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 5, 5}, &x));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 3, 3}, &w));
  b(tpu_alloc(&g_ctx, TPU_I32, tpu_shape{1, 8, 3, 3}, &sum));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_load(&g_ctx, w, kAux));
  rc = b.rc == TPU_OK ? tpu_depthwise_conv_ex(&g_ctx, sum, x, w, &k3, &start)
                      : b.rc;
  refused("depthwise partial sum refused", rc);
}

// Results at base + i that are g_pre[i] in I8: how many beyond its range
// saturated or wrapped, and whether those within it came out right.
void overflow_done(const char* name, size_t base, size_t n) {
  range_done(name, base, 0, n, true);
}

// What becomes of an I8 result beyond its range: saturated or wrapped.
void overflow_probes() {
  if (!init(0)) return;
  const tpu_shape s{1, 8, 1, 16};
  guard();
  for (size_t i = 0; i < 128; ++i) {
    put(kSrc + i, u8(static_cast<int32_t>((i * 53U) % 255U) - 127));
    put(kAux + i, u8(static_cast<int32_t>((i * 29U + 3U) % 255U) - 127));
  }
  tpu_tensor a{};
  tpu_tensor c{};
  tpu_tensor x{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &a));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &c));
  b(tpu_alloc(&g_ctx, TPU_I8, s, &x));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, c, kAux));
  b(tpu_vector_mul(&g_ctx, x, a, c));
  b(tpu_store(&g_ctx, kDst, x));
  if (run_probe("mul (I8): overflow", b.rc)) {
    for (size_t i = 0; i < 128; ++i)
      g_pre[i] = Shifted{s8(g_data[kSrc + i]) * s8(g_data[kAux + i]), 0};
    overflow_done("mul (I8): overflow", kDst, 128);
  }

  // A matrix product's sums.
  guard();
  for (size_t i = 0; i < 40; ++i)  // 2 x 20
    put(kSrc + i, u8(static_cast<int32_t>((i * 41U) % 255U) - 127));
  for (size_t i = 0; i < 100; ++i)  // 20 x 5
    put(kAux + i, u8(static_cast<int32_t>((i * 23U + 5U) % 255U) - 127));
  tpu_tensor m{};
  tpu_tensor d{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 5, 5, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_i8(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  if (run_probe("matmul (I8): overflow", b.rc)) {
    for (size_t i = 0; i < 2; ++i) {
      for (size_t j = 0; j < 5; ++j) {
        int32_t acc = 0;
        for (size_t k = 0; k < 20; ++k)
          acc += s8(g_data[kSrc + i * 20 + k]) * s8(g_data[kAux + k * 5 + j]);
        g_pre[i * 5 + j] = Shifted{acc, 0};
      }
    }
    overflow_done("matmul (I8): overflow", kDst, 10);
  }
}

// ---- Probes: unspecified hardware arithmetic semantics ----------------------

// Beyond the range of the element-wise results the candidates use.
void wide_overflow_probes() {
  elements(TPU_I16, TPU_I16, TPU_I8, [](size_t i) {
    const int32_t p = as_int((i * 37U) % 801U) - 400;
    const int32_t q = as_int((i * 53U) % 801U) - 400;
    presum(i, p + q, 0);
    return Element{p, q, 0};
  });
  if (run_probe("add I16 to I8: overflow",
                vector_job(TPU_I16, TPU_I16, TPU_I8, op_add)))
    range_done("add I16 to I8: overflow", kDst, 0, 128, true);
  elements(TPU_I16, TPU_I16, TPU_I16, [](size_t i) {
    const int32_t p = as_int((i * 1237U) % 65536U) - 32768;
    const int32_t q = as_int((i * 4567U + 3U) % 65536U) - 32768;
    presum(i, p - q, 0);
    return Element{p, q, 0};
  });
  if (run_probe("sub I16: overflow",
                vector_job(TPU_I16, TPU_I16, TPU_I16, op_sub)))
    range_done("sub I16: overflow", kDst, 128, 128, true);
  elements(TPU_U16, TPU_U16, TPU_U16, [](size_t i) {
    const int32_t p = as_int((i * 3711U) % 65536U);
    const int32_t q = as_int((i * 4567U + 999U) % 65536U);
    presum(i, p + q, 0);
    return Element{p, q, 0};
  });
  if (run_probe("add U16: overflow",
                vector_job(TPU_U16, TPU_U16, TPU_U16, op_add)))
    range_done("add U16: overflow", kDst, 128, 128, false);
  elements(TPU_U16, TPU_U16, TPU_U16, [](size_t i) {
    const int32_t p = as_int((i * 3711U) % 65536U);
    const int32_t q = as_int((i * 4567U + 999U) % 65536U);
    presum(i, p - q, 0);
    return Element{p, q, 0};
  });
  if (run_probe("sub U16: below zero",
                vector_job(TPU_U16, TPU_U16, TPU_U16, op_sub)))
    range_done("sub U16: below zero", kDst, 128, 128, false);
  elements(TPU_U16, TPU_U16, TPU_U8, [](size_t i) {
    presum(i, 5 * as_int(i) + 3 * as_int(i), 0);
    return Element{5 * as_int(i), 3 * as_int(i), 0};
  });
  if (run_probe("add U16 to U8: overflow",
                vector_job(TPU_U16, TPU_U16, TPU_U8, op_add)))
    range_done("add U16 to U8: overflow", kDst, 0, 128, false);
  elements(TPU_U16, TPU_U16, TPU_U8, [](size_t i) {
    const int32_t q = as_int((i * 7U) % 200U);
    presum(i, as_int(i) - q, 0);
    return Element{as_int(i), q, 0};
  });
  if (run_probe("sub U16 to U8: below zero",
                vector_job(TPU_U16, TPU_U16, TPU_U8, op_sub)))
    range_done("sub U16 to U8: below zero", kDst, 0, 128, false);
  elements(TPU_U8, TPU_U8, TPU_U8, [](size_t i) {
    presum(i, byte_a(i) * byte_b(i), 0);
    return Element{byte_a(i), byte_b(i), 0};
  });
  if (run_probe("mul U8 to U8: overflow",
                vector_job(TPU_U8, TPU_U8, TPU_U8, op_mul)))
    range_done("mul U8 to U8: overflow", kDst, 0, 128, false);
  elements(TPU_I8, kNone, TPU_I8, [](size_t i) {
    presum(i, -3 * signed_a(i), 0);
    return Element{signed_a(i), 0, 0};
  });
  if (run_probe("mul I8 by -3: overflow",
                vector_job(TPU_I8, kNone, TPU_I8,
                           [](tpu_tensor a, tpu_tensor, tpu_tensor r) {
                             return tpu_vector_mul_const(&g_ctx, r, a, 0xfd);
                           })))
    range_done("mul I8 by -3: overflow", kDst, 0, 128, true);
  // Accumulators near either limit, three products in four of their sign.
  elements(TPU_I8, TPU_I8, TPU_I16, [](size_t i) {
    const int32_t sign = i % 2U == 0U ? 1 : -1;
    const int32_t acc = sign * (32000 + as_int((i * 37U) % 700U));
    const int32_t a = 100 + as_int(i % 27U);
    const int32_t b =
        (i % 4U == 3U ? -sign : sign) * (30 + as_int((i * 7U) % 90U));
    put_planes(kSrc + 0x400, 128, i, acc);
    presum(i, acc + a * b, 0);
    return Element{a, b, 0};
  });
  if (run_probe("mac I8 to I16: overflow",
                vector_job(TPU_I8, TPU_I8, TPU_I16, op_mac, true)))
    range_done("mac I8 to I16: overflow", kDst, 128, 128, true);
}

// ---- Multi-tile matmul, narrow kernels, per-channel mode, PS32 finish -------

constexpr size_t kWideN = 40;      // result columns,
constexpr uint32_t kWideTile = 8;  // in five tiles

// A (rows x k) and B (k x n) of small values, row-major at kSrc and kAux;
// the product in sum, row-major.
void matrix_inputs_n(size_t rows, size_t k, size_t n, int32_t* sum) {
  for (size_t i = 0; i < rows; ++i) {
    for (size_t kk = 0; kk < k; ++kk)
      put(kSrc + i * k + kk, u8(value_a(i, kk)));
  }
  for (size_t kk = 0; kk < k; ++kk) {
    for (size_t j = 0; j < n; ++j) put(kAux + kk * n + j, u8(value_b(kk, j)));
  }
  for (size_t i = 0; i < rows; ++i) {
    for (size_t j = 0; j < n; ++j) {
      int32_t acc = 0;
      for (size_t kk = 0; kk < k; ++kk) acc += value_a(i, kk) * value_b(kk, j);
      sum[i * n + j] = acc;
    }
  }
}
int32_t tile_bias(size_t j) {
  return static_cast<int32_t>((j * 13U) % 61U) - 30;
}

// Multi-tile matmul outputs (5 result tiles of width 8).
void matmul_result_tiles() {
  int32_t sum[8 * kWideN];
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  guard();
  matrix_inputs_n(2, 20, kWideN, sum);
  for (size_t e = 0; e < 2 * kWideN; ++e) want(kDst + e, u8(sum[e]));
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, kWideN, kWideTile, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, kWideN, kWideTile, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_i8(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  if (!run_batch("matmul I8 2x20 . 20x40, 5 tiles", b.rc) && b.rc == TPU_OK)
    dump("matmul I8, 5 tiles", kDst, 2 * kWideN);
  if (g_offline) return;

  // Eight rows, an I16 bias of five tiles, a shift and ReLU.
  guard();
  matrix_inputs_n(8, 20, kWideN, sum);
  for (size_t j = 0; j < kWideN; ++j)
    put_planes(kDst + 0x800, kWideN, j, tile_bias(j));
  for (size_t i = 0; i < 8; ++i) {
    for (size_t j = 0; j < kWideN; ++j) {
      const int32_t pre = sum[i * kWideN + j] + tile_bias(j);
      presum(i * kWideN + j, pre, 2);
      want(kDst + i * kWideN + j, u8(std::max(0, rounded(pre, 2, kHalfUp))));
    }
  }
  tpu_tensor bv{};
  tpu_output o{};
  o.shift = 2;
  o.relu = true;
  o.has_bias = true;
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, kWideN, kWideTile, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, kWideN, kWideTile, &d));
  b(tpu_alloc_matrix(&g_ctx, TPU_I16, 1, kWideN, kWideTile, &bv));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_load(&g_ctx, bv, kDst + 0x800));
  o.bias = bv;
  b(tpu_matmul_ex(&g_ctx, d, a, m, &o));
  b(tpu_store(&g_ctx, kDst, d));
  if (!run_batch("matmul 8x20 . 20x40 + bias >> 2, ReLU", b.rc) &&
      b.rc == TPU_OK) {
    rounding_misses("matmul, 5 tiles", kDst, 0, 8 * kWideN, true);
    dump("matmul + bias, 5 tiles", kDst, 2 * kWideN);
  }
  if (g_offline) return;

  // BF16.
  guard();
  for (size_t i = 0; i < 2; ++i) {
    for (size_t k = 0; k < 20; ++k)
      put16(kSrc + 2U * (i * 20 + k), bf16(value_a(i, k)));
  }
  for (size_t k = 0; k < 20; ++k) {
    for (size_t j = 0; j < kWideN; ++j)
      put16(kAux + 2U * (k * kWideN + j), bf16(value_b(k, j)));
  }
  for (size_t i = 0; i < 2; ++i) {
    for (size_t j = 0; j < kWideN; ++j) {
      int32_t acc = 0;
      for (size_t k = 0; k < 20; ++k) acc += value_a(i, k) * value_b(k, j);
      want16(kDst + 2U * (i * kWideN + j), bf16(acc));
    }
  }
  b = Build{};
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 2, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 20, kWideN, kWideTile, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_BF16, 2, kWideN, kWideTile, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_bf16(&g_ctx, d, a, m));
  b(tpu_store(&g_ctx, kDst, d));
  if (!run_batch("matmul BF16 2x20 . 20x40, 5 tiles", b.rc) && b.rc == TPU_OK)
    dump("matmul BF16, 5 tiles", kDst, 64);
  if (g_offline) return;

  // K = 48 in three partial sums.
  guard();
  matrix_inputs_n(2, 48, kWideN, sum);
  for (size_t e = 0; e < 2 * kWideN; ++e) want(kDst + e, u8(sum[e]));
  tpu_tensor part_a[3] = {};
  tpu_tensor part_b[3] = {};
  tpu_tensor acc{};
  tpu_tensor low{};
  b = Build{};
  b(tpu_begin(&g_ctx));
  for (size_t k = 0; k < 3; ++k) {
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 16, 16, &part_a[k]));
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 16, kWideN, kWideTile, &part_b[k]));
    b(tpu_load_matrix(&g_ctx, part_a[k], kSrc + 16 * k, 48));
    b(tpu_load_matrix(&g_ctx, part_b[k], kAux + 16 * kWideN * k, kWideN));
  }
  b(tpu_alloc_matrix(&g_ctx, TPU_I32, 2, kWideN, kWideTile, &acc));
  b(tpu_alias(&g_ctx, acc, TPU_I8, &low));
  const tpu_ps32 phase[3] = {TPU_PS32_START, TPU_PS32_MIDDLE, TPU_PS32_FINISH};
  for (size_t k = 0; k < 3; ++k) {
    tpu_output ps{};
    ps.ps32 = phase[k];
    b(tpu_matmul_ex(&g_ctx, k < 2 ? acc : low, part_a[k], part_b[k], &ps));
  }
  b(tpu_store(&g_ctx, kDst, low));
  if (!run_batch("matmul K = 48 in 3 partial sums, 5 tiles", b.rc) &&
      b.rc == TPU_OK)
    dump("matmul partial sums, 5 tiles", kDst, 2 * kWideN);
}

// Element i of an I32 tensor: four byte planes, `plane` bytes apart.
void put_word_planes(size_t base, size_t plane, size_t i, int32_t v) {
  for (size_t p = 0; p < 4; ++p) {
    put(base + p * plane + i,
        static_cast<uint8_t>((static_cast<uint32_t>(v) >> (8U * p)) & 0xffU));
  }
}

// A maximum over 1x2 windows.
void pool_row() {
  guard();
  for (size_t i = 0; i < 128; ++i)
    put(kSrc + i, u8(as_int((i * 37U) % 256U) - 128));
  for (size_t i = 0; i < 64; ++i) {
    const size_t at = kSrc + 2 * i;
    want(kDst + i, u8(std::max(s8(g_data[at]), s8(g_data[at + 1]))));
  }
  const tpu_pool_params row{1, 2, 1, 2, 0, 0, 0, 0};
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 4, 4}, &x));
  b(tpu_alloc(&g_ctx, TPU_I8, tpu_shape{1, 8, 4, 2}, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  b(tpu_pool_max(&g_ctx, y, x, &row));
  b(tpu_store(&g_ctx, kDst, y));
  if (!run_batch("pool I8 max 1x2", b.rc) && b.rc == TPU_OK)
    dump("pool I8 max 1x2", kDst, 64);
}

// Windows of one row or column, and 1x1.
void kernel_shapes() {
  const tpu_conv_params row{1, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  const tpu_conv_params column{3, 1, 1, 1, 1, 1, 0, 0, 0, 0};
  const tpu_conv_params point{1, 1, 1, 1, 1, 1, 0, 0, 0, 0};
  const ConvCase cases[] = {
      {"conv2d 1x3 on 3 rows + bias >> 2", 3, 3, 5, 4, row, false, true, 2,
       false, TPU_I8, 1},
      {"conv2d 3x1 + bias >> 2", 3, 5, 3, 4, column, false, true, 2, false,
       TPU_I8, 1},
      {"conv2d 1x1 + bias >> 1", 3, 4, 4, 4, point, false, true, 1, false,
       TPU_I8, 1},
      {"depthwise 3x1 + bias, ReLU >> 1", 8, 5, 3, 8, column, true, true, 1,
       true, TPU_I8, 1},
      {"depthwise 1x3, ReLU >> 1", 8, 3, 5, 8, row, true, false, 1, true,
       TPU_I8, 1},
      {"depthwise 1x3 + bias, ReLU >> 1", 8, 3, 5, 8, row, true, true, 1, true,
       TPU_I8, 1},
  };
  pool_row();
  for (const ConvCase& k : cases) {
    if (g_offline) return;
    conv_case(k);
  }
}

// ---- Per-channel quantization mode (opt_chl_quan) ---------------------------
//
// For accumulator sum S, I32 bias B, and signed Q31 multiplier M:
// ((S + B) * M) / 2^31 rounded half toward +inf, right-shifted rounding half
// away from zero, saturated to I8, then ReLU.

int32_t sat8(int64_t v) {
  return v < -128 ? -128 : (v > 127 ? 127 : static_cast<int32_t>(v));
}
int64_t rhu64(int64_t v, int32_t k) {
  return k <= 0 ? v : (v + (int64_t{1} << (k - 1))) >> k;
}
int64_t rha64(int64_t v, int32_t k) {
  if (k <= 0) return v;
  const int64_t half = int64_t{1} << (k - 1);
  return v >= 0 ? (v + half) >> k : -((-v + half) >> k);
}
int32_t chl_value(int64_t s, uint32_t m, int32_t shift) {
  return sat8(rha64(rhu64(s * static_cast<int32_t>(m), 31), shift));
}

// 8 x 20 by 20 x 5 matmul into one tile; only the first two K indices are
// non-zero, producing S = (j - 2) + step * (i - 4).
struct ChlRule {
  uint32_t m, shift;
  int32_t step;
  bool bias, relu;
};
int32_t chl_sum(size_t i, size_t j, int32_t step) {
  return as_int(j) - 2 + step * (as_int(i) - 4);
}
int32_t chl_bias(size_t j) {
  static const int32_t kBias[5] = {-17, -6, 0, 7, 19};
  return kBias[j % 5U];
}

void chl_case(const ChlRule& r) {
  guard();
  for (size_t i = 0; i < 8; ++i) {
    for (size_t k = 0; k < 20; ++k)
      put(kSrc + i * 20 + k, u8(k == 0U ? 1 : (k == 1U ? as_int(i) - 4 : 0)));
  }
  for (size_t k = 0; k < 20; ++k) {
    for (size_t j = 0; j < 5; ++j)
      put(kAux + k * 5 + j,
          u8(k == 0U ? as_int(j) - 2 : (k == 1U ? r.step : 0)));
  }
  for (size_t j = 0; j < 5; ++j)
    put_word_planes(kDst + 0x400, 5, j, chl_bias(j));
  for (size_t e = 0; e < 40; ++e) {
    int64_t sum = chl_sum(e / 5U, e % 5U, r.step);
    if (r.bias) sum += chl_bias(e % 5U);
    const int32_t v = chl_value(sum, r.m, static_cast<int32_t>(r.shift));
    want(kDst + e, u8(r.relu ? std::max(0, v) : v));
  }
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  tpu_tensor bv{};
  tpu_output o{};
  o.per_channel = true;
  o.multiplier = r.m;
  o.shift = r.shift;
  o.relu = r.relu;
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, 20, 0, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 20, 5, 5, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, 8, 5, 5, &d));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  if (r.bias) {
    b(tpu_alloc_matrix(&g_ctx, TPU_I32, 1, 5, 5, &bv));
    b(tpu_load(&g_ctx, bv, kDst + 0x400));
    o.has_bias = true;
    o.bias = bv;
  }
  b(tpu_matmul_ex(&g_ctx, d, a, m, &o));
  b(tpu_store(&g_ctx, kDst, d));
  char name[80];
  std::snprintf(name, sizeof(name), "matmul chl m %08x >> %u%s%s, step %d",
                static_cast<unsigned>(r.m), static_cast<unsigned>(r.shift),
                r.bias ? " + I32 bias" : "", r.relu ? ", ReLU" : "",
                static_cast<int>(r.step));
  if (!run_batch(name, b.rc) && b.rc == TPU_OK) dump(name, kDst, 40);
}

// K = 1: A's rows alternate 1 and -1 and B's one row runs from -60 to 60,
// so no row of the product is zero; otherwise matrix_inputs_n.
int32_t chl_row(size_t j) {
  return static_cast<int32_t>((j * 23U) % 121U) - 60;
}
void product_inputs(size_t rows, size_t k, size_t n, int32_t* sum) {
  if (k != 1U) {
    matrix_inputs_n(rows, k, n, sum);
    return;
  }
  for (size_t i = 0; i < rows; ++i) {
    const int32_t sign = i % 2U == 0U ? 1 : -1;
    put(kSrc + i, u8(sign));
    for (size_t j = 0; j < n; ++j) sum[i * n + j] = sign * chl_row(j);
  }
  for (size_t j = 0; j < n; ++j) put(kAux + j, u8(chl_row(j)));
}

// rows x K by K x N, plain or in channel mode (M = 0.75 >> 1), the left
// matrix filled with 3 before its load so that a spare column read shows.
struct Product {
  uint32_t rows, k, n;
  uint32_t ltile;  // 0: the default, the row or 16 bytes
  uint32_t rtile;
  bool chl;
};
constexpr uint32_t kChlM = 0x60000000U;

int build_product(const Product& c, char* name, size_t name_n) {
  guard();
  int32_t sum[8 * kWideN];
  product_inputs(c.rows, c.k, c.n, sum);
  for (size_t e = 0; e < size_t{c.rows} * c.n; ++e)
    want(kDst + e, u8(c.chl ? chl_value(sum[e], kChlM, 1) : sat8(sum[e])));
  tpu_tensor a{};
  tpu_tensor m{};
  tpu_tensor d{};
  tpu_output o{};
  o.per_channel = c.chl;
  o.multiplier = c.chl ? kChlM : 0U;
  o.shift = c.chl ? 1U : 0U;
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, c.rows, c.k, c.ltile, &a));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, c.k, c.n, c.rtile, &m));
  b(tpu_alloc_matrix(&g_ctx, TPU_I8, c.rows, c.n, c.rtile, &d));
  b(tpu_fill(&g_ctx, a, 3));
  b(tpu_load(&g_ctx, a, kSrc));
  b(tpu_load(&g_ctx, m, kAux));
  b(tpu_matmul_ex(&g_ctx, d, a, m, &o));
  b(tpu_store(&g_ctx, kDst, d));
  const uint32_t ltile = c.ltile != 0U ? c.ltile : std::min(c.k, 16U);
  std::snprintf(name, name_n, "matmul %s%ux%u . %ux%u, tiles %u and %u",
                c.chl ? "chl " : "", static_cast<unsigned>(c.rows),
                static_cast<unsigned>(c.k), static_cast<unsigned>(c.k),
                static_cast<unsigned>(c.n), static_cast<unsigned>(ltile),
                static_cast<unsigned>(c.rtile));
  return b.rc;
}

// Short-K matmul using default fitted left tiles, per-channel tilings, and
// per-channel Q31 arithmetic rules.
void channel_mode() {
  static const Product kProducts[] = {
      {2, 2, 16, 0, 16, false}, {8, 12, 16, 0, 16, false},
      {2, 1, 16, 0, 16, false}, {2, 20, kWideN, 0, kWideTile, true},
      {2, 16, 5, 0, 5, true},   {2, 17, 5, 0, 5, true},
      {2, 8, 16, 4, 16, true},  {2, 24, 16, 8, 16, true},
      {2, 2, 16, 0, 16, true},  {2, 1, 16, 0, 16, true},
  };
  for (const Product& c : kProducts) {
    if (g_offline) return;
    char name[64];
    const int rc = build_product(c, name, sizeof(name));
    if (!run_batch(name, rc) && rc == TPU_OK)
      dump(name, kDst, std::min<size_t>(size_t{c.rows} * c.n, 64U));
  }
  static const ChlRule kRules[] = {
      {0x40000000U, 2, 5, false, false},  {0x60000000U, 2, 5, false, false},
      {0xc0000000U, 2, 5, false, false},  {0x80000000U, 0, 5, false, false},
      {0x7fffffffU, 0, 40, false, false}, {0xc0000000U, 2, 5, false, true},
      {0x40000000U, 2, 5, true, false},   {0x60000000U, 1, 40, true, true},
  };
  for (const ChlRule& r : kRules) {
    if (g_offline) return;
    chl_case(r);
  }
}

// K = 48 in three 16-column partial sums (2 x 5 output): finish with I16 bias
// + shift + ReLU, and per-channel finish (M = 0.5 >> 1) with and without I32
// bias and ReLU.
struct Finish {
  bool chl, bias, relu;
};

void matmul_finish(const Finish& f) {
  guard();
  int32_t full[2][5];
  matrix_inputs(2, 48, full);
  for (size_t j = 0; j < 5; ++j) {
    if (f.chl) {
      put_word_planes(kDst + 0x400, 5, j, chl_bias(j));
    } else {
      put_planes(kDst + 0x400, 5, j, chl_bias(j));
    }
  }
  const uint32_t mult = 0x40000000U;
  const int32_t shift = f.chl ? 1 : 2;
  for (size_t e = 0; e < 10; ++e) {
    int64_t sum = full[e / 5U][e % 5U];
    if (f.bias) sum += chl_bias(e % 5U);
    const int32_t v =
        f.chl ? chl_value(sum, mult, shift) : sat8(rhu64(sum, shift));
    want(kDst + e, u8(f.relu ? std::max(0, v) : v));
  }
  tpu_tensor part_a[3] = {};
  tpu_tensor part_b[3] = {};
  tpu_tensor acc{};
  tpu_tensor low{};
  tpu_tensor bv{};
  Build b;
  b(tpu_begin(&g_ctx));
  for (size_t k = 0; k < 3; ++k) {
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 2, 16, 16, &part_a[k]));
    b(tpu_alloc_matrix(&g_ctx, TPU_I8, 16, 5, 5, &part_b[k]));
    b(tpu_load_matrix(&g_ctx, part_a[k], kSrc + 16 * k, 48));
    b(tpu_load_matrix(&g_ctx, part_b[k], kAux + 80 * k, 5));
  }
  b(tpu_alloc_matrix(&g_ctx, TPU_I32, 2, 5, 5, &acc));
  b(tpu_alias(&g_ctx, acc, TPU_I8, &low));
  tpu_output end{};
  end.ps32 = TPU_PS32_FINISH;
  end.per_channel = f.chl;
  end.multiplier = f.chl ? mult : 0U;
  end.shift = static_cast<uint32_t>(shift);
  end.relu = f.relu;
  if (f.bias) {
    b(tpu_alloc_matrix(&g_ctx, f.chl ? TPU_I32 : TPU_I16, 1, 5, 5, &bv));
    b(tpu_load(&g_ctx, bv, kDst + 0x400));
    end.has_bias = true;
    end.bias = bv;
  }
  const tpu_ps32 phase[2] = {TPU_PS32_START, TPU_PS32_MIDDLE};
  for (size_t k = 0; k < 2; ++k) {
    tpu_output ps{};
    ps.ps32 = phase[k];
    b(tpu_matmul_ex(&g_ctx, acc, part_a[k], part_b[k], &ps));
  }
  b(tpu_matmul_ex(&g_ctx, low, part_a[2], part_b[2], &end));
  b(tpu_store(&g_ctx, kDst, low));
  const char* name = !f.chl   ? "matmul finish + I16 bias >> 2, ReLU"
                     : f.bias ? "matmul chl finish m 0.5 >> 1 + I32 bias, ReLU"
                              : "matmul chl finish m 0.5 >> 1";
  if (!run_batch(name, b.rc) && b.rc == TPU_OK) dump(name, kDst, 10);
}

// Multi-tile matmul, short-K left tiles, narrow kernels, per-channel mode,
// and partial-sum finish options.
void opened() {
  if (!init(0)) return;
  out("tpu: quantized and matrix encodings\r\n");
  flush();
  matmul_result_tiles();
  if (!g_offline) kernel_shapes();
  if (!g_offline) channel_mode();
  static const Finish kFinishes[] = {
      {false, true, true}, {true, false, false}, {true, true, true}};
  for (const Finish& f : kFinishes) {
    if (g_offline) return;
    matmul_finish(f);
  }
}

void semantics_probes() {
  if (!init(0)) return;
  wide_overflow_probes();
}

// ---- Jobs: groups, repetition, clocks, overlap, recovery --------------------

void groups() {
  if (!init(0, 2)) return;  // two commands per engine and group
  guard();
  ramp(kSrc, 128, 1, 0, 0x7f);
  for (size_t i = 0; i < 128; ++i) {
    want(kDst + i, static_cast<uint8_t>(2U * g_data[kSrc + i]));
  }
  const tpu_shape s{1, 8, 1, 16};
  tpu_tensor x{};
  tpu_tensor y{};
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &x));
  b(tpu_alloc(&g_ctx, TPU_U8, s, &y));
  b(tpu_load(&g_ctx, x, kSrc));
  for (int i = 0; i < 5; ++i) {
    b((i & 1) == 0 ? tpu_vector_copy(&g_ctx, y, x)
                   : tpu_vector_copy(&g_ctx, x, y));
  }
  b(tpu_vector_mul_const(&g_ctx, x, y, 2));
  b(tpu_store(&g_ctx, kDst, x));
  char name[48];
  std::snprintf(name, sizeof(name), "%u groups, local data kept",
                static_cast<unsigned>(g_ctx.ngroups));
  if (run_batch(name, b.rc) && g_ctx.diag.groups != 4U) {
    out("tpu   expected 4 groups, the job had %u\r\n",
        static_cast<unsigned>(g_ctx.diag.groups));
  }
}

// From the next job on: the TDMA interrupt armed for each group or not, and
// the clocks kept on or gated and the engines reset for each job.
bool use(bool irq, bool keep_clocked) {
  port::Options o = g_options;
  o.irq = irq;
  o.keep_clocked = keep_clocked;
  if (!port::set_options(o)) {
    out("tpu: set_options refused\r\n");
    ++g_fail;
    return false;
  }
  g_options = o;
  return true;
}

// The reference copy `jobs` times, each checked; min/avg/max of submit to done.
// Each job is one group with TDMA work: armed, each must bring exactly one
// interrupt, and polled only, none. With `resubmit`, the batch is built for the
// first job only.
void repeat(const char* name, unsigned jobs, bool resubmit = false) {
  if (!init(0)) return;
  guard();
  ramp(kSrc, 128, 1, 0, 0xff);
  for (size_t i = 0; i < 128; ++i) want(kDst + i, g_data[kSrc + i]);
  const port::Counts before = port::counts();
  uint32_t lo = UINT32_MAX;
  uint32_t hi = 0;
  uint64_t total = 0;
  unsigned bad = 0;
  int last = TPU_OK;
  char detail[120] = "";
  const tpu_shape s{1, 8, 1, 16};
  for (unsigned j = 0; j < jobs; ++j) {
    std::memset(g_data + kDst, kGuard, 128);
    const bool again = resubmit && j > 0U;
    Build b;
    if (!again) {
      tpu_tensor x{};
      tpu_tensor y{};
      b(tpu_begin(&g_ctx));
      b(tpu_local_at(&g_ctx, TPU_U8, s, 0, &x));
      b(tpu_local_at(&g_ctx, TPU_U8, s, 0x1000, &y));
      b(tpu_load(&g_ctx, x, kSrc));
      b(tpu_vector_copy(&g_ctx, y, x));
      b(tpu_store(&g_ctx, kDst, y));
    }
    uint32_t us = 0;
    if (b.rc != TPU_OK) {
      last = b.rc;
      ++bad;
      break;
    }
    if (j < 2U) {
      out("tpu   %s: job %u submitting\r\n", name, j + 1U);
      flush();
    }
    const uint64_t t0 = platform::time_us();
    last = wait_job(
        again ? tpu_resubmit(&g_ctx, kTimeout) : tpu_submit(&g_ctx, kTimeout),
        t0, &us, detail, sizeof(detail));
    if (last != TPU_OK ||
        !compare_range(kDst - 64, kDst + 192, detail, sizeof(detail))) {
      ++bad;
      break;
    }
    lo = std::min(lo, us);
    hi = std::max(hi, us);
    total += us;
    if (j < 2U || (j + 1U) % 25U == 0U) {
      out("tpu   %s: job %u done\r\n", name, j + 1U);
      flush();
    }
    g_io->kick();
  }
  out("tpu   %s: loop ended\r\n", name);
  flush();
  const port::Counts after = port::counts();
  const uint32_t arms = after.arms - before.arms;
  const uint32_t irqs = after.interrupts - before.interrupts;
  const uint32_t unarmed = after.unarmed - before.unarmed;
  const bool irq_ok = g_options.irq
                          ? arms == jobs && irqs == jobs && unarmed == 0U
                          : arms == 0U && irqs == 0U && unarmed == 0U;
  if (bad == 0U) {
    std::snprintf(detail, sizeof(detail),
                  "min %u, avg %u, max %u us; %u claims, %u resets; irq %u "
                  "armed, %u taken, %u stale, %u unarmed",
                  static_cast<unsigned>(lo),
                  static_cast<unsigned>(total / jobs),
                  static_cast<unsigned>(hi),
                  static_cast<unsigned>(after.claims - before.claims),
                  static_cast<unsigned>(after.resets - before.resets),
                  static_cast<unsigned>(arms), static_cast<unsigned>(irqs),
                  static_cast<unsigned>(after.stale - before.stale),
                  static_cast<unsigned>(unarmed));
  } else if (last != TPU_OK && detail[0] == '\0') {
    std::snprintf(detail, sizeof(detail), "%s", rc_name(last));
  }
  if (!irq_ok) ++bad;
  verdict(name, bad == 0U ? "PASS" : "FAIL", 0, detail);
  if (bad == 0U) {
    ++g_pass;
  } else {
    ++g_fail;
  }
}

// While the clocks are kept, the TPU is reset only at the first claim, and jobs
// rely on the TDMA's array base registers staying 0 from then on.
void bases_kept() {
  const char* const name = "array bases after 200 jobs";
  const tpu_platform p = port::platform();
  uint32_t bits = 0;
  for (uintptr_t r = 0x070U; r <= 0x094U; r += 4U) {
    bits |= p.read32(p.user, TPU_TDMA_BASE + r);
  }
  char detail[40];
  std::snprintf(detail, sizeof(detail), "all bits set in them: %08x",
                static_cast<unsigned>(bits));
  verdict(name, bits == 0U ? "PASS" : "FAIL", 0, detail);
  if (bits == 0U) {
    ++g_pass;
  } else {
    ++g_fail;
  }
}

// Armed, with no TDMA work to raise the interrupt, the idle hook must still
// return while the scheduler tick is off: it then bounds its wfi with a
// one-shot timer compare a tick (1 ms) ahead, which must never be taken (no
// late ticks once the tick restarts). Five calls, each timed.
void armed_idle_without_tick() {
  const char* const name = "armed idle, tick off";
  if (!use(true, false)) return;
  namespace timebase = mucore::sg2002::timebase;
  const tpu_platform p = port::platform();
  const uint32_t arms = port::counts().arms;
  const uint32_t late = timebase::late_ticks();
  mucore::irq::timer_enable(false);  // the scheduler tick stops
  p.arm(p.user);
  const bool armed = port::counts().arms != arms;
  uint32_t longest = 0;
  for (int i = 0; i < 5; ++i) {
    const uint64_t t0 = platform::time_us();
    p.idle(p.user);
    longest =
        std::max(longest, static_cast<uint32_t>(platform::time_us() - t0));
  }
  p.disarm(p.user);
  timebase::start_tick();
  const uint32_t late_now = timebase::late_ticks() - late;
  char detail[80];
  std::snprintf(detail, sizeof(detail), "longest of 5 waits; %u late ticks",
                static_cast<unsigned>(late_now));
  if (!armed) {
    verdict(name, "probe", 0, "TDMA line pending: not armed");
    ++g_probe;
    return;
  }
  const bool ok = longest <= 1200U && late_now == 0U;
  verdict(name, ok ? "PASS" : "FAIL", longest, detail);
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
}

// Six independent 16 KiB tiles: load, double, store.  Serial waits order every
// command after all of the other engine's; overlap only the dependent ones.
void overlap() {
  uint32_t us[2] = {};
  for (int mode = 0; mode < 2; ++mode) {
    out("tpu   overlap mode %d: init\r\n", mode);
    flush();
    if (!init(mode != 0 ? TPU_OVERLAP : 0U)) return;
    out("tpu   overlap mode %d: filling\r\n", mode);
    flush();
    guard(kBigArea);
    for (size_t t = 0; t < kTiles; ++t) {
      for (size_t i = 0; i < kTile; ++i) {
        const uint8_t v = static_cast<uint8_t>((t * 11U + i * 3U) & 0x7fU);
        put(kBig + t * kTile + i, v);
        want(kBig + kBigOut + t * kTile + i, static_cast<uint8_t>(2U * v));
      }
    }
    tpu_tensor x[kTiles] = {};
    tpu_tensor y[kTiles] = {};
    const tpu_shape s{1, 8, 32, 64};
    Build b;
    b(tpu_begin(&g_ctx));
    for (size_t t = 0; t < kTiles; ++t) {
      b(tpu_alloc(&g_ctx, TPU_U8, s, &x[t]));
      b(tpu_alloc(&g_ctx, TPU_U8, s, &y[t]));
    }
    b(tpu_load(&g_ctx, x[0], kBig));
    for (size_t t = 0; t < kTiles; ++t) {
      if (t + 1U < kTiles) {
        b(tpu_load(&g_ctx, x[t + 1U], kBig + (t + 1U) * kTile));
      }
      b(tpu_vector_mul_const(&g_ctx, y[t], x[t], 2));
      b(tpu_store(&g_ctx, kBig + kBigOut + t * kTile, y[t]));
    }
    out("tpu   overlap mode %d: built, rc %d\r\n", mode, b.rc);
    flush();
    run_batch(mode != 0 ? "6 tiles x2, overlapped" : "6 tiles x2, serial", b.rc,
              &us[mode]);
  }
  if (us[0] != 0U && us[1] != 0U) {
    out("tpu   overlap takes %u%% of the serial time\r\n",
        static_cast<unsigned>(100U * us[1] / us[0]));
    flush();
  }
}

// Verify TDMA_STATUS (D+0x0EC) drain behavior on a 512 KiB single-descriptor
// copy: status must read active (bits 5-6 set or bits 4:1 incomplete) while
// transferring, with no idle stretch approaching TPU_DRAIN_READS (64 reads),
// and read idle once EOD asserts. Then verify clearing D_CTRL.ENABLE mid-copy
// allows the active descriptor to complete before any reset.
constexpr size_t kDrainSrc = 0;
constexpr size_t kDrainDst = 0x80000;
constexpr size_t kDrainBytes = 0x80000;
constexpr uint32_t kEod = 1U << 16U;

uint8_t drain_byte(size_t i) {
  const auto v = static_cast<uint8_t>((i * 7U + (i >> 9U)) & 0xffU);
  return v == kGuard ? static_cast<uint8_t>(0x5a) : v;
}

bool quiet(uint32_t status) { return (status & 0x7eU) == 0x1eU; }

struct Watch {
  bool eod = false;
  uint32_t eod_us = 0;      // first sample with EOD asserted
  uint32_t end_status = 0;  // TDMA status after EOD
  uint32_t loud[4] = {};    // distinct active status values seen before EOD
  size_t nloud = 0;
  uint32_t quiet_us = 0;  // longest idle status stretch before EOD
};

// Samples D+0x008 and D+0x0EC from t0 until EOD has been up for 200 us or
// limit_us has passed.
Watch watch(uint64_t t0, uint32_t limit_us) {
  const tpu_platform p = port::platform();
  Watch w;
  bool in_quiet = false;
  uint32_t quiet_from = 0;
  for (;;) {
    const auto us = static_cast<uint32_t>(platform::time_us() - t0);
    const uint32_t irq = p.read32(p.user, TPU_TDMA_BASE + 0x008U);
    const uint32_t status = p.read32(p.user, TPU_TDMA_BASE + 0x0ecU);
    if ((irq & kEod) != 0U) {
      if (!w.eod) {
        w.eod = true;
        w.eod_us = us;
      }
      w.end_status = status;
      if (us - w.eod_us > 200U) break;
    } else if (quiet(status)) {
      if (!in_quiet) quiet_from = us;
      in_quiet = true;
      w.quiet_us = std::max(w.quiet_us, us - quiet_from);
    } else {
      in_quiet = false;
      bool seen = false;
      for (size_t i = 0; i < w.nloud; ++i) seen = seen || w.loud[i] == status;
      if (!seen && w.nloud < 4U) w.loud[w.nloud++] = status;
    }
    if (us > limit_us) break;
  }
  return w;
}

// The bytes copied in order from the start.
size_t copied() {
  mucore::cache::dcache_invalidate(g_data + kDrainDst, kDrainBytes);
  for (size_t i = 0; i < kDrainBytes; ++i) {
    if (g_data[kDrainDst + i] != g_data[kDrainSrc + i]) return i;
  }
  return kDrainBytes;
}

bool drain_job() {
  std::memset(g_data + kDrainDst, kGuard, kDrainBytes);
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_memcpy(&g_ctx, kDrainDst, kDrainSrc, kDrainBytes));
  if (b.rc != TPU_OK) {
    out("tpu   drain: build: %s\r\n", rc_name(b.rc));
    flush();
  }
  return b.rc == TPU_OK;
}

void drain_probe() {
  const char* name = "TDMA status, moving and ended";
  if (!init(0)) return;
  for (size_t i = 0; i < kDrainBytes; ++i) {
    g_data[kDrainSrc + i] = drain_byte(i);
  }
  // A whole copy, watched to its end.
  if (!drain_job()) return;
  uint64_t t0 = platform::time_us();
  int rc = tpu_submit(&g_ctx, kTimeout);
  const Watch w = rc == TPU_OK ? watch(t0, 50000U) : Watch{};
  if (rc == TPU_OK) rc = tpu_wait(&g_ctx);
  const size_t whole = copied();
  // Format distinct active status values observed prior to EOD.
  char loud[16] = "none";
  for (size_t i = 0, at = 0; i < w.nloud; ++i) {
    at += static_cast<size_t>(std::snprintf(loud + at, sizeof(loud) - at,
                                            i == 0U ? "%02x" : " %02x",
                                            static_cast<unsigned>(w.loud[i])));
  }
  char detail[120];
  std::snprintf(detail, sizeof(detail),
                "%s; loud %s until EOD at +%u us, then %02x; longest quiet "
                "before %u us",
                rc_name(rc), loud, static_cast<unsigned>(w.eod_us),
                static_cast<unsigned>(w.end_status),
                static_cast<unsigned>(w.quiet_us));
  // With the port's 1 us idle callback, TPU_DRAIN_READS consecutive idle
  // reads span at least 63 us.
  const bool ok = rc == TPU_OK && whole == kDrainBytes && w.eod &&
                  w.nloud > 0U && quiet(w.end_status) && w.quiet_us < 64U;
  verdict(name, ok ? "PASS" : "FAIL", w.eod_us, detail);
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
  if (rc != TPU_OK) {
    recover();
    return;
  }

  // The same copy asked to stop a quarter of the way through.
  const uint32_t stop_after = w.eod_us > 8U ? w.eod_us / 4U : 2U;
  if (!drain_job()) return;
  t0 = platform::time_us();
  rc = tpu_submit(&g_ctx, kTimeout);
  if (rc != TPU_OK) {
    out("tpu   drain: submit: %s\r\n", rc_name(rc));
    flush();
    return;
  }
  while (platform::time_us() - t0 < stop_after) {
  }
  const tpu_platform p = port::platform();
  const uint32_t ctrl = p.read32(p.user, TPU_TDMA_BASE + 0x000U);
  p.write32(p.user, TPU_TDMA_BASE + 0x000U, ctrl & ~1U);
  const auto stop_us = static_cast<uint32_t>(platform::time_us() - t0);
  Watch s = watch(t0, 50000U);
  const size_t at_stop = copied();
  if (!s.eod) {
    // Stopped before EOD: re-enable D_CTRL to see if transfer resumes.
    p.write32(p.user, TPU_TDMA_BASE + 0x000U, ctrl);
    s = watch(platform::time_us(), 50000U);
  }
  out("tpu   stop request (ENABLE cleared) at +%u us: %s, %u bytes copied "
      "then; EOD %s\r\n",
      static_cast<unsigned>(stop_us),
      at_stop == kDrainBytes ? "the copy ran to its end" : "it stopped short",
      static_cast<unsigned>(at_stop),
      s.eod ? "up" : "never up, even with ENABLE set again");
  flush();
  if (!s.eod) {
    out("tpu   the TDMA neither ended nor stopped: left as it is, the rest "
        "of the TPU's tests skipped\r\n");
    flush();
    g_offline = true;
    return;
  }
  rc = tpu_wait(&g_ctx);
  if (rc != TPU_OK) recover();  // ended: the DMA is idle
}

// Verify µBL handoff-block access mid-job: quiesce drains TDMA before
// resetting engines, handoff read succeeds, the aborted job times out, and
// recovery restores normal execution.
void handoff_mid_job() {
  if (!init(0)) return;
  const bool baseline = mucore::mubl::read_handoff().valid;
  for (size_t i = 0; i < kDrainBytes; ++i)
    g_data[kDrainSrc + i] = drain_byte(i);
  if (!drain_job()) return;
  const port::Counts before = port::counts();
  const uint64_t t0 = platform::time_us();
  int rc = tpu_submit(&g_ctx, kShortTimeout);
  if (rc != TPU_OK) {
    out("tpu   handoff: submit: %s\r\n", rc_name(rc));
    flush();
    return;
  }
  const bool valid = mucore::mubl::read_handoff().valid;
  const auto access_us = static_cast<uint32_t>(platform::time_us() - t0);
  rc = tpu_wait(&g_ctx);
  int recovered = TPU_OK;
  if (g_ctx.state == TPU_FAULT) recovered = tpu_recover(&g_ctx);
  const auto us = static_cast<uint32_t>(platform::time_us() - t0);
  const port::Counts after = port::counts();
  const uint32_t aborts = after.aborts - before.aborts;
  const uint32_t stuck = after.stuck - before.stuck;
  // The bring-up app confirms the block at boot, which clears its magic:
  // valid or not, it must read the same as between jobs.
  char detail[120];
  std::snprintf(detail, sizeof(detail),
                "access at +%u us: %u stopped, %u stuck; info valid %s (%s "
                "between jobs); job %s, recovery %s; reset status %02x",
                static_cast<unsigned>(access_us), static_cast<unsigned>(aborts),
                static_cast<unsigned>(stuck), valid ? "yes" : "no",
                baseline ? "yes" : "no", rc_name(rc), rc_name(recovered),
                static_cast<unsigned>(after.reset_status));
  const bool ok = valid == baseline && rc == TPU_ETIMEOUT &&
                  recovered == TPU_OK && aborts == 1U && stuck == 0U;
  verdict("handoff access mid-job", ok ? "PASS" : "FAIL", us, detail);
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
  if (recovered != TPU_OK) {
    g_offline = true;
    return;
  }
  reference(false);  // the engines work again
}

// Submit a 512 KiB copy with a 1-tick timeout to force mid-transfer timeout,
// verify tpu_recover drains and resets cleanly, and confirm a next job runs.
void timeout_and_recovery() {
  if (!init(0)) return;
  Build b;
  b(tpu_begin(&g_ctx));
  b(tpu_memcpy(&g_ctx, 0x80000, 0, 0x80000));
  if (!built("timeout mid-copy", b.rc)) return;
  const uint64_t t0 = platform::time_us();
  int rc = tpu_submit(&g_ctx, 1);
  if (rc == TPU_OK) rc = tpu_wait(&g_ctx);
  const uint32_t us = static_cast<uint32_t>(platform::time_us() - t0);
  const tpu_state state = g_ctx.state;
  int recovered = TPU_OK;
  if (state == TPU_FAULT) recovered = tpu_recover(&g_ctx);
  char detail[120];
  std::snprintf(detail, sizeof(detail),
                "%s, recovery %s; TDMA status %08x after %u reads", rc_name(rc),
                rc_name(recovered), static_cast<unsigned>(g_ctx.diag.d_status),
                static_cast<unsigned>(g_ctx.diag.drain_polls));
  const bool ok = rc == TPU_ETIMEOUT && recovered == TPU_OK;
  verdict("timeout mid-copy, recovery", ok ? "PASS" : "FAIL", us, detail);
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
  if (recovered != TPU_OK) {
    g_offline = true;
    return;
  }
  reference(false);  // the engines work again
}

}  // namespace

void run(const Io& io) {
  g_io = &io;
  g_pass = g_fail = g_probe = 0;
  g_offline = false;
  g_options = port::Options{};
  g_options.recovery = port::Recovery::reset_and_settle;
  g_options.irq = false;  // polled, as the port's default; armed at the end
  if (!port::is_open()) {
    const port::Status st = port::open(g_options);
    if (st != port::Status::ok) {
      out("tpu: port: %s\r\n", port::status_name(st));
      flush();
      return;
    }
  } else if (!port::set_options(g_options)) {
    out("tpu: the port holds a job\r\n");
    flush();
    return;
  }
  const tpu_window dram = port::dram();
  out("tpu: port open; DDR %lu MiB at %08lx; data %p, lists %p %p; gates %02x, "
      "resets %03x\r\n",
      static_cast<unsigned long>(dram.bytes >> 20U),
      static_cast<unsigned long>(dram.base), static_cast<void*>(g_data),
      static_cast<void*>(g_tdma), static_cast<void*>(g_tiu),
      static_cast<unsigned>(port::clock_gates()),
      static_cast<unsigned>(port::resets_word()));
  out("tpu: TDMA interrupt (PLIC 52) request latched at open: %s\r\n",
      port::tdma_request_at_open() ? "yes" : "no");
  flush();

  pio_copies();
  list_copies();
  reference(false);
  reference(true);
  big_twice();
  strided();
  matrices();
  global_raw();
  specials();
  vectors();
  matmuls();
  convolutions();
  pooling();
  wider_shapes();
  refusals();
  widened();
  opened();
  groups();
  // Back-to-back jobs: keep_clocked vs. full clock-gate and reset per job.
  if (use(false, true)) {
    repeat("200 jobs, clocks kept", 200);
    bases_kept();
    repeat("200 jobs, one batch resubmitted", 200, true);
    out("tpu   gates while kept %02x\r\n",
        static_cast<unsigned>(port::clock_gates()));
  }
  if (use(false, false)) {
    out("tpu   gates after %02x, resets word %03x\r\n",
        static_cast<unsigned>(port::clock_gates()),
        static_cast<unsigned>(port::resets_word()));
    repeat("200 jobs, reset each", 200);
  }
  overlap();

  const port::Counts c = port::counts();
  out("tpu: %u passed, %u failed, %u probes; port: %u claims, %u resets, %u "
      "recoveries, %u aborts; gates %02x\r\n",
      g_pass, g_fail, g_probe, static_cast<unsigned>(c.claims),
      static_cast<unsigned>(c.resets), static_cast<unsigned>(c.recoveries),
      static_cast<unsigned>(c.aborts),
      static_cast<unsigned>(port::clock_gates()));
  out("tpu: TDMA interrupt: %u groups armed, %u taken, %u stale, %u "
      "unarmed\r\n",
      static_cast<unsigned>(c.arms), static_cast<unsigned>(c.interrupts),
      static_cast<unsigned>(c.stale), static_cast<unsigned>(c.unarmed));
  out("tpu: established: %u passed, %u failed\r\n", g_pass, g_fail);
  flush();
  // The TDMA interrupt (PLIC 52): each job's group armed.
  out("tpu: TDMA interrupt, armed per group (%u unexpected irqs so far)\r\n",
      static_cast<unsigned>(mucore::irq::unexpected_count()));
  flush();
  if (use(true, true)) repeat("200 jobs armed, clocks kept", 200);
  if (use(true, false)) repeat("200 jobs armed, reset each", 200);
  armed_idle_without_tick();
  (void)use(false, false);
  const port::Counts e = port::counts();
  out("tpu: TDMA interrupt: %u groups armed, %u taken, %u stale, %u "
      "unarmed; %u unexpected irqs\r\n",
      static_cast<unsigned>(e.arms), static_cast<unsigned>(e.interrupts),
      static_cast<unsigned>(e.stale), static_cast<unsigned>(e.unarmed),
      static_cast<unsigned>(mucore::irq::unexpected_count()));
  flush();
  // Exercise TDMA drain probe, mid-job handoff quiesce, mid-transfer timeout
  // recovery, and overflow characterization probes.
  out("tpu: draining the TDMA\r\n");
  flush();
  drain_probe();
  if (!g_offline) handoff_mid_job();
  if (!g_offline) {
    out("tpu: a job timed out mid-transfer and the engines reset\r\n");
    flush();
    timeout_and_recovery();
  }
  if (!g_offline) {
    out("tpu: probes: what overflow does\r\n");
    flush();
    overflow_probes();
  }
  if (!g_offline) {
    out("tpu: probes: what the reference leaves open\r\n");
    flush();
    semantics_probes();
  }
  out("tpu: done: %u passed, %u failed, %u probes\r\n", g_pass, g_fail,
      g_probe);
  flush();
}

}  // namespace tpu_suite

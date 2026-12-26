// Host test for the copy and fill loops behind the RV64 memcpy and memset
// (arch/riscv64/mem.hpp): every alignment of both ends, and lengths on both
// sides of the word loop's limits. The sanitizers check each access.
#include <cstddef>
#include <cstdint>

#include "check.hpp"
#include "mucore/arch/riscv64/mem.hpp"

namespace {

constexpr size_t kMax = 80;
alignas(8) unsigned char from[kMax];
alignas(8) unsigned char to[kMax];

unsigned char value(size_t i) {
  return static_cast<unsigned char>(i * 7U + 1U);
}

void reset() {
  for (size_t i = 0; i < kMax; i++) {
    from[i] = value(i);
    to[i] = 0xEEU;
  }
}

// to[at, at + n) holds `want`, and nothing around it changed.
template <typename F>
bool only(size_t at, size_t n, F&& want) {
  for (size_t i = 0; i < kMax; i++) {
    const bool inside = i >= at && i < at + n;
    if (to[i] != (inside ? want(i - at) : 0xEEU)) return false;
  }
  return true;
}

}  // namespace

int main() {
  for (size_t d = 0; d < 16U; d++) {
    for (size_t n = 0; n + 16U <= kMax; n++) {
      for (size_t s = 0; s < 16U; s++) {
        reset();
        CHECK(mucore::mem::copy(to + d, from + s, n) == to + d);
        CHECK(only(d, n, [s](size_t i) { return value(s + i); }));
      }
      reset();
      CHECK(mucore::mem::fill(to + d, 0xA5U, n) == to + d);
      CHECK(only(d, n, [](size_t) { return uint8_t{0xA5U}; }));
    }
  }

  // memmove() copies down over the source: an overlap of 8 or more bytes.
  for (size_t s = 1; s <= 24U; s++) {
    for (size_t n = 0; s + n <= kMax; n++) {
      reset();
      mucore::mem::copy(from, from + s, n);
      bool ok = true;
      for (size_t i = 0; i < kMax; i++) {
        ok = ok && from[i] == value(i < n ? s + i : i);
      }
      CHECK(ok);
    }
  }
  return test::result();
}

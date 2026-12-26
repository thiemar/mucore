// The loops behind memcpy and memset (libc.cpp), apart so that host tests can
// run them. They use 8-byte accesses for all but the ends whenever alignment
// allows it: always for a fill, and for a copy when source and destination are
// equally far from an 8-byte boundary.
#pragma once

#include <cstddef>
#include <cstdint>

// Keep GCC from turning a loop back into a call to memcpy, memset or strlen:
// inside those functions the call would recurse.
#if defined(__GNUC__) && !defined(__clang__)
#define MUCORE_NO_LIBCALLS \
  __attribute__((optimize("no-tree-loop-distribute-patterns")))
#else
#define MUCORE_NO_LIBCALLS
#endif

namespace mucore::mem {

using AliasU64 = uint64_t __attribute__((may_alias));

// Bytes from `p` up to the next 8-byte boundary.
inline size_t to_boundary(const unsigned char* p) {
  return (0U - reinterpret_cast<uintptr_t>(p)) & 7U;
}

MUCORE_NO_LIBCALLS __attribute__((always_inline)) inline void* copy(
    void* dst, const void* src, size_t n) {
  auto* d = static_cast<unsigned char*>(dst);
  const auto* s = static_cast<const unsigned char*>(src);
  const size_t head = to_boundary(d);
  if (head == to_boundary(s) && n >= head + 8U) {
    n -= head;
    for (size_t i = head; i > 0U; i--) *d++ = *s++;
    for (; n >= 8U; n -= 8U, d += 8, s += 8) {
      *reinterpret_cast<AliasU64*>(d) = *reinterpret_cast<const AliasU64*>(s);
    }
  }
  while (n-- > 0U) *d++ = *s++;
  return dst;
}

MUCORE_NO_LIBCALLS __attribute__((always_inline)) inline void* fill(
    void* dst, unsigned char b, size_t n) {
  auto* d = static_cast<unsigned char*>(dst);
  const size_t head = to_boundary(d);
  if (n >= head + 8U) {
    n -= head;
    for (size_t i = head; i > 0U; i--) *d++ = b;
    const uint64_t w = 0x0101010101010101ULL * b;
    for (; n >= 8U; n -= 8U, d += 8) *reinterpret_cast<AliasU64*>(d) = w;
  }
  while (n-- > 0U) *d++ = b;
  return dst;
}

}  // namespace mucore::mem

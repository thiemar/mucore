// The C library subset µcore uses, for RV64 targets, which link without a C
// library (the toolchains at hand carry RV32 libraries only): mem*, str*,
// snprintf without floating point, and the C++ runtime hooks a program without
// heap or exceptions still references.  Nothing here allocates; operator delete
// and pure virtual calls trap, which records a fault and resets.
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>

// GCC turns copy and fill loops into calls to memcpy and memset; inside them
// that would recurse.
#define MUCORE_NO_LIBCALLS \
  __attribute__((optimize("no-tree-loop-distribute-patterns")))

extern "C" {

MUCORE_NO_LIBCALLS void* memcpy(void* dst, const void* src, size_t n) {
  auto* d = static_cast<unsigned char*>(dst);
  const auto* s = static_cast<const unsigned char*>(src);
  if (((reinterpret_cast<uintptr_t>(d) | reinterpret_cast<uintptr_t>(s)) &
       7U) == 0U) {
    for (; n >= 8U; n -= 8U, d += 8, s += 8) {
      *reinterpret_cast<uint64_t*>(d) = *reinterpret_cast<const uint64_t*>(s);
    }
  }
  while (n-- > 0U) *d++ = *s++;
  return dst;
}

MUCORE_NO_LIBCALLS void* memmove(void* dst, const void* src, size_t n) {
  auto* d = static_cast<unsigned char*>(dst);
  const auto* s = static_cast<const unsigned char*>(src);
  if (d == s || n == 0U) return dst;
  if (d < s || d >= s + n) return memcpy(dst, src, n);
  while (n-- > 0U) d[n] = s[n];
  return dst;
}

MUCORE_NO_LIBCALLS void* memset(void* dst, int c, size_t n) {
  auto* d = static_cast<unsigned char*>(dst);
  const auto b = static_cast<unsigned char>(c);
  if ((reinterpret_cast<uintptr_t>(d) & 7U) == 0U) {
    const uint64_t w = 0x0101010101010101ULL * b;
    for (; n >= 8U; n -= 8U, d += 8) *reinterpret_cast<uint64_t*>(d) = w;
  }
  while (n-- > 0U) *d++ = b;
  return dst;
}

int memcmp(const void* a, const void* b, size_t n) {
  const auto* p = static_cast<const unsigned char*>(a);
  const auto* q = static_cast<const unsigned char*>(b);
  for (size_t i = 0; i < n; i++) {
    if (p[i] != q[i]) return p[i] < q[i] ? -1 : 1;
  }
  return 0;
}

size_t strlen(const char* s) {
  size_t n = 0;
  while (s[n] != '\0') n++;
  return n;
}

size_t strnlen(const char* s, size_t max) {
  size_t n = 0;
  while (n < max && s[n] != '\0') n++;
  return n;
}

int strcmp(const char* a, const char* b) {
  while (*a != '\0' && *a == *b) {
    a++;
    b++;
  }
  const auto x = static_cast<unsigned char>(*a);
  const auto y = static_cast<unsigned char>(*b);
  return x < y ? -1 : (x > y ? 1 : 0);
}

int strncmp(const char* a, const char* b, size_t n) {
  for (size_t i = 0; i < n; i++) {
    const auto x = static_cast<unsigned char>(a[i]);
    const auto y = static_cast<unsigned char>(b[i]);
    if (x != y) return x < y ? -1 : 1;
    if (x == 0U) return 0;
  }
  return 0;
}

}  // extern "C"

namespace {

// Output into a buffer of `size` bytes, counting what would have been written.
struct Sink {
  char* buf;
  size_t size;
  size_t len;

  void put(char c) {
    if (len + 1U < size) buf[len] = c;
    len++;
  }
  void pad(char c, int n) {
    for (int i = 0; i < n; i++) put(c);
  }
};

// One integer conversion: digits of v in base, with sign, width, zero fill and
// precision.
void put_int(Sink& out, uint64_t v, bool negative, unsigned base, bool upper,
             int width, int precision, bool left, char fill_char, char sign) {
  char digits[24];
  int n = 0;
  const char* set = upper ? "0123456789ABCDEF" : "0123456789abcdef";
  do {
    digits[n++] = set[v % base];
    v /= base;
  } while (v != 0U);
  if (precision == 0 && n == 1 && digits[0] == '0') n = 0;
  const int zeros = precision > n ? precision - n : 0;
  const char lead = negative ? '-' : sign;
  const int body = n + zeros + (lead != '\0' ? 1 : 0);
  const int gap = width > body ? width - body : 0;
  const bool zero_fill = fill_char == '0' && !left && precision < 0;
  if (!left && !zero_fill) out.pad(' ', gap);
  if (lead != '\0') out.put(lead);
  if (zero_fill) out.pad('0', gap);
  out.pad('0', zeros);
  while (n > 0) out.put(digits[--n]);
  if (left) out.pad(' ', gap);
}

}  // namespace

extern "C" {

// %d %i %u %x %X %o %c %s %p %% with flags - 0 + space, width and precision (*
// included) and the length modifiers hh h l ll z j t.  No floating point: µcore
// formats floats itself.
int vsnprintf(char* buf, size_t size, const char* fmt, va_list ap) {
  Sink out{buf, size, 0};
  for (const char* p = fmt; *p != '\0'; p++) {
    if (*p != '%') {
      out.put(*p);
      continue;
    }
    p++;
    bool left = false;
    char fill = ' ';
    char sign = '\0';
    for (;; p++) {
      if (*p == '-') {
        left = true;
      } else if (*p == '0') {
        fill = '0';
      } else if (*p == '+') {
        sign = '+';
      } else if (*p == ' ') {
        if (sign == '\0') sign = ' ';
      } else {
        break;
      }
    }
    int width = 0;
    if (*p == '*') {
      width = va_arg(ap, int);
      if (width < 0) {
        left = true;
        width = -width;
      }
      p++;
    } else {
      while (*p >= '0' && *p <= '9') width = width * 10 + (*p++ - '0');
    }
    int precision = -1;
    if (*p == '.') {
      p++;
      precision = 0;
      if (*p == '*') {
        precision = va_arg(ap, int);
        p++;
      } else {
        while (*p >= '0' && *p <= '9')
          precision = precision * 10 + (*p++ - '0');
      }
    }
    int length = 0;  // 1 l, 2 ll/z/j/t, -1 h, -2 hh
    if (*p == 'h') {
      length = -1;
      if (*++p == 'h') {
        length = -2;
        p++;
      }
    } else if (*p == 'l') {
      length = 1;
      if (*++p == 'l') {
        length = 2;
        p++;
      }
    } else if (*p == 'z' || *p == 'j' || *p == 't') {
      length = 2;
      p++;
    }
    const char conv = *p;
    if (conv == '\0') break;
    switch (conv) {
      case 'd':
      case 'i': {
        int64_t v = 0;
        if (length >= 1) {
          v = length == 1 ? va_arg(ap, long) : va_arg(ap, long long);
        } else {
          v = va_arg(ap, int);
          if (length == -1) {
            const auto u = static_cast<uint16_t>(v);
            v = u >= 0x8000U ? static_cast<int64_t>(u) - 0x10000 : u;
          }
          if (length == -2) {
            const auto u = static_cast<uint8_t>(v);
            v = u >= 0x80U ? static_cast<int64_t>(u) - 0x100 : u;
          }
        }
        const bool negative = v < 0;
        const uint64_t mag =
            negative ? 0U - static_cast<uint64_t>(v) : static_cast<uint64_t>(v);
        put_int(out, mag, negative, 10U, false, width, precision, left, fill,
                sign);
        break;
      }
      case 'u':
      case 'x':
      case 'X':
      case 'o': {
        uint64_t v = 0;
        if (length >= 1) {
          v = length == 1 ? va_arg(ap, unsigned long)
                          : va_arg(ap, unsigned long long);
        } else {
          v = va_arg(ap, unsigned int);
          if (length == -1) v = static_cast<uint16_t>(v);
          if (length == -2) v = static_cast<uint8_t>(v);
        }
        const unsigned base = conv == 'u' ? 10U : (conv == 'o' ? 8U : 16U);
        put_int(out, v, false, base, conv == 'X', width, precision, left, fill,
                '\0');
        break;
      }
      case 'p': {
        const auto v = reinterpret_cast<uintptr_t>(va_arg(ap, void*));
        out.put('0');
        out.put('x');
        put_int(out, v, false, 16U, false, width > 2 ? width - 2 : 0, -1, left,
                fill, '\0');
        break;
      }
      case 'c': {
        const int gap = width > 1 ? width - 1 : 0;
        if (!left) out.pad(' ', gap);
        out.put(static_cast<char>(va_arg(ap, int)));
        if (left) out.pad(' ', gap);
        break;
      }
      case 's': {
        const char* s = va_arg(ap, const char*);
        if (s == nullptr) s = "(null)";
        const size_t n = precision >= 0
                             ? strnlen(s, static_cast<size_t>(precision))
                             : strlen(s);
        const int gap =
            width > static_cast<int>(n) ? width - static_cast<int>(n) : 0;
        if (!left) out.pad(' ', gap);
        for (size_t i = 0; i < n; i++) out.put(s[i]);
        if (left) out.pad(' ', gap);
        break;
      }
      case '%':
        out.put('%');
        break;
      default:  // unsupported (floating point among them): show it was there
        out.put('?');
        break;
    }
  }
  if (size > 0U) buf[out.len < size ? out.len : size - 1U] = '\0';
  return static_cast<int>(out.len);
}

int snprintf(char* buf, size_t size, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  const int n = vsnprintf(buf, size, fmt, ap);
  va_end(ap);
  return n;
}

[[noreturn]] void abort() { __builtin_trap(); }

// Static destructors are never run: a firmware image does not exit.  The names
// below are the C++ ABI's.
// NOLINTBEGIN(bugprone-reserved-identifier)
int atexit(void (*)()) { return 0; }
void* __dso_handle = nullptr;

[[noreturn]] void __cxa_pure_virtual() { __builtin_trap(); }
// NOLINTEND(bugprone-reserved-identifier)

}  // extern "C"

// Virtual destructors reference these; nothing is ever allocated, so a call is
// a bug.
void operator delete(void*) noexcept { __builtin_trap(); }
void operator delete(void*, size_t) noexcept { __builtin_trap(); }

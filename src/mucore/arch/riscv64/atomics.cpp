// Single-core RV64 atomic builtins (__atomic_*) implemented by masking machine
// interrupts.
//
// µcore compiles without the RISC-V 'A' extension so GCC emits calls to these
// helpers for std::atomic read-modify-write operations (aligned loads and
// stores remain inline). Because the two C906 cores are not cache-coherent,
// atomicity applies only against interrupts on this core (working identically
// on cached and uncached memory).
#include <cstdint>

namespace {

__attribute__((always_inline)) inline uint64_t irq_save() {
  uint64_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  return mstatus;
}

__attribute__((always_inline)) inline void irq_restore(uint64_t mstatus) {
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

// Unsigned parameter types for GCC __atomic_*_N libcalls on LP64.
template <int N>
struct Word;
template <>
struct Word<1> {
  using type = unsigned char;
};
template <>
struct Word<2> {
  using type = unsigned short;
};
template <>
struct Word<4> {
  using type = unsigned int;
};
template <>
struct Word<8> {
  using type = unsigned long;
};

template <typename T>
volatile T* word(volatile void* ptr) {
  return static_cast<volatile T*>(ptr);
}

template <typename T>
T load(const volatile void* ptr) {
  const uint64_t m = irq_save();
  const T v = *static_cast<const volatile T*>(ptr);
  irq_restore(m);
  return v;
}

template <typename T>
void store(volatile void* ptr, T val) {
  const uint64_t m = irq_save();
  *word<T>(ptr) = val;
  irq_restore(m);
}

template <typename T>
bool compare_exchange(volatile void* ptr, void* expected, T desired) {
  const uint64_t m = irq_save();
  volatile T* p = word<T>(ptr);
  T* e = static_cast<T*>(expected);
  const T cur = *p;
  const bool ok = cur == *e;
  if (ok) {
    *p = desired;
  } else {
    *e = cur;
  }
  irq_restore(m);
  return ok;
}

// Return the previous value and store f(previous, val).
template <typename T, typename F>
T fetch(volatile void* ptr, T val, F f) {
  const uint64_t m = irq_save();
  volatile T* p = word<T>(ptr);
  const T old = *p;
  *p = static_cast<T>(f(old, val));
  irq_restore(m);
  return old;
}

template <typename T>
T exchange(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T, T v) { return v; });
}
template <typename T>
T fetch_add(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T a, T b) { return a + b; });
}
template <typename T>
T fetch_sub(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T a, T b) { return a - b; });
}
template <typename T>
T fetch_and(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T a, T b) { return a & b; });
}
template <typename T>
T fetch_or(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T a, T b) { return a | b; });
}
template <typename T>
T fetch_xor(volatile void* ptr, T val) {
  return fetch(ptr, val, [](T a, T b) { return a ^ b; });
}

}  // namespace

// Memory-order arguments are ignored; masking interrupts on a single core
// provides sequential consistency.
#define MUCORE_DEFINE_ATOMICS(N)                                              \
  extern "C" {                                                                \
  Word<(N)>::type __atomic_load_##N(const volatile void* p, int) {            \
    return load<Word<(N)>::type>(p);                                          \
  }                                                                           \
  void __atomic_store_##N(volatile void* p, Word<(N)>::type v, int) {         \
    store(p, v);                                                              \
  }                                                                           \
  Word<(N)>::type __atomic_exchange_##N(volatile void* p, Word<(N)>::type v,  \
                                        int) {                                \
    return exchange(p, v);                                                    \
  }                                                                           \
  /* GCC's built-in declaration takes 6 args (with weak), while libatomic */  \
  /* calls pass 5 args (ptr, expected, desired, success_mo, failure_mo). */   \
  bool mucore_cas_##N(volatile void* p, void* e, Word<(N)>::type d, int,      \
                      int) asm("__atomic_compare_exchange_" #N);              \
  bool mucore_cas_##N(volatile void* p, void* e, Word<(N)>::type d, int,      \
                      int) {                                                  \
    return compare_exchange(p, e, d);                                         \
  }                                                                           \
  Word<(N)>::type __atomic_fetch_add_##N(volatile void* p, Word<(N)>::type v, \
                                         int) {                               \
    return fetch_add(p, v);                                                   \
  }                                                                           \
  Word<(N)>::type __atomic_fetch_sub_##N(volatile void* p, Word<(N)>::type v, \
                                         int) {                               \
    return fetch_sub(p, v);                                                   \
  }                                                                           \
  Word<(N)>::type __atomic_fetch_and_##N(volatile void* p, Word<(N)>::type v, \
                                         int) {                               \
    return fetch_and(p, v);                                                   \
  }                                                                           \
  Word<(N)>::type __atomic_fetch_or_##N(volatile void* p, Word<(N)>::type v,  \
                                        int) {                                \
    return fetch_or(p, v);                                                    \
  }                                                                           \
  Word<(N)>::type __atomic_fetch_xor_##N(volatile void* p, Word<(N)>::type v, \
                                         int) {                               \
    return fetch_xor(p, v);                                                   \
  }                                                                           \
  }

MUCORE_DEFINE_ATOMICS(1)
MUCORE_DEFINE_ATOMICS(2)
MUCORE_DEFINE_ATOMICS(4)
MUCORE_DEFINE_ATOMICS(8)

extern "C" bool __atomic_test_and_set(volatile void* p, int) {
  return exchange<unsigned char>(p, 1U) != 0U;
}

// Bare-metal single-core RV32IMC atomic builtins (__atomic_*).
// ESP32-C3 lacks the RISC-V 'A' extension and bare-metal libgcc omits RMW
// atomics, so std::atomic<T> in mucore::core (SpscRing, Scheduler) links here.
// All routines live in .iram.text so IRAM ISRs never execute from XIP flash.
#include <cstdint>

namespace {

__attribute__((always_inline)) inline uint32_t irq_save() {
  uint32_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  return mstatus;
}

__attribute__((always_inline)) inline void irq_restore(uint32_t mstatus) {
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

}  // namespace

#define MUCORE_IRAM __attribute__((section(".iram.text"), used))

#define MUCORE_DEFINE_ATOMICS(N, T)                                         \
  extern "C" {                                                              \
  MUCORE_IRAM T __atomic_load_##N(const volatile void* ptr, int) {          \
    const uint32_t m = irq_save();                                          \
    const T v = *reinterpret_cast<const volatile T*>(ptr);                  \
    irq_restore(m);                                                         \
    return v;                                                               \
  }                                                                         \
  MUCORE_IRAM void __atomic_store_##N(volatile void* ptr, T val, int) {     \
    const uint32_t m = irq_save();                                          \
    *reinterpret_cast<volatile T*>(ptr) = val;                              \
    irq_restore(m);                                                         \
  }                                                                         \
  MUCORE_IRAM T __atomic_exchange_##N(volatile void* ptr, T val, int) {     \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = val;                                                               \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  MUCORE_IRAM bool __atomic_compare_exchange_##N(volatile void* ptr,        \
                                                 void* expected, T desired, \
                                                 bool, int, int) {          \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    auto* e = reinterpret_cast<T*>(expected);                               \
    const T cur = *p;                                                       \
    bool ok = false;                                                        \
    if (cur == *e) {                                                        \
      *p = desired;                                                         \
      ok = true;                                                            \
    } else {                                                                \
      *e = cur;                                                             \
    }                                                                       \
    irq_restore(m);                                                         \
    return ok;                                                              \
  }                                                                         \
  MUCORE_IRAM T __atomic_fetch_add_##N(volatile void* ptr, T val, int) {    \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = static_cast<T>(old + val);                                         \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  MUCORE_IRAM T __atomic_fetch_sub_##N(volatile void* ptr, T val, int) {    \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = static_cast<T>(old - val);                                         \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  MUCORE_IRAM T __atomic_fetch_and_##N(volatile void* ptr, T val, int) {    \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = static_cast<T>(old & val);                                         \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  MUCORE_IRAM T __atomic_fetch_or_##N(volatile void* ptr, T val, int) {     \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = static_cast<T>(old | val);                                         \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  MUCORE_IRAM T __atomic_fetch_xor_##N(volatile void* ptr, T val, int) {    \
    const uint32_t m = irq_save();                                          \
    auto* p = reinterpret_cast<volatile T*>(ptr);                           \
    const T old = *p;                                                       \
    *p = static_cast<T>(old ^ val);                                         \
    irq_restore(m);                                                         \
    return old;                                                             \
  }                                                                         \
  }

static_assert(sizeof(unsigned char) == 1);
static_assert(sizeof(unsigned short) == 2);
static_assert(sizeof(unsigned int) == 4);

MUCORE_DEFINE_ATOMICS(1, unsigned char)
MUCORE_DEFINE_ATOMICS(2, unsigned short)
MUCORE_DEFINE_ATOMICS(4, unsigned int)

extern "C" MUCORE_IRAM bool __atomic_test_and_set(volatile void* ptr, int) {
  const uint32_t m = irq_save();
  auto* p = reinterpret_cast<volatile uint8_t*>(ptr);
  const bool prev = (*p != 0U);
  *p = 1U;
  irq_restore(m);
  return prev;
}

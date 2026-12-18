// T-Head C906 (RV64) L1 cache management for SG2002 (both C906 cores).
//
// C906 implements 32 KiB I-cache and 32 KiB D-cache with 64-byte lines and
// non-standard vendor CSRs/instructions (XTheadCmo, XTheadSync). The two C906
// cores and DMA masters (TPU/TDMA) are not hardware cache-coherent, so shared
// DDR and SRAM buffers require explicit line maintenance:
//   - dcache_clean()            after CPU writes read by another core or DMA
//   - dcache_clean_invalidate() before another core or DMA writes a buffer
//   - dcache_invalidate()       after another core or DMA writes a buffer
//
// Callers of dcache_invalidate() must ensure buffers are 64-byte aligned and
// sized to multiples of 64 bytes so invalidation never discards adjacent dirty
// CPU data. In flat M-mode (satp == 0), SG2002's hardwired SYSMAP marks MMIO
// regions strongly ordered / non-cacheable and DRAM/SRAM cacheable.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore::cache {

inline constexpr size_t kLineBytes = 64U;

namespace detail {
inline constexpr uint64_t kMxstatusTheadIsaEe = 1ULL << 22U;
// mhcr (0x7c1): IE | DE | WA | WB | RS | BPE | BTB (0x7f).
inline constexpr uint64_t kMhcrDe = 1ULL << 1U;
inline constexpr uint64_t kMhcrDcacheOn = 0x7FU;
inline constexpr uint64_t kMhcrDcacheOff = 0x0EU;  // DE | WA | WB
// mhint (0x7c5): DPLD | AMR=1 | IPLD | D_DIS=3 (CV181x C906 default).
inline constexpr uint64_t kMhintDcacheOn = 0x610CU;
inline constexpr uint64_t kMhintDcacheOff = 0x600CU;  // DPLD | AMR | D_DIS
}  // namespace detail

inline bool dcache_enabled() {
#if defined(__riscv)
  uint64_t mhcr = 0;
  __asm volatile("csrr %0, 0x7c1" : "=r"(mhcr));
  return (mhcr & detail::kMhcrDe) != 0U;
#else
  return false;
#endif
}

// Order prior memory/MMIO accesses and wait for bus/cache completion globally.
inline void sync() {
#if defined(__riscv)
  __asm volatile(
      "fence iorw, iorw\n"
      ".4byte 0x0190000b\n"  // th.sync.s
      ::
          : "memory");
#endif
}

// Invalidate all D-cache tags (if disabled) and enable D-cache, write-back,
// write-allocate, and data prefetching. Safe to call when already enabled.
inline void dcache_enable() {
#if defined(__riscv)
  uint64_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  __asm volatile("csrs 0x7c0, %0" ::"r"(detail::kMxstatusTheadIsaEe)
                 : "memory");
  if (!dcache_enabled()) {
    __asm volatile(
        ".4byte 0x0020000b\n"  // th.dcache.iall
        ".4byte 0x0180000b\n"  // th.sync
        "csrs 0x7c1, %0\n"     // mhcr |= IE|DE|WA|WB|RS|BPE|BTB
        "csrs 0x7c5, %1\n"     // mhint |= DPLD|AMR|IPLD|D_DIS
        ".4byte 0x01a0000b\n"  // th.sync.i
        "fence iorw, iorw\n"
        :
        : "r"(detail::kMhcrDcacheOn), "r"(detail::kMhintDcacheOn)
        : "memory");
  }
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
#endif
}

// Atomically clean, invalidate, and disable D-cache (no memory accesses occur
// between th.dcache.ciall and clearing mhcr.DE).
inline void dcache_disable() {
#if defined(__riscv)
  uint64_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  __asm volatile("csrs 0x7c0, %0" ::"r"(detail::kMxstatusTheadIsaEe)
                 : "memory");
  if (dcache_enabled()) {
    __asm volatile(
        ".4byte 0x0030000b\n"  // th.dcache.ciall
        ".4byte 0x0180000b\n"  // th.sync
        "csrc 0x7c1, %0\n"     // clear mhcr DE|WA|WB
        "csrc 0x7c5, %1\n"     // clear mhint data prefetch hints
        ".4byte 0x0180000b\n"  // th.sync
        "fence iorw, iorw\n"
        :
        : "r"(detail::kMhcrDcacheOff), "r"(detail::kMhintDcacheOff)
        : "memory");
  }
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
#endif
}

inline void dcache_clean_all() {
#if defined(__riscv)
  if (dcache_enabled()) {
    __asm volatile(
        ".4byte 0x0010000b\n"  // th.dcache.call
        "fence iorw, iorw\n"
        ".4byte 0x0190000b\n"  // th.sync.s
        ::
            : "memory");
  } else {
    sync();
  }
#endif
}

inline void dcache_clean_invalidate_all() {
#if defined(__riscv)
  if (dcache_enabled()) {
    __asm volatile(
        ".4byte 0x0030000b\n"  // th.dcache.ciall
        "fence iorw, iorw\n"
        ".4byte 0x0190000b\n"  // th.sync.s
        ::
            : "memory");
  } else {
    sync();
  }
#endif
}

// Clean (write back) all 64-byte D-cache lines covering [addr, addr + bytes).
inline void dcache_clean(uintptr_t addr, size_t bytes) {
  if (bytes == 0U) return;
#if defined(__riscv)
  if (dcache_enabled()) {
    uintptr_t p = addr & ~uintptr_t{kLineBytes - 1U};
    const size_t n =
        ((addr & (kLineBytes - 1U)) + bytes + (kLineBytes - 1U)) / kLineBytes;
    for (size_t i = 0; i < n; ++i, p += kLineBytes) {
      __asm volatile(".insn i 0x0b, 0, x0, %0, 0x029" ::"r"(p) : "memory");
    }
  }
  sync();
#else
  (void)addr;
#endif
}

// Invalidate all 64-byte D-cache lines covering [addr, addr + bytes).
// Buffer must be 64-byte aligned and sized to whole lines to avoid discarding
// unrelated dirty data on edge lines.
inline void dcache_invalidate(uintptr_t addr, size_t bytes) {
  if (bytes == 0U) return;
#if defined(__riscv)
  if (dcache_enabled()) {
    uintptr_t p = addr & ~uintptr_t{kLineBytes - 1U};
    const size_t n =
        ((addr & (kLineBytes - 1U)) + bytes + (kLineBytes - 1U)) / kLineBytes;
    for (size_t i = 0; i < n; ++i, p += kLineBytes) {
      __asm volatile(".insn i 0x0b, 0, x0, %0, 0x02a" ::"r"(p) : "memory");
    }
  }
  sync();
#else
  (void)addr;
#endif
}

// Clean and invalidate all 64-byte D-cache lines covering [addr, addr + bytes).
inline void dcache_clean_invalidate(uintptr_t addr, size_t bytes) {
  if (bytes == 0U) return;
#if defined(__riscv)
  if (dcache_enabled()) {
    uintptr_t p = addr & ~uintptr_t{kLineBytes - 1U};
    const size_t n =
        ((addr & (kLineBytes - 1U)) + bytes + (kLineBytes - 1U)) / kLineBytes;
    for (size_t i = 0; i < n; ++i, p += kLineBytes) {
      __asm volatile(".insn i 0x0b, 0, x0, %0, 0x02b" ::"r"(p) : "memory");
    }
  }
  sync();
#else
  (void)addr;
#endif
}

inline void dcache_clean(const volatile void* ptr, size_t bytes) {
  dcache_clean(reinterpret_cast<uintptr_t>(ptr), bytes);
}

inline void dcache_invalidate(const volatile void* ptr, size_t bytes) {
  dcache_invalidate(reinterpret_cast<uintptr_t>(ptr), bytes);
}

inline void dcache_clean_invalidate(const volatile void* ptr, size_t bytes) {
  dcache_clean_invalidate(reinterpret_cast<uintptr_t>(ptr), bytes);
}

inline void icache_invalidate_all() {
#if defined(__riscv)
  __asm volatile(
      "fence.i\n"
      ".4byte 0x0100000b\n"  // th.icache.iall
      ".4byte 0x01a0000b\n"  // th.sync.i
      ::
          : "memory");
#endif
}

}  // namespace mucore::cache

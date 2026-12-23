#include "mucore/arch/cortex_m/irq.hpp"

#include <atomic>

#include "chip_defs.hpp"

extern "C" const mucore::irq::Handler vector_table[16];

namespace mucore::irq {

namespace {

constexpr int vector_count = 16 + MUCORE_IRQ_COUNT;
constexpr uint32_t align_bytes = vector_count * 4 <= 256    ? 256
                                 : vector_count * 4 <= 512  ? 512
                                 : vector_count * 4 <= 1024 ? 1024
                                                            : 2048;
// The linker scripts put .bss.ram_vectors where its alignment wastes the least
// RAM. init() fills every entry.
alignas(align_bytes) __attribute__((section(".bss.ram_vectors"))) Handler
    ram_vectors[vector_count];

std::atomic<uint32_t> unexpected{0};

void unexpected_irq() {
  const int n = static_cast<int>(__get_IPSR()) - 16;
  if (n >= 0) NVIC_DisableIRQ(static_cast<IRQn_Type>(n));
  unexpected.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace

void init() {
  const Handler* flash = vector_table;
  for (int i = 0; i < 16; i++) ram_vectors[i] = flash[i];
  for (int i = 16; i < vector_count; i++) ram_vectors[i] = unexpected_irq;
  __DSB();
  SCB->VTOR = reinterpret_cast<uint32_t>(ram_vectors);
  __DSB();
  __ISB();
}

void set_handler(int n, Handler handler) {
  ram_vectors[16 + n] = handler;
  __DSB();
}

void enable(int n, uint8_t priority) {
#if (__CORTEX_M == 23)
  constexpr uint8_t lowest = (1U << __NVIC_PRIO_BITS) - 1U;
  if (priority > lowest) priority = lowest;
#endif
  NVIC_SetPriority(static_cast<IRQn_Type>(n), priority);
  NVIC_ClearPendingIRQ(static_cast<IRQn_Type>(n));
  NVIC_EnableIRQ(static_cast<IRQn_Type>(n));
}

void attach(int n, Handler handler, uint8_t priority) {
  set_handler(n, handler);
  enable(n, priority);
}

void disable(int n) { NVIC_DisableIRQ(static_cast<IRQn_Type>(n)); }

uint32_t unexpected_count() {
  return unexpected.load(std::memory_order_relaxed);
}

}  // namespace mucore::irq

#include "mucore/arch/riscv32/irq.hpp"

#include <atomic>

#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/interrupt_core0_reg.h"
#include "soc/interrupts.h"

namespace mucore::irq {

namespace {

constexpr int kCpuLines = 32;  // CPU lines 1..31 usable; 0 = disconnected
constexpr int kMaxSources = ETS_MAX_INTR_SOURCE;

Handler cpu_handlers[kCpuLines]{};  // null = unexpected
uint8_t source_to_line[kMaxSources]{};
uint32_t allocated_lines_mask = 1U;  // bit 0 reserved (disconnected)
std::atomic<uint32_t> unexpected{0};

// `line` comes from the dispatcher: mcause may already belong to an interrupt
// that nested on top of this one.
__attribute__((section(".iram.text"))) void unexpected_irq(uint32_t line) {
  if (line > 0U && line < static_cast<uint32_t>(kCpuLines)) {
    mmio::clear_bits(INTERRUPT_CORE0_CPU_INT_ENABLE_REG, 1U << line);
  }
  unexpected.fetch_add(1U, std::memory_order_relaxed);
}

uint32_t map_reg_for(int source) {
  return DR_REG_INTERRUPT_CORE0_BASE + static_cast<uint32_t>(source) * 4U;
}

uint32_t pri_reg_for(uint8_t line) {
  return INTERRUPT_CORE0_CPU_INT_PRI_0_REG + static_cast<uint32_t>(line) * 4U;
}

uint8_t alloc_line_for(int source) {
  if (source < 0 || source >= kMaxSources) return 0U;
  if (source_to_line[source] != 0U) return source_to_line[source];
  for (uint8_t line = 1U; line < kCpuLines; line++) {
    if ((allocated_lines_mask & (1U << line)) == 0U) {
      allocated_lines_mask |= (1U << line);
      source_to_line[source] = line;
      return line;
    }
  }
  return 0U;
}

}  // namespace

extern "C" void _vector_table();

void init() {
  __asm volatile("csrci mstatus, 8" ::: "memory");

  mmio::write(INTERRUPT_CORE0_CPU_INT_ENABLE_REG, 0U);
  mmio::write(INTERRUPT_CORE0_CPU_INT_TYPE_REG, 0U);  // level-triggered
  mmio::write(INTERRUPT_CORE0_CPU_INT_CLEAR_REG, 0xFFFFFFFFU);
  mmio::write(INTERRUPT_CORE0_CPU_INT_CLEAR_REG, 0U);
  mmio::write(INTERRUPT_CORE0_CPU_INT_THRESH_REG, 1U);

  for (int s = 0; s < kMaxSources; s++) {
    mmio::write(map_reg_for(s), 0U);
    source_to_line[s] = 0U;
  }
  for (int l = 0; l < kCpuLines; l++) {
    cpu_handlers[l] = nullptr;
    mmio::write(pri_reg_for(static_cast<uint8_t>(l)), 0U);
  }
  allocated_lines_mask = 1U;

  // Vectored mode (bit 0 = 1): entry 0 = exceptions, entries 1..31 = IRQs.
  const uintptr_t mtvec = reinterpret_cast<uintptr_t>(&_vector_table) | 1U;
  __asm volatile("csrw mtvec, %0" ::"r"(mtvec) : "memory");
  __asm volatile("fence rw, rw" ::: "memory");
  __asm volatile("csrsi mstatus, 8" ::: "memory");
}

void set_handler(int source, Handler handler) {
  const uint8_t line = alloc_line_for(source);
  if (line == 0U) return;
  cpu_handlers[line] = handler;
  __asm volatile("fence rw, rw" ::: "memory");
}

void enable(int source, uint8_t priority) {
  const uint8_t line = alloc_line_for(source);
  if (line == 0U) return;
  mmio::write(map_reg_for(source), line);
  mmio::write(pri_reg_for(line), to_hw_priority(priority));
  mmio::set_bits(INTERRUPT_CORE0_CPU_INT_ENABLE_REG, 1U << line);
  __asm volatile("fence rw, rw" ::: "memory");
}

void attach(int source, Handler handler, uint8_t priority) {
  set_handler(source, handler);
  enable(source, priority);
}

void disable(int source) {
  if (source < 0 || source >= kMaxSources) return;
  const uint8_t line = source_to_line[source];
  if (line == 0U) return;
  mmio::clear_bits(INTERRUPT_CORE0_CPU_INT_ENABLE_REG, 1U << line);
  mmio::write(map_reg_for(source), 0U);
  __asm volatile("fence rw, rw" ::: "memory");
}

uint32_t unexpected_count() {
  return unexpected.load(std::memory_order_relaxed);
}

extern "C" __attribute__((section(".iram.text"), used)) void
mucore_riscv_irq_dispatch(uint32_t line) {
  if (line > 0U && line < static_cast<uint32_t>(kCpuLines) &&
      cpu_handlers[line] != nullptr) {
    cpu_handlers[line]();
  } else {
    unexpected_irq(line);
  }
}

}  // namespace mucore::irq

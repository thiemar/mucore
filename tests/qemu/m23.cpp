// M23-compiled runtime verification on QEMU's Armv8-M-compatible M33 model.
// Only the core, NVIC and memory participate; no GD32 peripherals are emulated.
#include <cstdint>

#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/gd32e230/cmsis_device.h"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"

namespace {

int semihost(int op, const void* argument) {
  register int r0 __asm__("r0") = op;
  register const void* r1 __asm__("r1") = argument;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}

[[noreturn]] void finish(const char* message, uint32_t status) {
  semihost(4, message);
  const uint32_t block[] = {0x20026U, status};  // SYS_EXIT_EXTENDED
  semihost(0x20, block);
  __builtin_unreachable();
}

void require(bool condition, const char* failure) {
  if (!condition) finish(failure, 1U);
}

volatile unsigned hits;
uint32_t simulated_us;
void handler() { ++hits; }

constexpr uint32_t after_hardfault = 0x45b988a2U;
constexpr uint32_t after_svc = 0x45b988a3U;
__attribute__((section(".noinit"))) uint32_t phase;
}  // namespace

namespace mucore::platform {
uint64_t time_us() { return simulated_us; }
}  // namespace mucore::platform

int main() {
  if (phase == after_hardfault || phase == after_svc) {
    const auto* fault = mucore::fault::last();
    const uint32_t expected_type = phase == after_hardfault ? 3U : 11U;
    require(fault != nullptr && fault->type == expected_type && fault->pc &&
                fault->lr && (fault->psr & (1U << 24U)) && !fault->cfsr &&
                !fault->hfsr && !fault->mmfar && !fault->bfar,
            "invalid retained fault record\n");
    if (phase == after_svc) {
      require(fault->count == 2U, "fault counter did not persist\n");
      finish("CORTEX_M23_CORE_PASS\n", 0U);
    }
    phase = after_svc;
    __asm volatile("svc #0");
    finish("unhandled SVC returned\n", 1U);
  }

  constexpr auto irqn = EXTI2_3_IRQn;
  mucore::irq::attach(irqn, handler, 12U);
  require(NVIC_GetPriority(irqn) == 3U, "priority wrapped\n");
  mucore::irq::with_ceiling(mucore::irq::prio_device, [] {
    mucore::irq::with_ceiling(mucore::irq::prio_tick,
                              [] { NVIC_SetPendingIRQ(irqn); });
    __DSB();
    __ISB();
    require(hits == 0U && __get_PRIMASK() == 1U, "nested ceiling unmasked\n");
  });
  __DSB();
  __ISB();
  require(hits == 1U && __get_PRIMASK() == 0U, "IRQ did not resume\n");

  auto& sched = mucore::sched::scheduler();
  simulated_us = 0xfffffff0U;
  mucore::sched::GroupConfig group;
  group.fn = [] { simulated_us += 32U; };
  require(sched.add(group), "scheduler add failed\n");
  sched.start();
  sched.on_tick();
  require(sched.stats(0).last_us == 32U, "incorrect scheduler time at wrap\n");

  uint32_t value = 0U;
  require(mucore::fault::guarded_read_u32(&simulated_us, value) &&
              value == simulated_us,
          "valid guarded load failed\n");
  // The AN505 has only 32 KiB of on-chip SRAM at its secure 0x30000000 alias.
  const auto* unmapped = reinterpret_cast<const uint32_t*>(0x30010000U);
  require(!mucore::fault::guarded_read_u32(unmapped, value) && value == 0U &&
              __get_PRIMASK() == 0U,
          "synchronous fault did not return to the caller\n");

  phase = after_hardfault;
  __asm volatile("udf #1");
  finish("undefined instruction returned\n", 1U);
}

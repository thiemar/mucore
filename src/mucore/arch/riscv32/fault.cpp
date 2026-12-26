#include "mucore/arch/riscv32/fault.hpp"

#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/rtc_cntl_reg.h"

namespace mucore::fault {

namespace {

constexpr uint32_t kMagicValue = 0xFA017EC0U;
// Placed in RTC FAST RAM (0x50000000) so it survives software & WDT resets
// untouched by the ESP32-C3 ROM bootloader.
__attribute__((section(".rtc_noinit"))) Record retained;
Record previous;
bool have_previous = false;
volatile uint32_t g_recorded = 0U;  // kMagicValue once `retained` is valid

[[noreturn]] __attribute__((section(".iram.text"))) void system_reset() {
  mmio::set_bits(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_SW_SYS_RST);
  for (;;) {
    __asm volatile("wfi");
  }
}

}  // namespace

extern "C" __attribute__((weak)) void mucore_on_fault() {}

extern "C" [[noreturn]] __attribute__((section(".iram.text"), used)) void
mucore_riscv_fault_record(uint32_t fault_sp, uint32_t fault_ra) {
  // A second fault, from the hook below: keep the first record.
  if (g_recorded == kMagicValue) system_reset();
  uint32_t mepc = 0;
  uint32_t mcause = 0;
  uint32_t mtval = 0;
  uint32_t mstatus = 0;
  __asm volatile("csrr %0, mepc" : "=r"(mepc));
  __asm volatile("csrr %0, mcause" : "=r"(mcause));
  __asm volatile("csrr %0, mtval" : "=r"(mtval));
  __asm volatile("csrr %0, mstatus" : "=r"(mstatus));

  const uint32_t count =
      retained.magic == kMagicValue ? retained.count + 1U : 1U;
  retained = Record{
      kMagicValue, (mcause & 0x7FFFFFFFU) + 1U,
      mepc,        fault_ra,
      mstatus,     fault_sp,
      mcause,      mtval,
      count,
  };
  g_recorded = kMagicValue;
  __asm volatile("fence rw, rw" ::: "memory");
  mucore_on_fault();
  system_reset();
}

void check_previous() {
  if (retained.magic == kMagicValue && retained.type != 0U) {
    previous = retained;
    have_previous = true;
    retained.type = 0U;
  } else if (retained.magic != kMagicValue) {
    retained = Record{kMagicValue, 0, 0, 0, 0, 0, 0, 0, 0};
  }
}

const Record* last() { return have_previous ? &previous : nullptr; }

}  // namespace mucore::fault

extern "C" [[noreturn]] __attribute__((used, noinline)) void __assert_func(
    const char*, int, const char*, const char*) {
  __builtin_trap();
}

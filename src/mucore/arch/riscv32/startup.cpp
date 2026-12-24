// ESP32-C3 RISC-V C++ startup: disarm ROM boot watchdogs, copy .iram.text and
// .data from DROM, zero .bss, initialize fault capture and vectored mtvec,
// enable cycle counter CSRs, run static constructors, and invoke main().
#include <sys/reent.h>

#include <cstdint>

#include "mucore/arch/riscv32/fault.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/rtc_cntl_reg.h"
#include "soc/timer_group_reg.h"

extern "C" {
extern uint32_t _siram_lma_drom, _siram_text, _eiram_text;
extern uint32_t _sidata_drom, _sdata, _edata;
extern uint32_t _sbss, _ebss;
extern void (*__preinit_array_start[])();
extern void (*__preinit_array_end[])();
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();
void mucore_riscv_init();
[[noreturn]] void mucore_riscv_main_returned();
}

namespace {

constexpr uint32_t kWdtWkey = 0x50D83AA1U;
constexpr uint32_t kSwdWkey = 0x8F1D312AU;

void copy_words(uint32_t* dst, const uint32_t* end, const uint32_t* src) {
  while (dst < end) *dst++ = *src++;
}

void zero_words(uint32_t* dst, const uint32_t* end) {
  while (dst < end) *dst++ = 0U;
}

// ESP32-C3 mask ROM enables RTC WDT, Super WDT, and TIMG0 flash-boot MWDT
// before handing off to flash. Disarm them at reset; applications opt in to
// watchdog protection via mucore::platform::watchdog_start().
void disarm_boot_watchdogs() {
  mucore::mmio::write(RTC_CNTL_WDTWPROTECT_REG, kWdtWkey);
  mucore::mmio::write(RTC_CNTL_WDTCONFIG0_REG, 0U);
  mucore::mmio::write(RTC_CNTL_WDTWPROTECT_REG, 0U);

  mucore::mmio::write(RTC_CNTL_SWD_WPROTECT_REG, kSwdWkey);
  mucore::mmio::set_bits(RTC_CNTL_SWD_CONF_REG, RTC_CNTL_SWD_AUTO_FEED_EN);
  mucore::mmio::write(RTC_CNTL_SWD_WPROTECT_REG, 0U);

  mucore::mmio::write(TIMG_WDTWPROTECT_REG(0), kWdtWkey);
  mucore::mmio::write(TIMG_WDTCONFIG0_REG(0), 0U);
  mucore::mmio::write(TIMG_WDTWPROTECT_REG(0), 0U);

  mucore::mmio::write(TIMG_WDTWPROTECT_REG(1), kWdtWkey);
  mucore::mmio::write(TIMG_WDTCONFIG0_REG(1), 0U);
  mucore::mmio::write(TIMG_WDTWPROTECT_REG(1), 0U);
}

void enable_cycle_counter() {
  // ESP32-C3 custom machine performance counter CSRs:
  // mpcer (0x7e0) = 1 (count clock cycles), mpcmr (0x7e1) = 1 (enable).
  __asm volatile("csrw 0x7e0, %0" ::"r"(1U));
  __asm volatile("csrw 0x7e1, %0" ::"r"(1U));
  __asm volatile("csrw 0x7e2, zero");
}

}  // namespace

extern "C" void mucore_riscv_init() {
  disarm_boot_watchdogs();

  copy_words(&_siram_text, &_eiram_text, &_siram_lma_drom);
  __asm volatile("fence.i" ::: "memory");
  copy_words(&_sdata, &_edata, &_sidata_drom);
  zero_words(&_sbss, &_ebss);

  mucore::fault::check_previous();
  mucore::irq::init();
  enable_cycle_counter();

  for (auto f = __preinit_array_start; f < __preinit_array_end; f++) (*f)();
  for (auto f = __init_array_start; f < __init_array_end; f++) (*f)();
}

extern "C" [[noreturn]] void mucore_riscv_main_returned() {
  mucore::mmio::set_bits(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_SW_SYS_RST);
  for (;;) {
    __asm volatile("wfi");
  }
}

extern "C" void Default_Handler() {
  __asm volatile("csrci mstatus, 8" ::: "memory");
  mucore::fault::mucore_on_fault();
  mucore::mmio::set_bits(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_SW_SYS_RST);
  for (;;) {
    __asm volatile("wfi");
  }
}

// Newlib built for ESP32 uses __DYNAMIC_REENT__; return the static global
// _reent struct so formatted I/O (snprintf/sprintf) works with zero heap.
extern "C" struct _reent* __getreent() { return _impure_ptr; }

// No heap allocation: fail _sbrk so accidental malloc cannot collide with the
// stack.
extern "C" void* _sbrk(int) { return reinterpret_cast<void*>(-1); }

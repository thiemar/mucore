// ESP32-C3 timebase (SYSTIMER unit 0 at fixed 16 MHz, comparator 0 at 1 kHz
// for the scheduler tick), TIMG0 MWDT, eFuse UID, and reset primitives.
#include "mucore/hal/platform.hpp"

#include <cstdint>

#include "mucore/arch/riscv32/fault.hpp"
#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/chip.hpp"
#include "mucore/core/scheduler.hpp"
#include "soc/efuse_reg.h"
#include "soc/interrupts.h"
#include "soc/reset_reasons.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/system_reg.h"
#include "soc/systimer_reg.h"
#include "soc/timer_group_reg.h"

namespace mucore::esp32c3::timebase {

namespace {

constexpr uint32_t kSystimerTicksPerUs = 16U;
constexpr uint32_t kTickPeriodTicks = 1000U * kSystimerTicksPerUs;  // 1 kHz

uint64_t read_systimer_ticks() {
  uint64_t ticks = 0ULL;
  // Serialize the shared SYSTIMER_UNIT0 latch-and-read sequence against any
  // preempting ISR (scheduler tick, TWAI, Wi-Fi) so HI and LO always belong
  // to the same snapshot.
  irq::with_ceiling(0U, [&]() {
    mmio::write(SYSTIMER_UNIT0_OP_REG, SYSTIMER_TIMER_UNIT0_UPDATE);
    while ((mmio::read(SYSTIMER_UNIT0_OP_REG) &
            SYSTIMER_TIMER_UNIT0_VALUE_VALID) == 0U) {
    }
    const uint32_t hi = mmio::read(SYSTIMER_UNIT0_VALUE_HI_REG) & 0xFFFFFU;
    const uint32_t lo = mmio::read(SYSTIMER_UNIT0_VALUE_LO_REG);
    ticks = (static_cast<uint64_t>(hi) << 32) | lo;
  });
  return ticks;
}

void tick_isr() {
  mmio::write(SYSTIMER_INT_CLR_REG, SYSTIMER_TARGET0_INT_CLR);
  sched::scheduler().on_tick();
}

}  // namespace

void init() {
  mmio::set_bits(SYSTEM_PERIP_CLK_EN0_REG, SYSTEM_SYSTIMER_CLK_EN);
  mmio::clear_bits(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_SYSTIMER_RST);
  // Stall unit 0 when CPU is halted under JTAG/OCD debug.
  mmio::set_bits(SYSTIMER_CONF_REG, SYSTIMER_CLK_EN |
                                        SYSTIMER_TIMER_UNIT0_WORK_EN |
                                        SYSTIMER_TIMER_UNIT0_CORE0_STALL_EN);
}

void start_tick(uint8_t irq_priority) {
  init();
  mmio::clear_bits(SYSTIMER_CONF_REG, SYSTIMER_TARGET0_WORK_EN);
  mmio::write(SYSTIMER_INT_CLR_REG, SYSTIMER_TARGET0_INT_CLR);

  // Target 0 in periodic mode on Unit 0 (bit 31 = 0), period = 16000 ticks
  // (1000 us = 1 kHz).
  mmio::write(SYSTIMER_TARGET0_CONF_REG,
              SYSTIMER_TARGET0_PERIOD_MODE |
                  (kTickPeriodTicks & SYSTIMER_TARGET0_PERIOD_M));
  mmio::write(SYSTIMER_COMP0_LOAD_REG, SYSTIMER_TIMER_COMP0_LOAD);
  mmio::set_bits(SYSTIMER_INT_ENA_REG, SYSTIMER_TARGET0_INT_ENA);

  irq::attach(ETS_SYSTIMER_TARGET0_INTR_SOURCE, tick_isr, irq_priority);
  mmio::set_bits(SYSTIMER_CONF_REG, SYSTIMER_TARGET0_WORK_EN);
}

}  // namespace mucore::esp32c3::timebase

namespace mucore::platform {

namespace {

constexpr uint32_t kWdtWkey = 0x50D83AA1U;

uint32_t raw_reset_reason() {
  static uint32_t cached = 0;
  static bool have = false;
  if (!have) {
    cached = MUCORE_REG_GET_FIELD(RTC_CNTL_RESET_STATE_REG,
                                  RTC_CNTL_RESET_CAUSE_PROCPU);
    have = true;
  }
  return cached;
}

}  // namespace

uint64_t time_us() {
  return mucore::esp32c3::timebase::read_systimer_ticks() /
         mucore::esp32c3::timebase::kSystimerTicksPerUs;
}

void delay_us(uint32_t us) {
  const uint64_t start = mucore::esp32c3::timebase::read_systimer_ticks();
  const uint64_t ticks = static_cast<uint64_t>(us) *
                         mucore::esp32c3::timebase::kSystimerTicksPerUs;
  while ((mucore::esp32c3::timebase::read_systimer_ticks() - start) < ticks) {
  }
}

size_t unique_id(uint8_t* out, size_t max) {
  if (out == nullptr || max == 0U) return 0U;
  // Factory-programmed 48-bit base MAC address in eFuse (big-endian byte order
  // matching standard MAC representation: mac[0] = MSB).
  const uint32_t lo = mmio::read(EFUSE_RD_MAC_SPI_SYS_0_REG);
  const uint32_t hi = mmio::read(EFUSE_RD_MAC_SPI_SYS_1_REG);
  const uint8_t mac[6] = {
      static_cast<uint8_t>((hi >> 8) & 0xFFU),
      static_cast<uint8_t>(hi & 0xFFU),
      static_cast<uint8_t>((lo >> 24) & 0xFFU),
      static_cast<uint8_t>((lo >> 16) & 0xFFU),
      static_cast<uint8_t>((lo >> 8) & 0xFFU),
      static_cast<uint8_t>(lo & 0xFFU),
  };
  const size_t n = max < 6U ? max : 6U;
  for (size_t i = 0; i < n; i++) out[i] = mac[i];
  return n;
}

void watchdog_start(uint32_t timeout_ms) {
  if (timeout_ms == 0U) timeout_ms = 1U;
  mmio::set_bits(SYSTEM_PERIP_CLK_EN0_REG, SYSTEM_TIMERGROUP_CLK_EN);
  mmio::clear_bits(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_TIMERGROUP_RST);

  mmio::write(TIMG_WDTWPROTECT_REG(0), kWdtWkey);
  mmio::write(TIMG_WDTCONFIG0_REG(0), 0U);
  // Clock TIMG0 MWDT from 40 MHz XTAL / 40000 = 1 kHz (1 ms per tick).
  mmio::write(TIMG_WDTCONFIG1_REG(0), 40000U << TIMG_WDT_CLK_PRESCALE_S);
  mmio::write(TIMG_WDTCONFIG2_REG(0), timeout_ms);
  mmio::write(
      TIMG_WDTCONFIG0_REG(0),
      TIMG_WDT_EN | (3U << TIMG_WDT_STG0_S) |  // stage 0 -> system reset
          TIMG_WDT_USE_XTAL | TIMG_WDT_CONF_UPDATE_EN |
          (7U << TIMG_WDT_SYS_RESET_LENGTH_S) |
          (7U << TIMG_WDT_CPU_RESET_LENGTH_S) | TIMG_WDT_PROCPU_RESET_EN);
  mmio::write(TIMG_WDTFEED_REG(0), 1U);
  mmio::write(TIMG_WDTWPROTECT_REG(0), 0U);
}

void watchdog_kick() {
  mmio::write(TIMG_WDTWPROTECT_REG(0), kWdtWkey);
  mmio::write(TIMG_WDTFEED_REG(0), 1U);
  mmio::write(TIMG_WDTWPROTECT_REG(0), 0U);
}

[[noreturn]] void reset() {
  __asm volatile("fence rw, rw" ::: "memory");
  mmio::set_bits(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_SW_SYS_RST);
  for (;;) {
    __asm volatile("wfi");
  }
}

const char* reset_cause() {
  switch (raw_reset_reason()) {
    case RESET_REASON_CHIP_POWER_ON:
      return "power-on";
    case RESET_REASON_CORE_SW:
    case RESET_REASON_CPU0_SW:
      return "software";
    case RESET_REASON_CORE_DEEP_SLEEP:
      return "deep-sleep";
    case RESET_REASON_CORE_MWDT0:
    case RESET_REASON_CPU0_MWDT0:
    case RESET_REASON_CORE_MWDT1:
    case RESET_REASON_CPU0_MWDT1:
      return "main watchdog";
    case RESET_REASON_CORE_RTC_WDT:
    case RESET_REASON_CPU0_RTC_WDT:
    case RESET_REASON_SYS_RTC_WDT:
      return "rtc watchdog";
    case RESET_REASON_SYS_SUPER_WDT:
      return "super watchdog";
    case RESET_REASON_SYS_BROWN_OUT:
      return "brown-out";
    case RESET_REASON_CORE_USB_UART:
    case RESET_REASON_CORE_USB_JTAG:
      return "usb";
    default:
      return "unknown";
  }
}

bool reset_was_abnormal() {
  if (fault::last() != nullptr) return true;
  switch (raw_reset_reason()) {
    case RESET_REASON_CORE_SW:
    case RESET_REASON_CPU0_SW:
    case RESET_REASON_CORE_MWDT0:
    case RESET_REASON_CPU0_MWDT0:
    case RESET_REASON_CORE_MWDT1:
    case RESET_REASON_CPU0_MWDT1:
    case RESET_REASON_CORE_RTC_WDT:
    case RESET_REASON_CPU0_RTC_WDT:
    case RESET_REASON_SYS_RTC_WDT:
    case RESET_REASON_SYS_SUPER_WDT:
    case RESET_REASON_SYS_BROWN_OUT:
    case RESET_REASON_SYS_CLK_GLITCH:
    case RESET_REASON_CORE_PWR_GLITCH:
      return true;
    default:
      return false;
  }
}

}  // namespace mucore::platform

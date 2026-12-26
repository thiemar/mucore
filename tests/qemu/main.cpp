// Bare-metal Cortex-M4F QEMU verification suite for µcore.
// Executes mucore/arch/cortex_m/{startup,irq,sched_backend,fault}.cpp,
// mucore/mubl/mubl.cpp, and mucore/core/{crc,scheduler,spsc_ring,can_timing}
// on real ARMv7E-M emulation (mps2-an386) including real NVIC preemption,
// SysTick rate-group ticking, µBL stamped descriptor/handoff reads, and a
// live UsageFault (divide-by-zero) captured across NVIC_SystemReset().
#include <cmath>
#include <cstdint>
#include <cstring>

#include "cmsis_device.h"
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/core/can_timing.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"
#include "mucore/mubl/mubl.hpp"

extern "C" {
uint32_t SystemCoreClock = 25000000U;
void* _sbrk(int);
}

namespace {

constexpr uint32_t kStagePostFault = 0x51454D55U;  // "QEMU"
constexpr uint32_t kFaultHookMagic = 0x53414645U;  // "SAFE"

__attribute__((section(".noinit"))) uint32_t g_boot_stage;
__attribute__((section(".noinit"))) uint32_t g_fault_hook_ran;

// Startup invariants: .data copy, .bss zeroing, global C++ constructor
// execution.
volatile uint32_t g_data_magic = 0x13579BDFU;
volatile uint32_t g_bss_zero;
volatile uint32_t g_ctor_ran = 0;

struct CtorProbe {
  CtorProbe() { g_ctor_ran = 0xC0FFEE01U; }
};
CtorProbe g_ctor_probe;

// ARM semihosting helpers (QEMU -semihosting-config enable=on,target=native).
int semihost(int op, const void* arg) {
  register int r0 __asm__("r0") = op;
  register const void* r1 __asm__("r1") = arg;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}

void sh_puts(const char* s) { (void)semihost(0x04, s); }

void sh_put_hex64(uint64_t v) {
  static constexpr char kHex[] = "0123456789abcdef";
  char buf[19];
  buf[0] = '0';
  buf[1] = 'x';
  for (int i = 0; i < 16; i++) {
    buf[2 + i] = kHex[(v >> ((15 - i) * 4)) & 0xFU];
  }
  buf[18] = '\0';
  sh_puts(buf);
}

[[noreturn]] void sh_exit(uint32_t exit_code) {
  // SYS_EXIT_EXTENDED (0x20): {ADP_Stopped_ApplicationExit, status}.
  const uint32_t block[2] = {0x20026U, exit_code};
  (void)semihost(0x20, block);
  for (;;) {
    __WFI();
  }
}

void fail(const char* msg) {
  sh_puts("FAIL: ");
  sh_puts(msg);
  sh_puts("\n");
  sh_exit(1U);
}

#define QCHECK(cond, msg) \
  do {                    \
    if (!(cond)) {        \
      fail(msg);          \
    }                     \
  } while (0)

// ---- IRQ test fixtures -----------------------------------------------------
volatile uint32_t g_custom_irq_hits = 0;
void custom_irq_handler() { g_custom_irq_hits++; }

// ---- NVIC preemption & SysTick scheduler fixtures --------------------------
volatile uint8_t g_trace[16];
volatile uint32_t g_trace_len = 0;
volatile uint32_t g_preempt_mode = 0;
volatile uint32_t g_tick_count = 0;
volatile uint32_t g_high_runs = 0;
volatile uint32_t g_med_runs = 0;
volatile uint32_t g_low_runs = 0;

void record_event(uint8_t ev) {
  const uint32_t i = g_trace_len;
  if (i < sizeof(g_trace)) {
    g_trace[i] = ev;
    g_trace_len = i + 1U;
  }
}

void group0_tick() { g_tick_count++; }

void group1_high() {
  g_high_runs++;
  if (g_preempt_mode == 1U) {
    record_event(2U);  // high ran while preempting low
  } else if (g_preempt_mode == 2U) {
    record_event(10U);  // enter high
    mucore::sched::scheduler().wake(3U);
    __DSB();
    __ISB();
    record_event(11U);  // exit high BEFORE low runs
  }
}

void group2_med() { g_med_runs++; }

void group3_low() {
  g_low_runs++;
  if (g_preempt_mode == 1U) {
    record_event(1U);  // enter low
    mucore::sched::scheduler().wake(1U);
    __DSB();
    __ISB();
    record_event(3U);  // exit low AFTER high preempted
  } else if (g_preempt_mode == 2U) {
    record_event(12U);  // low runs AFTER high exits
  }
}

void write_to_app_handoff(uint8_t node_id, uint32_t bitrate,
                          uint8_t boot_attempts) {
  auto* h = reinterpret_cast<uint8_t*>(0x20000000U);
  std::memset(h, 0, 64U);
  h[8] = 20U;  // len low
  h[9] = 0U;   // len high
  h[10] = 1U;  // version
  h[11] = 0U;  // flags
  h[12] = 1U;  // MUBL_LINK_DRONECAN
  h[13] = boot_attempts;
  h[14] = node_id;
  h[16] = static_cast<uint8_t>(bitrate & 0xFFU);
  h[17] = static_cast<uint8_t>((bitrate >> 8) & 0xFFU);
  h[18] = static_cast<uint8_t>((bitrate >> 16) & 0xFFU);
  h[19] = static_cast<uint8_t>((bitrate >> 24) & 0xFFU);
  const uint32_t crc = mucore::crc32(h + 8, 20U);
  h[4] = static_cast<uint8_t>(crc & 0xFFU);
  h[5] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
  h[6] = static_cast<uint8_t>((crc >> 16) & 0xFFU);
  h[7] = static_cast<uint8_t>((crc >> 24) & 0xFFU);
  // MUBL_HANDOFF_TO_APP = 0x5041756D written last.
  h[0] = 0x6DU;
  h[1] = 0x75U;
  h[2] = 0x41U;
  h[3] = 0x50U;
}

uint32_t read_u32_le(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

__attribute__((noinline)) void trigger_div_by_zero_fault() {
  volatile int32_t num = 42;
  volatile int32_t den = 0;
  volatile int32_t res = num / den;
  (void)res;
}

void run_boot_1() {
  using namespace mucore;

  sh_puts("[boot1] startup invariants\n");
  QCHECK(g_data_magic == 0x13579BDFU, ".data copy failed");
  QCHECK(g_bss_zero == 0U, ".bss zeroing failed");
  QCHECK(g_ctor_ran == 0xC0FFEE01U, "__init_array ctor did not run");
  QCHECK(((SCB->CPACR >> 20) & 0xFU) == 0xFU, "FPU CPACR not enabled");
  QCHECK(_sbrk(16) == reinterpret_cast<void*>(-1), "_sbrk must fail");

  // Single-precision FPU math check (no double-precision helpers).
  volatile float a = 9.0f;
  volatile float b = 16.0f;
  const float hyp = std::sqrt(a * a + b * b);
  QCHECK(hyp > 18.35f && hyp < 18.36f, "FPU sqrtf inaccurate");

  // RAM vector table check.
  QCHECK(SCB->VTOR >= 0x20000100U && (SCB->VTOR & 0xFFU) == 0U,
         "VTOR not relocated to aligned RAM");
  QCHECK(fault::last() == nullptr, "unexpected fault record on cold boot");

  // µBL stamped descriptor & image_crc() runtime flash read check.
  sh_puts("[boot1] mubl descriptor & handoff\n");
  QCHECK(mubl::available(), "mubl::available() must be true");
  QCHECK(mubl::board_id() == 3999U, "mubl::board_id() mismatch");
  QCHECK(std::strcmp(mubl::board_name(), "com.thiemar.mucore-qemu") == 0,
         "mubl::board_name() mismatch");
  const uint64_t img_crc = mubl::image_crc();
  sh_puts("IMAGE_CRC=");
  sh_put_hex64(img_crc);
  sh_puts("\n");
  QCHECK(img_crc != 0ULL, "mubl::image_crc() folded to zero");

  // Verify read_handoff() and confirm() on retained RAM at 0x20000000.
  write_to_app_handoff(42U, 1000000U, 2U);
  const auto ho = mubl::read_handoff();
  QCHECK(ho.valid, "read_handoff() failed");
  QCHECK(ho.can_node_id == 42U, "handoff node_id mismatch");
  QCHECK(ho.can_bitrate == 1000000U, "handoff bitrate mismatch");
  QCHECK(ho.boot_attempts == 2U, "handoff boot_attempts mismatch");
  mubl::confirm();
  QCHECK(!mubl::read_handoff().valid, "confirm() did not clear handoff");

  // IRQ dispatch + unexpected IRQ handler check.
  sh_puts("[boot1] irq attach & unexpected irq\n");
  irq::attach(10, custom_irq_handler, 4U);
  NVIC_SetPendingIRQ(static_cast<IRQn_Type>(10));
  __DSB();
  __ISB();
  QCHECK(g_custom_irq_hits == 1U, "attached IRQ did not fire");

  QCHECK(irq::unexpected_count() == 0U, "initial unexpected_count non-zero");
  irq::enable(11, 4U);
  NVIC_SetPendingIRQ(static_cast<IRQn_Type>(11));
  __DSB();
  __ISB();
  QCHECK(irq::unexpected_count() == 1U, "unexpected_irq did not count");

  // Real hardware NVIC preemption & SysTick scheduler verification.
  sh_puts("[boot1] nvic preemption & systick scheduler\n");
  auto& s = sched::scheduler();
  s.reset();
  QCHECK(s.add({"tick", 1, 2U, sched::Deadline::hard, group0_tick}),
         "add tick");
  QCHECK(s.add({"high", 2, 3U, sched::Deadline::hard, group1_high}),
         "add high");
  QCHECK(s.add({"med", 4, 4U, sched::Deadline::hard, group2_med}), "add med");
  QCHECK(s.add({"low", 5, 5U, sched::Deadline::soft, group3_low}), "add low");
  s.start();

  // Case A: low (prio 5) wakes high (prio 3) -> high preempts mid-execution!
  g_trace_len = 0;
  g_preempt_mode = 1U;
  s.wake(3U);
  __DSB();
  __ISB();
  QCHECK(g_trace_len == 3U && g_trace[0] == 1U && g_trace[1] == 2U &&
             g_trace[2] == 3U,
         "NVIC preemption order wrong (high did not preempt low)");

  // Case B: high (prio 3) wakes low (prio 5) -> low defers until high returns!
  g_trace_len = 0;
  g_preempt_mode = 2U;
  s.wake(1U);
  __DSB();
  __ISB();
  QCHECK(g_trace_len == 3U && g_trace[0] == 10U && g_trace[1] == 11U &&
             g_trace[2] == 12U,
         "NVIC deferral order wrong (low ran before high exited)");

  // Case C: Real SysTick drives scheduler().on_tick() for 20 ticks.
  g_preempt_mode = 0U;
  g_tick_count = g_high_runs = g_med_runs = g_low_runs = 0U;
  NVIC_SetPriority(SysTick_IRQn, 2U);
  SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
  SysTick->VAL = 0U;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                  SysTick_CTRL_ENABLE_Msk;
  while (g_tick_count < 20U) {
    __WFI();
  }
  SysTick->CTRL = 0U;
  QCHECK(g_tick_count >= 20U, "SysTick ticks too low");
  QCHECK(g_high_runs >= 10U, "high rate group runs too low");
  QCHECK(g_med_runs >= 5U, "med rate group runs too low");
  QCHECK(g_low_runs >= 4U, "low rate group runs too low");
  QCHECK(!s.hard_overrun(), "unexpected hard overrun during SysTick test");

  // Core portable runtime checks on Cortex-M4F.
  sh_puts("[boot1] core runtime on cortex-m4f\n");
  const auto* tv = reinterpret_cast<const uint8_t*>("123456789");
  QCHECK(crc32(tv, 9U) == 0xCBF43926U, "crc32 mismatch on M4");

  SpscRing<uint32_t, 8> ring;
  for (uint32_t i = 1; i <= 7; i++) QCHECK(ring.push(i), "ring push");
  QCHECK(!ring.push(8), "ring full");
  for (uint32_t i = 1; i <= 7; i++) {
    uint32_t out = 0;
    QCHECK(ring.pop(out) && out == i, "ring pop");
  }

  can::BitTiming bt{};
  QCHECK(can::compute_bit_timing(36000000U, 1000000U, bt), "can timing");
  QCHECK(static_cast<uint32_t>(bt.brp) * (1U + bt.ts1 + bt.ts2) == 36U,
         "can timing product");

  hal::CanErrorTracker tracker(2000000ULL);
  tracker.reset(0U);
  QCHECK(tracker.poll(false, 1U, 1000000ULL), "tracker drop latch");
  QCHECK(!tracker.poll(false, 1U, 3000000ULL), "tracker drop expire");

  // Guarded BusFault read recovery (e.g. STM32H743 uncorrectable flash ECC).
  sh_puts("[boot1] guarded_read_u32 BusFault recovery\n");
  {
    g_fault_hook_ran = 0U;
    volatile uint32_t valid_word = 0xA55A1234U;
    uint32_t out = 0U;
    QCHECK(fault::guarded_read_u32(&valid_word, out) && out == 0xA55A1234U,
           "guarded_read_u32 failed on valid RAM");

    // 0x80000000 is unmapped on MPS2-AN386 and raises a precise BusFault.
    const auto* bad_addr =
        reinterpret_cast<const volatile uint32_t*>(0x80000000U);
    out = 0xDEADBEEFU;
    QCHECK(!fault::guarded_read_u32(bad_addr, out),
           "guarded_read_u32 did not trap BusFault");
    QCHECK(out == 0U, "guarded_read_u32 did not zero output on fault");
    QCHECK(g_fault_hook_ran == 0U,
           "mucore_on_fault() must not run for guarded BusFault");
    QCHECK((SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk) == 0U,
           "CFSR BusFault bits not cleared after recovery");

    // Verify recovery also works when BusFault escalates to HardFault under
    // PRIMASK=1.
    __disable_irq();
    out = 0xDEADBEEFU;
    const bool esc_ok = fault::guarded_read_u32(bad_addr, out);
    __enable_irq();
    QCHECK(!esc_ok && out == 0U,
           "guarded_read_u32 failed under PRIMASK HardFault escalation");
    QCHECK(g_fault_hook_ran == 0U,
           "mucore_on_fault() must not run for guarded escalated fault");
    QCHECK((SCB->HFSR & SCB_HFSR_FORCED_Msk) == 0U,
           "HFSR.FORCED not cleared after guarded escalated fault");
  }

  // Write firmware-update handoff block to verify retention across reset.
  mubl::request_firmware_update(42U, 1000000U, 1U, "qemu-app.bin");

  // Trigger real divide-by-zero UsageFault -> mucore_on_fault() ->
  // fault_record() -> NVIC_SystemReset.
  sh_puts("[boot1] triggering divide-by-zero UsageFault\n");
  g_fault_hook_ran = 0U;
  g_boot_stage = kStagePostFault;
  __DSB();
  trigger_div_by_zero_fault();
  fail("divide-by-zero did not trap into UsageFault");
}

void run_boot_2() {
  using namespace mucore;

  g_boot_stage = 0U;
  __DSB();

  sh_puts("[boot2] verifying retained fault record across NVIC_SystemReset\n");
  QCHECK(g_fault_hook_ran == kFaultHookMagic,
         "mucore_on_fault() hook did not run before fault reset");
  const fault::Record* rec = fault::last();
  QCHECK(rec != nullptr, "fault::last() is null after fault reset");
  QCHECK(rec->type == 6U, "expected UsageFault (type 6)");
  QCHECK((rec->cfsr & SCB_CFSR_DIVBYZERO_Msk) != 0U,
         "CFSR.DIVBYZERO bit not set");
  QCHECK(rec->count == 1U, "fault count != 1");
  QCHECK(rec->pc != 0U, "fault PC is zero");

  // Verify µBL firmware-update handoff block survived NVIC_SystemReset().
  const auto* h = reinterpret_cast<const uint8_t*>(0x20000000U);
  QCHECK(read_u32_le(h) == 0x4C42756DU, "MUBL_HANDOFF_TO_BL magic lost");
  const uint16_t len =
      static_cast<uint16_t>(h[8] | (static_cast<uint16_t>(h[9]) << 8));
  QCHECK(len == 20U + 12U, "handoff update path length mismatch");
  QCHECK(read_u32_le(h + 4) == crc32(h + 8, len), "handoff CRC mismatch");
  QCHECK(h[14] == 42U && h[15] == 1U, "handoff node/server IDs mismatch");
  QCHECK(std::memcmp(h + 28, "qemu-app.bin", 12U) == 0,
         "handoff update path mismatch");

  sh_puts("QEMU_VERIFY_PASS\n");
  sh_exit(0U);
}

}  // namespace

// A hook that itself faults must not lose the record or stop the reset.
extern "C" void mucore_on_fault() {
  g_fault_hook_ran = kFaultHookMagic;
  trigger_div_by_zero_fault();
}

extern "C" void SysTick_Handler() { mucore::sched::scheduler().on_tick(); }

int main() {
  if (g_boot_stage == kStagePostFault) {
    run_boot_2();
  } else {
    run_boot_1();
  }
  return 0;
}

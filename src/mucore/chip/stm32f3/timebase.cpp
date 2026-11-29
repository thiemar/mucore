// STM32F3 timebase, optional TIM2_CH1 1PPS hardware capture, 1 kHz scheduler tick, IWDG, and platform hooks.
// - TIM2 (32-bit, 1 MHz): monotonic 64-bit microsecond clock (+ optional CH1 rising-edge capture).
// - TIM6 (16-bit basic timer, 1 kHz): scheduler tick driving rate groups 0..max_groups-1.
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32f3/peripherals.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"

#include <atomic>

uint32_t SystemCoreClock = 8000000U;

namespace mucore::stm32f3::timebase {

namespace {

std::atomic<uint32_t> tim2_hi{0};
std::atomic<bool> pps_ready{false};
std::atomic<uint32_t> pps_count{0};
uint64_t pps_ts_us = 0;
uint32_t cached_csr = 0;
bool csr_captured = false;

void capture_csr()
{
    if (!csr_captured) {
        cached_csr = RCC->CSR;
        RCC->CSR |= RCC_CSR_RMVF;
        csr_captured = true;
    }
}

void tim2_isr()
{
    const uint32_t sr = TIM2->SR;
    if ((sr & TIM_SR_UIF) != 0U) {
        TIM2->SR = ~TIM_SR_UIF;
        tim2_hi.fetch_add(1, std::memory_order_release);
    }
    if ((sr & TIM_SR_CC1IF) != 0U) {
        const uint32_t ccr = TIM2->CCR1;  // reading CCR1 clears CC1IF
        uint32_t hi = tim2_hi.load(std::memory_order_acquire);
        // If an overflow occurred right before we captured a high CCR value near 0xFFFFFFFF,
        // the capture belonged to the previous wrap period.
        if ((sr & TIM_SR_UIF) != 0U && ccr >= 0x80000000U) {
            hi -= 1U;
        }
        pps_ts_us = (static_cast<uint64_t>(hi) << 32) | ccr;
        pps_count.fetch_add(1, std::memory_order_relaxed);
        pps_ready.store(true, std::memory_order_release);
    }
}

void tim6_isr()
{
    if ((TIM6->SR & TIM_SR_UIF) != 0U) {
        TIM6->SR = ~TIM_SR_UIF;
        sched::scheduler().on_tick();
    }
}

void init_tim2(bool enable_pps, Pin pps_pin, uint8_t irq_priority)
{
    capture_csr();

    if (enable_pps && pps_pin.valid()) {
        gpio::alternate(pps_pin, gpio::Pull::down, gpio::Speed::high);
    }

    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM2RST;

    TIM2->PSC = static_cast<uint16_t>(clock::tim_apb1_hz() / 1000000U - 1U);
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;

    if (enable_pps && pps_pin.valid()) {
        // CH1 = input capture mapped to TI1 with 8-sample digital glitch filter (~111 ns @ 72 MHz).
        TIM2->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (3U << TIM_CCMR1_IC1F_Pos);
        TIM2->CCER = TIM_CCER_CC1E;  // rising edge (CC1P=0, CC1NP=0)
        TIM2->DIER = TIM_DIER_UIE | TIM_DIER_CC1IE;
    } else {
        TIM2->DIER = TIM_DIER_UIE;
    }

    irq::attach(TIM2_IRQn, tim2_isr, irq_priority);
    TIM2->CR1 = TIM_CR1_CEN;
}

}  // namespace

void init(uint8_t irq_priority)
{
    init_tim2(false, Pin{}, irq_priority);
}

void init(Pin pps_pin, uint8_t irq_priority)
{
    init_tim2(true, pps_pin, irq_priority);
}

void start_tick(uint8_t irq_priority)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM6RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM6RST;

    TIM6->PSC = static_cast<uint16_t>(clock::tim_apb1_hz() / 1000000U - 1U);
    TIM6->ARR = 999U;  // 1000 us = 1 kHz
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->DIER = TIM_DIER_UIE;

    irq::attach(TIM6_DAC_IRQn, tim6_isr, irq_priority);
    TIM6->CR1 = TIM_CR1_CEN;
}

}  // namespace mucore::stm32f3::timebase

namespace mucore::stm32f3 {

bool PpsTimerCapture::take_pulse(uint64_t& ts_us)
{
    if (!timebase::pps_ready.load(std::memory_order_acquire)) return false;
    ts_us = timebase::pps_ts_us;
    timebase::pps_ready.store(false, std::memory_order_release);
    return true;
}

uint32_t PpsTimerCapture::pulse_count() const
{
    return timebase::pps_count.load(std::memory_order_relaxed);
}

}  // namespace mucore::stm32f3

namespace mucore::platform {

uint64_t time_us()
{
    using namespace mucore::stm32f3::timebase;
    for (;;) {
        const uint32_t hi1 = tim2_hi.load(std::memory_order_acquire);
        const uint32_t cnt = TIM2->CNT;
        const bool wrapped = (TIM2->SR & TIM_SR_UIF) != 0U;
        const uint32_t hi2 = tim2_hi.load(std::memory_order_acquire);
        if (hi1 != hi2) continue;
        uint32_t hi = hi1;
        if (wrapped && cnt < 0x80000000U) hi += 1U;
        return (static_cast<uint64_t>(hi) << 32) | cnt;
    }
}

void delay_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while (DWT->CYCCNT - start < cycles) {
    }
}

size_t unique_id(uint8_t* out, size_t max)
{
    const auto* uid = reinterpret_cast<const volatile uint8_t*>(UID_BASE);
    size_t n = 0;
    for (; n < 12U && n < max; n++) out[n] = uid[n];
    return n;
}

void watchdog_start(uint32_t timeout_ms)
{
    // Freeze IWDG when a debugger halts the core.
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;

    // LSI is nominally 40 kHz (30-60 kHz); prescaler /64 -> 625 Hz (1.6 ms/tick).
    uint32_t rlr = (timeout_ms * 40U) / 64U;
    if (rlr < 1U) rlr = 1U;
    if (rlr > 4095U) rlr = 4095U;

    // RM0365 §24.3.2: start IWDG first (0xCCCC) so hardware enables LSI before syncing PR/RLR.
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = 4U;  // /64
    IWDG->RLR = rlr;
    for (uint32_t i = 0; i < 100000U && IWDG->SR != 0U; i++) {
    }
    IWDG->KR = 0xAAAAU;
}

void watchdog_kick()
{
    IWDG->KR = 0xAAAAU;
}

[[noreturn]] void reset()
{
    __DSB();
    NVIC_SystemReset();
}

const char* reset_cause()
{
    mucore::stm32f3::timebase::capture_csr();
    const uint32_t csr = mucore::stm32f3::timebase::cached_csr;
    if (csr & RCC_CSR_PORRSTF) return "power-on";
    if (csr & RCC_CSR_IWDGRSTF) return "independent watchdog";
    if (csr & RCC_CSR_WWDGRSTF) return "window watchdog";
    if (csr & RCC_CSR_LPWRRSTF) return "low-power";
    if (csr & RCC_CSR_SFTRSTF) return "software";
    if (csr & RCC_CSR_PINRSTF) return "reset pin";
    if (csr & RCC_CSR_OBLRSTF) return "option-byte";
    return "none";
}

bool reset_was_abnormal()
{
    mucore::stm32f3::timebase::capture_csr();
    const uint32_t csr = mucore::stm32f3::timebase::cached_csr;
    if (fault::last() != nullptr) return true;
    constexpr uint32_t abnormal_mask =
        RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_SFTRSTF | RCC_CSR_LPWRRSTF;
    return (csr & abnormal_mask) != 0U;
}

}  // namespace mucore::platform

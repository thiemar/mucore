#pragma once

#include "mucore/chip/gd32e230/chip.hpp"
#include "mucore/core/scheduler.hpp"

#define MUCORE_IRQ_COUNT 35

namespace mucore::chip {
// These hardware IRQ lines are reserved for software-pended scheduler groups.
// Boards using these groups must leave the corresponding peripheral IRQs off.
inline constexpr int sched_irqs[sched::max_groups - 1] = {
    LVD_IRQn, RTC_IRQn, FMC_IRQn, RCU_IRQn, ADC_CMP_IRQn};
}  // namespace mucore::chip

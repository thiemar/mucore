// Chip definitions for QEMU MPS2 AN386 Cortex-M4F test target.
#pragma once

#include "cmsis_device.h"

#define MUCORE_IRQ_COUNT 32

namespace mucore::chip {

// Four unused NVIC interrupt lines on MPS2 AN386 dedicated to scheduler
// groups 1..4.
inline constexpr int sched_irqs[4] = {16, 17, 18, 19};

}  // namespace mucore::chip

// Chip definitions for QEMU MPS2 AN386 Cortex-M4F test target.
#pragma once

#include "cmsis_device.h"

#define MUCORE_IRQ_COUNT 32

namespace mucore::chip {

// Five unused NVIC interrupt lines on MPS2 AN386 dedicated to scheduler
// groups 1..5.
inline constexpr int sched_irqs[5] = {16, 17, 18, 19, 20};

}  // namespace mucore::chip

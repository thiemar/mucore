// Minimal CMSIS device header for QEMU ARM MPS2 AN386 (Cortex-M4F).
#pragma once

#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum IRQn {
  NonMaskableInt_IRQn = -14,
  HardFault_IRQn = -13,
  MemoryManagement_IRQn = -12,
  BusFault_IRQn = -11,
  UsageFault_IRQn = -10,
  SVCall_IRQn = -5,
  DebugMonitor_IRQn = -4,
  PendSV_IRQn = -2,
  SysTick_IRQn = -1,
  Qemu0_IRQn = 0,
  Qemu31_IRQn = 31
} IRQn_Type;

#define __CM4_REV 0x0001U
#define __MPU_PRESENT 1U
#define __NVIC_PRIO_BITS 3U
#define __Vendor_SysTickConfig 0U
#define __FPU_PRESENT 1U

// clang-format off
// Feature macros above must be defined before including CMSIS core_cm4.h.
#include "core_cm4.h"
// clang-format on

extern uint32_t SystemCoreClock;

#ifdef __cplusplus
}
#endif

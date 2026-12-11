// GD32E23x User Manual Rev 2.6, table 5-2 (external interrupts).
#pragma once

#include <stdint.h>

typedef enum {
  NonMaskableInt_IRQn = -14,
  HardFault_IRQn = -13,
  SVCall_IRQn = -5,
  PendSV_IRQn = -2,
  SysTick_IRQn = -1,
  WWDGT_IRQn = 0,
  LVD_IRQn = 1,
  RTC_IRQn = 2,
  FMC_IRQn = 3,
  RCU_IRQn = 4,
  EXTI0_1_IRQn = 5,
  EXTI2_3_IRQn = 6,
  EXTI4_15_IRQn = 7,
  DMA_Channel0_IRQn = 9,
  DMA_Channel1_2_IRQn = 10,
  DMA_Channel3_4_IRQn = 11,
  ADC_CMP_IRQn = 12,
  TIMER0_BRK_UP_TRG_COM_IRQn = 13,
  TIMER0_Channel_IRQn = 14,
  TIMER2_IRQn = 16,
  TIMER5_IRQn = 17,
  TIMER13_IRQn = 19,
  TIMER14_IRQn = 20,
  TIMER15_IRQn = 21,
  TIMER16_IRQn = 22,
  I2C0_EV_IRQn = 23,
  I2C1_EV_IRQn = 24,
  SPI0_IRQn = 25,
  SPI1_IRQn = 26,
  USART0_IRQn = 27,
  USART1_IRQn = 28,
  I2C0_ER_IRQn = 32,
  I2C1_ER_IRQn = 34
} IRQn_Type;

// CMSIS uses these fixed names for the device capabilities.
// NOLINTBEGIN(bugprone-reserved-identifier)
#define __CM23_REV 0x0100U
#define __MPU_PRESENT 0U
#define __FPU_PRESENT 0U
#define __VTOR_PRESENT 1U
#define __NVIC_PRIO_BITS 2U
#define __Vendor_SysTickConfig 0U
#define __SAUREGION_PRESENT 0U
// NOLINTEND(bugprone-reserved-identifier)

#include "core_cm23.h"

#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t SystemCoreClock;
#ifdef __cplusplus
}
#endif

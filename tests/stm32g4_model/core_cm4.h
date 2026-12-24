// The parts of CMSIS that the STM32G4 drivers use, for the host model.
#pragma once

#include <cstdint>

#define __I volatile const
#define __O volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile

struct ModelDwt {
  ModelReg CYCCNT;
};
extern ModelDwt model_dwt;
#define DWT (&model_dwt)

void NVIC_SetPendingIRQ(IRQn_Type irqn);
uint32_t __get_BASEPRI();
void __set_BASEPRI(uint32_t v);
void __set_BASEPRI_MAX(uint32_t v);
inline void __ISB() {}
void __DMB();

// Architecture-neutral IRQ header forwarding to the active target backend.
#pragma once

#if defined(__riscv) && __riscv_xlen == 64
#include "mucore/arch/riscv64/irq.hpp"
#elif defined(__riscv)
#include "mucore/arch/riscv32/irq.hpp"
#else
#include "mucore/arch/cortex_m/irq.hpp"
#endif

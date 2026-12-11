// Architecture-neutral IRQ header forwarding to the active target backend.
#pragma once

#if defined(__riscv)
#include "mucore/arch/riscv32/irq.hpp"
#else
#include "mucore/arch/cortex_m/irq.hpp"
#endif

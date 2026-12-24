// Architecture-neutral fault capture header forwarding to the active target.
#pragma once

#if defined(__riscv) && __riscv_xlen == 64
#include "mucore/arch/riscv64/fault.hpp"
#elif defined(__riscv)
#include "mucore/arch/riscv32/fault.hpp"
#else
#include "mucore/arch/cortex_m/fault.hpp"
#endif

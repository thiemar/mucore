// Architecture-neutral fault capture header forwarding to the active target.
#pragma once

#if defined(__riscv)
#include "mucore/arch/riscv32/fault.hpp"
#else
#include "mucore/arch/cortex_m/fault.hpp"
#endif

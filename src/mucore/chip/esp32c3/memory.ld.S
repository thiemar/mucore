/*
 * ESP32-C3 memory regions derived from boards/<board>/mubl/board.h so the
 * linker script, check_firmware.py, and C++ storage code share one definition
 * of the flash and SRAM layout.
 */
#include "board.h"

#ifndef MUCORE_APP_FLASH_SIZE
#define MUCORE_APP_FLASH_SIZE 3968K
#endif
#ifndef MUCORE_SRAM_USABLE_SIZE
#define MUCORE_SRAM_USABLE_SIZE 0x5C000
#endif
#if defined(MUCORE_HAS_WIFI) && MUCORE_HAS_WIFI
#ifndef MUCORE_IRAM_SIZE_WIFI
#define MUCORE_IRAM_SIZE_WIFI 64K
#endif
#define MUCORE_ESP32C3_IRAM_LEN MUCORE_IRAM_SIZE_WIFI
#else
#ifndef MUCORE_IRAM_SIZE_NO_WIFI
#define MUCORE_IRAM_SIZE_NO_WIFI 32K
#endif
#define MUCORE_ESP32C3_IRAM_LEN MUCORE_IRAM_SIZE_NO_WIFI
#endif
#ifndef MUCORE_MIN_STACK_SIZE
#define MUCORE_MIN_STACK_SIZE 8K
#endif

MEMORY
{
    IROM     (rx)  : ORIGIN = 0x42000000, LENGTH = MUCORE_APP_FLASH_SIZE
    DROM     (r)   : ORIGIN = 0x3C000000, LENGTH = MUCORE_APP_FLASH_SIZE
    IRAM     (rwx) : ORIGIN = 0x40380000, LENGTH = MUCORE_ESP32C3_IRAM_LEN
    DRAM     (rw)  : ORIGIN = 0x3FC80000 + MUCORE_ESP32C3_IRAM_LEN, LENGTH = MUCORE_SRAM_USABLE_SIZE - MUCORE_ESP32C3_IRAM_LEN
    RTC_FAST (rw)  : ORIGIN = 0x50000000, LENGTH = 8K
}

_min_stack = MUCORE_MIN_STACK_SIZE;

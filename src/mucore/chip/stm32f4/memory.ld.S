/*
 * STM32F4 application memory regions derived from boards/<board>/mubl/board.h so the bootloader
 * and application share one definition of the flash and RAM map.
 *
 * Fault records live in NOINIT, directly above the RAM that µBL uses, so they survive a reset
 * through the bootloader. MUBL_RAM_SIZE must therefore leave MUCORE_NOINIT_SIZE bytes free.
 */
#include "board.h"
#include "mubl_config.h"

#ifndef MUCORE_NOINIT_SIZE
#define MUCORE_NOINIT_SIZE 128
#endif

MEMORY
{
    FLASH (rx)   : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    RAM (rwx)    : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
    NOINIT (rw)  : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_SIZE, LENGTH = MUCORE_NOINIT_SIZE
}

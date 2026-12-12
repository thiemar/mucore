/*
 * SG2002 application memory from boards/<board>/mubl/board.h, shared with µBL: FLASH is the image
 * region µBL writes (SRAM on this chip), RAM is what µBL hands over after its handoff block.
 */
#include "board.h"
#include "mubl_config.h"

#ifndef MUCORE_MIN_STACK_SIZE
#define MUCORE_MIN_STACK_SIZE 8K
#endif

MEMORY
{
    FLASH (rx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    RAM   (rw) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
}

_min_stack = MUCORE_MIN_STACK_SIZE;

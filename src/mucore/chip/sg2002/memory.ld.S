/*
 * SG2002 application memory from boards/<board>/mubl/board.h, shared with µBL: FLASH is the image
 * region µBL writes, RAM the board's application RAM.  Both are in the DDR, which the big core has
 * trained by the time µBL starts the application; µBL keeps to the SRAM.
 */
#include "board.h"
#include "mubl_config.h"

#ifndef MUBL_SG2002_APP_RAM_BASE
#error "µcore runs from the DDR: the board needs MUBL_SG2002_APP_RAM_BASE and _SIZE"
#endif
#ifndef MUCORE_MIN_STACK_SIZE
#define MUCORE_MIN_STACK_SIZE 64K
#endif

MEMORY
{
    FLASH (rx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    RAM   (rw) : ORIGIN = MUBL_SG2002_APP_RAM_BASE, LENGTH = MUBL_SG2002_APP_RAM_SIZE
}

_min_stack = MUCORE_MIN_STACK_SIZE;
_mubl_app_in_ddr = (MUBL_APP_BASE >= 0x80000000) ? 1 : 0;
ASSERT(_mubl_app_in_ddr, "µcore runs from the DDR: MUBL_APP_BASE must lie at or above 0x80000000")

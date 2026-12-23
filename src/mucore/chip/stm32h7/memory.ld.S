/*
 * STM32H7 application memory regions derived from boards/<board>/mubl/board.h so the bootloader
 * and application share one definition of the flash and DTCM map.
 */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    FLASH (rx)  : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    DTCM (rwx)  : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
    AXI (rwx)   : ORIGIN = 0x24000000, LENGTH = MUCORE_AXI_SIZE
    ITCM (rwx)  : ORIGIN = 0x00000000, LENGTH = 64K
}

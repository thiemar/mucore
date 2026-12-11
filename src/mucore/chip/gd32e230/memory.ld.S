/* Preprocessed with the board header before linking a standalone image. */
#include "board.h"

MEMORY
{
    FLASH (rx) : ORIGIN = MUCORE_FLASH_ORIGIN, LENGTH = MUCORE_FLASH_SIZE
    RAM   (rw) : ORIGIN = MUBL_RAM_BASE, LENGTH = MUBL_RAM_SIZE
}

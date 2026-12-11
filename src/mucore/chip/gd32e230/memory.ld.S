/* Both images use the memory map in the board header. */
#include "board.h"

#ifdef MUBL_BL_SIZE
#include "mubl_config.h"
#ifdef MUCORE_WITH_MUBL
#define APP_FLASH_ORIGIN MUBL_APP_BASE
#define APP_FLASH_SIZE MUBL_APP_SIZE
#define RAM_RESERVED MUBL_RAM_RESERVED
#else
#define APP_FLASH_ORIGIN MUBL_FLASH_BASE
#define APP_FLASH_SIZE (MUBL_BL_SIZE + MUBL_APP_SIZE)
#define RAM_RESERVED 0
#endif
#elif defined(MUCORE_WITH_MUBL)
#error "GD32E230 µBL requires a bootloader board.h with MUBL_BL_SIZE and MUBL_APP_SIZE"
#else
#define APP_FLASH_ORIGIN MUCORE_FLASH_ORIGIN
#define APP_FLASH_SIZE MUCORE_FLASH_SIZE
#define RAM_RESERVED 0
#endif

MEMORY
{
    FLASH (rx) : ORIGIN = APP_FLASH_ORIGIN, LENGTH = APP_FLASH_SIZE
    RAM   (rw) : ORIGIN = MUBL_RAM_BASE + RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - RAM_RESERVED
}

/*
 * µcore bring-up target configuration (tests/licheervnano); keep synchronized
 * with µBL's boards/licheervnano/board.h so images interoperate across both.
 *
 * Target: Sipeed LicheeRV Nano (Sophgo SG2002: big C906/A53 + small C906,
 * USB-C device port, micro-SD boot, no onboard NOR flash).
 *
 * Boot flow: µBL is packaged as BL2 in fip.bin and loaded into TPU SRAM on the
 * big C906 by the boot ROM (from micro-SD or USB via sg2002_usb_boot.py). µBL
 * configures clocks, releases the small C906 to run the bootloader from SRAM,
 * and trains DDR3-1866 on the big C906 before entering the park loop
 * (app/mubl_sg2002.h). Applications execute from DDR; an image packaged in
 * fip.bin (sg2002_fip.py make --app) is staged in SRAM and copied to DDR on
 * cold boot. DDR survives small-core resets but is cleared on full-chip reset.
 *
 * TPU SRAM (256 KiB at 0x0C000000, shared with TPU local memory; µcore vacates
 * SRAM for TPU use via mucore/chip/sg2002/sram.hpp and restores µBL before
 * small-core reset):
 *   0x0C000000   32 KiB  µBL bootloader
 *   0x0C008000  160 KiB  fip.bin application staging window
 *   0x0C030000   60 KiB  handoff block, µBL data and stack
 *   0x0C03F000    4 KiB  big-core park block, stack, and DDR status record
 *
 * SiP DDR3 (256 MiB at 0x80000000):
 *   0x80000000    1 MiB  application image
 *   0x80100000  255 MiB  application RAM (MUBL_STACK_RAM)
 *
 * Pins (from Sipeed LicheeRV-Nano-Build):
 *   User LED: GPIOA14, active high, PINMUX + 0x38 = 3 (shared with optional
 *   ST7789 display reset).
 *   User key: GPIOA30, active low (not configured as MUBL_HOLD_PIN; pinmux
 *   unverified on hardware).
 */
#define MUBL_FAMILY MUBL_FAMILY_SG2002
#define MUBL_BOARD_NAME "ch.e76.mubl.licheervnano"
#define MUBL_BOARD_ID 2002 /* free in ArduPilot's board_types.txt */

#define MUBL_FLASH_BASE 0x0C000000
#define MUBL_BL_SIZE (32 * 1024)
#define MUBL_APP_BASE 0x80000000
#define MUBL_APP_SIZE (1024 * 1024)
#define MUBL_RAM_BASE 0x0C030000
#define MUBL_RAM_SIZE (60 * 1024)
#define MUBL_SG2002_PARK_ADDR 0x0C03F000
#define MUBL_SG2002_PARK_SIZE 0x1000
/* Staging window for fip.bin --app: MUBL_FLASH_BASE + MUBL_BL_SIZE */
#define MUBL_SG2002_STAGE_ADDR 0x0C008000
#define MUBL_SG2002_STAGE_SIZE (160 * 1024)
#define MUBL_SG2002_APP_RAM_BASE 0x80100000
#define MUBL_SG2002_APP_RAM_SIZE (255 * 1024 * 1024)
#define MUBL_STACK_RAM                                      \
  {                                                         \
    MUBL_SG2002_APP_RAM_BASE,                               \
        MUBL_SG2002_APP_RAM_BASE + MUBL_SG2002_APP_RAM_SIZE \
  }
/* Expected SiP DDR capacity; mismatches report MUBL_SG2002_DDR_SIZE_ERROR. */
#define MUBL_SG2002_DDR_EXPECTED_MIB 256

#define MUBL_USB 1
#define MUBL_LINK_PRIORITY MUBL_LINK_USB
#define MUBL_SERIAL_CHIP_DES "SG2002,?"
#define MUBL_USB_PRODUCT "LicheeRV Nano muBL"

#define MUBL_LED_PIN MUBL_SG_PIN('A', 14, 0x38, 3)

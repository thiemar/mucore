/*
 * µcore bring-up target (tests/licheervnano), the same board as µBL's
 * boards/licheervnano: the two must agree, since this application runs after a
 * µBL built from either.
 *
 * Sipeed LicheeRV Nano: Sophgo SG2002 (big C906 or A53, small C906), USB-C
 * device port, no flash on the board (its boot medium is the micro-SD card).
 *
 * µBL is BL2 of fip.bin: the boot ROM loads it into the TPU SRAM and starts it
 * on the big C906 (from an SD card, or over USB from tools/sg2002_usb_boot.py
 * when there is none).  µBL sets the clocks, starts the small C906 and runs
 * there; the big core trains the DDR (board.mk: DDR3-1866) and then waits for
 * jobs (app/mubl_sg2002.h).  The "flash" is SRAM: an application lasts until
 * the chip resets, unless it travels in fip.bin after µBL (tools/sg2002_fip.py
 * make --app).
 *
 * TPU SRAM, 256 KiB at 0x0C000000:
 *   0x0C000000   32 KiB  µBL
 *   0x0C008000  160 KiB  application image
 *   0x0C030000   60 KiB  RAM: handoff block, µBL's data and stack; the
 *                        application's once it starts
 *   0x0C03F000    4 KiB  park block: the big core's job queue and stack, and
 *                        the DDR record (mucore/mubl/sg2002.hpp)
 * DDR, in the SG2002's package: 256 MiB at 0x80000000, for data (the
 * application runs from SRAM).
 *
 * Pins (Sipeed's board files, LicheeRV-Nano-Build: u-boot cvi_board_init.c and
 * the device tree): user LED on GPIOA14, active high, pad mux PINMUX + 0x38 = 3
 * (GPIO); it is also the reset of the optional ST7789 display.  The user key
 * (GPIOA30, active low) is not used as a hold input: its pad mux is in the
 * SG2002 pin table (sophgo-hardware, 04_SG2002_PINOUT.xlsx), not yet checked.
 */
#define MUBL_FAMILY MUBL_FAMILY_SG2002
#define MUBL_BOARD_NAME "org.sfwa.mubl.licheervnano"
#define MUBL_BOARD_ID 2002 /* free in ArduPilot's board_types.txt */

#define MUBL_FLASH_BASE 0x0C000000
#define MUBL_BL_SIZE (32 * 1024)
#define MUBL_APP_SIZE (160 * 1024)
#define MUBL_RAM_BASE 0x0C030000
#define MUBL_RAM_SIZE (60 * 1024)
#define MUBL_SG2002_PARK_ADDR 0x0C03F000
#define MUBL_SG2002_PARK_SIZE 0x1000
/* The DDR's size: µBL reports any other size it probes as an error. */
#define MUBL_SG2002_DDR_EXPECTED_MIB 256

#define MUBL_USB 1
#define MUBL_LINK_PRIORITY MUBL_LINK_USB
#define MUBL_SERIAL_CHIP_DES "SG2002,?"
#define MUBL_USB_PRODUCT "LicheeRV Nano muBL"

#define MUBL_LED_PIN MUBL_SG_PIN('A', 14, 0x38, 3)

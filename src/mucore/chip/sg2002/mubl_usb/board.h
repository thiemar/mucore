/*
 * Board configuration shim for µBL's USB driver compiled into a µcore
 * application (chip.cmake): overrides MUBL_USB_PRODUCT to distinguish the
 * application from the bootloader and increases the transmit ring size.
 */
#include "mubl/board.h"

#undef MUBL_USB_PRODUCT
#ifdef MUCORE_USB_PRODUCT
#define MUBL_USB_PRODUCT MUCORE_USB_PRODUCT
#else
#define MUBL_USB_PRODUCT MUBL_BOARD_NAME " app"
#endif

#ifndef MUBL_USB_TX_SIZE
#define MUBL_USB_TX_SIZE 1024
#endif

/*
 * The board's µBL settings (mubl/board.h in the board directory) for µBL's USB
 * driver built into a µcore application (chip.cmake): the application presents
 * its own product string (MUCORE_USB_PRODUCT), so a host tells it from the
 * bootloader, and keeps a larger transmit ring.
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

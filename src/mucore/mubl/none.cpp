// Stub when BOOTLOADER=none (flashed directly at 0x08000000 over SWD).
#include "mucore/mubl/mubl.hpp"

#if defined(MUCORE_HAS_MUBL_BOARD_H) || __has_include("mubl/board.h")
#include "mubl/board.h"
#endif

#ifndef MUBL_BOARD_NAME
#define MUBL_BOARD_NAME ""
#endif
#ifndef MUBL_BOARD_ID
#define MUBL_BOARD_ID 0
#endif
#ifndef MUBL_HW_VERSION_MAJOR
#define MUBL_HW_VERSION_MAJOR 0
#endif
#ifndef MUBL_HW_VERSION_MINOR
#define MUBL_HW_VERSION_MINOR 0
#endif

namespace mucore::mubl {

bool available() { return false; }
HandoffInfo read_handoff() { return HandoffInfo{}; }
void confirm() {}
void request_bootloader(uint8_t) {}
void request_firmware_update(uint8_t, uint32_t, uint8_t, const char*) {}
void request_wait_alloc(uint32_t) {}

const char* board_name() { return MUBL_BOARD_NAME; }
uint16_t board_id() { return MUBL_BOARD_ID; }
uint8_t hw_version_major() { return MUBL_HW_VERSION_MAJOR; }
uint8_t hw_version_minor() { return MUBL_HW_VERSION_MINOR; }
uint8_t sw_version_major() { return MUCORE_APP_VERSION_MAJOR; }
uint8_t sw_version_minor() { return MUCORE_APP_VERSION_MINOR; }
uint32_t git_hash() { return MUCORE_APP_GIT_HASH; }
uint64_t image_crc() { return 0; }

}  // namespace mucore::mubl

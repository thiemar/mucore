#include "mucore/mubl/mubl.hpp"

// clang-format off
// When a board supplies boards/<board>/mubl/board.h, include it before
// mubl_config.h and mubl_app.h so all MUBL_* board macros are visible.
// Otherwise MUBL_HANDOFF_ADDR and board identity macros come from CMake.
#if defined(MUCORE_HAS_MUBL_BOARD_H) || __has_include("mubl/board.h")
#include "mubl/board.h"
#include "mubl_config.h"
#endif
#include "mubl_app.h"
// clang-format on

#ifndef MUBL_BOARD_NAME
#define MUBL_BOARD_NAME ""
#endif
#ifndef MUBL_HW_VERSION_MAJOR
#define MUBL_HW_VERSION_MAJOR 0
#endif
#ifndef MUBL_HW_VERSION_MINOR
#define MUBL_HW_VERSION_MINOR 0
#endif

// ArduPilot/µBL unsigned application descriptor stamped post-build by
// third_party/mubl/tools/mubl_image.py. Declared const volatile via mubl_app.h
// so the compiler never constant-folds pre-stamp zeros.
MUBL_DEFINE_APP_DESCRIPTOR(MUCORE_APP_GIT_HASH, MUCORE_APP_VERSION_MAJOR,
                           MUCORE_APP_VERSION_MINOR, MUBL_BOARD_ID);

// µBL's handoff block is RAM a chip may lend to a DMA master between uses (the
// SG2002 lends its SRAM to the TPU, chip/sg2002/sram.cpp): around each access
// the chip stops that master and puts the block's own copy in place, then
// takes the copy back.  begin is false, and the access skipped, if the master
// cannot be stopped safely.  Most chips need neither.
extern "C" __attribute__((weak)) bool mucore_mubl_handoff_begin() {
  return true;
}
extern "C" __attribute__((weak)) void mucore_mubl_handoff_end() {}

namespace mucore::mubl {

namespace {

// Runs f between the chip's handoff hooks; false, without running it, if the
// chip refused the access.
template <typename F>
bool with_handoff(F&& f) {
  if (!mucore_mubl_handoff_begin()) return false;
  f();
  mucore_mubl_handoff_end();
  return true;
}

}  // namespace

bool available() { return true; }

HandoffInfo read_handoff() {
  HandoffInfo out{};
  mubl_info_t info{};
  (void)with_handoff([&] { out.valid = mubl_app_info(&info); });
  if (out.valid) {
    out.link = info.link;
    out.boot_attempts = info.boot_attempts;
    if (info.can_bitrate == 1000000U || info.can_bitrate == 500000U ||
        info.can_bitrate == 250000U || info.can_bitrate == 125000U) {
      out.can_bitrate = info.can_bitrate;
    }
    if (info.can_node_id <= 127U) {
      out.can_node_id = info.can_node_id;
    }
    out.uart_baud = info.uart_baud;
  }
  return out;
}

void confirm() {
  (void)with_handoff([] { mubl_app_confirm(); });
}

void request_bootloader(uint8_t link) {
  (void)with_handoff([&] { mubl_app_request(link, 0, 0, 0, nullptr, 0, 0); });
}

void request_firmware_update(uint8_t own_node_id, uint32_t can_bitrate,
                             uint8_t server_node_id, const char* path) {
  (void)with_handoff([&] {
    mubl_app_request(MUBL_LINK_DRONECAN, own_node_id, can_bitrate,
                     server_node_id, path, 0, 0);
  });
}

void request_wait_alloc(uint32_t can_bitrate) {
  (void)with_handoff([&] { mubl_app_wait_alloc(can_bitrate); });
}

const char* board_name() { return MUBL_BOARD_NAME; }
uint16_t board_id() { return MUBL_BOARD_ID; }
uint8_t hw_version_major() { return MUBL_HW_VERSION_MAJOR; }
uint8_t hw_version_minor() { return MUBL_HW_VERSION_MINOR; }
uint8_t sw_version_major() { return MUCORE_APP_VERSION_MAJOR; }
uint8_t sw_version_minor() { return MUCORE_APP_VERSION_MINOR; }
uint32_t git_hash() { return MUCORE_APP_GIT_HASH; }
uint64_t image_crc() { return mubl_app_image_crc(); }

}  // namespace mucore::mubl

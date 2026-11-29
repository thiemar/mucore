#include "mucore/mubl/mubl.hpp"

// clang-format off
// mubl/board.h must precede mubl_config.h and mubl_app.h (config macros).
#include "mubl/board.h"
#include "mubl_config.h"
#include "mubl_app.h"
// clang-format on

// ArduPilot/µBL unsigned application descriptor stamped post-build by
// third_party/mubl/tools/mubl_image.py. Declared const volatile via mubl_app.h
// so the compiler never constant-folds pre-stamp zeros.
MUBL_DEFINE_APP_DESCRIPTOR(MUCORE_APP_GIT_HASH, MUCORE_APP_VERSION_MAJOR,
                           MUCORE_APP_VERSION_MINOR, MUBL_BOARD_ID);

namespace mucore::mubl {

bool available() { return true; }

HandoffInfo read_handoff() {
  HandoffInfo out{};
  mubl_info_t info{};
  out.valid = mubl_app_info(&info);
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

void confirm() { mubl_app_confirm(); }

void request_bootloader(uint8_t link) {
  mubl_app_request(link, 0, 0, 0, nullptr, 0, 0);
}

void request_firmware_update(uint8_t own_node_id, uint32_t can_bitrate,
                             uint8_t server_node_id, const char* path) {
  mubl_app_request(MUBL_LINK_DRONECAN, own_node_id, can_bitrate, server_node_id,
                   path, 0, 0);
}

void request_wait_alloc(uint32_t can_bitrate) {
  mubl_app_wait_alloc(can_bitrate);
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

// Application side of the µBL bootloader interface.
#pragma once

#include <cstdint>

namespace mucore::mubl {

struct HandoffInfo {
  bool valid = false;
  uint8_t link = 0;           // MUBL_LINK_*
  uint8_t boot_attempts = 0;  // unconfirmed boots including this one
  uint8_t can_node_id = 0;    // 1..127 if µBL allocated one, else 0
  uint32_t can_bitrate = 0;   // detected CAN bitrate in bit/s, else 0
  uint32_t uart_baud = 0;     // detected serial baud rate, else 0
};

bool available();
// Each access to µBL's handoff block is skipped (read_handoff: not valid) on a
// chip that lends the block to a DMA master it cannot stop safely at the time
// (the SG2002's TPU with a transfer that does not drain).
HandoffInfo read_handoff();
void confirm();
void request_bootloader(uint8_t link = 0);
void request_firmware_update(uint8_t own_node_id, uint32_t can_bitrate,
                             uint8_t server_node_id, const char* path);
void request_wait_alloc(uint32_t can_bitrate = 0);

const char* board_name();
uint16_t board_id();
uint8_t hw_version_major();
uint8_t hw_version_minor();
uint8_t sw_version_major();
uint8_t sw_version_minor();
uint32_t git_hash();
uint64_t image_crc();

}  // namespace mucore::mubl

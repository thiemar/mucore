#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore {

// Standard IEEE 802.3 / zlib CRC-32.
uint32_t crc32(const uint8_t* data, size_t len);

}  // namespace mucore

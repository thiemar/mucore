// Application interface to µBL's SG2002 park block (app/mubl_sg2002.h) for
// querying DDR training status and capacity.
//
// µBL trains DDR on the big C906 during cold boot and publishes the result in
// the park block. Applications started before training finishes observe
// MUBL_SG2002_DDR_TRAINING and should poll sg2002_ddr() with a timeout. Do not
// re-run DDR training from application code. The park-block helpers handle
// cache invalidation automatically when D-cache is enabled. Once SRAM is
// vacated for the TPU (chip/sg2002/sram.hpp), use sram::ddr() instead of
// reading the park block directly.
#pragma once

#include <cstdint>

// clang-format off
// Include mubl/board.h first so mubl_sg2002.h sees MUBL_SG2002_PARK_ADDR.
#ifndef MUBL_SG2002_PARK_ADDR
#include "mubl/board.h"
#endif
#include "mubl_sg2002.h"
// clang-format on

namespace mucore::mubl {

struct Sg2002Ddr {
  uint32_t status = MUBL_SG2002_DDR_OFF;  // MUBL_SG2002_DDR_*
  uintptr_t base = 0;                     // MUBL_SG2002_DDR_BASE when usable
  uint64_t bytes = 0;                     // usable bytes: 0 unless READY
  // Valid once training has finished (any status other than OFF or TRAINING):
  uint32_t rate_mt_s = 0;  // trained DDR data rate (MT/s)
  uint32_t vendor = 0;     // DRAM vendor ID from eFuse
  uint32_t chip_id = 0;
  uint32_t train_us = 0;  // training duration in microseconds

  explicit operator bool() const { return bytes != 0; }
};

// Read DDR training status and geometry from µBL's park block. When
// MUBL_SG2002_DDR_EXPECTED_MIB is defined in mubl/board.h, any mismatched size
// is reported as MUBL_SG2002_DDR_SIZE_ERROR.
inline Sg2002Ddr sg2002_ddr() {
  Sg2002Ddr d;
  d.status = mubl_sg2002_ddr_status();  // read status first (includes fence)
  if (d.status == MUBL_SG2002_DDR_OFF || d.status == MUBL_SG2002_DDR_TRAINING) {
    return d;
  }
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  d.rate_mt_s = p->ddr_rate;
  d.vendor = p->ddr_vendor;
  d.chip_id = p->ddr_chip_id;
  d.train_us = p->ddr_ticks / 25U;  // 25 MHz time CSR ticks
  if (d.status != MUBL_SG2002_DDR_READY) return d;
  const uint64_t bytes = mubl_sg2002_ddr_size();  // 0 if size is invalid
#ifdef MUBL_SG2002_DDR_EXPECTED_MIB
  const bool usable = bytes == (uint64_t{MUBL_SG2002_DDR_EXPECTED_MIB} << 20U);
#else
  const bool usable = bytes != 0;
#endif
  if (!usable) {
    d.status = MUBL_SG2002_DDR_SIZE_ERROR;
    return d;
  }
  d.base = MUBL_SG2002_DDR_BASE;
  d.bytes = bytes;
  return d;
}

}  // namespace mucore::mubl

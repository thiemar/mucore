// Application side of µBL's SG2002 park block (app/mubl_sg2002.h): the DDR that
// µBL trained.
//
// µBL trains the DDR at a cold start, on the big C906 while it runs on the
// small one, and leaves the result in the park block.  An application started
// within a few milliseconds of power-up can find it still training (status
// MUBL_SG2002_DDR_TRAINING); one that needs the DDR polls sg2002_ddr() with a
// timeout of its own.  Never train again from here: only µBL's cold start does.
// µBL leaves the data caches off, so the DDR is uncached; an application that
// caches it, or gives it to a DMA master, keeps the cores and the DMA coherent
// itself.  The park block lies in the SRAM: once µcore has lent that to the
// TPU (chip/sg2002/sram.hpp), read sram::ddr(), which kept the record.
#pragma once

#include <cstdint>

// clang-format off
// The board's mubl/board.h first: mubl_sg2002.h needs its MUBL_SG2002_PARK_ADDR.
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
  // Set once training has ended (any status but OFF and TRAINING):
  uint32_t rate_mt_s = 0;  // the rate trained
  uint32_t vendor = 0;     // the memory's vendor, from the eFuse
  uint32_t chip_id = 0;
  uint32_t train_us = 0;  // how long training took

  explicit operator bool() const { return bytes != 0; }
};

// The DDR as µBL left it.  With MUBL_SG2002_DDR_EXPECTED_MIB in the board's
// mubl/board.h, any other size is MUBL_SG2002_DDR_SIZE_ERROR, whatever µBL was
// built with.
inline Sg2002Ddr sg2002_ddr() {
  Sg2002Ddr d;
  d.status = mubl_sg2002_ddr_status();  // read before the rest (it fences)
  if (d.status == MUBL_SG2002_DDR_OFF || d.status == MUBL_SG2002_DDR_TRAINING) {
    return d;
  }
  const volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
  d.rate_mt_s = p->ddr_rate;
  d.vendor = p->ddr_vendor;
  d.chip_id = p->ddr_chip_id;
  d.train_us = p->ddr_ticks / 25U;  // ticks of the 25 MHz time CSR
  if (d.status != MUBL_SG2002_DDR_READY) return d;
  const uint64_t bytes = mubl_sg2002_ddr_size();  // 0 if µBL's is no size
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

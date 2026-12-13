// The SG2002 DDR reader (mucore/mubl/sg2002.hpp) against µBL's
// app/mubl_sg2002.h, with a park block in host memory in place of the one at
// 0x0C03F000.
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "check.hpp"

namespace {
uintptr_t park_address = 0;
}  // namespace

// clang-format off
// Before the header, as the board's mubl/board.h gives them on the target.
#define MUBL_SG2002_PARK_ADDR park_address
#define MUBL_SG2002_DDR_EXPECTED_MIB 256
#include "mucore/mubl/sg2002.hpp"
// clang-format on

// The application reads the block where µBL writes it (park.c asserts these
// too): the job fields first, unchanged, then the DDR record.
static_assert(offsetof(mubl_sg2002_park_t, jobs) == 56);
static_assert(offsetof(mubl_sg2002_park_t, ddr_magic) == 88);
static_assert(offsetof(mubl_sg2002_park_t, ddr_ticks) == 124);
static_assert(sizeof(mubl_sg2002_park_t) == 128);

namespace {

mubl_sg2002_park_t block{};

// What µBL's big core writes when training ends (the board's values).
void finish(uint32_t status, uint32_t size_word) {
  block.ddr_magic = MUBL_SG2002_DDR_MAGIC;
  block.ddr_status = status;
  block.ddr_conf = 0x570003ABU;
  block.ddr_efuse = 0x2C400139U;
  block.ddr_chip_id = 0x1812CU;
  block.ddr_vendor = 2;
  block.ddr_build = 1866;
  block.ddr_rate = 1866;
  block.ddr_size_word = size_word;
  block.ddr_ticks = 150000;  // 6 ms
}

}  // namespace

int main() {
  park_address = reinterpret_cast<uintptr_t>(&block);
  using mucore::mubl::sg2002_ddr;

  // No record: a µBL built without DDR, or one from before it.  Neither needs
  // the park block's own magic, which µBL sets only after training.
  auto d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_OFF && d.base == 0);
  finish(MUBL_SG2002_DDR_READY, 8);
  block.ddr_magic = 0;
  d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_OFF && d.rate_mt_s == 0);

  // Still training: the rest of the record is not read yet.
  finish(MUBL_SG2002_DDR_TRAINING, 8);
  d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_TRAINING);
  CHECK(d.rate_mt_s == 0 && d.chip_id == 0 && d.train_us == 0);

  // Ready: the LicheeRV Nano's 256 MiB.
  finish(MUBL_SG2002_DDR_READY, 8);
  d = sg2002_ddr();
  CHECK(static_cast<bool>(d) && d.status == MUBL_SG2002_DDR_READY);
  CHECK(d.base == 0x80000000U && d.bytes == 0x10000000U);
  CHECK(d.rate_mt_s == 1866 && d.vendor == 2 && d.chip_id == 0x1812CU);
  CHECK(d.train_us == 6000);

  // Ready by µBL's measure but not the board's size, or no size at all.
  for (const uint32_t word : {7U, 9U, 5U, 11U, 0xFFFFFFFFU}) {
    finish(MUBL_SG2002_DDR_READY, word);
    d = sg2002_ddr();
    CHECK(!d && d.status == MUBL_SG2002_DDR_SIZE_ERROR && d.base == 0);
    CHECK(d.rate_mt_s == 1866);
  }

  // Failures keep their status and what µBL recorded, with nothing usable.
  for (const uint32_t status :
       {MUBL_SG2002_DDR_TYPE_ERROR, MUBL_SG2002_DDR_SIZE_ERROR,
        MUBL_SG2002_DDR_TEST_ERROR, MUBL_SG2002_DDR_TRAPPED}) {
    finish(status, 8);
    d = sg2002_ddr();
    CHECK(!d && d.status == status && d.base == 0 && d.bytes == 0);
    CHECK(d.chip_id == 0x1812CU && d.train_us == 6000);
  }
  return test::result();
}

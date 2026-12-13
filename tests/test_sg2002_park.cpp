// Host tests for the SG2002 DDR park-block reader (mucore/mubl/sg2002.hpp
// against app/mubl_sg2002.h), redirecting MUBL_SG2002_PARK_ADDR to host memory.
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "check.hpp"

namespace {
uintptr_t park_address = 0;
}  // namespace

// clang-format off
// Define board-provided macros before including sg2002.hpp.
#define MUBL_SG2002_PARK_ADDR park_address
#define MUBL_SG2002_DDR_EXPECTED_MIB 256
#include "mucore/mubl/sg2002.hpp"
// clang-format on

// Verify park-block layout matches µBL's park.c assertions.
static_assert(offsetof(mubl_sg2002_park_t, jobs) == 56);
static_assert(offsetof(mubl_sg2002_park_t, ddr_magic) == 88);
static_assert(offsetof(mubl_sg2002_park_t, ddr_ticks) == 124);
static_assert(sizeof(mubl_sg2002_park_t) == 128);

namespace {

mubl_sg2002_park_t block{};

// Populate a park block with representative post-training values.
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

  // Missing DDR record (DDR_CFG=none or uninitialized magic).
  auto d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_OFF && d.base == 0);
  finish(MUBL_SG2002_DDR_READY, 8);
  block.ddr_magic = 0;
  d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_OFF && d.rate_mt_s == 0);

  // Training in progress: metadata fields must remain zero.
  finish(MUBL_SG2002_DDR_TRAINING, 8);
  d = sg2002_ddr();
  CHECK(!d && d.status == MUBL_SG2002_DDR_TRAINING);
  CHECK(d.rate_mt_s == 0 && d.chip_id == 0 && d.train_us == 0);

  // Training complete: expected 256 MiB on LicheeRV Nano.
  finish(MUBL_SG2002_DDR_READY, 8);
  d = sg2002_ddr();
  CHECK(static_cast<bool>(d) && d.status == MUBL_SG2002_DDR_READY);
  CHECK(d.base == 0x80000000U && d.bytes == 0x10000000U);
  CHECK(d.rate_mt_s == 1866 && d.vendor == 2 && d.chip_id == 0x1812CU);
  CHECK(d.train_us == 6000);

  // Ready status with unexpected or out-of-range size word reports SIZE_ERROR.
  for (const uint32_t word : {7U, 9U, 5U, 11U, 0xFFFFFFFFU}) {
    finish(MUBL_SG2002_DDR_READY, word);
    d = sg2002_ddr();
    CHECK(!d && d.status == MUBL_SG2002_DDR_SIZE_ERROR && d.base == 0);
    CHECK(d.rate_mt_s == 1866);
  }

  // Error statuses preserve training metadata while reporting 0 usable bytes.
  for (const uint32_t status :
       {MUBL_SG2002_DDR_TYPE_ERROR, MUBL_SG2002_DDR_SIZE_ERROR,
        MUBL_SG2002_DDR_TEST_ERROR, MUBL_SG2002_DDR_TRAPPED}) {
    finish(status, 8);
    d = sg2002_ddr();
    CHECK(!d && d.status == status && d.base == 0 && d.bytes == 0);
    CHECK(d.chip_id == 0x1812CU && d.train_us == 6000);
  }

  // Park-block job helpers compile and operate cleanly on host (non-RISC-V).
  mubl_sg2002_park_sync();
  CHECK(!mubl_sg2002_big_ready());
  block.magic = MUBL_SG2002_PARK_MAGIC;
  block.state = MUBL_SG2002_BIG_IDLE;
  CHECK(mubl_sg2002_big_ready());
  auto dummy_job = +[](uint64_t x) -> uint64_t { return x + 1U; };
  CHECK(mubl_sg2002_big_run(dummy_job, 42U));
  CHECK(block.state == MUBL_SG2002_BIG_POSTED && block.arg == 42U);
  CHECK(!mubl_sg2002_big_ready());
  uint64_t out = 0;
  CHECK(mubl_sg2002_big_poll(&out) == MUBL_SG2002_BIG_RUNNING);
  block.result = 43U;
  block.state = MUBL_SG2002_BIG_DONE_;
  CHECK(mubl_sg2002_big_poll(&out) == MUBL_SG2002_BIG_DONE && out == 43U);
  block.state = MUBL_SG2002_BIG_FAULT_;
  CHECK(mubl_sg2002_big_poll(&out) == MUBL_SG2002_BIG_FAULT);
  return test::result();
}

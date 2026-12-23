// SD card on SDMMC (RM0433/RM0468 "SDMMC" v2): identification at 400 kHz, then
// 4-bit data at up to 25 MHz (default speed). Data moves by the peripheral's
// IDMA through a bounce buffer in the non-cacheable .dma region.
#include <cstring>
#include <initializer_list>

#include "mucore/chip/stm32h7/peripherals.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32h7 {

namespace {

constexpr uint32_t bounce_sectors = 32;
__attribute__((section(".dma"),
               aligned(32))) uint8_t bounce[bounce_sectors * 512];

constexpr uint32_t resp_none = 0;
constexpr uint32_t resp_short = 1;
constexpr uint32_t resp_short_nocrc = 2;
constexpr uint32_t resp_long = 3;

constexpr uint32_t sta_data_errors = SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT |
                                     SDMMC_STA_TXUNDERR | SDMMC_STA_RXOVERR |
                                     SDMMC_STA_IDMATE;
constexpr uint32_t clear_all =
    SDMMC_ICR_CCRCFAILC | SDMMC_ICR_DCRCFAILC | SDMMC_ICR_CTIMEOUTC |
    SDMMC_ICR_DTIMEOUTC | SDMMC_ICR_TXUNDERRC | SDMMC_ICR_RXOVERRC |
    SDMMC_ICR_CMDRENDC | SDMMC_ICR_CMDSENTC | SDMMC_ICR_DATAENDC |
    SDMMC_ICR_DHOLDC | SDMMC_ICR_DBCKENDC | SDMMC_ICR_DABORTC |
    SDMMC_ICR_BUSYD0ENDC | SDMMC_ICR_SDIOITC | SDMMC_ICR_ACKFAILC |
    SDMMC_ICR_ACKTIMEOUTC | SDMMC_ICR_VSWENDC | SDMMC_ICR_CKSTOPC |
    SDMMC_ICR_IDMATEC | SDMMC_ICR_IDMABTCC;

}  // namespace

SDMMC_TypeDef* Sdmmc::regs() const { return instance_ == 2 ? SDMMC2 : SDMMC1; }

bool Sdmmc::present() {
  if (!pins_.detect.valid()) return true;
  gpio::input(pins_.detect, gpio::Pull::up);
  return gpio::read(pins_.detect) == pins_.detect_level;
}

bool Sdmmc::fail() {
  errors_++;
  ready_ = false;
  return false;
}

void Sdmmc::set_clock(uint32_t hz, bool wide) {
  const uint32_t ker = clock::pll1_q_hz();
  uint32_t div = (ker + 2U * hz - 1U) / (2U * hz);
  if (div == 0) div = 1;
  if (div > 1023) div = 1023;
  clock_hz_ = ker / (2U * div);
  regs()->CLKCR =
      div | (wide ? SDMMC_CLKCR_WIDBUS_0 : 0U) | SDMMC_CLKCR_HWFC_EN;
}

bool Sdmmc::command(uint32_t index, uint32_t arg, uint32_t resp,
                    uint32_t extra) {
  SDMMC_TypeDef* s = regs();
  s->ICR = clear_all & ~(SDMMC_ICR_DATAENDC | SDMMC_ICR_DBCKENDC);
  s->ARG = arg;
  s->CMD = index | (resp << SDMMC_CMD_WAITRESP_Pos) | SDMMC_CMD_CPSMEN | extra;
  const uint32_t done =
      resp == resp_none ? SDMMC_STA_CMDSENT : SDMMC_STA_CMDREND;
  for (uint32_t n = 0; n < 2000000U; n++) {
    const uint32_t sta = s->STA;
    if (sta & done) return true;
    if (sta & SDMMC_STA_CTIMEOUT) return false;
    if (sta & SDMMC_STA_CCRCFAIL) return resp == resp_short_nocrc;
  }
  return false;
}

bool Sdmmc::app_command(uint32_t index, uint32_t arg, uint32_t resp) {
  return command(55, rca_ << 16, resp_short) && command(index, arg, resp);
}

bool Sdmmc::wait_ready(uint32_t timeout_ms) {
  const uint64_t end = platform::time_us() + timeout_ms * 1000ULL;
  do {
    if (command(13, rca_ << 16, resp_short)) {
      const uint32_t status = regs()->RESP1;
      if ((status & (1U << 8)) != 0 && ((status >> 9) & 0xFU) == 4U)
        return true;
    }
  } while (platform::time_us() < end);
  return false;
}

bool Sdmmc::init() {
  ready_ = false;
  if (!present()) return false;
  if (instance_ == 2) {
    RCC->AHB2ENR |= RCC_AHB2ENR_SDMMC2EN;
    RCC->AHB2RSTR |= RCC_AHB2RSTR_SDMMC2RST;
    RCC->AHB2RSTR &= ~RCC_AHB2RSTR_SDMMC2RST;
  } else {
    RCC->AHB3ENR |= RCC_AHB3ENR_SDMMC1EN;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_SDMMC1RST;
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_SDMMC1RST;
  }
  __DSB();
  for (Pin p : {pins_.cmd, pins_.d0, pins_.d1, pins_.d2, pins_.d3})
    gpio::alternate(p, gpio::Pull::up, gpio::Speed::very_high);
  gpio::alternate(pins_.ck, gpio::Pull::none, gpio::Speed::very_high);

  SDMMC_TypeDef* s = regs();
  s->POWER = 0;
  platform::delay_ms(2);
  set_clock(400000, false);
  s->POWER = 3U << SDMMC_POWER_PWRCTRL_Pos;
  platform::delay_ms(2);
  rca_ = 0;

  (void)command(0, 0, resp_none);
  const bool v2 =
      command(8, 0x1AA, resp_short) && (s->RESP1 & 0xFFFU) == 0x1AAU;
  const uint32_t ocr_arg = 0x00FF8000U | (v2 ? 0x40000000U : 0U);
  uint32_t ocr = 0;
  const uint64_t end = platform::time_us() + 1000000ULL;
  do {
    if (!app_command(41, ocr_arg, resp_short_nocrc)) return fail();
    ocr = s->RESP1;
    if (ocr & 0x80000000U) break;
    platform::delay_ms(2);
  } while (platform::time_us() < end);
  if ((ocr & 0x80000000U) == 0) return fail();
  high_capacity_ = (ocr & 0x40000000U) != 0;

  if (!command(2, 0, resp_long)) return fail();
  cid_[0] = s->RESP1;
  cid_[1] = s->RESP2;
  cid_[2] = s->RESP3;
  cid_[3] = s->RESP4;
  if (!command(3, 0, resp_short)) return fail();
  rca_ = s->RESP1 >> 16;

  if (!command(9, rca_ << 16, resp_long)) return fail();
  const uint32_t csd[4] = {s->RESP1, s->RESP2, s->RESP3, s->RESP4};
  if ((csd[0] >> 30) == 1U) {
    const uint32_t c_size = ((csd[1] & 0x3FU) << 16) | (csd[2] >> 16);
    sectors_ = (c_size + 1U) * 1024U;
  } else {
    const uint32_t read_bl_len = (csd[1] >> 16) & 0xFU;
    const uint32_t c_size = ((csd[1] & 0x3FFU) << 2) | (csd[2] >> 30);
    const uint32_t mult = (csd[2] >> 15) & 0x7U;
    sectors_ = ((c_size + 1U) << (mult + 2U)) << read_bl_len >> 9;
  }

  if (!command(7, rca_ << 16, resp_short)) return fail();
  if (!high_capacity_ && !command(16, 512, resp_short)) return fail();
  if (!app_command(6, 2, resp_short)) return fail();
  set_clock(25000000, true);
  if (!wait_ready(500)) return fail();
  ready_ = true;
  return true;
}

bool Sdmmc::transfer(uint32_t sector, uint32_t count, bool write) {
  SDMMC_TypeDef* s = regs();
  s->ICR = clear_all;
  s->DTIMER = clock_hz_ / 2U;
  s->DLEN = count * 512U;
  s->DCTRL =
      (9U << SDMMC_DCTRL_DBLOCKSIZE_Pos) | (write ? 0U : SDMMC_DCTRL_DTDIR);
  s->IDMABASE0 = reinterpret_cast<uint32_t>(bounce);
  s->IDMACTRL = SDMMC_IDMA_IDMAEN;
  const uint32_t addr = high_capacity_ ? sector : sector * 512U;
  const uint32_t index =
      write ? (count > 1 ? 25U : 24U) : (count > 1 ? 18U : 17U);
  if (!command(index, addr, resp_short, SDMMC_CMD_CMDTRANS)) {
    s->IDMACTRL = 0;
    return false;
  }
  uint32_t sta = 0;
  const uint64_t end = platform::time_us() + 1000000ULL;
  do {
    sta = s->STA;
    if (sta & (SDMMC_STA_DATAEND | sta_data_errors)) break;
  } while (platform::time_us() < end);
  s->IDMACTRL = 0;
  bool ok = (sta & SDMMC_STA_DATAEND) != 0 && (sta & sta_data_errors) == 0;
  if (count > 1 || !ok) {
    s->DCTRL = 0;
    if (!command(12, 0, resp_short, SDMMC_CMD_CMDSTOP)) ok = false;
  }
  s->ICR = clear_all;
  if (write && ok) ok = wait_ready(500);
  return ok;
}

bool Sdmmc::read(uint32_t sector, uint8_t* buf, uint32_t count) {
  if (!ready_) return false;
  while (count > 0) {
    const uint32_t n = count < bounce_sectors ? count : bounce_sectors;
    if (!transfer(sector, n, false) && !transfer(sector, n, false))
      return fail();
    std::memcpy(buf, bounce, n * 512U);
    buf += n * 512U;
    sector += n;
    count -= n;
  }
  return true;
}

bool Sdmmc::write(uint32_t sector, const uint8_t* buf, uint32_t count) {
  if (!ready_) return false;
  while (count > 0) {
    const uint32_t n = count < bounce_sectors ? count : bounce_sectors;
    std::memcpy(bounce, buf, n * 512U);
    if (!transfer(sector, n, true) && !transfer(sector, n, true)) return fail();
    buf += n * 512U;
    sector += n;
    count -= n;
  }
  return true;
}

bool Sdmmc::sync() { return ready_ && wait_ready(500); }

}  // namespace mucore::stm32h7

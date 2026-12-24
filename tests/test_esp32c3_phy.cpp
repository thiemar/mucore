// Host ASan+UBSan test of the ESP32-C3 PHY bring-up. phy.cpp is compiled as is,
// with tests/esp32c3_model ahead of src/ on the include path. The functions of
// libphy.a are stood in for by the ones below, which record how they are used.
#include <cstdint>
#include <cstring>

#include "check.hpp"
#include "esp_phy_init_data.h"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/phy.hpp"
#include "soc/rtc_cntl_reg.h"
#include "soc/syscon_reg.h"

namespace {

struct Model {
  // As after a reset: the Wi-Fi domain is off and isolated.
  uint32_t dig_pwc = RTC_CNTL_WIFI_FORCE_PD;
  uint32_t dig_iso = RTC_CNTL_WIFI_FORCE_ISO;
  uint32_t other = 0U;

  uint32_t registered = 0U;
  uint32_t wakeups = 0U;
  uint32_t closed = 0U;
  uint8_t tx_limit = 0U;
  esp_phy_calibration_mode_t cal_mode = PHY_RF_CAL_NONE;
  bool full_wakeup = false;  // phy_init_flag() has been called
};

Model g_hw;

bool powered() {
  return (g_hw.dig_pwc & RTC_CNTL_WIFI_FORCE_PD) == 0U &&
         (g_hw.dig_iso & RTC_CNTL_WIFI_FORCE_ISO) == 0U;
}

uint32_t& reg(uint32_t addr) {
  if (addr == RTC_CNTL_DIG_PWC_REG) return g_hw.dig_pwc;
  if (addr == RTC_CNTL_DIG_ISO_REG) return g_hw.dig_iso;
  return g_hw.other;
}

class RamFlash final : public mucore::hal::FlashStorage {
 public:
  RamFlash() { std::memset(data_, 0xFF, sizeof(data_)); }
  size_t page_size() const override { return sizeof(data_); }
  size_t page_count() const override { return 1U; }
  bool read(size_t, size_t offset, uint8_t* out, size_t n) const override {
    std::memcpy(out, data_ + offset, n);
    return true;
  }
  bool erase_page(size_t) override {
    std::memset(data_, 0xFF, sizeof(data_));
    return true;
  }
  bool program(size_t, size_t offset, const uint8_t* data, size_t n) override {
    std::memcpy(data_ + offset, data, n);
    writes++;
    return true;
  }

  uint32_t writes = 0U;

 private:
  uint8_t data_[4096];
};

}  // namespace

namespace mucore::mmio {

uint32_t read(uint32_t addr) { return reg(addr); }
void write(uint32_t addr, uint32_t val) { reg(addr) = val; }

}  // namespace mucore::mmio

extern "C" {

void phy_get_romfunc_addr(void) {}
void phy_set_wifi_mode_only(bool) {}
void phy_bbpll_en_usb(bool) {}
int register_chipv7_phy(const esp_phy_init_data_t* init_data,
                        esp_phy_calibration_data_t*,
                        esp_phy_calibration_mode_t cal_mode) {
  CHECK(powered());
  g_hw.registered++;
  g_hw.tx_limit = init_data->params[2];
  g_hw.cal_mode = cal_mode;
  return 0;
}
void phy_wakeup_init(void) {
  CHECK(powered());
  CHECK(g_hw.full_wakeup);
  g_hw.full_wakeup = false;
  g_hw.wakeups++;
}
uint32_t phy_get_rf_cal_version(void) { return 1201U; }
void phy_close_rf(void) {
  CHECK(powered());
  g_hw.closed++;
}
void phy_xpd_tsens(void) { CHECK(powered()); }
void phy_init_flag(void) { g_hw.full_wakeup = true; }
void phy_param_track_tot(bool, bool) { CHECK(powered()); }
void chip_v7_set_chan(uint8_t, uint8_t) { CHECK(powered()); }
void tx_pwctrl_background(uint8_t, uint8_t) {}
void rom1_disable_wifi_agc(void) {}
void rom1_enable_wifi_agc(void) {}
void phy_disable_low_rate(void) {}
const char* get_phy_version_str(void) { return "model"; }

}  // extern "C"

int main() {
  namespace phy = mucore::esp32c3::phy;
  RamFlash flash;

  CHECK(!powered());
  CHECK(phy::init(&flash, 72));
  CHECK(phy::is_initialized() && powered());
  CHECK(g_hw.registered == 1U && g_hw.wakeups == 0U);
  CHECK(g_hw.cal_mode == PHY_RF_CAL_FULL && flash.writes == 1U);
  CHECK(g_hw.tx_limit == 72U);

  // The PHY is registered once per reset. On an ESP32-C3 v0.4, a second time
  // left the receiver deaf.
  for (uint32_t i = 1U; i <= 3U; i++) {
    phy::deinit();
    CHECK(!phy::is_initialized() && !powered());
    CHECK(!phy::set_channel(6U));
    phy::deinit();  // harmless when it is off
    CHECK(g_hw.closed == i);

    CHECK(phy::init(&flash, 72));
    CHECK(phy::is_initialized() && powered());
    CHECK(phy::channel() == 1U && phy::set_channel(6U));
    CHECK(phy::init(&flash, 72));  // already on
    CHECK(g_hw.wakeups == i);
  }
  CHECK(g_hw.registered == 1U);
  CHECK(flash.writes == 1U);

  // The TX power limit is part of what is registered, so a different one is
  // refused rather than ignored.
  CHECK(!phy::init(&flash, 40));
  CHECK(phy::is_initialized() && powered());
  phy::deinit();
  CHECK(!phy::init(&flash, 40));
  CHECK(!phy::is_initialized() && !powered());
  CHECK(phy::init(&flash, 72));
  CHECK(g_hw.registered == 1U && g_hw.tx_limit == 72U);
  return test::result();
}

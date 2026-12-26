// Bare-metal ESP32-C3 libphy.a integration: modem power/clock bring-up, RF
// calibration with optional CRC-checked flash caching, channel tuning, and
// periodic PLL tracking — zero FreeRTOS, zero dynamic allocation.
#include "mucore/chip/esp32c3/phy.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "esp_phy_init_data.h"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/hal/platform.hpp"
#include "soc/rtc_cntl_reg.h"
#include "soc/syscon_reg.h"

extern "C" {
// Symbols provided by third_party/esp-phy-lib/esp32c3/libphy.a.
void phy_get_romfunc_addr(void);
void phy_set_wifi_mode_only(bool wifi_only);
void phy_bbpll_en_usb(bool en);
int register_chipv7_phy(const esp_phy_init_data_t* init_data,
                        esp_phy_calibration_data_t* cal_data,
                        esp_phy_calibration_mode_t cal_mode);
uint32_t phy_get_rf_cal_version(void);
void phy_wakeup_init(void);
void phy_close_rf(void);
void phy_xpd_tsens(void);
void phy_init_flag(void);
void phy_param_track_tot(bool en_wifi, bool en_ble_154);
void chip_v7_set_chan(uint8_t primary, uint8_t secondary);
void tx_pwctrl_background(uint8_t arg0, uint8_t arg1);
void rom1_disable_wifi_agc(void);
void rom1_enable_wifi_agc(void);
void phy_disable_low_rate(void);
const char* get_phy_version_str(void);
}

namespace {

// PWDET SAR power control register (ESP-IDF
// hal/esp32c3/include/hal/sar_ctrl_ll.h).
constexpr uint32_t kPwdetConfReg = 0x6000E060U;
constexpr uint32_t kPwdetSarPowerForce = (1U << 7);
constexpr uint32_t kPwdetSarPowerCntl = (1U << 6);

// Wi-Fi + common modem clocks (excludes Bluetooth baseband/LC bits 11, 16, 17).
constexpr uint32_t kWifiModemClkMask =
    SYSTEM_WIFI_CLK_WIFI_BT_COMMON_M | (1U << 6) | SYSTEM_WIFI_CLK_RNG_EN;

constexpr uint32_t kCalRecordMagic = 0x50485943U;  // "PHYC"
constexpr uint64_t kTrackPllPeriodUs = 1000000ULL;

struct StoredCalRecord {
  uint32_t magic;
  uint32_t cal_version;
  uint8_t mac[6];
  uint8_t pad[2];
  esp_phy_calibration_data_t data;
  uint32_t crc32;
};

static_assert(sizeof(StoredCalRecord) <= 4096U,
              "PHY calibration record must fit in one 4 KiB flash sector");

// Static DRAM storage (zero heap). libphy.a works directly on `data`.
StoredCalRecord g_cal_record{};
bool g_phy_initialized = false;
bool g_phy_registered = false;  // register_phy() has run since the reset
int8_t g_max_tx_power_qdbm = 0;
uint8_t g_current_channel = 1U;
uint64_t g_last_track_us = 0ULL;

// Read the stored record into g_cal_record. If this returns false, the contents
// of g_cal_record are not to be used.
bool load_cal_from_flash(mucore::hal::FlashStorage* flash,
                         const uint8_t sta_mac[6], uint32_t want_version) {
  if (flash == nullptr || flash->page_size() < sizeof(StoredCalRecord)) {
    return false;
  }
  if (!flash->read(0U, 0U, reinterpret_cast<uint8_t*>(&g_cal_record),
                   sizeof(g_cal_record))) {
    return false;
  }
  if (g_cal_record.magic != kCalRecordMagic ||
      g_cal_record.cal_version != want_version) {
    return false;
  }
  if (std::memcmp(g_cal_record.mac, sta_mac, 6U) != 0) {
    return false;
  }
  const uint32_t calc =
      mucore::crc32(reinterpret_cast<const uint8_t*>(&g_cal_record),
                    offsetof(StoredCalRecord, crc32));
  return calc == g_cal_record.crc32;
}

void store_cal_to_flash(mucore::hal::FlashStorage* flash,
                        const uint8_t sta_mac[6], uint32_t version) {
  if (flash == nullptr || flash->page_size() < sizeof(StoredCalRecord)) {
    return;
  }
  g_cal_record.magic = kCalRecordMagic;
  g_cal_record.cal_version = version;
  std::memcpy(g_cal_record.mac, sta_mac, 6U);
  g_cal_record.pad[0] = 0U;
  g_cal_record.pad[1] = 0U;
  g_cal_record.crc32 =
      mucore::crc32(reinterpret_cast<const uint8_t*>(&g_cal_record),
                    offsetof(StoredCalRecord, crc32));
  if (flash->erase_page(0U)) {
    (void)flash->program(0U, 0U,
                         reinterpret_cast<const uint8_t*>(&g_cal_record),
                         sizeof(g_cal_record));
  }
}

// Calibrate the PHY and give libphy.a its init data. Once per reset.
void register_phy(mucore::hal::FlashStorage* cal_flash,
                  int8_t max_tx_power_qdbm) {
  esp_phy_init_data_t init_data = MUCORE_ESP32C3_PHY_INIT_DATA_DEFAULT;
  for (size_t i = 2U; i <= 15U; i++) {
    if (init_data.params[i] > static_cast<uint8_t>(max_tx_power_qdbm)) {
      init_data.params[i] = static_cast<uint8_t>(max_tx_power_qdbm);
    }
  }

  uint8_t sta_mac[6]{};
  (void)mucore::platform::unique_id(sta_mac, sizeof(sta_mac));
  const uint32_t cal_ver = phy_get_rf_cal_version() & ~(1U << 16);

  esp_phy_calibration_mode_t mode = PHY_RF_CAL_PARTIAL;
  if (!load_cal_from_flash(cal_flash, sta_mac, cal_ver)) {
    mode = PHY_RF_CAL_FULL;
    std::memset(&g_cal_record, 0, sizeof(g_cal_record));
  }
  std::memcpy(g_cal_record.data.mac, sta_mac, sizeof(sta_mac));

  const int cal_ret = register_chipv7_phy(&init_data, &g_cal_record.data, mode);
  if (cal_flash != nullptr && (mode == PHY_RF_CAL_FULL || cal_ret == 1)) {
    store_cal_to_flash(cal_flash, sta_mac, cal_ver);
  }
}

void modem_power_on() {
  // Power up Wi-Fi digital domain (ESP-IDF
  // phy_init.c:esp_wifi_bt_power_domain_on).
  mucore::mmio::clear_bits(RTC_CNTL_DIG_PWC_REG, RTC_CNTL_WIFI_FORCE_PD);
  mucore::platform::delay_us(10U);

  // Enable Wi-Fi + common modem + RNG clocks.
  mucore::mmio::set_bits(SYSTEM_WIFI_CLK_EN_REG, kWifiModemClkMask);

  // Pulse modem reset while powering up.
  mucore::mmio::set_bits(SYSCON_WIFI_RST_EN_REG, MODEM_RESET_FIELD_WHEN_PU);
  std::atomic_thread_fence(std::memory_order_seq_cst);
  mucore::mmio::clear_bits(SYSCON_WIFI_RST_EN_REG, MODEM_RESET_FIELD_WHEN_PU);

  // Release digital isolation on the Wi-Fi domain.
  mucore::mmio::clear_bits(RTC_CNTL_DIG_ISO_REG, RTC_CNTL_WIFI_FORCE_ISO);
  // Put SAR PWDET control into default FSM state.
  mucore::mmio::clear_bits(kPwdetConfReg, kPwdetSarPowerForce);
}

void modem_power_off() {
  mucore::mmio::set_bits(RTC_CNTL_DIG_ISO_REG, RTC_CNTL_WIFI_FORCE_ISO);
  mucore::mmio::set_bits(RTC_CNTL_DIG_PWC_REG, RTC_CNTL_WIFI_FORCE_PD);
}

}  // namespace

// Bare-metal C hooks required by libphy.a (zero FreeRTOS, zero heap).
extern "C" {

#if defined(__riscv)  // the host test of this file has no mstatus

// Nested IRQ-masking state for phy_i2c_enter_critical / phy_i2c_exit_critical.
static uint32_t g_i2c_crit_depth = 0U;
static uint32_t g_i2c_saved_mstatus = 0U;

__attribute__((section(".iram.text"))) uint32_t phy_enter_critical(void) {
  uint32_t mstatus = 0U;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  return mstatus;
}

__attribute__((section(".iram.text"))) void phy_exit_critical(uint32_t level) {
  if ((level & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

__attribute__((section(".iram.text"))) void phy_i2c_enter_critical(void) {
  uint32_t mstatus = 0U;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  if (g_i2c_crit_depth == 0U) {
    g_i2c_saved_mstatus = mstatus;
  }
  g_i2c_crit_depth++;
}

__attribute__((section(".iram.text"))) void phy_i2c_exit_critical(void) {
  if (g_i2c_crit_depth > 0U) {
    g_i2c_crit_depth--;
    if (g_i2c_crit_depth == 0U && (g_i2c_saved_mstatus & 8U) != 0U) {
      __asm volatile("csrsi mstatus, 8" ::: "memory");
    }
  }
}

#endif  // defined(__riscv)

void phy_set_pwdet_power(bool en) {
  if (en) {
    mucore::mmio::set_bits(kPwdetConfReg,
                           kPwdetSarPowerForce | kPwdetSarPowerCntl);
  } else {
    mucore::mmio::clear_bits(kPwdetConfReg, kPwdetSarPowerForce);
  }
}

int phy_printf(const char*, ...) { return 0; }

void coex_pti_print(void) {}

}  // extern "C"

namespace mucore::esp32c3::phy {

bool init(hal::FlashStorage* cal_flash, int8_t max_tx_power_qdbm) {
  if (max_tx_power_qdbm < 8) max_tx_power_qdbm = 8;
  if (max_tx_power_qdbm > 80) max_tx_power_qdbm = 80;
  if (g_phy_registered && max_tx_power_qdbm != g_max_tx_power_qdbm) {
    return false;
  }
  if (g_phy_initialized) return true;

  modem_power_on();

  // Bind mask-ROM PHY helper table, enable Wi-Fi-only mode, and preserve the
  // 48 MHz BBPLL USB Serial/JTAG clock during calibration.
  if (!g_phy_registered) phy_get_romfunc_addr();
  phy_set_wifi_mode_only(true);
  phy_bbpll_en_usb(true);

  if (g_phy_registered) {
    // libphy.a still has its calibration and init data, and phy_init_flag() in
    // deinit() makes this restore everything that lost its power. Registering
    // the PHY a second time instead leaves the receiver deaf.
    phy_wakeup_init();
  } else {
    register_phy(cal_flash, max_tx_power_qdbm);
    g_max_tx_power_qdbm = max_tx_power_qdbm;
    g_phy_registered = true;
  }

  phy_param_track_tot(true, false);
  g_last_track_us = platform::time_us();
  g_current_channel = 1U;
  g_phy_initialized = true;
  return true;
}

void deinit() {
  if (!g_phy_initialized) return;
  phy_close_rf();
  phy_xpd_tsens();
  phy_init_flag();
  modem_power_off();
  g_phy_initialized = false;
}

bool is_initialized() { return g_phy_initialized; }

bool set_channel(uint8_t primary_ch, uint8_t secondary_ch) {
  if (!g_phy_initialized || primary_ch < 1U || primary_ch > 14U ||
      secondary_ch > 2U) {
    return false;
  }
  chip_v7_set_chan(primary_ch, secondary_ch);
  g_current_channel = primary_ch;
  return true;
}

uint8_t channel() { return g_current_channel; }

void track_pll() {
  if (!g_phy_initialized) return;
  const uint64_t now = platform::time_us();
  if ((now - g_last_track_us) >= kTrackPllPeriodUs) {
    g_last_track_us = now;
    phy_param_track_tot(true, false);
  }
}

void tx_pwctrl_step() {
  if (!g_phy_initialized) return;
  tx_pwctrl_background(1U, 0U);
}

void disable_agc() {
  if (g_phy_initialized) rom1_disable_wifi_agc();
}

void enable_agc() {
  if (g_phy_initialized) rom1_enable_wifi_agc();
}

void disable_low_rate() {
  if (g_phy_initialized) phy_disable_low_rate();
}

const char* version() { return get_phy_version_str(); }

}  // namespace mucore::esp32c3::phy

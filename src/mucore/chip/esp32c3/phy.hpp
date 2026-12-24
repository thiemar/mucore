// Bare-metal ESP32-C3 RF/PHY driver wrapping Espressif's libphy.a directly
// without FreeRTOS or dynamic allocation.
#pragma once

#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace mucore::esp32c3::phy {

// Power up the Wi-Fi/modem domain, run or load RF calibration (optionally
// persisted in `cal_flash` page 0), and enable USB-safe BBPLL operation.
// `max_tx_power_qdbm` caps TX power in 0.25 dBm steps (default 80 = 20 dBm).
// The first call after a reset sets the cap. A later one, after deinit(),
// restores the PHY without using `cal_flash`, and returns false if the cap is a
// different one.
bool init(hal::FlashStorage* cal_flash = nullptr,
          int8_t max_tx_power_qdbm = 80);

void deinit();
bool is_initialized();

// Tune RF/baseband to 2.4 GHz channel 1..14 (secondary: 0=HT20, 1=above,
// 2=below).
bool set_channel(uint8_t primary_ch, uint8_t secondary_ch = 0);
uint8_t channel();

// Periodic RF PLL temperature/drift tracking (rate-limited to 1 Hz internally).
void track_pll();

// Periodic background TX power control update (call after ~4 TX frames).
void tx_pwctrl_step();

// Temporarily gate Wi-Fi AGC around MAC state transitions during channel
// switch.
void disable_agc();
void enable_agc();

// Disable legacy sub-1 Mbps low-rate PHY mode (matches ESP32-C3 MAC init).
void disable_low_rate();

// Return the embedded Espressif libphy version string.
const char* version();

}  // namespace mucore::esp32c3::phy

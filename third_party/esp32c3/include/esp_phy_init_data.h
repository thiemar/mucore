/*
 * SPDX-FileCopyrightText: 2015-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Standalone ESP32-C3 PHY initialization structures and default TX power table
 * extracted from ESP-IDF v5.5 (components/esp_phy/include/esp_phy_init.h and
 * components/esp_phy/esp32c3/phy_init_data.c) without sdkconfig.h dependency.
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t params[128];
} esp_phy_init_data_t;

typedef struct {
  uint8_t version[4];
  uint8_t mac[6];
  uint8_t opaque[1894];
} esp_phy_calibration_data_t;

typedef enum {
  PHY_RF_CAL_PARTIAL = 0x00000000,
  PHY_RF_CAL_NONE = 0x00000001,
  PHY_RF_CAL_FULL = 0x00000002,
} esp_phy_calibration_mode_t;

#ifndef MUCORE_ESP_PHY_MAX_TX_POWER_DBM
#define MUCORE_ESP_PHY_MAX_TX_POWER_DBM 20
#endif

#define MUCORE_PHY_LIMIT(val, low, high) \
  (((val) < (low)) ? (low) : (((val) > (high)) ? (high) : (val)))

/* Default ESP32-C3 PHY init data (ESP-IDF v5.5, 112 defined bytes + 16 zero). */
#define MUCORE_ESP32C3_PHY_INIT_DATA_DEFAULT                            \
  {                                                                     \
    {                                                                   \
      0x00, 0x00,                                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x50),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x50),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x50),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x4c),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x4c),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x48),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x4c),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x48),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x48),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x44),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x4a),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x46),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x46),                                       \
          MUCORE_PHY_LIMIT(MUCORE_ESP_PHY_MAX_TX_POWER_DBM * 4, 0,      \
                           0x42),                                       \
          0x00, 0x00, 0x00,                                             \
          /* 51 x 0xff (bytes 19..69) */                                \
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,   \
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,   \
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,   \
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,   \
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,   \
          0xff,                                                         \
          /* 41 x 0x00 (bytes 70..110) */                               \
          0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                                 \
          0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                                 \
          0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                                 \
          0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                                 \
          0,                                                            \
          /* byte 111 */                                                \
          0x74                                                          \
    }                                                                   \
  }

#ifdef __cplusplus
}
#endif

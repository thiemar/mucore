# ESP32-C3 Minimal Register Headers & ROM Linker Scripts

Vendored Apache-2.0 files extracted from Espressif's `esp-idf` so `thiemar/mucore` does not require pulling the full multi-hundred-MB ESP-IDF tree as a submodule.

- **Upstream repository:** `https://github.com/espressif/esp-idf`
- **Upstream tag:** `v5.5`
- **Upstream commit:** `8c750b088c7cd857d079c0eeb495da199b359461`
- **Matching `third_party/esp-phy-lib` commit:** `f6746ceea821b3800e8700d7e535f5df7304b8e5`
- **License:** Apache License 2.0 (see [LICENSE](LICENSE))

## Included Paths

- `include/esp_bit_defs.h`, `include/esp_assert.h`: from `components/esp_common/include/`
- `include/soc/`: selected register & interrupt definitions from `components/soc/esp32c3/include/soc/` and `components/soc/esp32c3/register/soc/`
- `include/esp32c3/rom/`: minimal ROM prototypes (`spi_flash.h`, `cache.h`, `ets_sys.h`, `rtc.h`) from `components/esp_rom/esp32c3/include/esp32c3/rom/`
- `include/esp_phy_init_data.h`: standalone `esp_phy_init_data_t` / `esp_phy_calibration_data_t` structs and default ESP32-C3 TX power table from `components/esp_phy/`
- `ld/`: `esp32c3.rom.ld`, `esp32c3.rom.api.ld`, `esp32c3.rom.eco3.ld`, `esp32c3.rom.eco7.ld` from `components/esp_rom/esp32c3/ld/`

/* Minimal standalone SPI flash ROM types matching ESP32-C3 mask ROM ABI. */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  ESP_ROM_SPIFLASH_QIO_MODE = 0,
  ESP_ROM_SPIFLASH_QOUT_MODE,
  ESP_ROM_SPIFLASH_DIO_MODE,
  ESP_ROM_SPIFLASH_DOUT_MODE,
  ESP_ROM_SPIFLASH_FASTRD_MODE,
  ESP_ROM_SPIFLASH_SLOWRD_MODE,
} esp_rom_spiflash_read_mode_t;

typedef enum {
  ESP_ROM_SPIFLASH_RESULT_OK = 0,
  ESP_ROM_SPIFLASH_RESULT_ERR = 1,
  ESP_ROM_SPIFLASH_RESULT_TIMEOUT = 2,
} esp_rom_spiflash_result_t;

typedef struct {
  uint32_t device_id;
  uint32_t chip_size;
  uint32_t block_size;
  uint32_t sector_size;
  uint32_t page_size;
  uint32_t status_mask;
} esp_rom_spiflash_chip_t;

#ifdef __cplusplus
}
#endif

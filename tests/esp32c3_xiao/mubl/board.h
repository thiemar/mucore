/*
 * Board identity and flash/RAM memory map for Seeed Studio XIAO ESP32-C3 +
 * TJA1051 bring-up target. Single source of truth for board identity,
 * flash partitions, RAM layout, and verified schematic pin assignments.
 */
#ifndef MUBL_BOARD_H
#define MUBL_BOARD_H

#define MUBL_BOARD_NAME "com.thiemar.xiao-esp32c3-bringup"
#define MUBL_BOARD_ID 3203
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

/* External SPI flash layout (4 MiB; top 64 KiB reserved for config/PHY). */
#define MUCORE_FLASH_TOTAL_SIZE (4096 * 1024)
#define MUCORE_CONFIG_FLASH_ORIGIN 0x3F0000
#define MUCORE_CONFIG_FLASH_SECTORS 2
#define MUCORE_CONFIG_FLASH_SIZE (MUCORE_CONFIG_FLASH_SECTORS * 4096)
#define MUCORE_PHY_CAL_FLASH_ORIGIN 0x3F2000
#define MUCORE_PHY_CAL_FLASH_SECTORS 1
#define MUCORE_APP_FLASH_SIZE MUCORE_CONFIG_FLASH_ORIGIN

/* On-chip SRAM partition (368 KiB usable across IRAM + DRAM;
 * 16 KiB ICache + 16 KiB ROM reserved). */
#define MUCORE_SRAM_USABLE_SIZE 0x5C000
#define MUCORE_IRAM_SIZE_NO_WIFI (32 * 1024)
#define MUCORE_IRAM_SIZE_WIFI (64 * 1024)
#define MUCORE_MIN_STACK_SIZE (8 * 1024)

/* Verified Seeed Studio XIAO ESP32-C3 + TJA1051 pinout:
 *   TWAI_TX:    D4 / GPIO6  -> TJA1051T/3 TXD
 *   TWAI_RX:    D5 / GPIO7  -> TJA1051T/3 RXD
 *   CAN_SILENT: D3 / GPIO5  -> TJA1051T/3 S (HIGH = silent, LOW = normal)
 */
#define MUCORE_PIN_CAN_TX 6
#define MUCORE_PIN_CAN_RX 7
#define MUCORE_PIN_CAN_SILENT 5

#endif /* MUBL_BOARD_H */

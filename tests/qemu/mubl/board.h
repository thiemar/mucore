/* Minimal µBL board header for QEMU MPS2 AN386 Cortex-M4F verification. */
#define MUBL_FAMILY MUBL_FAMILY_F3
#define MUBL_BOARD_NAME "com.thiemar.mucore-qemu"
#define MUBL_BOARD_ID 3999
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

#define MUBL_FLASH_BASE 0x00000000
#define MUBL_BL_SIZE 0
#define MUBL_APP_SIZE (256 * 1024)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (64 * 1024)
#define MUBL_DRONECAN 1
#define MUBL_CAN_RX_PIN MUBL_PIN('A', 11, 9)
#define MUBL_CAN_TX_PIN MUBL_PIN('A', 12, 9)

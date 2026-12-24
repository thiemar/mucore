/* Minimal standalone section attribute macros for vendored ESP32-C3 headers. */
#pragma once

#define ROMFN_ATTR
#define IRAM_ATTR __attribute__((section(".iram.text")))
#define DRAM_ATTR __attribute__((section(".data")))

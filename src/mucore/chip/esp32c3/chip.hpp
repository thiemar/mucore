// ESP32-C3 chip layer: clocks, pins, GPIO matrix, and SYSTIMER timebase.
#pragma once

#include <cstdint>

#include "mucore/arch/riscv32/irq.hpp"
#include "mucore/core/scheduler.hpp"

#define MUCORE_IRQ_COUNT 31

namespace mucore::esp32c3 {

struct ClockConfig {
  uint32_t xtal_mhz = 40U;
  uint32_t cpu_mhz = 160U;  // 160 or 80 MHz (from 480 MHz BBPLL) or 40 MHz XTAL
};

struct Pin {
  uint8_t num = 0xFFU;  // GPIO 0..21; 0xFF = invalid / unused

  constexpr bool valid() const { return num <= 21U; }
};

inline constexpr Pin no_pin{0xFFU};

namespace clock {
void init(const ClockConfig& cfg = ClockConfig{});
uint32_t cpu_hz();
uint32_t apb_hz();
uint32_t xtal_hz();
}  // namespace clock

namespace gpio {

enum class Pull : uint8_t { none = 0, up = 1, down = 2 };
enum class Drive : uint8_t { ma5 = 0, ma10 = 1, ma20 = 2, ma40 = 3 };

// Returns true for GPIO12..17 (wired to internal/external SPI flash on
// ESP32-C3FN4/FH4 modules such as Seeed Studio XIAO ESP32-C3).
constexpr bool is_flash_pin(Pin p) { return p.num >= 12U && p.num <= 17U; }

void output(Pin p, bool initial_high, bool open_drain = false,
            Pull pull = Pull::none, Drive drive = Drive::ma20);
void input(Pin p, Pull pull = Pull::none);
void route_output(Pin p, uint32_t periph_out_sig, bool open_drain = false,
                  Pull pull = Pull::none, Drive drive = Drive::ma20);
void route_input(Pin p, uint32_t periph_in_sig, Pull pull = Pull::none);
// Route an already-configured pin (e.g. an output pin with FUN_IE=1) into a
// peripheral input signal without disabling its output driver (useful for
// internal GPIO-matrix loopback).
void route_input_shared(Pin p, uint32_t periph_in_sig);
void write(Pin p, bool high);
bool read(Pin p);

}  // namespace gpio

namespace timebase {
// Initialize SYSTIMER unit 0 (16 MHz, 52-bit monotonic clock).
void init();
// Start the 1 kHz scheduler tick via SYSTIMER comparator 0.
void start_tick(uint8_t irq_priority = irq::prio_tick);
}  // namespace timebase

}  // namespace mucore::esp32c3

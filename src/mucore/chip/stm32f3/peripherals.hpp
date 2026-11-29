// Concrete STM32F3 peripheral implementations behind mucore/hal/interfaces.hpp.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/chip/stm32f3/chip.hpp"
#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32f3 {

class GpioOutput : public hal::GpioOut {
public:
    GpioOutput(Pin pin, bool initial_high, bool open_drain = false,
               gpio::Pull pull = gpio::Pull::none, gpio::Speed speed = gpio::Speed::low);
    void init();
    void write(bool high) override;

private:
    Pin pin_;
    bool initial_;
    bool open_drain_;
    gpio::Pull pull_;
    gpio::Speed speed_;
};

// Hardware rising-edge 1PPS capture backed by TIM2_CH1 (requires timebase::init(pps_pin)).
class PpsTimerCapture : public hal::PpsCapture {
public:
    bool take_pulse(uint64_t& ts_us) override;
    uint32_t pulse_count() const override;
};

// STM32F3 interrupt-driven USART driver (USART1, USART2, USART3).
class Uart : public hal::UartPort {
public:
    Uart(USART_TypeDef* reg, Pin tx, Pin rx, uint32_t baud,
         uint8_t irq_priority = irq::prio_device);
    void init();
    size_t write(const uint8_t* data, size_t n) override;
    size_t read(uint8_t* data, size_t max) override;
    size_t available() const override { return rx_.size(); }
    size_t write_space() const override { return tx_.free(); }
    bool set_baud(uint32_t baud) override;
    uint32_t rx_overruns() const override { return overruns_.load(std::memory_order_relaxed); }

    void on_irq();

private:
    void apply_baud(uint32_t baud);

    USART_TypeDef* reg_;
    Pin tx_pin_;
    Pin rx_pin_;
    uint32_t baud_;
    uint8_t irq_priority_;
    ByteRing<512> rx_;
    ByteRing<128> tx_;
    std::atomic<uint32_t> overruns_{0};
};

// STM32F3 SPI master (8-bit FIFO mode, Mode 0, software CS, optional power-off pin parking
// and CS setup / inter-transfer timing guards).
class SpiMaster : public hal::SpiDevice {
public:
    SpiMaster(SPI_TypeDef* reg, Pin sck, Pin miso, Pin cs, uint32_t max_hz,
              uint32_t cs_setup_us = 0U, uint32_t min_gap_us = 0U, Pin mosi = Pin{});

    void init();
    bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) override;
    void set_bus_powered(bool powered) override;

private:
    void configure_peripheral();

    SPI_TypeDef* reg_;
    Pin sck_;
    Pin miso_;
    Pin cs_;
    Pin mosi_;
    uint32_t max_hz_;
    uint32_t cs_setup_us_;
    uint32_t min_gap_us_;
    uint32_t last_done_cycles_ = 0;
    bool powered_ = false;
};

// Unified STM32F3 bxCAN interrupt-driven driver (DroneCAN 29-bit extended frames):
// - Hardware acceptance filters (14 32-bit mask banks routed to FIFO 0 or FIFO 1)
// - 3 TX mailboxes in chronological request order (TXFP) + automatic bus-off recovery (ABOM)
// - Optional transceiver silent/standby pin control (e.g. TJA1051T/3 S pin)
// - Optional hardware TX completion timestamp capture (for GlobalTimeSync master)
// - Listen-only mode + bus-error detection for autobaud
class BxCan : public hal::CanBus {
public:
    static constexpr size_t max_filter_banks = 14;

    BxCan(Pin rx, Pin tx, Pin silent_pin = Pin{}, bool silent_active_high = true,
          uint8_t irq_priority = irq::prio_device);

    bool init(uint32_t bitrate, bool listen_only = false) override;
    bool set_filters(const hal::CanFilter* filters, size_t count) override;
    bool receive(hal::CanFrame& out) override;
    bool transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts = false) override;
    bool tx_idle() const override;
    bool take_tx_timestamp(uint64_t& ts_us) override;
    bool take_bus_error() override;
    uint32_t rx_dropped() const override { return rx_dropped_.load(std::memory_order_relaxed); }
    bool error_warning() const override;
    uint32_t bitrate() const override { return bitrate_; }

    void set_rx_wakeup(void (*fn)()) { rx_wakeup_ = fn; }

    void on_rx_irq(uint8_t fifo);
    void on_tx_irq();

private:
    void set_filter_bank(uint8_t bank, uint8_t fifo, uint32_t id, uint32_t mask);

    Pin rx_pin_;
    Pin tx_pin_;
    Pin silent_pin_;
    bool silent_active_high_;
    uint8_t irq_priority_;
    bool listen_only_ = false;
    uint32_t bitrate_ = 1000000U;
    SpscRing<hal::CanFrame, 16> rx_ring_;
    std::atomic<uint32_t> rx_dropped_{0};
    std::atomic<uint8_t> track_ts_mask_{0};
    std::atomic<bool> tx_ts_ready_{false};
    uint64_t last_tx_ts_us_ = 0;
    void (*rx_wakeup_)() = nullptr;
};

class InternalFlash : public hal::FlashStorage {
public:
    InternalFlash(uint32_t base_addr, size_t page_count);
    size_t page_size() const override { return 2048U; }
    size_t page_count() const override { return pages_; }
    bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override;
    bool erase_page(size_t page) override;
    bool program(size_t page, size_t offset, const uint8_t* data, size_t n) override;

private:
    uint32_t base_addr_;
    size_t pages_;
};

}  // namespace mucore::stm32f3

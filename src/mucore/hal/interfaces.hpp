// Hardware abstraction interfaces for µcore. Everything in portable core/ and drivers/
// depends only on these interfaces, never on a specific MCU or board layout.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mucore::hal {

class SpiDevice {
public:
    virtual ~SpiDevice() = default;
    // Perform a full-duplex transfer of n bytes with CS asserted around the frame.
    // Either tx or rx may be nullptr (sends 0x00 if tx == nullptr).
    virtual bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) = 0;
    // Place SPI bus pins into a safe low-power / non-back-powering state when the slave is off,
    // or re-enable them once the slave is powered.
    virtual void set_bus_powered(bool powered) { (void)powered; }
};

class UartPort {
public:
    virtual ~UartPort() = default;
    virtual size_t write(const uint8_t* data, size_t n) = 0;
    virtual size_t read(uint8_t* data, size_t max) = 0;
    virtual size_t available() const = 0;
    virtual size_t write_space() const = 0;
    virtual bool set_baud(uint32_t baud)
    {
        (void)baud;
        return true;
    }
    virtual uint32_t rx_overruns() const { return 0; }
};

struct CanFrame {
    uint32_t id = 0;     // 29-bit extended CAN ID
    uint8_t data[8]{};
    uint8_t len = 0;
    uint64_t ts_us = 0;  // monotonic reception timestamp (us)
};

// 32-bit extended-ID acceptance filter entry (matches when (rx_id & mask) == (id & mask)).
struct CanFilter {
    uint32_t id = 0;
    uint32_t mask = 0;
    uint8_t fifo = 0;

    // DroneCAN service request addressed to node_id (service=1, request=1, dst=node_id).
    static constexpr CanFilter dronecan_service_request(uint8_t node_id, uint8_t target_fifo = 1U)
    {
        return CanFilter{
            0x8000U | (static_cast<uint32_t>(node_id & 0x7FU) << 8) | 0x80U,
            0x0000FF80U,
            target_fifo,
        };
    }

    // DroneCAN broadcast message with data_type_id (service=0, dtid=bits 23..8).
    static constexpr CanFilter dronecan_message(uint16_t data_type_id, uint8_t target_fifo = 0U)
    {
        return CanFilter{
            static_cast<uint32_t>(data_type_id) << 8,
            0x00FFFF80U,
            target_fifo,
        };
    }

    // Accept all 29-bit extended data frames.
    static constexpr CanFilter accept_all(uint8_t target_fifo = 0U)
    {
        return CanFilter{0U, 0U, target_fifo};
    }
};

class CanBus {
public:
    virtual ~CanBus() = default;
    virtual bool init(uint32_t bitrate, bool listen_only = false) = 0;
    // Install hardware acceptance filters. Passing count == 0 accepts all 29-bit extended frames.
    virtual bool set_filters(const CanFilter* filters, size_t count)
    {
        (void)filters;
        (void)count;
        return true;
    }
    virtual bool receive(CanFrame& out) = 0;
    // Queue a 29-bit extended frame for transmission. When track_ts is true, hardware TX
    // completion records a monotonic timestamp retrievable via take_tx_timestamp().
    virtual bool transmit(uint32_t id, const uint8_t* data, uint8_t len, bool track_ts = false) = 0;
    virtual bool tx_idle() const = 0;
    virtual bool take_tx_timestamp(uint64_t& ts_us)
    {
        (void)ts_us;
        return false;
    }
    // Returns true if a CAN bus protocol error occurred since the previous call (for autobaud).
    virtual bool take_bus_error() { return false; }
    // Monotonic count of dropped RX frames (hardware FIFO overrun or software ring full).
    virtual uint32_t rx_dropped() const = 0;
    // Live controller error state (error warning, error passive, or bus-off).
    virtual bool error_warning() const = 0;
    virtual uint32_t bitrate() const = 0;
};

// Combines live controller error state with a decaying recent-RX-drop window so a transient
// single-frame drop flags health briefly without permanently latching NodeStatus.health.
class CanErrorTracker {
public:
    static constexpr uint64_t default_drop_hold_us = 2000000ULL;

    explicit CanErrorTracker(uint64_t drop_hold_us = default_drop_hold_us)
        : drop_hold_us_(drop_hold_us)
    {}

    void reset(uint32_t initial_rx_dropped = 0U)
    {
        prev_rx_dropped_ = initial_rx_dropped;
        last_drop_us_ = 0U;
        have_drop_ = false;
    }

    bool poll(const CanBus& can, uint64_t now_us)
    {
        return poll(can.error_warning(), can.rx_dropped(), now_us);
    }

    bool poll(bool controller_error_warning, uint32_t rx_dropped, uint64_t now_us)
    {
        if (rx_dropped != prev_rx_dropped_) {
            prev_rx_dropped_ = rx_dropped;
            last_drop_us_ = now_us;
            have_drop_ = true;
        }
        const bool recent_drop = have_drop_ && (now_us - last_drop_us_) < drop_hold_us_;
        return controller_error_warning || recent_drop;
    }

private:
    uint64_t drop_hold_us_;
    uint32_t prev_rx_dropped_ = 0U;
    uint64_t last_drop_us_ = 0U;
    bool have_drop_ = false;
};

class GpioOut {
public:
    virtual ~GpioOut() = default;
    virtual void write(bool high) = 0;
};

// Hardware rising-edge capture for a 1PPS timing pulse (e.g. GNSS TIMEPULSE).
class PpsCapture {
public:
    virtual ~PpsCapture() = default;
    virtual bool take_pulse(uint64_t& ts_us) = 0;
    virtual uint32_t pulse_count() const = 0;
};

// Page-oriented non-volatile storage for persistent runtime configuration.
class FlashStorage {
public:
    virtual ~FlashStorage() = default;
    virtual size_t page_size() const = 0;
    virtual size_t page_count() const = 0;
    virtual bool read(size_t page, size_t offset, uint8_t* out, size_t n) const = 0;
    virtual bool erase_page(size_t page) = 0;
    virtual bool program(size_t page, size_t offset, const uint8_t* data, size_t n) = 0;
};

}  // namespace mucore::hal

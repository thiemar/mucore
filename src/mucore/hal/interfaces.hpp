// Hardware abstraction interfaces for µcore. Everything in portable core/ and
// drivers/ depends only on these interfaces, never on a specific MCU or board
// layout.
//
// Destructors are protected and not virtual. Nothing is ever deleted through an
// interface, and a virtual one would link operator delete, and with it free()
// and malloc(), into every image.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace mucore::hal {

class SpiDevice {
 public:
  // Perform a full-duplex transfer of n bytes with CS asserted around the
  // frame. Either tx or rx may be nullptr (sends 0x00 if tx == nullptr), and
  // they may be the same buffer.
  virtual bool transfer(const uint8_t* tx, uint8_t* rx, size_t n) = 0;
  // Called once when a transfer begun with start() has ended and CS is
  // deasserted: from an interrupt, or from within start() or wait().
  using Done = void (*)(void* context, bool ok);
  // Begin the same transfer and return while it runs, so that work of lower
  // priority gets the CPU meanwhile. The buffers must stay as they are until
  // `done` is called. Returns false, and never calls `done`, if the transfer
  // could not begin. A driver without DMA does not override this and has
  // finished by the time it returns.
  virtual bool start(const uint8_t* tx, uint8_t* rx, size_t n, Done done,
                     void* context) {
    done(context, transfer(tx, rx, n));
    return true;
  }
  // Return once a transfer begun with start() has ended. One that has stopped
  // moving is given up, and its `done` told so.
  virtual void wait() {}
  // Place SPI bus pins into a safe low-power / non-back-powering state when the
  // slave is off, or re-enable them once the slave is powered.
  virtual void set_bus_powered(bool powered) { (void)powered; }
  // Change the maximum SCK clock rate for subsequent transfers. A driver that
  // does not override this keeps the rate it was built with.
  virtual void set_max_hz(uint32_t hz) { (void)hz; }
  // Enforce a minimum quiet interval after CS deassertion before the next
  // transfer (e.g. sensor inter-transfer recovery time).
  virtual void set_min_gap_us(uint32_t us) { (void)us; }

 protected:
  ~SpiDevice() = default;
};

class I2cDevice {
 public:
  virtual bool write(const uint8_t* data, size_t n) = 0;
  virtual bool write_read(const uint8_t* tx, size_t ntx, uint8_t* rx,
                          size_t nrx) = 0;

 protected:
  ~I2cDevice() = default;
};

// Block storage in 512-byte sectors (SD card, etc.).
class BlockDevice {
 public:
  static constexpr size_t sector_bytes = 512;

  virtual bool present() = 0;
  virtual bool init() = 0;
  virtual bool ready() const = 0;
  virtual uint32_t sector_count() const = 0;
  virtual bool read(uint32_t sector, uint8_t* buf, uint32_t count) = 0;
  virtual bool write(uint32_t sector, const uint8_t* buf, uint32_t count) = 0;
  virtual bool sync() = 0;

 protected:
  ~BlockDevice() = default;
};

class UartPort {
 public:
  virtual size_t write(const uint8_t* data, size_t n) = 0;
  virtual size_t read(uint8_t* data, size_t max) = 0;
  virtual size_t available() const = 0;
  virtual size_t write_space() const = 0;
  // Change the bit rate once queued TX bytes have left. Returns false, with the
  // rate unchanged, when the port cannot do that.
  virtual bool set_baud(uint32_t baud) {
    (void)baud;
    return false;
  }
  // True once all previously queued TX bytes have physically left the port
  // (software TX ring empty and UART shift-register transmission complete).
  virtual bool tx_idle() const { return true; }
  virtual uint32_t rx_overruns() const { return 0; }

 protected:
  ~UartPort() = default;
};

struct CanFrame {
  uint32_t id = 0;  // 11-bit standard or 29-bit extended CAN ID
  uint8_t data[8]{};
  uint8_t len = 0;
  bool extended = true;
  bool remote = false;
  uint64_t ts_us = 0;  // monotonic reception timestamp (us)
};

enum class CanMode : uint8_t { normal, listen_only, loopback };

// Status flags returned by CanBus::status() (matches SLCAN 'F' bit layout).
namespace can_status {
inline constexpr uint8_t rx_overflow = 1U << 0;
inline constexpr uint8_t tx_full = 1U << 1;
inline constexpr uint8_t error_warning = 1U << 2;
inline constexpr uint8_t rx_overrun = 1U << 3;
inline constexpr uint8_t error_passive = 1U << 4;
inline constexpr uint8_t arbitration_lost = 1U << 5;
inline constexpr uint8_t bus_error = 1U << 6;
}  // namespace can_status

// 32-bit extended-ID acceptance filter entry (matches when (rx_id & mask) ==
// (id & mask)).
struct CanFilter {
  uint32_t id = 0;
  uint32_t mask = 0;
  uint8_t fifo = 0;

  // DroneCAN service request addressed to node_id (service=1, request=1,
  // dst=node_id).
  static constexpr CanFilter dronecan_service_request(
      uint8_t node_id, uint8_t target_fifo = 1U) {
    return CanFilter{
        0x8000U | (static_cast<uint32_t>(node_id & 0x7FU) << 8) | 0x80U,
        0x0000FF80U,
        target_fifo,
    };
  }

  // DroneCAN broadcast message with data_type_id (service=0, dtid=bits 23..8).
  static constexpr CanFilter dronecan_message(uint16_t data_type_id,
                                              uint8_t target_fifo = 0U) {
    return CanFilter{
        static_cast<uint32_t>(data_type_id) << 8,
        0x00FFFF80U,
        target_fifo,
    };
  }

  // Accept all 29-bit extended data frames.
  static constexpr CanFilter accept_all(uint8_t target_fifo = 0U) {
    return CanFilter{0U, 0U, target_fifo};
  }
};

class CanBus {
 public:
  virtual bool open(uint32_t bitrate, CanMode mode = CanMode::normal) = 0;
  virtual void close() {}
  virtual bool is_open() const { return false; }

  // Convenience alias for DroneCAN callers.
  bool init(uint32_t bitrate, bool listen_only = false) {
    return open(bitrate, listen_only ? CanMode::listen_only : CanMode::normal);
  }

  // Install hardware acceptance filters. Passing count == 0 accepts all 29-bit
  // extended data frames. Returns false when they are not in force, so that the
  // caller knows it still receives (and must discard) everything on the bus.
  virtual bool set_filters(const CanFilter* filters, size_t count) {
    (void)filters;
    return count == 0U;
  }

  // Queue a frame for transmission. When track_ts is true, hardware TX
  // completion records a monotonic timestamp retrievable via
  // take_tx_timestamp(). Not reentrant: call send() from one priority level
  // only, or mask the higher one around it.
  virtual bool send(const CanFrame& frame, bool track_ts = false) = 0;

  // Convenience helper for 29-bit extended DroneCAN data frames.
  bool transmit(uint32_t id, const uint8_t* data, uint8_t len,
                bool track_ts = false) {
    CanFrame frame{};
    frame.id = id;
    frame.len = len > 8U ? 8U : len;
    frame.extended = true;
    frame.remote = false;
    if (frame.len > 0U && data != nullptr) {
      std::memcpy(frame.data, data, frame.len);
    }
    return send(frame, track_ts);
  }

  virtual bool receive(CanFrame& out) = 0;
  // Status bitmask (can_status::*); when clear is true, sticky bits are reset.
  virtual uint8_t status(bool clear) {
    (void)clear;
    return 0;
  }
  virtual bool tx_idle() const { return true; }
  // Cancel any pending unsent frames in hardware TX mailboxes/FIFO (used on
  // emergency kill / inhibit transitions so pre-kill actuator commands cannot
  // transmit after bus congestion clears).
  virtual void abort_tx() {}
  virtual bool take_tx_timestamp(uint64_t& ts_us) {
    (void)ts_us;
    return false;
  }
  // Returns true if a CAN bus protocol error occurred since the previous call
  // (for autobaud).
  virtual bool take_bus_error() { return false; }
  // Monotonic count of dropped RX frames (hardware FIFO overrun or software
  // ring full).
  virtual uint32_t rx_dropped() const { return 0; }
  // Live controller error state (error warning, error passive, or bus-off).
  virtual bool error_warning() const { return false; }
  virtual uint32_t bitrate() const { return 0; }
  // Optional callback invoked from RX/TX interrupts to wake a scheduler group.
  virtual void set_wakeup(void (*fn)()) { (void)fn; }

 protected:
  ~CanBus() = default;
};

// Combines live controller error state with a decaying recent-RX-drop window so
// a transient single-frame drop flags health briefly without permanently
// latching NodeStatus.health.
class CanErrorTracker {
 public:
  static constexpr uint64_t default_drop_hold_us = 2000000ULL;

  explicit CanErrorTracker(uint64_t drop_hold_us = default_drop_hold_us)
      : drop_hold_us_(drop_hold_us) {}

  void reset(uint32_t initial_rx_dropped = 0U) {
    prev_rx_dropped_ = initial_rx_dropped;
    last_drop_us_ = 0U;
    have_drop_ = false;
  }

  bool poll(const CanBus& can, uint64_t now_us) {
    return poll(can.error_warning(), can.rx_dropped(), now_us);
  }

  bool poll(bool controller_error_warning, uint32_t rx_dropped,
            uint64_t now_us) {
    if (rx_dropped != prev_rx_dropped_) {
      prev_rx_dropped_ = rx_dropped;
      last_drop_us_ = now_us;
      have_drop_ = true;
    }
    const bool recent_drop =
        have_drop_ && (now_us - last_drop_us_) < drop_hold_us_;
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
  virtual void write(bool high) = 0;

 protected:
  ~GpioOut() = default;
};

class GpioIn {
 public:
  virtual bool read() const = 0;

 protected:
  ~GpioIn() = default;
};

// Hardware rising-edge capture for a 1PPS timing pulse (e.g. GNSS TIMEPULSE).
class PpsCapture {
 public:
  virtual bool take_pulse(uint64_t& ts_us) = 0;
  virtual uint32_t pulse_count() const = 0;

 protected:
  ~PpsCapture() = default;
};

// Page-oriented non-volatile storage for persistent runtime configuration.
class FlashStorage {
 public:
  virtual size_t page_size() const = 0;
  virtual size_t page_count() const = 0;
  virtual bool read(size_t page, size_t offset, uint8_t* out,
                    size_t n) const = 0;
  virtual bool erase_page(size_t page) = 0;
  virtual bool program(size_t page, size_t offset, const uint8_t* data,
                       size_t n) = 0;

 protected:
  ~FlashStorage() = default;
};

}  // namespace mucore::hal

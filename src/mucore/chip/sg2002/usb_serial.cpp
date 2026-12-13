// USB serial port on µBL's polled CDC-ACM device driver
// (third_party/mubl/src/hal/usb, built by chip.cmake), and the four things that
// driver asks of its host.
#include <cstdint>

#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/chip.hpp"
#include "mucore/hal/platform.hpp"

// µBL's driver (src/hal/hal.h, src/hal/usb/usb_cdc.h).
extern "C" {
void hal_usb_start(void);
uint8_t hal_usb_poll(void);
int hal_usb_getc(void);
bool hal_usb_write(const uint8_t* data, uint16_t n);
void hal_usb_stop(void);
uint16_t usbd_tx_space(void);
bool usbd_tx_empty(void);
extern uint8_t usb_configuration;

void hal_delay_us(uint32_t us);
void hal_unique_id(uint8_t out[16]);
bool sg2002_usb_start(void);
void sg2002_usb_stop(void);
}

extern "C" void hal_delay_us(uint32_t us) { mucore::platform::delay_us(us); }

// The USB serial number: the same bytes as µBL's (platform::unique_id), zero
// padded.
extern "C" void hal_unique_id(uint8_t out[16]) {
  for (uint32_t i = 0; i < 16U; i++) out[i] = 0U;
  (void)mucore::platform::unique_id(out, 16U);
}

// A B-device with VBUS present, whatever the ID and VBUS pins say (as µBL sets
// it).
extern "C" bool sg2002_usb_start(void) {
  namespace regs = mucore::sg2002::regs;
  mucore::mmio::set_bits(regs::top_usb_phy_ctrl, regs::usb_phy_vbus_valid |
                                                     regs::usb_phy_id_override |
                                                     regs::usb_phy_id_device);
  mucore::mmio::fence();
  return true;
}

extern "C" void sg2002_usb_stop(void) {}

namespace mucore::sg2002 {

void UsbSerial::start() {
  rx_.clear();
  configured_ = false;
  hal_usb_start();
}

void UsbSerial::stop() {
  hal_usb_stop();
  configured_ = false;
}

void UsbSerial::poll() {
  (void)hal_usb_poll();
  configured_ = usb_configuration != 0U;
  while (rx_.free() > 0U) {
    const int c = hal_usb_getc();
    if (c < 0) break;
    (void)rx_.push(static_cast<uint8_t>(c));
  }
}

size_t UsbSerial::write(const uint8_t* data, size_t n) {
  const size_t space = write_space();
  const auto k = static_cast<uint16_t>(n < space ? n : space);
  if (k == 0U || !hal_usb_write(data, k)) return 0U;
  return k;
}

size_t UsbSerial::read(uint8_t* data, size_t max) {
  return rx_.read(data, max);
}

size_t UsbSerial::write_space() const { return usbd_tx_space(); }

bool UsbSerial::sent() const { return usbd_tx_empty(); }

}  // namespace mucore::sg2002

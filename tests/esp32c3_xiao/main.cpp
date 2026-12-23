// Seeed Studio XIAO ESP32-C3 + TJA1051 hardware bring-up & verification app.
//
// Pinout (verified against Seeed Studio XIAO ESP32-C3 schematic):
//   USB-C:      GPIO18 (D-), GPIO19 (D+) -> hardware USB Serial/JTAG console
//   TWAI_TX:    D4 / GPIO6  -> TJA1051T/3 TXD
//   TWAI_RX:    D5 / GPIO7  -> TJA1051T/3 RXD (3.3 V via VIO = 3V3)
//   CAN_SILENT: D3 / GPIO5  -> TJA1051T/3 S (HIGH = silent, LOW = normal)
//   (Avoids strapping pins D0/GPIO2, D8/GPIO8, D9/GPIO9 and U0TXD D6/GPIO21;
//    GPIO12..17 are reserved internally for 4 MiB SPI flash.)
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "mubl/board.h"
#include "mucore/arch/cpu.hpp"
#include "mucore/arch/fault.hpp"
#include "mucore/arch/irq.hpp"
#include "mucore/chip/esp32c3/chip.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/core/flash_store.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"
#if defined(MUCORE_HAS_WIFI)
#include "mucore/wifi/sta.hpp"
#endif

namespace {

using namespace mucore::esp32c3;

constexpr Pin kCanTxPin{MUCORE_PIN_CAN_TX};          // XIAO D4
constexpr Pin kCanRxPin{MUCORE_PIN_CAN_RX};          // XIAO D5
constexpr Pin kCanSilentPin{MUCORE_PIN_CAN_SILENT};  // XIAO D3 (TJA1051 S)

// Flash partition offsets and sector counts live in mubl/board.h alongside the
// linker memory map.
constexpr uint32_t kConfigFlashOffset = MUCORE_CONFIG_FLASH_ORIGIN;
constexpr uint32_t kConfigFlashSectors = MUCORE_CONFIG_FLASH_SECTORS;
#if defined(MUCORE_HAS_WIFI)
constexpr uint32_t kPhyCalFlashOffset = MUCORE_PHY_CAL_FLASH_ORIGIN;
constexpr uint32_t kPhyCalFlashSectors = MUCORE_PHY_CAL_FLASH_SECTORS;
#endif

struct BringupConfig {
  uint32_t magic = 0x5849414FU;  // 'XIAO'
  uint32_t seq = 0U;
  uint32_t boot_count = 0U;
  uint32_t can_bitrate = 1000000U;
  uint32_t crc = 0U;

  static BringupConfig defaults() {
    BringupConfig c{};
    c.update_crc();
    return c;
  }
  void clamp() {
    if (can_bitrate != 1000000U && can_bitrate != 500000U &&
        can_bitrate != 250000U && can_bitrate != 125000U) {
      can_bitrate = 1000000U;
    }
  }
  void update_crc() {
    magic = 0x5849414FU;
    crc = mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                        sizeof(*this) - sizeof(crc));
  }
  bool valid() const {
    return magic == 0x5849414FU &&
           crc == mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                                sizeof(*this) - sizeof(crc));
  }
};

UsbSerialJtag g_usb;
TwaiCan g_can(kCanRxPin, kCanTxPin, kCanSilentPin, true);
SpiFlashStorage g_flash(kConfigFlashOffset, kConfigFlashSectors);
#if defined(MUCORE_HAS_WIFI)
SpiFlashStorage g_phy_cal_flash(kPhyCalFlashOffset, kPhyCalFlashSectors);
WifiMac g_wifi_mac(&g_phy_cal_flash, 72);  // 18 dBm safe default on XIAO USB
mucore::wifi::WifiSta g_wifi_sta(g_wifi_mac);
#endif
BringupConfig g_cfg;
mucore::hal::CanErrorTracker g_can_err;

uint32_t g_can_rx_count = 0;
uint32_t g_can_tx_count = 0;

void usb_puts(const char* s) {
  g_usb.write(reinterpret_cast<const uint8_t*>(s), std::strlen(s));
}

void tick_task() {
  // 1 kHz hard tick task.
}

void can_task() {
  mucore::hal::CanFrame f{};
  while (g_can.receive(f)) {
    g_can_rx_count++;
  }
}

void status_task() {
  mucore::platform::watchdog_kick();
#if defined(MUCORE_HAS_WIFI)
  g_wifi_sta.poll(mucore::platform::time_us());
#endif

  // Interactive USB Serial/JTAG commands:
  //   's' = print status, 'c' = send test CAN frame, 'l' = loopback self-test,
  //   'f' = trigger deliberate fault (ebreak) to test .rtc_noinit capture,
  //   'r' = software reset, 'w' = save config to SPI flash.
  uint8_t cmd = 0;
  while (g_usb.read(&cmd, 1U) == 1U) {
    char buf[192];
    if (cmd == 's') {
      const auto st0 = mucore::sched::scheduler().stats(0);
      const auto st1 = mucore::sched::scheduler().stats(1);
      const auto st2 = mucore::sched::scheduler().stats(2);
      const bool err = g_can_err.poll(g_can, mucore::platform::time_us());
      std::snprintf(
          buf, sizeof(buf),
          "uptime=%lu ms cpu=%lu MHz cause=%s boots=%lu can_rx=%lu can_tx=%lu "
          "can_err=%u g0=%lu(%luus) g1=%lu(%luus) g2=%lu(%luus)\r\n",
          static_cast<unsigned long>(mucore::platform::time_us() / 1000ULL),
          static_cast<unsigned long>(clock::cpu_hz() / 1000000U),
          mucore::platform::reset_cause(),
          static_cast<unsigned long>(g_cfg.boot_count),
          static_cast<unsigned long>(g_can_rx_count),
          static_cast<unsigned long>(g_can_tx_count), err ? 1U : 0U,
          static_cast<unsigned long>(st0.runs),
          static_cast<unsigned long>(st0.max_us),
          static_cast<unsigned long>(st1.runs),
          static_cast<unsigned long>(st1.max_us),
          static_cast<unsigned long>(st2.runs),
          static_cast<unsigned long>(st2.max_us));
      usb_puts(buf);
    } else if (cmd == 'c') {
      const uint8_t payload[8] = {'X', 'I', 'A', 'O', 'C', 'A', 'N', '!'};
      if (g_can.transmit(0x1234567U, payload, 8U, true)) {
        g_can_tx_count++;
        usb_puts("CAN TX queued\r\n");
      } else {
        usb_puts("CAN TX full/error\r\n");
      }
    } else if (cmd == 'l') {
      const bool ok =
          g_can.open(g_cfg.can_bitrate, mucore::hal::CanMode::loopback);
      usb_puts(ok ? "TWAI loopback mode active\r\n" : "TWAI open failed\r\n");
    } else if (cmd == 'w') {
      g_cfg.boot_count++;
      const bool ok = mucore::flash_store::save(g_flash, g_cfg);
      usb_puts(ok ? "Flash config saved\r\n" : "Flash save FAILED\r\n");
    } else if (cmd == 'f') {
      usb_puts("Triggering deliberate ebreak fault...\r\n");
      mucore::platform::delay_ms(20);
      __builtin_trap();
    } else if (cmd == 'r') {
      usb_puts("Resetting...\r\n");
      mucore::platform::delay_ms(20);
      mucore::platform::reset();
#if defined(MUCORE_HAS_WIFI)
    } else if (cmd == 'n') {
      const bool ok = g_wifi_sta.start_scan(mucore::platform::time_us());
      usb_puts(ok ? "Wi-Fi scan started (ch 1..13)\r\n"
                  : "Wi-Fi scan failed\r\n");
    } else if (cmd == 'p') {
      const size_t n = g_wifi_sta.scan_count();
      const auto* res = g_wifi_sta.scan_results();
      std::snprintf(buf, sizeof(buf),
                    "wifi state=%u ch=%u phy=%s rx_drop=%lu tx_ok=%lu "
                    "tx_fail=%lu scan=%lu\r\n",
                    static_cast<unsigned>(g_wifi_sta.state()),
                    static_cast<unsigned>(g_wifi_sta.channel()), phy::version(),
                    static_cast<unsigned long>(g_wifi_mac.rx_dropped()),
                    static_cast<unsigned long>(g_wifi_mac.tx_done_count()),
                    static_cast<unsigned long>(g_wifi_mac.tx_fail_count()),
                    static_cast<unsigned long>(n));
      usb_puts(buf);
      for (size_t i = 0; i < n; i++) {
        std::snprintf(buf, sizeof(buf),
                      "  [%lu] ch=%u rssi=%d wpa2=%u ht=%u ssid=%s\r\n",
                      static_cast<unsigned long>(i),
                      static_cast<unsigned>(res[i].channel),
                      static_cast<int>(res[i].rssi_dbm),
                      res[i].has_wpa2_ccmp_psk ? 1U : 0U,
                      res[i].has_ht ? 1U : 0U, res[i].ssid);
        usb_puts(buf);
      }
#endif
    }
  }
}

void wake_can_group() { mucore::sched::scheduler().wake(1U); }

}  // namespace

int main() {
  clock::init(ClockConfig{40U, 160U});
  timebase::init();
  g_usb.init();

  uint8_t uid[6]{};
  const size_t uid_n = mucore::platform::unique_id(uid, sizeof(uid));

  const bool loaded = mucore::flash_store::load(g_flash, g_cfg);
  if (!loaded) {
    g_cfg = BringupConfig::defaults();
  }

  // Test documented AES-128 block accelerator in both directions against
  // FIPS-197 Appendix B test vector (key 2b7e..., pt 3243..., ct
  // 3925841d02dc09fbdc118597196a0b32).
  static constexpr uint8_t kFipsKey[16] = {
      0x2BU, 0x7EU, 0x15U, 0x16U, 0x28U, 0xAEU, 0xD2U, 0xA6U,
      0xABU, 0xF7U, 0x15U, 0x88U, 0x09U, 0xCFU, 0x4FU, 0x3CU};
  static constexpr uint8_t kFipsPt[16] = {
      0x32U, 0x43U, 0xF6U, 0xA8U, 0x88U, 0x5AU, 0x30U, 0x8DU,
      0x31U, 0x31U, 0x98U, 0xA2U, 0xE0U, 0x37U, 0x07U, 0x34U};
  static constexpr uint8_t kFipsCt[16] = {
      0x39U, 0x25U, 0x84U, 0x1DU, 0x02U, 0xDCU, 0x09U, 0xFBU,
      0xDCU, 0x11U, 0x85U, 0x97U, 0x19U, 0x6AU, 0x0BU, 0x32U};
  uint8_t aes_out[16]{};
  aes::encrypt_block_128(kFipsKey, kFipsPt, aes_out);
  const bool aes_enc_ok = (std::memcmp(aes_out, kFipsCt, 16U) == 0);
  aes::decrypt_block_128(kFipsKey, kFipsCt, aes_out);
  const bool aes_dec_ok = (std::memcmp(aes_out, kFipsPt, 16U) == 0);

  g_can.set_wakeup(wake_can_group);
  (void)g_can.open(g_cfg.can_bitrate, mucore::hal::CanMode::normal);
  g_can_err.reset();

#if defined(MUCORE_HAS_WIFI)
  const bool wifi_ok = g_wifi_sta.init(uid);
  (void)wifi_ok;
#endif

  auto& s = mucore::sched::scheduler();
  s.reset();
  s.add({"tick", 1, mucore::irq::prio_tick, mucore::sched::Deadline::hard,
         tick_task});
  s.add({"can", 5, mucore::irq::prio_group_base, mucore::sched::Deadline::soft,
         can_task});
  s.add({"status", 100, mucore::irq::prio_group_base + 1,
         mucore::sched::Deadline::soft, status_task});
  s.start();

  timebase::start_tick(mucore::irq::prio_tick);
  mucore::platform::watchdog_start(4000U);

  char banner[192];
  std::snprintf(banner, sizeof(banner),
                "\r\n[mucore] XIAO ESP32-C3 boot cause=%s "
                "uid=%02x:%02x:%02x:%02x:%02x:%02x "
                "aes=%s/%s cfg=%s\r\n",
                mucore::platform::reset_cause(), uid_n > 0 ? uid[0] : 0,
                uid_n > 1 ? uid[1] : 0, uid_n > 2 ? uid[2] : 0,
                uid_n > 3 ? uid[3] : 0, uid_n > 4 ? uid[4] : 0,
                uid_n > 5 ? uid[5] : 0, aes_enc_ok ? "OK" : "FAIL",
                aes_dec_ok ? "OK" : "FAIL", loaded ? "flash" : "defaults");
  usb_puts(banner);

  if (const auto* f = mucore::fault::last()) {
    std::snprintf(
        banner, sizeof(banner),
        "[mucore] PREVIOUS FAULT count=%lu mcause=0x%08lx mepc=0x%08lx "
        "mtval=0x%08lx sp=0x%08lx\r\n",
        static_cast<unsigned long>(f->count),
        static_cast<unsigned long>(f->mcause),
        static_cast<unsigned long>(f->pc), static_cast<unsigned long>(f->mtval),
        static_cast<unsigned long>(f->sp));
    usb_puts(banner);
  }

  for (;;) {
    mucore::arch::wait_for_interrupt();
  }
}

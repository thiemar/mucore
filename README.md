# µcore (`thiemar/mucore`)

Shared Cortex-M (STM32 and GD32) and RISC-V (ESP32-C3) embedded firmware platform, HAL, build system, verification tooling, and project scaffolding for Thiemar and SFWA bare-metal boards.

## What µcore Provides

- **Portable runtime (`mucore::core`)**:
  - `mucore/core/scheduler.hpp`: NVIC rate-group scheduler (up to 6 priority-ordered rate groups, phase stagger, overrun/latency stats, wake-from-ISR)
  - `mucore/core/spsc_ring.hpp`: lock-free `SpscRing<T, N>` and `ByteRing<N>`
  - `mucore/core/crc.hpp`: IEEE 802.3 / zlib CRC-32
  - `mucore/core/flash_store.hpp`: power-fail-safe CRC-32 ping-pong flash record persistence
  - `mucore/core/can_timing.hpp`: exact CAN nominal bit-timing solver (bxCAN and FDCAN)
- **Hardware abstraction (`mucore::hal`, `mucore::platform`)**:
  - Canonical interfaces (`CanBus`, `CanFrame`, `CanMode`, `can_status`, `CanFilter`, `CanErrorTracker`, `SpiDevice`, `I2cDevice`, `BlockDevice`, `UartPort`, `GpioOut`, `GpioIn`, `PpsCapture`, `FlashStorage`, `WifiMac`)
  - Deterministic host stand-in (`mucore::host`) with `MemoryFlash` and simulated clock/scheduler for ASan+UBSan unit tests
- **Cortex-M & RISC-V architecture runtime (`mucore::arch`)**:
  - Architecture facade (`mucore/arch/{cpu,irq,fault}.hpp`) dispatching cleanly between Cortex-M23/M4F/M7 (`mucore/arch/cortex_m/*`) and ESP32-C3 RISC-V RV32IMC (`mucore/arch/riscv32/*`)
  - Cortex-M4F and Cortex-M7 startup (incl. M7 MPU non-cacheable DMA region, ITCM/AXI init, I/D-Cache enable), RAM vector table (`mucore::irq`, `with_ceiling`), `.noinit` fault capture (`mucore::fault`), `_sbrk` heap guard
  - ESP32-C3 RV32IMC startup (Direct Boot `0xaedb041d` × 2 header, boot WDT disarm, `.iram.text`/`.data`/`.bss` init, `__getreent()` static reent, `_sbrk` heap guard), vectored `mtvec` preemptive nested IRQ trampoline + priority-ceiling `with_ceiling()` via `CPU_INT_THRESH`, `.rtc_noinit` fault capture + reset, IRAM `__atomic_*` builtins, and 5-group `FROM_CPU_INTR0..3` + `SYSTIMER_TARGET2` scheduler backend
- **STM32 chip drivers (`mucore::stm32f3`, `mucore::stm32f4`, `mucore::stm32g4`, `mucore::stm32h7`)**:
  - Shared bxCAN core (`mucore/chip/stm32_common/bxcan_core.hpp`) used by both `stm32f3` and `stm32f4` (hardware acceptance filters, standard+extended+remote frames, normal/listen-only/loopback modes, optional transceiver silent pin, TX timestamps, `ABOM`, `TXFP`, status flags)
  - Full bare-metal drivers for STM32F3 (`CAN`, `SPI`, `USART`, `TIM2`+1PPS, `TIM6`, `IWDG`, flash), STM32F4 (`CAN1`, `SPI`, `TIM7`, `IWDG`, flash), STM32G4 (`SPI`, `USART`/`LPUART`, `USB FS` TinyUSB, `EXTI`, `TIM7`, `IWDG`, flash), and STM32H7 (`FDCAN` with bus-off recovery, `SPI`, `I2C`, `SDMMC` IDMA, `USB OTG` TinyUSB, debug `USART`, `TIM7`)
- **GD32E230 chip drivers (`mucore::gd32e230`)** run on the internal 8 MHz oscillator. TIMER2 supplies a 1 µs monotonic clock and TIMER5 drives the 1 kHz scheduler. The port includes the free watchdog, reset-cause and device-ID accessors, GPIO, buffered interrupt-driven USART and a blocking SPI master. Check the package pinout and peripheral availability for the fitted part. [GD32E230 datasheet](https://www.gd32mcu.com/data/documents/datasheet/GD32E230xx%20Datasheet_Rev3.1.pdf)
- **ESP32-C3 bare-metal drivers & zero-heap Wi-Fi (`mucore::esp32c3`, `mucore::wifi`)**:
  - Core drivers: 40 MHz XTAL + 480 MHz BBPLL -> 160 MHz CPU / 80 MHz APB clock, GPIO/IO_MUX with flash-pin guards (`GPIO12..17`), 16 MHz `SYSTIMER` timebase + 1 kHz tick, `TIMG0` MWDT, eFuse MAC `unique_id`, `UsbSerialJtag` (`hal::UartPort`), `TwaiCan` (`hal::CanBus` + optional TJA1051 silent pin + 13-bit BRP), IRAM-safe `SpiFlashStorage` (`hal::FlashStorage`), and HW AES-128 block accelerator
  - Zero-RTOS, zero-heap Wi-Fi stack (`HAS_WIFI`): bare-metal `libphy.a` glue (`third_party/esp-phy-lib`), static-memory open Wi-Fi MAC DMA driver (`mucore::esp32c3::WifiMac`), and portable zero-heap 802.11g/n WPA2-PSK STA (`mucore::wifi::WifiSta`) with IEEE 802.11i PBKDF2-SHA1, PRF-384, RFC 3394 AES-KW, HW-accelerated AES-128-CCMP, GTK rotation, Vendor Action (ESP-NOW), and L2 Ethernet II framing
  - Bring-up target for **Seeed Studio XIAO ESP32-C3 + TJA1051** in `tests/esp32c3_xiao/` (`TWAI_TX=D4/GPIO6`, `TWAI_RX=D5/GPIO7`, `CAN_SILENT=D3/GPIO5`)
- **Bootloader & image packaging (`mucore::mubl`, `tools/esp_image.py`)**:
  - STM32 and GD32E230 µBL: wraps `third_party/mubl/app/mubl_app.h`, builds µBL, derives `memory.ld` from `boards/<board>/mubl/board.h`, stamps `.bin`, generates `.apj`, optional DroneCAN-named `.bin`, and combined factory image
  - ESP32-C3 Direct Boot (`BOOTLOADER=esp`): flat `.bin` for flash offset `0x0` on Rev 3+ silicon, plus `tools/esp_image.py` for Direct Boot verification and `0xE9` image packing/verification
- **Post-build verification & project init tooling (`tools/`)**:
  - `tools/mucore.py init | sync-agents | doctor` (supports `stm32f3/f4/g4/h7`, `gd32e230` and `esp32c3`)
  - `tools/check_float_only.py`, `tools/check_fault_vectors.py`, `tools/check_firmware.py`, `tools/combine_images.py`, `tools/esp_image.py`
  - Canonical agent rules & skills in `agents/` synced to `.agents/` (Antigravity) and `.claude/` (Claude Code)

## Quick Start

### 1. Verify environment & run µcore host tests

```bash
python3 tools/mucore.py doctor
cmake -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

### 2. Initialize a new firmware repository

```bash
python3 tools/mucore.py init ../my-sensor \
    --name my-sensor \
    --board sns001-r1 \
    --chip stm32f3 \
    --mcu STM32F302x8 \
    --board-name com.thiemar.my-sensor-v1 \
    --board-id 3099 \
    --submodule
```

Then inside the new repo:

```bash
# Host unit tests (ASan + UBSan)
cmake -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure

# Target firmware + µBL bootloader + stamped .bin/.apj/combined image
cmake -B build/sns001-r1 \
    -DCMAKE_TOOLCHAIN_FILE=third_party/mucore/cmake/arm-none-eabi.cmake \
    -DMY_SENSOR_BOARD=sns001-r1
cmake --build build/sns001-r1
```

### 3. Build a GD32E230 application

```bash
python3 tools/mucore.py init ../e230-node --name e230-node --board e230 \
    --chip gd32e230 --mcu GD32E230F8P6 --submodule
cd ../e230-node
cmake --preset e230
cmake --build --preset e230
```

The preset emits a standalone ELF, BIN and Intel HEX linked at `0x08000000` with `BOOTLOADER none`. The scaffold defaults to GD32E230F4 (16 KiB flash, 4 KiB SRAM). Selecting an x6 or x8 part generates the corresponding memory sizes in `boards/e230/mubl/board.h`. The scaffold leaves application pins unconfigured.

The `mtf-02p` board profile builds a UART-updatable application for the MicoAir MTF-02P.

```bash
python3 tools/mucore.py init ../mtf-node --name mtf-node --chip gd32e230 --board mtf-02p --submodule
cd ../mtf-node
git submodule update --init --recursive
cmake --preset mtf-02p
cmake --build --preset mtf-02p
```

This copies the pinned µBL board definition into `boards/mtf-02p/mubl/`. µBL occupies the first 8 KiB of flash. The application starts at `0x08002000`, has 56 KiB for code, and leaves the first 256 bytes of SRAM for the handoff. The x8 layout reflects measured 8 KiB SRAM and inferred 64 KiB flash on the tested board. The build produces a stamped application BIN and APJ for UART updates and a combined BIN for initial installation. The separate `mtf-02p-swd` preset builds a standalone image at `0x08000000`.

The Cortex-M23 uses a soft-float ABI and four hardware interrupt priorities. Priority ceilings mask configurable interrupts for the duration of the critical section. Lower-rate scheduler groups share the lowest hardware priority by default. Groups 1 through 5 reserve the LVD, RTC, FMC, RCU and ADC/CMP interrupt lines respectively when attached. See the [GD32E23x user manual](https://www.gd32mcu.com/data/documents/userManual/GD32E23x_User_Manual_Rev2.6.pdf).

### 4. Build the Seeed Studio XIAO ESP32-C3 bring-up target

```bash
# Non-Wi-Fi (~21 KB Direct Boot image) or with bare-metal libphy.a + WPA2-PSK STA (~92 KB):
cmake -S tests/esp32c3_xiao -B build/xiao \
    -DCMAKE_TOOLCHAIN_FILE=cmake/riscv32-esp-elf.cmake \
    -DXIAO_ENABLE_WIFI=ON
cmake --build build/xiao -j4

# Flash flat Direct Boot image at offset 0x0 on ESP32-C3 Rev 3+:
esptool.py --chip esp32c3 --port /dev/cu.usbmodem* write_flash 0x0 build/xiao/xiao_bringup.bin
```

### 5. Sync agent rules & skills into a consumer repo

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## License

MIT License — see [LICENSE](LICENSE).

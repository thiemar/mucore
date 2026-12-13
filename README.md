# µcore (`thiemar/mucore`)

Shared Cortex-M (STM32 and GD32) and RISC-V (ESP32-C3, Sophgo SG2002) embedded firmware platform, HAL, build system, verification tooling, and project scaffolding for Thiemar and SFWA bare-metal boards.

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
  - Architecture facade (`mucore/arch/{cpu,irq,fault}.hpp`) dispatching cleanly between Cortex-M23/M4F/M7 (`mucore/arch/cortex_m/*`), ESP32-C3 RISC-V RV32IMC (`mucore/arch/riscv32/*`) and the SG2002's T-Head C906 RV64 (`mucore/arch/riscv64/*`)
  - Cortex-M4F and Cortex-M7 startup (incl. M7 MPU non-cacheable DMA region, ITCM/AXI init, I/D-Cache enable), RAM vector table (`mucore::irq`, `with_ceiling`), `.noinit` fault capture (`mucore::fault`), `_sbrk` heap guard
  - ESP32-C3 RV32IMC startup (Direct Boot `0xaedb041d` × 2 header, boot WDT disarm, `.iram.text`/`.data`/`.bss` init, `__getreent()` static reent, `_sbrk` heap guard), vectored `mtvec` preemptive nested IRQ trampoline + priority-ceiling `with_ceiling()` via `CPU_INT_THRESH`, `.rtc_noinit` fault capture + reset, IRAM `__atomic_*` builtins, and 5-group `FROM_CPU_INTR0..3` + `SYSTIMER_TARGET2` scheduler backend
  - C906 RV64 runtime (`-march=rv64imfc`: single-precision FPU, built without the A extension): start-up after µBL (image header: initial SP, entry, descriptor at offset 8), vectored `mtvec` trampoline saving the caller-saved integer and FP registers, PLIC priorities and `with_ceiling()` via the PLIC threshold (the SG2002's PLIC has 3-bit priorities: µcore priorities map onto levels 7..1, devices at the top), CLINT-timer tick (rate group 0) with groups 1..5 on the CLINT software interrupt (no PLIC source is pended from software: that PLIC takes requests on rising edges and a write to a pending word replaces it, so it would lose hardware requests — measured), `.noinit` fault capture + reset, interrupt-masking `__atomic_*` builtins, and a freestanding C library subset (mem*/str*, integer `snprintf`), as the toolchains at hand carry no RV64 libraries
- **STM32 chip drivers (`mucore::stm32f3`, `mucore::stm32f4`, `mucore::stm32g4`, `mucore::stm32h7`)**:
  - Shared bxCAN core (`mucore/chip/stm32_common/bxcan_core.hpp`) used by both `stm32f3` and `stm32f4` (hardware acceptance filters, standard+extended+remote frames, normal/listen-only/loopback modes, optional transceiver silent pin, TX timestamps, `ABOM`, `TXFP`, status flags)
  - Full bare-metal drivers for STM32F3 (`CAN`, `SPI`, `USART`, `TIM2`+1PPS, `TIM6`, `IWDG`, flash), STM32F4 (`CAN1`, `SPI`, `TIM7`, `IWDG`, flash), STM32G4 (`SPI`, `USART`/`LPUART`, `USB FS` TinyUSB, `EXTI`, `TIM7`, `IWDG`, flash), and STM32H7 (`FDCAN` with bus-off recovery, `SPI`, `I2C`, `SDMMC` IDMA, `USB OTG` TinyUSB, debug `USART`, `TIM7`)
- **GD32E230 chip drivers (`mucore::gd32e230`)** run on the internal 8 MHz oscillator. TIMER2 supplies a 1 µs monotonic clock and TIMER5 drives the 1 kHz scheduler. The port includes the free watchdog, reset-cause and device-ID accessors, GPIO, buffered interrupt-driven USART and a blocking SPI master. Check the package pinout and peripheral availability for the fitted part. [GD32E230 datasheet](https://www.gd32mcu.com/data/documents/datasheet/GD32E230xx%20Datasheet_Rev3.1.pdf)
- **ESP32-C3 bare-metal drivers & zero-heap Wi-Fi (`mucore::esp32c3`, `mucore::wifi`)**:
  - Core drivers: 40 MHz XTAL + 480 MHz BBPLL -> 160 MHz CPU / 80 MHz APB clock, GPIO/IO_MUX with flash-pin guards (`GPIO12..17`), 16 MHz `SYSTIMER` timebase + 1 kHz tick, `TIMG0` MWDT, eFuse MAC `unique_id`, `UsbSerialJtag` (`hal::UartPort`), `TwaiCan` (`hal::CanBus` + optional TJA1051 silent pin + 13-bit BRP), IRAM-safe `SpiFlashStorage` (`hal::FlashStorage`), and HW AES-128 block accelerator
  - Zero-RTOS, zero-heap Wi-Fi stack (`HAS_WIFI`): bare-metal `libphy.a` glue (`third_party/esp-phy-lib`), static-memory open Wi-Fi MAC DMA driver (`mucore::esp32c3::WifiMac`), and portable zero-heap 802.11g/n WPA2-PSK STA (`mucore::wifi::WifiSta`) with IEEE 802.11i PBKDF2-SHA1, PRF-384, RFC 3394 AES-KW, HW-accelerated AES-128-CCMP, GTK rotation, Vendor Action (ESP-NOW), and L2 Ethernet II framing
  - Bring-up target for **Seeed Studio XIAO ESP32-C3 + TJA1051** in `tests/esp32c3_xiao/` (`TWAI_TX=D4/GPIO6`, `TWAI_RX=D5/GPIO7`, `CAN_SILENT=D3/GPIO5`)
- **Sophgo SG2002 drivers (`mucore::sg2002`)**, on the small C906, from SRAM, after µBL (which trains the DDR):
  - `time` CSR timebase (25 MHz) + 1 kHz CLINT tick, watchdog 0 (resets the chip into the boot ROM), eFuse serial `unique_id`, start cause (power-on, software, restart or fault), GPIO + pad mux (`pin_from_mubl()` decodes µBL's pins), and `UsbSerial` (`hal::UartPort`) on µBL's own polled CDC-ACM driver, built into the application with its own product string
  - The big C906 runs jobs through µBL's park block (`third_party/mubl/app/mubl_sg2002.h`)
  - The DDR µBL trained, for data: `mucore::mubl::sg2002_ddr()` (`mucore/mubl/sg2002.hpp`) gives its status (ready, still training, or why not), base and size (256 MiB at 0x80000000 on the LicheeRV Nano), uncached as µBL leaves it
  - Bring-up target for the **Sipeed LicheeRV Nano** in `tests/licheervnano/` (see [below](#5-build-and-run-the-sipeed-licheerv-nano-sg2002-bring-up-target))
- **Bootloader & image packaging (`mucore::mubl`, `tools/esp_image.py`)**:
  - STM32 and GD32E230 µBL: wraps `third_party/mubl/app/mubl_app.h`, builds µBL, derives `memory.ld` from `boards/<board>/mubl/board.h`, stamps `.bin`, generates `.apj`, optional DroneCAN-named `.bin`, and combined factory image
  - SG2002 µBL (`CHIP sg2002`): the same, from SRAM; the combined image is `<target>-fip.bin` (µBL as BL2 plus the application, for the SD card or the boot ROM's USB download mode) and µBL's own is `mubl-fip.bin`.  Until `third_party/mubl` carries the SG2002 port, configure with `-DMUCORE_MUBL_DIR=<absolute path to a µBL checkout with it>`
  - ESP32-C3 Direct Boot (`BOOTLOADER=esp`): flat `.bin` for flash offset `0x0` on Rev 3+ silicon, plus `tools/esp_image.py` for Direct Boot verification and `0xE9` image packing/verification
- **Post-build verification & project init tooling (`tools/`)**:
  - `tools/mucore.py init | sync-agents | doctor` (supports `stm32f3/f4/g4/h7`, `gd32e230` and `esp32c3`; not yet `sg2002`)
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

To build a UART-updatable GD32E230 application, add the µBL configuration to the firmware project's `boards/<board>/mubl/` directory. Set `FAMILY := gd32e230` in `board.mk`. In `board.h`, define the board identity, flash reservation and application size, RAM base and size, and the USART0 pins.

Select `<PROJECT>_BOOTLOADER=mubl` in a project preset or pass `BOOTLOADER mubl` to `mucore_add_firmware()`. The build derives the application origin and reserved handoff RAM from that board header and produces the bootloader, stamped application BIN and UART-update APJ. `COMBINED_IMAGE` also produces a combined image padded to the bootloader reservation. Use `BOOTLOADER none` for a standalone build.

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

### 5. Build and run the Sipeed LicheeRV Nano (SG2002) bring-up target

```bash
# A µBL checkout with the SG2002 port, as an absolute path (until third_party/mubl has it).
MUBL=/path/to/mubl
cmake -S tests/licheervnano -B build/licheervnano \
    -DCMAKE_TOOLCHAIN_FILE="$PWD/cmake/riscv64-elf.cmake" \
    -DMUCORE_MUBL_DIR="$MUBL"
cmake --build build/licheervnano -j4
```

`cmake/riscv64-elf.cmake` takes the first of `riscv64-unknown-elf-`, `riscv-none-elf-` and
`riscv32-esp-elf-` on the PATH or in a nearby `toolchains/` folder (Espressif's GCC also targets
RV64; nothing links its RV32 libraries).  With no SD card in, the boot ROM waits for USB as
3346:1000; load µBL into SRAM, then upload the application through it:

```bash
python3 "$MUBL/tools/sg2002_usb_boot.py" build/licheervnano/mubl-fip.bin
# ArduPilot's Tools/scripts/uploader.py, on the port µBL enumerates as (here usbmodem101).
python3 uploader.py --port /dev/cu.usbmodem101 build/licheervnano/licheervnano_bringup.apj
```

The application enumerates as "LicheeRV Nano mucore" and answers keys on that port: `i` report (with the DDR),
`j` a job on the big core, `p`/`q`/`u` PLIC tests, `f` fault, `r` reset, `b` back to µBL, `w`
watchdog and `h` hang (a chip reset into the ROM).  With a USB host attached µBL stays after every
reset until the host sends BOOT, as `uploader.py` does after an upload.  Run on a LicheeRV Nano on
2026-12-12 (`main.cpp` describes each check):

- the 1 kHz tick matches the time CSR; groups at 500, 100, 10 and 1 Hz run with no overruns, the
  1 Hz group's 3 ms preempted by the 500 Hz one; the FP registers survive interrupts (500,000+
  checks, no mismatch);
- a UART0 interrupt raised from the 500 Hz group preempts it within 2.2 µs every time (4,447 of
  4,447);
- the big C906 runs a job and returns what the small core computes; a fault is recorded and the
  start after it says so; watchdog 0 resets the chip into the boot ROM, and `licheervnano_bringup-fip.bin`
  then boots µBL and the application over USB.

On 2026-12-13, with µBL training the DDR (`mubl/board.mk`: DDR3-1866), the report read it ready:
256 MiB at 0x80000000, 1866 MT/s, trained in 6.3 ms; the big C906 then took jobs as before.  µBL's
own tests of the DDR are in its `docs/sg2002-ddr.md`.

What the SG2002 port does not do yet: run from the DDR (the application runs from SRAM, 160 KiB
with 60 KiB of RAM, and can use the DDR for data), the small core's data cache (µBL leaves it off; memory shared with the big core needs no maintenance, at the
cost of speed), drivers beyond GPIO and USB, and telling a watchdog or reset-pin reset from a µBL
restart (both are "restart", which counts as abnormal).

### 6. Sync agent rules & skills into a consumer repo

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## License

MIT License — see [LICENSE](LICENSE).

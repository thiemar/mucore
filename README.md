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
  - Architecture facade (`mucore/arch/{cpu,irq,fault}.hpp`) dispatching cleanly between Cortex-M23/M4F/M7 (`mucore/arch/cortex_m/*`), ESP32-C3 RISC-V RV32IMC (`mucore/arch/riscv32/*`), and SG2002 T-Head C906 RV64 (`mucore/arch/riscv64/*`)
  - Cortex-M4F and Cortex-M7 startup (incl. M7 MPU non-cacheable DMA region, ITCM/AXI init, I/D-Cache enable), RAM vector table (`mucore::irq`, `with_ceiling`), `.noinit` fault capture (`mucore::fault`), `_sbrk` heap guard
  - Code in ITCM on the STM32H7: `.itcm_text` as a section attribute, or `ITCM_TEXT` of `mucore_add_firmware` for library code and for inline functions under LTO, which drops the attribute. The scheduler runs from there too and takes about 1 KB; `NO_ITCM_SCHED` leaves it in flash
  - The microsecond clock of the STM32H7 on `TIM5`, or with `US_CLOCK_16BIT` of `mucore_add_firmware` on `TIM12` and `TIM13`, for a board whose pins need both 32-bit timers
  - ESP32-C3 RV32IMC startup (Direct Boot `0xaedb041d` × 2 header, boot WDT disarm, `.iram.text`/`.data`/`.bss` init, `__getreent()` static reent, `_sbrk` heap guard), vectored `mtvec` preemptive nested IRQ trampoline + priority-ceiling `with_ceiling()` via `CPU_INT_THRESH`, `.rtc_noinit` fault capture + reset, IRAM `__atomic_*` builtins, and 5-group `FROM_CPU_INTR0..3` + `SYSTIMER_TARGET2` scheduler backend
  - T-Head C906 RV64 runtime (`-march=rv64imfc_zicsr_zifencei -mabi=lp64f`, single-precision FPU, no `A` extension): µBL two-word image header (initial SP, entry, descriptor at offset 8), vectored `mtvec` trampoline saving caller-saved integer and FP registers, PLIC priority mapping and `with_ceiling()` via PLIC threshold (3-bit hardware priorities mapped to levels 7..1 with devices at level 7), CLINT timer tick (rate group 0) with rate groups 1..5 dispatched via CLINT software interrupt (avoiding software writes to PLIC pending registers, which replace the full word and can drop hardware requests), `.noinit` fault capture + reset, interrupt-masking `__atomic_*` builtins, and a minimal freestanding C library subset (`mem*`, `str*`, integer `snprintf`) for toolchains without RV64 target libraries
- **STM32 chip drivers (`mucore::stm32f3`, `mucore::stm32f4`, `mucore::stm32g4`, `mucore::stm32h7`)**:
  - Shared bxCAN core (`mucore/chip/stm32_common/bxcan_core.hpp`) used by both `stm32f3` and `stm32f4` (hardware acceptance filters, standard+extended+remote frames, normal/listen-only/loopback modes, optional transceiver silent pin, TX timestamps, `ABOM`, `TXFP`, status flags)
  - Full bare-metal drivers for STM32F3 (`CAN`, `SPI`, `USART`, `TIM2`+1PPS, `TIM6`, `IWDG`, flash), STM32F4 (`CAN1`, `SPI`, `TIM5`+`TIM7`, `IWDG`, flash), STM32G4 (`SPI` and `USART`/`LPUART`, each also by DMA, `USB FS` TinyUSB, `EXTI`, `TIM2`+`TIM7`, `IWDG`, flash), and STM32H7 (`FDCAN` with bus-off recovery, `SPI`, `I2C`, `SDMMC` IDMA, `USB OTG` TinyUSB, debug `USART`, `TIM5`+`TIM7`)
  - DMA on the STM32G4 is a choice of class in the board file: `DmaSpiBus` with `DmaSpiDevice`, and `DmaUart`, take their channels in the constructor. `SpiDevice::start()` begins a transfer and calls back when it ends, so that lower priorities run meanwhile; drivers without DMA finish it before returning
- **GD32E230 chip drivers (`mucore::gd32e230`)** run on the internal 8 MHz oscillator. TIMER2 supplies a 1 µs monotonic clock and TIMER5 drives the 1 kHz scheduler. The port includes the free watchdog, reset-cause and device-ID accessors, GPIO, buffered interrupt-driven USART and a blocking SPI master. Check the package pinout and peripheral availability for the fitted part. [GD32E230 datasheet](https://www.gd32mcu.com/data/documents/datasheet/GD32E230xx%20Datasheet_Rev3.1.pdf)
- **ESP32-C3 bare-metal drivers & zero-heap Wi-Fi (`mucore::esp32c3`, `mucore::wifi`)**:
  - Core drivers: 40 MHz XTAL + 480 MHz BBPLL -> 160 MHz CPU / 80 MHz APB clock, GPIO/IO_MUX with flash-pin guards (`GPIO12..17`), 16 MHz `SYSTIMER` timebase + 1 kHz tick, `TIMG0` MWDT, eFuse MAC `unique_id`, `UsbSerialJtag` (`hal::UartPort`), `TwaiCan` (`hal::CanBus` + optional TJA1051 silent pin + 13-bit BRP), IRAM-safe `SpiFlashStorage` (`hal::FlashStorage`), and HW AES-128 block accelerator
  - Zero-RTOS, zero-heap Wi-Fi stack (`HAS_WIFI`): bare-metal `libphy.a` glue (`third_party/esp-phy-lib`), static-memory open Wi-Fi MAC DMA driver (`mucore::esp32c3::WifiMac`), and portable zero-heap 802.11g/n WPA2-PSK STA (`mucore::wifi::WifiSta`) with IEEE 802.11i PBKDF2-SHA1, PRF-384, RFC 3394 AES-KW, HW-accelerated AES-128-CCMP, GTK rotation, Vendor Action (ESP-NOW), and L2 Ethernet II framing
  - Bring-up target for **Seeed Studio XIAO ESP32-C3 + TJA1051** in `tests/esp32c3_xiao/` (`TWAI_TX=D4/GPIO6`, `TWAI_RX=D5/GPIO7`, `CAN_SILENT=D3/GPIO5`)
- **Sophgo SG2002 drivers (`mucore::sg2002`)** executing on the small C906 (594 MHz) from DDR after µBL:
  - L1 D-cache support on both C906 cores (`mucore/arch/riscv64/cache.hpp`): enabled on the small C906 at startup (`mhcr = 0x7f`, `mhint = 0x610c`) and on the big C906 during cached park-block jobs and the DDR job loop, with explicit per-line (`th.dcache.cpa`/`ipa`/`cipa` + `th.sync.s`) coherency across non-coherent cores, SRAM handoffs, and TPU DMA, plus atomic flush+disable before reset
  - 25 MHz `time` CSR timebase + 1 kHz CLINT scheduler tick, watchdog 0 (full chip reset into the boot ROM), eFuse serial `unique_id`, reset-cause tracking, GPIO and pad mux (`pin_from_mubl()`), and polled `UsbSerial` (`hal::UartPort`) backed by µBL's CDC-ACM driver with an application-specific product string
  - DDR status reader (`mucore::mubl::sg2002_ddr()` in `mucore/mubl/sg2002.hpp`) reading the µBL park block (256 MiB at `0x80000000` on LicheeRV Nano)
  - Big-core job dispatch (`mucore::sg2002::big`) via µBL's SRAM park block (cached trampoline) or µcore's DDR loop (`sram.cpp`, `big_core.S`, with cache-line-partitioned control block) once TPU SRAM is vacated; `mucore::sg2002::sram` saves and restores µBL's SRAM regions across TPU usage and resets (falling back to a watchdog chip reset if restoration fails)
  - Bare-metal SG2002 TPU driver (`src/mucore/chip/sg2002/tpu/`, see [tpu/README.md](src/mucore/chip/sg2002/tpu/README.md)) and µcore platform port (`tpu_port.hpp` / `tpu_port.cpp`) supporting TDMA transfers, fills, transposes, vector operations, matrix multiply, convolutions, pooling, multi-group batches, engine overlap, and drain-guarded recovery
  - Bring-up target for the **Sipeed LicheeRV Nano** in `tests/licheervnano/` (see [below](#5-build-and-run-the-sipeed-licheerv-nano-sg2002-bring-up-target))
- **Bootloader & image packaging (`mucore::mubl`, `tools/esp_image.py`)**:
  - STM32 and GD32E230 µBL: wraps `third_party/mubl/app/mubl_app.h`, builds µBL, derives `memory.ld` from `boards/<board>/mubl/board.h`, stamps `.bin`, generates `.apj`, optional DroneCAN-named `.bin`, and combined factory image
  - SG2002 µBL (`CHIP sg2002`): derives DDR image/RAM `memory.ld` from `boards/<board>/mubl/board.h`, builds µBL (`mubl-fip.bin`), stamps `.bin` and `.apj`, and builds `<target>-fip.bin` (µBL as BL2 plus staged application in the 160 KiB SRAM staging window for microSD or USB download mode). Until `third_party/mubl` includes the SG2002 port, configure with `-DMUCORE_MUBL_DIR=<absolute path to µBL checkout>`
  - ESP32-C3 Direct Boot (`BOOTLOADER=esp`): flat `.bin` for flash offset `0x0` on Rev 3+ silicon, plus `tools/esp_image.py` for Direct Boot verification and `0xE9` image packing/verification
- **Post-build verification & project init tooling (`tools/`)**:
  - `tools/mucore.py init | sync-agents | doctor` (supports `stm32f3/f4/g4/h7`, `gd32e230`, and `esp32c3`; `sg2002` scaffolding not yet implemented)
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

`--chip` accepts `stm32f3`, `stm32f4`, `stm32g4` and `stm32h7`, each with its own clock tree, memory map and driver set in `boards/<board>/`. The generated board files are starting points: check the oscillator, pins and flash size against the schematic and the fitted part.

| `--chip` | Default part | Starting point |
|---|---|---|
| `stm32f3` | STM32F302x8 | 72 MHz, bxCAN, parameters in the top two flash pages |
| `stm32f4` | STM32F446xx | 168 MHz, bxCAN, parameters in sectors 1 and 2 with the application from sector 3 |
| `stm32g4` | STM32G431xx | 170 MHz, parameters in the top two flash pages; µcore has no FDCAN driver for this family, so the application starts without a CAN bus |
| `stm32h7` | STM32H743xx | 480 MHz, FDCAN1; µcore has no internal flash driver for this family, so parameters keep their defaults |

`python3 tests/run_chip_drivers.py` compiles each family's drivers for every supported device.

**Smaller images.** The generated presets build with `-Os`. `cmake -B` without a build type, as above, uses `-O2` and debug information; add `-DCMAKE_BUILD_TYPE=MinSizeRel` for the smaller code. On STM32, `-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON` turns on link-time optimisation and saves another 1.2 to 2.2 KB in the scaffold application. It passes the QEMU runtime tests but has not been tried on a board. It does not build for the GD32E230.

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
# Absolute path to a µBL checkout containing the SG2002 port (until third_party/mubl is updated).
MUBL=/path/to/mubl
cmake -S tests/licheervnano -B build/licheervnano \
    -DCMAKE_TOOLCHAIN_FILE="$PWD/cmake/riscv64-elf.cmake" \
    -DMUCORE_MUBL_DIR="$MUBL"
cmake --build build/licheervnano -j4
```

`cmake/riscv64-elf.cmake` selects the first available prefix from `riscv64-unknown-elf-`,
`riscv-none-elf-`, and `riscv32-esp-elf-` on `PATH` or in a nearby `toolchains/` directory
(`riscv32-esp-elf-` targets RV64 cleanly because SG2002 links with `-nostdlib`). With no microSD
card inserted, the boot ROM enters USB download mode (`3346:1000`); load µBL into SRAM and upload
the application over USB:

```bash
python3 "$MUBL/tools/sg2002_usb_boot.py" build/licheervnano/mubl-fip.bin
# ArduPilot's Tools/scripts/uploader.py on µBL's enumerated CDC-ACM port (e.g. usbmodem101):
python3 uploader.py --port /dev/cu.usbmodem101 build/licheervnano/licheervnano_bringup.apj
```

The bring-up application enumerates as `"LicheeRV Nano mucore"` and accepts single-character
console commands: `i` status report (scheduler, DDR record, big core), `j` big-core job, `k`
big-core traps, `l` SRAM hand-over around long big-core jobs, `m` vacate TPU SRAM, `x` overwrite
TPU SRAM to test restore on reset, `p`/`q`/`u` PLIC diagnostics, `t` hardware TPU verification
suite (`tpu_suite.cpp`), `f` synchronous fault capture, `r` small-core reset, `b` reboot to µBL,
`w` start watchdog 0, and `h` hang for watchdog chip reset (after `w`).

Hardware verification on a Sipeed LicheeRV Nano with L1 D-cache enabled on both C906 cores
(`tests/licheervnano/main.cpp`, `src/mucore/chip/sg2002/tpu/README.md`):

- 1 kHz CLINT tick matches the 25 MHz `time` CSR; 500, 100, 10, and 1 Hz rate groups execute
  without overruns (tick 0–1 µs typical / 2 µs max, 500 Hz 7–8 µs / 11 µs max, 100 Hz 16 µs /
  19 µs max, 10 Hz 17–18 µs / 20 µs max; 500 Hz preempts a 3 ms 1 Hz task); single-precision FP
  registers are preserved across nested interrupts (~101k checks/s, 0 mismatches vs. ~55k checks/s
  uncached); UART0 PLIC source 30 preempts the 500 Hz group within 1.6 µs (1.32–1.56 µs max, down
  from 2.2–3.4 µs uncached).
- Big-core (850 MHz) job execution with big-core D-cache enabled works both via µBL's SRAM park
  block (`597 µs` for 100k sum-of-squares) and via µcore's DDR loop (`595 µs`) after
  `sram::vacate()` (`218 µs`); overwriting all 256 KiB of TPU SRAM (`593 µs`) followed by a
  synchronous fault restores µBL into SRAM, rejoins the big core, and preserves `.noinit` fault
  diagnostics across the small-core reset; watchdog 0 resets the chip into the boot ROM, and the
  combined `licheervnano_bringup-fip.bin` stages and boots cleanly over USB download mode.
- µBL DDR3-1866 training reports 256 MiB ready at `0x80000000` in ~6.3 ms, and the on-board TPU
  verification suite passes all 167 checks and 11 probes with D-cache enabled (14–15 µs avg for
  polled small list jobs with clocks kept, 18 µs avg with PLIC 52 armed + `wfi`, and 110–112 µs
  overlapped for 6 × 16 KiB tiles; see `src/mucore/chip/sg2002/tpu/README.md`).

Current SG2002 limitations: peripheral drivers are limited to GPIO, USB CDC-ACM, watchdog, and
TPU; `mucore.py init` does not yet scaffold SG2002 projects; and a full chip reset (such as a
watchdog timeout) retrains DDR, whose contents may or may not survive: it reports as `restart`
if they do and as `power-on` if they do not, never as a watchdog reset.

### 6. Sync agent rules & skills into a consumer repo

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## License

MIT License — see [LICENSE](LICENSE).

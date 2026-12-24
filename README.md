# µcore (`thiemar/mucore`)

Shared Cortex-M embedded firmware platform, HAL, build system, verification tooling, and project scaffolding for Thiemar and SFWA bare-metal boards.

## What µcore Provides

- **Portable runtime (`mucore::core`)**:
  - `mucore/core/scheduler.hpp`: NVIC rate-group scheduler (up to 6 priority-ordered rate groups, phase stagger, overrun/latency stats, wake-from-ISR)
  - `mucore/core/spsc_ring.hpp`: lock-free `SpscRing<T, N>` and `ByteRing<N>`
  - `mucore/core/crc.hpp`: IEEE 802.3 / zlib CRC-32
  - `mucore/core/flash_store.hpp`: power-fail-safe CRC-32 ping-pong flash record persistence
  - `mucore/core/can_timing.hpp`: exact CAN nominal bit-timing solver (bxCAN and FDCAN)
- **Hardware abstraction (`mucore::hal`, `mucore::platform`)**:
  - Canonical interfaces (`CanBus`, `CanFrame`, `CanMode`, `can_status`, `CanFilter`, `CanErrorTracker`, `SpiDevice`, `I2cDevice`, `BlockDevice`, `UartPort`, `GpioOut`, `GpioIn`, `PpsCapture`, `FlashStorage`)
  - Deterministic host stand-in (`mucore::host`) with `MemoryFlash` and simulated clock/scheduler for ASan+UBSan unit tests
- **Cortex-M architecture & STM32 chip drivers (`mucore::arch`, `mucore::stm32f3`, `mucore::stm32f4`, `mucore::stm32g4`, `mucore::stm32h7`)**:
  - Cortex-M4F and Cortex-M7 startup (incl. M7 MPU non-cacheable DMA region, ITCM/AXI init, I/D-Cache enable), RAM vector table (`mucore::irq`, `with_ceiling`), `.noinit` fault capture (`mucore::fault`), `_sbrk` heap guard
  - Code in ITCM on the STM32H7: `.itcm_text` as a section attribute, or `ITCM_TEXT` of `mucore_add_firmware` for library code and for inline functions under LTO, which drops the attribute
  - Shared bxCAN core (`mucore/chip/stm32_common/bxcan_core.hpp`) used by both `stm32f3` and `stm32f4` (hardware acceptance filters, standard+extended+remote frames, normal/listen-only/loopback modes, optional transceiver silent pin, TX timestamps, `ABOM`, `TXFP`, status flags)
  - Full bare-metal drivers for STM32F3 (`CAN`, `SPI`, `USART`, `TIM2`+1PPS, `TIM6`, `IWDG`, flash), STM32F4 (`CAN1`, `SPI`, `TIM7`, `IWDG`, flash), STM32G4 (`SPI`, `USART`/`LPUART`, `USB FS` TinyUSB, `EXTI`, `TIM7`, `IWDG`, flash), and STM32H7 (`FDCAN` with bus-off recovery, `SPI`, `I2C`, `SDMMC` IDMA, `USB OTG` TinyUSB, debug `USART`, `TIM7`)
- **µBL bootloader integration (`mucore::mubl`)**:
  - Wraps `third_party/mubl/app/mubl_app.h`, using `MUBL_DEFINE_APP_DESCRIPTOR` and `const volatile` `mubl_app_image_crc()` so post-link CRCs are never constant-folded
  - Builds µBL, derives `memory.ld` from `boards/<board>/mubl/board.h`, stamps `.bin`, generates `.apj`, optional DroneCAN-named `.bin`, and combined factory image
- **Post-build verification & project init tooling (`tools/`)**:
  - `tools/mucore.py init | sync-agents | doctor`
  - `tools/check_float_only.py`, `tools/check_fault_vectors.py`, `tools/check_firmware.py`, `tools/combine_images.py`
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

### 3. Sync agent rules & skills into a consumer repo

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## License

MIT License — see [LICENSE](LICENSE).

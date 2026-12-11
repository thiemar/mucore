<!-- Auto-synced from AGENTS.md via `mucore.py sync-agents`. Edit AGENTS.md instead. -->

# µcore Firmware Engineering Rules

These rules apply across `thiemar/mucore` (**µcore**) and every firmware repository initialized by `tools/mucore.py init` or consuming `mucore` as a submodule.

## Engineering Invariants

1. **Single-precision float only on Cortex-M4F / Cortex-M7 / ESP32-C3.** Always use `float`, `f`-suffixed literals (`0.0f`, `1.0f`), and single-precision math (`std::fabs`, `std::sqrt` on `float`). Every firmware target runs `tools/check_float_only.py` post-build and fails if any `.f64`, `f*.d`, `__aeabi_d*`, or `__*df*` helper enters µcore or application code (precompiled vendor `libphy.a` internal helpers are exempted via `--ignore-archive`).
2. **No dynamic allocation, no exceptions, no RTTI.** `_sbrk` fails by design. Use static storage, `mucore::SpscRing<T, N>`, and `mucore::ByteRing<N>` across ISR and rate-group boundaries.
3. **No infinite loops in fault or default vectors.** All fault/exception vectors must capture the fault record into `.noinit` (Cortex-M) or `.rtc_noinit` (ESP32-C3) RAM and trigger a hardware reset. Verified on every build by `tools/check_fault_vectors.py`.
4. **Single source of truth for board identity and memory map.** Define `MUBL_BOARD_NAME`, `MUBL_BOARD_ID`, `MUBL_HW_VERSION_*`, flash partitions, and RAM sizes once in `boards/<board>/mubl/board.h`. Never hardcode duplicate flash origins in CMake or C++.
5. **Always define and read the µBL descriptor via `mubl_app.h` / `mucore::mubl`.** Never hand-roll a non-`volatile` `AppDescriptor` struct; post-link stamping modifies `image_crc1`/`image_crc2`/`image_size` in flash after compilation, so non-`volatile` accesses constant-fold to `0`.
6. **Never permanently latch transient CAN errors into `NodeStatus.health`.** Use `mucore::hal::CanErrorTracker` (live `CAN->ESR` / TWAI `SR` error flags + decaying recent-drop window), enable automatic bus-off recovery (`ABOM` on bxCAN, `CCCR.INIT` on FDCAN, `RM=0` on ESP32-C3 TWAI), and configure hardware acceptance filters via `CanBus::set_filters(...)` rather than wide-open bus promiscuity.
7. **Keep core logic and drivers portable and host-tested.** Everything under `src/core/` and `src/drivers/` must depend only on `mucore/hal/interfaces.hpp` and `mucore/hal/platform.hpp` and pass host unit tests under ASan + UBSan (`ctest`) before flashing hardware.
8. **Verify every pin against the schematic and datasheet.** Cite exact pin numbers, alternate functions, pull resistors, and power-rail sequencing in `boards/<board>/board.cpp` and `boards/<board>/mubl/board.h`. Park SPI/UART pins cleanly when a slave power rail is switched off so it is never back-powered through ESD diodes.
9. **Safe hardware bring-up.** Confirm host tests and ARM post-build checks pass before flashing. Never modify MCU option bytes, readout protection, or OTP fuses without explicit human confirmation.
10. **C++ formatting and static analysis (matching `sfwa/ukf` and `sfwa/nmpc`).** Every hand-written C/C++ file is formatted with `clang-format-18` (unmodified Google style, `.clang-format`) and checked by `clang-tidy-18` (`.clang-tidy`: `bugprone-*`, `performance-*`, `clang-analyzer-*` as errors). Fix findings rather than silencing them; wrap order-sensitive `#include` blocks in `// clang-format off` / `// clang-format on` with an explanatory comment.

## Workflow & Skills

Activate the matching skill under `.agents/skills/` (or `.claude/skills/`):
- `new-firmware-project` — scaffold and verify a new board firmware repository with `mucore.py init`
- `add-board-and-driver` — add a board definition, `mubl/board.h`, and portable HAL-backed driver
- `dronecan-node` — implement DroneCAN node services, acceptance filters, flash params, and OTA handoff
- `firmware-bringup` — flash µBL over SWD, upload stamped images over DroneCAN/USB, and verify hardware invariants

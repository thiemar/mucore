# SG2002 TPU Driver

Bare-metal C driver for the Sophgo SG2002 tensor DMA engine (TDMA) and tensor instruction unit
(TIU). The public API is in `tpu.h`; the µcore platform integration is in `../tpu_port.cpp`.
`tests/licheervnano/tpu_suite.cpp` executes the on-target hardware verification suite (console key
`t`).

Licensed under the MIT License (see `LICENSE` at the repository root).

## Hardware Verification Coverage

The command classes, data types, and result options accepted by the driver have been verified on
SG2002 silicon (Sipeed LicheeRV Nano, small C906 at 594 MHz with L1 D-cache enabled and per-line
C906 cache maintenance in `tpu_port.cpp`), though not every cross-product or edge encoding (such as
zero-stride broadcast loads or non-matrix `I32` transfers) has been tested on hardware. Unsupported
encodings and encodings that fail or stall on silicon are rejected (see
[Rejected Requests](#rejected-requests)).

The on-target suite executes 167 checks and 11 characterization probes:

| Category | Verified Operations |
|---|---|
| Inline (PIO) copies | 64 B linear copy; 3 × 16 B pitched 2-D copy |
| Descriptor-list copies | 32 KiB linear copy; 20 × 80 B pitched 2-D copy; reference copy and copy-then-multiply sequences; 32 KiB `(1, 64, 16, 32)` multiply |
| Tensor & matrix transfers | Strided load/store; tiled matrix load/store with row pitch; DDR read-after-write within one batch (`TPU_GLOBAL_RAW`) |
| Fill & transpose | Local and global fills (`U8`, `I8`, `BF16`); global-to-local N/C transpose (`U8`, `I8`, `BF16`) |
| Integer vectors | Copy, `AND`/`OR`/`XOR`, `GE` (`U8`, `I8`); `MIN`/`MAX` (`U8`, `I8`); `I16`/`U16` add and subtract (kept or narrowed to `I8`/`U8`, including unsigned underflow); `U8`/`I8` multiply (tensor and immediate, kept or widened) and MAC to `I16`/`U16` with right shift and ReLU; `I16` shift by `I8` counts (−2..2) |
| BF16 vectors | Copy, add, subtract, multiply, MAC, `MIN`, `MAX`, `GE`, ReLU, round-to-nearest-even |
| Table lookup | Per-lane 256-entry lookup (`U8`, `I8`, `BF16` indexed by low byte) |
| Matrix multiply | `I8` and `BF16` single-tile and 5-tile outputs; tiled `2×20 · 20×5`; short rows (`K = 1, 2, 12`) using default tile width; `I16` bias, right shift, and ReLU; 3-step `I32` partial sums (`K = 48`) |
| Per-channel quantization (matmul) | Signed Q31 multipliers (`-1`, `-0.5`, `0.5`, `0.75`, near `1`), right shifts 0..2, `I32` biases, ReLU, saturation; 1–3 left tiles, 1 and 5 result tiles, and partial-sum finish |
| Convolution & depthwise | 1-D, 1×1, 1×k/k×1, 2×3, and 3×3 kernels; asymmetric stride, padding, and dilation; `I8`, `U8`, `BF16`; multi-batch; 12–20 channels with packed weights and bias; bias, right shift, ReLU; 3-step `I32` partial sums (`I8`, `U8` standard conv2d) |
| Pooling | `MAX`, `MIN`, and `AVG` (`I8`, `U8`, `BF16`); 1×2, 2×2, 2×3, and 3×3 windows; asymmetric stride and padding; 8 and 20 channels; `AVG` positive/negative integer multipliers, right shift, and ReLU |
| Error rejection | All 9 rejected request classes return `TPU_EINVAL` |
| Job sequencing & recovery | 4-group batch preserving local SRAM; 200 back-to-back jobs (clocks kept vs. reset per job); 6 × 16 KiB tiles serial and overlapped (`TPU_OVERLAP`); TDMA interrupt (PLIC 52) across 400 groups; mid-job µBL handoff access draining and resetting cleanly; mid-copy timeout drain, recovery, and subsequent execution |

## Rejected Requests

Parameter and bounds checks run first (`TPU_EINVAL` or `TPU_ERANGE`). The following encodings are
explicitly rejected (`TPU_EINVAL`) due to SG2002 hardware behavior:

- **`I8` vector shift (`tpu_vector_shift`).** Stalls the TIU until reset. Only `I16` data with `I8`
  shift counts is accepted (`U16` is untested and rejected).
- **Non-zero `multiplier` without `per_channel`.** Hardware ignores `quan_m` when `opt_chl_quan` is
  clear.
- **Right shift or ReLU on a widened 16-bit vector product (`tpu_vector_mul_ex` / `_const_ex`).**
  Hardware writes raw 16-bit products and ignores shift/ReLU. Use `tpu_vector_mac_ex` into a zeroed
  accumulator instead.
- **Single-tile left matrix with unused trailing columns (`c == 1 && k < tile`).** Produces corrupt
  output for rows > 0, zeroes all rows in channel mode, and stalls the TPU for `K = 1` or `2`. Full
  single tiles and multi-tile matrices with a partial final tile work correctly; `tpu_matrix_at`
  defaults `tile` to `min(cols, 16 / element_bytes)`.
- **`I16` bias with `per_channel` enabled.** Saturates outputs with corrupted signs. Channel mode
  requires an `I32` bias, and non-channel mode requires an `I16` bias.
- **`per_channel` on convolutions.** Hardware ignores `quan_m` and produces zero or corrupted output.
- **Depthwise convolution partial sums.** The `TPU_PS32_FINISH` command stalls the TIU regardless
  of bias, shift, or ReLU settings.

The driver also rejects integer-only output options (`shift`, `has_bias`, `per_channel`) on `BF16`
operations, rejects output scaling/bias/ReLU on `TPU_PS32_START` and `TPU_PS32_MIDDLE`, and returns
`TPU_ENOTSUP` for fills or transposes of multi-plane (`U16`/`I16`/`I32`) types.

## Local Memory Layouts

Tensor channels are striped across the 8 SRAM lanes (`channel c` resides on lane `c mod 8`), with
each channel stored as `H × W` elements per lane:

- **Aligned (`tpu_alloc`, `tpu_local_at`).** Each channel block is rounded up to a 16-byte
  boundary. Accepted by all commands.
- **Packed (`tpu_alloc_packed`, `tpu_packed_at`).** Channel blocks are contiguous without 16-byte
  padding. Accepted by loads, stores, and convolution weights/bias; rejected (`TPU_EINVAL`) by
  other compute, fill, and transpose commands.
- **Matrices (`tpu_alloc_matrix`, `tpu_matrix_at`).** Aligned storage with one row per batch (`N`)
  and column tiles across channels (`C`). Default tile width is `min(cols, 16 / element_bytes)` so
  narrow single-tile left matrices have no unused columns.

TIU implicit stride modes verified on silicon:

- **Mode 0 (aligned).** Used for convolution/pooling inputs and matrix operands; handles multi-channel
  lanes with 16-byte-rounded channel strides.
- **Mode 1 (packed weights).** Used for convolution weights. Aligned weights are accepted only when
  the aligned and packed layouts are identical (`OC <= 8`, or channel byte size is a multiple of 16).
- **Mode 2 (packed bias).** Used for convolution biases. Hardware reads contiguous low bytes per
  lane followed immediately by high bytes and ignores explicit stride fields; biases must therefore
  be packed.

## Observed Arithmetic Semantics

Hardware characterization probes established the following behaviors beyond the register tables:

- **`GE` comparison.** Outputs `1` / `0` for integer types and `1.0` / `0.0` for `BF16`.
- **Result right shifts.** Round half toward +∞ (round half up) for both signs across vector
  multiply/MAC, matrix multiply, convolution, and average pooling (including negative multipliers).
- **Vector shift (`tpu_vector_shift`).** Positive counts shift left; negative counts shift right
  with floor rounding (toward −∞).
- **Overflow.** Integer arithmetic (`I8`, `U8`, `I16`, `U16` add, subtract, multiply, MAC, and
  matmul) saturates on overflow, except unsigned subtraction underflow, which produces the unsigned
  maximum (`0xFFFF` for `U16`, `0xFF` when narrowed to `U8`).
- **`BF16` rounding.** Sums and products round to nearest even.
- **`BF16` pooling padding.** Infinite pad values (`−∞` for max, `+∞` for min) cause affected
  windows to return `0x7F7F`; finite pad values participate normally, so the driver pads with
  `−0xFF7F` / `+0x7F7F` (largest finite `BF16` magnitudes).
- **`U8` pooling padding.** Padding values (`0x00` for max, `0xFF` for min) do not override valid
  `U8` inputs.
- **Lookup (`tpu_vector_lookup`).** Each lane indexes its own 256-entry table by raw byte value
  (`I8` `-1` selects entry `255`; `BF16` indexes by the element's low byte).
- **Matrix multiply channel mode (`opt_chl_quan`).** Given accumulator sum `S`, `I32` bias `B`, and
  signed Q31 multiplier `M` (`quan_m`), hardware computes `((S + B) × M) / 2^31` rounded half up,
  applies the right shift rounded half away from zero, saturates to `I8`, and then applies ReLU.

## Reset and Recovery Rules

- **Never reset the TPU while TDMA transfers are active.** Resetting mid-transfer hangs the SoC
  interconnect (requiring a watchdog chip reset).
- **Clearing `D_CTRL.ENABLE` does not abort an active descriptor.** An in-progress descriptor runs
  to completion.
- **`TDMA_STATUS` (`D+0x0EC`) indicates drain completion.**
  - Active transfer: `0x38`, `0x58`, `0x78` (bits 5–6 set while data moves).
  - Idle / post-reset: `0x1F`.
  - Descriptor stalled waiting on a halted TIU: `0x1E` (safe to reset).
  - Bits 7–31 read 0.
- **Drain protocol (`tpu_drain`, `tpu_recover`).** Clears `D_CTRL.ENABLE` and polls `D+0x0EC` until
  `TPU_DRAIN_READS` (64) consecutive reads satisfy `(word & 0x7E) == 0x1E` (bits 1–4 set, bits 5–6
  clear), bounded by `drain_limit`. Only after draining succeeds does recovery invoke
  `port.recover` to pulse the three subsystem resets. If draining fails, `tpu_recover` returns
  `TPU_EIO` without resetting the hardware; `tpu_port` refuses µBL handoff accesses and escalates
  platform resets to a watchdog chip reset.
- **Array bases.** The TDMA adds a base register to every DDR address. Descriptors hold bus addresses,
  so the bases must be 0. A port clears them with `tpu_clear_bases` after each reset pulse; jobs do not
  write them.
- **TDMA interrupt (PLIC source 52).** The SG2002 PLIC ignores completions for disabled sources.
  `tpu_port` therefore mutes source 52 at priority 0 (`irq::silence`) between groups (and via
  `port.disarm` on fault/reclaim) rather than disabling it, so completion from inside the ISR clears
  the PLIC gateway cleanly. When `Options::irq` is enabled and a TDMA-bearing group is armed,
  `idle()` sleeps in a race-free `wfi` instead of busy-spinning. The 1 kHz scheduler tick wakes
  it at least once a millisecond; with the tick off, `irq::wait_masked` arms a one-shot 1 ms timer
  compare instead, so `tpu_wait` still reaches its deadline if the TDMA never signals.
- **D-cache maintenance.** `tpu_port.cpp` performs per-64-byte-line `th.dcache.cpa` (`TPU_CLEAN`),
  `th.dcache.cipa` (`TPU_CLEAN_INVALIDATE`), and `th.dcache.ipa` (`TPU_INVALIDATE`) followed by
  `fence iorw, iorw` + `th.sync.s` when D-cache is active. Reclaim invalidates only the lines a DDR
  write touched: `batch.c` refuses to merge disjoint write ranges across untouched gaps, and the lines
  between the rows of a strided store or 2-D copy are left out, so what the CPU writes there while the
  job runs is kept.
- **Partly shared lines belong to the TPU while a job runs.** Where a DDR write starts or ends inside a
  64-byte line, the CPU must not write the rest of that line between `tpu_submit` and completion:
  reclaim discards it, and if the line is evicted first, it overwrites the TPU's output. Align outputs
  that the CPU works next to on 64 bytes.

## Measured Latencies

End-to-end latencies measured from `tpu_submit` (or `tpu_pio_copy*`) to completion on the small
C906 at 594 MHz on a Sipeed LicheeRV Nano, comparing the earlier uncached baseline against L1
D-cache enabled with per-line C906 cache maintenance, `wfi` idle waiting when armed, and
software-pipelined engine overlap (`tests/licheervnano/tpu_suite.cpp`):

| Workload | Uncached baseline | D-cache enabled |
|---|---|---|
| Minimum job (64 B PIO copy) | 66–71 µs | 20–24 µs |
| Small descriptor job (`(1, 8, 1, 16)` copy or compute) | — | 20–23 µs |
| 32 KiB linear list copy / 32 KiB `(1, 64, 16, 32)` load+mul+store | — | 47 µs / 52 µs |
| 200 small list jobs (`keep_clocked = true`, polled) | 72 µs avg | 14–15 µs avg (min 14, max 30–39 µs) |
| 200 small list jobs (`keep_clocked = false`, reset per job, polled) | 77 µs avg | 18–19 µs avg (min 18, max 33 µs) |
| 200 small list jobs with PLIC 52 armed (`irq = true`, `keep_clocked = true`) | 93–96 µs avg (polled) | 18 µs avg (`wfi`; min 18, max 31–41 µs) |
| 200 small list jobs with PLIC 52 armed (`irq = true`, `keep_clocked = false`) | 93–96 µs avg (polled) | 23 µs avg (`wfi`; min 22, max 45 µs) |
| 512 KiB DDR-to-DDR single-descriptor copy (`tpu_submit` to EOD) | ~370 µs | 432–433 µs (includes ~62 µs per-line cache maintenance over 1 MiB source + dest) |
| 6 × 16 KiB tiles (load, double, store): serial vs. `TPU_OVERLAP` | 143–192 µs (unpipelined) | 118 µs serial / 110–112 µs overlapped (93–94% of serial time) |

For small descriptor jobs, enabling L1 D-cache reduces end-to-end submission and completion
overhead by roughly 4–5× (descriptor packing, cache maintenance over small regions, and status
polling run from L1 rather than uncached DDR). For large bulk DDR transfers such as the 512 KiB
copy, per-line `th.dcache.cpa` / `th.dcache.cipa` sweeps across the 1 MiB source and destination
range add ~62 µs (~3.8 ns per 64-byte line) ahead of the ~370 µs TDMA transfer.

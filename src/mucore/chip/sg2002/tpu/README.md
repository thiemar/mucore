# SG2002 TPU driver

A bare-metal driver for the SG2002's tensor DMA engine (TDMA) and tensor
instruction unit (TIU), written from the clean-room reference
(`SG2002-TPU.md` and its field tables). `tpu.h` is the API. The µcore port
is `../tpu_port.cpp`. The LicheeRV Nano's bring-up app runs the suite in
`tests/licheervnano/tpu_suite.cpp` with the `t` key.

The driver is MIT-licensed with the rest of µcore: see `LICENSE` at the
repository root.

## What silicon has confirmed

Every command, type and result option the driver accepts has run on the
LicheeRV Nano, though not every combination of them. The driver refuses
untried encodings, and those silicon got wrong (see Refused requests).
There is no flag to opt into untried encodings: `TPU_EXPERIMENTAL` was
retired once every encoding it gated had either run or been refused.

The small C906 ran at 594 MHz from DDR, with its D-cache off. The table is
from runs 28 and 29 on 2026-12-13. Each passed all 164 checks and reported
the same 11 probes (see Behaviour the reference leaves open); only timings
differed. Runs 26 and 27 had no failures either. Every failure in runs 21
to 25 was a request the driver now refuses, or BF16 pooling's pads, which
the driver has since made finite.

| Suite check | Result |
|---|---|
| Inline (PIO) copies: 64 B, and 3 × 16 B with pitches | Pass |
| List copies: 32 KiB, and 20 × 80 B with pitches | Pass |
| The reference's copy and copy-then-multiply jobs | Pass, word for word |
| A 32 KiB (1,64,16,32) multiply | Pass |
| Strided load and store; matrix mode with pitches and tiles | Pass |
| A DDR read after a DDR write in one batch (`TPU_GLOBAL_RAW`) | Pass |
| Fill, local and global: U8 and I8; BF16 global | Pass |
| Transpose of N and C: U8, I8 and BF16 | Pass |
| Multiply and MAC to U16; I8 multiply shifted right | Pass |
| I16 add, then subtract narrowed to I8 | Pass |
| Max and min (I8); AND, OR, XOR and greater-or-equal (U8) | Pass |
| Shift of I16 data by I8 counts −2 to 2 | Pass |
| Vector bytes (I8): copy, AND, OR, XOR, greater-or-equal; max and min (U8) | Pass |
| Vector sums: I16 and U16 add and subtract, kept or narrowed to I8 and U8, U16 below zero | Pass |
| Vector products: U8 and I8 multiply, by a tensor or an immediate, kept or widened; MAC to I16 and U16; shifts and ReLU, MAC into zeros | Pass |
| BF16 vectors: copy, add, subtract, multiply, max, min, MAC, greater-or-equal, ReLU, rounding to nearest even | Pass |
| Lookup: U8 and I8 tables of 256 entries a lane; BF16 by each element's low byte | Pass |
| Matrix multiply: I8, BF16, a tiled 2×20 · 20×5, I16 bias with ReLU and with a shift, K = 48 in three partial sums | Pass |
| Matrix multiply into five result tiles: I8, I8 with a bias, a shift and ReLU, BF16, and K = 48 in three partial sums | Pass |
| Matrix rows shorter than a tile, K = 1, 2 and 12, in the default tile | Pass |
| A partial sum's finish with an I16 bias, a shift and ReLU | Pass |
| Channel mode: multipliers of −1, −0.5, 0.5, 0.75 and just under 1, shifts of 0 to 2, I32 biases, ReLU and saturation; left matrices of one to three tiles, results of one tile and of five; at a partial sum's finish | Pass |
| Convolution: 1-D; 3×3; padding 1 and step 2; a 2×3 kernel whose steps and padding differ by axis; dilation 1 by 2 | Pass |
| Depthwise: 3×3; 2×3 whose steps, padding and dilation differ by axis | Pass |
| Convolution and depthwise with a bias and a shift, with ReLU and without | Pass |
| 12 to 20 channels, and depthwise 20, with packed weights and bias | Pass |
| Convolution U8 and BF16, depthwise U8 and BF16, two batches | Pass |
| Kernels of one row or one column: convolution with a bias and a shift; depthwise with a shift and ReLU, with a bias and without. A 1×1 convolution with a bias and a shift | Pass |
| Convolution partial sums, I8 and U8: 12 channels in three, the finish with a bias, a shift and ReLU | Pass |
| Pooling: max, min and average 2×2; max 3×3 with padding; max 1×2 | Pass |
| Pooling U8: max and min 3×3 with padding; average × 3, shifted right by 3 | Pass |
| Pooling I8 2×3 whose steps and padding differ by axis: max, and average × −2 shifted right by 2, at 8 and 20 channels | Pass |
| Pooling BF16 with padding; ReLU on BF16 and I8 averages | Pass |
| Nine requests silicon got wrong (Refused requests) | Refused, `TPU_EINVAL` |
| Four groups in one job, local data kept between them | Pass |
| 200 jobs with the clocks kept; 200 with a reset each | Pass |
| Six 16 KiB tiles, serial and overlapped (`TPU_OVERLAP`) | Pass |
| The TDMA interrupt (PLIC 52), armed for each of 400 groups | 400 taken, 0 unexpected |
| A µBL handoff-block access while a job runs | The port drains, then resets |
| A job that times out mid-copy | Drained, reset and working again |

## Refused requests

Validity checks come first, so a request that is wrong anyway gets
`TPU_EINVAL` or `TPU_ERANGE`. These requests are refused (`TPU_EINVAL`)
because silicon got them wrong:

- **A shift of I8 data.** It stalled the TIU until reset. I16 data works.
  U16 is untried, and refused.
- **A multiplier without channel mode.** With `quan_m` 0x40000000 and
  `opt_chl_quan` clear, a matrix product came out unscaled.
- **A product written to 16 bits with a shift or ReLU.** It came out raw,
  without either. A MAC into a zeroed accumulator applies them.
- **A left matrix of one tile with spare columns** (fewer columns than the
  tile). Every row after the first came out wrong (runs 25 and 26). In
  channel mode every row came out zero (run 25), and with K of 1 or 2 the
  TPU wedged (runs 22 to 24). Full single tiles, and left matrices of several
  tiles whose last is part-used, were right. `tpu_matrix_at`'s default
  tile is the whole row when that is shorter than 16 bytes.
- **Channel mode with an I16 bias.** The results saturated, their sign
  following the column rather than the sum (run 24). Channel mode takes an
  I32 bias, and nothing else does.
- **Channel mode on a convolution.** A 3×3 convolution came out zero
  (run 24). A 1×1 one came out as garbage with or without a bias, with no
  sign of the multiplier (run 25).
- **A depthwise partial sum.** Each finish stalled the TIU: plain, shifted
  with ReLU, and with a bias (runs 23 to 25). The start's sum was right.

Also refused: BF16 with a shift, a bias or channel mode (integer steps); a
bias, a shift, ReLU or channel mode while a partial sum builds (they
belong to its finish); and a fill or transpose of a two-plane type
(`TPU_ENOTSUP`).

## Local layouts

A tensor's channels are striped over the eight lanes: channel c sits on
lane c mod 8. Each lane holds its channels as blocks of H × W elements.

- **Aligned** (`tpu_alloc`, `tpu_local_at`): each block is rounded up to
  16 bytes. Every command takes aligned tensors.
- **Packed** (`tpu_alloc_packed`, `tpu_packed_at`): the blocks follow one
  another unrounded. Loads, stores and a convolution's weights and bias
  take packed tensors. Every other command, fill and transpose refuses
  them (`TPU_EINVAL`).
- **Matrices** (`tpu_alloc_matrix`, `tpu_matrix_at`) are aligned, one row
  a batch, their columns in tiles on consecutive channels. The default tile
  is 16 bytes, or the whole row when that is shorter: a left matrix of one
  tile must fill it (see Refused requests).

The TIU derives some operands' strides from their shapes (stride modes 0,
1 and 2). On silicon:

- **Mode 0 reads aligned tensors.** Convolution inputs of 25-byte
  channels aligned to 32, and pooling inputs of 35-byte channels aligned
  to 48, read correctly with two or three channels to a lane. So did
  matrices of 5-byte tiles, their rows 16 bytes apart.
- **Mode 1 reads a convolution's weights packed.** With 20 output
  channels, aligned weights of 27 bytes a channel gave wrong results from
  channel 8 on; packed weights were right. Aligned weights are accepted
  only where the two layouts agree: at most eight output channels, or
  channels of whole 16-byte blocks.
- **Mode 2 reads a convolution's bias packed.** A probe placed I16 biases
  for 8, 16 and 24 channels. On each lane the TIU read the low bytes of
  that lane's channels side by side from +0, and their high bytes
  straight after. It ignored the explicit stride words. Neither mode 0
  nor mode 3 read an aligned bias: the results saturated. The bias must
  be packed.

## Behaviour the reference leaves open

- **Greater-or-equal** writes 1 for true and 0 for false; in BF16, 1.0
  and 0.
- **Result right shifts round half up**, for both signs: vector multiply,
  matrix multiply and convolution with a bias, and pooling's average,
  including with a negative multiplier (0xFE, × −2).
- **A vector shift's right shift floors.** Positive counts shift left and
  negative counts shift right.
- **Results beyond their type saturate**, except an unsigned difference
  below zero (next). Run 28's probes had 713 results beyond their type, in
  I8, U8, I16 and U16 sums, differences, products and MACs, and in I8
  matrix products. Every one saturated, and every result within range was
  right.
- **An unsigned difference below zero is the type's maximum**, not zero:
  0xFFFF in U16, and 0xFF narrowed to U8 (runs 22 and 28).
- **BF16 arithmetic rounds to nearest even**, in sums and products alike.
- **BF16 pooling pads are finite.** A window that reached an infinite pad
  value (−∞ for max, +∞ for min) gave 0x7F7F (run 22). Finite pad values
  take part as values, so the driver pads with the largest finite
  magnitudes.
- **Padding never wins U8 max or min pooling**, where a signed pad value
  would.
- **A lookup reads each lane's own table, indexed by a byte.** An I8 index
  reads as its byte's bits, so −1 is entry 255. A BF16 element reads by its
  low byte.
- **Channel mode (`opt_chl_quan`) on a matrix multiply.** Take the sum S,
  the I32 bias B and the multiplier M (`quan_m`, a signed Q31 value). The
  result is ((S + B) × M) / 2^31 rounded half up, then shifted right
  rounding half away from zero, then saturated, then ReLU. Run 28 checked
  every element of 17 channel-mode products against it: seven tilings,
  eight multipliers, shifts, biases and ReLU, and two partial-sum finishes.
  All passed. Without channel mode the multiplier is ignored.

## Resets and recovery

- **Never reset the TPU while the TDMA is moving data.** A reset in the
  middle of a 512 KiB copy hung the whole chip; only the watchdog brought it
  back. The TRM warns about this for every block with a DMA.
- **Clearing the TDMA's ENABLE bit does not stop a descriptor that has
  started.** A copy asked to stop 94 µs in ran to its end.
- **The TDMA's status word at D+0x0EC shows when the TDMA has drained.**
  The reference names it `TDMA_STATUS` but gives no fields and no idle
  test. It also mentions an unused constant 0x1F with an idle-related name,
  which matches what silicon reads when idle.
  - 0x38, 0x78 and 0x58 while data moves (bits 5 and 6).
  - 0x1F once the transfer has ended, and after a reset.
  - 0x1E while a descriptor waits for a TIU that has stalled. A reset in
    that state was safe.
  - Bits 7 to 31 read zero.
- **How `tpu_drain` and `tpu_recover` use it.** They clear ENABLE, then
  wait until the word reads quiet 64 times in a row. Quiet means bits 1–4
  set and bits 5–6 clear. Only then do they reset the engines.
  - The wait is bounded by `drain_limit` reads.
  - A transfer never showed a quiet read before its end.
  - If the TDMA does not drain, recovery returns `TPU_EIO` and touches
    nothing.
  - Through the port, a µBL handoff access is then refused, and a platform
    reset becomes a chip reset.
- **Two kinds of stall, told apart by D+0x0EC.** The driver now refuses
  both requests.
  - Each depthwise partial sum's finish stalled the TIU with the TDMA
    idle. The word read 0x1F, and recovery reset the engines. The suite
    carried on, five times in runs 23 to 25.
  - A channel-mode product from a single left tile with spare columns
    wedged the TPU. The word read 0x1A with one command to a group (runs
    23 and 24), or 0x0A with the whole job in one group (run 22). It never
    read quiet in 250,000 reads, so recovery returned `TPU_EIO` and
    touched nothing. Each was its run's last job. The next run began with a
    chip reset, and the TPU worked again.
- **The port silences the TDMA interrupt between groups instead of
  disabling it.** The PLIC ignores the completion of a disabled source.
  When the handler disabled its own source, it was never taken again.

## Timings

All times run from submit to the end of the wait. Not profiled. With the
D-cache off, every data access the CPU makes goes to DDR.

| Job | Time |
|---|---|
| Smallest job, such as a 64 B PIO copy | 66–71 µs |
| 200 small jobs, clocks kept | 72 µs average |
| 200 small jobs, reset each | 77 µs average |
| The same, waiting on the TDMA interrupt | 93 and 96 µs average |
| 512 KiB DDR-to-DDR copy, one descriptor | EOD about 370 µs after submit |
| Six 16 KiB tiles, load, double and store | 143–192 µs over several runs, serial or overlapped alike |

The tile job is bound by its transfers, and the doubling is short, so
overlap has nothing to hide there. A convolution-heavy job is needed to
measure what overlap gains.

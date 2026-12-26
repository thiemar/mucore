/*
 * SG2002 bare-metal TPU driver for the tensor DMA engine (TDMA) and tensor
 * instruction unit (TIU), driven from a single CPU.
 *
 * Commands are recorded into caller-supplied, DMA-visible descriptor buffers
 * and submitted as one job of one or more descriptor groups. The tpu_platform
 * callbacks manage ownership, clocks, resets, MMIO, barriers, cache
 * maintenance, and timestamps. The driver performs no heap allocation and uses
 * no floating-point instructions (the compiler may emit memcpy/memset calls for
 * struct copies).
 *
 * Command encodings accepted by this driver have been verified on SG2002
 * silicon, and encodings known to malfunction or stall on hardware are
 * rejected; see README.md for hardware verification coverage.
 */
#ifndef MUCORE_CHIP_SG2002_TPU_TPU_H_
#define MUCORE_CHIP_SG2002_TPU_TPU_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TPU_TDMA_BASE UINT32_C(0x0c100000)
#define TPU_TIU_BASE UINT32_C(0x0c101000)
#define TPU_LANES 8u
#define TPU_LOCAL_BYTES 32768u /* per lane */
#define TPU_MAX_TENSORS 64u
#define TPU_MAX_GROUPS 16u
#define TPU_MAX_RANGES 16u
#define TPU_GROUP_COMMANDS 65535u /* per engine and group */

/* tpu_config.flags */
#define TPU_OVERLAP 0x2u    /* commands wait on their own hazards only */
#define TPU_GLOBAL_RAW 0x4u /* a DDR read may follow a DDR write */
#define TPU_FLAGS (TPU_OVERLAP | TPU_GLOBAL_RAW)

enum tpu_status {
  TPU_OK = 0,
  TPU_EINVAL = -1,  /* bad parameter or incompatible shape or format */
  TPU_ERANGE = -2,  /* field, address, span or alignment */
  TPU_ENOSPC = -3,  /* local memory, handle, group or command capacity */
  TPU_ESTATE = -4,  /* wrong phase, stale or uninitialized tensor */
  TPU_EBUSY = -5,   /* in flight */
  TPU_ENOTSUP = -6, /* excluded mode */
  TPU_EIO = -7,     /* board fault, stale status, unexpected cause or ID */
  TPU_ETIMEOUT = -8,
  TPU_EHAZARD = -9 /* DDR read after a DDR write, without TPU_GLOBAL_RAW */
};

typedef struct tpu_context tpu_context;
typedef struct {
  uint32_t n, c, h, w;
} tpu_shape;

/* U16 and I16 store low then high byte planes; I32 stores four byte planes
 * (used for TPU_PS32_START and TPU_PS32_MIDDLE partial sums). */
typedef enum { TPU_U8, TPU_I8, TPU_BF16, TPU_U16, TPU_I16, TPU_I32 } tpu_dtype;

/* Context-bound local tensor handle, valid for a single batch. */
typedef struct {
  const tpu_context *owner;
  uint64_t generation;
  uint32_t index;
} tpu_tensor;

/* Exclusively owned, contiguous, DMA-visible buffer (or subrange passed to
 * the cache callback). */
typedef struct {
  void *cpu;
  uint64_t bus;
  size_t bytes;
} tpu_buffer;

/* Bus address window reachable by TDMA/TIU (system DRAM). */
typedef struct {
  uint64_t base, bytes;
} tpu_window;

typedef enum { TPU_CLEAN, TPU_CLEAN_INVALIDATE, TPU_INVALIDATE } tpu_cache_op;

typedef struct {
  void *user;
  /* Acquire exclusive TPU ownership, enable clocks, reset engines, and ensure
   * CPU TPU interrupts are masked. The engines may be left as the last job left
   * them instead of being reset. After each reset, here or in recover, call
   * tpu_clear_bases(). */
  bool (*prepare)(void *user);
  void (*release)(void *user); /* re-mask any interrupt unmasked by arm */
  /* Called by tpu_recover after TDMA drains: pulse resets with clocks active;
   * return true if the engines are ready for subsequent jobs. */
  bool (*recover)(void *user);
  uint32_t (*read32)(void *user, uintptr_t physical);
  void (*write32)(void *user, uintptr_t physical, uint32_t value);
  void (*barrier)(void *user); /* full compiler, memory, and I/O barrier */
  /* Perform cache maintenance over whole lines covering range and complete
   * synchronization (e.g. th.sync.s on C906) before returning. */
  void (*cache)(void *user, tpu_cache_op operation, const tpu_buffer *range);
  uint32_t (*ticks)(void *user); /* monotonic counter modulo 2^32 */
  void (*idle)(void *user);      /* optional hook invoked between polls */
  /* Optional: called just before starting a group with TDMA commands or an
   * inline copy, when both engines are idle and prior events are acknowledged
   * (TDMA IRQ line low). A port may unmask the TDMA interrupt here; because
   * the line stays high until polling acknowledges the event, the ISR must
   * re-mask it. Completion detection always uses polling. */
  void (*arm)(void *user);
  /* Optional: called on fault and before releasing ownership so a port can
   * silence its TDMA interrupt immediately. */
  void (*disarm)(void *user);
} tpu_platform;

typedef struct {
  tpu_platform port;
  tpu_buffer data, tdma, tiu;
  tpu_window dram; /* enclosing bus window for all buffers */
  size_t cache_line;
  uint32_t flags, poll_limit;
  uint32_t group_limit; /* max commands per engine per group; 0 for 65535 */
  /* Max status reads in tpu_recover while draining TDMA; 0 uses poll_limit.
   * Must be at least TPU_DRAIN_READS. */
  uint32_t drain_limit;
} tpu_config;

/* Consecutive idle status reads required by tpu_drain(). */
#define TPU_DRAIN_READS 64u

typedef struct {
  uint32_t raw, after_ack, dma_id, tiu_snapshot, tiu_last;
  uint32_t d_ctrl, d_base, d_irq, d_sync, t_ctrl, t_high, t_aux;
  uint32_t d_status;    /* D+0x0EC sampled at fault, updated during recovery */
  uint32_t drain_polls; /* status reads taken by the last recovery drain */
  uint32_t armed;       /* D+0x008 when armed if the ignored bit was set */
  uint32_t group;       /* last completed or faulted group index */
  uint32_t groups;      /* total groups in the job */
} tpu_diagnostics;

typedef enum { TPU_IDLE, TPU_BUILDING, TPU_RUNNING, TPU_FAULT } tpu_state;

/* Private bookkeeping, visible only to allow static allocation. */
typedef struct {
  tpu_shape shape;
  tpu_dtype dtype;
  uint32_t offset, n_stride, c_stride, h_stride, w_stride;
  uint32_t plane_stride, bytes;
  uint32_t cols;  /* matrix columns, or 0 for a tensor */
  bool packed;    /* C stride unrounded (tpu_alloc_packed) */
  uint32_t root;  /* the handle that owns this storage */
  uint8_t ready;  /* root only: bitmask of initialized byte planes (0..0xf) */
  uint32_t group; /* root only: the group of the IDs below */
  uint32_t dma_read, dma_write, tiu_read, tiu_write;
} tpu_view;

typedef struct {
  uint64_t start, end; /* bus addresses, end exclusive */
} tpu_range;

typedef struct {
  uint32_t nd, nt;                /* commands per engine */
  size_t tdma_offset, tiu_offset; /* list positions in the command buffers */
} tpu_group;

struct tpu_context {
  tpu_config config;
  tpu_state state;
  tpu_diagnostics diag;
  uint64_t generation;
  uint32_t count, local_end;
  uint32_t ngroups, nd, nt;    /* batch: groups and commands */
  uint32_t dma_wait, tiu_wait; /* last waits in the open group */
  uint32_t nreads, nwrites;    /* DDR ranges the batch reads, writes */
  uint32_t running;            /* the group in flight */
  bool dma_pending, pio;       /* EOD outstanding; inline copy job */
  bool gapped;                 /* a DDR write skips whole cache lines */
  uint32_t start_tick, timeout_ticks;
  tpu_group groups[TPU_MAX_GROUPS];
  tpu_range reads[TPU_MAX_RANGES], writes[TPU_MAX_RANGES];
  uint32_t inline_words[16]; /* the command of the last inline copy */
  tpu_view tensors[TPU_MAX_TENSORS];
};

/* Initialize once on fresh storage. tpu_begin() also discards an unsubmitted
 * batch. Do not copy, modify, or reinitialize a live context; serialize all
 * callers. */
int tpu_init(tpu_context *ctx, const tpu_config *config);
int tpu_begin(tpu_context *ctx);
int tpu_alloc(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
              tpu_tensor *out);
int tpu_local_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                 uint32_t offset, tpu_tensor *out);
/* Create an alternate dtype view over src's storage with the same shape and
 * strides (for example, an I8 view over an I32 partial-sum buffer). */
int tpu_alias(tpu_context *ctx, tpu_tensor src, tpu_dtype dtype,
              tpu_tensor *out);

/* Packed local tensor: each channel's H x W block immediately follows the
 * previous channel on the same lane without 16-byte padding (unrounded C
 * stride). Used for convolution weights and biases; load and store work as
 * usual, while other compute commands reject it. */
int tpu_packed_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                  uint32_t offset, tpu_tensor *out);
int tpu_alloc_packed(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                     tpu_tensor *out);

/* rows x cols matrix in local memory: one row per batch, columns split into
 * tiles of `tile` elements across channels (0 selects 16 bytes per tile, or
 * `cols` if shorter). */
int tpu_matrix_at(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                  uint32_t cols, uint32_t tile, uint32_t offset,
                  tpu_tensor *out);
int tpu_alloc_matrix(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                     uint32_t cols, uint32_t tile, tpu_tensor *out);

/* Global offsets are byte offsets within config.data and pitches are byte
 * strides. Global tensors use packed NCHW layout unless explicit strides are
 * supplied; multi-plane dtypes (U16, I16, I32) place successive byte planes
 * N batch strides apart. Matrices transfer with row stride `pitch`. */
typedef struct {
  uint32_t n, c, h; /* byte strides of batches, channels and rows */
} tpu_strides;

int tpu_memcpy(tpu_context *ctx, size_t dst, size_t src, uint32_t bytes);
int tpu_memcpy_2d(tpu_context *ctx, size_t dst, uint32_t dst_pitch, size_t src,
                  uint32_t src_pitch, uint32_t width, uint32_t rows);
int tpu_load(tpu_context *ctx, tpu_tensor dst, size_t src);
int tpu_store(tpu_context *ctx, size_t dst, tpu_tensor src);
int tpu_load_strided(tpu_context *ctx, tpu_tensor dst, size_t src,
                     const tpu_strides *strides);
int tpu_store_strided(tpu_context *ctx, size_t dst, const tpu_strides *strides,
                      tpu_tensor src);
int tpu_load_matrix(tpu_context *ctx, tpu_tensor dst, size_t src,
                    uint32_t pitch);
int tpu_store_matrix(tpu_context *ctx, size_t dst, uint32_t pitch,
                     tpu_tensor src);
int tpu_fill(tpu_context *ctx, tpu_tensor dst, uint32_t bits);
int tpu_fill_global(tpu_context *ctx, size_t dst, tpu_dtype dtype,
                    tpu_shape shape, uint32_t bits);
/* Global (dst.c, dst.n, dst.h, dst.w) -> local (dst.n, dst.c, dst.h, dst.w). */
int tpu_transpose(tpu_context *ctx, tpu_tensor dst, size_t src);

/* Output options for multiply, MAC, matrix multiply, convolution, and average
 * pooling. Zero-initialize for defaults. */
typedef enum {
  TPU_PS32_OFF = 0,    /* single unsplit command */
  TPU_PS32_FINISH = 1, /* add I32 partial sum in dst, then scale */
  TPU_PS32_START = 2,  /* write I32 partial sum */
  TPU_PS32_MIDDLE = 3  /* accumulate into I32 partial sum */
} tpu_ps32;

typedef struct {
  uint32_t shift; /* integer result right shift, 0..31 */
  bool relu;      /* clamp negative results to zero */
  bool has_bias;  /* add bias: packed I16 (1, OC, 1, 1) for convolution,
                     1 x N I16 matrix for matmul, or 1 x N I32 matrix in
                     per-channel mode */
  tpu_tensor bias;
  tpu_ps32 ps32;
  /* Per-channel quantization (opt_chl_quan), matrix multiply only: computes
   * ((S + B) * M) / 2^31 rounded half toward +inf, then shifts right rounding
   * half away from zero, saturates, and applies ReLU. M is `multiplier` as
   * signed Q31 (0x80000000 = -1). Rejected when per_channel is false or on
   * convolutions because hardware ignores quan_m in those cases. */
  uint32_t multiplier;
  bool per_channel;
} tpu_output;

int tpu_vector_copy(tpu_context *ctx, tpu_tensor dst, tpu_tensor src);
int tpu_vector_mul_const(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                         uint32_t bits);
int tpu_vector_add(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_sub(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_mul(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_mac(tpu_context *ctx, tpu_tensor acc, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_min(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_max(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
/* I16 data with I8 shift counts (typically -16..16): positive shifts left,
 * negative shifts right. I8 data is rejected because it stalls the TIU on
 * SG2002 silicon. */
int tpu_vector_shift(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                     tpu_tensor counts);
int tpu_vector_lookup(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                      tpu_tensor table);
int tpu_vector_and(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_or(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b);
int tpu_vector_xor(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b);
int tpu_vector_ge(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b);
int tpu_vector_mul_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                      tpu_tensor b, const tpu_output *output);
int tpu_vector_mul_const_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                            uint32_t bits, const tpu_output *output);
int tpu_vector_mac_ex(tpu_context *ctx, tpu_tensor acc, tpu_tensor a,
                      tpu_tensor b, const tpu_output *output);

/* dst = a * b. Matrices come from tpu_alloc_matrix / tpu_matrix_at or
 * (rows, 1, 1, cols) single-tile tensors. The result uses b's tile width;
 * a's tiles run along K and may differ, except a single-tile left matrix must
 * fill its tile width (trailing unused columns fail on SG2002 silicon). */
int tpu_matmul_i8(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b);
int tpu_matmul_bf16(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                    tpu_tensor b);
int tpu_matmul_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b,
                  const tpu_output *output);

typedef struct {
  uint32_t kh, kw, step_y, step_x, dilation_y, dilation_x;
  uint32_t top, bottom, left, right;
} tpu_conv_params;

/* Weights are packed (tpu_alloc_packed) with shape (1, OC, KH * KW, IC) for
 * standard convolution or (1, C, KH, KW) for depthwise convolution; aligned
 * weights are accepted only when the aligned and packed layouts coincide
 * (OC <= 8 or 16-byte-multiple channel size). Partial sums apply only to
 * standard I8/U8 convolutions (depthwise TPU_PS32_FINISH stalls the TIU).
 * Per-channel quantization is rejected (see tpu_output). */
int tpu_conv1d(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
               tpu_tensor weights, const tpu_conv_params *params);
int tpu_conv1d_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                  tpu_tensor weights, const tpu_conv_params *params,
                  const tpu_output *output);
int tpu_conv2d(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
               tpu_tensor weights, const tpu_conv_params *params);
int tpu_depthwise_conv(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                       tpu_tensor weights, const tpu_conv_params *params);
int tpu_conv2d_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                  tpu_tensor weights, const tpu_conv_params *params,
                  const tpu_output *output);
int tpu_depthwise_conv_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                          tpu_tensor weights, const tpu_conv_params *params,
                          const tpu_output *output);

/* Pooling windows: kh x kw, steps 1..31, padding 0..15 per side. */
typedef struct {
  uint32_t kh, kw, step_y, step_x;
  uint32_t top, bottom, left, right;
} tpu_pool_params;

int tpu_pool_max(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params);
int tpu_pool_min(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params);
/* Window sum times multiplier (raw U8, I8, or BF16 bits), then output. */
int tpu_pool_avg(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params, uint32_t multiplier,
                 const tpu_output *output);

/* Submitting a batch transfers ownership of its DDR ranges and descriptor
 * buffers to the device until tpu_poll() or tpu_wait() completes. Ownership of
 * what the batch writes extends to whole cache lines: until then the CPU must
 * not write any byte of a line (config.cache_line) that a DDR write touches,
 * even beside the written bytes, or either side's data may be lost. Lines
 * between the rows of a strided write that no row touches stay the CPU's.
 * tpu_poll() checks once and returns TPU_EBUSY while running; tpu_wait() polls
 * until completion. After TPU_FAULT, keep all buffers reserved until
 * tpu_recover() succeeds.
 *
 * tpu_recover() resets the engines only after tpu_drain() succeeds (bounded by
 * drain_limit; recorded in diag.d_status and diag.drain_polls), because
 * resetting during active DMA can hang the SoC bus. If draining fails,
 * tpu_recover() returns TPU_EIO without pulsing resets; retry later or
 * perform a chip reset. */
int tpu_submit(tpu_context *ctx, uint32_t timeout_ticks);
/* Run the last batch again without rebuilding it, on whatever its DDR inputs
 * hold now. It must have finished, or been recovered after a fault, with
 * neither tpu_begin() nor an inline copy since (TPU_ESTATE). If the batch does
 * not start, it can be resubmitted again. */
int tpu_resubmit(tpu_context *ctx, uint32_t timeout_ticks);
int tpu_poll(tpu_context *ctx);
int tpu_wait(tpu_context *ctx);
int tpu_recover(tpu_context *ctx);

/* Drain TDMA prior to resetting the engines (also callable by a platform port
 * when reclaiming SRAM): clears D_CTRL.ENABLE and polls D+0x0EC until
 * TPU_DRAIN_READS consecutive idle readings occur, calling port->idle between
 * reads. Returns the number of reads taken, or 0 if TDMA did not drain within
 * `limit` reads (in which case do not reset the engines). If `status` is
 * non-NULL, stores the last read status word. */
uint32_t tpu_drain(const tpu_platform *port, uint32_t limit, uint32_t *status);

/* Zero the TDMA array base registers, which are added to the DDR addresses in
 * descriptors, so that those are bus addresses. Jobs do not touch them: a
 * platform port calls this after every reset of the engines, with clocks on. */
void tpu_clear_bases(const tpu_platform *port);

/* Inline (PIO) DDR-to-DDR copy jobs starting from TPU_IDLE (followed by
 * tpu_poll or tpu_wait). Offsets are within config.data. */
int tpu_pio_copy(tpu_context *ctx, size_t dst, size_t src, uint32_t bytes,
                 uint32_t timeout_ticks);
int tpu_pio_copy_2d(tpu_context *ctx, size_t dst, uint32_t dst_pitch,
                    size_t src, uint32_t src_pitch, uint32_t width,
                    uint32_t rows, uint32_t timeout_ticks);

#ifdef __cplusplus
}
#endif
#endif /* MUCORE_CHIP_SG2002_TPU_TPU_H_ */

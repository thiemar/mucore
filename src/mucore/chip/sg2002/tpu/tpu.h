/*
 * SG2002 TPU driver: the tensor DMA engine (TDMA) and the tensor instruction
 * unit (TIU), bare metal, driven from one CPU.
 *
 * A batch of TDMA and TIU commands is built in caller-supplied, DMA-visible
 * buffers and then runs as one job of one or more descriptor groups.  The
 * platform callbacks (tpu_platform) own ownership, clocks, resets, register
 * access, barriers, cache maintenance and time.  The driver allocates nothing
 * and uses no floating point; like any C code it may call memcpy and memset
 * for structure copies.
 *
 * Every encoding the driver emits has run on SG2002 silicon, and what
 * silicon got wrong is refused: README.md lists what the LicheeRV Nano's
 * suite has confirmed.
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

/* U16 and I16 hold a low byte plane then a high one, I32 four planes (the
 * 32-bit partial sums of TPU_PS32_START and TPU_PS32_MIDDLE). */
typedef enum { TPU_U8, TPU_I8, TPU_BF16, TPU_U16, TPU_I16, TPU_I32 } tpu_dtype;

/* A context-bound handle, valid for one batch only. */
typedef struct {
  const tpu_context *owner;
  uint64_t generation;
  uint32_t index;
} tpu_tensor;

/* A whole, exclusively owned, contiguous, device-visible allocation, or a
 * range of one handed to the cache callback. */
typedef struct {
  void *cpu;
  uint64_t bus;
  size_t bytes;
} tpu_buffer;

/* A bus address window that the engines can reach: the board's DRAM. */
typedef struct {
  uint64_t base, bytes;
} tpu_window;

typedef enum { TPU_CLEAN, TPU_CLEAN_INVALIDATE, TPU_INVALIDATE } tpu_cache_op;

typedef struct {
  void *user;
  /* Exclusive, clocked, reset and with the CPU's TPU interrupts masked. */
  bool (*prepare)(void *user);
  void (*release)(void *user); /* masks again anything arm unmasked */
  /* Called by tpu_recover once the TDMA has drained: reset the engines with
   * clocks live; true once they are ready for the next job. */
  bool (*recover)(void *user);
  uint32_t (*read32)(void *user, uintptr_t physical);
  void (*write32)(void *user, uintptr_t physical, uint32_t value);
  void (*barrier)(void *user); /* full compiler, memory and I/O barrier */
  /* Maintain whole cache lines covering range, and finish the maintenance
   * (on the C906 with th.sync.s) before returning. */
  void (*cache)(void *user, tpu_cache_op operation, const tpu_buffer *range);
  uint32_t (*ticks)(void *user); /* monotonic modulo 2^32 */
  void (*idle)(void *user);      /* optional: tpu_wait calls it between polls */
  /* Optional: called as each group or inline copy is about to start, with
   * both engines stopped and their events acknowledged, so the TDMA's
   * interrupt line is low.  A port may unmask the TDMA's interrupt here for
   * that group's end.  The line then stays high until a poll acknowledges
   * the event, so its handler must mask the interrupt again; the driver
   * learns of completion only by polling. */
  void (*arm)(void *user);
} tpu_platform;

typedef struct {
  tpu_platform port;
  tpu_buffer data, tdma, tiu;
  tpu_window dram; /* every buffer lies inside it */
  size_t cache_line;
  uint32_t flags, poll_limit;
  uint32_t group_limit; /* commands per engine and group; 0 for 65535 */
  /* Status reads recovery may spend waiting for the TDMA to drain; 0 for
   * poll_limit.  At least TPU_DRAIN_READS. */
  uint32_t drain_limit;
} tpu_config;

/* Quiet status reads in a row that tpu_drain takes as drained. */
#define TPU_DRAIN_READS 64u

typedef struct {
  uint32_t raw, after_ack, dma_id, tiu_snapshot, tiu_last;
  uint32_t d_ctrl, d_base, d_irq, d_sync, t_ctrl, t_high, t_aux;
  uint32_t d_status;    /* D+0x0EC at the fault, then at recovery's last look */
  uint32_t drain_polls; /* status reads in recovery's last drain */
  uint32_t armed;  /* D+0x008 when armed, if it held the ignored shape bit */
  uint32_t group;  /* the group that completed last or faulted */
  uint32_t groups; /* groups in the job */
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
  bool ready;     /* root only: a producer has been appended */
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
  uint32_t start_tick, timeout_ticks;
  tpu_group groups[TPU_MAX_GROUPS];
  tpu_range reads[TPU_MAX_RANGES], writes[TPU_MAX_RANGES];
  tpu_view tensors[TPU_MAX_TENSORS];
};

/* Initialize once on fresh storage.  Begin also discards an unsubmitted
 * batch.  Never copy, modify or reinitialize a live context.  Serialize all
 * callers. */
int tpu_init(tpu_context *ctx, const tpu_config *config);
int tpu_begin(tpu_context *ctx);
int tpu_alloc(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
              tpu_tensor *out);
int tpu_local_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                 uint32_t offset, tpu_tensor *out);
/* A second handle on src's storage, read as dtype with src's shape and
 * strides: an I8 view of an I32 partial sum, for instance. */
int tpu_alias(tpu_context *ctx, tpu_tensor src, tpu_dtype dtype,
              tpu_tensor *out);

/* A packed tensor: each channel's H x W elements follow the last channel
 * on its lane without rounding up to 16 bytes (an unrounded C stride).
 * Convolutions read their weights and bias packed.  Load and store it as
 * any tensor; only a convolution, as its weights or bias, accepts it. */
int tpu_packed_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                  uint32_t offset, tpu_tensor *out);
int tpu_alloc_packed(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                     tpu_tensor *out);

/* A rows x cols matrix in local memory: one row per batch, its columns in
 * tiles of `tile` elements on consecutive channels (0: 16 bytes per tile,
 * or the whole row when that is shorter). */
int tpu_matrix_at(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                  uint32_t cols, uint32_t tile, uint32_t offset,
                  tpu_tensor *out);
int tpu_alloc_matrix(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                     uint32_t cols, uint32_t tile, tpu_tensor *out);

/* Global addresses are byte offsets into config.data and pitches are byte
 * strides.  Global tensors are packed NCHW unless strides are given, and a
 * U16, I16 or I32 tensor's planes follow one another N batch strides apart.
 * A matrix moves with its rows `pitch` bytes apart (packed for load/store). */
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

/* Result handling for multiply, multiply-accumulate, matrix multiply,
 * convolution and average pooling.  Zero-initialize for the defaults. */
typedef enum {
  TPU_PS32_OFF = 0,    /* one unsplit command */
  TPU_PS32_FINISH = 1, /* add the I32 partial sum in dst, then scale */
  TPU_PS32_START = 2,  /* write an I32 partial sum */
  TPU_PS32_MIDDLE = 3  /* add to the I32 partial sum */
} tpu_ps32;

typedef struct {
  uint32_t shift; /* integer result right shift, 0 to 31 */
  bool relu;      /* clamp negative results to zero */
  bool has_bias;  /* add bias, an I16 tensor: (1, OC, 1, 1) and packed for
                     a convolution, a 1 x N matrix for a matrix multiply; in
                     channel mode an I32 1 x N matrix */
  tpu_tensor bias;
  tpu_ps32 ps32;
  /* Channel mode (opt_chl_quan), matrix multiply only: with the sum S and
   * the bias B, the result is ((S + B) x M) / 2^31 rounded half up, then
   * shifted right rounding half away from zero, saturated, then ReLU.  M is
   * `multiplier`, a signed Q31 value (0x80000000 is -1).  Silicon showed
   * this rule exactly; without per_channel it ignored the multiplier, so
   * the driver refuses one.  A convolution in channel mode left M unused,
   * so convolutions refuse it. */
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
/* I16 data, I8 counts (the SDK keeps them within -16 to 16): positive
 * counts shift left, negative right.  I8 data is refused: on silicon it
 * stalled the TIU until reset. */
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

/* dst = a x b.  Matrices come from tpu_alloc_matrix or tpu_matrix_at, or are
 * (rows, 1, 1, cols) tensors (one tile a row).  The result's tiles are the
 * right matrix's; the left's run along K and may be another width, but a
 * left matrix of one tile must fill it (silicon got spare columns wrong).
 * With tensor loads, a (rows, 1, 1, cols) matrix is row-major in DDR. */
int tpu_matmul_i8(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b);
int tpu_matmul_bf16(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                    tpu_tensor b);
int tpu_matmul_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b,
                  const tpu_output *output);

typedef struct {
  uint32_t kh, kw, step_y, step_x, dilation_y, dilation_x;
  uint32_t top, bottom, left, right;
} tpu_conv_params;

/* Weights are (1, OC, KH x KW, IC), or (1, C, KH, KW) for a depthwise
 * convolution, and packed (tpu_alloc_packed): aligned weights are accepted
 * only where the layouts agree, with at most eight output channels or
 * channels of whole 16-byte blocks.  Partial sums are for I8 and U8
 * ordinary convolutions: a depthwise finish stalled the TIU on silicon.
 * Channel mode is refused (see tpu_output). */
int tpu_conv1d(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
               tpu_tensor weights, const tpu_conv_params *params);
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

/* Pooling windows: kh x kw, steps 1 to 31, padding 0 to 15 per side. */
typedef struct {
  uint32_t kh, kw, step_y, step_x;
  uint32_t top, bottom, left, right;
} tpu_pool_params;

int tpu_pool_max(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params);
int tpu_pool_min(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params);
/* The window sum times multiplier (raw I8 or BF16 bits), then output. */
int tpu_pool_avg(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params, uint32_t multiplier,
                 const tpu_output *output);

/* A successful submit hands the batch's DDR ranges and command lists to the
 * device until poll or wait succeeds.  Poll checks once and returns
 * TPU_EBUSY while the job runs; wait polls until it ends.  On TPU_FAULT keep
 * every resource reserved until recovery succeeds.
 *
 * Recovery resets the engines only once the TDMA has drained (tpu_drain,
 * bounded by drain_limit; diag.d_status, diag.drain_polls).  A reset with a
 * transfer under way can hang the whole chip.  If the TDMA does not drain,
 * recovery returns TPU_EIO and touches nothing more: call it again later, or
 * recover the platform (a chip reset). */
int tpu_submit(tpu_context *ctx, uint32_t timeout_ticks);
int tpu_poll(tpu_context *ctx);
int tpu_wait(tpu_context *ctx);
int tpu_recover(tpu_context *ctx);

/* What recovery does before a reset, for a port that must stop the engines
 * itself (to take back the SRAM, say): asks the TDMA to stop and waits until
 * its status word (D+0x0EC) has read quiet TPU_DRAIN_READS times in a row,
 * calling the port's idle hook between reads.  Returns the reads it took, or
 * 0 if it did not drain within limit reads: then do not reset the engines.
 * status, if not NULL, receives the last word read. */
uint32_t tpu_drain(const tpu_platform *port, uint32_t limit, uint32_t *status);

/* Inline (PIO) DDR-to-DDR copies, each its own job: from TPU_IDLE, then poll
 * or wait.  Offsets are into config.data. */
int tpu_pio_copy(tpu_context *ctx, size_t dst, size_t src, uint32_t bytes,
                 uint32_t timeout_ticks);
int tpu_pio_copy_2d(tpu_context *ctx, size_t dst, uint32_t dst_pitch,
                    size_t src, uint32_t src_pitch, uint32_t width,
                    uint32_t rows, uint32_t timeout_ticks);

#ifdef __cplusplus
}
#endif
#endif /* MUCORE_CHIP_SG2002_TPU_TPU_H_ */

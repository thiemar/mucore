/* Internal TPU driver definitions: descriptor fields and cross-file helpers. */
#ifndef MUCORE_CHIP_SG2002_TPU_TPU_INTERNAL_H_
#define MUCORE_CHIP_SG2002_TPU_TPU_INTERNAL_H_

#include "tpu.h"

/* TDMA descriptor, logical word 0. */
#define TDMA_VLD (1u << 0)
#define TDMA_EOD (1u << 2)
#define TDMA_INTP_EN (1u << 3)
#define TDMA_BAR_EN (1u << 4)
#define TDMA_DIR_MASK (3u << 6)
#define TDMA_DIR_LOAD (0u << 6)   /* global to local */
#define TDMA_DIR_STORE (1u << 6)  /* local to global */
#define TDMA_DIR_MOVE (2u << 6)   /* global to global */
#define TDMA_TRANS_FMT (1u << 10) /* general byte mode */
#define TDMA_ID_SHIFT 16u
#define TDMA_END (TDMA_EOD | TDMA_INTP_EN) /* on a group's last command */
#define TDMA_CONTROL (TDMA_VLD | TDMA_END | TDMA_BAR_EN)
/* Word 1. */
#define TDMA_SPEC_COPY 0u
#define TDMA_SPEC_SWAP_NC 1u
#define TDMA_SPEC_FILL 4u
#define TDMA_DST_FMT(f) ((uint32_t)(f) << 3)
#define TDMA_SRC_FMT(f) ((uint32_t)(f) << 5)
#define TDMA_FMT_BYTE 1u
#define TDMA_FMT_BF16 2u
#define TDMA_DST_IS_BF16(word) (((word) >> 3 & 3u) == TDMA_FMT_BF16)
#define TDMA_MATRIX (1u << 8) /* sys_dtype */
#define TDMA_INT8_SIGN (1u << 13)
#define TDMA_WAIT_SHIFT 16u
#define TDMA_COMMAND_BYTES 64u

/* TIU descriptor, logical word 0. */
#define TIU_CMD_EN (1u << 0)
#define TIU_CMD_END (1u << 1)
#define TIU_CMD_ID_EN (1u << 2)
#define TIU_CMD_INTR_EN (1u << 4)
/* On a group's last command. */
#define TIU_END (TIU_CMD_END | TIU_CMD_INTR_EN)
#define TIU_TYPE(t) ((uint32_t)(t) << 5)
#define TIU_EU(u) ((uint32_t)(u) << 9)
#define TIU_OPERANDS(n) ((uint32_t)(n) << 14)
#define TIU_RES_SHIFT(s) ((uint32_t)(s) << 16)
#define TIU_LEFT_SHIFT(s) ((uint32_t)(s) << 22)
#define TIU_LEFT_SHIFT_MASK (31u << 22)
#define TIU_SHIFT_TYP (1u << 27) /* arithmetic shift */
#define TIU_RSHIFT_TYP (1u << 28)
#define TIU_OPD_BF16 (1u << 30)
#define TIU_CHL_QUAN (1u << 31)
/* Word 3. */
#define TIU_RES0_SIGN (1u << 0)
#define TIU_OPD0_SIGN (1u << 1)
#define TIU_OPD1_SIGN (1u << 2)
#define TIU_OPD2_SIGN (1u << 3)
#define TIU_RES0_SINGLE (1u << 4) /* segment 1: one byte plane */
#define TIU_OPD0_SINGLE (1u << 6)
#define TIU_OPD1_SINGLE (1u << 8)
#define TIU_PS32(m) ((uint32_t)(m) << 11)
#define TIU_RELU (1u << 16)
#define TIU_RES_ADD (1u << 27)
/* Word 10: constant operands and stride modes (3: explicit). */
#define TIU_OPD1_CONST (1u << 17)
#define TIU_STRIDES(res, a, b, bias)                                         \
  (((uint32_t)(res) << 20) | ((uint32_t)(a) << 22) | ((uint32_t)(b) << 24) | \
   ((uint32_t)(bias) << 26))
#define TIU_COMMAND_BYTES 112u
#define TIU_CONTROL_BYTE 96u /* logical word 0 is wire word 24 */
#define TIU_TAIL_BYTES 128u  /* zeros after a group's list */
#define TIU_LIST_ALIGN 256u

/* Endpoint description for one side of a TDMA transfer (address, N/C/H/W
 * dimensions, and byte strides). Unused fields retain non-zero defaults. */
typedef struct {
  uint64_t addr;
  uint32_t n, c, h, w;
  uint32_t ns, cs, hs;
} tpui_endpoint;

/* Little-endian 32-bit descriptor access (all descriptor slots are 4-byte
 * aligned; emits a single sw or lw on RV64 without strict-aliasing UB). */
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
typedef uint32_t __attribute__((may_alias)) tpui_word;
static inline void tpui_put32(unsigned char *dst, uint32_t v) {
  *(tpui_word *)__builtin_assume_aligned(dst, 4) = v;
}
static inline uint32_t tpui_get32(const unsigned char *src) {
  return *(const tpui_word *)__builtin_assume_aligned(src, 4);
}
#else
static inline void tpui_put32(unsigned char *dst, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) dst[i] = (unsigned char)(v >> (8u * i));
}
static inline uint32_t tpui_get32(const unsigned char *src) {
  uint32_t v = 0;
  for (unsigned i = 0; i < 4; ++i) v |= (uint32_t)src[i] << (8u * i);
  return v;
}
#endif

int tpui_building(tpu_context *ctx);
bool tpui_overlaps(uint64_t a, uint64_t a_bytes, uint64_t b, uint64_t b_bytes);
uint32_t tpui_planes(tpu_dtype dtype);
uint8_t tpui_plane_mask(tpu_dtype dtype);
uint32_t tpui_element_bytes(tpu_dtype dtype);
int tpui_resolve(tpu_context *ctx, tpu_tensor handle, bool read,
                 tpu_view **view);
tpu_view *tpui_root(tpu_context *ctx, const tpu_view *view);
/* Validate a DDR range in config.data and return its bus address. */
int tpui_check_global(const tpu_context *ctx, size_t offset, uint64_t bytes,
                      uint32_t align, uint64_t *bus);
/* Validate a DDR range while building, rejecting reads overlapping prior batch
 * writes (TPU_EHAZARD) unless TPU_GLOBAL_RAW is set. */
int tpui_global(tpu_context *ctx, size_t offset, uint64_t bytes, uint32_t align,
                bool write, uint64_t *bus);
/* Record a DDR read or write range after appending a command. */
void tpui_record(tpu_context *ctx, uint64_t bus, uint64_t bytes, bool write);
void tpui_dma_words(uint32_t words[16], uint32_t control, uint32_t format,
                    const tpui_endpoint *dst, const tpui_endpoint *src,
                    uint16_t value);
/* Decode the DDR bytes a TDMA command writes into runs of `w` bytes, N x C x H
 * of them at the N, C and H byte strides. Runs less than a cache line apart are
 * merged: no whole line fits between them. False for a local destination. */
bool tpui_dma_writes(const uint32_t words[16], uint64_t line,
                     tpui_endpoint *runs);
/* Append a TDMA or TIU descriptor and update cross-engine synchronization
 * waits according to TPU_OVERLAP. */
int tpui_emit_dma(tpu_context *ctx, const uint32_t words[16], tpu_view *local,
                  bool writes_local);
int tpui_emit_tiu(tpu_context *ctx, const uint32_t logical[28],
                  tpu_view *const reads[3], tpu_view *write);
int tpui_finalize(tpu_context *ctx);

#endif /* MUCORE_CHIP_SG2002_TPU_TPU_INTERNAL_H_ */

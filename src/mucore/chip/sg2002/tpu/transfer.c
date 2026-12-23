/* SG2002 TDMA command encoding: DDR copies, tensor and matrix loads/stores,
 * fills, and N/C transpose. batch.c manages IDs, waits, valid, barrier, and
 * end-of-group flags. Base selector 0 is zero so global addresses are direct
 * bus addresses. */
#include "tpu_internal.h"

enum {
  DMA_BYTE = TDMA_DST_FMT(TDMA_FMT_BYTE) | TDMA_SRC_FMT(TDMA_FMT_BYTE),
  DMA_BF16 = TDMA_DST_FMT(TDMA_FMT_BF16) | TDMA_SRC_FMT(TDMA_FMT_BF16)
};

/* Unused shape and stride fields take non-zero defaults (including fill
 * sources and general byte mode). */
static tpui_endpoint unit(uint64_t addr) {
  const tpui_endpoint e = {addr, 1, 1, 1, 1, 1, 1, 1};
  return e;
}

void tpui_dma_words(uint32_t words[16], uint32_t control, uint32_t format,
                    const tpui_endpoint *dst, const tpui_endpoint *src,
                    uint16_t value) {
  words[0] = control;
  words[1] = format;
  words[2] = 0;
  words[3] = value;
  words[4] = (dst->cs << 16) | dst->hs;
  words[5] = dst->ns;
  words[6] = (src->cs << 16) | src->hs;
  words[7] = src->ns;
  words[8] = (src->c << 16) | dst->c;
  words[9] = (dst->h << 16) | dst->w;
  words[10] = (src->h << 16) | src->w;
  words[11] = (uint32_t)dst->addr;
  words[12] = (uint32_t)src->addr;
  words[13] = ((uint32_t)(src->addr >> 32) << 24) |
              ((uint32_t)(dst->addr >> 32) << 16) | src->n;
  words[14] = (dst->cs & UINT32_C(0xffff0000)) | (src->cs >> 16);
  words[15] = 0;
}

bool tpui_dma_writes(const uint32_t words[16], uint64_t line,
                     tpui_endpoint *runs) {
  if ((words[0] & TDMA_DIR_MASK) == TDMA_DIR_LOAD) return false;
  tpui_endpoint e =
      unit(((uint64_t)(words[13] >> 16 & 0xffu) << 32) | words[11]);
  if (words[0] & TDMA_TRANS_FMT) {
    e.w = words[7]; /* the length of a linear copy */
  } else {
    /* The source N counts batches for both sides, but matrix mode counts rows
     * in both N and C: take C, whose stride is the row pitch. */
    if (!(words[1] & TDMA_MATRIX)) e.n = words[13] & 0xffffu;
    e.c = words[8] & 0xffffu;
    e.h = words[9] >> 16;
    e.w = (words[9] & 0xffffu) * (TDMA_DST_IS_BF16(words[1]) ? 2u : 1u);
    e.ns = words[5];
    e.cs = (words[14] & UINT32_C(0xffff0000)) | (words[4] >> 16);
    e.hs = words[4] & 0xffffu;
    /* Writes with overlapping strides are rejected, so no stride is shorter
     * than the run before it. */
    if (e.h == 1u || e.hs - e.w < line) {
      e.w += (e.h - 1u) * e.hs;
      e.h = 1u;
      if (e.c == 1u || e.cs - e.w < line) {
        e.w += (e.c - 1u) * e.cs;
        e.c = 1u;
        if (e.n == 1u || e.ns - e.w < line) {
          e.w += (e.n - 1u) * e.ns;
          e.n = 1u;
        }
      }
    }
  }
  *runs = e;
  return true;
}

static int transfer(tpu_context *ctx, uint32_t control, uint32_t format,
                    const tpui_endpoint *dst, const tpui_endpoint *src,
                    uint16_t value, tpu_view *local, bool writes_local) {
  uint32_t words[16];
  tpui_dma_words(words, control, format, dst, src, value);
  return tpui_emit_dma(ctx, words, local, writes_local);
}

/* Final row ends after its payload; inter-row padding is included in the
 * enclosing span for bounds and overlap checks. */
static uint64_t rectangle_bytes(const tpui_endpoint *side) {
  return (uint64_t)(side->h - 1u) * side->hs + side->w;
}

static int move_bytes(tpu_context *ctx, size_t dst_offset, size_t src_offset,
                      tpui_endpoint dst, tpui_endpoint src, bool linear) {
  const uint64_t n_dst = linear ? src.ns : rectangle_bytes(&dst);
  const uint64_t n_src = linear ? src.ns : rectangle_bytes(&src);
  int rc = tpui_global(ctx, dst_offset, n_dst, 1, true, &dst.addr);
  if (rc != TPU_OK) return rc;
  rc = tpui_global(ctx, src_offset, n_src, 1, false, &src.addr);
  if (rc != TPU_OK) return rc;
  if (tpui_overlaps(dst.addr, n_dst, src.addr, n_src)) return TPU_EINVAL;
  rc = transfer(ctx, TDMA_DIR_MOVE | (linear ? TDMA_TRANS_FMT : 0u), DMA_BYTE,
                &dst, &src, 0, NULL, false);
  if (rc == TPU_OK) {
    tpui_record(ctx, src.addr, n_src, false);
    tpui_record(ctx, dst.addr, n_dst, true);
  }
  return rc;
}

int tpu_memcpy(tpu_context *ctx, size_t dst, size_t src, uint32_t bytes) {
  if (bytes == 0) return TPU_EINVAL;
  tpui_endpoint in = unit(0);
  in.ns = bytes; /* In general mode, only this field conveys length. */
  return move_bytes(ctx, dst, src, unit(0), in, true);
}

int tpu_memcpy_2d(tpu_context *ctx, size_t dst, uint32_t dst_pitch, size_t src,
                  uint32_t src_pitch, uint32_t width, uint32_t rows) {
  if (!width || !rows || src_pitch < width || dst_pitch < width)
    return TPU_EINVAL;
  if (rows > UINT16_MAX || src_pitch > UINT16_MAX || dst_pitch > UINT16_MAX)
    return TPU_ERANGE;
  /* Pitch bounds width; pitches and rows fit in 16 bits, so rows * pitch fits
   * in a 32-bit batch stride. */
  const tpui_endpoint in = {0, 1,        1, rows, width, rows * src_pitch,
                            1, src_pitch};
  const tpui_endpoint out = {0, 1,        1, rows, width, rows * dst_pitch,
                             1, dst_pitch};
  return move_bytes(ctx, dst, src, out, in, false);
}

static uint32_t formats(tpu_dtype type) {
  if (type == TPU_BF16) return DMA_BF16;
  const bool sign = type == TPU_I8 || type == TPU_I16 || type == TPU_I32;
  return DMA_BYTE | (sign ? TDMA_INT8_SIGN : 0u);
}

/* Validate a packed or strided global tensor; shape.n counts all byte planes.
 * Stores reject overlapping strides that would write any byte twice. */
static int global_tensor(tpu_context *ctx, tpui_endpoint *out, size_t offset,
                         tpu_shape shape, tpu_dtype type,
                         const tpu_strides *strides, bool write,
                         uint64_t *span) {
  const uint32_t eb = tpui_element_bytes(type);
  if (!shape.n || !shape.c || !shape.h || !shape.w) return TPU_EINVAL;
  if (shape.n > UINT16_MAX || shape.c > UINT16_MAX || shape.h > UINT16_MAX ||
      shape.w > UINT16_MAX / eb)
    return TPU_ERANGE;

  const uint64_t row = (uint64_t)shape.w * eb;
  uint64_t hs = row;
  uint64_t cs = (uint64_t)shape.h * hs;
  uint64_t ns = (uint64_t)shape.c * cs;
  if (strides) {
    hs = strides->h;
    cs = strides->c;
    ns = strides->n;
    if ((hs | cs | ns) & (eb - 1u)) return TPU_ERANGE;
  }
  const uint64_t channel = (uint64_t)(shape.h - 1u) * hs + row;
  const uint64_t batch = (uint64_t)(shape.c - 1u) * cs + channel;
  if (hs > UINT16_MAX || cs > UINT32_MAX || ns > UINT32_MAX) return TPU_ERANGE;
  if (write && ((shape.h > 1u && hs < row) || (shape.c > 1u && cs < channel) ||
                (shape.n > 1u && ns < batch)))
    return TPU_EINVAL;
  *span = (uint64_t)(shape.n - 1u) * ns + batch;
  out->n = shape.n;
  out->c = shape.c;
  out->h = shape.h;
  out->w = shape.w;
  out->ns = (uint32_t)ns;
  out->cs = (uint32_t)cs;
  out->hs = (uint32_t)hs;
  return tpui_global(ctx, offset, *span, eb, write, &out->addr);
}

static tpui_endpoint local_tensor(const tpu_view *view) {
  const tpu_shape s = view->shape;
  const tpui_endpoint e = {
      view->offset,   s.n,           s.c, s.h, s.w, view->n_stride,
      view->c_stride, view->h_stride};
  return e;
}

/* Matrix mode: global C and W encode rows and columns with C stride as row
 * pitch, local C and W encode column tiles, and source N is row count.
 * Multi-plane matrices (U16, I16, I32) transfer successive byte planes as
 * consecutive row blocks. */
static int matrix_copy(tpu_context *ctx, tpu_view *view, size_t offset,
                       uint32_t pitch, bool store) {
  const uint32_t eb = tpui_element_bytes(view->dtype);
  const uint32_t rows = view->shape.n * tpui_planes(view->dtype);
  const uint64_t row = (uint64_t)view->cols * eb;
  if (pitch < row) return TPU_EINVAL;
  if ((pitch & (eb - 1u)) != 0u || rows > UINT16_MAX || row > UINT16_MAX ||
      (uint64_t)rows * pitch > UINT32_MAX)
    return TPU_ERANGE;
  const uint64_t span = (uint64_t)(rows - 1u) * pitch + row;
  tpui_endpoint g = {0,          rows,         rows,  1u,
                     view->cols, rows * pitch, pitch, (uint32_t)row};
  int rc = tpui_global(ctx, offset, span, eb, store, &g.addr);
  if (rc != TPU_OK) return rc;
  tpui_endpoint l = local_tensor(view);
  l.n = rows;
  const uint32_t fmt = formats(view->dtype) | TDMA_MATRIX;
  if (store)
    rc = transfer(ctx, TDMA_DIR_STORE, fmt, &g, &l, 0, view, false);
  else
    rc = transfer(ctx, TDMA_DIR_LOAD, fmt, &l, &g, 0, view, true);
  if (rc != TPU_OK) return rc;
  tpui_record(ctx, g.addr, span, store);
  if (!store) tpui_root(ctx, view)->ready = tpui_plane_mask(view->dtype);
  return TPU_OK;
}

static int tensor_copy(tpu_context *ctx, tpu_tensor local, size_t offset,
                       bool store, bool transpose, const tpu_strides *strides) {
  tpu_view *view;
  int rc = tpui_resolve(ctx, local, store, &view);
  if (rc != TPU_OK) return rc;
  if (view->cols) {
    if (transpose || strides) return TPU_EINVAL;
    return matrix_copy(ctx, view, offset,
                       view->cols * tpui_element_bytes(view->dtype), store);
  }

  tpui_endpoint l = local_tensor(view);
  tpui_endpoint g;
  tpu_shape shape = view->shape;
  const uint32_t planes = tpui_planes(view->dtype);
  if (transpose && view->packed) return TPU_EINVAL;
  if (transpose) {
    /* Implicit destination N equals source C, so extra byte planes cannot be
     * folded into the transposed N dimension. */
    if (planes > 1u) return TPU_ENOTSUP;
    shape.n = l.c;
    shape.c = l.n;
  } else if (planes > 1u) {
    /* Both sides lay out successive byte planes N batch strides apart. */
    if (shape.n > UINT16_MAX / planes) return TPU_ERANGE;
    shape.n *= planes;
    l.n = shape.n;
  }
  uint64_t span;
  rc =
      global_tensor(ctx, &g, offset, shape, view->dtype, strides, store, &span);
  if (rc != TPU_OK) return rc;

  const uint32_t fmt = formats(view->dtype);
  if (store)
    rc = transfer(ctx, TDMA_DIR_STORE, fmt | TDMA_SPEC_COPY, &g, &l, 0, view,
                  false);
  else
    rc = transfer(ctx, TDMA_DIR_LOAD,
                  fmt | (transpose ? TDMA_SPEC_SWAP_NC : TDMA_SPEC_COPY), &l,
                  &g, 0, view, true);
  if (rc != TPU_OK) return rc;
  tpui_record(ctx, g.addr, span, store);
  if (!store) tpui_root(ctx, view)->ready = tpui_plane_mask(view->dtype);
  return TPU_OK;
}

int tpu_load(tpu_context *ctx, tpu_tensor dst, size_t src) {
  return tensor_copy(ctx, dst, src, false, false, NULL);
}

int tpu_store(tpu_context *ctx, size_t dst, tpu_tensor src) {
  return tensor_copy(ctx, src, dst, true, false, NULL);
}

int tpu_load_strided(tpu_context *ctx, tpu_tensor dst, size_t src,
                     const tpu_strides *strides) {
  if (!strides) return TPU_EINVAL;
  return tensor_copy(ctx, dst, src, false, false, strides);
}

int tpu_store_strided(tpu_context *ctx, size_t dst, const tpu_strides *strides,
                      tpu_tensor src) {
  if (!strides) return TPU_EINVAL;
  return tensor_copy(ctx, src, dst, true, false, strides);
}

int tpu_transpose(tpu_context *ctx, tpu_tensor dst, size_t src) {
  return tensor_copy(ctx, dst, src, false, true, NULL);
}

static int matrix_transfer(tpu_context *ctx, tpu_tensor handle, size_t offset,
                           uint32_t pitch, bool store) {
  tpu_view *view;
  int rc = tpui_resolve(ctx, handle, store, &view);
  if (rc != TPU_OK) return rc;
  if (!view->cols) return TPU_EINVAL;
  return matrix_copy(ctx, view, offset, pitch, store);
}

int tpu_load_matrix(tpu_context *ctx, tpu_tensor dst, size_t src,
                    uint32_t pitch) {
  return matrix_transfer(ctx, dst, src, pitch, false);
}

int tpu_store_matrix(tpu_context *ctx, size_t dst, uint32_t pitch,
                     tpu_tensor src) {
  return matrix_transfer(ctx, src, dst, pitch, true);
}

static int check_fill(tpu_dtype type, uint32_t bits) {
  if (tpui_planes(type) > 1u) return TPU_ENOTSUP;
  if (type != TPU_U8 && type != TPU_I8 && type != TPU_BF16) return TPU_EINVAL;
  return bits > (type == TPU_BF16 ? UINT16_MAX : UINT8_MAX) ? TPU_ERANGE
                                                            : TPU_OK;
}

static int fill(tpu_context *ctx, uint32_t direction, const tpui_endpoint *dst,
                tpu_dtype type, uint32_t bits, tpu_view *local) {
  tpui_endpoint src = unit(0);
  src.n = dst->n; /* wire format uses source N for both endpoints */
  return transfer(ctx, direction, formats(type) | TDMA_SPEC_FILL, dst, &src,
                  (uint16_t)bits, local, true);
}

int tpu_fill(tpu_context *ctx, tpu_tensor dst, uint32_t bits) {
  tpu_view *view;
  int rc = tpui_resolve(ctx, dst, false, &view);
  if (rc != TPU_OK) return rc;
  if (view->packed) return TPU_EINVAL;
  rc = check_fill(view->dtype, bits);
  if (rc != TPU_OK) return rc;
  const tpui_endpoint l = local_tensor(view);
  rc = fill(ctx, TDMA_DIR_LOAD, &l, view->dtype, bits, view);
  if (rc == TPU_OK) tpui_root(ctx, view)->ready = tpui_plane_mask(view->dtype);
  return rc;
}

int tpu_fill_global(tpu_context *ctx, size_t dst, tpu_dtype dtype,
                    tpu_shape shape, uint32_t bits) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  rc = check_fill(dtype, bits);
  if (rc != TPU_OK) return rc;
  tpui_endpoint g;
  uint64_t span;
  rc = global_tensor(ctx, &g, dst, shape, dtype, NULL, true, &span);
  if (rc != TPU_OK) return rc;
  rc = fill(ctx, TDMA_DIR_STORE, &g, dtype, bits, NULL);
  if (rc == TPU_OK) tpui_record(ctx, g.addr, span, true);
  return rc;
}

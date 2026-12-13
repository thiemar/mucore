/* SG2002 TIU commands.  Indices are logical word positions.  The scheduler
 * (batch.c) owns enables, IDs, waits, block tags, reordering and group ends. */
#include "tpu_internal.h"

enum tiu_class { CONVOLUTION = 0, WINDOW = 1, MATRIX = 2, ELEMENTWISE = 3 };

enum vector_op {
  V_MUL = 0,
  V_MAC = 1,
  V_ADD = 2,
  V_SUB = 3,
  V_MAX = 4,
  V_MIN = 5,
  V_SHIFT = 6,
  V_AND = 7,
  V_OR = 8,
  V_XOR = 9,
  V_COPY = 10,
  V_GE = 11,
  V_LOOKUP = 12
};

enum window_op { W_MAX = 0, W_AVG = 1, W_DEPTHWISE = 2, W_MIN = 3 };

/* Stride modes.  Vectors give every stride (3).  Convolution-like commands
 * give the result's and let the TIU derive the input's (0), the weights'
 * (1) and the bias's (2).  Matrix multiply derives all of them (0).  On
 * SG2002 silicon mode 0 read aligned tensors, and modes 1 and 2 packed ones
 * (tpu_alloc_packed).  Mode 2 read a packed bias whatever words 25-27 held,
 * and neither mode 0 nor mode 3 read an aligned one. */
#define EXPLICIT_STRIDES TIU_STRIDES(3u, 3u, 3u, 3u)
#define CONV_STRIDES TIU_STRIDES(3u, 0u, 1u, 2u)

/* Result options each command class accepts. */
enum {
  OUT_SHIFT = 1,
  OUT_RELU = 2,
  OUT_BIAS = 4,
  OUT_PS32 = 8,
  OUT_QUANT = 16
};

typedef struct {
  tpu_view *dst, *a, *b;
} operands;

static bool paired(tpu_dtype t) { return t == TPU_U16 || t == TPU_I16; }

static bool is_signed(tpu_dtype t) {
  return t == TPU_I8 || t == TPU_I16 || t == TPU_I32;
}

static bool same_shape(tpu_shape x, tpu_shape y) {
  return x.n == y.n && x.c == y.c && x.h == y.h && x.w == y.w;
}

static tpu_shape shape_of(uint32_t n, uint32_t c, uint32_t h, uint32_t w) {
  const tpu_shape s = {n, c, h, w};
  return s;
}

/* Local allocation checks storage.  Apply the TIU's narrower limits here. */
static int operand(tpu_context *ctx, tpu_tensor handle, bool read,
                   tpu_view **v) {
  int rc = tpui_resolve(ctx, handle, read, v);
  if (rc != TPU_OK) return rc;
  const tpu_view *x = *v;
  const tpu_shape s = x->shape;
  if (!s.n || s.n > 4095u || !s.c || s.c > 4095u || !s.h || s.h > 4063u ||
      !s.w || s.w > 4063u || x->offset >= TPU_LOCAL_BYTES ||
      x->n_stride > UINT16_MAX || x->c_stride > UINT16_MAX ||
      x->h_stride > UINT16_MAX || x->w_stride > UINT16_MAX ||
      x->plane_stride > UINT16_MAX)
    return TPU_ERANGE;
  return TPU_OK;
}

/* Operand b may be packed only where `weights` says it is a convolution's
 * weights. */
static int resolve(tpu_context *ctx, operands *op, bool accumulate,
                   tpu_tensor dst, tpu_tensor a, const tpu_tensor *b,
                   bool weights) {
  int rc = operand(ctx, dst, accumulate, &op->dst);
  if (rc != TPU_OK) return rc;
  rc = operand(ctx, a, true, &op->a);
  if (rc != TPU_OK) return rc;
  op->b = NULL;
  if (b) {
    rc = operand(ctx, *b, true, &op->b);
    if (rc != TPU_OK) return rc;
  }
  /* A packed tensor is only ever a convolution's weights or bias. */
  if (op->dst->packed || op->a->packed || (op->b && op->b->packed && !weights))
    return TPU_EINVAL;
  /* No command writes storage it reads as an operand. */
  const tpu_view *d = tpui_root(ctx, op->dst);
  if (d == tpui_root(ctx, op->a) || (op->b && d == tpui_root(ctx, op->b)))
    return TPU_EINVAL;
  return TPU_OK;
}

/* Keep the field table's unused stride, shift and sign defaults.  Every
 * address and shape field is replaced below. */
static void begin_command(uint32_t w[28], const operands *op, uint32_t kind,
                          uint32_t unit, bool immediate) {
  const tpu_dtype out = op->dst->dtype;
  const tpu_dtype a = op->a->dtype;
  const tpu_view *b = immediate ? op->a : op->b;
  w[0] = TIU_TYPE(kind) | TIU_EU(unit) | TIU_OPERANDS(b ? 2u : 1u) |
         TIU_LEFT_SHIFT(2u) | (is_signed(a) ? TIU_SHIFT_TYP : 0u) |
         TIU_RSHIFT_TYP | (a == TPU_BF16 ? TIU_OPD_BF16 : 0u);
  w[1] = 0;
  w[2] = 0;
  w[3] = (is_signed(out) ? TIU_RES0_SIGN : 0u) |
         (is_signed(a) ? TIU_OPD0_SIGN : 0u) |
         (!b || is_signed(b->dtype) ? TIU_OPD1_SIGN : 0u) | TIU_OPD2_SIGN |
         (paired(out) ? 0u : TIU_RES0_SINGLE) |
         (paired(a) ? 0u : TIU_OPD0_SINGLE) |
         (b && paired(b->dtype) ? 0u : TIU_OPD1_SINGLE);
  w[4] = 0;
  w[5] = 0;
  w[7] = (1u << 16) | (1u << 21); /* window steps of 1 */
  w[16] = 16u << 16;
  w[17] = 16;
  w[18] = (16u << 16) | 1u;
  w[19] = 16;
  w[20] = 16;
  w[21] = (16u << 16) | 1u;
  w[22] = (16u << 16) | 16u;
  w[23] = 0;
  w[24] = (16u << 16) | 1u;
  w[25] = (16u << 16) | 16u;
  w[26] = 1u << 16;
  w[27] = 16;
}

static void shapes(uint32_t w[28], tpu_shape out, tpu_shape a, tpu_shape b,
                   tpu_shape bias) {
  /* out.h, b.n and b.w each span two words.  Keep the window steps. */
  w[6] = out.n | (out.c << 12) | ((out.h & 255u) << 24);
  w[7] |= (out.h >> 8) | (out.w << 4);
  w[11] = a.n | (a.c << 12);
  w[12] = a.h | (a.w << 12) | ((b.n & 255u) << 24);
  w[13] = (b.n >> 8) | (b.c << 4) | (b.h << 16) | ((b.w & 15u) << 28);
  w[14] = (b.w >> 4) | (bias.n << 8) | (bias.c << 20);
  w[15] = bias.h | (bias.w << 12);
}

static void addresses(uint32_t w[28], uint32_t modes, uint32_t out, uint32_t a,
                      uint32_t b, uint32_t bias) {
  w[8] = out | ((a & 255u) << 24);
  w[9] = (a >> 8) | (b << 16);
  w[10] = bias | modes;
}

/* The B stride is only used for a second byte plane, or for the four planes
 * of a 32-bit partial sum. */
static uint32_t plane_step(const tpu_view *v) {
  return paired(v->dtype) ? v->plane_stride : 16u;
}

static void result_strides(uint32_t w[28], const tpu_view *dst) {
  w[16] = dst->n_stride << 16;
  w[17] = dst->c_stride | (dst->h_stride << 16);
  w[18] = dst->w_stride | (plane_step(dst) << 16);
}

static void vector_strides(uint32_t w[28], const operands *op) {
  const tpu_view *a = op->a;
  const tpu_view *b = op->b;
  result_strides(w, op->dst);
  w[19] = a->n_stride;
  w[20] = a->c_stride | (a->h_stride << 16);
  w[21] = a->w_stride | (plane_step(a) << 16);
  if (b) {
    w[22] = b->n_stride | (b->c_stride << 16);
    w[23] = b->h_stride;
    w[24] = b->w_stride | (plane_step(b) << 16);
  }
}

/* The result options a request uses, as OUT_ bits. */
static unsigned options(const tpu_output *o) {
  if (!o) return 0u;
  return (o->shift ? (unsigned)OUT_SHIFT : 0u) |
         (o->relu ? (unsigned)OUT_RELU : 0u) |
         (o->has_bias ? (unsigned)OUT_BIAS : 0u) |
         (o->ps32 != TPU_PS32_OFF ? (unsigned)OUT_PS32 : 0u) |
         (o->multiplier || o->per_channel ? (unsigned)OUT_QUANT : 0u);
}

static bool accumulates(const tpu_output *o) {
  return o && (o->ps32 == TPU_PS32_MIDDLE || o->ps32 == TPU_PS32_FINISH);
}

/* The destination type: `type` unsplit, I32 while a partial sum builds, and
 * at the finish a `type` alias of the I32 sum. */
static int result_type(tpu_context *ctx, const tpu_view *dst, tpu_dtype type,
                       const tpu_output *o) {
  const tpu_ps32 ps = o ? o->ps32 : TPU_PS32_OFF;
  if (ps == TPU_PS32_OFF) return dst->dtype == type ? TPU_OK : TPU_EINVAL;
  if (type == TPU_BF16 || tpui_planes(type) > 1u) return TPU_EINVAL;
  if (ps == TPU_PS32_FINISH)
    return dst->dtype == type && tpui_root(ctx, dst)->dtype == TPU_I32
               ? TPU_OK
               : TPU_EINVAL;
  return dst->dtype == TPU_I32 ? TPU_OK : TPU_EINVAL;
}

/* Apply the result options a command class allows.  The bias is operand
 * 2: I16 (a low byte plane, then a high one), or in channel mode I32 (four
 * planes).  On SG2002 silicon channel mode added an I32 bias to the sum
 * before the multiplier and read an I16 one as garbage (runs 24 and 25). */
static int output(tpu_context *ctx, uint32_t w[28], const tpu_output *o,
                  unsigned allowed, tpu_dtype input, const tpu_view *dst,
                  tpu_view **bias) {
  *bias = NULL;
  const unsigned used = options(o);
  if (!used) return TPU_OK;
  if (used & ~allowed) return TPU_EINVAL;
  if (o->shift > 31u || (unsigned)o->ps32 > 3u) return TPU_ERANGE;
  /* On SG2002 silicon a multiplier without opt_chl_quan left a matrix
   * product unscaled: refuse it rather than ignore it. */
  if (o->multiplier && !o->per_channel) return TPU_EINVAL;
  /* BF16 results take ReLU only: the shift, bias and channel mode's Q31
   * multiplier are integer steps. */
  if (input == TPU_BF16 && (o->shift || o->has_bias || o->per_channel))
    return TPU_EINVAL;
  /* While a partial sum builds: no bias, ReLU, shift or channel mode. */
  if ((o->ps32 == TPU_PS32_START || o->ps32 == TPU_PS32_MIDDLE) &&
      (o->shift || o->relu || o->has_bias || o->per_channel))
    return TPU_EINVAL;
  if (o->has_bias) {
    int rc = operand(ctx, o->bias, true, bias);
    if (rc != TPU_OK) return rc;
    const tpu_view *b = *bias;
    if (b->dtype != (o->per_channel ? TPU_I32 : TPU_I16) ||
        tpui_root(ctx, b) == tpui_root(ctx, dst))
      return TPU_EINVAL;
    w[0] = (w[0] & ~TIU_OPERANDS(3u)) | TIU_OPERANDS(3u);
    /* The bias's strides.  Convolutions (mode 2) and matrix multiply
     * (mode 0) derive them, so these only restate them. */
    w[25] = b->n_stride | (b->c_stride << 16);
    w[26] = b->h_stride | (b->w_stride << 16);
    w[27] = b->plane_stride;
  }
  w[0] = (w[0] & ~TIU_RES_SHIFT(63u)) | TIU_RES_SHIFT(o->shift);
  if (o->relu) w[3] |= TIU_RELU;
  w[3] |= TIU_PS32(o->ps32);
  if (o->ps32 != TPU_PS32_OFF) /* the sum's planes are its root's */
    w[18] = (w[18] & 0xffffu) | (tpui_root(ctx, dst)->plane_stride << 16);
  w[2] = o->multiplier;
  if (o->per_channel) w[0] |= TIU_CHL_QUAN;
  return TPU_OK;
}

/* A command that writes dst waits for every engine access to it, so dst
 * never needs listing as a read (MAC, partial sums). */
static int finish(tpu_context *ctx, const uint32_t w[28], tpu_view *r0,
                  tpu_view *r1, tpu_view *r2, tpu_view *dst) {
  tpu_view *const reads[3] = {r0, r1, r2};
  int rc = tpui_emit_tiu(ctx, w, reads, dst);
  if (rc == TPU_OK) tpui_root(ctx, dst)->ready = true;
  return rc;
}

static bool wide_result(tpu_dtype out, tpu_dtype input) {
  return (out == TPU_I16 && input == TPU_I8) ||
         (out == TPU_U16 && input == TPU_U8);
}

static bool vector_formats(enum vector_op unit, const operands *op) {
  const tpu_dtype a = op->a->dtype;
  const tpu_dtype out = op->dst->dtype;
  if (a == TPU_I32 || out == TPU_I32) return false;
  /* On SG2002 silicon I16 data shifted (positive counts left, negative
   * right) and I8 data stalled the TIU until reset.  U16 is untried.
   * Only I16 data is accepted. */
  if (unit == V_SHIFT)
    return a == TPU_I16 && out == a && op->b->dtype == TPU_I8;
  if (op->b && op->b->dtype != a) return false;
  if (unit == V_AND || unit == V_OR || unit == V_XOR)
    return a != TPU_BF16 && !paired(a) && out == a;
  if (a == TPU_BF16) return out == a;
  switch (unit) {
    case V_ADD:
    case V_SUB:
      return paired(a) && (out == a || wide_result(a, out));
    case V_MUL:
      return !paired(a) && (out == a || wide_result(out, a));
    case V_MAC:
      return wide_result(out, a);
    default:
      return !paired(a) && out == a;
  }
}

static int vector(tpu_context *ctx, enum vector_op unit, tpu_tensor dst,
                  tpu_tensor a, const tpu_tensor *b, uint32_t bits,
                  const tpu_output *o) {
  operands op;
  int rc = resolve(ctx, &op, unit == V_MAC, dst, a, b, false);
  if (rc != TPU_OK) return rc;
  const tpu_shape s = op.a->shape;
  const tpu_dtype type = op.a->dtype;
  const bool immediate = unit == V_MUL && !b;
  if (!same_shape(op.dst->shape, s) || !vector_formats(unit, &op))
    return TPU_EINVAL;
  if (unit == V_LOOKUP) {
    const tpu_shape table =
        type == TPU_BF16 ? shape_of(1, 8, 32, 8) : shape_of(1, 8, 16, 16);
    if (!same_shape(op.b->shape, table)) return TPU_EINVAL;
    if ((op.b->offset & 15u) != 0u) return TPU_ERANGE;
  } else if (op.b && !same_shape(op.b->shape, s)) {
    return TPU_EINVAL;
  }
  if (immediate) {
    if (bits > (type == TPU_BF16 ? UINT16_MAX : UINT8_MAX)) return TPU_ERANGE;
    if (type == TPU_I8 && (bits & 0x80u)) bits |= 0xff00u;
  }

  uint32_t w[28];
  begin_command(w, &op, ELEMENTWISE, unit, immediate);
  if (unit == V_SHIFT) w[0] &= ~TIU_RSHIFT_TYP;
  if (unit == V_MAC) {
    w[0] &= ~TIU_LEFT_SHIFT_MASK; /* no left shift of the accumulator */
    w[3] |= TIU_RES_ADD;
  }
  shapes(w, s, s, op.b ? op.b->shape : s, s);
  addresses(w, EXPLICIT_STRIDES | (immediate ? TIU_OPD1_CONST : 0u),
            op.dst->offset, op.a->offset, op.b ? op.b->offset : bits, 0);
  vector_strides(w, &op);
  /* On SG2002 silicon a product written to 16 bits came out raw: the
   * right shift and ReLU were ignored whatever the left shift, shift type,
   * result addition or segmentation fields held, while MAC applied both.
   * Refuse them rather than ignore them; MAC into a zeroed accumulator
   * (a product by 0 zeroes one) gives that result. */
  const bool raw = unit == V_MUL && paired(op.dst->dtype);
  tpu_view *bias;
  rc = output(
      ctx, w, o,
      unit == V_MAC || (unit == V_MUL && !raw) ? OUT_SHIFT | OUT_RELU : 0u,
      type, op.dst, &bias);
  if (rc != TPU_OK) return rc;
  /* Silicon has run every format and option accepted here (README.md). */
  return finish(ctx, w, op.a, op.b, NULL, op.dst);
}

int tpu_vector_copy(tpu_context *ctx, tpu_tensor dst, tpu_tensor src) {
  return vector(ctx, V_COPY, dst, src, NULL, 0, NULL);
}

int tpu_vector_mul_const(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                         uint32_t bits) {
  return vector(ctx, V_MUL, dst, src, NULL, bits, NULL);
}

int tpu_vector_mul_const_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                            uint32_t bits, const tpu_output *output) {
  return vector(ctx, V_MUL, dst, src, NULL, bits, output);
}

int tpu_vector_add(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_ADD, dst, a, &b, 0, NULL);
}

int tpu_vector_sub(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_SUB, dst, a, &b, 0, NULL);
}

int tpu_vector_mul(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_MUL, dst, a, &b, 0, NULL);
}

int tpu_vector_mul_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                      tpu_tensor b, const tpu_output *output) {
  return vector(ctx, V_MUL, dst, a, &b, 0, output);
}

int tpu_vector_mac(tpu_context *ctx, tpu_tensor acc, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_MAC, acc, a, &b, 0, NULL);
}

int tpu_vector_mac_ex(tpu_context *ctx, tpu_tensor acc, tpu_tensor a,
                      tpu_tensor b, const tpu_output *output) {
  return vector(ctx, V_MAC, acc, a, &b, 0, output);
}

int tpu_vector_min(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_MIN, dst, a, &b, 0, NULL);
}

int tpu_vector_max(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_MAX, dst, a, &b, 0, NULL);
}

int tpu_vector_shift(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                     tpu_tensor counts) {
  return vector(ctx, V_SHIFT, dst, a, &counts, 0, NULL);
}

int tpu_vector_lookup(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                      tpu_tensor table) {
  return vector(ctx, V_LOOKUP, dst, a, &table, 0, NULL);
}

int tpu_vector_and(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_AND, dst, a, &b, 0, NULL);
}

int tpu_vector_or(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                  tpu_tensor b) {
  return vector(ctx, V_OR, dst, a, &b, 0, NULL);
}

int tpu_vector_xor(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                   tpu_tensor b) {
  return vector(ctx, V_XOR, dst, a, &b, 0, NULL);
}

int tpu_vector_ge(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                  tpu_tensor b) {
  return vector(ctx, V_GE, dst, a, &b, 0, NULL);
}

/* A matrix's columns: tiled storage from tpu_alloc_matrix or tpu_matrix_at,
 * or a (rows, 1, 1, cols) tensor, one tile per row. */
static uint32_t columns(const tpu_view *v) {
  if (v->cols) return v->cols;
  return v->shape.c == 1u && v->shape.h == 1u ? v->shape.w : 0u;
}

/* Matrices are tiled: one row per batch, column tiles on consecutive
 * channels.  Operand 1's width is the used width of the last left tile. */
static int matmul(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b,
                  const tpu_dtype *want, const tpu_output *o) {
  operands op;
  int rc = resolve(ctx, &op, accumulates(o), dst, a, &b, false);
  if (rc != TPU_OK) return rc;
  const tpu_view *l = op.a;
  const tpu_view *r = op.b;
  const tpu_view *d = op.dst;
  const tpu_dtype type = l->dtype;
  if ((want && type != *want) || (type != TPU_I8 && type != TPU_BF16) ||
      r->dtype != type || result_type(ctx, d, type, o) != TPU_OK)
    return TPU_EINVAL;
  /* The result's columns are the right matrix's, tile for tile.  The left
   * matrix's tiles run along K and may be another width. */
  const uint32_t tile = r->shape.w;
  const uint32_t k = columns(l);
  if (!k || !columns(r) || columns(d) != columns(r) || d->shape.w != tile ||
      l->shape.n != d->shape.n || k != r->shape.n)
    return TPU_EINVAL;
  /* A left matrix of one tile must fill it.  On SG2002 silicon spare
   * columns in a single left tile left every row after the first wrong, and
   * in channel mode every row zero or the TPU wedged (K of 1 and 2), while
   * full single tiles and every layout of several tiles ran (runs 22 to 28).
   * tpu_matrix_at's default tile fits rows shorter than 16 bytes. */
  if (l->shape.c == 1u && k < l->shape.w) return TPU_EINVAL;

  uint32_t w[28];
  begin_command(w, &op, MATRIX, 0, false);
  tpu_view *bias;
  rc = output(ctx, w, o, OUT_SHIFT | OUT_RELU | OUT_BIAS | OUT_PS32 | OUT_QUANT,
              type, d, &bias);
  if (rc != TPU_OK) return rc;
  if (bias && (bias->packed || columns(bias) != columns(d) ||
               bias->shape.n != 1u || bias->shape.w != tile))
    return TPU_EINVAL;
  const uint32_t last = k - l->shape.w * (l->shape.c - 1u);
  const tpu_shape right = shape_of(r->shape.n, r->shape.c, 1, last);
  shapes(w, d->shape, l->shape, right,
         bias ? bias->shape : shape_of(1, 1, 1, 16));
  addresses(w, 0, d->offset, l->offset, r->offset, bias ? bias->offset : 0u);
  return finish(ctx, w, op.a, op.b, bias, op.dst);
}

int tpu_matmul_i8(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                  tpu_tensor b) {
  const tpu_dtype type = TPU_I8;
  return matmul(ctx, dst, a, b, &type, NULL);
}

int tpu_matmul_bf16(tpu_context *ctx, tpu_tensor dst, tpu_tensor a,
                    tpu_tensor b) {
  const tpu_dtype type = TPU_BF16;
  return matmul(ctx, dst, a, b, &type, NULL);
}

int tpu_matmul_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor a, tpu_tensor b,
                  const tpu_output *output) {
  return matmul(ctx, dst, a, b, NULL, output);
}

enum conv_kind { ONE_D, TWO_D, DEPTHWISE };

/* The layout stride modes 1 and 2 derive: each channel's elements straight
 * after the last on its lane. */
static bool unrounded(const tpu_view *v) {
  return v->c_stride == v->shape.h * v->h_stride;
}

static bool window_fits(uint32_t input, uint32_t output, uint32_t kernel,
                        uint32_t step, uint32_t dilation, uint32_t padding) {
  /* Shapes and parameters are already bounded.  The largest span is
   * (4095 - 1) * 16 + 1.  Check the subtraction before dividing. */
  const uint32_t span = (kernel - 1u) * dilation + 1u;
  return input + padding >= span &&
         (input + padding - span) / step + 1u == output;
}

static int conv(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                tpu_tensor weights, const tpu_conv_params *p,
                enum conv_kind kind, const tpu_output *o) {
  if (!p) return TPU_EINVAL;
  if (!p->kw || p->kw > 4063u || !p->kh || p->kh > 4063u || !p->step_x ||
      p->step_x > 31u || !p->step_y || p->step_y > 31u || !p->dilation_x ||
      p->dilation_x > 16u || !p->dilation_y || p->dilation_y > 16u ||
      p->top > 15u || p->bottom > 15u || p->left > 15u || p->right > 15u)
    return TPU_ERANGE;

  operands op;
  int rc = resolve(ctx, &op, accumulates(o), dst, input, &weights, true);
  if (rc != TPU_OK) return rc;
  const tpu_shape d = op.dst->shape;
  const tpu_shape x = op.a->shape;
  const tpu_dtype type = op.a->dtype;
  const bool depth = kind == DEPTHWISE;
  if (paired(type) || type == TPU_I32 || op.b->dtype != type ||
      result_type(ctx, op.dst, type, o) != TPU_OK || d.n != x.n ||
      (depth && d.c != x.c))
    return TPU_EINVAL;
  if (kind == ONE_D && (x.h != 1u || p->kh != 1u || p->step_y != 1u ||
                        p->dilation_y != 1u || p->top || p->bottom))
    return TPU_EINVAL;
  if (!window_fits(x.w, d.w, p->kw, p->step_x, p->dilation_x,
                   p->left + p->right) ||
      !window_fits(x.h, d.h, p->kh, p->step_y, p->dilation_y,
                   p->top + p->bottom))
    return TPU_EINVAL;

  /* Ordinary convolution describes packed (1,OC,KH*KW,IC) storage as
   * (IC,OC,KH,KW).  Depthwise uses one filter per channel. */
  const tpu_shape kernel = shape_of(depth ? 1u : x.c, d.c, p->kh, p->kw);
  const tpu_shape storage =
      depth ? kernel : shape_of(1, d.c, p->kh * p->kw, x.c);
  if (!same_shape(op.b->shape, storage)) return TPU_EINVAL;
  /* Stride mode 1 reads the weights packed.  Aligned weights read the same
   * where each lane holds one channel or the channels fill whole 16-byte
   * blocks. */
  if (op.b->shape.c > TPU_LANES && !unrounded(op.b)) return TPU_EINVAL;

  uint32_t w[28];
  begin_command(w, &op, depth ? WINDOW : CONVOLUTION,
                depth ? (uint32_t)W_DEPTHWISE : 0u, false);
  w[4] = ((p->dilation_x - 1u) << 16) | ((p->dilation_y - 1u) << 20);
  w[5] =
      (p->top << 16) | (p->bottom << 20) | (p->left << 24) | (p->right << 28);
  w[7] = (p->step_x << 16) | (p->step_y << 21);
  result_strides(w, op.dst);
  /* On SG2002 silicon a convolution in channel mode left quan_m unused and
   * read per-channel values from elsewhere, in a layout no probe has pinned
   * down (runs 24 and 25), and every depthwise partial sum's finish stalled
   * the TIU, whatever its options (runs 23 to 25): both are refused. */
  tpu_view *bias;
  rc = output(
      ctx, w, o,
      OUT_SHIFT | OUT_RELU | OUT_BIAS | (depth ? 0u : (unsigned)OUT_PS32), type,
      op.dst, &bias);
  if (rc != TPU_OK) return rc;
  /* Stride mode 2 reads the bias packed: its high plane follows its low by
   * a lane's channels, however few. */
  if (bias &&
      (!unrounded(bias) || !same_shape(bias->shape, shape_of(1, d.c, 1, 1))))
    return TPU_EINVAL;
  shapes(w, d, x, kernel, bias ? bias->shape : shape_of(1, 1, 1, 16));
  addresses(w, CONV_STRIDES, op.dst->offset, op.a->offset, op.b->offset,
            bias ? bias->offset : 0u);
  /* Silicon has run I8, U8 and BF16 with every option accepted here
   * (README.md). */
  return finish(ctx, w, op.a, op.b, bias, op.dst);
}

int tpu_conv1d(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
               tpu_tensor weights, const tpu_conv_params *params) {
  return conv(ctx, dst, input, weights, params, ONE_D, NULL);
}

int tpu_conv2d(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
               tpu_tensor weights, const tpu_conv_params *params) {
  return conv(ctx, dst, input, weights, params, TWO_D, NULL);
}

int tpu_conv2d_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                  tpu_tensor weights, const tpu_conv_params *params,
                  const tpu_output *output) {
  return conv(ctx, dst, input, weights, params, TWO_D, output);
}

int tpu_depthwise_conv(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                       tpu_tensor weights, const tpu_conv_params *params) {
  return conv(ctx, dst, input, weights, params, DEPTHWISE, NULL);
}

int tpu_depthwise_conv_ex(tpu_context *ctx, tpu_tensor dst, tpu_tensor input,
                          tpu_tensor weights, const tpu_conv_params *params,
                          const tpu_output *output) {
  return conv(ctx, dst, input, weights, params, DEPTHWISE, output);
}

/* Padding for a window: the type's least value for maximum pooling, its
 * greatest for minimum pooling, zero for the average.  On SG2002 silicon a
 * BF16 window that reached an infinite pad value gave 0x7f7f whatever its
 * inputs, and finite pad values took part as values: BF16 pads with the
 * largest finite magnitudes. */
static uint32_t pad_value(tpu_dtype type, enum window_op unit) {
  if (unit == W_MAX)
    return type == TPU_U8 ? 0u : (type == TPU_I8 ? 0xff80u : 0xff7fu);
  if (unit == W_MIN)
    return type == TPU_U8 ? 0xffu : (type == TPU_I8 ? 0x007fu : 0x7f7fu);
  return 0;
}

/* Pooling: one operand (two for the average, whose multiplier is an
 * immediate operand 1).  The window's height and width are operand 1's. */
static int pool(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                const tpu_pool_params *p, enum window_op unit,
                uint32_t multiplier, const tpu_output *o) {
  if (!p) return TPU_EINVAL;
  if (!p->kh || p->kh > 4063u || !p->kw || p->kw > 4063u || !p->step_x ||
      p->step_x > 31u || !p->step_y || p->step_y > 31u || p->top > 15u ||
      p->bottom > 15u || p->left > 15u || p->right > 15u)
    return TPU_ERANGE;
  operands op;
  int rc = resolve(ctx, &op, false, dst, src, NULL, false);
  if (rc != TPU_OK) return rc;
  const tpu_shape d = op.dst->shape;
  const tpu_shape x = op.a->shape;
  const tpu_dtype type = op.a->dtype;
  const bool avg = unit == W_AVG;
  if (tpui_planes(type) > 1u || op.dst->dtype != type || d.n != x.n ||
      d.c != x.c || op.a->cols || op.dst->cols)
    return TPU_EINVAL;
  if (!window_fits(x.w, d.w, p->kw, p->step_x, 1, p->left + p->right) ||
      !window_fits(x.h, d.h, p->kh, p->step_y, 1, p->top + p->bottom))
    return TPU_EINVAL;
  if (avg) {
    if (multiplier > (type == TPU_BF16 ? UINT16_MAX : UINT8_MAX))
      return TPU_ERANGE;
    if (type == TPU_I8 && (multiplier & 0x80u)) multiplier |= 0xff00u;
  }

  uint32_t w[28];
  begin_command(w, &op, WINDOW, unit, avg);
  w[5] = pad_value(type, unit) | (p->top << 16) | (p->bottom << 20) |
         (p->left << 24) | (p->right << 28);
  w[7] = (p->step_x << 16) | (p->step_y << 21);
  shapes(w, d, x, shape_of(1, x.c, p->kh, p->kw), shape_of(1, 1, 1, 16));
  addresses(w, CONV_STRIDES | (avg ? TIU_OPD1_CONST : 0u), op.dst->offset,
            op.a->offset, avg ? multiplier : 0u, 0);
  result_strides(w, op.dst);
  tpu_view *bias;
  rc = output(ctx, w, o, avg ? OUT_SHIFT | OUT_RELU : 0u, type, op.dst, &bias);
  if (rc != TPU_OK) return rc;
  /* Silicon has run every type and option accepted here (README.md). */
  return finish(ctx, w, op.a, NULL, NULL, op.dst);
}

int tpu_pool_max(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params) {
  return pool(ctx, dst, src, params, W_MAX, 0, NULL);
}

int tpu_pool_min(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params) {
  return pool(ctx, dst, src, params, W_MIN, 0, NULL);
}

int tpu_pool_avg(tpu_context *ctx, tpu_tensor dst, tpu_tensor src,
                 const tpu_pool_params *params, uint32_t multiplier,
                 const tpu_output *output) {
  return pool(ctx, dst, src, params, W_AVG, multiplier, output);
}

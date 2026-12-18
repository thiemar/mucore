/* Host tests for TDMA descriptor encoding: reference vectors, bounds, byte
 * planes, fills, transpose, 40-bit addresses, strides, and matrix mode. */
#include "fixture.h"

/* Reference TDMA descriptor words in wire order (inline fixtures get list ID
 * and barrier bits added during comparison). */
static const uint32_t linear[16] = {
    0x0000048d, 0x00000028, 0,          0,          0x00010001, 1,
    0x00010001, 64,         0x00010001, 0x00010001, 0x00010001, 0x82111000,
    0x82110000, 1,          0,          0};

static const uint32_t pitched[16] = {
    0x0000008d, 0x00000028, 0,          0,          0x00010040, 0xc0,
    0x00010020, 0x60,       0x00010001, 0x00030010, 0x00030010, 0x82111000,
    0x82110000, 1,          0,          0};

static const uint32_t load[16] = {
    0x00010011, 0x00000028, 0,          0, 0x00100010, 16, 0x00100010, 128,
    0x00080008, 0x00010010, 0x00010010, 0, 0x82110000, 1,  0,          0};

static const uint32_t store[16] = {
    0x0002005d, 0x00010028, 0,          0,          0x00100010, 128,
    0x00100010, 16,         0x00080008, 0x00010010, 0x00010010, 0x82111000,
    0x00001000, 1,          0,          0};

static uint32_t word(const tpu_context *ctx, unsigned cmd, unsigned index) {
  return le32(ctx->config.tdma.cpu, cmd * 16u + index);
}

static void check_words(const tpu_context *ctx, unsigned cmd,
                        const uint32_t *expected, bool inline_copy) {
  for (unsigned i = 0; i < 16; ++i) {
    uint32_t value = expected[i];
    if (inline_copy && i == 0) value |= 0x00010010u; /* ID 1, barrier */
    CHECK(word(ctx, cmd, i) == value);
  }
}

static void check_vectors(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x1000, 0, 64) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  check_words(&ctx, 0, linear, true);

  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy_2d(&ctx, 0x1000, 64, 0, 32, 16, 3) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  check_words(&ctx, 0, pitched, true);

  tpu_tensor a, b;
  const tpu_shape shape = {1, 8, 1, 16};
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_local_at(&ctx, TPU_U8, shape, 0, &a) == TPU_OK);
  CHECK(tpu_local_at(&ctx, TPU_U8, shape, 0x1000, &b) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);
  CHECK(tpu_vector_copy(&ctx, b, a) == TPU_OK);
  CHECK(tpu_store(&ctx, 0x1000, b) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  check_words(&ctx, 0, load, false);
  check_words(&ctx, 1, store, false);
}

static void check_ranges(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0, 128, 0) == TPU_EINVAL);
  CHECK(tpu_memcpy(&ctx, 0, 63, 64) == TPU_EINVAL);
  CHECK(tpu_memcpy(&ctx, 4, 0, 64) == TPU_EINVAL);
  CHECK(tpu_memcpy(&ctx, 0, SIZE_MAX, 2) == TPU_ERANGE);
  CHECK(tpu_memcpy(&ctx, 0, 0x1000, UINT32_MAX) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 32, 128, 32, 8, 0) == TPU_EINVAL);
  CHECK(tpu_memcpy_2d(&ctx, 0, 32, 128, 32, 0, 1) == TPU_EINVAL);
  CHECK(tpu_memcpy_2d(&ctx, 0, 8, 128, 32, 9, 1) == TPU_EINVAL);
  CHECK(tpu_memcpy_2d(&ctx, 0, 32, 128, 8, 9, 1) == TPU_EINVAL);
  CHECK(tpu_memcpy_2d(&ctx, 0, 65536, 128, 16, 16, 1) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 16, 128, 65536, 16, 1) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 16, 128, 16, 16, 65536) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 65535, 128, 16, 16, 65535) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 64, 128, 32, 16, 3) == TPU_EINVAL);

  /* Final row ends after payload; trailing padding after the last row need not
   * fall within config.data. */
  const size_t end = cfg.data.bytes;
  CHECK(tpu_memcpy_2d(&ctx, end - 143, 64, 0, 32, 16, 3) == TPU_ERANGE);
  CHECK(tpu_memcpy_2d(&ctx, 0, 64, end - 79, 32, 16, 3) == TPU_ERANGE);
  CHECK(ctx.nd == 0);
  CHECK(tpu_memcpy_2d(&ctx, end - 144, 64, 0, 32, 16, 3) == TPU_OK);
  /* Its source is the rows the first copy writes. */
  CHECK(tpu_memcpy_2d(&ctx, 0, 64, end - 80, 32, 16, 3) == TPU_EHAZARD);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
  CHECK(ctx.nd == 2);

  cfg.flags = TPU_GLOBAL_RAW;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy_2d(&ctx, end - 144, 64, 0, 32, 16, 3) == TPU_OK);
  CHECK(tpu_memcpy_2d(&ctx, 0, 64, end - 80, 32, 16, 3) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
  CHECK(ctx.nd == 3);
}

static void check_planes(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor a;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_I16, (tpu_shape){2, 9, 2, 3}, &a) == TPU_OK);
  CHECK(tpu_store(&ctx, 0, a) == TPU_ESTATE);
  CHECK(tpu_load(&ctx, a, cfg.data.bytes - 215) == TPU_ERANGE);
  CHECK(tpu_store(&ctx, 0, a) == TPU_ESTATE);
  CHECK(ctx.nd == 0);
  CHECK(tpu_load(&ctx, a, cfg.data.bytes - 216) == TPU_OK);
  CHECK(tpu_store(&ctx, 0, a) == TPU_OK);
  CHECK(ctx.nd == 2);
  for (unsigned cmd = 0; cmd < 2; ++cmd) {
    const unsigned g = cmd == 0 ? 6 : 4;
    const unsigned l = cmd == 0 ? 4 : 6;
    CHECK(word(&ctx, cmd, 1) == 0x2028); /* no TIU commands to wait on */
    CHECK(word(&ctx, cmd, 13) == 4);     /* N: low batches, then high */
    CHECK(word(&ctx, cmd, g) == 0x00060003);
    CHECK(word(&ctx, cmd, g + 1) == 54);
    CHECK(word(&ctx, cmd, l) == 0x00100003);
    CHECK(word(&ctx, cmd, l + 1) == 32); /* lanes 0 to 7, then channel 8 */
  }
}

/* Packed bias moves as two plane batches; fills and transposes reject it. */
static void check_bias(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor b, low;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, (tpu_shape){1, 20, 1, 1}, &b) ==
        TPU_OK);
  CHECK(tpu_alias(&ctx, b, TPU_I8, &low) == TPU_OK);
  CHECK(tpu_fill(&ctx, b, 0) == TPU_EINVAL);
  CHECK(tpu_fill(&ctx, low, 0) == TPU_EINVAL);
  CHECK(tpu_transpose(&ctx, low, 0) == TPU_EINVAL);
  CHECK(ctx.nd == 0);
  CHECK(tpu_load(&ctx, b, 64) == TPU_OK);
  CHECK(tpu_store(&ctx, 128, b) == TPU_OK);
  CHECK(ctx.nd == 2);
  for (unsigned cmd = 0; cmd < 2; ++cmd) {
    const unsigned g = cmd == 0 ? 6 : 4;
    const unsigned l = cmd == 0 ? 4 : 6;
    CHECK(word(&ctx, cmd, 13) == 2);         /* N: low plane, then high */
    CHECK(word(&ctx, cmd, 8) == 0x00140014); /* 20 channels each side */
    CHECK(word(&ctx, cmd, g) == 0x00010001);
    CHECK(word(&ctx, cmd, g + 1) == 20); /* global planes 20 bytes apart */
    CHECK(word(&ctx, cmd, l) == 0x00010001);
    CHECK(word(&ctx, cmd, l + 1) == 3); /* local planes 3 bytes apart */
  }
}

static void check_special(void) {
  static tpu_context ctx, exp;
  tpu_config cfg = fixture();
  tpu_tensor a, b;
  const tpu_shape s = {2, 3, 2, 5};
  /* Fills and transposes are accepted without extra feature flags. */
  cfg.flags = 0;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_BF16, s, &a) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_BF16, s, &b) == TPU_OK);
  CHECK(tpu_fill(&ctx, a, 0) == TPU_OK);
  CHECK(tpu_fill_global(&ctx, 0, TPU_BF16, s, 0) == TPU_OK);
  CHECK(tpu_transpose(&ctx, b, 4096) == TPU_OK);
  CHECK(ctx.nd == 3);

  cfg.flags = TPU_GLOBAL_RAW;
  CHECK(tpu_init(&exp, &cfg) == TPU_OK);
  CHECK(tpu_begin(&exp) == TPU_OK);
  CHECK(tpu_alloc(&exp, TPU_BF16, s, &a) == TPU_OK);
  CHECK(tpu_alloc(&exp, TPU_U16, s, &b) == TPU_OK);
  CHECK(tpu_fill(&exp, b, 0) == TPU_ENOTSUP);
  CHECK(tpu_transpose(&exp, b, 0) == TPU_ENOTSUP);
  CHECK(tpu_fill_global(&exp, 0, TPU_I16, s, 0) == TPU_ENOTSUP);
  CHECK(tpu_fill_global(&exp, 0, TPU_U8, s, 256) == TPU_ERANGE);
  CHECK(tpu_fill_global(&exp, 1, TPU_BF16, s, 1) == TPU_ERANGE);
  CHECK(tpu_fill_global(&exp, 0, TPU_BF16, (tpu_shape){1, 1, 1, 32768}, 0) ==
        TPU_ERANGE);
  CHECK(tpu_fill_global(&exp, 0, TPU_U8, (tpu_shape){1, 2, 65535, 65535}, 0) ==
        TPU_ERANGE);
  CHECK(tpu_fill(&exp, a, 65536) == TPU_ERANGE);
  CHECK(tpu_transpose(&exp, a, 1) == TPU_ERANGE);
  CHECK(tpu_store(&exp, 0, a) == TPU_ESTATE);
  CHECK(exp.nd == 0);
  CHECK(tpu_fill(&exp, a, 0x3f80) == TPU_OK);
  CHECK(word(&exp, 0, 0) == 0x00010011);
  CHECK(word(&exp, 0, 1) == 0x54);
  CHECK(word(&exp, 0, 3) == 0x3f80);
  CHECK(word(&exp, 0, 4) == 0x0020000a);
  CHECK(word(&exp, 0, 8) == 0x00010003);
  CHECK(word(&exp, 0, 13) == 2);
  CHECK(tpu_store(&exp, 0, a) == TPU_OK);
  CHECK(tpu_transpose(&exp, a, 0) == TPU_OK); /* reads what the store wrote */
  CHECK(word(&exp, 2, 1) == 0x51);
  CHECK(word(&exp, 2, 5) == 32);
  CHECK(word(&exp, 2, 7) == 40);
  CHECK(word(&exp, 2, 8) == 0x00020003);
  CHECK(word(&exp, 2, 13) == 3);
  CHECK(tpu_fill_global(&exp, 128, TPU_I8, s, 0x80) == TPU_OK);
  CHECK(word(&exp, 3, 0) == 0x00040051);
  CHECK(word(&exp, 3, 1) == 0x202c);
  CHECK(word(&exp, 3, 3) == 0x80);
  CHECK(word(&exp, 3, 4) == 0x000a0005);
  CHECK(word(&exp, 3, 5) == 30);
  CHECK(word(&exp, 3, 11) == cfg.data.bus + 128);
  CHECK(word(&exp, 3, 13) == 2);
  /* Without TPU_GLOBAL_RAW the transpose's read is refused. */
  cfg.flags = 0;
  CHECK(tpu_init(&exp, &cfg) == TPU_OK);
  CHECK(tpu_begin(&exp) == TPU_OK);
  CHECK(tpu_alloc(&exp, TPU_BF16, s, &a) == TPU_OK);
  CHECK(tpu_fill(&exp, a, 0x3f80) == TPU_OK);
  CHECK(tpu_store(&exp, 0, a) == TPU_OK);
  CHECK(tpu_transpose(&exp, a, 0) == TPU_EHAZARD);
  CHECK(tpu_fill_global(&exp, 0, TPU_U8, s, 1) == TPU_OK); /* WAW */
}

static void check_high_fields(void) {
  /* Encoding test only: span 4 GiB so src/dst upper address bytes differ. */
  _Alignas(64) static unsigned char data[0x20000];
  static tpu_context ctx;
  tpu_config cfg = fixture();
  cfg.data = (tpu_buffer){data, UINT64_C(0x12fffff000), sizeof(data)};
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x1000, 0, 0x1000) == TPU_OK);
  CHECK(word(&ctx, 0, 11) == 0);
  CHECK(word(&ctx, 0, 12) == 0xfffff000);
  CHECK(word(&ctx, 0, 13) == 0x12130001);
  CHECK(tpu_fill_global(&ctx, 0x1000, TPU_U8, (tpu_shape){1, 1, 256, 257}, 0) ==
        TPU_OK);
  CHECK(word(&ctx, 1, 4) == 0x01000101);
  CHECK(word(&ctx, 1, 5) == 0x10100);
  CHECK(word(&ctx, 1, 14) == 0x00010000);
}

static void check_full_list(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor a;
  cfg.tdma.bytes = 64;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x1000, 0, 64) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){1, 2, 3, 4}, &a) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_ENOSPC);
  CHECK(tpu_fill(&ctx, a, 0) == TPU_ENOSPC);
  CHECK(tpu_transpose(&ctx, a, 0) == TPU_ENOSPC);
  CHECK(tpu_store(&ctx, 0, a) == TPU_ESTATE);
  CHECK(ctx.nd == 1 && ctx.nreads == 1 && ctx.nwrites == 1);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  check_words(&ctx, 0, linear, true);
}

/* Explicit strides: element-aligned, 16-bit H stride, 32-bit C/N strides;
 * stores forbid overlapping bytes while loads allow broadcast strides. */
static void check_strides(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor a, h;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){2, 3, 2, 5}, &a) == TPU_OK);
  const tpu_strides st = {200, 40, 8};
  CHECK(tpu_load_strided(&ctx, a, 0x100, NULL) == TPU_EINVAL);
  CHECK(tpu_load_strided(&ctx, a, 0x100, &st) == TPU_OK);
  CHECK(word(&ctx, 0, 6) == 0x00280008 && word(&ctx, 0, 7) == 200);
  /* 200 + 2 x 40 + 8 + 5 bytes */
  CHECK(ctx.nreads == 1 && ctx.reads[0].start == cfg.data.bus + 0x100 &&
        ctx.reads[0].end == cfg.data.bus + 0x100 + 293);
  CHECK(tpu_store_strided(&ctx, 0x1000, &st, a) == TPU_OK);
  CHECK(word(&ctx, 1, 4) == 0x00280008 && word(&ctx, 1, 5) == 200);
  CHECK(ctx.writes[0].end - ctx.writes[0].start == 293);
  const tpu_strides rows = {200, 40, 4}, channels = {200, 8, 5},
                    batches = {20, 10, 5}, wide = {0x20000, 0x10000, 0x10000},
                    broadcast = {0, 0, 0};
  CHECK(tpu_store_strided(&ctx, 0x2000, &rows, a) == TPU_EINVAL);
  CHECK(tpu_store_strided(&ctx, 0x2000, &channels, a) == TPU_EINVAL);
  CHECK(tpu_store_strided(&ctx, 0x2000, &batches, a) == TPU_EINVAL);
  CHECK(tpu_store_strided(&ctx, 0x2000, &wide, a) == TPU_ERANGE);
  CHECK(tpu_load_strided(&ctx, a, 0x300, &batches) == TPU_OK);
  CHECK(tpu_load_strided(&ctx, a, 0x300, &broadcast) == TPU_OK); /* 5 B */
  CHECK(ctx.nreads == 2);
  CHECK(tpu_alloc(&ctx, TPU_BF16, (tpu_shape){1, 2, 2, 3}, &h) == TPU_OK);
  const tpu_strides odd = {100, 20, 7};
  CHECK(tpu_load_strided(&ctx, h, 0x400, &odd) == TPU_ERANGE);
  CHECK(ctx.nd == 4);
}

/* Matrix mode: global rows/columns with row pitch, local column tiles;
 * 16-bit matrices transfer as two consecutive row planes. */
static void check_matrix(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor m, w, t;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 3, 3, &m) == TPU_OK);
  const tpu_view *v = &ctx.tensors[m.index];
  CHECK(v->cols == 3 && v->shape.n == 2 && v->shape.c == 1 && v->shape.h == 1 &&
        v->shape.w == 3);
  CHECK(tpu_load(&ctx, m, 0) == TPU_OK);
  CHECK(word(&ctx, 0, 1) == 0x2128); /* signed bytes, matrix */
  CHECK(word(&ctx, 0, 4) == 0x00100003 && word(&ctx, 0, 5) == 16);
  CHECK(word(&ctx, 0, 6) == 0x00030003 && word(&ctx, 0, 7) == 6);
  CHECK(word(&ctx, 0, 8) == 0x00020001); /* source C: rows; local C: tiles */
  CHECK(word(&ctx, 0, 9) == 0x00010003 && word(&ctx, 0, 10) == 0x00010003);
  CHECK(word(&ctx, 0, 13) == 2); /* source N: rows */
  CHECK(ctx.reads[0].end - ctx.reads[0].start == 6);
  CHECK(tpu_store_matrix(&ctx, 0x100, 2, m) == TPU_EINVAL); /* pitch < row */
  CHECK(tpu_store_matrix(&ctx, 0x100, 8, m) == TPU_OK);
  CHECK(word(&ctx, 1, 0) == 0x00020051);
  CHECK(word(&ctx, 1, 4) == 0x00080003 && word(&ctx, 1, 5) == 16);
  CHECK(word(&ctx, 1, 8) == 0x00010002 && word(&ctx, 1, 13) == 2);
  CHECK(ctx.writes[0].end - ctx.writes[0].start == 11);
  CHECK(tpu_load_strided(&ctx, m, 0, &(tpu_strides){6, 3, 3}) == TPU_EINVAL);
  CHECK(tpu_transpose(&ctx, m, 0) == TPU_EINVAL);

  /* Default tile width is 16 bytes; 16-bit matrices transfer 2 row planes. */
  CHECK(tpu_alloc_matrix(&ctx, TPU_BF16, 3, 20, 0, &t) == TPU_OK);
  v = &ctx.tensors[t.index];
  CHECK(v->shape.c == 3 && v->shape.w == 8 && v->cols == 20);
  /* BF16 matrix row pitch must be 2-byte aligned. */
  CHECK(tpu_load_matrix(&ctx, t, 0x400, 41) == TPU_ERANGE);
  CHECK(tpu_load_matrix(&ctx, t, 0x400, 42) == TPU_OK);
  CHECK(tpu_store_matrix(&ctx, 0x600, 41, t) == TPU_ERANGE);
  CHECK(tpu_store_matrix(&ctx, 0x600, 42, t) == TPU_OK);
  CHECK(tpu_alloc_matrix(&ctx, TPU_I16, 2, 3, 3, &w) == TPU_OK);
  CHECK(tpu_load(&ctx, w, 0x200) == TPU_OK);
  CHECK(word(&ctx, 4, 13) == 4 && word(&ctx, 4, 8) == 0x00040001);
  CHECK(word(&ctx, 4, 7) == 12);
  CHECK(tpu_load_matrix(&ctx, w, 0x300, 2) == TPU_EINVAL);
  tpu_tensor plain;
  CHECK(tpu_alloc(&ctx, TPU_I8, (tpu_shape){2, 1, 1, 3}, &plain) == TPU_OK);
  CHECK(tpu_load_matrix(&ctx, plain, 0x300, 3) == TPU_EINVAL);
  CHECK(tpu_matrix_at(&ctx, TPU_I8, 0, 3, 3, 0, &w) == TPU_EINVAL);
  CHECK(tpu_matrix_at(&ctx, TPU_I8, 2, 65536, 3, 0, &w) == TPU_ERANGE);
}

int main(void) {
  check_vectors();
  check_ranges();
  check_planes();
  check_bias();
  check_special();
  check_high_fields();
  check_full_list();
  check_strides();
  check_matrix();
  return check_result("tpu transfer");
}

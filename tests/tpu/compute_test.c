/* Host tests for TIU descriptor encoding: bit-exact comparison against
 * reference descriptors and field validation across all TIU command classes.
 * Does not emulate arithmetic. */
#include "fixture.h"

static tpu_context ctx;
static _Alignas(256) unsigned char large_list[4096];

/* With `large`, room for many commands. */
static void setup(bool large) {
  tpu_config config = fixture();
  if (large)
    config.tiu = (tpu_buffer){large_list, 0x82002000, sizeof(large_list)};
  CHECK(tpu_init(&ctx, &config) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
}

/* Command `id`'s word in wire order. */
static uint32_t tiu(unsigned id, unsigned wire) {
  if (id < 1 || id > ctx.nt || wire >= 28) {
    FAIL("no such TIU word");
    return 0;
  }
  return le32(ctx.config.tiu.cpu, (id - 1u) * 28u + wire);
}

static tpu_tensor alloc(tpu_dtype type, tpu_shape s) {
  tpu_tensor handle = {0};
  CHECK(tpu_alloc(&ctx, type, s, &handle) == TPU_OK);
  return handle;
}

static tpu_tensor input(tpu_dtype type, tpu_shape s, size_t src) {
  tpu_tensor handle = alloc(type, s);
  CHECK(tpu_load(&ctx, handle, src) == TPU_OK);
  return handle;
}

static tpu_tensor packed_input(tpu_dtype type, tpu_shape s, size_t src) {
  tpu_tensor handle = {0};
  CHECK(tpu_alloc_packed(&ctx, type, s, &handle) == TPU_OK);
  CHECK(tpu_load(&ctx, handle, src) == TPU_OK);
  return handle;
}

static tpu_tensor bias_input(uint32_t channels, size_t src) {
  return packed_input(TPU_I16, (tpu_shape){1, channels, 1, 1}, src);
}

static tpu_tensor matrix(tpu_dtype type, uint32_t rows, uint32_t cols,
                         uint32_t tile, size_t src) {
  tpu_tensor handle = {0};
  CHECK(tpu_alloc_matrix(&ctx, type, rows, cols, tile, &handle) == TPU_OK);
  CHECK(tpu_load(&ctx, handle, src) == TPU_OK);
  return handle;
}

static void reference(bool multiply) {
  /* SG2002 TPU programming reference, worked two-engine test. */
  uint32_t expected[28] = {
      0x00100001, 0x00100010, 0x00010000, 0x60000010, 0,          0,
      0x01008001, 0x10210100, 0x00001000, 0,          0x0ff00000, 0x20008001,
      0x01010001, 0x00010080, 0x00800101, 0x30010001, 0x00100000, 0x00100010,
      0x00100001, 0x40000010, 0x00100010, 0x00100001, 0x00100010, 0x50000000,
      0x10805477, 0x00010001, 0,          0x0000015c};
  setup(false);
  unsigned char *list = ctx.config.tiu.cpu;
  fill_bytes(list, 0xa5, ctx.config.tiu.bytes);
  const tpu_shape s = {1, 8, 1, 16};
  tpu_tensor a = input(TPU_U8, s, 0), b;
  CHECK(tpu_local_at(&ctx, TPU_U8, s, 0x1000, &b) == TPU_OK);
  CHECK(tpu_vector_add(&ctx, b, a, a) == TPU_EINVAL); /* pairs only */
  CHECK(tpu_vector_mul_const(&ctx, b, a, 256) == TPU_ERANGE);
  CHECK(tpu_store(&ctx, 0x1000, b) == TPU_ESTATE);
  if (multiply) {
    CHECK(tpu_vector_mul_const(&ctx, b, a, 2) == TPU_OK);
    expected[9] = 0x00020000;
    expected[10] = 0x0ff20000;
    expected[24] = 0x10808077;
    expected[27] = 0x00000158;
  } else {
    CHECK(tpu_vector_copy(&ctx, b, a) == TPU_OK);
  }
  tpu_tensor c = alloc(TPU_U8, s);
  CHECK(tpu_vector_copy(&ctx, c, b) == TPU_ENOSPC);
  CHECK(tpu_store(&ctx, 0x1000, c) == TPU_ESTATE);
  CHECK(tpu_store(&ctx, 0x1000, b) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(ctx.nd == 2 && ctx.nt == 1);
  for (unsigned i = 0; i < 28; ++i) CHECK(tiu(1, i) == expected[i]);
  for (unsigned i = 112; i < 240; ++i) CHECK(list[i] == 0);
  for (unsigned i = 240; i < 256; ++i) CHECK(list[i] == 0xa5);
}

static void vectors(void) {
  setup(true);
  const tpu_shape s = {2, 9, 1, 17};
  tpu_tensor a = input(TPU_I8, s, 0), b = input(TPU_I8, s, 512);
  tpu_tensor p = alloc(TPU_I16, s), q = alloc(TPU_I16, s);
  tpu_tensor r = alloc(TPU_I16, s), y = alloc(TPU_I8, s);
  CHECK(tpu_vector_mac(&ctx, p, a, b) == TPU_ESTATE);
  CHECK(tpu_vector_add(&ctx, y, a, b) == TPU_EINVAL);
  CHECK(tpu_vector_mul(&ctx, a, a, b) == TPU_EINVAL);
  CHECK(tpu_vector_copy(&ctx, y, y) == TPU_ESTATE);
  CHECK(tpu_vector_mul(&ctx, p, a, b) == TPU_OK);
  CHECK(tpu_vector_mul_const(&ctx, q, a, 0xff) == TPU_OK);
  CHECK(tpu_vector_mac(&ctx, p, a, b) == TPU_OK);
  CHECK(tpu_vector_add(&ctx, r, p, q) == TPU_OK);
  CHECK(tpu_vector_sub(&ctx, y, r, q) == TPU_OK);
  CHECK(tpu_vector_max(&ctx, y, a, b) == TPU_OK);
  CHECK(tpu_vector_min(&ctx, y, a, b) == TPU_OK);
  tpu_tensor counts = input(TPU_I8, s, 1024);
  CHECK(tpu_vector_shift(&ctx, y, a, counts) == TPU_EINVAL); /* stalls */
  CHECK(tpu_vector_shift(&ctx, r, p, counts) == TPU_OK);
  CHECK(tpu_vector_shift(&ctx, y, p, counts) == TPU_EINVAL);
  CHECK(tpu_vector_shift(&ctx, r, p, p) == TPU_EINVAL);
  CHECK(tpu_vector_lookup(&ctx, y, a, b) == TPU_EINVAL);
  tpu_tensor lut = input(TPU_I8, (tpu_shape){1, 8, 16, 16}, 2048);
  CHECK(tpu_vector_lookup(&ctx, y, a, lut) == TPU_OK);
  CHECK(tpu_store(&ctx, 4096, y) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);

  const unsigned eu[] = {0, 0, 1, 2, 3, 4, 5, 6, 12};
  const unsigned tags[] = {6, 1, 2, 3, 4, 5, 0};
  CHECK(ctx.nt == 9 && ctx.nd == 5);
  for (unsigned id = 1; id <= 9; ++id) {
    const uint32_t ctl = tiu(id, 24);
    CHECK(((ctl >> 5) & 15u) == 3);
    CHECK(((ctl >> 9) & 31u) == eu[id - 1u]);
    CHECK((ctl & 31u) == (id == 9 ? 0x17u : 5u));
    const unsigned wait = id <= 7 ? 2 : id - 5;
    CHECK(tiu(id, 25) == ((wait << 16) | id));
    for (unsigned j = 0; j < 7; ++j)
      CHECK((tiu(id, j * 4u + 3u) >> 28) == tags[j]);
  }
  CHECK(le32(ctx.config.tdma.cpu, 33) >> 16 == 7);
  CHECK(le32(ctx.config.tdma.cpu, 49) >> 16 == 8);
  CHECK(le32(ctx.config.tdma.cpu, 65) >> 16 == 9);
  CHECK(tiu(2, 9) >> 16 == 0xffff); /* signed immediate */
  CHECK((tiu(3, 27) & 0x0800001fu) == 0x0800000fu);
  CHECK((tiu(3, 24) & (31u << 22)) == 0);
  CHECK((tiu(4, 27) & 0x3ffu) == 15u);
  /* N stride 64 per lane, high plane 2 x 64 bytes later. */
  CHECK(tiu(4, 18) == 0x00800001);
  CHECK(tiu(4, 21) == 0x00800001);
  CHECK(tiu(4, 0) == 0x00800001);
  CHECK((tiu(8, 24) & (1u << 28)) == 0);
  CHECK(((tiu(9, 13) >> 16) & 0xfffu) == 16);
}

static void bounds(void) {
  setup(true);
  const tpu_shape outside[] = {
      {1, 4096, 1, 1}, {1, 1, 4064, 1}, {1, 1, 1, 4064}};
  for (unsigned i = 0; i < 3; ++i) {
    CHECK(tpu_begin(&ctx) == TPU_OK);
    tpu_tensor a = input(TPU_U8, outside[i], 0);
    tpu_tensor b = alloc(TPU_U8, outside[i]);
    CHECK(tpu_vector_copy(&ctx, b, a) == TPU_ERANGE);
    CHECK(ctx.nt == 0);
  }

  /* Every TIU field that spans two words. */
  CHECK(tpu_begin(&ctx) == TPU_OK);
  const tpu_shape s = {1, 1, 257, 17};
  tpu_tensor a;
  CHECK(tpu_local_at(&ctx, TPU_U8, s, 0x1230, &a) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);
  tpu_tensor b = alloc(TPU_U8, s);
  CHECK(tpu_vector_copy(&ctx, b, a) == TPU_OK);
  CHECK((tiu(1, 6) >> 24) == 1 && (tiu(1, 7) & 15u) == 1);
  CHECK((tiu(1, 8) >> 24) == 0x30 && (tiu(1, 9) & 65535u) == 0x12);
  CHECK((tiu(1, 13) >> 28) == 1 && (tiu(1, 14) & 255u) == 1);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  const tpu_shape many = {258, 1, 1, 1};
  a = input(TPU_U8, many, 0);
  b = alloc(TPU_U8, many);
  CHECK(tpu_vector_copy(&ctx, b, a) == TPU_OK);
  CHECK((tiu(1, 12) >> 24) == 2 && (tiu(1, 13) & 15u) == 1);
}

/* Plain (rows, 1, 1, cols) tensors as one-tile matrices. */
static void plain_matrix(tpu_dtype type) {
  setup(true);
  tpu_tensor a = input(type, (tpu_shape){2, 1, 1, 3}, 0);
  tpu_tensor b = input(type, (tpu_shape){3, 1, 1, 5}, 64);
  tpu_tensor d = alloc(type, (tpu_shape){2, 1, 1, 5});
  int (*emit)(tpu_context *, tpu_tensor, tpu_tensor, tpu_tensor) =
      type == TPU_I8 ? tpu_matmul_i8 : tpu_matmul_bf16;
  CHECK(emit(&ctx, d, a, a) == TPU_EINVAL);
  CHECK(emit(&ctx, d, b, a) == TPU_EINVAL);
  if (type == TPU_BF16) CHECK(tpu_matmul_i8(&ctx, d, a, b) == TPU_EINVAL);
  CHECK(emit(&ctx, d, a, b) == TPU_OK);
  CHECK(tpu_store(&ctx, 128, d) == TPU_OK);
  CHECK((tiu(1, 24) & 0x3fe0u) == (2u << 5));
  CHECK(((tiu(1, 24) >> 30) & 1u) == (type == TPU_BF16));
  CHECK(tiu(1, 10) == 0);
  CHECK(((tiu(1, 7) >> 4) & 4095u) == 5);
  CHECK(tiu(1, 13) >> 28 == 3); /* used width of the last left tile */

  if (type == TPU_BF16) {
    tpu_tensor lut = input(type, (tpu_shape){1, 8, 32, 8}, 256);
    tpu_tensor y = alloc(type, (tpu_shape){2, 1, 1, 3});
    CHECK(tpu_vector_lookup(&ctx, y, a, lut) == TPU_OK);
    CHECK(tpu_vector_mac(&ctx, y, a, a) == TPU_OK);
    CHECK(tpu_vector_add(&ctx, y, a, a) == TPU_OK);
    CHECK(tiu(2, 18) == 0x00100002);
  }
}

/* Tiled matrices: the left's tiles run along K, the right's and the
 * result's along N. */
static void tiled_matrix(void) {
  setup(true);
  tpu_tensor a = matrix(TPU_I8, 2, 20, 0, 0); /* tiles of 16: 16 + 4 */
  tpu_tensor b = matrix(TPU_I8, 20, 5, 5, 64);
  tpu_tensor d, wrong, short_k;
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 5, 5, &d) == TPU_OK);
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 5, 16, &wrong) == TPU_OK);
  short_k = matrix(TPU_I8, 2, 19, 0, 0x100);
  CHECK(tpu_matmul_i8(&ctx, wrong, a, b) == TPU_EINVAL); /* tile 16, not 5 */
  CHECK(tpu_matmul_i8(&ctx, d, short_k, b) == TPU_EINVAL);
  CHECK(tpu_matmul_bf16(&ctx, d, a, b) == TPU_EINVAL);
  CHECK(tpu_matmul_i8(&ctx, d, a, b) == TPU_OK);
  CHECK(tiu(1, 6) == 0x01001002); /* result (2, 1, 1, 5) */
  CHECK(tiu(1, 7) == 0x10210050);
  CHECK(tiu(1, 11) == 0x20002002); /* left (2, 2, 1, 16) */
  CHECK(tiu(1, 12) == 0x14010001); /* right N 20 ... */
  CHECK(tiu(1, 13) == 0x40010010); /* ... C 1, H 1, W 4: the last tile */
  CHECK(tiu(1, 8) == 0x160 && tiu(1, 9) == 0x00200000 && tiu(1, 10) == 0);
  CHECK(tpu_store(&ctx, 0x200, d) == TPU_OK);
  CHECK(le32(ctx.config.tdma.cpu, 3 * 16 + 1) == 0x00012128);

  /* Single-tile left matrices must fill their tile width (unused trailing
   * columns fail on silicon); default tile width clamps to cols < 16 bytes. */
  tpu_tensor spare = matrix(TPU_I8, 2, 2, 16, 0x300);
  tpu_tensor fitted = matrix(TPU_I8, 2, 2, 0, 0x340);
  tpu_tensor right = matrix(TPU_I8, 2, 5, 5, 0x380);
  CHECK(tpu_matmul_i8(&ctx, d, spare, right) == TPU_EINVAL);
  CHECK(ctx.nt == 1);
  CHECK(tpu_matmul_i8(&ctx, d, fitted, right) == TPU_OK);
  CHECK(tiu(2, 12) == 0x02002001); /* left W 2, right N 2 */
}

/* 32-bit partial sums: start and middle write the I32 sum, finish writes an
 * I8 view of it. */
static void partial_sums(void) {
  setup(true);
  tpu_tensor a = matrix(TPU_I8, 2, 20, 0, 0);
  tpu_tensor b = matrix(TPU_I8, 20, 5, 5, 64);
  tpu_tensor sum, low, plain;
  CHECK(tpu_alloc_matrix(&ctx, TPU_I32, 2, 5, 5, &sum) == TPU_OK);
  CHECK(ctx.tensors[sum.index].plane_stride == 32);
  CHECK(tpu_alias(&ctx, sum, TPU_I8, &low) == TPU_OK);
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 5, 5, &plain) == TPU_OK);
  tpu_output o = {0};
  o.ps32 = TPU_PS32_MIDDLE;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_ESTATE); /* nothing yet */
  /* Writing only the narrow I8 alias does not ready all four I32 planes. */
  CHECK(tpu_load(&ctx, low, 0x500) == TPU_OK);
  o.ps32 = TPU_PS32_FINISH;
  CHECK(tpu_matmul_ex(&ctx, low, a, b, &o) == TPU_ESTATE);
  o.ps32 = TPU_PS32_MIDDLE;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_ESTATE);
  o.ps32 = TPU_PS32_START;
  o.shift = 2;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_EINVAL);
  o.shift = 0;
  o.relu = true;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_EINVAL);
  o.relu = false;
  CHECK(tpu_matmul_ex(&ctx, plain, a, b, &o) == TPU_EINVAL);
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_OK);
  o.ps32 = TPU_PS32_MIDDLE;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_OK);
  o.ps32 = TPU_PS32_FINISH;
  o.shift = 1;
  o.relu = true;
  CHECK(tpu_matmul_ex(&ctx, plain, a, b, &o) == TPU_ESTATE); /* unwritten */
  CHECK(tpu_load(&ctx, plain, 0x400) == TPU_OK);
  CHECK(tpu_matmul_ex(&ctx, plain, a, b, &o) == TPU_EINVAL); /* not I32 */
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_EINVAL);
  o.ps32 = (tpu_ps32)4;
  CHECK(tpu_matmul_ex(&ctx, sum, a, b, &o) == TPU_ERANGE);
  o.ps32 = TPU_PS32_FINISH;
  CHECK(tpu_matmul_ex(&ctx, low, a, b, &o) == TPU_OK);
  CHECK(tpu_store(&ctx, 0x200, low) == TPU_OK);
  /* PS32_FINISH overwrote plane 0 with quantized I8, invalidating I32 read. */
  CHECK(tpu_store(&ctx, 0x300, sum) == TPU_ESTATE);
  CHECK(ctx.nt == 3);
  CHECK((tiu(1, 27) & 0x1fffu) == 0x115f);   /* start, I32 result */
  CHECK((tiu(2, 27) & 0x1fffu) == 0x195f);   /* middle */
  CHECK((tiu(3, 27) & 0x11fffu) == 0x1095f); /* finish, ReLU */
  CHECK(((tiu(3, 24) >> 16) & 63u) == 1);
  CHECK(tiu(1, 18) == 0x00200001 && tiu(3, 18) == 0x00200001);

  /* No partial sums of BF16. */
  tpu_tensor x = matrix(TPU_BF16, 2, 3, 3, 0x300);
  tpu_tensor y = matrix(TPU_BF16, 3, 2, 2, 0x340);
  o = (tpu_output){0};
  o.ps32 = TPU_PS32_START;
  CHECK(tpu_matmul_ex(&ctx, sum, x, y, &o) == TPU_EINVAL);
}

static void bias_and_quantization(void) {
  setup(true);
  tpu_tensor a = matrix(TPU_I8, 2, 20, 0, 0);
  tpu_tensor b = matrix(TPU_I8, 20, 5, 5, 64);
  tpu_tensor d;
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 5, 5, &d) == TPU_OK);
  tpu_tensor bias = matrix(TPU_I16, 1, 5, 5, 0x200);
  tpu_tensor narrow = matrix(TPU_I8, 1, 5, 5, 0x240);
  tpu_tensor wide = matrix(TPU_I16, 1, 5, 8, 0x280); /* tiles of 8 */
  tpu_output o = {0};
  o.has_bias = true;
  o.bias = narrow;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &o) == TPU_EINVAL);
  o.bias = wide;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &o) == TPU_EINVAL);
  o.bias = d;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &o) == TPU_ESTATE); /* d unwritten */
  o.bias = bias;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &o) == TPU_OK);
  CHECK(((tiu(1, 24) >> 14) & 3u) == 3); /* three operands */
  CHECK(tiu(1, 10) == 384);
  CHECK(tiu(1, 1) == 0x00100010); /* bias N and C strides */
  CHECK(tiu(1, 2) == 0x00010005); /* H and W */
  CHECK(tiu(1, 3) == 0x60000010); /* its high plane, 16 bytes on */
  CHECK(tiu(1, 15) == 0x30005001);
  tpu_output q = {0};
  q.multiplier = 0x12345;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_EINVAL); /* ignored */
  q.per_channel = true;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_OK);
  CHECK(tiu(2, 26) == 0x12345);
  CHECK((tiu(2, 24) & 0x80000000u) != 0);
  /* Per-channel mode requires an I32 bias (hardware misreads I16 biases);
   * non-channel mode rejects I32 bias. */
  tpu_tensor bias32 = matrix(TPU_I32, 1, 5, 5, 0x2c0);
  q.has_bias = true;
  q.bias = bias;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_EINVAL);
  q.bias = bias32;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_OK);
  CHECK(((tiu(3, 24) >> 14) & 3u) == 3 && tiu(3, 1) == 0x00100010);
  o.bias = bias32;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &o) == TPU_EINVAL);
  CHECK(ctx.nt == 3);
  o.bias = bias;
  q.has_bias = false;
  q.shift = 32;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_ERANGE);
  tpu_tensor x = matrix(TPU_BF16, 2, 3, 3, 0x300);
  tpu_tensor y = matrix(TPU_BF16, 3, 2, 2, 0x340);
  tpu_tensor z;
  CHECK(tpu_alloc_matrix(&ctx, TPU_BF16, 2, 2, 2, &z) == TPU_OK);
  CHECK(tpu_matmul_ex(&ctx, z, x, y, &o) == TPU_EINVAL); /* no BF16 bias */
  q = (tpu_output){0};
  q.relu = true;
  CHECK(tpu_matmul_ex(&ctx, z, x, y, &q) == TPU_OK);

  /* A packed bias is a convolution's, even of a shape a matrix's passes. */
  tpu_tensor r = matrix(TPU_I8, 20, 1, 1, 0x380);
  tpu_tensor s;
  CHECK(tpu_alloc_matrix(&ctx, TPU_I8, 2, 1, 1, &s) == TPU_OK);
  tpu_output ob = {0};
  ob.has_bias = true;
  ob.bias = bias_input(1, 0x3c0);
  CHECK(tpu_matmul_ex(&ctx, s, a, r, &ob) == TPU_EINVAL);
  ob.bias = matrix(TPU_I16, 1, 1, 1, 0x3e0);
  CHECK(tpu_matmul_ex(&ctx, s, a, r, &ob) == TPU_OK);
}

static void vector_output(void) {
  setup(true);
  const tpu_shape s = {1, 8, 1, 16};
  tpu_tensor x = input(TPU_I8, s, 0), y = input(TPU_I8, s, 128);
  tpu_tensor r = alloc(TPU_I8, s);
  tpu_output o = {0};
  o.shift = 3;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_OK);
  o.relu = true;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_OK);
  o.relu = false;

  setup(true);
  x = input(TPU_I8, s, 0);
  y = input(TPU_I8, s, 128);
  tpu_tensor p = alloc(TPU_I16, s);
  r = alloc(TPU_I8, s);
  o.relu = true;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_OK);
  CHECK(((tiu(1, 24) >> 16) & 63u) == 3);
  CHECK((tiu(1, 27) & (1u << 16)) != 0);
  o.has_bias = true;
  o.bias = p;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_EINVAL);
  o.has_bias = false;
  o.ps32 = TPU_PS32_START;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_EINVAL);
  o.ps32 = TPU_PS32_OFF;
  o.shift = 32;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_ERANGE);
  o.shift = 0;
  o.relu = false;
  o.multiplier = 5;
  CHECK(tpu_vector_mul_ex(&ctx, r, x, y, &o) == TPU_EINVAL);
  tpu_output relu = {0};
  relu.relu = true;
  CHECK(tpu_vector_mac_ex(&ctx, p, x, y, &relu) == TPU_ESTATE);
  CHECK(tpu_vector_mul_const_ex(&ctx, r, x, 3, &relu) == TPU_OK);
  CHECK(tpu_vector_mul_const_ex(&ctx, r, x, 3, NULL) == TPU_OK);
  CHECK(ctx.nt == 3);
  CHECK((tiu(2, 27) & (1u << 16)) != 0 && (tiu(3, 27) & (1u << 16)) == 0);
  /* Widened 16-bit vector multiply rejects shift and ReLU (hardware ignores
   * them); MAC into a zeroed accumulator supports both. */
  tpu_output s3 = {0};
  s3.shift = 3;
  CHECK(tpu_vector_mul_ex(&ctx, p, x, y, &s3) == TPU_EINVAL);
  CHECK(tpu_vector_mul_ex(&ctx, p, x, y, &relu) == TPU_EINVAL);
  CHECK(tpu_vector_mul_const_ex(&ctx, p, x, 3, &s3) == TPU_EINVAL);
  CHECK(tpu_vector_mul_const_ex(&ctx, p, x, 3, &relu) == TPU_EINVAL);
  CHECK(ctx.nt == 3);
  CHECK(tpu_vector_mul_const(&ctx, p, x, 0) == TPU_OK);
  s3.relu = true;
  CHECK(tpu_vector_mac_ex(&ctx, p, x, y, &s3) == TPU_OK);
  CHECK(ctx.nt == 5);
  CHECK(((tiu(5, 24) >> 16) & 63u) == 3 && ((tiu(5, 24) >> 22) & 31u) == 0);
  CHECK((tiu(5, 27) & ((1u << 16) | (1u << 27))) == ((1u << 16) | (1u << 27)));
}

static void convolution(void) {
  setup(true);
  tpu_tensor x = input(TPU_I8, (tpu_shape){1, 3, 6, 9}, 0);
  tpu_tensor w = input(TPU_I8, (tpu_shape){1, 4, 6, 3}, 256);
  tpu_tensor d = alloc(TPU_I8, (tpu_shape){1, 4, 7, 6});
  tpu_conv_params p = {2, 3, 1, 2, 2, 2, 1, 2, 3, 4};
  CHECK(tpu_conv2d(&ctx, d, x, w, NULL) == TPU_EINVAL);
  CHECK(tpu_conv1d(&ctx, d, x, w, &p) == TPU_EINVAL);
  CHECK(tpu_depthwise_conv(&ctx, d, x, w, &p) == TPU_EINVAL);
  CHECK(tpu_conv2d(&ctx, d, x, x, &p) == TPU_EINVAL);
  p.kh = 5;
  CHECK(tpu_conv2d(&ctx, d, x, w, &p) == TPU_EINVAL);
  p.kh = 2;
  p.step_x = 0;
  CHECK(tpu_conv2d(&ctx, d, x, w, &p) == TPU_ERANGE);
  p.step_x = 2;
  p.dilation_y = 17;
  CHECK(tpu_conv2d(&ctx, d, x, w, &p) == TPU_ERANGE);
  p.dilation_y = 2;
  p.top = 16;
  CHECK(tpu_conv2d(&ctx, d, x, w, &p) == TPU_ERANGE);
  p.top = 1;
  CHECK(tpu_conv2d(&ctx, d, x, w, &p) == TPU_OK);
  CHECK((tiu(1, 24) & 0x3fe0u) == 0);
  CHECK(tiu(1, 4) == 0x00110000 && tiu(1, 5) == 0x43210000);
  CHECK(tiu(1, 10) == 0x09300000);
  CHECK((tiu(1, 12) >> 24) == 3 && tiu(1, 13) == 0x30020040);
  tpu_tensor filter = input(TPU_I8, (tpu_shape){1, 3, 2, 3}, 512);
  tpu_tensor y = alloc(TPU_I8, (tpu_shape){1, 3, 7, 6});
  CHECK(tpu_depthwise_conv(&ctx, y, x, filter, &p) == TPU_OK);
  CHECK((tiu(2, 24) & 0x3fe0u) == 0x420);
  CHECK(tpu_store(&ctx, 1024, y) == TPU_OK);

  tpu_tensor signal = input(TPU_BF16, (tpu_shape){1, 2, 1, 9}, 0);
  tpu_tensor kernel = input(TPU_BF16, (tpu_shape){1, 5, 3, 2}, 128);
  tpu_tensor result = alloc(TPU_BF16, (tpu_shape){1, 5, 1, 7});
  const tpu_conv_params one = {1, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  CHECK(tpu_conv1d(&ctx, result, signal, kernel, &one) == TPU_OK);
  CHECK((tiu(3, 24) & 0x40003fe0u) == 0x40000000);
  tpu_output o1d = {0};
  o1d.relu = true;
  CHECK(tpu_conv1d_ex(&ctx, result, signal, kernel, &one, &o1d) == TPU_OK);
  CHECK((tiu(4, 27) & (1u << 16)) != 0);
}

static void convolution_output(void) {
  setup(true);
  tpu_tensor x = input(TPU_I8, (tpu_shape){1, 3, 6, 9}, 0);
  tpu_tensor w = input(TPU_I8, (tpu_shape){1, 4, 6, 3}, 256);
  tpu_tensor d = alloc(TPU_I8, (tpu_shape){1, 4, 7, 6});
  tpu_tensor bias = bias_input(4, 512);
  tpu_tensor bad = bias_input(3, 576);
  tpu_tensor aligned = input(TPU_I16, (tpu_shape){1, 4, 1, 1}, 640);
  const tpu_conv_params p = {2, 3, 1, 2, 2, 2, 1, 2, 3, 4};
  tpu_output o = {0};
  o.has_bias = true;
  o.bias = bad;
  CHECK(tpu_conv2d_ex(&ctx, d, x, w, &p, &o) == TPU_EINVAL);
  /* Stride mode 2 reads the bias packed: an aligned one is refused. */
  o.bias = aligned;
  CHECK(tpu_conv2d_ex(&ctx, d, x, w, &p, &o) == TPU_EINVAL);
  o.bias = bias;
  o.shift = 4;
  o.relu = true;
  CHECK(tpu_conv2d_ex(&ctx, d, x, w, &p, &o) == TPU_OK);
  CHECK(((tiu(1, 24) >> 14) & 3u) == 3 && ((tiu(1, 24) >> 16) & 63u) == 4);
  CHECK((tiu(1, 27) & (1u << 16)) != 0);
  CHECK(tiu(1, 10) == (0x09300000u | 144u));
  /* One channel a lane: N stride 1, C stride 1, the high plane 1 on. */
  CHECK(tiu(1, 1) == 0x00010001 && tiu(1, 2) == 0x00010001);
  CHECK(tiu(1, 3) == 0x60000001);
  CHECK(tiu(1, 14) == 0x00400100 && tiu(1, 15) == 0x30001001);

  /* Partial sums: I32 accumulator with 48-byte plane stride; depthwise
   * partial sums are rejected because TPU_PS32_FINISH stalls the TIU. */
  tpu_tensor filter = input(TPU_I8, (tpu_shape){1, 3, 2, 3}, 640);
  tpu_tensor part = alloc(TPU_I32, (tpu_shape){1, 3, 7, 6});
  tpu_output start = {0};
  start.ps32 = TPU_PS32_START;
  CHECK(tpu_depthwise_conv_ex(&ctx, part, x, filter, &p, &start) == TPU_EINVAL);
  tpu_tensor sum = alloc(TPU_I32, (tpu_shape){1, 4, 7, 6});
  CHECK(tpu_conv2d_ex(&ctx, sum, x, w, &p, &start) == TPU_OK);
  CHECK((tiu(2, 27) & 0x1800u) == 0x1000u);
  CHECK(tiu(2, 18) == 0x00300001);

  /* A packed tensor is a convolution's bias and no other operand. */
  tpu_tensor low;
  CHECK(tpu_alias(&ctx, bias, TPU_I8, &low) == TPU_OK);
  const tpu_shape four = {1, 4, 1, 1};
  tpu_tensor e = input(TPU_I8, four, 704);
  tpu_tensor f = alloc(TPU_I8, four);
  CHECK(tpu_vector_copy(&ctx, f, low) == TPU_EINVAL);
  CHECK(tpu_vector_copy(&ctx, low, e) == TPU_EINVAL);
  CHECK(tpu_vector_max(&ctx, f, e, low) == TPU_EINVAL);
  CHECK(ctx.nt == 2);
  CHECK(tpu_vector_max(&ctx, f, e, e) == TPU_OK);
}

/* Stride mode 1 requires packed weights unless aligned and packed layouts
 * coincide; packed tensors are rejected as convolution inputs or outputs. */
static void convolution_weights(void) {
  setup(true);
  const tpu_conv_params k3 = {3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  tpu_tensor x = input(TPU_I8, (tpu_shape){1, 3, 5, 5}, 0);
  tpu_tensor d = alloc(TPU_I8, (tpu_shape){1, 20, 3, 3});
  const tpu_shape w20 = {1, 20, 9, 3}; /* 27 bytes a channel */
  tpu_tensor aligned = input(TPU_I8, w20, 0x100);
  tpu_tensor packed = packed_input(TPU_I8, w20, 0x400);
  CHECK(tpu_conv2d(&ctx, d, x, aligned, &k3) == TPU_EINVAL);
  CHECK(ctx.nt == 0);
  CHECK(tpu_conv2d(&ctx, d, x, packed, &k3) == TPU_OK);
  CHECK(ctx.nt == 1);
  CHECK(tiu(1, 9) >> 16 == ctx.tensors[packed.index].offset);
  /* Eight channels, one a lane: aligned weights read the same.  A ninth
   * shares lane 0. */
  tpu_tensor d8 = alloc(TPU_I8, (tpu_shape){1, 8, 3, 3});
  tpu_tensor w8 = input(TPU_I8, (tpu_shape){1, 8, 9, 3}, 0x700);
  CHECK(tpu_conv2d(&ctx, d8, x, w8, &k3) == TPU_OK);
  tpu_tensor d9 = alloc(TPU_I8, (tpu_shape){1, 9, 3, 3});
  tpu_tensor w9 = input(TPU_I8, (tpu_shape){1, 9, 9, 3}, 0x700);
  CHECK(tpu_conv2d(&ctx, d9, x, w9, &k3) == TPU_EINVAL);
  /* Sixteen input channels fill 144-byte blocks: so do aligned ones. */
  tpu_tensor x16 = input(TPU_I8, (tpu_shape){1, 16, 5, 5}, 0x800);
  tpu_tensor w16 = input(TPU_I8, (tpu_shape){1, 20, 9, 16}, 0x1000);
  CHECK(tpu_conv2d(&ctx, d, x16, w16, &k3) == TPU_OK);
  /* Depthwise weights of 9 bytes a channel. */
  tpu_tensor xd = input(TPU_I8, (tpu_shape){1, 20, 5, 5}, 0x2000);
  tpu_tensor wd = input(TPU_I8, (tpu_shape){1, 20, 3, 3}, 0x2400);
  tpu_tensor pd = packed_input(TPU_I8, (tpu_shape){1, 20, 3, 3}, 0x2400);
  CHECK(tpu_depthwise_conv(&ctx, d, xd, wd, &k3) == TPU_EINVAL);
  CHECK(tpu_depthwise_conv(&ctx, d, xd, pd, &k3) == TPU_OK);
  /* A packed input or result is refused. */
  tpu_tensor xp = packed_input(TPU_I8, (tpu_shape){1, 3, 5, 5}, 0);
  tpu_tensor dp;
  CHECK(tpu_alloc_packed(&ctx, TPU_I8, (tpu_shape){1, 20, 3, 3}, &dp) ==
        TPU_OK);
  CHECK(tpu_conv2d(&ctx, d, xp, packed, &k3) == TPU_EINVAL);
  CHECK(tpu_conv2d(&ctx, dp, x, packed, &k3) == TPU_EINVAL);
  CHECK(ctx.nt == 4);
}

static void pooling(void) {
  setup(true);
  const tpu_shape in = {1, 8, 4, 4}, out = {1, 8, 2, 2};
  const tpu_pool_params p = {2, 2, 2, 2, 0, 0, 0, 0};
  tpu_tensor x = input(TPU_I8, in, 0);
  tpu_tensor d = alloc(TPU_I8, out);
  tpu_tensor bf = input(TPU_BF16, in, 256), dbf = alloc(TPU_BF16, out);
  CHECK(tpu_pool_max(&ctx, dbf, bf, &p) == TPU_OK);
  CHECK(tpu_pool_max(&ctx, d, x, &p) == TPU_OK);

  setup(true);
  x = input(TPU_I8, in, 0);
  d = alloc(TPU_I8, out);
  tpu_tensor u = input(TPU_U8, in, 128), du = alloc(TPU_U8, out);
  tpu_tensor f = input(TPU_BF16, in, 256), df = alloc(TPU_BF16, out);
  CHECK(tpu_pool_max(&ctx, d, x, NULL) == TPU_EINVAL);
  CHECK(tpu_pool_max(&ctx, d, x, &p) == TPU_OK);             /* 1 */
  CHECK(tpu_pool_min(&ctx, d, x, &p) == TPU_OK);             /* 2 */
  CHECK(tpu_pool_avg(&ctx, d, x, &p, 0x80, NULL) == TPU_OK); /* 3 */
  CHECK(tpu_pool_max(&ctx, du, u, &p) == TPU_OK);            /* 4 */
  CHECK(tpu_pool_min(&ctx, du, u, &p) == TPU_OK);            /* 5 */
  CHECK(tpu_pool_min(&ctx, df, f, &p) == TPU_OK);            /* 6 */
  CHECK(tpu_pool_max(&ctx, df, f, &p) == TPU_OK);            /* 7 */
  const unsigned eu[7] = {0, 3, 1, 0, 3, 3, 0};
  /* BF16 uses largest finite pads (infinite pads yield 0x7f7f on hardware). */
  const uint32_t pad[7] = {0xff80, 0x007f, 0, 0, 0xff, 0x7f7f, 0xff7f};
  for (unsigned id = 1; id <= 7; ++id) {
    const uint32_t ctl = tiu(id, 24);
    CHECK(((ctl >> 5) & 15u) == 1 && ((ctl >> 9) & 31u) == eu[id - 1u]);
    CHECK(((ctl >> 14) & 3u) == (id == 3 ? 2u : 1u));
    CHECK((tiu(id, 5) & 0xffffu) == pad[id - 1u]);
    CHECK(tiu(id, 10) == (id == 3 ? 0x09320000u : 0x09300000u));
    CHECK(tiu(id, 12) == 0x01004004 && tiu(id, 13) == 0x20020080);
    CHECK(tiu(id, 7) == 0x10420020);
  }
  CHECK(tiu(3, 9) == 0xff800000); /* the I8 multiplier, sign-extended */

  const tpu_pool_params padded = {3, 3, 1, 1, 1, 1, 1, 1};
  tpu_tensor same = alloc(TPU_I8, in);
  CHECK(tpu_pool_max(&ctx, same, x, &padded) == TPU_OK);
  CHECK(tiu(8, 5) == 0x1111ff80);

  tpu_tensor small = alloc(TPU_I8, (tpu_shape){1, 8, 3, 3});
  tpu_tensor fewer = alloc(TPU_I8, (tpu_shape){1, 4, 2, 2});
  tpu_tensor wide = input(TPU_I16, in, 512);
  tpu_tensor wide_out = alloc(TPU_I16, out);
  tpu_pool_params bad = p;
  CHECK(tpu_pool_max(&ctx, x, x, &p) == TPU_EINVAL);
  CHECK(tpu_pool_max(&ctx, du, x, &p) == TPU_EINVAL);
  CHECK(tpu_pool_max(&ctx, small, x, &p) == TPU_EINVAL);
  CHECK(tpu_pool_max(&ctx, fewer, x, &p) == TPU_EINVAL);
  CHECK(tpu_pool_max(&ctx, wide_out, wide, &p) == TPU_EINVAL);
  CHECK(tpu_pool_avg(&ctx, d, x, &p, 256, NULL) == TPU_ERANGE);
  bad.kh = 0;
  CHECK(tpu_pool_max(&ctx, d, x, &bad) == TPU_ERANGE);
  bad = p;
  bad.step_x = 32;
  CHECK(tpu_pool_max(&ctx, d, x, &bad) == TPU_ERANGE);
  bad = p;
  bad.top = 16;
  CHECK(tpu_pool_max(&ctx, d, x, &bad) == TPU_ERANGE);
  tpu_output o = {0};
  o.shift = 2;
  o.relu = true;
  CHECK(tpu_pool_avg(&ctx, d, x, &p, 1, &o) == TPU_OK);
  CHECK(((tiu(9, 24) >> 16) & 63u) == 2 && (tiu(9, 27) & (1u << 16)) != 0);
  o.ps32 = TPU_PS32_START;
  CHECK(tpu_pool_avg(&ctx, d, x, &p, 1, &o) == TPU_EINVAL);
  CHECK(ctx.nt == 9);
}

static void bitwise(void) {
  setup(false);
  const tpu_shape s = {1, 8, 1, 16};
  tpu_tensor a = input(TPU_I8, s, 0), b = input(TPU_I8, s, 128);
  tpu_tensor y = alloc(TPU_I8, s);
  CHECK(tpu_vector_and(&ctx, y, a, b) == TPU_OK);

  setup(true);
  a = input(TPU_U8, s, 0);
  b = input(TPU_U8, s, 128);
  y = alloc(TPU_U8, s);
  tpu_tensor h = input(TPU_I16, s, 256), hh = alloc(TPU_I16, s);
  tpu_tensor f = input(TPU_BF16, s, 512), g = alloc(TPU_BF16, s);
  tpu_tensor big = input(TPU_I32, s, 1024), big_out = alloc(TPU_I32, s);
  CHECK(tpu_vector_and(&ctx, y, a, b) == TPU_OK);
  CHECK(tpu_vector_or(&ctx, y, a, b) == TPU_OK);
  CHECK(tpu_vector_xor(&ctx, y, a, b) == TPU_OK);
  CHECK(tpu_vector_ge(&ctx, y, a, b) == TPU_OK);
  CHECK(tpu_vector_ge(&ctx, g, f, f) == TPU_OK);
  CHECK(tpu_vector_and(&ctx, g, f, f) == TPU_EINVAL);
  CHECK(tpu_vector_xor(&ctx, hh, h, h) == TPU_EINVAL);
  CHECK(tpu_vector_or(&ctx, y, a, f) == TPU_EINVAL);
  CHECK(tpu_vector_copy(&ctx, big_out, big) == TPU_EINVAL);
  const unsigned eu[5] = {7, 8, 9, 11, 11};
  CHECK(ctx.nt == 5);
  for (unsigned id = 1; id <= 5; ++id)
    CHECK(((tiu(id, 24) >> 9) & 31u) == eu[id - 1u]);
}

/* Verify acceptance of supported TIU command/dtype/option combinations and
 * rejection of unsupported or hardware-broken encodings (see README.md). */
enum table_op {
  G_COPY,
  G_MUL_CONST,
  G_MUL,
  G_MAC,
  G_ADD,
  G_SUB,
  G_MAX,
  G_MIN,
  G_AND,
  G_GE,
  G_SHIFT,
  G_LOOKUP,
  G_MATMUL,
  G_CONV,
  G_DEPTHWISE,
  G_POOL_MAX,
  G_POOL_MIN,
  G_POOL_AVG
};
enum { O_SHIFT = 1, O_RELU = 2, O_BIAS = 4, O_PS32 = 8, O_QUANT = 16 };

enum table_verdict { PROVEN, REFUSED };

typedef struct {
  enum table_op op;
  tpu_dtype a, out;
  unsigned options;
  enum table_verdict verdict;
} table_case;

static int table_request(const table_case *g) {
  const tpu_shape v = {1, 8, 1, 16};
  tpu_output o = {0};
  o.shift = g->options & O_SHIFT ? 1u : 0u;
  o.relu = (g->options & O_RELU) != 0;
  o.ps32 = g->options & O_PS32 ? TPU_PS32_START : TPU_PS32_OFF;
  if (g->options & O_QUANT) {
    o.multiplier = 3;
    o.per_channel = true;
  }
  const tpu_conv_params k3 = {3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  const tpu_pool_params p2 = {2, 2, 2, 2, 0, 0, 0, 0};
  switch (g->op) {
    case G_COPY: {
      tpu_tensor a = input(g->a, v, 0), d = alloc(g->out, v);
      return tpu_vector_copy(&ctx, d, a);
    }
    case G_MUL_CONST: {
      tpu_tensor a = input(g->a, v, 0), d = alloc(g->out, v);
      return tpu_vector_mul_const(&ctx, d, a, 3);
    }
    case G_MUL:
    case G_ADD:
    case G_SUB:
    case G_MAX:
    case G_MIN:
    case G_AND:
    case G_GE: {
      tpu_tensor a = input(g->a, v, 0), b = input(g->a, v, 512);
      tpu_tensor d = alloc(g->out, v);
      switch (g->op) {
        case G_MUL:
          return tpu_vector_mul_ex(&ctx, d, a, b, &o);
        case G_ADD:
          return tpu_vector_add(&ctx, d, a, b);
        case G_SUB:
          return tpu_vector_sub(&ctx, d, a, b);
        case G_MAX:
          return tpu_vector_max(&ctx, d, a, b);
        case G_MIN:
          return tpu_vector_min(&ctx, d, a, b);
        case G_AND:
          return tpu_vector_and(&ctx, d, a, b);
        default:
          return tpu_vector_ge(&ctx, d, a, b);
      }
    }
    case G_MAC: {
      tpu_tensor a = input(g->a, v, 0), b = input(g->a, v, 128);
      tpu_tensor acc = input(g->out, v, 512);
      return tpu_vector_mac(&ctx, acc, a, b);
    }
    case G_SHIFT: {
      tpu_tensor a = input(g->a, v, 0), n = input(TPU_I8, v, 512);
      tpu_tensor d = alloc(g->out, v);
      return tpu_vector_shift(&ctx, d, a, n);
    }
    case G_LOOKUP: {
      tpu_tensor a = input(g->a, v, 0);
      tpu_tensor t = input(g->a, (tpu_shape){1, 8, 16, 16}, 1024);
      tpu_tensor d = alloc(g->out, v);
      return tpu_vector_lookup(&ctx, d, a, t);
    }
    case G_MATMUL: {
      tpu_tensor a = input(g->a, (tpu_shape){2, 1, 1, 3}, 0);
      tpu_tensor b = input(g->a, (tpu_shape){3, 1, 1, 2}, 64);
      tpu_tensor d = alloc(g->out, (tpu_shape){2, 1, 1, 2});
      if (g->options & O_BIAS) { /* I32 in channel mode */
        o.has_bias = true;
        o.bias = input(g->options & O_QUANT ? TPU_I32 : TPU_I16,
                       (tpu_shape){1, 1, 1, 2}, 128);
      }
      return tpu_matmul_ex(&ctx, d, a, b, &o);
    }
    case G_CONV: {
      tpu_tensor x = input(g->a, (tpu_shape){1, 3, 5, 5}, 0);
      tpu_tensor w = input(g->a, (tpu_shape){1, 4, 9, 3}, 256);
      tpu_tensor d = alloc(g->out, (tpu_shape){1, 4, 3, 3});
      if (g->options & O_BIAS) {
        o.has_bias = true;
        o.bias = bias_input(4, 1024);
      }
      return tpu_conv2d_ex(&ctx, d, x, w, &k3, &o);
    }
    case G_DEPTHWISE: {
      tpu_tensor x = input(g->a, (tpu_shape){1, 8, 5, 5}, 0);
      tpu_tensor w = input(g->a, (tpu_shape){1, 8, 3, 3}, 512);
      tpu_tensor d = alloc(g->out, (tpu_shape){1, 8, 3, 3});
      if (g->options & O_BIAS) {
        o.has_bias = true;
        o.bias = bias_input(8, 1024);
      }
      return tpu_depthwise_conv_ex(&ctx, d, x, w, &k3, &o);
    }
    default: {
      tpu_tensor x = input(g->a, (tpu_shape){1, 8, 4, 4}, 0);
      tpu_tensor d = alloc(g->out, (tpu_shape){1, 8, 2, 2});
      if (g->op == G_POOL_MAX) return tpu_pool_max(&ctx, d, x, &p2);
      if (g->op == G_POOL_MIN) return tpu_pool_min(&ctx, d, x, &p2);
      return tpu_pool_avg(&ctx, d, x, &p2, 1, &o);
    }
  }
}

static void silicon_table(void) {
  static const table_case cases[] = {
      {G_COPY, TPU_U8, TPU_U8, 0, PROVEN},
      {G_COPY, TPU_I8, TPU_I8, 0, PROVEN},
      {G_COPY, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_MUL_CONST, TPU_U8, TPU_U8, 0, PROVEN},
      {G_MUL_CONST, TPU_U8, TPU_U16, 0, PROVEN},
      {G_MUL_CONST, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MUL_CONST, TPU_I8, TPU_I16, 0, PROVEN},
      {G_MUL_CONST, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_MUL, TPU_U8, TPU_U16, 0, PROVEN},
      {G_MUL, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MUL, TPU_I8, TPU_I8, O_SHIFT, PROVEN},
      {G_MUL, TPU_I8, TPU_I8, O_RELU, PROVEN},
      {G_MUL, TPU_U8, TPU_U8, O_SHIFT | O_RELU, PROVEN},
      {G_MUL, TPU_I8, TPU_I16, 0, PROVEN},
      {G_MUL, TPU_BF16, TPU_BF16, O_RELU, PROVEN},
      {G_MAC, TPU_U8, TPU_U16, 0, PROVEN},
      {G_MAC, TPU_I8, TPU_I16, 0, PROVEN},
      {G_MAC, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_ADD, TPU_I16, TPU_I16, 0, PROVEN},
      {G_ADD, TPU_I16, TPU_I8, 0, PROVEN},
      {G_ADD, TPU_U16, TPU_U16, 0, PROVEN},
      {G_ADD, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_SUB, TPU_I16, TPU_I8, 0, PROVEN},
      {G_SUB, TPU_I16, TPU_I16, 0, PROVEN},
      {G_SUB, TPU_U16, TPU_U8, 0, PROVEN},
      {G_MAX, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MAX, TPU_U8, TPU_U8, 0, PROVEN},
      {G_MIN, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MIN, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_AND, TPU_U8, TPU_U8, 0, PROVEN},
      {G_AND, TPU_I8, TPU_I8, 0, PROVEN},
      {G_GE, TPU_U8, TPU_U8, 0, PROVEN},
      {G_GE, TPU_I8, TPU_I8, 0, PROVEN},
      {G_GE, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_SHIFT, TPU_I16, TPU_I16, 0, PROVEN},
      {G_LOOKUP, TPU_U8, TPU_U8, 0, PROVEN},
      {G_LOOKUP, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I8, 0, PROVEN},
      {G_MATMUL, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I8, O_SHIFT | O_RELU | O_BIAS, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I32, O_PS32, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I8, O_QUANT, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I8, O_QUANT | O_SHIFT | O_RELU | O_BIAS, PROVEN},
      {G_MATMUL, TPU_I8, TPU_I32, O_QUANT | O_PS32, REFUSED},
      {G_MATMUL, TPU_BF16, TPU_BF16, O_RELU, PROVEN},
      {G_CONV, TPU_I8, TPU_I8, 0, PROVEN},
      {G_CONV, TPU_I8, TPU_I8, O_SHIFT | O_RELU | O_BIAS, PROVEN},
      {G_CONV, TPU_I8, TPU_I32, O_PS32, PROVEN},
      {G_CONV, TPU_I8, TPU_I8, O_QUANT, REFUSED},
      {G_CONV, TPU_U8, TPU_U8, O_SHIFT | O_RELU | O_BIAS, PROVEN},
      {G_CONV, TPU_U8, TPU_I32, O_PS32, PROVEN},
      {G_CONV, TPU_BF16, TPU_BF16, O_RELU, PROVEN},
      {G_DEPTHWISE, TPU_I8, TPU_I8, 0, PROVEN},
      {G_DEPTHWISE, TPU_I8, TPU_I8, O_SHIFT | O_RELU | O_BIAS, PROVEN},
      {G_DEPTHWISE, TPU_I8, TPU_I32, O_PS32, REFUSED},
      {G_DEPTHWISE, TPU_I8, TPU_I8, O_QUANT, REFUSED},
      {G_DEPTHWISE, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_POOL_MAX, TPU_I8, TPU_I8, 0, PROVEN},
      {G_POOL_MAX, TPU_U8, TPU_U8, 0, PROVEN},
      {G_POOL_MAX, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_POOL_MIN, TPU_U8, TPU_U8, 0, PROVEN},
      {G_POOL_MIN, TPU_BF16, TPU_BF16, 0, PROVEN},
      {G_POOL_AVG, TPU_I8, TPU_I8, O_SHIFT, PROVEN},
      {G_POOL_AVG, TPU_U8, TPU_U8, O_SHIFT, PROVEN},
      {G_POOL_AVG, TPU_I8, TPU_I8, O_SHIFT | O_RELU, PROVEN},
      {G_POOL_AVG, TPU_BF16, TPU_BF16, O_RELU, PROVEN},
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    setup(true);
    const int want = cases[i].verdict == REFUSED ? TPU_EINVAL : TPU_OK;
    const int rc = table_request(&cases[i]);
    if (rc != want) printf("table case %u: %d\n", i, rc);
    CHECK(rc == want);
  }
}

/* Rejected requests must emit no commands; per-channel quantization is valid
 * on TPU_PS32_FINISH. */
static void refusal_order(void) {
  const tpu_conv_params k3 = {3, 3, 1, 1, 1, 1, 0, 0, 0, 0};
  setup(true);
  tpu_tensor a = input(TPU_I8, (tpu_shape){2, 1, 1, 3}, 0);
  tpu_tensor b = input(TPU_I8, (tpu_shape){3, 1, 1, 2}, 64);
  tpu_tensor d = alloc(TPU_I8, (tpu_shape){2, 1, 1, 2});
  tpu_output q = {0};
  q.per_channel = true;
  q.multiplier = 3;
  q.shift = 32;
  CHECK(tpu_matmul_ex(&ctx, d, a, b, &q) == TPU_ERANGE);
  tpu_tensor x = input(TPU_U8, (tpu_shape){1, 3, 5, 5}, 128);
  tpu_tensor w = input(TPU_U8, (tpu_shape){1, 4, 9, 3}, 256);
  tpu_tensor sum = alloc(TPU_I32, (tpu_shape){1, 4, 3, 3});
  tpu_output start = {0};
  start.ps32 = TPU_PS32_START;
  start.relu = true; /* not while a partial sum builds */
  CHECK(tpu_conv2d_ex(&ctx, sum, x, w, &k3, &start) == TPU_EINVAL);
  tpu_tensor xd = input(TPU_I8, (tpu_shape){1, 8, 5, 5}, 0);
  tpu_tensor wd = input(TPU_I8, (tpu_shape){1, 8, 3, 3}, 512);
  tpu_tensor y = alloc(TPU_I8, (tpu_shape){1, 8, 3, 3});
  tpu_output ob = q;
  ob.shift = 1;
  ob.has_bias = true;
  ob.bias = bias_input(3, 1024); /* the wrong shape */
  CHECK(tpu_depthwise_conv_ex(&ctx, y, xd, wd, &k3, &ob) == TPU_EINVAL);
  /* BF16 takes no channel mode. */
  tpu_tensor f = input(TPU_BF16, (tpu_shape){2, 1, 1, 3}, 1536);
  tpu_tensor g = input(TPU_BF16, (tpu_shape){3, 1, 1, 2}, 1600);
  tpu_tensor h = alloc(TPU_BF16, (tpu_shape){2, 1, 1, 2});
  q.shift = 0;
  CHECK(tpu_matmul_ex(&ctx, h, f, g, &q) == TPU_EINVAL);
  CHECK(ctx.nt == 0);
  /* Channel mode at a partial sum's finish. */
  tpu_tensor part = alloc(TPU_I32, (tpu_shape){2, 1, 1, 2});
  tpu_tensor low;
  CHECK(tpu_alias(&ctx, part, TPU_I8, &low) == TPU_OK);
  tpu_output begin = {0};
  begin.ps32 = TPU_PS32_START;
  CHECK(tpu_matmul_ex(&ctx, part, a, b, &begin) == TPU_OK);
  tpu_output end = {0};
  end.ps32 = TPU_PS32_FINISH;
  end.per_channel = true;
  end.multiplier = 0x40000000u;
  CHECK(tpu_matmul_ex(&ctx, low, a, b, &end) == TPU_OK);
  CHECK(ctx.nt == 2);
}

int main(void) {
  silicon_table();
  refusal_order();
  reference(false);
  reference(true);
  vectors();
  bounds();
  plain_matrix(TPU_I8);
  plain_matrix(TPU_BF16);
  tiled_matrix();
  partial_sums();
  bias_and_quantization();
  vector_output();
  convolution();
  convolution_output();
  convolution_weights();
  pooling();
  bitwise();
  return check_result("tpu compute");
}

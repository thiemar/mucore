/* Host tests for TPU driver configuration, batch ownership, local layout,
 * DDR range tracking, dependency waits, and descriptor grouping. */
#include "fixture.h"

static const tpu_shape one = {1, 1, 1, 1};
static tpu_view *const no_reads[3] = {NULL, NULL, NULL};

/* Verify a rejected configuration leaves ctx untouched and restore baseline. */
static void reject(tpu_config *cfg, int expected) {
  static tpu_context ctx;
  static unsigned char original[sizeof(ctx)];
  fill_bytes(&ctx, 0x5a, sizeof(ctx));
  copy_bytes(original, &ctx, sizeof(ctx));
  CHECK(tpu_init(&ctx, cfg) == expected);
  CHECK(same_bytes(&ctx, original, sizeof(ctx)));
  *cfg = fixture();
}

static void accept(const tpu_config *cfg) {
  static tpu_context ctx;
  fill_bytes(&ctx, 0x5a, sizeof(ctx));
  CHECK(tpu_init(&ctx, cfg) == TPU_OK);
  CHECK(ctx.state == TPU_IDLE && !ctx.generation && !ctx.count);
  CHECK(!ctx.diag.raw && !ctx.diag.d_ctrl && !ctx.diag.groups);
}

static void check_config(void) {
  tpu_config cfg = fixture();
  static _Alignas(64) tpu_context ctx;
  CHECK(tpu_init(NULL, &cfg) == TPU_EINVAL);
  CHECK(tpu_init(&ctx, NULL) == TPU_EINVAL);
  CHECK(tpu_begin(NULL) == TPU_EINVAL);

  cfg.port.prepare = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.release = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.recover = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.read32 = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.write32 = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.barrier = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.cache = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.ticks = NULL;
  reject(&cfg, TPU_EINVAL);
  cfg.port.idle = NULL; /* optional */
  accept(&cfg);
  cfg.flags = UINT32_MAX;
  reject(&cfg, TPU_EINVAL);
  /* Every bit outside TPU_FLAGS (including bit 0) must be rejected. */
  for (unsigned bit = 0; bit < 32u; ++bit) {
    cfg.flags = 1u << bit;
    if (TPU_FLAGS & cfg.flags) {
      accept(&cfg);
    } else {
      reject(&cfg, TPU_EINVAL);
    }
  }
  cfg.flags = TPU_FLAGS;
  accept(&cfg);
  cfg.poll_limit = 0;
  reject(&cfg, TPU_EINVAL);
  cfg.cache_line = 0;
  reject(&cfg, TPU_EINVAL);
  cfg.cache_line = 48;
  reject(&cfg, TPU_EINVAL);
  cfg.group_limit = TPU_GROUP_COMMANDS + 1u;
  reject(&cfg, TPU_EINVAL);
  cfg.group_limit = 1;
  accept(&cfg);
  cfg.dram.bytes = 0;
  reject(&cfg, TPU_EINVAL);
  cfg.dram.base = UINT64_MAX - 63u;
  reject(&cfg, TPU_EINVAL);
  cfg.data.cpu = NULL;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.cpu = NULL; /* non-zero bus or bytes still requests a TIU list */
  reject(&cfg, TPU_ERANGE);
  cfg.tdma = (tpu_buffer){0};
  reject(&cfg, TPU_ERANGE);
  cfg.data.bytes = 0;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bytes = SIZE_MAX;
  reject(&cfg, TPU_ERANGE);

  /* CPU and bus address spaces must be disjoint, including partial overlaps. */
  cfg.tdma.cpu = (unsigned char *)cfg.data.cpu + 64;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.cpu = cfg.tdma.cpu;
  reject(&cfg, TPU_ERANGE);
  cfg.tdma.bus = cfg.data.bus + cfg.data.bytes - 64;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.bus = cfg.data.bus;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.bus = cfg.tdma.bus;
  reject(&cfg, TPU_ERANGE);
  cfg.data.cpu = &ctx;
  cfg.data.bytes = 64;
  CHECK(tpu_init(&ctx, &cfg) == TPU_ERANGE);
}

/* Buffers must reside inside config.dram. */
static void check_dram(void) {
  tpu_config cfg = fixture();
  cfg.dram = (tpu_window){0x80000000u, 0x10000000u};
  accept(&cfg);
  cfg.dram = (tpu_window){0x82000200u, 0x113e00u}; /* tiu to data's end */
  accept(&cfg);
  cfg.dram = (tpu_window){0x82000200u, 0x113dc0u};
  reject(&cfg, TPU_ERANGE);
  cfg.dram = (tpu_window){0x82000240u, 0x200000u}; /* starts inside tiu */
  reject(&cfg, TPU_ERANGE);
  cfg.tiu = (tpu_buffer){0}; /* no TIU list: only data and tdma count */
  cfg.dram = (tpu_window){0x82000300u, 0x113d00u};
  accept(&cfg);
}

static void check_widths(void) {
  const uint64_t max_data = UINT64_C(1) << 40;
  const uint64_t max_tdma = UINT64_C(1) << 38;
  tpu_config cfg = fixture();
  cfg.data.bus = max_data - cfg.data.bytes;
  accept(&cfg);
  cfg.data.bus += 64;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bus = UINT64_MAX - 63;
  reject(&cfg, TPU_ERANGE);
  cfg.tdma.bus = max_tdma - cfg.tdma.bytes;
  accept(&cfg);
  cfg.tdma.bus += 64;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.bus = max_data - cfg.tiu.bytes;
  accept(&cfg);
  cfg.tiu.bus = max_data;
  reject(&cfg, TPU_ERANGE);

  /* Exclude TPU SRAM, MMIO register pages, and their aliases. */
  cfg.data.bus = 0x0c000000u - cfg.data.bytes;
  accept(&cfg);
  cfg.data.bus += 64;
  reject(&cfg, TPU_ERANGE);
  cfg.tdma.bus = TPU_TDMA_BASE;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bus = 0x0fffffc0;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bus = 0x10000000;
  accept(&cfg);

  cfg.data.cpu = (unsigned char *)cfg.data.cpu + 1;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bytes--;
  reject(&cfg, TPU_ERANGE);
  cfg.data.bus++;
  reject(&cfg, TPU_ERANGE);
  cfg.cache_line = 16;
  cfg.tdma.bus += 16;
  reject(&cfg, TPU_ERANGE);
  cfg.tiu.bus = 0x83000040;
  reject(&cfg, TPU_ERANGE);
  cfg.cache_line = 16;
  cfg.tdma.bytes = 48;
  reject(&cfg, TPU_ERANGE);
  cfg.cache_line = 16;
  cfg.tiu.bytes = 224;
  reject(&cfg, TPU_ERANGE);
  cfg.cache_line = 16;
  cfg.tiu.bytes = 240; /* 112-byte command plus 128-byte tail */
  cfg.tdma.bytes = 64;
  accept(&cfg);
}

static void check_handles(void) {
  static tpu_context ctx, other;
  tpu_config cfg = fixture();
  tpu_tensor a, b, stale;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_ESTATE);
  CHECK(tpu_memcpy(&ctx, 16, 0, 16) == TPU_ESTATE);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_OK);
  CHECK(tpu_store(&ctx, 0, a) == TPU_ESTATE);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);
  CHECK(tpu_store(&ctx, 64, a) == TPU_OK);
  CHECK(ctx.nd == 2 && ctx.count == 1);
  stale = a;
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(!ctx.nd && !ctx.nt && !ctx.local_end && !ctx.count);
  CHECK(!ctx.nreads && !ctx.nwrites && ctx.ngroups == 1);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_OK);
  CHECK(stale.index == a.index && stale.generation != a.generation);
  CHECK(tpu_load(&ctx, stale, 0) == TPU_ESTATE);
  CHECK(tpu_store(&ctx, 0, a) == TPU_ESTATE);

  b = a;
  b.owner = &other;
  CHECK(tpu_load(&ctx, b, 0) == TPU_ESTATE);
  b = a;
  b.index = ctx.count;
  CHECK(tpu_load(&ctx, b, 0) == TPU_ESTATE);
  b.index = UINT32_MAX;
  CHECK(tpu_load(&ctx, b, 0) == TPU_ESTATE);
  CHECK(!ctx.nd && !ctx.tensors[a.index].ready);

  /* Inject UINT64_MAX - 1 to verify generation wrap rejection. */
  ctx.generation = UINT64_MAX - 1u;
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_ERANGE);
  CHECK(ctx.generation == UINT64_MAX && ctx.nd == 1 && ctx.count == 1);
  CHECK(tpu_store(&ctx, 64, a) == TPU_OK);
}

static void check_layout(void) {
  static tpu_context ctx;
  static unsigned char original[sizeof(ctx)];
  tpu_config cfg = fixture();
  tpu_tensor a, b;
  const tpu_shape s = {3, 9, 3, 7};
  fill_bytes(&ctx, 0, sizeof(ctx));
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_local_at(&ctx, TPU_I16, s, 32, &a) == TPU_OK);
  const tpu_view *v = &ctx.tensors[a.index];
  CHECK(v->offset == 32 && v->w_stride == 1 && v->h_stride == 7);
  CHECK(v->c_stride == 32 && v->n_stride == 64);
  CHECK(v->plane_stride == 192 && v->bytes == 384);
  CHECK(v->root == a.index && !v->cols);
  CHECK(ctx.local_end == 416);

  b = a;
  copy_bytes(original, &ctx, sizeof(ctx));
  CHECK(tpu_alloc(&ctx, TPU_U8, s, NULL) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, (tpu_dtype)99, s, &b) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){0, 8, 1, 1}, &b) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){1, UINT32_MAX, 1, 1}, &b) ==
        TPU_ERANGE);
  CHECK(tpu_alloc(&ctx, TPU_BF16, (tpu_shape){1, 1, 1, 32768}, &b) ==
        TPU_ERANGE);
  CHECK(tpu_alloc(&ctx, TPU_U16, (tpu_shape){32768, 1, 1, 1}, &b) ==
        TPU_ERANGE);
  CHECK(tpu_alloc(&ctx, TPU_I32, (tpu_shape){16384, 1, 1, 1}, &b) ==
        TPU_ERANGE);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){65535, 65535, 65535, 65535}, &b) ==
        TPU_ENOSPC);
  CHECK(tpu_local_at(&ctx, TPU_U8, one, 17, &b) == TPU_ERANGE);
  CHECK(tpu_local_at(&ctx, TPU_U8, one, TPU_LOCAL_BYTES, &b) == TPU_ERANGE);
  CHECK(tpu_local_at(&ctx, TPU_U8, one, 400, &b) == TPU_EINVAL);
  CHECK(tpu_local_at(&ctx, TPU_U8, s, 16, &b) == TPU_EINVAL);
  CHECK(b.owner == a.owner && b.index == a.index &&
        b.generation == a.generation);
  CHECK(same_bytes(original, &ctx, sizeof(ctx)));

  /* A placement in an earlier hole keeps the high-water mark. */
  CHECK(tpu_local_at(&ctx, TPU_U8, one, 16, &b) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_BF16, s, &b) == TPU_OK);
  v = &ctx.tensors[b.index];
  CHECK(v->offset == 416 && v->w_stride == 2 && v->h_stride == 14);
  CHECK(v->c_stride == 48 && v->n_stride == 96 && v->bytes == 288);

  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){1, 8, 128, 256}, &a) == TPU_OK);
  CHECK(ctx.local_end == 32768 && ctx.count == 1);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, NULL) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, (tpu_dtype)99, one, &a) == TPU_EINVAL);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_ENOSPC);
  CHECK(ctx.local_end == 32768 && ctx.count == 1);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  for (unsigned i = 0; i < 64; ++i) {
    CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_OK);
    CHECK(a.index == i && ctx.tensors[i].offset == 16u * i);
  }
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &a) == TPU_ENOSPC);
  CHECK(a.index == 63 && ctx.count == 64 && ctx.local_end == 1024);
}

/* Packed tensors omit 16-byte per-channel rounding (e.g. contiguous bias
 * planes per lane), while total reservation remains 16-byte aligned. */
static void check_packed_layout(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor a, b, c;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, (tpu_shape){1, 20, 1, 1}, &a) ==
        TPU_OK);
  const tpu_view *v = &ctx.tensors[a.index];
  CHECK(v->dtype == TPU_I16 && v->packed && !v->cols && v->offset == 0);
  CHECK(v->shape.n == 1 && v->shape.c == 20 && v->shape.h == 1 &&
        v->shape.w == 1);
  CHECK(v->w_stride == 1 && v->h_stride == 1 && v->c_stride == 1);
  CHECK(v->n_stride == 3 && v->plane_stride == 3); /* three channels a lane */
  CHECK(v->bytes == 16 && ctx.local_end == 16);
  CHECK(tpu_alloc(&ctx, TPU_U8, one, &b) == TPU_OK);
  CHECK(ctx.tensors[b.index].offset == 16 && !ctx.tensors[b.index].packed);
  CHECK(ctx.tensors[b.index].c_stride == 16);
  CHECK(tpu_packed_at(&ctx, TPU_I16, (tpu_shape){1, 200, 1, 1}, 64, &c) ==
        TPU_OK); /* 25 a lane */
  v = &ctx.tensors[c.index];
  CHECK(v->n_stride == 25 && v->plane_stride == 25 && v->bytes == 64);
  CHECK(ctx.local_end == 128);
  const tpu_shape bias8 = {1, 8, 1, 1};
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, (tpu_shape){1, 0, 1, 1}, &b) ==
        TPU_EINVAL);
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, (tpu_shape){1, 65536, 1, 1}, &b) ==
        TPU_ERANGE);
  CHECK(tpu_alloc_packed(&ctx, (tpu_dtype)99, bias8, &b) == TPU_EINVAL);
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, bias8, NULL) == TPU_EINVAL);
  CHECK(tpu_packed_at(&ctx, TPU_I16, bias8, 136, &b) == TPU_ERANGE);
  CHECK(tpu_packed_at(&ctx, TPU_I16, bias8, 112, &b) == TPU_EINVAL);
  CHECK(ctx.count == 3 && ctx.local_end == 128);
  /* Weights of 27 bytes a channel, three channels a lane; BF16 rows. */
  CHECK(tpu_alloc_packed(&ctx, TPU_I8, (tpu_shape){1, 20, 9, 3}, &b) == TPU_OK);
  v = &ctx.tensors[b.index];
  CHECK(v->offset == 128 && v->h_stride == 3 && v->c_stride == 27);
  CHECK(v->n_stride == 81 && v->bytes == 96 && ctx.local_end == 224);
  CHECK(tpu_alloc_packed(&ctx, TPU_BF16, (tpu_shape){2, 3, 1, 5}, &b) ==
        TPU_OK);
  v = &ctx.tensors[b.index];
  CHECK(v->w_stride == 2 && v->h_stride == 10 && v->c_stride == 10);
  CHECK(v->n_stride == 10 && v->bytes == 32 && ctx.local_end == 256);
  CHECK(tpu_alias(&ctx, a, TPU_I8, &b) == TPU_OK);
  CHECK(ctx.tensors[b.index].packed && ctx.tensors[b.index].c_stride == 1);

  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){1, 8, 128, 256}, &a) == TPU_OK);
  CHECK(tpu_alloc_packed(&ctx, TPU_I16, bias8, &b) == TPU_ENOSPC);
  CHECK(ctx.count == 1);
}

/* I32 uses four byte planes; aliases share storage, strides, and root. */
static void check_alias(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor sum, low, wide, again;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_I32, (tpu_shape){2, 9, 1, 5}, &sum) == TPU_OK);
  const tpu_view *v = &ctx.tensors[sum.index];
  CHECK(v->c_stride == 16 && v->n_stride == 32 && v->plane_stride == 64);
  CHECK(v->bytes == 256 && ctx.local_end == 256);
  CHECK(tpu_alias(&ctx, sum, TPU_I8, &low) == TPU_OK);
  const tpu_view *l = &ctx.tensors[low.index];
  CHECK(l->root == sum.index && l->offset == v->offset);
  CHECK(l->plane_stride == 64 && l->dtype == TPU_I8 && ctx.local_end == 256);
  CHECK(tpu_alias(&ctx, sum, TPU_BF16, &wide) == TPU_EINVAL);
  CHECK(tpu_alias(&ctx, low, TPU_I16, &wide) == TPU_EINVAL);
  CHECK(tpu_alias(&ctx, sum, (tpu_dtype)9, &wide) == TPU_EINVAL);
  CHECK(tpu_alias(&ctx, low, TPU_U8, &again) == TPU_OK);
  CHECK(ctx.tensors[again.index].root == sum.index);
  /* Readiness tracks initialized byte planes on the root: writing a narrow I8
   * alias readies only plane 0, not the wider I32 root. */
  CHECK(tpu_store(&ctx, 0, low) == TPU_ESTATE);
  CHECK(tpu_load(&ctx, low, 0) == TPU_OK);
  CHECK(tpu_store(&ctx, 512, low) == TPU_OK);
  CHECK(tpu_store(&ctx, 512, again) == TPU_OK);
  CHECK(tpu_store(&ctx, 512, sum) == TPU_ESTATE);
  CHECK(tpu_load(&ctx, sum, 0) == TPU_OK); /* four planes of 90 bytes */
  CHECK(le32(cfg.tdma.cpu, 3 * 16 + 13) == 8); /* N 2 x 4 planes */
  CHECK(tpu_store(&ctx, 1024, again) == TPU_OK);
  CHECK(le32(cfg.tdma.cpu, 4 * 16 + 13) == 2);
  CHECK(tpu_store(&ctx, 2048, sum) == TPU_OK);
}

static void check_transfer_only(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  const uint32_t dummy[28] = {0};
  cfg.tiu = (tpu_buffer){0};
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
  CHECK(tpui_emit_tiu(&ctx, dummy, no_reads, NULL) == TPU_ENOSPC);
  CHECK(ctx.nt == 0 && ctx.nd == 1);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  const unsigned char *p = cfg.tdma.cpu;
  CHECK(p[0] == 0x9d);
  /* A finalized batch may still grow after a failed prepare. */
  CHECK(tpu_memcpy(&ctx, 128, 64, 64) == TPU_EHAZARD); /* reads 64..127 */
  CHECK(tpu_memcpy(&ctx, 128, 0, 64) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(p[0] == 0x91 && p[64] == 0x9d);
}

static void check_tiu_tail(void) {
  /* Scheduling only: these placeholders are never submitted. */
  _Alignas(256) static unsigned char list[384];
  const uint32_t dummy[28] = {0};
  static tpu_context ctx;
  tpu_config cfg = fixture();
  cfg.tiu = (tpu_buffer){list, 0x84000000, sizeof(list)};
  fill_bytes(list, 0xa5, sizeof(list));
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpui_emit_tiu(&ctx, dummy, no_reads, NULL) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(list[96] == 0x17 && list[100] == 1);
  for (unsigned i = 112; i < 240; ++i) CHECK(list[i] == 0);
  CHECK(list[240] == 0xa5);
  CHECK(tpui_emit_tiu(&ctx, dummy, no_reads, NULL) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(tpui_emit_tiu(&ctx, dummy, no_reads, NULL) == TPU_ENOSPC);
  CHECK(ctx.nt == 2 && !ctx.nd);
  CHECK(list[96] == 0x05 && list[208] == 0x17 && list[212] == 2);
  for (unsigned i = 224; i < 352; ++i) CHECK(list[i] == 0);
  CHECK(list[352] == 0xa5);
}

/* Reaching 65,535 commands closes the group and opens group 1 at ID 1. */
static void check_last_id(void) {
  _Alignas(64) static unsigned char list[65536u * 64u];
  static tpu_context ctx;
  tpu_config cfg = fixture();
  const uint32_t dummy[28] = {0};
  cfg.tdma = (tpu_buffer){list, 0x84000000, sizeof(list)};
  fill_bytes(list, 0xa5, sizeof(list));
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  for (unsigned i = 1; i <= 65535; ++i) {
    CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
    const unsigned char *p = list + (size_t)(i - 1u) * 64u;
    CHECK(p[0] == 0x91 && p[1] == 4);
    CHECK(p[2] == (i & 255u) && p[3] == (i >> 8));
  }
  CHECK(ctx.ngroups == 1 && ctx.groups[0].nd == 65535);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
  CHECK(ctx.ngroups == 2 && ctx.groups[1].nd == 1);
  CHECK(ctx.groups[1].tdma_offset == (size_t)65535u * 64u);
  CHECK(list[(size_t)65534u * 64u] == 0x9d); /* the first group sealed */
  CHECK(list[65535u * 64u + 2] == 1 && list[65535u * 64u + 3] == 0);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_ENOSPC);            /* list full */
  CHECK(tpui_emit_tiu(&ctx, dummy, no_reads, NULL) == TPU_OK); /* group 2 */
  CHECK(ctx.groups[1].nt == 1 && ctx.groups[1].tiu_offset == 0);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(ctx.nd == 65536 && ctx.nt == 1);
  CHECK(list[(size_t)65535u * 64u] == 0x9d);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 64, 0, 64) == TPU_OK);
  CHECK(ctx.nd == 1 && list[2] == 1 && list[3] == 0);
}

/* Verify multi-group splitting: IDs reset, waits stay within a group, and TIU
 * lists align to 256-byte boundaries. */
static void check_groups(void) {
  _Alignas(256) static unsigned char tiu[2048];
  static tpu_context ctx;
  tpu_config cfg = fixture();
  cfg.tiu = (tpu_buffer){tiu, 0x82100000, sizeof(tiu)};
  cfg.group_limit = 2;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  const tpu_shape s = {1, 8, 1, 16};
  tpu_tensor x, y;
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &x) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &y) == TPU_OK);
  /* A group closes when either engine has group_limit commands. */
  CHECK(tpu_load(&ctx, x, 0) == TPU_OK);        /* g0 D1 */
  CHECK(tpu_vector_copy(&ctx, y, x) == TPU_OK); /* g0 T1 waits D1 */
  CHECK(tpu_store(&ctx, 0x1000, y) == TPU_OK);  /* g0 D2 waits T1 */
  CHECK(tpu_vector_copy(&ctx, x, y) == TPU_OK); /* g1 T1 */
  CHECK(tpu_vector_copy(&ctx, y, x) == TPU_OK); /* g1 T2 */
  CHECK(tpu_store(&ctx, 0x2000, y) == TPU_OK);  /* g2 D1 */
  CHECK(tpu_store(&ctx, 0x3000, x) == TPU_OK);  /* g2 D2 */
  CHECK(tpu_store(&ctx, 0x3800, x) == TPU_OK);  /* g3 D1 */
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  CHECK(ctx.ngroups == 4 && ctx.nd == 5 && ctx.nt == 3);
  const tpu_group *g = ctx.groups;
  CHECK(g[0].nd == 2 && g[0].nt == 1 && g[0].tdma_offset == 0 &&
        g[0].tiu_offset == 0);
  /* 112 + 128 = 240 bytes, rounded up to 256 */
  CHECK(g[1].nd == 0 && g[1].nt == 2 && g[1].tdma_offset == 128 &&
        g[1].tiu_offset == 256);
  /* 256 + 2 x 112 + 128 = 608, rounded up to 768 */
  CHECK(g[2].nd == 2 && g[2].nt == 0 && g[2].tdma_offset == 128 &&
        g[2].tiu_offset == 768);
  CHECK(g[3].nd == 1 && g[3].nt == 0 && g[3].tdma_offset == 256);
  const unsigned char *d = cfg.tdma.cpu;
  /* IDs restart and END closes each group; serial waits count only the
   * group's own commands of the other engine. */
  CHECK(le32(d, 0) == 0x00010011 && le32(d, 1) == 0x00000028);
  CHECK(le32(d, 16) == 0x0002005d && le32(d, 17) == 0x00010028);
  CHECK(le32(d, 32) == 0x00010051 && le32(d, 33) == 0x00000028);
  CHECK(le32(d, 48) == 0x0002005d && le32(d, 49) == 0x00000028);
  CHECK(le32(d, 64) == 0x0001005d && le32(d, 65) == 0x00000028);
  CHECK((tiu[96] & 0x12) == 0x12 && le32(tiu, 25) == 0x00010001);
  CHECK((tiu[256 + 96] & 0x12) == 0 && le32(tiu, 64 + 25) == 0x00000001);
  CHECK((tiu[368 + 96] & 0x12) == 0x12 && le32(tiu, 92 + 25) == 0x00000002);
  for (unsigned i = 112; i < 240; ++i) CHECK(tiu[i] == 0);
  for (unsigned i = 480; i < 608; ++i) CHECK(tiu[i] == 0);
  /* A full table of groups. */
  CHECK(tpu_begin(&ctx) == TPU_OK);
  for (unsigned i = 0; i < 2u * TPU_MAX_GROUPS; ++i)
    CHECK(tpu_memcpy(&ctx, 0x2000, 0, 64) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x2000, 0, 64) == TPU_ENOSPC);
  CHECK(ctx.ngroups == TPU_MAX_GROUPS && ctx.nd == 2u * TPU_MAX_GROUPS);
}

/* Without TPU_GLOBAL_RAW, reject reads overlapping prior batch DDR writes. */
static void check_hazards(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  tpu_tensor a;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x100, 0, 64) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x200, 0x13f, 1) == TPU_EHAZARD);
  CHECK(tpu_memcpy(&ctx, 0x200, 0x140, 64) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x100, 0x200, 64) == TPU_EHAZARD);
  CHECK(tpu_memcpy(&ctx, 0x0, 0x300, 64) == TPU_OK); /* WAR: allowed */
  CHECK(tpu_alloc(&ctx, TPU_U8, (tpu_shape){1, 1, 1, 64}, &a) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0x20) == TPU_EHAZARD);
  CHECK(tpu_load(&ctx, a, 0x400) == TPU_OK);
  CHECK(tpu_store(&ctx, 0x400, a) == TPU_OK);
  CHECK(tpu_pio_copy(&ctx, 0x500, 0x400, 64, 10) == TPU_ESTATE);
  CHECK(ctx.nd == 5);
  CHECK(ctx.nreads == 4 && ctx.nwrites == 4);
  cfg.flags = TPU_GLOBAL_RAW;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x100, 0, 64) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x200, 0x100, 64) == TPU_OK);
}

/* Ranges remain disjoint and coalesce when adjacent. Disjoint writes cap at
 * TPU_MAX_RANGES (refusing gap merges that would invalidate untouched CPU data
 * or cause false RAW hazards); reads safely fold across gaps. */
static void check_ranges(void) {
  static tpu_context ctx;
  tpu_config cfg = fixture();
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  const uint64_t base = cfg.data.bus;
  for (unsigned i = 0; i < TPU_MAX_RANGES; ++i)
    CHECK(tpu_memcpy(&ctx, 0x2000 + (size_t)0x100u * i, (size_t)0x40u * i,
                     16) == TPU_OK);
  CHECK(ctx.nwrites == TPU_MAX_RANGES && ctx.nreads == TPU_MAX_RANGES);
  /* 17th disjoint write is rejected without emitting a command. */
  CHECK(tpu_memcpy(&ctx, 0x2000 + (size_t)0x100u * TPU_MAX_RANGES, 0x1000,
                   16) == TPU_ENOSPC);
  CHECK(ctx.nd == TPU_MAX_RANGES && ctx.nwrites == TPU_MAX_RANGES);
  /* Adjacent write coalesces with an existing write range and succeeds;
   * disjoint reads fold cleanly across gaps and untouched write gaps stay free
   * of false TPU_EHAZARD rejections. */
  for (unsigned i = 0; i < 4; ++i)
    CHECK(tpu_memcpy(&ctx, 0x2010 + 16u * i, 0x2080 + (size_t)0x100u * i,
                     16) == TPU_OK);
  CHECK(ctx.nwrites == TPU_MAX_RANGES && ctx.nreads == TPU_MAX_RANGES);
  for (unsigned i = 0; i < TPU_MAX_RANGES; ++i) {
    bool covered = false;
    const uint64_t at = base + 0x2000 + (uint64_t)0x100u * i;
    for (unsigned j = 0; j < ctx.nwrites; ++j)
      covered |= ctx.writes[j].start <= at && at + 16 <= ctx.writes[j].end;
    CHECK(covered);
  }
  for (unsigned i = 0; i < ctx.nwrites; ++i)
    for (unsigned j = i + 1; j < ctx.nwrites; ++j)
      CHECK(!tpui_overlaps(
          ctx.writes[i].start, ctx.writes[i].end - ctx.writes[i].start,
          ctx.writes[j].start, ctx.writes[j].end - ctx.writes[j].start));
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x100, 0, 16) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x110, 0x10, 16) == TPU_OK);
  CHECK(tpu_memcpy(&ctx, 0x120, 0x20, 16) == TPU_OK);
  CHECK(ctx.nwrites == 1 && ctx.writes[0].start == base + 0x100 &&
        ctx.writes[0].end == base + 0x130);
  CHECK(ctx.nreads == 1 && ctx.reads[0].end == base + 0x30);
}

/* TPU_OVERLAP: wait only on conflicting ops while keeping waits monotonic. */
static void check_overlap(void) {
  _Alignas(256) static unsigned char tiu[1024];
  static tpu_context ctx;
  tpu_config cfg = fixture();
  cfg.tiu = (tpu_buffer){tiu, 0x82100000, sizeof(tiu)};
  cfg.flags = TPU_OVERLAP;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  const tpu_shape s = {1, 8, 1, 16};
  tpu_tensor a, b, x, y;
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &a) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &b) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &x) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &y) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);        /* D1 */
  CHECK(tpu_load(&ctx, b, 0x100) == TPU_OK);    /* D2 */
  CHECK(tpu_vector_copy(&ctx, x, a) == TPU_OK); /* T1 waits D1 */
  CHECK(tpu_vector_copy(&ctx, y, b) == TPU_OK); /* T2 waits D2 */
  CHECK(tpu_store(&ctx, 0x1000, x) == TPU_OK);  /* D3 waits T1 */
  CHECK(tpu_load(&ctx, a, 0x200) == TPU_OK);    /* D4: WAR on a, T1 */
  CHECK(tpu_load(&ctx, b, 0x300) == TPU_OK);    /* D5: WAR on b, T2 */
  CHECK(tpu_vector_copy(&ctx, x, a) == TPU_OK); /* T3: a (D4), x (D3) */
  CHECK(tpu_store(&ctx, 0x2000, y) == TPU_OK);  /* D6: T2, kept at 2 */
  /* D7 has no TIU hazard but retains D6's wait to preserve monotonic waits. */
  CHECK(tpu_memcpy(&ctx, 0x3000, 0x400, 64) == TPU_OK);
  CHECK(tpui_finalize(&ctx) == TPU_OK);
  const unsigned char *d = cfg.tdma.cpu;
  const uint32_t dma_waits[7] = {0, 0, 1, 1, 2, 2, 2};
  for (unsigned i = 0; i < 7; ++i)
    CHECK(le32(d, 16u * i + 1u) >> 16 == dma_waits[i]);
  const uint32_t tiu_waits[3] = {1, 2, 4};
  for (unsigned i = 0; i < 3; ++i)
    CHECK(le32(tiu, 28u * i + 25u) >> 16 == tiu_waits[i]);
  /* Serial: every command waits for all earlier ones of the other engine. */
  cfg.flags = 0;
  CHECK(tpu_init(&ctx, &cfg) == TPU_OK);
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &a) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &b) == TPU_OK);
  CHECK(tpu_alloc(&ctx, TPU_U8, s, &x) == TPU_OK);
  CHECK(tpu_load(&ctx, a, 0) == TPU_OK);        /* D1: 0 */
  CHECK(tpu_load(&ctx, b, 0x100) == TPU_OK);    /* D2: 0 */
  CHECK(tpu_vector_copy(&ctx, x, a) == TPU_OK); /* T1: 2 */
  CHECK(tpu_store(&ctx, 0x1000, b) == TPU_OK);  /* D3: 1 */
  CHECK(le32(d, 1) >> 16 == 0 && le32(d, 17) >> 16 == 0);
  CHECK(le32(tiu, 25) >> 16 == 2 && le32(d, 33) >> 16 == 1);
}

int main(void) {
  check_config();
  check_dram();
  check_widths();
  check_handles();
  check_layout();
  check_packed_layout();
  check_alias();
  check_transfer_only();
  check_tiu_tail();
  check_last_id();
  check_groups();
  check_hazards();
  check_ranges();
  check_overlap();
  return check_result("tpu batch");
}

/* Batch construction: configuration checks, local tensor allocation, DDR range
 * tracking, and grouped TDMA/TIU descriptor emission. */
#include "tpu_internal.h"

bool tpui_overlaps(uint64_t a, uint64_t a_bytes, uint64_t b, uint64_t b_bytes) {
  return a < b ? b - a < a_bytes : a - b < b_bytes;
}

uint32_t tpui_planes(tpu_dtype dtype) {
  if (dtype == TPU_I32) return 4u;
  return (dtype == TPU_U16 || dtype == TPU_I16) ? 2u : 1u;
}

uint8_t tpui_plane_mask(tpu_dtype dtype) {
  return (uint8_t)((1u << tpui_planes(dtype)) - 1u);
}

uint32_t tpui_element_bytes(tpu_dtype dtype) {
  return dtype == TPU_BF16 ? 2u : 1u;
}

static bool inside(const tpu_window *window, uint64_t bus, uint64_t bytes) {
  return bus >= window->base && bus - window->base <= window->bytes &&
         bytes <= window->bytes - (bus - window->base);
}

/* Reject buffer overlaps in bus and CPU address spaces (including aliases). */
static bool valid_buffer(const tpu_buffer *b, uint64_t alignment,
                         uint64_t limit, const tpu_config *c,
                         const tpu_context *ctx) {
  const uintptr_t p = (uintptr_t)b->cpu;
  const uint64_t line = c->cache_line;
  if (!p || b->bytes == 0 || b->bytes > UINTPTR_MAX - p || b->bus >= limit ||
      b->bytes > limit - b->bus)
    return false;
  if (((uint64_t)p | b->bus | (uint64_t)b->bytes) & (line - 1u)) return false;
  if ((b->bus & (alignment - 1u)) ||
      tpui_overlaps(p, b->bytes, (uintptr_t)ctx, sizeof(*ctx)))
    return false;
  /* Restrict buffers to system DRAM, excluding TPU SRAM, regs, and aliases. */
  return inside(&c->dram, b->bus, b->bytes) &&
         !tpui_overlaps(b->bus, b->bytes, 0x0c000000u, 0x04000000u);
}

static bool collide(const tpu_buffer *a, const tpu_buffer *b) {
  return tpui_overlaps(a->bus, a->bytes, b->bus, b->bytes) ||
         tpui_overlaps((uintptr_t)a->cpu, a->bytes, (uintptr_t)b->cpu,
                       b->bytes);
}

static int check_config(const tpu_config *c, const tpu_context *ctx) {
  const tpu_platform *p = &c->port;
  const size_t line = c->cache_line;
  if (!p->prepare || !p->release || !p->recover || !p->read32 || !p->write32 ||
      !p->barrier || !p->cache || !p->ticks || !c->poll_limit ||
      (c->drain_limit ? c->drain_limit : c->poll_limit) < TPU_DRAIN_READS ||
      (c->flags & ~TPU_FLAGS) || !line || (line & (line - 1u)) ||
      c->group_limit > TPU_GROUP_COMMANDS || !c->dram.bytes ||
      c->dram.bytes > UINT64_MAX - c->dram.base)
    return TPU_EINVAL;

  /* Descriptor list registers take a 40-bit TIU address and a 32-bit
   * 64-byte-shifted TDMA address (38-bit address space). */
  const uint64_t limit = UINT64_C(1) << 40;
  if (!valid_buffer(&c->data, 1, limit, c, ctx) ||
      !valid_buffer(&c->tdma, TDMA_COMMAND_BYTES, limit >> 2, c, ctx) ||
      c->tdma.bytes < TDMA_COMMAND_BYTES || collide(&c->data, &c->tdma))
    return TPU_ERANGE;

  /* A zeroed TIU buffer is a valid transfer-only configuration. */
  if (c->tiu.cpu || c->tiu.bus || c->tiu.bytes) {
    if (!valid_buffer(&c->tiu, TIU_LIST_ALIGN, limit, c, ctx) ||
        c->tiu.bytes < TIU_COMMAND_BYTES + TIU_TAIL_BYTES ||
        collide(&c->data, &c->tiu) || collide(&c->tdma, &c->tiu))
      return TPU_ERANGE;
  }
  return TPU_OK;
}

int tpu_init(tpu_context *ctx, const tpu_config *config) {
  if (!ctx || !config) return TPU_EINVAL;
  int rc = check_config(config, ctx);
  if (rc != TPU_OK) return rc;
  unsigned char *raw = (unsigned char *)ctx;
  for (size_t i = 0; i < sizeof(*ctx); ++i) raw[i] = 0;
  ctx->config = *config;
  ctx->state = TPU_IDLE;
  return TPU_OK;
}

int tpu_begin(tpu_context *ctx) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state == TPU_RUNNING) return TPU_EBUSY;
  if (ctx->state != TPU_IDLE && ctx->state != TPU_BUILDING) return TPU_ESTATE;
  /* Guard against 64-bit generation counter wrap. */
  if (ctx->generation == UINT64_MAX) return TPU_ERANGE;
  ++ctx->generation;
  ctx->count = ctx->local_end = 0;
  ctx->ngroups = 1;
  ctx->groups[0].nd = ctx->groups[0].nt = 0;
  ctx->groups[0].tdma_offset = ctx->groups[0].tiu_offset = 0;
  ctx->nd = ctx->nt = 0;
  ctx->dma_wait = ctx->tiu_wait = 0;
  ctx->nreads = ctx->nwrites = 0;
  ctx->pio = false;
  ctx->state = TPU_BUILDING;
  return TPU_OK;
}

int tpui_building(tpu_context *ctx) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state == TPU_RUNNING) return TPU_EBUSY;
  return ctx->state == TPU_BUILDING ? TPU_OK : TPU_ESTATE;
}

tpu_view *tpui_root(tpu_context *ctx, const tpu_view *view) {
  return &ctx->tensors[view->root];
}

int tpui_resolve(tpu_context *ctx, tpu_tensor handle, bool read,
                 tpu_view **view) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  if (handle.owner != ctx || handle.generation != ctx->generation ||
      handle.index >= ctx->count)
    return TPU_ESTATE;
  tpu_view *v = &ctx->tensors[handle.index];
  const uint8_t need = tpui_plane_mask(v->dtype);
  if (read && (tpui_root(ctx, v)->ready & need) != need) return TPU_ESTATE;
  *view = v;
  return TPU_OK;
}

static int place(tpu_context *ctx, tpu_dtype dtype, tpu_shape s,
                 uint32_t offset, uint32_t cols, bool packed, bool bump,
                 tpu_tensor *out) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  if (!out || (unsigned)dtype > TPU_I32 || !s.n || !s.c || !s.h || !s.w)
    return TPU_EINVAL;
  if (s.n > UINT16_MAX || s.c > UINT16_MAX || s.h > UINT16_MAX ||
      s.w > UINT16_MAX || (offset & 15u))
    return TPU_ERANGE;
  if (offset >= TPU_LOCAL_BYTES) return bump ? TPU_ENOSPC : TPU_ERANGE;

  const uint32_t planes = tpui_planes(dtype);
  const uint32_t w = tpui_element_bytes(dtype);
  const uint32_t h = s.w * w;
  if (h > UINT16_MAX || s.n * planes > UINT16_MAX) return TPU_ERANGE;

  /* Channel blocks (16-byte-aligned unless packed) stripe across the 8 lanes
   * from lane 0. Bound per-batch size before computing total storage; reserve
   * whole 16-byte blocks. */
  const uint64_t row = (uint64_t)s.h * h;
  const uint64_t c = packed ? row : (row + 15u) & ~UINT64_C(15);
  const uint64_t n = (uint64_t)((s.c + TPU_LANES - 1u) / TPU_LANES) * c;
  if (n > TPU_LOCAL_BYTES) return TPU_ENOSPC;
  const uint64_t bytes = (n * s.n * planes + 15u) & ~UINT64_C(15);
  if (bytes > TPU_LOCAL_BYTES - offset || ctx->count >= TPU_MAX_TENSORS)
    return TPU_ENOSPC;
  for (uint32_t i = 0; i < ctx->count; ++i) {
    const tpu_view *peer = &ctx->tensors[i];
    if (tpui_overlaps(offset, bytes, peer->offset, peer->bytes))
      return TPU_EINVAL;
  }

  tpu_view *v = &ctx->tensors[ctx->count];
  v->shape = s;
  v->dtype = dtype;
  v->offset = offset;
  v->n_stride = (uint32_t)n;
  v->c_stride = (uint32_t)c;
  v->h_stride = h;
  v->w_stride = w;
  v->plane_stride = (uint32_t)n * s.n;
  v->bytes = (uint32_t)bytes;
  v->cols = cols;
  v->packed = packed;
  v->root = ctx->count;
  v->ready = 0;
  v->group = 0;
  v->dma_read = v->dma_write = v->tiu_read = v->tiu_write = 0;
  if (ctx->local_end < offset + v->bytes) ctx->local_end = offset + v->bytes;
  out->owner = ctx;
  out->generation = ctx->generation;
  out->index = ctx->count++;
  return TPU_OK;
}

int tpu_local_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                 uint32_t offset, tpu_tensor *out) {
  return place(ctx, dtype, shape, offset, 0, false, false, out);
}

int tpu_alloc(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
              tpu_tensor *out) {
  return place(ctx, dtype, shape, ctx ? ctx->local_end : 0, 0, false, true,
               out);
}

int tpu_packed_at(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                  uint32_t offset, tpu_tensor *out) {
  return place(ctx, dtype, shape, offset, 0, true, false, out);
}

int tpu_alloc_packed(tpu_context *ctx, tpu_dtype dtype, tpu_shape shape,
                     tpu_tensor *out) {
  return place(ctx, dtype, shape, ctx ? ctx->local_end : 0, 0, true, true, out);
}

static int place_matrix(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                        uint32_t cols, uint32_t tile, uint32_t offset,
                        bool bump, tpu_tensor *out) {
  if (!rows || !cols || (unsigned)dtype > TPU_I32) return TPU_EINVAL;
  /* Default tile width is 16 bytes, clamped to cols so single-tile left
   * matrices have no unused trailing columns (see tpu_matmul_ex). */
  if (!tile) {
    tile = 16u / tpui_element_bytes(dtype);
    if (cols < tile) tile = cols;
  }
  if (cols > UINT16_MAX || tile > UINT16_MAX) return TPU_ERANGE;
  const tpu_shape s = {rows, (cols + tile - 1u) / tile, 1u, tile};
  return place(ctx, dtype, s, offset, cols, false, bump, out);
}

int tpu_matrix_at(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                  uint32_t cols, uint32_t tile, uint32_t offset,
                  tpu_tensor *out) {
  return place_matrix(ctx, dtype, rows, cols, tile, offset, false, out);
}

int tpu_alloc_matrix(tpu_context *ctx, tpu_dtype dtype, uint32_t rows,
                     uint32_t cols, uint32_t tile, tpu_tensor *out) {
  return place_matrix(ctx, dtype, rows, cols, tile, ctx ? ctx->local_end : 0,
                      true, out);
}

int tpu_alias(tpu_context *ctx, tpu_tensor src, tpu_dtype dtype,
              tpu_tensor *out) {
  tpu_view *s;
  int rc = tpui_resolve(ctx, src, false, &s);
  if (rc != TPU_OK) return rc;
  if (!out || (unsigned)dtype > TPU_I32 ||
      tpui_element_bytes(dtype) != tpui_element_bytes(s->dtype) ||
      tpui_planes(dtype) > tpui_planes(s->dtype))
    return TPU_EINVAL;
  if (ctx->count >= TPU_MAX_TENSORS) return TPU_ENOSPC;
  tpu_view *v = &ctx->tensors[ctx->count];
  *v = *s; /* same storage, root and strides */
  v->dtype = dtype;
  out->owner = ctx;
  out->generation = ctx->generation;
  out->index = ctx->count++;
  return TPU_OK;
}

int tpui_check_global(const tpu_context *ctx, size_t offset, uint64_t bytes,
                      uint32_t align, uint64_t *bus) {
  const tpu_buffer *data = &ctx->config.data;
  if (!bytes || offset >= data->bytes || bytes > data->bytes - offset ||
      ((data->bus + offset) & (align - 1u)))
    return TPU_ERANGE;
  *bus = data->bus + offset;
  return TPU_OK;
}

/* True when [start, end) fits in `set` without merging across an untouched gap
 * (either a free slot remains or it overlaps/abuts an existing entry). */
static bool range_fits(const tpu_range *set, uint32_t count, uint64_t start,
                       uint64_t end) {
  if (count < TPU_MAX_RANGES) return true;
  for (uint32_t i = 0; i < count; ++i) {
    if (start <= set[i].end && set[i].start <= end) return true;
  }
  return false;
}

int tpui_global(tpu_context *ctx, size_t offset, uint64_t bytes, uint32_t align,
                bool write, uint64_t *bus) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  rc = tpui_check_global(ctx, offset, bytes, align, bus);
  if (rc != TPU_OK) return rc;
  /* Do not fold disjoint write ranges across untouched gaps: invalidating a
   * gap on reclaim would discard CPU data, and widening writes would produce
   * false TPU_EHAZARD rejections on gap reads. */
  if (write && !range_fits(ctx->writes, ctx->nwrites, *bus, *bus + bytes))
    return TPU_ENOSPC;
  /* Without TPU_GLOBAL_RAW, reject reads overlapping prior batch writes
   * because TDMA does not guarantee read-after-write ordering in DDR. */
  if (!write && !(ctx->config.flags & TPU_GLOBAL_RAW)) {
    for (uint32_t i = 0; i < ctx->nwrites; ++i) {
      const tpu_range *w = &ctx->writes[i];
      if (tpui_overlaps(*bus, bytes, w->start, w->end - w->start))
        return TPU_EHAZARD;
    }
  }
  return TPU_OK;
}

/* Maintain disjoint ranges, coalescing overlapping/adjacent spans. When full
 * and `fold_gaps` is true (reads only), merge with the nearest neighbor so
 * reads remain bounded while avoiding extra write invalidations. */
static void range_add(tpu_range *set, uint32_t *count, uint64_t start,
                      uint64_t end, bool fold_gaps) {
  for (;;) {
    uint32_t i = 0;
    while (i < *count && !(start <= set[i].end && set[i].start <= end)) ++i;
    if (i == *count) {
      if (*count < TPU_MAX_RANGES) {
        set[*count].start = start;
        set[*count].end = end;
        ++*count;
        return;
      }
      if (!fold_gaps) return;
      uint64_t best = UINT64_MAX;
      for (uint32_t j = 0; j < *count; ++j) {
        const uint64_t gap =
            start > set[j].end ? start - set[j].end : set[j].start - end;
        if (gap < best) {
          best = gap;
          i = j;
        }
      }
    }
    if (set[i].start < start) start = set[i].start;
    if (set[i].end > end) end = set[i].end;
    set[i] = set[--*count];
  }
}

void tpui_record(tpu_context *ctx, uint64_t bus, uint64_t bytes, bool write) {
  if (write)
    range_add(ctx->writes, &ctx->nwrites, bus, bus + bytes, false);
  else
    range_add(ctx->reads, &ctx->nreads, bus, bus + bytes, true);
}

/* Little-endian 32-bit descriptor serialization (all descriptor slots are
 * 4-byte aligned; emits a single sw on RV64 without strict-aliasing UB). */
static void put32(unsigned char *dst, uint32_t v) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  typedef uint32_t __attribute__((may_alias)) alias_u32;
  *(alias_u32 *)__builtin_assume_aligned(dst, 4) = v;
#else
  for (unsigned i = 0; i < 4; ++i) dst[i] = (unsigned char)(v >> (8u * i));
#endif
}

static uint32_t group_limit(const tpu_context *ctx) {
  return ctx->config.group_limit ? ctx->config.group_limit : TPU_GROUP_COMMANDS;
}

/* The first byte after a group's TIU list and its workaround tail. */
static size_t tiu_end(const tpu_group *g) {
  if (!g->nt) return g->tiu_offset;
  return g->tiu_offset + (size_t)g->nt * TIU_COMMAND_BYTES + TIU_TAIL_BYTES;
}

/* Mark the last command of each list and zero-fill the TIU tail. Idempotent. */
static void seal(tpu_context *ctx, const tpu_group *g) {
  if (g->nd) {
    unsigned char *last = (unsigned char *)ctx->config.tdma.cpu +
                          g->tdma_offset +
                          (size_t)(g->nd - 1u) * TDMA_COMMAND_BYTES;
    last[0] = (unsigned char)(last[0] | TDMA_END);
  }
  if (g->nt) {
    unsigned char *end = (unsigned char *)ctx->config.tiu.cpu + g->tiu_offset +
                         (size_t)g->nt * TIU_COMMAND_BYTES;
    unsigned char *control = end - TIU_COMMAND_BYTES + TIU_CONTROL_BYTE;
    *control = (unsigned char)(*control | TIU_END);
    for (size_t i = 0; i < TIU_TAIL_BYTES; ++i) end[i] = 0;
  }
}

/* Select or allocate the group for the next command. A new group starts when
 * either engine reaches group_limit, aligning the next TIU list to 256 bytes.
 * Wait IDs do not cross groups because groups execute sequentially. */
static int slot(tpu_context *ctx, bool tiu, tpu_group **out) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  tpu_group *g = &ctx->groups[ctx->ngroups - 1u];
  const uint32_t limit = group_limit(ctx);
  const bool next = g->nd >= limit || g->nt >= limit;
  if (next && ctx->ngroups == TPU_MAX_GROUPS) return TPU_ENOSPC;
  size_t tdma_at = g->tdma_offset;
  size_t tiu_at = g->tiu_offset;
  uint32_t used = tiu ? g->nt : g->nd;
  if (next) {
    tdma_at += (size_t)g->nd * TDMA_COMMAND_BYTES;
    tiu_at =
        (tiu_end(g) + TIU_LIST_ALIGN - 1u) & ~(size_t)(TIU_LIST_ALIGN - 1u);
    used = 0;
  }
  if (tiu ? tiu_at + (size_t)(used + 1u) * TIU_COMMAND_BYTES + TIU_TAIL_BYTES >
                ctx->config.tiu.bytes
          : tdma_at + (size_t)(used + 1u) * TDMA_COMMAND_BYTES >
                ctx->config.tdma.bytes)
    return TPU_ENOSPC;
  if (next) {
    seal(ctx, g);
    g = &ctx->groups[ctx->ngroups++];
    g->nd = g->nt = 0;
    g->tdma_offset = tdma_at;
    g->tiu_offset = tiu_at;
    ctx->dma_wait = ctx->tiu_wait = 0;
  }
  *out = g;
  return TPU_OK;
}

/* The tensor's hazard record, cleared when the group has moved on. */
static tpu_view *track(tpu_context *ctx, const tpu_view *view) {
  tpu_view *r = tpui_root(ctx, view);
  const uint32_t group = ctx->ngroups - 1u;
  if (r->group != group) {
    r->group = group;
    r->dma_read = r->dma_write = r->tiu_read = r->tiu_write = 0;
  }
  return r;
}

static uint32_t later(uint32_t a, uint32_t b) { return a > b ? a : b; }

int tpui_emit_dma(tpu_context *ctx, const uint32_t words[16], tpu_view *local,
                  bool writes_local) {
  tpu_group *g;
  int rc = slot(ctx, false, &g);
  if (rc != TPU_OK) return rc;
  tpu_view *r = local ? track(ctx, local) : NULL;

  /* Without TPU_OVERLAP, wait on all prior TIU commands; with TPU_OVERLAP,
   * wait only on conflicting TIU ops on this tensor. Keep waits monotonic. */
  uint32_t wait = g->nt;
  if (ctx->config.flags & TPU_OVERLAP) {
    wait = 0;
    if (r)
      wait = writes_local ? later(r->tiu_read, r->tiu_write) : r->tiu_write;
    wait = later(wait, ctx->dma_wait);
  }
  const uint32_t id = g->nd + 1u;
  unsigned char *cmd = (unsigned char *)ctx->config.tdma.cpu + g->tdma_offset +
                       (size_t)g->nd * TDMA_COMMAND_BYTES;
  if (g->nd) { /* clear end flag if a prior submit failed after sealing */
    unsigned char *prev = cmd - TDMA_COMMAND_BYTES;
    prev[0] = (unsigned char)(prev[0] & ~TDMA_END);
  }
  put32(cmd, (words[0] & 0xffffu & ~TDMA_CONTROL) | TDMA_VLD | TDMA_BAR_EN |
                 (id << TDMA_ID_SHIFT));
  put32(cmd + 4, (words[1] & 0xffffu) | (wait << TDMA_WAIT_SHIFT));
  for (unsigned i = 2; i < 16; ++i) put32(cmd + (size_t)i * 4u, words[i]);
  ++g->nd;
  ++ctx->nd;
  ctx->dma_wait = wait;
  if (r) {
    if (writes_local)
      r->dma_write = id;
    else
      r->dma_read = id;
  }
  return TPU_OK;
}

int tpui_emit_tiu(tpu_context *ctx, const uint32_t logical[28],
                  tpu_view *const reads[3], tpu_view *write) {
  tpu_group *g;
  int rc = slot(ctx, true, &g);
  if (rc != TPU_OK) return rc;

  uint32_t wait = g->nd;
  if (ctx->config.flags & TPU_OVERLAP) {
    wait = 0;
    for (unsigned i = 0; i < 3; ++i)
      if (reads[i]) wait = later(wait, track(ctx, reads[i])->dma_write);
    if (write) {
      const tpu_view *w = track(ctx, write);
      wait = later(wait, later(w->dma_read, w->dma_write));
    }
    wait = later(wait, ctx->tiu_wait);
  }
  const uint32_t id = g->nt + 1u;
  unsigned char *cmd = (unsigned char *)ctx->config.tiu.cpu + g->tiu_offset +
                       (size_t)g->nt * TIU_COMMAND_BYTES;
  if (g->nt) {
    unsigned char *prev = cmd - TIU_COMMAND_BYTES + TIU_CONTROL_BYTE;
    *prev = (unsigned char)(*prev & ~TIU_END);
  }
  /* Emit four-word blocks in hardware wire order 6, 1, 2, 3, 4, 5, 0, tagging
   * word 3 of each block with its logical block index. */
  for (unsigned i = 0; i < 28; ++i) {
    const unsigned wire = i < 4u ? i + 24u : (i >= 24u ? i - 24u : i);
    uint32_t val = logical[i];
    if (i == 0)
      val = (val & ~TIU_END) | TIU_CMD_EN | TIU_CMD_ID_EN;
    else if (i == 1)
      val = (wait << 16) | id;
    else if ((i & 3u) == 3u)
      val = (val & 0x0fffffffu) | ((i / 4u) << 28);
    put32(cmd + (size_t)wire * 4u, val);
  }
  ++g->nt;
  ++ctx->nt;
  ctx->tiu_wait = wait;
  for (unsigned i = 0; i < 3; ++i)
    if (reads[i]) track(ctx, reads[i])->tiu_read = id;
  if (write) track(ctx, write)->tiu_write = id;
  return TPU_OK;
}

int tpui_finalize(tpu_context *ctx) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  if (!ctx->nd && !ctx->nt) return TPU_EINVAL;
  rc = check_config(&ctx->config, ctx);
  if (rc != TPU_OK) return rc;
  seal(ctx, &ctx->groups[ctx->ngroups - 1u]);
  return TPU_OK;
}

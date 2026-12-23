/* Host register-model tests for TPU job sequencing, cache maintenance,
 * interrupts, faults, draining, and inline copies. Does not emulate DMA
 * payloads or arithmetic, except for where strided writes land in DDR. */
#include "fixture.h"

enum { DMA = 0x0c100000, TIU = 0x0c101000 };

typedef struct {
  uint32_t address;
  uint32_t value;
} write_pair;

typedef struct {
  tpu_cache_op op;
  uint64_t bus;
  size_t bytes;
} cache_record;

/* Expected MMIO write sequence for a mixed TDMA+TIU batch starting from
 * non-zero preserved bits, stale TIU completion, stale lanes, and stale high
 * address. */
static const write_pair mixed[] = {{TIU + 0x10c, 0x5400001f},
                                   {TIU + 0x10c, 0x5400001e},
                                   {TIU + 0x100, 0x3fc0002a},
                                   {TIU + 0x100, 0x3fc0002a},
                                   {DMA, 4},
                                   {DMA, 0},
                                   {DMA + 0x008, 0xffff0000},
                                   {TIU + 0x104, 0x82000200},
                                   {TIU + 0x108, 0x11223300},
                                   {TIU + 0x10c, 0x5400081e},
                                   {TIU + 0x100, 0x00c00028},
                                   {TIU + 0x100, 0xc0c00029},
                                   {DMA + 0x004, 0x0208000c},
                                   {DMA + 0x0a0, 0},
                                   {DMA + 0x0a4, 0},
                                   {DMA + 0x008, 0x20},
                                   {DMA, 0x00022723},
                                   {DMA + 0x008, 0xffff0000},
                                   {TIU + 0x100, 0xc0c0006b}};

/* Expected inline copy words (matching `linear` in transfer_test.c). */
static const uint32_t linear[16] = {
    0x0000048d, 0x00000028, 0,          0,          0x00010001, 1,
    0x00010001, 64,         0x00010001, 0x00010001, 0x00010001, 0x82111000,
    0x82110000, 1,          0,          0};

typedef struct {
  write_pair writes[128];
  size_t nwrites;
  cache_record ops[32];
  size_t nops;
  tpu_buffer buffers[3]; /* data, tdma, tiu: where maintenance may fall */
  uint32_t dma_ctrl, dma_list, dma_irq, dma_sync;
  uint32_t t_ctrl, t_high, t_aux;
  uint32_t event, completed_id, tiu_id;
  uint32_t ticks, tick_step;
  unsigned prepared, released, recovered, recovery_acks, idles;
  unsigned arms, disarms;
  size_t arm_writes[8]; /* the write count at each arm */
  unsigned cleaned, handed, reclaimed;
  unsigned read_dma, read_tiu, ack_step;
  bool dma_started, tiu_started, dma_ack, writes_handed;
  bool mmio_pending, cache_pending, recovering;
  bool fail_prepare, deny_recovery, stale_dma, stale_tiu;
  bool skip_event, short_tiu, no_done, sticky_event, fast, shape_after_ack;
  bool stale_dma_id, stale_tiu_id;
  /* D+0x0EC scripted reads followed by idle (0x1F), or busy forever if
   * never_drains is set. */
  uint32_t status_script[8];
  unsigned status_n, status_at, status_reads;
  bool never_drains;
  /* DDR behind the data buffer, which is then the CPU's cached view of it. */
  unsigned char *dram;
} model;

static bool status_drained(const model *m) {
  return !m->never_drains && m->status_at == m->status_n;
}

static model fresh_model(void) {
  model m;
  fill_bytes(&m, 0, sizeof(m));
  m.dma_irq = 0x0001ffff;
  m.dma_sync = 0x22990000;
  m.t_ctrl = 0x7fffffeb;
  m.t_high = 0x112233aa;
  m.t_aux = 0x5400001e;
  m.event = 0x00210000;
  m.completed_id = 2;
  m.tiu_id = 1;
  m.tick_step = 1;
  return m;
}

static bool acquire(void *user) {
  model *m = user;
  ++m->prepared;
  return !m->fail_prepare;
}

static void release(void *user) {
  model *m = user;
  CHECK(!m->mmio_pending && !m->cache_pending && m->ack_step == 0);
  ++m->released;
}

static bool recover(void *user) {
  model *m = user;
  CHECK(m->prepared && !m->released && !m->mmio_pending);
  /* Must be called only after TDMA stop was requested and drain completed. */
  CHECK(status_drained(m) && !(m->dma_ctrl & 1u));
  ++m->recovered;
  return !m->deny_recovery;
}

static uint32_t ticks(void *user) {
  model *m = user;
  const uint32_t now = m->ticks;
  m->ticks += m->tick_step;
  return now;
}

static void barrier(void *user) {
  model *m = user;
  m->mmio_pending = m->cache_pending = false;
}

static void idle(void *user) {
  model *m = user;
  ++m->idles;
}

/* Verify engines are idle with reset IDs and cleared events before arming. */
static void arm(void *user) {
  model *m = user;
  CHECK(m->prepared && !m->released && !m->mmio_pending && !m->cache_pending);
  CHECK(!m->dma_started && !m->tiu_started);
  CHECK(m->nwrites >= 3);
  if (m->nwrites >= 3) {
    const write_pair *w = &m->writes[m->nwrites - 3];
    CHECK(w[0].address == DMA && w[0].value == 4u);
    CHECK(w[2].address == DMA + 8 && w[2].value == 0xffff0000u);
  }
  CHECK(!(m->dma_irq & 0xffdf0000u));
  if (m->arms < sizeof(m->arm_writes) / sizeof(m->arm_writes[0]))
    m->arm_writes[m->arms] = m->nwrites;
  ++m->arms;
}

static void disarm(void *user) {
  model *m = user;
  ++m->disarms;
}

/* Verify cache maintenance covers whole 64-byte lines inside one of the three
 * buffers with matching CPU/bus offsets. */
static void cache(void *user, tpu_cache_op op, const tpu_buffer *range) {
  model *m = user;
  CHECK(m->prepared && !m->released && !m->fail_prepare);
  CHECK(range->bytes && !(range->bus & 63u) && !(range->bytes & 63u));
  bool inside = false;
  for (unsigned i = 0; i < 3; ++i) {
    const tpu_buffer *b = &m->buffers[i];
    if (!b->bytes || range->bus < b->bus ||
        range->bus + range->bytes > b->bus + b->bytes)
      continue;
    inside = (unsigned char *)range->cpu ==
             (unsigned char *)b->cpu + (size_t)(range->bus - b->bus);
    if (op == TPU_CLEAN && i > 0) m->cleaned |= i;
  }
  CHECK(inside);
  if (m->dram) {
    const tpu_buffer *data = &m->buffers[0];
    if (inside && range->bus >= data->bus &&
        range->bus < data->bus + data->bytes) {
      unsigned char *ddr = m->dram + (size_t)(range->bus - data->bus);
      if (op == TPU_INVALIDATE)
        copy_bytes(range->cpu, ddr, range->bytes);
      else
        copy_bytes(ddr, range->cpu, range->bytes);
    }
  } else if (m->nops < sizeof(m->ops) / sizeof(m->ops[0]))
    m->ops[m->nops++] = (cache_record){op, range->bus, range->bytes};
  else
    FAIL("too many cache operations");
  if (op == TPU_INVALIDATE) {
    /* After the device is done, ordered after the last register access. */
    CHECK(m->handed && !m->mmio_pending);
    CHECK(m->recovered || !m->dma_started || m->dma_ack);
    ++m->reclaimed;
  } else {
    CHECK(!m->nwrites); /* the hand-over precedes every register write */
    if (op == TPU_CLEAN)
      CHECK(!m->writes_handed); /* lists and reads, then writes */
    else
      m->writes_handed = true;
    ++m->handed;
  }
  m->cache_pending = true;
}

static uint32_t read32(void *user, uintptr_t address) {
  model *m = user;
  CHECK(!m->mmio_pending && !m->cache_pending && m->handed && !m->released);
  m->mmio_pending = true;
  if (m->ack_step) {
    static const uintptr_t order[] = {DMA + 8, DMA + 12, TIU + 0x100};
    CHECK(address == order[3u - m->ack_step]);
    --m->ack_step;
  }
  switch (address) {
    case DMA:
      return m->dma_ctrl;
    case DMA + 4:
      return m->dma_list;
    case DMA + 8:
      if (m->dma_started && !m->dma_ack && !m->skip_event) {
        ++m->read_dma;
        /* Empty, then the ignored shape alone, then the scripted event. */
        if (m->fast || m->read_dma >= 3) {
          m->dma_irq = m->event | 0x20u;
          m->dma_sync = (m->completed_id << 16) | 0xfeedu;
        } else if (m->read_dma == 2) {
          m->dma_irq |= 0x00200000u;
        }
      }
      return m->dma_irq;
    case DMA + 12:
      return m->dma_sync;
    case DMA + 0xec:
      ++m->status_reads;
      if (m->never_drains) return 0x78;
      if (m->status_at < m->status_n) return m->status_script[m->status_at++];
      return 0x1f;
    case TIU + 0x100:
      if (m->tiu_started) {
        /* First done alone, then the ID alone, finally both together. */
        ++m->read_tiu;
        m->t_ctrl &= ~UINT32_C(0x003fffc2);
        if ((m->fast || m->read_tiu != 1) && !m->short_tiu)
          m->t_ctrl |= m->tiu_id << 6;
        if ((m->fast || m->read_tiu != 2) && !m->no_done) m->t_ctrl |= 2u;
      }
      return m->t_ctrl;
    case TIU + 0x108:
      return m->t_high;
    case TIU + 0x10c:
      return m->t_aux;
    default:
      FAIL("read of an unknown register");
      return 0;
  }
}

static void write32(void *user, uintptr_t address, uint32_t value) {
  model *m = user;
  CHECK(m->handed && !m->mmio_pending && !m->cache_pending && !m->released &&
        !m->ack_step);
  m->mmio_pending = true;
  if (m->nwrites < sizeof(m->writes) / sizeof(m->writes[0]))
    m->writes[m->nwrites++] = (write_pair){(uint32_t)address, value};
  else
    FAIL("too many register writes");
  switch (address) {
    case DMA:
      m->dma_ctrl = value;
      if (value == 4u) { /* the sync ID reset: a group starts */
        if (!m->stale_dma_id) m->dma_sync = 0;
        m->dma_started = m->dma_ack = false;
        m->read_dma = 0;
      }
      if (value & 1u) {
        CHECK(!m->read_tiu);
        if (value & 2u) CHECK(m->cleaned & 1u); /* list mode */
        m->dma_started = true;
      }
      break;
    case DMA + 4:
      m->dma_list = value;
      break;
    case DMA + 8:
      if (value == 0xffff0000u) {
        if (m->recovering) {
          CHECK(status_drained(m));
          ++m->recovery_acks;
          m->dma_irq = 0;
          m->skip_event = true;
        } else if (m->dma_started) {
          CHECK(m->dma_irq & 0xffdf0000u);
          m->dma_ack = true;
          m->ack_step = 3;
          if (!m->sticky_event) m->dma_irq = 0;
        } else if (!m->stale_dma) {
          m->dma_irq = m->shape_after_ack ? 0x00200000u : 0u;
        }
      } else {
        CHECK(value == 0x20u);
        m->dma_irq = value;
      }
      break;
    case TIU + 0x100:
      m->t_ctrl = value & ~2u;
      if (m->stale_tiu) m->t_ctrl |= 2u;
      if ((value & 0x40000001u) == 0x40000001u) {
        CHECK(m->cleaned & 2u);
        m->tiu_started = true;
      }
      break;
    case TIU + 0x108:
      m->t_high = value;
      break;
    case TIU + 0x10c:
      if (value & 1u) { /* the ID reset: a group starts */
        if (!m->stale_tiu_id) m->t_ctrl &= ~UINT32_C(0x003fffc0);
        m->tiu_started = false;
        m->read_tiu = 0;
      }
      m->t_aux = value;
      break;
    default:
      CHECK((address >= DMA + 0x10 && address <= DMA + 0x4c) ||
            address == DMA + 0xa0 || address == DMA + 0xa4 ||
            address == TIU + 0x104);
      break;
  }
}

static void setup(tpu_context *ctx, model *m, tpu_config config, bool begin) {
  config.port = (tpu_platform){.user = m,
                               .prepare = acquire,
                               .release = release,
                               .recover = recover,
                               .read32 = read32,
                               .write32 = write32,
                               .barrier = barrier,
                               .cache = cache,
                               .ticks = ticks,
                               .idle = idle,
                               .arm = arm,
                               .disarm = disarm};
  config.poll_limit = 8;
  config.drain_limit = 200;
  m->buffers[0] = config.data;
  m->buffers[1] = config.tdma;
  m->buffers[2] = config.tiu;
  CHECK(tpu_init(ctx, &config) == TPU_OK);
  if (begin) CHECK(tpu_begin(ctx) == TPU_OK);
}

static void build_copy(tpu_context *ctx) {
  const tpu_shape shape = {1, 8, 1, 16};
  tpu_tensor src, dst;
  CHECK(tpu_alloc(ctx, TPU_U8, shape, &src) == TPU_OK);
  CHECK(tpu_local_at(ctx, TPU_U8, shape, 0x1000, &dst) == TPU_OK);
  CHECK(tpu_load(ctx, src, 0) == TPU_OK);
  CHECK(tpu_vector_copy(ctx, dst, src) == TPU_OK);
  CHECK(tpu_store(ctx, 0x1000, dst) == TPU_OK);
}

static bool op_is(const model *m, size_t i, tpu_cache_op op, uint64_t bus,
                  size_t bytes) {
  return i < m->nops && m->ops[i].op == op && m->ops[i].bus == bus &&
         m->ops[i].bytes == bytes;
}

static void check_mixed(void) {
  model m = fresh_model();
  static tpu_context ctx;
  setup(&ctx, &m, fixture(), true);
  build_copy(&ctx);
  m.ticks = UINT32_MAX - 2u;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(ctx.state == TPU_RUNNING && m.nwrites == 17 && m.cleaned == 3);
  /* Armed once, after the acknowledgement and before either engine starts. */
  CHECK(m.arms == 1 && m.arm_writes[0] == 7);
  /* The used lists, tail included; the read range; the written one. */
  CHECK(m.nops == 4 && m.handed == 4);
  CHECK(op_is(&m, 0, TPU_CLEAN, 0x82000200, 256));
  CHECK(op_is(&m, 1, TPU_CLEAN, 0x82000300, 128));
  CHECK(op_is(&m, 2, TPU_CLEAN, 0x82110000, 128));
  CHECK(op_is(&m, 3, TPU_CLEAN_INVALIDATE, 0x82111000, 128));
  CHECK(tpu_begin(&ctx) == TPU_EBUSY);
  CHECK(tpu_submit(&ctx, 20) == TPU_EBUSY);
  CHECK(tpu_recover(&ctx) == TPU_EBUSY);
  CHECK(tpu_pio_copy(&ctx, 0x2000, 0, 64, 20) == TPU_EBUSY);
  CHECK(!m.released && !m.reclaimed);
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(ctx.state == TPU_IDLE && m.reclaimed == 1 && m.released == 1);
  CHECK(m.disarms == 1);
  CHECK(op_is(&m, 4, TPU_INVALIDATE, 0x82111000, 128) && m.nops == 5);
  CHECK(m.idles == 3);
  CHECK(tpu_wait(&ctx) == TPU_ESTATE);
  CHECK(tpu_poll(&ctx) == TPU_ESTATE);
  CHECK(tpu_recover(&ctx) == TPU_ESTATE);
  CHECK(m.nwrites == sizeof(mixed) / sizeof(mixed[0]));
  for (size_t i = 0; i < m.nwrites; ++i) {
    CHECK(m.writes[i].address == mixed[i].address);
    CHECK(m.writes[i].value == mixed[i].value);
  }
  CHECK(ctx.diag.raw == 0x00210020 && ctx.diag.after_ack == 0);
  CHECK(ctx.diag.dma_id == 2 && ctx.diag.tiu_snapshot == 0xc0c0002b);
  CHECK(ctx.diag.tiu_last == 0xc0c0006b && m.read_tiu == 3);
  CHECK(ctx.diag.groups == 1 && ctx.diag.group == 0 && !ctx.diag.armed);
}

static void check_one_engine(void) {
  model m = fresh_model();
  static tpu_context ctx;
  tpu_config config = fixture();
  config.tiu = (tpu_buffer){0};
  config.tdma.bus = UINT64_C(0x3582000300);
  setup(&ctx, &m, config, true);
  CHECK(tpu_memcpy(&ctx, 128, 0, 64) == TPU_OK);
  m.event = 0x10000;
  m.completed_id = 1;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(m.cleaned == 1 && m.dma_started && !m.tiu_started);
  CHECK(m.dma_list == 0xd608000c && m.dma_ctrl == 0x00012723);
  CHECK(op_is(&m, 0, TPU_CLEAN, UINT64_C(0x3582000300), 64));
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(m.nwrites == 13 && ctx.diag.raw == 0x10020);

  /* TIU-only batch via internal emitter (no local data preserved on reset). */
  m = fresh_model();
  config = fixture();
  config.tiu.bus = UINT64_C(0xde82000200);
  setup(&ctx, &m, config, true);
  tpu_view *const none[3] = {NULL, NULL, NULL};
  const uint32_t zero[28] = {0};
  CHECK(tpui_emit_tiu(&ctx, zero, none, NULL) == TPU_OK);
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(m.cleaned == 2 && !m.dma_started && m.tiu_started);
  CHECK(m.t_high == 0x112233de && m.nops == 1);
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(m.nwrites == 13 && m.read_tiu == 3 && !m.dma_ack);
  CHECK(m.released == 1 && m.reclaimed == 0); /* nothing written to DDR */
}

static void check_retry(void) {
  _Alignas(256) static unsigned char tiu[512];
  model m = fresh_model();
  static tpu_context ctx;
  tpu_config config = fixture();
  config.tiu = (tpu_buffer){tiu, 0x82500000, sizeof(tiu)};
  const unsigned char *dma = config.tdma.cpu;
  tpu_view *const none[3] = {NULL, NULL, NULL};
  const uint32_t zero[28] = {0};
  setup(&ctx, &m, config, true);
  CHECK(tpu_submit(&ctx, 20) == TPU_EINVAL);
  build_copy(&ctx);
  CHECK(tpu_submit(&ctx, 0) == TPU_EINVAL);
  CHECK(tpu_submit(&ctx, UINT32_MAX) == TPU_EINVAL);
  CHECK(!m.prepared && !m.handed && !m.nwrites);

  m.fail_prepare = true;
  CHECK(tpu_submit(&ctx, 20) == TPU_EIO);
  CHECK(ctx.state == TPU_BUILDING && !m.handed && !m.nwrites && !m.released);
  CHECK((dma[64] & 0x0c) == 0x0c && (tiu[96] & 0x12) == 0x12);
  CHECK(tpu_memcpy(&ctx, 256, 0, 64) == TPU_OK);
  CHECK(tpui_emit_tiu(&ctx, zero, none, NULL) == TPU_OK);
  CHECK(!(dma[64] & 0x0c) && !(tiu[96] & 0x12));
  m.fail_prepare = false;
  m.completed_id = 3;
  m.tiu_id = 2;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(op_is(&m, 0, TPU_CLEAN, 0x82500000, 384)); /* 2 x 112 + 128 */
  CHECK(op_is(&m, 1, TPU_CLEAN, 0x82000300, 192));
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(m.prepared == 2 && m.released == 1);
  CHECK((dma[128] & 0x0c) == 0x0c && (tiu[208] & 0x12) == 0x12);
}

static void check_quarantine(tpu_context *ctx, model *m, unsigned acks) {
  CHECK(ctx->state == TPU_FAULT);
  CHECK(tpu_begin(ctx) == TPU_ESTATE);
  CHECK(tpu_submit(ctx, 20) == TPU_ESTATE);
  CHECK(tpu_wait(ctx) == TPU_ESTATE);
  CHECK(tpu_poll(ctx) == TPU_ESTATE);
  CHECK(tpu_pio_copy(ctx, 0x2000, 0, 64, 20) == TPU_ESTATE);
  const unsigned invalidated = m->reclaimed;
  m->recovering = true;
  m->deny_recovery = true;
  CHECK(tpu_recover(ctx) == TPU_EIO);
  CHECK(ctx->state == TPU_FAULT && !m->released && m->reclaimed == invalidated);
  m->deny_recovery = false;
  CHECK(tpu_recover(ctx) == TPU_OK);
  CHECK(m->recovered == 2 && m->released == 1 &&
        m->reclaimed == invalidated + 1u);
  /* An unexpected cause is acknowledged by recovery, never otherwise. */
  CHECK(m->recovery_acks == acks);
  CHECK(tpu_begin(ctx) == TPU_OK);
}

static void check_faults(void) {
  static tpu_context ctx;
  for (int i = 0; i < 5; ++i) {
    model m = fresh_model();
    setup(&ctx, &m, fixture(), true);
    build_copy(&ctx);
    m.stale_tiu = i == 0;
    m.stale_dma = i == 1;
    m.stale_dma_id = i == 3;
    m.stale_tiu_id = i == 4;
    if (i == 2) {
      /* A job past its deadline at the first poll. */
      CHECK(tpu_submit(&ctx, 1) == TPU_OK);
      CHECK(tpu_wait(&ctx) == TPU_ETIMEOUT);
      CHECK(m.dma_started && m.tiu_started && !m.dma_ack);
      m.skip_event = true; /* it never ends */
      check_quarantine(&ctx, &m, 0);
      continue;
    }
    CHECK(tpu_submit(&ctx, 20) == TPU_EIO);
    CHECK(!m.dma_started && !m.tiu_started);
    check_quarantine(&ctx, &m, i == 1 ? 1u : 0u);
  }

  const uint32_t events[] = {0x80000000, 0x80010000, 0x00030000, 0x00400000};
  for (size_t i = 0; i < sizeof(events) / sizeof(events[0]); ++i) {
    model m = fresh_model();
    setup(&ctx, &m, fixture(), true);
    build_copy(&ctx);
    m.event = events[i];
    CHECK(tpu_submit(&ctx, 20) == TPU_OK);
    CHECK(tpu_wait(&ctx) == TPU_EIO);
    CHECK(ctx.diag.raw == (events[i] | 0x20u));
    CHECK(ctx.diag.d_irq == ctx.diag.raw && ctx.diag.d_sync == 0x2feed);
    CHECK(ctx.diag.d_ctrl == 0x22723 && ctx.diag.d_base == 0x0208000c);
    CHECK(ctx.diag.t_high == 0x11223300 && ctx.diag.t_aux == 0x5400081e);
    CHECK(!m.dma_ack); /* left pending for the record */
    check_quarantine(&ctx, &m, 1);
  }

  for (int i = 0; i < 3; ++i) {
    model m = fresh_model();
    setup(&ctx, &m, fixture(), true);
    build_copy(&ctx);
    m.sticky_event = i == 0;
    m.completed_id = i == 0 ? 2u : (i == 1 ? 1u : 3u);
    CHECK(tpu_submit(&ctx, 20) == TPU_OK);
    CHECK(tpu_wait(&ctx) == TPU_EIO);
    CHECK(m.disarms == 1);
    CHECK(ctx.diag.dma_id == m.completed_id);
    CHECK((ctx.diag.after_ack != 0) == m.sticky_event);
    check_quarantine(&ctx, &m, i == 0 ? 1u : 0u);
  }
}

static void check_timeouts(void) {
  static tpu_context ctx;
  for (int i = 0; i < 5; ++i) {
    model m = fresh_model();
    setup(&ctx, &m, fixture(), true);
    build_copy(&ctx);
    m.ticks = UINT32_MAX - 2u;
    m.skip_event = i == 0;
    if (i == 1) {
      m.event = 0x00200000;
      m.tick_step = 0; /* a stalled timer, only the ignored shape event */
    }
    m.short_tiu = i == 2;
    m.no_done = i == 3;
    CHECK(tpu_submit(&ctx, 7) == TPU_OK);
    if (i == 4) m.ticks += 6; /* the caller comes back after the deadline */
    CHECK(tpu_wait(&ctx) == TPU_ETIMEOUT);
    CHECK(m.dma_ack == (i == 2 || i == 3));
    if (i == 1) CHECK(ctx.diag.raw == 0x00200020 && m.idles == 8);
    if (i == 2 || i == 3) CHECK(ctx.diag.dma_id == 2);
    m.skip_event = true;
    check_quarantine(&ctx, &m, 0);
  }

  /* Accept a completed job even if the poll occurs past the deadline. */
  model m = fresh_model();
  setup(&ctx, &m, fixture(), true);
  build_copy(&ctx);
  m.fast = true;
  CHECK(tpu_submit(&ctx, 5) == TPU_OK);
  m.ticks += 1000;
  CHECK(tpu_poll(&ctx) == TPU_OK);
  CHECK(ctx.state == TPU_IDLE && m.released == 1);
}

/* Verify recovery drains TDMA before resetting: clear D_ENABLE and require
 * TPU_DRAIN_READS consecutive idle status reads (bits 4:1 set, 6:5 clear),
 * bounded by drain_limit, invoking idle() between reads. */
static void check_drain(void) {
  static tpu_context ctx;
  static const uint32_t busy[] = {0x78, 0x38, 0x78, 0x38, 0x78};
  /* Idle reads interrupted by bit 1 clear and bit 6 set reset the run counter;
   * bit 0 and bits 31:7 are masked out. */
  static const uint32_t flicker[] = {0x78, 0x1f, 0x1e,       0x1d,
                                     0x5e, 0x1e, 0xffffff9f, 0x1f};
  for (int i = 0; i < 2; ++i) {
    model m = fresh_model();
    setup(&ctx, &m, fixture(), true);
    build_copy(&ctx);
    CHECK(tpu_submit(&ctx, 1) == TPU_OK);
    CHECK(tpu_wait(&ctx) == TPU_ETIMEOUT);
    CHECK(ctx.diag.d_status == 0x1f && ctx.diag.drain_polls == 0);
    const uint32_t *script = i == 0 ? busy : flicker;
    m.status_n = i == 0 ? 5u : 8u;
    for (unsigned k = 0; k < m.status_n; ++k) m.status_script[k] = script[k];
    const unsigned reads = m.status_reads;
    const unsigned idles = m.idles;
    m.skip_event = true;
    CHECK(tpu_recover(&ctx) == TPU_OK);
    /* Both scripts end their last active read on sample 5; idle starts at 6. */
    const unsigned polls = 5u + TPU_DRAIN_READS;
    CHECK(ctx.diag.drain_polls == polls && m.status_reads == reads + polls);
    CHECK(m.idles == idles + polls - 1u && m.recovered == 1);
    CHECK(ctx.state == TPU_IDLE && m.released == 1);
  }

  /* Drain timeout: no ack/reset; buffers stay quarantined until drain works. */
  model m = fresh_model();
  setup(&ctx, &m, fixture(), true); /* a drain limit of 200 */
  build_copy(&ctx);
  m.event = 0x80000000; /* an unexpected cause, for recovery to acknowledge */
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(tpu_wait(&ctx) == TPU_EIO);
  m.never_drains = true;
  m.recovering = true;
  const unsigned invalidated = m.reclaimed;
  CHECK(tpu_recover(&ctx) == TPU_EIO);
  CHECK(ctx.diag.drain_polls == 200 && ctx.diag.d_status == 0x78);
  CHECK(m.recovered == 0 && m.recovery_acks == 0 && !m.released);
  CHECK(ctx.state == TPU_FAULT && m.reclaimed == invalidated);
  CHECK(tpu_begin(&ctx) == TPU_ESTATE);
  m.never_drains = false;
  CHECK(tpu_recover(&ctx) == TPU_OK);
  CHECK(m.recovered == 1 && m.recovery_acks == 1 && m.released == 1);
  CHECK(ctx.diag.drain_polls == TPU_DRAIN_READS);

  /* Reject drain limits below TPU_DRAIN_READS; 0 falls back to poll_limit. */
  tpu_config c = fixture();
  c.port = ctx.config.port;
  c.poll_limit = TPU_DRAIN_READS - 1u;
  CHECK(tpu_init(&ctx, &c) == TPU_EINVAL);
  c.drain_limit = TPU_DRAIN_READS;
  CHECK(tpu_init(&ctx, &c) == TPU_OK);
  c.drain_limit = TPU_DRAIN_READS - 1u;
  c.poll_limit = 1000;
  CHECK(tpu_init(&ctx, &c) == TPU_EINVAL);
  c.drain_limit = 0;
  CHECK(tpu_init(&ctx, &c) == TPU_OK);

  /* No port, missing register hooks, or limit below TPU_DRAIN_READS: not
   * drained and D_CTRL untouched. */
  CHECK(tpu_drain(NULL, 100, NULL) == 0);
  tpu_platform bare = {0};
  CHECK(tpu_drain(&bare, 100, NULL) == 0);
  const size_t writes_before = m.nwrites;
  CHECK(tpu_drain(&ctx.config.port, TPU_DRAIN_READS - 1u, NULL) == 0);
  CHECK(m.nwrites == writes_before);
}

/* Verify arm callback is optional. */
static void check_without_arm(void) {
  model m = fresh_model();
  static tpu_context ctx;
  setup(&ctx, &m, fixture(), true);
  ctx.config.port.arm = NULL;
  build_copy(&ctx);
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(m.arms == 0 && m.released == 1);
  CHECK(m.nwrites == sizeof(mixed) / sizeof(mixed[0]));
}

/* Group limit of 1: three single-engine groups preserving local SRAM and
 * resetting IDs per group. */
static void check_groups(void) {
  model m = fresh_model();
  static tpu_context ctx;
  tpu_config config = fixture();
  config.group_limit = 1;
  setup(&ctx, &m, config, true);
  build_copy(&ctx);
  CHECK(ctx.ngroups == 3);
  m.completed_id = 1;
  m.fast = true;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(m.dma_started && !m.tiu_started && m.dma_list == 0x0208000c);
  CHECK(m.dma_ctrl == 0x00012723 && ctx.diag.groups == 3);
  CHECK(op_is(&m, 0, TPU_CLEAN, 0x82000200, 256));
  CHECK(op_is(&m, 1, TPU_CLEAN, 0x82000300, 128));
  CHECK(tpu_poll(&ctx) == TPU_EBUSY);
  CHECK(ctx.running == 1 && ctx.diag.group == 0);
  CHECK(m.tiu_started && !m.dma_started);
  CHECK(tpu_poll(&ctx) == TPU_EBUSY);
  CHECK(ctx.running == 2 && ctx.diag.group == 1);
  CHECK(m.dma_started && m.dma_list == 0x0208000d);
  CHECK(tpu_poll(&ctx) == TPU_OK);
  CHECK(ctx.state == TPU_IDLE && ctx.diag.group == 2);
  CHECK(m.nwrites == 39 && m.released == 1 && m.reclaimed == 1);
  /* Armed only on groups with TDMA commands (groups 0 and 2, not group 1). */
  CHECK(m.arms == 2 && m.arm_writes[0] == 7);
  CHECK(m.arm_writes[0] < m.arm_writes[1]);
  unsigned id_resets = 0;
  for (size_t i = 0; i < m.nwrites; ++i)
    id_resets += m.writes[i].address == DMA && m.writes[i].value == 4u;
  CHECK(id_resets == 3);

  /* Shared deadline expires between groups: group 1 is not launched. */
  m = fresh_model();
  setup(&ctx, &m, config, true);
  build_copy(&ctx);
  m.completed_id = 1;
  m.fast = true;
  CHECK(tpu_submit(&ctx, 5) == TPU_OK);
  m.ticks += 100;
  CHECK(tpu_poll(&ctx) == TPU_ETIMEOUT);
  CHECK(ctx.running == 0 && !m.tiu_started);
  m.skip_event = true;
  check_quarantine(&ctx, &m, 0);

  /* A fault in a later group names it. */
  m = fresh_model();
  setup(&ctx, &m, config, true);
  build_copy(&ctx);
  m.completed_id = 1;
  m.fast = true;
  m.no_done = true;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(tpu_wait(&ctx) == TPU_ETIMEOUT);
  CHECK(ctx.diag.group == 1 && ctx.running == 1);
  m.skip_event = true;
  check_quarantine(&ctx, &m, 0);
}

/* Inline (PIO) copies: 16 words written to D_INLINE, no list, ID 0. */
static void check_inline(void) {
  model m = fresh_model();
  static tpu_context ctx;
  setup(&ctx, &m, fixture(), false);
  m.event = 0x00010000;
  m.completed_id = 0;
  CHECK(tpu_pio_copy(NULL, 0x1000, 0, 64, 20) == TPU_EINVAL);
  CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 0, 20) == TPU_EINVAL);
  CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 64, 0) == TPU_EINVAL);
  CHECK(tpu_pio_copy(&ctx, 0x20, 0, 64, 20) == TPU_EINVAL);
  CHECK(tpu_pio_copy(&ctx, 0x3fc1, 0, 64, 20) == TPU_ERANGE);
  CHECK(tpu_pio_copy_2d(&ctx, 0x1000, 8, 0, 32, 16, 3, 20) == TPU_EINVAL);
  CHECK(tpu_pio_copy_2d(&ctx, 0x1000, 64, 0, 32, 16, 65536, 20) == TPU_ERANGE);
  CHECK(!m.prepared);
  CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 64, 20) == TPU_OK);
  CHECK(ctx.state == TPU_RUNNING && ctx.pio && m.dma_started);
  CHECK(!m.tiu_started && m.dma_ctrl == 0x00012721);
  CHECK(tpu_pio_copy(&ctx, 0x2000, 0, 64, 20) == TPU_EBUSY);
  CHECK(tpu_begin(&ctx) == TPU_EBUSY);
  CHECK(m.nwrites == 27);
  CHECK(m.arms == 1 && m.arm_writes[0] == 7); /* before the inline words */
  for (unsigned i = 0; i < 16; ++i) {
    CHECK(m.writes[7 + i].address == DMA + 0x10 + 4 * i);
    CHECK(m.writes[7 + i].value == linear[i]);
  }
  CHECK(m.writes[23].address == DMA + 0xa0 &&
        m.writes[24].address == DMA + 0xa4);
  CHECK(m.writes[25].address == DMA + 8 && m.writes[25].value == 0x20);
  CHECK(m.nops == 2 && m.cleaned == 0);
  CHECK(op_is(&m, 0, TPU_CLEAN, 0x82110000, 64));
  CHECK(op_is(&m, 1, TPU_CLEAN_INVALIDATE, 0x82111000, 64));
  CHECK(tpu_wait(&ctx) == TPU_OK);
  CHECK(m.nwrites == 28 && ctx.diag.dma_id == 0 && m.released == 1);
  CHECK(op_is(&m, 2, TPU_INVALIDATE, 0x82111000, 64));

  /* The rectangular form. */
  m = fresh_model();
  setup(&ctx, &m, fixture(), false);
  m.completed_id = 0;
  m.fast = true;
  CHECK(tpu_pio_copy_2d(&ctx, 0x1000, 64, 0, 32, 16, 3, 20) == TPU_OK);
  CHECK(m.writes[7].value == 0x8d && m.writes[7 + 4].value == 0x00010040);
  CHECK(m.writes[7 + 5].value == 0xc0 && m.writes[7 + 7].value == 0x60);
  CHECK(m.writes[7 + 9].value == 0x00030010);
  CHECK(op_is(&m, 0, TPU_CLEAN, 0x82110000, 128)); /* 2 x 32 + 16 bytes */
  CHECK(op_is(&m, 1, TPU_CLEAN_INVALIDATE, 0x82111000, 192)); /* 144 */
  CHECK(tpu_wait(&ctx) == TPU_OK);

  /* An inline copy may follow a list job, and a list job an inline copy. */
  CHECK(tpu_begin(&ctx) == TPU_OK);
  CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 64, 20) == TPU_ESTATE);
}

/* Where a write lands: n x c x h runs of w bytes from `at`. */
typedef struct {
  size_t at;
  uint32_t n, c, h, w, ns, cs, hs;
} write_rows;

enum { OUT = 0x1000, OUT_END = 0x4000 };

/* A job whose data buffer is the CPU's cached view of separate DDR: only cache
 * maintenance moves bytes between the two. */
static void setup_rows(tpu_context *ctx, model *m, bool begin) {
  static unsigned char dram[OUT_END];
  *m = fresh_model();
  m->dram = dram;
  m->fast = true;
  setup(ctx, m, fixture(), begin);
  fill_bytes(ctx->config.data.cpu, 0x11, OUT_END);
}

/* Finish a running job that writes `rows`. Meanwhile the CPU writes every line
 * of the output area that no row touches. Neither side's data may be lost, nor
 * what the CPU had written beside the rows before the job. */
static void finish_rows(tpu_context *ctx, model *m, const write_rows *rows,
                        unsigned count) {
  enum { ROW = 1, LINE = 2 };
  static unsigned char touched[OUT_END];
  unsigned char *cpu = ctx->config.data.cpu;
  fill_bytes(touched, 0, sizeof(touched));
  for (unsigned i = 0; i < count; ++i) {
    const write_rows *r = &rows[i];
    for (uint32_t k = 0; k < r->n * r->c * r->h; ++k) {
      const size_t from = r->at + (size_t)(k / r->h / r->c) * r->ns +
                          (size_t)(k / r->h % r->c) * r->cs +
                          (size_t)(k % r->h) * r->hs;
      CHECK(from >= OUT && from + r->w <= OUT_END);
      if (from < OUT || from + r->w > OUT_END) return;
      for (size_t b = from; b < from + r->w; ++b) touched[b] |= ROW;
      for (size_t b = from & ~(size_t)63; b < from + r->w || (b & 63u); ++b)
        touched[b] |= LINE;
    }
  }
  CHECK(ctx->state == TPU_RUNNING);
  m->completed_id = ctx->groups[0].nd; /* as in any later group; 0 inline */
  for (size_t b = OUT; b < OUT_END; ++b) {
    if (touched[b] & ROW) m->dram[b] = 0xdd;
    if (!touched[b]) cpu[b] = 0xcc;
  }
  CHECK(tpu_wait(ctx) == TPU_OK);
  unsigned device = 0, beside = 0, gaps = 0;
  for (size_t b = OUT; b < OUT_END; ++b) {
    if (touched[b] & ROW)
      device += cpu[b] != 0xdd;
    else if (touched[b])
      beside += cpu[b] != 0x11;
    else
      gaps += cpu[b] != 0xcc;
  }
  CHECK(!device);
  CHECK(!beside);
  CHECK(!gaps);
}

/* Reclaim leaves alone the cache lines between the rows of a strided write. */
static void check_gaps(void) {
  static tpu_context ctx;
  model m;
  static const uint32_t pitches[] = {16, 48, 79, 80, 100, 128, 144, 192, 250};
  static const size_t starts[] = {OUT, OUT + 1, OUT + 50};
  for (unsigned i = 0; i < 27; ++i) {
    const uint32_t pitch = pitches[i % 9];
    const size_t at = starts[i / 9];
    const write_rows rows = {at, 1, 1, 9, 16, 1, 1, pitch};
    setup_rows(&ctx, &m, true);
    CHECK(tpu_memcpy_2d(&ctx, at, pitch, 0, 16, 16, 9) == TPU_OK);
    CHECK(tpu_submit(&ctx, 200) == TPU_OK);
    finish_rows(&ctx, &m, &rows, 1);

    setup_rows(&ctx, &m, false);
    CHECK(tpu_pio_copy_2d(&ctx, at, pitch, 0, 16, 16, 9, 200) == TPU_OK);
    finish_rows(&ctx, &m, &rows, 1);
  }

  /* Gaps at each level of a tensor: rows, channels, batches, all, none. */
  static const tpu_strides strides[] = {{1536, 512, 128}, {1024, 256, 16},
                                        {512, 64, 16},    {2048, 640, 160},
                                        {192, 64, 16},    {1100, 300, 74}};
  const tpu_shape shape = {2, 3, 4, 8};
  for (unsigned i = 0; i < sizeof(strides) / sizeof(strides[0]); ++i) {
    for (unsigned bf16 = 0; bf16 < 2; ++bf16) {
      const tpu_strides *s = &strides[i];
      const write_rows rows = {OUT + 32,        2,    3,    4,
                               bf16 ? 16u : 8u, s->n, s->c, s->h};
      tpu_tensor t;
      setup_rows(&ctx, &m, true);
      CHECK(tpu_alloc(&ctx, bf16 ? TPU_BF16 : TPU_U8, shape, &t) == TPU_OK);
      CHECK(tpu_fill(&ctx, t, 0) == TPU_OK);
      CHECK(tpu_store_strided(&ctx, OUT + 32, s, t) == TPU_OK);
      CHECK(tpu_submit(&ctx, 200) == TPU_OK);
      finish_rows(&ctx, &m, &rows, 1);
    }
  }

  /* A 6 x 20 BF16 matrix. */
  for (uint32_t pitch = 40; pitch <= 240; pitch += 50) {
    const write_rows rows = {OUT + 2, 1, 6, 1, 40, 1, pitch, 40};
    tpu_tensor t;
    setup_rows(&ctx, &m, true);
    CHECK(tpu_alloc_matrix(&ctx, TPU_BF16, 6, 20, 0, &t) == TPU_OK);
    CHECK(tpu_load_matrix(&ctx, t, 0, 40) == TPU_OK);
    CHECK(tpu_store_matrix(&ctx, OUT + 2, pitch, t) == TPU_OK);
    CHECK(tpu_submit(&ctx, 200) == TPU_OK);
    finish_rows(&ctx, &m, &rows, 1);
  }

  /* Interleaved columns, whose tracked spans merge, and a write in a gap. */
  const write_rows mixed_rows[] = {{OUT, 1, 1, 8, 32, 1, 1, 512},
                                   {OUT + 128, 1, 1, 8, 70, 1, 1, 512},
                                   {OUT + 320, 1, 1, 1, 64, 1, 1, 1}};
  for (unsigned limit = 0; limit < 2; ++limit) { /* one group, then three */
    setup_rows(&ctx, &m, false);
    ctx.config.group_limit = limit;
    CHECK(tpu_begin(&ctx) == TPU_OK);
    CHECK(tpu_memcpy_2d(&ctx, OUT, 512, 0, 32, 32, 8) == TPU_OK);
    CHECK(tpu_memcpy_2d(&ctx, OUT + 128, 512, 0, 70, 70, 8) == TPU_OK);
    CHECK(tpu_memcpy(&ctx, OUT + 320, 0, 64) == TPU_OK);
    CHECK(ctx.nwrites == 1 && ctx.ngroups == (limit ? 3u : 1u));
    CHECK(tpu_submit(&ctx, 200) == TPU_OK);
    finish_rows(&ctx, &m, mixed_rows, 3);
  }
}

/* Start the model's record of a job afresh, as before its first one. */
static void next_job(model *m) {
  model n = fresh_model();
  for (unsigned i = 0; i < 3; ++i) n.buffers[i] = m->buffers[i];
  n.dram = m->dram;
  n.fast = m->fast;
  n.completed_id = m->completed_id;
  *m = n;
}

/* A batch runs again with the same lists, maintenance and register accesses. */
static void check_resubmit(void) {
  static tpu_context ctx;
  static unsigned char lists[2][0x200];
  CHECK(tpu_resubmit(NULL, 20) == TPU_EINVAL);
  for (uint32_t limit = 0; limit < 2; ++limit) { /* one group, then three */
    model m = fresh_model();
    tpu_config config = fixture();
    config.group_limit = limit;
    setup(&ctx, &m, config, false);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_ESTATE); /* nothing built yet */
    CHECK(tpu_begin(&ctx) == TPU_OK);
    build_copy(&ctx);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_ESTATE); /* not submitted yet */
    m.completed_id = limit ? 1u : 2u;
    m.fast = true;
    CHECK(tpu_submit(&ctx, 20) == TPU_OK);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_EBUSY);
    CHECK(tpu_wait(&ctx) == TPU_OK);
    copy_bytes(lists[0], config.tdma.cpu, sizeof(lists[0]));
    copy_bytes(lists[1], config.tiu.cpu, config.tiu.bytes);

    for (unsigned run = 0; run < 3; ++run) {
      const model first = m;
      next_job(&m);
      CHECK(tpu_resubmit(&ctx, 0) == TPU_EINVAL);
      m.fail_prepare = true;
      CHECK(tpu_resubmit(&ctx, 20) == TPU_EIO);
      CHECK(ctx.state == TPU_IDLE && !m.nwrites && !m.nops);
      m.fail_prepare = false;
      CHECK(tpu_resubmit(&ctx, 20) == TPU_OK);
      CHECK(tpu_wait(&ctx) == TPU_OK);
      CHECK(m.released == 1 && m.nwrites == first.nwrites);
      CHECK(same_bytes(m.writes, first.writes, sizeof(m.writes)));
      CHECK(m.nops == first.nops);
      for (size_t i = 0; i < m.nops; ++i)
        CHECK(op_is(&m, i, first.ops[i].op, first.ops[i].bus,
                    first.ops[i].bytes));
      CHECK(same_bytes(lists[0], config.tdma.cpu, sizeof(lists[0])));
      CHECK(same_bytes(lists[1], config.tiu.cpu, config.tiu.bytes));
    }

    /* After a fault: only once recovered. */
    next_job(&m);
    CHECK(tpu_resubmit(&ctx, 1) == TPU_OK);
    m.skip_event = true;
    m.ticks += 100;
    CHECK(tpu_wait(&ctx) == TPU_ETIMEOUT);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_ESTATE);
    CHECK(tpu_recover(&ctx) == TPU_OK);
    next_job(&m);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_OK && tpu_wait(&ctx) == TPU_OK);

    /* A refused inline copy changes nothing; one that ran replaced the batch,
     * even if the port did not let it start. */
    next_job(&m);
    CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 0, 20) == TPU_EINVAL);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_OK && tpu_wait(&ctx) == TPU_OK);
    next_job(&m);
    m.fail_prepare = true;
    CHECK(tpu_pio_copy(&ctx, 0x1000, 0, 64, 20) == TPU_EIO);
    m.fail_prepare = false;
    CHECK(tpu_resubmit(&ctx, 20) == TPU_ESTATE);
    CHECK(!m.nwrites);
    CHECK(tpu_begin(&ctx) == TPU_OK);
    CHECK(tpu_resubmit(&ctx, 20) == TPU_ESTATE);
  }

  /* New inputs, and a strided output whose gaps the CPU uses, each time. */
  model m;
  const write_rows rows = {OUT, 1, 1, 9, 16, 1, 1, 144};
  setup_rows(&ctx, &m, true);
  CHECK(tpu_memcpy_2d(&ctx, OUT, 144, 0, 16, 16, 9) == TPU_OK);
  CHECK(tpu_submit(&ctx, 200) == TPU_OK);
  finish_rows(&ctx, &m, &rows, 1);
  unsigned char *cpu = ctx.config.data.cpu;
  for (int value = 1; value < 4; ++value) {
    next_job(&m);
    fill_bytes(cpu, value, 144);
    fill_bytes(cpu + OUT, 0x11, OUT_END - OUT);
    CHECK(tpu_resubmit(&ctx, 200) == TPU_OK);
    for (size_t i = 0; i < 144; ++i) CHECK(m.dram[i] == value);
    finish_rows(&ctx, &m, &rows, 1);
  }
}

typedef struct {
  unsigned writes, barriers;
} base_log;

static void base_write(void *user, uintptr_t address, uint32_t value) {
  base_log *log = user;
  CHECK(address == DMA + 0x70 + (uintptr_t)4 * log->writes && value == 0);
  CHECK(log->barriers == log->writes);
  ++log->writes;
}

static void base_barrier(void *user) { ++((base_log *)user)->barriers; }

/* A port clears the ten array base registers after a reset; no job writes them
 * (write32 refuses it). */
static void check_bases(void) {
  base_log log = {0, 0};
  const tpu_platform port = {
      .user = &log, .write32 = base_write, .barrier = base_barrier};
  tpu_clear_bases(&port);
  CHECK(log.writes == 10 && log.barriers == 10);
}

/* An arming read with only the ignored shape bit set is logged and re-read;
 * any effective pending cause fails launch. */
static void check_arming(void) {
  model m = fresh_model();
  static tpu_context ctx;
  setup(&ctx, &m, fixture(), true);
  build_copy(&ctx);
  m.shape_after_ack = true;
  CHECK(tpu_submit(&ctx, 20) == TPU_OK);
  CHECK(ctx.diag.armed == 0x00200000);
  CHECK(tpu_wait(&ctx) == TPU_OK);
}

int main(void) {
  CHECK(tpu_submit(NULL, 20) == TPU_EINVAL);
  CHECK(tpu_poll(NULL) == TPU_EINVAL);
  CHECK(tpu_wait(NULL) == TPU_EINVAL);
  CHECK(tpu_recover(NULL) == TPU_EINVAL);
  check_mixed();
  check_one_engine();
  check_retry();
  check_faults();
  check_timeouts();
  check_drain();
  check_groups();
  check_inline();
  check_without_arm();
  check_arming();
  check_gaps();
  check_resubmit();
  check_bases();
  return check_result("tpu runtime");
}

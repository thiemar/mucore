/* Job execution, polling, draining, recovery, and inline (PIO) copies.
 * Completion status is read exclusively here via polling; platform ports keep
 * CPU TPU interrupts masked or one-shot silenced. */
#include "tpu_internal.h"

/* Physical byte addresses, one little-endian 32-bit transfer per access. */
enum {
  D_CTRL = TPU_TDMA_BASE + 0x000,
  D_LIST = TPU_TDMA_BASE + 0x004,
  D_IRQ = TPU_TDMA_BASE + 0x008,
  D_SYNC = TPU_TDMA_BASE + 0x00c,
  D_INLINE = TPU_TDMA_BASE + 0x010, /* the 16 words of an inline command */
  D_ARRAY = TPU_TDMA_BASE + 0x070,
  D_DEBUG = TPU_TDMA_BASE + 0x0a0,
  D_DCM = TPU_TDMA_BASE + 0x0a4,
  D_STATUS = TPU_TDMA_BASE + 0x0ec,
  T_CTRL = TPU_TIU_BASE + 0x100,
  T_LIST_LOW = TPU_TIU_BASE + 0x104,
  T_LIST_HIGH = TPU_TIU_BASE + 0x108,
  T_AUX = TPU_TIU_BASE + 0x10c
};

/* D+0x000 */
#define D_ENABLE UINT32_C(0x00000001)
#define D_LIST_MODE UINT32_C(0x00000002)
#define D_RESET_SYNCID UINT32_C(0x00000004)
#define D_FORCE_1ARRAY UINT32_C(0x00000020)
#define D_BURST UINT32_C(0x00000300)
#define D_ALIGN_64 UINT32_C(0x00000400)
#define D_INTRA_OFF UINT32_C(0x00002000)
#define D_START (D_INTRA_OFF | D_ALIGN_64 | D_BURST | D_FORCE_1ARRAY | D_ENABLE)
#define D_COUNT(n) ((uint32_t)(n) << 16)
/* D+0x008: causes in the upper half, masks in the lower. */
#define D_ACK UINT32_C(0xffff0000)
#define D_CAUSES UINT32_C(0xffff0000)
#define D_EFFECTIVE UINT32_C(0xffdf0000) /* all but the shape condition */
#define D_EOD UINT32_C(0x00010000)
#define D_IGNORE_SHAPE UINT32_C(0x00000020)
/* D+0x0EC (TDMA status): reads 0x38/0x58/0x78 while transferring (bits 5-6
 * active), 0x1F when idle or post-reset, and 0x1E when stalled waiting on a
 * halted TIU (safe to reset); bits 31:7 read 0. Idle condition: bits 4:1 set
 * and bits 6:5 clear, ignoring bit 0. */
#define D_STATUS_MASK UINT32_C(0x0000007e)
#define D_STATUS_QUIET UINT32_C(0x0000001e)
/* T+0x100 */
#define T_DONE UINT32_C(0x00000002)
#define T_ID(word) (((word) >> 6) & UINT32_C(0xffff))
#define T_LANES UINT32_C(0x3fc00000)
#define T_EIGHT_LANES UINT32_C(0x00c00000)
#define T_START UINT32_C(0xc0000001)
#define T_LIST_ENABLE UINT32_C(0x40000001)
/* T+0x10C */
#define T_RESET_ID UINT32_C(0x00000001)
#define T_PRE_EXE_OFF UINT32_C(0x00000800)

/* Order each register transaction across both device pages; ports with posted
 * writes are responsible for any required interconnect flushes. */
static uint32_t read_reg(tpu_context *ctx, uintptr_t addr) {
  const tpu_platform *p = &ctx->config.port;
  const uint32_t value = p->read32(p->user, addr);
  p->barrier(p->user);
  return value;
}

static void write_reg(tpu_context *ctx, uintptr_t addr, uint32_t value) {
  const tpu_platform *p = &ctx->config.port;
  p->write32(p->user, addr, value);
  p->barrier(p->user);
}

static bool expired(tpu_context *ctx) {
  const tpu_platform *p = &ctx->config.port;
  const uint32_t elapsed = p->ticks(p->user) - ctx->start_tick;
  return elapsed >= ctx->timeout_ticks;
}

static int fault(tpu_context *ctx, int cause) {
  const tpu_platform *p = &ctx->config.port;
  tpu_diagnostics *d = &ctx->diag;
  if (p->disarm) p->disarm(p->user);
  ctx->state = TPU_FAULT;
  d->group = ctx->running;
  /* Leave clocks and DMA ownership intact pending platform recovery. */
  d->d_ctrl = read_reg(ctx, D_CTRL);
  d->d_base = read_reg(ctx, D_LIST);
  d->d_irq = read_reg(ctx, D_IRQ);
  d->d_sync = read_reg(ctx, D_SYNC);
  d->t_ctrl = read_reg(ctx, T_CTRL);
  d->t_high = read_reg(ctx, T_LIST_HIGH);
  d->t_aux = read_reg(ctx, T_AUX);
  d->d_status = read_reg(ctx, D_STATUS);
  d->drain_polls = 0;
  return cause;
}

/* Perform cache maintenance on whole lines; tpu_init() ensures buffer
 * alignment matches cache_line so rounding stays within bounds. */
static void maintain(tpu_context *ctx, const tpu_buffer *buffer, uint64_t start,
                     uint64_t end, tpu_cache_op op) {
  const tpu_platform *p = &ctx->config.port;
  const uint64_t line = ctx->config.cache_line;
  start &= ~(line - 1u);
  end = (end + line - 1u) & ~(line - 1u);
  tpu_buffer range;
  range.cpu = (unsigned char *)buffer->cpu + (size_t)(start - buffer->bus);
  range.bus = start;
  range.bytes = (size_t)(end - start);
  p->cache(p->user, op, &range);
}

/* Transfer descriptor lists and tracked DDR ranges to device ownership
 * (clean lists and read ranges; clean+invalidate write ranges, gaps between
 * rows included: cleaning those too loses nothing). */
static void hand_over(tpu_context *ctx) {
  const tpu_config *c = &ctx->config;
  size_t tiu = 0;
  for (uint32_t i = 0; i < ctx->ngroups; ++i) {
    const tpu_group *g = &ctx->groups[i];
    if (g->nt)
      tiu = g->tiu_offset + (size_t)g->nt * TIU_COMMAND_BYTES + TIU_TAIL_BYTES;
  }
  const tpu_group *last = &ctx->groups[ctx->ngroups - 1u];
  const size_t tdma = last->tdma_offset + (size_t)last->nd * TDMA_COMMAND_BYTES;
  if (tiu) maintain(ctx, &c->tiu, c->tiu.bus, c->tiu.bus + tiu, TPU_CLEAN);
  if (tdma) maintain(ctx, &c->tdma, c->tdma.bus, c->tdma.bus + tdma, TPU_CLEAN);
  for (uint32_t i = 0; i < ctx->nreads; ++i)
    maintain(ctx, &c->data, ctx->reads[i].start, ctx->reads[i].end, TPU_CLEAN);
  for (uint32_t i = 0; i < ctx->nwrites; ++i)
    maintain(ctx, &c->data, ctx->writes[i].start, ctx->writes[i].end,
             TPU_CLEAN_INVALIDATE);
  c->port.barrier(c->port.user);
}

/* Invalidate the lines one TDMA command wrote, leaving out the lines between
 * its rows: the CPU may have written those while the job ran. */
static void invalidate_runs(tpu_context *ctx, const uint32_t words[16]) {
  const uint64_t line = ctx->config.cache_line;
  tpui_endpoint e;
  if (!tpui_dma_writes(words, line, &e)) return;
  for (uint32_t n = 0; n < e.n; ++n) {
    for (uint32_t c = 0; c < e.c; ++c) {
      for (uint32_t h = 0; h < e.h; ++h) {
        const uint64_t at = e.addr + (uint64_t)n * e.ns + (uint64_t)c * e.cs +
                            (uint64_t)h * e.hs;
        maintain(ctx, &ctx->config.data, at, at + e.w, TPU_INVALIDATE);
      }
    }
  }
}

/* Discard the CPU's stale copies of every line the job wrote. The tracked write
 * ranges are exact unless a command skipped whole lines between rows (gapped);
 * the commands themselves then say which lines were written. */
static void invalidate_writes(tpu_context *ctx) {
  const tpu_config *c = &ctx->config;
  if (!ctx->gapped) {
    for (uint32_t i = 0; i < ctx->nwrites; ++i)
      maintain(ctx, &c->data, ctx->writes[i].start, ctx->writes[i].end,
               TPU_INVALIDATE);
    return;
  }
  if (ctx->pio) {
    invalidate_runs(ctx, ctx->inline_words);
    return;
  }
  const unsigned char *list = c->tdma.cpu; /* groups follow one another */
  for (uint32_t i = 0; i < ctx->nd; ++i, list += TDMA_COMMAND_BYTES) {
    uint32_t words[16];
    for (unsigned j = 0; j < 16; ++j)
      words[j] = tpui_get32(list + (size_t)j * 4u);
    invalidate_runs(ctx, words);
  }
}

static int reclaim(tpu_context *ctx) {
  const tpu_config *c = &ctx->config;
  if (c->port.disarm) c->port.disarm(c->port.user);
  c->port.barrier(c->port.user);
  invalidate_writes(ctx);
  c->port.barrier(c->port.user);
  c->port.release(c->port.user);
  ctx->state = TPU_IDLE;
  return TPU_OK;
}

/* Zero the eight array base registers and two high-word registers once per job
 * so descriptors use direct physical addresses. */
static void set_bases(tpu_context *ctx) {
  for (unsigned i = 0; i < 10; ++i) write_reg(ctx, D_ARRAY + 4u * i, 0);
}

/* Reset both engines' sync IDs and clear pending events before each group or
 * inline copy. */
static void reset_ids(tpu_context *ctx) {
  const uint32_t aux = read_reg(ctx, T_AUX);
  write_reg(ctx, T_AUX, aux | T_RESET_ID);
  write_reg(ctx, T_AUX, aux & ~T_RESET_ID);
  write_reg(ctx, T_CTRL, read_reg(ctx, T_CTRL) & ~T_LIST_ENABLE);
  write_reg(ctx, T_CTRL, read_reg(ctx, T_CTRL) | T_DONE);
  write_reg(ctx, D_CTRL, D_RESET_SYNCID);
  write_reg(ctx, D_CTRL, 0);
  write_reg(ctx, D_IRQ, D_ACK);
}

/* Verify both engines are idle with zeroed IDs and no effective pending
 * interrupts before launching. Log the ignored shape bit if set and re-read. */
static bool armed(tpu_context *ctx) {
  uint32_t pending = read_reg(ctx, D_IRQ);
  if (!(pending & D_EFFECTIVE) && (pending & D_CAUSES)) {
    ctx->diag.armed = pending;
    pending = read_reg(ctx, D_IRQ);
  }
  const uint32_t sync = read_reg(ctx, D_SYNC);
  const uint32_t status = read_reg(ctx, T_CTRL);
  return !(pending & D_EFFECTIVE) && (sync >> 16) == 0 &&
         (status & T_DONE) == 0 && T_ID(status) == 0;
}

static void start_tiu(tpu_context *ctx, uint64_t list) {
  write_reg(ctx, T_LIST_LOW, (uint32_t)list);
  const uint32_t high = read_reg(ctx, T_LIST_HIGH) & UINT32_C(0xffffff00);
  write_reg(ctx, T_LIST_HIGH, high | (uint32_t)(list >> 32));
  write_reg(ctx, T_AUX, read_reg(ctx, T_AUX) | T_PRE_EXE_OFF);
  const uint32_t ctrl = read_reg(ctx, T_CTRL) & ~T_LANES;
  write_reg(ctx, T_CTRL, ctrl | T_EIGHT_LANES);
  write_reg(ctx, T_CTRL, read_reg(ctx, T_CTRL) | T_START);
}

static void start_tdma(tpu_context *ctx, uint64_t list, uint32_t count) {
  write_reg(ctx, D_LIST, (uint32_t)(list >> 6));
  write_reg(ctx, D_DEBUG, 0);
  write_reg(ctx, D_DCM, 0);
  write_reg(ctx, D_IRQ, D_IGNORE_SHAPE);
  write_reg(ctx, D_CTRL, D_COUNT(count) | D_START | D_LIST_MODE);
}

static int start_group(tpu_context *ctx, uint32_t index) {
  const tpu_config *c = &ctx->config;
  const tpu_group *g = &ctx->groups[index];
  ctx->running = index;
  reset_ids(ctx);
  if (!armed(ctx)) return fault(ctx, TPU_EIO);
  if (c->port.arm && g->nd) c->port.arm(c->port.user);
  ctx->dma_pending = g->nd != 0;
  /* Start both lists before polling as TDMA and TIU may wait on each other. */
  if (g->nt) start_tiu(ctx, c->tiu.bus + g->tiu_offset);
  if (g->nd) start_tdma(ctx, c->tdma.bus + g->tdma_offset, g->nd);
  return TPU_OK;
}

static const tpu_diagnostics no_diagnostics;

static int launch(tpu_context *ctx, uint32_t timeout_ticks, bool pio) {
  const tpu_platform *p = &ctx->config.port;
  ctx->diag = no_diagnostics;
  ctx->diag.groups = ctx->ngroups;
  if (!p->prepare(p->user)) return TPU_EIO;
  ctx->state = TPU_RUNNING;
  ctx->pio = pio;
  ctx->running = 0;
  ctx->timeout_ticks = timeout_ticks;
  ctx->start_tick = p->ticks(p->user);
  hand_over(ctx);
  set_bases(ctx);
  return TPU_OK;
}

int tpu_submit(tpu_context *ctx, uint32_t timeout_ticks) {
  int rc = tpui_building(ctx);
  if (rc != TPU_OK) return rc;
  if (!timeout_ticks || timeout_ticks > INT32_MAX) return TPU_EINVAL;
  rc = tpui_finalize(ctx);
  if (rc != TPU_OK) return rc;
  rc = launch(ctx, timeout_ticks, false);
  if (rc != TPU_OK) return rc;
  return start_group(ctx, 0);
}

int tpu_resubmit(tpu_context *ctx, uint32_t timeout_ticks) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state == TPU_RUNNING) return TPU_EBUSY;
  /* An inline copy leaves no commands: it reuses the first group. */
  if (ctx->state != TPU_IDLE || (!ctx->nd && !ctx->nt)) return TPU_ESTATE;
  ctx->state = TPU_BUILDING;
  const int rc = tpu_submit(ctx, timeout_ticks);
  if (ctx->state == TPU_BUILDING) ctx->state = TPU_IDLE; /* not started */
  return rc;
}

static void acknowledge_dma(tpu_context *ctx) {
  tpu_diagnostics *d = &ctx->diag;
  write_reg(ctx, D_IRQ, D_ACK);
  d->after_ack = read_reg(ctx, D_IRQ);
  d->dma_id = read_reg(ctx, D_SYNC) >> 16;
  d->tiu_snapshot = read_reg(ctx, T_CTRL);
}

/* Poll the active group once: return TPU_OK when both engines complete,
 * TPU_EBUSY while running, or TPU_EIO on error (leaving unexpected IRQ bits
 * pending for tpu_recover). */
static int check_group(tpu_context *ctx) {
  tpu_diagnostics *d = &ctx->diag;
  const tpu_group *g = &ctx->groups[ctx->running];
  const uint32_t irq = read_reg(ctx, D_IRQ);
  const uint32_t cause = irq & D_EFFECTIVE;
  if (ctx->dma_pending || !g->nd) d->raw = irq;
  if (cause && (!ctx->dma_pending || cause != D_EOD))
    return fault(ctx, TPU_EIO);
  if (ctx->dma_pending) {
    if (!cause) return TPU_EBUSY; /* wait for EOD before acknowledging */
    acknowledge_dma(ctx);
    /* Inline copies leave dma_id at zero; list mode must match g->nd. */
    if ((d->after_ack & D_EFFECTIVE) ||
        (ctx->pio ? d->dma_id != 0u : d->dma_id != g->nd))
      return fault(ctx, TPU_EIO);
    ctx->dma_pending = false;
  }
  if (g->nt) {
    /* Read T_DONE and command ID together from a single register sample. */
    d->tiu_last = read_reg(ctx, T_CTRL);
    if (!(d->tiu_last & T_DONE) || T_ID(d->tiu_last) < g->nt) return TPU_EBUSY;
    if (T_ID(d->tiu_last) != g->nt) return fault(ctx, TPU_EIO);
    write_reg(ctx, T_CTRL, d->tiu_last | T_DONE);
  }
  return TPU_OK;
}

int tpu_poll(tpu_context *ctx) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state != TPU_RUNNING) return TPU_ESTATE;
  int rc = check_group(ctx);
  /* Accept a completed group even if the deadline elapsed before this poll. */
  if (rc == TPU_EBUSY)
    return expired(ctx) ? fault(ctx, TPU_ETIMEOUT) : TPU_EBUSY;
  if (rc != TPU_OK) return rc;
  if (ctx->running + 1u < ctx->ngroups) {
    /* Check shared job deadline before launching the next group. */
    if (expired(ctx)) return fault(ctx, TPU_ETIMEOUT);
    /* Advance to next group using ID reset only (subsystem reset would lose
     * local SRAM contents needed by subsequent groups). */
    ctx->diag.group = ctx->running;
    rc = start_group(ctx, ctx->running + 1u);
    return rc == TPU_OK ? TPU_EBUSY : rc;
  }
  ctx->diag.group = ctx->running;
  return reclaim(ctx);
}

int tpu_wait(tpu_context *ctx) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state != TPU_RUNNING) return TPU_ESTATE;
  const tpu_platform *p = &ctx->config.port;
  /* Shared deadline across all groups; poll_limit prevents an infinite spin if
   * the platform tick counter stalls. */
  for (uint32_t i = 0; i < ctx->config.poll_limit; ++i) {
    const int rc = tpu_poll(ctx);
    if (rc != TPU_EBUSY) return rc;
    if (p->idle) p->idle(p->user);
  }
  return fault(ctx, TPU_ETIMEOUT);
}

/* Drain TDMA prior to resetting the engines (resetting during active DMA can
 * hang the SoC bus). Clear D_CTRL.ENABLE (an active descriptor still finishes)
 * and require TPU_DRAIN_READS consecutive idle status reads to avoid mistaking
 * inter-descriptor gaps for completion. */
uint32_t tpu_drain(const tpu_platform *port, uint32_t limit, uint32_t *status) {
  if (!port || !port->read32 || !port->write32 || !port->barrier ||
      limit < TPU_DRAIN_READS)
    return 0;
  const uint32_t ctrl = port->read32(port->user, D_CTRL);
  port->barrier(port->user);
  port->write32(port->user, D_CTRL, ctrl & ~D_ENABLE);
  port->barrier(port->user);
  uint32_t run = 0;
  for (uint32_t i = 0; i < limit; ++i) {
    const uint32_t word = port->read32(port->user, D_STATUS);
    port->barrier(port->user);
    if (status) *status = word;
    run = (word & D_STATUS_MASK) == D_STATUS_QUIET ? run + 1u : 0u;
    if (run == TPU_DRAIN_READS) return i + 1u;
    if (port->idle) port->idle(port->user);
  }
  return 0;
}

static bool drained(tpu_context *ctx) {
  tpu_diagnostics *d = &ctx->diag;
  const uint32_t limit = ctx->config.drain_limit ? ctx->config.drain_limit
                                                 : ctx->config.poll_limit;
  const uint32_t polls = tpu_drain(&ctx->config.port, limit, &d->d_status);
  d->drain_polls = polls ? polls : limit;
  return polls != 0;
}

int tpu_recover(tpu_context *ctx) {
  if (!ctx) return TPU_EINVAL;
  if (ctx->state == TPU_RUNNING) return TPU_EBUSY;
  if (ctx->state != TPU_FAULT) return TPU_ESTATE;
  const tpu_platform *p = &ctx->config.port;
  if (!drained(ctx)) return TPU_EIO; /* leave engines untouched */
  /* Acknowledge any unexpected cause left pending across the fault. */
  if (read_reg(ctx, D_IRQ) & D_EFFECTIVE) write_reg(ctx, D_IRQ, D_ACK);
  if (!p->recover(p->user)) return TPU_EIO;
  return reclaim(ctx);
}

/* Inline (PIO) TDMA copy: write 16 descriptor words directly to D+0x010 (no
 * descriptor list, no TIU, command ID remains zero). */
static int inline_copy(tpu_context *ctx, size_t dst, size_t src,
                       tpui_endpoint *out, tpui_endpoint *in, uint64_t n_dst,
                       uint64_t n_src, bool linear, uint32_t timeout_ticks) {
  if (ctx->state == TPU_RUNNING) return TPU_EBUSY;
  if (ctx->state != TPU_IDLE) return TPU_ESTATE;
  if (!timeout_ticks || timeout_ticks > INT32_MAX) return TPU_EINVAL;
  int rc = tpui_check_global(ctx, dst, n_dst, 1, &out->addr);
  if (rc != TPU_OK) return rc;
  rc = tpui_check_global(ctx, src, n_src, 1, &in->addr);
  if (rc != TPU_OK) return rc;
  if (tpui_overlaps(out->addr, n_dst, in->addr, n_src)) return TPU_EINVAL;

  uint32_t *words = ctx->inline_words;
  tpui_dma_words(
      words,
      TDMA_VLD | TDMA_END | TDMA_DIR_MOVE | (linear ? TDMA_TRANS_FMT : 0u),
      TDMA_DST_FMT(TDMA_FMT_BYTE) | TDMA_SRC_FMT(TDMA_FMT_BYTE), out, in, 0);
  ctx->ngroups = 1;
  ctx->groups[0].nd = ctx->groups[0].nt = 0;
  ctx->groups[0].tdma_offset = ctx->groups[0].tiu_offset = 0;
  ctx->nd = ctx->nt = 0;
  ctx->reads[0].start = in->addr;
  ctx->reads[0].end = in->addr + n_src;
  ctx->writes[0].start = out->addr;
  ctx->writes[0].end = out->addr + n_dst;
  ctx->nreads = ctx->nwrites = 1;
  tpui_endpoint runs;
  ctx->gapped =
      tpui_dma_writes(words, ctx->config.cache_line, &runs) && runs.h > 1u;
  rc = launch(ctx, timeout_ticks, true);
  if (rc != TPU_OK) return rc;
  reset_ids(ctx);
  if (!armed(ctx)) return fault(ctx, TPU_EIO);
  if (ctx->config.port.arm) ctx->config.port.arm(ctx->config.port.user);
  for (unsigned i = 0; i < 16; ++i) write_reg(ctx, D_INLINE + 4u * i, words[i]);
  write_reg(ctx, D_DEBUG, 0);
  write_reg(ctx, D_DCM, 0);
  write_reg(ctx, D_IRQ, D_IGNORE_SHAPE);
  ctx->dma_pending = true;
  write_reg(ctx, D_CTRL, D_COUNT(1) | D_START);
  return TPU_OK;
}

int tpu_pio_copy(tpu_context *ctx, size_t dst, size_t src, uint32_t bytes,
                 uint32_t timeout_ticks) {
  if (!ctx || !bytes) return TPU_EINVAL;
  tpui_endpoint out = {0, 1, 1, 1, 1, 1, 1, 1};
  tpui_endpoint in = {0, 1, 1, 1, 1, bytes, 1, 1};
  return inline_copy(ctx, dst, src, &out, &in, bytes, bytes, true,
                     timeout_ticks);
}

int tpu_pio_copy_2d(tpu_context *ctx, size_t dst, uint32_t dst_pitch,
                    size_t src, uint32_t src_pitch, uint32_t width,
                    uint32_t rows, uint32_t timeout_ticks) {
  if (!ctx || !width || !rows || src_pitch < width || dst_pitch < width)
    return TPU_EINVAL;
  if (rows > UINT16_MAX || src_pitch > UINT16_MAX || dst_pitch > UINT16_MAX)
    return TPU_ERANGE;
  tpui_endpoint out = {0, 1, 1, rows, width, rows * dst_pitch, 1, dst_pitch};
  tpui_endpoint in = {0, 1, 1, rows, width, rows * src_pitch, 1, src_pitch};
  const uint64_t n_dst = (uint64_t)(rows - 1u) * dst_pitch + width;
  const uint64_t n_src = (uint64_t)(rows - 1u) * src_pitch + width;
  return inline_copy(ctx, dst, src, &out, &in, n_dst, n_src, false,
                     timeout_ticks);
}

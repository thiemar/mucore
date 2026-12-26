/* SG2002 big-C906 DDR job loop entry, cached park-job trampoline, and trap
 * handler (see sram.cpp).
 *
 * µBL parks the big core in an SRAM poll loop with D-cache disabled.
 *   - Before SRAM is vacated, mucore_sg2002_big_run_cached runs a single job
 *     submitted via µBL's park block with big-core D-cache and FPU enabled,
 *     then flushes and disables D-cache before returning to µBL.
 *   - To vacate SRAM for the TPU, µcore submits mucore_sg2002_big_enter as a
 *     µBL job with &mucore_sg2002_big_ctl as argument: it saves µBL's loop
 *     context (ra, sp, s0-s11, gp, tp, mtvec, mstatus, mhcr, mhint), switches
 *     to a 64-byte-aligned DDR stack and trap vector, enables big-core D-cache
 *     and FPU, and runs mucore_sg2002_big_loop until kCmdRejoin is set. On
 *     rejoin, it atomically flushes and disables D-cache, restores µBL's CSRs
 *     and registers, invalidates I-cache, and returns to µBL.
 *
 * Every trap is recorded in the control block and restarts the loop on a clean
 * stack, as µBL's own park loop does after a big-core trap. A job that was
 * running, or posted and not yet started, is reported as faulted, not rerun.
 *
 * Control-block field offsets must match the static_asserts in sram.cpp.
 */

#define CTL_RA 0
#define CTL_SP 8
#define CTL_S0 16                       /* s0..s11: 16 + 8 n */
#define CTL_GP 112
#define CTL_TP 120
#define CTL_MTVEC 128
#define CTL_MSTATUS 136
#define CTL_MHCR 144
#define CTL_MHINT 152
#define CTL_STACK 160

#define MXSTATUS 0x7c0
#define MHCR 0x7c1
#define MHINT 0x7c5
#define MXSTATUS_THEADISAEE (1 << 22)
#define MHCR_DCACHE_ON 0x7f
#define MHINT_DCACHE_ON 0x610c

/* Result left in µBL's park block by a clean return to its loop: "RJOIN". For debugging only. */
#define REJOINED 0x4E494F4A52

    .section .text.mucore_sg2002_big, "ax"
    .balign 4
    .global mucore_sg2002_big_run_cached
    .type mucore_sg2002_big_run_cached, @function
/* uint64_t mucore_sg2002_big_run_cached(uint64_t park_job_ptr): runs
 * park_job->entry(park_job->arg) on the big core with D-cache and FPU enabled,
 * then flushes and disables D-cache before returning to µBL's park loop. */
mucore_sg2002_big_run_cached:
    addi sp, sp, -48
    sd ra, 0(sp)
    sd s0, 8(sp)
    sd s1, 16(sp)
    sd s2, 24(sp)
    sd s3, 32(sp)
    csrr s1, mstatus
    csrr s2, MHCR
    csrr s3, MHINT
    ld s0, 0(a0)                        /* job function pointer */
    ld a0, 8(a0)                        /* job argument */
    li t0, MXSTATUS_THEADISAEE
    csrs MXSTATUS, t0
    li t0, 0x2000                       /* mstatus.FS = Initial */
    csrs mstatus, t0
    fscsr zero
    li t0, MHCR_DCACHE_ON
    li t1, MHINT_DCACHE_ON
    .4byte 0x0020000b                   /* th.dcache.iall */
    .4byte 0x0180000b                   /* th.sync */
    csrs MHCR, t0
    csrs MHINT, t1
    .4byte 0x01a0000b                   /* th.sync.i */
    fence iorw, iorw
    jalr s0
    /* Flush and restore µBL's cache/FPU CSRs with no memory ops in between. */
    .4byte 0x0030000b                   /* th.dcache.ciall */
    .4byte 0x0180000b                   /* th.sync */
    csrw MHCR, s2
    csrw MHINT, s3
    .4byte 0x0180000b                   /* th.sync */
    csrw mstatus, s1
    fence iorw, iorw
    ld ra, 0(sp)
    ld s0, 8(sp)
    ld s1, 16(sp)
    ld s2, 24(sp)
    ld s3, 32(sp)
    addi sp, sp, 48
    ret
    .size mucore_sg2002_big_run_cached, . - mucore_sg2002_big_run_cached

    .balign 4
    .global mucore_sg2002_big_enter
    .type mucore_sg2002_big_enter, @function
/* uint64_t mucore_sg2002_big_enter(uint64_t ctl): invoked on big core in
 * M-mode with interrupts and D-cache disabled on µBL's park-block stack. */
mucore_sg2002_big_enter:
    sd ra, CTL_RA(a0)
    sd sp, CTL_SP(a0)
    sd s0, CTL_S0 + 0(a0)
    sd s1, CTL_S0 + 8(a0)
    sd s2, CTL_S0 + 16(a0)
    sd s3, CTL_S0 + 24(a0)
    sd s4, CTL_S0 + 32(a0)
    sd s5, CTL_S0 + 40(a0)
    sd s6, CTL_S0 + 48(a0)
    sd s7, CTL_S0 + 56(a0)
    sd s8, CTL_S0 + 64(a0)
    sd s9, CTL_S0 + 72(a0)
    sd s10, CTL_S0 + 80(a0)
    sd s11, CTL_S0 + 88(a0)
    sd gp, CTL_GP(a0)
    sd tp, CTL_TP(a0)
    csrr t0, mtvec
    sd t0, CTL_MTVEC(a0)
    csrr t0, mstatus
    sd t0, CTL_MSTATUS(a0)
    csrr t0, MHCR
    sd t0, CTL_MHCR(a0)
    csrr t0, MHINT
    sd t0, CTL_MHINT(a0)
    fence iorw, iorw
    la t0, mucore_sg2002_big_trap
    csrw mtvec, t0
    mv s0, a0
1:
    li t0, MXSTATUS_THEADISAEE
    csrs MXSTATUS, t0
    li t0, 0x2000                       /* mstatus.FS = Initial */
    csrs mstatus, t0
    fscsr zero
    csrr t0, MHCR
    andi t0, t0, 2                      /* mhcr.DE already set? */
    bnez t0, 2f
    li t0, MHCR_DCACHE_ON
    li t1, MHINT_DCACHE_ON
    .4byte 0x0020000b                   /* th.dcache.iall */
    .4byte 0x0180000b                   /* th.sync */
    csrs MHCR, t0
    csrs MHINT, t1
    .4byte 0x01a0000b                   /* th.sync.i */
    fence iorw, iorw
2:
    ld sp, CTL_STACK(s0)
    mv a0, s0
    call mucore_sg2002_big_loop         /* returns on kCmdRejoin */

    /* Load saved CSRs into registers before flushing and disabling D-cache so
     * no memory accesses occur between th.dcache.ciall and restoring mhcr. */
    ld t1, CTL_MHCR(s0)
    ld t2, CTL_MHINT(s0)
    ld t3, CTL_MSTATUS(s0)
    ld t4, CTL_MTVEC(s0)
    .4byte 0x0030000b                   /* th.dcache.ciall */
    .4byte 0x0180000b                   /* th.sync */
    csrw MHCR, t1
    csrw MHINT, t2
    .4byte 0x0180000b                   /* th.sync */
    csrw mstatus, t3
    csrw mtvec, t4
    /* Invalidate I-cache because SRAM was overwritten by the TPU and restored
     * from DDR. */
    fence.i
    .4byte 0x0100000b                   /* th.icache.iall */
    .4byte 0x01a0000b                   /* th.sync.i */
    fence iorw, iorw
    mv a0, s0
    ld ra, CTL_RA(a0)
    ld sp, CTL_SP(a0)
    ld gp, CTL_GP(a0)
    ld tp, CTL_TP(a0)
    ld s1, CTL_S0 + 8(a0)
    ld s2, CTL_S0 + 16(a0)
    ld s3, CTL_S0 + 24(a0)
    ld s4, CTL_S0 + 32(a0)
    ld s5, CTL_S0 + 40(a0)
    ld s6, CTL_S0 + 48(a0)
    ld s7, CTL_S0 + 56(a0)
    ld s8, CTL_S0 + 64(a0)
    ld s9, CTL_S0 + 72(a0)
    ld s10, CTL_S0 + 80(a0)
    ld s11, CTL_S0 + 88(a0)
    ld s0, CTL_S0 + 0(a0)
    li a0, REJOINED
    ret
    .size mucore_sg2002_big_enter, . - mucore_sg2002_big_enter

    /* Direct-mode mtvec handler (interrupts disabled): record trap metadata in
     * mucore_sg2002_big_ctl and restart the loop on a clean stack, whether a
     * job or the loop itself trapped (s0, callee-saved, still holds the
     * control block at 1:). */
    .balign 64
    .type mucore_sg2002_big_trap, @function
mucore_sg2002_big_trap:
    csrw mie, zero
    csrci mstatus, 8
    li t0, MXSTATUS_THEADISAEE
    csrs MXSTATUS, t0
    la s0, mucore_sg2002_big_ctl
    ld sp, CTL_STACK(s0)
    mv a0, s0
    csrr a1, mcause
    csrr a2, mepc
    csrr a3, mtval
    call mucore_sg2002_big_trapped
    j 1b
    .size mucore_sg2002_big_trap, . - mucore_sg2002_big_trap

/* SG2002: the big C906's loop in the DDR (sram.cpp), entered as a job of µBL's.
 *
 * µBL keeps the big core in a loop of its own code in the SRAM, polling its park block there for
 * jobs.  To hand the SRAM to the TPU, µcore posts mucore_sg2002_big_enter as a job, with the
 * address of mucore_sg2002_big_ctl as its argument: it saves the loop's context (its return
 * address, stack pointer, the registers a callee keeps, and mtvec), moves to a stack and a trap
 * vector in the DDR and serves µcore's own job queue (mucore_sg2002_big_loop) until told to
 * rejoin.  It then puts the context back and returns to µBL's loop, which sees its job done.
 *
 * A trap on the big core while it is here (a job's fault) is noted in the control block and the
 * loop starts again on a fresh stack: the job is abandoned, as µBL's own loop does.
 *
 * Offsets into the control block: keep them in step with sram.cpp (static_asserts there).
 */

#define CTL_RA 0
#define CTL_SP 8
#define CTL_S0 16                       /* s0..s11: 16 + 8 n */
#define CTL_GP 112
#define CTL_TP 120
#define CTL_MTVEC 128
#define CTL_STACK 136

/* What this job returns to µBL when it rejoins its loop: "RJOIN" (sram.cpp kRejoined). */
#define REJOINED 0x4E494F4A52

    .section .text.mucore_sg2002_big, "ax"
    .balign 4
    .global mucore_sg2002_big_enter
    .type mucore_sg2002_big_enter, @function
/* uint64_t mucore_sg2002_big_enter(uint64_t ctl), on the big core: machine mode, interrupts off,
 * on µBL's stack in the park block. */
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
    la t0, mucore_sg2002_big_trap
    csrw mtvec, t0
    mv s0, a0
1:
    ld sp, CTL_STACK(s0)
    mv a0, s0
    call mucore_sg2002_big_loop         /* returns when told to rejoin */

    /* Back to µBL's loop.  Its code in the SRAM was put back while the TPU may have written
     * there: forget any instruction-cache line of it. */
    ld t0, CTL_MTVEC(s0)
    csrw mtvec, t0
    fence.i
    .4byte 0x0100000b                   /* th.icache.iall */
    .4byte 0x01a0000b                   /* th.sync.i */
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

    /* mtvec in direct mode: any trap lands here, interrupts already off.  The job is abandoned:
     * note why (mucore_sg2002_big_trapped) and wait for the next on a fresh stack. */
    .balign 64
    .type mucore_sg2002_big_trap, @function
mucore_sg2002_big_trap:
    la s0, mucore_sg2002_big_ctl
    ld sp, CTL_STACK(s0)
    mv a0, s0
    csrr a1, mcause
    csrr a2, mepc
    csrr a3, mtval
    call mucore_sg2002_big_trapped
    j 1b
    .size mucore_sg2002_big_trap, . - mucore_sg2002_big_trap

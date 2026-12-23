/* C906 (RV64) startup: µBL two-word image header, Reset_Handler, and vectored
 * machine-mode trap table.
 *
 * µBL enters Reset_Handler on the small C906 with interrupts disabled, I-cache
 * enabled, and D-cache disabled; mucore_riscv64_init enables D-cache. Nested
 * interrupts use PLIC priority thresholds (irq.cpp). Because rate groups
 * execute single-precision floating-point code, irq_entry saves caller-saved
 * FP registers plus fcsr whenever mstatus.FS is Clean or Dirty (bit 14 set)
 * and resets FS to Initial before dispatching so integer-only nested ISRs skip
 * FP save/restore (fsw/flw suffices because double-precision arithmetic is
 * prohibited).
 */

    /* Two-word µBL image header (initial SP and entry address, 32 bits each). */
    .section .image_header, "a"
    .word _estack
    .word Reset_Handler

    .section .text.Reset_Handler, "ax"
    .balign 4
    .global Reset_Handler
    .type Reset_Handler, @function
Reset_Handler:
    csrci mstatus, 8
    la sp, _estack
    li t0, 0x2000                   /* mstatus.FS = Initial (enable FPU) */
    csrs mstatus, t0
    fscsr zero
    li t0, 0x4000                   /* reset mstatus.FS back to Initial */
    csrc mstatus, t0
    call mucore_riscv64_init
    call main
    tail mucore_riscv64_main_returned
    .size Reset_Handler, . - Reset_Handler

    .section .text.vectors, "ax"
    .balign 256
    .global _vector_table
    .type _vector_table, @function
    .option push
    .option norvc
    .option norelax    /* mtvec needs 4 bytes per entry */
_vector_table:
    j exception_entry
    .rept 31
    j irq_entry
    .endr
    .size _vector_table, . - _vector_table
    .option pop

    /* Synchronous exceptions (mtvec index 0, interrupts masked): record fault and
     * reset. Always switch sp to _estack so fault recording has a clean stack.
     * mucore_riscv64_fault_record(sp, ra, mepc, mcause, mtval, mstatus). */
    .balign 4
    .global exception_entry
    .type exception_entry, @function
exception_entry:
    mv a0, sp
    mv a1, ra
    csrr a2, mepc
    csrr a3, mcause
    csrr a4, mtval
    csrr a5, mstatus
    la sp, _estack
    andi sp, sp, -16
    tail mucore_riscv64_fault_record
    .size exception_entry, . - exception_entry

    /* Interrupts (mtvec indices 1..31). Frame layout (240 bytes, 16-byte aligned):
     * ra, t0-t2, a0-a7, t3-t6 (0..127), mepc (128), mstatus (136),
     * ft0-ft7, fa0-fa7, ft8-ft11 (144..223), fcsr (224).
     * FP registers are saved/restored only when interrupted mstatus.FS is
     * Clean or Dirty (bit 14 set). */
    .balign 4
    .global irq_entry
    .type irq_entry, @function
irq_entry:
    addi sp, sp, -240
    sd ra, 0(sp)
    sd t0, 8(sp)
    sd t1, 16(sp)
    sd t2, 24(sp)
    sd a0, 32(sp)
    sd a1, 40(sp)
    sd a2, 48(sp)
    sd a3, 56(sp)
    sd a4, 64(sp)
    sd a5, 72(sp)
    sd a6, 80(sp)
    sd a7, 88(sp)
    sd t3, 96(sp)
    sd t4, 104(sp)
    sd t5, 112(sp)
    sd t6, 120(sp)
    csrr t0, mepc
    sd t0, 128(sp)
    csrr t0, mstatus
    sd t0, 136(sp)
    srli t1, t0, 14
    andi t1, t1, 1
    beqz t1, 1f
    fsw ft0, 144(sp)
    fsw ft1, 148(sp)
    fsw ft2, 152(sp)
    fsw ft3, 156(sp)
    fsw ft4, 160(sp)
    fsw ft5, 164(sp)
    fsw ft6, 168(sp)
    fsw ft7, 172(sp)
    fsw fa0, 176(sp)
    fsw fa1, 180(sp)
    fsw fa2, 184(sp)
    fsw fa3, 188(sp)
    fsw fa4, 192(sp)
    fsw fa5, 196(sp)
    fsw fa6, 200(sp)
    fsw fa7, 204(sp)
    fsw ft8, 208(sp)
    fsw ft9, 212(sp)
    fsw ft10, 216(sp)
    fsw ft11, 220(sp)
    frcsr t1
    sw t1, 224(sp)
    li t1, 0x4000                   /* mstatus.FS = Initial for ISR body */
    csrc mstatus, t1
1:
    csrr a0, mcause
    call mucore_riscv64_irq_dispatch

    /* Dispatcher returns with interrupts masked. */
    ld t0, 136(sp)
    srli t1, t0, 14
    andi t1, t1, 1
    beqz t1, 2f
    lw t1, 224(sp)
    fscsr t1
    flw ft0, 144(sp)
    flw ft1, 148(sp)
    flw ft2, 152(sp)
    flw ft3, 156(sp)
    flw ft4, 160(sp)
    flw ft5, 164(sp)
    flw ft6, 168(sp)
    flw ft7, 172(sp)
    flw fa0, 176(sp)
    flw fa1, 180(sp)
    flw fa2, 184(sp)
    flw fa3, 188(sp)
    flw fa4, 192(sp)
    flw fa5, 196(sp)
    flw fa6, 200(sp)
    flw fa7, 204(sp)
    flw ft8, 208(sp)
    flw ft9, 212(sp)
    flw ft10, 216(sp)
    flw ft11, 220(sp)
2:
    csrw mstatus, t0
    ld t0, 128(sp)
    csrw mepc, t0
    ld ra, 0(sp)
    ld t0, 8(sp)
    ld t1, 16(sp)
    ld t2, 24(sp)
    ld a0, 32(sp)
    ld a1, 40(sp)
    ld a2, 48(sp)
    ld a3, 56(sp)
    ld a4, 64(sp)
    ld a5, 72(sp)
    ld a6, 80(sp)
    ld a7, 88(sp)
    ld t3, 96(sp)
    ld t4, 104(sp)
    ld t5, 112(sp)
    ld t6, 120(sp)
    addi sp, sp, 240
    mret
    .size irq_entry, . - irq_entry

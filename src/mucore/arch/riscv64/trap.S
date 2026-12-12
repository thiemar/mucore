/* C906 (RV64): the image header µBL starts the application from, Reset_Handler, and the vectored
 * machine trap table.
 *
 * µBL jumps to the header's entry with the header's stack pointer, on the small core, interrupts
 * off, instruction cache on and data cache off.  Interrupts are nested by PLIC priority (irq.cpp),
 * and rate groups use single-precision floats, so the trampoline also saves the caller-saved FP
 * registers and fcsr.  Only single precision is ever used (check_float_only.py), so fsw/flw keep
 * the whole value.
 */

    /* The header µBL checks (image.c) and starts (hal_start_app): initial stack pointer and entry
     * address, 32 bits each. */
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
    li t0, 0x2000                   /* mstatus.FS = Initial: the FPU on */
    csrs mstatus, t0
    fscsr zero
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
_vector_table:
    j exception_entry
    .rept 31
    j irq_entry
    .endr
    .size _vector_table, . - _vector_table
    .option pop

    /* Exceptions (mtvec entry 0), interrupts already off: record the fault and reset.  A stack
     * pointer outside the stack (an overflow) is replaced, so the record cannot fault again. */
    .balign 4
    .global exception_entry
    .type exception_entry, @function
exception_entry:
    mv a0, sp
    mv a1, ra
    la t0, _stack_limit
    addi t0, t0, 64
    bltu sp, t0, 1f
    la t0, _estack
    bgtu sp, t0, 1f
    j 2f
1:
    la sp, _estack
2:
    andi sp, sp, -16
    tail mucore_riscv64_fault_record
    .size exception_entry, . - exception_entry

    /* Interrupts (mtvec entries 1..31).  Frame: ra, t0-t2, a0-a7, t3-t6 (0..127), mepc (128),
     * mstatus (136), ft0-ft7, fa0-fa7, ft8-ft11 (144..223), fcsr (224); 240 bytes. */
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
    frcsr t0
    sw t0, 224(sp)

    csrr a0, mcause
    call mucore_riscv64_irq_dispatch

    /* The dispatcher returns with interrupts off. */
    lw t0, 224(sp)
    fscsr t0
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
    ld t0, 136(sp)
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

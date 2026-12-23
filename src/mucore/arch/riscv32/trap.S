/* ESP32-C3 Direct Boot header, Reset_Handler entry, and vectored mtvec
 * trap/preemptive-IRQ trampoline (RISC-V RV32IMC).
 */

    .section .direct_boot_header, "ax"
    .option push
    .option norvc
    .word 0xaedb041d
    .word 0xaedb041d
    .global Reset_Handler
    .type Reset_Handler, @function
Reset_Handler:
    csrci mstatus, 8
    la sp, _estack
    call mucore_riscv_init
    call main
    tail mucore_riscv_main_returned
    .size Reset_Handler, . - Reset_Handler
    .option pop

    .section .iram.text, "ax"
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

    /* Synchronous exception / fault entry (mtvec index 0).
     * Interrupts are masked on entry. Validates sp before calling C++ fault
     * capture so stack overflow never double-faults.
     */
    .balign 4
    .global exception_entry
    .type exception_entry, @function
exception_entry:
    csrci mstatus, 8
    mv a0, sp
    mv a1, ra
    la t0, _ebss
    addi t0, t0, 64
    bltu sp, t0, 1f
    la t0, _estack
    bgtu sp, t0, 1f
    j 2f
1:
    la sp, _estack
2:
    tail mucore_riscv_fault_record
    .size exception_entry, . - exception_entry

    /* Preemptive nested IRQ trampoline (mtvec indices 1..31).
     * Saves caller-saved registers, mepc, mstatus, and CPU_INT_THRESH on an
     * 80-byte (16-byte-aligned) frame, raises CPU_INT_THRESH to hw_prio + 1,
     * re-enables mstatus.MIE so strictly higher-priority IRQs preempt cleanly,
     * dispatches the C++ handler, and restores state before mret.
     */
    .balign 4
    .global irq_entry
    .type irq_entry, @function
irq_entry:
    addi sp, sp, -80
    sw ra,   0(sp)
    sw t0,   4(sp)
    sw t1,   8(sp)
    sw t2,  12(sp)
    sw a0,  16(sp)
    sw a1,  20(sp)
    sw a2,  24(sp)
    sw a3,  28(sp)
    sw a4,  32(sp)
    sw a5,  36(sp)
    sw a6,  40(sp)
    sw a7,  44(sp)
    sw t3,  48(sp)
    sw t4,  52(sp)
    sw t5,  56(sp)
    sw t6,  60(sp)

    csrr t0, mepc
    sw t0,  64(sp)
    csrr t0, mstatus
    sw t0,  68(sp)

    /* Read active CPU interrupt line (1..31) from mcause. */
    csrr a0, mcause
    andi a0, a0, 0x1f

    /* Read current line's hardware priority from INTERRUPT_CORE0_CPU_INT_PRI_0_REG + 4*line. */
    li t0, 0x600C2114
    slli t1, a0, 2
    add t0, t0, t1
    lw t1, 0(t0)
    andi t1, t1, 0x0f

    /* Save old CPU_INT_THRESH (0x600C2194) and raise to min(hw_prio + 1, 15). */
    li t0, 0x600C2194
    lw t2, 0(t0)
    sw t2,  72(sp)
    addi t1, t1, 1
    li t3, 15
    ble t1, t3, 1f
    mv t1, t3
1:
    sw t1, 0(t0)
    fence rw, rw

    /* Re-enable global interrupts for higher-priority preemption. */
    csrsi mstatus, 8
    call mucore_riscv_irq_dispatch
    csrci mstatus, 8

    /* Restore previous interrupt priority threshold. */
    li t0, 0x600C2194
    lw t2,  72(sp)
    sw t2, 0(t0)
    fence rw, rw

    /* Restore trap CSRs and caller-saved registers. */
    lw t0,  64(sp)
    csrw mepc, t0
    lw t0,  68(sp)
    csrw mstatus, t0

    lw ra,   0(sp)
    lw t0,   4(sp)
    lw t1,   8(sp)
    lw t2,  12(sp)
    lw a0,  16(sp)
    lw a1,  20(sp)
    lw a2,  24(sp)
    lw a3,  28(sp)
    lw a4,  32(sp)
    lw a5,  36(sp)
    lw a6,  40(sp)
    lw a7,  44(sp)
    lw t3,  48(sp)
    lw t4,  52(sp)
    lw t5,  56(sp)
    lw t6,  60(sp)
    addi sp, sp, 80
    mret
    .size irq_entry, . - irq_entry

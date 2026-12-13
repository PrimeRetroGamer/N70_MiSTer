@ SPDX-License-Identifier: GPL-3.0-or-later
@ Exception vectors and trap entry. The guest's DACR is g_hdacr (guest.c).
.syntax unified
.arm
.section .text.vectors,"ax"

.balign 32
.globl vectors
vectors:
    b       .
    b       und_stub
    ldr     pc, svc_vec
    b       pabt_stub
    b       dabt_stub
    b       .
    b       irq_stub
    b       fiq_stub

.globl fwd_und, fwd_svc, fwd_pabt_t, fwd_dabt, fwd_irq
fwd_und:    .word 0x04
fwd_svc:    .word 0x08
fwd_pabt_t: .word 0x0C
fwd_dabt:   .word 0x10
fwd_irq:    .word 0x18
@ SVC goes straight to the guest (fwd_svc) unless the executive-call log is on (svc_stub; guest.c svc_log)
.globl svc_vec
svc_vec:    .word 0x08

@ The monitor window is domain 15 (MON_DOMAIN) with no-access pages: the guest runs with g_hdacr (its own
@ domains, 15 forced Client), so a wild guest pointer into it faults instead of overwriting the monitor; the
@ monitor runs with DACR_MON (15 Manager, 0 Client).
@ The monitor's code pages stay PL1 read-only for the guest (main.c map_window), so the stubs run before the switch.
#define DACR_MON    0xC0000001

@ guest SP_mode parks in a TPIDR register; the frame is {spsr, pad, r0-r12, lr}
.macro STUB name, scr, top, fn, fwd, keep_a
\name:
    mcr     p15, 0, sp, c13, c0, \scr
    mov     sp, #DACR_MON
    mcr     p15, 0, sp, c3, c0, 0
    isb
    ldr     sp, =\top
    cpsid   a
    push    {r0-r12, lr}
    mrs     r0, spsr
    push    {r0, r1}
    mov     r0, sp
    bl      \fn
    pop     {r1, r2}
    msr     spsr_cxsf, r1
    cmp     r0, #0
    bne     1f
    pop     {r0-r12, lr}
    @ back to the monitor itself (a monitor bug) keeps its DACR; flags are free, movs restores them
    sub     sp, lr, #0xB0000000
    cmp     sp, #0x10000000
    movlo   sp, #DACR_MON
    ldrhs   sp, =g_hdacr
    ldrhs   sp, [sp]
    mcr     p15, 0, sp, c3, c0, 0
    isb
    mrc     p15, 0, sp, c13, c0, \scr
    movs    pc, lr
1:  msr     APSR_nzcvq, r1
.if \keep_a
    msr     cpsr_x, r1
.endif
    pop     {r0-r12, lr}
    ldr     sp, =g_hdacr
    ldr     sp, [sp]
    mcr     p15, 0, sp, c3, c0, 0
    isb
    mrc     p15, 0, sp, c13, c0, \scr
    ldr     pc, \fwd
.ltorg
.endm

@ an Undefined entry leaves A as the guest had it, so a forward hands that A back
STUB und_stub, 4, __und_top, trap_und_c, fwd_und, 1
@ only while the executive-call log is on; shares the Undefined stack and scratch (neither can nest in it)
.globl svc_stub
STUB svc_stub, 4, __und_top, trap_svc_c, fwd_svc, 1
STUB pabt_stub, 3, __abt_top, trap_pabt_c, fwd_pabt_t, 0
STUB dabt_stub, 3, __abt_top, trap_dabt_c, fwd_dabt, 0
@ trap_irq_c steps lr back by 4 when it resumes the guest itself
STUB irq_stub, 2, __irq_top, trap_irq_c, fwd_irq, 0

@ Monitor-mode vectors (MVBAR): SMC is the trap for the I/O instructions guest.c smc_patch rewrote. The A9 is in the
@ Secure state, and the guest never uses Monitor mode, so lr_mon, spsr_mon and sp_mon are the monitor's own: the
@ guest's banked registers of every mode stay as they were (an abort trap overwrites lr_abt and spsr_abt).
.balign 32
.globl mon_vectors
mon_vectors:
    b       .
    b       .
    b       smc_stub
    b       .
    b       .
    b       .
    b       .
    b       .

smc_stub:
    mov     sp, #DACR_MON
    mcr     p15, 0, sp, c3, c0, 0
    isb
    ldr     sp, =__abt_top
    push    {r0-r12, lr}
    mrs     r0, spsr
    push    {r0, r1}
    mov     r0, sp
    bl      trap_smc_c
    pop     {r1, r2}
    msr     spsr_cxsf, r1
    pop     {r0-r12, lr}
    ldr     sp, =g_hdacr
    ldr     sp, [sp]
    mcr     p15, 0, sp, c3, c0, 0
    isb
    movs    pc, lr
.ltorg

@ FIQ is fatal: the DACR switch borrows sp, so the guest sp_fiq is lost here, which does not matter
fiq_stub:
    mov     sp, #DACR_MON
    mcr     p15, 0, sp, c3, c0, 0
    isb
    ldr     sp, =__fiq_top
    mov     r0, lr
    mrs     r1, spsr
    bl      trap_fiq_c
.ltorg

.text

.globl bank_get
bank_get:
    mrs     r2, cpsr
    bic     r3, r2, #0x1F
    orr     r3, r3, r0
    msr     cpsr_c, r3
    stm     r1, {r8-r12}
    str     sp, [r1, #20]
    str     lr, [r1, #24]
    msr     cpsr_c, r2
    bx      lr

@ r8-r12 are written only for FIQ, whose bank is not the caller's
.globl bank_put
bank_put:
    mrs     r2, cpsr
    bic     r3, r2, #0x1F
    orr     r3, r3, r0
    msr     cpsr_c, r3
    cmp     r0, #0x11
    ldmeq   r1, {r8-r12}
    ldr     sp, [r1, #20]
    ldr     lr, [r1, #24]
    msr     cpsr_c, r2
    bx      lr

.globl bank_spsr
bank_spsr:
    mrs     r2, cpsr
    bic     r3, r2, #0x1F
    orr     r3, r3, r0
    msr     cpsr_c, r3
    mrs     r0, spsr
    msr     cpsr_c, r2
    bx      lr

.globl bank_spsr_put
bank_spsr_put:
    mrs     r2, cpsr
    bic     r3, r2, #0x1F
    orr     r3, r3, r0
    msr     cpsr_c, r3
    msr     spsr_cxsf, r1
    msr     cpsr_c, r2
    bx      lr

@ in the guest-readable page: it ends under the guest's DACR
.section .text.vectors,"ax"

@ banked SPSRs too: the ARMv5 boot code leaves FIQ with movs after writing only SPSR_fc, so no power-on E bit
@ may be left there
.globl guest_enter
guest_enter:
    mov     r2, #0
    cps     #0x1B
    msr     spsr_cxsf, r1
    mov     sp, r2
    mov     lr, r2
    cps     #0x17
    msr     spsr_cxsf, r1
    mov     sp, r2
    mov     lr, r2
    cps     #0x12
    msr     spsr_cxsf, r1
    mov     sp, r2
    mov     lr, r2
    cps     #0x11
    msr     spsr_cxsf, r1
    mov     r8, r2
    mov     r9, r2
    mov     r10, r2
    mov     r11, r2
    mov     r12, r2
    mov     sp, r2
    mov     lr, r2
    cps     #0x1F
    mov     sp, r2
    mov     lr, r2
    cps     #0x13
    msr     spsr_cxsf, r1
    mov     lr, r0
    ldr     r3, =g_hdacr
    ldr     r3, [r3]
    mcr     p15, 0, r3, c3, c0, 0
    isb
    mov     r0, r2
    mov     r1, r2
    mov     r3, r2
    mov     r4, r2
    mov     r5, r2
    mov     r6, r2
    mov     r7, r2
    mov     r8, r2
    mov     r9, r2
    mov     r10, r2
    mov     r11, r2
    mov     r12, r2
    mov     sp, r2
    movs    pc, lr
.ltorg

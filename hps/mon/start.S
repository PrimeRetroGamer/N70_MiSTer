@ SPDX-License-Identifier: GPL-3.0-or-later
@ Monitor entry and the low-level core 1 routines.
.syntax unified
.arm
#include "../common/n70_platform.h"

@ first-level section entries for the boot table: domain 0, PL1 access only
@ SECT_WB_OWB: normal memory, inner and outer write-back (a comment on its line would end up in the macro)
#define SECT_WB_OWB     0x5406
#define SECT_XN         0x10

.section .text.start,"ax"

@ Core 1 comes out of reset here, at PL_MON_BASE, with the MMU off; the image is linked at MON_VA. Only PC-relative
@ code until the jump to va_entry.
.globl _start
_start:
    cpsid   aif, #0x13
    @ SCTLR: MMU, alignment checks, D-cache, SWP, branch prediction, I-cache, high vectors, big endian, TEX remap,
    @ access flag and Thumb exceptions off, whatever Linux left
    mrc     p15, 0, r0, c1, c0, 0
    ldr     r1, =0x72003C07
    bic     r0, r0, r1
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0       @ I-cache, branch predictor, TLB
    mcr     p15, 0, r0, c7, c5, 6
    mcr     p15, 0, r0, c8, c7, 0
    dsb
    isb
    bl      dcache_inval_all
    @ ACTLR: out of SMP (no cache or TLB maintenance broadcast to and from Linux's core), prefetch hints off
    mrc     p15, 0, r0, c1, c0, 1
    bic     r0, r0, #0x47
    mcr     p15, 0, r0, c1, c0, 1
    mov     r0, #0
    mcr     p15, 0, r0, c1, c0, 2       @ CPACR: VFP off
    isb

    @ The L2's lines of the image and the tables are an earlier run's: dropped before the MMU is on. From then on both
    @ have one cache setting for good. If it changed later, a line could be read back older than it was written.
    ldr     r0, =PL_L2C_PA
    ldr     r1, =PL_MON_BASE
    ldr     r2, =PL_OWB4_HI
1:  str     r1, [r0, #0x770]            @ invalidate by address
    add     r1, r1, #32
    cmp     r1, r2
    blo     1b
    mov     r1, #0
    str     r1, [r0, #0x730]            @ sync
    dsb

    @ the boot table at PL_TT_BASE: the image's megabyte at its load address and at its linked address, and the
    @ table's own megabyte after it (main.c map_window then maps everything)
    ldr     r4, =PL_TT_BASE
    add     r1, r4, #0x4000
    mov     r0, r4
    mov     r2, #0
1:  str     r2, [r0], #4
    cmp     r0, r1
    blo     1b
    ldr     r2, =PL_MON_BASE + SECT_WB_OWB
    str     r2, [r4, #((PL_MON_BASE >> 20) * 4)]
    ldr     r3, =_start
    lsr     r3, r3, #20
    str     r2, [r4, r3, lsl #2]
    ldr     r2, =PL_MON_BASE + 0x100000 + SECT_WB_OWB + SECT_XN
    add     r3, r3, #1
    str     r2, [r4, r3, lsl #2]
    dsb

    mov     r0, #1
    mcr     p15, 0, r0, c3, c0, 0       @ DACR: domain 0 Client
    mov     r0, #0
    mcr     p15, 0, r0, c2, c0, 2       @ TTBCR: TTBR0 translates everything
    mcr     p15, 0, r0, c13, c0, 1      @ CONTEXTIDR
    orr     r0, r4, #0x48               @ TTBR0: the walk reads inner and outer write-back: an L1 clean is enough
    mcr     p15, 0, r0, c2, c0, 0
    isb
    mrc     p15, 0, r0, c1, c0, 0
    ldr     r1, =0x1C07                 @ MMU, alignment checks, D-cache, SWP, branch prediction, I-cache
    orr     r0, r0, r1
    dsb
    mcr     p15, 0, r0, c1, c0, 0
    isb
    ldr     pc, =va_entry
.ltorg

va_entry:
    ldr     r0, =vectors
    mcr     p15, 0, r0, c12, c0, 0      @ VBAR
    isb
    cps     #0x1B
    ldr     sp, =__und_top
    cps     #0x17
    ldr     sp, =__abt_top
    cps     #0x12
    ldr     sp, =__irq_top
    cps     #0x11
    ldr     sp, =__fiq_top
    @ Monitor mode (vectors.S smc_stub): the guest never runs in it; it shares the Abort stack (neither nests in
    @ the other: both are entered from the guest only)
    ldr     r0, =mon_vectors
    mcr     p15, 0, r0, c12, c0, 1      @ MVBAR
    cps     #0x16
    ldr     sp, =__abt_top
    cps     #0x13
    ldr     sp, =__svc_top
    ldr     r0, =__bss_start
    ldr     r1, =__bss_end
    mov     r2, #0
2:  cmp     r0, r1
    strlo   r2, [r0], #4
    blo     2b
    bl      mon_main
3:  wfe
    b       3b
.ltorg

.macro DCSW name, insn
.globl \name
\name:
    mov     r1, #0
1:  mov     r2, #0
2:  mov     r3, r1, lsl #30
    orr     r3, r3, r2, lsl #5
    \insn
    add     r2, r2, #1
    cmp     r2, #256
    blt     2b
    add     r1, r1, #1
    cmp     r1, #4
    blt     1b
    dsb
    bx      lr
.endm

DCSW dcache_inval_all, "mcr p15, 0, r3, c7, c6, 2"
@ Clean every L1 line in the same way and set order as DCSW. This is the hot
@ maintenance path for guest CP15 operations and new shadow page tables.
.globl dcache_clean_all
dcache_clean_all:
    mov     r3, #0
1:  mov     r2, #32
2:
    .rept 8
    mcr     p15, 0, r3, c7, c10, 2
    add     r3, r3, #32
    .endr
    subs    r2, r2, #1
    bne     2b
    @ Undo the set overflow and advance the two-bit way. Carry marks wrap.
    sub     r3, r3, #0x2000
    adds    r3, r3, #0x40000000
    bcc     1b
    dsb
    bx      lr
DCSW dcache_clean_inv_all, "mcr p15, 0, r3, c7, c14, 2"

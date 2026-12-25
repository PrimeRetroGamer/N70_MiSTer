// SPDX-License-Identifier: GPL-3.0-or-later
// Patching the ROM and starting the phone.
#include "guest.h"
#include "dev.h"

#define PATCH_MOVPC 0x80000000u                 // entry kind bit in off (tools/mkpatch.py)

uint32_t g_npatch;
const struct patch_entry *g_patch;

// what is searched for the places to change: core.rom, 16 MB at most
#define ROM_SPACE   (PL_SDRAM_SIZE - (PL_ROM_GPA - PL_SDRAM_GPA))
#define ROM_BYTES   (ROM_SPACE < 0x01000000u ? ROM_SPACE : 0x01000000u)

uint32_t guest_patch_count(void)
{
    return *(volatile uint32_t *)MON_VA_OF(PL_PATCH_BASE);
}

// 'mov<c> pc, lr' needs the mov-pc rewrite only where lr can be odd. An ARMv5 function called with BL returns
// with an even lr (a Thumb caller would have crashed the ARM926), so the rewrite matters only where the code
// itself changes lr: EUSER's floating-point helpers set bit 0 as a flag ('orrne lr, lr, #1'). 'bic pc, lr, #3'
// is a data-processing write of pc, which the A9 does not predict as a return: every one costs a pipeline
// refill. Kept: 'mov pc, Rm' with Rm not lr, and lr returns with a data-processing write of lr in the 256
// words before.
static int movpc_needed(const volatile uint32_t *w, uint32_t off)
{
    uint32_t x = *w, j, y;

    if ((x & 0xFu) != 14u)
        return 1;
    for (j = 1; j <= 256u && j <= off / 4u; j++) {
        y = w[-(int32_t)j];
        if (y >> 28 == 0xFu || (y & 0x0C000000u) || (y >> 12 & 0xFu) != 14u)
            continue;
        if ((y >> 21 & 0xCu) == 0x8u && (y & 0x00100000u))
            continue;                               // tst teq cmp cmn
        if ((y & 0x0E000090u) == 0x00000090u)
            continue;                               // multiplies, extra loads and stores
        if ((y & 0x0FFFFFFFu) == 0x01A0E00Fu)
            continue;                               // mov lr, pc
        return 1;
    }
    return 0;
}

void __attribute__((noreturn)) guest_boot(void)
{
    uint8_t *rom = (uint8_t *)MON_VA_OF(PL_SDRAM_BASE + (PL_ROM_GPA - PL_SDRAM_GPA));
    volatile uint32_t *w;
    uint32_t i, n = guest_patch_count(), bad = 0, ncp15 = 0, off, orig, ndrain = 0, nnative = 0;

    wp_set(0);          // a watchpoint armed by an earlier monitor stays in core 1's debug registers
    g_patch = (const struct patch_entry *)MON_VA_OF(PL_PATCH_BASE + 4u);
    if (!n || n > (PL_PATCH_SIZE - 4u) / 8u)
        gfatal(N70_FK_PATCH, n, 0);
    for (i = 0; i < n; i++) {
        off = g_patch[i].off & ~PATCH_MOVPC;
        orig = g_patch[i].orig;
        w = (volatile uint32_t *)(rom + off);
        if (*w != orig) {
            if (!bad)
                mlog("patch %u at rom+%x: %08x, list says %08x", i, off, *w, orig);
            bad++;
            continue;
        }
        if (g_patch[i].off & PATCH_MOVPC) {
            // mov<c> pc, Rm -> bic<c> pc, Rm, #3: ARMv5's 'no interworking' on the A9 too (tools/mkpatch.py)
            if (!movpc_needed(w, off)) {
                nnative++;
                continue;
            }
            *w = (orig & 0xF0000000u) | 0x03C0F003u | (orig & 0xFu) << 16;
            continue;
        }
        if (ncp15 != i)
            gfatal(N70_FK_PATCH, i, ncp15);     // CP15 entries come first: their index is the BKPT's
        ncp15++;
        // 'mcr p15, 0, Rd, c7, c10, 4' (drain write buffer) is CP15DSB on the A9 at PL1: it runs natively
        if ((orig & 0x0FFF0FFFu) == 0x0E070F9Au) {
            ndrain++;
            continue;
        }
        *w = BKPT(i);
    }
    if (bad)
        gfatal(N70_FK_PATCH, bad, n);
    nand_fast_install(rom, ROM_BYTES);
    loader_prio_install(rom, ROM_BYTES);
    sysap_light_install(rom, ROM_BYTES);
    keyboard_install(rom);
    g_npatch = ncp15;
    ST->patches = ncp15;
    mlog("patched %u CP15 sites (%u drains left native) and %u mov-pc sites (%u lr returns left native); guest starts "
         "at %08x", ncp15 - ndrain, ndrain, n - ncp15 - nnative, nnative, PL_ROM_GPA);
    if (g_nf_ok)
        mlog("fast flash reads: mednand read loop at %08x", g_nf_pc - 4u);
    else
        mlog("fast flash reads: mednand read loop not found (off)");
    io_reset();
    dev_reset();
    if (ST->fpga && core_take(1))
        mlog(core_page(NANDC_PAGE) ? "N70 core: keypad and NAND on the FPGA" : "N70 core: keypad on the FPGA");
    cp15_init();
    set_vectors(0);
    shadow_init();
    publish_mmu();
    dcache_clean_inv_all();
    icache_drop();
    tlb_flush();
    gic_tick_start();
    guest_enter(PL_ROM_GPA, PSR_I | PSR_F | MODE_SVC);
}

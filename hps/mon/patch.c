// SPDX-License-Identifier: GPL-3.0-or-later
// Changes to the phone's ROM copy: fast flash reads, the loader's priority, the setup screens' backlight.
#include "guest.h"
#include "dev.h"

// ---- fast flash reads. mednand.pdd (RM-84) reads a 512-byte block as 32 x {wait for FIFO status
// bit 2, four words from the data FIFO, write 4 back}, every access across the HPS-to-FPGA bridge:
//   push {r0-r7,lr} ; mov r0,#32 ; ldr r3,=0x580BCC18 ; ldrb r2,[r3] ; tst r2,#4 ; beq . ;
//            ldr r2,=0x580BCC54 ; ldr r4-r7,[r2] ; mov r2,#4 ; strb r2,[r3] ; stmia r1!,{r4-r7} ;
//            subs r0,r0,#1 ; bne ; pop {r0-r7,pc}
// The chip's pages are in DDR already (PL_NAND_BASE, what the core's controller reads). 'mov r0,#32' is a
// BKPT: when fast reads are on and the controller holds a read page, the monitor copies the block from DDR
// into the buffer, moves the controller's cursor on by 512 and goes on at the pop (everything the loop
// touched besides the buffer is restored there). Otherwise the loop runs as on the phone.
// Found by its words at boot (0x50069150 in RM-84 V 5.1003).
uint32_t g_nf_pc;            // the BKPT's VA
static const uint32_t g_nf_code[17] = {
    0xE92D40FFu, 0xE3A00020u, 0xE59F3B30u, 0xE5D32000u, 0xE3120004u, 0x0AFFFFFCu, 0xE59F2B24u, 0xE5924000u,
    0xE5925000u, 0xE5926000u, 0xE5927000u, 0xE3A02004u, 0xE5C32000u, 0xE8A100F0u, 0xE2500001u, 0x1AFFFFF2u,
    0xE8BD80FFu,
};
int g_nf_ok;

void nand_fast_install(uint8_t *rom, uint32_t size)
{
    volatile uint32_t *r = (volatile uint32_t *)rom, *w;
    uint32_t i, k, n = 0, at = 0;

    g_nf_ok = 0;
    for (i = 0; i + 17u <= size / 4u; i++) {
        if (r[i] != g_nf_code[0] || r[i + 1u] != g_nf_code[1])
            continue;
        for (k = 2; k < 17u && r[i + k] == g_nf_code[k]; k++)
            ;
        if (k == 17u) {
            at = i;
            n++;
        }
    }
    if (n != 1u)
        return;                         // none, or more than one: leave the driver alone
    w = r + at;
    // the two literal loads ('ldr r3, [pc, #0xB30]' at +8, 'ldr r2, [pc, #0xB24]' at +0x18) must give the
    // controller's FIFO status and data registers
    if (at + 6u + 0xB2Cu / 4u >= size / 4u || w[2u + 0xB38u / 4u] != 0x580BCC18u ||
        w[6u + 0xB2Cu / 4u] != 0x580BCC54u)
        return;
    w[1] = BKPT(BKPT_FLASH);
    g_nf_pc = ROM_VA + 4u * at + 4u;
    g_nf_ok = 1;
}

// the block straight from DDR; 0 if anything is not as expected (the loop then runs)
static int nand_fast_copy(uint32_t gm)
{
    uint32_t pos = core_nand_pos(), page, cur, src, dst, k, n, done, h[2];
    struct gw w;

    if (!(pos >> 31))
        return 0;
    page = pos >> 10 & 0x1FFFFu;
    cur = pos & 0x3FFu;
    dst = gr_get(gm, 1);
    if (cur + 512u > 528u || (dst & 3u))
        return 0;
    // the buffer's (at most two) pages: writable by the guest's mode, ordinary write-back RAM, not a watched
    // page table
    for (k = 0; k < 2u; k++) {
        uint32_t va = k ? (dst + 511u) & ~0xFFFu : dst;
        if (gwalk(va, 1, gm == MODE_USR, &w) || w.cb != 3u || pt_page(w.pa & ~0xFFFu))
            return 0;
        h[k] = gpa_host(w.pa & ~0xFFFu);
        if (h[k] == G_NONE)
            return 0;
    }
    src = PL_NAND_BASE + page * 528u + cur;
    // the core writes the chip from the FPGA side; the window maps it inner write-back, outer non-cacheable:
    // drop any L1 lines of the block first (the monitor never writes there while the core has the NAND)
    for (k = src & ~31u; k < src + 512u; k += 32u)
        line_drop(MON_VA_OF(k));
    dsb();
    for (done = 0; done < 512u; done += n) {
        uint32_t va = dst + done, hd = h[(va & ~0xFFFu) != (dst & ~0xFFFu)] + (va & 0xFFFu);
        n = 0x1000u - (va & 0xFFFu);
        if (n > 512u - done)
            n = 512u - done;
        if (!(cur & 3u)) {
            volatile uint32_t *s = (volatile uint32_t *)MON_VA_OF(src + done), *d = (volatile uint32_t *)MON_VA_OF(hd);
            for (k = 0; k < n / 4u; k++)
                d[k] = s[k];
        } else {
            volatile uint8_t *s = (volatile uint8_t *)MON_VA_OF(src + done), *d = (volatile uint8_t *)MON_VA_OF(hd);
            for (k = 0; k < n; k++)
                d[k] = s[k];
        }
    }
    dsb();
    core_nand_skip(512u);
    return 1;
}

uint32_t nand_fast(uint32_t pc)
{
    uint32_t gm = g_f->spsr & PSR_MODE;

    if (nand_fast_copy(gm)) {
        g_st_nf++;
        // as the loop leaves them: 'subs r0, r0, #1' to 0 (Z, C)
        g_f->spsr = (g_f->spsr & ~PSR_FLAGS) | PSR_Z | PSR_C;
        return pc + 0x3Cu;                  // pop {r0-r7, pc}
    }
    g_st_nf_slow++;
    gr_set(gm, 0, 32u);                     // mov r0, #32
    return pc + 4u;
}

// The file server's LoaderThread (efile) sets itself to EPriorityAbsoluteBackground (300). User::LoadLogicalDevice
// and every RLoader::Connect then wait until no thread above 300 is ready. A Java game that busy-waits on
// System.currentTimeMillis between frames keeps its priority-350 thread always ready, so a sound effect's
// DevSound setup (Bal attach loads EHWA) would wait for the next key press. The patch sets the loader to
// EPriorityAbsoluteForeground (400): 'movs r1, #150' (x2 = 300) -> 'movs r1, #200'.
static const uint16_t g_ldp_code[4] = { 0xA802u, 0x9402u, 0x2196u, 0x0049u };  // add r0,sp,#8; str r4,[sp,#8]

void loader_prio_install(uint8_t *rom, uint32_t size)
{
    volatile uint16_t *h = (volatile uint16_t *)rom;
    uint32_t i, n = 0, at = 0, nh = size / 2u;

    for (i = 0; i + 4u <= nh; i++)
        if (h[i] == g_ldp_code[0] && h[i + 1u] == g_ldp_code[1] && h[i + 2u] == g_ldp_code[2] &&
            h[i + 3u] == g_ldp_code[3]) {
            at = i;
            n++;
        }
    if (n != 1u) {
        mlog("loader priority: %u matches, left at 300", n);
        return;
    }
    h[at + 2u] = 0x21C8u;
    mlog("loader priority: LoaderThread 300 -> 400 at %08x", ROM_VA + 2u * (at + 2u));
}

// SysAp turns the backlight back on at once because a window server plug-in (z:nspswsplugin.dll) reports the
// next key after the screen dims. SysAp loads it only when startup is declared complete, so during the first-time
// setup screens the light waits for its other detector: a second without any key. The patch loads the plug-in
// while SysAp is being constructed. The late load's 30 bytes hold the code: a branch over it, then the routine.
#define SYSAP_LOAD_VA   0x509F7C2Cu     // ConstructL: stores the new control at this + 0xB8
#define SYSAP_LATE_VA   0x509FBBA6u     // startup complete: creates the plug-in's client at this + 0xE4

void sysap_light_install(uint8_t *rom, uint32_t size)
{
    static const uint16_t load[3] = { 0x1C39u, 0x31B8u, 0x6008u };     // adds r1, r7; adds r1, #0xB8; str r0, [r1]
    static const uint16_t late[15] = { 0x68ACu, 0x3420u, 0x9414u, 0x1C28u, 0x30B8u, 0x6800u, 0xF003u, 0xFAA1u,
                                       0x1C01u, 0x9814u, 0xF002u, 0xF927u, 0x1C29u, 0x31E4u, 0x6008u };
    static const uint16_t call[3] = { 0xF003u, 0xFFBCu, 0x46C0u };     // bl routine; nop
    static const uint16_t code[15] = {
        0xE00Du,                        // b past the routine
        0xB500u,                        // routine: push {lr}
        0x21B8u, 0x5078u,               // movs r1, #0xB8; str r0, [r7, r1]
        0xF003u, 0xFAA3u,               // bl CCoeControl::Window
        0x1C01u,                        // adds r1, r0, #0
        0x68B8u, 0x3020u,               // ldr r0, [r7, #8]; adds r0, #0x20 (the RWsSession)
        0xF002u, 0xF928u,               // bl the plug-in client's NewL
        0x21E4u, 0x5078u,               // movs r1, #0xE4; str r0, [r7, r1]
        0xBD00u, 0x46C0u,               // pop {pc}; nop
    };
    volatile uint16_t *at = (volatile uint16_t *)(rom + (SYSAP_LOAD_VA - ROM_VA));
    volatile uint16_t *old = (volatile uint16_t *)(rom + (SYSAP_LATE_VA - ROM_VA));
    uint32_t i;

    if (SYSAP_LATE_VA - ROM_VA + sizeof late > size)
        return;
    for (i = 0; i < 3u; i++)
        if (at[i] != load[i])
            goto differs;
    for (i = 0; i < 15u; i++)
        if (old[i] != late[i])
            goto differs;
    for (i = 0; i < 15u; i++)
        old[i] = code[i];
    for (i = 0; i < 3u; i++)
        at[i] = call[i];
    mlog("backlight: SysAp loads its key plug-in at construction");
    return;
differs:
    mlog("backlight: SysAp code differs, setup screens left as they are");
}

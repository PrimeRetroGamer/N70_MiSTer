// SPDX-License-Identifier: GPL-3.0-or-later
// The Java VM's fixes, made as a freshly loaded VM is found in guest RAM: image stride, fine clock, expired
// certificates, no JIT.
#include "guest.h"
#include "dev.h"

// The Java VM's image setup (Thumb, RAM-loaded at 0xF34627A0 on firmware 5.1003) rounds the width up to even
// for its row stride (w + (w & 1)): right for 16-bit bitmaps, whose rows FbsCli pads to 4 bytes, but the screen
// and so every Java image is EColor16MU, whose rows are exactly w words. An odd-width image would be drawn
// sheared by 1 px per row and its last rows would overrun the next cell of FbServ's bitmap heap. The patch makes
// the rounding 'w + (w & 0)'. The VM is loaded wherever there is room, always at page offset 0x7A0, and again
// after it has been unloaded. The loader syncs the I-cache after it copied an image in and before any of it runs:
// then, and only then, every guest RAM page is checked for the 16 bytes and the other patches here (jfix_all).
#define JFIX_OFF 0x7A0u
#define JFIX_STRIDE_WORD 0x20006861u
static const uint32_t g_jfix_old[4] = { 0x9C336020u, 0x20016861u, 0x18404008u, 0x46489001u };
static uint32_t g_jfix_n;
// patches by discovery path: range sync, or search of all RAM (whole I-cache sync, JIT switched off)
uint32_t g_jfix_hits[2];

// 5.1003 midp2: immediately after its stock UniversalTime() call returns a
// TTime on the stack and before the VM converts microseconds to milliseconds.
// Match both surrounding instructions and the native call so RAM relocation
// and cache publication do not depend on a particular VM address.
#define JAVA_CLOCK_OFF 0x488u
#define JAVA_CLOCK_ORIG 0xAC02u
#define KERNEL_TIME_VA 0x80000FF4u
#define STOCK_TICK_US 15625u

static uint32_t g_jclock_on, g_jclock_installs, g_jclock_reads, g_jclock_fallbacks;
static uint32_t g_jclock_override;  // 0 follows the OSD, 1 forces Original, 2 forces Fine

static void javaclock_page(uint32_t host, int enable)
{
    const uint32_t at = host + JAVA_CLOCK_OFF;
    const volatile uint32_t *p = (const volatile uint32_t *)MON_VA_OF(at);
    uint32_t word = p[0];
    uint32_t from = enable ? JAVA_CLOCK_ORIG : TBKPT(TBKPT_CLOCK);
    uint32_t to = enable ? TBKPT(TBKPT_CLOCK) : JAVA_CLOCK_ORIG;

    if ((word & 0xFFFFu) != from || (word >> 16) != 0x1C20u ||
        p[-2] != 0x1C28466Du || p[-1] != 0xF82EF02Cu ||
        p[1] != 0xFFCAF7FFu || p[2] != 0x1C30AE04u)
        return;
    code_write(at, (word & 0xFFFF0000u) | to);
    icache_drop();
    if (enable)
        ++g_jclock_installs;
}

static void javaclock_sync(uint32_t osd)
{
    uint32_t fine = g_jclock_override ? g_jclock_override == 2u : (osd & N70C_OPT_JAVA_FINE) != 0;
    if (fine == g_jclock_on)
        return;

    g_jclock_on = fine;
    // Apply or restore the hook now, including a MIDlet already in front.
    for (uint32_t p = PL_SDRAM_BASE; p < PL_SDRAM_BASE + PL_SDRAM_SIZE; p += 0x1000u)
        javaclock_page(p, fine);
}

void guest_javaclock(uint32_t mode, uint32_t res[4])
{
    if (mode <= 1u || mode == 3u) {
        g_jclock_override = mode == 3u ? 0u : mode + 1u;
        javaclock_sync(core_osd());
    }
    res[0] = g_jclock_on;
    res[1] = g_jclock_installs;
    res[2] = g_jclock_reads;
    res[3] = g_jclock_fallbacks;
}

int javaclock_hit(struct frame *f, uint32_t pc)
{
    struct gw w;
    const uint32_t sp = gr_get(MODE_USR, 13);
    uint32_t h, us;

    if ((f->spsr & PSR_MODE) != MODE_USR || (pc & 0xFFFu) != JAVA_CLOCK_OFF)
        return 0;

    // Emulate the replaced Thumb ADD r4,sp,#8, which leaves flags alone.
    f->r[4] = sp + 8u;
    f->lr = pc + 2u;
    if (!g_jclock_on)
        return 1;
    if ((sp & 3u) || (sp & 0xFFFu) > 0xFF8u || gwalk(sp, 1, 1, &w) ||
        (h = gpa_host(w.pa)) == G_NONE) {
        ++g_jclock_fallbacks;
        return 1;
    }
    volatile uint32_t *stamp = (volatile uint32_t *)MON_VA_OF(h);
    const uint64_t stock = (uint64_t)stamp[1] << 32 | stamp[0];
    int ok = 1;
    const uint32_t lo = gva_rd32(KERNEL_TIME_VA, &ok);
    const uint32_t hi = gva_rd32(KERNEL_TIME_VA + 4u, &ok);
    const uint64_t coarse = (uint64_t)hi << 32 | lo;
    // A tick IRQ can land between the stock call and this hook. Accept the
    // current tick or its immediate predecessor. Clock changes and unknown
    // layouts take the stock path without rewriting a timestamp.
    if (!ok || (coarse != stock && coarse != stock + STOCK_TICK_US) ||
        !dev_subtick_us(&us)) {
        ++g_jclock_fallbacks;
        return 1;
    }
    const uint64_t precise = coarse + us;
    stamp[0] = (uint32_t)precise;
    stamp[1] = (uint32_t)(precise >> 32);
    ++g_jclock_reads;
    return 1;
}

// Install-time certificate date check. Crypto.dll (uid 0x10005E0B) export ordinal 35,
// CValidityPeriod::ValidL(const TTime&), returns whether a time lies in a cert's validity period:
// it compares the time against iStart (member +4) and iFinish (+12) and ANDs the two results.
// The X.509 chain validator PKIXCert.dll calls it during software install. Signed packages
// (SIS and signed Java) carry signing certs that expired years before the phone's real clock, so
// install fails with a certificate-date error, so ValidL is forced to return ETrue. This is
// system-wide: every validity-period check passes, which may include server certificates on secure web
// connections. The RSA signature and chain checks in PKIX are untouched. Crypto.dll is RAM-loaded and relocated; its
// code maps page-aligned, so ValidL sits at offset 0xBC of a code page (file 0x138 - code offset 0x7C). The
// first 20 bytes (prologue and the two TTime loads) hold no relocated words, so they are a stable
// signature wherever the DLL lands. Patching the entry to 'movs r0, #1; bx lr' returns before the
// push, so there is no stack imbalance.
#define CERT_OFF 0xBCu
static const uint32_t g_cert_sig[5] = { 0xB084B570u, 0x1C0D1C04u, 0x1D202600u, 0x686A6829u, 0x92019100u };
static uint32_t g_cert_n;

// Read the OSD directly so an app launched after a toggle sees the current JIT setting.
static uint32_t g_jit_patches;
static int jfix_opts(void)
{
    return (core_osd() & N70C_OPT_JIT_OFF) != 0;
}

// One guest RAM page (base host address h): if Crypto.dll's ValidL is loaded here, force it to
// return ETrue so expired signing certificates no longer block install. Idempotent: the patched
// word no longer matches the signature.
static void cert_page(uint32_t h)
{
    volatile uint32_t *w = (volatile uint32_t *)MON_VA_OF(h + CERT_OFF);
    uint32_t k;

    for (k = 0; k < 5u; k++)
        if (w[k] != g_cert_sig[k])
            return;
    code_write(h + CERT_OFF, 0x47702001u);      // movs r0, #1; bx lr
    icache_drop();
    if (++g_cert_n <= 8u)
        mlog("cert: ValidL -> always valid at pa %08x (#%u)", h + CERT_OFF, g_cert_n);
}

// the checks of one guest RAM page (pa = its host address + JFIX_OFF)
static void jfix_page(uint32_t pa, int jit_off)
{
    volatile uint32_t *w;
    uint32_t k;

    if (g_jclock_on)
        javaclock_page(pa - JFIX_OFF, 1);
    jaud_page(pa - JFIX_OFF);
    cert_page(pa - JFIX_OFF);

    if (jit_off) {
        w = (volatile uint32_t *)MON_VA_OF(pa - JFIX_OFF + 0x60u);
        if (w[0] == 0x6165483Du && w[1] == 0x6E694D70u && w[2] == 0x4B303034u) {
            w = (volatile uint32_t *)MON_VA_OF(pa - JFIX_OFF + 0x28u);
            if (w[0] == 0x6974532Du && w[1] == 0x43796B63u && w[2] == 0x6F736E6Fu && w[3] == 0x0000656Cu) {
                code_write(pa - JFIX_OFF + 0x28u, 0x6573552Du);     // "-Use"
                code_write(pa - JFIX_OFF + 0x2Cu, 0x706D6F43u);     // "Comp"
                code_write(pa - JFIX_OFF + 0x30u, 0x72656C69u);     // "iler"
                code_write(pa - JFIX_OFF + 0x34u, 0u);
                if (++g_jit_patches <= 64u)
                    mlog("java: -StickyConsole -> -UseCompiler at pa %08x (#%u)", pa - JFIX_OFF + 0x28u,
                         g_jit_patches);
            }
        }
    }
    w = (volatile uint32_t *)MON_VA_OF(pa);
    if (w[0] != g_jfix_old[0])
        return;
    for (k = 1; k < 4u && w[k] == g_jfix_old[k]; k++)
        ;
    if (k < 4u)
        return;
    code_write(pa + 4u, JFIX_STRIDE_WORD);      // ldr r1, [r4, #4]; movs r0, #0
    jaud_new_vm();
    icache_drop();
    if (++g_jfix_n <= 8u)
        mlog("java: image stride fix applied at pa %08x (#%u)", pa + 6u, g_jfix_n);
}

// an I-cache sync of guest VA [va, va + len): the loader's, after it copied code in and before that code runs
void jfix_range(uint32_t va, uint32_t len)
{
    struct gw w;
    uint32_t p, h, c = g_jfix_n + g_jit_patches;

    int jit_off = jfix_opts();
    if (len > 0x00400000u)
        len = 0x00400000u;
    for (p = va & ~0xFFFu; p - (va & ~0xFFFu) < len + (va & 0xFFFu); p += 0x1000u) {
        if (gwalk(p, 0, 0, &w))
            continue;
        h = gpa_host(w.pa & ~0xFFFu);
        if (h != G_NONE && h >= PL_SDRAM_BASE && h < PL_SDRAM_BASE + PL_SDRAM_SIZE) {
            jfix_page(h + JFIX_OFF, jit_off);
        }
    }
    g_jfix_hits[0] += g_jfix_n + g_jit_patches - c;
}

// Who syncs the whole I-cache: EKA1's loader, from ROM, after it loaded an image; or a RAM-loaded library that made
// code itself, above all the Java VM's JIT for every compiled method. The second kind loads no image to patch.
int jfix_image_sync(void)
{
    return gr_get(MODE_USR, 14) >> 28 != 0xFu;      // the caller's return address: RAM-loaded code runs at 0xFxxxxxxx
}

void jfix_all(void)
{
    uint32_t pa, c = g_jfix_n + g_jit_patches, k;

    int jit_off = jfix_opts();
    // a second pass when this one found a fresh VM (its stride fix page lies past the natives page)
    for (k = 0; k < 2u; k++) {
        jaud_scan(1);
        for (pa = PL_SDRAM_BASE + JFIX_OFF; pa < PL_SDRAM_BASE + PL_SDRAM_SIZE; pa += 0x1000u) {
            jfix_page(pa, jit_off);
        }
        if (!jaud_scan(0))
            break;
    }
    g_jfix_hits[1] += g_jfix_n + g_jit_patches - c;
}

static uint32_t g_jfix_last;
void guest_fix_tick(void)
{
    static int jit_was_off;
    uint32_t t0 = gt_lo(), osd;
    int jit_off;

    // once per 10 ms: mon_tick runs at every device event, far more often than that
    if (t0 - g_jfix_last < 10u * GT_PER_MS)
        return;
    g_jfix_last = t0;
    midi_reap();
    osd = core_osd();
    javaclock_sync(osd);
    // JIT switched off in the menu: the launcher image may be in RAM already, with no load to come
    jit_off = (osd & N70C_OPT_JIT_OFF) != 0;
    if (jit_off && !jit_was_off)
        jfix_all();
    jit_was_off = jit_off;
}

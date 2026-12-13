// SPDX-License-Identifier: GPL-3.0-or-later
// Part of guest.c (included there, shares its static helpers): guest probes for n70ctl cmd fnprobe, rdva and
// pokeva. Diagnostics only: nothing here runs unless one of those commands asks for it.

// ---- N70CMD_FNPROBE (diagnostics): any ROM function whose first instruction is a push (Thumb 'push {..}', ARM
// 'stmfd sp!, {..}') gets a BKPT there for n calls; its callers (lr) are counted, the push emulated.
#define FN_NC       256u
static uint32_t g_fn_orig, g_fn_left, g_fn_t0, g_fn_n, g_fn_lr[FN_NC], g_fn_cn[FN_NC], g_fn_dump, g_fn_r1;

static int fn_patch(uint32_t va, uint32_t insn, uint32_t want)
{
    uint32_t h = code_host(va & ~3u), w, sh = va & 2u ? 16u : 0u, now;

    if (h == G_NONE)
        return 0;
    w = *(volatile uint32_t *)MON_VA_OF(h);
    if (va & 1u) {
        now = w >> sh & 0xFFFFu;
        if (now != want)
            return 0;
        w = (w & ~(0xFFFFu << sh)) | insn << sh;
    } else {
        if (w != want)
            return 0;
        w = insn;
    }
    code_write(h, w);
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
    return 1;
}

static void fn_stop(void)
{
    uint32_t i, k, best;

    g_fn_on = 0;
    fn_patch(g_fn_va, g_fn_orig, g_fn_va & 1u ? FN_BKPT_T : FN_BKPT_A);
    logf("function probe %08x: %u calls in %u ms", g_fn_va, g_fn_n, (gt_lo() - g_fn_t0) / 200000u);
    for (k = 0; k < 24u; k++) {
        best = FN_NC;
        for (i = 0; i < FN_NC; i++)
            if (g_fn_cn[i] && (best == FN_NC || g_fn_cn[i] > g_fn_cn[best]))
                best = i;
        if (best == FN_NC)
            break;
        logf("function probe:   caller lr %08x: %u calls", g_fn_lr[best], g_fn_cn[best]);
        g_fn_cn[best] = 0;
    }
}

void guest_fn_probe(uint32_t va, uint32_t n, uint32_t dump, uint32_t r1)
{
    uint32_t h, w, i;

    if (g_fn_on)
        fn_stop();
    if (!va || !n)
        return;
    h = code_host(va & ~3u);
    if (h == G_NONE) {
        logf("function probe %08x: not mapped", va);
        return;
    }
    w = *(volatile uint32_t *)MON_VA_OF(h);
    if (va & 1u)
        w = va & 2u ? w >> 16 : w & 0xFFFFu;
    if (va & 1u ? (w & 0xF600u) != 0xB400u : (w & 0xFFFF0000u) != 0xE92D0000u) {  // Thumb push, or pop: r0 = result
        logf("function probe %08x: first instruction %08x is not a push", va, w);
        return;
    }
    g_fn_va = va;
    g_fn_orig = w;
    g_fn_left = n;
    g_fn_dump = dump;
    g_fn_r1 = r1;
    g_fn_n = 0;
    for (i = 0; i < FN_NC; i++)
        g_fn_lr[i] = g_fn_cn[i] = 0;
    g_fn_t0 = gt_lo();
    if (!fn_patch(va, va & 1u ? FN_BKPT_T : FN_BKPT_A, w)) {
        logf("function probe %08x: patch failed", va);
        return;
    }
    g_fn_on = 1;
    logf("function probe %08x: counting the callers of the next %u calls", va, n);
}

// 10 guest words at va, one log line
static void fn_words(const char *what, uint32_t va)
{
    uint32_t v[10], i;
    int ok = 1;

    for (i = 0; i < 10u; i++)
        v[i] = gva_rd32(va + 4u * i, &ok);
    if (!ok) {
        logf("function probe:   %s %08x: not mapped", what, va);
        return;
    }
    logf("function probe:   %s %08x: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", what, va, v[0], v[1], v[2],
         v[3], v[4], v[5], v[6], v[7], v[8], v[9]);
}

// the probed call's arguments; mode 2 also lists the code addresses on the caller's stack
static void fn_dump(struct frame *f, uint32_t lr)
{
    uint32_t sp, k, v, c[24], nc = 0;
    int ok = 1;

    logf("function probe: call from %08x r0 %08x r1 %08x r2 %08x r3 %08x", lr, f->r[0], f->r[1], f->r[2], f->r[3]);
    fn_words("r0", f->r[0]);
    fn_words("r1", f->r[1]);
    if (g_fn_dump == 3u) {      // Java VM runtime call: r0 -> thread -> +4 frame {fp, sp, return address}
        int ok = 1;
        uint32_t fp = gva_rd32(gva_rd32(f->r[0], &ok) + 4u, &ok), ra = ok ? gva_rd32(fp + 8u, &ok) : 0;

        if (ok) {
            fn_words("frame", fp);
            fn_words("return", ra);
        }
        return;
    }
    if (g_fn_dump < 2u)
        return;
    sp = gr_get(f->spsr & 0x1Fu, 13);
    for (k = 0; k < 256u && nc < 24u; k++) {
        v = gva_rd32(sp + 4u * k, &ok);
        if (!ok)
            break;
        if ((v >= 0x50000000u && v < 0x51000000u) || v >= 0xF0000000u)
            c[nc++] = v;
    }
    while (nc < 24u)
        c[nc++] = 0;
    logf("function probe:   stack %08x: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", sp, c[0], c[1],
         c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11]);
    logf("function probe:   stack more: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", c[12], c[13],
         c[14], c[15], c[16], c[17], c[18], c[19], c[20], c[21], c[22], c[23]);
}

static uint32_t fn_hit(struct frame *f)
{
    uint32_t lr = gr_get(f->spsr & 0x1Fu, 14), i = (lr >> 1) * 2654435761u >> 24, k, r;

    if (g_fn_r1 && f->r[1] != g_fn_r1 - 1u)
        return emulate_insn(g_fn_va & ~1u, (int)(g_fn_va & 1u), g_fn_orig, 0);
    g_fn_n++;
    for (k = 0; k < FN_NC; k++, i = (i + 1u) & (FN_NC - 1u))
        if (!g_fn_cn[i] || g_fn_lr[i] == lr) {
            g_fn_lr[i] = lr;
            g_fn_cn[i]++;
            break;
        }
    if (g_fn_dump)
        fn_dump(f, lr);
    r = emulate_insn(g_fn_va & ~1u, (int)(g_fn_va & 1u), g_fn_orig, 0);
    if (!--g_fn_left)
        fn_stop();
    return r;
}

// N70CMD_RDVA (diagnostics): guest words through the current tables (0xFFFFFFFF where unmapped)
void guest_rdva(uint32_t va, uint32_t n, uint32_t *res)
{
    uint32_t i, k, v[8];
    int ok;

    va &= ~3u;
    for (i = 0; i < 4u; i++) {
        ok = 1;
        res[i] = gva_rd32(va + 4u * i, &ok);
        if (!ok)
            res[i] = 0xFFFFFFFFu;
    }
    if (n > 256u) {             // bulk: n words to the trace ring (n70ctl dump), 0xFFFFFFFF where unmapped
        volatile uint32_t *r = (volatile uint32_t *)MON_VA_OF(PL_TRACE_BASE);

        if (n > PL_TRACE_SIZE / 4u)
            n = PL_TRACE_SIZE / 4u;
        for (i = 0; i < n; i++) {
            ok = 1;
            r[i] = gva_rd32(va + 4u * i, &ok);
            if (!ok)
                r[i] = 0xFFFFFFFFu;
        }
        logf("rdva %08x: %u words to the trace ring", va, n);
        return;
    }
    for (i = 0; i < n; i += 8u) {
        for (k = 0; k < 8u; k++) {
            ok = 1;
            v[k] = gva_rd32(va + 4u * (i + k), &ok);
            if (!ok)
                v[k] = 0xFFFFFFFFu;
        }
        logf("rdva %08x: %08x %08x %08x %08x %08x %08x %08x %08x", va + 4u * i, v[0], v[1], v[2], v[3], v[4], v[5],
             v[6], v[7]);
    }
}

// N70CMD_POKEVA (diagnostics): the guest word at va becomes val if it now holds old; 1 = done
uint32_t guest_poke(uint32_t va, uint32_t val, uint32_t old)
{
    uint32_t h = code_host(va & ~3u), now;

    if (h == G_NONE) {
        logf("poke %08x: not mapped", va);
        return 0;
    }
    now = *(volatile uint32_t *)MON_VA_OF(h);
    if (now != old) {
        logf("poke %08x: holds %08x, not %08x", va, now, old);
        return 0;
    }
    code_write(h, val);
    MCR15(0, 7, 5, 0, 0);       // ICIALLU
    MCR15(0, 7, 5, 6, 0);       // BPIALL
    dsb();
    isb();
    logf("poke %08x: %08x -> %08x", va, old, val);
    return 1;
}

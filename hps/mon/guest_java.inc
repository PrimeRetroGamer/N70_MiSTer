// SPDX-License-Identifier: GPL-3.0-or-later
// Part of guest.c (included there, shares its static helpers): the Java VM patches made as a freshly loaded VM
// is found in guest RAM (image stride fix, expired certificates, J2ME JIT off) and accelerated Java audio
// (n70ctl cmd jaudio; MIDI and WAV players handed to the Linux helpers).

// The Java VM's image setup (Thumb, RAM-loaded at 0xF34627A0 on firmware 5.1003) rounds the width up to even
// for its row stride (w + (w & 1)): right for 16-bit bitmaps, whose rows FbsCli pads to 4 bytes, but the screen
// and so every Java image is EColor16MU, whose rows are exactly w words. An odd-width image would be drawn
// sheared by 1 px per row and its last rows would overrun the next cell of FbServ's bitmap heap. The patch makes
// the rounding 'w + (w & 0)'. The VM is loaded wherever there is room, always at page offset 0x7A0, and again
// after it has been unloaded, so the monitor checks offset 0x7A0 of every guest RAM page for the 16 bytes and
// patches what it finds: 1024 pages a tick, so the guest's tick ISR is never late, and the whole RAM about
// every 0.17 s, before a starting MIDlet draws its first image.
#define JFIX_OFF 0x7A0u
#define JFIX_STRIDE_WORD 0x20006861u
static const uint32_t g_jfix_old[4] = { 0x9C336020u, 0x20016861u, 0x18404008u, 0x46489001u };
static uint32_t g_jfix_n, g_jfix_pa, g_jfix_t;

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
    uint32_t from = enable ? JAVA_CLOCK_ORIG : JAVA_CLOCK_BKPT;
    uint32_t to = enable ? JAVA_CLOCK_BKPT : JAVA_CLOCK_ORIG;

    if ((word & 0xFFFFu) != from || (word >> 16) != 0x1C20u ||
        p[-2] != 0x1C28466Du || p[-1] != 0xF82EF02Cu ||
        p[1] != 0xFFCAF7FFu || p[2] != 0x1C30AE04u)
        return;
    code_write(at, (word & 0xFFFF0000u) | to);
    MCR15(0, 7, 5, 0, 0);                        // ICIALLU
    MCR15(0, 7, 5, 6, 0);                        // BPIALL
    dsb();
    isb();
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
        javaclock_sync(dev_osd());
    }
    res[0] = g_jclock_on;
    res[1] = g_jclock_installs;
    res[2] = g_jclock_reads;
    res[3] = g_jclock_fallbacks;
}

static int javaclock_hit(struct frame *f, uint32_t pc)
{
    struct gw w;
    const uint32_t sp = gr_get(MODE_USR, 13);
    uint32_t h, us;

    if ((f->spsr & 0x1Fu) != MODE_USR || (pc & 0xFFFu) != JAVA_CLOCK_OFF)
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

// Install-time certificate date check. Crypto.dll (uid 0x10005e0b) export ordinal 35,
// CValidityPeriod::ValidL(const TTime&), returns whether a time lies in a cert's validity period:
// it compares the time against iStart (member +4) and iFinish (+12) and ANDs the two results.
// The X.509 chain validator PKIXCert.dll calls it during software install. Signed packages
// (SIS and signed Java) carry signing certs that expired years before the phone's real clock, so
// install fails with a certificate-date error, so ValidL is forced to return ETrue. This is
// system-wide: every validity-period check passes, which may include server certificates on secure web
// connections. The RSA signature and chain checks in PKIX are untouched. Crypto.dll is RAM-loaded and relocated; its code maps
// page-aligned, so ValidL sits at offset 0xBC of a code page (file 0x138 - code offset 0x7C). The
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
    return (dev_osd() & N70C_OPT_JIT_OFF) != 0;
}

// Native player hooks retain stock handling when routing cannot take over.
#define JAUD_SITES 8u
#define JAUD_BKPT  0xBED0u
enum { JAUD_REALIZE, JAUD_DEALLOC, JAUD_START, JAUD_STOP, JAUD_GETSTATE, JAUD_PREFETCH, JAUD_LOOPS, JAUD_CLOSE };
// VM offset of each implementation call and its two halfwords (VM image at guest VA 0xF2800000 on 5.1003)
static const struct { uint32_t off; uint16_t h1, h2; } g_jaud_site[JAUD_SITES] = {
    { 0x4204Au, 0xF003u, 0xF827u },     // _realize
    { 0x4211Au, 0xF003u, 0xF85Bu },     // _deallocate
    { 0x421EAu, 0xF002u, 0xFEEDu },     // _start
    { 0x42462u, 0xF002u, 0xFDCBu },     // _stop
    { 0x428BAu, 0xF002u, 0xFCDBu },     // _getState
    { 0x42B3Au, 0xF002u, 0xFA95u },     // _prefetch
    { 0x42D0Cu, 0xF002u, 0xF9E0u },     // _setLoopCount
    { 0x41F7Au, 0xF003u, 0xF85Bu },     // _close
};
static uint32_t g_jaud_hits[JAUD_SITES], g_jaud_real, g_jaud_np;
static uint32_t g_jaud_cmd;      // 0 follows OSD, 1 forces accelerated, 2 forces stock
static uint32_t g_jaud_load;     // jfix_all is scanning the I-cache sync of a freshly loaded VM
static uint32_t g_jaud_fresh;    // a VM was loaded (the stride fix went in) while the option was on

static int midi_alive(void);

static int midi_routing_requested(void)
{
    return g_jaud_cmd == 1u || (!g_jaud_cmd && (dev_osd() & N70C_OPT_JAUDIO_ACCEL));
}

static int jaud_install_on(void)
{
    return midi_routing_requested() && midi_alive();
}

static uint32_t jaud_hw(uint32_t h, uint32_t o)
{
    return *(volatile uint16_t *)MON_VA_OF(h + o);
}

static void jaud_put(uint32_t h, uint32_t o, uint32_t v)
{
    uint32_t a = h + (o & ~3u), sh = (o & 3u) * 8u;
    uint32_t w = *(volatile uint32_t *)MON_VA_OF(a);

    code_write(a, (w & ~(0xFFFFu << sh)) | (v & 0xFFFFu) << sh);
}

// A fresh VM has one MMF provider. Its positive lookup for a format supplied
// by this firmware in ROM can be reused for that provider's lifetime.
static struct { uint32_t provider, vm, ttbr; } g_format_yes[2];
static uint32_t g_format_hits, g_format_page;

// One guest RAM page (host address h) of a freshly loaded VM: install the hooks whose code it holds.
static void jaud_page(uint32_t h)
{
    uint32_t k, n = 0, want = 0, done = 0;
    if (!g_jaud_load)
        return;
    if (midi_routing_requested()) {
        // Successful _addSourceStream: load the native stream handle.
        if (jaud_hw(h, 0x2CEu) == 0xF03Au && jaud_hw(h, 0x2D0u) == 0xFF41u &&
            jaud_hw(h, 0x2D6u) == 0xD105u && jaud_hw(h, 0x2D8u) == 0x9803u &&
            jaud_hw(h, 0x2DAu) == 0x0880u && jaud_hw(h, 0x2DCu) == 0xE007u) {
            jaud_put(h, 0x2D8u, 0xBEE9u);
            n++;
        }
        // SourceStreamReader's native implementation, after copying the Java array.
        if (jaud_hw(h, 0x94Au) == 0x1C2Au && jaud_hw(h, 0x94Cu) == 0x1C33u &&
            jaud_hw(h, 0x94Eu) == 0xF03Au && jaud_hw(h, 0x950u) == 0xFC01u &&
            jaud_hw(h, 0x952u) == 0x9002u && jaud_hw(h, 0x954u) == 0x4640u) {
            jaud_put(h, 0x94Eu, 0xBEE8u);
            MCR15(0, 7, 5, 0, 0);
            MCR15(0, 7, 5, 6, 0);
            dsb();
            isb();
        }
    }
    if (midi_routing_requested()) {
        // midp2's MMF provider calls its format-list predicate, compares the
        // Boolean result, then branches to the ordinary player constructor.
        static const uint16_t lookup[] = {0x1C04,0x1C28,0x1C21,0xF001,0xFECC,0x2800,0xD10B,0x4904};
        unsigned j = 0;
        while (j < sizeof lookup / sizeof lookup[0] && jaud_hw(h, 0x786u + j * 2u) == lookup[j])
            ++j;
        if (j == sizeof lookup / sizeof lookup[0]) {
            g_format_page = h;
            jaud_put(h, 0x78Cu, MEDIA_FORMAT_CALL);
            jaud_put(h, 0x792u, MEDIA_FORMAT_RESULT);
            n++;
        }
        if (jaud_hw(h, 0x2B8u) == 0x1C22u && jaud_hw(h, 0x2BAu) == 0xF002u &&
            jaud_hw(h, 0x2BCu) == 0xFFA5u && jaud_hw(h, 0x2BEu) == 0x1C0Du) {
            jaud_put(h, 0x2BAu, 0xBEEAu);
            n++;
        }
        if (jaud_hw(h, 0xA62u) == 0x1C23u && jaud_hw(h, 0xA64u) == 0xF002u &&
            jaud_hw(h, 0xA66u) == 0xFB88u && jaud_hw(h, 0xA68u) == 0x1C0Du) {
            jaud_put(h, 0xA64u, 0xBEEBu);
            n++;
        }
        if (jaud_hw(h, 0x68Au) == 0x1C23u && jaud_hw(h, 0x68Cu) == 0xF001u &&
            jaud_hw(h, 0x68Eu) == 0xFF56u && jaud_hw(h, 0x690u) == 0x1C04u) {
            jaud_put(h, 0x68Cu, 0xBEECu);
            n++;
        }
        if (jaud_hw(h, 0x718u) == 0xF002u && jaud_hw(h, 0x71Au) == 0xFE1Au &&
            jaud_hw(h, 0x71Cu) == 0x1C04u && jaud_hw(h, 0x71Eu) == 0x1C30u) {
            jaud_put(h, 0x71Cu, 0xBEEDu);
            n++;
        }
    }
    for (k = 0; k < JAUD_SITES; k++) {
        uint32_t o = g_jaud_site[k].off & 0xFFFu;

        if (jaud_hw(h, o + 2u) != g_jaud_site[k].h2)
            continue;
        if (jaud_hw(h, o) == g_jaud_site[k].h1)
            want |= 1u << k;
        else if (jaud_hw(h, o) == (JAUD_BKPT | k))
            done |= 1u << k;
    }
    // every site of the page in its original form (the natives at VM+0x42000 are one set, _close is alone)
    if (!done && (want == 0x7Fu || want == 0x80u)) {
        for (k = 0; k < JAUD_SITES; k++)
            if (want >> k & 1u) {
                jaud_put(h, g_jaud_site[k].off & 0xFFFu, JAUD_BKPT | k);
                n++;
            }
    }
    if (!n)
        return;
    MCR15(0, 7, 5, 0, 0);
    MCR15(0, 7, 5, 6, 0);
    dsb();
    isb();
    if (++g_jaud_np <= 32u)
        logf("java: audio patches (%u) at pa %08x", n, h);
}

static volatile struct n70_midi_bus *const midi_bus =
    (volatile struct n70_midi_bus *)MON_VA_OF(N70_MIDI_BUS_PA);
static struct {
    uint32_t player, stream, owner, length, generation;
    int32_t loops, seek;
    uint32_t control;
    int16_t volume;
    uint32_t pending, desired;
    uint8_t load, routed, stock, closing, media, early, prefetched;
} g_midi[N70_MIDI_SLOTS];
static uint32_t g_midi_generation, g_midi_fallbacks;
static uint32_t g_midi_beat, g_midi_seen;

static int midi_alive(void)
{
    if (midi_bus->magic != N70_MIDI_MAGIC)
        return 0;
    uint32_t beat = midi_bus->heartbeat, now = dev_tr_t();
    if (beat != g_midi_beat) {
        g_midi_beat = beat;
        g_midi_seen = now;
    }
    return beat && now - g_midi_seen < 2500u;
}

struct midi_action { uint32_t op; int32_t arg; };

static int midi_post(unsigned i, const struct midi_action *actions, unsigned count)
{
    if (!midi_alive())
        return 0;
    uint32_t write = midi_bus->produced;
    if (write - midi_bus->consumed > N70_MIDI_QUEUE - count)
        return 0;
    for (unsigned j = 0; j < count; j++) {
        midi_bus->command[(write + j) & (N70_MIDI_QUEUE - 1u)] =
            (struct n70_midi_cmd){actions[j].op, i, g_midi[i].generation, actions[j].arg};
    }
    dsb();
    midi_bus->produced = write + count;
    dsb();
    return 1;
}

static int midi_send(unsigned i, unsigned op, int32_t arg)
{
    return midi_post(i, &(struct midi_action){op, arg}, 1);
}

static int midi_start(unsigned i)
{
    struct midi_action actions[4];
    unsigned count = 0;
    if (!g_midi[i].routed) {
        actions[count++] = (struct midi_action){MIDI_LOOPS, g_midi[i].loops};
        if (g_midi[i].volume >= 0)
            actions[count++] = (struct midi_action){MIDI_VOLUME, g_midi[i].volume};
        if (g_midi[i].seek >= 0)
            actions[count++] = (struct midi_action){MIDI_SEEK, g_midi[i].seek};
    }
    actions[count++] = (struct midi_action){MIDI_START, 0};
    return midi_post(i, actions, count);
}

// The offload follows a single Java app. MMF can tear down the old app
// without calling its Player.close(), so a fresh VM retires its slots.
static void midi_reap(void)
{
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (g_midi[i].closing == 2u && midi_send(i, MIDI_CLOSE, 0))
            g_midi[i].closing = 1;
        if (g_midi[i].closing == 1u &&
            midi_bus->report[i].generation == g_midi[i].generation &&
            midi_bus->report[i].state == MIDI_FREE)
            g_midi[i].player = 0;
    }
}

static void midi_retire_vm(void)
{
    g_format_page = 0;
    for (unsigned i = 0; i < 2; i++)
        g_format_yes[i].provider = 0;
    unsigned retired = 0;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (!g_midi[i].player || g_midi[i].closing)
            continue;
        if (g_midi[i].load) {
            g_midi[i].closing = 2;
            retired++;
        } else {
            g_midi[i].player = 0;
        }
    }
    if (retired)
        logf("java MIDI: retired %u prior VM players", retired);
    midi_reap();
}

static void midi_register(uint32_t player, uint32_t owner, uint32_t stream)
{
    if (!player || !stream || !midi_alive())
        return;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (g_midi[i].player == player && !g_midi[i].closing)
            return;
    }
    midi_reap();
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (!g_midi[i].player) {
            if (!++g_midi_generation)
                g_midi_generation++;
            g_midi[i] = (typeof(g_midi[0])){
                .player = player, .owner = owner, .stream = stream,
                .generation = g_midi_generation, .loops = 1, .volume = -1, .seek = -1
            };
            return;
        }
    }
}

static void midi_source(uint32_t stream, uint32_t owner, uint32_t va, uint32_t count, unsigned flag)
{
    unsigned i = 0;
    while (i < N70_MIDI_SLOTS &&
           (!g_midi[i].player || g_midi[i].closing || g_midi[i].stream != stream || g_midi[i].owner != owner))
        i++;
    if (i == N70_MIDI_SLOTS || g_midi[i].load || g_midi[i].stock)
        return;
    uint32_t length = g_midi[i].length;
    if (!count || count == UINT32_MAX) {
        if (flag == 4u && g_midi[i].media != N70_MEDIA_UNKNOWN && length >= 14u)
            g_midi[i].load = midi_send(i, MIDI_LOAD, (int32_t)length);
        return;
    }
    if (count > N70_MIDI_BYTES - length || !va || va > UINT32_MAX - count) {
        g_midi[i].stock = 1;
        return;
    }
    volatile uint8_t *bytes = (volatile uint8_t *)n70_midi_payload(midi_bus, i);
    for (uint32_t pos = 0; pos < count;) {
        uint32_t chunk = 0x400u - (va & 0x3FFu);
        struct gw walk;
        if (chunk > count - pos)
            chunk = count - pos;
        const uint8_t *source = gwalk(va, 0, 1, &walk) ? 0 : guest_pa_ptr(walk.pa, chunk);
        if (!source) {
            g_midi[i].stock = 1;
            return;
        }
        for (uint32_t j = 0; j < chunk; j++)
            bytes[length + pos + j] = source[j];
        pos += chunk;
        va += chunk;
    }
    length += count;
    g_midi[i].length = length;
    if (length >= 8u)
        g_midi[i].media = n70_media_type(bytes, length);
}

// The ROM class descriptor remains linked from the heap class clone.
static int midi_java_class(uint32_t oop, uint32_t descriptor)
{
    int ok = 1;
    if (!oop || (oop & 3u))
        return 0;
    uint32_t near = gva_rd32(oop, &ok);
    uint32_t type = near && ok ? gva_rd32(near, &ok) : 0;
    return type && ok && gva_rd32(type + 20u, &ok) == descriptor && ok;
}

// Complete synchronously on the calling Java thread, before it takes its
// prefetch monitor. The rooted reference is the one the stock native
// actionCompleted callback normally resolves. No raw oop survives the trap.
static int midi_finish_prefetch(uint32_t vm, uint32_t player, uint32_t owner)
{
    int ok = 1;
    uint32_t callback = gva_rd32(4u * player + 0x38u, &ok);
    uint32_t handle = callback && ok ? gva_rd32(callback + 0x10u, &ok) : 0;
    uint32_t table_va = gva_rd32(vm + 0x8BBB8u, &ok);
    uint32_t table = ok && table_va ? gva_rd32(table_va, &ok) : 0;
    if (!ok || (handle & 3u) != 2u || !table || handle > 0x10000u)
        return 0;
    uint32_t oop = gva_rd32(table + 8u + (handle & ~3u), &ok) & ~3u;
    if (!ok || !midi_java_class(oop, vm + 0x10C530u) ||
        gva_rd32(oop + 4u, &ok) != player || gva_rd32(oop + 8u, &ok) != owner || !ok)
        return 0;

    // A Java object can straddle independently mapped guest subpages. Resolve
    // both fields before writing either one so fallback leaves it untouched.
    struct gw status_page, completion_page;
    if (oop > UINT32_MAX - 44u || gwalk(oop + 36u, 1, 1, &status_page) ||
        gwalk(oop + 44u, 1, 1, &completion_page))
        return 0;
    volatile uint32_t *status = (volatile uint32_t *)guest_pa_ptr(status_page.pa, sizeof *status);
    volatile uint8_t *complete = guest_pa_ptr(completion_page.pa, sizeof *complete);
    if (!status || !complete)
        return 0;
    *status = 0;
    *complete = 1;
    dsb();
    return 1;
}

// Ordinary streams retain stock prefetch. For a verified memory source,
// complete it here only after the backend has accepted this generation.
static int midi_player_call(struct frame *f, uint32_t ph, unsigned op, uint32_t pc)
{
    unsigned i = 0;
    while (i < N70_MIDI_SLOTS && (!ph || g_midi[i].player != ph || g_midi[i].closing))
        i++;
    if (i == N70_MIDI_SLOTS)
        return 0;
    if (op == JAUD_CLOSE) {
        if (!g_midi[i].load || !midi_alive())
            g_midi[i].player = 0;
        else {
            g_midi[i].closing = 2;
            midi_reap();
        }
        return 0;
    }
    if (op == JAUD_LOOPS) {
        int ok = 1;
        int32_t loops = (int32_t)gva_rd32(gr_get(f->spsr & 0x1Fu, 13), &ok);
        if (ok && (loops == -1 || loops > 0)) {
            g_midi[i].loops = loops;
            if (g_midi[i].routed)
                midi_send(i, MIDI_LOOPS, loops);
        }
        return 0;
    }
    if (g_midi[i].stock)
        return 0;
    int alive = midi_alive();
    volatile const struct n70_midi_report *report = &midi_bus->report[i];
    unsigned ready = alive && report->generation == g_midi[i].generation && report->state == MIDI_READY;
    uint32_t result = 0;
    switch (op) {
    case JAUD_PREFETCH:
        if (!g_midi[i].early || !alive || !midi_routing_requested())
            return 0;
        uint32_t start = dev_tr_t();
        if (!ready) {
            do {
                ready = report->generation == g_midi[i].generation && report->state == MIDI_READY;
            } while (!ready &&
                     !(report->generation == g_midi[i].generation && report->state == MIDI_FAILED) &&
                     dev_tr_t() - start < 100u);
        }
        if (!ready || !midi_finish_prefetch(pc - g_jaud_site[op].off, ph, g_midi[i].owner)) {
            logf("java early audio: stock prefetch %08x ready %u, %u/10 ms, queue %u, report %u/%u",
                 ph, ready, dev_tr_t() - start, midi_bus->produced - midi_bus->consumed,
                 report->generation, report->state);
            return 0;
        }
        g_midi[i].prefetched = 1;
        logt("java early audio: skipped stock prefetch for player %08x, ready in %u/10 ms", ph, dev_tr_t() - start);
        break;
    case JAUD_START:
        if ((!g_midi[i].routed && ((!g_midi[i].prefetched && !midi_routing_requested()) || !ready)) ||
            !midi_start(i)) {
            if (midi_routing_requested() && g_midi_fallbacks++ < 16u)
                logf("java audio: stock start %08x (queued %u, state %u)", ph, g_midi[i].load, report->state);
            if (g_midi[i].prefetched || g_midi[i].routed) {
                result = (uint32_t)-18;
                break;
            }
            g_midi[i].stock = 1;
            return 0;
        }
        if (!g_midi[i].routed)
            logt("java %s: Linux start for player %08x",
                 g_midi[i].media == N70_MEDIA_MIDI ? "MIDI" :
                 g_midi[i].media == N70_MEDIA_WAV ? "WAV" : "audio", ph);
        g_midi[i].routed = 1;
        g_midi[i].pending = midi_bus->produced;
        g_midi[i].desired = 400u;
        break;
    case JAUD_STOP:
        if (!g_midi[i].routed)
            return 0;
        if (!midi_send(i, MIDI_STOP, 0)) {
            result = (uint32_t)-18;
            break;
        }
        g_midi[i].pending = midi_bus->produced;
        g_midi[i].desired = 300u;
        break;
    case JAUD_GETSTATE:
        if (!g_midi[i].routed) {
            if (!g_midi[i].prefetched)
                return 0;
            result = 300u;
            break;
        }
        result = 300u;
        if (alive && report->generation == g_midi[i].generation) {
            if ((int32_t)(g_midi[i].pending - midi_bus->consumed) > 0)
                result = g_midi[i].desired;
            else if (report->state == MIDI_STARTED)
                result = 400u;
        }
        break;
    case JAUD_DEALLOC:
        g_midi[i].prefetched = 0;
        g_midi[i].early = 0;
        // Deallocate returns the guest to REALIZED. Release the host allocation
        // too. Stock can subsequently prefetch the original unconsumed source.
        if (g_midi[i].load) {
            g_midi[i].closing = 2;
            midi_reap();
        } else {
            g_midi[i].player = 0;
        }
        return 0;
    default:
        return 0;
    }
    f->r[0] = result;
    f->lr = pc + 4u;
    return 1;
}

static int midi_extra_hit(struct frame *f, uint32_t pc, uint32_t word)
{
    const struct {
        uint16_t at, next;
        uint32_t displacement;
    } sites[] = {
        {0x2BAu, 0xFFA5u, 0x2F4Eu},  // _getMediaTime
        {0xA64u, 0xFB88u, 0x2714u},  // _setMediaTime
        {0x68Cu, 0xFF56u, 0x1EB0u},  // VolumeControl._setLevel
        {0x71Cu, 0x1C30u, 0}        // after _getControlHandle
    };
    unsigned op = word - 0xBEEAu;
    int ok = 1;
    if (op >= sizeof sites / sizeof sites[0] || (pc & 0xFFFu) != sites[op].at ||
        guest_fetch(pc + 2u, 1, &ok) != sites[op].next || !ok)
        return 0;
    unsigned i = 0;
    uint32_t id = op == 3u ? f->r[4] : f->r[3];
    for (; i < N70_MIDI_SLOTS; i++) {
        if (!id || !g_midi[i].player || g_midi[i].closing)
            continue;
        if (id == (op == 2u ? g_midi[i].control : g_midi[i].player))
            break;
    }

    uint32_t mode = f->spsr & 0x1Fu;
    if (op == 3u) {
        if (i < N70_MIDI_SLOTS && f->r[0] && !(f->r[0] & 0x80000000u))
            g_midi[i].control = f->r[0];
        f->r[4] = f->r[0];  // original ADDS r4,r0,#0 (flags dead)
        f->lr = pc + 2u;
        return 1;
    }
    if (i < N70_MIDI_SLOTS && !g_midi[i].stock) {
        uint32_t sp = gr_get(mode, 13);
        if (op == 2u) {
            int32_t level = (int32_t)gva_rd32(sp, &ok);
            if (ok && level >= 0 && level <= 100) {
                g_midi[i].volume = (int16_t)level;
                if (g_midi[i].routed)
                    midi_send(i, MIDI_VOLUME, level);
            }
        } else if (op == 1u) {
            uint32_t lo = gva_rd32(sp, &ok), hi = gva_rd32(sp + 4u, &ok);
            // Cached MMAPI players rewind before replay. A host-prefetched player has no
            // prepared Symbian controller to rewind.
            if (ok && ((!lo && !hi) || (hi & 0x80000000u)) &&
                (g_midi[i].prefetched || g_midi[i].routed)) {
                int accepted = g_midi[i].routed ? midi_send(i, MIDI_SEEK, 0) : midi_alive();
                if (accepted)
                    g_midi[i].seek = 0;  // queued with START when the player first routes
                f->r[0] = accepted ? 0u : (uint32_t)-18;
                f->r[1] = accepted ? 0u : UINT32_MAX;
                f->lr = pc + 4u;
                return 1;
            }
            if (ok && !hi && lo <= INT32_MAX) {
                g_midi[i].seek = (int32_t)lo;
                if (g_midi[i].routed)
                    midi_send(i, MIDI_SEEK, (int32_t)lo);
            }
        } else if (g_midi[i].routed && midi_alive()) {
            uint64_t time = (uint64_t)midi_bus->report[i].position_ms * 1000u;
            f->r[0] = (uint32_t)time;
            f->r[1] = (uint32_t)(time >> 32);
            f->lr = pc + 4u;
            return 1;
        }
    }
    gr_set(mode, 14, (pc + 4u) | 1u);
    f->lr = pc + sites[op].displacement;
    return 1;
}

// a BKPT JAUD_BKPT + k at pc (Thumb); 1 if it was one of ours
static int jaud_hit(struct frame *f, uint32_t pc, uint32_t k)
{
    int ok = 1;
    if (k >= JAUD_SITES || (pc & 4095u) != (g_jaud_site[k].off & 4095u))
        return 0;
    uint32_t h2 = guest_fetch(pc + 2u, 1, &ok);
    if (!ok || h2 != g_jaud_site[k].h2)
        return 0;
    uint32_t ph = f->r[3];
    g_jaud_hits[k]++;
    if (midi_player_call(f, ph, k, pc))
        return 1;

    // Replay the original Thumb BL pair when the daemon cannot handle the call.
    uint32_t off = (g_jaud_site[k].h1 & 0x7FFu) << 12 | (h2 & 0x7FFu) << 1;
    if (off & 0x00400000u)
        off |= 0xFF800000u;
    gr_set(f->spsr & 0x1Fu, 14, (pc + 4u) | 1u);
    f->lr = pc + 4u + off;
    g_jaud_real++;
    return 1;
}

// KNI still roots the Java reader while _addSourceStream returns. Read the
// memory-backed InputStream without moving its cursor. This never invokes
// Java or changes the real source, including for unexpected layouts.
static void midi_early_probe(uint32_t pc, uint32_t sp, uint32_t stream, uint32_t owner)
{
    int ok = 1;
    uint32_t param = gva_rd32(sp + 0x24u, &ok);
    if (!ok || !param)
        return;
    uint32_t handle = gva_rd32(param, &ok);
    uint32_t reader = handle ? gva_rd32(handle, &ok) : 0;
    uint32_t wrapper = reader ? gva_rd32(reader + 28u, &ok) : 0;
    uint32_t input = wrapper ? gva_rd32(wrapper + 4u, &ok) : 0;
    uint32_t vm = pc - 0x452D8u;
    if (!ok || !input)
        return;
    if (!midi_java_class(reader, vm + 0xEDC24u) ||
        !midi_java_class(wrapper, vm + 0xFB0E4u) ||
        !midi_java_class(input, vm + 0xF26E8u))
        return;
    uint32_t array = gva_rd32(input + 4u, &ok);
    uint32_t pos = gva_rd32(input + 8u, &ok);
    uint32_t end = gva_rd32(input + 16u, &ok);
    uint32_t len = array ? gva_rd32(array + 4u, &ok) : 0;
    if (!ok || !array || end > len || pos > end || end - pos < 14u ||
        end - pos > N70_MIDI_BYTES || end > UINT32_MAX - 8u || array > UINT32_MAX - 8u - end)
        return;
    uint32_t va = array + 8u + pos;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++) {
        if (!g_midi[i].player || g_midi[i].closing || g_midi[i].owner != owner || g_midi[i].stream != stream)
            continue;
        midi_source(stream, owner, va, end - pos, 3u);
        midi_source(stream, owner, 0, 0, 4u);
        g_midi[i].early = g_midi[i].load;
        if (!g_midi[i].early)
            g_midi[i].length = 0;
        return;
    }
}

// Only the two exact, inline UTF-16 descriptors produced by this provider
// for the built-in decoders. Other MIME strings and descriptor forms always
// take the original lookup, including on an unreadable translation.
static int builtin_media_format(uint32_t desc)
{
    static const char *const names[] = {"audio/midi", "audio/x-wav"};
    int ok = 1;
    if ((desc & 3u) || desc > 0xffffffe0u)
        return -1;
    uint32_t n = gva_rd32(desc, &ok);
    if (!ok || (n != 10u && n != 11u))
        return -1;
    unsigned id = n - 10u;
    for (unsigned i = 0; i < n; i += 2) {
        uint32_t pair = gva_rd32(desc + 4u + 2u * i, &ok);
        if (!ok || (pair & 0xffffu) != (unsigned)names[id][i] ||
            (i + 1u < n && (pair >> 16) != (unsigned)names[id][i + 1u]))
            return -1;
    }
    return (int)id;
}

static int media_format_hit(struct frame *f, uint32_t pc, uint32_t insn)
{
    int call = insn == MEDIA_FORMAT_CALL;
    unsigned off = call ? 0x4978cu : 0x49792u;
    if ((pc & 4095u) != (off & 4095u))
        return 0;
    uint32_t vm = pc - off;
    struct gw w;
    int id = -1;
    if (g_format_page && !gwalk(pc, 0, 0, &w) &&
        gpa_host(w.pa & ~4095u) == g_format_page && midi_routing_requested())
        id = builtin_media_format(f->r[4]);
    if (call) {
        gr_set(f->spsr & 31u, 14, (pc + 4u) | 1u);
        if (id >= 0 && f->r[5] && g_format_yes[id].provider == f->r[5] &&
            g_format_yes[id].vm == vm && g_format_yes[id].ttbr == g_cp.ttbr) {
            g_format_hits++;
            f->r[0] = 1;
            f->lr = pc + 4u; // execute the original CMP
        } else {
            f->lr = vm + 0x4b528u;
        }
    } else {
        if (id >= 0 && f->r[0] == 1u && f->r[5]) {
            g_format_yes[id].provider = f->r[5];
            g_format_yes[id].vm = vm;
            g_format_yes[id].ttbr = g_cp.ttbr;
        }
        f->lr = f->spsr & (1u << 30) ? pc + 2u : vm + 0x497acu;
    }
    return 1;
}

static int midi_register_hit(struct frame *f, uint32_t pc)
{
    int ok = 1;
    if ((pc & 0xFFFu) != 0x2D8u || guest_fetch(pc + 2u, 1, &ok) != 0x0880u || !ok)
        return 0;
    uint32_t sp = gr_get(f->spsr & 0x1Fu, 13);
    uint32_t stream = gva_rd32(sp + 12u, &ok);
    if (!ok)
        return 0;
    if (midi_routing_requested()) {
        uint32_t owner = gva_rd32(sp, &ok) >> 2;
        if (ok) {
            midi_register(f->r[5] >> 2, owner, stream >> 2);
            midi_early_probe(pc, sp, stream >> 2, owner);
        }
    }
    f->r[0] = stream;          // original LDR r0, [sp, #12]
    f->lr = pc + 2u;
    return 1;
}

// SourceStreamReader._write submits a copied byte buffer to MMF. The native
// call passes the buffer in r3 and the byte count and protocol flag on stack.
static int midi_source_hit(struct frame *f, uint32_t pc)
{
    uint32_t mode = f->spsr & 0x1Fu, sp, count, flags, va = f->r[3];
    int ok = 1;

    if ((pc & 0xFFFu) != 0x94Eu || guest_fetch(pc + 2u, 1, &ok) != 0xFC01u || !ok)
        return 0;
    gr_set(mode, 14, (pc + 4u) | 1u);
    f->lr = pc + 0x3A806u;   // displaced Thumb BL, independent of VM relocation
    if (!midi_routing_requested())
        return 1;
    sp = gr_get(mode, 13);
    count = gva_rd32(sp, &ok);
    flags = gva_rd32(sp + 4u, &ok);
    if (ok)
        midi_source(f->r[2] >> 2, f->r[0] >> 2, va, count, flags);
    return 1;
}


void guest_jaudio(uint32_t m)
{
    if (m > 2u) {
        ST->res[0] = 0xFFFFFFFFu;
        logf("java audio: unsupported mode %u", m);
        return;
    }
    g_jaud_cmd = m;
    logf("java audio: %s for the next Java app", m == 2u ? "stock audio" : m ? "accelerated audio" : "OSD preference");
}

void guest_jaudio_log(void)
{
    logf("java audio: reused %u positive built-in format checks", g_format_hits);
    logf("java fast audio: realize %u dealloc %u start %u stop %u state %u prefetch %u loops %u close %u, real %u",
         g_jaud_hits[0], g_jaud_hits[1], g_jaud_hits[2], g_jaud_hits[3], g_jaud_hits[4], g_jaud_hits[5], g_jaud_hits[6],
         g_jaud_hits[7], g_jaud_real);
}

// the checks of one guest RAM page (pa = its host address + JFIX_OFF)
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
    MCR15(0, 7, 5, 0, 0);                        // ICIALLU
    MCR15(0, 7, 5, 6, 0);                        // BPIALL
    dsb();
    isb();
    if (++g_cert_n <= 8u)
        logf("cert: ValidL -> always valid at pa %08x (#%u)", h + CERT_OFF, g_cert_n);
}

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
                    logf("java: -StickyConsole -> -UseCompiler at pa %08x (#%u)", pa - JFIX_OFF + 0x28u,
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
    midi_retire_vm();
    if (midi_routing_requested() && midi_alive()) {
        midi_bus->launch_epoch++;
        dsb();
    }
    g_jaud_fresh = (uint32_t)jaud_install_on();
    MCR15(0, 7, 5, 0, 0);                   // ICIALLU
    MCR15(0, 7, 5, 6, 0);                   // BPIALL
    dsb();
    isb();
    if (++g_jfix_n <= 8u)
        logf("java: image stride fix applied at pa %08x (#%u)", pa + 6u, g_jfix_n);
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
    g_jfix_hits[1] += g_jfix_n + g_jit_patches - c;
}

// EKA1's whole-I-cache helper also runs during CLDC HotSpot's compiled-code
// publication. Recognize the VM's Thumb IMB_Range wrapper and check that this
// instance already has its launch-time stride patch. The wrapper's return
// address identifies the image even when Symbian loads it at a different VA.
static int jfix_running_vm_sync(uint32_t pc)
{
    const uint32_t wrapper_return = 0x9B899u;
    const uint32_t stride_site = 0x627A0u;
    int ok = 1;

    if (pc != 0x50012CA4u || g_jaud_fresh)
        return 0;
    uint32_t lr = gr_get(MODE_USR, 14);
    if ((lr & 0xFFFu) != (wrapper_return & 0xFFFu) || lr < wrapper_return)
        return 0;
    uint32_t vm = lr - wrapper_return;
    return gva_rd32(lr - 9u, &ok) == 0x1841B500u &&
           gva_rd32(lr - 5u, &ok) == 0xFFD6F01Cu &&
           gva_rd32(lr - 1u, &ok) == 0x4700BC01u &&
           gva_rd32(vm + stride_site, &ok) == g_jfix_old[0] &&
           gva_rd32(vm + stride_site + 4u, &ok) == JFIX_STRIDE_WORD &&
           gva_rd32(vm + stride_site + 8u, &ok) == g_jfix_old[2] &&
           gva_rd32(vm + stride_site + 12u, &ok) == g_jfix_old[3] && ok;
}

// Firmware and other callers retain the full search, including VM launch.
void jfix_all(void)
{
    uint32_t pa, c = g_jfix_n + g_jit_patches, k;

    int jit_off = jfix_opts();
    // a second pass when this one found a fresh VM (its stride fix page lies past the natives page)
    for (k = 0; k < 2u; k++) {
        g_jaud_load = g_jaud_fresh && jaud_install_on();
        g_jaud_fresh = 0;
        for (pa = PL_SDRAM_BASE + JFIX_OFF; pa < PL_SDRAM_BASE + PL_SDRAM_SIZE; pa += 0x1000u) {
            jfix_page(pa, jit_off);
        }
        g_jaud_load = 0;
        if (!g_jaud_fresh)
            break;
    }
    g_jfix_hits[2] += g_jfix_n + g_jit_patches - c;
}

static uint32_t g_jfix_last;

void guest_fix_tick(void)
{
    uint32_t pa, end, c, t0 = gt_lo();

    // once per 10 ms: mon_tick runs at every device event, far more often than that
    if (t0 - g_jfix_last < 2000000u)
        return;
    g_jfix_last = t0;
    midi_reap();
    if (g_jfix_pa < PL_SDRAM_BASE || g_jfix_pa >= PL_SDRAM_BASE + PL_SDRAM_SIZE)
        g_jfix_pa = PL_SDRAM_BASE + JFIX_OFF;
    end = g_jfix_pa + 1024u * 0x1000u;
    if (end > PL_SDRAM_BASE + PL_SDRAM_SIZE)
        end = PL_SDRAM_BASE + PL_SDRAM_SIZE;
    uint32_t osd = dev_osd();
    javaclock_sync(osd);
    int jit_off = (osd & N70C_OPT_JIT_OFF) != 0;
    c = g_jfix_n + g_jit_patches;
    for (pa = g_jfix_pa; pa < end; pa += 0x1000u)
        jfix_page(pa, jit_off);
    g_jfix_hits[0] += g_jfix_n + g_jit_patches - c;
    g_jfix_pa = pa;
    if (++g_jfix_t <= 3u)
        logt("java: stride scan of 1024 pages took %u us", (gt_lo() - t0) / 200u);
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Accelerated Java audio (OSD "J2ME audio"): the VM's MIDI and WAV players handed to the Linux helpers.
#include "../common/n70_media_type.h"
#include "../common/n70_midi_bus.h"
#include "guest.h"
#include "dev.h"

// Native player hooks retain stock handling when routing cannot take over.
enum { EXTRA_GET_TIME, EXTRA_SET_TIME, EXTRA_SET_LEVEL, EXTRA_CONTROL };        // midi_extra_hit
enum { JAUD_DEALLOC, JAUD_START, JAUD_STOP, JAUD_GETSTATE, JAUD_PREFETCH, JAUD_LOOPS, JAUD_CLOSE, JAUD_SITES };
// VM offset of each implementation call and its two halfwords (VM image at guest VA 0xF2800000 on 5.1003)
static const struct { uint32_t off; uint16_t h1, h2; } g_jaud_site[JAUD_SITES] = {
    { 0x4211Au, 0xF003u, 0xF85Bu },     // _deallocate
    { 0x421EAu, 0xF002u, 0xFEEDu },     // _start
    { 0x42462u, 0xF002u, 0xFDCBu },     // _stop
    { 0x428BAu, 0xF002u, 0xFCDBu },     // _getState
    { 0x42B3Au, 0xF002u, 0xFA95u },     // _prefetch
    { 0x42D0Cu, 0xF002u, 0xF9E0u },     // _setLoopCount
    { 0x41F7Au, 0xF003u, 0xF85Bu },     // _close
};
// other places in the VM image, as offsets
enum {
    VM_ADDED_SOURCE = 0x452D8, VM_FORMAT_ASK = 0x4978C, VM_FORMAT_CMP = 0x49792, VM_FORMAT_YES = 0x497AC,
    VM_FORMAT_KNOWN = 0x4B528, VM_HANDLES = 0x8BBB8,
    VM_CLASS_READER = 0xEDC24, VM_CLASS_INPUT = 0xF26E8, VM_CLASS_WRAPPER = 0xFB0E4, VM_CLASS_CALLBACK = 0x10C530
};
enum { PLAYER_PREFETCHED = 300, PLAYER_STARTED = 400 };     // javax.microedition.media.Player
#define ERR_NOT_READY ((uint32_t)-18)                       // KErrNotReady
static uint32_t g_jaud_np;
static uint32_t g_jaud_load;     // jfix_all is scanning the I-cache sync of a freshly loaded VM
static uint32_t g_jaud_fresh;    // a VM was loaded (the stride fix went in) while the option was on

static volatile struct n70_midi_bus *const midi_bus =
    (volatile struct n70_midi_bus *)MON_VA_OF(PL_MIDI_BUS_BASE);
static uint32_t g_midi_beat, g_midi_seen;

static int midi_alive(void)
{
    if (midi_bus->magic != N70_MIDI_MAGIC)
        return 0;
    uint32_t beat = midi_bus->heartbeat, now = dev_tenths();
    if (beat != g_midi_beat) {
        g_midi_beat = beat;
        g_midi_seen = now;
    }
    return beat && now - g_midi_seen < 2500u;
}

static int midi_routing_requested(void)
{
    return (core_osd() & N70C_OPT_JAUDIO_ACCEL) != 0;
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
static uint32_t g_format_page;

// where in their page the breakpoints stand; the format hook has a second one, on the compare
enum {
    REGISTER_AT = 0x2D8, SOURCE_AT = 0x94E, FORMAT_AT = VM_FORMAT_ASK & 0xFFF, FORMAT_RESULT_AT = VM_FORMAT_CMP & 0xFFF,
    DELETE_AT = 0xDCA, GET_TIME_AT = 0x2BA, SET_TIME_AT = 0xA64, SET_LEVEL_AT = 0x68C, CONTROL_AT = 0x71C
};
// The other places hooked: the code there (0: not looked at), and the halfword that becomes a breakpoint
static const struct { uint16_t at, code[8], put; uint8_t id; } g_jaud_hook[] = {
    // a successful _addSourceStream loads its native stream handle
    { 0x2CEu, { 0xF03A, 0xFF41, 0, 0, 0xD105, 0x9803, 0x0880, 0xE007 }, REGISTER_AT, TBKPT_REGISTER },
    // SourceStreamReader's native write, after it copied the Java array
    { 0x94Au, { 0x1C2A, 0x1C33, 0xF03A, 0xFC01, 0x9002, 0x4640 }, SOURCE_AT, TBKPT_SOURCE },
    // the MMF provider asks whether the format is known, compares the answer and goes to the player's constructor
    { 0x786u, { 0x1C04, 0x1C28, 0x1C21, 0xF001, 0xFECC, 0x2800, 0xD10B, 0x4904 }, FORMAT_AT, TBKPT_FORMAT },
    // the native player's destructor
    { 0xDC8u, { 0xB530, 0x1C04, 0x1C0D, 0x4815, 0x6060, 0x4815, 0x6020 }, DELETE_AT, TBKPT_DELETE },
    // midi_extra_hit's four
    { 0x2B8u, { 0x1C22, 0xF002, 0xFFA5, 0x1C0D }, GET_TIME_AT, TBKPT_EXTRA + EXTRA_GET_TIME },
    { 0xA62u, { 0x1C23, 0xF002, 0xFB88, 0x1C0D }, SET_TIME_AT, TBKPT_EXTRA + EXTRA_SET_TIME },
    { 0x68Au, { 0x1C23, 0xF001, 0xFF56, 0x1C04 }, SET_LEVEL_AT, TBKPT_EXTRA + EXTRA_SET_LEVEL },
    { 0x718u, { 0xF002, 0xFE1A, 0x1C04, 0x1C30 }, CONTROL_AT, TBKPT_EXTRA + EXTRA_CONTROL },
};

static uint32_t jaud_hooks(uint32_t h)
{
    uint32_t i, k, n = 0;

    for (i = 0; i < sizeof g_jaud_hook / sizeof g_jaud_hook[0]; i++) {
        for (k = 0; k < 8u; k++)
            if (g_jaud_hook[i].code[k] && jaud_hw(h, g_jaud_hook[i].at + 2u * k) != g_jaud_hook[i].code[k])
                break;
        if (k < 8u)
            continue;
        jaud_put(h, g_jaud_hook[i].put, TBKPT(g_jaud_hook[i].id));
        if (g_jaud_hook[i].id == TBKPT_FORMAT) {
            g_format_page = h;
            jaud_put(h, FORMAT_RESULT_AT, TBKPT(TBKPT_FORMAT_RESULT));
        }
        n++;
    }
    return n;
}

// One guest RAM page (host address h) of a freshly loaded VM: install the hooks whose code it holds.
void jaud_page(uint32_t h)
{
    uint32_t k, n = 0, want = 0, done = 0;

    if (!g_jaud_load)
        return;
    if (midi_routing_requested())
        n = jaud_hooks(h);
    for (k = 0; k < JAUD_SITES; k++) {
        uint32_t o = g_jaud_site[k].off & 0xFFFu;

        if (jaud_hw(h, o + 2u) != g_jaud_site[k].h2)
            continue;
        if (jaud_hw(h, o) == g_jaud_site[k].h1)
            want |= 1u << k;
        else if (jaud_hw(h, o) == TBKPT(TBKPT_PLAYER + k))
            done |= 1u << k;
    }
    // every site of the page in its original form (the natives at VM+0x42000 are one set, _close is alone)
    if (!done && (want == (1u << JAUD_CLOSE) - 1u || want == 1u << JAUD_CLOSE)) {
        for (k = 0; k < JAUD_SITES; k++)
            if (want >> k & 1u) {
                jaud_put(h, g_jaud_site[k].off & 0xFFFu, TBKPT(TBKPT_PLAYER + k));
                n++;
            }
    }
    if (!n)
        return;
    icache_drop();
    if (++g_jaud_np <= 32u)
        mlog("java: audio patches (%u) at pa %08x", n, h);
}

static struct {
    uint32_t player, stream, owner, length, generation;
    int32_t loops, seek;
    uint32_t control;
    int16_t volume;
    uint32_t pending, desired;
    uint8_t load, routed, stock, closing, media, early, prefetched;
} g_midi[N70_MIDI_SLOTS];
static uint32_t g_midi_generation, g_midi_fallbacks;
static uint32_t g_midi_vm;          // an address in the code of the VM that made the players, 0: none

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

// Closed players whose slot Linux has let go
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

static void midi_release(unsigned i)
{
    if (!g_midi[i].load || !midi_alive()) {
        g_midi[i].player = 0;
        return;
    }
    g_midi[i].closing = 2;
    midi_reap();
}

// The offload follows a single Java app: its slots go with its VM.
static void midi_retire_vm(void)
{
    g_midi_vm = 0;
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
        mlog("java MIDI: retired %u prior VM players", retired);
    midi_reap();
}

// Every 10 ms. An app that crashed deletes no players: they go when the phone unloads its VM, or would play on.
void midi_tick(void)
{
    struct gw w;

    if (g_midi_vm) {
        gwalk(g_midi_vm, 0, 0, &w);
        if (!(w.l2 & 3u))
            midi_retire_vm();
    }
    midi_reap();
}

// a VM was just loaded: its audio code is looked for in the next search
void jaud_new_vm(void)
{
    midi_retire_vm();
    if (midi_routing_requested() && midi_alive()) {
        midi_bus->launch_epoch++;
        dsb();
    }
    g_jaud_fresh = (uint32_t)jaud_install_on();
}

// a search of all guest RAM starts (1) or ends (0; 1: it found a VM, search again)
int jaud_scan(int start)
{
    if (start) {
        g_jaud_load = g_jaud_fresh && jaud_install_on();
        g_jaud_fresh = 0;
        return 0;
    }
    g_jaud_load = 0;
    return (int)g_jaud_fresh;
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
    uint32_t table_va = gva_rd32(vm + VM_HANDLES, &ok);
    uint32_t table = ok && table_va ? gva_rd32(table_va, &ok) : 0;
    if (!ok || (handle & 3u) != 2u || !table || handle > 0x10000u)
        return 0;
    uint32_t oop = gva_rd32(table + 8u + (handle & ~3u), &ok) & ~3u;
    if (!ok || !midi_java_class(oop, vm + VM_CLASS_CALLBACK) ||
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
        midi_release(i);
        return 0;
    }
    if (op == JAUD_LOOPS) {
        int ok = 1;
        int32_t loops = (int32_t)gva_rd32(gr_get(f->spsr & PSR_MODE, 13), &ok);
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
        uint32_t start = dev_tenths();
        if (!ready) {
            do {
                ready = report->generation == g_midi[i].generation && report->state == MIDI_READY;
            } while (!ready &&
                     !(report->generation == g_midi[i].generation && report->state == MIDI_FAILED) &&
                     dev_tenths() - start < 100u);
        }
        if (!ready || !midi_finish_prefetch(pc - g_jaud_site[op].off, ph, g_midi[i].owner)) {
            mlog("java early audio: stock prefetch %08x ready %u, %u/10 ms, queue %u, report %u/%u",
                 ph, ready, dev_tenths() - start, midi_bus->produced - midi_bus->consumed,
                 report->generation, report->state);
            return 0;
        }
        g_midi[i].prefetched = 1;
        logt("java early audio: skipped stock prefetch for player %08x, ready in %u/10 ms", ph, dev_tenths() - start);
        break;
    case JAUD_START:
        if ((!g_midi[i].routed && ((!g_midi[i].prefetched && !midi_routing_requested()) || !ready)) ||
            !midi_start(i)) {
            if (midi_routing_requested() && g_midi_fallbacks++ < 16u)
                mlog("java audio: stock start %08x (queued %u, state %u)", ph, g_midi[i].load, report->state);
            if (g_midi[i].prefetched || g_midi[i].routed) {
                result = ERR_NOT_READY;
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
        g_midi[i].desired = PLAYER_STARTED;
        break;
    case JAUD_STOP:
        if (!g_midi[i].routed)
            return 0;
        if (!midi_send(i, MIDI_STOP, 0)) {
            result = ERR_NOT_READY;
            break;
        }
        g_midi[i].pending = midi_bus->produced;
        g_midi[i].desired = PLAYER_PREFETCHED;
        break;
    case JAUD_GETSTATE:
        if (!g_midi[i].routed) {
            if (!g_midi[i].prefetched)
                return 0;
            result = PLAYER_PREFETCHED;
            break;
        }
        result = PLAYER_PREFETCHED;
        if (alive && report->generation == g_midi[i].generation) {
            if ((int32_t)(g_midi[i].pending - midi_bus->consumed) > 0)
                result = g_midi[i].desired;
            else if (report->state == MIDI_STARTED)
                result = PLAYER_STARTED;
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

int midi_extra_hit(struct frame *f, uint32_t pc, uint32_t op)
{
    const struct {
        uint16_t at, next;
        uint32_t displacement;
    } sites[] = {
        {GET_TIME_AT, 0xFFA5u, 0x2F4Eu},  // _getMediaTime
        {SET_TIME_AT, 0xFB88u, 0x2714u},  // _setMediaTime
        {SET_LEVEL_AT, 0xFF56u, 0x1EB0u}, // VolumeControl._setLevel
        {CONTROL_AT, 0x1C30u, 0}             // after _getControlHandle
    };
    int ok = 1;
    if (op >= sizeof sites / sizeof sites[0] || (pc & 0xFFFu) != sites[op].at ||
        guest_fetch(pc + 2u, 1, &ok) != sites[op].next || !ok)
        return 0;
    unsigned i = 0;
    uint32_t id = op == EXTRA_CONTROL ? f->r[4] : f->r[3];
    for (; i < N70_MIDI_SLOTS; i++) {
        if (!id || !g_midi[i].player || g_midi[i].closing)
            continue;
        if (id == (op == EXTRA_SET_LEVEL ? g_midi[i].control : g_midi[i].player))
            break;
    }

    uint32_t mode = f->spsr & PSR_MODE;
    if (op == EXTRA_CONTROL) {
        if (i < N70_MIDI_SLOTS && f->r[0] && !(f->r[0] & 0x80000000u))
            g_midi[i].control = f->r[0];
        f->r[4] = f->r[0];  // original ADDS r4,r0,#0 (flags dead)
        f->lr = pc + 2u;
        return 1;
    }
    if (i < N70_MIDI_SLOTS && !g_midi[i].stock) {
        uint32_t sp = gr_get(mode, 13);
        if (op == EXTRA_SET_LEVEL) {
            int32_t level = (int32_t)gva_rd32(sp, &ok);
            if (ok && level >= 0 && level <= 100) {
                g_midi[i].volume = (int16_t)level;
                if (g_midi[i].routed)
                    midi_send(i, MIDI_VOLUME, level);
            }
        } else if (op == EXTRA_SET_TIME) {
            uint32_t lo = gva_rd32(sp, &ok), hi = gva_rd32(sp + 4u, &ok);
            // Cached MMAPI players rewind before replay. A host-prefetched player has no
            // prepared Symbian controller to rewind.
            if (ok && ((!lo && !hi) || (hi & 0x80000000u)) &&
                (g_midi[i].prefetched || g_midi[i].routed)) {
                int accepted = g_midi[i].routed ? midi_send(i, MIDI_SEEK, 0) : midi_alive();
                if (accepted)
                    g_midi[i].seek = 0;  // queued with START when the player first routes
                f->r[0] = accepted ? 0u : ERR_NOT_READY;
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

// the phone deletes a native player: at the end of an app that never closed its own
int midi_delete_hit(struct frame *f, uint32_t pc)
{
    int ok = 1;

    if ((pc & 0xFFFu) != DELETE_AT || guest_fetch(pc + 2u, 1, &ok) != 0x1C0Du || !ok)
        return 0;
    for (unsigned i = 0; i < N70_MIDI_SLOTS; i++)
        if (g_midi[i].player && g_midi[i].player == f->r[0] >> 2 && !g_midi[i].closing)
            midi_release(i);
    f->r[4] = f->r[0];      // original ADDS r4,r0,#0 (flags dead)
    f->lr = pc + 2u;
    return 1;
}

// the breakpoint of native player call k at pc; 1 if it was one of ours
int jaud_hit(struct frame *f, uint32_t pc, uint32_t k)
{
    int ok = 1;
    if (k >= JAUD_SITES || (pc & 4095u) != (g_jaud_site[k].off & 4095u))
        return 0;
    uint32_t h2 = guest_fetch(pc + 2u, 1, &ok);
    if (!ok || h2 != g_jaud_site[k].h2)
        return 0;
    uint32_t ph = f->r[3];
    if (midi_player_call(f, ph, k, pc))
        return 1;

    // Replay the original Thumb BL pair when the daemon cannot handle the call.
    uint32_t off = (g_jaud_site[k].h1 & 0x7FFu) << 12 | (h2 & 0x7FFu) << 1;
    if (off & 0x00400000u)
        off |= 0xFF800000u;
    gr_set(f->spsr & PSR_MODE, 14, (pc + 4u) | 1u);
    f->lr = pc + 4u + off;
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
    uint32_t vm = pc - VM_ADDED_SOURCE;
    if (!ok || !input)
        return;
    if (!midi_java_class(reader, vm + VM_CLASS_READER) ||
        !midi_java_class(wrapper, vm + VM_CLASS_WRAPPER) ||
        !midi_java_class(input, vm + VM_CLASS_INPUT))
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
    if ((desc & 3u) || desc > 0xFFFFFFE0u)
        return -1;
    uint32_t n = gva_rd32(desc, &ok);
    if (!ok || (n != 10u && n != 11u))
        return -1;
    unsigned id = n - 10u;
    for (unsigned i = 0; i < n; i += 2) {
        uint32_t pair = gva_rd32(desc + 4u + 2u * i, &ok);
        if (!ok || (pair & 0xFFFFu) != (unsigned)names[id][i] ||
            (i + 1u < n && (pair >> 16) != (unsigned)names[id][i + 1u]))
            return -1;
    }
    return (int)id;
}

int media_format_hit(struct frame *f, uint32_t pc, int call)
{
    unsigned off = call ? VM_FORMAT_ASK : VM_FORMAT_CMP;
    if ((pc & 4095u) != (off & 4095u))
        return 0;
    uint32_t vm = pc - off;
    struct gw w;
    int id = -1;
    if (g_format_page && !gwalk(pc, 0, 0, &w) &&
        gpa_host(w.pa & ~4095u) == g_format_page && midi_routing_requested())
        id = builtin_media_format(f->r[4]);
    if (call) {
        gr_set(f->spsr & PSR_MODE, 14, (pc + 4u) | 1u);
        if (id >= 0 && f->r[5] && g_format_yes[id].provider == f->r[5] &&
            g_format_yes[id].vm == vm && g_format_yes[id].ttbr == g_cp.ttbr) {
            f->r[0] = 1;
            f->lr = pc + 4u; // execute the original CMP
        } else {
            f->lr = vm + VM_FORMAT_KNOWN;
        }
    } else {
        if (id >= 0 && f->r[0] == 1u && f->r[5]) {
            g_format_yes[id].provider = f->r[5];
            g_format_yes[id].vm = vm;
            g_format_yes[id].ttbr = g_cp.ttbr;
        }
        f->lr = f->spsr & PSR_Z ? pc + 2u : vm + VM_FORMAT_YES;
    }
    return 1;
}

int midi_register_hit(struct frame *f, uint32_t pc)
{
    int ok = 1;
    if ((pc & 0xFFFu) != REGISTER_AT || guest_fetch(pc + 2u, 1, &ok) != 0x0880u || !ok)
        return 0;
    uint32_t sp = gr_get(f->spsr & PSR_MODE, 13);
    uint32_t stream = gva_rd32(sp + 12u, &ok);
    if (!ok)
        return 0;
    if (midi_routing_requested()) {
        uint32_t owner = gva_rd32(sp, &ok) >> 2;
        if (ok) {
            g_midi_vm = pc;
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
int midi_source_hit(struct frame *f, uint32_t pc)
{
    uint32_t mode = f->spsr & PSR_MODE, sp, count, flags, va = f->r[3];
    int ok = 1;

    if ((pc & 0xFFFu) != SOURCE_AT || guest_fetch(pc + 2u, 1, &ok) != 0xFC01u || !ok)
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

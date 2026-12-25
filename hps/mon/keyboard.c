// SPDX-License-Identifier: GPL-3.0-or-later
// The USB keyboard and the power key, fed into the phone's keypad driver.
#include "guest.h"

// On RM-84 v5.1003 the OMAP keypad driver's deferred handler calls its scan
// function after all four columns have been read. Drain the second keyboard
// after that scan, in the same guest kernel context as the physical key transitions.
// places in the phone's kernel, and the window server's entry for a key event
#define SCAN_CALL        0x50085E28u  // the deferred handler's call of its scan function
#define KEYPAD_SCAN      0x50085E7Cu
#define RAW_EVENT_SET    0x50086DE0u  // TRawEvent::Set
#define ADD_EVENT        0x50086D20u  // Kern::AddEvent
#define KBD_WS_KEY       0x505D21FCu
#define WS_RAW_ORIG      0xB5F0u      // the instruction at KBD_WS_RAW
#define KBD_TEXT_TAG     0x004E0000u
#define KBD_EXTENDED     0x00200000u  // EModifierKeyboardExtend
#define KBD_MAILBOX      ((volatile struct n70_keyboard *)MON_VA_OF(PL_KEYBOARD_BASE))
#define POWER_SCAN       0xA6u        // EStdKeyDevice2: the power key on S60
enum { RAW_KEY_DOWN = 3, RAW_KEY_UP = 4 };      // TRawEvent types
int g_kbd_installed;
static unsigned g_kbd_drained;
static int g_power_down, g_power_sent;  // the power key as last asked for, and as the phone last saw it

static int keyboard_text(void) { return KBD_MAILBOX->write != KBD_MAILBOX->read; }

int guest_keyboard_pending(void)
{
    return g_kbd_installed && (g_power_down != g_power_sent || keyboard_text());
}

// The power key isn't in the keypad's matrix, so it takes the USB keyboard's way into the raw event queue.
int guest_power_key(int down)
{
    if (!g_kbd_installed)
        return 0;
    g_power_down = down;
    return 1;
}

// The next event for the phone: its scan code (0: none), and its type in *type
uint32_t keyboard_pop(uint32_t *type)
{
    // Leave room in the Symbian raw event queue for the physical keypad.
    if (g_kbd_drained == 8 || !guest_keyboard_pending()) {
        g_kbd_drained = 0;
        return 0;
    }
    if (g_power_down != g_power_sent) {
        g_power_sent = g_power_down;
        g_kbd_drained++;
        *type = g_power_sent ? RAW_KEY_DOWN : RAW_KEY_UP;
        return POWER_SCAN;
    }
    *type = RAW_KEY_DOWN;
    uint32_t read = KBD_MAILBOX->read;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint32_t character = KBD_MAILBOX->characters[read % N70_KEYBOARD_SLOTS];
    __atomic_thread_fence(__ATOMIC_RELEASE);
    KBD_MAILBOX->read = read + 1u;
    g_kbd_drained++;
    return KBD_TEXT_TAG | (character & 0xFFFFu);
}

static uint32_t keyboard_branch(uint32_t pc, uint32_t target, int link)
{
    return (link ? 0xEB000000u : 0xEA000000u) | ((target - pc - 8u) >> 2 & 0xFFFFFFu);
}

void keyboard_install(uint8_t *rom)
{
    uint32_t *site = (uint32_t *)(rom + (SCAN_CALL - ROM_VA));
    uint32_t *out = (uint32_t *)(rom + (KBD_DRAIN_VA - ROM_VA));
    uint16_t *ws = (uint16_t *)(rom + (KBD_WS_RAW - ROM_VA));
    const uint16_t *key = (const uint16_t *)(rom + (KBD_WS_KEY - ROM_VA));
    const uint32_t code[] = {
        0xE92D4010u, // push {r4,lr}
        0xE24DD010u, // sub sp, sp, #16 (TRawEvent)
        // The keypad's own events first: the wake key's down event would end the repeat of a key sent before it
        keyboard_branch(KBD_DRAIN_VA + 8u, KEYPAD_SCAN, 1),
        BKPT(BKPT_KEYBOARD), // next: r0 the scan code, r1 the event type
        0xE3500000u, // cmp r0, #0
        0x0A000005u, // beq done
        0xE1A02000u, // mov r2, r0
        0xE1A0000Du, // mov r0, sp
        keyboard_branch(KBD_DRAIN_VA + 0x20u, RAW_EVENT_SET, 1),
        0xE1A0000Du, // mov r0, sp
        keyboard_branch(KBD_DRAIN_VA + 0x28u, ADD_EVENT, 1),
        keyboard_branch(KBD_DRAIN_VA + 0x2Cu, KBD_DRAIN_VA + 0xCu, 0), // b next
        0xE28DD010u, // done: add sp, sp, #16
        0xE8BD8010u, // pop {r4,pc}
    };
    if (site[-1] != 0xE1A00004u || site[0] != keyboard_branch(SCAN_CALL, KEYPAD_SCAN, 1) ||
        site[1] != 0xE5943050u || ws[0] != WS_RAW_ORIG || ws[1] != 0xB087u ||
        key[0] != 0xB510u || key[1] != 0xB085u)
        return;
    for (unsigned i = 0; i < sizeof code / sizeof code[0]; i++)
        if (out[i] != 0xFFFFFFFFu)
            return;
    for (unsigned i = 0; i < sizeof code / sizeof code[0]; i++)
        out[i] = code[i];
    *site = keyboard_branch(SCAN_CALL, KBD_DRAIN_VA, 1);
    *ws = TBKPT(TBKPT_KEYBOARD);
    g_kbd_installed = 1;
    g_power_down = g_power_sent = 0;
    KBD_MAILBOX->read = KBD_MAILBOX->write;     // write is Main's
    __atomic_thread_fence(__ATOMIC_RELEASE);
    KBD_MAILBOX->ready = N70_KEYBOARD_READY;
    mlog("keyboard: installed native event path");
}

uint32_t keyboard_ws(struct frame *f)
{
    uint32_t va = f->r[0], host[4], value;
    int ok = 1;

    if (gva_rd32(va, &ok) == 3u && ok) {
        value = gva_rd32(va + 8u, &ok);
        if (ok && (value & 0xFFFF0000u) == KBD_TEXT_TAG) {
            // Convert the private event into a TKeyEvent. Use the same Window
            // Server entry as SimulateKeyEvent, after handset scan translation.
            for (unsigned i = 0; i < 4; i++) {
                struct gw walk;
                if (gwalk(va + 4u * i, 1, 1, &walk) ||
                    (host[i] = gpa_host(walk.pa)) == G_NONE)
                    return emulate_insn(KBD_WS_RAW, 1, WS_RAW_ORIG, 0);
            }
            *(volatile uint32_t *)MON_VA_OF(host[0]) = value & 0xFFFFu;
            *(volatile uint32_t *)MON_VA_OF(host[1]) = 0;  // no handset scan code
            // Tell the phone's FEP that these are full keyboard characters.
            // In particular, the row of digits must bypass multi-tap.
            *(volatile uint32_t *)MON_VA_OF(host[2]) = KBD_EXTENDED;
            *(volatile uint32_t *)MON_VA_OF(host[3]) = 0;  // no firmware repeat
            f->lr = KBD_WS_KEY;
            return 0;
        }
    }
    return emulate_insn(KBD_WS_RAW, 1, WS_RAW_ORIG, 0);
}

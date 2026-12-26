// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's three UARTs: what it sends goes to the log by lines, and n70ctl can send to the first.
#include "mon.h"
#include "dev.h"

enum { UART_DATA = 0x00, UART_LCR = 0x0C, UART_LSR = 0x14 };
#define LCR_DLAB        0x80u           // the data register is the baud rate divider
#define LSR_RX_READY    1u
#define LSR_TX_EMPTY    0x60u
#define UART_N          3u
#define RX_GAP          64u             // LSR polls before the next received byte (pacing)
#define PROMPT_POLLS    200u            // LSR polls without output: the guest waits for input, so show its prompt

struct uart {
    uint32_t lcr;
    char line[128];
    uint32_t n;
    char tail[16];          // last characters sent, for the held inputs
    char rx[64];
    uint32_t rx_r, rx_w, gap;
    uint32_t idle;          // LSR polls since the last character sent
};

// UART1 inputs queued once the output ends with a trigger, in order:
// the EKA1 debug monitor's password, then 'f' (fault info) at its prompt
static const char *const g_held[][2] = { { "Password: ", "replacement\r" }, { "\n.", "f\r" } };
static uint32_t g_held_n;

static const uint32_t g_uart_base[UART_N] = { 0xFFFB0000u, 0xFFFB0800u, 0xFFFB9800u };
static struct uart g_uart[UART_N];

static uint32_t length(const char *s)
{
    uint32_t n = 0;

    while (s[n])
        n++;
    return n;
}

static int ends_with(const char *tail, const char *s)
{
    uint32_t n = length(s), k;

    for (k = 0; k < n; k++)
        if (tail[16u - n + k] != s[k])
            return 0;
    return 1;
}

static void uart_input(uint32_t i, const char *s, uint32_t n)
{
    struct uart *u = &g_uart[i];

    while (n-- && u->rx_w - u->rx_r < sizeof u->rx)
        u->rx[u->rx_w++ % sizeof u->rx] = *s++;
}

static void log_line(uint32_t i)
{
    struct uart *u = &g_uart[i];

    u->line[u->n] = 0;
    mlog("uart%u: %s", i + 1u, u->line);
    u->n = 0;
}

static void uart_tx(uint32_t i, uint32_t c)
{
    struct uart *u = &g_uart[i];
    const char *s;
    uint32_t k;

    u->idle = 0;
    for (k = 0; k < 15u; k++)
        u->tail[k] = u->tail[k + 1u];
    u->tail[15] = (char)c;
    if (i == 0 && g_held_n < sizeof g_held / sizeof g_held[0] && ends_with(u->tail, g_held[g_held_n][0])) {
        s = g_held[g_held_n++][1];
        uart_input(0, s, length(s));
    }
    if (c == '\r')
        return;
    if (c != '\n' && u->n < sizeof u->line - 1u)
        u->line[u->n++] = (char)c;
    if (c == '\n' || u->n >= sizeof u->line - 1u)
        log_line(i);
}

// the UART at pa, UART_N: none
static uint32_t uart_at(uint32_t pa)
{
    uint32_t i;

    for (i = 0; i < UART_N && pa - g_uart_base[i] >= 0x400u; i++)
        ;
    return i;
}

int uart_owns(uint32_t pa)
{
    return uart_at(pa) < UART_N;
}

uint32_t uart_read(uint32_t pa, int *hit)
{
    uint32_t i = uart_at(pa), off = pa - g_uart_base[i];
    struct uart *u = &g_uart[i];

    if (off == UART_DATA && !(u->lcr & LCR_DLAB)) {
        if (u->rx_r == u->rx_w || u->gap)
            return 0;
        u->gap = RX_GAP;
        return (uint8_t)u->rx[u->rx_r++ % sizeof u->rx];
    }
    if (off == UART_LCR)
        return u->lcr;
    if (off == UART_LSR) {
        if (++u->idle == PROMPT_POLLS && u->n)
            log_line(i);
        if (u->gap)
            u->gap--;
        return LSR_TX_EMPTY | (u->rx_r != u->rx_w && !u->gap ? LSR_RX_READY : 0u);
    }
    *hit = 0;
    return 0;
}

void uart_write(uint32_t pa, uint32_t v)
{
    uint32_t i = uart_at(pa), off = pa - g_uart_base[i];

    if (off == UART_DATA && !(g_uart[i].lcr & LCR_DLAB))
        uart_tx(i, v & 0xFFu);
    else if (off == UART_LCR)
        g_uart[i].lcr = v & 0xFFu;
}

void uart_reset(void)
{
    memset(g_uart, 0, sizeof g_uart);
    g_held_n = 0;
}

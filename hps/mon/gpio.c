// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's four GPIO banks.
#include "mon.h"
#include "dev.h"
#include "ssi.h"

enum { GPIO_SYSSTATUS = 0x14, GPIO_IRQSTATUS = 0x18, GPIO_IRQENABLE = 0x1C, GPIO_WAKE = 0x28, GPIO_DATAIN = 0x2C,
       GPIO_DATAOUT = 0x30, GPIO_DIRECTION = 0x34, GPIO_EDGE1 = 0x38, GPIO_EDGE2 = 0x3C,
       GPIO_CLEAR_IRQENABLE = 0x9C, GPIO_CLEAR_WAKE = 0xA8, GPIO_CLEAR_DATAOUT = 0xB0,
       GPIO_SET_IRQENABLE = 0xDC, GPIO_SET_WAKE = 0xE8, GPIO_SET_DATAOUT = 0xF0 };
#define GPIO_N      4u
#define PINS        0xFFFFu

struct gpio {
    uint32_t irqst, irqen, wake, dout, dir, edge1, edge2, inputs;
};

static const uint32_t g_gpio_base[GPIO_N] = { 0xFFFBE400u, 0xFFFBEC00u, 0xFFFBB400u, 0xFFFBBC00u };
static const uint32_t g_gpio_line[GPIO_N] = { 14, 32 + 40, 32 + 41, 32 + 48 };
static struct gpio g_gpio[GPIO_N];

// the bank at pa, GPIO_N: none
static uint32_t bank_at(uint32_t pa)
{
    uint32_t i;

    for (i = 0; i < GPIO_N && pa - g_gpio_base[i] >= 0x100u; i++)
        ;
    return i;
}

int gpio_owns(uint32_t pa)
{
    return bank_at(pa) < GPIO_N;
}

uint32_t gpio_read(uint32_t pa, int *hit)
{
    uint32_t i = bank_at(pa);
    struct gpio *g = &g_gpio[i];

    switch (pa - g_gpio_base[i]) {
    case GPIO_SYSSTATUS: return 1;          // reset done
    case GPIO_IRQSTATUS: return g->irqst;
    case GPIO_IRQENABLE: return g->irqen;
    case GPIO_WAKE: return g->wake;
    case GPIO_DATAIN: return (g->inputs & g->dir) | (g->dout & ~g->dir & PINS);
    case GPIO_DATAOUT: return g->dout;
    case GPIO_DIRECTION: return g->dir;
    case GPIO_EDGE1: return g->edge1;
    case GPIO_EDGE2: return g->edge2;
    }
    *hit = 0;
    return 0;
}

void gpio_write(uint32_t pa, uint32_t v)
{
    uint32_t i = bank_at(pa);
    struct gpio *g = &g_gpio[i];
    uint32_t old = g->dout;

    switch (pa - g_gpio_base[i]) {
    case GPIO_IRQSTATUS: g->irqst &= ~v; break;
    case GPIO_IRQENABLE: g->irqen = v & PINS; break;
    case GPIO_WAKE: g->wake = v & PINS; break;
    case GPIO_DATAOUT: g->dout = v & PINS; break;
    case GPIO_DIRECTION: g->dir = v & PINS; break;
    case GPIO_EDGE1: g->edge1 = v & PINS; break;
    case GPIO_EDGE2: g->edge2 = v & PINS; break;
    case GPIO_CLEAR_IRQENABLE: g->irqen &= ~v; break;
    case GPIO_SET_IRQENABLE: g->irqen |= v & PINS; break;
    case GPIO_CLEAR_WAKE: g->wake &= ~v; break;
    case GPIO_SET_WAKE: g->wake |= v & PINS; break;
    case GPIO_CLEAR_DATAOUT: g->dout &= ~v; break;
    case GPIO_SET_DATAOUT: g->dout = (g->dout | v) & PINS; break;
    }
    if (g->dout != old)
        ssi_gpio(i, old, g->dout);
}

// a pin driven from outside the chip
void gpio_input(uint32_t bank, uint32_t pin, int value)
{
    struct gpio *g = &g_gpio[bank];
    uint32_t old = g->inputs >> pin & 1u, edge;

    value = value ? 1 : 0;
    g->inputs = (g->inputs & ~(1u << pin)) | (uint32_t)value << pin;
    if (old == (uint32_t)value || !(g->dir >> pin & 1u))
        return;
    edge = (pin < 8 ? g->edge1 : g->edge2) >> ((pin & 7u) * 2u) & 3u;
    if (edge & (value ? 2u : 1u))
        g->irqst |= 1u << pin;
}

void gpio_levels(uint32_t *m)
{
    uint32_t i;

    for (i = 0; i < GPIO_N; i++)
        if (g_gpio[i].irqst & g_gpio[i].irqen)
            level_set(m, g_gpio_line[i]);
}

void gpio_reset(void)
{
    uint32_t i;

    memset(g_gpio, 0, sizeof g_gpio);
    for (i = 0; i < GPIO_N; i++)
        g_gpio[i].dir = PINS;
}

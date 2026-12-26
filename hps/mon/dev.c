// SPDX-License-Identifier: GPL-3.0-or-later
// The OMAP1710's devices together: which model answers an address, and what all of them do in turn.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "ssi.h"

#define SOSSI_BASE      0xFFFBAC00u
#define LCD_DMA_BASE    0xFFFEE3C0u
#define LCD_DMA_SIZE    0x40u

// *hit = 0 if no model answers: the store's last written value is used
uint32_t dev_read(uint32_t pa, unsigned size, int *hit)
{
    *hit = 1;
    if (core_page(pa))
        return core_read(pa, size);
    if (timer_owns(pa))
        return timer_read(pa, hit);
    if (gpio_owns(pa))
        return gpio_read(pa, hit);
    if (uart_owns(pa))
        return uart_read(pa, hit);
    if (pa - SOSSI_BASE < 0x100u)
        return lcd_sossi_read(pa - SOSSI_BASE, hit);
    if (pa - LCD_DMA_BASE < LCD_DMA_SIZE)
        return lcd_dma_read(pa - LCD_DMA_BASE, size, hit);
    if (mmc_owns(pa))
        return mmc_read(pa, size, hit);
    if (pa - SSI_BASE < SSI_SIZE)
        return ssi_read(pa - SSI_BASE);
    return dsp_read(pa, hit);
}

void dev_write(uint32_t pa, unsigned size, uint32_t v)
{
    if (core_page(pa))
        core_write(pa, size, v);
    else if (timer_owns(pa))
        timer_write(pa, v);
    else if (gpio_owns(pa))
        gpio_write(pa, v);
    else if (uart_owns(pa))
        uart_write(pa, v);
    else if (pa - SOSSI_BASE < 0x100u)
        lcd_sossi_write(pa - SOSSI_BASE, size, v);
    else if (pa - LCD_DMA_BASE < LCD_DMA_SIZE)
        lcd_dma_write(pa - LCD_DMA_BASE, size, v);
    else if (mmc_owns(pa))
        mmc_write(pa, size, v);
    else if (pa - SSI_BASE < SSI_SIZE)
        ssi_write(pa - SSI_BASE, v);
    else
        dsp_write(pa, v);
}

void dev_levels(uint32_t *m)
{
    timer_levels(m);
    gpio_levels(m);
    lcd_levels(m);
    ssi_levels(m);
    dsp_levels(m);
    mmc_levels(m);
}

void dev_tick(uint32_t n)
{
    ssi_tick(n);
    dsp_tick(n);
    mmc_tick();
}

uint64_t dev_next(void)
{
    uint64_t next = ssi_next(), x = dsp_next();

    if (x < next)
        next = x;
    x = mmc_next();
    return x < next ? x : next;
}

void dev_reset(void)
{
    core_start();
    ic_reset();
    gpio_reset();
    uart_reset();
    lcd_reset();
    present_reset();
    timer_reset();
    ssi_reset();
    mmc_reset();
    dsp_reset();
}

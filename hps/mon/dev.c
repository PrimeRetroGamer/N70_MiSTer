// SPDX-License-Identifier: GPL-3.0-or-later
// The OMAP1710's devices together: which model answers an address, and what all of them do in turn.
#include "mon.h"
#include "dev.h"
#include "dsp.h"
#include "ssi.h"

#define SOSSI_BASE      0xFFFBAC00u
#define LCD_DMA_BASE    0xFFFEE3C0u
#define LCD_DMA_SIZE    0x40u
#define NAND_BASE       (NANDC_PAGE + 0xC00u)

// *hit = 0 if no model answers: the store's last written value is used
uint32_t dev_read(uint32_t pa, unsigned size, int *hit)
{
    *hit = 1;
    if (pa - IH1_BASE < 0x100u)
        return ic_read(0, pa - IH1_BASE, hit);
    if (pa - IH2_BASE < 0x400u)
        return ic_read(1 + (int)((pa - IH2_BASE) >> 8), (pa - IH2_BASE) & 0xFFu, hit);
    if (timer_owns(pa) && (pa & ~0xFFFu) != TIMER_PAGE)
        return timer_read(pa, hit);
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
    if (pa - KEYPAD_BASE < 0x100u)
        return keypad_read(pa - KEYPAD_BASE, hit);
    if (pa - NAND_BASE < 0x100u)
        return nand_read(pa - NAND_BASE, size, hit);
    if (mmc_owns(pa))
        return mmc_read(pa, size, hit);
    if (pa - SSI_BASE < SSI_SIZE)
        return ssi_read(pa - SSI_BASE);
    return dsp_read(pa, hit);
}

void dev_write(uint32_t pa, unsigned size, uint32_t v)
{
    if (pa - IH1_BASE < 0x100u)
        ic_write(0, pa - IH1_BASE, v);
    else if (pa - IH2_BASE < 0x400u)
        ic_write(1 + (int)((pa - IH2_BASE) >> 8), (pa - IH2_BASE) & 0xFFu, v);
    else if (timer_owns(pa) && (pa & ~0xFFFu) != TIMER_PAGE)
        timer_write(pa, v);
    else if (core_page(pa))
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
    else if (pa - KEYPAD_BASE < 0x100u)
        keypad_write(pa - KEYPAD_BASE, v);
    else if (pa - NAND_BASE < 0x100u)
        nand_write(pa - NAND_BASE, size, v);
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
    memset(&g_core, 0, sizeof g_core);      // guest boot hands the devices over again (core_take)
    ic_reset();
    gpio_reset();
    uart_reset();
    keypad_reset();
    lcd_reset();
    present_reset();
    timer_reset();
    nand_reset();
    ssi_reset();
    mmc_reset();
    dsp_reset();
}

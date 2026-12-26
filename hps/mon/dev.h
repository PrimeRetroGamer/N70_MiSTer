// SPDX-License-Identifier: GPL-3.0-or-later
// The device models behind the phone's registers. xx_read answers a register, or clears *hit to leave it to the store
// (io.c), xx_write sees a write the store already has. xx_levels sets the interrupt lines that are high in
// m[line >> 5]: m[0] is IH1, m[1-4] IH2's banks.
#ifndef N70_DEV_H
#define N70_DEV_H

#include <stdint.h>

static inline void level_set(uint32_t *m, uint32_t line) { m[line >> 5] |= 1u << (line & 31u); }

// ---- dev.c
void dev_reset(void);
uint32_t dev_read(uint32_t pa, unsigned size, int *hit);
void dev_write(uint32_t pa, unsigned size, uint32_t v);
void dev_levels(uint32_t *m);
void dev_tick(uint32_t n);              // n more 32 kHz ticks for the larger models
uint64_t dev_next(void);                // 32 kHz ticks to their next event, ~0 if none

// ---- core.c: the N70 core in the FPGA
// The guest's device pages the core serves
#define KEYPAD_PAGE 0xFFFB5000u
#define NANDC_PAGE  0xFFFBC000u         // NAND controller, at +0xC00
#define TIMER_PAGE  0xFFFB1000u         // the first two dual-mode timers
#define IH1_PAGE    0xFFFEC000u         // the first interrupt handler, the MPU timers, clocks and resets
#define IH2_PAGE    0xFFFE0000u         // the second one
#define CONF_PAGE   0xFFFE1000u         // configuration module (pin multiplexing): words keep what was written
#define FPGA_REG(o)     (*(volatile uint32_t *)(MON_FPGA_REGS_VA + (o)))            // N70C_*
#define FPGA_DEV(pa, t) (*(volatile t *)(MON_FPGA_VA + ((pa) & 0xFFFFFu)))          // a guest device page's register
void core_start(void);
int core_leaving(void);
int core_page(uint32_t pa);
uint32_t core_read(uint32_t pa, unsigned size);
void core_write(uint32_t pa, unsigned size, uint32_t v);
uint32_t core_osd(void);
void core_copy(uint32_t src, uint32_t dst, uint32_t bytes, int expand);
uint32_t core_nand_pos(void);
void core_nand_skip(uint32_t n);

// ---- ic.c
#define IH_BANKS    5u                  // IH1, then IH2's four
void ic_reset(void);
void ic_push(void);
int ic_irq(void);
void ic_poll_dsp(void);
void ic_timer_wake(void);

// ---- timer.c
void timer_reset(void);
int timer_owns(uint32_t pa);
uint32_t timer_read(uint32_t pa, int *hit);
void timer_write(uint32_t pa, uint32_t v);
void timer_levels(uint32_t *m);
void dev_advance(void);                 // bring the models up to the current time
uint64_t dev_next_gt(void);             // global timer value of the next model event, ~0 if none
uint64_t dev_ticks(void);               // 32 kHz ticks since guest boot
int dev_subtick_us(uint32_t *us);
uint32_t dev_tenths(void);              // 0.1 ms since guest boot

// ---- gpio.c, uart.c, keypad.c
void gpio_reset(void);
int gpio_owns(uint32_t pa);
uint32_t gpio_read(uint32_t pa, int *hit);
void gpio_write(uint32_t pa, uint32_t v);
void gpio_levels(uint32_t *m);
void gpio_input(uint32_t bank, uint32_t pin, int value);
void uart_reset(void);
int uart_owns(uint32_t pa);
uint32_t uart_read(uint32_t pa, int *hit);
void uart_write(uint32_t pa, uint32_t v);
void keypad_keyboard_poll(void);

// ---- lcd.c: the SoSSI panel and the LCD DMA channel
void lcd_reset(void);
uint32_t lcd_sossi_read(uint32_t off, int *hit);
void lcd_sossi_write(uint32_t off, unsigned size, uint32_t v);
uint32_t lcd_dma_read(uint32_t off, unsigned size, int *hit);
void lcd_dma_write(uint32_t off, unsigned size, uint32_t v);
void lcd_levels(uint32_t *m);
void lcd_tick(void);                    // monitor tick: show pixels the CPU wrote to the panel
int lcd_panel_put(uint32_t x, uint32_t y, uint32_t w, uint32_t h, const volatile uint32_t *pixels);

// ---- present.c
void present_reset(void);
uint32_t present_slot(int keep);
void present_show(uint32_t pa, int cpu_wrote);
void present_backlight(uint32_t level);

// ---- mmc.c: the memory card's controller, and system DMA channels synchronised to it
void mmc_reset(void);
void mmc_tick(void);
uint64_t mmc_next(void);
void mmc_media_tick(void);
void mmc_levels(uint32_t *m);
int mmc_owns(uint32_t pa);
uint32_t mmc_read(uint32_t pa, unsigned size, int *hit);
void mmc_write(uint32_t pa, unsigned size, uint32_t v);

// ---- guest.c, for device DMA: len bytes of guest RAM at guest PA pa, 0 if it isn't RAM
uint8_t *guest_pa_ptr(uint32_t pa, uint32_t len);       // the monitor's pointer
uint32_t guest_pa_host(uint32_t pa, uint32_t len);      // the host address (for the core's copy engine)

#endif

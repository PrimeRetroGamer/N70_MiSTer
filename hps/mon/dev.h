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
#define KEYPAD_BASE 0xFFFB5000u
#define KEYPAD_LINE (32u + 1u)
#define IH1_BASE    0xFFFECB00u
#define IH2_BASE    0xFFFE0000u
#define TIMER_PAGE  0xFFFB1000u
#define NANDC_PAGE  0xFFFBC000u         // NAND controller (0xFFFBCC00); nothing else of the page is used
#define CONF_PAGE   0xFFFE1000u         // configuration module (pin multiplexing): words keep what was written
#define FPGA_REG(o)     (*(volatile uint32_t *)(MON_FPGA_REGS_VA + (o)))            // N70C_*
#define FPGA_DEV(pa, t) (*(volatile t *)(MON_FPGA_VA + ((pa) & 0xFFFFFu)))          // a guest device page's register
// What it has taken over: the keypad, picture and sound (on), and only at the phone's start the NAND controller and
// the copying (nand), the first two timers, and the interrupt handlers with the pages around them (ih).
struct core { int on, nand, timers, ih, watch_main; };
extern struct core g_core;
uint32_t core_take(int boot);
int core_leaving(void);
int core_page(uint32_t pa);
uint32_t core_read(uint32_t pa, unsigned size);
void core_write(uint32_t pa, unsigned size, uint32_t v);
uint32_t core_osd(void);
int core_can_copy(void);
void core_copy(uint32_t src, uint32_t dst, uint32_t bytes, int expand);
uint32_t core_nand_pos(void);
void core_nand_skip(uint32_t n);

// ---- ic.c
void ic_reset(void);
void ic_hand_over(void);
uint32_t ic_read(int k, uint32_t off, int *hit);        // k: 0 IH1, 1-4 IH2's banks
void ic_write(int k, uint32_t off, uint32_t v);
void ic_raise(uint32_t line);
int ic_irq(void);
uint32_t ic_irq_fiq(void);
void ic_pending(uint32_t *p);
void ic_push(void);
void ic_poll(void);
void ic_timer_wake(void);
uint32_t ic_ticks_doubled(void);
int gic_timer_available(void);          // main.c: GIC SPI 75 (the core's timers) is free for core 1
int gic_ih_available(void);             // GIC SPI 74 (the core's guest IRQ) is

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
uint32_t dev_tr_t(void);                // the traces' time, 0.1 ms since guest boot

// ---- gpio.c, uart.c, keypad.c, nand.c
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
void uart_input(uint32_t i, const char *s, uint32_t n);
void keypad_reset(void);
void keypad_hand_over(void);
int keypad_level(void);
uint32_t keypad_read(uint32_t off, int *hit);
void keypad_write(uint32_t off, uint32_t v);
void keypad_keys(uint32_t down);
void keypad_keyboard_poll(void);
void nand_reset(void);
uint32_t nand_read(uint32_t off, unsigned size, int *hit);
void nand_write(uint32_t off, unsigned size, uint32_t v);

// ---- lcd.c: the SoSSI panel and the LCD DMA channel
void lcd_reset(void);
uint32_t lcd_sossi_read(uint32_t off, int *hit);
void lcd_sossi_write(uint32_t off, unsigned size, uint32_t v);
uint32_t lcd_dma_read(uint32_t off, unsigned size, int *hit);
void lcd_dma_write(uint32_t off, unsigned size, uint32_t v);
void lcd_levels(uint32_t *m);
void lcd_tick(void);                    // monitor tick: show pixels the CPU wrote to the panel
void lcd_stats(int start);
int lcd_panel_put(uint32_t x, uint32_t y, uint32_t w, uint32_t h, const volatile uint32_t *pixels);

// ---- present.c
void present_reset(void);
void present_hand_over(void);
uint32_t present_slot(int keep);
void present_show(uint32_t pa, int cpu_wrote);
uint32_t present_count(void);           // frames shown so far
void present_backlight(uint32_t level);
void present_profile(uint32_t on);

// ---- mmc.c: the memory card's controller, and system DMA channels synchronised to it
void mmc_reset(void);
void mmc_tick(void);
uint64_t mmc_next(void);
void mmc_media_tick(void);
void mmc_profile(int start);
void mmc_levels(uint32_t *m);
int mmc_owns(uint32_t pa);
uint32_t mmc_read(uint32_t pa, unsigned size, int *hit);
void mmc_write(uint32_t pa, unsigned size, uint32_t v);

// ---- guest.c, for device DMA: len bytes of guest RAM at guest PA pa, 0 if it isn't RAM
uint8_t *guest_pa_ptr(uint32_t pa, uint32_t len);       // the monitor's pointer
uint32_t guest_pa_host(uint32_t pa, uint32_t len);      // the host address (for the core's copy engine)

#endif

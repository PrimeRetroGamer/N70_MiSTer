// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_DEV_H
#define N70_DEV_H

#include <stdint.h>

void dev_reset(void);
void dev_advance(void);             // bring the models up to the current time
uint64_t dev_next_gt(void);         // global timer value of the next model event, ~0 if none
uint64_t dev_ticks(void);           // 32 kHz ticks since guest boot
int dev_irq(void);                  // IH1 nIRQ
uint32_t dev_irq_fiq(void);
void dev_tr_wfi(uint32_t t0, uint32_t t1);  // profile 3 trace
uint32_t dev_tr_t(void);         // bit 0 IRQ, bit 1 FIQ, in one pass
int dev_subtick_us(uint32_t *us);
uint32_t dev_read(uint32_t pa, unsigned size, int *hit);
void dev_write(uint32_t pa, unsigned size, uint32_t v);
void dev_gpio_input(uint32_t bank, uint32_t pin, int value);
void dev_keys(uint32_t down);
void dev_poll(void);
void dev_keyboard_poll(void);
void dev_timer_wake(void);
int dev_fpga_detaching(void);
int gic_timer_available(void);                // read the FPGA's interrupt levels again (monitor tick)
int gic_ih_available(void);         // GIC SPI 74 (the core's guest IRQ) is free for core 1
int dev_ih_native(void);            // the core's interrupt handlers serve the guest (rtl/n70_ih.sv)
void dev_ih_push(void);             // ... hand them the levels of the sources the monitor models
uint32_t dev_fpga(int nand);        // the N70 core is loaded: move the keypad (and NAND) there; 1 if it answered
void dev_pending(uint32_t *p);      // pending lines: p[0] IH1, p[1-4] IH2 banks, p[5] IH1 levels
int dev_fpga_page(uint32_t pa);     // guest device page served by the FPGA (map it natively)
uint32_t dev_fpga_read(uint32_t pa, unsigned size);            // an access to such a page from the monitor
void dev_fpga_write(uint32_t pa, unsigned size, uint32_t v);
uint32_t dev_osd(void);             // the core's OSD option bits (N70C_OPT_*)
uint32_t dev_nand_pos(void);        // NAND {readable << 31, page << 10, cursor} if fast reads are on, else 0
void dev_nand_skip(uint32_t n);     // the NAND cursor on by n bytes
// lcd.c: the SoSSI panel and the LCD DMA channel
void lcd_reset(void);
uint32_t lcd_sossi_read(uint32_t off, int *hit);
void lcd_sossi_write(uint32_t off, unsigned size, uint32_t v);
uint32_t lcd_dma_read(uint32_t off, unsigned size, int *hit);
void lcd_dma_write(uint32_t off, unsigned size, uint32_t v);
void lcd_levels(uint32_t *m);
void lcd_tick(void);
void lcd_stats(int start);
int lcd_panel_put(uint32_t x, uint32_t y, uint32_t w, uint32_t h, const volatile uint32_t *pixels);
// the scan-out slots (dev.c): pixels from +0x20, 176x208 words of 0x00RRGGBB
int dev_lcd_on(void);               // the core shows the panel
uint32_t dev_lcd_slot(int keep);    // a free slot to draw into (keep: holding the picture shown); its PA
void dev_lcd_show(uint32_t pa, int cpu_wrote);  // show it now
void dev_lcd_backlight(uint32_t level);
void dev_lcd_tick(void);            // monitor tick: show pixels the CPU wrote to the panel
uint32_t guest_pa_host(uint32_t pa, uint32_t len);
void dev_video_present(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const volatile uint32_t *pixels);
int dev_aud(void);                  // the core plays audio
uint32_t dev_aud_rd(uint32_t off);  // N70C_AUD_* registers
void dev_aud_wr(uint32_t off, uint32_t v);
// memory card (mmc.c): the controller, and system DMA channels synchronised to it
void mmc_reset(void);
void mmc_tick(void);
uint64_t mmc_next(void);
void mmc_media_tick(void);
void mmc_profile(int start);
void dev_lcd_profile(uint32_t mode);
int dev_can_copy(void);
void dev_copy(uint32_t src, uint32_t dst, uint32_t bytes);
void dev_copy_px(uint32_t src, uint32_t dst, uint32_t bytes, int expand);
void mmc_levels(uint32_t *m);
int mmc_owns(uint32_t pa);
uint32_t mmc_read(uint32_t pa, unsigned size, int *hit);
void mmc_write(uint32_t pa, unsigned size, uint32_t v);
void dev_uart_input(uint32_t i, const char *s, uint32_t n);

// guest.c: monitor pointer to len bytes of guest RAM at guest PA pa, 0 if not RAM (device DMA)
uint8_t *guest_pa_ptr(uint32_t pa, uint32_t len);

// ext.c: the larger models (NAND, SSI, DSP), with the same shape
void dev_ext_reset(void);
void dev_ext_tick(uint32_t n);
uint64_t dev_ext_next(void);        // 32 kHz ticks to the next event, ~0 if none
void dev_ext_levels(uint32_t *m);   // ORs levels into m[line >> 5]
uint32_t dev_ext_read(uint32_t pa, unsigned size, int *hit);
void dev_ext_write(uint32_t pa, unsigned size, uint32_t v);
void dev_ext_gpio(uint32_t bank, uint32_t old, uint32_t now);

#endif

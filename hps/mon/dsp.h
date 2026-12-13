// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef N70_DSP_H
#define N70_DSP_H

#include <stdint.h>

#define DSP_RSTCT1  0xFFFECE10u             // ARM_RSTCT1: bit 2 releases the DSP
#define DSP_SYSST   0xFFFECE18u             // ARM_SYSST: bit 6 IDLE_DSP
#define DSP_MAILBOX 0xFFFCF000u
#define DSP_IRQ     10u                     // IH1: DSP to MPU mailbox 1

void dsp_reset(void);
uint32_t dsp_aud_keep(uint32_t us);
void dsp_media_volume(uint32_t level);                // native media, 0 (mute) to 10 (full)
uint32_t dsp_tone_play(const uint8_t *p, uint32_t n, uint32_t level, uint32_t key);  // ms
void dsp_tone_stop(void);
void dsp_tick(uint32_t n);
uint64_t dsp_next(void);
void dsp_levels(uint32_t *m);
uint32_t dsp_read(uint32_t pa, unsigned size, int *hit);
void dsp_write(uint32_t pa, unsigned size, uint32_t v);
void dsp_reset_line(uint32_t v);                    // ARM_RSTCT1 from the core (IH1 page native)

#endif

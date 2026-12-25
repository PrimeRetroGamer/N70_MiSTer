// SPDX-License-Identifier: GPL-3.0-or-later
// N70 on MiSTer: DDR layout and HPS registers shared by the monitor (core 1) and n70ctl (Linux).
#ifndef N70_PLATFORM_H
#define N70_PLATFORM_H

// Linux runs with mem=511M: DDR 0x30000000-0x3FFFFFFF is ours, and the memory card's buffer (PL_MMC_BASE).
#define PL_WIN_PA           0x30000000u
#define PL_WIN_SIZE         0x10000000u

// Guest memory slots (guest PA -> DDR)
#define PL_SDRAM_BASE       0x30000000u     // guest 0x10000000, EMIFF SDRAM (bootstrap map: 64MB from +1MB)
#define PL_SDRAM_GPA        0x10000000u
#define PL_SDRAM_SIZE       0x04200000u
#define PL_NOR_BASE         0x34200000u     // guest 0x00000000, EMIFS CS0 (ape.bin, 39MB)
#define PL_NOR_SIZE         0x03E00000u
#define PL_ROM_GPA          0x10100000u     // core.rom is loaded and entered here

// Monitor
#define PL_MON_BASE         0x38000000u     // image, 1MB
#define PL_MON_SIZE         0x00100000u
#define PL_TT_BASE          0x38104000u
#define PL_L2POOL_BASE      0x38110000u     // shadow L2 tables, 1KB each
#define PL_L2POOL_N         768u
#define PL_STATUS_BASE      0x38200000u     // struct n70st, one page
#define PL_PATCH_BASE       0x38201000u
#define PL_PATCH_SIZE       0x0000F000u
#define PL_LOG_BASE         0x38210000u     // text log ring (struct n70log)
#define PL_LOG_SIZE         0x001F0000u
#define PL_TRACE_BASE       0x38400000u     // pc sample ring of the profiles, and the bulk dump of rdva
#define PL_TRACE_SIZE       0x001F5000u
// the modem's wallet secure storage (ISI resource 0x41, mon/wallet.c): struct n70wallet, kept in wallet.bin by
// n70ctl. The phone keeps its DRM key there; without it every boot makes a new one and MIDlets installed in
// an earlier boot can no longer read their security records
#define PL_WALLET_BASE      0x385F5000u
#define PL_WALLET_SIZE      0x00008000u
// Memory-card request header and a bounded DMA staging buffer outside guest RAM.
#define PL_MMC_BASE         0x28000000u
#define PL_MMC_IO           0x385FD000u
// NAND autosave: a byte per erase block (4096 of 32 pages), set by the monitor when the guest programs or
// erases in it, cleared by n70ctl when it has written the block to nand.raw. Bytes, not bits: the two
// sides never undo each other's flags. The mark word says boot set this NAND up, so saving it is right.
#define PL_NAND_DIRTY_BASE  0x385FE000u
#define PL_NAND_BLOCKS      4096u
#define PL_NAND_BLOCK       (32u * 528u)
#define PL_NAND_SAVE_MARK   (PL_NAND_DIRTY_BASE + 0x1000u)
#define N70_NSAVE_MAGIC     0x5653374Eu     // "N7SV"
#define PL_SRAM_BASE        0x38600000u     // guest 0x20000000, 512KB internal SRAM
#define PL_SRAM_GPA         0x20000000u
#define PL_SRAM_SIZE        0x00080000u
// Video decoder mailbox, between SRAM and the LCD present buffers.
#define PL_VIDEO_BASE  0x38700000u
#define PL_VIDEO_SIZE  0x00100000u
// sections 0x382-0x385 (status, patch, log, trace) are mapped non-cacheable in the monitor
// the guest's video memory (n70ctl clears it at boot); the screen is the LCD panel's own memory (mon/lcd.c),
// laid out the same way: 176x208, first pixel at +0x20, 0x00RRGGBB words
#define PL_FB_BASE          (PL_SDRAM_BASE + 0x00E00000u)   // guest 0x10E00000
#define PL_FB_SIZE          0x00024000u
// what the N70 core scans out: the monitor copies the panel memory to a free slot each time the phone's LCD
// driver finishes a transfer, so the screen never shows a frame being drawn
#define PL_PRESENT_BASE     0x38800000u
#define PL_PRESENT_STRIDE   0x00040000u
#define PL_PRESENT_SLOTS    3u
// the guest descriptors each shadow entry was made from (mon/shadow.c shadow_revalidate): a word per pool
// table entry, a word per L1 index, then a halfword per KB of guest SDRAM (the pool table kept for the guest
// coarse table there)
#define PL_GDESC_BASE       0x38900000u
// compressed audio (MP3, AAC, AMR-NB, AMR-WB) for the Linux decoder (dec/n70aud.c). The phone sends the
// decoder nodes of its DSP the file's bytes; the monitor (mon/codec.c) passes them on as packets in the input
// ring, n70aud decodes them and writes 16-bit PCM to the output ring, and the monitor plays that as it plays
// PCM streams. Each ring is a header page and a power-of-two data area after it; positions are byte counts
// that only grow (taken modulo the data size). An input packet is a word {length | flags << 16} and its bytes,
// padded to 4. The monitor cleans what it writes and drops its copy before reading what n70aud wrote;
// n70aud maps both strongly ordered (word accesses only). AMR packets are one frame each, ToC byte first.
#define PL_CIN_BASE         0x38C00000u     // input: written by the monitor, n70aud writes only cin.rd
#define PL_CIN_DATA         0x38C01000u
#define PL_CIN_DSIZE        0x00020000u
#define PL_COUT_BASE        0x38C80000u     // output: written by n70aud, the monitor writes only cout.rd
#define PL_COUT_DATA        0x38C81000u
#define PL_COUT_DSIZE       0x00040000u
#define N70CIN_MAGIC        0x4E494341u     // "ACIN"
#define N70COUT_MAGIC       0x54554F41u     // "AOUT"
#ifndef __ASSEMBLER__
#include <stdint.h>
enum { N70COD_NONE = 0, N70COD_MP3 = 1, N70COD_AAC = 2, N70COD_AMRNB = 3, N70COD_AMRWB = 4, N70COD_COOK = 5 };
#define N70CPKT_END         0x10000u        // packet flag: the last of the stream
// Each side writes its own 32-byte cache line of a header (the monitor cleans whole lines to DDR).
struct n70cin {         // at PL_CIN_BASE
    uint32_t magic;     // monitor:
    uint32_t gen;       // a new stream (or a stop): n70aud drops what it has and starts over
    uint32_t codec;     // N70COD_*
    uint32_t rate, chans;   // what the phone said the stream is
    uint32_t wr;        // bytes of packets written
    uint32_t start;     // where this generation's packets begin
    uint32_t codec_config; // mono Cook: frame bytes [31:17], subbands [16:11], samples [10:0]
    uint32_t rd;        // n70aud: bytes of packets taken
    uint32_t pad1[7];
};
struct n70cout {        // at PL_COUT_BASE
    uint32_t magic;     // n70aud:
    uint32_t gen;       // the input generation this output belongs to
    uint32_t rate, chans;   // of the PCM (from the decoder)
    uint32_t wr;        // bytes of PCM written
    uint32_t done;      // the stream's last packet is decoded, wr is final
    uint32_t errors;    // frames the decoder rejected
    uint32_t pad0;
    uint32_t rd;        // monitor: bytes of PCM taken
    uint32_t pad1[7];
};
#endif

// audio out (rtl/n70_audio.sv): 16-bit PCM ring the monitor writes and the FPGA plays at 48 kHz
#define PL_AUD_BASE         0x38E00000u
#define PL_AUD_SIZE         0x00040000u
// Independent 24 kHz stereo input for Java sound, written by Linux (n70midid)
#define PL_MIDI_PCM_BASE    0x38E40000u
#define PL_MIDI_PCM_SIZE    0x00040000u
#define PL_NET_BASE         0x38A00000u
#define PL_NET_SIZE         0x00010000u
#define PL_KEYBOARD_BASE    0x38A10000u     // struct n70_keyboard, one page, in the same uncached MB
#define PL_MIDI_BUS_BASE    0x38F00000u     // Java's sounds (n70_midi_bus.h)
#define PL_MIDI_BUS_SIZE    0x00100000u
#if PL_NET_BASE + PL_NET_SIZE > PL_KEYBOARD_BASE || PL_KEYBOARD_BASE + 0x1000u > PL_CIN_BASE || \
    PL_MIDI_PCM_BASE + PL_MIDI_PCM_SIZE > PL_MIDI_BUS_BASE
#error "overlapping memory areas"
#endif
#define PL_FB_W             176u
#define PL_FB_H             208u

#define PL_NAND_BASE        0x39000000u     // NAND chip: 131072 pages of 512 + 16 spare bytes (64MB + spares)
#define PL_NAND_SIZE        0x04200000u
#define PL_DSPMEM_BASE      0x3D400000u     // guest 0xE0000000: DSP memory as the MPU sees it (16MB)
#define PL_DSPMEM_GPA       0xE0000000u
#define PL_DSPMEM_SIZE      0x01000000u

#define PL_NC_LO            0x38200000u
#define PL_NC_HI            0x38600000u

// What only core 1's CPU reads and writes goes through the L2 (outer write-back): guest NOR, SDRAM and the
// monitor image, internal SRAM, the descriptor cache and DSP memory. The status, log and save areas (n70ctl), the
// present buffer and NAND (the FPGA) stay outer non-cacheable.
// The monitor invalidates these ranges in the L2 at start and cleans them out when it parks, so
// nothing of a previous run is ever written over what n70ctl loads next.
#define PL_OWB0_LO          0x30000000u
#define PL_OWB0_HI          0x38100000u
#define PL_OWB1_LO          0x38600000u
#define PL_OWB1_HI          0x38700000u
#define PL_OWB2_LO          0x38900000u
#define PL_OWB2_HI          0x38A00000u
#define PL_OWB3_LO          0x3D400000u
#define PL_OWB3_HI          0x3E400000u
// the monitor's data MB: the shadow L1 table, the shadow L2 pool and the stacks. The table walker reads it outer
// write-back too (start.S, TTBR RGN), so a TLB miss and the monitor's checks of the shadow tables hit the L2
// instead of DDR
#define PL_OWB4_LO          0x38100000u
#define PL_OWB4_HI          0x38200000u
#define PL_L2C_PA           0xFFFEF000u     // PL310

// Monitor virtual addresses: the 256MB window sits where the guest never maps anything.
// The guest's page tables, from boot through a running game:
// it maps 0x00400000-0x905FFFFF and 0xF1D00000 up, nothing in between.
#define MON_WIN_VA          0xB0000000u
#define MON_VA_OF(pa)       ((pa) - PL_WIN_PA + MON_WIN_VA)
#define MON_VA              (PL_MON_BASE - PL_WIN_PA + MON_WIN_VA)
#define MON_PERIPH_VA       (MON_WIN_VA + PL_WIN_SIZE)  // HPS 0xFFF00000-0xFFFFFFFF (A9 private, L2)
#define MON_FPGA_VA         (MON_PERIPH_VA + 0x00100000u)   // HPS 0xC0000000: the guest's OMAP devices in RTL
#define MON_FPGA_REGS_VA    (MON_PERIPH_VA + 0x00200000u)   // HPS 0xC0100000: the N70 core's registers
#define MON_MMC_VA          (MON_PERIPH_VA + 0x00300000u)   // card transfer buffer (mon/mmc.c)
#define MON_HPS_GP_VA       (MON_PERIPH_VA + 0x00400000u)  // FPGA manager's HPS GPIO, never through AXI
#define MON_WIN_END         (MON_HPS_GP_VA + 0x00100000u)

// N70 core (fpga/, rtl/n70_bridge.sv) through the h2f bridge. Offsets 0-0xFFFFF mirror the guest's OMAP
// peripherals at 0xFFF00000 (the monitor maps a guest device page straight onto it); the core's registers
// sit at 0x100000. n70ctl checks the core is loaded before it tells the monitor (N70CMD_FPGA).
#define PL_FPGA_PA          0xC0000000u
#define PL_FPGA_REGS_PA     0xC0100000u
#define N70C_MAGIC          0x4E373043u     // "N70C"
#define N70C_VERSION        0x04u
#define N70C_CTRL           0x0Cu           // write 1: reset the devices
#define N70C_KEYS_HPS       0x10u           // keys from MiSTer's pads and keyboards (hps_io), bit row * 4 + col
#define N70C_KEYS_SW        0x14u           // keys from n70ctl, ORed in
#define N70C_KEYS           0x18u
#define N70C_IRQ            0x1Cu           // bit 0: keypad level, bits 1-2: FPGA timer levels, bit 3: below
#define N70C_IRQ_DSP_RUN    8u  // the guest's ARM_RSTCT1 bit 2 (DSP out of reset), with the IH1 page in the core
#define N70C_IRQ_DSP_RESETS_SHIFT 4u        // bits 11-4: ARM_RSTCT1 writes that held the DSP in reset (wraps)
#define N70C_FB             0x20u           // 31-16: frames scanned
#define N70C_FB_BASE        0x24u
#define N70C_COPY_SOURCE    0x54u           // physical DDR byte addresses
#define N70C_COPY_DEST      0x58u
#define N70C_COPY           0x5Cu           // write source length in 8-byte beats; read bit 0 busy
#define N70C_COPY_565       0x80000000u     // COPY: expand RGB565 pixels to XRGB (twice the bytes written)
#define N70C_FB_READING     0x60u           // scan-out reader's pixel address, or zero when idle
#define N70C_FB_READY       0x70u           // publish a frame and enable update-on-publish scan-out
#define N70C_BOOT           0x74u           // write: black until the guest's first frame; read bit 0: waiting
#define N70C_BACKLIGHT      0x78u           // 0 dimmed, 1-5 slider positions; 3 is unity
#define N70C_IH_LEVELS      0x80u           // 5 words: levels of the sources the monitor models, IH1 then IH2 banks 0-3
#define N70C_IH_STATE       0x94u           // bit 0 the guest's IRQ, bit 1 its FIQ, bit 31 handler pages clearing
#define N70C_TIMER_ACK      0x28u           // write 1: release the timer wake interrupt
#define N70C_AUD_CTL        0x2Cu           // audio (rtl/n70_audio.sv): bit 0 enable, 1 stereo, 31-16 prime (words)
#define N70C_AUD_STEP       0x30u           // input rate * 2^32 / 48000
#define N70C_AUD_WR         0x34u           // ring byte offset written up to
#define N70C_AUD_RD         0x38u           // ring byte offset played up to (read only)
#define N70C_AUD_UNDER      0x3Cu           // underruns (read only)
#define N70C_MIDI_CTL       0x44u           // bit 0 enable, bit 1 stereo, bits 31-16 prime (64-bit words)
#define N70C_MIDI_WR        0x48u           // Linux producer byte offset
#define N70C_MIDI_RD        0x4Cu           // FPGA fetch byte offset
#define N70C_MIDI_UNDER     0x50u           // underruns (read only)
#define N70C_OPTS           0x40u           // OSD options (N70C_OPT_*); bits 0-2 and 4 are reserved
#define N70C_OPT_JIT_OFF    0x008u          // "Java JIT: Off" for the next Java launch
// "J2ME audio: Accelerated" (java_audio.c: Java media players answered by the monitor)
#define N70C_OPT_JAUDIO_ACCEL 0x020u
#define N70C_OPT_NO_SIM     0x040u          // "SIM Card: Removed" at the next phone boot
#define N70C_OPT_JAVA_FINE  0x080u          // "J2ME timing: Fine"
#define N70C_OPT_RESTART    0x100u          // "Restart phone" chosen (write the bit to clear it)
#define N70C_OPT_REINSERT   0x200u          // "Reinsert memory card" chosen (write the bit to clear it)
#define N70C_OPT_BATTERY_SHIFT 10u          // four-bit Battery selector
#define N70C_OPT_CPU_SHIFT  14u             // three-bit CPU speed selector: 0 Limited, 1-3 +50% to +200%, 4 unlimited
#define N70C_OPT_SHUTDOWN   0x20000u        // "Shutdown and exit" chosen (write the bit to clear it)

// HPS (Cyclone V)
// The core advertises the N70 and its pending controls in the FPGA manager's
// general-purpose input. The manager remains accessible across core swaps.
#define PL_FPGAMGR_GPO         0xFF706010u
#define PL_FPGAMGR_GPI         0xFF706014u
#define PL_N70_GPI_MASK        0x8F000000u
#define PL_N70_GPI_READY       0x0B000000u
#define PL_N70_GPI_BOOT_HOLD   0x00400000u
#define PL_N70_GPI_MENU(s)     (((s) >> 21 & 1u) | ((s) >> 22 & 2u))   // the menu request to serve first:
#define N70_MENU_RESTART       1u
#define N70_MENU_REINSERT      2u
#define N70_MENU_SHUTDOWN      3u
#define PL_RSTMGR_MPUMODRST     0xFFD05010u
#define PL_MPUMODRST_CPU1       0x2u
#define PL_SYSMGR_CPU1STARTADDR 0xFFD080C4u
#define PL_RSTMGR_BRGMODRST     0xFFD0501Cu
#define PL_BRGMODRST_RESET      0x7u
#define PL_SCU_PWRST            0xFFFEC008u
#define PL_SCU_PWRST_CPU1       0x00000300u
#define PL_GTIMER_PA            0xFFFEC200u     // A9 global timer (PERIPHCLK)
#define PL_GTIMER_HZ            200000000u      // its count per second
#define PL_PTIMER_BASE          0xFFFEC600u     // A9 private timer, on the same clock
#define PL_GICD_BASE            0xFFFED000u
#define PL_GICC_BASE            0xFFFEC100u

#endif

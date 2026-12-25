// SPDX-License-Identifier: GPL-3.0-or-later
// The memory card: OMAP1 MMC/SD controller 1 (0xFFFB7800, interrupt IH2 line 23) with an MMC card whose
// sectors are served by the Linux folder backend through one shared transfer buffer.
// Card detect is GPIO2 pin 6, high with a card (medmmc.pdd's hot-swap line).
//
// Controller registers are 16 bits each, 4 bytes apart. Commands finish at once; data moves through DATA, by the guest
// or by a system DMA channel synchronised to the card.
//
// System DMA (OMAP16xx, 0xFFFED800 + 0x40 per channel, 16-bit registers): only channels whose CCR sync is
// MMC1 TX or RX are modelled here, the rest keep reading back as written. Interrupts: channels 0-5 IH1 19-24, 6-15 IH2
// 53-62. The transfer runs as soon as both the channel and the card are ready.
#include "mon.h"
#include "dev.h"
#include "../common/n70_card.h"

#define MMC_BASE    0xFFFB7800u
#define MMC_LINE    (32u + 23u)
enum { MMC_CMD = 0x00, MMC_ARGL = 0x04, MMC_ARGH = 0x08, MMC_STAT = 0x10, MMC_IE = 0x14, MMC_DATA = 0x20,
       MMC_BLEN = 0x24, MMC_NBLK = 0x28, MMC_BUF = 0x2C, MMC_RSP0 = 0x40, MMC_RSP_END = 0x60, MMC_SYSC = 0x64,
       MMC_SYSS = 0x68 };
#define BUF_DMA_RX  0x8000u
#define BUF_DMA_TX  0x0080u
#define SYSC_RESET  0x0002u
#define SYSS_DONE   0x0001u

#define ST_EOC      0x0001u     // end of command
#define ST_EOD      0x0008u     // end of data
#define ST_DTO      0x0020u
#define ST_CTO      0x0080u     // command timeout (no response)
#define ST_AFULL    0x0400u     // receive FIFO has data
#define ST_AEMPTY   0x0800u     // transmit FIFO wants data

#define DMA_BASE    0xFFFED800u
#define DMA_CH      16u
#define DMA_SPAN    0x40u       // bytes per channel
enum { DMA_CSDP = 0x00, DMA_CCR = 0x02, DMA_CICR = 0x04, DMA_CSR = 0x06, DMA_CSSA_L = 0x08, DMA_CSSA_U = 0x0A,
       DMA_CDSA_L = 0x0C, DMA_CDSA_U = 0x0E, DMA_CEN = 0x10, DMA_CFN = 0x12 };
#define DCCR_SYNC   0x001Fu
#define DCCR_ENABLE 0x0080u
#define DMA_MMC_TX  21u
#define DMA_MMC_RX  22u
#define MMC_READ_AHEAD_SECTORS 32u

#define DCSR_FRAME  0x0008u
#define DCSR_BLOCK  0x0020u

// the card's commands, and its status in R1
enum { CMD_GO_IDLE = 0, CMD_SEND_OP_COND = 1, CMD_ALL_SEND_CID = 2, CMD_SET_ADDRESS = 3, CMD_SELECT = 7,
       CMD_SEND_CSD = 9, CMD_SEND_CID = 10, CMD_STOP = 12, CMD_SEND_STATUS = 13, CMD_SET_BLOCKLEN = 16, CMD_READ = 17,
       CMD_READ_MULTIPLE = 18, CMD_SET_BLOCK_COUNT = 23, CMD_WRITE = 24, CMD_WRITE_MULTIPLE = 25 };
#define R1_READY            0x00000100u
#define R1_WP_VIOLATION     0x04000000u
#define R1_ADDRESS_ERROR    0x40000000u
#define OCR_READY           0x80FF8080u     // 1.65-1.95 V and 2.7-3.6 V
#define ANSWER_TICKS        (2000u * GT_PER_MS) // the worker's write-back and an SD card's own stalls (fsync)
#define READ_IDLE_TICKS     (2000u * GT_PER_MS)
#define WRITE_IDLE_TICKS    (200u * GT_PER_MS)

enum { DIR_NONE, DIR_READ, DIR_WRITE };
enum { CS_IDLE = 0, CS_READY = 1, CS_IDENT = 2, CS_STBY = 3, CS_TRAN = 4, CS_DATA = 5, CS_RCV = 6, CS_PRG = 7 };

static struct {
    uint16_t argl, argh, stat, ie, blen, nblk, rsp[8];
    uint32_t state, rca;
    // data phase: lba of the current block, blocks left (NBLK + 1 for multi-block)
    uint32_t dir, lba, left, pos;
    uint8_t buf[512];
    uint32_t log_n, bufreg;
} g_m;

// MMC-synchronised DMA channels: on while enabled with elements left; addr is the RAM side
static struct dch {
    uint32_t on, left, addr, esize, inc, sync;
    uint16_t csr;
    uint16_t ccr_off;               // CCR reads with the enable bit cleared (finished)
} g_dch[DMA_CH];

static struct {
    uint64_t start, dma_clock, first_pump, last_pump;
    uint32_t enabled, io_start, card_io, channel_io;
    uint32_t read_blocks, written_blocks, pumps, dma_bytes, max_dma_clock, largest_dma, fpga_bytes;
} g_profile;

void mmc_profile(int start)
{
    if (start) {
        g_profile = (__typeof__(g_profile)){0};
        g_profile.io_start = ST->traps[N70T_IO];
        g_profile.start = gtime();
        g_profile.enabled = 1;
    } else if (g_profile.enabled) {
        g_profile.enabled = 0;
        mlog("mmc profile: %u ms, %u io traps total, %u card, %u channels",
             (uint32_t)((gtime() - g_profile.start) / GT_PER_MS), ST->traps[N70T_IO] - g_profile.io_start,
             g_profile.card_io, g_profile.channel_io);
        mlog("mmc profile: %u sectors read %u written, %u DMA bytes across %u pumps, largest %u bytes",
             g_profile.read_blocks, g_profile.written_blocks, g_profile.dma_bytes,
             g_profile.pumps, g_profile.largest_dma);
        mlog("mmc profile: %u us in active DMA, max %u us, %u bytes copied by FPGA, %u ms from first to last pump",
             (uint32_t)(g_profile.dma_clock / GT_PER_US), g_profile.max_dma_clock / GT_PER_US, g_profile.fpga_bytes,
             (uint32_t)((g_profile.last_pump - g_profile.first_pump) / GT_PER_MS));
    }
}

static volatile struct n70card_io *const g_host = (void *)MON_VA_OF(PL_MMC_IO);
static volatile uint32_t *const g_buffer = (void *)MON_MMC_VA;
static uint32_t g_capacity, g_protected, g_pending, g_id, g_expired;
static uint32_t g_cache_lba, g_cache_count, g_transfer, g_request_transfer;
static uint32_t g_read_requested;
static uint64_t g_deadline;
static uint64_t g_last_read, g_last_write;
static int g_host_enabled;

static uint32_t available(uint32_t lba)
{
    uint32_t offset = lba - g_cache_lba;
    return offset < g_cache_count ? g_cache_count - offset : 0u;
}

static int submit(uint32_t op, uint32_t lba, uint32_t count)
{
    if (g_pending || !count || lba >= g_capacity || count > g_capacity - lba)
        return 0;
    g_cache_count = 0;
    g_pending = op;
    g_expired = 0;
    g_request_transfer = g_transfer;
    g_deadline = gtime() + ANSWER_TICKS;
    g_host->op = op;
    g_host->lba = lba;
    g_host->count = count;
    dsb();
    g_host->request = ++g_id;
    return 1;
}

static int read_ready(void)
{
    if (available(g_m.lba))
        return 1;
    uint32_t count = g_m.left;
    if (count > N70CARD_BATCH)
        count = N70CARD_BATCH;
    if (g_m.lba < g_capacity && count > g_capacity - g_m.lba)
        count = g_capacity - g_m.lba;
    if (g_pending)
        return 0;
    uint32_t actual = count;
    // The guest may read a contiguous file with a command for each sector.
    // Reuse a short run of following sectors through the same shared cache.
    if (count < MMC_READ_AHEAD_SECTORS && g_cache_count && g_m.lba == g_cache_lba + g_cache_count) {
        uint32_t remaining = g_capacity - g_m.lba;
        count = remaining < MMC_READ_AHEAD_SECTORS ? remaining : MMC_READ_AHEAD_SECTORS;
    }
    if (submit(N70CARD_READ, g_m.lba, count))
        g_read_requested = actual;
    return 0;
}

static void block_read(uint32_t lba)
{
    const volatile uint32_t *s = g_buffer + (lba - g_cache_lba) * 128u;
    uint32_t *d = (void *)g_m.buf;
    for (uint32_t i = 0; i < 128u; i++)
        d[i] = s[i];
    if (g_profile.enabled)
        g_profile.read_blocks++;
}

static void block_write(uint32_t lba)
{
    const uint32_t *s = (const void *)g_m.buf;
    for (uint32_t i = 0; i < 128u; i++)
        g_buffer[i] = s[i];
    (void)submit(N70CARD_WRITE, lba, 1u);
}

// R1 card status: current state, ready for data
static uint32_t r1(void)
{
    return g_m.state << 9 | R1_READY;
}

static void resp32(uint32_t v)
{
    g_m.rsp[6] = (uint16_t)v;
    g_m.rsp[7] = (uint16_t)(v >> 16);
}

// 128-bit registers as Linux's resp[0..3]: RSP7:6 bits 127-96 ... RSP1:0 bits 31-0
static void resp128(const uint32_t w[4])
{
    uint32_t i;

    for (i = 0; i < 4; i++) {
        g_m.rsp[6u - 2u * i] = (uint16_t)w[i];
        g_m.rsp[7u - 2u * i] = (uint16_t)(w[i] >> 16);
    }
}

static void put_bits(uint32_t w[4], uint32_t hi, uint32_t lo, uint32_t v)
{
    uint32_t b;

    for (b = lo; b <= hi; b++, v >>= 1)
        if (v & 1u)
            w[3u - b / 32u] |= 1u << (b % 32u);
}

// MMC 3.x CSD for the image size: C_SIZE_MULT 7 (512 x 512-byte blocks per C_SIZE unit)
static void csd(uint32_t w[4])
{
    uint32_t n = g_capacity;

    w[0] = w[1] = w[2] = w[3] = 0;
    put_bits(w, 127, 126, 2);       // CSD structure 1.2
    put_bits(w, 125, 122, 3);       // spec version 3.1
    put_bits(w, 119, 112, 0x26);    // TAAC
    put_bits(w, 103, 96, 0x2A);     // 20 MHz
    put_bits(w, 95, 84, 0x0F5);     // classes 0 2 4 5 6 7
    put_bits(w, 83, 80, 9);         // read block 512
    put_bits(w, 73, 62, n / 512u - 1u);
    put_bits(w, 61, 50, 0x3F);      // VDD currents
    put_bits(w, 49, 47, 7);
    put_bits(w, 46, 42, 31);
    put_bits(w, 41, 37, 31);
    put_bits(w, 28, 26, 2);
    put_bits(w, 25, 22, 9);         // write block 512
    put_bits(w, 13, 13, g_protected); // permanent write protection for a read-only host mount
    put_bits(w, 0, 0, 1);
}

static void cid(uint32_t w[4])
{
    // MID 2, OID 0, product "N70MMC", revision 1.0, serial 0x4E37, date 10/2005
    w[0] = 0x02000000u | (uint32_t)'N';
    w[1] = (uint32_t)'7' << 24 | (uint32_t)'0' << 16 | (uint32_t)'M' << 8 | 'M';
    w[2] = (uint32_t)'C' << 24 | 0x10u << 16 | 0x0000u;
    w[3] = 0x4E37u << 16 | 0xA9u << 8 | 0x01u;
}

static void dma_pump(void);

static void data_start(uint32_t dir, uint32_t lba, uint32_t count)
{
    g_transfer++;
    if (dir == DIR_READ)
        g_last_read = gtime();
    else
        g_last_write = gtime();
    g_m.dir = dir;
    g_m.lba = lba;
    g_m.left = count;
    g_m.pos = 0;
    g_m.state = dir == DIR_READ ? CS_DATA : CS_RCV;
}

static void data_stop(void)
{
    g_transfer++;
    g_m.dir = DIR_NONE;
    g_m.left = 0;
    g_m.state = CS_TRAN;
}

// sent all the time, or at every power-up: logged only at first
static int is_routine(uint32_t idx)
{
    return idx <= CMD_SET_ADDRESS || idx == CMD_SELECT || idx == CMD_SEND_CSD || idx == CMD_SEND_STATUS ||
           idx == CMD_SET_BLOCKLEN;
}

static void command(uint32_t cmdreg)
{
    uint32_t idx = cmdreg & 0x3Fu, arg = (uint32_t)g_m.argh << 16 | g_m.argl, w[4], n = g_capacity;
    int ok = 1;

    if (g_m.log_n < 2000u && (g_m.log_n < 16u || !is_routine(idx))) {
        g_m.log_n++;
        logt("mmc: cmd %u arg %08x nblk %u (cmdreg %04x, state %u)", idx, arg, g_m.nblk + 1u, cmdreg, g_m.state);
    }
    if (!n) {
        g_m.stat |= ST_CTO;
        return;
    }
    switch (idx) {
    case CMD_GO_IDLE:
        g_m.state = CS_IDLE;
        g_m.rca = 0;
        data_stop();
        g_m.state = CS_IDLE;
        break;
    case CMD_SEND_OP_COND:
        resp32(OCR_READY);
        if (g_m.state == CS_IDLE)
            g_m.state = CS_READY;
        break;
    case CMD_ALL_SEND_CID:
        cid(w);
        resp128(w);
        g_m.state = CS_IDENT;
        break;
    case CMD_SET_ADDRESS:           // MMC: the host gives the address
        g_m.rca = arg >> 16;
        resp32(r1());
        g_m.state = CS_STBY;
        break;
    case CMD_SELECT:
        resp32(r1());
        g_m.state = (arg >> 16) == g_m.rca && g_m.rca ? CS_TRAN : CS_STBY;
        break;
    case CMD_SEND_CSD:
        csd(w);
        resp128(w);
        break;
    case CMD_SEND_CID:
        cid(w);
        resp128(w);
        break;
    case CMD_STOP:
        resp32(r1());
        if (g_m.dir)
            g_m.stat |= ST_EOD;
        data_stop();
        break;
    case CMD_SEND_STATUS:
    case CMD_SET_BLOCKLEN:                      // 512 bytes, always
        resp32(r1());
        break;
    case CMD_READ:
    case CMD_READ_MULTIPLE:
        if (arg / 512u >= n || (arg & 511u)) {
            resp32(r1() | R1_ADDRESS_ERROR);
            break;
        }
        resp32(r1());
        data_start(DIR_READ, arg / 512u, idx == CMD_READ ? 1u : g_m.nblk + 1u);  // the controller stops after NBLK + 1
        break;
    case CMD_WRITE:
    case CMD_WRITE_MULTIPLE:
        if (g_protected) {
            resp32(r1() | R1_WP_VIOLATION);
            break;
        }
        if (arg / 512u >= n || (arg & 511u)) {
            resp32(r1() | R1_ADDRESS_ERROR);
            break;
        }
        resp32(r1());
        data_start(DIR_WRITE, arg / 512u, idx == CMD_WRITE ? 1u : g_m.nblk + 1u);
        break;
    case CMD_SET_BLOCK_COUNT:
        resp32(r1());
        break;
    default:                        // SD probing (CMD8, CMD55, ...) and anything else: no response
        ok = 0;
        mlog("mmc: cmd %u not answered", idx);
        break;
    }
    g_m.stat |= ok ? ST_EOC : ST_CTO;
    if (g_m.dir == DIR_READ && g_m.left)
        (void)read_ready();
    dma_pump();
}

// the receive FIFO bit while read data is there, the transmit one while a write wants data
static uint32_t live_stat(void)
{
    uint32_t s = g_m.stat;

    if (g_m.dir == DIR_READ && g_m.left && (g_m.pos || available(g_m.lba)))
        s |= ST_AFULL;
    if (g_m.dir == DIR_WRITE && g_m.left && !g_pending)
        s |= ST_AEMPTY;
    return s;
}

static void block_done(void)
{
    if (g_m.dir == DIR_READ)
        g_last_read = gtime();
    g_m.left--;
    g_m.lba++;
    g_m.pos = 0;
    if (!g_m.left || g_m.lba >= g_capacity) {
        g_m.stat |= ST_EOD;
        g_m.dir = DIR_NONE;
        g_m.left = 0;
        g_m.state = CS_TRAN;
    }
}

static uint32_t data_read(void)
{
    uint32_t v;

    if (g_m.dir != DIR_READ || !g_m.left)
        return 0;
    if (!g_m.pos) {
        if (!read_ready())
            return 0;
        block_read(g_m.lba);
    }
    v = (uint32_t)g_m.buf[g_m.pos] | (uint32_t)g_m.buf[g_m.pos + 1u] << 8;
    g_m.pos += 2u;
    if (g_m.pos >= 512u)
        block_done();
    if (g_m.dir == DIR_READ && !g_m.pos)
        (void)read_ready();
    return v;
}

static void data_write(uint32_t v)
{
    if (g_m.dir != DIR_WRITE || !g_m.left || g_pending)
        return;
    g_m.buf[g_m.pos] = (uint8_t)v;
    g_m.buf[g_m.pos + 1u] = (uint8_t)(v >> 8);
    g_m.pos += 2u;
    if (g_m.pos >= 512u)
        block_write(g_m.lba);
}

// ---- system DMA for the card

static uint32_t dreg(uint32_t ch, uint32_t off)
{
    uint32_t pa = DMA_BASE + ch * DMA_SPAN + off;

    return io_value(pa & ~3u) >> ((pa & 2u) * 8u) & 0xFFFFu;
}

static void dma_start(uint32_t ch)
{
    struct dch *c = &g_dch[ch];
    uint32_t ccr = dreg(ch, DMA_CCR), rx = c->sync == DMA_MMC_RX;

    c->esize = 1u << (dreg(ch, DMA_CSDP) & 3u);
    c->left = dreg(ch, DMA_CEN) * (dreg(ch, DMA_CFN) ? dreg(ch, DMA_CFN) : 1u);
    c->addr = rx ? dreg(ch, DMA_CDSA_U) << 16 | dreg(ch, DMA_CDSA_L) :
                   dreg(ch, DMA_CSSA_U) << 16 | dreg(ch, DMA_CSSA_L);
    c->inc = (ccr >> (rx ? 14 : 12) & 3u) != 0u;
    c->on = c->left && (c->esize == 2u || c->esize == 4u);
    c->ccr_off = 0;
    if (g_m.log_n < 16u) {
        g_m.log_n++;
        mlog("mmc: dma ch %u %s %u x %u bytes, ram %08x (ccr %04x csdp %04x)", ch, rx ? "rx" : "tx", c->left,
             c->esize, c->addr, ccr, dreg(ch, DMA_CSDP));
    }
}

static void dma_done(uint32_t ch)
{
    struct dch *c = &g_dch[ch];

    c->on = 0;
    c->csr |= DCSR_BLOCK | DCSR_FRAME;
    c->ccr_off = 1;
}

// Only bulk moves with no FIFO fragment or gaps bypass the element-by-element model.
static uint32_t dma_bulk(struct dch *c, int rx)
{
    uint32_t ram_offset = c->addr - PL_SDRAM_GPA;
    if (!core_can_copy() || g_pending || g_m.pos || !c->inc ||
        (c->esize != 2u && c->esize != 4u) || (c->addr & 31u) || ram_offset >= PL_SDRAM_SIZE)
        return 0;

    uint32_t blocks = c->left / (512u / c->esize);
    uint32_t capacity = g_capacity;
    if (g_m.lba >= capacity)
        return 0;
    uint32_t limit = capacity - g_m.lba;
    if (limit > g_m.left)
        limit = g_m.left;
    if (limit > (PL_SDRAM_SIZE - ram_offset) / 512u)
        limit = (PL_SDRAM_SIZE - ram_offset) / 512u;
    uint32_t buffered = rx ? available(g_m.lba) : N70CARD_BATCH;
    if (limit > buffered)
        limit = buffered;
    if (blocks > limit)
        blocks = limit;
    if (!blocks)
        return 0;

    uint32_t bytes = blocks * 512u, ram = PL_SDRAM_BASE + ram_offset;
    uint32_t card = PL_MMC_BASE + (rx ? (g_m.lba - g_cache_lba) * 512u : 0u);
    uint32_t lo = MON_VA_OF(ram);
    if (rx) {
        range_clean_drop(lo, bytes);    // discards old destination lines, but not what was written to them before
        l2_range(L2_CLEAN_INVALIDATE, ram, ram + bytes);
    } else {
        range_clean(lo, bytes);
        l2_range(L2_CLEAN, ram, ram + bytes);
    }
    core_copy(rx ? card : ram, rx ? ram : card, bytes, 0);

    if (g_profile.enabled) {
        g_profile.fpga_bytes += bytes;
        if (rx)
            g_profile.read_blocks += blocks;
    }

    c->addr += bytes;
    c->left -= bytes / c->esize;
    if (rx) {
        g_m.lba += blocks - 1u;
        g_m.left -= blocks - 1u;
        block_done();
        if (g_m.dir == DIR_READ)
            (void)read_ready();
    } else {
        (void)submit(N70CARD_WRITE, g_m.lba, blocks);
    }
    return blocks;
}

// move elements between the card and RAM while a channel and the card are both ready
static void dma_pump(void)
{
    uint32_t ch;

    for (ch = 0; ch < DMA_CH; ch++) {
        struct dch *c = &g_dch[ch];
        int rx = c->sync == DMA_MMC_RX;
        uint8_t *p;

        if (!c->on || !(g_m.bufreg & (rx ? BUF_DMA_RX : BUF_DMA_TX)) ||
            g_m.dir != (rx ? DIR_READ : DIR_WRITE) || !g_m.left)
            continue;
        uint32_t before = c->left, start = 0;
        if (g_profile.enabled) {
            uint64_t now = gtime();
            if (!g_profile.pumps)
                g_profile.first_pump = now;
            start = (uint32_t)now;
        }
        while (c->left && g_m.dir == (rx ? DIR_READ : DIR_WRITE) && g_m.left) {
            if (rx ? (!g_m.pos && !read_ready()) : g_pending)
                break;
            if (!g_m.pos && dma_bulk(c, rx))
                continue;
            p = guest_pa_ptr(c->addr, c->esize);
            if (!p) {
                mlog("mmc: dma ch %u to %08x: not RAM", ch, c->addr);
                c->on = 0;
                break;
            }
            if (rx) {
                uint32_t v = data_read();
                if (c->esize == 4u)
                    v |= data_read() << 16;
                p[0] = (uint8_t)v;
                p[1] = (uint8_t)(v >> 8);
                if (c->esize == 4u) {
                    p[2] = (uint8_t)(v >> 16);
                    p[3] = (uint8_t)(v >> 24);
                }
            } else {
                data_write((uint32_t)p[0] | (uint32_t)p[1] << 8);
                if (c->esize == 4u)
                    data_write((uint32_t)p[2] | (uint32_t)p[3] << 8);
            }
            if (c->inc)
                c->addr += c->esize;
            c->left--;
        }
        if (c->on && !c->left)
            dma_done(ch);
        if (g_profile.enabled) {
            g_profile.last_pump = gtime();
            uint32_t elapsed = (uint32_t)g_profile.last_pump - start, bytes = (before - c->left) * c->esize;
            g_profile.pumps++;
            g_profile.dma_bytes += bytes;
            g_profile.dma_clock += elapsed;
            if (elapsed > g_profile.max_dma_clock)
                g_profile.max_dma_clock = elapsed;
            if (bytes > g_profile.largest_dma)
                g_profile.largest_dma = bytes;
        }
    }
}

static void dma_levels(uint32_t *m)
{
    uint32_t ch, line;

    for (ch = 0; ch < DMA_CH; ch++) {
        if (!g_dch[ch].csr || !(g_dch[ch].csr & dreg(ch, DMA_CICR)))
            continue;
        line = ch < 6u ? 19u + ch : 32u + 53u + (ch - 6u);
        m[line >> 5] |= 1u << (line & 31u);
    }
}

static void media_update(void)
{
    uint32_t generation = g_host->media;
    if (g_pending || generation == g_host->media_ack)
        return;
    dsb();
    uint32_t capacity = g_host->sectors;
    if (capacity != N70CARD_SECTORS)
        capacity = 0;
    g_host->media_busy = 0;
    uint64_t now = gtime();
    // Let open media streams and multi-command file updates finish. The stock
    // phone tries to close an application if its card disappears underneath it.
    if (!capacity && g_capacity && (g_m.dir || (g_last_write && now - g_last_write < WRITE_IDLE_TICKS) ||
        (g_last_read && now - g_last_read < READ_IDLE_TICKS))) {
        g_host->media_busy = 1;
        dsb();
        g_host->media_ack = generation;
        return;
    }
    g_cache_count = 0;
    if (g_m.dir)
        g_m.stat |= ST_DTO;
    data_stop();
    g_m.pos = 0;
    g_m.rca = 0;
    g_m.state = CS_IDLE;
    for (uint32_t i = 0; i < DMA_CH; i++)
        if (g_dch[i].sync)
            g_dch[i].on = 0;
    g_capacity = ST->mmc_sectors = capacity;
    g_protected = !!(g_host->flags & N70CARD_WP);
    gpio_input(1, 6, capacity != 0);
    dsb();
    g_host->media_ack = generation;
    mlog("mmc: %s (%u sectors)", capacity ? "inserted" : "ejected", capacity);
}

void mmc_tick(void)
{
    if (!g_pending)
        return;
    if (g_host->response != g_id) {
        if (!g_expired && gtime() >= g_deadline) {
            g_expired = 1;
            mlog("mmc: the card worker did not answer request %u (%s %u+%u) in 2 s", g_id,
                 g_pending == N70CARD_READ ? "read" : "write", g_host->lba, g_host->count);
            if (g_request_transfer == g_transfer) {
                g_m.stat |= ST_DTO;
                data_stop();
            }
        }
        return;
    }
    dsb();
    uint32_t op = g_pending;
    g_pending = 0;
    if (g_request_transfer == g_transfer && !g_expired) {
        if (g_host->io_error) {
            // Errors in speculative sectors must not fail the guest's read.
            if (op == N70CARD_READ && g_host->count > g_read_requested &&
                submit(N70CARD_READ, g_m.lba, g_read_requested))
                return;
            g_m.stat |= ST_DTO;
            data_stop();
        } else if (op == N70CARD_READ) {
            g_cache_lba = g_host->lba;
            g_cache_count = g_host->count;
        } else {
            uint32_t count = g_host->count;
            g_last_write = gtime();
            if (g_profile.enabled)
                g_profile.written_blocks += count;
            g_m.lba += count - 1u;
            g_m.left -= count - 1u;
            block_done();
        }
    }
    media_update();
    if (g_m.dir == DIR_READ && !g_m.pos)
        (void)read_ready();
    dma_pump();
}

uint64_t mmc_next(void)
{
    return g_pending && !g_expired ? 4u : ~0ull;
}

void mmc_media_tick(void)
{
    if (g_host_enabled)
        media_update();
}

void mmc_reset(void)
{
    memset(&g_m, 0, sizeof g_m);
    memset(g_dch, 0, sizeof g_dch);
    g_capacity = g_cache_count = g_pending = g_protected = g_id = g_transfer = 0;
    g_read_requested = 0;
    g_last_read = g_last_write = 0;
    g_host_enabled = !!(ST->boot_opts & N70BOOT_CARD_HOST);
    ST->mmc_sectors = 0;
    gpio_input(1, 6, 0);
    if (g_host_enabled) {
        volatile uint32_t *tt = (volatile uint32_t *)MON_VA_OF(PL_TT_BASE);
        volatile uint32_t *e = &tt[MON_MMC_VA >> 20];
        *e = PL_MMC_BASE | S_NC | S_XN | S_DOMM | S_SECT;
        dsb();
        line_clean((uint32_t)e);
        dsb();
        tlb_drop(MON_MMC_VA);
        dsb();
        isb();
        media_update();
    }
}

void mmc_levels(uint32_t *m)
{
    dma_levels(m);
    if (live_stat() & g_m.ie)
        m[MMC_LINE >> 5] |= 1u << (MMC_LINE & 31u);
}

int mmc_owns(uint32_t pa)
{
    return pa - MMC_BASE < 0x80u || pa - DMA_BASE < DMA_CH * DMA_SPAN;
}

static uint32_t dma_read(uint32_t pa, unsigned size, int *hit)
{
    uint32_t ch = (pa - DMA_BASE) / DMA_SPAN, off = (pa - DMA_BASE) % DMA_SPAN, v;
    struct dch *c = &g_dch[ch];

    *hit = 0;
    if (!c->sync)
        return 0;
    // 16-bit registers; a 32-bit read of CICR also covers CSR
    if (off == DMA_CSR || (off == DMA_CICR && size == 4u)) {
        v = c->csr;
        c->csr = 0;
        *hit = 1;
        return off == DMA_CICR ? dreg(ch, DMA_CICR) | v << 16 : v;
    }
    if (c->ccr_off && (off == DMA_CCR || (off == DMA_CSDP && size == 4u))) {
        *hit = 1;
        v = dreg(ch, DMA_CCR) & ~DCCR_ENABLE;
        return off == DMA_CSDP ? dreg(ch, DMA_CSDP) | v << 16 : v;
    }
    return 0;
}

static void dma_write(uint32_t pa, unsigned size)
{
    uint32_t ch = (pa - DMA_BASE) / DMA_SPAN, off = (pa - DMA_BASE) % DMA_SPAN, ccr, sync;
    struct dch *c = &g_dch[ch];

    if (off != DMA_CCR && !(off == DMA_CSDP && size == 4u))
        return;
    ccr = dreg(ch, DMA_CCR);           // io.c stored the write already
    sync = ccr & DCCR_SYNC;
    c->sync = sync == DMA_MMC_TX || sync == DMA_MMC_RX ? sync : 0u;
    c->on = 0;
    c->ccr_off = 0;
    if (c->sync && (ccr & DCCR_ENABLE)) {
        dma_start(ch);
        dma_pump();
    }
}

uint32_t mmc_read(uint32_t pa, unsigned size, int *hit)
{
    uint32_t off = (pa - MMC_BASE) & ~3u;

    if (pa - DMA_BASE < DMA_CH * DMA_SPAN) {
        if (g_profile.enabled)
            g_profile.channel_io++;
        return dma_read(pa, size, hit);
    }
    if (g_profile.enabled)
        g_profile.card_io++;
    *hit = 1;
    switch (off) {
    case MMC_STAT: return live_stat();
    case MMC_IE: return g_m.ie;
    case MMC_DATA: return data_read();
    case MMC_BLEN: return g_m.blen;
    case MMC_NBLK: return g_m.nblk;
    case MMC_SYSS: return SYSS_DONE;
    default:
        if (off >= MMC_RSP0 && off < MMC_RSP_END)
            return g_m.rsp[(off - MMC_RSP0) / 4u];
        *hit = 0;                   // CON, CTO, BUF and the rest read back as written
        return 0;
    }
}

void mmc_write(uint32_t pa, unsigned size, uint32_t v)
{
    uint32_t off = (pa - MMC_BASE) & ~3u;

    if (pa - DMA_BASE < DMA_CH * DMA_SPAN) {
        if (g_profile.enabled)
            g_profile.channel_io++;
        dma_write(pa, size);
        return;
    }
    if (g_profile.enabled)
        g_profile.card_io++;
    v &= 0xFFFFu;
    switch (off) {
    case MMC_CMD: command(v); break;
    case MMC_ARGL: g_m.argl = (uint16_t)v; break;
    case MMC_ARGH: g_m.argh = (uint16_t)v; break;
    case MMC_STAT: g_m.stat &= (uint16_t)~v; break;
    case MMC_IE: g_m.ie = (uint16_t)v; break;
    case MMC_DATA: data_write(v); break;
    case MMC_BLEN: g_m.blen = (uint16_t)v; break;
    case MMC_NBLK: g_m.nblk = (uint16_t)v; break;
    case MMC_BUF:
        g_m.bufreg = v;
        dma_pump();
        break;
    case MMC_SYSC:
        if (v & SYSC_RESET) {               // soft reset of the controller (not the card)
            g_m.stat = g_m.ie = 0;
            data_stop();
        }
        break;
    default: break;
    }
}

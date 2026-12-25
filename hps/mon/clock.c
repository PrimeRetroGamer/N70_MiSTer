// SPDX-License-Identifier: GPL-3.0-or-later
// The modem's clock (resource 0x19).
//
// The phone's battery-backed clock is the modem's, in UTC (the phone adds its time zone). custom.ldd asks for
// it at boot (msg 0x0A, payload 00 00) and sets it when the user does (msg 0x01):
// after 00 01 (one block), the block 01 0c 01 03 (type 3: date and time), year (BE u16), month, day, hour,
// minute, second, 00. The read reply (msg 0x0B) carries that block and a status block 04 04 <status> 00:
// - asked at boot (0x50153DF8), it goes to custom.ldd's indication handler (0x50153F24), which wants payload
//   byte 0 = 1 and sets the system time from the first block (0x50153FF4);
// - asked for the RTC's state (request 3, 0x50152B54), the reply is parsed at 0x50152F30: more than 17 bytes,
//   byte 0 = 1, more than one block, a type 4 block at +0x0E; status 2 there reads as not valid, and Startup
//   then asks the user for the time.
// The set reply is msg 0x02. The time is MiSTer's UTC (n70ctl, at boot) plus the offset the phone last set,
// kept by n70ctl in clock.txt.
// Without an RTC board MiSTer's time comes from the network, often after the phone started. Up to the second read,
// 16 s after the start, n70ctl can still pass it on: the boot read is then answered again, with the time. After a
// second read without a time the user is being asked, and what they enter is not an offset to MiSTer's time: the
// phone keeps its own time until the next start.
#include "mon.h"
#include "modem.h"

#define DAY             86400u
enum { CLOCK_SET = 0x01, CLOCK_READ = 0x0A };

static uint64_t g_started;                  // global timer at the first reset: the moment of ST->clock_unix
static uint8_t g_request[ISI_HEADER];       // the boot clock request's header
static uint32_t g_unanswered;               // clock reads answered without a time

static uint32_t days_from_civil(uint32_t y, uint32_t m, uint32_t d)
{
    uint32_t era, yoe, doy, doe;

    y -= m <= 2u;
    era = y / 400u;
    yoe = y - era * 400u;
    doy = (153u * (m > 2u ? m - 3u : m + 9u) + 2u) / 5u + d - 1u;
    doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return era * 146097u + doe - 719468u;
}

void clock_date(uint32_t t, uint32_t *y, uint32_t *m, uint32_t *d)
{
    uint32_t z = t / DAY + 719468u, era, doe, yoe, doy, mp;

    era = z / 146097u;
    doe = z - era * 146097u;
    yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    mp = (5u * doy + 2u) / 153u;
    *d = doy - (153u * mp + 2u) / 5u + 1u;
    *m = mp < 10u ? mp + 3u : mp - 9u;
    *y = yoe + era * 400u + (*m <= 2u);
}

uint32_t clock_mister(void)
{
    if (!ST->clock_unix || g_unanswered > 1u)
        return 0;
    return ST->clock_unix + (uint32_t)((gtime() - g_started) / PL_GTIMER_HZ);
}

static void answer_read(const uint8_t *d, uint32_t t)
{
    uint8_t p[18];
    uint32_t y, mo, dd;

    t += (uint32_t)ST->clock_off;
    clock_date(t, &y, &mo, &dd);
    memset(p, 0, sizeof p);
    p[0] = 0x01;
    p[1] = 0x02;
    p[2] = 0x01;
    p[3] = 0x0C;
    p[4] = 0x01;
    p[5] = 0x03;
    p[6] = (uint8_t)(y >> 8);
    p[7] = (uint8_t)y;
    p[8] = (uint8_t)mo;
    p[9] = (uint8_t)dd;
    p[10] = (uint8_t)(t % DAY / 3600u);
    p[11] = (uint8_t)(t % 3600u / 60u);
    p[12] = (uint8_t)(t % 60u);
    p[14] = 0x04;
    p[15] = 0x04;
    p[16] = 0x01;       // valid
    isi_send(d, ISI_NEXT, p, sizeof p);
    mlog("ssi: clock read: %04u-%02u-%02u %02u:%02u:%02u (offset %d s)", y, mo, dd, p[10], p[11], p[12],
         (int)ST->clock_off);
}

// the same block as in the read reply, from +0x10 (seconds at +0x16 when sent)
static void set_time(const uint8_t *d, uint32_t n, uint32_t t)
{
    static const uint8_t ok[16];
    uint32_t y, mo, dd;

    y = (uint32_t)d[16] << 8 | d[17];
    mo = d[18];
    dd = d[19];
    if (y >= 1980u && y < 2100u && mo >= 1u && mo <= 12u && dd >= 1u && dd <= 31u && d[20] < 24u &&
        d[21] < 60u) {
        uint32_t s = n > 22u && d[22] < 60u ? d[22] : 0u;
        uint32_t set = days_from_civil(y, mo, dd) * DAY + d[20] * 3600u + d[21] * 60u + s;
        ST->clock_off = (int32_t)(set - t);
        ST->clock_gen++;
        mlog("ssi: clock set: %04u-%02u-%02u %02u:%02u:%02u (offset %d s)", y, mo, dd, d[20], d[21], s,
             (int)ST->clock_off);
    }
    isi_send(d, ISI_NEXT, ok, sizeof ok);
}

int clock_message(const uint8_t *d, uint32_t n)
{
    uint32_t msg = d[9], t = clock_mister();

    if (msg == CLOCK_READ && !t && g_unanswered < 2u) {
        memcpy(g_request, d, sizeof g_request);
        g_unanswered++;
    }
    if (msg == CLOCK_READ && t) {
        answer_read(d, t);
        return 1;
    }
    if (msg == CLOCK_SET && n >= 22u && t) {
        set_time(d, n, t);
        return 1;
    }
    return 0;
}

void clock_reset(void)
{
    if (!g_started)
        g_started = gtime();
    g_unanswered = 0;
}

// answers the boot read again once MiSTer's time is known
void clock_tick(void)
{
    if (g_unanswered != 1u || !ST->clock_unix)
        return;
    g_unanswered = 0;
    clock_message(g_request, sizeof g_request);
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Text log ring in non-cacheable DDR; n70ctl reads it from Linux (and over the network).
#include "mon.h"

#define LOG ((volatile struct n70log *)MON_VA_OF(PL_LOG_BASE))
#define LOG_DATA (PL_LOG_SIZE - sizeof(struct n70log))
#define GT (MON_PERIPH_VA + (PL_GTIMER_PA & 0xFFFFFu))

uint64_t gtime(void)
{
    uint32_t hi, lo, hi2;

    do {
        hi = rd32(GT + 4);
        lo = rd32(GT);
        hi2 = rd32(GT + 4);
    } while (hi != hi2);
    return (uint64_t)hi << 32 | lo;
}

// 1 if the ring header had been overwritten (it is then rewritten, keeping the head)
int log_check(void)
{
    if (LOG->magic == N70LOG_MAGIC && LOG->size == LOG_DATA)
        return 0;
    LOG->size = LOG_DATA;
    dsb();
    LOG->magic = N70LOG_MAGIC;
    return 1;
}

void log_init(void)
{
    LOG->size = LOG_DATA;
    LOG->head = 0;
    dsb();
    LOG->magic = N70LOG_MAGIC;
}

static void log_put(const char *s, int n)
{
    uint32_t h = LOG->head;
    int i;

    for (i = 0; i < n; i++)
        LOG->data[(h + (uint32_t)i) % LOG_DATA] = s[i];
    dsb();
    LOG->head = h + (uint32_t)n;
}

static int put_num(char *b, int cap, int n, uint32_t v, unsigned base, int width, char pad, int neg)
{
    char t[12];
    int k = 0;

    do {
        t[k++] = "0123456789abcdef"[v % base];
        v /= base;
    } while (v);
    if (neg)
        t[k++] = '-';
    while (k < width && k < (int)sizeof t)
        t[k++] = pad;
    while (k)
        if (n < cap)
            b[n++] = t[--k];
        else
            k--;
    return n;
}

int vfmt(char *b, int cap, const char *f, va_list ap)
{
    int n = 0;

    for (; *f; f++) {
        char pad = ' ';
        int width = 0;

        if (*f != '%') {
            if (n < cap)
                b[n++] = *f;
            continue;
        }
        f++;
        if (*f == '0')
            pad = '0', f++;
        while (*f >= '0' && *f <= '9')
            width = width * 10 + (*f++ - '0');
        if (*f == 'l')
            f++;
        switch (*f) {
        case 'x': case 'X': case 'p':
            n = put_num(b, cap, n, va_arg(ap, uint32_t), 16, width, pad, 0);
            break;
        case 'u':
            n = put_num(b, cap, n, va_arg(ap, uint32_t), 10, width, pad, 0);
            break;
        case 'd': {
            int32_t v = va_arg(ap, int32_t);
            n = put_num(b, cap, n, v < 0 ? (uint32_t)-v : (uint32_t)v, 10, width, pad, v < 0);
            break;
        }
        case 'c':
            if (n < cap)
                b[n++] = (char)va_arg(ap, int);
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            while (s && *s && n < cap)
                b[n++] = *s++;
            break;
        }
        case 0:
            return n;
        default:
            if (n < cap)
                b[n++] = *f;
        }
    }
    return n;
}

void logf(const char *fmt, ...)
{
    char b[256];
    va_list ap;
    uint32_t us = (uint32_t)(gtime() / 200u);  // PERIPHCLK 200 MHz
    int n;

    n = 0;
    {
        // "[sssss.uuuuuu] "
        char t[24];
        int k = 0;
        uint32_t s = us / 1000000u, f = us % 1000000u, d;
        t[k++] = '[';
        for (d = 10000; d; d /= 10)
            t[k++] = (char)('0' + s / d % 10);
        t[k++] = '.';
        for (d = 100000; d; d /= 10)
            t[k++] = (char)('0' + f / d % 10);
        t[k++] = ']';
        t[k++] = ' ';
        for (; n < k; n++)
            b[n] = t[n];
    }
    va_start(ap, fmt);
    n += vfmt(b + n, (int)sizeof b - 1 - n, fmt, ap);
    va_end(ap);
    b[n++] = '\n';
    log_put(b, n);
}

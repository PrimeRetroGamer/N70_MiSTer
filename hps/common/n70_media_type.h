// SPDX-License-Identifier: GPL-3.0-or-later
// Tells what kind of sound a Java app loads from its first bytes.
#ifndef N70_MEDIA_TYPE_H
#define N70_MEDIA_TYPE_H

// Only self-identifying byte streams can bypass the guest controllers.
// The decoder validates the entire file before the guest prefetch is skipped.
enum n70_media_type { N70_MEDIA_UNKNOWN, N70_MEDIA_MIDI, N70_MEDIA_WAV, N70_MEDIA_ENCODED };

static inline enum n70_media_type n70_media_type(const volatile unsigned char *p, unsigned n)
{
    if (n < 4)
        return N70_MEDIA_UNKNOWN;
    if (p[0] == 'M' && p[1] == 'T' && p[2] == 'h' && p[3] == 'd')
        return N70_MEDIA_MIDI;
    if (n >= 12 && p[0] == 'R' && p[1] == 'I' && p[2] == 'F') {
        if (p[3] == 'F' && p[8] == 'R' && p[9] == 'M' && p[10] == 'I' && p[11] == 'D')
            return N70_MEDIA_MIDI;
        if ((p[3] == 'F' || p[3] == 'X') &&
            p[8] == 'W' && p[9] == 'A' && p[10] == 'V' && p[11] == 'E')
            return N70_MEDIA_WAV;
    }
    if ((p[0] == '.' && p[1] == 's' && p[2] == 'n' && p[3] == 'd') ||
        (p[0] == '#' && p[1] == '!' && p[2] == 'A' && p[3] == 'M') ||
        (p[0] == 'I' && p[1] == 'D' && p[2] == '3') ||
        (p[0] == 'F' && p[1] == 'O' && p[2] == 'R' && p[3] == 'M') ||
        (p[0] == 0xFFu && (p[1] & 0xE0u) == 0xE0u) ||
        (n >= 8 && p[4] == 'f' && p[5] == 't' && p[6] == 'y' && p[7] == 'p'))
        return N70_MEDIA_ENCODED;
    return N70_MEDIA_UNKNOWN;
}

#endif

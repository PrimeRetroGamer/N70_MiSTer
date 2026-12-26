// SPDX-License-Identifier: GPL-3.0-or-later
// Takes the phone's own instrument bank out of its firmware image.
#include <fcntl.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include "rofs_dls.h"

enum { ROFS_CORE = 0x6F0000, ROFS_EXT = 0x1AE0000, ENTRY_HEADER = 30 };
struct bytes {
    const unsigned char *data;
    size_t size;
};

static size_t le(const unsigned char *p, unsigned n)
{
    size_t value = 0;
    for (unsigned i = 0; i < n; i++)
        value |= (size_t)p[i] << (8 * i);
    return value;
}

static struct bytes sub(struct bytes image, size_t start, size_t length)
{
    if (start > image.size || length > image.size - start)
        return (struct bytes){ NULL, 0 };
    return (struct bytes){ image.data + start, length };
}

static int match_name(const unsigned char *name, const char *target, size_t length)
{
    if (strlen(target) != length)
        return 0;
    for (size_t n = 0; n < length; n++) {
        unsigned c = name[n * 2];
        if (c >= 'A' && c <= 'Z')
            c += 'a' - 'A';
        if (name[n * 2 + 1] || c != (unsigned char)target[n])
            return 0;
    }
    return 1;
}

static struct bytes find_entry(struct bytes core, struct bytes entries, const char *target, int directory)
{
    size_t position = 0;
    while (entries.size - position >= ENTRY_HEADER) {
        const unsigned char *p = entries.data + position;
        size_t span = le(p, 2), name_offset = p[18], name_length = p[29];
        if (span < ENTRY_HEADER || span > entries.size - position)
            break;
        if (name_offset >= ENTRY_HEADER && name_offset <= span &&
            name_length * 2 <= span - name_offset && !!(p[19] & 0x10) == directory &&
            match_name(p + name_offset, target, name_length))
            return sub(core, le(p + 24, 4), le(p + 20, 4));
        position += span;
    }
    return (struct bytes){ NULL, 0 };
}

static struct bytes bank_bytes(struct bytes image)
{
    struct bytes ext = sub(image, ROFS_EXT, 48);
    if (!ext.data || memcmp(ext.data, "ROFx", 4))
        return (struct bytes){ NULL, 0 };
    struct bytes core = sub(image, ROFS_CORE, image.size - ROFS_CORE);
    size_t root_offset = le(ext.data + 8, 4);
    struct bytes header = sub(core, root_offset, 12);
    if (!header.data)
        return header;
    struct bytes dir = sub(core, root_offset, le(header.data, 2));
    const char *const paths[] = {"system", "data", "plugins"};
    for (size_t i = 0; i < sizeof paths / sizeof paths[0]; i++) {
        if (dir.size < 12 || dir.data[3] < 12 || dir.data[3] > dir.size)
            return (struct bytes){ NULL, 0 };
        size_t first = dir.data[3];
        dir = find_entry(core, sub(dir, first, dir.size - first), paths[i], 1);
    }
    if (dir.size < 12)
        return (struct bytes){ NULL, 0 };
    struct bytes entries = sub(core, le(dir.data + 4, 4), le(dir.data + 8, 4));
    return find_entry(core, entries, "ensb.dat", 0);
}

static unsigned char *decode_dls(const void *ape, size_t ape_size, size_t *dls_size)
{
    struct bytes bank = bank_bytes((struct bytes){ ape, ape_size });
    *dls_size = 0;
    if (bank.size < 4096 || bank.size > 1024 * 1024)
        return NULL;
    unsigned char *decoded = malloc(bank.size);
    if (!decoded)
        return NULL;
    unsigned char key[16];
    for (unsigned n = 0; n < sizeof key; n++) {
        unsigned histogram[256] = {0};
        unsigned max = 0;
        key[n] = 0;
        for (size_t i = n; i < 4096; i += sizeof key)
            histogram[bank.data[i]]++;
        for (size_t i = n; i < 4096; i += sizeof key) {
            unsigned char value = bank.data[i];
            if (histogram[value] > max) {
                max = histogram[value];
                key[n] = value;
            }
        }
    }
    for (size_t i = 0; i < bank.size; i++)
        decoded[i] = bank.data[i] ^ key[i % sizeof key];
    if (memcmp(decoded, "RIFF", 4) || memcmp(decoded + 8, "DLS ", 4) ||
        le(decoded + 4, 4) != bank.size - 8) {
        free(decoded);
        return NULL;
    }
    *dls_size = bank.size;
    return decoded;
}

unsigned char *n70_read_firmware_bank(const char *filename, size_t *length)
{
    int fd = open(filename, O_RDONLY);
    struct stat st;
    if (fd < 0 || fstat(fd, &st) || st.st_size <= 0 || st.st_size > 512 * 1024 * 1024) {
        if (fd >= 0)
            close(fd);
        return NULL;
    }
    size_t size = (size_t)st.st_size;
    void *image = mmap(NULL, size, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if (image == MAP_FAILED)
        return NULL;
    unsigned char *bank = decode_dls(image, size, length);
    munmap(image, size);
    return bank;
}

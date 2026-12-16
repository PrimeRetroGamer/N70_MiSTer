// SPDX-License-Identifier: GPL-3.0-or-later
// cc -std=gnu11 -O2 -Wall -Wextra test_nand_store.c -o /tmp/test_nand && /tmp/test_nand
// All writes are confined to a fresh subdirectory of the working directory.
#define _GNU_SOURCE
#include <assert.h>
#include <sys/wait.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

static const char *cut;
static int fail_sync;
static void step(const char *where)
{
    if (cut && !strcmp(where, cut)) _exit(77);
}

static int test_fsync(int fd)
{
    if (fail_sync && --fail_sync == 0) { errno = EIO; return -1; }
    return fsync(fd);
}

static int test_syncfs(int fd)
{
    if (fail_sync && --fail_sync == 0) { errno = EIO; return -1; }
    return syncfs(fd);
}

#define NAND_TEST_STEP step
#define fsync test_fsync
#define syncfs test_syncfs
#include "nand_store.c"
#undef fsync
#undef syncfs

static uint8_t marks[PL_NAND_BLOCKS];
static unsigned changed[] = {0, 31, PL_NAND_BLOCKS-1};
static int version, redirty, fail_read;

static int sample(unsigned b, void *out)
{
    if (fail_read && b == 31) return -1;
    if (redirty && b == 31) marks[b] = 1;
    memset(out, (b + version) & 255, PL_NAND_BLOCK);
    return 0;
}

static void mark(void)
{
    for (unsigned i = 0; i < 3; i++) marks[changed[i]] = 1;
}

static void check(int expected)
{
    int fd = open("nand.raw", O_RDONLY);
    uint8_t data[PL_NAND_BLOCK], ref[PL_NAND_BLOCK];
    struct stat st;
    assert(fd >= 0 && !fstat(fd, &st) && st.st_size == PL_NAND_SIZE);
    for (unsigned i = 0; i < PL_NAND_BLOCKS; i++) {
        int v = (i == 0 || i == 31 || i == PL_NAND_BLOCKS-1) ? expected : 0;
        memset(ref, (i + v) & 255, sizeof ref);
        assert(!transfer(fd, data, sizeof data, i * PL_NAND_BLOCK, 0));
        assert(!memcmp(ref, data, sizeof data));
    }
    assert(!close(fd));
}

static void interrupt(const char *stage, int replay)
{
    pid_t pid = fork();
    assert(pid >= 0);
    if (!pid) {
        cut = stage;
        mark();
        if (replay) nand_recover("nand.raw");
        else nand_commit("nand.raw", marks, NULL, sample);
        _exit(1);
    }
    int status;
    assert(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 77);
}

int main(void)
{
    char dir[] = "nand-test-XXXXXX";
    assert(mkdtemp(dir) && !chdir(dir));
    assert(!nand_recover("nand.raw"));
    assert(nand_commit("nand.raw", marks, NULL, sample) == PL_NAND_BLOCKS);
    assert(nand_recover("nand.raw") == 1);
    assert(!nand_commit("nand.raw", marks, NULL, sample));
    check(0);

    const char *stages[] = {"tmp", "published", "block", "image", "unlink"};
    for (unsigned i = 0; i < 5; i++) {
        version = i+1;
        interrupt(stages[i], 0);
        if (i == 1) {
            struct stat st;
            assert(!stat("nand.raw.wal", &st) && st.st_size == 20 + 3 * (4 + PL_NAND_BLOCK));
            check(0);
            interrupt("block", 1);
        }
        assert(nand_recover("nand.raw") == 1);
        assert(nand_recover("nand.raw") == 1);
        assert(access("nand.raw.wal", F_OK) && errno == ENOENT);
        check(i ? version : 0);
    }
    for (int i = 1; i <= 4; i++) {
        mark();
        fail_sync = i;
        version++;
        assert(nand_commit("nand.raw", marks, NULL, sample) < 0);
        assert(marks[0] && marks[31] && marks[PL_NAND_BLOCKS-1]);
        assert(nand_recover("nand.raw") == 1);
        check(i == 1 ? version - 1 : version);
    }
    mark();
    fail_read = 1;
    assert(nand_commit("nand.raw", marks, NULL, sample) < 0);
    assert(marks[0] && marks[31] && marks[PL_NAND_BLOCKS-1]);
    fail_read = 0;
    redirty = 1;
    assert(nand_commit("nand.raw", marks, NULL, sample) == 3);
    assert(!marks[0] && marks[31] && !marks[PL_NAND_BLOCKS-1]);
    redirty = 0;
    check(version);

    version++;
    interrupt("published", 0);
    int fd = open("nand.raw.wal", O_RDWR);
    uint8_t c;
    assert(fd >= 0 && pread(fd, &c, 1, 200) == 1);
    c ^= 1;
    assert(pwrite(fd, &c, 1, 200) == 1);
    assert(nand_recover("nand.raw") < 0);
    check(version - 1);
    assert(!ftruncate(fd, 10) && !close(fd));
    assert(nand_recover("nand.raw") < 0);
    assert(!unlink("nand.raw"));
    assert(nand_recover("nand.raw") < 0);
    assert(!unlink("nand.raw.wal"));
    fd = open("nand.raw", O_CREAT | O_WRONLY, 0600);
    assert(fd >= 0 && !close(fd) && nand_recover("nand.raw") < 0);
    assert(!unlink("nand.raw") && !chdir("..") && !rmdir(dir));
    puts("PASS: N70 NAND journal crash, recovery, corruption and retry tests");
    return 0;
}

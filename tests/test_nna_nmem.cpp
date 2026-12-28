/*
 * test_nna_nmem.cpp -- host tests of the nmem= reader in
 * src/hal_ivs_nmem.h, on command lines written to a file.
 *
 *   make -C tests test_nna_nmem && tests/test_nna_nmem
 */

#include "hal_ivs_nmem.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <unistd.h>

static int failures;

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                 \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

static std::string path;

/* nna_nmem_size() of a command line holding text */
static long long size_of(const char *text)
{
    FILE *f = fopen(path.c_str(), "w");
    if (!f) {
        perror(path.c_str());
        exit(1);
    }
    fputs(text, f);
    fclose(f);
    return nna_nmem_size(path.c_str());
}

int main(void)
{
    char tmpl[] = "/tmp/test_nna_nmem.XXXXXX";
    int fd = mkstemp(tmpl);
    if (fd < 0) {
        perror("mkstemp");
        return 1;
    }
    close(fd);
    path = tmpl;

    /* no file */
    CHECK(nna_nmem_size("/nonexistent/cmdline") == -1);

    /* no nmem= */
    CHECK(size_of("") == 0);
    CHECK(size_of("console=ttyS1,115200n8 mem=64M@0x0 rmem=64M@0x4000000\n") == 0);

    /* the forms Thingino and the vendor boot loaders write */
    CHECK(size_of("mem=64M@0x0 rmem=44M@0x4000000 nmem=20M@0x6c00000\n") == 20LL << 20);
    CHECK(size_of("mem=100M@0x0 rmem=20M@0x6400000 nmem=8M@0x7800000 init=/init\n") == 8LL << 20);
    CHECK(size_of("nmem=32M@0xc000000") == 32LL << 20);
    CHECK(size_of("nmem=16384K@0x7000000 quiet") == 16384LL << 10);
    CHECK(size_of("nmem=1G") == 1LL << 30);
    CHECK(size_of("nmem=8m@0x7800000") == 8LL << 20);

    /* bytes, decimal and hex, without an address */
    CHECK(size_of("nmem=8388608") == 8388608);
    CHECK(size_of("nmem=0x800000\n") == 0x800000);

    /* the first nmem= is the one read */
    CHECK(size_of("nmem=20M@0x6c00000 nmem=8M@0x7800000") == 20LL << 20);

    /* another parameter that ends in nmem= is not it */
    CHECK(size_of("xnmem=4M nmem=12M@0x6000000") == 12LL << 20);
    CHECK(size_of("foo.nmem=4M") == 0);

    /* not a size */
    CHECK(size_of("nmem=") == -1);
    CHECK(size_of("nmem=@0x6c00000") == -1);
    CHECK(size_of("nmem=-8M") == -1);
    CHECK(size_of("nmem=8X@0x6c00000") == -1);
    CHECK(size_of("nmem=99999999999999999999M") == -1);

    /* what a create needs: forward memory, the NV12 frame, the reserve */
    CHECK(nna_nmem_need(0, 0, 0) == NNA_NMEM_RESERVE);
    CHECK(nna_nmem_need(16490816, 640, 360) == 16490816 + 345600 + NNA_NMEM_RESERVE);
    CHECK(nna_nmem_need(12624960, 2560, 1440) == 12624960 + 5529600LL + NNA_NMEM_RESERVE);

    /* the emulated T41 runs: the 640x640 model (16490816) and ours at
     * 640x384 (12624960), each on a 640x360 frame */
    CHECK(!nna_nmem_fits(8LL << 20, 16490816, 640, 360));     /* ended the process */
    CHECK(!nna_nmem_fits(8LL << 20, 12624960, 640, 360));     /* ended the process */
    CHECK(!nna_nmem_fits(16100LL << 10, 16490816, 640, 360)); /* ended the process */
    CHECK(!nna_nmem_fits(16105LL << 10, 16490816, 640, 360)); /* ended the process */
    CHECK(!nna_nmem_fits(16LL << 20, 16490816, 640, 360));    /* no nmem for the frame */
    CHECK(nna_nmem_fits(16100LL << 10, 12624960, 640, 360));  /* ran */
    CHECK(nna_nmem_fits(18LL << 20, 16490816, 640, 360));     /* ran */
    CHECK(nna_nmem_fits(20LL << 20, 12624960, 640, 360));     /* a Cam v4 with nmem=20M */

    /* the boundary: exactly enough fits, a byte less does not */
    long long need = nna_nmem_need(16490816, 640, 360);
    CHECK(nna_nmem_fits(need, 16490816, 640, 360));
    CHECK(!nna_nmem_fits(need - 1, 16490816, 640, 360));

    /* nmem not known: never refuse */
    CHECK(nna_nmem_fits(0, 16490816, 640, 360));
    CHECK(nna_nmem_fits(-1, 16490816, 640, 360));

    unlink(path.c_str());
    if (failures) {
        printf("test_nna_nmem: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_nna_nmem: ok\n");
    return 0;
}

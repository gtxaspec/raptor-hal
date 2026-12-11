/*
 * hal_ivs_nmem.h -- the size of the NNA's memory (nmem) from the kernel
 * command line
 *
 * The Uranus runtime takes a model's forward memory from the nmem=
 * reservation on the model's first get_input/get_output/run. When it
 * does not fit, the runtime ends the process with exit(1), with no error
 * back to the caller; in rvd that takes the video daemon down. Reading
 * the reservation's size first lets the backend refuse such a model,
 * with a log line.
 *
 * The frame the backend copies in is in nmem too; when it does not fit,
 * the runtime returns no memory instead of ending the process, but the
 * model cannot run either, so it counts toward what a create needs.
 *
 * nna_nmem_size() takes the path of the command line so the host tests
 * can run it on a file of their own.
 */

#ifndef HAL_IVS_NMEM_H
#define HAL_IVS_NMEM_H

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * The size in bytes of the first nmem=<size>[K|M|G][@<addr>] on the
 * command line in path; 0 if there is none, -1 if path cannot be read or
 * the size is not a number.
 */
static inline long long nna_nmem_size(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    char line[4096];
    size_t n = fread(line, 1, sizeof(line) - 1, f);
    fclose(f);
    line[n] = '\0';

    const char *p = line;
    while ((p = strstr(p, "nmem=")) != NULL) {
        if (p == line || isspace((unsigned char)p[-1]))
            break;
        p += 5;
    }
    if (!p)
        return 0;
    p += 5;

    char *end;
    unsigned long long v = strtoull(p, &end, 0);
    if (end == p || *p == '-')
        return -1;
    int shift = 0;
    switch (*end) {
    case 'G':
    case 'g':
        shift = 30;
        end++;
        break;
    case 'M':
    case 'm':
        shift = 20;
        end++;
        break;
    case 'K':
    case 'k':
        shift = 10;
        end++;
        break;
    }
    if (*end != '\0' && *end != '@' && !isspace((unsigned char)*end))
        return -1;
    if (v > (unsigned long long)(0x7fffffffffffffffLL >> shift))
        return -1;
    return (long long)(v << shift);
}

/*
 * nmem the runtime takes besides the forward memory. On the emulated T41
 * (Magik 3.1.7's uclibc runtime) a model with 16490816 bytes of forward
 * memory ended the process at its first get_input with 67264 bytes of
 * nmem left over and got past it with 130752; this keeps twice that.
 */
#define NNA_NMEM_RESERVE (256 * 1024)

/*
 * The nmem a create needs: the model's forward memory, the NV12 frame the
 * backend copies each frame into, and the reserve.
 */
static inline long long nna_nmem_need(long long forward, int width, int height)
{
    return forward + (long long)width * height * 3 / 2 + NNA_NMEM_RESERVE;
}

/*
 * 1 if a create needs no more than nmem bytes, 0 if it needs more; 1 too
 * when nmem is not known (0 or less), so an unread command line never
 * refuses a model.
 */
static inline int nna_nmem_fits(long long nmem, long long forward, int width, int height)
{
    return nmem <= 0 || nna_nmem_need(forward, width, height) <= nmem;
}

#endif /* HAL_IVS_NMEM_H */

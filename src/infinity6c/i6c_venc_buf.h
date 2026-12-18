/*
 * infinity6c/i6c_venc_buf.h -- how big an encoder channel's bitstream buffer is
 *
 * MI_VENC_CreateChn takes the size of the channel's output (bitstream) ring in
 * its attribute's buf_size. The backend used to pass width x height, one byte a
 * pixel, the vendor's rule of thumb -- 4.81 MiB of MMA for a 2592x1944 main
 * that averages about 20 kB a frame at the JL12D2's 3 Mbit/s, and the driver
 * allocates twice the figure for an MJPEG channel (a JL12D2, 2026-11-24:
 * venc-ring-mem0 0x4cf000 for the main, venc-ring-mem2 0x258000 for a 1280x960
 * JPEG). The ring only has to hold the frames rvd has not fetched yet, and the
 * driver's own minimum on that unit was 6863 bytes (MinAllocSize).
 *
 * So the default for H.26x is a quarter of that, with a floor that keeps a small
 * stream's ring at least as roomy as half a megabyte and never above the old
 * size. Fixed-QP H.26x keeps the old size: with no rate control there is no
 * bound on a frame. JPEG keeps it too: a JPEG's size follows its pixels and its
 * quality, not a bitrate -- 506 kB for 1280x960 at quality 75 on
 * a JL12D2, and a 2592x1944 snapshot did not fit a quarter (every frame
 * dropped, IsrBufFullCnt). RSS_I6C_VENC_BUF_DIV picks the divisor (1 restores the old size, 2, 4);
 * a config that names buf_size wins over all of it.
 *
 * Pure, so tests/t_venc_buf_i6c.c can check it without a target.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef I6C_VENC_BUF_H
#define I6C_VENC_BUF_H

#define I6C_VENC_BUF_DIV_DEFAULT 4u
#define I6C_VENC_BUF_MIN (512u * 1024u)

/* True when the environment string is exactly 1, 2 or 4. */
static inline int i6c_venc_buf_div_valid(const char *env)
{
    return env && env[0] && !env[1] && (env[0] == '1' || env[0] == '2' || env[0] == '4');
}

/* The divisor from its environment string: 1, 2 or 4, anything else the default. */
static inline unsigned int i6c_venc_buf_div(const char *env)
{
    if (i6c_venc_buf_div_valid(env))
        return (unsigned int)(env[0] - '0');
    return I6C_VENC_BUF_DIV_DEFAULT;
}

/*
 * The buf_size for a channel: `requested` when the config names one; width x
 * height when `keep` (JPEG, fixed-QP H.26x) or div is 1; else width x height /
 * div, at least I6C_VENC_BUF_MIN and at most width x height.
 */
static inline unsigned int i6c_venc_buf_size(unsigned int width, unsigned int height,
                                             unsigned int requested, int keep, unsigned int div)
{
    unsigned int px = width * height;
    unsigned int size;

    if (requested)
        return requested;
    if (keep || div <= 1)
        return px;

    size = px / div;
    if (size < I6C_VENC_BUF_MIN)
        size = I6C_VENC_BUF_MIN;
    if (size > px)
        size = px;
    return size;
}

#endif /* I6C_VENC_BUF_H */

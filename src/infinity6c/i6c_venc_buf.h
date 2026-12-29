/*
 * infinity6c/i6c_venc_buf.h -- how big an encoder channel's bitstream buffer is
 *
 * MI_VENC_CreateChn takes the size of the channel's output (bitstream) ring in
 * its attribute's buf_size. The backend used to pass width x height, one byte a
 * pixel -- 4.81 MiB of MMA for a 2592x1944 main that averages about 20 kB a frame
 * at the JL12D2's 3 Mbit/s, and the driver allocates twice the figure for an MJPEG
 * channel (a JL12D2, 2026-11-24: venc-ring-mem0 0x4cf000 for the main,
 * venc-ring-mem2 0x258000 for a 1280x960 JPEG). The ring only has to hold the
 * frames rvd has not fetched yet, and the driver's own minimum on that unit was
 * 6863 bytes (MinAllocSize).
 *
 * The ring also has to hold the largest single frame. A keyframe that does not
 * fit is dropped, no MI call fails, and the stream stays stopped until the rate
 * control changes; a keyframe request may not bring it back. A quarter of a byte a
 * pixel was too small: on a Tapo C120 (1920x1080 at 6 Mbit/s, 512 KiB) a sharpening
 * picture stopped the main, where half a byte a pixel took a 634 KiB keyframe
 * (2026-12-23). A steady noisy picture lost one or two frames a second on an
 * MC-A85, from 6 Mbit/s at 1920x1080, with keyframes from about half the ring up.
 *
 * So the default for H.26x is half the old size, with a floor of 1 MiB for the
 * smaller pictures and never above the old size. Half is the default the vendor's
 * VENC document gives for this chip; the same document recommends 1.5 bytes a
 * pixel. Half makes the stop less likely and does not rule it out, and from
 * about 16 Mbit/s at 1920x1080 or 26 at 2560x1440 it can still lose a frame or two
 * a second where the old size loses none. The floor wins below 2048x2048 pixels at
 * a divisor of 4, so 4 differs from 2 only for a main above 1920x1080.
 *
 * Fixed-QP H.26x keeps the old size: with no rate control there is no bound on a
 * frame. That is for a channel created so; a change to fixed QP at run time keeps
 * the ring the channel has. JPEG keeps the old size too, up to 4 MiB: a JPEG's size
 * follows its pixels and its quality, not a bitrate -- 506 kB for 1280x960 at
 * quality 75 on a JL12D2, and a 2592x1944 snapshot did not fit a quarter (every
 * frame dropped, IsrBufFullCnt). The driver allocates the figure twice, 15.8 MiB
 * for a 3840x2160 JPEG without the limit, and rvd's snapshot ring at that size
 * holds 4 MiB, so a larger snapshot was encoded and then refused. A video stream
 * in MJPEG has a ring of up to 8 MiB and gets the same limit.
 * RSS_I6C_VENC_BUF_DIV picks the divisor for H.26x (1 restores the old size, 2, 4);
 * a config that names buf_size wins over all of it.
 *
 * Pure, so tests/t_venc_buf_i6c.c can check it without a target.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef I6C_VENC_BUF_H
#define I6C_VENC_BUF_H

#define I6C_VENC_BUF_DIV_DEFAULT 2u
#define I6C_VENC_BUF_MIN (1024u * 1024u)
#define I6C_VENC_BUF_JPEG_MAX (4u * 1024u * 1024u)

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
 * height when `keep` (fixed-QP H.26x) or div is 1; else width x height /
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

/* The same for a JPEG channel: width x height, at most I6C_VENC_BUF_JPEG_MAX. */
static inline unsigned int i6c_venc_buf_size_jpeg(unsigned int width, unsigned int height,
                                                  unsigned int requested)
{
    unsigned int px = width * height;

    if (requested)
        return requested;
    return px > I6C_VENC_BUF_JPEG_MAX ? I6C_VENC_BUF_JPEG_MAX : px;
}

#endif /* I6C_VENC_BUF_H */

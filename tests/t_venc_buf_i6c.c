/*
 * tests/t_venc_buf_i6c.c -- the Infinity6C encoder bitstream buffer size
 * (src/infinity6c/i6c_venc_buf.h). No HAL, no MI, no target:
 *
 *   cc -std=c11 -Wall -Wextra -Werror -Isrc/infinity6c -o /tmp/t_venc_buf_i6c \
 *      tests/t_venc_buf_i6c.c && /tmp/t_venc_buf_i6c
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdio.h>

#include "i6c_venc_buf.h"

static int failures;

#define CHECK_EQ(got, want, what)                                                                  \
    do {                                                                                           \
        unsigned int g_ = (got), w_ = (want);                                                      \
        if (g_ != w_) {                                                                            \
            printf("FAIL %s:%d: %s: got %u, want %u\n", __FILE__, __LINE__, what, g_, w_);         \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

int main(void)
{
    /* The divisor's environment string. */
    CHECK_EQ(i6c_venc_buf_div(NULL), 2, "unset");
    CHECK_EQ(i6c_venc_buf_div(""), 2, "empty");
    CHECK_EQ(i6c_venc_buf_div("1"), 1, "1");
    CHECK_EQ(i6c_venc_buf_div("2"), 2, "2");
    CHECK_EQ(i6c_venc_buf_div("4"), 4, "4");
    CHECK_EQ(i6c_venc_buf_div("3"), 2, "3 is not offered");
    CHECK_EQ(i6c_venc_buf_div("8"), 2, "8 is not offered");
    CHECK_EQ(i6c_venc_buf_div("44"), 2, "two digits");
    CHECK_EQ(i6c_venc_buf_div("x"), 2, "not a number");

    /* The JL12D2's streams and a 4K main at the default half. */
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 2), 2519424, "5 MP main");
    CHECK_EQ(i6c_venc_buf_size(1280, 960, 0, 0, 2), 1048576, "1280x960 sub: the floor");
    CHECK_EQ(i6c_venc_buf_size(3840, 2160, 0, 0, 2), 4147200, "4K main");

    /* A 1080p main holds the 634 KiB keyframe a C120 made, at any divisor. */
    CHECK_EQ(i6c_venc_buf_size(1920, 1080, 0, 0, 2), 1048576, "1080p main: the floor");
    CHECK_EQ(i6c_venc_buf_size(1920, 1080, 0, 0, 4), 1048576, "1080p main, div 4: the floor");

    /* The floor never raises a small stream past its old size. */
    CHECK_EQ(i6c_venc_buf_size(640, 360, 0, 0, 2), 230400, "640x360: capped at w x h");
    CHECK_EQ(i6c_venc_buf_size(960, 540, 0, 0, 2), 518400, "960x540: capped at w x h");
    CHECK_EQ(i6c_venc_buf_size(1280, 720, 0, 0, 2), 921600, "1280x720: capped at w x h");

    /* The old size: a divisor of 1, fixed QP, or a size the config names. */
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 1), 5038848, "div 1");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 1, 4), 5038848, "fixed QP");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 777777, 0, 4), 777777, "buf_size named");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 777777, 1, 1), 777777, "buf_size beats fixed QP");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 4), 1259712, "div 4");

    /* JPEG: a byte per pixel up to 4 MiB, whatever the divisor. */
    CHECK_EQ(i6c_venc_buf_size_jpeg(3840, 2160, 0), 4194304, "4K JPEG: the limit");
    CHECK_EQ(i6c_venc_buf_size_jpeg(2592, 1944, 0), 4194304, "5 MP JPEG: the limit");
    CHECK_EQ(i6c_venc_buf_size_jpeg(2560, 1640, 0), 4194304, "just over: the limit");
    CHECK_EQ(i6c_venc_buf_size_jpeg(2048, 2048, 0), 4194304, "4 MiB exactly");
    CHECK_EQ(i6c_venc_buf_size_jpeg(2560, 1638, 0), 4193280, "just under: w x h");
    CHECK_EQ(i6c_venc_buf_size_jpeg(2560, 1440, 0), 3686400, "1440p JPEG: w x h");
    CHECK_EQ(i6c_venc_buf_size_jpeg(960, 540, 0), 518400, "960x540 JPEG: w x h");
    CHECK_EQ(i6c_venc_buf_size_jpeg(3840, 2160, 777777), 777777, "JPEG buf_size named");

    if (failures) {
        printf("%d failure(s)\n", failures);
        return 1;
    }
    printf("t_venc_buf_i6c: all passed\n");
    return 0;
}

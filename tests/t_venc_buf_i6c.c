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
    CHECK_EQ(i6c_venc_buf_div(NULL), 4, "unset");
    CHECK_EQ(i6c_venc_buf_div(""), 4, "empty");
    CHECK_EQ(i6c_venc_buf_div("1"), 1, "1");
    CHECK_EQ(i6c_venc_buf_div("2"), 2, "2");
    CHECK_EQ(i6c_venc_buf_div("4"), 4, "4");
    CHECK_EQ(i6c_venc_buf_div("3"), 4, "3 is not offered");
    CHECK_EQ(i6c_venc_buf_div("8"), 4, "8 is not offered");
    CHECK_EQ(i6c_venc_buf_div("44"), 4, "two digits");
    CHECK_EQ(i6c_venc_buf_div("x"), 4, "not a number");

    /* The JL12D2's streams at the default quarter. */
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 4), 1259712, "5 MP main");
    CHECK_EQ(i6c_venc_buf_size(1280, 960, 0, 0, 4), 524288, "1280x960 sub: the floor");
    CHECK_EQ(i6c_venc_buf_size(3840, 2160, 0, 0, 4), 2073600, "4K main");

    /* The floor never raises a small stream past its old size. */
    CHECK_EQ(i6c_venc_buf_size(640, 360, 0, 0, 4), 230400, "640x360: capped at w x h");
    CHECK_EQ(i6c_venc_buf_size(960, 720, 0, 0, 4), 524288, "960x720: the floor");

    /* The old size: a divisor of 1, fixed QP, or a size the config names. */
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 1), 5038848, "div 1");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 1, 4), 5038848, "fixed QP or JPEG");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 777777, 0, 4), 777777, "buf_size named");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 777777, 1, 1), 777777, "buf_size beats fixed QP");
    CHECK_EQ(i6c_venc_buf_size(2592, 1944, 0, 0, 2), 2519424, "div 2");

    if (failures) {
        printf("%d failure(s)\n", failures);
        return 1;
    }
    printf("t_venc_buf_i6c: all passed\n");
    return 0;
}

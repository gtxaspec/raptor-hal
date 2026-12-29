/* ojzdl MXU2 kernels: shared T31 MXU2 kernel interface used by ojzdl.c and tools/ogx.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */
#ifndef OJZDL_MXU2_KERNELS_H
#define OJZDL_MXU2_KERNELS_H

#include <stddef.h>
#include <stdint.h>

#if defined(__mips__) && defined(OJZDL_MXU2)
#define OJZDL_HAVE_MXU2 1
#else
#define OJZDL_HAVE_MXU2 0
#endif

#if OJZDL_HAVE_MXU2
/* 1x1 conv on whole blocks of 4 pixels; returns the pixels done (npx & ~3).
 * Needs ci % 16 == 0, co % 16 == 0, every shift in 0..15. Weights: the
 * MXU2-blocked blob as stored in the model; bias/mult/shift: raw int16 blobs.
 * Output pixel p at dst + p * dst_stride (co, or more to write into a wider blob). */
size_t ojzdl_pw_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *wp, int co,
                     const uint8_t *bias, const uint8_t *mult, const uint8_t *shift,
                     int bits, int8_t *dst, size_t dst_stride);

/* Depthwise 3x3, one output row from three pre-padded row pointers r0..r2
 * (stride 1 or 2). Needs c % 16 == 0, shifts 0..15, pad-slot weight 0.
 * wt: v5 block layout. */
void ojzdl_dw_row_mxu2(const int8_t *r0, const int8_t *r1, const int8_t *r2, int wo, int c,
                       int stride, const int8_t *wt, const uint8_t *bias, const uint8_t *mult,
                       const uint8_t *shift, int bits, int8_t *dst);

/* First conv (3x3, cin 3), one output row from three pre-padded row pointers r0..r2,
 * whole blocks of 4 pixels; returns pixels done. pstride: bytes between output pixels
 * (sw * cin); qtab: per output group 12 x int32[4] = bias, mult, shift for outputs
 * {0,2,4,6}, {1,3,5,7}, {8,..,14}, {9,..,15}; dst: the output row. Needs slot-9 weights 0,
 * |acc| <= 32767, |bias| < 2^31 - 2^15 and shifts 0..31 (checked by caller). */
size_t ojzdl_first_mxu2(const int8_t *r0, const int8_t *r1, const int8_t *r2, int wo, int pstride,
                        const int8_t *wt, int per_group, int co, const int32_t *qtab,
                        int bits, int8_t *dst);

/* 2x2/2 max-pool of input rows a, b (w x c) into one output row; c % 16 == 0. */
void ojzdl_pool2_mxu2(const int8_t *a, const int8_t *b, int w, int c, int8_t *dst);

/* Head dot products, exact int32: acc[px][o] = sum x[px][c] * w[o][c].
 * Needs ci % 16 == 0 and every pair sum within int16 (checked by caller). */
void ojzdl_head_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc);
/* the same for ci <= 256: each pixel's input stays in registers, 4 outputs per pass */
void ojzdl_head4_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc);
/* the same sums for any ci % 16 == 0: blocks of 4 pixels x 4 outputs, each chunk's loads
 * shared by 16 dot products; leftover outputs in C, leftover pixels by the kernels above */
void ojzdl_head4x4_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc);

/* type 78 eltwise, n % 16 == 0 part; needs bits_in <= 6; returns bytes done */
size_t ojzdl_add_mxu2(const int8_t *a, const int8_t *b, size_t n, int bits_in, int bits_out, int8_t *dst);
/* the same over npx pixels of c bytes (inputs contiguous), output pixel p at dst + p * dst_stride;
 * returns the bytes done per pixel (c & ~15) */
size_t ojzdl_add_rows_mxu2(const int8_t *a, const int8_t *b, size_t npx, size_t c, int bits_in, int bits_out,
                           int8_t *dst, size_t dst_stride);

/* dst = rgb - 128 for the first n & ~15 bytes; returns bytes done. */
size_t ojzdl_input_mxu2(const uint8_t *rgb, size_t n, int8_t *dst);

/* Vector float head epilogue: out[p][c] = (float)(acc[p][c] + bias[c]) * scale[c]. */
void ojzdl_head_scale_mxu2(const int32_t *acc, size_t npx, int co,
                           const int32_t *bias, const float *scale, float *out);

/* Fast MXU2 strided row copy (Concat / Slice): copies nrows of row_bytes each. */
void ojzdl_copy_rows_mxu2(void *dst, size_t dst_stride, const void *src, size_t src_stride,
                          size_t row_bytes, size_t nrows);

/* resize vertical pass, 16 bytes at a time; returns bytes done (n & ~15) */
size_t ojzdl_vresize_mxu2(const int16_t *r0, const int16_t *r1, int b0, int b1, uint8_t *dst, size_t n);

/* resize: one NV12 row (luma y, its chroma row uv) -> interleaved RGB, as the C path's
 * nv12_row; 16 pixels at a time, returns pixels done (w & ~15) */
size_t ojzdl_nv12_rgb_mxu2(const uint8_t *y, const uint8_t *uv, size_t w, uint8_t *rgb);

/* resize horizontal pass: nblk blocks of 8 outputs, block b from the 32 bytes at src + base[b]
 * with the 48-byte table tab + 48 b (ojzdl_resize.c mxu2_tables); base[b] < 0: block left to C */
void ojzdl_hresize_mxu2(const uint8_t *src, const int *base, const uint8_t *tab, int nblk, int16_t *dst);

/* Modular int16 DADDS.h 1x1 conv + exact qs_fit epilogue (blocks of 4 px x 32 outputs, a last
 * group of 16 in 4 x 16; L1 pixel chunks for large inputs with small weights).
 * Needs ci % 16 == 0, co % 16 == 0, raw u8 inputs in [x_lo, x_hi] <= 127,
 * S_max - S_min <= 65535 per channel, every rcp >= 0 (qs_fit_rcp) and 0 <= lo <= hi.
 * Output pixel p at dst + p * dst_stride. Returns pixels done (npx & ~3). */
size_t ojzdl_pw_dadds_qs_mxu2(const uint8_t *x, size_t npx, int ci, const int8_t *wp, int co,
                              const int16_t *mid16, const int32_t *bfp, const float *rcpp,
                              int lo, int hi, uint8_t *dst, size_t dst_stride);

/* Modular int16 DADDS.h 3x3 depthwise row + exact qs_fit epilogue (stride 1 or 2), two output
 * pixels per block; rows over 16 KB go in column chunks.
 * Needs c % 16 == 0, pad-slot weight 0, raw u8 rows in [x_lo, x_hi] <= 127 of at least
 * (wo - 1) * stride + 3 pixels, S_max - S_min <= 65535 per channel, every rcp >= 0 (qs_fit_rcp)
 * and 0 <= lo <= hi. Output pixel ox at dst + ox * dst_stride. */
void ojzdl_dw_row_dadds_qs_mxu2(const uint8_t *r0, const uint8_t *r1, const uint8_t *r2, int wo, int c,
                                int stride, const int8_t *wt, const int16_t *mid16, const int32_t *bfp,
                                const float *rcpp, int lo, int hi, uint8_t *dst, size_t dst_stride);
#endif

#endif

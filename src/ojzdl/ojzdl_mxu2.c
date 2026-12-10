/* ojzdl MXU2 kernels (T31). Same results as the C path in ojzdl.c, bit for bit;
 * the gate (gate.sh, and the v3 run) is what proves it.
 *
 * Register map, 1x1 conv, 4 x 16 block (pw16_block; the 4 x 32 map is above PW32_STEP):
 *   v0..v7   accumulators, pixel p: v(2p) = outputs 0..7, v(2p+1) = outputs 8..15
 *   v8, v9   weight block halves (16 outputs x 2 inputs = 32 bytes)
 *   v10..v13 16 input bytes (8 pairs) of pixels 0..3
 *   v14..v17 broadcast input pair per pixel; reused as temps in requant
 *   v18,v19  bias  (int16, outputs 0..7 / 8..15)
 *   v20,v21  mult  (int16)
 *   v22,v23  shift (int16)
 *   v24      2^(bits-1)      v25  narrowing selector
 *   v26      zero            v27  2^(bits-1) - 1
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */
#include "ojzdl_mxu2.h"

#if OJZDL_HAVE_MXU2

#include <string.h>

#include "mxu2.h"

/* SHUFV selector: low bytes of lo (t) halfwords, then of hi (s) [mxu2.h SHUFV] */
static const uint8_t narrow_sel[16] __attribute__((aligned(16))) = {
	0, 4, 8, 12, 16, 20, 24, 28, 1, 5, 9, 13, 17, 21, 25, 29
};

typedef struct {
	int16_t v[8];
} h8;

/* one input pair k (0..7) of the 16-byte chunk, 4 pixels */
#define PW_STEP_OP(k, OP)                                            \
	LU1Q(8, (k) * 32, GP4) LU1Q(9, (k) * 32 + 16, GP4)           \
	REPI(14, 10, k, DF_H) REPI(15, 11, k, DF_H)                  \
	REPI(16, 12, k, DF_H) REPI(17, 13, k, DF_H)                  \
	OP(0, 8, 14, DF_H) OP(1, 9, 14, DF_H)                        \
	OP(2, 8, 15, DF_H) OP(3, 9, 15, DF_H)                        \
	OP(4, 8, 16, DF_H) OP(5, 9, 16, DF_H)                        \
	OP(6, 8, 17, DF_H) OP(7, 9, 17, DF_H)
#define PW_STEP(k) PW_STEP_OP(k, DADDS)

/* requant accumulators (lo, hi) of one pixel with bias (bl, bh), mult (ml, mh), shift (sl, sh),
 * zero z, 2^(bits-1) o, 2^(bits-1) - 1 m and narrowing selector n; narrow into tmp and store
 * 16 bytes at GPR base + off */
#define REQ_OUT_R(lo, hi, bl, bh, ml, mh, sl, sh, z, o, m, n, tmp, base, off) \
	ADD(lo, lo, bl, DF_H) ADD(hi, hi, bh, DF_H)                  \
	MULQ_H(lo, lo, ml) MULQ_H(hi, hi, mh)                        \
	SRAR(lo, lo, sl, DF_H) SRAR(hi, hi, sh, DF_H)                \
	MAXS(lo, lo, z, DF_H) MAXS(hi, hi, z, DF_H)                  \
	SUB(lo, lo, o, DF_H) SUB(hi, hi, o, DF_H)                    \
	MINS(lo, lo, m, DF_H) MINS(hi, hi, m, DF_H)                  \
	SHUFV(tmp, hi, lo, n) SU1Q(tmp, off, base)
/* 16 outputs: v18..v23 from load_requant, v24..v27 from load_out_consts */
#define REQ_OUT(lo, hi, tmp, base) REQ_OUT_R(lo, hi, 18, 19, 20, 21, 22, 23, 26, 24, 27, 25, tmp, base, 0)
#define PW_OUT(lo, hi, base) REQ_OUT(lo, hi, 14, base)

/* off = 2^(bits-1), hi = 2^(bits-1) - 1 in every int16 lane */
static inline void out_lanes(int bits, h8 *off, h8 *hi)
{
	int k;
	for (k = 0; k < 8; k++) {
		off->v[k] = (int16_t)(1 << (bits - 1));
		hi->v[k] = (int16_t)((1 << (bits - 1)) - 1);
	}
}

/* v24 = 2^(bits-1), v27 = 2^(bits-1) - 1, v25 = narrowing selector, v26 = 0 */
static void load_out_consts(int bits)
{
	h8 off, hi;
	out_lanes(bits, &off, &hi);
	{
		register const void *p0 __asm__("$8") = &off;
		register const void *p1 __asm__("$9") = &hi;
		register const void *p2 __asm__("$10") = narrow_sel;
		__asm__ volatile(LU1Q(24, 0, GP0) LU1Q(27, 0, GP1) LU1Q(25, 0, GP2) LI(26, 0, DF_H)
		                 : : "r"(p0), "r"(p1), "r"(p2), "m"(off), "m"(hi) : "memory");
	}
}

/* v18..v23 = bias, mult, shift of output group og (int16 x 16 each) */
static void load_requant(const uint8_t *bias, const uint8_t *mult, const uint8_t *shift, int og)
{
	register const uint8_t *pb __asm__("$8") = bias + 32 * og;
	register const uint8_t *pm __asm__("$9") = mult + 32 * og;
	register const uint8_t *ps __asm__("$10") = shift + 32 * og;
	__asm__ volatile(LU1Q(18, 0, GP0) LU1Q(19, 16, GP0)
	                 LU1Q(20, 0, GP1) LU1Q(21, 16, GP1)
	                 LU1Q(22, 0, GP2) LU1Q(23, 16, GP2)
	                 : : "r"(pb), "r"(pm), "r"(ps) : "memory");
}

/* one block of 4 pixels x 16 outputs (group og), output pixels ds bytes apart; expects
 * load_out_consts and load_requant(og) */
static inline void pw16_block(const int8_t *xb, int ci, const int8_t *wg, size_t ds, int8_t *d0)
{
	int c0;
	__asm__ volatile(LI(0, 0, DF_H) LI(1, 0, DF_H) LI(2, 0, DF_H) LI(3, 0, DF_H)
	                 LI(4, 0, DF_H) LI(5, 0, DF_H) LI(6, 0, DF_H) LI(7, 0, DF_H) ::: "memory");
	for (c0 = 0; c0 < ci; c0 += 16) {
		register const int8_t *i0 __asm__("$8") = xb + c0;
		register const int8_t *i1 __asm__("$9") = xb + ci + c0;
		register const int8_t *i2 __asm__("$10") = xb + 2 * ci + c0;
		register const int8_t *i3 __asm__("$11") = xb + 3 * ci + c0;
		register const int8_t *pw __asm__("$12") = wg + (size_t)c0 * 16;
		__asm__ volatile(LU1Q(10, 0, GP0) LU1Q(11, 0, GP1) LU1Q(12, 0, GP2) LU1Q(13, 0, GP3)
		                 PW_STEP(0) PW_STEP(1) PW_STEP(2) PW_STEP(3)
		                 PW_STEP(4) PW_STEP(5) PW_STEP(6) PW_STEP(7)
		                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw) : "memory");
	}
	{
		register int8_t *o0 __asm__("$8") = d0;
		register int8_t *o1 __asm__("$9") = d0 + ds;
		register int8_t *o2 __asm__("$10") = d0 + 2 * ds;
		register int8_t *o3 __asm__("$11") = d0 + 3 * ds;
		__asm__ volatile(PW_OUT(0, 1, GP0) PW_OUT(2, 3, GP1)
		                 PW_OUT(4, 5, GP2) PW_OUT(6, 7, GP3)
		                 : : "r"(o0), "r"(o1), "r"(o2), "r"(o3) : "memory");
	}
}

/* 1x1, 4 pixels x 32 outputs (groups og and og + 1). Each broadcast input pair feeds 4
 * DADDS.h instead of 2, and the input is read co/32 times instead of co/16:
 *   v0..v15  accumulators, pixel p: v(4p)..v(4p+3) = outputs 0..7, 8..15, 16..23, 24..31
 *   v16..v19 weight block halves of og (v16, v17) and og + 1 (v18, v19)
 *   v20..v23 16 input bytes of pixels 0..3      v24..v27 broadcast input pair per pixel
 * Requant: v16..v27 are reloaded with bias, mult, shift of the 32 outputs (lo/hi of og,
 * lo/hi of og + 1 each), v28 narrowing selector, v29 zero, v30 2^(bits-1),
 * v31 2^(bits-1) - 1 (pw32_consts). Same operations per output as PW_OUT. */
#define PW32_STEP(k)                                                                       \
	LU1Q(16, (k) * 32, GP4) LU1Q(17, (k) * 32 + 16, GP4)                               \
	LU1Q(18, (k) * 32, GP5) LU1Q(19, (k) * 32 + 16, GP5)                               \
	REPI(24, 20, k, DF_H) REPI(25, 21, k, DF_H)                                        \
	REPI(26, 22, k, DF_H) REPI(27, 23, k, DF_H)                                        \
	DADDS(0, 16, 24, DF_H) DADDS(1, 17, 24, DF_H) DADDS(2, 18, 24, DF_H) DADDS(3, 19, 24, DF_H)     \
	DADDS(4, 16, 25, DF_H) DADDS(5, 17, 25, DF_H) DADDS(6, 18, 25, DF_H) DADDS(7, 19, 25, DF_H)     \
	DADDS(8, 16, 26, DF_H) DADDS(9, 17, 26, DF_H) DADDS(10, 18, 26, DF_H) DADDS(11, 19, 26, DF_H)   \
	DADDS(12, 16, 27, DF_H) DADDS(13, 17, 27, DF_H) DADDS(14, 18, 27, DF_H) DADDS(15, 19, 27, DF_H)
/* pixel p: outputs 0..15 (bias v16, v17; mult v20, v21; shift v24, v25) at base + 0, outputs
 * 16..31 (v18, v19; v22, v23; v26, v27) at base + 16, narrowed in place (SHUFV reads both
 * sources before it writes) */
#define PW32_OUT(p, base)                                                                       \
	REQ_OUT_R(4 * (p), 4 * (p) + 1, 16, 17, 20, 21, 24, 25, 29, 30, 31, 28, 4 * (p), base, 0) \
	REQ_OUT_R(4 * (p) + 2, 4 * (p) + 3, 18, 19, 22, 23, 26, 27, 29, 30, 31, 28, 4 * (p) + 2, base, 16)

/* v28 = narrowing selector, v29 = 0, v30 = 2^(bits-1), v31 = 2^(bits-1) - 1 */
static void pw32_consts(int bits)
{
	h8 off, hi;
	out_lanes(bits, &off, &hi);
	{
		register const void *p0 __asm__("$8") = &off;
		register const void *p1 __asm__("$9") = &hi;
		register const void *p2 __asm__("$10") = narrow_sel;
		__asm__ volatile(LU1Q(30, 0, GP0) LU1Q(31, 0, GP1) LU1Q(28, 0, GP2) LI(29, 0, DF_H)
		                 : : "r"(p0), "r"(p1), "r"(p2), "m"(off), "m"(hi) : "memory");
	}
}

/* one block of 4 pixels x 32 outputs; wg = group og's weights, wg + gstride = og + 1's;
 * qb, qm, qs = bias, mult, shift (int16) from og's first output, 32 outputs each;
 * output pixels ds bytes apart */
static inline void pw32_block(const int8_t *xb, int ci, const int8_t *wg, size_t gstride,
                              const uint8_t *qb, const uint8_t *qm, const uint8_t *qs, size_t ds, int8_t *d0)
{
	int c0;
	__asm__ volatile(LI(0, 0, DF_H) LI(1, 0, DF_H) LI(2, 0, DF_H) LI(3, 0, DF_H)
	                 LI(4, 0, DF_H) LI(5, 0, DF_H) LI(6, 0, DF_H) LI(7, 0, DF_H)
	                 LI(8, 0, DF_H) LI(9, 0, DF_H) LI(10, 0, DF_H) LI(11, 0, DF_H)
	                 LI(12, 0, DF_H) LI(13, 0, DF_H) LI(14, 0, DF_H) LI(15, 0, DF_H) ::: "memory");
	for (c0 = 0; c0 < ci; c0 += 16) {
		register const int8_t *i0 __asm__("$8") = xb + c0;
		register const int8_t *i1 __asm__("$9") = xb + ci + c0;
		register const int8_t *i2 __asm__("$10") = xb + 2 * ci + c0;
		register const int8_t *i3 __asm__("$11") = xb + 3 * ci + c0;
		register const int8_t *pw0 __asm__("$12") = wg + (size_t)c0 * 16;
		register const int8_t *pw1 __asm__("$13") = pw0 + gstride;
		__asm__ volatile(LU1Q(20, 0, GP0) LU1Q(21, 0, GP1) LU1Q(22, 0, GP2) LU1Q(23, 0, GP3)
		                 PW32_STEP(0) PW32_STEP(1) PW32_STEP(2) PW32_STEP(3)
		                 PW32_STEP(4) PW32_STEP(5) PW32_STEP(6) PW32_STEP(7)
		                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw0), "r"(pw1) : "memory");
	}
	{
		register const uint8_t *pb __asm__("$8") = qb;
		register const uint8_t *pm __asm__("$9") = qm;
		register const uint8_t *ps __asm__("$10") = qs;
		register int8_t *o0 __asm__("$11") = d0;
		register int8_t *o1 __asm__("$12") = d0 + ds;
		register int8_t *o2 __asm__("$13") = d0 + 2 * ds;
		register int8_t *o3 __asm__("$14") = d0 + 3 * ds;
		__asm__ volatile(LU1Q(16, 0, GP0) LU1Q(17, 16, GP0) LU1Q(18, 32, GP0) LU1Q(19, 48, GP0)
		                 LU1Q(20, 0, GP1) LU1Q(21, 16, GP1) LU1Q(22, 32, GP1) LU1Q(23, 48, GP1)
		                 LU1Q(24, 0, GP2) LU1Q(25, 16, GP2) LU1Q(26, 32, GP2) LU1Q(27, 48, GP2)
		                 PW32_OUT(0, GP3) PW32_OUT(1, GP4) PW32_OUT(2, GP5) PW32_OUT(3, GP6)
		                 : : "r"(pb), "r"(pm), "r"(ps), "r"(o0), "r"(o1), "r"(o2), "r"(o3) : "memory");
	}
}

/* Loop order. When the input is bigger than PW_L1_INPUT, the weights are small
 * (ci * co < PW_L1_WEIGHTS) and there is more than one pass over the input, the pixels go in
 * chunks of about PW_CHUNK input bytes and every output group sweeps a chunk while it is in
 * L1, so the input comes from memory once instead of once per group. A smaller input already
 * stays in the T31's 32 KB L1 (chunks measured within +-5% there). Larger weights keep the
 * group-outer order: re-reading 32-64 KB of weights per chunk cost more than it saved
 * (yoloxn3's 13x10 layers on a T31N). */
#define PW_L1_INPUT 16384
#define PW_L1_WEIGHTS 32768
#define PW_CHUNK 4096

size_t ojzdl_pw_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *wp, int co,
                     const uint8_t *bias, const uint8_t *mult, const uint8_t *shift,
                     int bits, int8_t *dst, size_t dst_stride)
{
	size_t nblk = npx / 4, chunk = nblk, gstride = (size_t)ci * 16, b0, b1, b;
	int og, co32 = co & ~31;

	/* ci * co < 32768 with co >= 48 means ci <= 682, so a chunk is at least one block */
	if (npx * (size_t)ci > PW_L1_INPUT && (size_t)ci * (size_t)co < PW_L1_WEIGHTS && co > 32)
		chunk = PW_CHUNK / (4 * (size_t)ci);
	if (co32 > 0)
		pw32_consts(bits); /* v28..v31: pw16_block below only uses v0..v27 */
	for (b0 = 0; b0 < nblk; b0 = b1) {
		b1 = nblk - b0 > chunk ? b0 + chunk : nblk;
		if (co32 > 0) {
			for (og = 0; og < co32 / 16; og += 2)
				for (b = b0; b < b1; b++)
					pw32_block(x + b * 4 * (size_t)ci, ci, wp + (size_t)og * gstride, gstride,
					           bias + 32 * og, mult + 32 * og, shift + 32 * og, dst_stride,
					           dst + b * 4 * dst_stride + og * 16);
		}
		if (co32 < co) { /* co % 32 == 16: the last group, 16 outputs */
			og = co32 / 16;
			load_out_consts(bits);
			load_requant(bias, mult, shift, og);
			for (b = b0; b < b1; b++)
				pw16_block(x + b * 4 * (size_t)ci, ci, wp + (size_t)og * gstride, dst_stride,
				           dst + b * 4 * dst_stride + og * 16);
		}
	}
	return nblk * 4;
}

/* ---------------------------------------------------------------- depthwise
 * Register map: v0,v1 acc; v2..v7 temps; v8..v17 weights (5 pairs x lo/hi); v18..v27 requant
 * constants as for 1x1; v28/v29 interleave selectors. ojzdl_dw_row_mxu2's second pixel B uses
 * acc v5/v6, taps v7/v30 and temp v31.
 * Weight pair p, half h is at 32p + 16h of the group's 160 bytes [fmt: Weight layouts].
 */
static const uint8_t ilv_lo[16] __attribute__((aligned(16))) = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
};
static const uint8_t ilv_hi[16] __attribute__((aligned(16))) = {
	16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
};

/* Tap (row R, col K): K = 0 at the row base, K = 1/2 via index GP3 = c, GP4 = 2c
 * (2c exceeds LU1Q's s10 offset for c >= 256). Rows: GP0..GP2. */
#define TAP0(v, R) LU1Q(v, 0, R)
#define TAP1(v, R) LU1QX(v, R, GP3)
#define TAP2(v, R) LU1QX(v, R, GP4)
/* interleave taps in v2 (slot 0) and v3 (slot 1), accumulate with weight pair p */
#define DW_ACC(p, OP)                                                   \
	SHUFV(4, 3, 2, 28) SHUFV(5, 3, 2, 29)                           \
	OP(0, 8 + 2 * (p), 4, DF_H) OP(1, 9 + 2 * (p), 5, DF_H)

/* Two pixels per block, A and the next output pixel B. Each step loads both pixels' tap pair,
 * then interleaves and accumulates both, so each pixel's dependent SHUFV -> DADDS.h -> requant
 * chain overlaps the other's (one pixel alone waits on each result on the in-order core).
 *   A: acc v0/v1, taps v2/v3, temp v4      B: acc v5/v6, taps v7/v30, temp v31
 * The second SHUFV of a pair writes over the tap it reads (SHUFV reads both sources first;
 * mxu2test "SHUFV vd=vt").
 * GPRs: rows GP0..GP2 at pixel A; GP3..GP6 = c, 2c, 3c, 4c; GP7 = A's output, B's is at
 * GP7 + c. A's taps are at column offsets 0, c, 2c; B's at c, 2c, 3c (stride 1) or 2c, 3c,
 * 4c (stride 2). */
#define DW2_PAIR(p, OP, LA0, LA1, LB0, LB1)                                         \
	LA0 LA1 LB0 LB1                                                             \
	SHUFV(4, 3, 2, 28) SHUFV(31, 30, 7, 28)                                     \
	SHUFV(2, 3, 2, 29) SHUFV(7, 30, 7, 29)                                      \
	OP(0, 8 + 2 * (p), 4, DF_H) OP(5, 8 + 2 * (p), 31, DF_H)                    \
	OP(1, 9 + 2 * (p), 2, DF_H) OP(6, 9 + 2 * (p), 7, DF_H)
/* tap 8 paired with itself; the pad slot's weight is 0 */
#define DW2_PAD(LA, LB)                                                             \
	LA LB                                                                       \
	SHUFV(2, 3, 3, 28) SHUFV(7, 30, 30, 28)                                     \
	SHUFV(4, 3, 3, 29) SHUFV(31, 30, 30, 29)                                    \
	DADDS(0, 16, 2, DF_H) DADDS(5, 16, 7, DF_H)                                 \
	DADDS(1, 17, 4, DF_H) DADDS(6, 17, 31, DF_H)
/* REQ_OUT of A (v0, v1) and B (v5, v6), interleaved, each narrowed in place */
#define DW2_REQ                                                                     \
	ADD(0, 0, 18, DF_H) ADD(5, 5, 18, DF_H) ADD(1, 1, 19, DF_H) ADD(6, 6, 19, DF_H) \
	MULQ_H(0, 0, 20) MULQ_H(5, 5, 20) MULQ_H(1, 1, 21) MULQ_H(6, 6, 21)         \
	SRAR(0, 0, 22, DF_H) SRAR(5, 5, 22, DF_H) SRAR(1, 1, 23, DF_H) SRAR(6, 6, 23, DF_H) \
	MAXS(0, 0, 26, DF_H) MAXS(5, 5, 26, DF_H) MAXS(1, 1, 26, DF_H) MAXS(6, 6, 26, DF_H) \
	SUB(0, 0, 24, DF_H) SUB(5, 5, 24, DF_H) SUB(1, 1, 24, DF_H) SUB(6, 6, 24, DF_H) \
	MINS(0, 0, 27, DF_H) MINS(5, 5, 27, DF_H) MINS(1, 1, 27, DF_H) MINS(6, 6, 27, DF_H) \
	SHUFV(0, 1, 0, 25) SHUFV(5, 6, 5, 25)                                       \
	SU1Q(0, 0, GP7) SU1QX(5, GP7, GP3)
/* taps t0..t8 = rows 0..2 x columns 0..2, paired (t0 t1) (t2 t3) (t4 t5) (t6 t7) (t8 pad);
 * B0..B2 = the index registers of B's columns: GP3..GP5 at stride 1, GP4..GP6 at stride 2 */
#define DW2_ROW(B0, B1, B2)                                                                        \
	DW2_PAIR(0, DOTPS, TAP0(2, GP0), TAP1(3, GP0), LU1QX(7, GP0, B0), LU1QX(30, GP0, B1))         \
	DW2_PAIR(1, DADDS, TAP2(2, GP0), TAP0(3, GP1), LU1QX(7, GP0, B2), LU1QX(30, GP1, B0))         \
	DW2_PAIR(2, DADDS, TAP1(2, GP1), TAP2(3, GP1), LU1QX(7, GP1, B1), LU1QX(30, GP1, B2))         \
	DW2_PAIR(3, DADDS, TAP0(2, GP2), TAP1(3, GP2), LU1QX(7, GP2, B0), LU1QX(30, GP2, B1))         \
	DW2_PAD(TAP2(3, GP2), LU1QX(30, GP2, B2))                                                     \
	DW2_REQ
#define DW2_IN "r"(p0), "r"(p1), "r"(p2), "r"(rc1), "r"(rc2), "r"(rc3), "r"(rc4), "r"(o)

/* Loop order. The 16-channel groups are the outer loop, so each group sweeps the three rows.
 * When the rows (3 x (wo * stride + 2) * c bytes) are larger than DW_L1_ROWS, the output
 * pixels go in chunks whose rows fit it, and every group sweeps a chunk before the next:
 * otherwise each group re-reads the whole rows from memory (wide rows ran at ~4x the cycles
 * per pixel on a T31N). */
#define DW_L1_ROWS 16384

void ojzdl_dw_row_mxu2(const int8_t *r0, const int8_t *r1, const int8_t *r2, int wo, int c,
                       int stride, const int8_t *wt, const uint8_t *bias, const uint8_t *mult,
                       const uint8_t *shift, int bits, int8_t *dst)
{
	int g, ox, x0, x1, chunk = wo;
	size_t c1 = (size_t)c, c2 = 2 * (size_t)c, c3 = 3 * (size_t)c, c4 = 4 * (size_t)c;
	if (3 * ((size_t)wo * (size_t)stride + 2) * c1 > DW_L1_ROWS) {
		chunk = (int)(DW_L1_ROWS / (3 * (size_t)stride * c1)) & ~1; /* even: pairs never straddle */
		if (chunk < 2)
			chunk = 2;
	}
	load_out_consts(bits);
	{
		register const void *a __asm__("$8") = ilv_lo;
		register const void *b __asm__("$9") = ilv_hi;
		__asm__ volatile(LU1Q(28, 0, GP0) LU1Q(29, 0, GP1) : : "r"(a), "r"(b) : "memory");
	}
	for (x0 = 0; x0 < wo; x0 = x1) {
		x1 = wo - x0 > chunk ? x0 + chunk : wo;
		for (g = 0; g < c / 16; g++) {
			load_requant(bias, mult, shift, g);
			{
				register const int8_t *w __asm__("$8") = wt + 160 * g;
				__asm__ volatile(LU1Q(8, 0, GP0) LU1Q(9, 16, GP0) LU1Q(10, 32, GP0) LU1Q(11, 48, GP0)
				                 LU1Q(12, 64, GP0) LU1Q(13, 80, GP0) LU1Q(14, 96, GP0) LU1Q(15, 112, GP0)
				                 LU1Q(16, 128, GP0) LU1Q(17, 144, GP0)
				                 : : "r"(w) : "memory");
			}
			for (ox = x0; ox + 2 <= x1; ox += 2) {
				size_t off = (size_t)ox * (size_t)stride * c1 + (size_t)16 * g;
				register const int8_t *p0 __asm__("$8") = r0 + off;
				register const int8_t *p1 __asm__("$9") = r1 + off;
				register const int8_t *p2 __asm__("$10") = r2 + off;
				register size_t rc1 __asm__("$11") = c1;
				register size_t rc2 __asm__("$12") = c2;
				register size_t rc3 __asm__("$13") = c3;
				register size_t rc4 __asm__("$14") = c4;
				register int8_t *o __asm__("$15") = dst + (size_t)ox * c1 + (size_t)16 * g;
				if (stride == 1)
					__asm__ volatile(DW2_ROW(GP3, GP4, GP5) : : DW2_IN : "memory");
				else
					__asm__ volatile(DW2_ROW(GP4, GP5, GP6) : : DW2_IN : "memory");
			}
			if (ox < x1) { /* odd wo: the last pixel alone */
				size_t off = (size_t)ox * (size_t)stride * c1 + (size_t)16 * g;
				register const int8_t *p0 __asm__("$8") = r0 + off;
				register const int8_t *p1 __asm__("$9") = r1 + off;
				register const int8_t *p2 __asm__("$10") = r2 + off;
				register size_t rc1 __asm__("$11") = c1;
				register size_t rc2 __asm__("$12") = c2;
				register int8_t *o __asm__("$13") = dst + (size_t)ox * c1 + (size_t)16 * g;
				__asm__ volatile(
					TAP0(2, GP0) TAP1(3, GP0) DW_ACC(0, DOTPS)   /* t0 t1 */
					TAP2(2, GP0) TAP0(3, GP1) DW_ACC(1, DADDS)   /* t2 t3 */
					TAP1(2, GP1) TAP2(3, GP1) DW_ACC(2, DADDS)   /* t4 t5 */
					TAP0(2, GP2) TAP1(3, GP2) DW_ACC(3, DADDS)   /* t6 t7 */
					TAP2(3, GP2) SHUFV(2, 3, 3, 28) SHUFV(4, 3, 3, 29) /* pad t8: pad weight is 0 */
					DADDS(0, 16, 2, DF_H) DADDS(1, 17, 4, DF_H)
					REQ_OUT(0, 1, 6, GP5)
					: : "r"(p0), "r"(p1), "r"(p2), "r"(rc1), "r"(rc2), "r"(o) : "memory");
			}
		}
	}
}

/* ---------------------------------------------------------------- first conv
 * Each kernel row is kw*cin = 9 contiguous bytes of the padded HWC image; the
 * weight blocks pair slots (2p, 2p+1) of each 10-slot row [fmt: Weight layouts].
 * Same scheme as 1x1: v10..v13 = one row of 4 output pixels, REPI.h lane p.
 * Writes int16 accumulators [pixel][co]; the Q31 requant is done by the caller.
 */
#define FC_STEP(p, wofs)                                              \
	LU1Q(8, wofs, GP4) LU1Q(9, (wofs) + 16, GP4)                  \
	REPI(14, 10, p, DF_H) REPI(15, 11, p, DF_H)                   \
	REPI(16, 12, p, DF_H) REPI(17, 13, p, DF_H)                   \
	DADDS(0, 8, 14, DF_H) DADDS(1, 9, 14, DF_H)                   \
	DADDS(2, 8, 15, DF_H) DADDS(3, 9, 15, DF_H)                   \
	DADDS(4, 8, 16, DF_H) DADDS(5, 9, 16, DF_H)                   \
	DADDS(6, 8, 17, DF_H) DADDS(7, 9, 17, DF_H)
#define FC_ROW(ky)                                                    \
	LU1Q(10, 0, GP0) LU1Q(11, 0, GP1) LU1Q(12, 0, GP2) LU1Q(13, 0, GP3) \
	FC_STEP(0, ((ky) * 5 + 0) * 32) FC_STEP(1, ((ky) * 5 + 1) * 32) \
	FC_STEP(2, ((ky) * 5 + 2) * 32) FC_STEP(3, ((ky) * 5 + 3) * 32) \
	FC_STEP(4, ((ky) * 5 + 4) * 32)

/* Q31 requant of one pixel's halfword accumulators (lo, hi) [fmt: Arithmetic]:
 * widen even/odd outputs to words (DOTPS.w with 1,0 / 0,1 masks), ADD bias,
 * MULQ.w (sat32((a*b) >> 31) = the floor multiply), SRAR.w, clamp, narrow.
 * v8..v19 even/odd constants (see first_qtab), v20 off, v21 max, v22 zero,
 * v23/v24 masks, v25/v26 narrowing selectors; temps v27..v30. */
#define FQ_HALF(acc, bE, bO, mE, mO, sE, sO, nsel, out)               \
	DOTPS(27, acc, 23, DF_W) DOTPS(28, acc, 24, DF_W)              \
	ADD(27, 27, bE, DF_W) ADD(28, 28, bO, DF_W)                    \
	MULQ_W(27, 27, mE) MULQ_W(28, 28, mO)                          \
	SRAR(27, 27, sE, DF_W) SRAR(28, 28, sO, DF_W)                  \
	MAXS(27, 27, 22, DF_W) MAXS(28, 28, 22, DF_W)                  \
	SUB(27, 27, 20, DF_W) SUB(28, 28, 20, DF_W)                    \
	MINS(27, 27, 21, DF_W) MINS(28, 28, 21, DF_W)                  \
	SHUFV(out, 28, 27, nsel)
#define FQ_PIX(lo, hi, base)                                          \
	FQ_HALF(lo, 8, 9, 12, 13, 16, 17, 25, 29)                     \
	FQ_HALF(hi, 10, 11, 14, 15, 18, 19, 26, 30)                   \
	ORV(29, 29, 30) SU1Q(29, 0, base)

static const int16_t mask_even[8] __attribute__((aligned(16))) = { 1, 0, 1, 0, 1, 0, 1, 0 };
static const int16_t mask_odd[8] __attribute__((aligned(16))) = { 0, 1, 0, 1, 0, 1, 0, 1 };
static const int16_t mask_even4[8] __attribute__((aligned(16))) = { 4, 0, 4, 0, 4, 0, 4, 0 };
static const int16_t mask_odd4[8] __attribute__((aligned(16))) = { 0, 4, 0, 4, 0, 4, 0, 4 };
static const uint8_t nsel_lo[16] __attribute__((aligned(16))) = {
	0, 1, 8, 9, 16, 17, 24, 25, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80
};
static const uint8_t nsel_hi[16] __attribute__((aligned(16))) = {
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0, 1, 8, 9, 16, 17, 24, 25
};

size_t ojzdl_first_mxu2(const int8_t *r0, const int8_t *r1, const int8_t *r2, int wo, int pstride,
                        const int8_t *wt, int per_group, int co, const int32_t *qtab,
                        int bits, int8_t *dst)
{
	int og, b, nblk = wo / 4, ky, k;
	const int8_t *rows[3] = { r0, r1, r2 };
	int32_t off[4] __attribute__((aligned(16))), hi[4] __attribute__((aligned(16)));
	for (k = 0; k < 4; k++) {
		off[k] = 1 << (bits - 1);
		hi[k] = (1 << (bits - 1)) - 1;
	}
	{
		register const void *a0 __asm__("$8") = off;
		register const void *a1 __asm__("$9") = hi;
		register const void *a2 __asm__("$10") = mask_even;
		register const void *a3 __asm__("$11") = mask_odd;
		register const void *a4 __asm__("$12") = nsel_lo;
		register const void *a5 __asm__("$13") = nsel_hi;
		__asm__ volatile(LU1Q(20, 0, GP0) LU1Q(21, 0, GP1) LI(22, 0, DF_W)
		                 LU1Q(23, 0, GP2) LU1Q(24, 0, GP3) LU1Q(25, 0, GP4) LU1Q(26, 0, GP5)
		                 : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(a4), "r"(a5), "m"(off), "m"(hi)
		                 : "memory");
	}
	for (og = 0; og < co / 16; og++)
		for (b = 0; b < nblk; b++) {
			__asm__ volatile(LI(0, 0, DF_H) LI(1, 0, DF_H) LI(2, 0, DF_H) LI(3, 0, DF_H)
			                 LI(4, 0, DF_H) LI(5, 0, DF_H) LI(6, 0, DF_H) LI(7, 0, DF_H) ::: "memory");
			for (ky = 0; ky < 3; ky++) {
				register const int8_t *a0 __asm__("$8") = rows[ky] + (size_t)b * 4 * pstride;
				register const int8_t *a1 __asm__("$9") = a0 + pstride;
				register const int8_t *a2 __asm__("$10") = a0 + 2 * pstride;
				register const int8_t *a3 __asm__("$11") = a0 + 3 * pstride;
				register const int8_t *w __asm__("$12") = wt + (size_t)og * per_group;
				if (ky == 0)
					__asm__ volatile(FC_ROW(0) : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(w) : "memory");
				else if (ky == 1)
					__asm__ volatile(FC_ROW(1) : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(w) : "memory");
				else
					__asm__ volatile(FC_ROW(2) : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(w) : "memory");
			}
			{
				register const int32_t *q __asm__("$12") = qtab + (size_t)og * 48;
				int8_t *d = dst + (size_t)b * 4 * co + og * 16;
				register int8_t *o0 __asm__("$8") = d;
				register int8_t *o1 __asm__("$9") = d + co;
				register int8_t *o2 __asm__("$10") = d + 2 * co;
				register int8_t *o3 __asm__("$11") = d + 3 * co;
				__asm__ volatile(LU1Q(8, 0, GP4) LU1Q(9, 16, GP4) LU1Q(10, 32, GP4) LU1Q(11, 48, GP4)
				                 LU1Q(12, 64, GP4) LU1Q(13, 80, GP4) LU1Q(14, 96, GP4) LU1Q(15, 112, GP4)
				                 LU1Q(16, 128, GP4) LU1Q(17, 144, GP4) LU1Q(18, 160, GP4) LU1Q(19, 176, GP4)
				                 FQ_PIX(0, 1, GP0) FQ_PIX(2, 3, GP1) FQ_PIX(4, 5, GP2) FQ_PIX(6, 7, GP3)
				                 : : "r"(q), "r"(o0), "r"(o1), "r"(o2), "r"(o3) : "memory");
			}
		}
	return (size_t)nblk * 4;
}

/* ---------------------------------------------------------------- 2x2/2 max-pool
 * One output row from two input rows a, b (w pixels x c bytes each). c % 16 == 0. */
void ojzdl_pool2_mxu2(const int8_t *a, const int8_t *b, int w, int c, int8_t *dst)
{
	int ox, g;
	for (ox = 0; ox < w / 2; ox++)
		for (g = 0; g < c; g += 16) {
			register const int8_t *p0 __asm__("$8") = a + (size_t)2 * ox * c + g;
			register const int8_t *p1 __asm__("$9") = p0 + c;
			register const int8_t *p2 __asm__("$10") = b + (size_t)2 * ox * c + g;
			register const int8_t *p3 __asm__("$11") = p2 + c;
			register int8_t *o __asm__("$12") = dst + (size_t)ox * c + g;
			__asm__ volatile(LU1Q(0, 0, GP0) LU1Q(1, 0, GP1) LU1Q(2, 0, GP2) LU1Q(3, 0, GP3)
			                 MAXS(0, 0, 1, DF_B) MAXS(2, 2, 3, DF_B) MAXS(0, 0, 2, DF_B)
			                 SU1Q(0, 0, GP4)
			                 : : "r"(p0), "r"(p1), "r"(p2), "r"(p3), "r"(o) : "memory");
		}
}

/* ---------------------------------------------------------------- head dot products
 * acc[px][o] = sum_c x[px][c] * w[o][c], exact int32: DOTPS.h gives pair sums
 * (caller proves they fit int16), DADDS.w with ones widens and accumulates.
 * ci % 16 == 0. v0 acc (4 words), v1 x, v2 w, v3 pair sums, v4 ones. */
void ojzdl_head_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc)
{
	size_t px;
	int o, c0;
	int32_t part[4] __attribute__((aligned(16)));
	__asm__ volatile(LI(4, 1, DF_H) ::: "memory");
	for (px = 0; px < npx; px++)
		for (o = 0; o < co; o++) {
			__asm__ volatile(LI(0, 0, DF_W) ::: "memory");
			for (c0 = 0; c0 < ci; c0 += 32) {
				register const int8_t *xp __asm__("$8") = x + px * ci + c0;
				register const int8_t *wp __asm__("$9") = w + (size_t)o * ci + c0;
				if (c0 + 32 <= ci)
					__asm__ volatile(LU1Q(1, 0, GP0) LU1Q(2, 0, GP1) DOTPS(3, 1, 2, DF_H) DADDS(0, 3, 4, DF_W)
					                 LU1Q(1, 16, GP0) LU1Q(2, 16, GP1) DOTPS(3, 1, 2, DF_H) DADDS(0, 3, 4, DF_W)
					                 : : "r"(xp), "r"(wp) : "memory");
				else
					__asm__ volatile(LU1Q(1, 0, GP0) LU1Q(2, 0, GP1) DOTPS(3, 1, 2, DF_H) DADDS(0, 3, 4, DF_W)
					                 : : "r"(xp), "r"(wp) : "memory");
			}
			{
				register int32_t *pp __asm__("$8") = part;
				__asm__ volatile(SU1Q(0, 0, GP0) : : "r"(pp) : "memory");
			}
			acc[px * co + o] = part[0] + part[1] + part[2] + part[3];
		}
}
/* uint8 rgb - 128 as int8 is rgb ^ 0x80 [fmt: Arithmetic, input]; n % 16 == 0 part */
size_t ojzdl_input_mxu2(const uint8_t *rgb, size_t n, int8_t *dst)
{
	size_t i = 0;
	for (; i + 64 <= n; i += 64) {
		register const uint8_t *s __asm__("$8") = rgb + i;
		register int8_t *d __asm__("$9") = dst + i;
		__asm__ volatile(
			LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) LU1Q(2, 32, GP0) LU1Q(3, 48, GP0)
			XORIB(0, 0, 0x80) XORIB(1, 1, 0x80) XORIB(2, 2, 0x80) XORIB(3, 3, 0x80)
			SU1Q(0, 0, GP1) SU1Q(1, 16, GP1) SU1Q(2, 32, GP1) SU1Q(3, 48, GP1)
			: : "r"(s), "r"(d) : "memory");
	}
	for (; i + 16 <= n; i += 16) {
		register const uint8_t *s __asm__("$8") = rgb + i;
		register int8_t *d __asm__("$9") = dst + i;
		__asm__ volatile(LU1Q(0, 0, GP0) XORIB(0, 0, 0x80) SU1Q(0, 0, GP1) : : "r"(s), "r"(d) : "memory");
	}
	return i;
}
/* resize vertical pass [ojzdl_resize.c]: d = ((b0*r0) >> 16) + ((b1*r1) >> 16),
 * then (+2) >> 2. (b*r) >> 16 = (MULQ.h: sat16((b*r) >> 15)) >> 1, no saturation
 * since |b| <= 2048; (x + 2) >> 2 = SRARI 2. 16 bytes per step; returns bytes done. */
size_t ojzdl_vresize_mxu2(const int16_t *r0, const int16_t *r1, int b0, int b1, uint8_t *dst, size_t n)
{
	h8 vb0, vb1;
	size_t i;
	int k;
	for (k = 0; k < 8; k++) {
		vb0.v[k] = (int16_t)b0;
		vb1.v[k] = (int16_t)b1;
	}
	{
		register const void *a0 __asm__("$8") = &vb0;
		register const void *a1 __asm__("$9") = &vb1;
		register const void *a2 __asm__("$10") = narrow_sel;
		__asm__ volatile(LU1Q(10, 0, GP0) LU1Q(11, 0, GP1) LU1Q(12, 0, GP2)
		                 : : "r"(a0), "r"(a1), "r"(a2), "m"(vb0), "m"(vb1) : "memory");
	}
	/* 32 bytes per pass, two independent chains (v1..v5, v13..v17) */
	for (i = 0; i + 32 <= n; i += 32) {
		register const int16_t *p0 __asm__("$8") = r0 + i;
		register const int16_t *p1 __asm__("$9") = r1 + i;
		register uint8_t *o __asm__("$10") = dst + i;
		__asm__ volatile(LU1Q(1, 0, GP0) LU1Q(2, 16, GP0) LU1Q(3, 0, GP1) LU1Q(4, 16, GP1)
		                 LU1Q(13, 32, GP0) LU1Q(14, 48, GP0) LU1Q(15, 32, GP1) LU1Q(16, 48, GP1)
		                 MULQ_H(1, 1, 10) MULQ_H(2, 2, 10) MULQ_H(3, 3, 11) MULQ_H(4, 4, 11)
		                 MULQ_H(13, 13, 10) MULQ_H(14, 14, 10) MULQ_H(15, 15, 11) MULQ_H(16, 16, 11)
		                 SRAI(1, 1, 1, DF_H) SRAI(2, 2, 1, DF_H) SRAI(3, 3, 1, DF_H) SRAI(4, 4, 1, DF_H)
		                 SRAI(13, 13, 1, DF_H) SRAI(14, 14, 1, DF_H) SRAI(15, 15, 1, DF_H) SRAI(16, 16, 1, DF_H)
		                 ADD(1, 1, 3, DF_H) ADD(2, 2, 4, DF_H) ADD(13, 13, 15, DF_H) ADD(14, 14, 16, DF_H)
		                 SRARI(1, 1, 2, DF_H) SRARI(2, 2, 2, DF_H) SRARI(13, 13, 2, DF_H) SRARI(14, 14, 2, DF_H)
		                 SHUFV(5, 2, 1, 12) SHUFV(17, 14, 13, 12) SU1Q(5, 0, GP2) SU1Q(17, 16, GP2)
		                 : : "r"(p0), "r"(p1), "r"(o) : "memory");
	}
	for (; i + 16 <= n; i += 16) {
		register const int16_t *p0 __asm__("$8") = r0 + i;
		register const int16_t *p1 __asm__("$9") = r1 + i;
		register uint8_t *o __asm__("$10") = dst + i;
		__asm__ volatile(LU1Q(1, 0, GP0) LU1Q(2, 16, GP0) LU1Q(3, 0, GP1) LU1Q(4, 16, GP1)
		                 MULQ_H(1, 1, 10) MULQ_H(2, 2, 10) MULQ_H(3, 3, 11) MULQ_H(4, 4, 11)
		                 SRAI(1, 1, 1, DF_H) SRAI(2, 2, 1, DF_H) SRAI(3, 3, 1, DF_H) SRAI(4, 4, 1, DF_H)
		                 ADD(1, 1, 3, DF_H) ADD(2, 2, 4, DF_H)
		                 SRARI(1, 1, 2, DF_H) SRARI(2, 2, 2, DF_H)
		                 SHUFV(5, 2, 1, 12) SU1Q(5, 0, GP2)
		                 : : "r"(p0), "r"(p1), "r"(o) : "memory");
	}
	return i;
}
/* ---------------------------------------------------------------- resize: NV12 -> RGB row
 * The scalar nv12_row's integer arithmetic exactly, 16 pixels per pass. u, v are the int8
 * chroma bytes (XORIB 0x80) and DOTPS.h on the interleaved UV pairs gives one halfword per
 * pixel pair, every term within int16:
 *   (359 v) >> 8 = v + ((103 v) >> 8)
 *   (454 u) >> 8 = u + ((99 u) >> 7)
 *   (88 u + 183 v) >> 8 = v + ((88 u - 73 v) >> 8)
 * Even and odd luma bytes go to halfword lanes beside their pair's chroma terms; each sum is
 * clamped to 0..255 with MAXS/MINS, and SHUFVs interleave the three channels to RGB bytes.
 * Constants v16..v29 (cvt_k), zero v30, 255 v31; v0..v14 working. */
static const uint8_t cvt_k[14][16] __attribute__((aligned(16))) = {
	/* v16 v */
	{ 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01 },
	/* v17 u */
	{ 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00 },
	/* v18 103 v */
	{ 0x00, 0x67, 0x00, 0x67, 0x00, 0x67, 0x00, 0x67, 0x00, 0x67, 0x00, 0x67, 0x00, 0x67, 0x00, 0x67 },
	/* v19 99 u */
	{ 0x63, 0x00, 0x63, 0x00, 0x63, 0x00, 0x63, 0x00, 0x63, 0x00, 0x63, 0x00, 0x63, 0x00, 0x63, 0x00 },
	/* v20 88 u - 73 v */
	{ 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7, 0x58, 0xb7 },
	/* v21 even luma bytes -> halfwords */
	{ 0x00, 0x80, 0x04, 0x80, 0x08, 0x80, 0x0c, 0x80, 0x10, 0x80, 0x14, 0x80, 0x18, 0x80, 0x1c, 0x80 },
	/* v22 odd luma bytes -> halfwords */
	{ 0x02, 0x80, 0x06, 0x80, 0x0a, 0x80, 0x0e, 0x80, 0x12, 0x80, 0x16, 0x80, 0x1a, 0x80, 0x1e, 0x80 },
	/* v23 even (t), odd (s) halfwords -> 16 bytes in pixel order */
	{ 0x00, 0x01, 0x04, 0x05, 0x08, 0x09, 0x0c, 0x0d, 0x10, 0x11, 0x14, 0x15, 0x18, 0x19, 0x1c, 0x1d },
	/* v24..v26 R (t), G (s) of output bytes 0..15, 16..31, 32..47 */
	{ 0x00, 0x01, 0x80, 0x02, 0x03, 0x80, 0x04, 0x05, 0x80, 0x06, 0x07, 0x80, 0x08, 0x09, 0x80, 0x0a },
	{ 0x0b, 0x80, 0x0c, 0x0d, 0x80, 0x0e, 0x0f, 0x80, 0x10, 0x11, 0x80, 0x12, 0x13, 0x80, 0x14, 0x15 },
	{ 0x80, 0x16, 0x17, 0x80, 0x18, 0x19, 0x80, 0x1a, 0x1b, 0x80, 0x1c, 0x1d, 0x80, 0x1e, 0x1f, 0x80 },
	/* v27..v29 B of the same output bytes */
	{ 0x80, 0x80, 0x00, 0x80, 0x80, 0x02, 0x80, 0x80, 0x04, 0x80, 0x80, 0x06, 0x80, 0x80, 0x08, 0x80 },
	{ 0x80, 0x0a, 0x80, 0x80, 0x0c, 0x80, 0x80, 0x0e, 0x80, 0x80, 0x10, 0x80, 0x80, 0x12, 0x80, 0x80 },
	{ 0x14, 0x80, 0x80, 0x16, 0x80, 0x80, 0x18, 0x80, 0x80, 0x1a, 0x80, 0x80, 0x1c, 0x80, 0x80, 0x1e },
};

#define CVT_K(k) LU1Q(16 + (k), (k) * 16, GP0)

size_t ojzdl_nv12_rgb_mxu2(const uint8_t *y, const uint8_t *uv, size_t w, uint8_t *rgb)
{
	size_t g;
	{
		register const void *k __asm__("$8") = cvt_k;
		__asm__ volatile(CVT_K(0) CVT_K(1) CVT_K(2) CVT_K(3) CVT_K(4) CVT_K(5) CVT_K(6)
		                 CVT_K(7) CVT_K(8) CVT_K(9) CVT_K(10) CVT_K(11) CVT_K(12) CVT_K(13)
		                 LI(30, 0, DF_H) LI(31, 255, DF_H)
		                 : : "r"(k), "m"(cvt_k) : "memory");
	}
	for (g = 0; g + 16 <= w; g += 16) {
		register const uint8_t *py __asm__("$8") = y + g;
		register const uint8_t *pc __asm__("$9") = uv + g;
		register uint8_t *o __asm__("$10") = rgb + 3 * g;
		__asm__ volatile(LU1Q(0, 0, GP0) LU1Q(1, 0, GP1) XORIB(1, 1, 0x80)
		                 DOTPS(2, 1, 16, DF_H) DOTPS(3, 1, 17, DF_H) DOTPS(4, 1, 18, DF_H)
		                 DOTPS(5, 1, 19, DF_H) DOTPS(6, 1, 20, DF_H)
		                 SHUFV(7, 0, 0, 21) SHUFV(8, 0, 0, 22)
		                 SRAI(4, 4, 8, DF_H) SRAI(5, 5, 7, DF_H) SRAI(6, 6, 8, DF_H)
		                 ADD(4, 4, 2, DF_H) ADD(5, 5, 3, DF_H) ADD(6, 6, 2, DF_H)
		                 ADD(9, 7, 4, DF_H) ADD(10, 8, 4, DF_H)
		                 SUB(11, 7, 6, DF_H) SUB(12, 8, 6, DF_H)
		                 ADD(13, 7, 5, DF_H) ADD(14, 8, 5, DF_H)
		                 MAXS(9, 9, 30, DF_H) MAXS(10, 10, 30, DF_H) MAXS(11, 11, 30, DF_H)
		                 MAXS(12, 12, 30, DF_H) MAXS(13, 13, 30, DF_H) MAXS(14, 14, 30, DF_H)
		                 MINS(9, 9, 31, DF_H) MINS(10, 10, 31, DF_H) MINS(11, 11, 31, DF_H)
		                 MINS(12, 12, 31, DF_H) MINS(13, 13, 31, DF_H) MINS(14, 14, 31, DF_H)
		                 SHUFV(0, 10, 9, 23) SHUFV(1, 12, 11, 23) SHUFV(2, 14, 13, 23)
		                 SHUFV(3, 1, 0, 24) SHUFV(4, 2, 2, 27) ORV(3, 3, 4) SU1Q(3, 0, GP2)
		                 SHUFV(5, 1, 0, 25) SHUFV(6, 2, 2, 28) ORV(5, 5, 6) SU1Q(5, 16, GP2)
		                 SHUFV(7, 1, 0, 26) SHUFV(8, 2, 2, 29) ORV(7, 7, 8) SU1Q(7, 32, GP2)
		                 : : "r"(py), "r"(pc), "r"(o) : "memory");
	}
	return g;
}

/* ---------------------------------------------------------------- resize: horizontal pass
 * Block b: 8 consecutive outputs (interleaved channels) from the 32 source bytes at
 * src + base[b] (base < 0: skipped, the caller does the block in C). tab + 48 b holds a SHUFV
 * selector that gathers each output's two source bytes (p0, p1) into a byte pair, then the
 * pairs' coefficients split as a >> 4 and a & 15. With a0, a1 <= 2048:
 *   (p0 a0 + p1 a1) >> 4 = (p0 (a0 >> 4) + p1 (a1 >> 4)) + ((p0 (a0 & 15) + p1 (a1 & 15)) >> 4)
 * exactly, and both DOTPU.h sums fit 16 bits (<= 32640 and <= 7650). */
/* one block alone: v0, v1 window, v2..v4 table, v5..v7 temps */
#define HRS1() LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) LU1Q(2, 0, GP4) LU1Q(3, 16, GP4) LU1Q(4, 32, GP4) \
	SHUFV(5, 1, 0, 2) DOTPU(6, 5, 3, DF_H) DOTPU(7, 5, 4, DF_H) SRLI(7, 7, 4, DF_H) ADD(6, 6, 7, DF_H) \
	SU1Q(6, 0, GP5)
/* four blocks interleaved, so the in-order core doesn't wait on each chain: block i reads its
 * window at GPR 8 + i into v(2i), v(2i + 1), its table into v(8 + 3i) .. v(10 + 3i), gathers
 * into v(20 + i); the sums reuse the window registers */
#define HRS_LD(i) LU1Q(2 * (i), 0, GP0 + (i)) LU1Q(2 * (i) + 1, 16, GP0 + (i)) \
	LU1Q(8 + 3 * (i), 48 * (i), GP4) LU1Q(9 + 3 * (i), 48 * (i) + 16, GP4) LU1Q(10 + 3 * (i), 48 * (i) + 32, GP4)
#define HRS_G(i) SHUFV(20 + (i), 2 * (i) + 1, 2 * (i), 8 + 3 * (i))
#define HRS_D(i) DOTPU(2 * (i), 20 + (i), 9 + 3 * (i), DF_H) DOTPU(2 * (i) + 1, 20 + (i), 10 + 3 * (i), DF_H)
#define HRS_S(i) SRLI(2 * (i) + 1, 2 * (i) + 1, 4, DF_H)
#define HRS_A(i) ADD(2 * (i), 2 * (i), 2 * (i) + 1, DF_H)
#define HRS_ST(i) SU1Q(2 * (i), 16 * (i), GP5)

void ojzdl_hresize_mxu2(const uint8_t *src, const int *base, const uint8_t *tab, int nblk, int16_t *dst)
{
	int b = 0;
	for (; b + 4 <= nblk; b += 4) {
		if ((base[b] | base[b + 1] | base[b + 2] | base[b + 3]) >= 0) {
			register const uint8_t *s0 __asm__("$8") = src + base[b];
			register const uint8_t *s1 __asm__("$9") = src + base[b + 1];
			register const uint8_t *s2 __asm__("$10") = src + base[b + 2];
			register const uint8_t *s3 __asm__("$11") = src + base[b + 3];
			register const uint8_t *t __asm__("$12") = tab + 48 * b;
			register int16_t *o __asm__("$13") = dst + 8 * b;
			__asm__ volatile(HRS_LD(0) HRS_LD(1) HRS_LD(2) HRS_LD(3)
			                 HRS_G(0) HRS_G(1) HRS_G(2) HRS_G(3)
			                 HRS_D(0) HRS_D(1) HRS_D(2) HRS_D(3)
			                 HRS_S(0) HRS_S(1) HRS_S(2) HRS_S(3)
			                 HRS_A(0) HRS_A(1) HRS_A(2) HRS_A(3)
			                 HRS_ST(0) HRS_ST(1) HRS_ST(2) HRS_ST(3)
			                 : : "r"(s0), "r"(s1), "r"(s2), "r"(s3), "r"(t), "r"(o) : "memory");
		} else {
			int k;
			for (k = b; k < b + 4; k++)
				if (base[k] >= 0) {
					register const uint8_t *s0 __asm__("$8") = src + base[k];
					register const uint8_t *t __asm__("$12") = tab + 48 * k;
					register int16_t *o __asm__("$13") = dst + 8 * k;
					__asm__ volatile(HRS1() : : "r"(s0), "r"(t), "r"(o) : "memory");
				}
		}
	}
	for (; b < nblk; b++)
		if (base[b] >= 0) {
			register const uint8_t *s0 __asm__("$8") = src + base[b];
			register const uint8_t *t __asm__("$12") = tab + 48 * b;
			register int16_t *o __asm__("$13") = dst + 8 * b;
			__asm__ volatile(HRS1() : : "r"(s0), "r"(t), "r"(o) : "memory");
		}
}

/* ---------------------------------------------------------------- head, 4 outputs per pass
 * As ojzdl_head_mxu2, for ci % 16 == 0 and ci <= 256: one pixel's input stays in
 * v8..v23 (16 bytes each) while every output reads it; four outputs accumulate at
 * once in v0..v3 (DOTPS.h pair sums, DADDS.w with ones in v31). Exact int32. */
#define HW(j, k, gp, a) LU1Q(4 + (j), (k) * 16, gp) DOTPS(24 + (j), 8 + (k), 4 + (j), DF_H) DADDS(a, 24 + (j), 31, DF_W)
/* four independent chains, interleaved so the in-order core doesn't wait on each result */
#define HEAD4(k)                                                                         \
	LU1Q(4, (k) * 16, GP0) LU1Q(5, (k) * 16, GP1) LU1Q(6, (k) * 16, GP2) LU1Q(7, (k) * 16, GP3) \
	DOTPS(24, 8 + (k), 4, DF_H) DOTPS(25, 8 + (k), 5, DF_H)                          \
	DOTPS(26, 8 + (k), 6, DF_H) DOTPS(27, 8 + (k), 7, DF_H)                          \
	DADDS(0, 24, 31, DF_W) DADDS(1, 25, 31, DF_W) DADDS(2, 26, 31, DF_W) DADDS(3, 27, 31, DF_W)
#define HEAD1(k) HW(0, k, GP0, 0)
#define HX(k) LU1Q(8 + (k), (k) * 16, GP0)

static void head_load_x(const int8_t *xp_, int nc)
{
	register const int8_t *xp __asm__("$8") = xp_;
	switch (nc) { /* fall through: chunks nc-1 .. 0 */
	case 16: __asm__ volatile(HX(15) : : "r"(xp) : "memory"); /* fall through */
	case 15: __asm__ volatile(HX(14) : : "r"(xp) : "memory"); /* fall through */
	case 14: __asm__ volatile(HX(13) : : "r"(xp) : "memory"); /* fall through */
	case 13: __asm__ volatile(HX(12) : : "r"(xp) : "memory"); /* fall through */
	case 12: __asm__ volatile(HX(11) : : "r"(xp) : "memory"); /* fall through */
	case 11: __asm__ volatile(HX(10) : : "r"(xp) : "memory"); /* fall through */
	case 10: __asm__ volatile(HX(9) : : "r"(xp) : "memory"); /* fall through */
	case 9: __asm__ volatile(HX(8) : : "r"(xp) : "memory"); /* fall through */
	case 8: __asm__ volatile(HX(7) : : "r"(xp) : "memory"); /* fall through */
	case 7: __asm__ volatile(HX(6) : : "r"(xp) : "memory"); /* fall through */
	case 6: __asm__ volatile(HX(5) : : "r"(xp) : "memory"); /* fall through */
	case 5: __asm__ volatile(HX(4) : : "r"(xp) : "memory"); /* fall through */
	case 4: __asm__ volatile(HX(3) : : "r"(xp) : "memory"); /* fall through */
	case 3: __asm__ volatile(HX(2) : : "r"(xp) : "memory"); /* fall through */
	case 2: __asm__ volatile(HX(1) : : "r"(xp) : "memory"); /* fall through */
	case 1: __asm__ volatile(HX(0) : : "r"(xp) : "memory"); /* fall through */
	default: break;
	}
}

#define HCASE(k, M)                                                                    \
	case k:                                                                        \
		__asm__ volatile(M(k) : : "r"(w0), "r"(w1), "r"(w2), "r"(w3) : "memory"); \
		break;
#define HSWITCH(k, M)                                                                  \
	switch (k) {                                                                   \
		HCASE(0, M) HCASE(1, M) HCASE(2, M) HCASE(3, M) HCASE(4, M) HCASE(5, M)   \
		HCASE(6, M) HCASE(7, M) HCASE(8, M) HCASE(9, M) HCASE(10, M) HCASE(11, M) \
		HCASE(12, M) HCASE(13, M) HCASE(14, M) HCASE(15, M) default: break;       \
	}

void ojzdl_head4_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc)
{
	size_t px;
	int o, k, j, nc = ci / 16;
	int32_t part[16] __attribute__((aligned(16)));
	__asm__ volatile(LI(31, 1, DF_H) ::: "memory");
	for (px = 0; px < npx; px++) {
		head_load_x(x + px * ci, nc);
		for (o = 0; o + 4 <= co; o += 4) {
			register const int8_t *w0 __asm__("$8") = w + (size_t)o * ci;
			register const int8_t *w1 __asm__("$9") = w0 + ci;
			register const int8_t *w2 __asm__("$10") = w1 + ci;
			register const int8_t *w3 __asm__("$11") = w2 + ci;
			__asm__ volatile(LI(0, 0, DF_W) LI(1, 0, DF_W) LI(2, 0, DF_W) LI(3, 0, DF_W) ::: "memory");
			for (k = 0; k < nc; k++)
				HSWITCH(k, HEAD4)
			{
				register int32_t *pp __asm__("$12") = part;
				__asm__ volatile(SU1Q(0, 0, GP4) SU1Q(1, 16, GP4) SU1Q(2, 32, GP4) SU1Q(3, 48, GP4)
				                 : : "r"(pp) : "memory");
			}
			for (j = 0; j < 4; j++)
				acc[px * co + o + j] = part[4 * j] + part[4 * j + 1] + part[4 * j + 2] + part[4 * j + 3];
		}
		for (; o < co; o++) {
			register const int8_t *w0 __asm__("$8") = w + (size_t)o * ci;
			register const int8_t *w1 __asm__("$9") = w0;
			register const int8_t *w2 __asm__("$10") = w0;
			register const int8_t *w3 __asm__("$11") = w0;
			__asm__ volatile(LI(0, 0, DF_W) ::: "memory");
			for (k = 0; k < nc; k++)
				HSWITCH(k, HEAD1)
			{
				register int32_t *pp __asm__("$12") = part;
				__asm__ volatile(SU1Q(0, 0, GP4) : : "r"(pp) : "memory");
			}
			acc[px * co + o] = part[0] + part[1] + part[2] + part[3];
		}
	}
}

/* ---------------------------------------------------------------- head, 4 pixels x 4 outputs
 * Same sums as ojzdl_head4_mxu2 (exact int32, every DOTPS.h pair sum within int16), but
 * each 16-channel chunk's 4 input and 4 weight loads feed 16 dot products: v0..v3 the
 * chunk of pixels p0..p3, v4..v7 of outputs o0..o3, v8..v11 DOTPS.h results, v12 + 4p + o
 * the int32 lane sums of (p, o), v31 ones. Lanes are summed in registers afterwards
 * (SHUFV + ADD.w) and stored as 4 outputs of one pixel at a time. */
#define HB_DOT(p)                                                                       \
	DOTPS(8, p, 4, DF_H) DOTPS(9, p, 5, DF_H) DOTPS(10, p, 6, DF_H) DOTPS(11, p, 7, DF_H) \
	DADDS(12 + 4 * (p), 8, 31, DF_W) DADDS(13 + 4 * (p), 9, 31, DF_W)                 \
	DADDS(14 + 4 * (p), 10, 31, DF_W) DADDS(15 + 4 * (p), 11, 31, DF_W)
/* the first chunk of a block writes the accumulators (DOTPS.w with ones = the widened pair sums) instead of adding to 16 zeroed ones */
#define HB_DOT0(p)                                                                      \
	DOTPS(8, p, 4, DF_H) DOTPS(9, p, 5, DF_H) DOTPS(10, p, 6, DF_H) DOTPS(11, p, 7, DF_H) \
	DOTPS(12 + 4 * (p), 8, 31, DF_W) DOTPS(13 + 4 * (p), 9, 31, DF_W)                 \
	DOTPS(14 + 4 * (p), 10, 31, DF_W) DOTPS(15 + 4 * (p), 11, 31, DF_W)
#define HB_CHUNK0(k)                                                                    \
	LU1Q(0, (k) * 16, GP0) LU1Q(1, (k) * 16, GP1) LU1Q(2, (k) * 16, GP2) LU1Q(3, (k) * 16, GP3) \
	LU1Q(4, (k) * 16, GP4) LU1Q(5, (k) * 16, GP5) LU1Q(6, (k) * 16, GP6) LU1Q(7, (k) * 16, GP7) \
	HB_DOT0(0) HB_DOT0(1) HB_DOT0(2) HB_DOT0(3)
#define HB_CHUNK(k)                                                                     \
	LU1Q(0, (k) * 16, GP0) LU1Q(1, (k) * 16, GP1) LU1Q(2, (k) * 16, GP2) LU1Q(3, (k) * 16, GP3) \
	LU1Q(4, (k) * 16, GP4) LU1Q(5, (k) * 16, GP5) LU1Q(6, (k) * 16, GP6) LU1Q(7, (k) * 16, GP7) \
	HB_DOT(0) HB_DOT(1) HB_DOT(2) HB_DOT(3)
#define HB_IN "r"(x0), "r"(x1), "r"(x2), "r"(x3), "r"(w0), "r"(w1), "r"(w2), "r"(w3)

/* SHUFV controls for the lane sums: cat[2i] = t[i], cat[2i + 1] = s[i], so word k of t
 * is cat bytes 8k + 2j and word k of s is 8k + 2j + 1 (j = 0..3).
 * E/F of (t = A, s = B): [A0 B0 A2 B2] / [A1 B1 A3 B3]; G/H of (t = T1, s = T2):
 * [T1_0 T1_1 T2_0 T2_1] / [T1_2 T1_3 T2_2 T2_3] */
static const uint8_t hsum_ctl[4][16] __attribute__((aligned(16))) = {
	{ 0, 2, 4, 6, 1, 3, 5, 7, 16, 18, 20, 22, 17, 19, 21, 23 },
	{ 8, 10, 12, 14, 9, 11, 13, 15, 24, 26, 28, 30, 25, 27, 29, 31 },
	{ 0, 2, 4, 6, 8, 10, 12, 14, 1, 3, 5, 7, 9, 11, 13, 15 },
	{ 16, 18, 20, 22, 24, 26, 28, 30, 17, 19, 21, 23, 25, 27, 29, 31 },
};
/* Interleaved 2-pixel horizontal sum: v28..v30 = hsum_ctl[0..2], v7 = hsum_ctl[3],
 * p0 uses v8..v11 (result in v10), p1 uses v0..v3 (result in v2). */
#define HB_SUM2(p0, p1)                                                                       \
	SHUFV(8,  13 + 4 * (p0), 12 + 4 * (p0), 28) SHUFV(0,  13 + 4 * (p1), 12 + 4 * (p1), 28) \
	SHUFV(9,  13 + 4 * (p0), 12 + 4 * (p0), 29) SHUFV(1,  13 + 4 * (p1), 12 + 4 * (p1), 29) \
	ADD(8, 8, 9, DF_W)                          ADD(0, 0, 1, DF_W)                          \
	SHUFV(9,  15 + 4 * (p0), 14 + 4 * (p0), 28) SHUFV(1,  15 + 4 * (p1), 14 + 4 * (p1), 28) \
	SHUFV(10, 15 + 4 * (p0), 14 + 4 * (p0), 29) SHUFV(2,  15 + 4 * (p1), 14 + 4 * (p1), 29) \
	ADD(9, 9, 10, DF_W)                         ADD(1, 1, 2, DF_W)                          \
	SHUFV(10, 9, 8, 30)                         SHUFV(2, 1, 0, 30)                          \
	SHUFV(11, 9, 8, 7)                          SHUFV(3, 1, 0, 7)                           \
	ADD(10, 10, 11, DF_W)                       ADD(2, 2, 3, DF_W)
/* Variant for nc==1 keeping w0..w3 in v4..v7: v3 = hsum_ctl[3], p1 uses v0..v2 + dead acc reg tdead */
#define HB_SUM2_W(p0, p1, tdead)                                                              \
	SHUFV(8,  13 + 4 * (p0), 12 + 4 * (p0), 28) SHUFV(0,  13 + 4 * (p1), 12 + 4 * (p1), 28) \
	SHUFV(9,  13 + 4 * (p0), 12 + 4 * (p0), 29) SHUFV(1,  13 + 4 * (p1), 12 + 4 * (p1), 29) \
	ADD(8, 8, 9, DF_W)                          ADD(0, 0, 1, DF_W)                          \
	SHUFV(9,  15 + 4 * (p0), 14 + 4 * (p0), 28) SHUFV(1,  15 + 4 * (p1), 14 + 4 * (p1), 28) \
	SHUFV(10, 15 + 4 * (p0), 14 + 4 * (p0), 29) SHUFV(2,  15 + 4 * (p1), 14 + 4 * (p1), 29) \
	ADD(9, 9, 10, DF_W)                         ADD(1, 1, 2, DF_W)                          \
	SHUFV(10, 9, 8, 30)                         SHUFV(2, 1, 0, 30)                          \
	SHUFV(11, 9, 8, 3)                          SHUFV(tdead, 1, 0, 3)                       \
	ADD(10, 10, 11, DF_W)                       ADD(2, 2, tdead, DF_W)

void ojzdl_head4x4_mxu2(const int8_t *x, size_t npx, int ci, const int8_t *w, int co, int32_t *acc)
{
	size_t px, n4 = npx & ~(size_t)3;
	int o, c, k, o4 = co & ~3, nc = ci / 16;
	if (n4 > 0) {
		register const void *ctl __asm__("$8") = hsum_ctl;
		__asm__ volatile(LI(31, 1, DF_H) LU1Q(28, 0, GP0) LU1Q(29, 16, GP0) LU1Q(30, 32, GP0)
		                 : : "r"(ctl), "m"(hsum_ctl) : "memory");
	}
	/* o-group outer, pixel quad inner: one group's weights (4 x ci bytes) stay in the L1 data cache across the strip's quads */
	if (n4 > 0 && nc == 1) {
		for (o = 0; o < o4; o += 4) {
			{
				register const int8_t *w0 __asm__("$8") = w + (size_t)o * (size_t)ci;
				register const int8_t *w1 __asm__("$9") = w0 + ci;
				register const int8_t *w2 __asm__("$10") = w1 + ci;
				register const int8_t *w3 __asm__("$11") = w2 + ci;
				__asm__ volatile(LU1Q(4, 0, GP0) LU1Q(5, 0, GP1) LU1Q(6, 0, GP2) LU1Q(7, 0, GP3)
				                 : : "r"(w0), "r"(w1), "r"(w2), "r"(w3) : "memory");
			}
			for (px = 0; px < n4; px += 4) {
				const int8_t *xb = x + px * (size_t)ci;
				register const int8_t *x0 __asm__("$8") = xb;
				register const int8_t *x1 __asm__("$9") = xb + ci;
				register const int8_t *x2 __asm__("$10") = xb + 2 * ci;
				register const int8_t *x3 __asm__("$11") = xb + 3 * ci;
				register const void *ctl3 __asm__("$12") = hsum_ctl[3];
				register int32_t *a0 __asm__("$13") = acc + px * (size_t)co + o;
				register int32_t *a1 __asm__("$14") = a0 + co;
				register int32_t *a2 __asm__("$15") = a1 + co;
				__asm__ volatile(
					LU1Q(0, 0, GP0) LU1Q(1, 0, GP1) LU1Q(2, 0, GP2) LU1Q(3, 0, GP3)
					HB_DOT0(0) HB_DOT0(1) HB_DOT0(2) HB_DOT0(3)
					LU1Q(3, 0, GP4)
					HB_SUM2_W(0, 1, 12) SU1Q(10, 0, GP5) SU1Q(2, 0, GP6)
					HB_SUM2_W(2, 3, 20) SU1Q(10, 0, GP7)
					: : "r"(x0), "r"(x1), "r"(x2), "r"(x3), "r"(ctl3), "r"(a0), "r"(a1), "r"(a2), "m"(hsum_ctl)
					: "memory");
				{
					register int32_t *a3 __asm__("$8") = a2 + co;
					__asm__ volatile(SU1Q(2, 0, GP0) : : "r"(a3) : "memory");
				}
			}
		}
	} else if (n4 > 0) {
		for (o = 0; o < o4; o += 4)
			for (px = 0; px < n4; px += 4) {
				const int8_t *xb = x + px * (size_t)ci;
				register const int8_t *x0 __asm__("$8") = xb;
				register const int8_t *x1 __asm__("$9") = xb + ci;
				register const int8_t *x2 __asm__("$10") = xb + 2 * ci;
				register const int8_t *x3 __asm__("$11") = xb + 3 * ci;
				register const int8_t *w0 __asm__("$12") = w + (size_t)o * (size_t)ci;
				register const int8_t *w1 __asm__("$13") = w0 + ci;
				register const int8_t *w2 __asm__("$14") = w1 + ci;
				register const int8_t *w3 __asm__("$15") = w2 + ci;
				if (nc == 2) {
					__asm__ volatile(HB_CHUNK0(0) HB_CHUNK(1) : : HB_IN : "memory");
				} else if (nc == 3) {
					__asm__ volatile(HB_CHUNK0(0) HB_CHUNK(1) HB_CHUNK(2) : : HB_IN : "memory");
				} else {
					__asm__ volatile(HB_CHUNK0(0) HB_CHUNK(1) HB_CHUNK(2) HB_CHUNK(3) : : HB_IN : "memory");
					x0 += 64, x1 += 64, x2 += 64, x3 += 64;
					w0 += 64, w1 += 64, w2 += 64, w3 += 64;
					for (k = 4; k + 4 <= nc; k += 4) {
						__asm__ volatile(HB_CHUNK(0) HB_CHUNK(1) HB_CHUNK(2) HB_CHUNK(3) : : HB_IN : "memory");
						x0 += 64, x1 += 64, x2 += 64, x3 += 64;
						w0 += 64, w1 += 64, w2 += 64, w3 += 64;
					}
					for (k = nc & ~3; k < nc; k++) {
						__asm__ volatile(HB_CHUNK(0) : : HB_IN : "memory");
						x0 += 16, x1 += 16, x2 += 16, x3 += 16;
						w0 += 16, w1 += 16, w2 += 16, w3 += 16;
					}
				}
				{
					register const void *ctl __asm__("$8") = hsum_ctl[3];
					register int32_t *a0 __asm__("$9") = acc + px * (size_t)co + o;
					register int32_t *a1 __asm__("$10") = a0 + co;
					register int32_t *a2 __asm__("$11") = a1 + co;
					register int32_t *a3 __asm__("$12") = a2 + co;
					__asm__ volatile(
						LU1Q(7, 0, GP0)
						HB_SUM2(0, 1) SU1Q(10, 0, GP1) SU1Q(2, 0, GP2)
						HB_SUM2(2, 3) SU1Q(10, 0, GP3) SU1Q(2, 0, GP4)
						: : "r"(ctl), "r"(a0), "r"(a1), "r"(a2), "r"(a3), "m"(hsum_ctl) : "memory");
				}
			}
	}
	for (px = 0; px < n4; px += 4) {
		const int8_t *xb = x + px * ci;

		for (o = o4; o < co; o++) /* outputs past the last group of 4 */
			for (k = 0; k < 4; k++) {
				int32_t s = 0;
				for (c = 0; c < ci; c++)
					s += (int32_t)xb[k * ci + c] * w[(size_t)o * ci + c];
				acc[(px + k) * co + o] = s;
			}
	}
	if (n4 < npx) {
		if (ci <= 256)
			ojzdl_head4_mxu2(x + n4 * ci, npx - n4, ci, w, co, acc + n4 * co);
		else
			ojzdl_head_mxu2(x + n4 * ci, npx - n4, ci, w, co, acc + n4 * co);
	}
}

/* ---------------------------------------------------------------- vector head scale & strided row copy */
void ojzdl_head_scale_mxu2(const int32_t *acc, size_t npx, int co,
                           const int32_t *bias, const float *scale, float *out)
{
	size_t p;
	int c;
	for (p = 0; p < npx; p++, acc += co, out += co) {
		for (c = 0; c + 16 <= co; c += 16) {
			register const int32_t *ps __asm__("$8") = acc + c;
			register const int32_t *pb __asm__("$9") = bias + c;
			register const float *pf __asm__("$10") = scale + c;
			register float *po __asm__("$11") = out + c;
			__asm__ volatile(
				LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) LU1Q(2, 32, GP0) LU1Q(3, 48, GP0)
				LU1Q(4, 0, GP1) LU1Q(5, 16, GP1) LU1Q(6, 32, GP1) LU1Q(7, 48, GP1)
				LU1Q(8, 0, GP2) LU1Q(9, 16, GP2) LU1Q(10, 32, GP2) LU1Q(11, 48, GP2)
				ADD(0, 0, 4, DF_W) ADD(1, 1, 5, DF_W) ADD(2, 2, 6, DF_W) ADD(3, 3, 7, DF_W)
				V_CVTS(0, 0) V_CVTS(1, 1) V_CVTS(2, 2) V_CVTS(3, 3)
				V_FMUL(0, 0, 8) V_FMUL(1, 1, 9) V_FMUL(2, 2, 10) V_FMUL(3, 3, 11)
				SU1Q(0, 0, GP3) SU1Q(1, 16, GP3) SU1Q(2, 32, GP3) SU1Q(3, 48, GP3)
				: : "r"(ps), "r"(pb), "r"(pf), "r"(po) : "memory");
		}
		for (; c + 4 <= co; c += 4) {
			register const int32_t *ps __asm__("$8") = acc + c;
			register const int32_t *pb __asm__("$9") = bias + c;
			register const float *pf __asm__("$10") = scale + c;
			register float *po __asm__("$11") = out + c;
			__asm__ volatile(
				LU1Q(0, 0, GP0) LU1Q(4, 0, GP1) LU1Q(8, 0, GP2)
				ADD(0, 0, 4, DF_W) V_CVTS(0, 0) V_FMUL(0, 0, 8)
				SU1Q(0, 0, GP3)
				: : "r"(ps), "r"(pb), "r"(pf), "r"(po) : "memory");
		}
		for (; c < co; c++)
			out[c] = (float)(acc[c] + bias[c]) * scale[c];
	}
}

void ojzdl_copy_rows_mxu2(void *dst, size_t dst_stride, const void *src, size_t src_stride,
                          size_t row_bytes, size_t nrows)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;
	size_t p;

	if (row_bytes == 16) {
		for (p = 0; p < nrows; p++, d += dst_stride, s += src_stride) {
			register const uint8_t *ps __asm__("$8") = s;
			register uint8_t *pd __asm__("$9") = d;
			__asm__ volatile(LU1Q(0, 0, GP0) SU1Q(0, 0, GP1) : : "r"(ps), "r"(pd) : "memory");
		}
		return;
	}
	if (row_bytes == 32) {
		for (p = 0; p < nrows; p++, d += dst_stride, s += src_stride) {
			register const uint8_t *ps __asm__("$8") = s;
			register uint8_t *pd __asm__("$9") = d;
			__asm__ volatile(LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) SU1Q(0, 0, GP1) SU1Q(1, 16, GP1)
			                 : : "r"(ps), "r"(pd) : "memory");
		}
		return;
	}
	if (row_bytes == 64) {
		for (p = 0; p < nrows; p++, d += dst_stride, s += src_stride) {
			register const uint8_t *ps __asm__("$8") = s;
			register uint8_t *pd __asm__("$9") = d;
			__asm__ volatile(
				LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) LU1Q(2, 32, GP0) LU1Q(3, 48, GP0)
				SU1Q(0, 0, GP1) SU1Q(1, 16, GP1) SU1Q(2, 32, GP1) SU1Q(3, 48, GP1)
				: : "r"(ps), "r"(pd) : "memory");
		}
		return;
	}
	if (row_bytes >= 16) {
		for (p = 0; p < nrows; p++, d += dst_stride, s += src_stride) {
			size_t k = 0;
			for (; k + 64 <= row_bytes; k += 64) {
				register const uint8_t *ps __asm__("$8") = s + k;
				register uint8_t *pd __asm__("$9") = d + k;
				__asm__ volatile(
					LU1Q(0, 0, GP0) LU1Q(1, 16, GP0) LU1Q(2, 32, GP0) LU1Q(3, 48, GP0)
					SU1Q(0, 0, GP1) SU1Q(1, 16, GP1) SU1Q(2, 32, GP1) SU1Q(3, 48, GP1)
					: : "r"(ps), "r"(pd) : "memory");
			}
			for (; k + 16 <= row_bytes; k += 16) {
				register const uint8_t *ps __asm__("$8") = s + k;
				register uint8_t *pd __asm__("$9") = d + k;
				__asm__ volatile(LU1Q(0, 0, GP0) SU1Q(0, 0, GP1) : : "r"(ps), "r"(pd) : "memory");
			}
			if (k < row_bytes)
				memcpy(d + k, s + k, row_bytes - k);
		}
		return;
	}
	for (p = 0; p < nrows; p++, d += dst_stride, s += src_stride)
		memcpy(d, s, row_bytes);
}

/* ---------------------------------------------------------------- eltwise (type 78)
 * [fmt: Layer types] u = round_half_even((ua + ub) / 2), ua = a + 2^(bits_in-1),
 * clamp to 2^bits_out - 1, stored u - 2^(bits_out-1). Byte lanes: needs bits_in <= 6
 * (ua + ub <= 126). rhe(s/2) = (s + ((s >> 1) & 1)) >> 1, and (k & 1) = k - 2 (k >> 1).
 * v20 = 2^bits_in, v21 = hi, v22 = 2^(bits_out-1). */
static void add_consts(int bits_in, int bits_out)
{
	int8_t c2[16] __attribute__((aligned(16))), hi[16] __attribute__((aligned(16))),
	       yo[16] __attribute__((aligned(16)));
	int k;
	for (k = 0; k < 16; k++) {
		c2[k] = (int8_t)(1 << bits_in);
		hi[k] = (int8_t)((1 << bits_out) - 1 > 127 ? 127 : (1 << bits_out) - 1);
		yo[k] = (int8_t)(1 << (bits_out - 1));
	}
	{
		register const void *p0 __asm__("$8") = c2;
		register const void *p1 __asm__("$9") = hi;
		register const void *p2 __asm__("$10") = yo;
		__asm__ volatile(LU1Q(20, 0, GP0) LU1Q(21, 0, GP1) LU1Q(22, 0, GP2)
		                 : : "r"(p0), "r"(p1), "r"(p2), "m"(c2), "m"(hi), "m"(yo) : "memory");
	}
}

/* 16 bytes: GP0 = a, GP1 = b, GP2 = dst */
#define ADD_MEAN16                                                      \
	LU1Q(0, 0, GP0) LU1Q(1, 0, GP1)                                 \
	ADD(0, 0, 1, DF_B) ADD(0, 0, 20, DF_B)  /* s = ua + ub */      \
	SRAI(1, 0, 1, DF_B) SRAI(2, 1, 1, DF_B) /* k = s >> 1, k >> 1 */ \
	ADD(2, 2, 2, DF_B) SUB(1, 1, 2, DF_B)   /* k & 1 */            \
	ADD(0, 0, 1, DF_B) SRAI(0, 0, 1, DF_B)  /* rhe(s / 2) */       \
	MINS(0, 0, 21, DF_B) SUB(0, 0, 22, DF_B)                        \
	SU1Q(0, 0, GP2)

/* Returns bytes done (n & ~15). */
size_t ojzdl_add_mxu2(const int8_t *a, const int8_t *b, size_t n, int bits_in, int bits_out, int8_t *dst)
{
	size_t i;
	add_consts(bits_in, bits_out);
	for (i = 0; i + 16 <= n; i += 16) {
		register const int8_t *pa __asm__("$8") = a + i;
		register const int8_t *pb __asm__("$9") = b + i;
		register int8_t *o __asm__("$10") = dst + i;
		__asm__ volatile(ADD_MEAN16 : : "r"(pa), "r"(pb), "r"(o) : "memory");
	}
	return i;
}

/* The same over npx pixels of c bytes, inputs contiguous, output pixel p at dst + p * dst_stride
 * (writing into a wider blob). Returns the bytes done per pixel (c & ~15). */
size_t ojzdl_add_rows_mxu2(const int8_t *a, const int8_t *b, size_t npx, size_t c, int bits_in, int bits_out,
                           int8_t *dst, size_t dst_stride)
{
	size_t px, i, c16 = c & ~(size_t)15;
	add_consts(bits_in, bits_out);
	for (px = 0; px < npx; px++)
		for (i = 0; i < c16; i += 16) {
			register const int8_t *pa __asm__("$8") = a + px * c + i;
			register const int8_t *pb __asm__("$9") = b + px * c + i;
			register int8_t *o __asm__("$10") = dst + px * dst_stride + i;
			__asm__ volatile(ADD_MEAN16 : : "r"(pa), "r"(pb), "r"(o) : "memory");
		}
	return c16;
}

/* ---------------------------------------------------------------- OGX DADDS.h QSUM
 * Shared by OGX's 1x1 and 3x3 depthwise --target t31 paths: uint8 input in [x_lo, x_hi] <= 127,
 * int16 sums that wrap (S_max - S_min <= 65535 per channel, so acc - mid is the exact sum - mid),
 * then r2 = 4 (acc - mid) + bfp (bfp = B + 128 T + 4 mid, 16 outputs permuted even/odd as the
 * DOTPS.w widening leaves them), u = trunc(min(max(r2 * rcp, lo), hi)).
 *
 * The epilogue clamps once in float: FMAX(r2 * rcp, flo) with flo = (float)lo. It gives the
 * bytes of the int MAXS(r2, 0) + [FMAX lo] it replaces: rcp >= 0 (qs_fit_rcp; 0 only when hi is 0)
 * and lo >= 0, so for r2 >= 0 both are r2 * rcp clamped to lo, and for r2 < 0 both end at
 * max(<= 0, lo) = lo (or -0.0 vs +0.0 when lo = 0, which V_TRUNC turns into the same 0). */

/* the four r2 vectors of a pixel (d0..d3, loaded with bfp) += 4 (acc - mid) of its (lo, hi),
 * with mask_even4 / mask_odd4 in me / mo */
#define QS_R2(lo, hi, d0, d1, d2, d3, me, mo)                                                     \
	DADDS(d0, lo, me, DF_W) DADDS(d1, lo, mo, DF_W) DADDS(d2, hi, me, DF_W) DADDS(d3, hi, mo, DF_W)
#define QS_LOAD4(d0, d1, d2, d3, off, R)                                                          \
	LU1Q(d0, (off), R) LU1Q(d1, (off) + 16, R) LU1Q(d2, (off) + 32, R) LU1Q(d3, (off) + 48, R)
/* r2 -> clamped, truncated int32 of A (a0..a3) and B (b0..b3) with rcp in r0..r3 */
#define QS_EPI2(a0, a1, a2, a3, b0, b1, b2, b3, r0, r1, r2, r3)                                   \
	V_CVTS(a0, a0) V_CVTS(b0, b0) V_CVTS(a1, a1) V_CVTS(b1, b1)                                 \
	V_CVTS(a2, a2) V_CVTS(b2, b2) V_CVTS(a3, a3) V_CVTS(b3, b3)                                 \
	V_FMUL(a0, a0, r0) V_FMUL(b0, b0, r0) V_FMUL(a1, a1, r1) V_FMUL(b1, b1, r1)                 \
	V_FMUL(a2, a2, r2) V_FMUL(b2, b2, r2) V_FMUL(a3, a3, r3) V_FMUL(b3, b3, r3)                 \
	V_FMAX(a0, a0, 30) V_FMAX(b0, b0, 30) V_FMAX(a1, a1, 30) V_FMAX(b1, b1, 30)                 \
	V_FMAX(a2, a2, 30) V_FMAX(b2, b2, 30) V_FMAX(a3, a3, 30) V_FMAX(b3, b3, 30)                 \
	V_FMIN(a0, a0, 31) V_FMIN(b0, b0, 31) V_FMIN(a1, a1, 31) V_FMIN(b1, b1, 31)                 \
	V_FMIN(a2, a2, 31) V_FMIN(b2, b2, 31) V_FMIN(a3, a3, 31) V_FMIN(b3, b3, 31)                 \
	V_TRUNC(a0, a0) V_TRUNC(b0, b0) V_TRUNC(a1, a1) V_TRUNC(b1, b1)                             \
	V_TRUNC(a2, a2) V_TRUNC(b2, b2) V_TRUNC(a3, a3) V_TRUNC(b3, b3)
/* narrow the 16 words d0..d3 (even, odd, even, odd outputs) to bytes in d0 (in place) with the
 * selectors nsel_lo / nsel_hi in nl / nh */
#define QS_NARROW(d0, d1, d2, d3, nl, nh) SHUFV(d0, d1, d0, nl) SHUFV(d2, d3, d2, nh) ORV(d0, d0, d2)

/* 4 x 16 block (the co % 32 == 16 tail; PW_STEP's map: v0..v7 accumulators, v8..v17 dot),
 * requant two pixels at a time as the 4 x 32 block below: r2 of A / B in v8..v11 / v12..v15,
 * rcp in the first pair's consumed accumulators v0..v3; held for the group: v18, v19 mid,
 * v24, v25 mask_even4 / mask_odd4, v26, v27 narrowing selectors, v30 flo, v31 fhi. */
#define PWQ16_PAIR(al, ah, bl, bh, OA, OB, LOADR)                                                 \
	QS_LOAD4(8, 9, 10, 11, 0, GP4) QS_LOAD4(12, 13, 14, 15, 0, GP4)                           \
	SUB(al, al, 18, DF_H) SUB(bl, bl, 18, DF_H) SUB(ah, ah, 19, DF_H) SUB(bh, bh, 19, DF_H)   \
	QS_R2(al, ah, 8, 9, 10, 11, 24, 25) QS_R2(bl, bh, 12, 13, 14, 15, 24, 25)                 \
	LOADR                                                                                     \
	QS_EPI2(8, 9, 10, 11, 12, 13, 14, 15, 0, 1, 2, 3)                                         \
	QS_NARROW(8, 9, 10, 11, 26, 27) QS_NARROW(12, 13, 14, 15, 26, 27)                         \
	SU1Q(8, 0, OA) SU1Q(12, 0, OB)

/* blocks b0..b1 of the single 16-output group og */
static void pwq16_group(const uint8_t *x, size_t b0, size_t b1, int ci, const int8_t *wp, int og,
                        const int16_t *mid16, const int32_t *bfp, const float *rcpp,
                        const float *flo, const float *fhi, uint8_t *dst, size_t dst_stride)
{
	size_t b;
	int c0, ncp = ci / 2;

	{
		register const void *a0 __asm__("$8") = mask_even4;
		register const void *a1 __asm__("$9") = mask_odd4;
		register const void *a2 __asm__("$10") = nsel_lo;
		register const void *a3 __asm__("$11") = nsel_hi;
		register const void *a4 __asm__("$12") = flo;
		register const void *a5 __asm__("$13") = fhi;
		register const int16_t *pm __asm__("$14") = mid16 + 16 * og;
		__asm__ volatile(LU1Q(24, 0, GP0) LU1Q(25, 0, GP1) LU1Q(26, 0, GP2) LU1Q(27, 0, GP3)
		                 LU1Q(30, 0, GP4) LU1Q(31, 0, GP5) LU1Q(18, 0, GP6) LU1Q(19, 16, GP6)
		                 : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(a4), "r"(a5), "r"(pm) : "memory");
	}
	for (b = b0; b < b1; b++) {
		const uint8_t *xb = x + b * 4 * (size_t)ci;
		{
			register const uint8_t *i0 __asm__("$8") = xb;
			register const uint8_t *i1 __asm__("$9") = xb + ci;
			register const uint8_t *i2 __asm__("$10") = xb + 2 * ci;
			register const uint8_t *i3 __asm__("$11") = xb + 3 * ci;
			register const int8_t *pw __asm__("$12") = wp + (size_t)og * (size_t)ncp * 32;
			__asm__ volatile(LU1Q(10, 0, GP0) LU1Q(11, 0, GP1) LU1Q(12, 0, GP2) LU1Q(13, 0, GP3)
			                 PW_STEP_OP(0, DOTPS) PW_STEP(1) PW_STEP(2) PW_STEP(3)
			                 PW_STEP(4) PW_STEP(5) PW_STEP(6) PW_STEP(7)
			                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw) : "memory");
		}
		for (c0 = 16; c0 < ci; c0 += 16) {
			register const uint8_t *i0 __asm__("$8") = xb + c0;
			register const uint8_t *i1 __asm__("$9") = xb + ci + c0;
			register const uint8_t *i2 __asm__("$10") = xb + 2 * ci + c0;
			register const uint8_t *i3 __asm__("$11") = xb + 3 * ci + c0;
			register const int8_t *pw __asm__("$12") = wp + ((size_t)og * ncp + c0 / 2) * 32;
			__asm__ volatile(LU1Q(10, 0, GP0) LU1Q(11, 0, GP1) LU1Q(12, 0, GP2) LU1Q(13, 0, GP3)
			                 PW_STEP(0) PW_STEP(1) PW_STEP(2) PW_STEP(3)
			                 PW_STEP(4) PW_STEP(5) PW_STEP(6) PW_STEP(7)
			                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw) : "memory");
		}
		{
			uint8_t *d0 = dst + b * 4 * dst_stride + (size_t)og * 16;
			register uint8_t *o0 __asm__("$8") = d0;
			register uint8_t *o1 __asm__("$9") = d0 + dst_stride;
			register uint8_t *o2 __asm__("$10") = o1 + dst_stride;
			register uint8_t *o3 __asm__("$11") = o2 + dst_stride;
			register const int32_t *pb __asm__("$12") = bfp + 16 * og;
			register const float *pr __asm__("$13") = rcpp + 16 * og;
			__asm__ volatile(PWQ16_PAIR(0, 1, 2, 3, GP0, GP1, QS_LOAD4(0, 1, 2, 3, 0, GP5))
			                 PWQ16_PAIR(4, 5, 6, 7, GP2, GP3, )
			                 : : "r"(o0), "r"(o1), "r"(o2), "r"(o3), "r"(pb), "r"(pr) : "memory");
		}
	}
}

/* 1x1, 4 pixels x 32 outputs (groups og, og + 1), as ojzdl_pw_mxu2's pw32_block:
 *   v0..v15  int16 accumulators, pixel p: v(4p)..v(4p+3) = outputs 0..7, 8..15, 16..23, 24..31
 *   v16..v19 weight pairs of og (v16, v17) and og + 1 (v18, v19)
 *   v20..v23 16 input bytes of pixels 0..3      v24..v27 broadcast input pair per pixel
 * The first 16-input chunk writes the accumulators (DOTPS.h) instead of zeroing them.
 * Requant, half h (outputs 16h..16h+15) of two pixels A and B at a time, eight independent
 * vectors so the in-order core is not waiting on each one's latency chain:
 *   v16..v19 / v20..v23 r2 of A / B (loaded with bfp, then DADDS.w adds 4 (acc - mid))
 *   v24, v25 mid (lo, hi)    v26, v27 mask_even4 / mask_odd4 (reloaded: the dot uses v26, v27)
 *   v28, v29 narrowing selectors    v30 flo    v31 fhi (held for the whole call)
 *   rcp goes into the first pair's freed accumulators (r0..r3) and serves both pairs. */
#define PWQ32_STEP(k, OP)                                                                         \
	LU1Q(16, (k) * 32, GP4) LU1Q(17, (k) * 32 + 16, GP4)                                      \
	LU1Q(18, (k) * 32, GP5) LU1Q(19, (k) * 32 + 16, GP5)                                      \
	REPI(24, 20, k, DF_H) REPI(25, 21, k, DF_H)                                               \
	REPI(26, 22, k, DF_H) REPI(27, 23, k, DF_H)                                               \
	OP(0, 16, 24, DF_H) OP(1, 17, 24, DF_H) OP(2, 18, 24, DF_H) OP(3, 19, 24, DF_H)           \
	OP(4, 16, 25, DF_H) OP(5, 17, 25, DF_H) OP(6, 18, 25, DF_H) OP(7, 19, 25, DF_H)           \
	OP(8, 16, 26, DF_H) OP(9, 17, 26, DF_H) OP(10, 18, 26, DF_H) OP(11, 19, 26, DF_H)         \
	OP(12, 16, 27, DF_H) OP(13, 17, 27, DF_H) OP(14, 18, 27, DF_H) OP(15, 19, 27, DF_H)
#define PWQ32_CHUNK(OP0)                                                                          \
	LU1Q(20, 0, GP0) LU1Q(21, 0, GP1) LU1Q(22, 0, GP2) LU1Q(23, 0, GP3)                       \
	PWQ32_STEP(0, OP0) PWQ32_STEP(1, DADDS) PWQ32_STEP(2, DADDS) PWQ32_STEP(3, DADDS)         \
	PWQ32_STEP(4, DADDS) PWQ32_STEP(5, DADDS) PWQ32_STEP(6, DADDS) PWQ32_STEP(7, DADDS)

/* half h of pixels A (accumulators al, ah) and B (bl, bh) to GPRs OA, OB; mid in v24/v25,
 * bfp at GP2; rcp in r0..r3 (LOADR loads it there from GP3 once A and B's accumulators,
 * which the first pair passes as r0..r3, are consumed; the second pair finds it there) */
#define PWQ32_PAIR(al, ah, bl, bh, OA, OB, h, r0, r1, r2, r3, LOADR)                             \
	QS_LOAD4(16, 17, 18, 19, 64 * (h), GP2) QS_LOAD4(20, 21, 22, 23, 64 * (h), GP2)           \
	SUB(al, al, 24, DF_H) SUB(bl, bl, 24, DF_H) SUB(ah, ah, 25, DF_H) SUB(bh, bh, 25, DF_H)   \
	QS_R2(al, ah, 16, 17, 18, 19, 26, 27) QS_R2(bl, bh, 20, 21, 22, 23, 26, 27)               \
	LOADR                                                                                     \
	QS_EPI2(16, 17, 18, 19, 20, 21, 22, 23, r0, r1, r2, r3)                                   \
	QS_NARROW(16, 17, 18, 19, 28, 29) QS_NARROW(20, 21, 22, 23, 28, 29)                       \
	SU1Q(16, 16 * (h), OA) SU1Q(20, 16 * (h), OB)
/* half h of the block: pixels (0, 1), then (2, 3) with the same rcp registers */
#define PWQ32_HALF(h)                                                                             \
	LU1Q(24, 32 * (h), GP1) LU1Q(25, 32 * (h) + 16, GP1)                                      \
	PWQ32_PAIR(2 * (h), 2 * (h) + 1, 4 + 2 * (h), 5 + 2 * (h), GP4, GP5, h,                   \
	           2 * (h), 2 * (h) + 1, 4 + 2 * (h), 5 + 2 * (h),                                \
	           QS_LOAD4(2 * (h), 2 * (h) + 1, 4 + 2 * (h), 5 + 2 * (h), 64 * (h), GP3))       \
	PWQ32_PAIR(8 + 2 * (h), 9 + 2 * (h), 12 + 2 * (h), 13 + 2 * (h), GP6, GP7, h,             \
	           2 * (h), 2 * (h) + 1, 4 + 2 * (h), 5 + 2 * (h), )

/* one block of 4 pixels x 32 outputs; wg = group og's weights (ci * 16 bytes per group);
 * pm, pb, pr = og's first mid16, bfp, rcp; d0 = pixel 0's output og * 16 */
static inline void pwq32_block(const uint8_t *xb, int ci, const int8_t *wg, const int16_t *pm,
                               const int32_t *pb, const float *pr, uint8_t *d0, size_t dst_stride)
{
	int c0;
	{
		register const uint8_t *i0 __asm__("$8") = xb;
		register const uint8_t *i1 __asm__("$9") = xb + ci;
		register const uint8_t *i2 __asm__("$10") = xb + 2 * ci;
		register const uint8_t *i3 __asm__("$11") = xb + 3 * ci;
		register const int8_t *pw0 __asm__("$12") = wg;
		register const int8_t *pw1 __asm__("$13") = wg + (size_t)ci * 16;
		__asm__ volatile(PWQ32_CHUNK(DOTPS)
		                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw0), "r"(pw1) : "memory");
	}
	for (c0 = 16; c0 < ci; c0 += 16) {
		register const uint8_t *i0 __asm__("$8") = xb + c0;
		register const uint8_t *i1 __asm__("$9") = xb + ci + c0;
		register const uint8_t *i2 __asm__("$10") = xb + 2 * ci + c0;
		register const uint8_t *i3 __asm__("$11") = xb + 3 * ci + c0;
		register const int8_t *pw0 __asm__("$12") = wg + (size_t)c0 * 16;
		register const int8_t *pw1 __asm__("$13") = pw0 + (size_t)ci * 16;
		__asm__ volatile(PWQ32_CHUNK(DADDS)
		                 : : "r"(i0), "r"(i1), "r"(i2), "r"(i3), "r"(pw0), "r"(pw1) : "memory");
	}
	{
		register const int16_t *rk __asm__("$24") = mask_odd4;
		register const void *pk __asm__("$8") = mask_even4;
		register const int16_t *rm __asm__("$9") = pm;
		register const int32_t *rb __asm__("$10") = pb;
		register const float *rr __asm__("$11") = pr;
		register uint8_t *o0 __asm__("$12") = d0;
		register uint8_t *o1 __asm__("$13") = d0 + dst_stride;
		register uint8_t *o2 __asm__("$14") = d0 + 2 * dst_stride;
		register uint8_t *o3 __asm__("$15") = d0 + 3 * dst_stride;
		__asm__ volatile(LU1Q(26, 0, GP0) LU1Q(27, 0, 24)
		                 PWQ32_HALF(0) PWQ32_HALF(1)
		                 : : "r"(pk), "r"(rk), "r"(rm), "r"(rb), "r"(rr), "r"(o0), "r"(o1), "r"(o2), "r"(o3)
		                 : "memory");
	}
}

/* Loop order as ojzdl_pw_mxu2 (PW_L1_INPUT): with an input over 16 KB, weights under 32 KB and
 * co > 32, every output group sweeps a ~4 KB chunk of pixels while it is in L1. */
size_t ojzdl_pw_dadds_qs_mxu2(const uint8_t *x, size_t npx, int ci, const int8_t *wp, int co,
                              const int16_t *mid16, const int32_t *bfp, const float *rcpp,
                              int lo, int hi, uint8_t *dst, size_t dst_stride)
{
	size_t nblk = npx / 4, chunk = nblk, gstride = (size_t)ci * 16, b0, b1, b;
	int og, co32 = co & ~31;
	float flo[4] __attribute__((aligned(16))) = { (float)lo, (float)lo, (float)lo, (float)lo };
	float fhi[4] __attribute__((aligned(16))) = { (float)hi, (float)hi, (float)hi, (float)hi };

	if (npx * (size_t)ci > PW_L1_INPUT && (size_t)ci * (size_t)co < PW_L1_WEIGHTS && co > 32)
		chunk = PW_CHUNK / (4 * (size_t)ci);
	for (b0 = 0; b0 < nblk; b0 = b1) {
		b1 = nblk - b0 > chunk ? b0 + chunk : nblk;
		if (co32 > 0) {
			register const uint8_t *p0 __asm__("$8") = nsel_lo;
			register const uint8_t *p1 __asm__("$9") = nsel_hi;
			register const float *p2 __asm__("$10") = flo;
			register const float *p3 __asm__("$11") = fhi;
			__asm__ volatile(LU1Q(28, 0, GP0) LU1Q(29, 0, GP1) LU1Q(30, 0, GP2) LU1Q(31, 0, GP3)
			                 : : "r"(p0), "r"(p1), "r"(p2), "r"(p3), "m"(flo), "m"(fhi) : "memory");
			for (og = 0; og < co32 / 16; og += 2)
				for (b = b0; b < b1; b++)
					pwq32_block(x + b * 4 * (size_t)ci, ci, wp + (size_t)og * gstride,
					            mid16 + 16 * og, bfp + 16 * og, rcpp + 16 * og,
					            dst + b * 4 * dst_stride + (size_t)og * 16, dst_stride);
		}
		if (co32 < co) /* co % 32 == 16: the last group, 16 outputs */
			pwq16_group(x, b0, b1, ci, wp, co32 / 16, mid16, bfp, rcpp, flo, fhi, dst, dst_stride);
	}
	return nblk * 4;
}
/* 3x3 depthwise, two output pixels per block, A and the next one B (as ojzdl_dw_row_mxu2):
 * each step loads both pixels' tap pair, then interleaves and accumulates both, and the two
 * requants run side by side, so one pixel's dependent chain overlaps the other's.
 *   v8..v17  weights (5 pairs x lo/hi)   v18, v19 mid (lo, hi)
 *   v24, v25 mask_even4 / mask_odd4      v26, v27 narrowing selectors
 *   v28, v29 interleave selectors        v30 flo    v31 fhi
 *   A: acc v0/v1, taps v2/v3, temp v4    B: acc v5/v6, taps v7/v20, temp v21
 * Requant: r2 of A in v2, v3, v4, v22 and of B in v7, v20, v21, v23 (loaded with bfp), rcp in
 * the consumed accumulators v0, v1, v5, v6 (shared by A and B).
 * The second SHUFV of a pair writes over the tap it reads (SHUFV reads both sources first).
 * GPRs: rows GP0..GP2 at pixel A; GP3..GP6 = c, 2c, 3c, 4c; GP7 = A's output; $24 = bfp,
 * $25 = rcp, $16 = B's output offset (dst_stride). A's taps are at column offsets 0, c, 2c;
 * B's at c, 2c, 3c (stride 1), 2c, 3c, 4c (stride 2), or 0, c, 2c with B's output offset 0 for
 * a last, odd pixel (B repeats A and stores the same bytes). */
#define QDW2_PAIR(p, OP, LA0, LA1, LB0, LB1)                                                     \
	LA0 LA1 LB0 LB1                                                                          \
	SHUFV(4, 3, 2, 28) SHUFV(21, 20, 7, 28)                                                  \
	SHUFV(2, 3, 2, 29) SHUFV(7, 20, 7, 29)                                                   \
	OP(0, 8 + 2 * (p), 4, DF_H) OP(5, 8 + 2 * (p), 21, DF_H)                                 \
	OP(1, 9 + 2 * (p), 2, DF_H) OP(6, 9 + 2 * (p), 7, DF_H)
/* tap 8 paired with itself; the pad slot's weight is 0 */
#define QDW2_PAD(LA, LB)                                                                         \
	LA LB                                                                                    \
	SHUFV(2, 3, 3, 28) SHUFV(7, 20, 20, 28)                                                  \
	SHUFV(4, 3, 3, 29) SHUFV(21, 20, 20, 29)                                                 \
	DADDS(0, 16, 2, DF_H) DADDS(5, 16, 7, DF_H)                                              \
	DADDS(1, 17, 4, DF_H) DADDS(6, 17, 21, DF_H)
#define QDW2_REQ                                                                                 \
	SUB(0, 0, 18, DF_H) SUB(5, 5, 18, DF_H) SUB(1, 1, 19, DF_H) SUB(6, 6, 19, DF_H)          \
	QS_LOAD4(2, 3, 4, 22, 0, 24) QS_LOAD4(7, 20, 21, 23, 0, 24)                              \
	QS_R2(0, 1, 2, 3, 4, 22, 24, 25) QS_R2(5, 6, 7, 20, 21, 23, 24, 25)                      \
	QS_LOAD4(0, 1, 5, 6, 0, 25)                                                              \
	QS_EPI2(2, 3, 4, 22, 7, 20, 21, 23, 0, 1, 5, 6)                                          \
	QS_NARROW(2, 3, 4, 22, 26, 27) QS_NARROW(7, 20, 21, 23, 26, 27)                          \
	SU1Q(2, 0, GP7) SU1QX(7, GP7, 16)
/* B0..B2 = the index registers of B's columns */
#define QDW2_ROW(B0, B1, B2)                                                                     \
	QDW2_PAIR(0, DOTPS, TAP0(2, GP0), TAP1(3, GP0), LU1QX(7, GP0, B0), LU1QX(20, GP0, B1))   \
	QDW2_PAIR(1, DADDS, TAP2(2, GP0), TAP0(3, GP1), LU1QX(7, GP0, B2), LU1QX(20, GP1, B0))   \
	QDW2_PAIR(2, DADDS, TAP1(2, GP1), TAP2(3, GP1), LU1QX(7, GP1, B1), LU1QX(20, GP1, B2))   \
	QDW2_PAIR(3, DADDS, TAP0(2, GP2), TAP1(3, GP2), LU1QX(7, GP2, B0), LU1QX(20, GP2, B1))   \
	QDW2_PAD(TAP2(3, GP2), LU1QX(20, GP2, B2))                                               \
	QDW2_REQ
#define QDW2_IN "r"(p0), "r"(p1), "r"(p2), "r"(rc1), "r"(rc2), "r"(rc3), "r"(rc4), "r"(po), \
	"r"(pb), "r"(pr), "r"(ob)

/* Loop order: the 16-channel groups sweep the three rows; rows over QDW_L1_ROWS go in chunks of
 * output pixels whose rows fit it, every group sweeping a chunk before the next, so the rows
 * stay in L1 instead of coming from memory once per group (as ojzdl_dw_row_mxu2). */
#define QDW_L1_ROWS 16384

void ojzdl_dw_row_dadds_qs_mxu2(const uint8_t *r0, const uint8_t *r1, const uint8_t *r2, int wo, int c,
                                int stride, const int8_t *wt, const int16_t *mid16, const int32_t *bfp,
                                const float *rcpp, int lo, int hi, uint8_t *dst, size_t dst_stride)
{
	int g, ox, x0, x1, chunk = wo;
	size_t c1 = (size_t)c, c2 = 2 * (size_t)c, c3 = 3 * (size_t)c, c4 = 4 * (size_t)c;
	float flo[4] __attribute__((aligned(16))) = { (float)lo, (float)lo, (float)lo, (float)lo };
	float fhi[4] __attribute__((aligned(16))) = { (float)hi, (float)hi, (float)hi, (float)hi };

	if (3 * ((size_t)wo * (size_t)stride + 2) * c1 > QDW_L1_ROWS) {
		chunk = (int)(QDW_L1_ROWS / (3 * (size_t)stride * c1)) & ~1; /* even: pairs never straddle */
		if (chunk < 2)
			chunk = 2;
	}
	{
		register const void *a0 __asm__("$8") = mask_even4;
		register const void *a1 __asm__("$9") = mask_odd4;
		register const void *a2 __asm__("$10") = nsel_lo;
		register const void *a3 __asm__("$11") = nsel_hi;
		register const void *a4 __asm__("$12") = ilv_lo;
		register const void *a5 __asm__("$13") = ilv_hi;
		register const void *a6 __asm__("$14") = flo;
		register const void *a7 __asm__("$15") = fhi;
		__asm__ volatile(LU1Q(24, 0, GP0) LU1Q(25, 0, GP1) LU1Q(26, 0, GP2) LU1Q(27, 0, GP3)
		                 LU1Q(28, 0, GP4) LU1Q(29, 0, GP5) LU1Q(30, 0, GP6) LU1Q(31, 0, GP7)
		                 : : "r"(a0), "r"(a1), "r"(a2), "r"(a3), "r"(a4), "r"(a5), "r"(a6), "r"(a7),
		                   "m"(flo), "m"(fhi) : "memory");
	}
	for (x0 = 0; x0 < wo; x0 = x1) {
		x1 = wo - x0 > chunk ? x0 + chunk : wo;
		for (g = 0; g < c / 16; g++) {
			{
				register const int8_t *w __asm__("$8") = wt + 160 * g;
				register const int16_t *pm __asm__("$9") = mid16 + 16 * g;
				__asm__ volatile(LU1Q(8, 0, GP0) LU1Q(9, 16, GP0) LU1Q(10, 32, GP0) LU1Q(11, 48, GP0)
				                 LU1Q(12, 64, GP0) LU1Q(13, 80, GP0) LU1Q(14, 96, GP0) LU1Q(15, 112, GP0)
				                 LU1Q(16, 128, GP0) LU1Q(17, 144, GP0)
				                 LU1Q(18, 0, GP1) LU1Q(19, 16, GP1)
				                 : : "r"(w), "r"(pm) : "memory");
			}
			for (ox = x0; ox < x1; ox += 2) {
				size_t off = (size_t)ox * (size_t)stride * c1 + (size_t)16 * g;
				register const uint8_t *p0 __asm__("$8") = r0 + off;
				register const uint8_t *p1 __asm__("$9") = r1 + off;
				register const uint8_t *p2 __asm__("$10") = r2 + off;
				register size_t rc1 __asm__("$11") = c1;
				register size_t rc2 __asm__("$12") = c2;
				register size_t rc3 __asm__("$13") = c3;
				register size_t rc4 __asm__("$14") = c4;
				register uint8_t *po __asm__("$15") = dst + (size_t)ox * dst_stride + (size_t)16 * g;
				register const int32_t *pb __asm__("$24") = bfp + 16 * g;
				register const float *pr __asm__("$25") = rcpp + 16 * g;
				if (ox + 1 == x1) { /* odd count: B repeats A and stores the same 16 bytes */
					register size_t ob __asm__("$16") = 0;
					__asm__ volatile(QDW2_ROW(0, GP3, GP4) : : QDW2_IN : "memory");
				} else {
					register size_t ob __asm__("$16") = dst_stride;
					if (stride == 1)
						__asm__ volatile(QDW2_ROW(GP3, GP4, GP5) : : QDW2_IN : "memory");
					else
						__asm__ volatile(QDW2_ROW(GP4, GP5, GP6) : : QDW2_IN : "memory");
				}
			}
		}
	}
}

#endif

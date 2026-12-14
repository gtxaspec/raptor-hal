/* ojzdl: open runtime for JZDL v5 models. Plain C reference path (step 1).
 *
 * Every rule here is from ../../jzdl-format.md ("Layer types", "Arithmetic"),
 * found by designed experiments against libjzdl 5.4.0 under QEMU and checked
 * on the v3. Section names are cited as [fmt: <section>].
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */
#include "ojzdl.h"
#include "ojzdl_mxu2.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* [fmt: File layout] header words before the per-layer records */
#define HDR_WORDS 8
#define HDR_PARAM_OFS 24
/* versions 4 (e.g. Ingenic's yolov5 sample) and 5 (persondet) [fmt: File layout] */

/* [fmt: Layer types] */
enum {
	T_INPUT = 16, T_SPLIT = 33, T_CONV_FIRST = 46, T_HEAD = 51, T_PW = 53,
	T_UPSAMPLE = 69, T_CONCAT = 71, T_DW = 73, T_PW_POOL = 74, T_POOL = 75,
	T_PACK = 76, T_ELTWISE = 78,
	/* 8-bit variants (the Magik 1.0 kit's Txx YOLOv5 at 8 bits): int32
	 * bias/mult/shift with Q31, as the first conv [fmt: Layer types] */
	T_HEAD8 = 50, T_PW8 = 52, T_DW8 = 65,
};

/* the 8-bit types: int32 requant, Q31, no int16 wrap */
#define IS8(t) ((t) == T_PW8 || (t) == T_DW8)

/* [fmt: Arithmetic] MXU2 weight blocks: 16 outputs x 2 inputs = 32 bytes */
#define GRP 16
#define BLK 32
/* [fmt: Weight sizes] v5 pads 9 taps to 10 */
#define TAPS_PADDED 10
/* [fmt: Arithmetic] Q of the requant multiply */
#define Q_FIRST 31
#define Q_OTHER 15
/* [fmt: Arithmetic] input = rgb - 128, 8-bit */
#define IMG_BITS 8
#define IMG_OFFSET 128

#define MAX_IO 4 /* most bottoms/tops of any supported type (concat: 2) */

typedef struct {
	int h, w, c;
	uint8_t bits;     /* activation width; 0 = float blob */
	int8_t *i8;       /* points into own storage, or aliases another blob (split) */
	float *f32;
	size_t n;         /* element count */
	int owner;        /* blob index that owns the storage */
	int last_use;     /* last layer index reading it */
	int cat;          /* concat output this blob is written into in place, or -1 [plan_memory] */
	size_t cat_off;   /* its channel offset there */
	size_t ps;        /* bytes from one pixel to the next: c, or the concat's c when in place */
} blob_t;

typedef struct {
	int16_t type;
	uint8_t nb, nt;
	int32_t bottom[MAX_IO], top[MAX_IO];
	const int32_t *p;      /* params, into ojzdl_net.params */
	int np;
	/* Weights, one copy each [build_weights]: natural layout (w) for the C path,
	 * or only the MXU2 layout (wp) for a 1x1/depthwise layer that runs on the
	 * kernels; the C path then reads wp (dot_pw, w_dw). The first conv keeps both. */
	int8_t *w;             /* 46: [co][kh][kw][ci]; 73: [c][9]; 53/74/51: [co][ci] */
	int8_t *wp;            /* MXU2 layout (v5 blocks) */
	int wper;              /* first conv: bytes of wp per 16 outputs */
	const uint8_t *blob[4];/* raw data blobs, into the caller's buffer: load time only */
	uint8_t simd;          /* MXU2 kernel applies to this layer */
	int32_t *q;            /* 46/52/65: bias[co], mult[co], shift[co]; 51/50: bias[co] */
	int16_t *q16;          /* 53/73/74: bias[co], mult[co], shift[co] (shift mod 16) */
	float *scale;          /* 51/50: scale[co] */
	int32_t *qtab;         /* first conv MXU2: even/odd-arranged q [ojzdl_mxu2.h] */
	int32_t *fix;          /* 52 on MXU2: outputs whose pair sums can leave int16, redone in C */
	int nfix;
	size_t scratch;        /* scratch bytes this layer needs */
	uint64_t ns;
} layer_t;

struct ojzdl_net {
	int in_blob, out_blob, in_h, in_w, in_c, version;
	int nlayers, nblobs;
	layer_t *L;
	blob_t *B;
	int32_t *params;        /* all layers' params, decoded once */
	int timing, keep_all, simd;
	uint8_t *arena;          /* every blob, offsets planned from live intervals */
	size_t arena_sz;
	int8_t *scratch;         /* pads and temps; size = max over layers */
	size_t scratch_sz;
	int ran;
};

/* ------------------------------------------------------------------ helpers */

static int32_t rd32(const uint8_t *p)
{
	return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24);
}

static int16_t rd16(const uint8_t *p)
{
	return (int16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8);
}

static float rdf(const uint8_t *p)
{
	uint32_t u = (uint32_t)rd32(p);
	float f;
	memcpy(&f, &u, 4);
	return f;
}

/* [fmt: Arithmetic] rsr = add 2^(s-1), then arithmetic shift right; s <= 0 is a no-op */
static inline int64_t rsr64(int64_t v, int s)
{
	return s > 0 ? (v + ((int64_t)1 << (s - 1))) >> s : v;
}

static inline int32_t rsr32(int32_t v, int s)
{
	return s > 0 ? (v + ((int32_t)1 << (s - 1))) >> s : v;
}

static inline int8_t clamp_out(int64_t v, int bits)
{
	int64_t hi = ((int64_t)1 << bits) - 1;
	if (v < 0)
		v = 0;
	if (v > hi)
		v = hi;
	return (int8_t)(v - ((int64_t)1 << (bits - 1)));
}

/* param words per (type, version) [fmt: Layer types]; v4 lacks the trailing v5 flag */
static int param_count(int type, int version)
{
	int v5 = version >= 5;
	switch (type) {
	case T_INPUT: return 3;
	case T_SPLIT: case T_CONCAT: return 1;
	case T_CONV_FIRST: return v5 ? 19 : 18;
	case T_HEAD: return v5 ? 17 : 16;
	case T_PW: case T_DW: return v5 ? 18 : 17;
	case T_PW_POOL: return v5 ? 18 : -1;
	case T_UPSAMPLE: return 5;
	case T_POOL: return v5 ? 12 : -1;
	case T_PACK: return 0;
	case T_ELTWISE: return 2;   /* v4 yolov5; v5 = Magik 1.0 kit's Txx YOLOv5 */
	case T_HEAD8: return v5 ? 17 : -1;
	case T_PW8: return v5 ? 18 : -1;
	case T_DW8: return v5 ? 19 : -1;
	default: return -1;
	}
}

/* weights stored in the v5 block layout: version 5 with the trailing flag set
 * (persondet). Version 5 with flag 0 (the Magik 1.0 kit's Txx YOLOv5) stores
 * them plain, as version 4 does [fmt: Weight layouts] */
static int blocked(const ojzdl_net *n, const layer_t *l)
{
	return n->version >= 5 && l->np > 0 && l->p[l->np - 1] != 0;
}

/* data blob byte sizes in load order [fmt: Layer types] */
static int blob_sizes(const layer_t *l, size_t sz[4])
{
	int32_t c = l->p ? l->p[0] : 0;
	switch (l->type) {
	case T_CONV_FIRST: case T_PW8: case T_DW8:
		/* weights, then int32 bias, mult, shift */
		sz[0] = (size_t)l->p[12]; sz[1] = sz[2] = sz[3] = 4 * (size_t)c;
		return 4;
	case T_HEAD: case T_HEAD8:
		sz[0] = (size_t)l->p[12]; sz[1] = sz[2] = 4 * (size_t)c;
		return 3;
	case T_PW: case T_DW: case T_PW_POOL:
		/* 4 x int16[c]; the 4th is unused (always 0) [fmt: Arithmetic] */
		sz[0] = (size_t)l->p[12]; sz[1] = sz[2] = sz[3] = 2 * (size_t)c;
		return 4; /* the 5th blob (int16[c]) is skipped below */
	default:
		return 0;
	}
}

static size_t blob_skip(const layer_t *l)
{
	if (l->type == T_PW || l->type == T_DW || l->type == T_PW_POOL)
		return 2 * (size_t)l->p[0];
	return 0;
}

/* ------------------------------------------------------------------ loading */

#define FAIL(msg) do { if (err) *err = (msg); goto fail; } while (0)

static int infer_shapes(ojzdl_net *n, const char **err);
static int build_weights(ojzdl_net *n);
static int plan_memory(ojzdl_net *n);

#define ALIGN16(x) (((x) + 15) & ~(size_t)15)

/* bias/mult/shift as int32 [fmt: Arithmetic]: int32 for 46/52/65, int16 for 53/73/74.
 * Shift amounts come from the file: int16 ones are taken mod 16 below; int32 ones
 * must be 0..31 (the models seen use 2..17), so rsr64() never shifts by >= 64 or
 * overflows its rounding add. */
static int decode_requant(ojzdl_net *n, const char **err)
{
	int i, o;
	for (i = 0; i < n->nlayers; i++) {
		layer_t *l = &n->L[i];
		int co = l->p ? l->p[0] : 0, k;
		if (l->type == T_HEAD || l->type == T_HEAD8) {
			/* int32 bias, float32 scale [fmt: Arithmetic] */
			l->q = malloc((size_t)co * sizeof(int32_t));
			l->scale = malloc((size_t)co * sizeof(float));
			if (!l->q || !l->scale)
				goto oom;
			for (o = 0; o < co; o++) {
				l->q[o] = rd32(l->blob[1] + 4 * o);
				l->scale[o] = rdf(l->blob[2] + 4 * o);
			}
			continue;
		}
		if (l->type == T_DW || l->type == T_PW || l->type == T_PW_POOL) {
			/* int16 as stored; the MXU2 kernels read these arrays as the raw blobs */
			l->q16 = malloc(3 * (size_t)co * sizeof(int16_t));
			if (!l->q16)
				goto oom;
			for (k = 0; k < 3; k++)
				for (o = 0; o < co; o++)
					l->q16[k * co + o] = rd16(l->blob[k + 1] + 2 * o);
			/* [fmt: Arithmetic] libjzdl takes an int16 layer's shift modulo 16 (a shift of
			 * 16 acts as 0; verified 2026-11-25): normalise once for the C and MXU2 paths
			 * (kernel layers have shifts 0..15 already [mark_simd]) */
			for (o = 0; o < co; o++)
				l->q16[2 * co + o] &= 15;
			continue;
		}
		if (l->type != T_CONV_FIRST && !IS8(l->type))
			continue;
		l->q = malloc(3 * (size_t)co * sizeof(int32_t));
		if (!l->q)
			goto oom;
		for (k = 0; k < 3; k++)
			for (o = 0; o < co; o++)
				l->q[k * co + o] = rd32(l->blob[k + 1] + 4 * o);
		for (o = 0; o < co; o++)
			if (l->q[2 * co + o] < 0 || l->q[2 * co + o] > 31) {
				if (err) *err = "requant shift out of range (0..31)";
				return -1;
			}
		if (l->type == T_CONV_FIRST && l->simd) {
			/* even/odd arrangement for the vector requant; also its limits:
			 * acc + bias must not wrap int32, SRAR.w shifts mod 32 [mxu2.h] */
			int g, v, j;
			l->qtab = malloc((size_t)(co / GRP) * 48 * sizeof(int32_t));
			if (!l->qtab)
				goto oom;
			for (o = 0; o < co; o++)
				if (l->q[o] > INT32_MAX - 32768 || l->q[o] < INT32_MIN + 32768 ||
				    l->q[2 * co + o] < 0 || l->q[2 * co + o] > 31)
					l->simd = 0;
			for (g = 0; g < co / GRP; g++)
				for (k = 0; k < 3; k++)          /* bias, mult, shift */
					for (v = 0; v < 4; v++)  /* Elo, Olo, Ehi, Ohi */
						for (j = 0; j < 4; j++)
							l->qtab[g * 48 + (k * 4 + v) * 4 + j] =
								l->q[k * co + g * GRP + (v / 2) * 8 + 2 * j + (v % 2)];
		}
	}
	return 0;
oom:
	if (err) *err = "out of memory";
	return -1;
}

/* first conv: bytes per 16 outputs of the MXU2 layout (v5: as stored) */
static int first_per(const ojzdl_net *n, const layer_t *l)
{
	return blocked(n, l) ? l->p[12] / (l->p[0] / GRP) : ((3 * TAPS_PADDED + 1) / 2) * BLK;
}

/* first conv weight of output o, natural tap k = (ky*kw + kx)*ci + c, from the
 * raw blob in either layout [fmt: Weight layouts] */
static int8_t first_raw(const ojzdl_net *n, const layer_t *l, int o, int k)
{
	const int8_t *W = (const int8_t *)l->blob[0];
	int kw = l->p[2], ci = n->B[l->bottom[0]].c;
	if (blocked(n, l)) {
		int ky = k / (kw * ci), s = ky * TAPS_PADDED + k % (kw * ci);
		return W[(o / GRP) * first_per(n, l) + (s / 2) * BLK + (o % GRP) * 2 + s % 2];
	}
	return W[(size_t)k * l->p[0] + o];
}

/* Which layers fit the MXU2 kernels' constraints (ojzdl_mxu2.h). Reads the
 * raw blobs: runs before build_weights, which keeps the copy the layer uses. */
static void mark_simd(ojzdl_net *n)
{
	int i, o;
	for (i = 0; i < n->nlayers; i++) {
		layer_t *l = &n->L[i];
		int ok;
		const int32_t *P = l->p;
		const int8_t *W = (const int8_t *)l->blob[0];
		if (l->type == T_CONV_FIRST) {
			/* 3x3 x cin 3 rows of 9 bytes; slot 9 reads the next pixel, so its
			 * weight must be 0 (packed from plain weights it is); int16
			 * accumulators must not wrap: sum|w| * 128 <= 32767 per output
			 * [fmt: Arithmetic] */
			int per = first_per(n, l), ky, k;
			ok = P[1] == 3 && P[2] == 3 && n->B[l->bottom[0]].c == 3;
			for (o = 0; ok && o < P[0]; o++) {
				const int8_t *g = W + (o / GRP) * per;
				int32_t sum = 0;
				for (ky = 0; ky < 3 && blocked(n, l); ky++) {
					int s9 = ky * TAPS_PADDED + 9;
					if (g[(s9 / 2) * BLK + (o % GRP) * 2 + s9 % 2])
						ok = 0;
				}
				for (k = 0; k < 9 * 3; k++)
					sum += abs(first_raw(n, l, o, k));
				if (sum * 128 > 32767)
					ok = 0;
			}
			l->simd = (uint8_t)ok;
			continue;
		}
		if (l->type == T_HEAD || l->type == T_HEAD8) {
			/* DOTPS.h pair sums must fit int16: 2 * max|w| * 2^(bits_in-1) <= 32767 */
			int maxw = 0, ci = n->B[l->bottom[0]].c;
			size_t k;
			for (k = 0; k < (size_t)P[12]; k++)
				if (abs(W[k]) > maxw)
					maxw = abs(W[k]);
			l->simd = (uint8_t)(ci % 16 == 0 && 2L * maxw * (1L << (P[13] - 1)) <= 32767);
			continue;
		}
		if (l->type == T_PW8) {
			/* int32 sums on the head kernels. A DOTPS.h pair sum can leave int16 only
			 * if (|w0| + |w1|) * 2^(bits_in-1) > 32767 (8 bits: both weights -128);
			 * such outputs are listed and redone in C after the kernel */
			int ci = n->B[l->bottom[0]].c, k;
			l->simd = (uint8_t)(ci % 16 == 0);
			for (o = 0; l->simd && o < P[0]; o++) {
				const int8_t *w = W + (size_t)o * ci; /* plain [co][ci] (checked at load) */
				for (k = 0; k < ci; k += 2)
					if ((long)(abs(w[k]) + abs(w[k + 1])) << (P[14] - 1) > 32767) {
						int32_t *f = realloc(l->fix, (size_t)(l->nfix + 1) * sizeof(*f));
						if (!f) {
							l->simd = 0;
							break;
						}
						l->fix = f;
						l->fix[l->nfix++] = o;
						break;
					}
			}
			continue;
		}
		if (l->type == T_DW) {
			/* equal strides 1 or 2, pads 0/1 (checked at load); pad slot (pair 4,
			 * slot 0) weight 0 (packed from plain weights it is) */
			ok = P[5] == P[6];
			for (o = 0; ok && blocked(n, l) && o < P[0]; o++)
				if (W[(o / GRP) * GRP * TAPS_PADDED + 4 * BLK + (o % GRP) * 2])
					ok = 0;
		} else if (l->type == T_PW || l->type == T_PW_POOL) {
			ok = n->B[l->bottom[0]].c % 16 == 0;
		} else {
			continue;
		}
		/* SRAR.h uses the shift count mod 16 [mxu2.h] */
		ok = ok && P[0] % 16 == 0;
		for (o = 0; ok && o < l->p[0]; o++) {
			int16_t sh = rd16(l->blob[3] + 2 * o);
			ok = sh >= 0 && sh <= 15;
		}
		l->simd = (uint8_t)ok;
	}
}

ojzdl_net *ojzdl_load(const uint8_t *src, size_t len, const char **err)
{
	ojzdl_net *n = calloc(1, sizeof(*n));
	const uint8_t *buf = src; /* read during load only: every part the run needs is copied */
	size_t pos, i, np_used = 0;
	int32_t pbytes, w;

	if (!n)
		FAIL("out of memory");
	if (len < HDR_WORDS * 4)
		FAIL("file too short");

	pbytes = rd32(buf);
	n->in_blob = rd32(buf + 4);
	n->out_blob = rd32(buf + 8);
	n->in_h = rd32(buf + 12);
	n->in_w = rd32(buf + 16);
	n->in_c = rd32(buf + 20);
	w = rd32(buf + 24);
	n->nlayers = (int)((uint32_t)w & 0xffffff);
	n->version = (int)((uint32_t)w >> 24);
	n->nblobs = (int)((uint32_t)rd32(buf + 28) & 0xffffff);
	if (n->version != 4 && n->version != 5)
		FAIL("only version 4 and 5 models are supported");
	if (pbytes < 8 || (size_t)pbytes + HDR_PARAM_OFS > len)
		FAIL("bad param_bytes");
	if (n->in_h <= 0 || n->in_w <= 0 || n->in_c != 3 || n->in_h > 4096 || n->in_w > 4096)
		FAIL("bad input shape");
	if (n->nlayers <= 0 || n->nblobs <= 0 || n->nblobs > 65536 || n->nlayers > 65536)
		FAIL("bad layer/blob count");
	if (n->in_blob < 0 || n->in_blob >= n->nblobs || n->out_blob < 0 || n->out_blob >= n->nblobs)
		FAIL("bad input/output blob");

	n->L = calloc((size_t)n->nlayers, sizeof(layer_t));
	n->B = calloc((size_t)n->nblobs, sizeof(blob_t));
	n->params = malloc((size_t)pbytes); /* upper bound on the param words */
	if (!n->L || !n->B || !n->params)
		FAIL("out of memory");

	pos = HDR_WORDS * 4;
	for (i = 0; i < (size_t)n->nlayers; i++) {
		layer_t *l = &n->L[i];
		int32_t t, nb, nt, k;
		if (pos + 12 > HDR_PARAM_OFS + (size_t)pbytes)
			FAIL("param section truncated");
		t = rd32(buf + pos); nb = rd32(buf + pos + 4); nt = rd32(buf + pos + 8);
		pos += 12;
		if (param_count(t, n->version) < 0)
			FAIL("unsupported layer type for this version");
		if (nb < 0 || nb > MAX_IO || nt < 0 || nt > MAX_IO)
			FAIL("bad bottom/top count");
		l->type = (int16_t)t; l->nb = (uint8_t)nb; l->nt = (uint8_t)nt;
		l->np = param_count(t, n->version);
		if (pos + 4 * ((size_t)nb + (size_t)nt + (size_t)l->np) > HDR_PARAM_OFS + (size_t)pbytes)
			FAIL("param section truncated");
		for (k = 0; k < nb; k++, pos += 4) {
			l->bottom[k] = rd32(buf + pos);
			if (l->bottom[k] < 0 || l->bottom[k] >= n->nblobs)
				FAIL("bottom blob out of range");
		}
		for (k = 0; k < nt; k++, pos += 4) {
			l->top[k] = rd32(buf + pos);
			if (l->top[k] < 0 || l->top[k] >= n->nblobs)
				FAIL("top blob out of range");
		}
		{
			int32_t *dst = n->params + np_used;
			for (k = 0; k < l->np; k++, pos += 4)
				dst[k] = rd32(buf + pos);
			l->p = dst;
			np_used += (size_t)l->np;
		}
	}
	if (pos != HDR_PARAM_OFS + (size_t)pbytes)
		FAIL("param section length mismatch");

	for (i = 0; i < (size_t)n->nlayers; i++) {
		layer_t *l = &n->L[i];
		size_t sz[4];
		int nbl = blob_sizes(l, sz), k;
		for (k = 0; k < nbl; k++) {
			if (sz[k] > len - pos)
				FAIL("model data truncated");
			l->blob[k] = buf + pos;
			pos += sz[k];
		}
		if (blob_skip(l) > len - pos)
			FAIL("model data truncated");
		pos += blob_skip(l);
	}
	if (pos != len)
		FAIL("trailing bytes after model data");

	if (infer_shapes(n, err))
		goto fail;
	mark_simd(n);
	n->simd = OJZDL_HAVE_MXU2;
	if (decode_requant(n, err))
		goto fail;
	if (build_weights(n) || plan_memory(n)) {
		if (err) *err = "out of memory";
		goto fail;
	}
	for (i = 0; i < (size_t)n->nlayers; i++) /* the caller may free src now */
		memset(n->L[i].blob, 0, sizeof(n->L[i].blob));
	return n;
fail:
	ojzdl_free(n);
	return NULL;
}

ojzdl_net *ojzdl_load_file(const char *path, const char **err)
{
	FILE *f = fopen(path, "rb");
	uint8_t *b = NULL;
	long sz;
	ojzdl_net *n = NULL;

	if (!f) {
		if (err) *err = "cannot open model";
		return NULL;
	}
	if (fseek(f, 0, SEEK_END) || (sz = ftell(f)) <= 0 || fseek(f, 0, SEEK_SET)) {
		if (err) *err = "cannot size model";
		fclose(f);
		return NULL;
	}
	b = malloc((size_t)sz);
	if (b && fread(b, 1, (size_t)sz, f) == (size_t)sz)
		n = ojzdl_load(b, (size_t)sz, err);
	else if (err)
		*err = b ? "short read" : "out of memory";
	free(b);
	fclose(f);
	return n;
}

void ojzdl_free(ojzdl_net *n)
{
	int i;
	if (!n)
		return;
	if (n->L)
		for (i = 0; i < n->nlayers; i++) {
			free(n->L[i].w);
			free(n->L[i].wp);
			free(n->L[i].q);
			free(n->L[i].q16);
			free(n->L[i].scale);
			free(n->L[i].qtab);
			free(n->L[i].fix);
		}
	free(n->arena);
	free(n->scratch);
	free(n->B);
	free(n->L);
	free(n->params);
	free(n);
}

/* Walk the graph once: shapes, bits, last use. Validates every layer's params. */
static int infer_shapes(ojzdl_net *n, const char **err)
{
	int i, k;
	char *known = calloc((size_t)n->nblobs, 1);
	if (!known)
		FAIL("out of memory");
	for (i = 0; i < n->nblobs; i++) {
		n->B[i].owner = i;
		n->B[i].last_use = -1;
	}
	n->B[n->in_blob] = (blob_t){ n->in_h, n->in_w, n->in_c, IMG_BITS, NULL, NULL,
		(size_t)n->in_h * n->in_w * n->in_c, n->in_blob, -1, -1, 0, 0 };
	known[n->in_blob] = 1;

	for (i = 0; i < n->nlayers; i++) {
		layer_t *l = &n->L[i];
		const int32_t *P = l->p;
		blob_t *x, *y;
		if (l->type == T_INPUT)
			continue;
		if (l->nb < 1 || l->nt < 1)
			FAIL("layer without bottom/top");
		for (k = 0; k < l->nb; k++) {
			if (!known[l->bottom[k]])
				FAIL("layer reads a blob before it is produced");
			n->B[l->bottom[k]].last_use = i;
		}
		for (k = 0; k < l->nt; k++)
			if (known[l->top[k]])
				FAIL("blob produced twice");
		x = &n->B[l->bottom[0]];
		y = &n->B[l->top[0]];
		if (x->bits == 0 && l->type != T_PACK)
			FAIL("float blob fed to an int8 layer");
		*y = (blob_t){ 0, 0, 0, 0, NULL, NULL, 0, l->top[0], -1, -1, 0, 0 };

		switch (l->type) {
		case T_CONV_FIRST: case T_DW: case T_DW8: {
			int kh = P[1], kw = P[2], sh = P[5], sw = P[6];
			int pt = P[8], pb = P[9], pl = P[10], pr = P[11];
			/* 46 and 65 carry bits_w before bits_in/bits_out */
			int bin = l->type == T_DW ? P[14] : P[15];
			int bout = l->type == T_DW ? P[15] : P[16];
			if (kh != 3 || kw != 3 || P[3] != 1 || P[4] != 1 || sh < 1 || sw < 1 || sh > 2 || sw > 2)
				FAIL("conv: only 3x3, dilation 1, stride 1/2");
			if (pt < 0 || pb < 0 || pl < 0 || pr < 0 || pt > 1 || pb > 1 || pl > 1 || pr > 1)
				FAIL("conv: pad must be 0/1");
			if (bin != x->bits || bout < 2 || bout > 8)
				FAIL("conv: bits mismatch");
			if (P[0] <= 0 || P[0] % GRP)
				FAIL("conv: num_output must be a multiple of 16");
			if (l->type == T_CONV_FIRST) {
				if (P[14] < 1 || P[14] > 8)
					FAIL("first conv: weight bits");
				if (blocked(n, l)) {
					/* tap s = ky*10 + kx*cin + ci must fit a 10-wide row [fmt: Weight layouts] */
					if (x->c * kw > TAPS_PADDED)
						FAIL("first conv: kw*cin > 10");
					if (P[12] % (P[0] / GRP) || (size_t)P[12] / (size_t)(P[0] / GRP) < (size_t)((kh * TAPS_PADDED + 1) / 2) * BLK)
						FAIL("first conv: weight_bytes");
				} else if ((size_t)P[12] != (size_t)P[0] * kh * kw * x->c) {
					FAIL("first conv: weight_bytes != cout*kh*kw*cin");
				}
			} else {
				if (l->type == T_DW8 && (blocked(n, l) || P[14] < 1 || P[14] > 8))
					FAIL("8-bit depthwise: only plain weights, weight bits 1..8");
				if (P[0] != x->c || P[12] != P[0] * (blocked(n, l) ? TAPS_PADDED : 9))
					FAIL("depthwise: channel/weight size mismatch");
			}
			y->h = (x->h + pt + pb - kh) / sh + 1;
			y->w = (x->w + pl + pr - kw) / sw + 1;
			y->c = P[0];
			y->bits = (uint8_t)bout;
			break;
		}
		case T_PW: case T_PW_POOL: case T_HEAD: case T_PW8: case T_HEAD8:
			if (P[2] != 1 || P[3] != 1)
				FAIL("1x1: kernel must be 1x1");
			if (P[0] <= 0 || (size_t)P[12] != (size_t)P[0] * (size_t)x->c)
				FAIL("1x1: weight_bytes != cin*cout");
			if (l->type == T_PW8 && blocked(n, l))
				FAIL("8-bit 1x1: only plain weights");
			if (l->type == T_HEAD || l->type == T_HEAD8) {
				if (P[13] != x->bits)
					FAIL("head: bits mismatch");
				y->h = x->h; y->w = x->w; y->c = P[0]; y->bits = 0;
				break;
			}
			if (P[0] % GRP || x->c % 2 || P[14] != x->bits || P[15] < 2 || P[15] > 8)
				FAIL("1x1: cout%16, cin%2 or bits");
			y->h = x->h; y->w = x->w; y->c = P[0]; y->bits = (uint8_t)P[15];
			if (l->type == T_PW_POOL) {
				y->h /= 2;
				y->w /= 2;
			}
			break;
		case T_SPLIT:
			for (k = 0; k < l->nt; k++) {
				n->B[l->top[k]] = *x;
				n->B[l->top[k]].owner = x->owner;
				n->B[l->top[k]].last_use = -1;
				known[l->top[k]] = 1;
			}
			continue;
		case T_POOL:
			if (P[1] != 2 || P[2] != 2 || P[3] != 2 || P[4] != 2)
				FAIL("pool: only 2x2/2");
			y->h = x->h / 2; y->w = x->w / 2; y->c = x->c; y->bits = x->bits;
			break;
		case T_UPSAMPLE:
			/* [fmt: Layer types] P[1] = input bits; P[4] = mode, verified: 0 = zero
			 * insertion (persondet), 1 = nearest neighbour (yolov5). Others refused.
			 * P[1] only matters for mode 0 (the fill value): mode 1 copies bytes, and
			 * libjzdl runs thingino-ai graphs whose P[1] (4) is not the input's 5 bits. */
			if ((P[4] == 0 && P[1] != x->bits) || (P[4] != 0 && P[4] != 1) ||
			    P[2] < 1 || P[3] < 1 || P[2] > 4 || P[3] > 4)
				FAIL("upsample: unverified mode");
			y->h = x->h * P[2]; y->w = x->w * P[3]; y->c = x->c; y->bits = x->bits;
			break;
		case T_ELTWISE: {
			/* [fmt: Layer types] verified for equal input widths: mean, round half even */
			const blob_t *b = &n->B[l->bottom[1]];
			if (l->nb != 2 || b->h != x->h || b->w != x->w || b->c != x->c || b->bits != x->bits ||
			    P[0] < 2 || P[0] > 8)
				FAIL("eltwise: needs two equal-shape, equal-width inputs");
			y->h = x->h; y->w = x->w; y->c = x->c; y->bits = (uint8_t)P[0];
			break;
		}
		case T_CONCAT:
			y->h = x->h; y->w = x->w; y->bits = x->bits;
			for (k = 0; k < l->nb; k++) {
				blob_t *b = &n->B[l->bottom[k]];
				if (b->h != x->h || b->w != x->w || b->bits != x->bits)
					FAIL("concat: shape/bits mismatch");
				y->c += b->c;
			}
			break;
		case T_PACK: {
			size_t tot = 1;
			for (k = 0; k < l->nb; k++) {
				blob_t *b = &n->B[l->bottom[k]];
				if (b->bits != 0)
					FAIL("pack: input is not a float head");
				tot += b->n + 3;
			}
			y->h = 1; y->w = 1; y->c = (int)tot; y->bits = 0;
			break;
		}
		default:
			FAIL("unsupported layer type");
		}
		if (l->nt != 1)
			FAIL("only split has more than one top");
		y->n = (size_t)y->h * y->w * y->c;
		if (y->h <= 0 || y->w <= 0 || y->c <= 0)
			FAIL("empty output shape");
		known[l->top[0]] = 1;
	}
	if (!known[n->out_blob] || n->B[n->out_blob].bits != 0)
		FAIL("output blob is not a float blob");
	/* a split alias keeps its owner alive: fold last use into the owner */
	for (i = 0; i < n->nblobs; i++) {
		blob_t *o = &n->B[n->B[i].owner];
		if (n->B[i].last_use > o->last_use)
			o->last_use = n->B[i].last_use;
	}
	free(known);
	return 0;
fail:
	free(known);
	return -1;
}

/* Weights, one copy per layer [fmt: Weight layouts]. v5 stores blocks (the
 * MXU2 layout); v4 and v5 with flag 0 store plain arrays (1x1 [co][ci],
 * depthwise [tap][c], first conv [ky][kx][ci][co]; verified 2026-11-24).
 * A 1x1 or depthwise layer that runs on the MXU2 kernels keeps only the block
 * layout (wp), which the C path reads too (dot_pw, w_dw); every other layer keeps
 * only the natural layout (w). The first conv keeps both (a few KB): its tail
 * pixels run in C. The layout is chosen before anything is allocated, so the
 * load leaves no freed copies behind in the heap. */
static void pack_blocks(int8_t *dst, const int8_t *W, int co, int nslots, int per,
                        int (*get)(const int8_t *, int, int, int), int arg)
{
	int g, sl, o;
	memset(dst, 0, (size_t)(co / GRP) * per);
	for (g = 0; g < co / GRP; g++)
		for (sl = 0; sl < nslots; sl++)
			for (o = 0; o < GRP; o++)
				dst[(size_t)g * per + (sl / 2) * BLK + o * 2 + sl % 2] =
					(int8_t)get(W, g * GRP + o, sl, arg);
}

/* slot sl of output o from a plain blob; arg = ci (1x1) or co (the others) */
static int get_pw(const int8_t *W, int o, int sl, int ci)
{
	return W[(size_t)o * ci + sl];
}

static int get_dw(const int8_t *W, int o, int sl, int co)
{
	/* slots t0..t7, pad (0), t8 [fmt: Weight layouts] */
	return sl == 8 ? 0 : W[(size_t)(sl == 9 ? 8 : sl) * co + o];
}

static int get_first(const int8_t *W, int o, int sl, int co)
{
	/* rows of 10 slots: kx*3 + ci, slot 9 = 0; 3x3x3 only */
	int ky = sl / TAPS_PADDED, r = sl % TAPS_PADDED;
	return r >= 9 ? 0 : W[(size_t)(ky * 9 + r) * co + o];
}

/* depthwise tap -> slot: t0..t7, then a pad slot, t8 last */
static const uint8_t dw_slot[9] = { 0, 1, 2, 3, 4, 5, 6, 7, 9 };

static int on_kernels(const layer_t *l)
{
	return OJZDL_HAVE_MXU2 && l->simd;
}

static int8_t *dup_bytes(const uint8_t *b, size_t sz)
{
	int8_t *d = malloc(sz);
	if (d)
		memcpy(d, b, sz);
	return d;
}

static int build_weights(ojzdl_net *n)
{
	int i;
	for (i = 0; i < n->nlayers; i++) {
		layer_t *l = &n->L[i];
		const int32_t *P = l->p;
		const int8_t *W = (const int8_t *)l->blob[0];
		int v5 = blocked(n, l), co, ci, o, g, k, cp;
		switch (l->type) {
		case T_CONV_FIRST: {
			int nk = P[1] * P[2] * n->B[l->bottom[0]].c;
			co = P[0];
			l->w = malloc((size_t)co * nk);
			if (!l->w)
				return -1;
			for (o = 0; o < co; o++)
				for (k = 0; k < nk; k++)
					l->w[(size_t)o * nk + k] = first_raw(n, l, o, k);
			if (on_kernels(l)) {
				l->wper = first_per(n, l);
				l->wp = v5 ? dup_bytes(l->blob[0], (size_t)P[12]) : malloc((size_t)(co / GRP) * l->wper);
				if (!l->wp)
					return -1;
				if (!v5)
					pack_blocks(l->wp, W, co, 3 * TAPS_PADDED, l->wper, get_first, co);
			}
			break;
		}
		case T_DW: case T_DW8:
			co = P[0];
			if (on_kernels(l)) { /* T_DW only: 65 has no kernel */
				l->wp = v5 ? dup_bytes(l->blob[0], (size_t)co * TAPS_PADDED) : malloc((size_t)co * TAPS_PADDED);
				if (!l->wp)
					return -1;
				if (!v5)
					pack_blocks(l->wp, W, co, TAPS_PADDED, GRP * TAPS_PADDED, get_dw, co);
				break;
			}
			l->w = malloc((size_t)co * 9);
			if (!l->w)
				return -1;
			if (v5) {
				for (g = 0; g < co / GRP; g++)
					for (k = 0; k < 9; k++)
						for (o = 0; o < GRP; o++)
							l->w[(size_t)(g * GRP + o) * 9 + k] =
								W[g * GRP * TAPS_PADDED + (dw_slot[k] / 2) * BLK + o * 2 + dw_slot[k] % 2];
			} else {
				for (o = 0; o < co; o++)
					for (k = 0; k < 9; k++)
						l->w[(size_t)o * 9 + k] = W[(size_t)k * co + o];
			}
			break;
		case T_PW: case T_PW_POOL: case T_PW8:
			/* 52's kernels (the head ones) take the natural layout */
			ci = n->B[l->bottom[0]].c; co = P[0];
			if (on_kernels(l) && l->type != T_PW8) {
				l->wp = v5 ? dup_bytes(l->blob[0], (size_t)co * ci) : malloc((size_t)co * ci);
				if (!l->wp)
					return -1;
				if (!v5)
					pack_blocks(l->wp, W, co, ci, ci * GRP, get_pw, ci);
				break;
			}
			if (!v5) {
				l->w = dup_bytes(l->blob[0], (size_t)co * ci);
				if (!l->w)
					return -1;
				break;
			}
			l->w = malloc((size_t)co * ci);
			if (!l->w)
				return -1;
			for (g = 0; g < co / GRP; g++)
				for (cp = 0; cp < ci / 2; cp++)
					for (o = 0; o < GRP; o++)
						for (k = 0; k < 2; k++)
							l->w[(size_t)(g * GRP + o) * ci + cp * 2 + k] =
								W[((size_t)g * (ci / 2) + cp) * BLK + o * 2 + k];
			break;
		case T_HEAD: case T_HEAD8:
			/* plain [out][in] in both versions */
			l->w = dup_bytes(l->blob[0], (size_t)P[12]);
			if (!l->w)
				return -1;
			break;
		default:
			break;
		}
	}
	return 0;
}

/* ------------------------------------------------------------------ layers */

#if OJZDL_HAVE_MXU2
static void fill_pad_row(int8_t *dst, const blob_t *x, int iy, int pl, int pr, int8_t pad,
                         size_t rs, size_t row_sz)
{
	int c = x->c;
	if (iy < 0 || iy >= x->h) {
		memset(dst, pad, row_sz);
		return;
	}
	if (pl)
		memset(dst, pad, (size_t)pl * (size_t)c);
	memcpy(dst + (size_t)pl * (size_t)c, x->i8 + (size_t)iy * (size_t)x->w * (size_t)c,
	       (size_t)x->w * (size_t)c);
	if (pr)
		memset(dst + (size_t)(pl + x->w) * (size_t)c, pad, (size_t)pr * (size_t)c);
	if (row_sz > rs)
		memset(dst + rs, pad, row_sz - rs);
}

static int first_requant_row(const layer_t *l, const int16_t *acc, int wo, int8_t *dst, int bits)
{
	int px, o, co = l->p[0];
	const int32_t *bias = l->q, *mult = l->q + co, *sh = l->q + 2 * co;
	for (px = 0; px < wo; px++)
		for (o = 0; o < co; o++) {
			int64_t v = ((int64_t)acc[(size_t)px * co + o] + bias[o]) * mult[o];
			v >>= Q_FIRST;
			v = rsr64(v, sh[o]);
			dst[(size_t)px * co + o] = clamp_out(v, bits);
		}
	return 0;
}
#endif

static void conv_first_c(const layer_t *l, const blob_t *x, blob_t *y);

static void conv_first(const ojzdl_net *n, const layer_t *l, const blob_t *x, blob_t *y)
{
#if OJZDL_HAVE_MXU2
	if (n->simd && l->simd) {
		const int32_t *P = l->p;
		int pt = P[8], pl = P[10], pr = P[11], sh = P[5], sw = P[6];
		int wpx = x->w + pl + pr, ci = x->c, co = y->c;
		size_t rs = (size_t)wpx * (size_t)ci, row_sz = ALIGN16(rs + 16), oy;
		/* scratch: 3-row padded ring (+16: kernel reads 16 bytes from each pixel start),
		 * then tail pixels' int16 accumulators [plan_memory] */
		int8_t *ring = n->scratch;
		int16_t *acc = (int16_t *)(void *)(ring + 3 * row_sz);
		int slot_iy[3] = { -2, -2, -2 };
		int8_t pad = (int8_t)-(1 << (x->bits - 1));
		for (oy = 0; oy < (size_t)y->h; oy++) {
			int y0 = (int)oy * sh - pt, ky;
			const int8_t *rp[3];
			for (ky = 0; ky < 3; ky++) {
				int iy = y0 + ky;
				int s = (iy + pt) % 3;
				if (slot_iy[s] != iy) {
					fill_pad_row(ring + (size_t)s * row_sz, x, iy, pl, pr, pad, rs, row_sz);
					slot_iy[s] = iy;
				}
				rp[ky] = ring + (size_t)s * row_sz;
			}
			{
				int8_t *drow = y->i8 + oy * y->w * co;
				int px = (int)ojzdl_first_mxu2(rp[0], rp[1], rp[2], y->w, sw * ci, l->wp,
				                               l->wper, co, l->qtab, y->bits, drow);
				int px0 = px;
				for (; px < y->w; px++) {      /* tail pixels: same sums in C */
					int o, k;
					for (o = 0; o < co; o++) {
						int32_t a = 0;
						for (ky = 0; ky < 3; ky++)
							for (k = 0; k < 9; k++)
								a += (int32_t)l->w[(size_t)o * 27 + ky * 9 + k] *
								     rp[ky][(size_t)px * sw * ci + k];
						acc[(size_t)(px - px0) * co + o] = (int16_t)a;
					}
				}
				first_requant_row(l, acc, y->w - px0, drow + (size_t)px0 * co, y->bits);
			}
		}
		return;
	}
#else
	(void)n;
#endif
	conv_first_c(l, x, y);
}

/* TF 'SAME' padding before the data: libjzdl ignores type 46's pad fields [fmt: Layer types] */
static int same_pad_before(int n, int k, int s)
{
	int out = (n + s - 1) / s, tot = (out - 1) * s + k - n;
	return tot > 0 ? tot / 2 : 0;
}

static void conv_first_c(const layer_t *l, const blob_t *x, blob_t *y)
{
	const int32_t *P = l->p;
	int sh = P[5], sw = P[6], bits = y->bits;
	int kh = P[1], kw = P[2], ci = x->c, co = y->c;
	int pt = same_pad_before(x->h, kh, sh), pl = same_pad_before(x->w, kw, sw);
	int oy, ox, o, ky, kx, k;
	/* [fmt: Arithmetic] the pad is input code 0: -128 (pixel 0) on the image,
	 * -2^(bits_in-1) for a type 46 inside the graph (P[15] = input bits) */
	const int8_t pad = (int8_t)-(1 << (P[15] - 1));

	for (oy = 0; oy < y->h; oy++)
		for (ox = 0; ox < y->w; ox++)
			for (o = 0; o < co; o++) {
				const int8_t *wk = l->w + (size_t)o * kh * kw * ci;
				int32_t acc = 0;
				int64_t v;
				for (ky = 0; ky < kh; ky++) {
					int iy = oy * sh + ky - pt;
					for (kx = 0; kx < kw; kx++) {
						int ix = ox * sw + kx - pl;
						const int8_t *w8 = wk + (ky * kw + kx) * ci;
						if (iy >= 0 && iy < x->h && ix >= 0 && ix < x->w) {
							const int8_t *px = x->i8 + ((size_t)iy * x->w + ix) * ci;
							for (k = 0; k < ci; k++)
								acc += (int32_t)w8[k] * px[k];
						} else {
							for (k = 0; k < ci; k++)
								acc += (int32_t)w8[k] * pad;
						}
					}
				}
				/* [fmt: Arithmetic] with weights under 8 bits the sum wraps to int16 before
				 * the int32 bias (as the MXU2 path's int16 accumulators); 8-bit weights keep
				 * it in int32 (verified 2026-11-25). Q31, int32 bias/mult/shift, multiply floors */
				if (l->p[14] < 8)
					acc = (int16_t)(uint16_t)(uint32_t)acc;
				v = ((int64_t)acc + l->q[o]) * l->q[co + o];
				v >>= Q_FIRST;
				v = rsr64(v, l->q[2 * co + o]);
				y->i8[((size_t)oy * y->w + ox) * co + o] = clamp_out(v, bits);
			}
}

/* [fmt: Arithmetic] 1x1/depthwise: wrap16(acc + bias), * int16 mult, >> 15 (floor),
 * rounding shift, clamp to [0, 2^bits - 1], minus 2^(bits-1). */
static inline int8_t requant16(int32_t acc, int16_t bias, int16_t mult, int16_t sh, int bits)
{
	int16_t a = (int16_t)(uint16_t)(uint32_t)(acc + bias); /* modulo 2^16 */
	/* >> on a negative int is arithmetic in GCC (implementation-defined, C99 6.5.7) */
	int32_t v = ((int32_t)a * mult) >> Q_OTHER;
	return clamp_out(rsr32(v, sh), bits);
}

/* 8-bit types: int32 bias/mult/shift, Q31, as the first conv; acc + bias does
 * not wrap (bit-exact vs libjzdl 2026-11-25) [fmt: Layer types] */
static inline int8_t requant32(int32_t acc, const int32_t *q, int co, int o, int bits)
{
	int64_t v = ((int64_t)acc + q[o]) * q[co + o];
	v >>= Q_FIRST;
	return clamp_out(rsr64(v, q[2 * co + o]), bits);
}

static void conv_dw_c(const layer_t *l, const blob_t *x, blob_t *y);

static void conv_dw(const ojzdl_net *n, const layer_t *l, const blob_t *x, blob_t *y)
{
#if OJZDL_HAVE_MXU2
	if (n->simd && l->simd) {
		const int32_t *P = l->p;
		int pt = P[8], pl = P[10], pr = P[11], sh = P[5];
		int wpx = x->w + pl + pr, c = x->c, oy;
		size_t rs = (size_t)wpx * (size_t)c, row_sz = ALIGN16(rs);
		int8_t *ring = n->scratch; /* 3-row padded ring [plan_memory] */
		int slot_iy[3] = { -2, -2, -2 };
		int8_t pad = (int8_t)-(1 << (x->bits - 1));
		for (oy = 0; oy < y->h; oy++) {
			int y0 = oy * sh - pt, ky;
			const int8_t *rp[3];
			for (ky = 0; ky < 3; ky++) {
				int iy = y0 + ky;
				int s = (iy + pt) % 3;
				if (slot_iy[s] != iy) {
					fill_pad_row(ring + (size_t)s * row_sz, x, iy, pl, pr, pad, rs, row_sz);
					slot_iy[s] = iy;
				}
				rp[ky] = ring + (size_t)s * row_sz;
			}
			ojzdl_dw_row_mxu2(rp[0], rp[1], rp[2], y->w, c, sh, l->wp,
			                  (const uint8_t *)l->q16, (const uint8_t *)(l->q16 + c),
			                  (const uint8_t *)(l->q16 + 2 * c), y->bits,
			                  y->i8 + (size_t)oy * (size_t)y->w * (size_t)c);
		}
		return;
	}
#else
	(void)n;
#endif
	conv_dw_c(l, x, y);
}

/* depthwise weight of channel o, tap k (ky*3 + kx), from whichever copy the
 * layer keeps [build_weights] */
static inline int8_t w_dw(const layer_t *l, int o, int k)
{
	if (l->w)
		return l->w[(size_t)o * 9 + k];
	return l->wp[(size_t)(o / GRP) * GRP * TAPS_PADDED + (dw_slot[k] / 2) * BLK + (o % GRP) * 2 + dw_slot[k] % 2];
}

static void conv_dw_c(const layer_t *l, const blob_t *x, blob_t *y)
{
	const int32_t *P = l->p;
	int sh = P[5], sw = P[6], pt = P[8], pl = P[10], bits = y->bits, c = y->c;
	int8_t pad = (int8_t)-(1 << (x->bits - 1));
	int oy, ox, o, ky, kx;

	for (oy = 0; oy < y->h; oy++)
		for (ox = 0; ox < y->w; ox++) {
			int8_t *dst = y->i8 + ((size_t)oy * y->w + ox) * c;
			for (o = 0; o < c; o++) {
				int32_t acc = 0;
				for (ky = 0; ky < 3; ky++) {
					int iy = oy * sh + ky - pt;
					for (kx = 0; kx < 3; kx++) {
						int ix = ox * sw + kx - pl;
						int8_t v = (iy >= 0 && iy < x->h && ix >= 0 && ix < x->w)
							? x->i8[((size_t)iy * x->w + ix) * c + o] : pad;
						acc += (int32_t)w_dw(l, o, ky * 3 + kx) * v;
					}
				}
				dst[o] = l->type == T_DW8
					? requant32(acc, l->q, c, o, bits)
					: requant16(acc, l->q16[o], l->q16[c + o], l->q16[2 * c + o], bits);
			}
		}
}

static int32_t dot8(const int8_t *a, const int8_t *b, int n)
{
	int32_t s = 0;
	int i;
	for (i = 0; i < n; i++)
		s += (int32_t)a[i] * b[i];
	return s;
}

/* 1x1 dot product of input x with output o's weights, from whichever copy
 * the layer keeps [build_weights]; integer sums, so any order is exact */
static int32_t dot_pw(const layer_t *l, const int8_t *x, int ci, int o)
{
	const int8_t *b;
	int32_t s = 0;
	int cp;
	if (l->w)
		return dot8(x, l->w + (size_t)o * ci, ci);
	/* block layout: input pair cp of output o at ((o/16)*(ci/2) + cp)*32 + (o%16)*2 */
	b = l->wp + (size_t)(o / GRP) * ci * GRP + (o % GRP) * 2;
	for (cp = 0; cp < ci / 2; cp++, b += BLK)
		s += (int32_t)x[2 * cp] * b[0] + (int32_t)x[2 * cp + 1] * b[1];
	return s;
}

/* type 52 and head strip chunks into scratch [plan_memory] */
#define PW8_CHUNK 32
#define HEAD_CHUNK 32

/* dst: output pixel p at dst + p * ps (ps >= co; ps > co when written into a concat in place) */
static void conv_pw(const ojzdl_net *n, const layer_t *l, const blob_t *x, int8_t *dst, size_t ps, int bits)
{
	int ci = x->c, co = l->p[0], o;
	size_t px = 0, npx = (size_t)x->h * x->w;
#if OJZDL_HAVE_MXU2
	if (n->simd && l->simd && l->type == T_PW8) {
		int32_t *acc = (int32_t *)(void *)n->scratch;
		for (; px < npx; px += PW8_CHUNK) {
			size_t k, m = npx - px < PW8_CHUNK ? npx - px : PW8_CHUNK;
			ojzdl_head4x4_mxu2(x->i8 + px * ci, m, ci, l->w, co, acc);
			for (k = 0; k < m; k++) {
				int f;
				for (f = 0; f < l->nfix; f++)
					acc[k * co + l->fix[f]] = dot8(x->i8 + (px + k) * ci, l->w + (size_t)l->fix[f] * ci, ci);
				for (o = 0; o < co; o++)
					dst[(px + k) * ps + o] = requant32(acc[k * co + o], l->q, co, o, bits);
			}
		}
		return;
	}
	if (n->simd && l->simd)
		px = ojzdl_pw_mxu2(x->i8, npx, ci, l->wp, co, (const uint8_t *)l->q16,
		                   (const uint8_t *)(l->q16 + co), (const uint8_t *)(l->q16 + 2 * co), bits, dst, ps);
#else
	(void)n;
#endif
	for (; px < npx; px++) {
		const int8_t *src = x->i8 + px * ci;
		int8_t *d = dst + px * ps;
		if (l->type == T_PW8)
			for (o = 0; o < co; o++)
				d[o] = requant32(dot8(src, l->w + (size_t)o * ci, ci), l->q, co, o, bits);
		else
			for (o = 0; o < co; o++)
				d[o] = requant16(dot_pw(l, src, ci, o), l->q16[o], l->q16[co + o], l->q16[2 * co + o], bits);
	}
}

/* one 2x2/2 pooled output row from input rows a, b */
static void pool_row(const ojzdl_net *n, const int8_t *a, const int8_t *b, int w, int c, int8_t *dst)
{
	int ox, k;
#if OJZDL_HAVE_MXU2
	if (n->simd && c % 16 == 0) {
		ojzdl_pool2_mxu2(a, b, w, c, dst);
		return;
	}
#else
	(void)n;
#endif
	for (ox = 0; ox < w / 2; ox++)
		for (k = 0; k < c; k++) {
			const int8_t *p = a + (size_t)2 * ox * c + k, *q = b + (size_t)2 * ox * c + k;
			int8_t m = p[0];
			if (p[c] > m) m = p[c];
			if (q[0] > m) m = q[0];
			if (q[c] > m) m = q[c];
			dst[(size_t)ox * c + k] = m;
		}
}

static void head(const ojzdl_net *n, const layer_t *l, const blob_t *x, blob_t *y)
{
	int ci = x->c, co = y->c, o;
	size_t px, npx = (size_t)x->h * x->w;
#if OJZDL_HAVE_MXU2
	if (n->simd && l->simd) {
		int32_t *acc = (int32_t *)(void *)n->scratch; /* [plan_memory] */
		for (px = 0; px < npx; px += HEAD_CHUNK) {
			size_t m = npx - px < HEAD_CHUNK ? npx - px : HEAD_CHUNK;
			ojzdl_head4x4_mxu2(x->i8 + px * ci, m, ci, l->w, co, acc);
			ojzdl_head_scale_mxu2(acc, m, co, l->q, l->scale, y->f32 + px * co);
		}
		return;
	}
#else
	(void)n;
#endif
	for (px = 0; px < npx; px++)
		for (o = 0; o < co; o++) {
			int32_t acc = dot8(x->i8 + px * ci, l->w + (size_t)o * ci, ci);
			/* [fmt: Arithmetic] float32(acc + bias) * scale, no clamp */
			y->f32[px * co + o] = (float)(acc + l->q[o]) * l->scale[o];
		}
}

static void upsample(const layer_t *l, const blob_t *x, blob_t *y)
{
	int sy = l->p[2], sx = l->p[3], iy, ix, oy, ox;
	if (l->p[4] == 1) {
		/* [fmt: Layer types] mode 1: nearest neighbour */
		for (oy = 0; oy < y->h; oy++)
			for (ox = 0; ox < y->w; ox++)
				memcpy(y->i8 + ((size_t)oy * y->w + ox) * y->c,
				       x->i8 + ((size_t)(oy / sy) * x->w + ox / sx) * x->c, (size_t)x->c);
		return;
	}
	/* [fmt: Layer types] mode 0: out[s*i, s*j] = x, else the activation zero */
	memset(y->i8, -(1 << (x->bits - 1)), y->n);
	for (iy = 0; iy < x->h; iy++)
		for (ix = 0; ix < x->w; ix++)
			memcpy(y->i8 + ((size_t)iy * sy * y->w + (size_t)ix * sx) * y->c,
			       x->i8 + ((size_t)iy * x->w + ix) * x->c, (size_t)x->c);
}

/* [fmt: Layer types] type 78, equal input widths: u = round_half_even((ua + ub) / 2), in C, cnt elements */
static void eltwise_c(const int8_t *a, const int8_t *b, size_t cnt, int bits_in, int bits_out, int8_t *dst)
{
	int off = 1 << (bits_in - 1), hi = (1 << bits_out) - 1, yo = 1 << (bits_out - 1);
	size_t i;
	for (i = 0; i < cnt; i++) {
		int s2 = a[i] + b[i] + 2 * off, k = s2 >> 1;
		int u = k + ((s2 & 1) & (k & 1));
		if (u > hi)
			u = hi;
		dst[i] = (int8_t)(u - yo);
	}
}

static void eltwise(const ojzdl_net *n, const blob_t *a, const blob_t *b, blob_t *y)
{
	size_t px, npx = (size_t)y->h * y->w, c = (size_t)y->c, done = 0;
	if (y->ps == c) {
#if OJZDL_HAVE_MXU2
		if (n->simd && a->bits <= 6 && y->bits <= 8)
			done = ojzdl_add_mxu2(a->i8, b->i8, y->n, a->bits, y->bits, y->i8);
#else
		(void)n;
#endif
		eltwise_c(a->i8 + done, b->i8 + done, y->n - done, a->bits, y->bits, y->i8 + done);
		return;
	}
	/* written into a concat in place [plan_memory]: output pixels y->ps apart */
#if OJZDL_HAVE_MXU2
	if (n->simd && a->bits <= 6 && y->bits <= 8)
		done = ojzdl_add_rows_mxu2(a->i8, b->i8, npx, c, a->bits, y->bits, y->i8, y->ps);
#endif
	if (done < c)
		for (px = 0; px < npx; px++)
			eltwise_c(a->i8 + px * c + done, b->i8 + px * c + done, c - done, a->bits, y->bits,
			          y->i8 + px * y->ps + done);
}

static void concat(const ojzdl_net *n, const layer_t *l, blob_t *y)
{
	size_t px, npx = (size_t)y->h * y->w;
	int k, off = 0;
#if OJZDL_HAVE_MXU2
	if (n->simd) {
		for (k = 0; k < l->nb; k++) {
			const blob_t *b = &n->B[l->bottom[k]];
			if (b->cat < 0) /* else its producer already wrote it here [plan_memory] */
				ojzdl_copy_rows_mxu2(y->i8 + off, (size_t)y->c, b->i8, (size_t)b->c, (size_t)b->c, npx);
			off += b->c;
		}
		return;
	}
#endif
	for (k = 0; k < l->nb; k++) {
		const blob_t *b = &n->B[l->bottom[k]];
		if (b->cat < 0)
			for (px = 0; px < npx; px++)
				memcpy(y->i8 + px * y->c + off, b->i8 + px * b->c, (size_t)b->c);
		off += b->c;
	}
}

static void pack(const ojzdl_net *n, const layer_t *l, blob_t *y)
{
	float *o = y->f32;
	int k;
	/* [fmt: Arithmetic] heads flattened HWC, then h, w, c per head, then count */
	for (k = 0; k < l->nb; k++) {
		const blob_t *b = &n->B[l->bottom[k]];
		memcpy(o, b->f32, b->n * sizeof(float));
		o += b->n;
	}
	for (k = 0; k < l->nb; k++) {
		const blob_t *b = &n->B[l->bottom[k]];
		*o++ = (float)b->h;
		*o++ = (float)b->w;
		*o++ = (float)b->c;
	}
	*o = (float)l->nb;
}

/* ------------------------------------------------------------------ forward */

/* Scratch bytes a layer needs (pads, temps); must match the users above. */
static size_t layer_scratch(const ojzdl_net *n, const layer_t *l)
{
	const blob_t *x, *y;
	if (l->type == T_INPUT || l->nb < 1)
		return 0;
	x = &n->B[l->bottom[0]];
	y = &n->B[l->top[0]];
	switch (l->type) {
	case T_PW_POOL:
		return (size_t)2 * x->w * y->c;
	case T_HEAD: case T_HEAD8:
		return OJZDL_HAVE_MXU2 && l->simd ? (size_t)HEAD_CHUNK * y->c * sizeof(int32_t) : 0;
	case T_PW8:
		return OJZDL_HAVE_MXU2 && l->simd ? (size_t)PW8_CHUNK * y->c * sizeof(int32_t) : 0;
	case T_DW:
		return OJZDL_HAVE_MXU2 && l->simd
			? 3 * ALIGN16((size_t)(x->w + l->p[10] + l->p[11]) * (size_t)x->c) : 0;
	case T_CONV_FIRST:
		return OJZDL_HAVE_MXU2 && l->simd
			? 3 * ALIGN16((size_t)(x->w + l->p[10] + l->p[11]) * (size_t)x->c + 16)
			  + 4 * (size_t)y->c * sizeof(int16_t) /* < 4 tail pixels */
			: 0;
	default:
		return 0;
	}
}

/* Concat inputs written in place: a 1x1 (53) or eltwise (78) output whose only reader
 * is a concat lives inside the concat's output, at its channel offset with the concat's pixel
 * stride, so its producer writes it there and the concat copies only its other inputs. Not with
 * keep_all, so that ojzdl_blob sees every blob whole. start[] = producing layer per blob. */
static void plan_concat_in_place(ojzdl_net *n, const int *start)
{
	int i, k, t, *readers;
	for (i = 0; i < n->nblobs; i++) {
		n->B[i].cat = -1;
		n->B[i].cat_off = 0;
		n->B[i].ps = (size_t)n->B[i].c;
	}
	if (n->keep_all || !(readers = calloc((size_t)n->nblobs, sizeof(int))))
		return;
	for (i = 0; i < n->nlayers; i++)
		for (t = 0; t < n->L[i].nb; t++)
			readers[n->L[i].bottom[t]]++;
	for (i = 0; i < n->nlayers; i++) {
		const layer_t *l = &n->L[i];
		size_t off = 0;
		if (l->type != T_CONCAT)
			continue;
		for (k = 0; k < l->nb; k++) {
			int bi = l->bottom[k], p = start[bi]; /* its producer: start[] is not extended yet */
			blob_t *b = &n->B[bi];
			if (p >= 0 && n->L[p].top[0] == bi && (n->L[p].type == T_PW || n->L[p].type == T_ELTWISE) &&
			    readers[bi] == 1 && b->owner == bi && bi != n->out_blob) {
				b->cat = l->top[0];
				b->cat_off = off;
				b->ps = (size_t)n->B[l->top[0]].c;
			}
			off += (size_t)b->c;
		}
	}
	free(readers);
}

/* Place every owner blob in one arena: blob b lives from its producing layer
 * to its last reader (to the end for the output, or for all with keep_all);
 * a concat output from its first input written in place [plan_concat_in_place];
 * first fit by offset among blobs whose lifetimes overlap. Touch it all once
 * so no frame takes a page fault. */
static int plan_memory(ojzdl_net *n)
{
	int nb = n->nblobs, i, j, moved;
	int *start = malloc((size_t)nb * sizeof(int)), *end = malloc((size_t)nb * sizeof(int));
	size_t *off = malloc((size_t)nb * sizeof(size_t)), *sz = malloc((size_t)nb * sizeof(size_t));
	size_t total = 0, scr = 0;
	void *mem;
	int rc = -1;

	if (!start || !end || !off || !sz)
		goto out;
	for (i = 0; i < nb; i++) {
		blob_t *b = &n->B[i];
		start[i] = -2; /* not an owner / not produced */
		sz[i] = b->bits ? b->n : b->n * sizeof(float);
	}
	start[n->in_blob] = -1;
	for (i = 0; i < n->nlayers; i++) {
		const layer_t *l = &n->L[i];
		size_t s = layer_scratch(n, l);
		if (s > scr)
			scr = s;
		if (l->type != T_INPUT && l->type != T_SPLIT)
			start[l->top[0]] = i;
	}
	plan_concat_in_place(n, start);
	for (i = 0; i < nb; i++) /* a concat output is live from its first in-place input's producer */
		if (n->B[i].cat >= 0 && start[i] < start[n->B[i].cat])
			start[n->B[i].cat] = start[i];
	for (i = 0; i < nb; i++) {
		blob_t *b = &n->B[i];
		if (start[i] == -2 || b->owner != i || b->cat >= 0)
			continue;
		end[i] = (n->keep_all || i == n->out_blob || b->last_use < start[i]) ? n->nlayers : b->last_use;
		off[i] = 0;
		do { /* first fit: bump past any placed, live-overlapping blob in the way */
			moved = 0;
			for (j = 0; j < i; j++) {
				if (start[j] == -2 || n->B[j].owner != j || n->B[j].cat >= 0)
					continue;
				if (start[j] > end[i] || start[i] > end[j])
					continue;
				if (off[i] < off[j] + ALIGN16(sz[j]) && off[j] < off[i] + ALIGN16(sz[i])) {
					off[i] = off[j] + ALIGN16(sz[j]);
					moved = 1;
				}
			}
		} while (moved);
		if (off[i] + ALIGN16(sz[i]) > total)
			total = off[i] + ALIGN16(sz[i]);
	}
	n->ran = 0; /* the old output goes with the old arena */
	free(n->arena);
	free(n->scratch);
	/* Aligned: scratch (the depthwise / first-conv ring rows) came straight from malloc, 8-byte
	 * aligned at an offset that moved with the binary's size, so 16-byte tap loads could split
	 * across 32-byte cache lines (yolov5 forward up to 0.7 ms slower on a T31N). 64 covers both. */
	n->arena = NULL;
	n->scratch = NULL;
	if (posix_memalign(&mem, 64, total + 16) == 0)
		n->arena = mem;
	if (scr && posix_memalign(&mem, 64, scr + 16) == 0)
		n->scratch = mem;
	if (!n->arena || (scr && !n->scratch))
		goto out;
	memset(n->arena, 0, total + 16);
	if (n->scratch)
		memset(n->scratch, 0, scr + 16);
	n->arena_sz = total;
	n->scratch_sz = scr;
	for (i = 0; i < nb; i++) {
		blob_t *b = &n->B[i];
		uint8_t *base = (uint8_t *)ALIGN16((size_t)n->arena);
		if (start[i] == -2 || b->owner != i || b->cat >= 0)
			continue;
		b->i8 = b->bits ? (int8_t *)(base + off[i]) : NULL;
		b->f32 = b->bits ? NULL : (float *)(void *)(base + off[i]);
	}
	for (i = 0; i < nb; i++) { /* concat inputs written in place */
		blob_t *b = &n->B[i];
		if (b->cat >= 0) {
			b->i8 = n->B[b->cat].i8 + b->cat_off;
			b->f32 = NULL;
		}
	}
	for (i = 0; i < nb; i++) { /* split tops alias their owner */
		blob_t *b = &n->B[i];
		if (b->owner != i) {
			b->i8 = n->B[b->owner].i8;
			b->f32 = n->B[b->owner].f32;
		}
	}
	n->ran = 0;
	rc = 0;
out:
	free(start);
	free(end);
	free(off);
	free(sz);
	return rc;
}

int ojzdl_input_rgb(ojzdl_net *n, const uint8_t *rgb)
{
	blob_t *b = &n->B[n->in_blob];
	size_t i = 0;
#if OJZDL_HAVE_MXU2
	if (n->simd)
		i = ojzdl_input_mxu2(rgb, b->n, b->i8);
#endif
	for (; i < b->n; i++)
		b->i8[i] = (int8_t)(rgb[i] - IMG_OFFSET);
	return 0;
}

static uint64_t now_ns(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

int ojzdl_forward(ojzdl_net *n)
{
	int i;
	if (!n->arena)
		return -1;
	for (i = 0; i < n->nlayers; i++) {
		layer_t *l = &n->L[i];
		blob_t *x, *y;
		uint64_t t0 = n->timing ? now_ns() : 0;
		if (l->type == T_INPUT)
			continue;
		x = &n->B[l->bottom[0]];
		y = &n->B[l->top[0]];
		if (l->type == T_SPLIT)
			continue; /* tops alias the bottom [plan_memory] */
		switch (l->type) {
		case T_CONV_FIRST: conv_first(n, l, x, y); break;
		case T_DW: case T_DW8: conv_dw(n, l, x, y); break;
		case T_PW: case T_PW8: conv_pw(n, l, x, y->i8, y->ps, y->bits); break;
		case T_PW_POOL: {
			/* [fmt: Layer types] conv -> requant -> 2x2/2 max-pool */
			/* two input rows at a time: conv into scratch, pool into one output row */
			int8_t *tmp = n->scratch; /* 2 * w * co [plan_memory] */
			blob_t rows = *x;
			int oy;
			rows.h = 2;
			for (oy = 0; oy < y->h; oy++) {
				rows.i8 = x->i8 + (size_t)2 * oy * x->w * x->c;
				conv_pw(n, l, &rows, tmp, (size_t)y->c, y->bits);
				pool_row(n, tmp, tmp + (size_t)x->w * y->c, x->w, y->c, y->i8 + (size_t)oy * y->w * y->c);
			}
			break;
		}
		case T_POOL: {
			int oy;
			for (oy = 0; oy < y->h; oy++)
				pool_row(n, x->i8 + (size_t)2 * oy * x->w * x->c, x->i8 + (size_t)(2 * oy + 1) * x->w * x->c,
				         x->w, x->c, y->i8 + (size_t)oy * y->w * y->c);
			break;
		}
		case T_HEAD: case T_HEAD8: head(n, l, x, y); break;
		case T_UPSAMPLE: upsample(l, x, y); break;
		case T_ELTWISE: eltwise(n, x, &n->B[l->bottom[1]], y); break;
		case T_CONCAT: concat(n, l, y); break;
		case T_PACK: pack(n, l, y); break;
		default: return -1;
		}
		if (n->timing)
			l->ns = now_ns() - t0;
	}
	n->ran = 1;
	return 0;
}

const float *ojzdl_output(const ojzdl_net *n, size_t *count)
{
	const blob_t *b = &n->B[n->out_blob];
	if (count)
		*count = n->ran ? b->n : 0;
	return n->ran ? b->f32 : NULL;
}

int ojzdl_blob(const ojzdl_net *n, int blob, int *h, int *w, int *c, int *bits,
               const int8_t **i8, const float **f32)
{
	const blob_t *b;
	if (blob < 0 || blob >= n->nblobs)
		return -1;
	b = &n->B[blob];
	if ((!b->i8 && !b->f32) || b->cat >= 0) /* in place in a concat: use ojzdl_keep_blobs */
		return -1;
	*h = b->h; *w = b->w; *c = b->c; *bits = b->bits;
	*i8 = n->B[b->owner].i8; *f32 = n->B[b->owner].f32;
	return 0;
}

int ojzdl_in_h(const ojzdl_net *n) { return n->in_h; }
int ojzdl_in_w(const ojzdl_net *n) { return n->in_w; }
int ojzdl_in_c(const ojzdl_net *n) { return n->in_c; }

void ojzdl_set_timing(ojzdl_net *n, int on) { n->timing = on; }
int ojzdl_keep_blobs(ojzdl_net *n, int on)
{
	n->keep_all = on;
	return plan_memory(n); /* lifetimes change: re-plan */
}

size_t ojzdl_memory(const ojzdl_net *n, size_t *arena, size_t *scratch)
{
	if (arena)
		*arena = n->arena_sz;
	if (scratch)
		*scratch = n->scratch_sz;
	return n->arena_sz + n->scratch_sz;
}
int ojzdl_set_simd(ojzdl_net *n, int on)
{
	n->simd = on && OJZDL_HAVE_MXU2;
	return 0; /* scratch is planned for the MXU2 layers, which covers the C paths */
}
int ojzdl_layer_count(const ojzdl_net *n) { return n->nlayers; }

int ojzdl_layer_info(const ojzdl_net *n, int i, int *type, uint64_t *ns)
{
	if (i < 0 || i >= n->nlayers)
		return -1;
	*type = n->L[i].type;
	*ns = n->L[i].ns;
	return 0;
}

/*
 * hal_nn_ipu.c -- the Infinity6C IPU backend of libraptor_hal_nn (IPUD=1)
 *
 * The model input is one NV12 tensor. The caller passes the RGB image
 * hal_nn_resize_nv12 writes (rai allocates nn->in[0].bytes and fills that
 * image), and this backend converts it to NV12 for the device. 1..3 INT16
 * YOLOv5 heads come back as F32 HWC tensors, the layout hal_nn_yolo_decode
 * reads. The backend does not open a scaler port and does not decode. The IPU
 * device is opened with the model and closed with it: one model at a time in a
 * process.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "hal_nn_internal.h"
#include "hal_ivs_yolo.h"
#include "ipu_rt.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define IPU_MAX_HEADS 3
#define IPU_MAX_SIDE 4096
#define IPU_MAX_PER (5 + 255) /* box, objectness and as many classes as num_classes takes */

typedef struct {
    ipu_rt rt; /* descriptors are tens of KB: the context is on the heap */
    int in_w, in_h;
    int nheads;
    int gh[IPU_MAX_HEADS], gw[IPU_MAX_HEADS], na[IPU_MAX_HEADS], per;
    float *head[IPU_MAX_HEADS];
    uint8_t *nv12; /* the converted model input, owned here */
} ipu_ctx_t;

static void be_free(void *ctx)
{
    ipu_ctx_t *c = ctx;

    if (!c)
        return;
    for (int k = 0; k < IPU_MAX_HEADS; k++)
        free(c->head[k]);
    free(c->nv12);
    ipu_rt_close(&c->rt);
    free(c);
}

static int clamp_u8(int v)
{
    return v < 0 ? 0 : (v > 255 ? 255 : v);
}

/* Inverse of ojzdl_resize_nv12's full-range matrix, so a neutral pixel
 * comes back as the luma the resize was given. UV is the mean of the 2x2. */
static void rgb_to_nv12(const uint8_t *rgb, uint8_t *nv12, int w, int h)
{
    uint8_t *y = nv12;
    uint8_t *uv = nv12 + (size_t)w * h;

    for (int row = 0; row < h; row++) {
        const uint8_t *s = rgb + (size_t)row * w * 3;
        for (int col = 0; col < w; col++) {
            int r = s[0], g = s[1], b = s[2];
            y[(size_t)row * w + col] = (uint8_t)clamp_u8((77 * r + 150 * g + 29 * b + 128) >> 8);
            s += 3;
        }
    }
    for (int row = 0; row < h; row += 2) {
        for (int col = 0; col < w; col += 2) {
            int r = 0, g = 0, b = 0, u, v;
            for (int dy = 0; dy < 2; dy++) {
                const uint8_t *s = rgb + ((size_t)(row + dy) * w + col) * 3;
                for (int dx = 0; dx < 2; dx++) {
                    r += s[0];
                    g += s[1];
                    b += s[2];
                    s += 3;
                }
            }
            r /= 4;
            g /= 4;
            b /= 4;
            u = ((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128;
            v = ((128 * r - 107 * g - 21 * b + 128) >> 8) + 128;
            uv[(size_t)(row / 2) * w + col] = (uint8_t)clamp_u8(u);
            uv[(size_t)(row / 2) * w + col + 1] = (uint8_t)clamp_u8(v);
        }
    }
}

/* out[(gy * gw + gx) * (na * per) + a * per + i] = (q - zp) * scale */
static void dequant_head(ipu_ctx_t *c, int k)
{
    const MI_IPU_TensorDesc *d = &c->rt.desc.out[k];
    const short *src = c->rt.out.tensors[k].virt[0];
    float *dst = c->head[k];
    int H = c->gh[k], W = c->gw[k], A = c->na[k], per = c->per;
    int ch = A * per;
    unsigned long long cells = (unsigned long long)A * (unsigned)H * (unsigned)W;
    int inner = (int)(d->bytes / (cells * 2));
    float scale = d->q_scale;
    int zp = (int)d->q_zero;

    for (int a = 0; a < A; a++)
        for (int gy = 0; gy < H; gy++)
            for (int gx = 0; gx < W; gx++) {
                const short *s = src + ((long)(a * H + gy) * W + gx) * inner;
                float *o = dst + ((long)gy * W + gx) * ch + a * per;

                for (int i = 0; i < per; i++)
                    o[i] = (float)(s[i] - zp) * scale;
            }
}

/* A head as the decoder can use it: [1, 3 anchors, rows, columns, per] INT16, its
 * grid the input's at stride 8, 16 or 32, its buffer holding every cell. */
static int head_ok(const MI_IPU_TensorDesc *d, int in_w, int in_h, unsigned per, int *na, int *gh,
                   int *gw)
{
    uint64_t cells;
    int stride;

    if (d->fmt != MI_IPU_FMT_INT16 || d->ndim != 5 || d->dims[0] != 1 || d->dims[4] != per)
        return 0;
    if (d->dims[1] != HAL_YOLO_MAX_ANCHORS)
        return 0;
    for (stride = 8; stride <= 32; stride *= 2)
        if (in_w % stride == 0 && in_h % stride == 0 && d->dims[2] == (unsigned)(in_h / stride) &&
            d->dims[3] == (unsigned)(in_w / stride))
            break;
    if (stride > 32)
        return 0;
    *na = (int)d->dims[1];
    *gh = (int)d->dims[2];
    *gw = (int)d->dims[3];
    /* cells may be padded: bytes / cells is one, and the library's own word for
     * it, where it gives one, is that or the values alone */
    cells = (uint64_t)*na * (unsigned)*gh * (unsigned)*gw;
    if (d->bytes % (cells * 2) || d->bytes / (cells * 2) < per)
        return 0;
    if (d->inner_bytes && d->inner_bytes != per * 2 && d->inner_bytes != d->bytes / cells)
        return 0;
    if (!isfinite(d->q_scale) || d->q_scale <= 0.0f)
        return 0;
    return d->q_zero >= INT16_MIN && d->q_zero <= INT16_MAX;
}

static int be_load(struct rss_nn *nn, const char *path)
{
    ipu_ctx_t *c = calloc(1, sizeof(*c));
    const MI_IPU_TensorDesc *in;
    unsigned int stride, rows;
    int per;

    if (!c)
        return RSS_ERR;
    /* rai has not brought MI up, so this backend inits it and exits it. */
    if (ipu_rt_open(&c->rt, path)) {
        HAL_LOG_ERR("NN: %s: cannot open it on the IPU", path);
        be_free(c);
        return RSS_ERR;
    }
    in = &c->rt.desc.in[0];
    if (c->rt.desc.n_in != 1 || in->fmt != MI_IPU_FMT_NV12 || in->ndim < 3 || in->dims[0] != 1 ||
        !in->dims[1] || !in->dims[2] || (in->dims[1] % 2) || (in->dims[2] % 2) ||
        in->dims[1] > IPU_MAX_SIDE || in->dims[2] > IPU_MAX_SIDE) {
        HAL_LOG_ERR("NN: %s: want one even NV12 input", path);
        be_free(c);
        return RSS_ERR;
    }
    c->in_h = (int)in->dims[1];
    c->in_w = (int)in->dims[2];
    if (ipu_rt_nv12_layout(in, (unsigned)c->in_w, (unsigned)c->in_h, &stride, &rows)) {
        HAL_LOG_ERR("NN: %s: input %dx%d, aligned to %ux%u, does not fit its %u bytes", path,
                    c->in_w, c->in_h, in->w_align, in->h_align, in->bytes);
        be_free(c);
        return RSS_ERR;
    }
    c->nv12 = malloc((size_t)c->in_w * (size_t)c->in_h * 3 / 2);
    if (!c->nv12) {
        be_free(c);
        return RSS_ERR;
    }
    c->nheads = (int)c->rt.desc.n_out;
    if (c->nheads < 1 || c->nheads > IPU_MAX_HEADS || c->rt.desc.out[0].ndim != 5 ||
        c->rt.desc.out[0].dims[4] < 6 || c->rt.desc.out[0].dims[4] > IPU_MAX_PER) {
        HAL_LOG_ERR("NN: %s: want 1..%d INT16 YOLO heads", path, IPU_MAX_HEADS);
        be_free(c);
        return RSS_ERR;
    }
    per = (int)c->rt.desc.out[0].dims[4];
    c->per = per;
    hal_nn_tensor_set(&nn->in[0], "image", RSS_NN_U8, c->in_h, c->in_w, 3);
    nn->nin = 1;

    for (int k = 0; k < c->nheads; k++) {
        char name[16];
        int na, gh, gw;

        if (!head_ok(&c->rt.desc.out[k], c->in_w, c->in_h, (unsigned)per, &na, &gh, &gw)) {
            HAL_LOG_ERR("NN: %s: head %d is not a usable INT16 YOLO head", path, k);
            be_free(c);
            return RSS_ERR;
        }
        c->na[k] = na;
        c->gh[k] = gh;
        c->gw[k] = gw;
        c->head[k] = calloc((size_t)gh * (size_t)gw * (size_t)na * (size_t)per, sizeof(float));
        if (!c->head[k]) {
            be_free(c);
            return RSS_ERR;
        }
        snprintf(name, sizeof(name), "head%d", k);
        hal_nn_tensor_set(&nn->out[k], name, RSS_NN_F32, gh, gw, na * per);
    }
    nn->nout = c->nheads;
    nn->ctx = c;
    return RSS_OK;
}

static int be_run(void *ctx, const void *const *in, const void **out)
{
    ipu_ctx_t *c = ctx;

    if (!in || !in[0])
        return RSS_ERR;
    rgb_to_nv12(in[0], c->nv12, c->in_w, c->in_h);
    if (ipu_rt_load_nv12(&c->rt, c->nv12, (unsigned)c->in_w, (unsigned)c->in_h) ||
        ipu_rt_invoke(&c->rt))
        return RSS_ERR;
    for (int k = 0; k < c->nheads; k++) {
        if (!c->rt.out.tensors[k].virt[0])
            return RSS_ERR;
        dequant_head(c, k);
        out[k] = c->head[k];
    }
    return RSS_OK;
}

const hal_nn_backend_t hal_nn_ipu = {
    .name = "ipu",
    .load = be_load,
    .run = be_run,
    .free = be_free,
};

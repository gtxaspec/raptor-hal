/*
 * hal_nn.c -- raptor_hal_nn.h: the tensor API over the backends, and the
 * shared pre- and post-processing
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "hal_nn_internal.h"
#include "hal_ivs_yolo.h"
#include "ojzdl/ojzdl.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* tried in order; the first that loads the file runs it */
static const hal_nn_backend_t *const backends[] = {
#ifdef HAL_NN_OJZDL
    &hal_nn_ojzdl,
#endif
#ifdef HAL_NN_IPU
    &hal_nn_ipu,
#endif
    NULL,
};

void hal_nn_tensor_set(rss_nn_tensor_t *t, const char *name, rss_nn_dtype_t dtype, int h, int w,
                       int c)
{
    memset(t, 0, sizeof(*t));
    snprintf(t->name, sizeof(t->name), "%s", name);
    t->dtype = dtype;
    t->rank = 3;
    t->dims[0] = h;
    t->dims[1] = w;
    t->dims[2] = c;
    t->scale = 1.0f;
    t->bytes = (size_t)h * w * c * (dtype == RSS_NN_F32 ? sizeof(float) : 1);
    if (dtype == RSS_NN_NV12)
        t->bytes = (size_t)h * w * 3 / 2;
}

rss_nn_t *hal_nn_load(const char *path)
{
    rss_nn_t *nn;

    if (!path)
        return NULL;
    if (!backends[0]) {
        HAL_LOG_ERR("NN: %s: no backend in this build", path);
        return NULL;
    }
    nn = calloc(1, sizeof(*nn));
    if (!nn)
        return NULL;
    for (int i = 0; backends[i]; i++) {
        /* a backend that failed half-way may have set nin, in[], ...:
         * each one starts from a clean rss_nn_t */
        memset(nn, 0, sizeof(*nn));
        if (backends[i]->load(nn, path) != RSS_OK)
            continue;
        if (nn->nin < 1 || nn->nin > HAL_NN_MAX_IO || nn->nout < 1 || nn->nout > HAL_NN_MAX_IO) {
            HAL_LOG_ERR("NN: %s: backend %s gave %d inputs, %d outputs", path, backends[i]->name,
                        nn->nin, nn->nout);
            backends[i]->free(nn->ctx);
            break;
        }
        nn->be = backends[i];
        HAL_LOG_INFO("NN: %s on %s (%d input, %d outputs)", path, nn->be->name, nn->nin, nn->nout);
        return nn;
    }
    free(nn);
    return NULL;
}

void hal_nn_free(rss_nn_t *nn)
{
    if (!nn)
        return;
    nn->be->free(nn->ctx);
    free(nn);
}

const char *hal_nn_backend(const rss_nn_t *nn)
{
    return nn ? nn->be->name : NULL;
}

static int describe(const rss_nn_tensor_t *src, int n, rss_nn_tensor_t *t, int max)
{
    if (t)
        for (int i = 0; i < n && i < max; i++)
            t[i] = src[i];
    return n;
}

int hal_nn_inputs(const rss_nn_t *nn, rss_nn_tensor_t *t, int max)
{
    return nn ? describe(nn->in, nn->nin, t, max) : RSS_ERR_INVAL;
}

int hal_nn_outputs(const rss_nn_t *nn, rss_nn_tensor_t *t, int max)
{
    return nn ? describe(nn->out, nn->nout, t, max) : RSS_ERR_INVAL;
}

int hal_nn_run(rss_nn_t *nn, const void *const *in, const void **out)
{
    if (!nn || !in || !out)
        return RSS_ERR_INVAL;
    for (int i = 0; i < nn->nin; i++)
        if (!in[i])
            return RSS_ERR_INVAL;
    return nn->be->run(nn->ctx, in, out);
}

/* ================================================================
 * Pre-processing: ojzdl's resize (jzdl::resize exactly, plain C; MXU2/MXU3
 * where the build enables them)
 * ================================================================ */

/* NV12 to NV12 for an engine that takes NV12: bilinear at the same pixel centres
 * as ojzdl's, plane by plane, without the colour conversion. */
#define NV12_ONE 2048 /* weight scale, 11 bits */
#define NV12_MAX_SIDE 8192

struct nv12_tap {
    uint16_t ofs, w; /* the source pixel before the centre, and the weight of the next */
};

struct nv12_plane {
    int sw, sh, dw, dh;
    int n; /* bytes a pixel: 1 luma, 2 chroma */
    struct nv12_tap *x, *y;
};

struct rss_nn_resize {
    ojzdl_resize *rgb; /* to RGB; NULL: to NV12, with the rest */
    struct nv12_plane plane[2];
    int16_t *row[2]; /* source rows at the output's width, scaled by 128 */
};

static struct nv12_tap *nv12_taps(int src, int dst)
{
    struct nv12_tap *t = malloc((size_t)dst * sizeof(*t));

    for (int d = 0; t && d < dst; d++) {
        /* (d + 0.5) * src / dst - 0.5, over 2 * dst */
        int at = (2 * d + 1) * src - dst, unit = 2 * dst;

        if (at < 0)
            at = 0;
        t[d].ofs = (uint16_t)(at / unit);
        t[d].w = (uint16_t)((at % unit * NV12_ONE + dst) / unit);
        if (t[d].ofs >= src - 1) { /* the last pixel has none after it */
            t[d].ofs = (uint16_t)(src - 1);
            t[d].w = 0;
        }
    }
    return t;
}

static void nv12_row(const struct nv12_plane *p, const uint8_t *src, int16_t *restrict dst)
{
    const struct nv12_tap *t = p->x;
    const int dw = p->dw;

    if (p->n == 1) {
        for (int x = 0; x < dw; x++) {
            const uint8_t *a = src + t[x].ofs, *b = t[x].w ? a + 1 : a;

            dst[x] = (int16_t)((a[0] * NV12_ONE + (b[0] - a[0]) * t[x].w) >> 4);
        }
        return;
    }
    for (int x = 0; x < dw; x++) {
        const uint8_t *a = src + t[x].ofs * 2, *b = t[x].w ? a + 2 : a;

        dst[2 * x] = (int16_t)((a[0] * NV12_ONE + (b[0] - a[0]) * t[x].w) >> 4);
        dst[2 * x + 1] = (int16_t)((a[1] * NV12_ONE + (b[1] - a[1]) * t[x].w) >> 4);
    }
}

/* One output row from the two source rows around it. */
static void nv12_mix(const int16_t *a, const int16_t *b, int w, uint8_t *restrict dst, int len)
{
    const int16_t wb = (int16_t)w, wa = (int16_t)(NV12_ONE - w);

    for (int i = 0; i < len; i++)
        dst[i] = (uint8_t)((a[i] * wa + b[i] * wb + (1 << 17)) >> 18);
}

static void nv12_resize_plane(rss_nn_resize_t *r, const struct nv12_plane *p, const uint8_t *src,
                              uint8_t *dst)
{
    const size_t stride = (size_t)p->sw * p->n;
    const int len = p->dw * p->n;
    int have[2] = {-1, -1}; /* the source rows in r->row */

    for (int y = 0; y < p->dh; y++) {
        const int w = p->y[y].w;

        for (int k = 0; k < (w ? 2 : 1); k++) {
            int want = p->y[y].ofs + k;

            if (have[k] == want)
                continue;
            if (!k && have[1] == want) { /* one down: the lower row is the upper now */
                int16_t *t = r->row[0];
                r->row[0] = r->row[1];
                r->row[1] = t;
                have[1] = -1;
            } else {
                nv12_row(p, src + (size_t)want * stride, r->row[k]);
            }
            have[k] = want;
        }
        nv12_mix(r->row[0], r->row[w ? 1 : 0], w, dst, len);
        dst += len;
    }
}

rss_nn_resize_t *hal_nn_resize_create(int src_w, int src_h, int dst_w, int dst_h)
{
    rss_nn_resize_t *r = calloc(1, sizeof(*r));

    if (!r)
        return NULL;
    r->rgb = ojzdl_resize_create(src_w, src_h, dst_w, dst_h);
    if (!r->rgb) {
        free(r);
        return NULL;
    }
    return r;
}

rss_nn_resize_t *hal_nn_resize_for(const rss_nn_tensor_t *input, int src_w, int src_h)
{
    rss_nn_resize_t *r;
    int dw, dh;

    if (!input || input->rank != 3 || input->dims[2] != 3)
        return NULL;
    dh = input->dims[0];
    dw = input->dims[1];
    if (input->dtype == RSS_NN_U8)
        return hal_nn_resize_create(src_w, src_h, dw, dh);
    if (input->dtype != RSS_NN_NV12 || src_w < 2 || src_h < 2 || dw < 2 || dh < 2 ||
        src_w > NV12_MAX_SIDE || src_h > NV12_MAX_SIDE || dw > NV12_MAX_SIDE ||
        dh > NV12_MAX_SIDE || ((src_w | src_h | dw | dh) & 1))
        return NULL;
    r = calloc(1, sizeof(*r));
    if (!r)
        return NULL;
    for (int k = 0; k < 2; k++) {
        struct nv12_plane *p = &r->plane[k];

        *p = (struct nv12_plane){
            .sw = src_w >> k, .sh = src_h >> k, .dw = dw >> k, .dh = dh >> k, .n = k + 1};
        p->x = nv12_taps(p->sw, p->dw);
        p->y = nv12_taps(p->sh, p->dh);
        r->row[k] = malloc((size_t)dw * sizeof(int16_t));
        if (!p->x || !p->y || !r->row[k]) {
            hal_nn_resize_free(r);
            return NULL;
        }
    }
    return r;
}

int hal_nn_resize_nv12(rss_nn_resize_t *r, const uint8_t *nv12, uint8_t *dst)
{
    if (!r || !nv12 || !dst)
        return RSS_ERR_INVAL;
    if (r->rgb)
        return ojzdl_resize_nv12(r->rgb, nv12, dst) ? RSS_ERR : RSS_OK;
    nv12_resize_plane(r, &r->plane[0], nv12, dst);
    nv12_resize_plane(r, &r->plane[1], nv12 + (size_t)r->plane[0].sw * r->plane[0].sh,
                      dst + (size_t)r->plane[0].dw * r->plane[0].dh);
    return RSS_OK;
}

void hal_nn_resize_free(rss_nn_resize_t *r)
{
    if (!r)
        return;
    ojzdl_resize_free(r->rgb);
    for (int k = 0; k < 2; k++) {
        free(r->plane[k].x);
        free(r->plane[k].y);
        free(r->row[k]);
    }
    free(r);
}

/* ================================================================
 * Post-processing: YOLO anchor heads (hal_ivs_yolo.c)
 * ================================================================ */

struct rss_nn_yolo {
    int nheads;
    int dims[HAL_YOLO_MAX_HEADS][3];
    hal_yolo_t y;
};

rss_nn_yolo_t *hal_nn_yolo_create(const rss_ivs_jzdl_param_t *param, const rss_nn_tensor_t *input,
                                  const rss_nn_tensor_t *heads, int nheads)
{
    rss_nn_yolo_t *y;

    if (!param || !input || !heads || input->rank != 3)
        return NULL;
    if (nheads < 1 || nheads > HAL_YOLO_MAX_HEADS) {
        HAL_LOG_ERR("NN: %d outputs, a YOLO model has 1..%d heads", nheads, HAL_YOLO_MAX_HEADS);
        return NULL;
    }
    y = calloc(1, sizeof(*y));
    if (!y)
        return NULL;
    if (hal_yolo_init(&y->y, param, input->dims[1], input->dims[0]) != RSS_OK)
        goto fail;
    for (int k = 0; k < nheads; k++) {
        const rss_nn_tensor_t *t = &heads[k];

        /* 3 anchors exactly: otherwise persondet's 18 channels (3 x (5 + 1))
         * pass as 2 x (5 + 4) when num_classes is 4 */
        if (t->dtype != RSS_NN_F32 || t->rank != 3 ||
            t->dims[2] != HAL_YOLO_MAX_ANCHORS * (5 + param->num_classes) ||
            !hal_yolo_head_ok(&y->y, t->dims[0], t->dims[1], t->dims[2])) {
            HAL_LOG_ERR("NN: output %s (%dx%dx%d) is not a %d-class YOLO head (3 x %d "
                        "channels) at stride 8/16/32 of a %dx%d input",
                        t->name, t->dims[0], t->dims[1], t->dims[2], param->num_classes,
                        5 + param->num_classes, input->dims[1], input->dims[0]);
            goto fail;
        }
        memcpy(y->dims[k], t->dims, sizeof(y->dims[k]));
    }
    y->nheads = nheads;
    return y;
fail:
    free(y);
    return NULL;
}

int hal_nn_yolo_decode(rss_nn_yolo_t *y, const void *const *data, int frame_w, int frame_h,
                       rss_ivs_detect_result_t *result)
{
    if (!y || !data || !result)
        return RSS_ERR_INVAL;
    result->count = 0;
    result->timestamp = 0; /* caller sets this */
    hal_yolo_begin(&y->y);
    for (int k = 0; k < y->nheads; k++)
        if (!data[k] ||
            hal_yolo_decode_head(&y->y, data[k], y->dims[k][0], y->dims[k][1], y->dims[k][2]))
            return RSS_ERR;
    hal_yolo_emit(&y->y, hal_yolo_finish(&y->y), (float)frame_w / y->y.input_w,
                  (float)frame_h / y->y.input_h, 0.0f, 0.0f, frame_w, frame_h, result);
    return RSS_OK;
}

void hal_nn_yolo_free(rss_nn_yolo_t *y)
{
    free(y);
}

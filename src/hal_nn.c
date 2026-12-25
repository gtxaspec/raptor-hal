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
#ifdef HAL_NN_ONNA
    &hal_nn_onna,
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

int hal_nn_anchors(const rss_nn_t *nn, int stride, float wh[6])
{
    if (!nn || !wh)
        return RSS_ERR_INVAL;
    return nn->be->anchors ? nn->be->anchors(nn->ctx, stride, wh) : RSS_ERR;
}

void hal_nn_isp_check(rss_nn_t *nn)
{
    if (nn && nn->be->isp_check)
        nn->be->isp_check(nn->ctx);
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

rss_nn_resize_t *hal_nn_resize_create(int src_w, int src_h, int dst_w, int dst_h)
{
    return (rss_nn_resize_t *)ojzdl_resize_create(src_w, src_h, dst_w, dst_h);
}

int hal_nn_resize_nv12(rss_nn_resize_t *r, const uint8_t *nv12, uint8_t *rgb)
{
    if (!r || !nv12 || !rgb)
        return RSS_ERR_INVAL;
    return ojzdl_resize_nv12((ojzdl_resize *)r, nv12, rgb) ? RSS_ERR : RSS_OK;
}

void hal_nn_resize_free(rss_nn_resize_t *r)
{
    ojzdl_resize_free((ojzdl_resize *)r);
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

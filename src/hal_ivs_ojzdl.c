/*
 * hal_ivs_ojzdl.c -- hal_jzdl_* on the NN API (raptor_hal_nn.h)
 *
 * Same C API and results as hal_ivs_jzdl.cpp (hal_jzdl_create / _detect /
 * _destroy), without Ingenic's libjzdl.m.so or libstdc++. A shim: the model
 * runs through hal_nn_* (the ojzdl backend: JZDL v4/v5 models, output
 * bit-identical to libjzdl), the frame is fitted by hal_nn_resize_nv12
 * (jzdl::resize exactly for 640x360 -> 416x320 / 320x416), and the boxes
 * come from hal_nn_yolo_* (hal_ivs_yolo.c). It goes once rvd's detection
 * moves to its own daemon.
 * Build with OJZDL=1 instead of JZDL_INCLUDE.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "hal_ivs_yolo.h"
#include "raptor_hal_nn.h"

#include <stdlib.h>
#include <string.h>

typedef struct {
    rss_nn_t *nn;
    rss_nn_resize_t *rs;
    rss_nn_yolo_t *yolo;
    int frame_w, frame_h;
    uint8_t *in_buf; /* model input, RGB */
} ojzdl_ctx_t;

static void ctx_free(ojzdl_ctx_t *c)
{
    if (!c)
        return;
    hal_nn_yolo_free(c->yolo);
    hal_nn_resize_free(c->rs);
    hal_nn_free(c->nn);
    free(c->in_buf);
    free(c);
}

void *hal_jzdl_create(const rss_ivs_jzdl_param_t *param)
{
    rss_nn_tensor_t in, heads[3];
    ojzdl_ctx_t *c;
    int nheads;

    if (!param)
        return NULL;
    if (strnlen(param->model_path, sizeof(param->model_path)) >= sizeof(param->model_path)) {
        HAL_LOG_ERR("JZDL: model_path not null-terminated");
        return NULL;
    }
    if (param->width <= 1 || param->height <= 1 || param->width > 8192 || param->height > 8192) {
        HAL_LOG_ERR("JZDL: invalid frame dimensions %dx%d", param->width, param->height);
        return NULL;
    }
    if (!hal_yolo_preprocess_ok(param, RSS_IVS_PREPROCESS_STRETCH))
        return NULL;
    c = calloc(1, sizeof(*c));
    if (!c)
        return NULL;
    c->frame_w = param->width;
    c->frame_h = param->height;
    c->nn = hal_nn_load(param->model_path);
    if (!c->nn || hal_nn_inputs(c->nn, &in, 1) != 1 || in.dtype != RSS_NN_U8 ||
        (nheads = hal_nn_outputs(c->nn, heads, 3)) < 1 || nheads > 3) {
        HAL_LOG_ERR("JZDL: failed to load model: %s", param->model_path);
        ctx_free(c);
        return NULL;
    }
    c->yolo = hal_nn_yolo_create(param, &in, heads, nheads);
    c->rs = hal_nn_resize_create(c->frame_w, c->frame_h, in.dims[1], in.dims[0]);
    c->in_buf = malloc(in.bytes);
    if (!c->yolo || !c->rs || !c->in_buf) {
        ctx_free(c);
        return NULL;
    }
    HAL_LOG_INFO("JZDL: ready (%dx%d -> %dx%d, %d classes, conf=%.2f, nms=%.2f, %s)", c->frame_w,
                 c->frame_h, in.dims[1], in.dims[0], param->num_classes,
                 (double)param->conf_threshold, (double)param->nms_threshold,
                 hal_nn_backend(c->nn));
    return c;
}

int hal_jzdl_detect(void *handle, const uint8_t *nv12_data, rss_ivs_detect_result_t *result)
{
    ojzdl_ctx_t *c = handle;
    const void *in[1], *out[3];

    if (!handle || !nv12_data || !result)
        return RSS_ERR_INVAL;
    result->count = 0;
    in[0] = c->in_buf;
    if (hal_nn_resize_nv12(c->rs, nv12_data, c->in_buf) || hal_nn_run(c->nn, in, out))
        return RSS_ERR;
    return hal_nn_yolo_decode(c->yolo, out, c->frame_w, c->frame_h, result);
}

void hal_jzdl_destroy(void *handle)
{
    if (!handle)
        return;
    ctx_free(handle);
    HAL_LOG_INFO("JZDL: destroyed");
}

/*
 * hal_ivs_nn.c -- hal_jzdl_* on the NN API (raptor_hal_nn.h)
 *
 * The C API of hal_ivs_jzdl.cpp (hal_jzdl_create / _detect / _destroy) on
 * whichever open backend the build has: ojzdl (OJZDL=1, T31: JZDL v4/v5
 * models, output bit-identical to libjzdl) or onna (ONNA=1, T41: venus .bin
 * models of the QSUM kind on the NNA, output byte-identical to venus). The
 * frame is fitted by hal_nn_resize_nv12 (jzdl::resize exactly, so a model
 * trained for both SoCs sees the same input) and the boxes come from
 * hal_nn_yolo_* (hal_ivs_yolo.c). Anchors: the caller's ([motion]
 * anchors_<stride>, e.g. from the model's model.conf), else the model's own
 * (onna's graph), else YOLOv5's.
 *
 * A shim: it goes once rvd's detection moves to its own daemon.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L /* clock_gettime, strnlen */
#endif
#include "hal_ivs_yolo.h"
#include "raptor_hal_nn.h"

#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct {
    rss_nn_t *nn;
    rss_nn_resize_t *rs;
    rss_nn_yolo_t *yolo;
    int frame_w, frame_h;
    uint8_t *in_buf; /* model input, RGB */
    /* mean times, logged every 100 inferences */
    double t_pre, t_net, t_post;
    int nt;
} nn_ctx_t;

static double now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static void ctx_free(nn_ctx_t *c)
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
    rss_ivs_jzdl_param_t p;
    rss_nn_tensor_t in, heads[HAL_YOLO_MAX_HEADS];
    nn_ctx_t *c;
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
        (nheads = hal_nn_outputs(c->nn, heads, HAL_YOLO_MAX_HEADS)) < 1 ||
        nheads > HAL_YOLO_MAX_HEADS) {
        HAL_LOG_ERR("JZDL: failed to load model: %s", param->model_path);
        ctx_free(c);
        return NULL;
    }
    /* strides the caller left without anchors: the model's own, if it names them */
    p = *param;
    for (int si = 0; si < HAL_YOLO_MAX_HEADS; si++) {
        int set = 0;

        for (int j = 0; j < HAL_YOLO_MAX_ANCHORS * 2; j++)
            set |= p.anchors[si][j] > 0.0f;
        if (!set)
            hal_nn_anchors(c->nn, 8 << si, p.anchors[si]);
    }
    c->yolo = hal_nn_yolo_create(&p, &in, heads, nheads);
    c->rs = hal_nn_resize_create(c->frame_w, c->frame_h, in.dims[1], in.dims[0]);
    c->in_buf = malloc(in.bytes);
    if (!c->yolo || !c->rs || !c->in_buf) {
        ctx_free(c);
        return NULL;
    }
    HAL_LOG_INFO("JZDL: ready (%dx%d -> %dx%d, %d heads, %d classes, conf=%.2f, nms=%.2f, %s)",
                 c->frame_w, c->frame_h, in.dims[1], in.dims[0], nheads, param->num_classes,
                 (double)param->conf_threshold, (double)param->nms_threshold,
                 hal_nn_backend(c->nn));
    return c;
}

int hal_jzdl_detect(void *handle, const uint8_t *nv12_data, rss_ivs_detect_result_t *result)
{
    nn_ctx_t *c = handle;
    const void *in[1], *out[HAL_YOLO_MAX_HEADS];
    double t0, t1, t2;
    int rc;

    if (!handle || !nv12_data || !result)
        return RSS_ERR_INVAL;
    result->count = 0;
    in[0] = c->in_buf;
    t0 = now_ms();
    if (hal_nn_resize_nv12(c->rs, nv12_data, c->in_buf))
        return RSS_ERR;
    t1 = now_ms();
    if (hal_nn_run(c->nn, in, out))
        return RSS_ERR;
    t2 = now_ms();
    rc = hal_nn_yolo_decode(c->yolo, out, c->frame_w, c->frame_h, result);

    c->t_pre += t1 - t0;
    c->t_net += t2 - t1;
    c->t_post += now_ms() - t2;
    if (++c->nt == 100) {
        HAL_LOG_INFO("JZDL: mean of 100: resize %.1f ms, network %.1f ms, decode %.1f ms",
                     c->t_pre / 100, c->t_net / 100, c->t_post / 100);
        c->t_pre = c->t_net = c->t_post = 0;
        c->nt = 0;
    }
    return rc;
}

void hal_jzdl_destroy(void *handle)
{
    if (!handle)
        return;
    ctx_free(handle);
    HAL_LOG_INFO("JZDL: destroyed");
}

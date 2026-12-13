/*
 * hal_ipu_engine.c -- the JZDL engine (hal_jzdl_create / _detect / _destroy)
 * on SigmaStar's IPU (IPUD=1).
 *
 * The MI_IPU runtime (ipu/ipu_rt.c), a frame source on a spare SCL output
 * port (ipu/scl_src.c) and the YOLOv5 decode of hal_ivs_yolo.c. The frames are
 * the engine's own, taken from a port at the model's input size, so nothing is
 * resized. A caller that already has an NV12 frame may pass it to
 * hal_jzdl_detect instead.
 *
 * Model contract: one NV12 input,
 * 1..3 anchor-based YOLOv5 heads [1, na, H, W, 5 + nc] of INT16 quantised
 * logits, each with its own scale and zero point.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "raptor_hal.h"
#include "hal_log.h"
#include "hal_ivs_yolo.h"
#include "ipu/ipu_rt.h"
#include "ipu/scl_src.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define IPU_MAX_HEADS 3
#define IPU_STALL_US (5 * 1000000)

extern int i6c_engine_port; /* hal_framesource.c: the streams leave it alone */

typedef struct {
    ipu_rt rt; /* ~44 KB of descriptors: heap, not stack */
    scl_src src;
    hal_yolo_t yolo;
    int frame_w, frame_h; /* the frames the caller gives, in the sub-stream's size */
    int in_w, in_h;       /* the model input */
    int nheads;
    int gh[IPU_MAX_HEADS], gw[IPU_MAX_HEADS], na[IPU_MAX_HEADS], per;
    float *head[IPU_MAX_HEADS]; /* dequantised HWC floats, anchor-major */
    int self_fed;               /* frames come from the engine's own port */
    int64_t last_frame_us;      /* no frame for long: the port is gone */
    int64_t next_due_us;        /* detect_next: the next frame to infer on */
} ipu_engine_t;

static int64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static void engine_free(ipu_engine_t *e)
{
    if (!e)
        return;
    for (int k = 0; k < IPU_MAX_HEADS; k++)
        free(e->head[k]);
    scl_src_close(&e->src);
    i6c_engine_port = -1;
    ipu_rt_close(&e->rt);
    free(e);
}

/* The dequantised head k: out[(gy*gw + gx)*c + a*per + k] = (q - zp) * scale
 * from the tensor's [na, H, W, inner] layout, with inner >= per (the rest is
 * padding). hal_yolo_decode_head applies the sigmoid. */
static void dequant_head(ipu_engine_t *e, int k)
{
    const MI_IPU_TensorDesc *d = &e->rt.desc.out[k];
    const short *src = e->rt.out.tensors[k].virt[0];
    float *dst = e->head[k];
    int H = e->gh[k], W = e->gw[k], A = e->na[k], per = e->per;
    int c = A * per;
    int inner = (int)(d->bytes / (unsigned)(A * H * W * 2));
    float scale = d->q_scale;
    long long zp = d->q_zero;

    for (int a = 0; a < A; a++)
        for (int gy = 0; gy < H; gy++)
            for (int gx = 0; gx < W; gx++) {
                const short *s = src + ((long)(a * H + gy) * W + gx) * inner;
                float *o = dst + ((long)gy * W + gx) * c + a * per;
                /* objectness first: the decoder drops a cell under min_logit on
                 * that value alone, so the rest of it is not read */
                o[4] = (float)((long long)s[4] - zp) * scale;
                if (o[4] < e->yolo.min_logit)
                    continue;
                for (int i = 0; i < per; i++)
                    o[i] = (float)((long long)s[i] - zp) * scale;
            }
}

/* Infer on the NV12 frame already in the input tensor. */
static int infer(ipu_engine_t *e, rss_ivs_detect_result_t *result)
{
    result->count = 0;
    if (ipu_rt_invoke(&e->rt)) {
        HAL_LOG_WARN("IPU: invoke failed");
        return RSS_ERR;
    }
    hal_yolo_begin(&e->yolo);
    for (int k = 0; k < e->nheads; k++) {
        dequant_head(e, k);
        if (hal_yolo_decode_head(&e->yolo, e->head[k], e->gh[k], e->gw[k], e->na[k] * e->per))
            return RSS_ERR;
    }
    int n = hal_yolo_finish(&e->yolo);
    /* the frame is the model input stretched to the sub-stream's size */
    hal_yolo_emit(&e->yolo, n, (float)e->frame_w / e->in_w, (float)e->frame_h / e->in_h, 0.0f, 0.0f,
                  e->frame_w, e->frame_h, result);
    return RSS_OK;
}

void *hal_jzdl_create(const rss_ivs_jzdl_param_t *param)
{
    ipu_engine_t *e;
    const MI_IPU_TensorDesc *in;
    rss_ivs_jzdl_param_t mp;
    int port;

    if (!param || !param->model_path[0])
        return NULL;
    if (!hal_yolo_preprocess_ok(param, RSS_IVS_PREPROCESS_STRETCH))
        return NULL;

    e = calloc(1, sizeof(*e));
    if (!e)
        return NULL;
    e->src.fd = -1;
    e->rt.sys_external = 1; /* raptor's hal has MI_SYS up */
    e->frame_w = param->width;
    e->frame_h = param->height;

    if (ipu_rt_open(&e->rt, NULL, param->model_path, 0)) {
        HAL_LOG_ERR("IPU: refused the model %s (a model built for another SGS release?)",
                    param->model_path);
        goto fail;
    }
    in = &e->rt.desc.in[0];
    if (!e->rt.desc.n_in || in->fmt != MI_IPU_FMT_NV12) {
        HAL_LOG_ERR("IPU: %s wants an NV12 input", param->model_path);
        goto fail;
    }
    if (in->ndim < 3 || !in->dims[1] || !in->dims[2] || in->dims[2] % 2 || in->dims[1] % 2) {
        HAL_LOG_ERR("IPU: %s: input shape not usable", param->model_path);
        goto fail;
    }
    e->in_h = (int)in->dims[1];
    e->in_w = (int)in->dims[2];
    if (e->frame_w <= 0 || e->frame_h <= 0)
        e->frame_w = e->in_w, e->frame_h = e->in_h;

    e->nheads = (int)e->rt.desc.n_out;
    if (e->nheads < 1 || e->nheads > IPU_MAX_HEADS) {
        HAL_LOG_ERR("IPU: %s has %d heads, want 1..3", param->model_path, e->nheads);
        goto fail;
    }
    /* The class count is the model's: each head is [1, na, H, W, 5 + nc], so the
     * config's num_classes is only checked against it, never trusted. */
    if (e->rt.desc.out[0].ndim != 5 || e->rt.desc.out[0].dims[4] < 6) {
        HAL_LOG_ERR("IPU: head 0 of %s is not [1,na,H,W,5+nc]", param->model_path);
        goto fail;
    }
    mp = *param;
    mp.num_classes = (int)e->rt.desc.out[0].dims[4] - 5;
    if (mp.num_classes != param->num_classes)
        HAL_LOG_INFO("IPU: %s has %d classes, the config said %d; the model's count is used",
                     param->model_path, mp.num_classes, param->num_classes);
    if (hal_yolo_init(&e->yolo, &mp, e->in_w, e->in_h))
        goto fail;
    e->per = 5 + mp.num_classes;

    for (int k = 0; k < e->nheads; k++) {
        const MI_IPU_TensorDesc *d = &e->rt.desc.out[k];
        if (d->ndim != 5 || d->bytes == 0 || (int)d->dims[4] != e->per) {
            HAL_LOG_ERR("IPU: head %d is not [1,na,H,W,%d]", k, e->per);
            goto fail;
        }
        e->na[k] = (int)d->dims[1];
        e->gh[k] = (int)d->dims[2];
        e->gw[k] = (int)d->dims[3];
        /* dequant_head reads INT16 [na, H, W, inner >= per]; the decoder wants the
         * grid to be the input over a stride of 8, 16 or 32 */
        {
            long long cells = (long long)e->na[k] * e->gh[k] * e->gw[k];
            int stride = e->gw[k] > 0 ? e->in_w / e->gw[k] : 0;
            if (d->fmt != MI_IPU_FMT_INT16 || e->na[k] < 1 || e->na[k] > HAL_YOLO_MAX_ANCHORS ||
                e->gh[k] < 1 || e->gw[k] < 1 || (stride != 8 && stride != 16 && stride != 32) ||
                stride * e->gw[k] != e->in_w || stride * e->gh[k] != e->in_h ||
                d->bytes % (unsigned)(cells * 2) ||
                d->bytes / (unsigned)(cells * 2) < (unsigned)e->per) {
                HAL_LOG_ERR("IPU: head %d of %s is not a usable INT16 YOLO head", k,
                            param->model_path);
                goto fail;
            }
        }
        e->head[k] = malloc(sizeof(float) * (size_t)e->gh[k] * e->gw[k] * e->na[k] * e->per);
        if (!e->head[k])
            goto fail;
    }

    if (scl_src_load(&e->src))
        goto fail;
    port = scl_src_open(&e->src, -1, (unsigned)e->in_w, (unsigned)e->in_h, 1);
    if (port < 0) {
        HAL_LOG_ERR("IPU: no spare SCL output port at %dx%d", e->in_w, e->in_h);
        goto fail;
    }
    e->self_fed = 1;
    i6c_engine_port = port;
    e->last_frame_us = now_us();

    HAL_LOG_INFO(
        "IPU: ready (%s, %dx%d NV12 model, %d heads, %d classes, SCL port %d, frames %dx%d)",
        param->model_path, e->in_w, e->in_h, e->nheads, mp.num_classes, port, e->frame_w,
        e->frame_h);
    return e;

fail:
    engine_free(e);
    return NULL;
}

int hal_jzdl_detect(void *handle, const uint8_t *nv12_data, rss_ivs_detect_result_t *result)
{
    ipu_engine_t *e = handle;
    if (!e || !result)
        return RSS_ERR_INVAL;
    if (!nv12_data) {
        /* no frame given: the engine's own port, one frame, no interval */
        return hal_jzdl_detect_next(handle, 0, 1000, result) == RSS_ERR ? RSS_ERR : RSS_OK;
    }
    if (ipu_rt_load_nv12(&e->rt, nv12_data, (unsigned)e->in_w, (unsigned)e->in_h, 0))
        return RSS_ERR;
    return infer(e, result);
}

/*
 * hal_jzdl_detect_next -- infer on the next frame of the engine's own port.
 * interval_ms: at most one inference per interval (frames in between are
 * dropped unread, so the sensor rate never queues). timeout_ms: how long to
 * wait for a frame. Returns RSS_OK after an inference, 1 with no inference
 * (interval not due, or no frame in time), RSS_ERR on a failure.
 */
int hal_jzdl_detect_next(void *handle, int interval_ms, int timeout_ms,
                         rss_ivs_detect_result_t *result)
{
    ipu_engine_t *e = handle;
    scl_frame f;
    int r, ret = 1;

    if (!e || !e->self_fed || !result)
        return RSS_ERR_INVAL;
    result->count = 0;

    r = scl_src_get(&e->src, &f, timeout_ms);
    if (r < 0)
        return RSS_ERR; /* the port went away: raptor restarted or stopped it */
    if (r > 0) {
        /* frames stopped: fail, so the caller reopens the engine */
        if (now_us() - e->last_frame_us > IPU_STALL_US) {
            HAL_LOG_WARN("IPU: no frame for %d s", IPU_STALL_US / 1000000);
            return RSS_ERR;
        }
        return 1;
    }
    e->last_frame_us = now_us();

    if (interval_ms > 0) {
        /* paced from frame to frame, not from the end of the last inference, so
         * the rate holds; half a sensor frame early counts as due */
        int64_t now = now_us(), step = (int64_t)interval_ms * 1000;
        if (now < e->next_due_us - 20000) {
            scl_src_put(&e->src, &f);
            return 1;
        }
        if (now - e->next_due_us > step)
            e->next_due_us = now;
        e->next_due_us += step;
    }
    /* ipu_rt_load_nv12 copies a packed plane pair: the SCL frame must be one
     * (stride == width, UV right after Y), which the port at the model's size is */
    if (f.stride_y != (unsigned)e->in_w || f.uv != f.y + (size_t)e->in_w * e->in_h) {
        HAL_LOG_WARN("IPU: SCL frame is not packed (stride %u)", f.stride_y);
        ret = RSS_ERR;
        scl_src_put(&e->src, &f);
    } else {
        /* the frame is copied into the input tensor, so it goes back before the
         * inference: a frame held that long makes the port drop the next ones */
        int loaded = ipu_rt_load_nv12(&e->rt, f.y, (unsigned)e->in_w, (unsigned)e->in_h, 0);
        scl_src_put(&e->src, &f);
        ret = loaded == 0 && infer(e, result) == RSS_OK ? RSS_OK : RSS_ERR;
    }
    return ret;
}

void hal_jzdl_destroy(void *handle)
{
    engine_free(handle);
}

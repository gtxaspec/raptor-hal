/*
 * raptor_hal_nn.h -- neural network inference: tensors in, tensors out
 *
 * libraptor_hal_nn.a. No IMP or other vendor SDK: any process can link it
 * (rvd today through the hal_jzdl_* shim, an NN daemon next), and it builds
 * and runs on the host for tests.
 *
 *   rss_nn_t *nn = hal_nn_load("model.bin");          backend chosen by file
 *   hal_nn_inputs(nn, in, 1); hal_nn_outputs(nn, out, n);   shapes, types
 *   hal_nn_run(nn, (const void *[]){ rgb }, o);        o[i] -> output i
 *   hal_nn_free(nn);
 *
 * One hal_nn_run at a time per model; the caller serializes. Whether two
 * models may run concurrently is the backend's (hal_nn_backend() names it).
 *
 * Pre-processing (hal_nn_resize_*) and YOLO post-processing (hal_nn_yolo_*)
 * are separate steps, so a model that is not a detector needs neither.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#ifndef RAPTOR_HAL_NN_H
#define RAPTOR_HAL_NN_H

#include "raptor_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RSS_NN_MAX_RANK 4
#define RSS_NN_NAME_MAX 32

typedef enum {
    RSS_NN_U8 = 0,  /* real = scale * (code - zero_point) */
    RSS_NN_F32 = 1, /* scale 1, zero_point 0 */
} rss_nn_dtype_t;

typedef struct {
    char name[RSS_NN_NAME_MAX];
    rss_nn_dtype_t dtype;
    int rank;
    int dims[RSS_NN_MAX_RANK]; /* HWC (rank 3); an image input is H x W x 3, RGB */
    float scale;
    int zero_point;
    size_t bytes;
} rss_nn_tensor_t;

typedef struct rss_nn rss_nn_t;

/* Load a model file; the first backend that recognizes it takes it. NULL,
 * logged, if none does or the file is invalid. */
rss_nn_t *hal_nn_load(const char *path);
void hal_nn_free(rss_nn_t *nn);

/* The backend running this model ("ojzdl", ...). */
const char *hal_nn_backend(const rss_nn_t *nn);

/* Fill up to max descriptions; return how many the model has. */
int hal_nn_inputs(const rss_nn_t *nn, rss_nn_tensor_t *t, int max);
int hal_nn_outputs(const rss_nn_t *nn, rss_nn_tensor_t *t, int max);

/* The anchors the model itself names for its heads at this stride (3 w, h
 * pairs, input pixels), e.g. onna's graph; RSS_OK if it names them, else
 * RSS_ERR (the caller's or YOLOv5's then apply). */
int hal_nn_anchors(const rss_nn_t *nn, int stride, float wh[6]);

/* The ISP may have restarted (its owner, e.g. rvd, restarted): re-apply what
 * the backend needs around it. onna on the T41 runs NN work on core 0 and
 * keeps the ISP firmware thread (isp_fw_process) there too: NN work next to
 * the ISP firmware's MXU3 code on core 1 can deadlock both cores (watchdog
 * reset), and an ISP restart starts a new, unpinned isp_fw_process. Cheap (a
 * /proc scan): call it whenever the frame source (re)appears and every few
 * seconds. A no-op for backends that need nothing. */
void hal_nn_isp_check(rss_nn_t *nn);

/* Run once. in[i]: input i's bytes. On RSS_OK, out[i] points at output i,
 * owned by the model and valid until the next hal_nn_run or hal_nn_free. */
int hal_nn_run(rss_nn_t *nn, const void *const *in, const void **out);

/* NV12 frame -> RGB model input, bilinear stretch (jzdl::resize exactly for
 * the 640x360 -> 416x320 / 320x416 sizes raptor uses). */
typedef struct rss_nn_resize rss_nn_resize_t;
rss_nn_resize_t *hal_nn_resize_create(int src_w, int src_h, int dst_w, int dst_h);
int hal_nn_resize_nv12(rss_nn_resize_t *r, const uint8_t *nv12, uint8_t *rgb);
void hal_nn_resize_free(rss_nn_resize_t *r);

/* YOLOv5-style anchor heads (the #26 decode). Thresholds, anchors and class
 * count come from param (the [motion] keys). create() checks the model's
 * heads against them once: F32, HWC, c = 3 x (5 + classes), strides 8/16/32
 * of the input, in any order; NULL, logged, if they don't fit. decode()
 * takes the heads' data in that order (hal_nn_run's out[]) and scales the
 * boxes from the model input to frame_w x frame_h as a stretch. */
typedef struct rss_nn_yolo rss_nn_yolo_t;
rss_nn_yolo_t *hal_nn_yolo_create(const rss_ivs_jzdl_param_t *param, const rss_nn_tensor_t *input,
                                  const rss_nn_tensor_t *heads, int nheads);
int hal_nn_yolo_decode(rss_nn_yolo_t *y, const void *const *data, int frame_w, int frame_h,
                       rss_ivs_detect_result_t *result);
void hal_nn_yolo_free(rss_nn_yolo_t *y);

#ifdef __cplusplus
}
#endif

#endif /* RAPTOR_HAL_NN_H */

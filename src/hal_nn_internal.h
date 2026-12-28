/*
 * hal_nn_internal.h -- the backend vtable behind raptor_hal_nn.h
 *
 * A backend recognizes a model file at load, describes its tensors there,
 * and runs it. Adding one is a hal_nn_backend_t in hal_nn.c's list; the
 * public API does not change.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_NN_INTERNAL_H
#define HAL_NN_INTERNAL_H

#include "raptor_hal_nn.h"
#include "hal_log.h"

#define HAL_NN_MAX_IO 8 /* inputs or outputs per model: YOLO has 3 heads */

struct rss_nn {
    const struct hal_nn_backend *be;
    void *ctx;
    int nin, nout;
    rss_nn_tensor_t in[HAL_NN_MAX_IO], out[HAL_NN_MAX_IO];
};

typedef struct hal_nn_backend {
    const char *name;
    /* nn arrives zeroed. RSS_OK: the model is this backend's, nn->ctx and
     * the tensors are set. RSS_ERR: not loaded; the backend freed what it
     * allocated and logged why. Whatever it left in nn is cleared before
     * the next backend tries. */
    int (*load)(struct rss_nn *nn, const char *path);
    /* out[i] -> output i, owned by ctx until the next run or free */
    int (*run)(void *ctx, const void *const *in, const void **out);
    void (*free)(void *ctx);
    /* optional: anchors the model names for this stride, RSS_OK if it does */
    int (*anchors)(void *ctx, int stride, float wh[6]);
    /* optional: re-apply what the backend needs around a (restarted) ISP */
    void (*isp_check)(void *ctx);
} hal_nn_backend_t;

#ifdef HAL_NN_OJZDL
extern const hal_nn_backend_t hal_nn_ojzdl;
#endif
#ifdef HAL_NN_ONNA
extern const hal_nn_backend_t hal_nn_onna;
#endif

/* name + shape helper for backends */
void hal_nn_tensor_set(rss_nn_tensor_t *t, const char *name, rss_nn_dtype_t dtype, int h, int w,
                       int c);

#endif /* HAL_NN_INTERNAL_H */

/*
 * hal_nn_ojzdl.c -- the ojzdl backend: JZDL v4/v5 models (libjzdl format),
 * output bit-identical to libjzdl (src/ojzdl/)
 *
 * Input: one RGB image, in_h x in_w x 3 (ojzdl subtracts 128 itself).
 * Outputs: one F32 tensor per head of the model's output pack (layer type
 * 76: every head flattened HWC, then h, w, c per head and the head count),
 * in pack order, as views into ojzdl's output blob. ojzdl knows the pack
 * only after a forward, so load runs one on a mid-grey frame.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "hal_nn_internal.h"
#include "ojzdl/ojzdl.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    ojzdl_net *net;
    int nheads;
    size_t out_len;            /* packed output values, trailer included */
    size_t off[HAL_NN_MAX_IO]; /* head k's first value in the pack */
} ojzdl_ctx_t;

/* a trailer value as an int (as hal_ivs_yolo.c: compared as a float first,
 * so NaN or 1e30 never reach the cast) */
static int trailer_int(float v, int *i)
{
    if (!(v >= 1.0f && v <= 65536.0f))
        return -1;
    *i = (int)v;
    return (float)*i == v ? 0 : -1;
}

/* the pack's heads into nn->out[] and c->off[] */
static int parse_pack(struct rss_nn *nn, ojzdl_ctx_t *c, const float *p, size_t n)
{
    size_t t, sum = 0;
    int nh;

    if (n < 4 || trailer_int(p[n - 1], &nh) || nh > HAL_NN_MAX_IO || n < 3 * (size_t)nh + 1)
        return -1;
    t = n - 1 - 3 * (size_t)nh;
    for (int k = 0; k < nh; k++) {
        int gh, gw, ch;
        char name[8];

        if (trailer_int(p[t + 3 * k], &gh) || trailer_int(p[t + 3 * k + 1], &gw) ||
            trailer_int(p[t + 3 * k + 2], &ch))
            return -1;
        snprintf(name, sizeof(name), "head%d", k);
        hal_nn_tensor_set(&nn->out[k], name, RSS_NN_F32, gh, gw, ch);
        c->off[k] = sum;
        sum += (size_t)gh * gw * ch;
    }
    if (sum != t)
        return -1;
    nn->nout = c->nheads = nh;
    c->out_len = n;
    return 0;
}

static void be_free(void *ctx)
{
    ojzdl_ctx_t *c = ctx;

    if (!c)
        return;
    ojzdl_free(c->net);
    free(c);
}

static int be_load(struct rss_nn *nn, const char *path)
{
    const char *err = NULL;
    ojzdl_ctx_t *c = calloc(1, sizeof(*c));
    uint8_t *grey;
    const float *out;
    size_t n = 0, ilen;
    int h, w, ch;

    if (!c)
        return RSS_ERR;
    c->net = ojzdl_load_file(path, &err);
    if (!c->net) {
        HAL_LOG_ERR("NN: %s: not a JZDL model (%s)", path, err ? err : "?");
        be_free(c);
        return RSS_ERR;
    }
    h = ojzdl_in_h(c->net);
    w = ojzdl_in_w(c->net);
    ch = ojzdl_in_c(c->net);
    if (h < 2 || w < 2 || ch != 3) {
        HAL_LOG_ERR("NN: %s: model input %dx%dx%d, want an RGB image", path, w, h, ch);
        be_free(c);
        return RSS_ERR;
    }
    hal_nn_tensor_set(&nn->in[0], "image", RSS_NN_U8, h, w, ch);
    nn->nin = 1;

    ilen = (size_t)h * w * ch;
    grey = malloc(ilen);
    if (!grey) {
        be_free(c);
        return RSS_ERR;
    }
    memset(grey, 128, ilen);
    out =
        !ojzdl_input_rgb(c->net, grey) && !ojzdl_forward(c->net) ? ojzdl_output(c->net, &n) : NULL;
    free(grey);
    if (!out || parse_pack(nn, c, out, n)) {
        HAL_LOG_ERR("NN: %s: output is not a JZDL head pack (%zu values)", path, n);
        be_free(c);
        return RSS_ERR;
    }
    nn->ctx = c;
    return RSS_OK;
}

static int be_run(void *ctx, const void *const *in, const void **out)
{
    ojzdl_ctx_t *c = ctx;
    const float *p;
    size_t n = 0;

    if (ojzdl_input_rgb(c->net, in[0]) || ojzdl_forward(c->net))
        return RSS_ERR;
    p = ojzdl_output(c->net, &n);
    if (!p || n != c->out_len) /* the pack's layout is fixed by the model */
        return RSS_ERR;
    for (int k = 0; k < c->nheads; k++)
        out[k] = p + c->off[k];
    return RSS_OK;
}

const hal_nn_backend_t hal_nn_ojzdl = {
    .name = "ojzdl",
    .load = be_load,
    .run = be_run,
    .free = be_free,
};

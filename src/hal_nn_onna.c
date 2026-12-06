/*
 * hal_nn_onna.c -- the onna backend: venus .bin models of the QSUM kind on the
 * T41 NNA (src/onna/), no venus/Magik libraries, no nmem, no L2 split change
 *
 * Output byte-identical to venus on the camera. The model is the .bin; an
 * onnaq text graph next to it (model.qgraph for model.bin, else
 * model.bin.qgraph) is optional: without one onnaq reads the .bin's own op list.
 *
 * Input: one RGB image, in_h x in_w x 3 (a 4-channel model gets alpha 0 from
 * onnaq). Outputs: the graph's outputs in order, F32 HWC, as onnaq's tensors.
 * onnaq sets their shapes only in a run, so load runs one on a mid-grey frame.
 * hal_nn_anchors gives the graph's anchors line, else YOLOv5's for 8/16/32.
 *
 * The NN instructions run only on core 0: onnaq_run pins its calling thread
 * to core 0 for good, and load pins the ISP firmware thread (isp_fw_process)
 * there too; without that, NN work on core 0 next to the ISP firmware's MXU3
 * code on core 1 can deadlock both cores (watchdog reset). An ISP restart (its
 * owner restarted) starts a new, unpinned isp_fw_process: hal_nn_isp_check
 * pins it again. The runtime keeps one model per process: a second load is
 * refused while one is loaded.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#define _GNU_SOURCE
#include "hal_nn_internal.h"
#include "onna/onnaq.h"
#ifdef ONNA_MXU3
#include "onna/be_mxu3.h"
#endif

#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int in_use; /* onnaq holds one model per process */

static int pin_cpu0(cpu_set_t *old)
{
    cpu_set_t cs;

    if (old && sched_getaffinity(0, sizeof(*old), old))
        return -1;
    CPU_ZERO(&cs);
    CPU_SET(0, &cs);
    return sched_setaffinity(0, sizeof(cs), &cs);
}

/* model.bin -> model.qgraph, else model.bin.qgraph, else "" (no graph file: onnaq builds the
 * graph from the .bin's own op list) */
static int graph_path(const char *model, char *out, size_t n)
{
    size_t l = strlen(model);

    if (l > 4 && !strcmp(model + l - 4, ".bin")) {
        if ((size_t)snprintf(out, n, "%.*s.qgraph", (int)(l - 4), model) < n && !access(out, R_OK))
            return 0;
    }
    if ((size_t)snprintf(out, n, "%s.qgraph", model) >= n)
        return -1;
    if (access(out, R_OK))
        out[0] = 0;
    return 0;
}

static void be_free(void *ctx)
{
    (void)ctx;
    onnaq_close();
    in_use = 0;
}

static int be_load(struct rss_nn *nn, const char *path)
{
    char gpath[300];
    cpu_set_t old;
    uint8_t *grey;
    int rc, w, h, restore;

    if (in_use) {
        HAL_LOG_ERR("NN: %s: onna runs one model at a time", path);
        return RSS_ERR;
    }
    if (graph_path(path, gpath, sizeof(gpath))) {
        HAL_LOG_ERR("NN: %s: path too long", path);
        return RSS_ERR;
    }
    /* every runtime call on core 0: open, and the warm-up run below (onnaq_run pins
     * its caller for good; this thread is the loader, not the inference thread, so
     * its affinity is restored after) */
    restore = !pin_cpu0(&old);
#ifdef ONNA_MXU3
    rc = onnaq_open(path, gpath[0] ? gpath : NULL, 1);
#else /* host test build: the same network on the CPU */
    rc = onnaq_open(path, gpath[0] ? gpath : NULL, 0);
#endif
    if (!rc) {
        onnaq_input_size(&w, &h);
        grey = malloc((size_t)w * h * 3);
        if (grey) {
            memset(grey, 128, (size_t)w * h * 3);
            rc = onnaq_run(grey); /* sets the output shapes */
            free(grey);
        } else {
            rc = -1;
        }
        if (rc)
            onnaq_close();
    }
    if (restore)
        sched_setaffinity(0, sizeof(old), &old);
    if (rc) {
        HAL_LOG_ERR("NN: %s + %s: not an onna model (%s)", path,
                    gpath[0] ? gpath : "(graph from the .bin)", onnaq_error());
        return RSS_ERR;
    }
    in_use = 1;
    hal_nn_tensor_set(&nn->in[0], "image", RSS_NN_U8, h, w, 3);
    nn->nin = 1;
    nn->nout = onnaq_num_heads();
    if (nn->nout < 1 || nn->nout > HAL_NN_MAX_IO) {
        HAL_LOG_ERR("NN: %s: %d outputs (1..%d supported)", path, nn->nout, HAL_NN_MAX_IO);
        be_free(NULL);
        return RSS_ERR;
    }
    for (int k = 0; k < nn->nout; k++) {
        int gh = 0, gw = 0, ch = 0;
        char name[8];

        onnaq_head(k, &gh, &gw, &ch); /* set by the warm-up run */
        snprintf(name, sizeof(name), "head%d", k);
        hal_nn_tensor_set(&nn->out[k], name, RSS_NN_F32, gh, gw, ch);
    }
    nn->ctx = NULL; /* the runtime's state is file-scope (one model) */
    return RSS_OK;
}

static int be_run(void *ctx, const void *const *in, const void **out)
{
    int n = onnaq_num_heads();

    (void)ctx;
    if (onnaq_run(in[0])) {
        HAL_LOG_ERR("NN: onna run failed: %s", onnaq_error());
        return RSS_ERR;
    }
    for (int k = 0; k < n; k++) {
        int gh, gw, ch;

        if (!(out[k] = onnaq_head(k, &gh, &gw, &ch)))
            return RSS_ERR;
    }
    return RSS_OK;
}

static void be_isp_check(void *ctx)
{
    (void)ctx;
#ifdef ONNA_MXU3
    nna_pin_isp_cpu0();
#endif
}

static int be_anchors(void *ctx, int stride, float wh[6])
{
    (void)ctx;
    return onnaq_anchors(stride, wh) ? RSS_ERR : RSS_OK;
}

const hal_nn_backend_t hal_nn_onna = {
    .name = "onna",
    .load = be_load,
    .run = be_run,
    .free = be_free,
    .anchors = be_anchors,
    .isp_check = be_isp_check,
};

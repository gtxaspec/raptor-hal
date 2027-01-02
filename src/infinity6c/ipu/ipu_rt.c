/* ipu_rt.c - MI_IPU runtime wrapper; see ipu_rt.h.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ipu_rt.h"
#include "hal_log.h"

/* More than any model needs. The driver hangs the process for good on some
 * larger sizes (0xffffffff). */
#define WORK_BUF_MAX (64u << 20)

/* The lib calls this to pull model bytes; ctx is the path passed to
 * CreateDevice/CreateCHN (measured on Infinity6C). The Infinity6C
 * runtime never reads the firmware through it. */
static int read_cb(void *data, int offset, int size, char *ctx)
{
    if (!size)
        return 0; /* nothing to read (no firmware) */
    if (size < 0 || !ctx || !*ctx)
        return -1;
    FILE *f = fopen(ctx, "rb");
    if (!f)
        return -1;
    if (fseek(f, offset, SEEK_SET)) {
        fclose(f);
        return -1;
    }
    size_t n = fread(data, 1, (size_t)size, f);
    fclose(f);
    return n == (size_t)size ? 0 : -1;
}

/* libmi_ipu.so resolves against the rest of the MI stack, which goes first and
 * into the global scope (the order raptor-hal's loader uses). */
static const char *const lib_name[] = {"libcam_os_wrapper.so", "libcam_fs_wrapper.so",
                                       "libmi_common.so", "libmi_sys.so", "libmi_ipu.so"};
enum { LIB_SYS = 3, LIB_IPU = 4, N_LIB = 5 };

/* A library that is in stays: each unload loses the descriptors it holds on
 * /dev/mi_sys or /dev/mi_ipu, and the next load opens new ones. */
static void *lib[N_LIB];

static int open_libs(void)
{
    for (int i = 0; i < N_LIB; i++) {
        if (!lib[i])
            lib[i] = dlopen(lib_name[i], RTLD_NOW | RTLD_GLOBAL);
        if (!lib[i]) {
            HAL_LOG_ERR("ipu: dlopen %s: %s", lib_name[i], dlerror());
            return -1;
        }
    }
    return 0;
}

#define SYM(n)                                                                                     \
    do {                                                                                           \
        rt->n = (fn_MI_IPU_##n)dlsym(lib[LIB_IPU], "MI_IPU_" #n);                                  \
        if (!rt->n) {                                                                              \
            HAL_LOG_ERR("ipu: dlsym MI_IPU_" #n ": %s", dlerror());                                \
            return -1;                                                                             \
        }                                                                                          \
    } while (0)

static int load_libs(ipu_rt *rt)
{
    if (open_libs())
        return -1;
    SYM(CreateDevice);
    SYM(DestroyDevice);
    SYM(CreateCHN);
    SYM(DestroyCHN);
    SYM(GetInOutTensorDesc);
    SYM(GetInputTensors);
    SYM(PutInputTensors);
    SYM(GetOutputTensors);
    SYM(PutOutputTensors);
    SYM(Invoke);
    rt->SysInit = (fn_MI_SYS_Init)dlsym(lib[LIB_SYS], "MI_SYS_Init");
    rt->SysExit = (fn_MI_SYS_Exit)dlsym(lib[LIB_SYS], "MI_SYS_Exit");
    if (!rt->SysInit || !rt->SysExit) {
        HAL_LOG_ERR("ipu: dlsym MI_SYS_Init/Exit");
        return -1;
    }
    *(void **)&rt->FlushInvCache = dlsym(lib[LIB_SYS], "MI_SYS_FlushInvCache");
    if (!rt->FlushInvCache) {
        HAL_LOG_ERR("ipu: dlsym MI_SYS_FlushInvCache");
        return -1;
    }
    return 0;
}

/* One channel on the model, with one input and one output buffer. */
static int chn_open(ipu_rt *rt)
{
    MI_IPU_ChnAttr ca;
    int r;

    memset(&ca, 0, sizeof ca);
    ca.out_depth = 1;
    ca.in_depth = 1;
    ca.batch_max = 1;
    if ((r = rt->CreateCHN(&rt->chn, &ca, read_cb, rt->model))) {
        /* 54: "Model version doesn't match this platform"; 4: out of media memory */
        HAL_LOG_ERR("ipu: CreateCHN(%s) = %d", rt->model, r);
        return -1;
    }
    rt->chn_ok = 1;

    if ((r = rt->GetInOutTensorDesc(rt->chn, &rt->desc))) {
        HAL_LOG_ERR("ipu: GetInOutTensorDesc = %d", r);
        return -1;
    }
    if (rt->desc.n_in > MI_IPU_MAX_TENSORS || rt->desc.n_out > MI_IPU_MAX_TENSORS) {
        HAL_LOG_ERR("ipu: %u inputs, %u outputs", rt->desc.n_in, rt->desc.n_out);
        return -1;
    }
    if ((r = rt->GetInputTensors(rt->chn, &rt->in))) {
        HAL_LOG_ERR("ipu: GetInputTensors = %d", r);
        return -1;
    }
    rt->in_ok = 1;
    if ((r = rt->GetOutputTensors(rt->chn, &rt->out))) {
        HAL_LOG_ERR("ipu: GetOutputTensors = %d", r);
        return -1;
    }
    rt->out_ok = 1;
    return 0;
}

static void chn_close(ipu_rt *rt)
{
    if (rt->in_ok)
        rt->PutInputTensors(rt->chn, &rt->in);
    if (rt->out_ok)
        rt->PutOutputTensors(rt->chn, &rt->out);
    if (rt->chn_ok)
        rt->DestroyCHN(rt->chn);
    rt->in_ok = rt->out_ok = rt->chn_ok = 0;
}

int ipu_rt_open(ipu_rt *rt, const char *model)
{
    static char no_fw[1]; /* "" in writable memory: the lib gets a char * */
    unsigned int work_buf = 0;
    int r;

    memset(rt, 0, sizeof *rt);
    if (load_libs(rt)) {
        ipu_rt_close(rt);
        return -1;
    }

    if ((r = rt->SysInit(0))) {
        HAL_LOG_ERR("ipu: MI_SYS_Init = %d", r);
        ipu_rt_close(rt);
        return -1;
    }
    rt->sys_ok = 1;

    /* The model's variable buffer sets DevAttr.work_buf_bytes: too small and
     * Invoke fails (9), too big and it holds MMA for nothing. On drop 1230
     * GetOfflineModeStaticInfo(readFn, path, info) reads the model header and
     * fills a 92-byte info; word 0 is the variable buffer (0x196000 for the
     * test model), word 1 the model size. */
    int (*static_info)(MI_IPU_ReadFn, char *, unsigned int *);
    unsigned int info[64];

    *(void **)&static_info = dlsym(lib[LIB_IPU], "MI_IPU_GetOfflineModeStaticInfo");
    memset(info, 0, sizeof info);
    if (static_info && !static_info(read_cb, (char *)model, info))
        work_buf = info[0];
    if (work_buf > WORK_BUF_MAX) {
        HAL_LOG_ERR("ipu: %s asks for a working buffer of %u bytes", model, work_buf);
        ipu_rt_close(rt);
        return -1;
    }

    MI_IPU_DevAttr dev;
    memset(&dev, 0, sizeof dev);
    dev.work_buf_bytes = work_buf ? work_buf : 4u << 20;
    dev.yuv_w_align = 2;
    dev.yuv_h_align = 2;
    dev.rgb_w_align = 1;
    /* No firmware file: the Infinity6C runtime never reads it. An empty path
     * and size 0 is what it gets for an empty file. */
    if ((r = rt->CreateDevice(&dev, read_cb, no_fw, 0))) {
        HAL_LOG_ERR("ipu: CreateDevice = %d", r);
        ipu_rt_close(rt);
        return -1;
    }
    rt->dev_ok = 1;
    rt->model = strdup(model);
    if (!rt->model || chn_open(rt)) {
        ipu_rt_close(rt);
        return -1;
    }
    return 0;
}

/* The runtime does no cache maintenance: write the input back before Invoke,
 * drop the outputs' lines after it. */
int ipu_rt_invoke(ipu_rt *rt)
{
    int r;

    for (unsigned i = 0; i < rt->desc.n_in; i++)
        if (rt->in.tensors[i].virt[0])
            rt->FlushInvCache(rt->in.tensors[i].virt[0], rt->desc.in[i].bytes);
    if ((r = rt->Invoke(rt->chn, &rt->in, &rt->out))) {
        HAL_LOG_ERR("ipu: Invoke = %d", r);
        return -1;
    }
    for (unsigned i = 0; i < rt->desc.n_out; i++)
        if (rt->out.tensors[i].virt[0])
            rt->FlushInvCache(rt->out.tensors[i].virt[0], rt->desc.out[i].bytes);
    return 0;
}

void ipu_rt_close(ipu_rt *rt)
{
    chn_close(rt);
    if (rt->dev_ok)
        rt->DestroyDevice();
    if (rt->sys_ok)
        rt->SysExit(0);
    rt->in_ok = rt->out_ok = rt->chn_ok = rt->dev_ok = rt->sys_ok = 0;
    free(rt->model);
    rt->model = NULL;
}

static unsigned int align_up(unsigned int v, unsigned int a)
{
    return a > 1 ? (v + a - 1) / a * a : v;
}

int ipu_rt_nv12_layout(const MI_IPU_TensorDesc *d, unsigned int w, unsigned int h,
                       unsigned int *stride, unsigned int *rows)
{
    if (d->w_align > MI_IPU_MAX_ALIGN || d->h_align > MI_IPU_MAX_ALIGN)
        return -1;
    *stride = align_up(w, d->w_align);
    *rows = align_up(h, d->h_align);
    return (unsigned long long)*stride * *rows * 3 / 2 <= d->bytes ? 0 : -1;
}

int ipu_rt_load_nv12(ipu_rt *rt, const unsigned char *nv12, unsigned int w, unsigned int h)
{
    const MI_IPU_TensorDesc *d = &rt->desc.in[0];
    unsigned char *dst = rt->in.tensors[0].virt[0];
    const unsigned char *suv = nv12 + (size_t)w * h;
    unsigned int stride, rows;
    unsigned char *duv;

    if (!rt->desc.n_in || !dst || ipu_rt_nv12_layout(d, w, h, &stride, &rows))
        return -1;
    duv = dst + (size_t)stride * rows;
    if (stride != w || rows != h) { /* the padding: black */
        memset(dst, 0, (size_t)stride * rows);
        memset(duv, 128, (size_t)stride * (rows / 2));
    }
    for (unsigned y = 0; y < h; y++)
        memcpy(dst + (size_t)y * stride, nv12 + (size_t)y * w, w);
    for (unsigned y = 0; y < h / 2; y++)
        memcpy(duv + (size_t)y * stride, suv + (size_t)y * w, w);
    return 0;
}

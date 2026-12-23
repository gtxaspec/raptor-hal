/* ipu_rt.h - a thin MI_IPU runtime wrapper for Infinity6C (dlopen, one channel).
 *
 * Wraps the bring-up flow: the MI deps in global scope,
 * MI_SYS_Init(0), CreateDevice, CreateCHN(model),
 * GetInOutTensorDesc, GetInputTensors / GetOutputTensors once, then Invoke per
 * frame.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */
#ifndef IPU_RT_H
#define IPU_RT_H

#include "mi_ipu.h"

typedef struct {
    void *h_ipu, *h_sys;
    void *h_dep[4];
    int n_dep;
    fn_MI_IPU_CreateDevice CreateDevice;
    fn_MI_IPU_DestroyDevice DestroyDevice;
    fn_MI_IPU_CreateCHN CreateCHN;
    fn_MI_IPU_DestroyCHN DestroyCHN;
    fn_MI_IPU_GetInOutTensorDesc GetInOutTensorDesc;
    fn_MI_IPU_GetInputTensors GetInputTensors;
    fn_MI_IPU_PutInputTensors PutInputTensors;
    fn_MI_IPU_GetOutputTensors GetOutputTensors;
    fn_MI_IPU_PutOutputTensors PutOutputTensors;
    fn_MI_IPU_Invoke Invoke;
    fn_MI_SYS_Init SysInit;
    fn_MI_SYS_Exit SysExit;
    int (*FlushInvCache)(void *va, unsigned int size); /* 2 args on 1230 */

    char *model; /* own copy, for CreateCHN's read callback */
    unsigned int chn;
    MI_IPU_TensorDescSet desc; /* ~43 KB: keep the struct off the stack */
    MI_IPU_TensorVector in, out;
    int sys_ok, dev_ok, chn_ok, in_ok, out_ok;
} ipu_rt;

/* 0, or -1 with the reason logged and everything it opened closed again. */
int ipu_rt_open(ipu_rt *rt, const char *model);
int ipu_rt_invoke(ipu_rt *rt);
void ipu_rt_close(ipu_rt *rt);

/* How a w x h NV12 image lies in the tensor: the luma's row stride and its rows,
 * both padded to the tensor's alignment, the chroma after them. -1 when that is
 * more than the tensor's buffer. */
int ipu_rt_nv12_layout(const MI_IPU_TensorDesc *d, unsigned int w, unsigned int h,
                       unsigned int *stride, unsigned int *rows);

/* Copy a packed NV12 frame (w x h, Y then interleaved UV) into input tensor 0,
 * in that layout. */
int ipu_rt_load_nv12(ipu_rt *rt, const unsigned char *nv12, unsigned int w, unsigned int h);

#endif

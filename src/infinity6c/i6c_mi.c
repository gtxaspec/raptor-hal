/*
 * i6c_mi.c -- the table-driven loader behind i6c_mi.h. Each module is
 * described by a constant list of the libraries to open, in order, and a
 * constant list of its entry points; one routine walks both.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include <dlfcn.h>

#include "i6c_mi.h"

/*
 * A dlsym result is stored into a function-pointer member by copying its
 * bytes. POSIX requires a function pointer to fit in a void * and convert
 * through it unchanged; make sure the sizes agree on this target.
 */
_Static_assert(sizeof(void *) == sizeof(int (*)(void)), "function and data pointers differ");

/* One library a module opens. */
typedef struct {
    const char *path;
    size_t handle;    /* offset of the void * member that holds the handle */
    bool optional;    /* failure to open is a warning, not an error */
    const char *note; /* extra line logged when it will not open, or NULL */
} i6c_lib_desc;

/* One entry point: its symbol, the member it fills, whether it must exist. */
typedef struct {
    const char *symbol;
    size_t slot; /* offset of the function-pointer member */
    bool required;
} i6c_sym_desc;

/*
 * A module: its name for log lines, its libraries in the order they are
 * opened, and its entry points. Entry points are looked up in the last
 * library of the list (the member `lib`).
 */
typedef struct {
    const char *name;
    const i6c_lib_desc *libs;
    size_t nlibs;
    const i6c_sym_desc *syms;
    size_t nsyms;
    size_t api_size;
} i6c_module_desc;

#define LEN(a) (sizeof(a) / sizeof((a)[0]))

#define REQ(type, member, symbol) {(symbol), offsetof(type, member), true}
#define OPT(type, member, symbol) {(symbol), offsetof(type, member), false}

#define MODULE(name_, type, libs_, syms_)                                                          \
    {                                                                                              \
        .name = (name_),                                                                           \
        .libs = (libs_),                                                                           \
        .nlibs = LEN(libs_),                                                                       \
        .syms = (syms_),                                                                           \
        .nsyms = LEN(syms_),                                                                       \
        .api_size = sizeof(type),                                                                  \
    }

static void **handle_at(void *api, size_t offset)
{
    return (void **)((char *)api + offset);
}

void *i6c_mi_sym(const char *module, void *lib, const char *symbol)
{
    void *fn = dlsym(lib, symbol);

    if (!fn)
        HAL_LOG_ERR("infinity6c: %s: symbol %s not found", module, symbol);
    return fn;
}

static void module_unload(const i6c_module_desc *mod, void *api)
{
    if (!api)
        return;

    for (size_t i = mod->nlibs; i-- > 0;) {
        void **handle = handle_at(api, mod->libs[i].handle);

        if (*handle)
            dlclose(*handle);
    }
    memset(api, 0, mod->api_size);
}

static int module_load(const i6c_module_desc *mod, void *api)
{
    for (size_t i = 0; i < mod->nlibs; i++) {
        const i6c_lib_desc *ld = &mod->libs[i];
        void *handle = dlopen(ld->path, RTLD_LAZY | RTLD_GLOBAL);

        if (!handle) {
            const char *err = dlerror();

            if (!err)
                err = "unknown error";
            if (ld->optional) {
                HAL_LOG_WARN("infinity6c: %s: cannot open %s: %s", mod->name, ld->path, err);
                if (ld->note)
                    HAL_LOG_WARN("infinity6c: %s: %s", mod->name, ld->note);
                continue;
            }
            HAL_LOG_ERR("infinity6c: %s: cannot open %s: %s", mod->name, ld->path, err);
            if (ld->note)
                HAL_LOG_ERR("infinity6c: %s: %s", mod->name, ld->note);
            module_unload(mod, api);
            return RSS_ERR_NOENT;
        }
        *handle_at(api, ld->handle) = handle;
    }

    void *lib = *handle_at(api, mod->libs[mod->nlibs - 1].handle);

    for (size_t i = 0; i < mod->nsyms; i++) {
        const i6c_sym_desc *sd = &mod->syms[i];
        /* A missing optional entry point is normal: no log line, left NULL. */
        void *fn = sd->required ? i6c_mi_sym(mod->name, lib, sd->symbol) : dlsym(lib, sd->symbol);

        if (!fn && sd->required) {
            module_unload(mod, api);
            return RSS_ERR_NOTSUP;
        }
        memcpy((char *)api + sd->slot, &fn, sizeof(fn));
    }
    return RSS_OK;
}

/*
 * SYS. No MI library names another as a dependency, so a symbol one of them
 * takes from another resolves only if the library that defines it is already
 * loaded with RTLD_GLOBAL. The OS wrapper provides the CamOs primitives every
 * MI library calls; libmi_common.so provides _MI_PRINT_GetDebugLevel, which the
 * AI, VENC and RGN libraries call before they print. Under musl such a symbol
 * left unresolved does not fail at load time: the process dies at the first
 * call. Hence both are opened first, here, before any MI library.
 */
static const i6c_lib_desc sys_libs[] = {
    {"libcam_os_wrapper.so", offsetof(i6c_sys_api, lib_cam_os), false,
     "MI 3.0 needs libcam_os_wrapper.so: the MI libraries leave the CamOs primitives undefined"},
    {"libmi_common.so", offsetof(i6c_sys_api, lib_mi_common), true,
     "without libmi_common.so an MI library that logs will crash instead of printing"},
    {"libmi_sys.so", offsetof(i6c_sys_api, lib), false, NULL},
};

static const i6c_sym_desc sys_syms[] = {
    REQ(i6c_sys_api, init, "MI_SYS_Init"),
    REQ(i6c_sys_api, exit, "MI_SYS_Exit"),
    REQ(i6c_sys_api, get_version, "MI_SYS_GetVersion"),
    REQ(i6c_sys_api, bind_ext, "MI_SYS_BindChnPort2"),
    REQ(i6c_sys_api, unbind, "MI_SYS_UnBindChnPort"),
    REQ(i6c_sys_api, config_pool, "MI_SYS_ConfigPrivateMMAPool"),
    REQ(i6c_sys_api, set_output_depth, "MI_SYS_SetChnOutputPortDepth"),
    OPT(i6c_sys_api, get_cur_pts, "MI_SYS_GetCurPts"),
    OPT(i6c_sys_api, init_pts_base, "MI_SYS_InitPtsBase"),
    OPT(i6c_sys_api, sync_pts, "MI_SYS_SyncPts"),
};

static const i6c_lib_desc snr_libs[] = {
    {"libmi_sensor.so", offsetof(i6c_snr_api, lib), false, NULL},
};

static const i6c_sym_desc snr_syms[] = {
    REQ(i6c_snr_api, enable, "MI_SNR_Enable"),
    REQ(i6c_snr_api, disable, "MI_SNR_Disable"),
    REQ(i6c_snr_api, query_res_count, "MI_SNR_QueryResCount"),
    REQ(i6c_snr_api, get_res, "MI_SNR_GetRes"),
    REQ(i6c_snr_api, set_res, "MI_SNR_SetRes"),
    REQ(i6c_snr_api, get_cur_res, "MI_SNR_GetCurRes"),
    REQ(i6c_snr_api, set_fps, "MI_SNR_SetFps"),
    REQ(i6c_snr_api, get_fps, "MI_SNR_GetFps"),
    REQ(i6c_snr_api, set_orien, "MI_SNR_SetOrien"),
    REQ(i6c_snr_api, set_plane_mode, "MI_SNR_SetPlaneMode"),
    REQ(i6c_snr_api, get_pad_info, "MI_SNR_GetPadInfo"),
    REQ(i6c_snr_api, get_plane_info, "MI_SNR_GetPlaneInfo"),
};

static const i6c_lib_desc vif_libs[] = {
    {"libmi_vif.so", offsetof(i6c_vif_api, lib), false, NULL},
};

static const i6c_sym_desc vif_syms[] = {
    REQ(i6c_vif_api, create_group, "MI_VIF_CreateDevGroup"),
    REQ(i6c_vif_api, destroy_group, "MI_VIF_DestroyDevGroup"),
    REQ(i6c_vif_api, set_dev_attr, "MI_VIF_SetDevAttr"),
    REQ(i6c_vif_api, enable_dev, "MI_VIF_EnableDev"),
    REQ(i6c_vif_api, disable_dev, "MI_VIF_DisableDev"),
    REQ(i6c_vif_api, set_port_attr, "MI_VIF_SetOutputPortAttr"),
    REQ(i6c_vif_api, enable_port, "MI_VIF_EnableOutputPort"),
    REQ(i6c_vif_api, disable_port, "MI_VIF_DisableOutputPort"),
};

/* libmi_isp.so uses the ISP algorithm and custom-3A libraries: open them first. */
static const i6c_lib_desc isp_libs[] = {
    {"libispalgo.so", offsetof(i6c_isp_api, lib_algo), false, NULL},
    {"libcus3a.so", offsetof(i6c_isp_api, lib_cus3a), false, NULL},
    {"libmi_isp.so", offsetof(i6c_isp_api, lib), false, NULL},
};

static const i6c_sym_desc isp_syms[] = {
    REQ(i6c_isp_api, create_dev, "MI_ISP_CreateDevice"),
    /* The library exports this name misspelt ("Destory"); look it up as it is. */
    REQ(i6c_isp_api, destroy_dev, "MI_ISP_DestoryDevice"),
    REQ(i6c_isp_api, create_chn, "MI_ISP_CreateChannel"),
    REQ(i6c_isp_api, destroy_chn, "MI_ISP_DestroyChannel"),
    REQ(i6c_isp_api, set_chn_param, "MI_ISP_SetChnParam"),
    REQ(i6c_isp_api, get_chn_param, "MI_ISP_GetChnParam"),
    REQ(i6c_isp_api, start_chn, "MI_ISP_StartChannel"),
    REQ(i6c_isp_api, stop_chn, "MI_ISP_StopChannel"),
    REQ(i6c_isp_api, set_port_param, "MI_ISP_SetOutputPortParam"),
    REQ(i6c_isp_api, enable_port, "MI_ISP_EnableOutputPort"),
    REQ(i6c_isp_api, disable_port, "MI_ISP_DisableOutputPort"),
    REQ(i6c_isp_api, load_bin, "MI_ISP_ApiCmdLoadBinFile"),
    OPT(i6c_isp_api, ae_status, "MI_ISP_CUS3A_GetAeStatus"),
    OPT(i6c_isp_api, awb_status, "MI_ISP_CUS3A_GetAwbStatus"),
    OPT(i6c_isp_api, cus3a_enable, "MI_ISP_CUS3A_Enable"),
    OPT(i6c_isp_api, enable_3a, "MI_ISP_EnableUserspace3A"),
    OPT(i6c_isp_api, get_expo_limit, "MI_ISP_AE_GetExposureLimit"),
    OPT(i6c_isp_api, set_expo_limit, "MI_ISP_AE_SetExposureLimit"),
};

static const i6c_lib_desc scl_libs[] = {
    {"libmi_scl.so", offsetof(i6c_scl_api, lib), false, NULL},
};

static const i6c_sym_desc scl_syms[] = {
    REQ(i6c_scl_api, create_dev, "MI_SCL_CreateDevice"),
    REQ(i6c_scl_api, destroy_dev, "MI_SCL_DestroyDevice"),
    REQ(i6c_scl_api, create_chn, "MI_SCL_CreateChannel"),
    REQ(i6c_scl_api, destroy_chn, "MI_SCL_DestroyChannel"),
    REQ(i6c_scl_api, start_chn, "MI_SCL_StartChannel"),
    REQ(i6c_scl_api, stop_chn, "MI_SCL_StopChannel"),
    REQ(i6c_scl_api, set_chn_param, "MI_SCL_SetChnParam"),
    REQ(i6c_scl_api, set_port_param, "MI_SCL_SetOutputPortParam"),
    REQ(i6c_scl_api, enable_port, "MI_SCL_EnableOutputPort"),
    REQ(i6c_scl_api, disable_port, "MI_SCL_DisableOutputPort"),
};

static const i6c_lib_desc venc_libs[] = {
    {"libmi_venc.so", offsetof(i6c_venc_api, lib), false, NULL},
};

static const i6c_sym_desc venc_syms[] = {
    REQ(i6c_venc_api, create_dev, "MI_VENC_CreateDev"),
    REQ(i6c_venc_api, destroy_dev, "MI_VENC_DestroyDev"),
    REQ(i6c_venc_api, create_chn, "MI_VENC_CreateChn"),
    REQ(i6c_venc_api, destroy_chn, "MI_VENC_DestroyChn"),
    REQ(i6c_venc_api, get_chn_attr, "MI_VENC_GetChnAttr"),
    REQ(i6c_venc_api, set_chn_attr, "MI_VENC_SetChnAttr"),
    REQ(i6c_venc_api, reset_chn, "MI_VENC_ResetChn"),
    REQ(i6c_venc_api, set_src_conf, "MI_VENC_SetInputSourceConfig"),
    REQ(i6c_venc_api, start_recv, "MI_VENC_StartRecvPic"),
    REQ(i6c_venc_api, start_recv_ex, "MI_VENC_StartRecvPicEx"),
    REQ(i6c_venc_api, stop_recv, "MI_VENC_StopRecvPic"),
    REQ(i6c_venc_api, get_fd, "MI_VENC_GetFd"),
    REQ(i6c_venc_api, close_fd, "MI_VENC_CloseFd"),
    REQ(i6c_venc_api, query, "MI_VENC_Query"),
    REQ(i6c_venc_api, get_stream, "MI_VENC_GetStream"),
    REQ(i6c_venc_api, release_stream, "MI_VENC_ReleaseStream"),
    REQ(i6c_venc_api, request_idr, "MI_VENC_RequestIdr"),
    REQ(i6c_venc_api, get_jpeg_param, "MI_VENC_GetJpegParam"),
    REQ(i6c_venc_api, set_jpeg_param, "MI_VENC_SetJpegParam"),
    OPT(i6c_venc_api, set_rc_param, "MI_VENC_SetRcParam"),
    OPT(i6c_venc_api, get_rc_param, "MI_VENC_GetRcParam"),
    OPT(i6c_venc_api, set_superfrm, "MI_VENC_SetSuperFrameCfg"),
    OPT(i6c_venc_api, get_superfrm, "MI_VENC_GetSuperFrameCfg"),
    OPT(i6c_venc_api, set_rc_prio, "MI_VENC_SetRcPriority"),
    OPT(i6c_venc_api, get_rc_prio, "MI_VENC_GetRcPriority"),
};

static const i6c_lib_desc rgn_libs[] = {
    {"libmi_rgn.so", offsetof(i6c_rgn_api, lib), false, NULL},
};

static const i6c_sym_desc rgn_syms[] = {
    REQ(i6c_rgn_api, init, "MI_RGN_Init"),
    REQ(i6c_rgn_api, deinit, "MI_RGN_DeInit"),
    REQ(i6c_rgn_api, create, "MI_RGN_Create"),
    REQ(i6c_rgn_api, destroy, "MI_RGN_Destroy"),
    REQ(i6c_rgn_api, get_attr, "MI_RGN_GetAttr"),
    REQ(i6c_rgn_api, attach, "MI_RGN_AttachToChn"),
    REQ(i6c_rgn_api, detach, "MI_RGN_DetachFromChn"),
    REQ(i6c_rgn_api, get_display_attr, "MI_RGN_GetDisplayAttr"),
    REQ(i6c_rgn_api, set_display_attr, "MI_RGN_SetDisplayAttr"),
    REQ(i6c_rgn_api, set_bitmap, "MI_RGN_SetBitMap"),
};

static const i6c_lib_desc aud_libs[] = {
    {"libmi_ai.so", offsetof(i6c_aud_api, lib), false, NULL},
};

static const i6c_sym_desc aud_syms[] = {
    REQ(i6c_aud_api, open, "MI_AI_Open"),
    REQ(i6c_aud_api, close, "MI_AI_Close"),
    REQ(i6c_aud_api, get_attr, "MI_AI_GetAttr"),
    REQ(i6c_aud_api, attach_if, "MI_AI_AttachIf"),
    REQ(i6c_aud_api, enable_grp, "MI_AI_EnableChnGroup"),
    REQ(i6c_aud_api, disable_grp, "MI_AI_DisableChnGroup"),
    REQ(i6c_aud_api, read, "MI_AI_Read"),
    REQ(i6c_aud_api, release, "MI_AI_ReleaseData"),
    REQ(i6c_aud_api, set_gain, "MI_AI_SetGain"),
    REQ(i6c_aud_api, get_gain, "MI_AI_GetGain"),
    REQ(i6c_aud_api, set_mute, "MI_AI_SetMute"),
    REQ(i6c_aud_api, set_if_gain, "MI_AI_SetIfGain"),
    REQ(i6c_aud_api, get_if_gain, "MI_AI_GetIfGain"),
};

static const i6c_module_desc sys_mod = MODULE("sys", i6c_sys_api, sys_libs, sys_syms);
static const i6c_module_desc snr_mod = MODULE("sensor", i6c_snr_api, snr_libs, snr_syms);
static const i6c_module_desc vif_mod = MODULE("vif", i6c_vif_api, vif_libs, vif_syms);
static const i6c_module_desc isp_mod = MODULE("isp", i6c_isp_api, isp_libs, isp_syms);
static const i6c_module_desc scl_mod = MODULE("scl", i6c_scl_api, scl_libs, scl_syms);
static const i6c_module_desc venc_mod = MODULE("venc", i6c_venc_api, venc_libs, venc_syms);
static const i6c_module_desc rgn_mod = MODULE("rgn", i6c_rgn_api, rgn_libs, rgn_syms);
static const i6c_module_desc aud_mod = MODULE("ai", i6c_aud_api, aud_libs, aud_syms);

int i6c_sys_load(i6c_sys_api *api)
{
    return module_load(&sys_mod, api);
}

void i6c_sys_unload(i6c_sys_api *api)
{
    module_unload(&sys_mod, api);
}

int i6c_snr_load(i6c_snr_api *api)
{
    return module_load(&snr_mod, api);
}

void i6c_snr_unload(i6c_snr_api *api)
{
    module_unload(&snr_mod, api);
}

int i6c_vif_load(i6c_vif_api *api)
{
    return module_load(&vif_mod, api);
}

void i6c_vif_unload(i6c_vif_api *api)
{
    module_unload(&vif_mod, api);
}

int i6c_isp_load(i6c_isp_api *api)
{
    return module_load(&isp_mod, api);
}

void i6c_isp_unload(i6c_isp_api *api)
{
    module_unload(&isp_mod, api);
}

int i6c_scl_load(i6c_scl_api *api)
{
    return module_load(&scl_mod, api);
}

void i6c_scl_unload(i6c_scl_api *api)
{
    module_unload(&scl_mod, api);
}

int i6c_venc_load(i6c_venc_api *api)
{
    return module_load(&venc_mod, api);
}

void i6c_venc_unload(i6c_venc_api *api)
{
    module_unload(&venc_mod, api);
}

int i6c_rgn_load(i6c_rgn_api *api)
{
    return module_load(&rgn_mod, api);
}

void i6c_rgn_unload(i6c_rgn_api *api)
{
    module_unload(&rgn_mod, api);
}

int i6c_aud_load(i6c_aud_api *api)
{
    return module_load(&aud_mod, api);
}

void i6c_aud_unload(i6c_aud_api *api)
{
    module_unload(&aud_mod, api);
}

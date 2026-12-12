/*
 * i6c_mi.h -- run-time bindings to the MI 3.0 media libraries. Each module has
 * a table of entry points, filled from its shared library with dlopen/dlsym by
 * i6c_<module>_load and emptied by i6c_<module>_unload. Every entry point
 * returns an int, 0 on success.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#ifndef INFINITY6C_I6C_MI_H
#define INFINITY6C_I6C_MI_H

#include "i6c_internal.h"

#include "mi3_common.h"
#include "mi3_sys.h"
#include "mi3_sensor.h"
#include "mi3_vif.h"
#include "mi3_isp.h"
#include "mi3_scl.h"
#include "mi3_venc.h"
#include "mi3_rgn.h"
#include "mi3_ai.h"

/* SYS (libmi_sys.so). The SoC id, always 0 on these parts, comes first. */
typedef struct {
    void *lib_cam_os;    /* libcam_os_wrapper.so */
    void *lib_mi_common; /* libmi_common.so, NULL if it would not open */
    void *lib;           /* libmi_sys.so */

    int (*init)(uint16_t soc_id);
    int (*exit)(uint16_t soc_id);
    int (*get_version)(uint16_t soc_id, mi3_version_t *out);
    int (*bind_ext)(uint16_t soc_id, mi3_chn_port_t *src, mi3_chn_port_t *dst, uint32_t src_fps,
                    uint32_t dst_fps, mi3_bind_type_t type, uint32_t param);
    int (*unbind)(uint16_t soc_id, mi3_chn_port_t *src, mi3_chn_port_t *dst);
    int (*config_pool)(uint16_t soc_id, mi3_pool_config_t *config);
    int (*set_output_depth)(uint16_t soc_id, mi3_chn_port_t *port, uint32_t user_depth,
                            uint32_t buf_depth);
    /* Optional: NULL when the library lacks them. */
    int (*get_cur_pts)(uint16_t soc_id, uint64_t *pts);
    int (*init_pts_base)(uint16_t soc_id, uint64_t base);
    int (*sync_pts)(uint16_t soc_id, uint64_t pts);
} i6c_sys_api;

/* Sensor (libmi_sensor.so). The pad id comes first. */
typedef struct {
    void *lib;

    int (*enable)(uint32_t pad);
    int (*disable)(uint32_t pad);
    int (*query_res_count)(uint32_t pad, uint32_t *count);
    int (*get_res)(uint32_t pad, uint8_t index, mi3_snr_res_t *res);
    int (*set_res)(uint32_t pad, uint8_t index);
    int (*get_cur_res)(uint32_t pad, uint8_t *index, mi3_snr_res_t *res);
    int (*set_fps)(uint32_t pad, uint32_t fps);
    int (*get_fps)(uint32_t pad, uint32_t *fps);
    int (*set_orien)(uint32_t pad, uint8_t mirror, uint8_t flip);
    int (*set_plane_mode)(uint32_t pad, uint8_t enable);
    int (*get_pad_info)(uint32_t pad, mi3_snr_pad_info_t *info);
    int (*get_plane_info)(uint32_t pad, uint32_t plane, mi3_snr_plane_info_t *info);
} i6c_snr_api;

/* Video input (libmi_vif.so). */
typedef struct {
    void *lib;

    int (*create_group)(uint32_t group, mi3_vif_group_attr_t *attr);
    int (*destroy_group)(uint32_t group);
    int (*set_dev_attr)(uint32_t dev, mi3_vif_dev_attr_t *attr);
    int (*enable_dev)(uint32_t dev);
    int (*disable_dev)(uint32_t dev);
    int (*set_port_attr)(uint32_t dev, uint32_t port, mi3_vif_port_attr_t *attr);
    int (*enable_port)(uint32_t dev, uint32_t port);
    int (*disable_port)(uint32_t dev, uint32_t port);
} i6c_vif_api;

/* ISP (libmi_isp.so, which needs libispalgo.so and libcus3a.so loaded first). */
typedef struct {
    void *lib_algo;  /* libispalgo.so */
    void *lib_cus3a; /* libcus3a.so */
    void *lib;       /* libmi_isp.so */

    int (*create_dev)(uint32_t dev, uint32_t *sensor_mask);
    int (*destroy_dev)(uint32_t dev);
    int (*create_chn)(uint32_t dev, uint32_t chn, mi3_isp_chn_attr_t *attr);
    int (*destroy_chn)(uint32_t dev, uint32_t chn);
    int (*set_chn_param)(uint32_t dev, uint32_t chn, mi3_isp_chn_param_t *param);
    int (*get_chn_param)(uint32_t dev, uint32_t chn, mi3_isp_chn_param_t *param);
    int (*start_chn)(uint32_t dev, uint32_t chn);
    int (*stop_chn)(uint32_t dev, uint32_t chn);
    int (*set_port_param)(uint32_t dev, uint32_t chn, uint32_t port, mi3_isp_port_param_t *param);
    int (*enable_port)(uint32_t dev, uint32_t chn, uint32_t port);
    int (*disable_port)(uint32_t dev, uint32_t chn, uint32_t port);
    int (*load_bin)(uint32_t dev, uint32_t chn, char *path, uint32_t key);
    /* Optional: NULL when the library lacks them. */
    int (*ae_status)(uint32_t dev, uint32_t chn, mi3_isp_cus3a_ae_info_t *info);
    int (*awb_status)(uint32_t dev, uint32_t chn, mi3_isp_cus3a_awb_info_t *info);
    int (*cus3a_enable)(uint32_t dev, uint32_t chn, const uint8_t *enable); /* AE, AWB, AF */
    int (*enable_3a)(uint32_t dev, uint32_t chn);
    int (*get_expo_limit)(uint32_t dev, uint32_t chn, mi3_isp_expo_limit_t *limit);
    int (*set_expo_limit)(uint32_t dev, uint32_t chn, mi3_isp_expo_limit_t *limit);
} i6c_isp_api;

/* Scaler (libmi_scl.so). */
typedef struct {
    void *lib;

    int (*create_dev)(uint32_t dev, uint32_t *attr);
    int (*destroy_dev)(uint32_t dev);
    int (*create_chn)(uint32_t dev, uint32_t chn, uint32_t *attr);
    int (*destroy_chn)(uint32_t dev, uint32_t chn);
    int (*start_chn)(uint32_t dev, uint32_t chn);
    int (*stop_chn)(uint32_t dev, uint32_t chn);
    int (*set_chn_param)(uint32_t dev, uint32_t chn, mi3_scl_chn_param_t *param);
    int (*set_port_param)(uint32_t dev, uint32_t chn, uint32_t port, mi3_scl_port_param_t *param);
    int (*enable_port)(uint32_t dev, uint32_t chn, uint32_t port);
    int (*disable_port)(uint32_t dev, uint32_t chn, uint32_t port);
} i6c_scl_api;

/* Video encoder (libmi_venc.so). Device first, then channel. */
typedef struct {
    void *lib;

    int (*create_dev)(uint32_t dev, mi3_venc_dev_init_t *init);
    int (*destroy_dev)(uint32_t dev);
    int (*create_chn)(uint32_t dev, uint32_t chn, mi3_venc_chn_attr_t *attr);
    int (*destroy_chn)(uint32_t dev, uint32_t chn);
    int (*get_chn_attr)(uint32_t dev, uint32_t chn, mi3_venc_chn_attr_t *attr);
    int (*set_chn_attr)(uint32_t dev, uint32_t chn, mi3_venc_chn_attr_t *attr);
    int (*reset_chn)(uint32_t dev, uint32_t chn);
    int (*set_src_conf)(uint32_t dev, uint32_t chn, mi3_venc_src_mode_t *mode);
    int (*start_recv)(uint32_t dev, uint32_t chn);
    int (*start_recv_ex)(uint32_t dev, uint32_t chn, int32_t *frame_count);
    int (*stop_recv)(uint32_t dev, uint32_t chn);
    int (*get_fd)(uint32_t dev, uint32_t chn);
    int (*close_fd)(uint32_t dev, uint32_t chn);
    int (*query)(uint32_t dev, uint32_t chn, mi3_venc_chn_stat_t *stat);
    int (*get_stream)(uint32_t dev, uint32_t chn, mi3_venc_stream_t *stream, uint32_t timeout_ms);
    int (*release_stream)(uint32_t dev, uint32_t chn, mi3_venc_stream_t *stream);
    int (*request_idr)(uint32_t dev, uint32_t chn, char instant);
    int (*get_jpeg_param)(uint32_t dev, uint32_t chn, mi3_venc_jpeg_param_t *param);
    int (*set_jpeg_param)(uint32_t dev, uint32_t chn, mi3_venc_jpeg_param_t *param);

    /*
     * The rate-control extras. Optional: a library without them still encodes,
     * and only the op that needs one answers RSS_ERR_NOTSUP. The priority is
     * passed by pointer on MI 3.0.
     */
    int (*set_rc_param)(uint32_t dev, uint32_t chn, mi3_venc_rc_param_t *param);
    int (*get_rc_param)(uint32_t dev, uint32_t chn, mi3_venc_rc_param_t *param);
    int (*set_superfrm)(uint32_t dev, uint32_t chn, mi3_venc_super_frame_cfg_t *cfg);
    int (*get_superfrm)(uint32_t dev, uint32_t chn, mi3_venc_super_frame_cfg_t *cfg);
    int (*set_rc_prio)(uint32_t dev, uint32_t chn, uint32_t *prio);
    int (*get_rc_prio)(uint32_t dev, uint32_t chn, uint32_t *prio);
} i6c_venc_api;

/* Regions (libmi_rgn.so). The SoC id, always 0 on these parts, comes first. */
typedef struct {
    void *lib;

    int (*init)(uint16_t soc_id, mi3_rgn_palette_t *palette);
    int (*deinit)(uint16_t soc_id);
    int (*create)(uint16_t soc_id, uint32_t handle, mi3_rgn_attr_t *attr);
    int (*destroy)(uint16_t soc_id, uint32_t handle);
    int (*get_attr)(uint16_t soc_id, uint32_t handle, mi3_rgn_attr_t *attr);
    int (*attach)(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                  mi3_rgn_chn_param_t *param);
    int (*detach)(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port);
    int (*get_display_attr)(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                            mi3_rgn_chn_param_t *param);
    int (*set_display_attr)(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                            mi3_rgn_chn_param_t *param);
    int (*set_bitmap)(uint16_t soc_id, uint32_t handle, mi3_rgn_bitmap_t *bitmap);
} i6c_rgn_api;

/* Audio input (libmi_ai.so). Device first, then the channel group. */
typedef struct {
    void *lib;

    int (*open)(uint32_t dev, const mi3_ai_attr_t *attr);
    int (*close)(uint32_t dev);
    int (*get_attr)(uint32_t dev, mi3_ai_attr_t *attr);
    int (*attach_if)(uint32_t dev, const mi3_ai_if_t *ifs, uint8_t count);
    int (*enable_grp)(uint32_t dev, uint8_t grp);
    int (*disable_grp)(uint32_t dev, uint8_t grp);
    int (*read)(uint32_t dev, uint8_t grp, mi3_ai_data_t *data, mi3_ai_data_t *echo,
                int32_t timeout_ms);
    int (*release)(uint32_t dev, uint8_t grp, mi3_ai_data_t *data, mi3_ai_data_t *echo);
    int (*set_gain)(uint32_t dev, uint8_t grp, const int8_t *gains, uint8_t count);
    int (*get_gain)(uint32_t dev, uint8_t grp, int8_t *gains, uint8_t *count);
    int (*set_mute)(uint32_t dev, uint8_t grp, const uint8_t *mutes, uint8_t count);
    int (*set_if_gain)(mi3_ai_if_t intf, int8_t left, int8_t right);
    int (*get_if_gain)(mi3_ai_if_t intf, int8_t *left, int8_t *right);
} i6c_aud_api;

/*
 * Load a module: open its libraries and fill its table. Returns RSS_OK,
 * RSS_ERR_NOENT when a library will not open, or RSS_ERR_NOTSUP when a
 * required entry point is missing. On failure the table is left zeroed with
 * nothing open. Optional entry points are NULL when the library lacks them.
 */
int i6c_sys_load(i6c_sys_api *api);
int i6c_snr_load(i6c_snr_api *api);
int i6c_vif_load(i6c_vif_api *api);
int i6c_isp_load(i6c_isp_api *api);
int i6c_scl_load(i6c_scl_api *api);
int i6c_venc_load(i6c_venc_api *api);
int i6c_rgn_load(i6c_rgn_api *api);
int i6c_aud_load(i6c_aud_api *api);

/*
 * Unload a module: close the libraries the load opened, last opened first,
 * then zero the table. Safe on a table never loaded, or only partly loaded.
 */
void i6c_sys_unload(i6c_sys_api *api);
void i6c_snr_unload(i6c_snr_api *api);
void i6c_vif_unload(i6c_vif_api *api);
void i6c_isp_unload(i6c_isp_api *api);
void i6c_scl_unload(i6c_scl_api *api);
void i6c_venc_unload(i6c_venc_api *api);
void i6c_rgn_unload(i6c_rgn_api *api);
void i6c_aud_unload(i6c_aud_api *api);

/*
 * Look a symbol up in an already-open library. On a miss, log one error line
 * naming the module and the symbol, and return NULL.
 */
void *i6c_mi_sym(const char *module, void *lib, const char *symbol);

#endif /* INFINITY6C_I6C_MI_H */

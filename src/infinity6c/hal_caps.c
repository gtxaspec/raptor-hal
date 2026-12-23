/*
 * hal_caps.c -- capability table for the SigmaStar Infinity6C backend.
 *
 * The backend's own table, as hal_novatek.c carries its own: hal_common.c
 * copies it into the context and get_caps answers from there.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "i6c_internal.h"

const rss_hal_caps_t i6c_hal_caps = {
    .soc_name = HAL_PLATFORM_NAME,
    /*
     * A family name, not a release: MI_SYS_GetVersion answers with the
     * running library's own string, and hal_sys_get_version passes it through.
     */
    .sdk_version = "MI",

    /* Encoder */
    .has_h265 = true,
    .has_rotation = false,
    .has_set_bitrate = true,
    /*
     * enc_set_gop_attr and enc_get_gop_attr are not published, so the flag
     * stays false; plain enc_set_gop is implemented and not gated by it.
     */
    .has_gop_attr = false,
    /* AVBR is what the capped and smart modes map onto; see hal_encoder.c. */
    .has_capped_rc = true,
    .has_smart_rc = true,
    /*
     * The rate-control extras: MI_VENC_SetRcParam's MaxISize/MaxPSize and I-frame
     * QP bounds, and MI_VENC_SetSuperFrameCfg. rvd only reports these
     * (get-enc-caps); the ops are what work, and answer not supported if the
     * running libmi_venc.so lacks the calls.
     */
    .has_max_pic_size = true,
    .has_super_frame = true,
    .has_qp_bounds_per_frame = true,

    /* ISP: only what hal_isp.c publishes an op for. */
    .has_color2grey = false,
    .has_defog = true,
    /*
     * The sinter op is not published: the only field NrLumaAdv exposes is a
     * blend weight the shipped tunings already run at maximum. See hal_isp.c.
     */
    .has_sinter = false,
    .has_drc = true,
    /*
     * Temporal NR reaches the tuning's own NR3D strength (u8TfStrY) through
     * IQ_GAINRUN, which writes all sixteen gain entries and leaves the module
     * in auto. The channel-level e3DNRLevel is a reference bit depth, not a
     * strength.
     */
    .has_temper = true,
    .has_ae_comp = true,
    .max_sensors = 1,

    /* Limits: both counts are the scaler's four output ports. */
    .max_enc_channels = 4,
    .max_fs_channels = 4,
    /*
     * A group is a VENC channel regions attach to, so there are as many as
     * encoder channels; regions are bounded by the backend's tracking array
     * (I6C_OSD_REGION_MAX, I6C_MAX_CHN in infinity6c_state.h). MI has only
     * OSD and COVER region types, so the has_osd_* flags stay false.
     */
    .max_osd_regions = 16,
    .max_osd_groups = 4,

    .uses_xburst2 = false,
    .uses_new_sdk = false,
    .uses_impvi = false,
};

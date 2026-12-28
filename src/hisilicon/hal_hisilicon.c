/*
 * hal_hisilicon.c -- HiSilicon MPP backend (Hi3516CV6xx family, tested design
 * target: Hi3516CV610 + OS04D10).
 *
 * One capture chain feeds a VPSS group; every encoder channel owns a VPSS
 * output channel and a VENC channel bound to it. There is no framesource
 * surface: init() brings up MIPI, VI, ISP and the VB pool, and
 * enc_create_channel() builds the VPSS channel and the VENC channel, as the
 * Novatek backend does, so rvd takes its has_framesource == false path.
 *
 * The vendor libraries (libss_mpi*.so, libot_mpi_isp.so) are reached through
 * dlopen: nothing from the vendor is needed to build, only the MPI headers
 * (HISILICON_SDK, see the Makefile). They are musl, soft-float ELF, so a
 * process using this backend must run on a musl softfp userland.
 *
 * Sequence and values are the ones that streamed H.265 2560x1440 on the
 * Ruision HQ-X06 under OpenIPC's majestic: module set
 * with open_pm_stub, two VB blocks (three fail with ERR_VENC_NO_MEM in a 28 MB
 * MMZ), MIPI lanes 0|2, RAW10 BGGR, 24 MHz MCLK, i2c bus 0.
 *
 * Not done yet (TODO): OSD, motion/IVS, IR-cut, ISP tuning ops, audio, JPEG,
 * multi-sensor, WDR. Their ops are left NULL and answer RSS_ERR_NOTSUP.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#define _GNU_SOURCE

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "ss_mpi_sys.h"
#include "ss_mpi_vb.h"
#include "ss_mpi_vi.h"
#include "ss_mpi_vpss.h"
#include "ss_mpi_venc.h"
#include "ss_mpi_sys_bind.h"
#include "ss_mpi_isp.h"
#include "ss_mpi_ae.h"
#include "ss_mpi_awb.h"
#include "ot_sns_ctrl.h"
#include "ot_mipi_rx.h"

#include "hal_log.h"
#include "raptor_hal.h"

#define HIS_PLATFORM_NAME "HI3516CV6XX"
#define HIS_MAX_CHN 2 /* VPSS channels the CV610 can feed VENC from */
#define HIS_VI_DEV 0
#define HIS_PIPE 0
#define HIS_VPSS_GRP 0
#define HIS_MAX_PACKS 64
#define HIS_MIPI_DEV "/dev/ot_mipi_rx"
#define HIS_SNS_DIR "/usr/lib/sensors"

/* ── vendor entry points, resolved at run time ── */

#define MPI_FUNCS(X)                                                                               \
    X(ss_mpi_sys_init, td_s32, (td_void))                                                          \
    X(ss_mpi_sys_exit, td_s32, (td_void))                                                          \
    X(ss_mpi_sys_set_vi_vpss_mode, td_s32, (const ot_vi_vpss_mode *))                              \
    X(ss_mpi_sys_get_cur_pts, td_s32, (td_u64 *))                                                  \
    X(ss_mpi_vb_set_cfg, td_s32, (const ot_vb_cfg *))                                              \
    X(ss_mpi_vb_init, td_s32, (td_void))                                                           \
    X(ss_mpi_vb_exit, td_s32, (td_void))                                                           \
    X(ss_mpi_vi_set_dev_attr, td_s32, (ot_vi_dev, const ot_vi_dev_attr *))                         \
    X(ss_mpi_vi_enable_dev, td_s32, (ot_vi_dev))                                                   \
    X(ss_mpi_vi_disable_dev, td_s32, (ot_vi_dev))                                                  \
    X(ss_mpi_vi_bind, td_s32, (ot_vi_dev, ot_vi_pipe))                                             \
    X(ss_mpi_vi_set_wdr_fusion_grp_attr, td_s32, (ot_vi_grp, const ot_vi_wdr_fusion_grp_attr *))   \
    X(ss_mpi_vi_unbind, td_s32, (ot_vi_dev, ot_vi_pipe))                                           \
    X(ss_mpi_vi_create_pipe, td_s32, (ot_vi_pipe, const ot_vi_pipe_attr *))                        \
    X(ss_mpi_vi_destroy_pipe, td_s32, (ot_vi_pipe))                                                \
    X(ss_mpi_vi_start_pipe, td_s32, (ot_vi_pipe))                                                  \
    X(ss_mpi_vi_stop_pipe, td_s32, (ot_vi_pipe))                                                   \
    X(ss_mpi_vi_set_chn_attr, td_s32, (ot_vi_pipe, ot_vi_chn, const ot_vi_chn_attr *))             \
    X(ss_mpi_vi_enable_chn, td_s32, (ot_vi_pipe, ot_vi_chn))                                       \
    X(ss_mpi_vi_disable_chn, td_s32, (ot_vi_pipe, ot_vi_chn))                                      \
    X(ss_mpi_vpss_create_grp, td_s32, (ot_vpss_grp, const ot_vpss_grp_attr *))                     \
    X(ss_mpi_vpss_destroy_grp, td_s32, (ot_vpss_grp))                                              \
    X(ss_mpi_vpss_start_grp, td_s32, (ot_vpss_grp))                                                \
    X(ss_mpi_vpss_stop_grp, td_s32, (ot_vpss_grp))                                                 \
    X(ss_mpi_vpss_set_chn_attr, td_s32, (ot_vpss_grp, ot_vpss_chn, const ot_vpss_chn_attr *))      \
    X(ss_mpi_vpss_enable_chn, td_s32, (ot_vpss_grp, ot_vpss_chn))                                  \
    X(ss_mpi_vpss_disable_chn, td_s32, (ot_vpss_grp, ot_vpss_chn))                                 \
    X(ss_mpi_venc_create_chn, td_s32, (ot_venc_chn, const ot_venc_chn_attr *))                     \
    X(ss_mpi_venc_destroy_chn, td_s32, (ot_venc_chn))                                              \
    X(ss_mpi_venc_start_chn, td_s32, (ot_venc_chn, const ot_venc_start_param *))                   \
    X(ss_mpi_venc_stop_chn, td_s32, (ot_venc_chn))                                                 \
    X(ss_mpi_venc_get_chn_attr, td_s32, (ot_venc_chn, ot_venc_chn_attr *))                         \
    X(ss_mpi_venc_set_chn_attr, td_s32, (ot_venc_chn, const ot_venc_chn_attr *))                   \
    X(ss_mpi_venc_query_status, td_s32, (ot_venc_chn, ot_venc_chn_status *))                       \
    X(ss_mpi_venc_get_stream, td_s32, (ot_venc_chn, ot_venc_stream *, td_s32))                     \
    X(ss_mpi_venc_release_stream, td_s32, (ot_venc_chn, ot_venc_stream *))                         \
    X(ss_mpi_venc_get_fd, td_s32, (ot_venc_chn))                                                   \
    X(ss_mpi_venc_request_idr, td_s32, (ot_venc_chn, td_bool))                                     \
    X(ss_mpi_sys_bind, td_s32, (const ot_mpp_chn *, const ot_mpp_chn *))                           \
    X(ss_mpi_sys_unbind, td_s32, (const ot_mpp_chn *, const ot_mpp_chn *))                         \
    X(ss_mpi_isp_mem_init, td_s32, (ot_vi_pipe))                                                   \
    X(ss_mpi_isp_set_pub_attr, td_s32, (ot_vi_pipe, const ot_isp_pub_attr *))                      \
    X(ss_mpi_isp_init, td_s32, (ot_vi_pipe))                                                       \
    X(ss_mpi_isp_run, td_s32, (ot_vi_pipe))                                                        \
    X(ss_mpi_isp_exit, td_s32, (ot_vi_pipe))                                                       \
    X(ss_mpi_ae_register, td_s32, (ot_vi_pipe, const ot_isp_3a_alg_lib *))                         \
    X(ss_mpi_ae_unregister, td_s32, (ot_vi_pipe, const ot_isp_3a_alg_lib *))                       \
    X(ss_mpi_awb_register, td_s32, (ot_vi_pipe, const ot_isp_3a_alg_lib *))                        \
    X(ss_mpi_awb_unregister, td_s32, (ot_vi_pipe, const ot_isp_3a_alg_lib *))

#define X(name, ret, args) static ret(*p_##name) args;
MPI_FUNCS(X)
#undef X

static bool mpi_loaded;

/* Look one vendor symbol up in the global scope. */
static void *resolve(const char *name)
{
    void *sym = dlsym(RTLD_DEFAULT, name);

    if (!sym)
        HAL_LOG_ERR("missing vendor symbol %s", name);
    return sym;
}

static int mpi_load(void)
{
    if (mpi_loaded)
        return RSS_OK;
    /*
     * libot_mpi_isp and the ISP algorithm libraries need each other, so no
     * one-by-one order binds with musl. libss_mpp_all.so (Thingino's
     * hisilicon-mpp-libs) names them all in DT_NEEDED: one dlopen of it loads
     * the set and binds it together, with the symbols in the global scope.
     */
    if (!dlopen("libss_mpp_all.so", RTLD_NOW | RTLD_GLOBAL)) {
        HAL_LOG_ERR("dlopen libss_mpp_all.so: %s", dlerror());
        return RSS_ERR_IO;
    }
#define X(name, ret, args)                                                                         \
    do {                                                                                           \
        *(void **)(&p_##name) = resolve(#name);                                                    \
        if (!p_##name)                                                                             \
            return RSS_ERR_IO;                                                                     \
    } while (0);
    MPI_FUNCS(X)
#undef X
    mpi_loaded = true;
    return RSS_OK;
}

/* ── sensor table ── */

/*
 * Everything a sensor needs that the sensor driver does not carry: MIPI lanes,
 * pipe geometry, Bayer order, frame rate. From the stock app's tables
 * (the sensor's vendor ini, OS04D10). One row per sensor; add rows, not branches.
 */
typedef struct {
    const char *name; /* matches libsns_<name>.so and g_sns_<name>_obj */
    uint32_t width, height;
    uint32_t fps;
    ot_isp_bayer_format bayer;
    data_type_t raw_type; /* MIPI RAW depth */
    ot_pixel_format raw_fmt;
    short lanes[MIPI_LANE_NUM];
    lane_divide_mode_t lane_divide;
    int sns_clk_src, sns_rst_src;
    unsigned ext_num, ext_width, ext_type; /* OT_MIPI_SET_EXT_DATA_TYPE, 0 = none */
} his_sensor_t;

static const his_sensor_t his_sensors[] = {
    {
        .name = "os04d10",
        .width = 2560,
        .height = 1440,
        .fps = 30,
        .bayer = OT_ISP_BAYER_BGGR,
        .raw_type = DATA_TYPE_RAW_10BIT,
        .raw_fmt = OT_PIXEL_FORMAT_RGB_BAYER_10BPP,
        .lanes = {0, 2, -1, -1},
        .lane_divide = LANE_DIVIDE_MODE_0,
        .sns_clk_src = 0,
        .sns_rst_src = 0,
        .ext_num = 3,
        .ext_width = 12,
        .ext_type = 0x2c, /* from the stock ini */
    },
};

/* ── state ── */

typedef struct {
    bool open;
    bool started;
    bool held;
    rss_video_config_t cfg;
    int fd;
    ot_venc_stream stream;
    ot_venc_pack packs[HIS_MAX_PACKS];
    rss_nal_unit_t nals[HIS_MAX_PACKS];
    uint32_t seq;
} his_chn_t;

struct rss_hal_ctx {
    const rss_hal_ops_t *ops;
    rss_hal_caps_t caps;
    pthread_mutex_t lock;

    bool inited;
    const his_sensor_t *sns;
    void *sns_dl;
    ot_isp_sns_obj *sns_obj;
    ot_isp_3a_alg_lib ae_lib, awb_lib;
    int i2c_bus;

    bool vb_up, sys_up, sns_up, vi_dev_up, vi_pipe_up, vi_chn_up, isp_up, vpss_up;
    pthread_t isp_thr;
    bool isp_thr_on;

    his_chn_t chn[HIS_MAX_CHN];
    int64_t pts_offset_us; /* MPP clock to CLOCK_MONOTONIC */
};

static int64_t his_mono_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static his_chn_t *get_chn(rss_hal_ctx_t *ctx, int chn)
{
    return ctx && chn >= 0 && chn < HIS_MAX_CHN ? &ctx->chn[chn] : NULL;
}

#define MPI_CHECK(call)                                                                            \
    do {                                                                                           \
        td_s32 _r = (call);                                                                        \
        if (_r != TD_SUCCESS) {                                                                    \
            HAL_LOG_ERR("%s failed: 0x%08x", #call, (unsigned)_r);                                 \
            return RSS_ERR_IO;                                                                     \
        }                                                                                          \
    } while (0)

/* ── MIPI Rx ── */

static int mipi_start(const his_sensor_t *s)
{
    combo_dev_attr_t attr;
    ext_data_type_t ext;
    combo_dev_t dev = 0;
    sns_clk_source_t clk = (sns_clk_source_t)s->sns_clk_src;
    sns_rst_source_t rst = (sns_rst_source_t)s->sns_rst_src;
    lane_divide_mode_t hs = s->lane_divide;
    int fd = open(HIS_MIPI_DEV, O_RDWR);
    int ret = RSS_ERR_IO;

    if (fd < 0) {
        HAL_LOG_ERR("open %s: %s", HIS_MIPI_DEV, strerror(errno));
        return RSS_ERR_IO;
    }
    memset(&attr, 0, sizeof(attr));
    attr.devno = dev;
    attr.input_mode = INPUT_MODE_MIPI;
    attr.data_rate = MIPI_DATA_RATE_X1;
    attr.img_rect.width = s->width;
    attr.img_rect.height = s->height;
    attr.mipi_attr.input_data_type = s->raw_type;
    attr.mipi_attr.wdr_mode = OT_MIPI_WDR_MODE_NONE;
    memcpy(attr.mipi_attr.lane_id, s->lanes, sizeof(s->lanes));
    for (int i = 0; i < WDR_VC_NUM; i++)
        attr.mipi_attr.data_type[i] = -1;

    /* The driver refuses every other ioctl until the lane mode is set. */
    if (ioctl(fd, OT_MIPI_SET_HS_MODE, &hs) < 0 || ioctl(fd, OT_MIPI_ENABLE_MIPI_CLOCK, &dev) < 0 ||
        ioctl(fd, OT_MIPI_RESET_MIPI, &dev) < 0 ||
        ioctl(fd, OT_MIPI_ENABLE_SENSOR_CLOCK, &clk) < 0 ||
        ioctl(fd, OT_MIPI_RESET_SENSOR, &rst) < 0 || ioctl(fd, OT_MIPI_SET_DEV_ATTR, &attr) < 0) {
        HAL_LOG_ERR("mipi_rx setup: %s", strerror(errno));
        goto out;
    }
    if (s->ext_num) {
        memset(&ext, 0, sizeof(ext));
        ext.devno = dev;
        ext.num = s->ext_num < MAX_EXT_DATA_TYPE_NUM ? s->ext_num : MAX_EXT_DATA_TYPE_NUM;
        for (unsigned i = 0; i < s->ext_num && i < MAX_EXT_DATA_TYPE_NUM; i++) {
            ext.ext_data_bit_width[i] = s->ext_width;
            ext.ext_data_type[i] = s->ext_type;
        }
        if (ioctl(fd, OT_MIPI_SET_EXT_DATA_TYPE, &ext) < 0)
            HAL_LOG_WARN("mipi_rx ext data type: %s", strerror(errno));
    }
    if (ioctl(fd, OT_MIPI_UNRESET_MIPI, &dev) < 0 || ioctl(fd, OT_MIPI_UNRESET_SENSOR, &rst) < 0) {
        HAL_LOG_ERR("mipi_rx unreset: %s", strerror(errno));
        goto out;
    }
    ret = RSS_OK;
out:
    close(fd);
    return ret;
}

/* ── ISP ── */

static void *isp_thread(void *arg)
{
    (void)arg;
    if (p_ss_mpi_isp_run(HIS_PIPE) != TD_SUCCESS)
        HAL_LOG_ERR("isp run ended with an error");
    return NULL;
}

static int sensor_load(rss_hal_ctx_t *ctx)
{
    const char *dir = getenv("RSS_HISI_SENSOR_DIR");
    char path[256], sym[64];

    snprintf(path, sizeof(path), "%s/libsns_%s.so", dir ? dir : HIS_SNS_DIR, ctx->sns->name);
    ctx->sns_dl = dlopen(path, RTLD_NOW | RTLD_GLOBAL);
    if (!ctx->sns_dl) {
        HAL_LOG_ERR("dlopen %s: %s", path, dlerror());
        return RSS_ERR_IO;
    }
    snprintf(sym, sizeof(sym), "g_sns_%s_obj", ctx->sns->name);
    ctx->sns_obj = dlsym(ctx->sns_dl, sym);
    if (!ctx->sns_obj) {
        HAL_LOG_ERR("%s: no %s", path, sym);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

static int sensor_register(rss_hal_ctx_t *ctx)
{
    ot_isp_sns_commbus bus;

    memset(&bus, 0, sizeof(bus));
    bus.i2c_dev = (td_s8)ctx->i2c_bus;
    ctx->ae_lib.id = HIS_PIPE;
    ctx->awb_lib.id = HIS_PIPE;
    snprintf(ctx->ae_lib.lib_name, sizeof(ctx->ae_lib.lib_name), "%s", OT_AE_LIB_NAME);
    snprintf(ctx->awb_lib.lib_name, sizeof(ctx->awb_lib.lib_name), "%s", OT_AWB_LIB_NAME);

    MPI_CHECK(ctx->sns_obj->pfn_set_bus_info(HIS_PIPE, bus));
    MPI_CHECK(ctx->sns_obj->pfn_register_callback(HIS_PIPE, &ctx->ae_lib, &ctx->awb_lib));
    ctx->sns_up = true; /* from here teardown unregisters, whatever fails next */
    MPI_CHECK(p_ss_mpi_ae_register(HIS_PIPE, &ctx->ae_lib));
    MPI_CHECK(p_ss_mpi_awb_register(HIS_PIPE, &ctx->awb_lib));
    return RSS_OK;
}

static int isp_start(rss_hal_ctx_t *ctx)
{
    const his_sensor_t *s = ctx->sns;
    ot_isp_pub_attr pub;

    memset(&pub, 0, sizeof(pub));
    pub.wnd_rect.x = 0;
    pub.wnd_rect.y = 0;
    pub.wnd_rect.width = s->width;
    pub.wnd_rect.height = s->height;
    pub.sns_size.width = s->width;
    pub.sns_size.height = s->height;
    pub.frame_rate = (td_float)s->fps;
    pub.bayer_format = s->bayer;
    pub.wdr_mode = OT_WDR_MODE_NONE;
    pub.sns_mode = 0;

    MPI_CHECK(p_ss_mpi_isp_mem_init(HIS_PIPE));
    MPI_CHECK(p_ss_mpi_isp_set_pub_attr(HIS_PIPE, &pub));
    MPI_CHECK(p_ss_mpi_isp_init(HIS_PIPE));
    ctx->isp_up = true;
    if (pthread_create(&ctx->isp_thr, NULL, isp_thread, NULL) != 0) {
        HAL_LOG_ERR("isp thread: %s", strerror(errno));
        return RSS_ERR_IO;
    }
    ctx->isp_thr_on = true;
    return RSS_OK;
}

/* ── VI ── */

static int vi_start(rss_hal_ctx_t *ctx)
{
    const his_sensor_t *s = ctx->sns;
    ot_vi_dev_attr dev;
    ot_vi_pipe_attr pipe;
    ot_vi_chn_attr chn;

    memset(&dev, 0, sizeof(dev));
    dev.intf_mode = OT_VI_INTF_MODE_MIPI;
    dev.work_mode = OT_VI_WORK_MODE_MULTIPLEX_1;
    dev.component_mask[0] =
        0xFFF00000; /* the 12 data bits of the RAW10 lanes, from the stock ini */
    dev.component_mask[1] = 0x0;
    dev.scan_mode = OT_VI_SCAN_PROGRESSIVE;
    for (unsigned i = 0; i < OT_VI_MAX_AD_CHN_NUM; i++)
        dev.ad_chn_id[i] = -1;
    dev.data_seq = OT_VI_DATA_SEQ_YUYV;
    dev.sync_cfg.vsync = OT_VI_VSYNC_PULSE;
    dev.sync_cfg.vsync_neg = OT_VI_VSYNC_NEG_LOW;
    dev.sync_cfg.vsync_valid = OT_VI_VSYNC_VALID_SIG;
    dev.sync_cfg.vsync_valid_neg = OT_VI_VSYNC_VALID_NEG_HIGH;
    dev.sync_cfg.timing_blank.hsync_act = s->width;
    dev.sync_cfg.timing_blank.vsync_vact = s->height;
    dev.data_type = OT_VI_DATA_TYPE_RAW;
    dev.data_reverse = TD_FALSE;
    dev.in_size.width = s->width;
    dev.in_size.height = s->height;
    dev.data_rate = OT_DATA_RATE_X1;
    MPI_CHECK(p_ss_mpi_vi_set_dev_attr(HIS_VI_DEV, &dev));
    MPI_CHECK(p_ss_mpi_vi_enable_dev(HIS_VI_DEV));
    ctx->vi_dev_up = true;
    MPI_CHECK(p_ss_mpi_vi_bind(HIS_VI_DEV, HIS_PIPE));

    /* The ISP reads the pipe's WDR mode from its fusion group: without one,
     * ss_mpi_isp_mem_init fails ("get HDR attr failed", 0xa010800b). */
    ot_vi_wdr_fusion_grp_attr fus;
    memset(&fus, 0, sizeof(fus));
    fus.wdr_mode = OT_WDR_MODE_NONE;
    fus.cache_line = s->height;
    fus.pipe_id[0] = HIS_PIPE;
    for (unsigned i = 1; i < OT_VI_MAX_WDR_FRAME_NUM; i++)
        fus.pipe_id[i] = -1;
    MPI_CHECK(p_ss_mpi_vi_set_wdr_fusion_grp_attr(0, &fus));

    memset(&pipe, 0, sizeof(pipe));
    pipe.pipe_bypass_mode = OT_VI_PIPE_BYPASS_NONE;
    pipe.isp_bypass = TD_FALSE;
    pipe.size.width = s->width;
    pipe.size.height = s->height;
    pipe.pixel_format = s->raw_fmt;
    pipe.compress_mode = OT_COMPRESS_MODE_NONE;
    pipe.frame_rate_ctrl.src_frame_rate = -1;
    pipe.frame_rate_ctrl.dst_frame_rate = -1;
    MPI_CHECK(p_ss_mpi_vi_create_pipe(HIS_PIPE, &pipe));
    MPI_CHECK(p_ss_mpi_vi_start_pipe(HIS_PIPE));
    ctx->vi_pipe_up = true;

    /* The ISP takes its HDR attribute (dynamic range) from VI chn 0, so the
     * channel is set up before ss_mpi_isp_mem_init. */
    memset(&chn, 0, sizeof(chn));
    chn.size.width = s->width;
    chn.size.height = s->height;
    chn.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    chn.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    chn.video_format = OT_VIDEO_FORMAT_LINEAR;
    chn.compress_mode = OT_COMPRESS_MODE_NONE;
    chn.depth = 0;
    chn.frame_rate_ctrl.src_frame_rate = -1;
    chn.frame_rate_ctrl.dst_frame_rate = -1;
    MPI_CHECK(p_ss_mpi_vi_set_chn_attr(HIS_PIPE, 0, &chn));
    MPI_CHECK(p_ss_mpi_vi_enable_chn(HIS_PIPE, 0));
    ctx->vi_chn_up = true;

    if (isp_start(ctx) != RSS_OK)
        return RSS_ERR_IO;
    return RSS_OK;
}

/* ── VPSS: created with the first encoder channel ── */

static int vpss_up(rss_hal_ctx_t *ctx)
{
    const his_sensor_t *s = ctx->sns;
    ot_vpss_grp_attr ga;
    ot_mpp_chn src = {.mod_id = OT_ID_VI, .dev_id = HIS_PIPE, .chn_id = 0};
    ot_mpp_chn dst = {.mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = 0};

    if (ctx->vpss_up)
        return RSS_OK;
    memset(&ga, 0, sizeof(ga));
    ga.max_width = s->width;
    ga.max_height = s->height;
    ga.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    ga.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    ga.frame_rate.src_frame_rate = -1;
    ga.frame_rate.dst_frame_rate = -1;
    MPI_CHECK(p_ss_mpi_vpss_create_grp(HIS_VPSS_GRP, &ga));
    MPI_CHECK(p_ss_mpi_vpss_start_grp(HIS_VPSS_GRP));
    MPI_CHECK(p_ss_mpi_sys_bind(&src, &dst));
    ctx->vpss_up = true;
    return RSS_OK;
}

/* ── VB / system ── */

static int sys_up(rss_hal_ctx_t *ctx)
{
    const his_sensor_t *s = ctx->sns;
    ot_vb_cfg vb;
    const char *e = getenv("RSS_HISI_VB_CNT");
    /*
     * Two blocks of the full NV12 frame. Three blocks failed VENC creation
     * with ERR_VENC_NO_MEM in the 28 MB MMZ of the HQ-X06 and two worked.
     * shortcut: one pool sized for the sensor frame; a board with more MMZ
     * can raise RSS_HISI_VB_CNT.
     */
    unsigned cnt = e ? (unsigned)strtoul(e, NULL, 10) : 2;

    memset(&vb, 0, sizeof(vb));
    vb.max_pool_cnt = 2;
    /*
     * Linear NV12, 8 bit, no compression, 64 byte stride: 5529600 bytes at
     * 2560x1440, the size majestic used. Not ot_common_get_pic_buf_size():
     * that header inline needs memset_s from libsecurec at link time.
     */
    vb.common_pool[0].blk_size = (uint64_t)((s->width + 63u) & ~63u) * s->height * 3 / 2;
    vb.common_pool[0].blk_cnt = cnt ? cnt : 2;
    /*
     * shortcut: a second pool of 3 blocks for the sub stream, sized for a
     * quarter of the sensor width and height (640x360 here); a bigger sub
     * stream takes blocks from pool 0. Size it from the stream config when
     * the config reaches init.
     */
    vb.common_pool[1].blk_size = (uint64_t)((s->width / 4 + 63u) & ~63u) * (s->height / 4) * 3 / 2;
    vb.common_pool[1].blk_cnt = 3;

    /*
     * A left-over session (crashed daemon) holds the pools; ignore the result.
     * rvd must be the first MPP user in the system: this exit would break any
     * other process that already has MPP open.
     */
    p_ss_mpi_sys_exit();
    p_ss_mpi_vb_exit();
    MPI_CHECK(p_ss_mpi_vb_set_cfg(&vb));
    MPI_CHECK(p_ss_mpi_vb_init());
    ctx->vb_up = true;
    MPI_CHECK(p_ss_mpi_sys_init());
    ctx->sys_up = true;

    /* VI and VPSS online: no raw or VI chn frames in DDR. Offline, the VI
     * pipe and chn 0 took the 2 big blocks and starved VPSS (prepare vb
     * failed, get vb fail). */
    ot_vi_vpss_mode vm;
    memset(&vm, 0, sizeof(vm));
    vm.mode[HIS_PIPE] = OT_VI_ONLINE_VPSS_ONLINE; /* the other pipes allow only offline (0/1) */
    MPI_CHECK(p_ss_mpi_sys_set_vi_vpss_mode(&vm));
    HAL_LOG_INFO("MPP up: VB %u x %llu bytes", vb.common_pool[0].blk_cnt,
                 (unsigned long long)vb.common_pool[0].blk_size);
    return RSS_OK;
}

/* ── lifecycle ── */

static void his_teardown(rss_hal_ctx_t *ctx)
{
    ot_mpp_chn src = {.mod_id = OT_ID_VI, .dev_id = HIS_PIPE, .chn_id = 0};
    ot_mpp_chn dst = {.mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = 0};

    if (ctx->vpss_up) {
        p_ss_mpi_sys_unbind(&src, &dst);
        p_ss_mpi_vpss_stop_grp(HIS_VPSS_GRP);
        p_ss_mpi_vpss_destroy_grp(HIS_VPSS_GRP);
        ctx->vpss_up = false;
    }
    if (ctx->vi_chn_up) {
        p_ss_mpi_vi_disable_chn(HIS_PIPE, 0);
        ctx->vi_chn_up = false;
    }
    if (ctx->isp_up) {
        p_ss_mpi_isp_exit(HIS_PIPE);
        if (ctx->isp_thr_on)
            pthread_join(ctx->isp_thr, NULL);
        ctx->isp_thr_on = false;
        ctx->isp_up = false;
    }
    if (ctx->vi_pipe_up) {
        p_ss_mpi_vi_stop_pipe(HIS_PIPE);
        p_ss_mpi_vi_destroy_pipe(HIS_PIPE);
        ctx->vi_pipe_up = false;
    }
    if (ctx->vi_dev_up) {
        p_ss_mpi_vi_unbind(HIS_VI_DEV, HIS_PIPE); /* a bound dev cannot be disabled */
        p_ss_mpi_vi_disable_dev(HIS_VI_DEV);
        ctx->vi_dev_up = false;
    }
    if (ctx->sns_up) {
        ctx->sns_obj->pfn_un_register_callback(HIS_PIPE, &ctx->ae_lib, &ctx->awb_lib);
        p_ss_mpi_ae_unregister(HIS_PIPE, &ctx->ae_lib);
        p_ss_mpi_awb_unregister(HIS_PIPE, &ctx->awb_lib);
        ctx->sns_up = false;
    }
    if (ctx->sys_up) {
        p_ss_mpi_sys_exit();
        ctx->sys_up = false;
    }
    if (ctx->vb_up) {
        p_ss_mpi_vb_exit();
        ctx->vb_up = false;
    }
    /* The sensor library stays mapped: its callbacks are registered in the ISP
     * library for the life of the process. The kernel modules are never
     * unloaded (rmmod with MPP pools held froze the HQ-X06). */
}

static int his_init(void *vctx, const rss_multi_sensor_config_t *multi_cfg)
{
    rss_hal_ctx_t *ctx = vctx;
    const rss_sensor_config_t *sc =
        multi_cfg && multi_cfg->sensor_count > 0 ? &multi_cfg->sensors[0] : NULL;
    const char *name = sc && sc->name[0] ? sc->name : "os04d10";
    td_u64 pts = 0;
    int ret = RSS_ERR_NOENT;

    pthread_mutex_lock(&ctx->lock);
    if (ctx->inited) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_BUSY;
    }
    for (size_t i = 0; i < sizeof(his_sensors) / sizeof(his_sensors[0]); i++) {
        if (strcmp(his_sensors[i].name, name) == 0)
            ctx->sns = &his_sensors[i];
    }
    if (!ctx->sns) {
        HAL_LOG_ERR("sensor %s has no row in his_sensors", name);
        goto fail;
    }
    ctx->i2c_bus = sc ? sc->i2c_adapter : 0;
    if ((ret = mpi_load()) != RSS_OK || (ret = sys_up(ctx)) != RSS_OK ||
        (ret = sensor_load(ctx)) != RSS_OK || (ret = sensor_register(ctx)) != RSS_OK ||
        (ret = mipi_start(ctx->sns)) != RSS_OK || (ret = vi_start(ctx)) != RSS_OK)
        goto fail;
    /* shortcut: the offset is measured once, so it drifts if the MPP clock and
     * CLOCK_MONOTONIC differ in rate; re-measure per start if that shows. */
    p_ss_mpi_sys_get_cur_pts(&pts);
    ctx->pts_offset_us = (int64_t)pts - his_mono_us();
    ctx->inited = true;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
fail:
    his_teardown(ctx);
    ctx->sns = NULL;
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

/*
 * Take channel i down: release a held stream (VENC refuses to destroy a channel
 * that still has one), stop, unbind, destroy, then disable its VPSS channel.
 * Called with ctx->lock held.
 */
static void chn_destroy_locked(rss_hal_ctx_t *ctx, int i)
{
    his_chn_t *c = &ctx->chn[i];
    ot_mpp_chn src = {.mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = i};
    ot_mpp_chn dst = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = i};
    td_s32 r;

    if (c->held)
        p_ss_mpi_venc_release_stream(i, &c->stream);
    if (c->started)
        p_ss_mpi_venc_stop_chn(i);
    p_ss_mpi_sys_unbind(&src, &dst);
    r = p_ss_mpi_venc_destroy_chn(i);
    if (r != TD_SUCCESS)
        HAL_LOG_ERR("venc destroy chn %d failed: 0x%08x", i, (unsigned)r);
    p_ss_mpi_vpss_disable_chn(HIS_VPSS_GRP, i);
    memset(c, 0, sizeof(*c));
    c->fd = -1;
}

static int his_deinit(void *vctx)
{
    rss_hal_ctx_t *ctx = vctx;

    pthread_mutex_lock(&ctx->lock);
    for (int i = 0; i < HIS_MAX_CHN; i++) {
        if (ctx->chn[i].open)
            chn_destroy_locked(ctx, i);
    }
    if (ctx->inited)
        his_teardown(ctx);
    ctx->inited = false;
    ctx->sns = NULL;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static const rss_hal_caps_t *his_get_caps(void *vctx)
{
    return &((rss_hal_ctx_t *)vctx)->caps;
}

static int his_sys_get_timestamp(void *vctx, int64_t *ts)
{
    (void)vctx;
    if (!ts)
        return RSS_ERR_INVAL;
    *ts = his_mono_us();
    return RSS_OK;
}

/* ── framesource: none ──
 * VI, VPSS and the bind are owned by init and enc_create_channel, so rvd's
 * framesource steps have nothing to do. They still run (rvd calls them even
 * when has_framesource is false), so answer OK instead of RSS_ERR_NOTSUP. */
static int his_fs_create(void *vctx, int chn, const rss_fs_config_t *cfg)
{
    (void)vctx;
    (void)chn;
    (void)cfg;
    return RSS_OK;
}

static int his_fs_chn_nop(void *vctx, int chn)
{
    (void)vctx;
    (void)chn;
    return RSS_OK;
}

static int his_fs_depth_nop(void *vctx, int chn, int depth)
{
    (void)vctx;
    (void)chn;
    (void)depth;
    return RSS_OK;
}

/* ── encoder ── */

/* Frames per second of a channel config, 15 when it does not say. */
static uint32_t cfg_fps(const rss_video_config_t *cfg)
{
    uint32_t fps = cfg->fps_den ? cfg->fps_num / cfg->fps_den : 0;

    return fps ? fps : 15;
}

static void fill_rc(ot_venc_chn_attr *a, ot_payload_type pt, rss_rc_mode_t mode,
                    const rss_video_config_t *cfg, uint32_t bitrate)
{
    uint32_t fps = cfg_fps(cfg);
    uint32_t gop = cfg->gop_length ? cfg->gop_length : fps * 2;
    uint32_t kbps = bitrate / 1000;
    bool h265 = pt == OT_PT_H265;

    if (kbps < 2)
        kbps = 2;
    /*
     * CBR and VBR are mapped as they are named; every other mode is VBR with
     * the same ceiling. shortcut: no AVBR/QVBR/FIXQP mapping yet; add them
     * with the ISP/scene work.
     */
    switch (mode) {
    case RSS_RC_CBR:
        a->rc_attr.rc_mode = h265 ? OT_VENC_RC_MODE_H265_CBR : OT_VENC_RC_MODE_H264_CBR;
        a->rc_attr.h264_cbr.gop = gop; /* h265_cbr has the same layout */
        a->rc_attr.h264_cbr.stats_time = 1;
        a->rc_attr.h264_cbr.src_frame_rate = fps;
        a->rc_attr.h264_cbr.dst_frame_rate = fps;
        a->rc_attr.h264_cbr.bit_rate = kbps;
        break;
    default:
        a->rc_attr.rc_mode = h265 ? OT_VENC_RC_MODE_H265_VBR : OT_VENC_RC_MODE_H264_VBR;
        a->rc_attr.h264_vbr.gop = gop;
        a->rc_attr.h264_vbr.stats_time = 1;
        a->rc_attr.h264_vbr.src_frame_rate = fps;
        a->rc_attr.h264_vbr.dst_frame_rate = fps;
        /* a live bitrate change must not stay under an older, lower ceiling */
        a->rc_attr.h264_vbr.max_bit_rate =
            cfg->max_bitrate / 1000 > kbps ? cfg->max_bitrate / 1000 : kbps;
        break;
    }
}

static int his_enc_create_channel(void *vctx, int chn, const rss_video_config_t *cfg)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    ot_vpss_chn_attr va;
    ot_venc_chn_attr ea;
    ot_payload_type pt;
    ot_mpp_chn src = {.mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = chn};
    ot_mpp_chn dst = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = chn};
    uint32_t fps;
    int ret;

    if (!c || !cfg || !ctx->inited)
        return RSS_ERR_INVAL;
    if (cfg->codec != RSS_CODEC_H264 && cfg->codec != RSS_CODEC_H265)
        return RSS_ERR_NOTSUP;
    pthread_mutex_lock(&ctx->lock);
    if (c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_BUSY;
    }
    if ((ret = vpss_up(ctx)) != RSS_OK)
        goto out;
    pt = cfg->codec == RSS_CODEC_H265 ? OT_PT_H265 : OT_PT_H264;
    fps = cfg->fps_den ? cfg->fps_num / cfg->fps_den : 15;

    memset(&va, 0, sizeof(va));
    va.width = cfg->width;
    va.height = cfg->height;
    va.depth = 0;
    va.chn_mode = OT_VPSS_CHN_MODE_USER;
    va.video_format = OT_VIDEO_FORMAT_LINEAR;
    va.dynamic_range = OT_DYNAMIC_RANGE_SDR8;
    va.pixel_format = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    va.compress_mode = OT_COMPRESS_MODE_NONE;
    va.frame_rate.src_frame_rate = (td_s32)ctx->sns->fps;
    va.frame_rate.dst_frame_rate = (td_s32)(fps ? fps : 15);
    va.aspect_ratio.mode = OT_ASPECT_RATIO_NONE;
    ret = RSS_ERR_IO;
    if (p_ss_mpi_vpss_set_chn_attr(HIS_VPSS_GRP, chn, &va) != TD_SUCCESS ||
        p_ss_mpi_vpss_enable_chn(HIS_VPSS_GRP, chn) != TD_SUCCESS) {
        HAL_LOG_ERR("vpss chn %d %ux%u failed", chn, cfg->width, cfg->height);
        goto out;
    }

    memset(&ea, 0, sizeof(ea));
    ea.venc_attr.type = pt;
    ea.venc_attr.max_pic_width = cfg->width;
    ea.venc_attr.max_pic_height = cfg->height;
    ea.venc_attr.pic_width = cfg->width;
    ea.venc_attr.pic_height = cfg->height;
    /* The smallest stream buffer h265e/h264e accept: half the YUV420 frame,
     * w*h*3/4 (2.7 MB at 2560x1440). The MMZ is small. */
    ea.venc_attr.buf_size = (cfg->width * cfg->height * 3 / 4 + 63) & ~63u;
    ea.venc_attr.profile =
        cfg->codec == RSS_CODEC_H264 ? (cfg->profile < 0 ? 1 : (uint32_t)cfg->profile) : 0;
    ea.venc_attr.is_by_frame = TD_TRUE;
    if (pt == OT_PT_H265) {
        ea.venc_attr.h265_attr.rcn_ref_share_buf_en = TD_FALSE;
        ea.venc_attr.h265_attr.frame_buf_ratio = 70;
    } else {
        ea.venc_attr.h264_attr.rcn_ref_share_buf_en = TD_FALSE;
        ea.venc_attr.h264_attr.frame_buf_ratio = 70;
    }
    fill_rc(&ea, pt, cfg->rc_mode, cfg, cfg->bitrate);
    ea.gop_attr.gop_mode = OT_VENC_GOP_MODE_NORMAL_P;
    ea.gop_attr.normal_p.ip_qp_delta = cfg->ip_delta >= 0 ? cfg->ip_delta : 2;

    if (p_ss_mpi_venc_create_chn(chn, &ea) != TD_SUCCESS) {
        HAL_LOG_ERR("venc create chn %d failed", chn);
        p_ss_mpi_vpss_disable_chn(HIS_VPSS_GRP, chn);
        goto out;
    }
    if (p_ss_mpi_sys_bind(&src, &dst) != TD_SUCCESS) {
        HAL_LOG_ERR("bind vpss %d -> venc %d failed", chn, chn);
        p_ss_mpi_venc_destroy_chn(chn);
        p_ss_mpi_vpss_disable_chn(HIS_VPSS_GRP, chn);
        goto out;
    }
    c->cfg = *cfg;
    c->fd = p_ss_mpi_venc_get_fd(chn);
    c->open = true;
    ret = RSS_OK;
out:
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_enc_destroy_channel(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (!c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    chn_destroy_locked(ctx, chn);
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_enc_start(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    ot_venc_start_param sp = {.recv_pic_num = -1};
    td_s32 r;

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (!c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    r = c->started ? TD_SUCCESS : p_ss_mpi_venc_start_chn(chn, &sp);
    if (r == TD_SUCCESS)
        c->started = true;
    pthread_mutex_unlock(&ctx->lock);
    if (r != TD_SUCCESS) {
        HAL_LOG_ERR("venc start chn %d failed: 0x%08x", chn, (unsigned)r);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

static int his_enc_stop(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    td_s32 r;

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (!c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    r = c->started ? p_ss_mpi_venc_stop_chn(chn) : TD_SUCCESS;
    if (r == TD_SUCCESS)
        c->started = false;
    pthread_mutex_unlock(&ctx->lock);
    if (r != TD_SUCCESS) {
        HAL_LOG_ERR("venc stop chn %d failed: 0x%08x", chn, (unsigned)r);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

static int his_enc_poll(void *vctx, int chn, uint32_t timeout_ms)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    struct pollfd pfd;
    int r, fd = -1;

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (c->started)
        fd = c->fd;
    pthread_mutex_unlock(&ctx->lock);
    if (fd < 0)
        return RSS_ERR_INVAL;
    pfd.fd = fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    r = poll(&pfd, 1, (int)timeout_ms);
    if (r < 0)
        return errno == EINTR ? RSS_ERR_TIMEOUT : RSS_ERR_IO;
    return r == 0 ? RSS_ERR_TIMEOUT : RSS_OK;
}

static rss_nal_type_t his_nal_type(rss_codec_t codec, const ot_venc_data_type *t)
{
    if (codec == RSS_CODEC_H265) {
        switch (t->h265_type) {
        case OT_VENC_H265_NALU_VPS:
            return RSS_NAL_H265_VPS;
        case OT_VENC_H265_NALU_SPS:
            return RSS_NAL_H265_SPS;
        case OT_VENC_H265_NALU_PPS:
            return RSS_NAL_H265_PPS;
        case OT_VENC_H265_NALU_SEI:
            return RSS_NAL_H265_SEI;
        case OT_VENC_H265_NALU_IDR_SLICE:
            return RSS_NAL_H265_IDR;
        case OT_VENC_H265_NALU_B_SLICE:
        case OT_VENC_H265_NALU_P_SLICE:
        case OT_VENC_H265_NALU_I_SLICE:
            return RSS_NAL_H265_SLICE;
        default:
            return RSS_NAL_UNKNOWN;
        }
    }
    switch (t->h264_type) {
    case OT_VENC_H264_NALU_SPS:
        return RSS_NAL_H264_SPS;
    case OT_VENC_H264_NALU_PPS:
        return RSS_NAL_H264_PPS;
    case OT_VENC_H264_NALU_SEI:
        return RSS_NAL_H264_SEI;
    case OT_VENC_H264_NALU_IDR_SLICE:
        return RSS_NAL_H264_IDR;
    case OT_VENC_H264_NALU_B_SLICE:
    case OT_VENC_H264_NALU_P_SLICE:
    case OT_VENC_H264_NALU_I_SLICE:
        return RSS_NAL_H264_SLICE;
    default:
        return RSS_NAL_UNKNOWN;
    }
}

static int his_enc_get_frame(void *vctx, int chn, rss_frame_t *frame)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    ot_venc_chn_status st;
    uint32_t n;
    td_s32 r;

    if (!c || !c->started || !frame)
        return RSS_ERR_INVAL;
    if (c->held)
        return RSS_ERR_BUSY;
    memset(&st, 0, sizeof(st));
    if (p_ss_mpi_venc_query_status(chn, &st) != TD_SUCCESS)
        return RSS_ERR_IO;
    if (st.cur_packs == 0)
        return -EAGAIN;
    memset(&c->stream, 0, sizeof(c->stream));
    c->stream.pack = c->packs;
    c->stream.pack_cnt = st.cur_packs < HIS_MAX_PACKS ? st.cur_packs : HIS_MAX_PACKS;
    r = p_ss_mpi_venc_get_stream(chn, &c->stream, 0);
    if (r != TD_SUCCESS)
        return -EAGAIN;
    c->held = true;

    n = c->stream.pack_cnt;
    frame->is_key = false;
    for (uint32_t i = 0; i < n; i++) {
        const ot_venc_pack *p = &c->packs[i];

        c->nals[i].data = p->addr + p->offset;
        c->nals[i].length = p->len > p->offset ? p->len - p->offset : 0;
        c->nals[i].type = his_nal_type(c->cfg.codec, &p->data_type);
        c->nals[i].frame_end = (i + 1 == n);
        if (c->nals[i].type == RSS_NAL_H264_IDR || c->nals[i].type == RSS_NAL_H265_IDR)
            frame->is_key = true;
    }
    frame->nals = c->nals;
    frame->nal_count = n;
    frame->codec = c->cfg.codec;
    frame->timestamp = (int64_t)c->packs[0].pts - ctx->pts_offset_us;
    frame->seq = c->seq++;
    frame->_priv = c;
    return RSS_OK;
}

static int his_enc_release_frame(void *vctx, int chn, rss_frame_t *frame)
{
    his_chn_t *c = get_chn(vctx, chn);

    (void)frame;
    if (!c || !c->held)
        return RSS_ERR_INVAL;
    p_ss_mpi_venc_release_stream(chn, &c->stream);
    c->held = false;
    return RSS_OK;
}

static int his_enc_request_idr(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    his_chn_t *c = get_chn(ctx, chn);
    td_s32 r = TD_FAILURE;

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (c->open)
        r = p_ss_mpi_venc_request_idr(chn, TD_TRUE);
    pthread_mutex_unlock(&ctx->lock);
    if (r != TD_SUCCESS) {
        HAL_LOG_ERR("venc request idr chn %d failed: 0x%08x", chn, (unsigned)r);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

/* Re-send the channel attributes with the rate control rebuilt from c->cfg. */
static int his_apply_rc(his_chn_t *c, int chn)
{
    ot_venc_chn_attr a;

    MPI_CHECK(p_ss_mpi_venc_get_chn_attr(chn, &a));
    fill_rc(&a, c->cfg.codec == RSS_CODEC_H265 ? OT_PT_H265 : OT_PT_H264, c->cfg.rc_mode, &c->cfg,
            c->cfg.bitrate);
    MPI_CHECK(p_ss_mpi_venc_set_chn_attr(chn, &a));
    return RSS_OK;
}

/* Change one rate control field of an open channel and re-send the attributes. */
static int his_rc_update(rss_hal_ctx_t *ctx, int chn, rss_rc_mode_t *mode, uint32_t *bitrate,
                         uint32_t *gop)
{
    his_chn_t *c = get_chn(ctx, chn);
    int ret = RSS_ERR_INVAL;

    if (!c)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (c->open) {
        if (mode)
            c->cfg.rc_mode = *mode;
        if (bitrate)
            c->cfg.bitrate = *bitrate;
        if (gop)
            c->cfg.gop_length = *gop;
        ret = his_apply_rc(c, chn);
    }
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_enc_set_rc_mode(void *vctx, int chn, rss_rc_mode_t mode, uint32_t bitrate)
{
    return his_rc_update(vctx, chn, &mode, &bitrate, NULL);
}

static int his_enc_set_bitrate(void *vctx, int chn, uint32_t bitrate)
{
    return his_rc_update(vctx, chn, NULL, &bitrate, NULL);
}

static int his_enc_set_gop(void *vctx, int chn, uint32_t gop)
{
    return gop ? his_rc_update(vctx, chn, NULL, NULL, &gop) : RSS_ERR_INVAL;
}

static int his_enc_get_channel_attr(void *vctx, int chn, rss_video_config_t *cfg)
{
    his_chn_t *c = get_chn(vctx, chn);

    if (!c || !c->open || !cfg)
        return RSS_ERR_INVAL;
    *cfg = c->cfg;
    return RSS_OK;
}

static int his_enc_get_fps(void *vctx, int chn, uint32_t *num, uint32_t *den)
{
    his_chn_t *c = get_chn(vctx, chn);

    if (!c || !c->open || !num || !den)
        return RSS_ERR_INVAL;
    *num = c->cfg.fps_num;
    *den = c->cfg.fps_den;
    return RSS_OK;
}

static int his_enc_get_gop(void *vctx, int chn, uint32_t *gop)
{
    his_chn_t *c = get_chn(vctx, chn);

    if (!c || !c->open || !gop)
        return RSS_ERR_INVAL;
    *gop = c->cfg.gop_length;
    return RSS_OK;
}

static const rss_hal_ops_t his_ops = {
    .init = his_init,
    .deinit = his_deinit,
    .get_caps = his_get_caps,
    .sys_get_timestamp = his_sys_get_timestamp,
    .fs_create_channel = his_fs_create,
    .fs_destroy_channel = his_fs_chn_nop,
    .fs_enable_channel = his_fs_chn_nop,
    .fs_disable_channel = his_fs_chn_nop,
    .fs_set_fifo = his_fs_depth_nop,
    .fs_set_frame_depth = his_fs_depth_nop,
    .enc_create_channel = his_enc_create_channel,
    .enc_destroy_channel = his_enc_destroy_channel,
    .enc_start = his_enc_start,
    .enc_stop = his_enc_stop,
    .enc_poll = his_enc_poll,
    .enc_get_frame = his_enc_get_frame,
    .enc_release_frame = his_enc_release_frame,
    .enc_request_idr = his_enc_request_idr,
    .enc_set_rc_mode = his_enc_set_rc_mode,
    .enc_set_bitrate = his_enc_set_bitrate,
    .enc_set_gop = his_enc_set_gop,
    .enc_get_gop_attr = his_enc_get_gop,
    .enc_get_channel_attr = his_enc_get_channel_attr,
    .enc_get_fps = his_enc_get_fps,
    /* TODO: OSD, motion (IVS), IR-cut, ISP tuning, audio, JPEG. */
};

/* ── public API ── */

rss_hal_ctx_t *rss_hal_create_backend(const char *backend)
{
    rss_hal_ctx_t *ctx;

    if (backend && strcmp(backend, "hisilicon") != 0 && strcmp(backend, "imp") != 0)
        return NULL;
    ctx = calloc(1, sizeof(*ctx));
    if (!ctx)
        return NULL;
    pthread_mutex_init(&ctx->lock, NULL);
    for (int i = 0; i < HIS_MAX_CHN; i++)
        ctx->chn[i].fd = -1;
    ctx->ops = &his_ops;
    ctx->caps.soc_name = HIS_PLATFORM_NAME;
    ctx->caps.sdk_version = "MPP";
    ctx->caps.max_fs_channels = 0;
    ctx->caps.max_enc_channels = HIS_MAX_CHN;
    ctx->caps.has_h265 = true;
    ctx->caps.has_set_bitrate = true;
    ctx->caps.max_sensors = 1;
    return ctx;
}

rss_hal_ctx_t *rss_hal_create(void)
{
    return rss_hal_create_backend("hisilicon");
}

void rss_hal_destroy(rss_hal_ctx_t *ctx)
{
    if (!ctx)
        return;
    pthread_mutex_destroy(&ctx->lock);
    free(ctx);
}

const rss_hal_ops_t *rss_hal_get_ops(rss_hal_ctx_t *ctx)
{
    return ctx ? ctx->ops : NULL;
}

int rss_hal_get_imp_version(char *buf, int size)
{
    if (!buf || size <= 0)
        return -EINVAL;
    snprintf(buf, (size_t)size, "MPP");
    return 0;
}

int rss_hal_get_sysutils_version(char *buf, int size)
{
    (void)buf;
    (void)size;
    return -1;
}

const char *rss_hal_get_cpu_info(void)
{
    return HIS_PLATFORM_NAME;
}

const char *rss_hal_get_platform_name(void)
{
    return HIS_PLATFORM_NAME;
}

void rss_hal_check_platform(const char *name)
{
    (void)name;
}

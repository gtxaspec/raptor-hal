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
 * Sequence and values are the ones that streamed H.265 2560x1440 on a Ruision
 * HQ-X06 under OpenIPC's majestic. Board data (the speaker amp gpio) comes from
 * /etc/hisi-board.conf; the other settings are in the README.
 *
 * Done: H.264/H.265, JPEG snapshots, flip (VPSS), OSD (RGN on VENC), motion
 * (software luma diff), audio in/out (inner codec), mic mute.
 * Not done yet (TODO): IR-cut, ISP tuning ops, privacy mask (RSS_OSD_COVER),
 * ao_flush_buf, ao_soft_mute, multi-sensor, WDR. Their ops are left NULL or
 * answer RSS_ERR_NOTSUP.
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
#include <stdatomic.h>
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
#include "ss_mpi_region.h"
#include "ss_mpi_sys_mem.h"
#include "ss_mpi_audio.h"
#include "ot_acodec.h"
#include "ss_mpi_sys_bind.h"
#include "ss_mpi_isp.h"
#include "ss_mpi_ae.h"
#include "ss_mpi_awb.h"
#include "ot_sns_ctrl.h"
#include "ot_mipi_rx.h"

#include "hal_log.h"
#include "raptor_hal.h"

#define HIS_PLATFORM_NAME "HI3516CV6XX"
#define HIS_VI_DEV 0
#define HIS_VID_CHN 2 /* video channels: two VPSS channels are enough for main and sub stream */
#define HIS_MAX_CHN 4 /* encoder channels: 2 video, then up to 2 JPEG snapshot channels */
#define HIS_PIPE 0
#define HIS_VPSS_GRP 0
#define HIS_MAX_PACKS 64
/* Reference frame compression in percent: 70 is the SDK minimum, and the lowest
 * MMZ use (3.8 MB per recon buffer at 2560x1440). */
#define HIS_REF_RATIO 70
#define HIS_MAX_OSD 16 /* regions in all, a board choice, not a limit of the SDK */
#define HIS_MIPI_DEV "/dev/ot_mipi_rx"
#define HIS_SNS_DIR "/usr/lib/sensors"
#define HIS_BOARD_CONF "/etc/hisi-board.conf"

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
    X(ss_mpi_vpss_get_chn_attr, td_s32, (ot_vpss_grp, ot_vpss_chn, ot_vpss_chn_attr *))            \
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
    X(ss_mpi_venc_get_jpeg_param, td_s32, (ot_venc_chn, ot_venc_jpeg_param *))                     \
    X(ss_mpi_venc_set_jpeg_param, td_s32, (ot_venc_chn, const ot_venc_jpeg_param *))               \
    X(ss_mpi_venc_get_chn_param, td_s32, (ot_venc_chn, ot_venc_chn_param *))                       \
    X(ss_mpi_venc_set_chn_param, td_s32, (ot_venc_chn, const ot_venc_chn_param *))                 \
    X(ss_mpi_vpss_get_chn_frame, td_s32,                                                           \
      (ot_vpss_grp, ot_vpss_chn, ot_video_frame_info *, td_s32))                                   \
    X(ss_mpi_vpss_release_chn_frame, td_s32,                                                       \
      (ot_vpss_grp, ot_vpss_chn, const ot_video_frame_info *))                                     \
    X(ss_mpi_sys_mmap_cached, td_void *, (td_phys_addr_t, td_u32))                                 \
    X(ss_mpi_sys_munmap, td_s32, (const td_void *, td_u32))                                        \
    X(ss_mpi_sys_flush_cache, td_s32, (td_phys_addr_t, td_void *, td_u32))                         \
    X(ss_mpi_rgn_create, td_s32, (ot_rgn_handle, const ot_rgn_attr *))                             \
    X(ss_mpi_rgn_destroy, td_s32, (ot_rgn_handle))                                                 \
    X(ss_mpi_rgn_attach_to_chn, td_s32,                                                            \
      (ot_rgn_handle, const ot_mpp_chn *, const ot_rgn_chn_attr *))                                \
    X(ss_mpi_rgn_detach_from_chn, td_s32, (ot_rgn_handle, const ot_mpp_chn *))                     \
    X(ss_mpi_rgn_set_bmp, td_s32, (ot_rgn_handle, const ot_bmp *))                                 \
    X(ss_mpi_rgn_set_chn_display_attr, td_s32,                                                     \
      (ot_rgn_handle, const ot_mpp_chn *, const ot_rgn_chn_attr *))                                \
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
    bool jpeg; /* a JPEG snapshot channel, fed from VPSS channel vsrc */
    int vsrc;
    uint8_t *jbuf; /* the JPEG packs joined into one frame */
    uint32_t jcap;
    rss_video_config_t cfg;
    int fd;
    ot_venc_stream stream;
    ot_venc_pack packs[HIS_MAX_PACKS];
    rss_nal_unit_t nals[HIS_MAX_PACKS];
    uint32_t seq;
} his_chn_t;

/* Audio state of one backend instance, see the audio section. */
struct his_audio {
    pthread_mutex_t lock; /* orders enable, disable and send between rad's threads */
    int acodec_fd;
    int ai_vol, ao_vol;
    bool ai_on, ao_on, sys;
    int spk_gpio; /* speaker amp enable, -1 = none */
    bool spk_active_low;
    ot_audio_frame ai_fr;
    ot_aec_frame ai_aec;
};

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
    struct his_osd {
        bool used, attached, show;
        int w, h, x, y, layer, grp;
        int jchn; /* JPEG VENC channel it is also attached to, plus 1 (0: none) */
        uint32_t fg_alpha, bg_alpha;
    } osd[HIS_MAX_OSD];
    struct his_md *md;
    struct his_audio au;
    int hflip, vflip; /* applied as VPSS chn mirror/flip: the OS04D10 sensor has no flip */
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

static void osd_jpeg_detach(rss_hal_ctx_t *ctx, int jchn);
struct his_md;
static void md_stop(struct his_md *md);

/*
 * Take channel i down: release a held stream (VENC refuses to destroy a channel
 * that still has one), stop, unbind, destroy, then disable its VPSS channel.
 * A video channel first takes down the JPEG channel bound to its VPSS channel.
 * Called with ctx->lock held.
 */
static void chn_destroy_locked(rss_hal_ctx_t *ctx, int i)
{
    his_chn_t *c = &ctx->chn[i];
    ot_mpp_chn src = {
        .mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = c->jpeg ? c->vsrc : i};
    ot_mpp_chn dst = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = i};
    td_s32 r;

    if (!c->jpeg) {
        for (int j = HIS_VID_CHN; j < HIS_MAX_CHN; j++) {
            if (ctx->chn[j].open && ctx->chn[j].vsrc == i)
                chn_destroy_locked(ctx, j);
        }
    }
    if (c->held && !c->jpeg) /* a JPEG frame was copied out and released already */
        p_ss_mpi_venc_release_stream(i, &c->stream);
    if (c->started)
        p_ss_mpi_venc_stop_chn(i);
    if (c->jpeg)
        osd_jpeg_detach(ctx, i);
    p_ss_mpi_sys_unbind(&src, &dst);
    r = p_ss_mpi_venc_destroy_chn(i);
    if (r != TD_SUCCESS)
        HAL_LOG_ERR("venc destroy chn %d failed: 0x%08x", i, (unsigned)r);
    if (!c->jpeg)
        p_ss_mpi_vpss_disable_chn(HIS_VPSS_GRP, i);
    free(c->jbuf);
    memset(c, 0, sizeof(*c));
    c->fd = -1;
}

static int his_deinit(void *vctx)
{
    rss_hal_ctx_t *ctx = vctx;

    pthread_mutex_lock(&ctx->lock);
    if (ctx->md) /* the motion thread reads VPSS frames: stop it first */
        md_stop(ctx->md);
    /* JPEG channels (2, 3) go before the video channels they are bound to */
    for (int i = HIS_MAX_CHN - 1; i >= 0; i--) {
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

static void osd_chn_attr(const struct his_osd *o, ot_rgn_chn_attr *ca);

/*
 * A JPEG channel takes the OSD regions of the video stream it copies, so the
 * snapshot has the same text burned in. The regions are shared with the video
 * channel (one RGN handle, two attachments): a new bitmap shows on both. Called
 * with ctx->lock held.
 * shortcut: a region keeps one JPEG channel (o->jchn), so only the first JPEG
 * channel of a stream gets the OSD; give it a list if a second one is needed.
 */
static void osd_jpeg_attach(rss_hal_ctx_t *ctx, int jchn, int vsrc)
{
    ot_mpp_chn chn = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = jchn};

    for (int h = 0; h < HIS_MAX_OSD; h++) {
        struct his_osd *o = &ctx->osd[h];
        ot_rgn_chn_attr ca;

        if (!o->used || !o->attached || o->grp != vsrc || o->jchn)
            continue;
        osd_chn_attr(o, &ca);
        if (p_ss_mpi_rgn_attach_to_chn(h, &chn, &ca) == TD_SUCCESS)
            o->jchn = jchn + 1;
        else
            HAL_LOG_WARN("jpeg chn %d: osd region %d not attached", jchn, h);
    }
}

static void osd_jpeg_detach(rss_hal_ctx_t *ctx, int jchn)
{
    ot_mpp_chn chn = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = jchn};

    for (int h = 0; h < HIS_MAX_OSD; h++) {
        if (ctx->osd[h].used && ctx->osd[h].jchn == jchn + 1) {
            p_ss_mpi_rgn_detach_from_chn(h, &chn);
            ctx->osd[h].jchn = 0;
        }
    }
}

/*
 * JPEG snapshots: a JPEG VENC channel bound to the VPSS channel of the video
 * stream that has the same size. rvd starts it on demand and stops it after the
 * frame, so it only costs memory while it exists.
 */
static int his_jpeg_create(rss_hal_ctx_t *ctx, int chn, const rss_video_config_t *cfg)
{
    his_chn_t *c = get_chn(ctx, chn);
    ot_venc_chn_attr ea;
    ot_venc_jpeg_param jp;
    ot_mpp_chn dst = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = chn};
    int vsrc = -1, ret = RSS_ERR_IO;

    if (chn < HIS_VID_CHN) /* 0 and 1 are the video channels */
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    if (c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_BUSY;
    }
    for (int i = 0; i < HIS_VID_CHN; i++) {
        if (ctx->chn[i].open && ctx->chn[i].cfg.width == cfg->width &&
            ctx->chn[i].cfg.height == cfg->height)
            vsrc = i;
    }
    if (vsrc < 0) {
        HAL_LOG_ERR("jpeg chn %d: no video stream of %ux%u to take frames from", chn, cfg->width,
                    cfg->height);
        ret = RSS_ERR_NOENT;
        goto out;
    }
    memset(&ea, 0, sizeof(ea));
    ea.venc_attr.type = OT_PT_JPEG;
    ea.venc_attr.max_pic_width = cfg->width;
    ea.venc_attr.max_pic_height = cfg->height;
    ea.venc_attr.pic_width = cfg->width;
    ea.venc_attr.pic_height = cfg->height;
    /* jpege wants w*h bytes at least, both rounded up to 16 (3686400 at 2560x1440) */
    ea.venc_attr.buf_size =
        ((((cfg->width + 15) & ~15u) * ((cfg->height + 15) & ~15u)) + 63) & ~63u;
    ea.venc_attr.is_by_frame = TD_TRUE;
    ea.venc_attr.jpeg_attr.recv_mode = OT_VENC_PIC_RECV_SINGLE;
    if (p_ss_mpi_venc_create_chn(chn, &ea) != TD_SUCCESS) {
        HAL_LOG_ERR("venc create jpeg chn %d failed", chn);
        goto out;
    }
    memset(&jp, 0, sizeof(jp));
    if (p_ss_mpi_venc_get_jpeg_param(chn, &jp) == TD_SUCCESS) {
        jp.qfactor = cfg->init_qp > 0 && cfg->init_qp < 100 ? (uint32_t)cfg->init_qp : 75;
        if (p_ss_mpi_venc_set_jpeg_param(chn, &jp) != TD_SUCCESS)
            HAL_LOG_WARN("jpeg chn %d: qfactor %u not set", chn, jp.qfactor);
    }
    {
        /* The JPEG channel takes every frame VPSS sends it unless told
         * otherwise: at 2560x1440 that is 15 frames of up to 1.5 MB a second,
         * which overwrites rvd's 1.9 MB ring before a reader gets a whole one.
         * Thin it to the configured snapshot rate. */
        ot_venc_chn_param cp;
        const rss_video_config_t *vc = &ctx->chn[vsrc].cfg;
        int sfps = (int)cfg_fps(vc);
        int dfps = cfg->fps_den ? (int)(cfg->fps_num / cfg->fps_den) : 1;

        memset(&cp, 0, sizeof(cp));
        if (dfps > 0 && dfps < sfps && p_ss_mpi_venc_get_chn_param(chn, &cp) == TD_SUCCESS) {
            cp.frame_rate.src_frame_rate = sfps;
            cp.frame_rate.dst_frame_rate = dfps;
            if (p_ss_mpi_venc_set_chn_param(chn, &cp) != TD_SUCCESS)
                HAL_LOG_WARN("jpeg chn %d: frame rate %d/%d not set", chn, dfps, sfps);
        }
    }
    ot_mpp_chn src = {.mod_id = OT_ID_VPSS, .dev_id = HIS_VPSS_GRP, .chn_id = vsrc};
    if (p_ss_mpi_sys_bind(&src, &dst) != TD_SUCCESS) {
        HAL_LOG_ERR("bind vpss %d -> jpeg venc %d failed", vsrc, chn);
        p_ss_mpi_venc_destroy_chn(chn);
        goto out;
    }
    c->jcap = ea.venc_attr.buf_size;
    c->jbuf = malloc(c->jcap);
    if (!c->jbuf) {
        p_ss_mpi_sys_unbind(&src, &dst);
        p_ss_mpi_venc_destroy_chn(chn);
        ret = RSS_ERR_NOMEM;
        goto out;
    }
    osd_jpeg_attach(ctx, chn, vsrc);
    c->cfg = *cfg;
    c->jpeg = true;
    c->vsrc = vsrc;
    c->fd = p_ss_mpi_venc_get_fd(chn);
    c->open = true;
    ret = RSS_OK;
out:
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_jpeg_get_frame(rss_hal_ctx_t *ctx, his_chn_t *c, int chn, rss_frame_t *frame)
{
    ot_venc_chn_status st;
    uint32_t len = 0;

    memset(&st, 0, sizeof(st));
    if (p_ss_mpi_venc_query_status(chn, &st) != TD_SUCCESS)
        return RSS_ERR_IO;
    if (st.cur_packs == 0)
        return -EAGAIN;
    memset(&c->stream, 0, sizeof(c->stream));
    c->stream.pack = c->packs;
    c->stream.pack_cnt = st.cur_packs < HIS_MAX_PACKS ? st.cur_packs : HIS_MAX_PACKS;
    if (p_ss_mpi_venc_get_stream(chn, &c->stream, 0) != TD_SUCCESS)
        return -EAGAIN;
    if (c->stream.pack_cnt == 0) {
        p_ss_mpi_venc_release_stream(chn, &c->stream);
        return -EAGAIN;
    }
    for (uint32_t i = 0; i < c->stream.pack_cnt; i++) {
        uint32_t n =
            c->packs[i].len > c->packs[i].offset ? c->packs[i].len - c->packs[i].offset : 0;

        if (len + n > c->jcap) { /* a cut-off JPEG is not a snapshot */
            HAL_LOG_WARN("jpeg chn %d: frame is larger than the %u byte buffer", chn, c->jcap);
            p_ss_mpi_venc_release_stream(chn, &c->stream);
            return RSS_ERR_IO;
        }
        memcpy(c->jbuf + len, c->packs[i].addr + c->packs[i].offset, n);
        len += n;
    }
    frame->timestamp = (int64_t)c->packs[0].pts - ctx->pts_offset_us;
    p_ss_mpi_venc_release_stream(chn, &c->stream);
    c->nals[0].data = c->jbuf;
    c->nals[0].length = len;
    c->nals[0].type = RSS_NAL_JPEG_FRAME;
    c->nals[0].frame_end = true;
    frame->is_key = true;
    frame->nals = c->nals;
    frame->nal_count = 1;
    frame->codec = RSS_CODEC_JPEG;
    frame->seq = c->seq++;
    frame->_priv = c;
    c->held = true;
    return RSS_OK;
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
    td_bool ref_share;
    int ret;

    if (!c || !cfg || !ctx->inited)
        return RSS_ERR_INVAL;
    if (cfg->codec == RSS_CODEC_JPEG)
        return his_jpeg_create(ctx, chn, cfg);
    if (chn >= HIS_VID_CHN || (cfg->codec != RSS_CODEC_H264 && cfg->codec != RSS_CODEC_H265))
        return RSS_ERR_NOTSUP;
    pthread_mutex_lock(&ctx->lock);
    if (c->open) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_BUSY;
    }
    if ((ret = vpss_up(ctx)) != RSS_OK)
        goto out;
    pt = cfg->codec == RSS_CODEC_H265 ? OT_PT_H265 : OT_PT_H264;
    fps = cfg_fps(cfg);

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
    va.frame_rate.dst_frame_rate = (td_s32)fps;
    va.aspect_ratio.mode = OT_ASPECT_RATIO_NONE;
    va.mirror_en = ctx->hflip ? TD_TRUE : TD_FALSE;
    va.flip_en = ctx->vflip ? TD_TRUE : TD_FALSE;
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
    /*
     * Shared recon buffers save one 3.8 MB buffer at 2560x1440. Without that the
     * 28 MB MMZ has no room for the JPEG channel. RSS_HISI_REF_SHARE=0 turns it off.
     */
    {
        const char *e = getenv("RSS_HISI_REF_SHARE");

        ref_share = e && !atoi(e) ? TD_FALSE : TD_TRUE;
    }
    if (pt == OT_PT_H265) {
        ea.venc_attr.h265_attr.rcn_ref_share_buf_en = ref_share;
        ea.venc_attr.h265_attr.frame_buf_ratio = HIS_REF_RATIO;
    } else {
        ea.venc_attr.h264_attr.rcn_ref_share_buf_en = ref_share;
        ea.venc_attr.h264_attr.frame_buf_ratio = HIS_REF_RATIO;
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
    if (c->jpeg)
        return his_jpeg_get_frame(ctx, c, chn, frame);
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
    if (!c->jpeg) /* a JPEG frame was copied out and its stream released already */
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

/*
 * Flip. The OS04D10 sensor lib has no mirror/flip hook (pfn_mirror_flip is NULL),
 * so the picture is turned in VPSS, per channel. The state is kept for channels
 * created later (rvd sets flip before it opens the streams).
 */
static int his_set_flip(rss_hal_ctx_t *ctx, int h, int v) /* -1: keep that axis */
{
    int ret = RSS_OK;

    pthread_mutex_lock(&ctx->lock);
    if (h >= 0)
        ctx->hflip = h ? 1 : 0;
    if (v >= 0)
        ctx->vflip = v ? 1 : 0;
    for (int i = 0; i < HIS_MAX_CHN; i++) {
        ot_vpss_chn_attr va;

        if (!ctx->chn[i].open || ctx->chn[i].jpeg)
            continue;
        if (p_ss_mpi_vpss_get_chn_attr(HIS_VPSS_GRP, i, &va) != TD_SUCCESS)
            ret = RSS_ERR_IO;
        else {
            va.mirror_en = ctx->hflip ? TD_TRUE : TD_FALSE;
            va.flip_en = ctx->vflip ? TD_TRUE : TD_FALSE;
            if (p_ss_mpi_vpss_set_chn_attr(HIS_VPSS_GRP, i, &va) != TD_SUCCESS)
                ret = RSS_ERR_IO;
        }
    }
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_isp_set_hflip(void *vctx, int enable)
{
    return his_set_flip(vctx, enable, -1);
}

static int his_isp_set_vflip(void *vctx, int enable)
{
    return his_set_flip(vctx, -1, enable);
}

static int his_isp_get_hvflip(void *vctx, int *h, int *v)
{
    rss_hal_ctx_t *ctx = vctx;

    if (!h || !v)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    *h = ctx->hflip;
    *v = ctx->vflip;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

/*
 * OSD: one RGN overlay per region, attached to the VENC channel (rvd's OSD group
 * is the encoder channel number). Text is drawn by rod/rvd as BGRA and converted to
 * ARGB_1555 for the overlay (the VENC overlay takes no ARGB_8888 on this chip).
 * The overlay is applied inside VENC, after the VPSS flip.
 */
static struct his_osd *osd_get(rss_hal_ctx_t *ctx, int h)
{
    return ctx && h >= 0 && h < HIS_MAX_OSD && ctx->osd[h].used ? &ctx->osd[h] : NULL;
}

static void osd_chn_attr(const struct his_osd *o, ot_rgn_chn_attr *ca)
{
    memset(ca, 0, sizeof(*ca));
    ca->is_show = o->show ? TD_TRUE : TD_FALSE;
    ca->type = OT_RGN_OVERLAY;
    ca->attr.overlay_chn.point.x = o->x & ~1;
    ca->attr.overlay_chn.point.y = o->y & ~1;
    ca->attr.overlay_chn.fg_alpha = o->fg_alpha;
    ca->attr.overlay_chn.bg_alpha = o->bg_alpha;
    ca->attr.overlay_chn.layer = (uint32_t)o->layer;
}

static int his_osd_create_region(void *vctx, int *handle, const rss_osd_region_t *a)
{
    rss_hal_ctx_t *ctx = vctx;
    ot_rgn_attr ra;
    int i;

    if (!ctx || !handle || !a)
        return RSS_ERR_INVAL;
    /* shortcut: no OT_RGN_COVER (privacy mask) yet; rvd's COVER regions answer NOTSUP */
    if (a->type == RSS_OSD_COVER || a->type == RSS_OSD_PIC_RMEM)
        return RSS_ERR_NOTSUP;
    /* 4096 is rvd's own bound; the SDK's overlay limit is not checked here */
    if (a->type != RSS_OSD_PIC || a->width < 2 || a->height < 2 || a->width > 4096 ||
        a->height > 4096)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    for (i = 0; i < HIS_MAX_OSD && ctx->osd[i].used; i++)
        ;
    if (i == HIS_MAX_OSD) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_NOMEM;
    }
    memset(&ra, 0, sizeof(ra));
    ra.type = OT_RGN_OVERLAY;
    ra.attr.overlay.pixel_format = OT_PIXEL_FORMAT_ARGB_1555; /* VENC overlays reject ARGB_8888 */
    ra.attr.overlay.size.width = (a->width + 1) & ~1;
    ra.attr.overlay.size.height = (a->height + 1) & ~1;
    ra.attr.overlay.canvas_num = 2;
    if (p_ss_mpi_rgn_create(i, &ra) != TD_SUCCESS) {
        HAL_LOG_ERR("rgn create %d (%dx%d) failed", i, a->width, a->height);
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_IO;
    }
    memset(&ctx->osd[i], 0, sizeof(ctx->osd[i]));
    ctx->osd[i].used = true;
    ctx->osd[i].w = (int)ra.attr.overlay.size.width;
    ctx->osd[i].h = (int)ra.attr.overlay.size.height;
    ctx->osd[i].x = a->x;
    ctx->osd[i].y = a->y;
    ctx->osd[i].layer = a->layer;
    ctx->osd[i].fg_alpha = a->global_alpha_en ? a->fg_alpha : 255;
    ctx->osd[i].bg_alpha = a->global_alpha_en ? a->bg_alpha : 0;
    *handle = i;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_osd_destroy_region(void *vctx, int handle)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    if (o->jchn) {
        ot_mpp_chn jc = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = o->jchn - 1};

        p_ss_mpi_rgn_detach_from_chn(handle, &jc);
    }
    if (o->attached) {
        ot_mpp_chn chn = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = o->grp};

        p_ss_mpi_rgn_detach_from_chn(handle, &chn);
    }
    p_ss_mpi_rgn_destroy(handle);
    memset(o, 0, sizeof(*o));
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_osd_register_region(void *vctx, int handle, int grp)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;
    ot_mpp_chn chn = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = grp};
    ot_rgn_chn_attr ca;
    td_s32 r;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o || o->attached) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    osd_chn_attr(o, &ca);
    r = p_ss_mpi_rgn_attach_to_chn(handle, &chn, &ca);
    if (r != TD_SUCCESS) {
        HAL_LOG_ERR("rgn attach %d to chn %d failed: 0x%08x", handle, grp, (unsigned)r);
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_IO;
    }
    o->attached = true;
    o->grp = grp;
    /* rvd creates the JPEG channels before rod registers the regions, so
     * the JPEG copy of this stream takes the region here too */
    for (int j = HIS_VID_CHN; j < HIS_MAX_CHN; j++) {
        if (ctx->chn[j].open && ctx->chn[j].jpeg && ctx->chn[j].vsrc == grp) {
            osd_jpeg_attach(ctx, j, grp);
            break;
        }
    }
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_osd_unregister_region(void *vctx, int handle, int grp)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;
    ot_mpp_chn chn = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = grp};
    td_s32 r;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o || !o->attached) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    if (o->jchn) {
        ot_mpp_chn jc = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = o->jchn - 1};

        p_ss_mpi_rgn_detach_from_chn(handle, &jc);
        o->jchn = 0;
    }
    r = p_ss_mpi_rgn_detach_from_chn(handle, &chn);
    if (r == TD_SUCCESS)
        o->attached = false;
    pthread_mutex_unlock(&ctx->lock);
    if (r != TD_SUCCESS) {
        HAL_LOG_ERR("rgn detach %d from chn %d failed: 0x%08x", handle, grp, (unsigned)r);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

/* Push a region's position, layer, alpha and visibility to its channels. ctx->lock held. */
static int osd_apply_locked(rss_hal_ctx_t *ctx, int handle)
{
    struct his_osd *o = osd_get(ctx, handle);
    ot_mpp_chn chn;
    ot_rgn_chn_attr ca;

    if (!o)
        return RSS_ERR_INVAL;
    if (!o->attached)
        return RSS_OK;
    chn = (ot_mpp_chn){.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = o->grp};
    osd_chn_attr(o, &ca);
    MPI_CHECK(p_ss_mpi_rgn_set_chn_display_attr(handle, &chn, &ca));
    if (o->jchn) { /* the JPEG copy shows, hides and moves with it */
        ot_mpp_chn jc = {.mod_id = OT_ID_VENC, .dev_id = 0, .chn_id = o->jchn - 1};

        p_ss_mpi_rgn_set_chn_display_attr(handle, &jc, &ca);
    }
    return RSS_OK;
}

static int his_osd_set_region_attr(void *vctx, int handle, const rss_osd_region_t *a)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;
    int ret;

    if (!ctx || !a)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    o->x = a->x;
    o->y = a->y;
    o->layer = a->layer;
    if (a->global_alpha_en) {
        o->fg_alpha = a->fg_alpha;
        o->bg_alpha = a->bg_alpha;
    }
    ret = osd_apply_locked(ctx, handle);
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

/*
 * data is BGRA, o->w x o->h pixels. o->w and o->h are the region size rounded up
 * to even (the overlay needs even sizes), so the caller passes the rounded size.
 */
static int his_osd_update_region_data(void *vctx, int handle, const uint8_t *data)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;
    ot_bmp bmp;
    uint16_t *px;
    size_t n;
    int ret = RSS_OK;

    if (!ctx || !data)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    n = (size_t)o->w * (size_t)o->h;
    px = malloc(n * sizeof(*px));
    if (!px) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_NOMEM;
    }
    /* BGRA bytes to ARGB1555: the alpha keeps one bit, so the text edge is not smooth */
    for (size_t i = 0; i < n; i++) {
        const uint8_t *b = data + i * 4;

        px[i] = (uint16_t)((b[3] >= 128 ? 0x8000 : 0) | ((b[2] >> 3) << 10) | ((b[1] >> 3) << 5) |
                           (b[0] >> 3));
    }
    bmp.pixel_format = OT_PIXEL_FORMAT_ARGB_1555;
    bmp.width = (uint32_t)o->w;
    bmp.height = (uint32_t)o->h;
    bmp.data = px;
    if (p_ss_mpi_rgn_set_bmp(handle, &bmp) != TD_SUCCESS) {
        HAL_LOG_ERR("rgn set_bmp %d failed", handle);
        ret = RSS_ERR_IO;
    }
    pthread_mutex_unlock(&ctx->lock);
    free(px);
    return ret;
}

static int his_osd_show_region(void *vctx, int handle, int grp, int show, int layer)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_osd *o;
    int ret;

    (void)grp;
    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    o = osd_get(ctx, handle);
    if (!o) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    o->show = show ? true : false;
    if (layer > 0)
        o->layer = layer - 1; /* rvd passes the layer plus one */
    ret = osd_apply_locked(ctx, handle);
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_osd_show(void *vctx, int handle, int grp, bool show)
{
    return his_osd_show_region(vctx, handle, grp, show, 0);
}

static int his_osd_nop(void *vctx, int a)
{
    (void)vctx;
    (void)a;
    return RSS_OK;
}

static int his_osd_set_pool_size(void *vctx, uint32_t bytes)
{
    (void)vctx;
    (void)bytes;
    return RSS_OK;
}

/*
 * Motion detection: software luma difference on a VPSS channel frame, with the
 * IVE/MD hardware left out (open_ive is not loaded here, and loading modules
 * has frozen this board). The 640x360 sub stream's channel is held at depth 1
 * and read every skip_frame_count+1 frames. Each ROI of rvd's grid compares its
 * luma with a slow running background; more than 2 % of the pixels off by more
 * than the sensitivity threshold is motion.
 * shortcut: no blob/background-model quality of the IVE MD; a lamp switching on
 * reads as motion. Upgrade to ss_ivs_md when open_ive can be loaded safely.
 */
struct his_md {
    rss_ivs_move_param_t p;
    rss_ivs_move_result_t res;
    rss_ivs_move_result_t snap; /* the copy get_result hands out, stable until the next call */
    uint8_t *bg;
    int vchn;
    atomic_bool run;
    bool have_res, closing, depth_set;
    uint32_t old_depth; /* the VPSS channel depth before start, restored by stop */
    atomic_int users;   /* callers inside a wait; destroy_move drains them */
    pthread_t thr;
    pthread_mutex_t m;
    pthread_cond_t cv;
};

/* Compare one frame with the background and publish the result. */
static void md_process(struct his_md *md, const ot_video_frame *v)
{
    uint32_t w = v->width, h = v->height, stride = v->stride[0];
    rss_ivs_move_param_t p;
    rss_ivs_move_result_t res;
    uint8_t *y;

    pthread_mutex_lock(&md->m);
    p = md->p;
    pthread_mutex_unlock(&md->m);
    if (p.width <= 0 || p.height <= 0)
        return;
    y = p_ss_mpi_sys_mmap_cached(v->phys_addr[0], stride * h);
    if (!y)
        return;
    p_ss_mpi_sys_flush_cache(v->phys_addr[0], y, stride * h);
    if (!md->bg) {
        md->bg = malloc((size_t)w * h);
        if (!md->bg) {
            p_ss_mpi_sys_munmap(y, stride * h);
            return;
        }
        for (uint32_t j = 0; j < h; j++)
            memcpy(md->bg + (size_t)j * w, y + (size_t)j * stride, w);
    }
    memset(&res, 0, sizeof(res));
    for (int i = 0; i < p.roi_count && i < RSS_IVS_MAX_ROI; i++) {
        int thr = 40 - (p.sense[i] > 4 ? 4 : p.sense[i]) * 6;
        uint32_t sx = (uint32_t)p.roi[i].p0_x * w / (uint32_t)p.width;
        uint32_t ex = ((uint32_t)p.roi[i].p1_x + 1) * w / (uint32_t)p.width;
        uint32_t sy = (uint32_t)p.roi[i].p0_y * h / (uint32_t)p.height;
        uint32_t ey = ((uint32_t)p.roi[i].p1_y + 1) * h / (uint32_t)p.height;
        long cnt = 0, tot;

        if (ex > w)
            ex = w;
        if (ey > h)
            ey = h;
        if (ex <= sx || ey <= sy)
            continue;
        tot = (long)(ex - sx) * (long)(ey - sy);
        for (uint32_t j = sy; j < ey; j++) {
            for (uint32_t k = sx; k < ex; k++) {
                int c = y[(size_t)j * stride + k];
                uint8_t *b = &md->bg[(size_t)j * w + k];
                int d = c - *b;

                if (d > thr || d < -thr)
                    cnt++;
                *b = (uint8_t)(*b + (d >> 3));
            }
        }
        res.ret_roi[i] = cnt * 50 > tot ? 1 : 0;
    }
    p_ss_mpi_sys_munmap(y, stride * h);
    pthread_mutex_lock(&md->m);
    md->res = res;
    md->have_res = true;
    pthread_cond_signal(&md->cv);
    pthread_mutex_unlock(&md->m);
}

static void *md_thread(void *arg)
{
    struct his_md *md = arg;
    unsigned n = 0;

    while (md->run) {
        ot_video_frame_info fi;
        int skip;

        if (p_ss_mpi_vpss_get_chn_frame(HIS_VPSS_GRP, md->vchn, &fi, 1000) != TD_SUCCESS) {
            usleep(20000); /* the group or channel may be gone: do not spin */
            continue;
        }
        pthread_mutex_lock(&md->m);
        skip = md->p.skip_frame_count;
        pthread_mutex_unlock(&md->m);
        if (n++ % (unsigned)(skip < 0 ? 1 : skip + 1) == 0)
            md_process(md, &fi.video_frame);
        p_ss_mpi_vpss_release_chn_frame(HIS_VPSS_GRP, md->vchn, &fi);
    }
    return NULL;
}

/* Stop the thread and give the VPSS channel its old depth back. */
static void md_stop(struct his_md *md)
{
    ot_vpss_chn_attr va;

    if (!atomic_exchange(&md->run, false))
        return;
    pthread_join(md->thr, NULL);
    if (md->depth_set && p_ss_mpi_vpss_get_chn_attr(HIS_VPSS_GRP, md->vchn, &va) == TD_SUCCESS) {
        va.depth = md->old_depth;
        p_ss_mpi_vpss_set_chn_attr(HIS_VPSS_GRP, md->vchn, &va);
    }
    md->depth_set = false;
}

/* The detector of ctx with one more user, or NULL. Pair with md_put(). */
static struct his_md *md_acquire(rss_hal_ctx_t *ctx)
{
    struct his_md *md;

    pthread_mutex_lock(&ctx->lock);
    md = ctx->md;
    if (md)
        atomic_fetch_add(&md->users, 1);
    pthread_mutex_unlock(&ctx->lock);
    return md;
}

static void md_put(struct his_md *md)
{
    pthread_mutex_lock(&md->m);
    atomic_fetch_sub(&md->users, 1);
    pthread_cond_broadcast(&md->cv);
    pthread_mutex_unlock(&md->m);
}

static int his_ivs_nop(void *vctx, int a)
{
    (void)vctx;
    (void)a;
    return RSS_OK;
}

static void *his_ivs_create_move(void *vctx, void *param)
{
    struct his_md *md;
    pthread_condattr_t ca;

    (void)vctx;
    if (!param || ((rss_ivs_move_param_t *)param)->width <= 0 ||
        ((rss_ivs_move_param_t *)param)->height <= 0)
        return NULL;
    md = calloc(1, sizeof(*md));
    if (!md)
        return NULL;
    md->p = *(rss_ivs_move_param_t *)param;
    md->vchn = -1;
    pthread_mutex_init(&md->m, NULL);
    /* the poll wait is a timeout, so it must not follow a wall clock that NTP can jump */
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&md->cv, &ca);
    pthread_condattr_destroy(&ca);
    return md;
}

static int his_ivs_destroy_move(void *vctx, void *handle)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_md *md = handle;

    if (!md)
        return RSS_ERR_INVAL;
    md_stop(md);
    /* no new user can find it after this; then wait for the ones inside */
    pthread_mutex_lock(&ctx->lock);
    if (ctx->md == md)
        ctx->md = NULL;
    pthread_mutex_unlock(&ctx->lock);
    pthread_mutex_lock(&md->m);
    md->closing = true;
    pthread_cond_broadcast(&md->cv);
    while (atomic_load(&md->users) > 0)
        pthread_cond_wait(&md->cv, &md->m);
    pthread_mutex_unlock(&md->m);
    free(md->bg);
    pthread_mutex_destroy(&md->m);
    pthread_cond_destroy(&md->cv);
    free(md);
    return RSS_OK;
}

static int his_ivs_create_channel(void *vctx, int chn, void *algo)
{
    rss_hal_ctx_t *ctx = vctx;

    (void)chn;
    if (!algo)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->lock);
    ctx->md = algo;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_ivs_destroy_channel(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;

    (void)chn;
    pthread_mutex_lock(&ctx->lock);
    if (ctx->md)
        md_stop(ctx->md);
    ctx->md = NULL;
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_ivs_register(void *vctx, int grp, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_md *md;
    int ret = RSS_OK;

    (void)grp;
    (void)chn;
    pthread_mutex_lock(&ctx->lock);
    md = ctx->md;
    if (!md) {
        pthread_mutex_unlock(&ctx->lock);
        return RSS_ERR_INVAL;
    }
    md->vchn = -1;
    for (int i = 0; i < HIS_VID_CHN; i++) {
        if (ctx->chn[i].open && (int)ctx->chn[i].cfg.width == md->p.width &&
            (int)ctx->chn[i].cfg.height == md->p.height)
            md->vchn = i;
    }
    if (md->vchn < 0) {
        HAL_LOG_ERR("motion: no video stream of %dx%d", md->p.width, md->p.height);
        ret = RSS_ERR_NOENT;
    }
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_ivs_unregister(void *vctx, int chn)
{
    (void)vctx;
    (void)chn;
    return RSS_OK;
}

static int his_ivs_start(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;
    struct his_md *md;
    ot_vpss_chn_attr va;
    int ret = RSS_ERR_IO;

    (void)chn;
    pthread_mutex_lock(&ctx->lock);
    md = ctx->md;
    if (!md || md->vchn < 0) {
        ret = RSS_ERR_INVAL;
        goto out;
    }
    if (md->run) {
        ret = RSS_OK;
        goto out;
    }
    if (p_ss_mpi_vpss_get_chn_attr(HIS_VPSS_GRP, md->vchn, &va) != TD_SUCCESS) {
        HAL_LOG_ERR("motion: vpss get chn attr failed");
        goto out;
    }
    if (va.depth < 1) {
        md->old_depth = va.depth;
        va.depth = 1;
        if (p_ss_mpi_vpss_set_chn_attr(HIS_VPSS_GRP, md->vchn, &va) != TD_SUCCESS) {
            HAL_LOG_ERR("motion: vpss set chn depth failed");
            goto out;
        }
        md->depth_set = true;
    }
    md->run = true;
    if (pthread_create(&md->thr, NULL, md_thread, md) != 0) {
        md->run = false;
        goto out;
    }
    ret = RSS_OK;
out:
    pthread_mutex_unlock(&ctx->lock);
    return ret;
}

static int his_ivs_stop(void *vctx, int chn)
{
    rss_hal_ctx_t *ctx = vctx;

    (void)chn;
    pthread_mutex_lock(&ctx->lock);
    if (ctx->md)
        md_stop(ctx->md);
    pthread_mutex_unlock(&ctx->lock);
    return RSS_OK;
}

static int his_ivs_poll_result(void *vctx, int chn, uint32_t timeout_ms)
{
    struct his_md *md = md_acquire(vctx);
    struct timespec ts;
    bool have;
    int r = 0;

    (void)chn;
    if (!md)
        return RSS_ERR_INVAL;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&md->m);
    while (!md->have_res && !md->closing && r == 0)
        r = pthread_cond_timedwait(&md->cv, &md->m, &ts);
    have = md->have_res;
    pthread_mutex_unlock(&md->m);
    md_put(md);
    return have ? RSS_OK : RSS_ERR_TIMEOUT;
}

/* Hands out a copy, so no lock is held between get_result and release_result. */
static int his_ivs_get_result(void *vctx, int chn, void **result)
{
    struct his_md *md = md_acquire(vctx);

    (void)chn;
    if (!md)
        return RSS_ERR_INVAL;
    if (!result) {
        md_put(md);
        return RSS_ERR_INVAL;
    }
    pthread_mutex_lock(&md->m);
    md->snap = md->res;
    pthread_mutex_unlock(&md->m);
    *result = &md->snap;
    md_put(md);
    return RSS_OK;
}

static int his_ivs_release_result(void *vctx, int chn, void *result)
{
    struct his_md *md = md_acquire(vctx);

    (void)chn;
    (void)result;
    if (!md)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&md->m);
    md->have_res = false;
    pthread_mutex_unlock(&md->m);
    md_put(md);
    return RSS_OK;
}

static int his_ivs_get_param(void *vctx, int chn, void *param)
{
    struct his_md *md = md_acquire(vctx);

    (void)chn;
    if (!md)
        return RSS_ERR_INVAL;
    if (!param) {
        md_put(md);
        return RSS_ERR_INVAL;
    }
    pthread_mutex_lock(&md->m);
    *(rss_ivs_move_param_t *)param = md->p;
    pthread_mutex_unlock(&md->m);
    md_put(md);
    return RSS_OK;
}

static int his_ivs_set_param(void *vctx, int chn, void *param)
{
    const rss_ivs_move_param_t *np = param;
    struct his_md *md;

    (void)chn;
    if (!np || np->width <= 0 || np->height <= 0) /* md_process divides by them */
        return RSS_ERR_INVAL;
    md = md_acquire(vctx);
    if (!md)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&md->m);
    md->p = *np;
    pthread_mutex_unlock(&md->m);
    md_put(md);
    return RSS_OK;
}

/*
 * Audio through the SoC's inner codec (MPP AI/AO dev 0, chn 0). rad runs in its
 * own process and never calls init, so the audio part loads the MPI set and the
 * audio libraries itself. The kernel side is open_aio, open_ai, open_ao and
 * open_acodec (S30hisilicon-mpp).
 * The state is in ctx->au. rad drives AO from its own thread while its control
 * thread can deinit, so au.lock orders the enable, disable and send calls.
 *
 * Some boards have an enable line for the speaker amp. Which gpio and which
 * level is board data, read once in ao_init from /etc/hisi-board.conf:
 *   spk_gpio=<n>         sysfs gpio number of the amp enable (no line when absent)
 *   spk_active_low=<0|1> 1 when the amp is on at level 0
 * RSS_HISI_SPK_GPIO and RSS_HISI_SPK_ON (the level that turns it on) override
 * the file; RSS_HISI_SPK_GPIO=-1 leaves the line alone. The amp goes on when AO
 * starts and off when AO stops.
 */
#define AUDIO_FUNCS(X)                                                                             \
    X(ss_mpi_audio_init, td_s32, (td_void))                                                        \
    X(ss_mpi_ai_set_pub_attr, td_s32, (ot_audio_dev, const ot_aio_attr *))                         \
    X(ss_mpi_ai_enable, td_s32, (ot_audio_dev))                                                    \
    X(ss_mpi_ai_disable, td_s32, (ot_audio_dev))                                                   \
    X(ss_mpi_ai_enable_chn, td_s32, (ot_audio_dev, ot_ai_chn))                                     \
    X(ss_mpi_ai_disable_chn, td_s32, (ot_audio_dev, ot_ai_chn))                                    \
    X(ss_mpi_ai_get_frame, td_s32,                                                                 \
      (ot_audio_dev, ot_ai_chn, ot_audio_frame *, ot_aec_frame *, td_s32))                         \
    X(ss_mpi_ai_release_frame, td_s32,                                                             \
      (ot_audio_dev, ot_ai_chn, const ot_audio_frame *, const ot_aec_frame *))                     \
    X(ss_mpi_ao_set_pub_attr, td_s32, (ot_audio_dev, const ot_aio_attr *))                         \
    X(ss_mpi_ao_enable, td_s32, (ot_audio_dev))                                                    \
    X(ss_mpi_ao_disable, td_s32, (ot_audio_dev))                                                   \
    X(ss_mpi_ao_enable_chn, td_s32, (ot_audio_dev, ot_ao_chn))                                     \
    X(ss_mpi_ao_disable_chn, td_s32, (ot_audio_dev, ot_ao_chn))                                    \
    X(ss_mpi_ao_send_frame, td_s32, (ot_audio_dev, ot_ao_chn, const ot_audio_frame *, td_s32))     \
    X(ss_mpi_ao_set_mute, td_s32, (ot_audio_dev, td_bool, const ot_audio_fade *))                  \
    X(ss_mpi_ao_clr_chn_buf, td_s32, (ot_audio_dev, ot_ao_chn))

#define X(name, ret, args) static ret(*p_##name) args;
AUDIO_FUNCS(X)
#undef X

/* The vendor libraries are loaded once per process, so this is not per ctx. */
static const char *const audio_libs[] = {"libvoice_engine.so", "libdnvqe.so", "libupvqe.so",
                                         "libss_mpi_audio.so"};
static bool audio_loaded;

static int audio_load(void)
{
    if (audio_loaded)
        return RSS_OK;
    if (mpi_load() != RSS_OK)
        return RSS_ERR_IO;
    for (size_t i = 0; i < sizeof(audio_libs) / sizeof(audio_libs[0]); i++) {
        if (!dlopen(audio_libs[i], RTLD_NOW | RTLD_GLOBAL)) {
            HAL_LOG_ERR("dlopen %s: %s", audio_libs[i], dlerror());
            return RSS_ERR_IO;
        }
    }
#define X(name, ret, args)                                                                         \
    do {                                                                                           \
        *(void **)(&p_##name) = resolve(#name);                                                    \
        if (!p_##name)                                                                             \
            return RSS_ERR_IO;                                                                     \
    } while (0);
    AUDIO_FUNCS(X)
#undef X
    audio_loaded = true;
    return RSS_OK;
}

static int acodec_ioctl(rss_hal_ctx_t *ctx, unsigned long req, const void *arg, const char *what)
{
    if (ctx->au.acodec_fd < 0)
        return RSS_ERR_IO;
    if (ioctl(ctx->au.acodec_fd, req, arg) != 0) {
        HAL_LOG_WARN("acodec %s failed", what);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

/* Board data for the speaker amp, see the comment above. */
static void spk_load(rss_hal_ctx_t *ctx)
{
    FILE *f = fopen(HIS_BOARD_CONF, "r");
    const char *g = getenv("RSS_HISI_SPK_GPIO"), *l = getenv("RSS_HISI_SPK_ON");
    char line[64];
    int v;

    ctx->au.spk_gpio = -1;
    ctx->au.spk_active_low = false;
    if (f) {
        while (fgets(line, sizeof(line), f)) {
            if (sscanf(line, "spk_gpio=%d", &v) == 1)
                ctx->au.spk_gpio = v;
            else if (sscanf(line, "spk_active_low=%d", &v) == 1)
                ctx->au.spk_active_low = v != 0;
        }
        fclose(f);
    }
    if (g)
        ctx->au.spk_gpio = atoi(g);
    if (l)
        ctx->au.spk_active_low = !atoi(l);
}

/* src/hal_gpio.c: plain sysfs GPIO, shared with Infinity6C */
int hal_gpio_set(void *ctx, int pin, int value);

static void spk_amp(rss_hal_ctx_t *ctx, bool on)
{
    int pin = ctx->au.spk_gpio;

    if (pin >= 0)
        hal_gpio_set(NULL, pin, on != ctx->au.spk_active_low);
}

/* 8000 and 16000 Hz are the rates with a valid default frame size (rate / 50 points). */
static ot_audio_sample_rate his_rate(int r)
{
    switch (r) {
    case 8000:
        return OT_AUDIO_SAMPLE_RATE_8000;
    case 16000:
        return OT_AUDIO_SAMPLE_RATE_16000;
    default:
        return OT_AUDIO_SAMPLE_RATE_BUTT;
    }
}

static unsigned his_codec_fs(int r)
{
    return r == 8000 ? OT_ACODEC_FS_8000 : OT_ACODEC_FS_16000;
}

static int audio_common(rss_hal_ctx_t *ctx, const rss_audio_config_t *cfg, ot_aio_attr *a)
{
    int spf = cfg->samples_per_frame > 0 ? cfg->samples_per_frame : (int)cfg->sample_rate / 50;
    unsigned fs;

    if (his_rate(cfg->sample_rate) == OT_AUDIO_SAMPLE_RATE_BUTT)
        return RSS_ERR_NOTSUP;
    if (audio_load() != RSS_OK)
        return RSS_ERR_IO;
    if (!ctx->au.sys) {
        /* idempotent in a second process: rvd owns the video side */
        p_ss_mpi_sys_init();
        p_ss_mpi_audio_init();
        ctx->au.sys = true;
    }
    if (ctx->au.acodec_fd < 0)
        ctx->au.acodec_fd = open("/dev/acodec", O_RDWR | O_CLOEXEC);
    fs = his_codec_fs(cfg->sample_rate);
    acodec_ioctl(ctx, OT_ACODEC_SET_I2S1_FS, &fs, "set fs");
    memset(a, 0, sizeof(*a));
    a->sample_rate = his_rate(cfg->sample_rate);
    a->bit_width = OT_AUDIO_BIT_WIDTH_16;
    a->work_mode = OT_AIO_MODE_I2S_MASTER;
    a->snd_mode = OT_AUDIO_SOUND_MODE_MONO;
    a->frame_num = cfg->frame_depth > 0 && cfg->frame_depth <= 50 ? (td_u32)cfg->frame_depth : 30u;
    a->point_num_per_frame = (td_u32)spf;
    a->chn_cnt = 1;
    a->clk_share = 1;
    a->i2s_type = OT_AIO_I2STYPE_INNERCODEC;
    return RSS_OK;
}

static int his_audio_init(void *vctx, const rss_audio_config_t *cfg)
{
    rss_hal_ctx_t *ctx = vctx;
    ot_aio_attr a;
    unsigned off = 0, on = 1, mix = OT_ACODEC_MIXER_IN0;
    int ret;

    if (!ctx || !cfg)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ai_on) {
        pthread_mutex_unlock(&ctx->au.lock);
        return RSS_OK;
    }
    ret = audio_common(ctx, cfg, &a);
    if (ret == RSS_OK) {
        acodec_ioctl(ctx, OT_ACODEC_SET_MIXER_MIC, &mix, "mixer mic");
        acodec_ioctl(ctx, OT_ACODEC_ENABLE_BOOSTL, &on, "boost");
        acodec_ioctl(ctx, OT_ACODEC_SET_MICL_MUTE, &off, "mic mute");
        if (p_ss_mpi_ai_set_pub_attr(0, &a) != TD_SUCCESS || p_ss_mpi_ai_enable(0) != TD_SUCCESS) {
            HAL_LOG_ERR("ai enable failed");
            ret = RSS_ERR_IO;
        } else if (p_ss_mpi_ai_enable_chn(0, 0) != TD_SUCCESS) {
            HAL_LOG_ERR("ai enable chn failed");
            p_ss_mpi_ai_disable(0);
            ret = RSS_ERR_IO;
        } else {
            ctx->au.ai_on = true;
        }
    }
    pthread_mutex_unlock(&ctx->au.lock);
    return ret;
}

static int his_audio_deinit(void *vctx)
{
    rss_hal_ctx_t *ctx = vctx;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ai_on) {
        p_ss_mpi_ai_disable_chn(0, 0);
        p_ss_mpi_ai_disable(0);
        ctx->au.ai_on = false;
    }
    pthread_mutex_unlock(&ctx->au.lock);
    return RSS_OK;
}

/*
 * rad's AI volume: -30..120, 60 = unity. Mapped onto the codec input volume.
 * shortcut: ot_acodec.h gives no range for OT_ACODEC_SET_INPUT_VOLUME; 0..0x7f is
 * assumed, not measured. Check it on a board before relying on the scale.
 */
static int his_audio_set_volume(void *vctx, int dev, int chn, int vol)
{
    rss_hal_ctx_t *ctx = vctx;
    unsigned v;

    (void)dev;
    (void)chn;
    if (!ctx)
        return RSS_ERR_INVAL;
    ctx->au.ai_vol = vol < -30 ? -30 : vol > 120 ? 120 : vol;
    v = (unsigned)((ctx->au.ai_vol + 30) * 0x7f / 150);
    acodec_ioctl(ctx, OT_ACODEC_SET_INPUT_VOLUME, &v, "input volume");
    return RSS_OK;
}

static int his_audio_get_volume(void *vctx, int dev, int chn, int *vol)
{
    rss_hal_ctx_t *ctx = vctx;

    (void)dev;
    (void)chn;
    if (!ctx || !vol)
        return RSS_ERR_INVAL;
    *vol = ctx->au.ai_vol;
    return RSS_OK;
}

static int his_audio_set_gain(void *vctx, int dev, int chn, int gain)
{
    unsigned g = gain < 0 ? 0 : gain > 31 ? 31 : (unsigned)gain;

    (void)dev;
    (void)chn;
    if (!vctx)
        return RSS_ERR_INVAL;
    acodec_ioctl(vctx, OT_ACODEC_SET_GAIN_MICL, &g, "mic gain");
    return RSS_OK;
}

/* Mic mute: the left mic channel of the codec, the one the board uses. */
static int his_audio_set_mute(void *vctx, int dev, int chn, int mute)
{
    unsigned m = mute ? 1 : 0;

    (void)dev;
    (void)chn;
    if (!vctx)
        return RSS_ERR_INVAL;
    return acodec_ioctl(vctx, OT_ACODEC_SET_MICL_MUTE, &m, "mic mute");
}

static int his_audio_read_frame(void *vctx, int dev, int chn, rss_audio_frame_t *frame, bool block)
{
    rss_hal_ctx_t *ctx = vctx;
    td_s32 r;

    (void)dev;
    (void)chn;
    if (!ctx || !ctx->au.ai_on || !frame)
        return RSS_ERR_INVAL;
    memset(&ctx->au.ai_fr, 0, sizeof(ctx->au.ai_fr));
    memset(&ctx->au.ai_aec, 0, sizeof(ctx->au.ai_aec));
    r = p_ss_mpi_ai_get_frame(0, 0, &ctx->au.ai_fr, &ctx->au.ai_aec, block ? 1000 : 0);
    if (r != TD_SUCCESS) {
        if (r == (td_s32)OT_ERR_AI_BUF_EMPTY) /* nothing arrived in time */
            return RSS_ERR_TIMEOUT;
        HAL_LOG_ERR("ai get frame failed: 0x%08x", (unsigned)r);
        return RSS_ERR_IO;
    }
    frame->data = (const int16_t *)ctx->au.ai_fr.virt_addr[0];
    frame->length = ctx->au.ai_fr.len;
    /* the raw MPP clock, not CLOCK_MONOTONIC like the video timestamps; rad ignores it */
    frame->timestamp = (int64_t)ctx->au.ai_fr.time_stamp;
    frame->seq = ctx->au.ai_fr.seq;
    frame->_priv = &ctx->au.ai_fr;
    return RSS_OK;
}

static int his_audio_release_frame(void *vctx, int dev, int chn, rss_audio_frame_t *frame)
{
    rss_hal_ctx_t *ctx = vctx;

    (void)dev;
    (void)chn;
    (void)frame;
    if (!ctx || !ctx->au.ai_on)
        return RSS_ERR_INVAL;
    p_ss_mpi_ai_release_frame(0, 0, &ctx->au.ai_fr, &ctx->au.ai_aec);
    return RSS_OK;
}

/* rad's AO volume: 0..100. The DAC volume is 0x7e (quiet) .. 0 (loud), 0x7f mutes. */
static void ao_apply_volume(rss_hal_ctx_t *ctx)
{
    ot_acodec_volume_ctrl vc = {.volume_ctrl = (td_u32)((100 - ctx->au.ao_vol) * 0x7e / 100),
                                .volume_ctrl_mute = ctx->au.ao_vol <= 0};

    acodec_ioctl(ctx, OT_ACODEC_SET_DACL_VOLUME, &vc, "dacl volume");
    acodec_ioctl(ctx, OT_ACODEC_SET_DACR_VOLUME, &vc, "dacr volume");
}

static int his_ao_init(void *vctx, const rss_audio_config_t *cfg)
{
    rss_hal_ctx_t *ctx = vctx;
    ot_aio_attr a;
    unsigned off = 0;
    int ret;

    if (!ctx || !cfg)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ao_on) {
        pthread_mutex_unlock(&ctx->au.lock);
        return RSS_OK;
    }
    ret = audio_common(ctx, cfg, &a);
    if (ret == RSS_OK) {
        if (p_ss_mpi_ao_set_pub_attr(0, &a) != TD_SUCCESS || p_ss_mpi_ao_enable(0) != TD_SUCCESS) {
            HAL_LOG_ERR("ao enable failed");
            ret = RSS_ERR_IO;
        } else if (p_ss_mpi_ao_enable_chn(0, 0) != TD_SUCCESS) {
            HAL_LOG_ERR("ao enable chn failed");
            p_ss_mpi_ao_disable(0);
            ret = RSS_ERR_IO;
        }
    }
    if (ret == RSS_OK) {
        p_ss_mpi_ao_set_mute(0, TD_FALSE, NULL);
        acodec_ioctl(ctx, OT_ACODEC_SET_PD_DACL, &off, "dacl power");
        acodec_ioctl(ctx, OT_ACODEC_SET_DACL_MUTE, &off, "dacl mute");
        ao_apply_volume(ctx);
        spk_load(ctx);
        spk_amp(ctx, true);
        ctx->au.ao_on = true;
    }
    pthread_mutex_unlock(&ctx->au.lock);
    return ret;
}

static int his_ao_deinit(void *vctx)
{
    rss_hal_ctx_t *ctx = vctx;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ao_on) {
        spk_amp(ctx, false);
        p_ss_mpi_ao_disable_chn(0, 0);
        p_ss_mpi_ao_disable(0);
        ctx->au.ao_on = false;
    }
    pthread_mutex_unlock(&ctx->au.lock);
    return RSS_OK;
}

static int his_ao_set_volume(void *vctx, int vol)
{
    rss_hal_ctx_t *ctx = vctx;

    if (!ctx)
        return RSS_ERR_INVAL;
    ctx->au.ao_vol = vol < 0 ? 0 : vol > 100 ? 100 : vol;
    ao_apply_volume(ctx);
    return RSS_OK;
}

static int his_ao_get_volume(void *vctx, int *vol)
{
    rss_hal_ctx_t *ctx = vctx;

    if (!ctx || !vol)
        return RSS_ERR_INVAL;
    *vol = ctx->au.ao_vol;
    return RSS_OK;
}

static int his_ao_set_gain(void *vctx, int gain)
{
    (void)vctx;
    (void)gain;
    return RSS_OK; /* the inner codec has one output volume, set by ao_set_volume */
}

static int his_ao_send_frame(void *vctx, const int16_t *data, uint32_t len, bool block)
{
    rss_hal_ctx_t *ctx = vctx;
    ot_audio_frame fr;
    int ret;

    if (!ctx || !data)
        return RSS_ERR_INVAL;
    memset(&fr, 0, sizeof(fr));
    fr.bit_width = OT_AUDIO_BIT_WIDTH_16;
    fr.snd_mode = OT_AUDIO_SOUND_MODE_MONO;
    fr.virt_addr[0] = (td_u8 *)data;
    fr.len = len;
    pthread_mutex_lock(&ctx->au.lock); /* deinit waits for a send in flight */
    if (!ctx->au.ao_on)
        ret = RSS_ERR_INVAL;
    else
        ret =
            p_ss_mpi_ao_send_frame(0, 0, &fr, block ? 1000 : 0) == TD_SUCCESS ? RSS_OK : RSS_ERR_IO;
    pthread_mutex_unlock(&ctx->au.lock);
    return ret;
}

static int his_ao_clear_buf(void *vctx)
{
    rss_hal_ctx_t *ctx = vctx;
    int ret = RSS_ERR_INVAL;

    if (!ctx)
        return ret;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ao_on) {
        p_ss_mpi_ao_clr_chn_buf(0, 0);
        ret = RSS_OK;
    }
    pthread_mutex_unlock(&ctx->au.lock);
    return ret;
}

static int his_ao_set_mute(void *vctx, int mute)
{
    rss_hal_ctx_t *ctx = vctx;
    td_s32 r = TD_FAILURE;

    if (!ctx)
        return RSS_ERR_INVAL;
    pthread_mutex_lock(&ctx->au.lock);
    if (ctx->au.ao_on)
        r = p_ss_mpi_ao_set_mute(0, mute ? TD_TRUE : TD_FALSE, NULL);
    pthread_mutex_unlock(&ctx->au.lock);
    return r == TD_SUCCESS ? RSS_OK : RSS_ERR_IO;
}

static int his_enc_set_jpeg_qp(void *vctx, int chn, int qp)
{
    his_chn_t *c = get_chn(vctx, chn);
    ot_venc_jpeg_param jp;

    if (!c || !c->open || !c->jpeg)
        return RSS_ERR_INVAL;
    memset(&jp, 0, sizeof(jp));
    MPI_CHECK(p_ss_mpi_venc_get_jpeg_param(chn, &jp));
    jp.qfactor = qp < 1 ? 1 : qp > 99 ? 99 : (uint32_t)qp;
    MPI_CHECK(p_ss_mpi_venc_set_jpeg_param(chn, &jp));
    return RSS_OK;
}

static int his_enc_get_jpeg_qp(void *vctx, int chn, int *qp)
{
    his_chn_t *c = get_chn(vctx, chn);
    ot_venc_jpeg_param jp;

    if (!c || !c->open || !c->jpeg || !qp)
        return RSS_ERR_INVAL;
    memset(&jp, 0, sizeof(jp));
    MPI_CHECK(p_ss_mpi_venc_get_jpeg_param(chn, &jp));
    *qp = (int)jp.qfactor;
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
    .osd_set_pool_size = his_osd_set_pool_size,
    .osd_create_group = his_osd_nop,
    .osd_destroy_group = his_osd_nop,
    .osd_create_region = his_osd_create_region,
    .osd_destroy_region = his_osd_destroy_region,
    .osd_register_region = his_osd_register_region,
    .osd_unregister_region = his_osd_unregister_region,
    .osd_set_region_attr = his_osd_set_region_attr,
    .osd_update_region_data = his_osd_update_region_data,
    .osd_show_region = his_osd_show_region,
    .osd_show = his_osd_show,
    .osd_start = his_osd_nop,
    .osd_stop = his_osd_nop,
    .ivs_create_group = his_ivs_nop,
    .ivs_destroy_group = his_ivs_nop,
    .ivs_create_channel = his_ivs_create_channel,
    .ivs_destroy_channel = his_ivs_destroy_channel,
    .ivs_register_channel = his_ivs_register,
    .ivs_unregister_channel = his_ivs_unregister,
    .ivs_start = his_ivs_start,
    .ivs_stop = his_ivs_stop,
    .ivs_poll_result = his_ivs_poll_result,
    .ivs_get_result = his_ivs_get_result,
    .ivs_release_result = his_ivs_release_result,
    .ivs_get_param = his_ivs_get_param,
    .ivs_set_param = his_ivs_set_param,
    .ivs_create_move_interface = his_ivs_create_move,
    .ivs_destroy_move_interface = his_ivs_destroy_move,
    .audio_init = his_audio_init,
    .audio_deinit = his_audio_deinit,
    .audio_set_volume = his_audio_set_volume,
    .audio_get_volume = his_audio_get_volume,
    .audio_set_gain = his_audio_set_gain,
    .audio_set_mute = his_audio_set_mute,
    .audio_read_frame = his_audio_read_frame,
    .audio_release_frame = his_audio_release_frame,
    .ao_init = his_ao_init,
    .ao_deinit = his_ao_deinit,
    .ao_set_volume = his_ao_set_volume,
    .ao_get_volume = his_ao_get_volume,
    .ao_set_gain = his_ao_set_gain,
    .ao_send_frame = his_ao_send_frame,
    .ao_clear_buf = his_ao_clear_buf,
    .ao_set_mute = his_ao_set_mute,
    .enc_set_jpeg_qp = his_enc_set_jpeg_qp,
    .enc_get_jpeg_qp = his_enc_get_jpeg_qp,
    .isp_set_hflip = his_isp_set_hflip,
    .isp_set_vflip = his_isp_set_vflip,
    .isp_get_hvflip = his_isp_get_hvflip,
    /* TODO: IR-cut, ISP tuning. */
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
    pthread_mutex_init(&ctx->au.lock, NULL);
    ctx->au.acodec_fd = -1;
    ctx->au.ai_vol = 60;
    ctx->au.ao_vol = 80;
    ctx->au.spk_gpio = -1;
    for (int i = 0; i < HIS_MAX_CHN; i++)
        ctx->chn[i].fd = -1;
    ctx->ops = &his_ops;
    ctx->caps.soc_name = HIS_PLATFORM_NAME;
    ctx->caps.sdk_version = "MPP";
    ctx->caps.max_fs_channels = 0;
    ctx->caps.max_enc_channels = HIS_MAX_CHN;
    ctx->caps.has_h265 = true;
    ctx->caps.has_jpeg = true;
    ctx->caps.has_osd = true;
    ctx->caps.has_ivs = true;
    ctx->caps.has_audio_process_lib = false;
    ctx->caps.max_osd_groups = HIS_MAX_CHN;
    ctx->caps.max_osd_regions = HIS_MAX_OSD;
    ctx->caps.has_jpeg_qp = true;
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
    if (ctx->au.acodec_fd >= 0)
        close(ctx->au.acodec_fd);
    pthread_mutex_destroy(&ctx->au.lock);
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

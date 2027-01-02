/*
 * infinity6c/hal_framesource.c -- SNR, VIF, ISP and SCL for the MI 3.0 backend
 *
 * Everything upstream of the encoder. MI 2.x covered it with VIF and VPE; on
 * this generation the same ground is four modules
 * rather than two, because the ISP is a pipeline stage in its own right and the
 * scaling VPE did belongs to SCL.
 *
 *   SNR -> VIF -> ISP -> SCL
 *
 * A raptor framesource channel maps onto an SCL *output port*, not onto a
 * pipeline. That is the shape worth keeping in mind here: one sensor feeds one
 * VIF device, one ISP channel and one SCL channel, and the streams are ports
 * hanging off that last channel. So a second stream is a port and a scale
 * factor, not a second chain -- and the chain itself is shared, brought up by
 * the first channel to need it and torn down after the last.
 *
 * Almost nothing here is a policy decision. The sensor publishes its resolution
 * list, its interface, its bayer order and its precision, and VIF's pixel
 * format, the ISP's demosaic decision and the pool geometry all follow from
 * those. Querying rather than tabulating is what lets one binary serve any
 * sensor the vendor driver knows.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "infinity6c_state.h"

#include <ctype.h>
#include <pthread.h>
#include <stdlib.h>

/* ================================================================
 * FORMAT MAPPING
 * ================================================================ */

/*
 * i6c_fs_pixfmt -- raptor's pixel format for an SCL output port.
 *
 * Only the formats an encoder consumes are mapped. Anything else falls back to
 * NV12, which every codec on this part accepts: a framesource port feeds VENC,
 * so an unsupported request is better served by a working stream in the usual
 * format than by a refusal.
 */
static mi3_pixel_format_t i6c_fs_pixfmt(rss_pixfmt_t fmt)
{
    switch (fmt) {
    case RSS_PIXFMT_NV12:
        return MI3_SYS_PIXEL_FRAME_YUV_SEMIPLANAR_420;
    case RSS_PIXFMT_NV21:
        return MI3_SYS_PIXEL_FRAME_YUV_SEMIPLANAR_420_NV21;
    case RSS_PIXFMT_YUYV422:
        return MI3_SYS_PIXEL_FRAME_YUV422_YUYV;
    case RSS_PIXFMT_UYVY422:
        return MI3_SYS_PIXEL_FRAME_YUV422_UYVY;
    case RSS_PIXFMT_YUV420P:
        return MI3_SYS_PIXEL_FRAME_YUV420_PLANAR;
    default:
        HAL_LOG_WARN("infinity6c: pixel format %d has no SCL equivalent, using NV12", (int)fmt);
        return MI3_SYS_PIXEL_FRAME_YUV_SEMIPLANAR_420;
    }
}

/*
 * i6c_vif_pixfmt -- what VIF should be told the sensor is sending.
 *
 * A raw sensor reports a bayer order and a precision instead of a pixel format,
 * and the bayer formats are laid out as one contiguous block indexed by both --
 * which is why this is arithmetic on the enum rather than a lookup. A sensor
 * that reports a bayer order past the end of the enum is sending YUV already and
 * names its format directly.
 */
static mi3_pixel_format_t i6c_vif_pixfmt(const mi3_snr_plane_info_t *plane)
{
    if (plane->bayer_id >= MI3_SYS_PIXEL_BAYERID_MAX)
        return plane->pixel;

    return (mi3_pixel_format_t)(MI3_SYS_PIXEL_FRAME_RGB_BAYER_BASE +
                                (int)plane->pix_precision * (int)MI3_SYS_PIXEL_BAYERID_MAX +
                                (int)plane->bayer_id);
}

/* ================================================================
 * SENSOR
 * ================================================================ */

/*
 * i6c_snr_select -- pick and apply a sensor mode.
 *
 * The sensor driver publishes modes and the HAL chooses one by index; nothing
 * takes a width and height. The first mode that can cover the requested
 * geometry and frame rate wins, which relies on the vendor listing modes
 * largest-first -- they do, and a wrong choice here costs resolution rather
 * than correctness.
 *
 * When no mode covers the geometry at the rate, the geometry wins and the rate
 * gives: the mode that covers it at the highest rate is applied and the sensor
 * runs at that. A 5 MP sensor's full frame is a 20 fps mode, and the size the
 * daemon builds its main stream on is exactly that full frame (see
 * hal_isp_get_sensor_attr, which sizes by area, not rate), while the 25 it
 * asks for is usually its own default rather than anything the config named.
 * Refusing would leave the board dark for a rate nobody chose; the daemon
 * already knows how to run streams off a sensor slower than it asked for.
 *
 * A mode named by index ([sensor] mode) skips the search, because the search
 * cannot express what naming one is for: of two modes that both cover the
 * stream at its rate it always takes the earlier, whatever their aspect or
 * field of view. The named mode still has to cover the stream's size -- a
 * smaller one would have the scaler enlarge it -- and one that does not, or an
 * index the driver does not have, is reported and the search runs instead, so
 * a stale index costs the choice rather than the picture. Its rate gives way
 * the same as a searched mode's.
 */
static int i6c_snr_select(infinity6c_state_t *st, unsigned short width, unsigned short height,
                          unsigned int fps)
{
    unsigned int count = 0;
    unsigned int i;
    int fallback = -1;
    unsigned int fallback_fps = 0, fallback_w = 0, fallback_h = 0;
    int ret;

    /*
     * Single-plane, set before the list is read. Multi-plane is for HDR sensors
     * exposing one plane per exposure, which this backend does not pair up.
     *
     * The order is deliberate and the vendor's own sample has it the other way
     * round, so it is worth saying why. MI_SNR_SetPlaneMode does nothing but
     * store a flag against the pad, and MI_SNR_QueryResCount reads that flag to
     * pick which of the sensor driver's registered handles it counts -- the
     * single-plane handle, or the per-plane ones. Setting it first is therefore
     * what guarantees the list enumerated here and the mode applied below come
     * from the same handle. The vendor can afford to set it afterwards because
     * its sample branches on an HDR type it already knows.
     *
     * The count being zero does not follow from this order: with the flag
     * unset the pad defaults to single-plane, which selects the same handle.
     */
    if ((ret = st->snr.set_plane_mode(I6C_DEV_ID(I6C_SNR_PAD), 0)) != 0) {
        HAL_LOG_ERR("MI_SNR_SetPlaneMode failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->snr.query_res_count(I6C_DEV_ID(I6C_SNR_PAD), &count)) != 0) {
        HAL_LOG_ERR("MI_SNR_QueryResCount failed: %d", ret);
        return RSS_ERR_IO;
    }
    /*
     * Zero comes back as a success, so it is caught here rather than by the
     * return code. It means the pad has no handle with a resolution list, which
     * on this family needs the sensor driver *and* the board's sensor-reset
     * module: without the latter the driver inserts cleanly and registers
     * nothing. It does not mean the sensor is unreachable -- the list is filled
     * from the driver's static tables at registration, with no I2C.
     */
    if (!count) {
        HAL_LOG_ERR("infinity6c: sensor reports no modes; is the sensor driver loaded, and on "
                    "this family is its board-config module loaded with it?");
        return RSS_ERR_NOENT;
    }

    st->snr_profile = -1;
    st->snr_mode_max_fps = 0;
    if (st->snr_mode_req >= 0 && (unsigned int)st->snr_mode_req >= count) {
        HAL_LOG_WARN("infinity6c: [sensor] mode %d, but the sensor driver has modes 0-%u; "
                     "choosing by size and rate instead",
                     st->snr_mode_req, count - 1);
    } else if (st->snr_mode_req >= 0) {
        mi3_snr_res_t res;

        i = (unsigned int)st->snr_mode_req;
        memset(&res, 0, sizeof(res));
        if ((ret = st->snr.get_res(I6C_DEV_ID(I6C_SNR_PAD), (unsigned char)i, &res)) != 0) {
            HAL_LOG_ERR("MI_SNR_GetRes(%u) failed: %d", i, ret);
            return RSS_ERR_IO;
        }
        if (width > res.crop_rect.width || height > res.crop_rect.height) {
            HAL_LOG_WARN("infinity6c: [sensor] mode %u is %ux%u, smaller than the %ux%u stream; "
                         "choosing by size and rate instead",
                         i, res.crop_rect.width, res.crop_rect.height, width, height);
        } else {
            st->snr_profile = (int)i;
            st->snr_mode_max_fps = res.max_fps;
            if (fps > res.max_fps) {
                HAL_LOG_WARN("infinity6c: [sensor] mode %u runs at most %u fps, so the sensor "
                             "rate is %u, not %u",
                             i, res.max_fps, res.max_fps, fps);
                fps = res.max_fps;
            }
        }
    }
    for (i = 0; st->snr_profile < 0 && i < count; i++) {
        mi3_snr_res_t res;

        memset(&res, 0, sizeof(res));
        if ((ret = st->snr.get_res(I6C_DEV_ID(I6C_SNR_PAD), (unsigned char)i, &res)) != 0) {
            HAL_LOG_ERR("MI_SNR_GetRes(%u) failed: %d", i, ret);
            return RSS_ERR_IO;
        }

        HAL_LOG_DBG("infinity6c: sensor mode %u: %ux%u, up to %u fps, \"%.*s\"", i, res.crop.width,
                    res.crop.height, res.max_fps, (int)sizeof(res.desc), res.desc);

        if (width > res.crop_rect.width || height > res.crop_rect.height)
            continue;

        if (fps <= res.max_fps) {
            st->snr_profile = (int)i;
            st->snr_mode_max_fps = res.max_fps;
            break;
        }

        if (res.max_fps > fallback_fps) {
            fallback = (int)i;
            fallback_fps = res.max_fps;
            fallback_w = res.crop_rect.width;
            fallback_h = res.crop_rect.height;
        }
    }

    if (st->snr_profile < 0 && fallback >= 0) {
        HAL_LOG_WARN("infinity6c: no sensor mode covers %ux%u at %u fps; mode %d (%ux%u) runs it "
                     "at %u, the fastest that does, so the sensor rate is %u fps",
                     width, height, fps, fallback, fallback_w, fallback_h, fallback_fps,
                     fallback_fps);
        st->snr_profile = fallback;
        st->snr_mode_max_fps = fallback_fps;
        fps = fallback_fps;
    }

    if (st->snr_profile < 0) {
        HAL_LOG_ERR("infinity6c: no sensor mode covers %ux%u", width, height);
        return RSS_ERR_INVAL;
    }

    if ((ret = st->snr.set_res(I6C_DEV_ID(I6C_SNR_PAD), (unsigned char)st->snr_profile)) != 0) {
        HAL_LOG_ERR("MI_SNR_SetRes(%d) failed: %d", st->snr_profile, ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->snr.set_fps(I6C_DEV_ID(I6C_SNR_PAD), fps)) != 0) {
        HAL_LOG_ERR("MI_SNR_SetFps(%u) failed: %d", fps, ret);
        return RSS_ERR_IO;
    }
    st->fps = fps;

    /* Orientation belongs to the ISP here; the sensor stays unflipped. */
    if ((ret = st->snr.set_orien(I6C_DEV_ID(I6C_SNR_PAD), 0, 0)) != 0) {
        HAL_LOG_ERR("MI_SNR_SetOrien failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->snr.get_pad_info(I6C_DEV_ID(I6C_SNR_PAD), &st->pad)) != 0) {
        HAL_LOG_ERR("MI_SNR_GetPadInfo failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->snr.get_plane_info(I6C_DEV_ID(I6C_SNR_PAD), 0, &st->plane)) != 0) {
        HAL_LOG_ERR("MI_SNR_GetPlaneInfo failed: %d", ret);
        return RSS_ERR_IO;
    }

    HAL_LOG_INFO("infinity6c: sensor \"%.*s\" mode %d, %ux%u at %u fps",
                 (int)sizeof(st->plane.sensor_name), st->plane.sensor_name, st->snr_profile,
                 st->plane.cap_rect.width, st->plane.cap_rect.height, fps);

    return RSS_OK;
}

/* ================================================================
 * POOL
 * ================================================================ */

/*
 * i6c_scl_ring_div -- the ring holds 1/div of a frame.
 *
 * The main encoder reads its frame out of this ring while the scaler is still
 * writing it. When the encoder starts late -- the same engine also encodes the
 * cascade sub, and every IDR -- the scaler laps it: main frames are lost and the
 * stream turns to IDRs, and MI's RewindCnt on the VENC input port climbs with
 * it. The count alone does not show a lap: MI also counts retries that lose
 * nothing. A quarter frame, the vendor reference, leaves about 10 ms of slack at
 * 25 fps. Under a 1440p main with a 720p sub that was not enough on a YMF46D:
 * RewindCnt rose by about 80 for every 100 main frames, the stream turned to
 * all IDRs at about half rate, and the IDRs' own encode time kept it there.
 *
 * RSS_I6C_SCL_RING_DIV picks the depth: 4 = a quarter (the default), 2 = a half,
 * 1 = a whole frame. Each step down costs MMA, width x height x 1.5 / div in
 * all. A board short of it need not refuse the pool: on a 64 MB SSC377 the
 * pipeline came up at 2 and the system then hung. Leave a small board at 4.
 */
static unsigned int i6c_scl_ring_div(void)
{
    const char *env = getenv("RSS_I6C_SCL_RING_DIV");

    if (!env)
        return 4;
    if (env[0] && !env[1] && (env[0] == '1' || env[0] == '2' || env[0] == '4'))
        return (unsigned int)(env[0] - '0');
    HAL_LOG_WARN("infinity6c: RSS_I6C_SCL_RING_DIV=%s is not 1, 2 or 4 -- using 4", env);
    return 4;
}

/*
 * i6c_pool_configure -- the private ring pool SCL hands frames out of.
 *
 * Not a tuning step. A stage that passes frames on through a ring needs a pool
 * of its own configured before it starts, and the ring line count is how much of
 * a frame accumulates before the next stage may begin on it -- a fraction of the
 * frame, see i6c_scl_ring_div.
 */
static int i6c_pool_configure(infinity6c_state_t *st)
{
    mi3_pool_config_t pool;
    int ret;

    memset(&pool, 0, sizeof(pool));
    pool.config_type = MI3_SYS_PER_DEV_PRIVATE_RING_POOL;
    pool.create = 1;
    pool.config.pre_dev_priv_ring_pool_config.module = MI3_MODULE_ID_SCL;
    pool.config.pre_dev_priv_ring_pool_config.devid = I6C_SCL_DEV;
    pool.config.pre_dev_priv_ring_pool_config.max_width = st->plane.cap_rect.width;
    pool.config.pre_dev_priv_ring_pool_config.max_height = st->plane.cap_rect.height;
    pool.config.pre_dev_priv_ring_pool_config.ring_line =
        st->plane.cap_rect.height / i6c_scl_ring_div();

    if ((ret = st->sys.config_pool(I6C_SOC_ID, &pool)) != 0) {
        HAL_LOG_ERR("MI_SYS_ConfigPrivateMMAPool(SCL ring) failed: %d", ret);
        return RSS_ERR_IO;
    }

    HAL_LOG_INFO("infinity6c: SCL ring %u of %u lines",
                 pool.config.pre_dev_priv_ring_pool_config.ring_line, st->plane.cap_rect.height);
    return RSS_OK;
}

/* ================================================================
 * PIPELINE
 * ================================================================ */

static int i6c_vif_bringup(infinity6c_state_t *st)
{
    mi3_vif_group_attr_t group;
    mi3_vif_dev_attr_t device;
    mi3_vif_port_attr_t port;
    int ret;

    /*
     * The group carries how the sensor is wired rather than what it sends, and
     * it has to exist before the device under it will take an attribute. The
     * clock edge only means anything on BT656, where the sensor reports it;
     * everything else is double-edged.
     */
    memset(&group, 0, sizeof(group));
    group.intf_mode = st->pad.intf_mode;
    group.work_mode = MI3_VIF_WORK_MODE_1MULTIPLEX;
    group.hdr_type = MI3_HDR_TYPE_OFF;
    group.clk_edge = st->pad.intf_mode == MI3_INTF_MODE_BT656
                         ? st->pad.intf_attr.bt656_attr.clk_edge
                         : MI3_CLK_EDGE_DOUBLE;
    group.scan_mode = 0;
    group.group_stitch_mask = 1u << I6C_VIF_GRP;

    if ((ret = st->vif.create_group(I6C_DEV_ID(I6C_VIF_GRP), &group)) != 0) {
        HAL_LOG_ERR("MI_VIF_CreateDevGroup failed: %d", ret);
        return RSS_ERR_IO;
    }

    memset(&device, 0, sizeof(device));
    device.input_pixel = i6c_vif_pixfmt(&st->plane);
    device.input_rect = st->plane.cap_rect;
    device.field = 0;
    device.h2t1p_mode = 0;

    if ((ret = st->vif.set_dev_attr(I6C_DEV_ID(I6C_VIF_DEV), &device)) != 0) {
        HAL_LOG_ERR("MI_VIF_SetDevAttr failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->vif.enable_dev(I6C_DEV_ID(I6C_VIF_DEV))) != 0) {
        HAL_LOG_ERR("MI_VIF_EnableDev failed: %d", ret);
        return RSS_ERR_IO;
    }

    /*
     * VIF neither scales nor converts: the port hands on what the sensor sent,
     * at full rate and uncompressed. Everything after this is the ISP's.
     */
    memset(&port, 0, sizeof(port));
    port.cap_rect = st->plane.cap_rect;
    port.dest_size.width = st->plane.cap_rect.width;
    port.dest_size.height = st->plane.cap_rect.height;
    port.pix_format = i6c_vif_pixfmt(&st->plane);
    port.frame_rate = MI3_VIF_FRAMERATE_FULL;
    port.compress_mode = MI3_SYS_COMPRESS_MODE_NONE;

    if ((ret = st->vif.set_port_attr(I6C_DEV_ID(I6C_VIF_DEV), I6C_VIF_PORT, &port)) != 0) {
        HAL_LOG_ERR("MI_VIF_SetOutputPortAttr failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->vif.enable_port(I6C_DEV_ID(I6C_VIF_DEV), I6C_VIF_PORT)) != 0) {
        HAL_LOG_ERR("MI_VIF_EnableOutputPort failed: %d", ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * i6c_isp_resolve_iq -- find the per-sensor IQ tuning bin, or leave none.
 *
 * The file is named after the sensor (IMX335_MIPI -> imx335.bin) and searched in
 * the two directories firmware distributions use for it -- /etc/sensors and
 * /usr/share/sensor -- so one build finds it on either rootfs. When
 * the sensor driver leaves the plane name empty, the name falls back to the
 * installed <dir>/model file. Only
 * the path is settled here; the load waits for the first frame (i6c_isp_note_frame).
 * Missing tuning is a degraded picture, not a failure, so this never fails the
 * pipeline.
 */
static void i6c_isp_resolve_iq(infinity6c_state_t *st)
{
    static const char *dirs[] = {"/etc/sensors", "/usr/share/sensor"};
    char name[64];
    unsigned int j;
    size_t d;

    st->iq_file[0] = '\0';

    /* Lowercase up to the first separator: "IMX335_MIPI" -> "imx335". */
    for (j = 0;
         j + 1 < sizeof(name) && j < sizeof(st->plane.sensor_name) && st->plane.sensor_name[j];
         j++) {
        char c = st->plane.sensor_name[j];
        if (c == '_' || c == ' ' || c == '-')
            break;
        name[j] = (char)tolower((unsigned char)c);
    }
    name[j] = '\0';

    /*
     * Fall back to the installed sensor-name file when the driver left the plane
     * name empty. Some cus-sensor drivers (e.g. sensor_sc438hai_mipi on the Tapo
     * C120, found 2026-11-29) do not fill the MI_SNR plane's sensor_name, which otherwise
     * dead-ends here and leaves a tuning that is present on disk unloaded. The
     * build installs the sensor name beside the tuning as <dir>/model; read it
     * with the same lowercase-to-first-separator rule used for the plane name.
     */
    if (!name[0]) {
        for (d = 0; !name[0] && d < sizeof(dirs) / sizeof(dirs[0]); d++) {
            char mpath[128];
            FILE *mf;

            snprintf(mpath, sizeof(mpath), "%s/model", dirs[d]);
            if (!(mf = fopen(mpath, "r")))
                continue;
            if (fgets(name, sizeof(name), mf)) {
                for (j = 0; name[j]; j++) {
                    char c = name[j];
                    if (c == '_' || c == ' ' || c == '-' || c == '\n' || c == '\r' || c == '\t') {
                        name[j] = '\0';
                        break;
                    }
                    name[j] = (char)tolower((unsigned char)c);
                }
            }
            fclose(mf);
            if (name[0])
                HAL_LOG_INFO("infinity6c: plane sensor name empty; sensor \"%s\" from %s", name,
                             mpath);
        }
    }

    if (!name[0])
        return;

    for (d = 0; d < sizeof(dirs) / sizeof(dirs[0]); d++) {
        char path[128];
        FILE *f;

        snprintf(path, sizeof(path), "%s/%s.bin", dirs[d], name);
        if ((f = fopen(path, "r"))) {
            fclose(f);
            snprintf(st->iq_file, sizeof(st->iq_file), "%s", path);
            HAL_LOG_INFO("infinity6c: ISP tuning is %s (loads on the first frame)", st->iq_file);
            return;
        }
    }

    HAL_LOG_WARN("infinity6c: no IQ tuning for \"%s\" in /etc/sensors or /usr/share/sensor -- the "
                 "picture stays on CUS3A defaults (dark/untuned)",
                 name);
}

/*
 * i6c_isp_arm_3a -- start the vendor 3A. The SDK does not arm it for us: without
 * MI_ISP_EnableUserspace3A the 3A worker thread never spawns, so the AE loop
 * never runs (exposure and gains stay at their power-on defaults) and no white
 * balance is applied -- and a Bayer sensor, about twice as sensitive to green,
 * then reads green. cus3a_enable brings the AE and AWB algorithms up in the
 * engine (a two-step AE-then-AE+AWB bring-up, the order the vendor uses), and
 * enable_3a spawns the worker that runs them.
 *
 * ARMING COMES BEFORE THE TUNING LOAD, NOT AFTER
 *
 * MI_ISP_EnableUserspace3A runs the algorithms' own initialisation, and the AE's
 * puts the plain long exposure table back to the untuned default -- 6 rows,
 * 300..14000 us, sensor gain capped at 8x, which is exactly where a board with
 * no per-sensor binary at all settles -- over whatever the binary just set. The
 * reset is synchronous, inside that one call: the two MI_ISP_CUS3A_Enable calls
 * leave the table alone, and a load issued immediately afterwards survives, so
 * nothing has to be waited for in between. Measured on IMX335, whose binary asks
 * for 80..100000 us and 64x: armed after the load the sensor sits at gain
 * register 0x3c (18 dB, 8x) forever, and armed before it at 0x78 (36 dB, 63x) --
 * the same operating point the sensor reaches with no user-space 3A at all.
 *
 * Only the AE envelope is affected. Every module in hal_isp.c's g_iq reads back
 * byte-identical across the arm, so the load is the only thing that has to
 * follow it.
 *
 * Runs once per process: MI_ISP_CUS3A_Enable deadlocks its own mutex on a second
 * call, so a pipeline rebuilt in the same process is not re-armed -- which is
 * also why a rebuild's reload is not at risk of being reset again.
 */
static void i6c_isp_arm_3a(infinity6c_state_t *st)
{
    static const unsigned char ae_only[3] = {1, 0, 0}; /* AE */
    static const unsigned char ae_awb[3] = {1, 1, 0};  /* AE + AWB, no AF */
    static bool armed;
    int ret;

    if (armed || !st->isp.cus3a_enable || !st->isp.enable_3a)
        return;

    st->isp.cus3a_enable(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, ae_only);
    st->isp.cus3a_enable(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, ae_awb);
    ret = st->isp.enable_3a(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN);
    armed = true;

    if (ret)
        HAL_LOG_WARN("infinity6c: MI_ISP_EnableUserspace3A failed: %d -- "
                     "AE will not converge and no white balance is applied",
                     ret);
    else
        HAL_LOG_INFO("infinity6c: vendor 3A armed (AE+AWB)");
}

/*
 * i6c_isp_note_frame -- the first-frame work, done once. Arms the vendor 3A and
 * then loads the IQ tuning, in that order and for that reason: the arm resets
 * the AE's exposure envelope to an untuned default, so a tuning loaded before it
 * is thrown away and the sensor never leaves 8x gain (see i6c_isp_arm_3a).
 *
 * Both wait for a delivered frame. A tuning load issued at bring-up does not
 * survive either, and the load has to be the last of the two, so the frame gates
 * the pair.
 *
 * rvd runs an encoder thread per stream and every one reaches here, so the latch
 * is atomic and exactly one thread does the work. A hot restart tears the
 * pipeline down, which clears the latch, so the tuning is reloaded on the next
 * run -- and the 3A arm is process-wide and does not repeat, so that reload has
 * nothing left to reset it.
 */
void i6c_isp_note_frame(infinity6c_state_t *st)
{
    if (__atomic_test_and_set(&st->iq_load_started, __ATOMIC_ACQ_REL))
        return;

    i6c_isp_arm_3a(st);

    if (st->iq_file[0] && st->isp.load_bin) {
        int ret = st->isp.load_bin(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, st->iq_file,
                                   I6C_ISP_IQ_LOAD_KEY);
        if (ret)
            HAL_LOG_WARN(
                "infinity6c: MI_ISP_ApiCmdLoadBinFile(%s) failed: %d -- picture stays untuned",
                st->iq_file, ret);
        else
            HAL_LOG_INFO("infinity6c: ISP tuning %s loaded", st->iq_file);
    }

    /*
     * Last, and the order is the point: every tuning value rvd asked for during
     * pipeline setup has been held until now, because the load above writes over
     * the API store. This is the first moment a write survives.
     */
    i6c_isp_flush_knobs(st);
}

static int i6c_isp_bringup(infinity6c_state_t *st)
{
    unsigned int combo = 1u << I6C_SNR_PAD;
    mi3_isp_chn_attr_t channel;
    mi3_isp_chn_param_t param;
    mi3_isp_port_param_t port;
    int ret;

    if ((ret = st->isp.create_dev(I6C_DEV_ID(I6C_ISP_DEV), &combo)) != 0) {
        HAL_LOG_ERR("MI_ISP_CreateDevice failed: %d", ret);
        return RSS_ERR_IO;
    }

    /*
     * sensor_bind_id is a mask of the pads this channel draws from, and the version
     * block is an output rather than an input -- so the struct is cleared and
     * only the mask is set.
     */
    memset(&channel, 0, sizeof(channel));
    channel.sensor_bind_id = 1u << I6C_SNR_PAD;

    if ((ret = st->isp.create_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &channel)) != 0) {
        HAL_LOG_ERR("MI_ISP_CreateChannel failed: %d", ret);
        return RSS_ERR_IO;
    }

    /*
     * Cleared before filling, deliberately: the driver reads this struct's last
     * member with a word-wide load where the declaration is a byte, so leaving
     * the padding uninitialised would hand it three bytes of stack. The same
     * applies to the output port below.
     */
    memset(&param, 0, sizeof(param));
    param.hdr_type = MI3_HDR_TYPE_OFF;
    /*
     * Orientation and the 3DNR level as raptor asked for them, which is why they
     * are read out of the state rather than written as constants: rvd applies its
     * whole [image] block during pipeline setup, before this channel exists, so
     * hal_isp.c holds the request and this is where it lands.
     *
     * Rotation stays zero, and not because the scaler does it instead: the SCL
     * on this family refuses every non-zero angle with MI_ERR_SCL_NOT_SUPPORT,
     * which is why has_rotation is false in hal_caps.c and why there is
     * no fs_set_rotation here. This field is the one that could turn a picture
     * on this part -- the SDK marks ISP rotation supported on Maruko,
     * MI_ISP_CHECK_ChnParamValid bounds offset 12 at 3 for SupportRot, and the
     * RotFlipRelyOn3Dnr precondition is already met because isp_nr3d_req starts
     * at 1. It stays zero because the cost is unmeasured: the SDK warns that a
     * turned SCL port loses crop, scaling, pixel-format conversion and
     * mirror/flip and can carry no MI_RGN overlay, and whether the same binds
     * the ISP's rotation is unknown. This backend needs all four -- the ports
     * are how a sub-stream gets its own size, and MI_RGN is how OSD is drawn.
     */
    param.level_3dnr = st->isp_nr3d_req;
    param.mirror = (char)(st->isp_mirror_req ? 1 : 0);
    param.flip = (char)(st->isp_flip_req ? 1 : 0);
    param.rot = 0;
    /* A sensor already sending YUV needs the demosaic run backwards. */
    param.y2b_enable = st->plane.bayer_id >= MI3_SYS_PIXEL_BAYERID_MAX;

    if ((ret = st->isp.set_chn_param(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &param)) != 0) {
        HAL_LOG_ERR("MI_ISP_SetChnParam failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->isp.start_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN)) != 0) {
        HAL_LOG_ERR("MI_ISP_StartChannel failed: %d", ret);
        return RSS_ERR_IO;
    }

    /*
     * A zero crop means "the whole frame", which is what this port wants: the
     * ISP hands SCL everything and SCL does the per-stream scaling. YUYV because
     * it is what the scaler takes without a conversion pass.
     */
    memset(&port, 0, sizeof(port));
    port.pixel_format = MI3_SYS_PIXEL_FRAME_YUV422_YUYV;
    port.compress_mode = MI3_SYS_COMPRESS_MODE_NONE;

    if ((ret = st->isp.set_port_param(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, I6C_ISP_PORT, &port)) !=
        0) {
        HAL_LOG_ERR("MI_ISP_SetOutputPortParam failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->isp.enable_port(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, I6C_ISP_PORT)) != 0) {
        HAL_LOG_ERR("MI_ISP_EnableOutputPort failed: %d", ret);
        return RSS_ERR_IO;
    }

    /* Find the tuning bin now; the load itself waits for the first frame. */
    i6c_isp_resolve_iq(st);

    return RSS_OK;
}

static int i6c_scl_bringup(infinity6c_state_t *st)
{
    /*
     * MI_SCL_DevAttr_t.u32NeedUseHWOutPortMask: which of the chip's hardware
     * scalers this device reserves, as a mask of scaler ids. The set bits are
     * handed to output ports in ascending order -- lowest bit to port 0, next to
     * port 1 -- so four contiguous bits give ports 0-3 a scaler each, which is
     * every port this backend configures. The scalers are not interchangeable
     * (the driver caps HWSCL4's input at 1920 wide, for one), so taking the
     * lowest four rather than an arbitrary four is deliberate.
     */
    unsigned int scalers = 0xf;
    unsigned int reserved = 0;
    mi3_scl_chn_param_t channel;
    int ret;

    if ((ret = st->scl.create_dev(I6C_DEV_ID(I6C_SCL_DEV), &scalers)) != 0) {
        HAL_LOG_ERR("MI_SCL_CreateDevice failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->scl.create_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, &reserved)) != 0) {
        HAL_LOG_ERR("MI_SCL_CreateChannel failed: %d", ret);
        return RSS_ERR_IO;
    }

    memset(&channel, 0, sizeof(channel));
    channel.rot = MI3_SYS_ROTATE_NONE;

    if ((ret = st->scl.set_chn_param(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, &channel)) != 0) {
        HAL_LOG_ERR("MI_SCL_SetChnParam failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = st->scl.start_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN)) != 0) {
        HAL_LOG_ERR("MI_SCL_StartChannel failed: %d", ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * i6c_link -- bind one stage's output port to the next stage's input.
 *
 * REALTIME throughout the capture chain, which is the point of it: the stages
 * hand frames straight on rather than through a queue, so nothing accumulates
 * latency between the sensor and the scaler. The encoder's own bind is
 * different and lives in hal_encoder.c.
 */
static int i6c_link(infinity6c_state_t *st, mi3_module_t src_mod, unsigned int src_dev,
                    unsigned int src_chn, unsigned int src_port, mi3_module_t dst_mod,
                    unsigned int dst_dev, unsigned int dst_chn, unsigned int dst_port)
{
    mi3_chn_port_t src;
    mi3_chn_port_t dst;
    int ret;

    memset(&src, 0, sizeof(src));
    memset(&dst, 0, sizeof(dst));
    src.mod_id = src_mod;
    src.dev_id = src_dev;
    src.chn_id = src_chn;
    src.port_id = src_port;
    dst.mod_id = dst_mod;
    dst.dev_id = dst_dev;
    dst.chn_id = dst_chn;
    dst.port_id = dst_port;

    ret = st->sys.bind_ext(I6C_SOC_ID, &src, &dst, st->fps, st->fps, MI3_SYS_BIND_TYPE_REALTIME, 0);
    if (ret) {
        HAL_LOG_ERR("MI_SYS_BindChnPort2(mod %d -> mod %d) failed: %d", (int)src_mod, (int)dst_mod,
                    ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * i6c_set_output_depth -- give a stage's output port a short buffer queue.
 *
 * Every MI output port defaults to zero buffering, so a moment's jitter between a
 * producer and its consumer drops the frame rather than holding it -- which on
 * this chain shows up as ISP output rewinds and a frame rate far below the
 * sensor's. A shallow queue absorbs the jitter. Best-effort: a port that refuses
 * a depth still runs, just without the slack, so the failure is logged and not
 * fatal. Depths (user, buffer): VIF (0,4), the stages below it (1,3).
 */
void i6c_set_output_depth(infinity6c_state_t *st, mi3_module_t mod, unsigned int dev,
                          unsigned int chn, unsigned int port, unsigned int user, unsigned int buf)
{
    mi3_chn_port_t p;
    int ret;

    memset(&p, 0, sizeof(p));
    p.mod_id = mod;
    p.dev_id = dev;
    p.chn_id = chn;
    p.port_id = port;

    if ((ret = st->sys.set_output_depth(I6C_SOC_ID, &p, user, buf)) != 0)
        HAL_LOG_WARN("infinity6c: SetChnOutputPortDepth(mod %d dev %u chn %u port %u) = %d",
                     (int)mod, dev, chn, port, ret);
}

/*
 * i6c_pipeline_create -- everything from the sensor to the scaler.
 *
 * Reference counted rather than tied to hal_init, because the chain is shared:
 * the geometry it is built with comes from the first channel that asks for it,
 * and rebuilding it per channel would tear down the streams already running.
 * A later channel at a different resolution is served by its own SCL port.
 */
int i6c_pipeline_create(infinity6c_state_t *st, const rss_fs_config_t *cfg)
{
    unsigned int fps;
    int ret;

    if (st->pipeline_up) {
        st->pipeline_refs++;
        return RSS_OK;
    }

    /*
     * A rate asked for through isp_set_sensor_fps outranks the stream's, because
     * it names the sensor specifically where cfg names the stream: rvd sets the
     * sensor rate first and then creates a channel whose encoder rate may be a
     * division of it.
     */
    fps = st->snr_fps_req;
    if (!fps)
        fps = cfg->fps_den ? cfg->fps_num / cfg->fps_den : cfg->fps_num;
    if (!fps)
        fps = 25;

    if ((ret = i6c_snr_select(st, cfg->width, cfg->height, fps)) != RSS_OK)
        return ret;

    /* Before the sensor is enabled: SCL draws from this pool once frames flow. */
    if ((ret = i6c_pool_configure(st)) != RSS_OK)
        return ret;

    if ((ret = st->snr.enable(I6C_DEV_ID(I6C_SNR_PAD))) != 0) {
        HAL_LOG_ERR("MI_SNR_Enable failed: %d", ret);
        return RSS_ERR_IO;
    }

    if ((ret = i6c_vif_bringup(st)) != RSS_OK)
        goto fail_snr;

    if ((ret = i6c_isp_bringup(st)) != RSS_OK)
        goto fail_vif;

    if ((ret = i6c_scl_bringup(st)) != RSS_OK)
        goto fail_isp;

    /*
     * VIF's output port goes in the bind's *channel* field, with the bind's port
     * left at zero -- not a transcription slip. VIF addresses its ports as
     * (device, port) and has no channel layer, so the descriptor's channel slot
     * is what carries the port here. Every other stage in this file uses the two
     * fields as they read. Both are zero on a one-sensor camera, so getting it
     * wrong would only show up on a second port.
     */
    if ((ret = i6c_link(st, MI3_MODULE_ID_VIF, I6C_VIF_DEV, I6C_VIF_PORT, 0, MI3_MODULE_ID_ISP,
                        I6C_ISP_DEV, I6C_ISP_CHN, I6C_ISP_PORT)) != RSS_OK)
        goto fail_scl;

    if ((ret = i6c_link(st, MI3_MODULE_ID_ISP, I6C_ISP_DEV, I6C_ISP_CHN, I6C_ISP_PORT,
                        MI3_MODULE_ID_SCL, I6C_SCL_DEV, I6C_SCL_CHN, 0)) != RSS_OK)
        goto fail_vif_isp_link;

    /* Buffer the pipeline-global ports now that both are bound. */
    i6c_set_output_depth(st, MI3_MODULE_ID_VIF, I6C_VIF_DEV, I6C_VIF_PORT, 0, 0, 4);
    i6c_set_output_depth(st, MI3_MODULE_ID_ISP, I6C_ISP_DEV, I6C_ISP_CHN, I6C_ISP_PORT, 1, 3);

    st->pipeline_up = true;
    st->pipeline_refs = 1;

    HAL_LOG_INFO("infinity6c: pipeline up, VIF -> ISP -> SCL at %ux%u %u fps",
                 st->plane.cap_rect.width, st->plane.cap_rect.height, st->fps);
    /*
     * Said in the log rather than only in a comment, because this is where it is
     * read. With no tuning loaded the picture is whatever CUS3A's defaults
     * produce, which can look badly wrong while being exactly what this code
     * asks for -- so on this backend a bad picture is expected and carries no
     * information, while no picture at all is a real result. Anyone reading a
     * bring-up log needs that distinction before they read the colour.
     */
    if (st->iq_file[0])
        HAL_LOG_INFO("infinity6c: %s loads on the first frame, and the image knobs with it",
                     st->iq_file);
    else
        HAL_LOG_INFO("infinity6c: no IQ tuning found for this sensor -- colour and exposure are "
                     "whatever CUS3A's defaults give, so judge capture and encode instead");
    return RSS_OK;

    /*
     * Unwound in reverse, and only as far as this call got. A half-built
     * pipeline left in place would make the next attempt fail on a device that
     * already exists, which reports as a configuration error rather than as the
     * original fault.
     */
fail_vif_isp_link: {
    mi3_chn_port_t src;
    mi3_chn_port_t dst;

    memset(&src, 0, sizeof(src));
    memset(&dst, 0, sizeof(dst));
    src.mod_id = MI3_MODULE_ID_VIF;
    src.dev_id = I6C_VIF_DEV;
    src.chn_id = I6C_VIF_PORT;
    dst.mod_id = MI3_MODULE_ID_ISP;
    dst.dev_id = I6C_ISP_DEV;
    dst.chn_id = I6C_ISP_CHN;
    dst.port_id = I6C_ISP_PORT;
    st->sys.unbind(I6C_SOC_ID, &src, &dst);
}
fail_scl:
    st->scl.stop_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN);
    st->scl.destroy_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN);
    st->scl.destroy_dev(I6C_DEV_ID(I6C_SCL_DEV));
fail_isp:
    st->isp.disable_port(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, I6C_ISP_PORT);
    st->isp.stop_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN);
    st->isp.destroy_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN);
    st->isp.destroy_dev(I6C_DEV_ID(I6C_ISP_DEV));
fail_vif:
    st->vif.disable_port(I6C_DEV_ID(I6C_VIF_DEV), I6C_VIF_PORT);
    st->vif.disable_dev(I6C_DEV_ID(I6C_VIF_DEV));
    st->vif.destroy_group(I6C_DEV_ID(I6C_VIF_GRP));
fail_snr:
    st->snr.disable(I6C_DEV_ID(I6C_SNR_PAD));
    return ret;
}

/*
 * i6c_pipeline_destroy -- the reverse, and unconditionally.
 *
 * Return values are logged by the calls themselves and otherwise ignored:
 * there is nothing to retry, and stopping early would leak whatever the
 * remaining steps would have released.
 */
void i6c_pipeline_destroy(infinity6c_state_t *st)
{
    mi3_chn_port_t src;
    mi3_chn_port_t dst;
    int i;

    if (!st->pipeline_up)
        return;
    if (st->pipeline_refs && --st->pipeline_refs)
        return;

    for (i = 0; i < I6C_MAX_CHN; i++) {
        if (st->fs[i].enabled) {
            st->scl.disable_port(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)i);
            st->fs[i].enabled = false;
        }
        st->fs[i].configured = false;
        st->fs[i].shadow = false;
        st->fs_port_of[i] = -1;
        st->fs_cascade[i] = false;
    }
    st->scl_video_port = -1;
    st->iq_file[0] = '\0';
    st->iq_load_started = 0;

    memset(&src, 0, sizeof(src));
    memset(&dst, 0, sizeof(dst));
    src.mod_id = MI3_MODULE_ID_ISP;
    src.dev_id = I6C_ISP_DEV;
    src.chn_id = I6C_ISP_CHN;
    src.port_id = I6C_ISP_PORT;
    dst.mod_id = MI3_MODULE_ID_SCL;
    dst.dev_id = I6C_SCL_DEV;
    dst.chn_id = I6C_SCL_CHN;
    dst.port_id = 0;
    st->sys.unbind(I6C_SOC_ID, &src, &dst);

    st->scl.stop_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN);
    st->scl.destroy_chn(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN);
    st->scl.destroy_dev(I6C_DEV_ID(I6C_SCL_DEV));

    memset(&src, 0, sizeof(src));
    memset(&dst, 0, sizeof(dst));
    src.mod_id = MI3_MODULE_ID_VIF;
    src.dev_id = I6C_VIF_DEV;
    src.chn_id = I6C_VIF_PORT;
    dst.mod_id = MI3_MODULE_ID_ISP;
    dst.dev_id = I6C_ISP_DEV;
    dst.chn_id = I6C_ISP_CHN;
    dst.port_id = I6C_ISP_PORT;
    st->sys.unbind(I6C_SOC_ID, &src, &dst);

    st->isp.disable_port(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, I6C_ISP_PORT);
    st->isp.stop_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN);
    st->isp.destroy_chn(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN);
    st->isp.destroy_dev(I6C_DEV_ID(I6C_ISP_DEV));

    st->vif.disable_port(I6C_DEV_ID(I6C_VIF_DEV), I6C_VIF_PORT);
    st->vif.disable_dev(I6C_DEV_ID(I6C_VIF_DEV));
    st->vif.destroy_group(I6C_DEV_ID(I6C_VIF_GRP));

    st->snr.disable(I6C_DEV_ID(I6C_SNR_PAD));

    st->pipeline_up = false;
    st->snr_profile = -1;
    st->snr_mode_max_fps = 0;
    /*
     * The next pipeline reloads the tuning, which puts every module back to what
     * the binary says -- so the knobs go back to being queued until it has. The
     * queued values themselves are kept: they are what the operator asked for,
     * and restoring them is the whole point of keeping them.
     */
    st->isp_knobs_live = false;

    HAL_LOG_INFO("infinity6c: pipeline down");
}

/* ================================================================
 * FRAMESOURCE OPS
 *
 * A channel is an SCL output port. Creating one configures the port;
 * enabling one starts it.
 * ================================================================ */

/*
 * i6c_fs_apply -- push a channel's geometry to its SCL output port.
 *
 * A zero crop means "take the whole input", so the port's only real content is
 * the output size -- the scale factor, in effect. Compression starts off and is
 * turned on for a ring leg at bind time (i6c_fs_port_ifc), once the bind type is
 * known; a frame-fed leg and the JPEG leg keep it off.
 */
static int i6c_fs_apply(infinity6c_state_t *st, int chn, const rss_fs_config_t *cfg)
{
    mi3_scl_port_param_t port;
    unsigned short width;
    unsigned short height;
    int ret;

    /* The scaler block is how a sub-stream asks for less than the sensor. */
    if (cfg->scaler.enable && cfg->scaler.out_width > 0 && cfg->scaler.out_height > 0) {
        width = (unsigned short)cfg->scaler.out_width;
        height = (unsigned short)cfg->scaler.out_height;
    } else {
        width = cfg->width;
        height = cfg->height;
    }

    memset(&port, 0, sizeof(port));
    port.scl_output_size.width = width;
    port.scl_output_size.height = height;
    port.mirror = 0;
    port.flip = 0;
    port.pixel_format = i6c_fs_pixfmt(cfg->pixfmt);
    port.compress_mode = MI3_SYS_COMPRESS_MODE_NONE;

    ret = st->scl.set_port_param(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)chn, &port);
    if (ret) {
        HAL_LOG_ERR("MI_SCL_SetOutputPortParam(port %d) failed: %d", chn, ret);
        return RSS_ERR_IO;
    }

    st->fs[chn].width = width;
    st->fs[chn].height = height;
    st->fs[chn].pixfmt = port.pixel_format;
    st->fs[chn].configured = true;

    return RSS_OK;
}

/* ================================================================
 * PORTS FOR A CONSUMER THAT IS NOT A FRAMESOURCE CHANNEL
 *
 * rvd creates a framesource channel per video stream and none for a
 * JPEG stream -- it pairs the JPEG encoder with another stream's
 * framesource instead, and feeds it by group membership. MI has no
 * groups, so on this part that pairing has to become a port of its
 * own. These exist for hal_enc_register_channel to build one with;
 * see its comment for why a dedicated port rather than a shared one.
 * ================================================================ */

/*
 * i6c_fs_port_takes_width -- can this SCL output port be configured this wide?
 *
 * The four ports are not interchangeable, because the four hardware scalers
 * behind them are not: the device reserves scalers 0-3 for ports 0-3 (see
 * i6c_scl_bringup), and the last two are narrow. Board-measured on SSC377QE by
 * asking MI_SCL_SetOutputPortParam for one size after another:
 *
 *   port 0, 1   2560x1920 accepted
 *   port 2, 3   1920x1920 accepted, 1921x1080 refused, 2048x1080 refused,
 *               2560x360 refused
 *
 * So it is a width ceiling and nothing else -- height is free, and the failure
 * is MI_ERR_SCL_ILLEGAL_PARAM at configure time rather than anything visible
 * later. Asking a narrow port for a full-resolution snapshot is what left this
 * part with no snapshots at all.
 */
#define I6C_SCL_NARROW_PORT_FIRST 2
#define I6C_SCL_NARROW_PORT_MAX_WIDTH 1920

static bool i6c_fs_port_takes_width(int port, unsigned int width)
{
    return port < I6C_SCL_NARROW_PORT_FIRST || width <= I6C_SCL_NARROW_PORT_MAX_WIDTH;
}

/*
 * i6c_fs_spare_port -- an SCL output port free for a `width`-wide snapshot, or
 * -1: the lowest, or the highest for a consumer that should leave the low, wide
 * ones to others.
 *
 * Safe to ask at register time because rvd configures every framesource port
 * before creating any encoder channel: pipeline_init runs its fs_create_channel
 * loop to completion first, and that loop skips JPEG streams outright. So an
 * unconfigured port here is genuinely spare rather than merely not configured
 * yet.
 *
 * A shadow is spare too, and that is the case that matters. A cascade sub is
 * recorded as a configured framesource channel while holding no SCL port at all
 * (hal_fs_create_channel), so counting it as occupied reserves a port nothing
 * will ever use -- and on the usual two-stream layout the index it reserves is
 * port 1, the only spare port wide enough for a full-resolution snapshot. That
 * alone is why the full-size JPEG channel used to be handed port 2 and refused.
 */
static int i6c_fs_spare_port(const infinity6c_state_t *st, unsigned int width, bool highest)
{
    int n;

    for (n = 0; n < I6C_MAX_CHN; n++) {
        int i = highest ? I6C_MAX_CHN - 1 - n : n;

        if (st->fs[i].configured && !st->fs[i].shadow)
            continue;
        if (st->fs[i].snapshot)
            continue;
        if (!i6c_fs_port_takes_width(i, width))
            continue;
        return i;
    }

    return -1;
}

/*
 * i6c_fs_snapshot_port -- configure `port` at the given geometry for a snapshot
 * channel.
 *
 * Configure only. Enabling is left to the caller because the order that works
 * for a framesource port is configure, bind, enable -- which is the order rvd
 * drives, fs_create_channel then bind then fs_enable_channel -- and a port
 * enabled before anything is bound to it has nowhere to put a frame.
 *
 * The geometry is passed rather than copied from another port because the
 * channel that needs one may have no port to copy from: a JPEG channel paired
 * with a cascade sub is paired with a framesource that holds no SCL port at
 * all. What it wants is its own size, which is what its encoder channel was
 * created for -- cloning a port was only ever a way of arriving at that.
 */
static int i6c_fs_snapshot_port(infinity6c_state_t *st, int port, unsigned short width,
                                unsigned short height, mi3_pixel_format_t pixfmt)
{
    mi3_scl_port_param_t cfg;
    int ret;

    if (port < 0 || port >= I6C_MAX_CHN || !width || !height)
        return RSS_ERR_INVAL;
    if (!i6c_fs_port_takes_width(port, width))
        return RSS_ERR_NOTSUP;

    memset(&cfg, 0, sizeof(cfg));
    cfg.scl_output_size.width = width;
    cfg.scl_output_size.height = height;
    cfg.mirror = 0;
    cfg.flip = 0;
    cfg.pixel_format = pixfmt;
    cfg.compress_mode = MI3_SYS_COMPRESS_MODE_NONE;

    ret = st->scl.set_port_param(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)port, &cfg);
    if (ret) {
        HAL_LOG_ERR("MI_SCL_SetOutputPortParam(port %d, %ux%u for a snapshot) failed: %d", port,
                    width, height, ret);
        return RSS_ERR_IO;
    }

    st->fs[port].width = width;
    st->fs[port].height = height;
    st->fs[port].pixfmt = pixfmt;
    st->fs[port].configured = true;
    st->fs[port].snapshot = true;

    return RSS_OK;
}

/* rvd registers a JPEG channel on its control thread while its ring thread opens
 * the raw frames, so finding a port and marking it taken is one step. */
static pthread_mutex_t port_lock = PTHREAD_MUTEX_INITIALIZER;

/*
 * i6c_fs_take_port -- find a spare port and configure it. The port, or an error:
 * RSS_ERR_BUSY when none is free that will go this wide.
 */
int i6c_fs_take_port(infinity6c_state_t *st, unsigned short width, unsigned short height,
                     mi3_pixel_format_t pixfmt, bool highest)
{
    int port, ret = RSS_ERR_BUSY;

    pthread_mutex_lock(&port_lock);
    port = i6c_fs_spare_port(st, width, highest);
    if (port >= 0)
        ret = i6c_fs_snapshot_port(st, port, width, height, pixfmt);
    pthread_mutex_unlock(&port_lock);
    return ret == RSS_OK ? port : ret;
}

/*
 * i6c_fs_port_ifc -- turn on IFC compression for an SCL output port.
 *
 * A HW_RING leg to VENC only moves data from an IFC-compressed source port; a
 * frame-fed leg takes none and the JPEG (MJPEG) leg rejects IFC outright. The
 * port is created uncompressed and switched here once the bind type -- and with
 * it the consumer -- is known, so the compression follows the leg rather than
 * being guessed before any encoder channel exists. Geometry and format are
 * re-sent unchanged because MI_SCL_SetOutputPortParam sets the port whole.
 */
int i6c_fs_port_ifc(infinity6c_state_t *st, int port)
{
    mi3_scl_port_param_t cfg;
    int ret;

    if (port < 0 || port >= I6C_MAX_CHN || !st->fs[port].configured)
        return RSS_ERR_INVAL;

    memset(&cfg, 0, sizeof(cfg));
    cfg.scl_output_size.width = st->fs[port].width;
    cfg.scl_output_size.height = st->fs[port].height;
    cfg.mirror = 0;
    cfg.flip = 0;
    cfg.pixel_format = st->fs[port].pixfmt;
    cfg.compress_mode = MI3_SYS_COMPRESS_MODE_IFC;

    ret = st->scl.set_port_param(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)port, &cfg);
    if (ret) {
        HAL_LOG_ERR("MI_SCL_SetOutputPortParam(port %d, IFC) failed: %d", port, ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/* Shared with hal_fs_enable_channel: the same port, reached two ways. */
int i6c_fs_enable_port(infinity6c_state_t *st, int port)
{
    int ret;

    /*
     * A cascade sub has no SCL port to enable; its frames come from the main.
     * Unless a snapshot channel has taken that index for a port of its own, in
     * which case there is a real port here and the encoder is asking for it.
     */
    if (st->fs[port].shadow && !st->fs[port].snapshot)
        return RSS_OK;

    if (st->fs[port].enabled)
        return RSS_OK;

    ret = st->scl.enable_port(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)port);
    if (ret) {
        HAL_LOG_ERR("MI_SCL_EnableOutputPort(%d) failed: %d", port, ret);
        return RSS_ERR_IO;
    }
    st->fs[port].enabled = true;

    /* A shallow queue on the port now that it is producing. */
    i6c_set_output_depth(st, MI3_MODULE_ID_SCL, I6C_SCL_DEV, I6C_SCL_CHN, (unsigned int)port, 1, 3);

    return RSS_OK;
}

/*
 * i6c_fs_disable_port -- stop a port producing, and keep everything else.
 *
 * The configuration, the bind and the snapshot mark all stay, so the same port
 * comes back with i6c_fs_enable_port. This is how a snapshot port rests between
 * readers: a frame-base port writes every frame the scaler produces whether or
 * not its consumer takes one, and MI's rate ratio on the bind drops the surplus
 * only after it has been written (a JL12D2, 2026-11-24: a 1280x960 snapshot
 * port written at 19.99 fps, 732 of 743 frames discarded, with the JPEG channel
 * idle on demand -- about 37 MB/s of DRAM writes for nothing).
 */
int i6c_fs_disable_port(infinity6c_state_t *st, int port)
{
    int ret;

    if (port < 0 || port >= I6C_MAX_CHN)
        return RSS_ERR_INVAL;
    if (!st->fs[port].enabled)
        return RSS_OK;

    ret = st->scl.disable_port(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)port);
    if (ret) {
        /* Still recorded as producing, so the next stop or the teardown tries again. */
        HAL_LOG_ERR("MI_SCL_DisableOutputPort(%d) failed: %d", port, ret);
        return RSS_ERR_IO;
    }
    st->fs[port].enabled = false;

    return RSS_OK;
}

void i6c_fs_release_port(infinity6c_state_t *st, int port)
{
    if (port < 0 || port >= I6C_MAX_CHN)
        return;

    if (st->fs[port].enabled) {
        st->scl.disable_port(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)port);
        st->fs[port].enabled = false;
    }
    pthread_mutex_lock(&port_lock);
    st->fs[port].snapshot = false;
    /*
     * A borrowed index goes back to being what it was. The shadow belongs to the
     * framesource channel and outlives the port the encoder built on top of it,
     * so clearing it here would tell hal_fs_destroy_channel there is a port to
     * tear down where there is none.
     */
    if (!st->fs[port].shadow)
        st->fs[port].configured = false;
    pthread_mutex_unlock(&port_lock);
}

/* A shadow has no port to configure, only the size its raw frames would have. */
static void i6c_fs_shadow_size(infinity6c_fs_chn_t *fs, const rss_fs_config_t *cfg)
{
    bool scaled = cfg->scaler.enable && cfg->scaler.out_width > 0 && cfg->scaler.out_height > 0;

    fs->sub_w = (unsigned short)(scaled ? cfg->scaler.out_width : cfg->width);
    fs->sub_h = (unsigned short)(scaled ? cfg->scaler.out_height : cfg->height);
}

/* Another channel's fs_port_of names this index, so the slot is its port. */
static bool i6c_fs_index_borrowed(const infinity6c_state_t *st, int chn)
{
    int i;

    for (i = 0; i < I6C_MAX_CHN; i++)
        if (i != chn && st->fs_port_of[i] == chn)
            return true;
    return false;
}

/*
 * The SCL port behind framesource channel `chn`, or -1 when the channel is a
 * cascade and that index is another channel's live port.
 */
int i6c_fs_port(const infinity6c_state_t *st, int chn)
{
    if (chn < 0 || chn >= I6C_MAX_CHN)
        return chn;
    if (st->fs_port_of[chn] >= 0)
        return st->fs_port_of[chn];
    /* Still -1 after the cascade flag is cleared, so a second destroy does not
     * treat the other channel's port as this one. */
    if (i6c_fs_index_borrowed(st, chn))
        return -1;
    return chn;
}

/*
 * A channel is busy when it already exists. A scaler port another channel
 * borrowed, and a slot that is only a snapshot, are not this channel.
 */
static bool i6c_fs_chn_busy(const infinity6c_state_t *st, int chn)
{
    if (chn < 0 || chn >= I6C_MAX_CHN)
        return true;
    if (st->fs_cascade[chn] || st->fs_port_of[chn] >= 0)
        return true;
    if (!st->fs[chn].configured)
        return false;
    if (st->fs[chn].snapshot && !st->fs[chn].shadow)
        return false;
    if (i6c_fs_index_borrowed(st, chn))
        return false;
    return true;
}

/* A cascade sub. A borrowed live port is not written. A snapshot that is not
 * borrowed gets shadow set beside it. */
static void i6c_fs_mark_cascade(infinity6c_state_t *st, int chn)
{
    st->fs_cascade[chn] = true;
    if (i6c_fs_index_borrowed(st, chn))
        return;
    st->fs[chn].configured = true;
    st->fs[chn].shadow = true;
}

/*
 * i6c_sub_from_port -- RSS_I6C_SUB_SOURCE=port: a second video stream gets a scaler
 * port of its own, bound frame-by-frame, instead of the VENC cascade. `cascade`, or
 * the variable unset, is the cascade; any other value warns and means the cascade.
 *
 * Opt-in while it is proven. The cascade is the vendor's sub-ring path, but on
 * a JL12D2 (2026-11-13) it hung after ten minutes to
 * an hour with the sub on: "[venc0_P0_MAIN] ... no wakeup event for more than 5
 * seconds", then MI_SYS_UnBindChannelPort waiting forever on VENC chn 1 port 1
 * (workingTask 2, FinishTask 0), and the watchdog's restarts ending in reboots.
 * It also keeps a whole main frame in venc_ring_priMma (7.24 MiB at 2592x1944)
 * and doubled the encoder's peak bus demand (a JL12D2, 2026-11-24). The other
 * way: the main as a ring on port 0 and the sub on port 2 to the same H.26x
 * device, frame mode.
 *
 * In this mode the main channel's RewindCnt in /proc/mi_modules/mi_venc
 * climbs by one to four a frame. That is normal: the encoder takes one main
 * frame at a time, and MI offers it the next one while the current one is
 * still encoding, then offers it again later. No frame is lost.
 */
static bool i6c_sub_from_port(void)
{
    const char *s = getenv("RSS_I6C_SUB_SOURCE");

    if (!s || !strcmp(s, "cascade"))
        return false;
    if (!strcmp(s, "port"))
        return true;
    HAL_LOG_WARN("infinity6c: RSS_I6C_SUB_SOURCE=%s is not cascade or port -- using cascade", s);
    return false;
}

int hal_fs_create_channel(void *ctx, int chn, const rss_fs_config_t *cfg)
{
    int ret;

    I6C_ENTER(ctx, chn, st);

    if (!cfg)
        return RSS_ERR_INVAL;
    if (i6c_fs_chn_busy(st, chn))
        return RSS_ERR_BUSY;

    if ((ret = i6c_pipeline_create(st, cfg)) != RSS_OK)
        return ret;

    /*
     * RSS_I6C_SUB_SOURCE=port: the second video stream on a frame-mode port of
     * its own. A narrow port first (2, then 3); port 1 only if the sub is wider
     * than the narrow scalers. A refused apply tries the next port before the
     * cascade fallback.
     */
    if (st->scl_video_port >= 0 && i6c_sub_from_port()) {
        static const int order[] = {2, 3, 1};
        unsigned int w = cfg->scaler.enable && cfg->scaler.out_width > 0
                             ? (unsigned int)cfg->scaler.out_width
                             : cfg->width;
        size_t i;

        pthread_mutex_lock(&port_lock);
        for (i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
            int port = order[i];

            if (port >= I6C_MAX_CHN || st->fs[port].configured || st->fs[port].snapshot)
                continue;
            if (!i6c_fs_port_takes_width(port, w))
                continue;
            if (i6c_fs_apply(st, port, cfg) != RSS_OK)
                continue;
            st->fs_port_of[chn] = port;
            pthread_mutex_unlock(&port_lock);
            HAL_LOG_INFO("infinity6c: fs chn %d on SCL port %d, frame mode "
                         "(RSS_I6C_SUB_SOURCE=port), %ux%u",
                         chn, port, st->fs[port].width, st->fs[port].height);
            return RSS_OK;
        }
        pthread_mutex_unlock(&port_lock);
        HAL_LOG_WARN("infinity6c: fs chn %d: no SCL port for a %u-wide frame-mode sub -- "
                     "cascading it instead",
                     chn, w);
    }

    /*
     * One SCL output port feeds the encoder ring, and the first video framesource
     * owns it. A second video stream is by default a VENC main->sub cascade off
     * that port, so it is recorded as a shadow: no port to apply, enable or tear
     * down. The encoder makes the cascade at bind time; see i6c_bind_scl_to_venc.
     */
    if (st->scl_video_port >= 0) {
        i6c_fs_mark_cascade(st, chn);
        i6c_fs_shadow_size(&st->fs[chn], cfg);
        HAL_LOG_INFO("infinity6c: fs chn %d is a VENC cascade sub of fs chn %d, no SCL port", chn,
                     st->scl_video_port);
        return RSS_OK;
    }

    if ((ret = i6c_fs_apply(st, chn, cfg)) != RSS_OK) {
        i6c_pipeline_destroy(st);
        return ret;
    }
    st->scl_video_port = chn;

    HAL_LOG_INFO("infinity6c: fs chn %d configured, %ux%u", chn, st->fs[chn].width,
                 st->fs[chn].height);
    return RSS_OK;
}

int hal_fs_set_channel_attr(void *ctx, int chn, const rss_fs_config_t *cfg)
{
    int port;

    I6C_ENTER(ctx, chn, st);
    port = i6c_fs_port(st, chn);

    if (!cfg)
        return RSS_ERR_INVAL;
    if (port < 0)
        return RSS_OK;
    if (!st->fs[port].configured)
        return RSS_ERR_INVAL;

    /*
     * A cascade sub carries no SCL port; its size is the encoder channel's.
     * A snapshot port that shares the index is not this channel's geometry
     * either, including after destroy has cleared the shadow and left the
     * snapshot.
     */
    if (st->fs[port].shadow || st->fs[port].snapshot) {
        if (st->fs[port].shadow)
            i6c_fs_shadow_size(&st->fs[chn], cfg);
        return RSS_OK;
    }

    return i6c_fs_apply(st, port, cfg);
}

int hal_fs_enable_channel(void *ctx, int chn)
{
    int port;

    I6C_ENTER(ctx, chn, st);
    port = i6c_fs_port(st, chn);

    if (port < 0)
        return RSS_OK;
    if (!st->fs[port].configured)
        return RSS_ERR_INVAL;

    /*
     * As in hal_fs_disable_channel: the port at this index is a snapshot
     * channel's, and this framesource channel is a cascade sub with no port.
     * Starting the sub must not start the snapshot port, which rests until its
     * first reader enables it through i6c_fs_enable_port.
     */
    if (st->fs[port].snapshot)
        return RSS_OK;

    return i6c_fs_enable_port(st, port);
}

int hal_fs_disable_channel(void *ctx, int chn)
{
    int ret;

    I6C_ENTER(ctx, chn, st);
    chn = i6c_fs_port(st, chn); /* the port from here on */
    if (chn < 0)
        return RSS_OK;

    /*
     * The port at this index is a snapshot channel's, not this framesource
     * channel's -- this one is a cascade sub with no port. Disabling it here
     * would stop another stream's snapshots on a call that has nothing to do
     * with them; the encoder releases it in hal_enc_unregister_channel.
     */
    if (st->fs[chn].snapshot)
        return RSS_OK;

    if (!st->fs[chn].enabled)
        return RSS_OK;

    ret = st->scl.disable_port(I6C_DEV_ID(I6C_SCL_DEV), I6C_SCL_CHN, (unsigned int)chn);
    st->fs[chn].enabled = false;
    if (ret) {
        HAL_LOG_ERR("MI_SCL_DisableOutputPort(%d) failed: %d", chn, ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

int hal_fs_destroy_channel(void *ctx, int chn)
{
    int port;

    I6C_ENTER(ctx, chn, st);
    port = i6c_fs_port(st, chn);

    if (port < 0) {
        if (!st->fs_cascade[chn])
            return RSS_OK;
        st->fs_cascade[chn] = false;
        i6c_pipeline_destroy(st);
        return RSS_OK;
    }
    if (!st->fs[port].configured) {
        if (!st->fs_cascade[chn])
            return RSS_OK;
        st->fs_cascade[chn] = false;
        i6c_pipeline_destroy(st);
        return RSS_OK;
    }

    i6c_raw_close(st, chn);
    hal_fs_disable_channel(ctx, chn);
    /* A snapshot channel's port survives its host index being destroyed; it is
     * released with the encoder channel that built it. */
    if (!st->fs[port].snapshot)
        st->fs[port].configured = false;
    st->fs[port].shadow = false;
    st->fs_port_of[chn] = -1;
    st->fs_cascade[chn] = false;
    if (st->scl_video_port == chn)
        st->scl_video_port = -1;

    /* Drops the shared chain once the last channel using it is gone. */
    i6c_pipeline_destroy(st);

    return RSS_OK;
}

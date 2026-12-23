/*
 * Host-side test of the cascade bookkeeping in infinity6c/hal_encoder.c.
 *
 * Same construction as testest_isp_i6c.c: the real translation unit is included rather
 * than copied, so what is tested is what ships, and MI is stubbed by filling in
 * the function pointers in infinity6c_state_t.
 *
 * What this suite is about is a topology no other backend has. Only one SCL port
 * can ring an H.26x channel on this part, so the second video stream is not a
 * scaler port at all: it is a VENC main->sub cascade, chn 1 fed from chn 0 inside
 * the encoder. That makes the sub's liveness a property of a channel it does not
 * own, and every assertion here is some form of the same question -- what happens
 * to the sub when the main is taken away and given back, which is what rvd does
 * on set-resolution and set-codec.
 *
 * The MI calls are recorded as a trace rather than as counters, because the
 * ordering is half of what is being tested: unbinding a sub after its main is
 * destroyed is not the same as unbinding it before, and on hardware the wrong
 * one wedges in the kernel rather than failing.
 */

#define PLATFORM_INFINITY6C 1
#define HAL_MODULE_VIDEO 1

#include "infinity6c/hal_encoder.c"

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>

/*
 * Silent, but it keeps what it was given: one of the behaviours below is a
 * warning, and a diagnostic's whole observable behaviour is the line it prints.
 */
static char g_log[8192];
static size_t g_log_len;

static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    size_t room = sizeof(g_log) - g_log_len;
    va_list ap;
    int n;

    (void)level;
    (void)file;
    (void)line;

    /* Two bytes: one for the newline, one for the terminator. */
    if (room < 3)
        return;

    va_start(ap, fmt);
    n = vsnprintf(g_log + g_log_len, room - 2, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;

    g_log_len += (size_t)n < room - 2 ? (size_t)n : room - 3;
    g_log[g_log_len++] = '\n';
    g_log[g_log_len] = '\0';
}

/* Terminating as well as rewinding, so a stale line cannot be matched. */
static void log_reset(void)
{
    g_log_len = 0;
    g_log[0] = '\0';
}

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

static int failures;

#define CHECK(cond, fmt, ...)                                                                      \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__);                    \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

/* ================================================================
 * THE REST OF THE BACKEND
 *
 * hal_encoder.c calls into its neighbours for ports, overlay and buffering.
 * None of that is what this suite is about, and all of it succeeds quietly --
 * a cascade sub touches none of it anyway, holding no port of its own.
 * ================================================================ */

void i6c_set_output_depth(infinity6c_state_t *st, mi3_module_t mod, unsigned int dev,
                          unsigned int chn, unsigned int port, unsigned int min, unsigned int max)
{
    (void)st;
    (void)mod;
    (void)dev;
    (void)chn;
    (void)port;
    (void)min;
    (void)max;
}

int i6c_fs_spare_port(const infinity6c_state_t *st, unsigned int width)
{
    (void)st;
    (void)width;
    return -1;
}

int i6c_fs_snapshot_port(infinity6c_state_t *st, int port, unsigned short width,
                         unsigned short height, mi3_pixel_format_t pixfmt)
{
    (void)st;
    (void)port;
    (void)width;
    (void)height;
    (void)pixfmt;
    return RSS_OK;
}

int i6c_fs_port_ifc(infinity6c_state_t *st, int port)
{
    (void)st;
    (void)port;
    return RSS_OK;
}

int i6c_fs_enable_port(infinity6c_state_t *st, int port)
{
    (void)st;
    (void)port;
    return RSS_OK;
}

void i6c_fs_release_port(infinity6c_state_t *st, int port)
{
    (void)st;
    (void)port;
}

void i6c_osd_flush_pending(infinity6c_state_t *st, int chn)
{
    (void)st;
    (void)chn;
}

void i6c_osd_release_all(infinity6c_state_t *st)
{
    (void)st;
}

void i6c_isp_note_frame(infinity6c_state_t *st)
{
    (void)st;
}

void i6c_pipeline_destroy(infinity6c_state_t *st)
{
    (void)st;
}

/* ================================================================
 * MI
 * ================================================================ */

static char g_trace[4096];
static size_t g_trace_len;

static void trace(const char *fmt, ...)
{
    size_t room = sizeof(g_trace) - g_trace_len;
    va_list ap;
    int n;

    if (room < 3)
        return;

    va_start(ap, fmt);
    n = vsnprintf(g_trace + g_trace_len, room - 2, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;

    g_trace_len += (size_t)n < room - 2 ? (size_t)n : room - 3;
    g_trace[g_trace_len++] = '\n';
    g_trace[g_trace_len] = '\0';
}

static void trace_reset(void)
{
    g_trace_len = 0;
    g_trace[0] = '\0';
}

/* Where a line sits in the trace, or -1. Ordering is asserted by comparing two. */
static int at(const char *needle)
{
    const char *hit = strstr(g_trace, needle);

    return hit ? (int)(hit - g_trace) : -1;
}

static int fake_create_dev(unsigned int device, mi3_venc_dev_init_t *config)
{
    (void)config;
    trace("create_dev(%u)", device);
    return 0;
}

static int fake_destroy_dev(unsigned int device)
{
    trace("destroy_dev(%u)", device);
    return 0;
}

/*
 * What the driver holds per channel, and how often each rate-control call came. attr and rcp are
 * the last ones sent. live is what the encoder runs with, which GetRcParam reports and which
 * takes them only with the next frame (next_frame): the attribute first, whose VBR and AVBR
 * bounds set the I-frame pair too, then RcParam. GetRcParam loses the two size caps in CBR.
 */
static struct {
    mi3_venc_chn_attr_t attr;
    mi3_venc_rc_param_t rcp;
    i6c_rc_fields live;
    bool attr_new, rcp_new;
    mi3_venc_super_frame_cfg_t sf;
    uint32_t prio;
} g_drv[3];
static int g_rcp_sets, g_sf_sets, g_prio_sets;
static int g_rcp_ret, g_rcp_get_ret, g_sf_ret, g_prio_ret;
static int g_rcp_fail_next; /* refuse this many SetRcParam, then take them */

static void next_frame(unsigned int chn)
{
    mi3_venc_rc_t *rate = &g_drv[chn].attr.rc_attr;
    i6c_rc_arm arm = i6c_rc_arm_of(rate->rc_mode);

    if (g_drv[chn].attr_new && arm == I6C_RC_ARM_VBR) {
        g_drv[chn].live.min_iqp = (int)rate->attr_h264_vbr.min_qp;
        g_drv[chn].live.max_iqp = (int)rate->attr_h264_vbr.max_qp;
    } else if (g_drv[chn].attr_new && arm == I6C_RC_ARM_AVBR) {
        g_drv[chn].live.min_iqp = (int)rate->attr_h264_avbr.min_qp;
        g_drv[chn].live.max_iqp = (int)rate->attr_h264_avbr.max_qp;
    }
    if (g_drv[chn].rcp_new)
        i6c_rc_decode(arm, &g_drv[chn].rcp, &g_drv[chn].live);
    g_drv[chn].attr_new = g_drv[chn].rcp_new = false;
}

static int fake_get_chn_attr(uint32_t dev, uint32_t chn, mi3_venc_chn_attr_t *attr)
{
    (void)dev;
    *attr = g_drv[chn].attr;
    return 0;
}

static int fake_set_chn_attr(uint32_t dev, uint32_t chn, mi3_venc_chn_attr_t *attr)
{
    (void)dev;
    g_drv[chn].attr = *attr;
    g_drv[chn].attr_new = true;
    return 0;
}

static int fake_get_rc_param(uint32_t dev, uint32_t chn, mi3_venc_rc_param_t *param)
{
    (void)dev;
    if (g_rcp_get_ret)
        return g_rcp_get_ret;
    i6c_rc_encode(i6c_rc_arm_of(g_drv[chn].attr.rc_attr.rc_mode), &g_drv[chn].live, param);
    if (g_drv[chn].attr.rc_attr.rc_mode == MI3_VENC_RC_MODE_H264CBR) {
        param->param_h264_cbr.max_i_size = 0;
        param->param_h264_cbr.max_p_size = 0;
    }
    return 0;
}

static int fake_set_rc_param(uint32_t dev, uint32_t chn, mi3_venc_rc_param_t *param)
{
    (void)dev;
    g_rcp_sets++;
    if (g_rcp_ret)
        return g_rcp_ret;
    if (g_rcp_fail_next && g_rcp_fail_next--)
        return -1;
    g_drv[chn].rcp = *param;
    g_drv[chn].rcp_new = true;
    return 0;
}

static int fake_set_superfrm(uint32_t dev, uint32_t chn, mi3_venc_super_frame_cfg_t *cfg)
{
    (void)dev;
    g_sf_sets++;
    if (g_sf_ret)
        return g_sf_ret;
    g_drv[chn].sf = *cfg;
    return 0;
}

static int fake_get_superfrm(uint32_t dev, uint32_t chn, mi3_venc_super_frame_cfg_t *cfg)
{
    (void)dev;
    *cfg = g_drv[chn].sf;
    return 0;
}

static int fake_set_rc_prio(uint32_t dev, uint32_t chn, uint32_t *prio)
{
    (void)dev;
    g_prio_sets++;
    if (g_prio_ret)
        return g_prio_ret;
    g_drv[chn].prio = *prio;
    return 0;
}

static int fake_get_rc_prio(uint32_t dev, uint32_t chn, uint32_t *prio)
{
    (void)dev;
    *prio = g_drv[chn].prio;
    return 0;
}

static int fake_create_chn(unsigned int device, unsigned int channel, mi3_venc_chn_attr_t *config)
{
    memset(&g_drv[channel], 0, sizeof(g_drv[channel]));
    g_drv[channel].attr = *config;
    g_drv[channel].live.min_qp = g_drv[channel].live.min_iqp = 12;
    g_drv[channel].live.max_qp = g_drv[channel].live.max_iqp = 48;
    g_drv[channel].attr_new = true;
    trace("create_chn(%u,%u)", device, channel);
    return 0;
}

static int fake_destroy_chn(unsigned int device, unsigned int channel)
{
    trace("destroy_chn(%u,%u)", device, channel);
    return 0;
}

static int fake_set_src_conf(unsigned int device, unsigned int channel, mi3_venc_src_mode_t *config)
{
    (void)config;
    trace("set_src_conf(%u,%u)", device, channel);
    return 0;
}

static int fake_start_recv(unsigned int device, unsigned int channel)
{
    trace("start_recv(%u,%u)", device, channel);
    return 0;
}

static int fake_stop_recv(unsigned int device, unsigned int channel)
{
    trace("stop_recv(%u,%u)", device, channel);
    return 0;
}

static int fake_close_fd(unsigned int device, unsigned int channel)
{
    trace("close_fd(%u,%u)", device, channel);
    return 0;
}

static int fake_config_pool(unsigned short soc_id, mi3_pool_config_t *config)
{
    (void)soc_id;
    (void)config;
    return 0;
}

/* What a bind refuses, and how many were asked for. */
static int g_bind_ret;
static int g_refuse_cascade;
static int g_binds;

static const char *mod_name(mi3_module_t mod)
{
    return mod == MI3_MODULE_ID_VENC ? "venc" : "scl";
}

static int fake_bind_ext(unsigned short soc_id, mi3_chn_port_t *src, mi3_chn_port_t *dest,
                         unsigned int src_fps, unsigned int dest_fps, mi3_bind_type_t link,
                         unsigned int link_param)
{
    (void)soc_id;
    (void)src_fps;
    (void)link_param;

    g_binds++;
    if (g_bind_ret)
        return g_bind_ret;
    /* A cascade is the VENC -> VENC leg; the main's own is SCL -> VENC. */
    if (g_refuse_cascade && src->mod_id == MI3_MODULE_ID_VENC)
        return -1;

    trace("bind(%s%u:%u.%u->%s%u:%u,%s,%ufps)", mod_name(src->mod_id), src->dev_id, src->chn_id,
          src->port_id, mod_name(dest->mod_id), dest->dev_id, dest->chn_id,
          link == MI3_SYS_BIND_TYPE_HW_RING ? "ring" : "frame", dest_fps);
    return 0;
}

static int fake_unbind(unsigned short soc_id, mi3_chn_port_t *src, mi3_chn_port_t *dest)
{
    (void)soc_id;

    trace("unbind(%s%u:%u.%u->%s%u:%u)", mod_name(src->mod_id), src->dev_id, src->chn_id,
          src->port_id, mod_name(dest->mod_id), dest->dev_id, dest->chn_id);
    return 0;
}

/* ================================================================
 * THE PIPELINE rvd BUILDS
 * ================================================================ */

static void reset(infinity6c_state_t *st, rss_hal_ctx_t *ctx)
{
    int i;

    memset(st, 0, sizeof(*st));
    memset(ctx, 0, sizeof(*ctx));
    ctx->platform = st;

    st->fps = 25;
    for (i = 0; i < I6C_MAX_CHN; i++) {
        st->enc[i].src_port = -1;
        st->enc[i].cascade_src = -1;
        st->enc[i].fd = -1;
    }
    for (i = 0; i < I6C_VENC_DEV_SLOTS; i++)
        st->enc_ring_chn[i] = -1;

    st->venc.create_dev = fake_create_dev;
    st->venc.destroy_dev = fake_destroy_dev;
    st->venc.create_chn = fake_create_chn;
    st->venc.destroy_chn = fake_destroy_chn;
    st->venc.set_src_conf = fake_set_src_conf;
    st->venc.start_recv = fake_start_recv;
    st->venc.stop_recv = fake_stop_recv;
    st->venc.close_fd = fake_close_fd;
    st->venc.get_chn_attr = fake_get_chn_attr;
    st->venc.set_chn_attr = fake_set_chn_attr;
    st->venc.get_rc_param = fake_get_rc_param;
    st->venc.set_rc_param = fake_set_rc_param;
    st->venc.set_superfrm = fake_set_superfrm;
    st->venc.get_superfrm = fake_get_superfrm;
    st->venc.set_rc_prio = fake_set_rc_prio;
    st->venc.get_rc_prio = fake_get_rc_prio;
    st->sys.bind_ext = fake_bind_ext;
    st->sys.unbind = fake_unbind;
    st->sys.config_pool = fake_config_pool;

    g_bind_ret = 0;
    g_refuse_cascade = 0;
    g_binds = 0;
    memset(g_drv, 0, sizeof(g_drv));
    g_rcp_sets = g_sf_sets = g_prio_sets = 0;
    g_rcp_ret = g_rcp_get_ret = g_sf_ret = g_prio_ret = g_rcp_fail_next = 0;
    trace_reset();
    log_reset();
}

static rss_video_config_t video_cfg(unsigned short w, unsigned short h)
{
    rss_video_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.codec = RSS_CODEC_H265;
    cfg.width = w;
    cfg.height = h;
    cfg.fps_num = 25;
    cfg.fps_den = 1;
    cfg.bitrate = 2048;
    cfg.gop_length = 50;
    cfg.rc_mode = RSS_RC_CBR;
    return cfg;
}

/*
 * What rvd does for a video stream: create the channel, then bind it. hal_bind
 * passes the framesource channel as the port and zero for the rate, and for the
 * sub the bind lands in the cascade path instead.
 */
static void bring_up_stream(rss_hal_ctx_t *ctx, infinity6c_state_t *st, int chn, unsigned short w,
                            unsigned short h)
{
    rss_video_config_t cfg = video_cfg(w, h);

    assert(hal_enc_create_channel(ctx, chn, &cfg) == RSS_OK);
    assert(i6c_bind_scl_to_venc(st, chn, chn, 0) == RSS_OK);
}

/* Both video streams, the shape every test here starts from. */
static void bring_up_both(rss_hal_ctx_t *ctx, infinity6c_state_t *st)
{
    reset(st, ctx);
    bring_up_stream(ctx, st, 0, 1920, 1080);
    bring_up_stream(ctx, st, 1, 640, 360);
}

/* ================================================================
 * TESTS
 * ================================================================ */

/* Nothing asked of the rate-control extras: the path without them. */
static const i6c_venc_rcx_t no_rcx;

static void test_the_sub_cascades_off_the_main(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);

    /* The premise of everything below: chn 1 has no SCL port, it has chn 0. */
    CHECK(st.enc[0].uses_ring, "the first H.26x channel must take the ring");
    CHECK(!st.enc[1].uses_ring, "the second must not take a second ring");
    CHECK(st.enc[1].cascade && st.enc[1].cascade_src == 0,
          "chn 1 must be a cascade off chn 0, got cascade=%d src=%d", st.enc[1].cascade,
          st.enc[1].cascade_src);
    CHECK(at("bind(scl0:0.0->venc0:0,ring,25fps)") >= 0,
          "the main rings off its SCL port, got:\n%s", g_trace);
    CHECK(at("bind(venc0:0.0->venc0:1,ring,25fps)") >= 0, "the sub rings off the main, got:\n%s",
          g_trace);
}

/*
 * The bug: rvd's set-resolution destroys and recreates one channel, and when
 * that channel is the main, the sub is fed by it. Left bound, the sub points at
 * a destroyed channel and polls ETIMEDOUT until the daemon restarts.
 */
static void test_destroying_the_main_unhooks_the_sub_first(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);
    trace_reset();

    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");

    CHECK(at("unbind(venc0:0.0->venc0:1)") >= 0, "the sub must be unbound, got:\n%s", g_trace);
    CHECK(at("stop_recv(0,1)") >= 0, "the sub must stop receiving, got:\n%s", g_trace);

    /*
     * Before, not after. An encoder left receiving across its unbind strands an
     * MI task that the kernel flush then waits on forever, and unbinding a sub
     * from a channel MI no longer has is not a wait anyone returns from. This is
     * the order i6c_teardown_all uses on the path that always worked.
     */
    CHECK(at("stop_recv(0,1)") < at("unbind(venc0:0.0->venc0:1)"),
          "the sub stops receiving before it is unbound, got:\n%s", g_trace);
    CHECK(at("unbind(venc0:0.0->venc0:1)") < at("destroy_chn(0,0)"),
          "the sub is unbound before its main is destroyed, got:\n%s", g_trace);

    /* The sub is a stream rvd never asked about. It keeps its channel. */
    CHECK(at("destroy_chn(0,1)") < 0, "the sub's own channel must survive, got:\n%s", g_trace);
    CHECK(st.enc[1].created, "the sub must still be created");
    CHECK(st.enc[1].width == 640 && st.enc[1].height == 360,
          "the sub keeps its own geometry, got %ux%u", st.enc[1].width, st.enc[1].height);
    CHECK(!st.enc[1].bound && !st.enc[1].cascade && !st.enc[1].receiving,
          "the sub must be left unbound and stopped");
    CHECK(st.enc[1].cascade_pending, "the sub must be recorded as waiting for a main");
}

/* And the other half: the new main picks the waiting sub back up. */
static void test_the_new_main_takes_the_waiting_sub(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    trace_reset();

    /* set-resolution's second half: the same channel back at a new size. */
    bring_up_stream(&ctx, &st, 0, 1280, 720);

    CHECK(at("bind(venc0:0.0->venc0:1,ring,25fps)") >= 0,
          "the sub must be re-cascaded off the new main, got:\n%s", g_trace);
    CHECK(at("start_recv(0,1)") >= 0, "the sub must be started again, got:\n%s", g_trace);
    CHECK(st.enc[1].bound && st.enc[1].cascade && st.enc[1].cascade_src == 0,
          "the sub must be bound to the new main again");
    CHECK(st.enc[1].receiving, "the sub must be receiving again");
    CHECK(!st.enc[1].cascade_pending, "nothing is waiting once it is bound");

    /*
     * After the main is itself bound and receiving. A cascade source that is not
     * yet fed has no ring to hang anything off.
     */
    CHECK(at("bind(scl0:0.0->venc0:0,ring,25fps)") < at("bind(venc0:0.0->venc0:1,ring,25fps)"),
          "the main is bound before the sub cascades off it, got:\n%s", g_trace);
}

/*
 * The sub's geometry is its own and the main's is the main's. A resize of one
 * must not resize the other -- rvd sets the sub's size separately, and the VENC
 * cascade is what reduces the frame.
 */
static void test_the_resize_does_not_reach_the_sub(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    bring_up_stream(&ctx, &st, 0, 1280, 720);

    CHECK(st.enc[0].width == 1280 && st.enc[0].height == 720,
          "the main is at its new size, got %ux%u", st.enc[0].width, st.enc[0].height);
    CHECK(st.enc[1].width == 640 && st.enc[1].height == 360, "the sub is unchanged, got %ux%u",
          st.enc[1].width, st.enc[1].height);
}

/*
 * A sub that is destroyed while waiting is gone, not waiting. Otherwise the next
 * main to come up would bind a channel MI no longer has -- the same class of
 * mistake as the bug itself, in the other direction.
 */
static void test_a_sub_destroyed_while_waiting_is_not_rebound(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    CHECK(hal_enc_destroy_channel(&ctx, 1) == RSS_OK, "destroying the sub must succeed");
    CHECK(!st.enc[1].cascade_pending, "a destroyed sub is not waiting for anything");
    trace_reset();

    bring_up_stream(&ctx, &st, 0, 1280, 720);

    CHECK(at("bind(venc0:0.0->venc0:1") < 0,
          "nothing must be cascaded onto a destroyed channel, "
          "got:\n%s",
          g_trace);
}

/*
 * A cascade that will not go back is a lost sub stream and not a lost main. rvd
 * asked for the main; it gets it.
 */
static void test_a_refused_cascade_does_not_take_the_main_down(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = video_cfg(1280, 720);

    bring_up_both(&ctx, &st);
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "the main must be created");

    g_refuse_cascade = 1;
    CHECK(i6c_bind_scl_to_venc(&st, 0, 0, 0) == RSS_OK,
          "the main's own bind succeeded, so the main's bind must report success");
    CHECK(st.enc[0].bound && st.enc[0].receiving, "the main must be up regardless");
    CHECK(g_binds >= 2, "the cascade must have been attempted, got %d binds", g_binds);
    CHECK(!st.enc[1].bound, "the sub must not be marked bound after a refusal");

    /* Still waiting, so the next main gets to try. */
    CHECK(st.enc[1].cascade_pending, "a refused sub keeps waiting for a main");

    g_refuse_cascade = 0;
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    bring_up_stream(&ctx, &st, 0, 1280, 720);
    CHECK(st.enc[1].bound && st.enc[1].cascade,
          "the next main must pick up the sub the last one could not");
}

/* The full teardown still leads with its own pre-pass, through the same helper. */
static void test_the_full_teardown_still_unhooks_first(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_both(&ctx, &st);
    trace_reset();

    i6c_teardown_all(&st);

    CHECK(at("unbind(venc0:0.0->venc0:1)") >= 0, "the sub must be unbound, got:\n%s", g_trace);
    CHECK(at("unbind(venc0:0.0->venc0:1)") < at("destroy_chn(0,0)"),
          "the sub is unbound before the main is destroyed, got:\n%s", g_trace);
    CHECK(at("destroy_chn(0,1)") >= 0, "the sub is destroyed too on this path, got:\n%s", g_trace);
    CHECK(at("destroy_chn(0,0)") < at("destroy_dev(0)"),
          "channels go before their device, got:\n%s", g_trace);
}

/*
 * A JPEG channel is not a sub. It is frame-based off a port of its own, so a
 * main going away must not stop or unbind it.
 */
static void test_a_jpeg_channel_is_not_a_sub(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = video_cfg(1920, 1080);

    bring_up_both(&ctx, &st);
    cfg.codec = RSS_CODEC_JPEG;
    CHECK(hal_enc_create_channel(&ctx, 2, &cfg) == RSS_OK, "the JPEG channel must be created");
    CHECK(i6c_bind_scl_to_venc(&st, 0, 2, 1) == RSS_OK, "the JPEG channel must bind");
    CHECK(!st.enc[2].cascade, "a JPEG channel never cascades");
    trace_reset();

    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");

    CHECK(at("stop_recv(8,2)") < 0, "the JPEG channel must be left alone, got:\n%s", g_trace);
    CHECK(st.enc[2].bound, "the JPEG channel keeps its own bind");
    CHECK(!st.enc[2].cascade_pending, "the JPEG channel is not waiting for a main");
}

/*
 * The cascade only scales down. A sub larger than its main is a bind MI takes
 * and does not honour -- measured on an SSC377QE, where a main dropped to
 * 320x240 under a 640x480 sub left that sub polling ETIMEDOUT until the main was
 * grown again. Legal, transient, self-healing, and completely silent, which is
 * the part that is fixed here.
 */
static void test_a_sub_larger_than_its_main_says_so(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    /* The ordinary way round says nothing. */
    bring_up_both(&ctx, &st);
    CHECK(strstr(g_log, "only scales down") == NULL,
          "a sub smaller than its main is unremarkable, got:\n%s", g_log);

    /* And the resize that inverts them warns, naming both sizes. */
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroying the main must succeed");
    log_reset();
    bring_up_stream(&ctx, &st, 0, 320, 240);

    CHECK(strstr(g_log, "venc chn 1 is 640x360 and cascades off chn 0 at 320x240") != NULL,
          "the warning must name the sub, the main and both sizes, got:\n%s", g_log);
    CHECK(strstr(g_log, "only scales down") != NULL, "the warning must say why, got:\n%s", g_log);

    /* A warning, not a refusal: rvd asked for this and the state is recoverable. */
    CHECK(st.enc[1].bound && st.enc[1].cascade, "the sub is still bound");
    CHECK(!st.enc[1].cascade_pending, "and is not left waiting");
}

/*
 * The rate-mode numbers that go on the wire.
 *
 * This SoC's driver speaks the UBR enum -- H.264 1..6, MJPEG 7..9, H.265 10..14
 * -- and not the numbering the SDK document prints, which stops at 12. The two
 * agree on CBR and VBR for H.264 and disagree on everything else, so a revert to
 * the published enum would keep the default path working and quietly change
 * what every other mode means. That is what this pins.
 *
 * The values were confirmed against an SSC377QE: each one was set with
 * `raptorctl rvd set-rc-mode` and read back out of
 * /proc/mi_modules/mi_venc/mi_venc0, which names the mode the driver is
 * actually in.
 */
static void test_rc_modes_use_the_drivers_numbering(void)
{
    static const struct {
        rss_rc_mode_t ask;
        unsigned int h264;
        unsigned int h265;
        const char *proc_name;
    } expect[] = {
        {RSS_RC_CBR, 1, 10, "CBR"},         {RSS_RC_VBR, 2, 11, "VBR"},
        {RSS_RC_FIXQP, 5, 13, "FixQP"},     {RSS_RC_SMART, 6, 14, "AVBR"},
        {RSS_RC_CAPPED_VBR, 6, 14, "AVBR"}, {RSS_RC_CAPPED_QUALITY, 6, 14, "AVBR"},
    };
    rss_video_config_t cfg;
    mi3_venc_rc_t rate;
    size_t i;

    for (i = 0; i < sizeof(expect) / sizeof(expect[0]); i++) {
        memset(&cfg, 0, sizeof(cfg));
        cfg.rc_mode = expect[i].ask;
        cfg.bitrate = 5000000;

        (void)i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H264E, &no_rcx);
        CHECK((unsigned)rate.rc_mode == expect[i].h264, "H.264 %s -> %u, got %u",
              expect[i].proc_name, expect[i].h264, rate.rc_mode);

        /* The half that used to be unreachable: H.265 CBR was refused outright
         * and H.265 AVBR oopsed the kernel, both because the number was one
         * low. Neither is substituted any more. */
        (void)i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E, &no_rcx);
        CHECK((unsigned)rate.rc_mode == expect[i].h265, "H.265 %s -> %u, got %u",
              expect[i].proc_name, expect[i].h265, rate.rc_mode);
    }

    /* Every value lands inside the range the driver's CheckRcMode enforces. */
    for (i = 0; i < sizeof(expect) / sizeof(expect[0]); i++) {
        CHECK(expect[i].h264 >= 1 && expect[i].h264 <= 6, "H.264 modes are 1..6");
        CHECK(expect[i].h265 >= 10 && expect[i].h265 <= 14, "H.265 modes are 10..14");
    }
}

/*
 * MaxQp is the ceiling and MinQp the floor, and the ceiling is the larger
 * number.
 *
 * The VBR struct's last two words are what /proc/mi_modules/mi_venc/mi_venc0
 * prints as MaxQp and MinQp. Filling them from
 * raptor's min_qp and max_qp respectively -- on the reasoning that smaller QP
 * is better quality, so min_qp is the "best" bound -- produces a range whose
 * ceiling sits under its floor.
 *
 * That does not fail anywhere it can be seen. The encoder keeps emitting at
 * full frame rate, pinned to QP 20 because QP may never rise above it, which at
 * 2560x1920 is several times the bitrate cap; the loss lands downstream as
 * dropped frames and a stream a client cannot play. Measured on an SSC377QE:
 * inverted gave +57 DropCnt in 8s and no decodable video over RTSP, correct
 * gives 0 drops, 25 fps, and 3244 kbps against a 4000 kbps cap.
 */
static void test_qp_bounds_are_not_inverted(void)
{
    static const rss_rc_mode_t vbr_modes[] = {RSS_RC_VBR, RSS_RC_SMART, RSS_RC_CAPPED_VBR,
                                              RSS_RC_CAPPED_QUALITY};
    rss_video_config_t cfg;
    mi3_venc_rc_t rate;
    size_t i;

    for (i = 0; i < sizeof(vbr_modes) / sizeof(vbr_modes[0]); i++) {
        /* Unset bounds: the defaults have to be the right way round too. */
        memset(&cfg, 0, sizeof(cfg));
        cfg.rc_mode = vbr_modes[i];
        cfg.bitrate = 4000000;
        cfg.min_qp = -1;
        cfg.max_qp = -1;
        (void)i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E, &no_rcx);
        CHECK(rate.attr_h264_vbr.max_qp >= rate.attr_h264_vbr.min_qp,
              "mode %d default MaxQp %u must not sit below MinQp %u", (int)vbr_modes[i],
              rate.attr_h264_vbr.max_qp, rate.attr_h264_vbr.min_qp);

        /* And a configured pair reaches the fields it names. */
        cfg.min_qp = 18;
        cfg.max_qp = 44;
        (void)i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E, &no_rcx);
        CHECK(rate.attr_h264_vbr.max_qp == 44, "max_qp 44 -> MaxQp, got %u",
              rate.attr_h264_vbr.max_qp);
        CHECK(rate.attr_h264_vbr.min_qp == 18, "min_qp 18 -> MinQp, got %u",
              rate.attr_h264_vbr.min_qp);
    }
}

/*
 * RSS_I6C_VENC_SIZE_UNIT_BITS, read by name once per context: unset is the bytes the
 * driver was measured to count; a value in range replaces it and is logged; the
 * name before RSS_I6C_ is not read; a value out of range warns and keeps 8.
 */
static uint32_t size_unit_bits_with(const char *name, const char *val)
{
    static infinity6c_state_t st;

    memset(&st, 0, sizeof(st));
    unsetenv("RSS_I6C_VENC_SIZE_UNIT_BITS");
    unsetenv("RSS_VENC_SIZE_UNIT_BITS");
    if (name)
        setenv(name, val, 1);
    log_reset();
    return i6c_enc_size_unit_bits(&st);
}

static void test_the_size_unit_comes_from_its_variable(void)
{
    CHECK(size_unit_bits_with(NULL, NULL) == 8, "unset: want 8");
    CHECK(size_unit_bits_with("RSS_I6C_VENC_SIZE_UNIT_BITS", "16") == 16, "16: want 16");
    CHECK(strstr(g_log, "max picture size in units of 16 bits") != NULL, "not logged:\n%s", g_log);
    CHECK(size_unit_bits_with("RSS_VENC_SIZE_UNIT_BITS", "16") == 8, "old name read");
    CHECK(size_unit_bits_with("RSS_I6C_VENC_SIZE_UNIT_BITS", "0") == 8, "0: want 8");
    CHECK(strstr(g_log, "RSS_I6C_VENC_SIZE_UNIT_BITS=0 ignored") != NULL, "no warning:\n%s", g_log);
    CHECK(size_unit_bits_with("RSS_I6C_VENC_SIZE_UNIT_BITS", "65537") == 8, "65537: want 8");
    CHECK(size_unit_bits_with("RSS_I6C_VENC_SIZE_UNIT_BITS", " 16") == 8, "a leading space taken");
    CHECK(size_unit_bits_with("RSS_I6C_VENC_SIZE_UNIT_BITS", "+16") == 8, "a sign taken");
    unsetenv("RSS_I6C_VENC_SIZE_UNIT_BITS");
    unsetenv("RSS_VENC_SIZE_UNIT_BITS");
}

/* ================================================================
 * THE RATE-CONTROL EXTRAS THROUGH THE OPS
 * ================================================================ */

#define CBR_OF(chn) (&g_drv[chn].rcp.param_h264_cbr)
#define VBR_OF(chn) (&g_drv[chn].rcp.param_h264_vbr)
#define AVBR_OF(chn) (&g_drv[chn].rcp.param_h264_avbr)

/* A config as rvd sends it with none of the QP keys set. */
static rss_video_config_t rc_cfg(rss_rc_mode_t mode)
{
    rss_video_config_t cfg = video_cfg(1920, 1080);

    cfg.codec = RSS_CODEC_H264;
    cfg.rc_mode = mode;
    cfg.init_qp = cfg.min_qp = cfg.max_qp = cfg.ip_delta = -1;
    return cfg;
}

static void rc_bring_up(rss_hal_ctx_t *ctx, infinity6c_state_t *st, rss_rc_mode_t mode)
{
    rss_video_config_t cfg = rc_cfg(mode);

    reset(st, ctx);
    CHECK(hal_enc_create_channel(ctx, 0, &cfg) == RSS_OK, "mode %d: create failed", (int)mode);
}

/* Nothing asked: no RcParam, super-frame or priority call on any path that rewrites the rate. */
static void test_a_channel_nobody_configured_gets_no_new_call(void)
{
    static const rss_rc_mode_t modes[] = {RSS_RC_CBR, RSS_RC_VBR, RSS_RC_CAPPED_VBR, RSS_RC_FIXQP};
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    size_t i;

    for (i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
        rc_bring_up(&ctx, &st, modes[i]);
        CHECK(hal_enc_set_bitrate(&ctx, 0, 3000000) == RSS_OK, "bitrate");
        CHECK(hal_enc_set_gop(&ctx, 0, 25) == RSS_OK, "gop");
        CHECK(hal_enc_set_fps(&ctx, 0, 20, 1) == RSS_OK, "fps");
        CHECK(hal_enc_set_rc_mode(&ctx, 0, RSS_RC_CBR, 0) == RSS_OK, "mode");
        CHECK(g_rcp_sets + g_sf_sets + g_prio_sets == 0, "mode %d: %d RcParam %d super %d prio",
              (int)modes[i], g_rcp_sets, g_sf_sets, g_prio_sets);
    }
}

/* CBR's config bounds have no other home than RcParam, so they are pushed at create. */
static void test_cbr_config_bounds_are_pushed_at_create(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = rc_cfg(RSS_RC_CBR);

    reset(&st, &ctx);
    cfg.min_qp = 22;
    cfg.max_qp = 44;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "create failed");
    CHECK(CBR_OF(0)->min_qp == 22 && CBR_OF(0)->max_qp == 44, "MinQp %u MaxQp %u",
          CBR_OF(0)->min_qp, CBR_OF(0)->max_qp);
}

/* Each op reaches the field it names, and the ones before it stay. */
static void test_each_op_reaches_its_field(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 20, 44) == RSS_OK, "bounds");
    CHECK(CBR_OF(0)->min_qp == 20 && CBR_OF(0)->max_qp == 44, "MinQp %u MaxQp %u",
          CBR_OF(0)->min_qp, CBR_OF(0)->max_qp);
    CHECK(strstr(g_log, "swapped") == NULL, "a pair the right way round was swapped:\n%s", g_log);
    CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, 22, 46, 21, 45) == RSS_OK, "per frame");
    CHECK(CBR_OF(0)->min_i_qp == 22 && CBR_OF(0)->max_i_qp == 46, "MinIQp %u MaxIQp %u",
          CBR_OF(0)->min_i_qp, CBR_OF(0)->max_i_qp);
    CHECK(CBR_OF(0)->min_qp == 21 && CBR_OF(0)->max_qp == 45, "MinQp %u MaxQp %u",
          CBR_OF(0)->min_qp, CBR_OF(0)->max_qp);
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -6) == RSS_OK, "delta");
    CHECK(CBR_OF(0)->ip_qp_delta == -6, "delta %d", CBR_OF(0)->ip_qp_delta);
    CHECK(hal_enc_set_max_pic_size(&ctx, 0, 1200, 400) == RSS_OK, "size");
    CHECK(CBR_OF(0)->max_i_size == 150000 && CBR_OF(0)->max_p_size == 50000, "MaxI %u MaxP %u",
          CBR_OF(0)->max_i_size, CBR_OF(0)->max_p_size);
    CHECK(CBR_OF(0)->ip_qp_delta == -6 && CBR_OF(0)->min_i_qp == 22, "an earlier op was lost");

    /* VBR's frame bounds are in the channel attribute, the I-frame pair nested in RcParam. */
    rc_bring_up(&ctx, &st, RSS_RC_VBR);
    CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, 10, 50, 24, 40) == RSS_OK, "per frame, VBR");
    CHECK(g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp == 24 &&
              g_drv[0].attr.rc_attr.attr_h264_vbr.max_qp == 40,
          "attribute MinQp %u MaxQp %u", g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp,
          g_drv[0].attr.rc_attr.attr_h264_vbr.max_qp);
    CHECK(VBR_OF(0)->min_i_qp == 24 && VBR_OF(0)->max_i_qp == 40, "MinIQp %u MaxIQp %u",
          VBR_OF(0)->min_i_qp, VBR_OF(0)->max_i_qp);

    /* Fixed QP has no RcParam: the pair is in the attribute, I = P - delta. */
    rc_bring_up(&ctx, &st, RSS_RC_FIXQP);
    CHECK(hal_enc_set_qp(&ctx, 0, 32) == RSS_OK, "qp");
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -4) == RSS_OK, "delta, fixed QP");
    CHECK(g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp == 32 &&
              g_drv[0].attr.rc_attr.attr_h264_fix_qp.i_qp == 36,
          "fixed QP I %u P %u, want 36 32", g_drv[0].attr.rc_attr.attr_h264_fix_qp.i_qp,
          g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp);
    CHECK(g_rcp_sets == 0, "fixed QP sent RcParam %d times", g_rcp_sets);
}

/*
 * set-qp-bounds bounds the I frames as well, in every mode, however stale the driver's own I pair
 * is when it is read; bounds of their own from set-qp-bounds-per-frame outlast it.
 */
static void test_frame_bounds_hold_the_i_frames_too(void)
{
    static const rss_rc_mode_t modes[] = {RSS_RC_CBR, RSS_RC_VBR, RSS_RC_CAPPED_VBR};
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    size_t i;

#define LIVE_I(lo, hi, what)                                                                       \
    do {                                                                                           \
        next_frame(0);                                                                             \
        CHECK(g_drv[0].live.min_iqp == (lo) && g_drv[0].live.max_iqp == (hi),                      \
              what ": I QP %d..%d, want %d..%d", g_drv[0].live.min_iqp, g_drv[0].live.max_iqp, lo, \
              hi);                                                                                 \
    } while (0)

    for (i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
        rc_bring_up(&ctx, &st, modes[i]);
        next_frame(0);
        CHECK(hal_enc_set_qp_bounds(&ctx, 0, 30, 40) == RSS_OK, "bounds");
        /* VBR's and AVBR's frame pair is in the channel attribute at once. */
        if (modes[i] == RSS_RC_VBR)
            CHECK(g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp == 30 &&
                      g_drv[0].attr.rc_attr.attr_h264_vbr.max_qp == 40,
                  "VBR attribute without the frame pair");
        if (modes[i] == RSS_RC_CAPPED_VBR)
            CHECK(g_drv[0].attr.rc_attr.attr_h264_avbr.min_qp == 30 &&
                      g_drv[0].attr.rc_attr.attr_h264_avbr.max_qp == 40,
                  "AVBR attribute without the frame pair");
        LIVE_I(30, 40, "set-qp-bounds");
        CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, 32, 36, 28, 44) == RSS_OK, "per frame");
        LIVE_I(32, 36, "set-qp-bounds-per-frame");
        CHECK(hal_enc_set_qp_bounds(&ctx, 0, 26, 42) == RSS_OK, "bounds again");
        LIVE_I(32, 36, "I bounds of their own");
        CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, -1, -1, 30, 40) == RSS_OK, "I released");
        LIVE_I(30, 40, "I bounds released");
        CHECK(hal_enc_set_qp_bounds(&ctx, 0, 26, 42) == RSS_OK, "bounds after the release");
        LIVE_I(26, 42, "frame bounds hold the I frames again");
    }

    /* A size cap alone leaves the I pair where the mode puts it, across a mode change too. */
    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    CHECK(hal_enc_set_max_pic_size(&ctx, 0, 1200, 0) == RSS_OK, "size");
    LIVE_I(12, 48, "CBR with a size cap");
    CHECK(hal_enc_set_rc_mode(&ctx, 0, RSS_RC_VBR, 0) == RSS_OK, "to VBR");
    LIVE_I(20, 48, "then VBR");
#undef LIVE_I
}

/* A config with the pair the wrong way round: swapped for the I frames as for the rest. */
static void test_an_inverted_config_pair_is_swapped_for_both(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = rc_cfg(RSS_RC_CBR);

    reset(&st, &ctx);
    cfg.min_qp = 40;
    cfg.max_qp = 24;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "create failed");
    CHECK(CBR_OF(0)->min_qp == 24 && CBR_OF(0)->max_qp == 40 && CBR_OF(0)->min_i_qp == 24 &&
              CBR_OF(0)->max_i_qp == 40,
          "%u..%u, I %u..%u", CBR_OF(0)->min_qp, CBR_OF(0)->max_qp, CBR_OF(0)->min_i_qp,
          CBR_OF(0)->max_i_qp);
}

/* The record follows a mode change and a re-create; the full teardown clears it. */
static void test_the_record_outlives_a_mode_change_and_a_recreate(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = rc_cfg(RSS_RC_CBR);

    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 22, 44) == RSS_OK, "bounds");
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -6) == RSS_OK, "delta");
    CHECK(hal_enc_set_max_pic_size(&ctx, 0, 1200, 400) == RSS_OK, "size");

    CHECK(hal_enc_set_rc_mode(&ctx, 0, RSS_RC_VBR, 0) == RSS_OK, "to VBR");
    CHECK(VBR_OF(0)->ip_qp_delta == -6 && VBR_OF(0)->max_i_size == 150000 &&
              g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp == 22,
          "VBR: delta %d MaxI %u MinQp %u", VBR_OF(0)->ip_qp_delta, VBR_OF(0)->max_i_size,
          g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp);
    CHECK(hal_enc_set_rc_mode(&ctx, 0, RSS_RC_CAPPED_VBR, 0) == RSS_OK, "to AVBR");
    CHECK(AVBR_OF(0)->ip_qp_delta == -6 && AVBR_OF(0)->max_i_size == 150000 &&
              AVBR_OF(0)->max_p_size == 50000 && g_drv[0].attr.rc_attr.attr_h264_avbr.max_qp == 44,
          "AVBR: delta %d MaxI %u MaxP %u MaxQp %u", AVBR_OF(0)->ip_qp_delta,
          AVBR_OF(0)->max_i_size, AVBR_OF(0)->max_p_size,
          g_drv[0].attr.rc_attr.attr_h264_avbr.max_qp);

    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroy");
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "re-create");
    CHECK(CBR_OF(0)->min_qp == 22 && CBR_OF(0)->max_qp == 44 && CBR_OF(0)->ip_qp_delta == -6 &&
              CBR_OF(0)->max_i_size == 150000,
          "re-created: MinQp %u MaxQp %u delta %d MaxI %u", CBR_OF(0)->min_qp, CBR_OF(0)->max_qp,
          CBR_OF(0)->ip_qp_delta, CBR_OF(0)->max_i_size);
    CHECK(strstr(g_log, "swapped") == NULL, "the record held the pair inverted:\n%s", g_log);

    i6c_teardown_all(&st);
    g_rcp_sets = 0;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "create after the teardown");
    CHECK(g_rcp_sets == 0, "a torn-down channel kept its record");
}

/* A refused op says so, NOT_SUPPORT apart, and does not come back at the next reapply. */
static void test_a_refused_op_leaves_no_trace(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    g_rcp_ret = -1;
    CHECK(hal_enc_set_max_pic_size(&ctx, 0, 1200, 400) == RSS_ERR_IO, "want an I/O error");
    g_rcp_ret = (int)0xa0022008u;
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -6) == RSS_ERR_NOTSUP, "want not supported");
    g_rcp_ret = 0;
    g_rcp_sets = 0;
    CHECK(hal_enc_set_bitrate(&ctx, 0, 3000000) == RSS_OK, "bitrate");
    CHECK(g_rcp_sets == 0, "a refused op was pushed again");

    /* VBR writes the attribute first, so a refused RcParam has to put that back too. */
    rc_bring_up(&ctx, &st, RSS_RC_VBR);
    g_rcp_ret = -1;
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 24, 40) == RSS_ERR_IO, "want an I/O error");
    CHECK(g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp == 20 &&
              g_drv[0].attr.rc_attr.attr_h264_vbr.max_qp == 48,
          "attribute left at %u..%u", g_drv[0].attr.rc_attr.attr_h264_vbr.min_qp,
          g_drv[0].attr.rc_attr.attr_h264_vbr.max_qp);
    g_rcp_ret = 0;

    g_rcp_sets = 0;
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 40, 24) == RSS_ERR_INVAL, "an inverted pair");
    CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, 20, 40, 40, 24) == RSS_ERR_INVAL,
          "an inverted P pair");
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 1, 2) == RSS_ERR_INVAL, "a channel not created");
    CHECK(g_rcp_sets == 0, "a refused argument reached the driver");
}

/* A refused RcParam after the attribute: the I bounds asked for before are sent again. */
static void test_a_refused_op_leaves_the_earlier_i_bounds(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    rc_bring_up(&ctx, &st, RSS_RC_VBR);
    CHECK(hal_enc_set_qp_bounds_per_frame(&ctx, 0, 30, 34, 24, 40) == RSS_OK, "per frame");
    next_frame(0);
    g_rcp_fail_next = 1;
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 26, 44) == RSS_ERR_IO, "want an I/O error");
    next_frame(0);
    CHECK(g_drv[0].live.min_iqp == 30 && g_drv[0].live.max_iqp == 34, "I QP left at %d..%d",
          g_drv[0].live.min_iqp, g_drv[0].live.max_iqp);
}

/* A clamp is said once per channel, refused or not. */
static void test_a_refused_op_does_not_warn_twice(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    g_rcp_ret = -1;
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -20) == RSS_ERR_IO, "want an I/O error");
    CHECK(strstr(g_log, "was clamped") != NULL, "no warning:\n%s", g_log);
    log_reset();
    CHECK(hal_enc_set_qp_ip_delta(&ctx, 0, -20) == RSS_ERR_IO, "want an I/O error");
    CHECK(strstr(g_log, "was clamped") == NULL, "said twice:\n%s", g_log);
}

/* A failed GetRcParam sends nothing: there is no base to send back. */
static void test_a_failed_read_back_sends_nothing(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    g_rcp_get_ret = -1;
    CHECK(hal_enc_set_max_pic_size(&ctx, 0, 1200, 400) == RSS_ERR_IO, "want an I/O error");
    CHECK(g_rcp_sets == 0, "RcParam sent %d times", g_rcp_sets);
}

/* A libmi_venc.so without the six calls: the channel still comes up, and the ops say so. */
static void test_a_library_without_the_calls(void)
{
    static const rss_super_frame_cfg_t drop = {.mode = RSS_SUPERFRM_DISCARD, .i_bits_thr = 1};
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_super_frame_cfg_t got;
    rss_video_config_t cfg = rc_cfg(RSS_RC_CBR);

    reset(&st, &ctx);
    st.venc.get_rc_param = NULL;
    st.venc.set_rc_param = NULL;
    st.venc.get_superfrm = NULL;
    st.venc.set_superfrm = NULL;
    st.venc.get_rc_prio = NULL;
    st.venc.set_rc_prio = NULL;
    cfg.min_qp = 22;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "create failed");
    CHECK(strstr(g_log, "has no MI_VENC_Get/SetRcParam") != NULL, "not said:\n%s", g_log);
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 20, 40) == RSS_ERR_NOTSUP, "bounds");
    CHECK(hal_enc_set_super_frame(&ctx, 0, &drop) == RSS_ERR_NOTSUP, "set super frame");
    CHECK(hal_enc_get_super_frame(&ctx, 0, &got) == RSS_ERR_NOTSUP, "get super frame");
}

/* enc-set qp -1 goes back to init_qp. */
static void test_a_released_qp_is_init_qp(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = rc_cfg(RSS_RC_FIXQP);

    reset(&st, &ctx);
    cfg.init_qp = 30;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "create failed");
    CHECK(hal_enc_set_qp(&ctx, 0, 36) == RSS_OK, "qp");
    CHECK(g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp == 36, "P %u, want 36",
          g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp);
    CHECK(hal_enc_set_qp(&ctx, 0, -1) == RSS_OK, "release");
    CHECK(g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp == 30, "P %u, want init_qp 30",
          g_drv[0].attr.rc_attr.attr_h264_fix_qp.p_qp);
}

/* The limits reach I and P as given, and a half-refused setting is taken back. */
static void test_super_frames_through_the_op(void)
{
    static const rss_super_frame_cfg_t drop = {
        .mode = RSS_SUPERFRM_DISCARD, .i_bits_thr = 1600000, .p_bits_thr = 600000};
    static const rss_super_frame_cfg_t drop2 = {
        .mode = RSS_SUPERFRM_DISCARD, .i_bits_thr = 800000, .p_bits_thr = 300000};
    static const rss_super_frame_cfg_t again = {
        .mode = RSS_SUPERFRM_REENCODE, .i_bits_thr = 1600000, .p_bits_thr = 600000};
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_super_frame_cfg_t got;

    rc_bring_up(&ctx, &st, RSS_RC_CBR);

    /* Before any set, the driver's own; a mode raptor does not have is refused. */
    g_drv[0].prio = MI3_VENC_RC_PRIORITY_FRAMEBITS_FIRST;
    CHECK(hal_enc_get_super_frame(&ctx, 0, &got) == RSS_OK && got.mode == RSS_SUPERFRM_NONE &&
              got.priority == RSS_RC_PRIO_FRAMEBITS,
          "mode %d priority %d", (int)got.mode, (int)got.priority);
    g_drv[0].prio = 0;
    got.mode = (rss_super_frame_mode_t)7;
    CHECK(hal_enc_set_super_frame(&ctx, 0, &got) == RSS_ERR_INVAL && g_sf_sets == 0, "mode 7");

    /* With no config before it, a refused priority leaves mode NONE. */
    g_prio_ret = -1;
    CHECK(hal_enc_set_super_frame(&ctx, 0, &drop) == RSS_ERR_IO, "want an I/O error");
    CHECK(g_drv[0].sf.super_frm_mode == MI3_VENC_SUPERFRM_NONE && !st.enc_rcx[0].superfrm_set,
          "mode %u left behind", g_drv[0].sf.super_frm_mode);
    g_prio_ret = 0;

    CHECK(hal_enc_set_super_frame(&ctx, 0, &drop) == RSS_OK, "discard");
    CHECK(g_drv[0].sf.super_frm_mode == MI3_VENC_SUPERFRM_DISCARD &&
              g_drv[0].sf.super_i_frm_bits_thr == 1600000 &&
              g_drv[0].sf.super_p_frm_bits_thr == 600000,
          "mode %u I %u P %u", g_drv[0].sf.super_frm_mode, g_drv[0].sf.super_i_frm_bits_thr,
          g_drv[0].sf.super_p_frm_bits_thr);
    CHECK(g_drv[0].prio == MI3_VENC_RC_PRIORITY_BITRATE_FIRST, "priority %u", g_drv[0].prio);
    CHECK(hal_enc_get_super_frame(&ctx, 0, &got) == RSS_OK && got.mode == RSS_SUPERFRM_DISCARD &&
              got.i_bits_thr == 1600000 && got.p_bits_thr == 600000,
          "read back mode %d I %u P %u", (int)got.mode, got.i_bits_thr, got.p_bits_thr);

    /* With one, it goes back to that. */
    g_prio_ret = -1;
    CHECK(hal_enc_set_super_frame(&ctx, 0, &drop2) == RSS_ERR_IO, "want an I/O error");
    CHECK(g_drv[0].sf.super_i_frm_bits_thr == 1600000 &&
              st.enc_rcx[0].superfrm.super_i_frm_bits_thr == 1600000,
          "driver I %u, record I %u", g_drv[0].sf.super_i_frm_bits_thr,
          st.enc_rcx[0].superfrm.super_i_frm_bits_thr);
    g_prio_ret = 0;

    /* Re-encode, which the driver refuses as not supported: nothing changes. */
    g_prio_sets = 0;
    g_sf_ret = (int)0xa0022008u;
    CHECK(hal_enc_set_super_frame(&ctx, 0, &again) == RSS_ERR_NOTSUP, "want not supported");
    CHECK(g_prio_sets == 0, "the priority was sent for a refused mode");
    CHECK(st.enc_rcx[0].superfrm.super_frm_mode == MI3_VENC_SUPERFRM_DISCARD, "record changed");
    g_sf_ret = 0;

    /* A bitrate change sends it again. */
    g_sf_sets = 0;
    CHECK(hal_enc_set_bitrate(&ctx, 0, 3000000) == RSS_OK, "bitrate");
    CHECK(g_sf_sets == 1, "sent %d times after a reapply, want 1", g_sf_sets);
}

/* JPEG has no I and P frames to bound. */
static void test_a_jpeg_channel_refuses_the_extras(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = rc_cfg(RSS_RC_CBR);
    rss_super_frame_cfg_t sf = {.mode = RSS_SUPERFRM_DISCARD, .i_bits_thr = 1, .p_bits_thr = 1};

    reset(&st, &ctx);
    cfg.codec = RSS_CODEC_JPEG;
    CHECK(hal_enc_create_channel(&ctx, 2, &cfg) == RSS_OK, "create");
    CHECK(hal_enc_set_qp_bounds(&ctx, 2, 20, 40) == RSS_ERR_NOTSUP, "bounds");
    CHECK(hal_enc_set_max_pic_size(&ctx, 2, 100, 100) == RSS_ERR_NOTSUP, "size");
    CHECK(hal_enc_set_super_frame(&ctx, 2, &sf) == RSS_ERR_NOTSUP, "super frame");
    CHECK(g_rcp_sets + g_sf_sets + g_prio_sets == 0, "the driver was called");

    /* Nor when the channel was H.264 with a record before. */
    rc_bring_up(&ctx, &st, RSS_RC_CBR);
    CHECK(hal_enc_set_qp_bounds(&ctx, 0, 20, 40) == RSS_OK, "bounds, H.264");
    CHECK(hal_enc_set_super_frame(&ctx, 0, &sf) == RSS_OK, "super frame, H.264");
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "destroy");
    g_rcp_sets = g_sf_sets = g_prio_sets = 0;
    CHECK(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK, "re-create as JPEG");
    CHECK(g_rcp_sets + g_sf_sets + g_prio_sets == 0, "the H.264 record reached a JPEG channel");
}

int main(void)
{
    test_the_sub_cascades_off_the_main();
    test_destroying_the_main_unhooks_the_sub_first();
    test_the_new_main_takes_the_waiting_sub();
    test_the_resize_does_not_reach_the_sub();
    test_a_sub_destroyed_while_waiting_is_not_rebound();
    test_a_refused_cascade_does_not_take_the_main_down();
    test_the_full_teardown_still_unhooks_first();
    test_a_jpeg_channel_is_not_a_sub();
    test_a_sub_larger_than_its_main_says_so();
    test_rc_modes_use_the_drivers_numbering();
    test_qp_bounds_are_not_inverted();
    test_the_size_unit_comes_from_its_variable();
    test_a_channel_nobody_configured_gets_no_new_call();
    test_cbr_config_bounds_are_pushed_at_create();
    test_each_op_reaches_its_field();
    test_frame_bounds_hold_the_i_frames_too();
    test_an_inverted_config_pair_is_swapped_for_both();
    test_the_record_outlives_a_mode_change_and_a_recreate();
    test_a_refused_op_leaves_no_trace();
    test_a_refused_op_leaves_the_earlier_i_bounds();
    test_a_refused_op_does_not_warn_twice();
    test_a_failed_read_back_sends_nothing();
    test_a_library_without_the_calls();
    test_a_released_qp_is_init_qp();
    test_super_frames_through_the_op();
    test_a_jpeg_channel_refuses_the_extras();

    if (failures) {
        printf("test_enc_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_enc_i6c: ok\n");
    return 0;
}

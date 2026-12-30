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

/* No spare port unless a test names one, and what stopping it returns. */
static int g_spare_port = -1;
static int g_disable_port_ret;

static void trace(const char *fmt, ...);

int i6c_fs_spare_port(const infinity6c_state_t *st, unsigned int width)
{
    (void)st;
    (void)width;
    return g_spare_port;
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
    trace("enable_port(%d)", port);
    return RSS_OK;
}

int i6c_fs_disable_port(infinity6c_state_t *st, int port)
{
    (void)st;
    trace("disable_port(%d)", port);
    return g_disable_port_ret;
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

static int fake_create_chn(unsigned int device, unsigned int channel, mi3_venc_chn_attr_t *config)
{
    (void)config;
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

static int g_stop_recv_ret;

static int fake_stop_recv(unsigned int device, unsigned int channel)
{
    trace("stop_recv(%u,%u)", device, channel);
    return g_stop_recv_ret;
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
static int g_refuse_ring;
static int g_binds;
static unsigned int g_bind_src_fps;

static const char *mod_name(mi3_module_t mod)
{
    return mod == MI3_MODULE_ID_VENC ? "venc" : "scl";
}

static int fake_bind_ext(unsigned short soc_id, mi3_chn_port_t *src, mi3_chn_port_t *dest,
                         unsigned int src_fps, unsigned int dest_fps, mi3_bind_type_t link,
                         unsigned int link_param)
{
    (void)soc_id;
    (void)link_param;

    g_binds++;
    g_bind_src_fps = src_fps;
    if (g_bind_ret)
        return g_bind_ret;
    /* A cascade is the VENC -> VENC leg; the main's own is SCL -> VENC. */
    if (g_refuse_cascade && src->mod_id == MI3_MODULE_ID_VENC)
        return -1;
    if (g_refuse_ring && src->mod_id != MI3_MODULE_ID_VENC)
        return -1;

    trace("bind(%s%u:%u.%u->%s%u:%u,%s,%ufps)", mod_name(src->mod_id), src->dev_id, src->chn_id,
          src->port_id, mod_name(dest->mod_id), dest->dev_id, dest->chn_id,
          link == MI3_SYS_BIND_TYPE_HW_RING ? "ring" : "frame", dest_fps);
    return 0;
}

static int g_set_rate_ret;
static unsigned int g_rate_fps; /* the rate the encoder last took */

static int fake_get_rate(unsigned int device, unsigned int channel, mi3_venc_chn_attr_t *attr)
{
    (void)device;
    (void)channel;
    (void)attr;
    return 0;
}

static int fake_set_rate(unsigned int device, unsigned int channel, mi3_venc_chn_attr_t *attr)
{
    (void)device;
    (void)channel;
    if (!g_set_rate_ret)
        g_rate_fps = attr->rc_attr.attr_h264_cbr.src_frm_rate_num;
    return g_set_rate_ret;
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
    st->sys.bind_ext = fake_bind_ext;
    st->sys.unbind = fake_unbind;
    st->sys.config_pool = fake_config_pool;

    g_bind_ret = 0;
    g_refuse_cascade = 0;
    g_refuse_ring = 0;
    g_binds = 0;
    g_spare_port = -1;
    g_disable_port_ret = RSS_OK;
    g_stop_recv_ret = 0;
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

/* A third stream with no scaler port left binds VENC to VENC, not to the sub's port. */
static void test_a_portless_channel_cascades(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg;

    reset(&st, &ctx);
    bring_up_stream(&ctx, &st, 0, 1920, 1080);
    trace_reset();
    cfg = video_cfg(640, 360);
    CHECK(hal_enc_create_channel(&ctx, 2, &cfg) == RSS_OK, "create chn 2");
    CHECK(i6c_bind_scl_to_venc(&st, -1, 2, 0) == RSS_OK, "bind with no port");
    CHECK(st.enc[2].cascade && st.enc[2].cascade_src == 0, "cascades off the main");
    CHECK(at("bind(venc0:0.0->venc0:2,ring,25fps)") >= 0, "VENC to VENC, got:\n%s", g_trace);
    CHECK(strstr(g_trace, "bind(scl") == NULL, "no SCL bind, got:\n%s", g_trace);
    CHECK(hal_enc_create_group(&ctx, 4) == RSS_ERR_INVAL, "encoder group 4 is refused");
    CHECK(hal_enc_create_group(&ctx, 3) == RSS_OK, "encoder group 3 is the last");
}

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

/* The main, and a JPEG channel registered into its group on a port of its own. */
static void bring_up_snapshot(rss_hal_ctx_t *ctx, infinity6c_state_t *st)
{
    rss_video_config_t cfg = video_cfg(1920, 1080);

    bring_up_stream(ctx, st, 0, 1920, 1080);
    cfg.codec = RSS_CODEC_JPEG;
    assert(hal_enc_create_channel(ctx, 2, &cfg) == RSS_OK);
    g_spare_port = 1;
    trace_reset();
    CHECK(hal_enc_register_channel(ctx, 0, 2) == RSS_OK, "the snapshot channel registers");
}

/*
 * Registering leaves the snapshot leg at rest, and gets there port first: a
 * port still producing into a stopped encoder strands the task that
 * i6c_teardown_all describes.
 */
static void test_a_registered_snapshot_rests_port_first(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    reset(&st, &ctx);
    bring_up_snapshot(&ctx, &st);
    CHECK(at("disable_port(1)") >= 0 && at("stop_recv(8,2)") >= 0, "both ends rest, got:\n%s",
          g_trace);
    CHECK(at("disable_port(1)") < at("stop_recv(8,2)"), "the port stops first, got:\n%s", g_trace);
    CHECK(!st.enc[2].receiving, "the channel is stopped");

    trace_reset();
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK, "a reader starts it");
    CHECK(at("start_recv(8,2)") >= 0 && at("start_recv(8,2)") < at("enable_port(1)"),
          "the encoder first, then the port, got:\n%s", g_trace);

    /* A port that will not stop keeps its consumer. */
    reset(&st, &ctx);
    g_disable_port_ret = RSS_ERR_IO;
    bring_up_snapshot(&ctx, &st);
    CHECK(at("stop_recv(8,2)") < 0, "the encoder keeps receiving, got:\n%s", g_trace);
    CHECK(st.enc[2].receiving, "and is recorded as receiving");
    trace_reset();
    CHECK(hal_enc_stop(&ctx, 2) == RSS_ERR_IO, "a later stop reports the same refusal");
    CHECK(at("stop_recv(8,2)") < 0 && st.enc[2].receiving, "and keeps the consumer too, got:\n%s",
          g_trace);
    g_disable_port_ret = RSS_OK;
    CHECK(hal_enc_stop(&ctx, 2) == RSS_OK, "once the port stops, so does the channel");
    CHECK(at("stop_recv(8,2)") >= 0 && !st.enc[2].receiving, "got:\n%s", g_trace);

    /* Given back after a refusal, with no stop in between as rvd does: both ends stop first. */
    reset(&st, &ctx);
    g_disable_port_ret = RSS_ERR_IO;
    bring_up_snapshot(&ctx, &st);
    g_disable_port_ret = RSS_OK;
    trace_reset();
    CHECK(hal_enc_unregister_channel(&ctx, 2) == RSS_OK, "unregistering it");
    CHECK(at("disable_port(1)") >= 0 && at("disable_port(1)") < at("stop_recv(8,2)") &&
              at("stop_recv(8,2)") < at("unbind("),
          "the port, the encoder, the unbind, got:\n%s", g_trace);
    CHECK(!st.enc[2].receiving && !st.enc[2].owns_port, "nothing is left running");

    /* Destroyed without unregistering, the order is the same. */
    reset(&st, &ctx);
    g_disable_port_ret = RSS_ERR_IO;
    bring_up_snapshot(&ctx, &st);
    g_disable_port_ret = RSS_OK;
    trace_reset();
    CHECK(hal_enc_destroy_channel(&ctx, 2) == RSS_OK, "destroying it");
    CHECK(at("disable_port(1)") >= 0 && at("disable_port(1)") < at("stop_recv(8,2)") &&
              at("stop_recv(8,2)") < at("unbind(") && at("unbind(") < at("destroy_chn(8,2)"),
          "the port, the encoder, the unbind, the channel, got:\n%s", g_trace);

    /* A full teardown stops it once. */
    reset(&st, &ctx);
    bring_up_snapshot(&ctx, &st);
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK, "a reader starts it");
    trace_reset();
    i6c_teardown_all(&st);
    CHECK(at("stop_recv(8,2)") >= 0 &&
              !strstr(strstr(g_trace, "stop_recv(8,2)") + 1, "stop_recv(8,2)"),
          "one stop, got:\n%s", g_trace);

    /* A stop MI refuses is logged. */
    reset(&st, &ctx);
    g_stop_recv_ret = -1;
    bring_up_snapshot(&ctx, &st);
    CHECK(strstr(g_log, "StopRecvPic(chn 2) failed") != NULL, "it is named, got:\n%s", g_log);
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

        i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H264E);
        CHECK((unsigned)rate.rc_mode == expect[i].h264, "H.264 %s -> %u, got %u",
              expect[i].proc_name, expect[i].h264, rate.rc_mode);

        /* The half that used to be unreachable: H.265 CBR was refused outright
         * and H.265 AVBR oopsed the kernel, both because the number was one
         * low. Neither is substituted any more. */
        i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E);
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
        i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E);
        CHECK(rate.attr_h264_vbr.max_qp >= rate.attr_h264_vbr.min_qp,
              "mode %d default MaxQp %u must not sit below MinQp %u", (int)vbr_modes[i],
              rate.attr_h264_vbr.max_qp, rate.attr_h264_vbr.min_qp);

        /* And a configured pair reaches the fields it names. */
        cfg.min_qp = 18;
        cfg.max_qp = 44;
        i6c_enc_fill_rate(&rate, &cfg, MI3_VENC_MODTYPE_H265E);
        CHECK(rate.attr_h264_vbr.max_qp == 44, "max_qp 44 -> MaxQp, got %u",
              rate.attr_h264_vbr.max_qp);
        CHECK(rate.attr_h264_vbr.min_qp == 18, "min_qp 18 -> MinQp, got %u",
              rate.attr_h264_vbr.min_qp);
    }
}

/*
 * RSS_I6C_VENC_BUF_DIV, read by name at each channel's attribute: a 2560x1440
 * H.265 channel holds half a byte per pixel unset, a byte per pixel at 1;
 * the name before RSS_I6C_ is not read; a value other than 1, 2 and 4 is named in a
 * warning and gives the half.
 */
static unsigned int buf_size_with(const char *name, const char *val)
{
    rss_video_config_t cfg;
    mi3_venc_attr_t attrib;

    unsetenv("RSS_I6C_VENC_BUF_DIV");
    unsetenv("RSS_VENC_BUF_DIV");
    if (name)
        setenv(name, val, 1);
    memset(&cfg, 0, sizeof(cfg));
    cfg.width = 2560;
    cfg.height = 1440;
    cfg.rc_mode = RSS_RC_VBR;
    log_reset();
    i6c_enc_fill_attrib(&attrib, &cfg, MI3_VENC_MODTYPE_H265E);
    unsetenv("RSS_I6C_VENC_BUF_DIV");
    unsetenv("RSS_VENC_BUF_DIV");
    return attrib.attr_h264e.buf_size;
}

static void test_the_buffer_divisor_comes_from_its_variable(void)
{
    unsigned int px = 2560 * 1440;

    CHECK(buf_size_with(NULL, NULL) == px / 2, "unset: want %u", px / 2);
    CHECK(g_log_len == 0, "unset warned:\n%s", g_log);
    CHECK(buf_size_with("RSS_I6C_VENC_BUF_DIV", "1") == px, "1: want %u", px);
    CHECK(g_log_len == 0, "1 warned:\n%s", g_log);
    CHECK(buf_size_with("RSS_I6C_VENC_BUF_DIV", "2") == px / 2, "2: want %u", px / 2);
    CHECK(g_log_len == 0, "2 warned:\n%s", g_log);
    CHECK(buf_size_with("RSS_I6C_VENC_BUF_DIV", "4") == 1024 * 1024, "4: want the 1 MiB floor");
    CHECK(g_log_len == 0, "4 warned:\n%s", g_log);
    CHECK(buf_size_with("RSS_VENC_BUF_DIV", "1") == px / 2, "old name read");
    CHECK(g_log_len == 0, "old name warned:\n%s", g_log);
    CHECK(buf_size_with("RSS_I6C_VENC_BUF_DIV", "3") == px / 2, "3: want %u", px / 2);
    CHECK(strstr(g_log, "RSS_I6C_VENC_BUF_DIV=3 is not 1, 2 or 4 -- using 2") != NULL,
          "3: no warning:\n%s", g_log);
    {
        rss_video_config_t cfg;
        mi3_venc_attr_t attrib;

        memset(&cfg, 0, sizeof(cfg));
        cfg.width = 640;
        cfg.height = 360;
        cfg.codec = RSS_CODEC_JPEG;
        setenv("RSS_I6C_VENC_BUF_DIV", "3", 1);
        log_reset();
        i6c_enc_fill_attrib(&attrib, &cfg, MI3_VENC_MODTYPE_JPEGE);
        unsetenv("RSS_I6C_VENC_BUF_DIV");
        CHECK(g_log_len == 0, "JPEG warned about a divisor it does not use:\n%s", g_log);
        CHECK(attrib.attr_jpeg.buf_size == 640u * 360u, "JPEG keeps a byte per pixel");
    }
    {
        rss_video_config_t cfg;
        mi3_venc_attr_t attrib;

        memset(&cfg, 0, sizeof(cfg));
        cfg.width = 640;
        cfg.height = 360;
        cfg.buf_size = 777;
        cfg.rc_mode = RSS_RC_VBR;
        setenv("RSS_I6C_VENC_BUF_DIV", "3", 1);
        log_reset();
        i6c_enc_fill_attrib(&attrib, &cfg, MI3_VENC_MODTYPE_H265E);
        unsetenv("RSS_I6C_VENC_BUF_DIV");
        CHECK(g_log_len == 0, "a named buf_size warned:\n%s", g_log);
        CHECK(attrib.attr_h264e.buf_size == 777, "the named size is what is stored");
    }
}

/* A main on the ring, and a stream on frame-mode port 3 at num/den fps. */
static void bring_up_port_fed(rss_hal_ctx_t *ctx, infinity6c_state_t *st, unsigned int num,
                              unsigned int den)
{
    rss_video_config_t cfg = video_cfg(1280, 720);

    reset(st, ctx);
    st->venc.get_chn_attr = fake_get_rate;
    st->venc.set_chn_attr = fake_set_rate;
    g_set_rate_ret = 0;
    st->scl_video_port = 0;
    st->fs[0].configured = true;
    st->fs[3].configured = true;
    bring_up_stream(ctx, st, 0, 1920, 1080);

    cfg.fps_num = num;
    cfg.fps_den = den;
    assert(hal_enc_create_channel(ctx, 2, &cfg) == RSS_OK);
    trace_reset();
    /* Zero for the rate, as hal_bind passes it. */
    assert(i6c_bind_scl_to_venc(st, 3, 2, 0) == RSS_OK);
}

/*
 * The bind drops the frames a slower stream does not want. It used to ask for
 * the pipeline's rate whatever the stream was configured for: a third stream set
 * to 15 ran at 25.
 */
static void test_a_port_fed_stream_keeps_its_own_rate(void)
{
    static const struct {
        unsigned int num, den;
        const char *bind;
    } rates[] = {
        {10, 1, "bind(scl0:0.3->venc0:2,frame,10fps)"},
        {25, 1, "bind(scl0:0.3->venc0:2,frame,25fps)"},
        {30, 1, "bind(scl0:0.3->venc0:2,frame,25fps)"}, /* no more than the sensor's */
        {0, 1, "bind(scl0:0.3->venc0:2,frame,25fps)"},  /* none named */
        {15, 2, "bind(scl0:0.3->venc0:2,frame,8fps)"},
        {1, 5, "bind(scl0:0.3->venc0:2,frame,1fps)"},
    };
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    size_t i;

    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        bring_up_port_fed(&ctx, &st, rates[i].num, rates[i].den);
        CHECK(at(rates[i].bind) >= 0, "%u/%u: want %s, got:\n%s", rates[i].num, rates[i].den,
              rates[i].bind, g_trace);
        CHECK(g_bind_src_fps == 25, "%u/%u: the source is the pipeline's rate, got %u",
              rates[i].num, rates[i].den, g_bind_src_fps);
    }
}

/* A main on the ring at its own fps, nothing cascaded off it. */
static void bring_up_paced_main(rss_hal_ctx_t *ctx, infinity6c_state_t *st, unsigned int fps)
{
    rss_video_config_t cfg = video_cfg(1920, 1080);

    cfg.fps_num = fps;
    assert(hal_enc_create_channel(ctx, 0, &cfg) == RSS_OK);
    trace_reset();
    assert(i6c_bind_scl_to_venc(st, 0, 0, 0) == RSS_OK);
}

/*
 * The main keeps its own rate too when no sub cascades off it: every other video
 * stream on a scaler port of its own, or no other stream. The encoder paces a
 * main only for a cascade, so one set to 10 ran at 25.
 */
static void test_a_main_without_a_cascade_keeps_its_own_rate(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_port_fed(&ctx, &st, 25, 1); /* the fakes, and a stream on port 3 */
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "the main goes");
    bring_up_paced_main(&ctx, &st, 10);
    CHECK(at("bind(scl0:0.0->venc0:0,ring,10fps)") >= 0 && g_bind_src_fps == 25,
          "10 of 25 on the ring, got:\n%s", g_trace);

    trace_reset();
    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK, "set 15");
    CHECK(at("bind(scl0:0.0->venc0:0,ring,15fps)") >= 0, "bound again at 15, got:\n%s", g_trace);
    CHECK(strstr(g_trace, "unbind(") == NULL && strstr(g_trace, "recv(") == NULL,
          "nothing stops for it, got:\n%s", g_trace);
    CHECK(st.enc[2].bind_dst_fps == 25, "the other stream keeps its 25");

    /* MI refuses: the encoder counts on the rate its frames still arrive at. */
    g_bind_ret = -1;
    CHECK(hal_enc_set_fps(&ctx, 0, 5, 1) == RSS_ERR_IO, "a refused bind is an error");
    CHECK(st.enc[0].cfg.fps_num == 15 && g_rate_fps == 15, "back at 15, got %u and %u",
          st.enc[0].cfg.fps_num, g_rate_fps);
    g_bind_ret = 0;

    /* The sensor down to the main's rate and back, the main idle meanwhile. */
    st.fps = 15;
    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK, "the sensor at 15");
    CHECK(st.enc[0].bind_src_fps == 15 && st.enc[0].bind_dst_fps == 15, "15 of 15");
    st.fps = 25;
    CHECK(hal_enc_start(&ctx, 0) == RSS_OK, "a start");
    CHECK(st.enc[0].bind_src_fps == 25 && st.enc[0].bind_dst_fps == 15, "15 of 25, got %u of %u",
          st.enc[0].bind_dst_fps, st.enc[0].bind_src_fps);

    CHECK(hal_enc_set_fps(&ctx, 0, 25, 1) == RSS_OK && st.enc[0].bind_dst_fps == 25,
          "the sensor's rate is every frame, got %u", st.enc[0].bind_dst_fps);

    /* From every frame to every frame there is nothing to tell MI. */
    g_binds = 0;
    st.fps = 20;
    CHECK(hal_enc_set_fps(&ctx, 0, 20, 1) == RSS_OK, "the sensor at 20");
    CHECK(g_binds == 0, "not bound again, got %d", g_binds);
}

/*
 * A cascaded sub sees only what the main is given, so the ring carries every
 * frame from the moment one hangs off it until the last one is gone.
 */
static void test_a_cascade_needs_every_frame_of_the_main(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = video_cfg(640, 360);

    bring_up_port_fed(&ctx, &st, 25, 1);
    CHECK(hal_enc_destroy_channel(&ctx, 2) == RSS_OK, "no stream on a port");
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "the main goes");
    bring_up_paced_main(&ctx, &st, 10);

    trace_reset();
    assert(hal_enc_create_channel(&ctx, 1, &cfg) == RSS_OK);
    assert(hal_enc_create_channel(&ctx, 2, &cfg) == RSS_OK);
    CHECK(i6c_bind_scl_to_venc(&st, -1, 1, 0) == RSS_OK, "a sub");
    CHECK(at("bind(scl0:0.0->venc0:0,ring,25fps)") >= 0, "every frame now, got:\n%s", g_trace);
    g_binds = 0;
    CHECK(i6c_bind_scl_to_venc(&st, -1, 2, 0) == RSS_OK, "a second sub");
    CHECK(g_binds == 1, "only its own bind, got %d", g_binds);

    g_binds = 0;
    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK, "the encoder paces the main");
    st.fps = 20;
    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK, "the sensor at 20");
    st.fps = 25;
    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK, "and back");
    CHECK(g_binds == 0, "the ring is left alone, got %d", g_binds);

    CHECK(hal_enc_destroy_channel(&ctx, 1) == RSS_OK, "one sub goes");
    CHECK(g_binds == 0 && st.enc[0].bind_dst_fps == 25, "the other still needs every frame");
    trace_reset();
    CHECK(i6c_unbind_scl_from_venc(&st, 2) == RSS_OK, "the last one is unbound");
    CHECK(at("unbind(venc0:0.0->venc0:2)") >= 0 &&
              at("unbind(venc0:0.0->venc0:2)") < at("bind(scl0:0.0->venc0:0,ring,15fps)"),
          "then the main is back at its own 15, got:\n%s", g_trace);

    /* A main on its way out is not given a rate, and the next one still gets its sub. */
    CHECK(i6c_bind_scl_to_venc(&st, -1, 2, 0) == RSS_OK, "the sub again");
    g_binds = 0;
    CHECK(hal_enc_destroy_channel(&ctx, 0) == RSS_OK, "the main goes");
    CHECK(g_binds == 0, "no bind on the way out, got %d", g_binds);
    bring_up_paced_main(&ctx, &st, 10);
    CHECK(st.enc[2].bound && st.enc[2].cascade && st.enc[0].bind_dst_fps == 25,
          "the waiting sub is on the new main, which passes every frame, got %u",
          st.enc[0].bind_dst_fps);

    /* MI refuses the main's new rate: the sub comes and goes all the same, and the
     * main's next start puts it right. */
    g_refuse_ring = 1;
    CHECK(i6c_unbind_scl_from_venc(&st, 2) == RSS_OK, "the sub leaves");
    CHECK(st.enc[0].bind_dst_fps == 25, "the main still passes every frame");
    g_refuse_ring = 0;
    CHECK(hal_enc_start(&ctx, 0) == RSS_OK && st.enc[0].bind_dst_fps == 10, "10 again, got %u",
          st.enc[0].bind_dst_fps);
    g_refuse_ring = 1;
    CHECK(i6c_bind_scl_to_venc(&st, -1, 2, 0) == RSS_OK && st.enc[2].cascade, "the sub is back");
    CHECK(strstr(g_log, "chn 2 gets no more than the 10 fps of its main chn 0") != NULL,
          "it is named, got:\n%s", g_log);
    g_refuse_ring = 0;
    CHECK(hal_enc_start(&ctx, 0) == RSS_OK && st.enc[0].bind_dst_fps == 25, "every frame, got %u",
          st.enc[0].bind_dst_fps);
}

/* rvd's set-fps, and what it sends every stream when the sensor's rate moves. */
static void test_a_live_rate_reaches_a_port_fed_stream(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_port_fed(&ctx, &st, 10, 1);
    g_binds = 0;
    CHECK(hal_enc_set_fps(&ctx, 2, 10, 1) == RSS_OK, "the rate it was bound at");
    CHECK(g_binds == 0, "is not bound again, got %d", g_binds);

    trace_reset();
    CHECK(hal_enc_set_fps(&ctx, 2, 15, 1) == RSS_OK, "set 15");
    CHECK(at("bind(scl0:0.3->venc0:2,frame,15fps)") >= 0, "bound again at 15, got:\n%s", g_trace);
    CHECK(strstr(g_trace, "unbind(") == NULL && strstr(g_trace, "recv(") == NULL,
          "nothing stops for it, got:\n%s", g_trace);
    CHECK(st.enc[2].bound && st.enc[2].src_port == 3, "still the same bind");

    /* The same rate again asks MI for nothing. */
    g_binds = 0;
    CHECK(hal_enc_set_fps(&ctx, 2, 15, 1) == RSS_OK, "set 15 again");
    CHECK(g_binds == 0, "no second bind, got %d", g_binds);

    /* The sensor slows below the stream, and comes back. */
    st.fps = 5;
    CHECK(hal_enc_set_fps(&ctx, 2, 5, 1) == RSS_OK, "the sensor at 5");
    CHECK(g_binds == 1 && g_bind_src_fps == 5 && st.enc[2].bind_dst_fps == 5,
          "5 of 5, got %u of %u", st.enc[2].bind_dst_fps, g_bind_src_fps);
    st.fps = 25;
    CHECK(hal_enc_set_fps(&ctx, 2, 15, 1) == RSS_OK, "the sensor back at 25");
    CHECK(g_binds == 2 && g_bind_src_fps == 25 && st.enc[2].bind_dst_fps == 15,
          "15 of 25, got %u of %u", st.enc[2].bind_dst_fps, g_bind_src_fps);

    /* Only the sensor's rate moves: the ratio does too. */
    st.fps = 20;
    CHECK(hal_enc_set_fps(&ctx, 2, 15, 1) == RSS_OK, "the sensor at 20");
    CHECK(g_binds == 3 && g_bind_src_fps == 20, "15 of 20, got %d binds, source %u", g_binds,
          g_bind_src_fps);

    /* A refusal is reported, and the next try is not skipped as already done. */
    g_bind_ret = -1;
    CHECK(hal_enc_set_fps(&ctx, 2, 20, 2) == RSS_ERR_IO, "a refused bind is an error");
    CHECK(strstr(g_log, "10 of 20 fps) failed") != NULL, "and is named, got:\n%s", g_log);
    CHECK(st.enc[2].cfg.fps_num == 15 && st.enc[2].cfg.fps_den == 1 && g_rate_fps == 15,
          "the encoder is back at the bind's 15, got %u/%u and %u", st.enc[2].cfg.fps_num,
          st.enc[2].cfg.fps_den, g_rate_fps);
    g_bind_ret = 0;
    g_binds = 0;
    CHECK(hal_enc_set_fps(&ctx, 2, 10, 1) == RSS_OK, "the next one works");
    CHECK(g_binds == 1 && st.enc[2].bind_dst_fps == 10 && g_rate_fps == 10,
          "bound at 10, got %d binds, %u and %u", g_binds, st.enc[2].bind_dst_fps, g_rate_fps);

    /* A rate the encoder refuses does not move the bind. */
    g_binds = 0;
    g_set_rate_ret = -1;
    CHECK(hal_enc_set_fps(&ctx, 2, 20, 1) == RSS_ERR_IO, "the encoder refuses");
    CHECK(g_binds == 0, "and nothing is bound, got %d", g_binds);
    CHECK(st.enc[2].cfg.fps_num == 10, "still 10, got %u", st.enc[2].cfg.fps_num);
    g_set_rate_ret = 0;
}

/*
 * rvd sends a sensor change to running streams only. An on-demand stream that
 * was idle for it is put right when it starts, the first time included: it
 * receives from its bind on, and rvd does not stop it before a reader comes.
 */
static void test_an_idle_stream_starts_at_its_own_rate(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;

    bring_up_port_fed(&ctx, &st, 10, 1);
    st.fps = 10;
    CHECK(hal_enc_set_fps(&ctx, 2, 10, 1) == RSS_OK && st.enc[2].receiving, "bound at 10 of 10");
    st.fps = 25;
    g_binds = 0;
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK, "the first reader");
    CHECK(g_binds == 1 && g_bind_src_fps == 25 && st.enc[2].bind_dst_fps == 10,
          "10 of 25, got %d binds, %u of %u", g_binds, st.enc[2].bind_dst_fps, g_bind_src_fps);

    /* The sensor slows to the stream's own rate, the reader leaves, it comes back. */
    st.fps = 10;
    CHECK(hal_enc_set_fps(&ctx, 2, 10, 1) == RSS_OK, "the sensor at 10");
    CHECK(st.enc[2].bind_src_fps == 10 && st.enc[2].bind_dst_fps == 10, "10 of 10");
    CHECK(hal_enc_stop(&ctx, 2) == RSS_OK, "the reader leaves");
    st.fps = 25;

    trace_reset();
    g_binds = 0;
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK, "a reader comes back");
    CHECK(g_binds == 1 && g_bind_src_fps == 25 && st.enc[2].bind_dst_fps == 10,
          "10 of 25, got %d binds, %u of %u", g_binds, st.enc[2].bind_dst_fps, g_bind_src_fps);
    CHECK(at("bind(scl0:0.3->venc0:2,frame,10fps)") < at("start_recv("),
          "before the first frame, got:\n%s", g_trace);

    /* Nothing moved: nothing is bound. A refusal does not keep the stream down. */
    g_binds = 0;
    CHECK(hal_enc_stop(&ctx, 2) == RSS_OK && hal_enc_start(&ctx, 2) == RSS_OK, "again");
    CHECK(g_binds == 0, "no bind, got %d", g_binds);
    CHECK(hal_enc_stop(&ctx, 2) == RSS_OK, "stop");
    st.fps = 20;
    g_bind_ret = -1;
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK && st.enc[2].receiving, "it starts all the same");
    CHECK(strstr(g_log, "10 of 20 fps) failed") != NULL, "and says so, got:\n%s", g_log);
    g_bind_ret = 0;
}

/* A ring with a cascade, the cascade, a snapshot and a channel not bound yet have no bind to move.
 */
static void test_a_live_rate_leaves_the_other_binds_alone(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = video_cfg(640, 360);

    bring_up_both(&ctx, &st);
    st.venc.get_chn_attr = fake_get_rate;
    st.venc.set_chn_attr = fake_set_rate;
    g_set_rate_ret = 0;
    cfg.codec = RSS_CODEC_JPEG;
    cfg.fps_num = 1;
    assert(hal_enc_create_channel(&ctx, 2, &cfg) == RSS_OK);
    g_spare_port = 1;
    CHECK(hal_enc_register_channel(&ctx, 0, 2) == RSS_OK && st.enc[2].bound, "a snapshot");
    cfg.codec = RSS_CODEC_H265;
    assert(hal_enc_create_channel(&ctx, 3, &cfg) == RSS_OK);

    g_binds = 0;
    CHECK(hal_enc_set_fps(&ctx, 0, 10, 1) == RSS_OK, "the main");
    CHECK(hal_enc_set_fps(&ctx, 1, 10, 1) == RSS_OK, "the cascade sub");
    CHECK(hal_enc_set_fps(&ctx, 2, 10, 1) == RSS_OK, "the snapshot");
    CHECK(hal_enc_set_fps(&ctx, 3, 10, 1) == RSS_OK, "the unbound channel");
    CHECK(hal_enc_start(&ctx, 2) == RSS_OK, "a reader of the snapshot");
    CHECK(g_binds == 0, "no bind moved, got %d:\n%s", g_binds, g_trace);
}

/*
 * A video stream coded as MJPEG is on the snapshots' device and never takes the
 * ring, so it is bound frame by frame in every mode, a main included. It is a
 * video stream all the same: its bind follows its rate.
 */
static void test_an_mjpeg_stream_is_paced_like_a_video_stream(void)
{
    infinity6c_state_t st;
    rss_hal_ctx_t ctx;
    rss_video_config_t cfg = video_cfg(1920, 1080);

    reset(&st, &ctx);
    st.venc.get_chn_attr = fake_get_rate;
    st.venc.set_chn_attr = fake_set_rate;
    g_set_rate_ret = 0;
    st.scl_video_port = 0;
    st.fs[0].configured = true;
    cfg.codec = RSS_CODEC_MJPEG;
    cfg.fps_num = 5;
    assert(hal_enc_create_channel(&ctx, 0, &cfg) == RSS_OK);
    assert(i6c_bind_scl_to_venc(&st, 0, 0, 0) == RSS_OK);
    CHECK(st.enc[0].bind_dst_fps == 5, "bound at its own 5, got %u", st.enc[0].bind_dst_fps);

    CHECK(hal_enc_set_fps(&ctx, 0, 15, 1) == RSS_OK && st.enc[0].bind_dst_fps == 15,
          "a live 15 moves it, got %u", st.enc[0].bind_dst_fps);
    CHECK(at("bind(scl0:0.0->venc8:0,frame,15fps)") >= 0, "on the JPEG device, got:\n%s", g_trace);

    st.fps = 10;
    CHECK(hal_enc_set_fps(&ctx, 0, 10, 1) == RSS_OK && st.enc[0].bind_src_fps == 10, "10 of 10");
    st.fps = 25;
    CHECK(hal_enc_start(&ctx, 0) == RSS_OK, "start");
    CHECK(st.enc[0].bind_dst_fps == 10 && st.enc[0].bind_src_fps == 25, "10 of 25, got %u of %u",
          st.enc[0].bind_dst_fps, st.enc[0].bind_src_fps);
}

int main(void)
{
    test_a_portless_channel_cascades();
    test_the_sub_cascades_off_the_main();
    test_destroying_the_main_unhooks_the_sub_first();
    test_the_new_main_takes_the_waiting_sub();
    test_the_resize_does_not_reach_the_sub();
    test_a_sub_destroyed_while_waiting_is_not_rebound();
    test_a_refused_cascade_does_not_take_the_main_down();
    test_the_full_teardown_still_unhooks_first();
    test_a_jpeg_channel_is_not_a_sub();
    test_a_registered_snapshot_rests_port_first();
    test_a_sub_larger_than_its_main_says_so();
    test_rc_modes_use_the_drivers_numbering();
    test_qp_bounds_are_not_inverted();
    test_the_buffer_divisor_comes_from_its_variable();
    test_a_port_fed_stream_keeps_its_own_rate();
    test_a_main_without_a_cascade_keeps_its_own_rate();
    test_a_cascade_needs_every_frame_of_the_main();
    test_a_live_rate_reaches_a_port_fed_stream();
    test_an_idle_stream_starts_at_its_own_rate();
    test_a_live_rate_leaves_the_other_binds_alone();
    test_an_mjpeg_stream_is_paced_like_a_video_stream();

    if (failures) {
        printf("test_enc_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_enc_i6c: ok\n");
    return 0;
}

/*
 * Host-side test of sensor mode selection in infinity6c/hal_framesource.c.
 *
 * Same construction as testest_isp_i6c.c and testest_enc_i6c.c: the real translation unit is
 * included rather than copied, and MI is stubbed through the function pointers in
 * infinity6c_state_t. Only the sensor's are filled in; i6c_snr_select touches
 * nothing else. The SCL ring cases fill in MI_SYS's pool call, all
 * i6c_pool_configure makes.
 *
 * The stub sensor publishes the list the IMX335 driver for this family does, in
 * its order, because that list is the case the named mode exists for: modes 3 and
 * 6 both cover 1920x1080 at 60, a 4:3 window and a 16:9 one, and the search can
 * only ever return the first.
 */

#define PLATFORM_INFINITY6C 1
#define HAL_MODULE_VIDEO 1

#include "infinity6c/hal_framesource.c"

#include <stdarg.h>
#include <stdio.h>

static char g_log[4096];
static size_t g_log_len;

static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    size_t room = sizeof(g_log) - g_log_len;
    va_list ap;
    int n;

    (void)level;
    (void)file;
    (void)line;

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

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

static int failures;

#define CHECK(cond, fmt, ...)                                                                      \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__);                    \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

/* The ISP side runs once frames flow; nothing here gets that far. */
void i6c_isp_flush_knobs(infinity6c_state_t *st)
{
    (void)st;
}

/* ================================================================
 * THE SENSOR
 * ================================================================ */

static const struct {
    unsigned int w, h, max_fps;
} g_modes[] = {
    {2592, 1944, 25}, {2592, 1944, 40},  {2592, 1944, 59}, {2560, 1920, 60},
    {2208, 1248, 90}, {1920, 1080, 120}, {2560, 1440, 60},
};
#define N_MODES (sizeof(g_modes) / sizeof(g_modes[0]))

static int g_set_res = -1;
static int g_set_fps = -1;

static int snr_query_res_count(unsigned int pad, unsigned int *count)
{
    (void)pad;
    *count = N_MODES;
    return 0;
}

static int snr_get_res(unsigned int pad, unsigned char index, mi3_snr_res_t *res)
{
    (void)pad;
    if (index >= N_MODES)
        return -1;
    res->crop_rect.width = g_modes[index].w;
    res->crop_rect.height = g_modes[index].h;
    res->max_fps = g_modes[index].max_fps;
    res->min_fps = 3;
    return 0;
}

static int snr_set_res(unsigned int pad, unsigned char index)
{
    (void)pad;
    g_set_res = index;
    return 0;
}

static int snr_set_fps(unsigned int pad, unsigned int fps)
{
    (void)pad;
    g_set_fps = (int)fps;
    return 0;
}

static int snr_set_orien(unsigned int pad, unsigned char mirror, unsigned char flip)
{
    (void)pad;
    (void)mirror;
    (void)flip;
    return 0;
}

static int snr_set_plane_mode(unsigned int pad, unsigned char multi)
{
    (void)pad;
    (void)multi;
    return 0;
}

static int snr_get_pad_info(unsigned int pad, mi3_snr_pad_info_t *info)
{
    (void)pad;
    memset(info, 0, sizeof(*info));
    return 0;
}

static int snr_get_plane_info(unsigned int pad, unsigned int plane, mi3_snr_plane_info_t *info)
{
    (void)pad;
    (void)plane;
    memset(info, 0, sizeof(*info));
    return 0;
}

/* A fresh state per case, asking for the mode given; -1 names none. */
static infinity6c_state_t *state(int mode)
{
    static infinity6c_state_t st;

    memset(&st, 0, sizeof(st));
    st.snr_profile = -1;
    st.snr_mode_req = mode;
    st.snr.query_res_count = snr_query_res_count;
    st.snr.get_res = snr_get_res;
    st.snr.set_res = snr_set_res;
    st.snr.set_fps = snr_set_fps;
    st.snr.set_orien = snr_set_orien;
    st.snr.set_plane_mode = snr_set_plane_mode;
    st.snr.get_pad_info = snr_get_pad_info;
    st.snr.get_plane_info = snr_get_plane_info;

    g_set_res = -1;
    g_set_fps = -1;
    g_log_len = 0;
    g_log[0] = '\0';
    return &st;
}

/* ================================================================
 * CASES
 * ================================================================ */

/* The search is unchanged: with nothing named, 1080p60 takes the 4:3 mode. */
static void test_unnamed_takes_the_first_that_covers(void)
{
    infinity6c_state_t *st = state(-1);

    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_set_res == 3, "SetRes(%d), want 3", g_set_res);
    CHECK(g_set_fps == 60, "SetFps(%d), want 60", g_set_fps);
    CHECK(!strstr(g_log, "[sensor] mode"), "unnamed selection mentions the key:\n%s", g_log);
}

/* The reason the key exists: the later of two modes that both cover the stream. */
static void test_named_takes_the_later_equal_mode(void)
{
    infinity6c_state_t *st = state(6);

    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_set_res == 6, "SetRes(%d), want 6", g_set_res);
    CHECK(g_set_fps == 60, "SetFps(%d), want 60", g_set_fps);
    CHECK(st->snr_mode_max_fps == 60, "mode ceiling %u, want 60", st->snr_mode_max_fps);
    CHECK(g_log_len == 0 || !strstr(g_log, "instead"), "a clean pick warned:\n%s", g_log);
}

/* Zero is a mode, not "unset": -1 is the only value that means choose. */
static void test_mode_zero_is_a_mode(void)
{
    infinity6c_state_t *st = state(0);

    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_set_res == 0, "SetRes(%d), want 0", g_set_res);
}

/* A named mode's rate gives way like a searched one's, and says so. */
static void test_named_rate_is_clamped(void)
{
    infinity6c_state_t *st = state(6);

    CHECK(i6c_snr_select(st, 1920, 1080, 90) == RSS_OK, "select failed");
    CHECK(g_set_res == 6, "SetRes(%d), want 6", g_set_res);
    CHECK(g_set_fps == 60, "SetFps(%d), want the mode's 60", g_set_fps);
    CHECK(st->fps == 60, "st->fps %u, want 60", st->fps);
    CHECK(strstr(g_log, "runs at most 60 fps") != NULL, "no clamp warning:\n%s", g_log);
}

/*
 * A named mode smaller than the stream is not applied, and the search still runs:
 * the stream gets a picture from the mode it would have had.
 */
static void test_named_too_small_falls_back_to_the_search(void)
{
    infinity6c_state_t *st = state(4);

    CHECK(i6c_snr_select(st, 2560, 1440, 60) == RSS_OK, "select failed");
    CHECK(g_set_res == 3, "SetRes(%d), want the search's 3", g_set_res);
    CHECK(strstr(g_log, "smaller than the 2560x1440 stream") != NULL, "no warning:\n%s", g_log);
}

/* One past the end is out of range, and the search runs instead. */
static void test_named_out_of_range_falls_back_to_the_search(void)
{
    infinity6c_state_t *st = state((int)N_MODES);

    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_set_res == 3, "SetRes(%d), want the search's 3", g_set_res);
    CHECK(strstr(g_log, "has modes 0-6") != NULL, "no warning:\n%s", g_log);
}

/* ================================================================
 * THE SCL RING (RSS_I6C_SCL_RING_DIV)
 * ================================================================ */

static int g_pool_ret;
static int g_pool_calls;
static unsigned int g_ring_line;

static int sys_config_pool(unsigned short soc_id, mi3_pool_config_t *config)
{
    (void)soc_id;
    g_pool_calls++;
    g_ring_line = config->config.pre_dev_priv_ring_pool_config.ring_line;
    return g_pool_ret;
}

/* Configure the ring of a 1440-line frame with RSS_I6C_SCL_RING_DIV as given; NULL unsets it. */
static int ring_for(const char *div)
{
    infinity6c_state_t *st = state(-1);
    int ret;

    if (div)
        setenv("RSS_I6C_SCL_RING_DIV", div, 1);
    else
        unsetenv("RSS_I6C_SCL_RING_DIV");
    st->sys.config_pool = sys_config_pool;
    st->plane.cap_rect.width = 2560;
    st->plane.cap_rect.height = 1440;
    g_pool_calls = 0;
    g_ring_line = 0;

    ret = i6c_pool_configure(st);
    unsetenv("RSS_I6C_SCL_RING_DIV");
    return ret;
}

/* Unset is the quarter frame the backend always used, and it says nothing about the variable. */
static void test_ring_default_is_a_quarter(void)
{
    CHECK(ring_for(NULL) == RSS_OK, "configure failed");
    CHECK(g_pool_calls == 1, "pool configured %d times, want 1", g_pool_calls);
    CHECK(g_ring_line == 360, "ring %u lines, want 360", g_ring_line);
    CHECK(!strstr(g_log, "RSS_I6C_SCL_RING_DIV"), "unset warned:\n%s", g_log);
    CHECK(strstr(g_log, "SCL ring 360 of 1440 lines") != NULL, "depth not logged:\n%s", g_log);
}

/* The three depths it takes: a quarter, a half and a whole frame. */
static void test_ring_takes_4_2_and_1(void)
{
    static const struct {
        const char *div;
        unsigned int lines;
    } cases[] = {{"4", 360}, {"2", 720}, {"1", 1440}};
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        CHECK(ring_for(cases[i].div) == RSS_OK, "div %s: configure failed", cases[i].div);
        CHECK(g_ring_line == cases[i].lines, "div %s: ring %u lines, want %u", cases[i].div,
              g_ring_line, cases[i].lines);
        CHECK(!strstr(g_log, "is not 1, 2 or 4"), "div %s warned:\n%s", cases[i].div, g_log);
    }
}

/* Anything else is the default, with a warning naming the value; never a division by it. */
static void test_ring_refuses_other_values(void)
{
    static const char *const bad[] = {"0",    "3",  "8",  "-2", "",
                                      "half", "2x", "02", " 2", "99999999999999999999"};
    size_t i;

    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char want[64];

        CHECK(ring_for(bad[i]) == RSS_OK, "\"%s\": configure failed", bad[i]);
        CHECK(g_ring_line == 360, "\"%s\": ring %u lines, want the default 360", bad[i],
              g_ring_line);
        snprintf(want, sizeof(want), "RSS_I6C_SCL_RING_DIV=%s is not 1, 2 or 4", bad[i]);
        CHECK(strstr(g_log, want) != NULL, "\"%s\": no warning:\n%s", bad[i], g_log);
    }
}

/* A pool MI refuses is an I/O error, and no depth is claimed for it. */
static void test_ring_pool_failure_is_reported(void)
{
    g_pool_ret = -1;
    CHECK(ring_for("2") == RSS_ERR_IO, "a refused pool must fail the configure");
    g_pool_ret = 0;
    CHECK(!strstr(g_log, "SCL ring 720"), "a refused pool logged a depth:\n%s", g_log);
}

/* ================================================================
 * A snapshot port at rest on a cascade sub's index
 * ================================================================ */

static int g_port_enables;
static unsigned int g_depth_user, g_depth_buf, g_depth_port;

static int fake_scl_enable_port(unsigned int device, unsigned int channel, unsigned int port)
{
    (void)device;
    (void)channel;
    (void)port;
    g_port_enables++;
    return 0;
}

static int fake_set_output_depth(unsigned short soc_id, mi3_chn_port_t *port, unsigned int user,
                                 unsigned int buf)
{
    (void)soc_id;
    g_depth_port = port->mod_id == MI3_MODULE_ID_SCL ? port->port_id : ~0u;
    g_depth_user = user;
    g_depth_buf = buf;
    return 0;
}

/*
 * The cascade sub (framesource channel 1) has no scaler port of its own, so a
 * JPEG channel that needs a full-resolution snapshot port takes index 1. When
 * the sub's stream starts, rvd enables framesource channel 1; that call must
 * leave the snapshot port at rest, as the disable side already does. Before,
 * it turned the port on and it ran at the full frame rate, nearly every frame
 * discarded, until a first snapshot had come and gone (an N803, 2026-12-09:
 * 791 of 803 frames discarded at 3840x2160).
 */
static void test_starting_a_cascade_sub_leaves_its_snapshot_port_at_rest(void)
{
    static infinity6c_state_t st;
    rss_hal_ctx_t hal;
    int i;

    memset(&st, 0, sizeof(st));
    memset(&hal, 0, sizeof(hal));
    hal.platform = &st;
    for (i = 0; i < I6C_MAX_CHN; i++)
        st.fs_port_of[i] = -1;
    st.scl.enable_port = fake_scl_enable_port;
    st.sys.set_output_depth = fake_set_output_depth;
    st.fs[1].configured = true;
    st.fs[1].shadow = true;
    st.fs[1].snapshot = true;
    g_port_enables = 0;

    CHECK(hal_fs_enable_channel(&hal, 1) == RSS_OK, "starting the sub succeeds");
    CHECK(g_port_enables == 0, "and does not enable the snapshot port (%d calls)", g_port_enables);
    CHECK(!st.fs[1].enabled, "which stays at rest");

    CHECK(i6c_fs_enable_port(&st, 1) == RSS_OK, "a snapshot reader enables it");
    CHECK(g_port_enables == 1 && st.fs[1].enabled, "and then it runs (%d calls)", g_port_enables);
}

static int g_port_disables;
static int g_port_disable_ret;

static int fake_scl_disable_port(unsigned int device, unsigned int channel, unsigned int port)
{
    (void)device;
    (void)channel;
    (void)port;
    g_port_disables++;
    return g_port_disable_ret;
}

/* A port MI refuses to stop still produces: it stays recorded so, and the next call tries again. */
static void test_a_port_that_would_not_stop_is_tried_again(void)
{
    static infinity6c_state_t st;

    memset(&st, 0, sizeof(st));
    st.scl.disable_port = fake_scl_disable_port;
    st.fs[1].enabled = true;
    g_port_disables = 0;

    g_port_disable_ret = -1;
    CHECK(i6c_fs_disable_port(&st, 1) == RSS_ERR_IO, "the refusal is reported");
    CHECK(st.fs[1].enabled, "the port is still recorded as producing");

    g_port_disable_ret = 0;
    CHECK(i6c_fs_disable_port(&st, 1) == RSS_OK, "the next call stops it");
    CHECK(g_port_disables == 2 && !st.fs[1].enabled, "after %d calls", g_port_disables);
}

/*
 * RSS_I6C_SUB_SOURCE, read by name: only "port" gives the second stream a port of
 * its own; unset, another value or the name before RSS_I6C_ keeps the cascade. A
 * value other than "port" and "cascade" is named in a warning.
 */
static bool sub_from_port_with(const char *name, const char *val)
{
    bool r;

    unsetenv("RSS_I6C_SUB_SOURCE");
    unsetenv("RSS_SUB_SOURCE");
    if (name)
        setenv(name, val, 1);
    g_log_len = 0;
    g_log[0] = '\0';
    r = i6c_sub_from_port();
    unsetenv("RSS_I6C_SUB_SOURCE");
    unsetenv("RSS_SUB_SOURCE");
    return r;
}

/*
 * Port mode stores the sub in fs[2] and records that with fs_port_of[1]. That
 * must not make framesource channel 2 look already created.
 */
static void test_a_borrowed_port_is_not_this_channel(void)
{
    static infinity6c_state_t st;
    int i;

    memset(&st, 0, sizeof(st));
    for (i = 0; i < I6C_MAX_CHN; i++)
        st.fs_port_of[i] = -1;
    st.fs[2].configured = true;
    st.fs_port_of[1] = 2;

    CHECK(!i6c_fs_chn_busy(&st, 2), "port 2 belongs to channel 1");
    CHECK(i6c_fs_chn_busy(&st, 1), "channel 1 already has its port");

    st.fs_port_of[1] = -1;
    st.fs[1].configured = true;
    CHECK(i6c_fs_chn_busy(&st, 1), "a shadow channel is busy");
    CHECK(!i6c_fs_chn_busy(&st, 3), "an unused channel is free");

    memset(&st, 0, sizeof(st));
    for (i = 0; i < I6C_MAX_CHN; i++)
        st.fs_port_of[i] = -1;
    st.fs[2].configured = true;
    st.fs[2].snapshot = true;
    CHECK(!i6c_fs_chn_busy(&st, 2), "a snapshot-only slot is not the channel");
}

static int g_fail_port = -1;

static int fake_set_port_param(uint32_t dev, uint32_t chn, uint32_t port,
                               mi3_scl_port_param_t *param)
{
    (void)dev;
    (void)chn;
    (void)param;
    if (g_fail_port >= 0 && (int)port == g_fail_port)
        return -1;
    return 0;
}

static void fs_ready(infinity6c_state_t *st, rss_hal_ctx_t *hal)
{
    int i;

    memset(st, 0, sizeof(*st));
    memset(hal, 0, sizeof(*hal));
    hal->platform = st;
    for (i = 0; i < I6C_MAX_CHN; i++)
        st->fs_port_of[i] = -1;
    st->pipeline_up = true;
    st->pipeline_refs = 4;
    st->scl_video_port = 0;
    st->fs[0].configured = true;
    st->scl.set_port_param = fake_set_port_param;
    st->scl.enable_port = fake_scl_enable_port;
    st->scl.disable_port = fake_scl_enable_port;
    st->sys.set_output_depth = fake_set_output_depth;
}

/*
 * A snapshot port keeps no frame for a user, and holds as many as fit in 16 MiB,
 * one to three. A stream's own port keeps one and three.
 */
static void test_a_snapshot_port_queues_by_its_size(void)
{
    static const struct {
        unsigned short w, h;
        unsigned int buf;
    } sizes[] = {
        {3840, 2160, 1}, {2736, 2048, 1}, {2720, 2056, 2}, {2592, 1944, 2}, {2560, 1458, 2},
        {2560, 1456, 3}, {2560, 1440, 3}, {1920, 1080, 3}, {960, 540, 3},
    };
    static infinity6c_state_t st;
    rss_hal_ctx_t hal;
    size_t i;

    fs_ready(&st, &hal);
    for (i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        st.fs[1].configured = true;
        st.fs[1].snapshot = true;
        st.fs[1].enabled = false;
        st.fs[1].width = sizes[i].w;
        st.fs[1].height = sizes[i].h;
        CHECK(i6c_fs_enable_port(&st, 1) == RSS_OK, "%ux%u starts", sizes[i].w, sizes[i].h);
        CHECK(g_depth_user == 0 && g_depth_buf == sizes[i].buf, "%ux%u: depth %u,%u, want 0,%u",
              sizes[i].w, sizes[i].h, g_depth_user, g_depth_buf, sizes[i].buf);
        CHECK(g_depth_port == 1, "on its own port (%u)", g_depth_port);
    }

    st.fs[0].width = 3840;
    st.fs[0].height = 2160;
    CHECK(i6c_fs_enable_port(&st, 0) == RSS_OK, "the video port starts");
    CHECK(g_depth_user == 1 && g_depth_buf == 3 && g_depth_port == 0,
          "video port: depth %u,%u on port %u, want 1,3 on 0", g_depth_user, g_depth_buf,
          g_depth_port);
}

/*
 * Port mode holds the sub on scaler port 2, and the two JPEG ports are taken.
 * Framesource 2 must still be created, and must not mark that live port as a
 * shadow. A snapshot-only index is the same: the channel is created beside it.
 */
static void test_a_third_stream_does_not_take_the_subs_port(void)
{
    static infinity6c_state_t st;
    rss_hal_ctx_t hal;
    rss_fs_config_t cfg;
    int refs;

    fs_ready(&st, &hal);
    st.fs[2].configured = true;
    st.fs[2].enabled = true;
    st.fs_port_of[1] = 2;
    st.fs[1].configured = true;
    st.fs[1].snapshot = true;
    st.fs[3].configured = true;
    st.fs[3].snapshot = true;
    setenv("RSS_I6C_SUB_SOURCE", "port", 1);
    memset(&cfg, 0, sizeof(cfg));
    cfg.width = 640;
    cfg.height = 360;

    refs = (int)st.pipeline_refs;
    CHECK(hal_fs_create_channel(&hal, 2, &cfg) == RSS_OK, "channel 2 is created");
    CHECK(st.fs_cascade[2], "and it is a cascade");
    CHECK(!st.fs[2].shadow, "without shadowing the sub's port");
    CHECK(st.fs[2].configured && st.fs[2].enabled, "which stays up");
    CHECK(st.fs_port_of[1] == 2, "on channel 1");
    CHECK((int)st.pipeline_refs == refs + 1, "one pipeline ref");
    CHECK(hal_fs_create_channel(&hal, 2, &cfg) == RSS_ERR_BUSY, "a second create is busy");
    CHECK((int)st.pipeline_refs == refs + 1, "and does not take another ref");
    CHECK(hal_fs_enable_channel(&hal, 1) == RSS_OK, "the sub still enables");
    CHECK(hal_fs_destroy_channel(&hal, 2) == RSS_OK, "destroying channel 2");
    CHECK(st.fs[2].configured && !st.fs[2].shadow && st.fs_port_of[1] == 2,
          "leaves the sub's port");
    refs = (int)st.pipeline_refs;
    CHECK(hal_fs_destroy_channel(&hal, 2) == RSS_OK, "a second destroy");
    CHECK((int)st.pipeline_refs == refs, "does not take another pipeline ref");
    CHECK(st.fs[2].configured && st.fs[2].enabled, "and does not stop the sub's port");
    CHECK(hal_fs_set_channel_attr(&hal, 2, &cfg) == RSS_OK, "set-attr after destroy");
    CHECK(st.fs[2].width == 0, "does not resize the borrowed port");

    fs_ready(&st, &hal);
    st.fs[2].configured = true;
    st.fs[2].enabled = true;
    st.fs_port_of[1] = 2;
    st.fs[1].configured = true;
    st.fs[1].snapshot = true;
    st.fs[3].configured = true;
    st.fs[3].snapshot = true;
    setenv("RSS_I6C_SUB_SOURCE", "port", 1);
    CHECK(hal_fs_create_channel(&hal, 2, &cfg) == RSS_OK, "cascade again");
    CHECK(hal_fs_destroy_channel(&hal, 1) == RSS_OK, "the owner goes first");
    CHECK(!st.fs[2].configured && st.fs_cascade[2], "the cascade flag outlives the port");
    refs = (int)st.pipeline_refs;
    CHECK(hal_fs_destroy_channel(&hal, 2) == RSS_OK, "then the cascade");
    CHECK(!st.fs_cascade[2], "which clears its flag");
    CHECK((int)st.pipeline_refs == refs - 1, "and drops the ref it took");

    unsetenv("RSS_I6C_SUB_SOURCE");
    fs_ready(&st, &hal);
    st.fs[2].configured = true;
    st.fs[2].snapshot = true;
    CHECK(hal_fs_create_channel(&hal, 2, &cfg) == RSS_OK, "beside a snapshot");
    CHECK(st.fs[2].shadow && st.fs[2].snapshot, "shadow sits with the snapshot");
    CHECK(hal_fs_set_channel_attr(&hal, 2, &cfg) == RSS_OK, "set-attr on that index");
    CHECK(st.fs[2].width == 0, "does not resize the snapshot");
}

static void test_the_sub_source_comes_from_its_variable(void)
{
    CHECK(!sub_from_port_with(NULL, NULL), "unset: want the cascade");
    CHECK(g_log_len == 0, "unset warned:\n%s", g_log);
    CHECK(sub_from_port_with("RSS_I6C_SUB_SOURCE", "port"), "port: want a port");
    CHECK(g_log_len == 0, "port warned:\n%s", g_log);
    CHECK(!sub_from_port_with("RSS_I6C_SUB_SOURCE", "cascade"), "cascade: want the cascade");
    CHECK(g_log_len == 0, "cascade warned:\n%s", g_log);
    CHECK(!sub_from_port_with("RSS_SUB_SOURCE", "port"), "old name read");
    CHECK(g_log_len == 0, "old name warned:\n%s", g_log);
    CHECK(!sub_from_port_with("RSS_I6C_SUB_SOURCE", "prot"), "prot: want the cascade");
    CHECK(strstr(g_log, "RSS_I6C_SUB_SOURCE=prot is not cascade or port -- using cascade") != NULL,
          "prot: no warning:\n%s", g_log);
    CHECK(!sub_from_port_with("RSS_I6C_SUB_SOURCE", ""), "empty: want the cascade");
    CHECK(strstr(g_log, "RSS_I6C_SUB_SOURCE= is not cascade or port") != NULL,
          "empty: no warning:\n%s", g_log);
}

int main(void)
{
    test_unnamed_takes_the_first_that_covers();
    test_named_takes_the_later_equal_mode();
    test_mode_zero_is_a_mode();
    test_named_rate_is_clamped();
    test_named_too_small_falls_back_to_the_search();
    test_named_out_of_range_falls_back_to_the_search();
    test_ring_default_is_a_quarter();
    test_ring_takes_4_2_and_1();
    test_ring_refuses_other_values();
    test_ring_pool_failure_is_reported();
    test_starting_a_cascade_sub_leaves_its_snapshot_port_at_rest();
    test_a_port_that_would_not_stop_is_tried_again();
    test_a_borrowed_port_is_not_this_channel();
    test_a_snapshot_port_queues_by_its_size();
    test_a_third_stream_does_not_take_the_subs_port();
    test_the_sub_source_comes_from_its_variable();
    if (failures) {
        printf("test_fs_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_fs_i6c: ok\n");
    return 0;
}

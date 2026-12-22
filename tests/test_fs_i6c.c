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

/* Orientation in the ISP, the default (RSS_I6C_ORIENT_AT unset), unless a case says otherwise. */
static bool g_orient_at_sensor;

bool i6c_orient_at_sensor(void)
{
    return g_orient_at_sensor;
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

static int g_orien_m = -1;
static int g_orien_f = -1;
static int g_orien_ret;

static int snr_set_orien(unsigned int pad, unsigned char mirror, unsigned char flip)
{
    (void)pad;
    g_orien_m = mirror;
    g_orien_f = flip;
    return g_orien_ret;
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
    g_orien_m = -1;
    g_orien_f = -1;
    g_orient_at_sensor = false;
    g_log_len = 0;
    g_log[0] = '\0';
    return &st;
}

/* ================================================================
 * ORIENTATION AT BRING-UP
 * ================================================================ */

/* In the ISP (the default), the sensor is brought up unflipped whatever is asked. */
static void test_bringup_leaves_the_sensor_unflipped_by_default(void)
{
    infinity6c_state_t *st = state(-1);

    st->isp_mirror_req = 1;
    st->isp_flip_req = 1;
    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_orien_m == 0 && g_orien_f == 0, "SetOrien(%d, %d), want (0, 0)", g_orien_m, g_orien_f);
}

/*
 * At the sensor (RSS_I6C_ORIENT_AT=sensor), the request held from rvd's [image] block is
 * written.
 */
static void test_bringup_writes_the_held_request_at_the_sensor(void)
{
    infinity6c_state_t *st = state(-1);

    g_orient_at_sensor = true;
    st->isp_mirror_req = 0;
    st->isp_flip_req = 1;
    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_orien_m == 0 && g_orien_f == 1, "SetOrien(%d, %d), want (0, 1)", g_orien_m, g_orien_f);

    st = state(-1);
    g_orient_at_sensor = true;
    st->isp_mirror_req = 1;
    st->isp_flip_req = 1;
    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_OK, "select failed");
    CHECK(g_orien_m == 1 && g_orien_f == 1, "SetOrien(%d, %d), want (1, 1)", g_orien_m, g_orien_f);
}

static mi3_isp_chn_param_t g_chn_param;

static int isp_create_dev(unsigned int device, unsigned int *combo)
{
    (void)device;
    (void)combo;
    return 0;
}

static int isp_create_chn(unsigned int device, unsigned int channel, mi3_isp_chn_attr_t *config)
{
    (void)device;
    (void)channel;
    (void)config;
    return 0;
}

/* Keeps the block and stops the bring-up there: the rest is not what these cases ask. */
static int isp_set_chn_param(unsigned int device, unsigned int channel, mi3_isp_chn_param_t *config)
{
    (void)device;
    (void)channel;
    g_chn_param = *config;
    return -1;
}

/*
 * The channel is created with the request in the ISP (the default), and with 0, 0 at the
 * sensor: flipped in both places the picture would be back where it started.
 */
static void test_the_isp_channel_is_created_flipped_only_by_default(void)
{
    int i;

    for (i = 0; i < 6; i++) {
        infinity6c_state_t *st = state(-1);
        int at_sensor = i >= 3, m = i % 3 != 1, f = i % 3 != 0; /* (1, 0), (0, 1), (1, 1) */

        g_orient_at_sensor = at_sensor;
        st->isp_mirror_req = m;
        st->isp_flip_req = f;
        st->isp.create_dev = isp_create_dev;
        st->isp.create_chn = isp_create_chn;
        st->isp.set_chn_param = isp_set_chn_param;
        memset(&g_chn_param, 0x55, sizeof(g_chn_param));
        CHECK(i6c_isp_bringup(st) == RSS_ERR_IO, "a refused SetChnParam must fail");
        CHECK(g_chn_param.mirror == (at_sensor ? 0 : m) && g_chn_param.flip == (at_sensor ? 0 : f),
              "%s: ISP channel mirror %d flip %d for a request of %d, %d",
              at_sensor ? "sensor" : "isp", g_chn_param.mirror, g_chn_param.flip, m, f);
    }
}

/* ================================================================
 * CASES
 * ================================================================ */

/* A refused SetOrien stops the sensor's bring-up, as a refused 0, 0 always has. */
static void test_a_refused_orientation_fails_the_bringup(void)
{
    infinity6c_state_t *st = state(-1);

    g_orien_ret = -1;
    CHECK(i6c_snr_select(st, 1920, 1080, 60) == RSS_ERR_IO, "want an I/O error");
    g_orien_ret = 0;
}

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

int main(void)
{
    test_bringup_leaves_the_sensor_unflipped_by_default();
    test_bringup_writes_the_held_request_at_the_sensor();
    test_the_isp_channel_is_created_flipped_only_by_default();

    test_a_refused_orientation_fails_the_bringup();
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

    if (failures) {
        printf("test_fs_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_fs_i6c: ok\n");
    return 0;
}

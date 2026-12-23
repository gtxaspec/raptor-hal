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
#include "infinity6c/hal_rawframe.c"

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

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
 * RAW FRAMES
 *
 * The scaler hands over a frame from a buffer below 4 GB, since its record
 * carries 32-bit addresses, and a pipe stands in for the port's descriptor: a
 * byte in it is a frame waiting.
 * ================================================================ */

#define RAW_W 64
#define RAW_H 36

static struct {
    int pipe[2];
    uint8_t *mem;
    unsigned int stride, w, h, type;
    int bufs_out, fds_open;
    int get_ret, fd_ret, enable_ret, param_ret, depth_ret;
    unsigned int enabled; /* a bit per port */
    unsigned int depth[I6C_MAX_CHN];
    mi3_scl_port_param_t param[I6C_MAX_CHN];
} g_raw;

static int raw_get_buf(mi3_chn_port_t *port, void *info, int32_t *handle)
{
    i6c_buf_info_t *bi = info;
    uint32_t base = (uint32_t)(uintptr_t)g_raw.mem;
    char c;

    CHECK(port->mod_id == MI3_MODULE_ID_SCL, "module %d", port->mod_id);
    if (read(g_raw.pipe[0], &c, 1) != 1 || g_raw.get_ret)
        return g_raw.get_ret ? g_raw.get_ret : -1;
    bi->pts = 1234567;
    bi->type = g_raw.type;
    bi->width = (uint16_t)g_raw.w;
    bi->height = (uint16_t)g_raw.h;
    bi->virt[0] = base;
    bi->virt[1] = base + g_raw.stride * g_raw.h;
    bi->phys[0] = 0x21000000;
    bi->stride[0] = bi->stride[1] = g_raw.stride;
    *handle = 77;
    g_raw.bufs_out++;
    return 0;
}

static int raw_put_buf(int32_t handle)
{
    CHECK(handle == 77, "handle %d", handle);
    g_raw.bufs_out--;
    return 0;
}

static int raw_get_fd(mi3_chn_port_t *port, int32_t *fd)
{
    (void)port;
    if (g_raw.fd_ret) {
        *fd = 0; /* what a failed call leaves there is not a descriptor */
        return g_raw.fd_ret;
    }
    g_raw.fds_open++;
    *fd = g_raw.pipe[0];
    return 0;
}

static int raw_close_fd(int32_t fd)
{
    CHECK(fd == g_raw.pipe[0], "fd %d", fd);
    g_raw.fds_open--;
    return 0;
}

static int raw_set_depth(uint16_t soc, mi3_chn_port_t *port, uint32_t user, uint32_t buf)
{
    (void)soc;
    CHECK(buf >= user + 2, "%u buffers for %u frames", buf, user);
    if (user && g_raw.depth_ret)
        return g_raw.depth_ret;
    g_raw.depth[port->port_id] = user;
    return 0;
}

static int scl_set_port_param(unsigned int dev, unsigned int chn, unsigned int port,
                              mi3_scl_port_param_t *cfg)
{
    (void)dev;
    (void)chn;
    g_raw.param[port] = *cfg;
    return g_raw.param_ret;
}

static int scl_enable_port(unsigned int dev, unsigned int chn, unsigned int port)
{
    (void)dev;
    (void)chn;
    if (g_raw.enable_ret)
        return g_raw.enable_ret;
    g_raw.enabled |= 1u << port;
    return 0;
}

static int scl_disable_port(unsigned int dev, unsigned int chn, unsigned int port)
{
    (void)dev;
    (void)chn;
    g_raw.enabled &= ~(1u << port);
    return 0;
}

/* The layout rvd builds: a main on port 0 and a sub that cascades off it. */
static rss_hal_ctx_t *raw_setup(void)
{
    static infinity6c_state_t st;
    static rss_hal_ctx_t hal;
    rss_fs_config_t cfg;

    if (!g_raw.mem) {
        g_raw.mem = mmap(NULL, 1 << 16, PROT_READ | PROT_WRITE,
                         MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
        if (g_raw.mem == MAP_FAILED || pipe(g_raw.pipe) != 0) {
            perror("raw_setup");
            exit(1);
        }
        for (int i = 0; i < 1 << 16; i++)
            g_raw.mem[i] = (uint8_t)(i * 7 + (i >> 8));
    }
    memset(g_raw.depth, 0, sizeof(g_raw.depth));
    g_raw.stride = g_raw.w = RAW_W;
    g_raw.h = RAW_H;
    g_raw.type = I6C_BUF_FRAME;
    g_raw.bufs_out = g_raw.fds_open = 0;
    g_raw.get_ret = g_raw.fd_ret = g_raw.enable_ret = g_raw.param_ret = 0;
    g_raw.depth_ret = 0;
    g_raw.enabled = 0;

    memset(&st, 0, sizeof(st));
    memset(&hal, 0, sizeof(hal));
    hal.platform = &st;
    st.sys.get_buf = raw_get_buf;
    st.sys.put_buf = raw_put_buf;
    st.sys.get_fd = raw_get_fd;
    st.sys.close_fd = raw_close_fd;
    st.sys.set_output_depth = raw_set_depth;
    st.scl.set_port_param = scl_set_port_param;
    st.scl.enable_port = scl_enable_port;
    st.scl.disable_port = scl_disable_port;
    st.pipeline_up = true;
    st.pipeline_refs = 1;
    st.fs[0].configured = st.fs[0].enabled = true;
    st.scl_video_port = 0;

    memset(&cfg, 0, sizeof(cfg));
    cfg.width = 1920;
    cfg.height = 1080;
    cfg.scaler.enable = true;
    cfg.scaler.out_width = RAW_W;
    cfg.scaler.out_height = RAW_H;
    CHECK(hal_fs_create_channel(&hal, 1, &cfg) == RSS_OK, "the sub's channel");
    CHECK(st.fs[1].shadow, "the sub holds a port");
    return &hal;
}

static void raw_frame_waiting(void)
{
    CHECK(write(g_raw.pipe[1], "f", 1) == 1, "pipe");
}

/* Taken at depth 1, on the top port and at the sub's size; given back at 0. */
static void test_raw_takes_and_returns_a_port(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    infinity6c_state_t *st = hal->platform;
    int depth = -1;

    CHECK(hal_fs_get_frame_depth(hal, 1, &depth) == RSS_OK && depth == 0, "depth %d", depth);
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "open");
    CHECK(hal_fs_get_frame_depth(hal, 1, &depth) == RSS_OK && depth == 1, "depth %d", depth);
    CHECK(g_raw.enabled == 1u << 3 && st->fs[3].snapshot, "ports 0x%x", g_raw.enabled);
    CHECK(g_raw.param[3].scl_output_size.width == RAW_W &&
              g_raw.param[3].scl_output_size.height == RAW_H,
          "port at %ux%u", g_raw.param[3].scl_output_size.width,
          g_raw.param[3].scl_output_size.height);
    CHECK(hal_fs_set_frame_depth(hal, 0, 1) == RSS_ERR_NOTSUP, "the main while the sub is read");
    CHECK(g_raw.depth[3] == 1, "user depth %u", g_raw.depth[3]);
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "a second open of the same channel");
    CHECK(i6c_fs_take_port(st, 2560, 1440, 0, false) == 1, "the wide port was not left free");

    CHECK(hal_fs_set_frame_depth(hal, 1, 0) == RSS_OK, "close");
    CHECK(g_raw.enabled == 0 && g_raw.fds_open == 0, "ports 0x%x, %d fds", g_raw.enabled,
          g_raw.fds_open);
    CHECK(!st->fs[3].configured && !st->fs[3].snapshot, "port 3 kept");
    CHECK(st->fs[1].configured && st->fs[1].shadow, "the sub's channel went with it");
    CHECK(hal_fs_set_frame_depth(hal, 1, 0) == RSS_OK, "a second close");
}

static void test_raw_frame_is_mi_s_own_when_packed(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    rss_frame_info_t info;
    void *frame = NULL, *again;

    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "open");
    raw_frame_waiting();
    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_OK, "get");
    CHECK(info.virt_addr == g_raw.mem, "copied a packed frame");
    CHECK(info.width == RAW_W && info.height == RAW_H && info.pixfmt == RSS_PIXFMT_NV12 &&
              info.size == RAW_W * RAW_H * 3 / 2,
          "%ux%u, %u bytes", info.width, info.height, info.size);
    CHECK(info.timestamp == 1234567 && info.phys_addr == 0x21000000, "pts or address");
    CHECK(hal_fs_get_frame(hal, 1, &again, &info) == RSS_ERR_INVAL, "a second frame held");
    CHECK(hal_fs_release_frame(hal, 1, frame) == RSS_OK && g_raw.bufs_out == 0, "release");
    CHECK(hal_fs_release_frame(hal, 1, frame) == RSS_ERR_INVAL, "released twice");
    hal_fs_set_frame_depth(hal, 1, 0);
}

static void test_raw_frame_with_padded_rows_is_packed(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    rss_frame_info_t info;
    void *frame = NULL;
    const uint8_t *p;

    g_raw.stride = RAW_W + 32;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "open");
    raw_frame_waiting();
    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_OK, "get");
    p = info.virt_addr;
    for (int y = 0; y < RAW_H * 3 / 2; y++)
        CHECK(!memcmp(p + y * RAW_W, g_raw.mem + y * (RAW_W + 32), RAW_W), "row %d", y);
    /* Closing with the frame still out gives it back. */
    CHECK(hal_fs_set_frame_depth(hal, 1, 0) == RSS_OK && g_raw.bufs_out == 0, "%d buffers out",
          g_raw.bufs_out);
}

static pthread_barrier_t g_race;
static rss_hal_ctx_t *g_race_hal;

static void *raw_opener(void *arg)
{
    int chn = (int)(intptr_t)arg, ret;

    pthread_barrier_wait(&g_race);
    ret = hal_fs_set_frame_depth(g_race_hal, chn, 1);
    pthread_barrier_wait(&g_race);
    return (void *)(intptr_t)ret;
}

/* rvd's ring thread opens the sub while its control thread opens an extra
 * stream, a cascade too: one of them gets the frames. */
static void test_raw_goes_to_one_channel(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    infinity6c_state_t *st = hal->platform;

    st->fs[2] = st->fs[1];
    g_race_hal = hal;
    pthread_barrier_init(&g_race, NULL, 2);
    for (int i = 0; i < 2000; i++) {
        pthread_t t[2];
        void *ret[2];

        for (int k = 0; k < 2; k++)
            if (pthread_create(&t[k], NULL, raw_opener, (void *)(intptr_t)(k + 1)) != 0)
                exit(1);
        for (int k = 0; k < 2; k++)
            pthread_join(t[k], &ret[k]);
        CHECK(((intptr_t)ret[0] == RSS_OK) != ((intptr_t)ret[1] == RSS_OK), "both or neither open");
        CHECK(g_raw.fds_open == 1, "%d descriptors for one reader", g_raw.fds_open);
        hal_fs_set_frame_depth(hal, 1, 0);
        hal_fs_set_frame_depth(hal, 2, 0);
        CHECK(g_raw.enabled == 0 && g_raw.fds_open == 0, "ports %#x kept", g_raw.enabled);
        if (failures)
            break;
    }
    pthread_barrier_destroy(&g_race);
}

static void test_raw_failures_leave_nothing_taken(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    infinity6c_state_t *st = hal->platform;
    rss_frame_info_t info;
    void *frame;

    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_ERR_INVAL, "a frame with depth 0");
    CHECK(hal_fs_set_frame_depth(hal, 0, 1) == RSS_ERR_NOTSUP, "raw frames of the main");

    g_raw.param_ret = -1;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_IO, "a refused size");
    g_raw.param_ret = 0;
    g_raw.enable_ret = -1;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_IO, "a port that will not start");
    g_raw.enable_ret = 0;
    g_raw.fd_ret = -1;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_IO, "a port with no descriptor");
    g_raw.fd_ret = 0;
    g_raw.depth_ret = -1;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_IO, "a refused depth");
    g_raw.depth_ret = 0;
    CHECK(g_raw.fds_open == 0, "%d descriptors kept", g_raw.fds_open);
    CHECK(g_raw.enabled == 0 && !st->fs[3].snapshot && st->raw.depth == 0, "port kept");

    /* All four in use: snapshots of two streams and one more consumer. */
    while (i6c_fs_take_port(st, 640, 360, 0, false) >= 0)
        ;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_BUSY, "a fifth port");
    for (int i = 1; i < I6C_MAX_CHN; i++)
        i6c_fs_release_port(st, i);

    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "open");
    g_raw.w = RAW_W / 2;
    raw_frame_waiting();
    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_ERR_IO, "another size");
    g_raw.w = RAW_W;
    g_raw.type = 0;
    raw_frame_waiting();
    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_ERR_IO, "not a frame");
    CHECK(g_raw.bufs_out == 0, "%d buffers out", g_raw.bufs_out);
    CHECK(hal_fs_get_frame(hal, 1, &frame, &info) == RSS_ERR_TIMEOUT, "no frame waiting");
    hal_fs_set_frame_depth(hal, 1, 0);

    st->sys.get_buf = NULL;
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_ERR_NOTSUP, "a library without GetBuf");
}

/* set-resolution: the channel gets a new size, and is destroyed and made again. */
static void test_raw_follows_the_channel(void)
{
    rss_hal_ctx_t *hal = raw_setup();
    infinity6c_state_t *st = hal->platform;
    rss_fs_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.width = 32;
    cfg.height = 18;
    CHECK(hal_fs_set_channel_attr(hal, 1, &cfg) == RSS_OK, "a new size");
    CHECK(hal_fs_set_frame_depth(hal, 1, 1) == RSS_OK, "open");
    CHECK(g_raw.param[3].scl_output_size.width == 32, "port still at %u",
          g_raw.param[3].scl_output_size.width);
    st->pipeline_refs = 2;
    CHECK(hal_fs_destroy_channel(hal, 1) == RSS_OK, "destroy");
    CHECK(g_raw.enabled == 0 && g_raw.fds_open == 0 && st->raw.depth == 0,
          "the raw port outlived its channel");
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
    test_raw_takes_and_returns_a_port();
    test_raw_frame_is_mi_s_own_when_packed();
    test_raw_frame_with_padded_rows_is_packed();
    test_raw_failures_leave_nothing_taken();
    test_raw_goes_to_one_channel();
    test_raw_follows_the_channel();

    if (failures) {
        printf("test_fs_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_fs_i6c: ok\n");
    return 0;
}

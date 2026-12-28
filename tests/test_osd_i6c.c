/*
 * Host-side test of infinity6c/hal_osd.c: the OSD pixel-format probe, and which
 * scaler ports a privacy cover is on.
 *
 * Same construction as test_isp_i6c.c and test_fs_i6c.c: the real translation
 * unit is included rather than copied, and MI is stubbed through the function
 * pointers in infinity6c_state_t.
 *
 * The probe tries ARGB4444, then ARGB1555, and RSS_I6C_OSD_PIXFMT narrows it to
 * one of the two.
 */

#define PLATFORM_INFINITY6C 1
#define HAL_MODULE_VIDEO 1

#include "infinity6c/hal_osd.c"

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

/* ================================================================
 * THE REGION DRIVER
 * ================================================================ */

/* The formats MI_RGN_Create accepts; the formats it was asked for, in order. */
static bool g_accept_4444;
static bool g_accept_1555;
static int g_created[4];
static int g_n_created;
static int g_n_destroyed;

static int rgn_create(uint16_t soc_id, uint32_t handle, mi3_rgn_attr_t *attr)
{
    (void)soc_id;
    (void)handle;
    if (g_n_created < (int)(sizeof(g_created) / sizeof(g_created[0])))
        g_created[g_n_created] = (int)attr->pixel_fmt;
    g_n_created++;
    if (attr->pixel_fmt == MI3_RGN_PIXEL_FORMAT_ARGB4444 && g_accept_4444)
        return 0;
    if (attr->pixel_fmt == MI3_RGN_PIXEL_FORMAT_ARGB1555 && g_accept_1555)
        return 0;
    return -1;
}

static int rgn_destroy(uint16_t soc_id, uint32_t handle)
{
    (void)soc_id;
    (void)handle;
    g_n_destroyed++;
    return 0;
}

/* A fresh state per case; env names RSS_I6C_OSD_PIXFMT's value, NULL unsets it. */
static infinity6c_state_t *state(bool accept_4444, bool accept_1555, const char *env)
{
    static infinity6c_state_t st;

    memset(&st, 0, sizeof(st));
    st.rgn.create = rgn_create;
    st.rgn.destroy = rgn_destroy;

    g_accept_4444 = accept_4444;
    g_accept_1555 = accept_1555;
    g_n_created = 0;
    g_n_destroyed = 0;
    g_log_len = 0;
    g_log[0] = '\0';

    unsetenv("RSS_OSD_PIXFMT");
    if (env)
        setenv("RSS_I6C_OSD_PIXFMT", env, 1);
    else
        unsetenv("RSS_I6C_OSD_PIXFMT");
    return &st;
}

/* ================================================================
 * CASES
 * ================================================================ */

/* Unset: the first format the driver takes, ARGB4444, after one probe. */
static void test_unset_takes_the_first_accepted(void)
{
    infinity6c_state_t *st = state(true, true, NULL);

    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "probe failed:\n%s", g_log);
    CHECK(st->rgn_fmt_known, "format not recorded");
    CHECK(st->rgn_fmt == MI3_RGN_PIXEL_FORMAT_ARGB4444, "format %d, want ARGB4444",
          (int)st->rgn_fmt);
    CHECK(g_n_created == 1 && g_n_destroyed == 1, "%d creates, %d destroys, want 1 and 1",
          g_n_created, g_n_destroyed);
    CHECK(!strstr(g_log, "OSD_PIXFMT"), "unset names the variable:\n%s", g_log);
}

/* Unset, ARGB4444 refused: the probe goes on to ARGB1555. */
static void test_unset_falls_through_to_1555(void)
{
    infinity6c_state_t *st = state(false, true, NULL);

    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "probe failed:\n%s", g_log);
    CHECK(st->rgn_fmt == MI3_RGN_PIXEL_FORMAT_ARGB1555, "format %d, want ARGB1555",
          (int)st->rgn_fmt);
    CHECK(g_n_created == 2, "%d creates, want 2", g_n_created);
}

/* RSS_I6C_OSD_PIXFMT=ARGB1555: ARGB4444 is never tried, though the driver takes it. */
static void test_variable_narrows_the_probe(void)
{
    infinity6c_state_t *st = state(true, true, "ARGB1555");

    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "probe failed:\n%s", g_log);
    CHECK(st->rgn_fmt == MI3_RGN_PIXEL_FORMAT_ARGB1555, "format %d, want ARGB1555",
          (int)st->rgn_fmt);
    CHECK(g_n_created == 1 && g_created[0] == (int)MI3_RGN_PIXEL_FORMAT_ARGB1555,
          "%d creates, the first %d; want one, ARGB1555", g_n_created, g_created[0]);
    CHECK(strstr(g_log, "using ARGB1555 (RSS_I6C_OSD_PIXFMT)") != NULL, "no INFO line:\n%s", g_log);
}

/* The name before RSS_I6C_ is not read: the probe picks as if unset. */
static void test_old_name_is_not_read(void)
{
    infinity6c_state_t *st = state(true, true, NULL);

    setenv("RSS_OSD_PIXFMT", "ARGB1555", 1);
    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "probe failed:\n%s", g_log);
    unsetenv("RSS_OSD_PIXFMT");
    CHECK(st->rgn_fmt == MI3_RGN_PIXEL_FORMAT_ARGB4444, "format %d, want ARGB4444",
          (int)st->rgn_fmt);
}

/* A value that is neither format: no region created, NOTSUP, the error names both. */
static void test_unknown_value_is_refused(void)
{
    infinity6c_state_t *st = state(true, true, "ARGB8888");

    CHECK(i6c_osd_probe_pixfmt(st) == RSS_ERR_NOTSUP, "probe did not refuse");
    CHECK(!st->rgn_fmt_known, "format recorded");
    CHECK(g_n_created == 0, "%d creates, want 0", g_n_created);
    CHECK(strstr(g_log, "RSS_I6C_OSD_PIXFMT=ARGB8888 matched no probeable format") != NULL &&
              strstr(g_log, "(ARGB4444 or ARGB1555)") != NULL,
          "error line:\n%s", g_log);
}

/* Once known, the format is not probed again. */
static void test_probed_once(void)
{
    infinity6c_state_t *st = state(true, true, NULL);

    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "first probe failed");
    CHECK(i6c_osd_probe_pixfmt(st) == RSS_OK, "second probe failed");
    CHECK(g_n_created == 1, "%d creates, want 1", g_n_created);
}

/* ================================================================
 * COVERS AND SNAPSHOT PORTS
 *
 * The layout rvd builds from two video streams with a snapshot each: chn 0 rings
 * off SCL port 0, chn 1 cascades off chn 0, and the JPEG channels 2 and 3 hold
 * SCL ports 1 and 2. A picture is covered when a shown cover is on the port it
 * comes from, so what is modelled is the driver's side: which region is on which
 * port, and how.
 * ================================================================ */

#define MAIN_W 3840
#define MAIN_H 2160
#define SUB_W 640
#define SUB_H 360

typedef struct {
    bool on;
    mi3_rgn_chn_param_t chn;
} on_port_t;

static on_port_t g_port[I6C_MAX_CHN][I6C_OSD_REGION_MAX];
static int g_bad_calls;
static int g_refuse_port = -1;
static int g_refuse_attr = -1;

static on_port_t *slot(uint32_t handle, const mi3_chn_port_t *port)
{
    if (port->mod_id != MI3_MODULE_ID_SCL || port->port_id >= I6C_MAX_CHN ||
        handle >= I6C_OSD_REGION_MAX) {
        g_bad_calls++;
        return &g_port[0][0];
    }
    return &g_port[port->port_id][handle];
}

static int rgn_attach(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                      mi3_rgn_chn_param_t *chn)
{
    on_port_t *p = slot(handle, port);

    (void)soc_id;
    if ((int)port->port_id == g_refuse_port)
        return -1;
    if (p->on)
        g_bad_calls++;
    p->on = true;
    p->chn = *chn;
    return 0;
}

static int rgn_detach(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port)
{
    on_port_t *p = slot(handle, port);

    (void)soc_id;
    if (!p->on)
        g_bad_calls++;
    p->on = false;
    return 0;
}

static int rgn_set_display_attr(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                                mi3_rgn_chn_param_t *chn)
{
    on_port_t *p = slot(handle, port);

    (void)soc_id;
    if (!p->on)
        g_bad_calls++;
    if ((int)port->port_id == g_refuse_attr)
        return -1;
    p->chn = *chn;
    return 0;
}

/* A shown full-frame cover is on the port. */
static bool covered(int port)
{
    int i;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++) {
        const on_port_t *p = &g_port[port][i];

        if (p->on && p->chn.show && p->chn.point.x == 0 && p->chn.point.y == 0 &&
            p->chn.cover_chn_port.size.width == 8192 && p->chn.cover_chn_port.size.height == 8192)
            return true;
    }
    return false;
}

static int regions_on(int port)
{
    int i, n = 0;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++)
        n += g_port[port][i].on;
    return n;
}

static rss_hal_ctx_t g_ctx;

static infinity6c_state_t *streams(void)
{
    infinity6c_state_t *st = state(true, true, NULL);
    int i;

    memset(g_port, 0, sizeof(g_port));
    g_bad_calls = 0;
    g_refuse_port = -1;
    g_refuse_attr = -1;
    memset(&g_ctx, 0, sizeof(g_ctx));
    g_ctx.platform = st;

    st->rgn.attach = rgn_attach;
    st->rgn.detach = rgn_detach;
    st->rgn.set_display_attr = rgn_set_display_attr;
    st->rgn_loaded = true;
    st->rgn_inited = true;

    for (i = 0; i < I6C_MAX_CHN; i++) {
        st->osd_src_port[i] = -1;
        st->enc[i].src_port = -1;
    }
    st->osd_src_port[0] = 0;
    st->osd_src_port[1] = 1;
    st->fs[0].configured = true;
    st->fs[0].width = MAIN_W;
    st->fs[0].height = MAIN_H;
    st->fs[1].configured = true;
    st->fs[1].shadow = true;

    st->enc[0].created = true;
    st->enc[0].uses_ring = true;
    st->enc[0].width = MAIN_W;
    st->enc[0].height = MAIN_H;
    st->enc[1].created = true;
    st->enc[1].cascade = true;
    st->enc[1].width = SUB_W;
    st->enc[1].height = SUB_H;
    return st;
}

/* What hal_enc_register_channel does to the OSD side for a JPEG channel. */
static void snapshot_up(infinity6c_state_t *st, int grp)
{
    int chn = 2 + grp;
    int port = 1 + grp;

    st->fs[port].configured = true;
    st->fs[port].snapshot = true;
    st->fs[port].width = st->enc[grp].width;
    st->fs[port].height = st->enc[grp].height;
    i6c_osd_cover_snapshot(st, port, grp);
    st->enc[chn].created = true;
    st->enc[chn].owns_port = true;
    st->enc[chn].src_port = port;
    st->enc[chn].snap_grp = grp;
}

/* i6c_enc_release_own_port's part. */
static void snapshot_down(infinity6c_state_t *st, int grp)
{
    i6c_osd_uncover_snapshot(st, 1 + grp);
    st->fs[1 + grp].snapshot = false;
    memset(&st->enc[2 + grp], 0, sizeof(st->enc[0]));
    st->enc[2 + grp].src_port = -1;
}

/* rvd_osd_init_stream's calls for the privacy cover. */
static int cover_up(int grp, int w, int h)
{
    rss_osd_region_t attr;
    int handle = -1;

    memset(&attr, 0, sizeof(attr));
    attr.type = RSS_OSD_COVER;
    attr.width = w;
    attr.height = h;
    attr.cover_color = 0xFF000000;
    CHECK(hal_osd_create_region(&g_ctx, &handle, &attr) == RSS_OK, "create failed:\n%s", g_log);
    CHECK(hal_osd_register_region(&g_ctx, handle, grp) == RSS_OK, "register failed");
    CHECK(hal_osd_set_region_attr(&g_ctx, handle, &attr) == RSS_OK, "set attr failed");
    CHECK(hal_osd_show_region(&g_ctx, handle, grp, 0, 0) == RSS_OK, "hide failed");
    return handle;
}

static void show(int handle, int grp, int on)
{
    CHECK(hal_osd_show_region(&g_ctx, handle, grp, on, 0) == RSS_OK, "show %d failed", on);
}

static void test_privacy_covers_the_snapshots(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);
    int s = cover_up(1, SUB_W, SUB_H);

    snapshot_up(st, 0);
    snapshot_up(st, 1);
    CHECK(!covered(0) && !covered(1) && !covered(2), "covered with privacy off");

    show(m, 0, 1);
    show(s, 1, 1);
    CHECK(covered(0), "the video port is not covered");
    CHECK(covered(1), "the main's snapshot port is not covered");
    CHECK(covered(2), "the sub's snapshot port is not covered");

    show(m, 0, 0);
    show(s, 1, 0);
    CHECK(!covered(0) && !covered(1) && !covered(2), "still covered with privacy off again");
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

/* On before the snapshot channel exists: covered from the call that makes it. */
static void test_a_snapshot_made_under_privacy_is_covered(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    show(m, 0, 1);
    snapshot_up(st, 0);
    CHECK(covered(1), "the main's snapshot port is not covered");
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

/* The sub's video is the main's, cover and all. So is its snapshot. */
static void test_the_main_cover_reaches_the_subs_snapshot(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    snapshot_up(st, 0);
    snapshot_up(st, 1);
    show(m, 0, 1);
    CHECK(covered(2), "the sub's snapshot shows what its stream does not");
}

/* The sub's cover alone hides the sub's snapshot and leaves the main's. */
static void test_the_sub_cover_leaves_the_main(void)
{
    infinity6c_state_t *st = streams();
    int s;

    cover_up(0, MAIN_W, MAIN_H);
    s = cover_up(1, SUB_W, SUB_H);
    snapshot_up(st, 0);
    snapshot_up(st, 1);
    show(s, 1, 1);
    CHECK(covered(2), "the sub's snapshot port is not covered");
    CHECK(!covered(0) && !covered(1), "the main is covered by the sub's cover");
}

/* A sub with a port of its own instead of the cascade is not under the main's. */
static void test_a_sub_off_the_cascade_keeps_its_own_cover(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    st->enc[1].cascade = false;
    snapshot_up(st, 1);
    show(m, 0, 1);
    CHECK(!covered(2), "the main's cover is on a snapshot its stream does not reach");
}

/* A restart of the main recreates its cover while the sub's snapshot stays up. */
static void test_a_recreated_cover_finds_the_snapshots(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    snapshot_up(st, 0);
    snapshot_up(st, 1);
    snapshot_down(st, 0);
    CHECK(hal_osd_unregister_region(&g_ctx, m, 0) == RSS_OK, "unregister failed");
    CHECK(regions_on(0) + regions_on(1) + regions_on(2) == 0, "a port kept the cover");
    CHECK(hal_osd_destroy_region(&g_ctx, m) == RSS_OK, "destroy failed");
    st->enc[1].cascade = false;
    st->enc[1].cascade_pending = true;

    m = cover_up(0, MAIN_W, MAIN_H);
    show(m, 0, 1);
    snapshot_up(st, 0);
    CHECK(covered(0) && covered(1) && covered(2), "ports covered: %d %d %d, want all", covered(0),
          covered(1), covered(2));
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

/* A released port carries nothing into its next use, and teardown leaves none. */
static void test_nothing_stays_on_a_released_port(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    show(m, 0, 1);
    snapshot_up(st, 0);
    snapshot_down(st, 0);
    CHECK(regions_on(1) == 0, "the released port kept the cover");
    CHECK(covered(0), "the video port lost its cover");
    snapshot_up(st, 0);
    CHECK(covered(1), "the port is not covered the second time");
    hal_osd_destroy_region(&g_ctx, m);
    CHECK(regions_on(0) + regions_on(1) == 0, "a destroyed cover is still on a port");
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

/* A cover smaller than the frame keeps its place at the snapshot's size. */
static void test_a_partial_cover_is_scaled(void)
{
    infinity6c_state_t *st = streams();
    rss_osd_region_t attr;
    mi3_rgn_chn_param_t *c;
    int m;

    snapshot_up(st, 1);
    memset(&attr, 0, sizeof(attr));
    attr.type = RSS_OSD_COVER;
    attr.x = MAIN_W / 2;
    attr.y = MAIN_H / 4;
    attr.width = MAIN_W / 4;
    attr.height = MAIN_H / 2;
    CHECK(hal_osd_create_region(&g_ctx, &m, &attr) == RSS_OK, "create failed");
    CHECK(hal_osd_register_region(&g_ctx, m, 0) == RSS_OK, "register failed");
    c = &g_port[2][m].chn;
    CHECK(c->point.x == SUB_W / 2 && c->point.y == SUB_H / 4, "at %u,%u, want %d,%d",
          (unsigned)c->point.x, (unsigned)c->point.y, SUB_W / 2, SUB_H / 4);
    CHECK(c->cover_chn_port.size.width == 2048 && c->cover_chn_port.size.height == 4096,
          "%ux%u of 8192, want 2048x4096", (unsigned)c->cover_chn_port.size.width,
          (unsigned)c->cover_chn_port.size.height);
}

/* Only the ring's holder carries its cover to the streams that cascade. */
static void test_a_sub_cover_stays_off_another_subs_snapshot(void)
{
    infinity6c_state_t *st = streams();
    int s = cover_up(1, SUB_W, SUB_H);

    st->enc[3] = st->enc[1];
    st->fs[2].width = SUB_W;
    st->fs[2].height = SUB_H;
    i6c_osd_cover_snapshot(st, 2, 3);
    show(s, 1, 1);
    CHECK(regions_on(2) == 0, "a sub's cover is on another sub's snapshot port");
}

/* Snapshots carry no text: only a cover goes on their ports. */
static void test_text_stays_off_the_snapshots(void)
{
    infinity6c_state_t *st = streams();
    rss_osd_region_t attr;
    int before, after;
    int h = -1;

    memset(&attr, 0, sizeof(attr));
    attr.type = RSS_OSD_PIC;
    attr.width = 64;
    attr.height = 32;
    attr.bitmap_fmt = RSS_PIXFMT_BGRA;
    snapshot_up(st, 0);
    CHECK(hal_osd_create_region(&g_ctx, &h, &attr) == RSS_OK, "create failed:\n%s", g_log);
    CHECK(st->osd[h].type == RSS_OSD_PIC, "not a picture region");
    st->osd[h].grp = 0;
    before = regions_on(1);
    i6c_osd_cover_snapshot(st, 1, 0);
    after = regions_on(1);
    CHECK(before == 0 && after == 0, "a text region is on the snapshot port");
}

/* A refused attach is said, and the video keeps its cover. Privacy going on tries again. */
static void test_a_refused_attach_is_logged(void)
{
    infinity6c_state_t *st = streams();
    int m = cover_up(0, MAIN_W, MAIN_H);

    g_refuse_port = 1;
    snapshot_up(st, 0);
    CHECK(hal_osd_show_region(&g_ctx, m, 0, 1, 0) != RSS_OK, "a refused cover reported as shown");
    CHECK(strstr(g_log, "privacy will not cover those snapshots") != NULL, "log:\n%s", g_log);
    CHECK(covered(0), "the video port is not covered");

    g_refuse_port = -1;
    show(m, 0, 1);
    CHECK(covered(1), "one refused attach left the snapshots uncovered for good");

    show(m, 0, 0);
    g_refuse_attr = 1;
    CHECK(hal_osd_show_region(&g_ctx, m, 0, 1, 0) != RSS_OK, "a refused show reported as shown");
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

/* The same for the video's own port. */
static void test_a_refused_video_attach_is_tried_again(void)
{
    infinity6c_state_t *st = streams();
    rss_osd_region_t attr;
    int h = -1;

    (void)st;
    memset(&attr, 0, sizeof(attr));
    attr.type = RSS_OSD_COVER;
    attr.width = MAIN_W;
    attr.height = MAIN_H;
    CHECK(hal_osd_create_region(&g_ctx, &h, &attr) == RSS_OK, "create failed");
    g_refuse_port = 0;
    CHECK(hal_osd_register_region(&g_ctx, h, 0) != RSS_OK || !covered(0), "attached all the same");
    CHECK(hal_osd_show_region(&g_ctx, h, 0, 1, 0) != RSS_OK, "a refused cover reported as shown");
    g_refuse_port = -1;
    show(h, 0, 1);
    CHECK(covered(0), "one refused attach left the video uncovered for good");
    CHECK(g_bad_calls == 0, "%d calls the driver would refuse", g_bad_calls);
}

int main(void)
{
    test_unset_takes_the_first_accepted();
    test_unset_falls_through_to_1555();
    test_variable_narrows_the_probe();
    test_old_name_is_not_read();
    test_unknown_value_is_refused();
    test_probed_once();

    test_privacy_covers_the_snapshots();
    test_a_snapshot_made_under_privacy_is_covered();
    test_the_main_cover_reaches_the_subs_snapshot();
    test_the_sub_cover_leaves_the_main();
    test_a_sub_off_the_cascade_keeps_its_own_cover();
    test_a_recreated_cover_finds_the_snapshots();
    test_nothing_stays_on_a_released_port();
    test_a_partial_cover_is_scaled();
    test_a_sub_cover_stays_off_another_subs_snapshot();
    test_text_stays_off_the_snapshots();
    test_a_refused_attach_is_logged();
    test_a_refused_video_attach_is_tried_again();

    if (failures) {
        printf("test_osd_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_osd_i6c: ok\n");
    return 0;
}

/*
 * Host-side test of the OSD pixel-format probe and of a region's change of size
 * in infinity6c/hal_osd.c.
 *
 * Same construction as test_isp_i6c.c and test_fs_i6c.c: the real translation
 * unit is included rather than copied, and MI is stubbed through the function
 * pointers in infinity6c_state_t. The probe touches only MI_RGN_Create and
 * MI_RGN_Destroy; the cases of a changed size fill in the rest they need.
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
 * A CHANGE OF SIZE
 * ================================================================ */

static int g_attached;
static bool g_refuse_attach;
static int g_bitmaps;
static mi3_rgn_size_t g_bitmap_size;

static int rgn_init(uint16_t soc_id, mi3_rgn_palette_t *palette)
{
    (void)soc_id;
    (void)palette;
    return 0;
}

static int rgn_deinit(uint16_t soc_id)
{
    (void)soc_id;
    return 0;
}

static int rgn_attach(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port,
                      mi3_rgn_chn_param_t *chn)
{
    (void)soc_id;
    (void)handle;
    (void)port;
    (void)chn;
    if (g_refuse_attach)
        return -1;
    g_attached++;
    return 0;
}

static int rgn_detach(uint16_t soc_id, uint32_t handle, mi3_chn_port_t *port)
{
    (void)soc_id;
    (void)handle;
    (void)port;
    g_attached--;
    return 0;
}

static int rgn_set_bitmap(uint16_t soc_id, uint32_t handle, mi3_rgn_bitmap_t *bmp)
{
    (void)soc_id;
    (void)handle;
    g_bitmaps++;
    g_bitmap_size = bmp->size;
    return 0;
}

static int count(const char *what)
{
    int n = 0;

    for (const char *p = g_log; (p = strstr(p, what)); p++)
        n++;
    return n;
}

/* One region of 16x16 on a stream that runs, attached */
static infinity6c_state_t *with_region(rss_hal_ctx_t *ctx, rss_osd_region_t *attr, int *handle)
{
    infinity6c_state_t *st = state(true, true, NULL);

    memset(ctx, 0, sizeof(*ctx));
    ctx->platform = st;
    *attr = (rss_osd_region_t){.type = RSS_OSD_PIC, .width = 16, .height = 16};
    st->rgn_loaded = true;
    st->rgn.init = rgn_init;
    st->rgn.attach = rgn_attach;
    st->rgn.detach = rgn_detach;
    st->rgn.set_bitmap = rgn_set_bitmap;
    g_attached = 0;
    g_refuse_attach = false;
    g_bitmaps = 0;
    st->enc[0].created = true;
    CHECK(hal_osd_create_region(ctx, handle, attr) == RSS_OK, "create failed:\n%s", g_log);
    CHECK(hal_osd_register_region(ctx, *handle, 0) == RSS_OK, "register failed:\n%s", g_log);
    CHECK(g_attached == 1, "%d attached, want 1", g_attached);
    return st;
}

/*
 * MI refuses the new size for a while: the region keeps its handle, which no
 * other one gets. With by_picture the next picture brings it back, as rvd sends
 * a text's size once and then only pictures, else the next call with the size.
 */
static void refused_size(bool by_picture)
{
    static uint8_t pixels[64 * 32 * 4];
    rss_hal_ctx_t ctx;
    rss_osd_region_t attr;
    int handle = -1, other = -1;
    infinity6c_state_t *st = with_region(&ctx, &attr, &handle);

    attr.width = 64;
    attr.height = 32;
    g_accept_4444 = false;
    CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "the refusal is not reported");
    int destroyed = g_n_destroyed;
    CHECK(g_attached == 0, "%d attached, want 0", g_attached);
    for (int i = 0; i < 3; i++) {
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "not reported again");
        CHECK(hal_osd_update_region_data(&ctx, handle, pixels) != RSS_OK, "drew into no region");
    }
    CHECK(g_bitmaps == 0, "%d bitmaps, want 0", g_bitmaps);
    CHECK(g_n_destroyed == destroyed, "destroyed a region MI does not have");
    CHECK(count("64x32") == 1, "logged %d times, want 1:\n%s", count("64x32"), g_log);
    i6c_osd_flush_pending(st, 0);
    CHECK(g_attached == 0, "attached a region MI does not have");

    g_accept_4444 = true;
    CHECK(hal_osd_create_region(&ctx, &other, &attr) == RSS_OK && other != handle,
          "another region got handle %d", other);
    if (!by_picture)
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) == RSS_OK, "not created again:\n%s",
              g_log);
    CHECK(hal_osd_update_region_data(&ctx, handle, pixels) == RSS_OK, "no picture:\n%s", g_log);
    CHECK(g_attached == 1, "%d attached, want 1", g_attached);
    CHECK(g_bitmap_size.width == 64 && g_bitmap_size.height == 32, "bitmap of %ux%u, want 64x32",
          (unsigned)g_bitmap_size.width, (unsigned)g_bitmap_size.height);

    hal_osd_destroy_region(&ctx, handle);
    hal_osd_destroy_region(&ctx, other);
}

static void test_refused_size_keeps_the_handle(void)
{
    refused_size(false);
    refused_size(true);
}

/* The same for a region that MI creates and does not attach */
static void test_refused_attach_is_tried_again(void)
{
    static uint8_t pixels[64 * 32 * 4];

    for (int by_picture = 0; by_picture < 2; by_picture++) {
        rss_hal_ctx_t ctx;
        rss_osd_region_t attr;
        int handle = -1;

        with_region(&ctx, &attr, &handle);
        attr.width = 64;
        attr.height = 32;
        g_refuse_attach = true;
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "not reported");
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "not reported again");
        CHECK(hal_osd_update_region_data(&ctx, handle, pixels) != RSS_OK, "not reported, picture");
        CHECK(count("AttachToChn") == 1, "logged %d times, want 1", count("AttachToChn"));

        int created = g_n_created;
        g_refuse_attach = false;
        if (by_picture)
            CHECK(hal_osd_update_region_data(&ctx, handle, pixels) == RSS_OK, "no picture");
        else
            CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) == RSS_OK, "not attached again");
        CHECK(g_attached == 1, "%d attached, want 1", g_attached);
        CHECK(g_n_created == created, "created twice");
        hal_osd_destroy_region(&ctx, handle);
        CHECK(g_attached == 0, "%d attached at the end", g_attached);
    }
}

/* A second refusal is logged again, and a region MI refused is not destroyed there */
static void test_refused_again_and_ended(void)
{
    static uint8_t pixels[64 * 32 * 4];

    for (int by_release = 0; by_release < 2; by_release++) {
        rss_hal_ctx_t ctx;
        rss_osd_region_t attr;
        int handle = -1;
        infinity6c_state_t *st = with_region(&ctx, &attr, &handle);

        st->rgn.deinit = rgn_deinit;
        attr.width = 64;
        attr.height = 32;
        for (int i = 1; i <= 2; i++) {
            attr.height = 32 / i;
            g_refuse_attach = true;
            CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "attach not reported");
            CHECK(count("AttachToChn") == i, "logged %d times, want %d", count("AttachToChn"), i);
            g_refuse_attach = false;
            CHECK(hal_osd_update_region_data(&ctx, handle, pixels) == RSS_OK, "no picture");
        }

        /* The size stays, the region leaves its group and comes back */
        g_refuse_attach = true;
        hal_osd_unregister_region(&ctx, handle, 0);
        CHECK(hal_osd_register_region(&ctx, handle, 0) != RSS_OK, "attach not reported");
        CHECK(count("AttachToChn") == 3, "logged %d times, want 3", count("AttachToChn"));

        /* MI refuses the create, and then the attach */
        g_accept_4444 = false;
        attr.width = 40;
        hal_osd_set_region_attr(&ctx, handle, &attr);
        g_accept_4444 = true;
        hal_osd_set_region_attr(&ctx, handle, &attr);
        CHECK(count("AttachToChn") == 4, "logged %d times, want 4", count("AttachToChn"));
        g_refuse_attach = false;

        int destroyed = g_n_destroyed;
        g_accept_4444 = false;
        attr.width = 48;
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "create not reported");
        attr.width = 32;
        CHECK(hal_osd_set_region_attr(&ctx, handle, &attr) != RSS_OK, "create not reported");
        CHECK(count("MI_RGN_Create(region") == 3, "logged %d times, want 3",
              count("MI_RGN_Create(region"));
        if (by_release)
            i6c_osd_release_all(st);
        else
            CHECK(hal_osd_destroy_region(&ctx, handle) == RSS_OK, "not destroyed");
        CHECK(g_n_destroyed == destroyed + 1, "%d destroyed, want the one MI had",
              g_n_destroyed - destroyed);
    }
}

/* The regions MI has are destroyed at the end */
static void test_release_all(void)
{
    rss_hal_ctx_t ctx;
    rss_osd_region_t attr;
    int handle = -1;
    infinity6c_state_t *st = with_region(&ctx, &attr, &handle);
    int destroyed = g_n_destroyed;

    st->rgn.deinit = rgn_deinit;
    i6c_osd_release_all(st);
    CHECK(g_n_destroyed == destroyed + 1, "%d destroyed, want 1", g_n_destroyed - destroyed);
    CHECK(g_attached == 0, "%d attached, want 0", g_attached);
}

int main(void)
{
    test_unset_takes_the_first_accepted();
    test_unset_falls_through_to_1555();
    test_variable_narrows_the_probe();
    test_old_name_is_not_read();
    test_unknown_value_is_refused();
    test_probed_once();
    test_refused_size_keeps_the_handle();
    test_refused_attach_is_tried_again();
    test_refused_again_and_ended();
    test_release_all();

    if (failures) {
        printf("test_osd_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_osd_i6c: ok\n");
    return 0;
}

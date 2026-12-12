/*
 * Host-side test of the OSD pixel-format probe in infinity6c/hal_osd.c.
 *
 * Same construction as test_isp_i6c.c and test_fs_i6c.c: the real translation
 * unit is included rather than copied, and MI is stubbed through the function
 * pointers in infinity6c_state_t. Only MI_RGN_Create and MI_RGN_Destroy are
 * filled in; i6c_osd_probe_pixfmt touches nothing else.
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

int main(void)
{
    test_unset_takes_the_first_accepted();
    test_unset_falls_through_to_1555();
    test_variable_narrows_the_probe();
    test_old_name_is_not_read();
    test_unknown_value_is_refused();
    test_probed_once();

    if (failures) {
        printf("test_osd_i6c: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_osd_i6c: ok\n");
    return 0;
}

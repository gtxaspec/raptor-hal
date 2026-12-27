/*
 * test_direct.c -- reading the ISP driver's direct_mode parameter
 */

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "greatest.h"
#include "hal_direct.h"

static char path[64];

static void write_param(const char *text)
{
    snprintf(path, sizeof(path), "/tmp/hal_direct_XXXXXX");
    int fd = mkstemp(path);
    if (fd < 0)
        abort();
    if (write(fd, text, strlen(text)) != (ssize_t)strlen(text))
        abort();
    close(fd);
}

static int read_param(const char *text, int *count)
{
    write_param(text);
    int ret = hal_direct_sensors_from_file(path, count);
    unlink(path);
    return ret;
}

TEST direct_one_sensor(void)
{
    int n = -1;
    ASSERT_EQ(RSS_OK, read_param("1\n", &n));
    ASSERT_EQ(1, n);
    PASS();
}

TEST direct_off(void)
{
    int n = -1;
    ASSERT_EQ(RSS_OK, read_param("0\n", &n));
    ASSERT_EQ(0, n);
    PASS();
}

TEST direct_four_sensors(void)
{
    int n = -1;
    ASSERT_EQ(RSS_OK, read_param("4", &n));
    ASSERT_EQ(4, n);
    PASS();
}

TEST no_parameter_is_unsupported(void)
{
    int n = 7;
    ASSERT_EQ(RSS_ERR_NOTSUP, hal_direct_sensors_from_file("/nonexistent/direct_mode", &n));
    ASSERT_EQ(7, n);
    PASS();
}

TEST garbage_is_an_error(void)
{
    int n = 7;
    ASSERT_EQ(RSS_ERR_IO, read_param("yes\n", &n));
    ASSERT_EQ(7, n);
    PASS();
}

TEST negative_is_an_error(void)
{
    int n = 7;
    ASSERT_EQ(RSS_ERR_IO, read_param("-1\n", &n));
    ASSERT_EQ(7, n);
    PASS();
}

TEST empty_is_an_error(void)
{
    int n = 7;
    ASSERT_EQ(RSS_ERR_IO, read_param("", &n));
    ASSERT_EQ(7, n);
    PASS();
}

TEST bare_newline_is_an_error(void)
{
    int n = 7;
    ASSERT_EQ(RSS_ERR_IO, read_param("\n", &n));
    ASSERT_EQ(7, n);
    PASS();
}

TEST null_count_is_invalid(void)
{
    ASSERT_EQ(RSS_ERR_INVAL, hal_direct_sensors_from_file("/nonexistent/direct_mode", NULL));
    PASS();
}

static int rotation_check(const char *mode, int chn, const rss_fs_config_t *cfg, int degrees)
{
    write_param(mode);
    int ret = hal_direct_check_i2d(path, chn, cfg, degrees);
    unlink(path);
    return ret;
}

TEST i2d_accepts_quarter_turns(void)
{
    const rss_fs_config_t main_cfg = {.width = 2560, .height = 1440, .pixfmt = RSS_PIXFMT_NV12};
    const rss_fs_config_t sub_cfg = {.width = 640, .height = 360, .pixfmt = RSS_PIXFMT_NV12};
    ASSERT_EQ(RSS_OK, rotation_check("0\n", 0, &main_cfg, 270));
    ASSERT_EQ(RSS_OK, rotation_check("0", 1, &sub_cfg, 90));
    PASS();
}

TEST i2d_requires_memory_path(void)
{
    const rss_fs_config_t cfg = {.width = 1920, .height = 1080, .pixfmt = RSS_PIXFMT_NV12};
    ASSERT_EQ(RSS_ERR_NOTSUP, rotation_check("1\n", 0, &cfg, 270));
    ASSERT_EQ(RSS_ERR_NOTSUP, rotation_check("2\n", 1, &cfg, 90));
    ASSERT_EQ(RSS_ERR_IO, rotation_check("unknown\n", 0, &cfg, 270));
    ASSERT_EQ(RSS_ERR_NOTSUP, hal_direct_check_i2d("/nonexistent/direct_mode", 0, &cfg, 90));
    PASS();
}

TEST i2d_rejects_invalid_input(void)
{
    rss_fs_config_t cfg = {.width = 1920, .height = 1080, .pixfmt = RSS_PIXFMT_NV12};
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, NULL, 90));
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", -1, &cfg, 90));
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 2, &cfg, 90));
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 0));
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 180));
    cfg.width = 1918;
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 90));
    cfg.width = 0;
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 90));
    cfg.width = 1920;
    cfg.height = 1078;
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 270));
    cfg.height = 0;
    ASSERT_EQ(RSS_ERR_INVAL, rotation_check("0", 0, &cfg, 270));
    PASS();
}

SUITE(direct_suite)
{
    RUN_TEST(i2d_accepts_quarter_turns);
    RUN_TEST(i2d_requires_memory_path);
    RUN_TEST(i2d_rejects_invalid_input);
    RUN_TEST(direct_one_sensor);
    RUN_TEST(direct_off);
    RUN_TEST(direct_four_sensors);
    RUN_TEST(no_parameter_is_unsupported);
    RUN_TEST(garbage_is_an_error);
    RUN_TEST(negative_is_an_error);
    RUN_TEST(empty_is_an_error);
    RUN_TEST(bare_newline_is_an_error);
    RUN_TEST(null_count_is_invalid);
}

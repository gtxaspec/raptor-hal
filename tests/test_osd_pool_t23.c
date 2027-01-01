/*
 * The T23's ISP OSD pool: a size given before init is kept for hal_init, one
 * given after it goes to libimp, as does one that libimp refuses.
 */
#include "greatest.h"

#include <string.h>

#include "hal_internal.h"

int hal_isp_osd_set_pool_size(void *ctx, int size);

static int imp_calls, imp_size;

int IMP_ISP_Tuning_SetOsdPoolSize(int size)
{
    imp_calls++;
    imp_size = size;
    return size > 0 ? 0 : -1;
}

static rss_hal_ctx_t ctx;

static void reset(bool initialized)
{
    memset(&ctx, 0, sizeof(ctx));
    ctx.initialized = initialized;
    imp_calls = imp_size = 0;
}

TEST before_init_the_size_is_kept_for_init(void)
{
    reset(false);
    ASSERT_EQ(RSS_OK, hal_isp_osd_set_pool_size(&ctx, 1));
    ASSERT_EQ(1, ctx.isp_osd_pool_size);
    ASSERT_EQ(RSS_OK, hal_isp_osd_set_pool_size(&ctx, 4096));
    ASSERT_EQ(4096, ctx.isp_osd_pool_size);
    ASSERT_EQ(0, imp_calls);
    PASS();
}

TEST after_init_it_goes_to_libimp(void)
{
    reset(true);
    ASSERT_EQ(0, hal_isp_osd_set_pool_size(&ctx, 65536));
    ASSERT_EQ(65536, imp_size);
    ASSERT_EQ(0, ctx.isp_osd_pool_size);
    PASS();
}

TEST a_size_libimp_refuses_is_not_kept(void)
{
    reset(false);
    ASSERT_EQ(-1, hal_isp_osd_set_pool_size(&ctx, 0));
    ASSERT_EQ(-1, hal_isp_osd_set_pool_size(&ctx, -1));
    ASSERT_EQ(0, ctx.isp_osd_pool_size);
    PASS();
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv)
{
    GREATEST_MAIN_BEGIN();
    RUN_TEST(before_init_the_size_is_kept_for_init);
    RUN_TEST(after_init_it_goes_to_libimp);
    RUN_TEST(a_size_libimp_refuses_is_not_kept);
    GREATEST_MAIN_END();
}

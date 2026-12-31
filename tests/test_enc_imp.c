/*
 * Host-side test of the live bitrate change in the Ingenic src/hal_encoder.c.
 *
 * enc_set_bitrate takes bit/s on every chip. IMP_Encoder_SetChnBitRate does
 * not: imp_encoder.h gives its unit as "bit/s" on T31, T40 and T41 and as
 * "kbit/s" on T32 and T33, where the modes other than CBR read only the max.
 * Built once per platform that has the call (ENC_FAMILIES in the Makefile),
 * from the real translation unit.
 *
 * Every other vendor entry point aborts (imp_stubs.c).
 */

#define HAL_MODULE_VIDEO 1

#include "hal_encoder.c"

#include "greatest.h"

/* bit/s in one unit of SetChnBitRate, from each chip's imp_encoder.h, and the
 * ceiling that goes with 3000000 bit/s. On T32 and T33 it is the bitrate: a
 * VBR channel created at 3000000 has a maxBitRate of 3000. */
#if defined(PLATFORM_T32) || defined(PLATFORM_T33)
#define SDK_UNIT 1000
#define SDK_MAX 3000
#elif defined(PLATFORM_T31) || defined(PLATFORM_T40) || defined(PLATFORM_T41)
#define SDK_UNIT 1
#define SDK_MAX 4000000
#else
#error "look up the unit of IMP_Encoder_SetChnBitRate in this chip's imp_encoder.h"
#endif

static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
}

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

static int fake_calls, fake_chn, fake_target, fake_max, fake_ret;

int IMP_Encoder_SetChnBitRate(int encChn, int iTargetBitRate, int iMaxBitRate)
{
    fake_calls++;
    fake_chn = encChn;
    fake_target = iTargetBitRate;
    fake_max = iMaxBitRate;
    return fake_ret;
}

static void reset(void *unused)
{
    (void)unused;
    fake_calls = fake_chn = fake_target = fake_max = fake_ret = 0;
}

TEST bitrate_reaches_the_sdk_in_its_own_unit(void)
{
    ASSERT_EQ(0, hal_enc_set_bitrate(NULL, 1, 3000000));
    ASSERT_EQ(1, fake_calls);
    ASSERT_EQ(1, fake_chn);
    ASSERT_EQ_FMT(3000000 / SDK_UNIT, fake_target, "%d");
    ASSERT_EQ_FMT(SDK_MAX, fake_max, "%d");
    PASS();
}

TEST a_refusal_by_the_sdk_is_returned(void)
{
    fake_ret = -1;
    ASSERT_EQ(-1, hal_enc_set_bitrate(NULL, 0, 512000));
    ASSERT_EQ_FMT(512000 / SDK_UNIT, fake_target, "%d");
    PASS();
}

/* raptorctl set-bitrate 0 -2000000: libimp refuses a negative, so it has to
 * get one */
TEST a_negative_stays_negative(void)
{
    fake_ret = -1;
    ASSERT_EQ(-1, hal_enc_set_bitrate(NULL, 0, (uint32_t)-2000000));
    ASSERT_EQ_FMT(-2000000 / SDK_UNIT, fake_target, "%d");
    PASS();
}

SUITE(enc_imp_suite)
{
    SET_SETUP(reset, NULL);
    RUN_TEST(bitrate_reaches_the_sdk_in_its_own_unit);
    RUN_TEST(a_refusal_by_the_sdk_is_returned);
    RUN_TEST(a_negative_stays_negative);
}

GREATEST_MAIN_DEFS();

int main(int argc, char **argv)
{
    GREATEST_MAIN_BEGIN();
    printf("%s\n", TEST_PLATFORM);
    RUN_SUITE(enc_imp_suite);
    GREATEST_MAIN_END();
}

/*
 * test_rc.c -- runtime rate-control switch attributes (hal_rc.c)
 *
 * Built once per SDK family (PLATFORM_T31 in the main suite, T32/T23/T20 in
 * tests_rc_*): the per-mode structs share a union with different layouts, so
 * a switch must read the old mode through its own struct and build the new
 * one from the target's defaults, never reinterpret the old mode's bytes.
 */

#include "greatest.h"
#include "hal_rc.h"

#include <string.h>

#if defined(HAL_NEW_SDK) && !defined(HAL_HYBRID_SDK)

/* The CBR a T31 channel runs after creation (read back with libimp-debug on
 * the bench Z55): -1 deltas, RC options 1, max picture size = target */
static IMPEncoderAttrRcMode cbr_as_created(void)
{
    IMPEncoderAttrRcMode m;

    memset(&m, 0, sizeof(m));
    m.rcMode = IMP_ENC_RC_MODE_CBR;
    m.attrCbr.uTargetBitRate = 3000;
    m.attrCbr.iInitialQP = -1;
    m.attrCbr.iMinQP = 15;
    m.attrCbr.iMaxQP = 51;
    m.attrCbr.iIPDelta = -1;
    m.attrCbr.iPBDelta = -1;
    m.attrCbr.eRcOptions = 1;
    m.attrCbr.uMaxPictureSize = 3000;
    return m;
}

/* What SetDefaultParam hands back for a VBR channel */
static IMPEncoderAttrRcMode vbr_defaults(void)
{
    IMPEncoderAttrRcMode m;

    memset(&m, 0, sizeof(m));
    m.rcMode = IMP_ENC_RC_MODE_VBR;
    m.attrVbr.uTargetBitRate = 2000;
    m.attrVbr.uMaxBitRate = 2666;
    m.attrVbr.iInitialQP = -1;
    m.attrVbr.iMinQP = 20;
    m.attrVbr.iMaxQP = 45;
    m.attrVbr.iIPDelta = -1;
    m.attrVbr.iPBDelta = -1;
    m.attrVbr.uMaxPictureSize = 2000;
    return m;
}

TEST rc_cbr_to_vbr_reads_cbr_through_its_own_struct(void)
{
    IMPEncoderAttrRcMode cur = cbr_as_created(), out = vbr_defaults();

    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_VBR, false, 2000));
    ASSERT_EQ(IMP_ENC_RC_MODE_VBR, out.rcMode);
    /* Read as VBR, CBR's bytes would put max QP 51 in iInitialQP, the -1
     * deltas in iMinQP/iMaxQP and the picture size 3000 in eRcOptions */
    ASSERT_EQ(-1, out.attrVbr.iInitialQP);
    ASSERT_EQ(15, out.attrVbr.iMinQP);
    ASSERT_EQ(51, out.attrVbr.iMaxQP);
    ASSERT_EQ(-1, out.attrVbr.iIPDelta);
    ASSERT_EQ(-1, out.attrVbr.iPBDelta);
    ASSERT_EQ(1, (int)out.attrVbr.eRcOptions);
    ASSERT_EQ(2000, out.attrVbr.uTargetBitRate);
    ASSERT_EQ(2000, out.attrVbr.uMaxPictureSize);
    ASSERT(out.attrVbr.uMaxBitRate >= 2000);
    PASS();
}

TEST rc_unusable_qp_bounds_keep_the_defaults(void)
{
    IMPEncoderAttrRcMode cur = cbr_as_created(), out = vbr_defaults();

    cur.attrCbr.iMinQP = 40;
    cur.attrCbr.iMaxQP = 20;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_VBR, false, 2000));
    ASSERT_EQ(20, out.attrVbr.iMinQP);
    ASSERT_EQ(45, out.attrVbr.iMaxQP);
    PASS();
}

TEST rc_from_fixqp_carries_nothing(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = IMP_ENC_RC_MODE_FIXQP;
    cur.attrFixQp.iInitialQP = 30;
    memset(&out, 0, sizeof(out));
    out.attrCbr.iMinQP = 15;
    out.attrCbr.iMaxQP = 51;
    out.attrCbr.iInitialQP = -1;
    out.attrCbr.iIPDelta = -1;
    out.attrCbr.iPBDelta = -1;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_CBR, false, 1500));
    ASSERT_EQ(15, out.attrCbr.iMinQP);
    ASSERT_EQ(51, out.attrCbr.iMaxQP);
    ASSERT_EQ(-1, out.attrCbr.iIPDelta);
    ASSERT_EQ(1500, out.attrCbr.uTargetBitRate);
    PASS();
}

TEST rc_from_fixqp_gets_the_create_time_qp_bounds(void)
{
    IMPEncoderAttrRcMode cur, out = vbr_defaults();

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = IMP_ENC_RC_MODE_FIXQP;
    cur.attrFixQp.iInitialQP = 30;
    /* SetDefaultParam's own VBR bounds on the bench T31 were 15..48;
     * a VBR channel created by the HAL gets 20..45 */
    out.attrVbr.iMinQP = 15;
    out.attrVbr.iMaxQP = 48;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_VBR, false, 2000));
    ASSERT_EQ(20, out.attrVbr.iMinQP);
    ASSERT_EQ(45, out.attrVbr.iMaxQP);
    PASS();
}

TEST rc_to_fixqp_has_an_initial_qp(void)
{
    IMPEncoderAttrRcMode cur = cbr_as_created(), out;

    memset(&out, 0, sizeof(out));
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_FIXQP, false, 2000));
    ASSERT_EQ(IMP_ENC_RC_MODE_FIXQP, out.rcMode);
    ASSERT_EQ(35, out.attrFixQp.iInitialQP);
    PASS();
}

TEST rc_capped_quality_to_capped_vbr_keeps_psnr(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = IMP_ENC_RC_MODE_CAPPED_QUALITY;
    cur.attrCappedQuality.iMinQP = 22;
    cur.attrCappedQuality.iMaxQP = 44;
    cur.attrCappedQuality.uMaxPSNR = 42;
    memset(&out, 0, sizeof(out));
    out.attrCappedVbr.iInitialQP = -1;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, IMP_ENC_RC_MODE_CAPPED_VBR, false, 1000));
    ASSERT_EQ(22, out.attrCappedVbr.iMinQP);
    ASSERT_EQ(44, out.attrCappedVbr.iMaxQP);
    ASSERT_EQ(42, out.attrCappedVbr.uMaxPSNR);
    ASSERT_EQ(1000, out.attrCappedVbr.uTargetBitRate);
    ASSERT(out.attrCappedVbr.uMaxBitRate >= 1000);
    PASS();
}

SUITE(rc_suite)
{
    RUN_TEST(rc_cbr_to_vbr_reads_cbr_through_its_own_struct);
    RUN_TEST(rc_unusable_qp_bounds_keep_the_defaults);
    RUN_TEST(rc_from_fixqp_carries_nothing);
    RUN_TEST(rc_from_fixqp_gets_the_create_time_qp_bounds);
    RUN_TEST(rc_to_fixqp_has_an_initial_qp);
    RUN_TEST(rc_capped_quality_to_capped_vbr_keeps_psnr);
}

#elif defined(HAL_HYBRID_SDK)

TEST rc_h265_cbr_to_vbr_uses_the_h265_structs(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = ENC_RC_MODE_CBR;
    cur.attrH265Cbr.minQp = 22;
    cur.attrH265Cbr.maxQp = 40;
    cur.attrH265Cbr.outBitRate = 3000;
    memset(&out, 0, sizeof(out));
    out.attrH265Vbr.minQp = 15;
    out.attrH265Vbr.maxQp = 48;
    out.attrH265Vbr.staticTime = 2;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_VBR, true, 2000));
    ASSERT_EQ(ENC_RC_MODE_VBR, out.rcMode);
    ASSERT_EQ(22, (int)out.attrH265Vbr.minQp);
    ASSERT_EQ(40, (int)out.attrH265Vbr.maxQp);
    ASSERT_EQ(2000, (int)out.attrH265Vbr.maxBitRate);
    ASSERT_EQ(2, (int)out.attrH265Vbr.staticTime);
    PASS();
}

TEST rc_h264_cbr_to_cvbr_keeps_the_sdk_defaults(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = ENC_RC_MODE_CBR;
    cur.attrH264Cbr.minQp = 18;
    cur.attrH264Cbr.maxQp = 45;
    memset(&out, 0, sizeof(out));
    out.attrH264CVbr.longStatTime = 60;
    out.attrH264CVbr.shortStatTime = 5;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_CVBR, false, 1500));
    ASSERT_EQ(18, (int)out.attrH264CVbr.minQp);
    ASSERT_EQ(45, (int)out.attrH264CVbr.maxQp);
    ASSERT_EQ(1500, (int)out.attrH264CVbr.maxBitRate);
    ASSERT_EQ(60, (int)out.attrH264CVbr.longStatTime);
    ASSERT_EQ(5, (int)out.attrH264CVbr.shortStatTime);
    PASS();
}

SUITE(rc_suite)
{
    RUN_TEST(rc_h265_cbr_to_vbr_uses_the_h265_structs);
    RUN_TEST(rc_h264_cbr_to_cvbr_keeps_the_sdk_defaults);
}

#elif defined(HAL_OLD_SDK)

static IMPEncoderAttrRcMode old_cbr(void)
{
    IMPEncoderAttrRcMode m;

    memset(&m, 0, sizeof(m));
    m.rcMode = ENC_RC_MODE_CBR;
    m.attrH264Cbr.maxQp = 40;
    m.attrH264Cbr.minQp = 18;
    m.attrH264Cbr.outBitRate = 3000;
    m.attrH264Cbr.frmQPStep = 3;
    m.attrH264Cbr.gopQPStep = 15;
    return m;
}

TEST rc_old_cbr_to_vbr_builds_vbr_from_its_defaults(void)
{
    IMPEncoderAttrRcMode cur = old_cbr(), out;

    memset(&out, 0xa5, sizeof(out));
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_VBR, false, 2000));
    ASSERT_EQ(ENC_RC_MODE_VBR, out.rcMode);
    ASSERT_EQ(40, (int)out.attrH264Vbr.maxQp);
    ASSERT_EQ(18, (int)out.attrH264Vbr.minQp);
    /* As VBR, CBR's bitrate would land in staticTime and its QP steps in
     * maxBitRate and changePos */
    ASSERT_EQ(1, (int)out.attrH264Vbr.staticTime);
    ASSERT_EQ(2000, (int)out.attrH264Vbr.maxBitRate);
    ASSERT_EQ(80, (int)out.attrH264Vbr.changePos);
    ASSERT_EQ(2, (int)out.attrH264Vbr.qualityLvl);
    ASSERT_EQ(3, (int)out.attrH264Vbr.frmQPStep);
    ASSERT_EQ(15, (int)out.attrH264Vbr.gopQPStep);
    /* Fields the create path leaves zero stay zero (CBR's frmQPStep sits
     * where VBR keeps iBiasLvl) */
    ASSERT_EQ(0, (int)out.attrH264Vbr.iBiasLvl);
    ASSERT_EQ(false, out.attrH264Vbr.gopRelation);
    PASS();
}

TEST rc_old_vbr_to_cbr(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = ENC_RC_MODE_VBR;
    cur.attrH264Vbr.maxQp = 42;
    cur.attrH264Vbr.minQp = 20;
    cur.attrH264Vbr.staticTime = 1;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_CBR, false, 1200));
    ASSERT_EQ(1200, (int)out.attrH264Cbr.outBitRate);
    ASSERT_EQ(42, (int)out.attrH264Cbr.maxQp);
    ASSERT_EQ(20, (int)out.attrH264Cbr.minQp);
    ASSERT_EQ(3, (int)out.attrH264Cbr.frmQPStep);
    PASS();
}

TEST rc_old_fixqp(void)
{
    IMPEncoderAttrRcMode cur = old_cbr(), out;

    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_FIXQP, false, 2000));
    ASSERT_EQ(35, (int)out.attrH264FixQp.qp);
    PASS();
}

#if defined(PLATFORM_T21) || defined(PLATFORM_T23) || defined(PLATFORM_T30)
TEST rc_old_h265_cbr_to_smart_uses_the_h265_structs(void)
{
    IMPEncoderAttrRcMode cur, out;

    memset(&cur, 0, sizeof(cur));
    cur.rcMode = ENC_RC_MODE_CBR;
    cur.attrH265Cbr.maxQp = 44;
    cur.attrH265Cbr.minQp = 21;
    cur.attrH265Cbr.outBitRate = 2500;
    ASSERT_EQ(0, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_SMART, true, 2500));
    ASSERT_EQ(44, (int)out.attrH265Smart.maxQp);
    ASSERT_EQ(21, (int)out.attrH265Smart.minQp);
    ASSERT_EQ(2500, (int)out.attrH265Smart.maxBitRate);
    ASSERT_EQ(1, (int)out.attrH265Smart.staticTime);
    PASS();
}
#else
TEST rc_old_no_h265_is_refused(void)
{
    IMPEncoderAttrRcMode cur = old_cbr(), out;

    ASSERT_EQ(-1, hal_rc_switch_attrs(&out, &cur, ENC_RC_MODE_VBR, true, 2000));
    PASS();
}
#endif

SUITE(rc_suite)
{
    RUN_TEST(rc_old_cbr_to_vbr_builds_vbr_from_its_defaults);
    RUN_TEST(rc_old_vbr_to_cbr);
    RUN_TEST(rc_old_fixqp);
#if defined(PLATFORM_T21) || defined(PLATFORM_T23) || defined(PLATFORM_T30)
    RUN_TEST(rc_old_h265_cbr_to_smart_uses_the_h265_structs);
#else
    RUN_TEST(rc_old_no_h265_is_refused);
#endif
}

#endif

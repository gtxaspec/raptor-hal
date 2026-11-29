/*
 * hal_rc.c -- rate-control attributes for a runtime mode switch (see hal_rc.h)
 */

#include "hal_rc.h"

#include <string.h>

/* QP bounds read through the current mode's own struct; -1 = none to carry */
typedef struct {
    int min_qp;
    int max_qp;
} rc_qp_t;

static rc_qp_t rc_qp(long min_qp, long max_qp)
{
    rc_qp_t q = {-1, -1};

    if (min_qp >= 0 && max_qp <= 51 && min_qp <= max_qp) {
        q.min_qp = (int)min_qp;
        q.max_qp = (int)max_qp;
    }
    return q;
}

#if defined(HAL_NEW_SDK) && !defined(HAL_HYBRID_SDK)

/* T31/T40/T41: one codec-agnostic union */
typedef struct {
    bool valid;
    int16_t min_qp, max_qp, ip_delta, pb_delta;
    IMPEncoderRcOptions options;
    uint16_t max_psnr;
} rc_carry_t;

#define RC_READ(s)                                                                                 \
    do {                                                                                           \
        rc_qp_t q = rc_qp((s).iMinQP, (s).iMaxQP);                                                 \
        c.valid = true;                                                                            \
        c.min_qp = (int16_t)q.min_qp;                                                              \
        c.max_qp = (int16_t)q.max_qp;                                                              \
        c.ip_delta = (s).iIPDelta;                                                                 \
        c.pb_delta = (s).iPBDelta;                                                                 \
        c.options = (s).eRcOptions;                                                                \
    } while (0)

static rc_carry_t rc_read(const IMPEncoderAttrRcMode *cur)
{
    rc_carry_t c = {0};

    switch (cur->rcMode) {
    case IMP_ENC_RC_MODE_CBR:
        RC_READ(cur->attrCbr);
        break;
    case IMP_ENC_RC_MODE_VBR:
        RC_READ(cur->attrVbr);
        break;
    case IMP_ENC_RC_MODE_CAPPED_VBR:
        RC_READ(cur->attrCappedVbr);
        c.max_psnr = cur->attrCappedVbr.uMaxPSNR;
        break;
    case IMP_ENC_RC_MODE_CAPPED_QUALITY:
        RC_READ(cur->attrCappedQuality);
        c.max_psnr = cur->attrCappedQuality.uMaxPSNR;
        break;
    default:
        break;
    }
    return c;
}

/* With no QP bounds to carry (leaving FIXQP, or unusable ones), the target gets
 * the bounds hal_enc_create_channel_new gives that mode, not SetDefaultParam's */
#define RC_APPLY(s, br, dmin, dmax)                                                                \
    do {                                                                                           \
        (s).uTargetBitRate = (br);                                                                 \
        (s).uMaxPictureSize = (br);                                                                \
        (s).iMinQP = (c.valid && c.min_qp >= 0) ? c.min_qp : (dmin);                               \
        (s).iMaxQP = (c.valid && c.min_qp >= 0) ? c.max_qp : (dmax);                               \
        if (c.valid) {                                                                             \
            (s).iIPDelta = c.ip_delta;                                                             \
            (s).iPBDelta = c.pb_delta;                                                             \
            (s).eRcOptions = c.options;                                                            \
        }                                                                                          \
    } while (0)

#define RC_APPLY_MAX(s, br)                                                                        \
    do {                                                                                           \
        RC_APPLY(s, br, 20, 45);                                                                   \
        if ((s).uMaxBitRate < (br))                                                                \
            (s).uMaxBitRate = (br) * 4 / 3;                                                        \
    } while (0)

int hal_rc_switch_attrs(IMPEncoderAttrRcMode *out, const IMPEncoderAttrRcMode *cur,
                        IMPEncoderRcMode target, bool h265, uint32_t br)
{
    rc_carry_t c = rc_read(cur);

    (void)h265;
    out->rcMode = target;
    switch (target) {
    case IMP_ENC_RC_MODE_FIXQP:
        if (out->attrFixQp.iInitialQP < 1)
            out->attrFixQp.iInitialQP = 35;
        break;
    case IMP_ENC_RC_MODE_CBR:
        RC_APPLY(out->attrCbr, br, 15, 51);
        break;
    case IMP_ENC_RC_MODE_VBR:
        RC_APPLY_MAX(out->attrVbr, br);
        break;
    case IMP_ENC_RC_MODE_CAPPED_VBR:
        RC_APPLY_MAX(out->attrCappedVbr, br);
        if (c.max_psnr)
            out->attrCappedVbr.uMaxPSNR = c.max_psnr;
        break;
    case IMP_ENC_RC_MODE_CAPPED_QUALITY:
        RC_APPLY_MAX(out->attrCappedQuality, br);
        if (c.max_psnr)
            out->attrCappedQuality.uMaxPSNR = c.max_psnr;
        break;
    default:
        return -1;
    }
    return 0;
}

#elif defined(HAL_HYBRID_SDK)

/* T32/T33: per-codec H264/H265 structs, defaults from SetDefaultParam */
#define RC_QP_OF(s) rc_qp((long)(s).minQp, (long)(s).maxQp)

static rc_qp_t rc_read(const IMPEncoderAttrRcMode *cur, bool h265)
{
    rc_qp_t none = {-1, -1};

    switch (cur->rcMode) {
    case ENC_RC_MODE_CBR:
        return h265 ? RC_QP_OF(cur->attrH265Cbr) : RC_QP_OF(cur->attrH264Cbr);
    case ENC_RC_MODE_VBR:
        return h265 ? RC_QP_OF(cur->attrH265Vbr) : RC_QP_OF(cur->attrH264Vbr);
    case ENC_RC_MODE_SMART:
        return h265 ? RC_QP_OF(cur->attrH265Smart) : RC_QP_OF(cur->attrH264Smart);
    case ENC_RC_MODE_CVBR:
        return h265 ? RC_QP_OF(cur->attrH265CVbr) : RC_QP_OF(cur->attrH264CVbr);
    case ENC_RC_MODE_AVBR:
        return h265 ? RC_QP_OF(cur->attrH265AVbr) : RC_QP_OF(cur->attrH264AVbr);
    default:
        return none;
    }
}

#define RC_SET(s, rate_field, br)                                                                  \
    do {                                                                                           \
        (s).rate_field = (br);                                                                     \
        if (q.min_qp >= 0) {                                                                       \
            (s).minQp = (uint32_t)q.min_qp;                                                        \
            (s).maxQp = (uint32_t)q.max_qp;                                                        \
        }                                                                                          \
    } while (0)

int hal_rc_switch_attrs(IMPEncoderAttrRcMode *out, const IMPEncoderAttrRcMode *cur,
                        IMPEncoderRcMode target, bool h265, uint32_t br)
{
    rc_qp_t q = rc_read(cur, h265);

    out->rcMode = target;
    switch (target) {
    case ENC_RC_MODE_FIXQP:
        if (h265 ? out->attrH265FixQp.IQp == 0 : out->attrH264FixQp.IQp == 0) {
            if (h265)
                out->attrH265FixQp.IQp = 35;
            else
                out->attrH264FixQp.IQp = 35;
        }
        break;
    case ENC_RC_MODE_CBR:
        if (h265)
            RC_SET(out->attrH265Cbr, outBitRate, br);
        else
            RC_SET(out->attrH264Cbr, outBitRate, br);
        break;
    case ENC_RC_MODE_VBR:
        if (h265)
            RC_SET(out->attrH265Vbr, maxBitRate, br);
        else
            RC_SET(out->attrH264Vbr, maxBitRate, br);
        break;
    case ENC_RC_MODE_SMART:
        if (h265)
            RC_SET(out->attrH265Smart, maxBitRate, br);
        else
            RC_SET(out->attrH264Smart, maxBitRate, br);
        break;
    case ENC_RC_MODE_CVBR:
        if (h265)
            RC_SET(out->attrH265CVbr, maxBitRate, br);
        else
            RC_SET(out->attrH264CVbr, maxBitRate, br);
        break;
    case ENC_RC_MODE_AVBR:
        if (h265)
            RC_SET(out->attrH265AVbr, maxBitRate, br);
        else
            RC_SET(out->attrH264AVbr, maxBitRate, br);
        break;
    default:
        return -1;
    }
    return 0;
}

#elif defined(HAL_OLD_SDK)

/* T10-T30: no SetDefaultParam; the create-time defaults are spelled out
 * (hal_enc_create_channel_old). H.265 exists on T21/T23/T30 only. */
#if defined(PLATFORM_T21) || defined(PLATFORM_T23) || defined(PLATFORM_T30)
#define RC_HAS_H265 1
#else
#define RC_HAS_H265 0
#endif

#define RC_QP_OF(s) rc_qp((long)(s).minQp, (long)(s).maxQp)

static rc_qp_t rc_read(const IMPEncoderAttrRcMode *cur, bool h265)
{
    rc_qp_t none = {-1, -1};

#if RC_HAS_H265
    if (h265) {
        switch (cur->rcMode) {
        case ENC_RC_MODE_CBR:
            return RC_QP_OF(cur->attrH265Cbr);
        case ENC_RC_MODE_VBR:
            return RC_QP_OF(cur->attrH265Vbr);
        case ENC_RC_MODE_SMART:
            return RC_QP_OF(cur->attrH265Smart);
        default:
            return none;
        }
    }
#else
    (void)h265;
#endif
    switch (cur->rcMode) {
    case ENC_RC_MODE_CBR:
        return RC_QP_OF(cur->attrH264Cbr);
    case ENC_RC_MODE_VBR:
        return RC_QP_OF(cur->attrH264Vbr);
    case ENC_RC_MODE_SMART:
        return RC_QP_OF(cur->attrH264Smart);
    default:
        return none;
    }
}

/* VBR and SMART share their create-time defaults */
#define RC_VBR_DEFAULTS(s, br)                                                                     \
    do {                                                                                           \
        (s).maxBitRate = (br);                                                                     \
        (s).maxQp = q.min_qp >= 0 ? (uint32_t)q.max_qp : 45;                                       \
        (s).minQp = q.min_qp >= 0 ? (uint32_t)q.min_qp : 15;                                       \
        (s).staticTime = 1;                                                                        \
        (s).changePos = 80;                                                                        \
        (s).qualityLvl = 2;                                                                        \
        (s).frmQPStep = 3;                                                                         \
        (s).gopQPStep = 15;                                                                        \
    } while (0)

#define RC_CBR_DEFAULTS(s, br)                                                                     \
    do {                                                                                           \
        (s).outBitRate = (br);                                                                     \
        (s).maxQp = q.min_qp >= 0 ? (uint32_t)q.max_qp : 45;                                       \
        (s).minQp = q.min_qp >= 0 ? (uint32_t)q.min_qp : 15;                                       \
        (s).frmQPStep = 3;                                                                         \
        (s).gopQPStep = 15;                                                                        \
    } while (0)

int hal_rc_switch_attrs(IMPEncoderAttrRcMode *out, const IMPEncoderAttrRcMode *cur,
                        IMPEncoderRcMode target, bool h265, uint32_t br)
{
    rc_qp_t q = rc_read(cur, h265);

    memset(out, 0, sizeof(*out));
    out->rcMode = target;
#if RC_HAS_H265
    if (h265) {
        switch (target) {
        case ENC_RC_MODE_FIXQP:
            out->attrH265FixQp.qp = 35;
            return 0;
        case ENC_RC_MODE_CBR:
            RC_CBR_DEFAULTS(out->attrH265Cbr, br);
            return 0;
        case ENC_RC_MODE_VBR:
            RC_VBR_DEFAULTS(out->attrH265Vbr, br);
            return 0;
        case ENC_RC_MODE_SMART:
            RC_VBR_DEFAULTS(out->attrH265Smart, br);
            return 0;
        default:
            return -1;
        }
    }
#else
    if (h265)
        return -1;
#endif
    switch (target) {
    case ENC_RC_MODE_FIXQP:
        out->attrH264FixQp.qp = 35;
        return 0;
    case ENC_RC_MODE_CBR:
        RC_CBR_DEFAULTS(out->attrH264Cbr, br);
        return 0;
    case ENC_RC_MODE_VBR:
        RC_VBR_DEFAULTS(out->attrH264Vbr, br);
        return 0;
    case ENC_RC_MODE_SMART:
        RC_VBR_DEFAULTS(out->attrH264Smart, br);
        return 0;
    default:
        return -1;
    }
}

#endif

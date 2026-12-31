/*
 * Link-time stand-ins for the Ingenic vendor entry points.
 *
 * test_isp_imp.c builds the real src/hal_isp.c on the host for every Ingenic
 * platform (ISP_FAMILIES in the Makefile), which between them reference 148
 * IMP_* symbols that live in libimp on the camera and nowhere here. This file
 * defines the union so every build links. test_enc_imp.c does the same with
 * src/hal_encoder.c on ENC_FAMILIES; its symbols are the second list below.
 *
 * Every one of them aborts. That is the point: nothing in test_isp_imp.c should
 * ever reach the SDK by accident -- the tests drive the argument checks and the
 * capability table, both of which answer before any vendor call -- so a stub
 * being entered means a test is exercising something it cannot actually verify,
 * and a silent `return 0` would let it pass vacuously. When a test does need a
 * real fake, replace that one stub with it.
 *
 * The one exception is a test that sets imp_stub_let_through: it is claiming
 * that a call arrives at the SDK, and then each stub counts the arrival in
 * imp_stub_arrivals and returns 0 instead of aborting. A test clears it again
 * before it asks anything else.
 *
 * Declared (void) deliberately: this translation unit does not include the
 * vendor headers, so the prototypes cannot be honoured and do not need to be.
 * C has no name mangling, the linker only matches the name, and every caller
 * a test lets through takes an int back.
 *
 * Regenerate after adding a vendor call, for each PLATFORM:VERSION in the
 * Makefile's ISP_FAMILIES:
 *
 *   gcc -c -DPLATFORM_T31 -DHAL_MODULE_VIDEO -Iinclude -Isrc \
 *       -Iingenic-headers/T31/1.1.6/en -Iingenic-headers/T31/1.1.6/en/imp \
 *       -o /tmp/hi.o src/hal_isp.c
 *   nm -u /tmp/hi.o | awk '{print $2}' | grep ^IMP_
 *
 * the list is the union of all of them, LC_ALL=C sort -u. For the second list,
 * the same with src/hal_encoder.c and ENC_FAMILIES, less SetChnBitRate, which
 * test_enc_imp.c fakes.
 *
 * A stale list fails the link by name, which is the loud failure it should be.
 *
 * One symbol is deliberately absent: IMP_ISP_Tuning_SetBrightness, which
 * test_isp_imp.c defines itself as a recording fake, because proving that a legal
 * value still reaches the SDK needs a call that arrives rather than aborts.
 * Anything else the suite grows a need for comes out of this list the same way.
 */

#include <stdio.h>
#include <stdlib.h>

int imp_stub_let_through;
int imp_stub_arrivals;

static int reached(const char *name)
{
    if (imp_stub_let_through) {
        imp_stub_arrivals++;
        return 0;
    }
    fprintf(stderr, "FAIL: a test reached the vendor SDK (%s)\n", name);
    abort();
}

#define STUB(sym)                                                                                  \
    int sym(void);                                                                                 \
    int sym(void)                                                                                  \
    {                                                                                              \
        return reached(#sym);                                                                      \
    }

STUB(IMP_ISP_GetDefaultBinPath)
STUB(IMP_ISP_GetFrameDrop)
STUB(IMP_ISP_GetSensorRegister)
STUB(IMP_ISP_MultiCamera_Tuning_GetTotalGain)
STUB(IMP_ISP_MultiCamera_Tuning_SetAeComp)
STUB(IMP_ISP_MultiCamera_Tuning_SetAeFreeze)
STUB(IMP_ISP_MultiCamera_Tuning_SetAntiFlickerAttr)
STUB(IMP_ISP_MultiCamera_Tuning_SetBcshHue)
STUB(IMP_ISP_MultiCamera_Tuning_SetBrightness)
STUB(IMP_ISP_MultiCamera_Tuning_SetContrast)
STUB(IMP_ISP_MultiCamera_Tuning_SetHVFLIP)
STUB(IMP_ISP_MultiCamera_Tuning_SetISPCustomMode)
STUB(IMP_ISP_MultiCamera_Tuning_SetISPRunningMode)
STUB(IMP_ISP_MultiCamera_Tuning_SetMaxAgain)
STUB(IMP_ISP_MultiCamera_Tuning_SetMaxDgain)
STUB(IMP_ISP_MultiCamera_Tuning_SetSaturation)
STUB(IMP_ISP_MultiCamera_Tuning_SetSensorFPS)
STUB(IMP_ISP_MultiCamera_Tuning_SetSharpness)
STUB(IMP_ISP_MultiCamera_Tuning_SetSinterStrength)
STUB(IMP_ISP_MultiCamera_Tuning_SetTemperStrength)
STUB(IMP_ISP_SetDefaultBinPath)
STUB(IMP_ISP_SetFrameDrop)
STUB(IMP_ISP_SetSensorRegister)
STUB(IMP_ISP_Tuning_AE_GetROI)
STUB(IMP_ISP_Tuning_AE_SetROI)
STUB(IMP_ISP_Tuning_Awb_GetRgbCoefft)
STUB(IMP_ISP_Tuning_Awb_SetRgbCoefft)
STUB(IMP_ISP_Tuning_DisableMovestate)
STUB(IMP_ISP_Tuning_EnableDRC)
STUB(IMP_ISP_Tuning_EnableDefog)
STUB(IMP_ISP_Tuning_EnableMovestate)
STUB(IMP_ISP_Tuning_GetAE_IT_MAX)
STUB(IMP_ISP_Tuning_GetAFMetrices)
STUB(IMP_ISP_Tuning_GetAWBCt)
STUB(IMP_ISP_Tuning_GetAeAttr)
STUB(IMP_ISP_Tuning_GetAeComp)
STUB(IMP_ISP_Tuning_GetAeExprInfo)
STUB(IMP_ISP_Tuning_GetAeHist)
STUB(IMP_ISP_Tuning_GetAeHist_Origin)
STUB(IMP_ISP_Tuning_GetAeLuma)
STUB(IMP_ISP_Tuning_GetAeMin)
STUB(IMP_ISP_Tuning_GetAeState)
STUB(IMP_ISP_Tuning_GetAeStatistics)
STUB(IMP_ISP_Tuning_GetAeTargetList)
STUB(IMP_ISP_Tuning_GetAeWeight)
STUB(IMP_ISP_Tuning_GetAeZone)
STUB(IMP_ISP_Tuning_GetAfHist)
STUB(IMP_ISP_Tuning_GetAfWeight)
STUB(IMP_ISP_Tuning_GetAfZone)
STUB(IMP_ISP_Tuning_GetAntiFlickerAttr)
STUB(IMP_ISP_Tuning_GetAwbAttr)
STUB(IMP_ISP_Tuning_GetAwbClust)
STUB(IMP_ISP_Tuning_GetAwbCtTrend)
STUB(IMP_ISP_Tuning_GetAwbGlobalStatistics)
STUB(IMP_ISP_Tuning_GetAwbHist)
STUB(IMP_ISP_Tuning_GetAwbStatistics)
STUB(IMP_ISP_Tuning_GetAwbWeight)
STUB(IMP_ISP_Tuning_GetAwbZone)
STUB(IMP_ISP_Tuning_GetBacklightComp)
STUB(IMP_ISP_Tuning_GetBcshHue)
STUB(IMP_ISP_Tuning_GetBlcAttr)
STUB(IMP_ISP_Tuning_GetBrightness)
STUB(IMP_ISP_Tuning_GetCCMAttr)
STUB(IMP_ISP_Tuning_GetContrast)
STUB(IMP_ISP_Tuning_GetCsc_Attr)
STUB(IMP_ISP_Tuning_GetDPC_Strength)
STUB(IMP_ISP_Tuning_GetDRC_Strength)
STUB(IMP_ISP_Tuning_GetDefog_Strength)
STUB(IMP_ISP_Tuning_GetEVAttr)
STUB(IMP_ISP_Tuning_GetExpr)
STUB(IMP_ISP_Tuning_GetFrontCrop)
STUB(IMP_ISP_Tuning_GetGamma)
STUB(IMP_ISP_Tuning_GetGammaAttr)
STUB(IMP_ISP_Tuning_GetHVFLIP)
STUB(IMP_ISP_Tuning_GetHVFlip)
STUB(IMP_ISP_Tuning_GetHiLightDepress)
STUB(IMP_ISP_Tuning_GetISPCustomMode)
STUB(IMP_ISP_Tuning_GetISPHflip)
STUB(IMP_ISP_Tuning_GetISPRunningMode)
STUB(IMP_ISP_Tuning_GetISPVflip)
STUB(IMP_ISP_Tuning_GetMask)
STUB(IMP_ISP_Tuning_GetMaxAgain)
STUB(IMP_ISP_Tuning_GetMaxDgain)
STUB(IMP_ISP_Tuning_GetModuleControl)
STUB(IMP_ISP_Tuning_GetSaturation)
STUB(IMP_ISP_Tuning_GetSensorAttr)
STUB(IMP_ISP_Tuning_GetSensorFPS)
STUB(IMP_ISP_Tuning_GetSharpness)
STUB(IMP_ISP_Tuning_GetTotalGain)
STUB(IMP_ISP_Tuning_GetWB)
STUB(IMP_ISP_Tuning_GetWB_GOL_Statis)
STUB(IMP_ISP_Tuning_GetWB_Statis)
STUB(IMP_ISP_Tuning_GetWdr_OutputMode)
STUB(IMP_ISP_Tuning_SetAeAttr)
STUB(IMP_ISP_Tuning_SetAeComp)
STUB(IMP_ISP_Tuning_SetAeExprInfo)
STUB(IMP_ISP_Tuning_SetAeFreeze)
STUB(IMP_ISP_Tuning_SetAeHist)
STUB(IMP_ISP_Tuning_SetAeMin)
STUB(IMP_ISP_Tuning_SetAeTargetList)
STUB(IMP_ISP_Tuning_SetAeWeight)
STUB(IMP_ISP_Tuning_SetAe_IT_MAX)
STUB(IMP_ISP_Tuning_SetAfHist)
STUB(IMP_ISP_Tuning_SetAfWeight)
STUB(IMP_ISP_Tuning_SetAntiFlickerAttr)
STUB(IMP_ISP_Tuning_SetAutoZoom)
STUB(IMP_ISP_Tuning_SetAwbAttr)
STUB(IMP_ISP_Tuning_SetAwbClust)
STUB(IMP_ISP_Tuning_SetAwbCt)
STUB(IMP_ISP_Tuning_SetAwbCtTrend)
STUB(IMP_ISP_Tuning_SetAwbHist)
STUB(IMP_ISP_Tuning_SetAwbWeight)
STUB(IMP_ISP_Tuning_SetBacklightComp)
STUB(IMP_ISP_Tuning_SetBcshHue)
STUB(IMP_ISP_Tuning_SetCCMAttr)
STUB(IMP_ISP_Tuning_SetContrast)
STUB(IMP_ISP_Tuning_SetCsc_Attr)
STUB(IMP_ISP_Tuning_SetDPC_Strength)
STUB(IMP_ISP_Tuning_SetDRC_Strength)
STUB(IMP_ISP_Tuning_SetDefog_Strength)
STUB(IMP_ISP_Tuning_SetExpr)
STUB(IMP_ISP_Tuning_SetFrontCrop)
STUB(IMP_ISP_Tuning_SetGamma)
STUB(IMP_ISP_Tuning_SetGammaAttr)
STUB(IMP_ISP_Tuning_SetHVFLIP)
STUB(IMP_ISP_Tuning_SetHiLightDepress)
STUB(IMP_ISP_Tuning_SetISPBypass)
STUB(IMP_ISP_Tuning_SetISPCustomMode)
STUB(IMP_ISP_Tuning_SetISPHflip)
STUB(IMP_ISP_Tuning_SetISPRunningMode)
STUB(IMP_ISP_Tuning_SetISPVflip)
STUB(IMP_ISP_Tuning_SetMask)
STUB(IMP_ISP_Tuning_SetMaxAgain)
STUB(IMP_ISP_Tuning_SetMaxDgain)
STUB(IMP_ISP_Tuning_SetModuleControl)
STUB(IMP_ISP_Tuning_SetSaturation)
STUB(IMP_ISP_Tuning_SetScalerLv)
STUB(IMP_ISP_Tuning_SetSensorFPS)
STUB(IMP_ISP_Tuning_SetSharpness)
STUB(IMP_ISP_Tuning_SetSinterStrength)
STUB(IMP_ISP_Tuning_SetTemperStrength)
STUB(IMP_ISP_Tuning_SetVideoDrop)
STUB(IMP_ISP_Tuning_SetWB)
STUB(IMP_ISP_Tuning_SetWdr_OutputMode)
STUB(IMP_ISP_Tuning_WaitFrame)
STUB(IMP_ISP_WDR_ENABLE)
STUB(IMP_ISP_WDR_ENABLE_GET)
STUB(IMP_ISP_WDR_ENABLE_Get)

/* src/hal_encoder.c */
STUB(IMP_Encoder_CreateChn)
STUB(IMP_Encoder_CreateGroup)
STUB(IMP_Encoder_DestroyChn)
STUB(IMP_Encoder_DestroyGroup)
STUB(IMP_Encoder_FlushStream)
STUB(IMP_Encoder_GetChnAttr)
STUB(IMP_Encoder_GetChnAttrRcMode)
STUB(IMP_Encoder_GetChnAveBitrate)
STUB(IMP_Encoder_GetChnCrop)
STUB(IMP_Encoder_GetChnEncType)
STUB(IMP_Encoder_GetChnEvalInfo)
STUB(IMP_Encoder_GetChnFrmRate)
STUB(IMP_Encoder_GetChnGopAttr)
STUB(IMP_Encoder_GetChnROI)
STUB(IMP_Encoder_GetFd)
STUB(IMP_Encoder_GetGDRCfg)
STUB(IMP_Encoder_GetH264TransCfg)
STUB(IMP_Encoder_GetH264Vui)
STUB(IMP_Encoder_GetH265TransCfg)
STUB(IMP_Encoder_GetH265Vui)
STUB(IMP_Encoder_GetJpegQp)
STUB(IMP_Encoder_GetMaxStreamCnt)
STUB(IMP_Encoder_GetPool)
STUB(IMP_Encoder_GetPskipCfg)
STUB(IMP_Encoder_GetQpgMode)
STUB(IMP_Encoder_GetSrdCfg)
STUB(IMP_Encoder_GetStream)
STUB(IMP_Encoder_GetStreamBufSize)
STUB(IMP_Encoder_GetSuperFrameCfg)
STUB(IMP_Encoder_InsertUserData)
STUB(IMP_Encoder_PollingModuleStream)
STUB(IMP_Encoder_PollingStream)
STUB(IMP_Encoder_Query)
STUB(IMP_Encoder_RegisterChn)
STUB(IMP_Encoder_ReleaseStream)
STUB(IMP_Encoder_RequestGDR)
STUB(IMP_Encoder_RequestIDR)
STUB(IMP_Encoder_RequestPskip)
STUB(IMP_Encoder_SetChnAttrRcMode)
STUB(IMP_Encoder_SetChnCrop)
STUB(IMP_Encoder_SetChnEntropyMode)
STUB(IMP_Encoder_SetChnFrmRate)
STUB(IMP_Encoder_SetChnGopAttr)
STUB(IMP_Encoder_SetChnGopLength)
STUB(IMP_Encoder_SetChnMapRoi)
STUB(IMP_Encoder_SetChnMaxPictureSize)
STUB(IMP_Encoder_SetChnQp)
STUB(IMP_Encoder_SetChnQpBounds)
STUB(IMP_Encoder_SetChnQpBoundsPerFrame)
STUB(IMP_Encoder_SetChnQpIPDelta)
STUB(IMP_Encoder_SetChnQpgAI)
STUB(IMP_Encoder_SetChnROI)
STUB(IMP_Encoder_SetChnResizeMode)
STUB(IMP_Encoder_SetDefaultParam)
STUB(IMP_Encoder_SetGDRCfg)
STUB(IMP_Encoder_SetGOPSize)
STUB(IMP_Encoder_SetH264TransCfg)
STUB(IMP_Encoder_SetH264Vui)
STUB(IMP_Encoder_SetH265TransCfg)
STUB(IMP_Encoder_SetH265Vui)
STUB(IMP_Encoder_SetJpegQp)
STUB(IMP_Encoder_SetMaxStreamCnt)
STUB(IMP_Encoder_SetPool)
STUB(IMP_Encoder_SetPskipCfg)
STUB(IMP_Encoder_SetQpgMode)
STUB(IMP_Encoder_SetSrdCfg)
STUB(IMP_Encoder_SetStreamBufSize)
STUB(IMP_Encoder_SetSuperFrameCfg)
STUB(IMP_Encoder_SetbufshareChn)
STUB(IMP_Encoder_StartRecvPic)
STUB(IMP_Encoder_StopRecvPic)
STUB(IMP_Encoder_UnRegisterChn)

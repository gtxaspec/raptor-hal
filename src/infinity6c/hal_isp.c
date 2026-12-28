/*
 * infinity6c/hal_isp.c -- ISP tuning ops, MI 3.0
 *
 * Three unrelated mechanisms live here because raptor presents them as one
 * surface, and knowing which is which is most of understanding this file.
 *
 * The exposure readback ric polls for its day/night decision comes from CUS3A,
 * the running algorithm, through MI_ISP_CUS3A_GetAeStatus / GetAwbStatus -- not
 * the MI_ISP_AE_* query layer, which reports API-set values that stay at their
 * defaults while CUS3A owns 3A.
 *
 * The image knobs go through the tuning API, which is one wrapper shape for
 * every module: a descriptor naming a payload length and an api id, handed to
 * MI_ISP_GENERAL_{Set,Get}IspApiData. So a module here is a name and two numbers
 * in g_iq rather than a typed call, the numbers live in sigmastar-mi-headers
 * (mi3_isp.h), and adding a module is a table row.
 *
 * Orientation and the 3DNR level are neither: they are fields of the ISP
 * channel's parameter block, set with MI_ISP_SetChnParam. That block is written
 * whole, so they are read-modify-written rather than assigned -- and it is only
 * writable while the channel is being created. A running channel refuses it
 * (-1610121208, measured), so these three are start-up settings on this part,
 * which is why they are held in the state for i6c_isp_bringup rather than
 * queued like the tuning values.
 *
 * Each is queried per (device, channel), and the device index carries the SoC id
 * in its high halfword, so I6C_DEV_ID composes it as elsewhere.
 *
 * THE TUNING BINARY OUTRANKS THE CONFIG
 *
 * A value written before the first frame does not survive. The IQ binary loads
 * on that frame and writes over the API store, so an early write succeeds, does
 * not take effect, and reports nothing. rvd applies its whole [image] block
 * during pipeline construction, which is well before any frame, so every one of
 * those calls would be lost.
 *
 * Hence the queue: a knob asked for before st->isp_knobs_live is recorded and
 * applied by i6c_isp_flush_knobs, which i6c_isp_note_frame calls once the 3A arm
 * and the load are done. Entries are not cleared by the flush, because a
 * pipeline rebuilt in the same process reloads the tuning and puts every module
 * back to what the binary says -- so the last value asked for is also what a
 * rebuild has to restore.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "infinity6c_state.h"

/*
 * Every MI_ISP_IQ_*, MI_ISP_AE_* and MI_ISP_AWB_* get/set wrapper has this one shape: device,
 * channel, and a pointer to the module's payload. The table below resolves them
 * by name through i6c_mi_sym.
 */
typedef int (*i6c_isp_cmd_fn)(uint32_t device, uint32_t channel, void *payload);

/*
 * Big enough for every row in g_iq, checked against each row's payload before
 * the buffer is used. Sharpness is what sets it: its module carries sixteen
 * per-ISO copies of a 368-byte parameter block, so the whole payload is 6264
 * bytes and the library copies all of it in both directions.
 *
 * It is a stack buffer and it stays one. The alternative -- a small buffer for
 * the eight scalar rows and a large one only where it is needed -- means two
 * copies of the apply and the fetch, which is a worse thing to own than one and
 * a half pages of stack in a call that runs a handful of times per pipeline.
 * Under the ColorTransEX preset two are live at once (the colour transform's
 * and a curve's), about three pages.
 */
#define I6C_IQ_PAYLOAD_MAX MI3_ISP_SHARPNESS_SIZE

/*
 * The longest strength run a vector row can have, which is sharpness's six.
 * Only the run is held per row, not the payload: what is learned from the
 * tuning is a handful of gains, not the module.
 */
#define I6C_IQ_VECTOR_MAX 6
/*
 * A gain run is one field across MI's sixteen auto entries, so it is longer than
 * any vector run and base[] has to hold whichever is bigger.
 */
#define I6C_IQ_GAINRUN_MAX 16
#define I6C_IQ_RUN_MAX I6C_IQ_GAINRUN_MAX

/*
 * How far ae_comp moves the AE's target, each way, in MI's EV units.
 *
 * Measured on Infinity6E, whose AE takes the same EV units: from a baseline
 * of 41 the scene luma rises to 56 at EV 3, 83 at 9, 105 at 14 and 123 at 20 --
 * and then stops, with EV 25 through 200 all giving exactly luma 123. The clip
 * is a property of the AE's target curve rather than of the scene, and both
 * generations run the same CUS3A algorithm over a curve the tuning binary
 * supplies, so the span is expected to carry. It has not been re-measured here.
 *
 * The floor is the negative of it: MI_ISP_AE_EvCompType_t.s32EV is signed, and
 * with the tuning's baseline at 0 an unsigned range leaves raptor's whole lower
 * half inert.
 */
#define I6C_AE_EV_SPAN 20

static infinity6c_state_t *i6c_state(void *ctx)
{
    rss_hal_ctx_t *c = (rss_hal_ctx_t *)ctx;

    return c ? (infinity6c_state_t *)c->platform : NULL;
}

/*
 * The 3A state at the first successful readback of each, logged once each. It is
 * how the colour path is diagnosed without a board in hand: the white-balance
 * gains say where AWB has settled, and whether they move when the illuminant
 * changes says whether it is adapting at all. Gains are 1024-per-unit; the log
 * prints the raw values so the unit can be checked against the scene.
 *
 * Two latches and not one, which is the whole point of the split. They shared a
 * single flag, set on the first AE success -- and AE answers before AWB has a
 * result to give, every time, because the AE loop converges first. So the flag
 * was always spent on a call where AWB had nothing, and the awb line could never
 * be printed at all. Measured on an SSC377QE: no isp/awb in a whole boot, while
 * the very same gains were being reported to ric all along.
 */
static void i6c_isp_log_ae(const mi3_isp_cus3a_ae_info_t *ae)
{
    HAL_LOG_INFO("isp/ae: shutter=%uus sensorgain=%u ispgain=%u avgY=%u", ae->shutter,
                 ae->sensor_gain, ae->isp_gain, ae->pre_avg_y);
}

static void i6c_isp_log_awb(const mi3_isp_cus3a_awb_info_t *awb)
{
    HAL_LOG_INFO("isp/awb: gains r=%u g=%u b=%u (1024=1x)", awb->cur_r_gain, awb->cur_g_gain,
                 awb->cur_b_gain);
}

int hal_isp_get_exposure(void *ctx, rss_exposure_t *exposure)
{
    infinity6c_state_t *st = i6c_state(ctx);
    static bool ae_logged;
    static bool awb_logged;
    mi3_isp_cus3a_awb_info_t awb;
    mi3_isp_cus3a_ae_info_t ae;
    bool have_awb;
    int ret;

    if (!st || !exposure)
        return RSS_ERR_INVAL;
    if (!st->isp.ae_status)
        return RSS_ERR_NOTSUP;

    memset(exposure, 0, sizeof(*exposure));

    /*
     * Until the first frame CUS3A has not run and a status query returns
     * nothing useful. ric polls through that window once a second, so answer
     * "busy" and say nothing.
     */
    if (!st->iq_load_started)
        return RSS_ERR_BUSY;

    memset(&ae, 0, sizeof(ae));
    ret = st->isp.ae_status(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &ae);
    if (ret) {
        static bool warned;

        if (!warned) {
            HAL_LOG_WARN("isp: MI_ISP_CUS3A_GetAeStatus failed: %d -- "
                         "no exposure readback, ric will hold its current mode",
                         ret);
            warned = true;
        }
        return RSS_ERR_IO;
    }

    exposure->exposure_time = ae.shutter;
    exposure->valid_mask |= RSS_EXPOSURE_VALID_TIME;
    /*
     * Combined analogue and ISP gain, kept in the same 1024-per-unit the parts
     * come in: the product carries the unit twice, so one factor is divided back
     * out.
     */
    exposure->total_gain = (uint32_t)(((uint64_t)ae.sensor_gain * ae.isp_gain) >> 10);
    exposure->valid_mask |= RSS_EXPOSURE_VALID_TOTAL_GAIN;
    /* pre_avg_y comes out of the same status read, so it is as valid as the
     * gain is -- including when the frame really is black. It is 10-bit
     * (AE settles a lit scene at ~410, where Ingenic's 0..255 GetAeLuma
     * settles ~100; MC-A85 bench 2026-10-24), and ae_luma is 0..255, the
     * scale ric's night_luma is set in. */
    exposure->ae_luma = ae.pre_avg_y >> 2;
    exposure->valid_mask |= RSS_EXPOSURE_VALID_AE_LUMA;

    have_awb =
        st->isp.awb_status && st->isp.awb_status(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &awb) == 0;
    if (have_awb) {
        exposure->wb_rgain = (uint16_t)awb.cur_r_gain;
        exposure->wb_bgain = (uint16_t)awb.cur_b_gain;
        exposure->valid_mask |= RSS_EXPOSURE_VALID_WB_RGAIN | RSS_EXPOSURE_VALID_WB_BGAIN;
    }

    if (!ae_logged) {
        ae_logged = true;
        i6c_isp_log_ae(&ae);
    }

    if (have_awb && !awb_logged) {
        awb_logged = true;
        i6c_isp_log_awb(&awb);
    }

    return RSS_OK;
}

/*
 * hal_isp_get_sensor_attr -- the sensor's resolution, for the daemon's stream
 * sizing. Without it the daemon falls back to a config default and the scaler
 * quietly downsamples a full-resolution sensor to it.
 *
 * Once the pipeline is up the selected mode's geometry is the answer. Before
 * that -- which is when the daemon asks, since it sizes the streams before it
 * creates the channels that build the pipeline -- the sensor's native geometry
 * is read from the driver's mode list directly. That list is filled from the
 * driver's static tables at registration, so it is available with no I2C and
 * without enabling the sensor; the largest mode is the native array. The probe
 * only reads and sets a plane-mode flag the real bringup sets again, so it does
 * not disturb the mode the pipeline later selects. If the driver has registered
 * no modes yet it reports "none", and the daemon keeps its config fallback.
 */
int hal_isp_get_sensor_attr(void *ctx, uint32_t *width, uint32_t *height)
{
    infinity6c_state_t *st = i6c_state(ctx);
    uint32_t best_w = 0, best_h = 0;
    unsigned int count = 0, i;

    if (!st || !width || !height)
        return RSS_ERR_INVAL;

    if (st->pipeline_up) {
        *width = st->plane.cap_rect.width;
        *height = st->plane.cap_rect.height;
        return RSS_OK;
    }

    if (!st->snr.set_plane_mode || !st->snr.query_res_count || !st->snr.get_res)
        return RSS_ERR_NOTSUP;

    if (st->snr.set_plane_mode(I6C_DEV_ID(I6C_SNR_PAD), 0) != 0 ||
        st->snr.query_res_count(I6C_DEV_ID(I6C_SNR_PAD), &count) != 0 || !count)
        return RSS_ERR_NOENT;

    for (i = 0; i < count; i++) {
        mi3_snr_res_t res;

        memset(&res, 0, sizeof(res));
        if (st->snr.get_res(I6C_DEV_ID(I6C_SNR_PAD), (unsigned char)i, &res) != 0)
            return RSS_ERR_IO;

        if ((uint32_t)res.crop_rect.width * res.crop_rect.height > best_w * best_h) {
            best_w = res.crop_rect.width;
            best_h = res.crop_rect.height;
        }
    }

    if (!best_w || !best_h)
        return RSS_ERR_NOENT;

    *width = best_w;
    *height = best_h;
    return RSS_OK;
}

/* ================================================================
 * THE TUNING API
 * ================================================================ */

typedef enum {
    IQ_FLAT,    /* the value is the whole payload, at offset 0 */
    IQ_BOOL,    /* bEnable at offset 0 is itself the value */
    IQ_AUTOMAN, /* bEnable, enOpType, stAuto[16], stManual at manual_off */
    IQ_VECTOR,  /* as IQ_AUTOMAN, but the value is a run of `count` fields */
    IQ_GAINRUN  /* the run is one field across stAuto[16]; enOpType stays auto */
} i6c_iq_shape_t;

/* The three shapes that carry enOpType, so that neutral can hand the module back
 * to the tuning rather than pinning it to the tuning's own numbers. IQ_GAINRUN
 * is in the list for the switch and the caps, not for the getter: it never
 * leaves auto, so enOpType cannot be what tells a caller it is in auto. See
 * i6c_iq_get_scalar. */
#define I6C_IQ_HAS_AUTO(p)                                                                         \
    ((p)->shape == IQ_AUTOMAN || (p)->shape == IQ_VECTOR || (p)->shape == IQ_GAINRUN)

typedef struct {
    const char *name; /* for diagnostics only */
    const char *get_sym;
    const char *set_sym;
    uint16_t payload;    /* the wrapper's own declared payload length */
    uint16_t manual_off; /* where the value lives (0 for FLAT and BOOL) */
    uint8_t width;       /* 1, 2 or 4 bytes */
    uint8_t count;       /* elements in the run: 1 for a single-field row */
    /*
     * Bytes between elements of the run. Equal to width where the run is
     * adjacent fields, which is every vector row; for a gain run it is the
     * parameter block, because successive elements are the same field in
     * successive stAuto entries.
     */
    uint16_t stride;
    uint8_t shape;    /* i6c_iq_shape_t */
    int32_t mi_max;   /* MI's maximum for the field */
    int32_t mi_unity; /* the field's neutral: the value that leaves the picture alone */
    int32_t mi_floor; /* MI's minimum: 0 unless the field is signed */
    /*
     * Set for a module whose neutral is not a constant this port can know: the
     * baseline is whatever the tuning binary left in the field, and mi_unity is
     * only the fallback for a board running with no tuning file at all.
     */
    bool unity_from_tuning;

    /* Resolved on first use and cached; the symbol never changes. */
    i6c_isp_cmd_fn fn_get;
    i6c_isp_cmd_fn fn_set;

    /* Asked for before the ISP would keep it; see the file header. */
    int pending;
    bool has_pending;
    bool pending_is_raw;

    /*
     * Armed by each tuning load and cleared by the first fetch after it, which
     * is the one that reads the tuning's own values back out -- before anything
     * of ours has been written over them.
     */
    bool tuning_stale;

    /*
     * The module's bEnable as the tuning binary left it, and whether that has
     * been read yet. Naming a value switches a disabled module on, so this is
     * what auto puts back; without it the tuner's switch would be lost at the
     * first write and unrecoverable short of reloading the tuning.
     */
    bool tuned_on;
    bool tuned_on_valid;

    /*
     * A vector row's baseline: the tuning's own value for each field of the
     * run, which is what raptor's 128 means for that field. Held per row rather
     * than re-read on each write, and that is the whole point -- scaling from
     * the field's current value would compound, so a knob nudged from 128 to
     * 160 four times would end up somewhere quite different from one set to 160
     * once, with no way back short of a tuning reload.
     */
    bool base_valid;
    uint16_t base[I6C_IQ_RUN_MAX];

    /*
     * Which field of the run the getter reports from; chosen with the baseline
     * rather than fixed at 0. See i6c_iq_pick_report_field.
     */
    uint8_t report;

    /*
     * IQ_GAINRUN only: whether raptor has written over the tuning's entries.
     *
     * Every other shape answers "am I in auto?" by reading enOpType. A gain run
     * never touches it -- staying in auto is the whole point -- so the flag is
     * the only thing that can tell a value of raptor's from the tuning's own.
     * Cleared by a tuning load along with tuning_stale, because the load puts
     * the tuner's numbers back underneath us.
     */
    bool overridden;
} i6c_iq_param_t;

enum {
    IQ_SHARPNESS,
    IQ_DEFOG,
    IQ_DEFOG_EN,
    IQ_DRC,
    IQ_GRAY,
    IQ_NR3D,
    IQ_COLORTRANS,
    IQ_COLORTRANS_EX,
    AE_EVCOMP,
    AE_FLICKER,
    IQ_BRIGHTNESS_MOD,
    IQ_CONTRAST_MOD,
    IQ_SATURATION_MOD,
    AE_STRATEGY_EX,
    AWB_ATTR,
    IQ_PARAM_COUNT
};

/*
 * Payload sizes and manual offsets come from sigmastar-mi-headers (mi3_isp.h),
 * where the MI ABI belongs. mi_unity is the field's neutral -- the value that leaves the picture
 * as the tuner left it -- and it is what hal_isp_get_knob_caps publishes as
 * caps->neutral, which is where a client centres a control:
 *
 *   defog/drc        one-sided effect strengths: 0 is no contribution, so 0 is
 *                    the neutral and the midpoint means half on
 *   EV compensation  signed, +/-I6C_AE_EV_SPAN about the tuning's own value
 *
 * The midpoint is only a neutral for a knob with two sides to be between. For a
 * strength whose floor is "off" it is nothing of the sort, and the distinction
 * is the same one imp_knob_caps in src/hal_isp.c draws for highlight_depress
 * and backlight_comp.
 *
 * defog's range is the one number here the vendor does not state:
 * MI_ISP_IQ_DefogParam_t carries a bare MI_U8 u8Strength with no bound comment,
 * where its neighbours in that header are annotated (0 ~ 127, 0 ~ 64, 0 ~ 31).
 * 255 is the type's width, and every value across it round-trips through
 * MI_ISP_IQ_{Set,Get}Defog on an SSC377QE, so nothing narrower is enforced --
 * but it is inference, not documentation.
 *
 * The vector row has no constant to put here at all, which is why it learns its
 * neutral from the tuning; see i6c_iq_apply_vector. What is in mi_unity for it
 * is the fallback for a board with no tuning file, and it is the midpoint of
 * the field because nothing better is knowable without one.
 *
 * BRIGHTNESS, CONTRAST AND SATURATION
 *
 * None of the three is a scalar or vector row. They are composed into the
 * colour transform -- see THE COLOUR TRANSFORM below for why, and for what the
 * rows used to cost -- except on a tuning whose ColorTransEX preset takes the
 * transform out of the path. There they move the MI modules of the same names
 * as curve knobs (THE VENDOR CURVES), through the IQ_*_MOD rows, which exist
 * only to hold those modules' symbols and payloads.
 *
 * Single-instance: the resolved symbols and the
 * pending queue belong to one HAL context, which is what rvd creates. Cleared by
 * i6c_isp_forget_knobs at teardown.
 */
static i6c_iq_param_t g_iq[IQ_PARAM_COUNT] = {
    /*
     * Sharpness, and the reason this file grew a vector shape.
     *
     * MI has no sharpness level on this generation. What it has is six gains --
     * three frequency bands for the undirectional sharpener and three for the
     * directional one, each 0..127 -- and the tuning binary sets all six to a
     * shape that is the tuner's judgement about this sensor. So the knob scales
     * the run and leaves the shape alone, which is the only reading of "more
     * sharpness" that does not throw the tuning away.
     *
     * 63 is the no-tuning fallback and is a midpoint, not a measurement.
     *
     * The knob does not go through this row. Scaling the manual run was not
     * enough, because reaching it costs enOpType and the manual block that
     * swaps in is a much weaker sharpener in fields this run does not reach;
     * the published op scales the same six gains in each auto entry instead
     * (CURVE_SHARPNESS, above hal_isp_set_sharpness, which has the numbers).
     * The row stays for the vector path's own tests and as the module's
     * symbols.
     */
    [IQ_SHARPNESS] = {"sharpness", "MI_ISP_IQ_GetSharpness", "MI_ISP_IQ_SetSharpness",
                      MI3_ISP_SHARPNESS_SIZE,
                      MI3_ISP_SHARPNESS_MANUAL_OFF + MI3_ISP_SHARPNESS_STRENGTH_OFF, 1,
                      MI3_ISP_SHARPNESS_STRENGTH_N, 1, IQ_VECTOR, MI3_ISP_SHARPNESS_STRENGTH_MAX,
                      63, 0, true, NULL, NULL, 0, false, false, false},
    /*
     * Defog is the one module whose Infinity6E counterpart is a bare enable. Here
     * it is a full auto/manual module with a strength byte, so raptor's two ops --
     * a level and a switch -- land on two fields of it.
     *
     * Two rows rather than one, addressing the same module through the same pair of
     * symbols. A row owns one queued value, and one row would mean isp_set_defog
     * and isp_set_defog_strength overwriting each other's request while both are
     * still queued -- which is exactly what rvd does, since its [image] block sets
     * both before the first frame.
     *
     * Neutral is 0: defogging off is what leaves the picture alone, and there is
     * no second side for a midpoint to sit between. See the table header for the
     * 255, which is inferred from the field width rather than stated.
     */
    [IQ_DEFOG] = {"defog", "MI_ISP_IQ_GetDefog", "MI_ISP_IQ_SetDefog", MI3_ISP_DEFOG_SIZE,
                  MI3_ISP_DEFOG_MANUAL_OFF, 1, 1, 1, IQ_AUTOMAN, 255, 0, 0, false, NULL, NULL, 0,
                  false, false, false},
    [IQ_DEFOG_EN] = {"defog enable", "MI_ISP_IQ_GetDefog", "MI_ISP_IQ_SetDefog", MI3_ISP_DEFOG_SIZE,
                     MI3_ISP_IQ_ENABLE_OFF, 4, 1, 4, IQ_BOOL, 1, 0, 0, false, NULL, NULL, 0, false,
                     false, false},
    /*
     * The colour transform, and the preset selector that can take it out of the
     * path. Neither is a knob and neither goes through i6c_iq_apply: the rows
     * exist for their symbols, their payload length and the bounds check in
     * i6c_iq_resolve, so that the composer below can reach the module through
     * the same fetch and store as everything else. Declared IQ_BOOL because
     * bEnable is the only field of either that a row shape can describe; what
     * the composer writes it addresses by offset. See THE COLOUR TRANSFORM.
     */
    [IQ_COLORTRANS] = {"colortrans", "MI_ISP_IQ_GetColorTrans", "MI_ISP_IQ_SetColorTrans",
                       MI3_ISP_CT_SIZE, MI3_ISP_IQ_ENABLE_OFF, 4, 1, 4, IQ_BOOL, 1, 0, 0, false,
                       NULL, NULL, 0, false, false, false},
    [IQ_COLORTRANS_EX] = {"colortrans ex", "MI_ISP_IQ_GetColorTrans_EX",
                          "MI_ISP_IQ_SetColorTrans_EX", MI3_ISP_CT_EX_SIZE, MI3_ISP_IQ_ENABLE_OFF,
                          4, 1, 4, IQ_BOOL, 1, 0, 0, false, NULL, NULL, 0, false, false, false},
    /*
     * DRC -- MI's WDR module, and the level is one byte of it.
     *
     * The field is u8Strength, documented 0 ~ 255 in the maruko header, so what
     * is written here is what MI stores: drc=100 writes Strength 100 and
     * drc=200 writes 200: the knob's number is the hardware's own, so a
     * strength read off a tuning or another tool means the same picture here.
     *
     * Neutral is 0, not the midpoint. WDR strength is one-sided -- 0 is no
     * contribution, and there is nothing below it to be between -- so 128 is
     * half on, not "leave it alone". It was 128 because raptor once published
     * every knob on an abstract 0..255 and spent the centre of it on auto;
     * ec571b7 retired both, and this row kept the number anyway.
     *
     * The enable bit is NOT forced, because a tuner that shipped WDR disabled was saying this
     * sensor does not want it -- Infinity6E's imx307 and imx335 do exactly that. On a disabled
     * module the write lands and does nothing, so i6c_iq_apply_scalar says so rather than leaving
     * it a mystery.
     */
    [IQ_DRC] = {"drc", "MI_ISP_IQ_GetWdr", "MI_ISP_IQ_SetWdr", MI3_ISP_WDR_SIZE,
                MI3_ISP_WDR_MANUAL_OFF + MI3_ISP_WDR_STRENGTH_OFF, 1, 1, 1, IQ_AUTOMAN, 255, 0, 0,
                false, NULL, NULL, 0, false, false, false},
    [IQ_GRAY] = {"gray", "MI_ISP_IQ_GetColorToGray", "MI_ISP_IQ_SetColorToGray", MI3_ISP_GRAY_SIZE,
                 0, 4, 1, 4, IQ_BOOL, 1, 0, 0, false, NULL, NULL, 0, false, false, false},
    /*
     * NR3D -- raptor's temper knob, and the only row that writes into stAuto.
     *
     * u8TfStrY is the temporal denoise strength for luma, and it is the field
     * that means what temper means. SigmaStar's own tuning SOP: 值域 0 ~ 127，
     * 值越大 denoise 强度越强, with a warning that above 64 moving objects
     * smear. isp_api.xml annotates it "64 is x1 gain", so it is a multiplier on
     * the temporal filter with unity in the middle of the usable half.
     *
     * MdGain is the field that ramps with gain and it is *not* this knob. The
     * SOP calls it a motion scale -- 值越大 motion information 越小，NR3D 越强
     * -- so it changes how much of the frame the filter is applied to, not how
     * hard it filters. Both move noise; only one of them is a strength.
     *
     * Published on the full 0..127 even though the vendor advises against the
     * upper half, because the caps say what the field takes and the operator is
     * entitled to the trade. Whether raptor should also warn past 64 is a
     * separate question from what the range is.
     *
     * IQ_GAINRUN, so the value goes into all sixteen stAuto entries and
     * enOpType is never touched. Writing stManual would have been one field
     * instead of sixteen and would have cost the module's whole gain curve: 672
     * of NR3D's 1488 values vary by gain on the shipped imx335 tuning, and its
     * manual entry is unpopulated -- MdGain 0, MdThd 9, the by-Y curves
     * flattened to 64, and a TfLut whose last element is 139 where the SOP says
     * it must be 0 or moving objects ghost.
     *
     * unity_from_tuning, because the neutral is whatever the binary left in the
     * field rather than a constant this port can know. Every 6C tuning to hand
     * ships 63 -- just under the documented 1x -- flat across all sixteen
     * entries, which is what makes one scalar able to stand for the run. The 64
     * here is the fallback for a board with no tuning file, and it is the
     * vendor's 1x rather than a midpoint.
     */
    [IQ_NR3D] = {"temper", "MI_ISP_IQ_GetNr3d", "MI_ISP_IQ_SetNr3d", MI3_ISP_NR3D_SIZE,
                 MI3_ISP_NR3D_AUTO_OFF + MI3_ISP_NR3D_TF_STR_Y_OFF, 1, MI3_ISP_NR3D_AUTO_N,
                 MI3_ISP_NR3D_ENTRY_SIZE, IQ_GAINRUN, 127, 64, 0, true, NULL, NULL, 0, false, false,
                 false},
    /*
     * The only row whose neutral has to be learned and the only one whose MI
     * field is signed. It is IQ_FLAT, so there is no auto mode to hand it back
     * to; what it does is shift the AE's target luma, so a neutral guessed wrong
     * shifts every default image.
     */
    [AE_EVCOMP] = {"ae_comp", "MI_ISP_AE_GetEvComp", "MI_ISP_AE_SetEvComp", MI3_ISP_AE_EV_COMP_SIZE,
                   0, 4, 1, 4, IQ_FLAT, I6C_AE_EV_SPAN, 0, -I6C_AE_EV_SPAN, true, NULL, NULL, 0,
                   false, false, false},
    [AE_FLICKER] = {"antiflicker", "MI_ISP_AE_GetFlicker", "MI_ISP_AE_SetFlicker",
                    MI3_ISP_AE_FLICKER_SIZE, 0, 4, 1, 4, IQ_FLAT, 3, 0, 0, false, NULL, NULL, 0,
                    false, false, false},
    /*
     * The vendor's own Brightness, Contrast and Saturation modules, and the AE
     * strategy and white-balance blocks. Like the colour transform's rows these
     * are never knobs of their own: they hold the symbols and the payload length
     * for the curve writers below (THE VENDOR CURVES), the strategy composer and
     * the white balance, which address their fields by offset.
     */
    [IQ_BRIGHTNESS_MOD] = {"brightness module", "MI_ISP_IQ_GetBrightness",
                           "MI_ISP_IQ_SetBrightness", MI3_ISP_LEVEL_SIZE, MI3_ISP_IQ_ENABLE_OFF, 4,
                           1, 4, IQ_BOOL, 1, 0, 0, false, NULL, NULL, 0, false, false, false},
    [IQ_CONTRAST_MOD] = {"contrast module", "MI_ISP_IQ_GetContrast", "MI_ISP_IQ_SetContrast",
                         MI3_ISP_LEVEL_SIZE, MI3_ISP_IQ_ENABLE_OFF, 4, 1, 4, IQ_BOOL, 1, 0, 0,
                         false, NULL, NULL, 0, false, false, false},
    [IQ_SATURATION_MOD] = {"saturation module", "MI_ISP_IQ_GetSaturation",
                           "MI_ISP_IQ_SetSaturation", MI3_ISP_SATURATION_SIZE,
                           MI3_ISP_IQ_ENABLE_OFF, 4, 1, 4, IQ_BOOL, 1, 0, 0, false, NULL, NULL, 0,
                           false, false, false},
    [AE_STRATEGY_EX] = {"ae strategy", "MI_ISP_AE_GetStrategyEx", "MI_ISP_AE_SetStrategyEx",
                        MI3_ISP_AE_STRATEGY_EX_SIZE, 0, 4, 1, 4, IQ_FLAT, 1, 0, 0, false, NULL,
                        NULL, 0, false, false, false},
    [AWB_ATTR] = {"white balance", "MI_ISP_AWB_GetAttr", "MI_ISP_AWB_SetAttr",
                  MI3_ISP_AWB_ATTR_SIZE, 0, 4, 1, 4, IQ_FLAT, 1, 0, 0, false, NULL, NULL, 0, false,
                  false, false},
};

/* memcpy rather than a cast: the payload is a byte buffer and these offsets
 * carry no alignment guarantee. */
static uint32_t i6c_iq_read(const uint8_t *buf, uint16_t off, uint8_t width)
{
    uint32_t v = 0;

    switch (width) {
    case 1:
        v = buf[off];
        break;
    case 2: {
        uint16_t t;

        memcpy(&t, buf + off, sizeof(t));
        v = t;
        break;
    }
    default: {
        uint32_t t;

        memcpy(&t, buf + off, sizeof(t));
        v = t;
        break;
    }
    }

    return v;
}

/*
 * Read a field back as a number rather than a bit pattern.
 *
 * `signed_field` comes from the row having a negative floor, which on this SoC
 * is ae_comp and nothing else. Its field is four bytes wide so the cast alone
 * would do, but a row is a row: a two-byte signed field added later would
 * otherwise come back as a large positive number and nothing would say why.
 */
static int i6c_iq_sign_extend(uint32_t v, uint8_t width, bool signed_field)
{
    if (!signed_field)
        return (int)v;

    switch (width) {
    case 1:
        return (int8_t)v;
    case 2:
        return (int16_t)v;
    default:
        return (int32_t)v;
    }
}

static void i6c_iq_write(uint8_t *buf, uint16_t off, uint8_t width, uint32_t val)
{
    switch (width) {
    case 1:
        buf[off] = (uint8_t)val;
        break;
    case 2: {
        uint16_t t = (uint16_t)val;

        memcpy(buf + off, &t, sizeof(t));
        break;
    }
    default:
        memcpy(buf + off, &val, sizeof(val));
        break;
    }
}

/* Resolve and cache a module's getter and setter. */
static int i6c_iq_resolve(infinity6c_state_t *st, i6c_iq_param_t *p)
{
    if (p->fn_get && p->fn_set)
        return RSS_OK;

    if (!st->isp.lib)
        return RSS_ERR_NOENT;

    if (p->payload > I6C_IQ_PAYLOAD_MAX) {
        HAL_LOG_ERR("isp: %s payload %u exceeds the %u-byte buffer", p->name, p->payload,
                    I6C_IQ_PAYLOAD_MAX);
        return RSS_ERR_INVAL;
    }

    /*
     * Both bounds, because a row is wrong in two different ways and only one of
     * them is a buffer overrun. A run longer than base[] would overrun the
     * baseline on the way in; a run that reaches past the payload would have the
     * library copy from past the staging buffer on the way out. Checked here, at
     * run time, so a bad row names itself in the log.
     */
    if (p->count > (p->shape == IQ_GAINRUN ? I6C_IQ_GAINRUN_MAX : I6C_IQ_VECTOR_MAX) ||
        (uint32_t)p->manual_off + (uint32_t)(p->count - 1) * p->stride + p->width > p->payload) {
        HAL_LOG_ERR("isp: %s run of %u x %u every %u bytes at %u does not fit its %u-byte payload",
                    p->name, p->count, p->width, p->stride, p->manual_off, p->payload);
        return RSS_ERR_INVAL;
    }

    p->fn_get = (i6c_isp_cmd_fn)i6c_mi_sym("i6c_isp", st->isp.lib, p->get_sym);
    p->fn_set = (i6c_isp_cmd_fn)i6c_mi_sym("i6c_isp", st->isp.lib, p->set_sym);
    if (!p->fn_get || !p->fn_set) {
        p->fn_get = NULL;
        p->fn_set = NULL;
        return RSS_ERR_NOTSUP;
    }

    return RSS_OK;
}

/*
 * Read out of the tuning binary the two things only it can say: where a vector
 * row's bands sit, and whether the module is switched on.
 *
 * Gated on tuning_stale, which each tuning load re-arms and the flush's first
 * fetch clears -- so what it reads is the binary's own state and not one of
 * ours. Without it a baseline is measured from a value we wrote, and the
 * tuner's switch is read back after a write has already turned it on.
 */
/*
 * Which field of a run the getter should read back from.
 *
 * Every field was scaled from the same 0..255, so in principle any of them
 * recovers it. In practice a field whose baseline sits on one of MI's bounds
 * cannot: half the knob maps onto the one value there, and unscaling it reports
 * neutral for everything on that side.
 *
 * That is not hypothetical. The IMX335 tuning on this board leaves the first
 * sharpening gain -- low-frequency undirectional -- at 0 of 127, so reporting
 * from field 0 answered 128 for a knob set to 64, and again for one set to 0.
 * The write was right and every field moved; only the reading was blind.
 *
 * So pick the best-conditioned field: the one furthest from both bounds, which
 * is the one with the most resolution to report with in either direction. Ties
 * go to the earlier field, and a run that is entirely on a bound has no good
 * answer to give -- but a tuning that turned the module off has genuinely made
 * "off" and "as the tuning left it" the same picture, so reporting neutral for
 * both is not wrong there.
 */
static void i6c_iq_pick_report_field(i6c_iq_param_t *p)
{
    int32_t best_room = -1;
    unsigned int i;

    p->report = 0;

    for (i = 0; i < p->count; i++) {
        int32_t base = p->base[i];
        int32_t below = base - p->mi_floor;
        int32_t above = p->mi_max - base;
        int32_t room = below < above ? below : above;

        if (room > best_room) {
            best_room = room;
            p->report = (uint8_t)i;
        }
    }
}

static void i6c_iq_learn_from_tuning(i6c_iq_param_t *p, const uint8_t *buf)
{
    int32_t base;
    unsigned int i;

    if (!p->tuning_stale)
        return;

    /*
     * The switch first, and for every row that has one, because a value written
     * later turns it on and this is the only chance to see what it was. Rows
     * without a { bEnable, enOpType } header have nothing to read here: offset 0
     * is the value itself on a flat row, which is why caps does not read it
     * either.
     */
    if (I6C_IQ_HAS_AUTO(p)) {
        p->tuned_on = i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4) != 0;
        p->tuned_on_valid = true;
    }

    if (!p->unity_from_tuning) {
        p->tuning_stale = false;
        return;
    }

    /*
     * A vector row learns the whole run at once, and all or nothing: one field
     * out of range means the offset or the width is wrong for the module, not
     * that one gain is unusual, so adopting the rest would scale five good
     * fields about a misread sixth and look almost right.
     *
     * All-zero is not out of range and is not rejected. A tuning is entitled to
     * turn a module off, and if it has, then raptor's neutral is off too and
     * everything above it scales up from nothing -- which is the correct
     * reading of a knob whose baseline is zero, not a failure to find one.
     */
    if (p->shape == IQ_VECTOR || p->shape == IQ_GAINRUN) {
        for (i = 0; i < p->count; i++) {
            base = (int32_t)i6c_iq_read(buf, p->manual_off + i * p->stride, p->width);
            if (base > p->mi_max || base < p->mi_floor) {
                HAL_LOG_WARN("isp: %s field %u reads MI %d, outside its %d..%d range -- not "
                             "adopting the tuning's run as the neutral, keeping %d throughout",
                             p->name, i, base, p->mi_floor, p->mi_max, p->mi_unity);
                p->base_valid = false;
                p->report = 0;
                p->tuning_stale = false;
                return;
            }
            p->base[i] = (uint16_t)base;
        }

        p->base_valid = true;
        p->tuning_stale = false;
        /*
         * A load has put the tuner's own entries back underneath us, so a gain
         * run is no longer carrying a value of raptor's. Cleared here rather
         * than at the load, because this is the point at which the new baseline
         * is the thing that was read.
         */
        p->overridden = false;
        i6c_iq_pick_report_field(p);
        HAL_LOG_INFO("isp: %s baseline from the tuning is MI %u..%u over %u fields in %d..%d, "
                     "reporting from field %u (MI %u)",
                     p->name, p->base[0], p->base[p->count - 1], p->count, p->mi_floor, p->mi_max,
                     p->report, p->base[p->report]);
        return;
    }

    /* The cast is the whole of the sign extension, which holds because the one
     * signed field here is four bytes wide. */
    base = (int32_t)i6c_iq_read(buf, p->manual_off, p->width);
    if (base > p->mi_max || base < p->mi_floor) {
        /* Out of range means the offset or width is wrong, and a baseline
         * adopted from a misread field would be invisible afterwards. */
        HAL_LOG_WARN("isp: %s reads MI %d, outside its %d..%d range -- not adopting it as the "
                     "neutral, keeping %d",
                     p->name, base, p->mi_floor, p->mi_max, p->mi_unity);
        p->tuning_stale = false;
        return;
    }

    p->mi_unity = base;
    p->tuning_stale = false;
    HAL_LOG_INFO("isp: %s baseline from the tuning is MI %d in %d..%d", p->name, base, p->mi_floor,
                 p->mi_max);
}

/*
 * What raptor's 128 means for one field of a row.
 *
 * mi_unity for everything that is not a vector, and for a vector whose run
 * could not be learned -- which is a board with no tuning file, or a header
 * drop that moved the module. The midpoint is a poor neutral, but it is a knob
 * that still moves in both directions, which is better than one pinned to a
 * field that was misread.
 */
static int32_t i6c_iq_baseline(const i6c_iq_param_t *p, unsigned int i)
{
    if ((p->shape != IQ_VECTOR && p->shape != IQ_GAINRUN) || !p->base_valid)
        return p->mi_unity;

    return p->base[i];
}

/*
 * Read the module's current payload. Callers modify one field and hand it back to
 * i6c_iq_store, so the tuning we cannot describe is preserved rather than zeroed.
 */
static int i6c_iq_fetch(infinity6c_state_t *st, int idx, uint8_t *buf)
{
    i6c_iq_param_t *p = &g_iq[idx];
    int ret;

    ret = i6c_iq_resolve(st, p);
    if (ret != RSS_OK)
        return ret;

    memset(buf, 0, p->payload);
    ret = p->fn_get(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, buf);
    if (ret) {
        HAL_LOG_WARN("isp: %s (%s) failed: %d", p->name, p->get_sym, ret);
        return RSS_ERR_IO;
    }

    i6c_iq_learn_from_tuning(p, buf);
    return RSS_OK;
}

static int i6c_iq_store(infinity6c_state_t *st, int idx, uint8_t *buf)
{
    i6c_iq_param_t *p = &g_iq[idx];
    int ret;

    (void)st;
    ret = p->fn_set(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, buf);
    if (ret) {
        HAL_LOG_WARN("isp: %s (%s) failed: %d", p->name, p->set_sym, ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * Re-express a value given on one band's scale onto another band's, each about
 * its own tuned baseline.
 *
 * Only the vector rows need this. A scalar knob is now written straight to its
 * field -- the number the operator gave is the number MI gets, which is the
 * whole point of speaking the hardware's units.
 *
 * A vector row has no single field to be, though: sharpness is six band gains
 * and the tuning has already chosen how much high frequency to run relative to
 * low. That shape is the tuner's judgement about this sensor and lens and is
 * not something one knob should rewrite, so the knob names what the *reported*
 * band should become and the rest follow proportionally about their own
 * baselines. Piecewise about the pivot rather than one straight line, so
 * asking for exactly the tuning's own value returns exactly the tuning.
 *
 * The shape does flatten near the ceiling, because the bands run out of
 * headroom at different distances from their baselines and the ceiling is
 * shared. That is inherent in "maximum" meaning maximum.
 */
static int32_t i6c_iq_reband(int val, int32_t from, int32_t to, int32_t floor, int32_t max)
{
    if (val <= floor)
        return floor;
    if (val >= max)
        return max;
    if (val == from)
        return to;

    /*
     * A pivot on one of the bounds needs no special case, and it is worth
     * saying why: reaching either branch means val is strictly between the
     * pivot and that bound, so the span being divided by is at least one. A
     * pivot on the floor cannot reach the lower branch, because everything at
     * or below the floor was clamped and everything equal to the pivot
     * returned; a pivot on the ceiling cannot reach the upper one. Sharpness
     * tunings that ask for full gain put the pivot exactly there.
     */
    if (val < from)
        return floor + (int32_t)(((int64_t)(val - floor) * (to - floor)) / (from - floor));

    return to + (int32_t)(((int64_t)(val - from) * (max - to)) / (max - from));
}

/*
 * Switch a module on because someone named a value for it.
 *
 * A module the tuning turned off takes the write and ignores it, so without
 * this the knob reads back exactly what was asked for and changes nothing on
 * screen -- which is the worse of the two answers. The tuner's switch is not
 * lost by it: auto puts it back, see i6c_iq_restore_switch.
 *
 * Free on this hardware rather than only reversible, which is why it is done
 * silently for the value's sake instead of being left to an explicit enable.
 * Measured on the IMX335 board: every shipped Infinity6C tuning that ships
 * brightness disabled also leaves its auto array flat at unity, so a module
 * switched on and sitting at auto is within noise of a disabled one, and the AE
 * does not react to it at all -- identical exposure and gain across the sweep.
 * The costs only appear where the operator drives the knob away from unity,
 * which is the thing they asked for.
 */
static void i6c_iq_switch_on(const i6c_iq_param_t *p, uint8_t *buf)
{
    if (i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4))
        return;

    HAL_LOG_INFO("isp: %s is disabled in this sensor's tuning and is being switched on so the "
                 "value has an effect; set %s back to auto to hand the switch back",
                 p->name, p->name);
    i6c_iq_write(buf, MI3_ISP_IQ_ENABLE_OFF, 4, 1);
}

/*
 * Hand the module back to the tuning, switch included.
 *
 * Auto means the tuning owns this knob, and the tuning's opinion of a module it
 * disabled is that it should be off. Skipped when the switch was never read --
 * a fetch before the first flush, which cannot have written a value either, so
 * there is nothing to undo.
 */
static void i6c_iq_restore_switch(const i6c_iq_param_t *p, uint8_t *buf)
{
    if (!p->tuned_on_valid)
        return;

    i6c_iq_write(buf, MI3_ISP_IQ_ENABLE_OFF, 4, p->tuned_on ? 1u : 0u);
}

/*
 * Apply a scalar knob, in MI's own units.
 *
 * RSS_ISP_AUTO restores auto and leaves the manual field alone -- see THE
 * TUNING BINARY OUTRANKS THE CONFIG. Any other value is written to the field
 * unchanged; there is no scale in the way any more, so what the operator asked
 * for is what MI is given and what a read gives back.
 *
 * bEnable is never touched here: if the tuning disabled a module, re-enabling
 * it behind the tuner's back is not this layer's call.
 */
static int i6c_iq_apply_scalar(infinity6c_state_t *st, int idx, int val)
{
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int ret;

    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    if (p->shape == IQ_AUTOMAN) {
        if (val == RSS_ISP_AUTO) {
            i6c_iq_write(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4, MI3_ISP_OP_TYPE_AUTO);
            if (idx != IQ_DEFOG)
                i6c_iq_restore_switch(p, buf);
            HAL_LOG_DBG("isp: %s left to the tuning file (auto)", p->name);
            return i6c_iq_store(st, idx, buf);
        }
        /*
         * Leaving auto costs the tuning file's per-gain curve for this
         * module: MI interpolates stAuto[16] across gain, and stManual is
         * one value for all of it. Real rather than hypothetical -- every
         * one of the six shipped Infinity6C tunings varies sharpness and WDR
         * strength across gain. Said once per departure rather than per
         * write, so re-applying the same value does not repeat it.
         */
        if (i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) == MI3_ISP_OP_TYPE_AUTO)
            HAL_LOG_INFO("isp: %s goes manual, so the tuning's per-gain curve for it stops "
                         "being used; set %s back to auto to restore it",
                         p->name, p->name);
        /*
         * Defog is the exception, because its switch is already a knob of its
         * own: IQ_DEFOG_EN addresses the same module's bEnable through the same
         * pair of symbols, so a strength write that switched the module on
         * would quietly countermand an operator who had just turned defog off.
         */
        if (idx != IQ_DEFOG)
            i6c_iq_switch_on(p, buf);
        i6c_iq_write(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4, MI3_ISP_OP_TYPE_MANUAL);
    }

    /* The cast is the two's-complement pattern MI wants for a negative field,
     * and a no-op for every other row. */
    i6c_iq_write(buf, p->manual_off, p->width, (uint32_t)val);

    ret = i6c_iq_store(st, idx, buf);
    if (ret == RSS_OK)
        HAL_LOG_DBG("isp: %s = %d (in %d..%d)", p->name, val, p->mi_floor, p->mi_max);

    return ret;
}

/*
 * Apply a knob to a module that has no single field meaning "how much".
 *
 * Sharpness and spatial denoise are per-band tables here: six sharpening gains
 * across three frequencies and two sharpener kinds, two denoise blend weights.
 * There is no field that means "how much" on its own, and picking one band and
 * calling it sharpness is what this file spent a release declining to do.
 *
 * What there is, in each, is a contiguous run of fields that all mean strength,
 * and a tuning binary that has already chosen a *shape* for them -- how much
 * high frequency relative to low, how much directional relative to
 * undirectional. That shape is the tuner's judgement about this sensor and this
 * lens, and it is not something a single knob has any business rewriting.
 *
 * So the value names what the *reported* band should become, on that band's own
 * scale, and the rest follow proportionally about their own baselines -- see
 * i6c_iq_reband. Asking for the reported band's tuned baseline therefore puts
 * every band back exactly where the tuning had it, the floor turns the module
 * off and the ceiling pins every band at MI's maximum.
 *
 * Scaled from the learned baseline and never from what is in the field now --
 * see base_valid, and i6c_iq_flush_knobs for when a baseline goes stale.
 */
static int i6c_iq_apply_vector(infinity6c_state_t *st, int idx, int val)
{
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int32_t pivot;
    unsigned int i;
    int ret;

    /* Which is also what learns the baseline, on the first fetch after a load. */
    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    if (val == RSS_ISP_AUTO) {
        i6c_iq_write(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4, MI3_ISP_OP_TYPE_AUTO);
        i6c_iq_restore_switch(p, buf);
        HAL_LOG_DBG("isp: %s left to the tuning file (auto)", p->name);
        return i6c_iq_store(st, idx, buf);
    }

    /* As in i6c_iq_apply_scalar: the band shape inside the manual block
     * survives a vector write, but the per-gain curve does not. */
    if (i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) == MI3_ISP_OP_TYPE_AUTO)
        HAL_LOG_INFO("isp: %s goes manual, so the tuning's per-gain curve for it stops being "
                     "used; set %s back to auto to restore it",
                     p->name, p->name);
    i6c_iq_switch_on(p, buf);
    i6c_iq_write(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4, MI3_ISP_OP_TYPE_MANUAL);

    pivot = i6c_iq_baseline(p, p->report);
    for (i = 0; i < p->count; i++) {
        int32_t mi_val = i6c_iq_reband(val, pivot, i6c_iq_baseline(p, i), p->mi_floor, p->mi_max);

        i6c_iq_write(buf, p->manual_off + i * p->stride, p->width, (uint32_t)mi_val);
    }

    ret = i6c_iq_store(st, idx, buf);
    if (ret == RSS_OK)
        HAL_LOG_DBG(
            "isp: %s = %d (%u fields, MI %d..%d in %d..%d)", p->name, val, p->count,
            i6c_iq_reband(val, pivot, i6c_iq_baseline(p, 0), p->mi_floor, p->mi_max),
            i6c_iq_reband(val, pivot, i6c_iq_baseline(p, p->count - 1), p->mi_floor, p->mi_max),
            p->mi_floor, p->mi_max);

    return ret;
}

/*
 * Apply a knob whose run is one field across MI's sixteen gain entries.
 *
 * The difference from every other shape here is what it does not do: enOpType
 * is never written, so the module stays in auto and MI goes on interpolating
 * stAuto by gain. What changes is the value it interpolates *between* -- all
 * sixteen entries get the same number, so the answer is that number at every
 * gain, while every other field in the module keeps the curve the tuner gave it.
 *
 * That is the whole reason the shape exists. NR3D's manual entry would have been
 * one write instead of sixteen, and it would have cost the module: 672 of its
 * 1488 values vary by gain on the shipped imx335 tuning, and the manual entry
 * they would have been replaced by is a block the tuner never filled in.
 *
 * All sixteen or none. A write that missed an entry would leave one gain step
 * running the tuner's value and the rest running raptor's, which reads as a knob
 * that stops working at one exposure and is the least debuggable failure this
 * could have.
 */
static int i6c_iq_apply_gainrun(infinity6c_state_t *st, int idx, int val)
{
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    unsigned int i;
    int ret;

    /* Which is also what learns the baseline, on the first fetch after a load. */
    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    /*
     * Auto is a restore rather than a mode change, because the module was never
     * taken out of auto: the tuning's own sixteen values go back into the
     * entries this knob overwrote. Every other shape can hand a module back by
     * setting enOpType and leaving the manual field stale, and this one cannot
     * -- there is nowhere else the tuning's numbers still are.
     *
     * So without a baseline there is nothing to put back, and saying so beats
     * writing a guess over the entries. A tuning reload is the way out, and it
     * is also what re-arms the baseline.
     */
    if (val == RSS_ISP_AUTO) {
        if (!p->base_valid) {
            HAL_LOG_WARN("isp: %s has no baseline read from the tuning, so there is nothing to "
                         "restore -- reload the tuning file to put its own entries back",
                         p->name);
            return RSS_ERR_NOTSUP;
        }
        for (i = 0; i < p->count; i++)
            i6c_iq_write(buf, p->manual_off + i * p->stride, p->width, p->base[i]);
        i6c_iq_restore_switch(p, buf);
        ret = i6c_iq_store(st, idx, buf);
        if (ret == RSS_OK) {
            p->overridden = false;
            HAL_LOG_DBG("isp: %s left to the tuning file (auto), %u entries restored", p->name,
                        p->count);
        }
        return ret;
    }

    /*
     * A tuning that ships the module in manual is reading stManual, so these
     * entries are not the ones in use and the knob would write and do nothing.
     * Said rather than corrected: forcing auto here would overrule a tuning
     * decision on the strength of a knob nobody has to set.
     */
    if (i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) != MI3_ISP_OP_TYPE_AUTO)
        HAL_LOG_WARN("isp: %s -- this sensor's tuning has the module in manual, so the per-gain "
                     "entries this writes are not the ones the ISP is reading",
                     p->name);

    for (i = 0; i < p->count; i++)
        i6c_iq_write(buf, p->manual_off + i * p->stride, p->width, (uint32_t)val);
    i6c_iq_switch_on(p, buf);

    ret = i6c_iq_store(st, idx, buf);
    if (ret == RSS_OK) {
        p->overridden = true;
        HAL_LOG_DBG("isp: %s = %d across %u gain entries (in %d..%d)", p->name, val, p->count,
                    p->mi_floor, p->mi_max);
    }

    return ret;
}

/*
 * Write a field MI defines as an enum or a flag, with no scaling. The row says
 * where and how wide, so an enable row addresses bEnable as the four-byte enum it
 * is -- writing one byte of it would leave the other three as fetched, which is
 * right until the day the value is not small.
 */
static int i6c_iq_apply_raw(infinity6c_state_t *st, int idx, uint32_t raw)
{
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int ret;

    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    i6c_iq_write(buf, p->manual_off, p->width, raw);

    ret = i6c_iq_store(st, idx, buf);
    if (ret == RSS_OK)
        HAL_LOG_DBG("isp: %s = %u (raw)", p->name, raw);

    return ret;
}

/* The one place a row's shape chooses its apply, so the flush and the direct
 * path cannot disagree about which one a row gets. */
static int i6c_iq_apply(infinity6c_state_t *st, int idx, int val, bool raw)
{
    if (raw)
        return i6c_iq_apply_raw(st, idx, (uint32_t)val);
    if (g_iq[idx].shape == IQ_VECTOR)
        return i6c_iq_apply_vector(st, idx, val);
    if (g_iq[idx].shape == IQ_GAINRUN)
        return i6c_iq_apply_gainrun(st, idx, val);

    return i6c_iq_apply_scalar(st, idx, val);
}

/*
 * Queue-or-apply, split from the apply so the flush can drain the queue without
 * re-entering it, and so "is the ISP keeping writes yet" is asked in one place.
 *
 * The value is recorded whether or not it could be applied now: a tuning reload
 * resets each module to what the binary says, so the last value asked for is what
 * a re-tune has to put back.
 */
static int i6c_iq_set(void *ctx, int idx, int val, bool raw)
{
    infinity6c_state_t *st = i6c_state(ctx);
    i6c_iq_param_t *p = &g_iq[idx];

    if (!st)
        return RSS_ERR_INVAL;

    p->pending = val;
    p->pending_is_raw = raw;
    p->has_pending = true;

    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: %s = %d held until the tuning has loaded", p->name, val);
        return RSS_OK;
    }

    return i6c_iq_apply(st, idx, val, raw);
}

/*
 * The gate for a knob written in MI's units: either the request to hand the
 * module back to the tuning, or a value the field can actually hold.
 *
 * Range-checking here rather than at the caller is what makes the daemon's
 * published caps and the accepted values the same thing by construction --
 * hal_isp_get_knob_caps reports these very fields.
 */
static int i6c_iq_set_scalar(void *ctx, int idx, int val)
{
    i6c_iq_param_t *p = &g_iq[idx];

    if (val == RSS_ISP_AUTO)
        return I6C_IQ_HAS_AUTO(p) ? i6c_iq_set(ctx, idx, val, false) : RSS_ERR_INVAL;

    if (val < p->mi_floor || val > p->mi_max)
        return RSS_ERR_INVAL;

    return i6c_iq_set(ctx, idx, val, false);
}

static int i6c_iq_set_raw(void *ctx, int idx, uint32_t raw)
{
    return i6c_iq_set(ctx, idx, (int)raw, true);
}

/*
 * Read a knob back.
 *
 * The hardware is asked rather than the queue, so what comes back is what the ISP
 * is doing -- except before the first frame, when there is nothing to ask: the
 * module still holds the tuning's value and the queued one is what the operator
 * set, so the queue is the better answer there.
 */
static int i6c_iq_get_scalar(void *ctx, int idx, int *val)
{
    infinity6c_state_t *st = i6c_state(ctx);
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int ret;

    if (!st || !val)
        return RSS_ERR_INVAL;

    if (!st->isp_knobs_live) {
        if (!p->has_pending || p->pending_is_raw)
            return RSS_ERR_BUSY;
        *val = p->pending;
        return RSS_OK;
    }

    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    /*
     * A module in auto is not holding a value of raptor's at all -- the manual
     * field it would report is stale, whatever was there before the module was
     * handed back. So say auto, rather than quoting a number that is not in
     * use. This used to answer with the neutral 128, which was the same claim
     * made in a way the caller could not distinguish from a real setting.
     */
    if (I6C_IQ_HAS_AUTO(p) && p->shape != IQ_GAINRUN &&
        i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) == MI3_ISP_OP_TYPE_AUTO) {
        *val = RSS_ISP_AUTO;
        return RSS_OK;
    }

    /*
     * A gain run is always in auto -- that is the point of the shape -- so
     * enOpType cannot answer this. What distinguishes the two cases is whether
     * raptor has written over the tuning's entries, which only the row knows.
     */
    if (p->shape == IQ_GAINRUN && !p->overridden) {
        *val = RSS_ISP_AUTO;
        return RSS_OK;
    }

    /*
     * One field of the run answers for a vector row, and which one was chosen
     * along with the baseline -- see i6c_iq_pick_report_field. report is 0 for
     * every other shape, which is what lets this be one expression for all of
     * them.
     *
     * Returned as it sits, with nothing to undo: the value written was on this
     * field's own scale, so this is the same number the setter was given. The
     * sign extension is for ae_comp, the one row whose MI field is signed.
     */
    *val = i6c_iq_sign_extend(i6c_iq_read(buf, p->manual_off + p->report * p->stride, p->width),
                              p->width, p->mi_floor < 0);
    return RSS_OK;
}

static int i6c_iq_get_raw(void *ctx, int idx, uint32_t *raw)
{
    infinity6c_state_t *st = i6c_state(ctx);
    i6c_iq_param_t *p = &g_iq[idx];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int ret;

    if (!st || !raw)
        return RSS_ERR_INVAL;

    if (!st->isp_knobs_live) {
        if (!p->has_pending || !p->pending_is_raw)
            return RSS_ERR_BUSY;
        *raw = (uint32_t)p->pending;
        return RSS_OK;
    }

    ret = i6c_iq_fetch(st, idx, buf);
    if (ret != RSS_OK)
        return ret;

    *raw = i6c_iq_read(buf, p->manual_off, p->width);
    return RSS_OK;
}

/* ================================================================
 * THE VENDOR CURVES
 * ================================================================ */

/*
 * A knob that moves a module's own per-gain curve and never leaves auto.
 *
 * Brightness, contrast, saturation and sharpness are all auto/manual modules
 * whose sixteen stAuto entries the tuner filled with a curve: saturation pulled
 * back as gain climbs, sharpening thinned at the highest gains. Manual mode
 * replaces that curve with one value for every gain, which is what the vendor's
 * own application does and what this file declined to do. What a curve knob does
 * instead is move every entry about the tuner's own value for it, so the shape
 * survives and only its level changes -- the IQ_NR3D idea, generalised from one
 * value written everywhere to one change applied to each.
 *
 * Two ways to move an entry, because the fields are two kinds of number:
 *
 *   I6C_CURVE_ADD  a level on a scale with its neutral in the middle, as
 *                  brightness and contrast are (0..100, 50 at rest): the knob's
 *                  distance from its own neutral is added to each entry.
 *   I6C_CURVE_MUL  a strength whose floor is "none", as saturation and the
 *                  sharpening gains are: each entry is scaled by knob/neutral,
 *                  so 0 is none at every gain and the neutral is the tuning.
 *
 * The knob speaks raptor's 0..100 about 50 for all four, the units the colour
 * transform already published for three of them, so a client sees the same
 * range whichever mechanism carries it.
 *
 * Measured on an MC-A85 module (GC8613 tuning, 2026-12-18), writing the
 * sixteen entries by hand, mean luma / luma spread / mean chroma of a still scene:
 *
 *   brightness level 50 -> 80 -> 20     luma 110 -> 150 -> 92
 *   contrast level 50 -> 80 -> 20       spread 61.9 -> 64.8 -> 59.3
 *   saturation x1 -> x1.5 -> x0.5 -> x0 chroma 13.4 -> 20.0 -> 6.4 -> 0.0, luma flat
 */
typedef enum { I6C_CURVE_ADD, I6C_CURVE_MUL } i6c_curve_op_t;

#define I6C_CURVE_KNOB_MAX 100
#define I6C_CURVE_KNOB_UNITY 50
#define I6C_CURVE_ENTRIES 16
#define I6C_CURVE_FIELDS_MAX 6

typedef struct {
    const char *name;
    int row;         /* the g_iq row that holds the symbols and the payload length */
    uint16_t off;    /* the first field of entry 0 */
    uint16_t stride; /* one auto entry */
    uint8_t width;   /* 1 or 4 bytes */
    uint8_t fields;  /* adjacent fields per entry that the knob moves together */
    int32_t max;     /* the field's maximum; every field here floors at 0 */
    uint8_t op;      /* i6c_curve_op_t */
    /*
     * MUL only: hold the shape at the ceiling by capping the gain, rather than
     * clamping each entry. A colour curve tilts if one entry clamps before the
     * rest; a sharpening run tuned to the field's maximum would leave the knob
     * nothing above neutral if the gain were capped, so it clamps per field.
     */
    bool cap_gain;

    /*
     * The tuning's own entries, read at the first fetch after each load: fresh
     * is cleared by the load (i6c_curves_stale) and set by the read.
     */
    bool fresh;
    bool base_valid;
    bool tuned_on;
    bool tuned_manual; /* the tuning ships the module in manual: the entries are not read */
    uint16_t base[I6C_CURVE_ENTRIES * I6C_CURVE_FIELDS_MAX];

    /* Whether the entries now hold a value of ours rather than the tuning's. */
    bool written;
} i6c_curve_t;

enum { CURVE_BRIGHTNESS, CURVE_CONTRAST, CURVE_SATURATION, CURVE_SHARPNESS, CURVE_COUNT };

static i6c_curve_t g_curve[CURVE_COUNT] = {
    [CURVE_BRIGHTNESS] = {"brightness", IQ_BRIGHTNESS_MOD, MI3_ISP_LEVEL_AUTO_OFF,
                          MI3_ISP_LEVEL_ENTRY_SIZE, 4, 1, MI3_ISP_LEVEL_MAX, I6C_CURVE_ADD, false},
    [CURVE_CONTRAST] = {"contrast", IQ_CONTRAST_MOD, MI3_ISP_LEVEL_AUTO_OFF,
                        MI3_ISP_LEVEL_ENTRY_SIZE, 4, 1, MI3_ISP_LEVEL_MAX, I6C_CURVE_ADD, false},
    [CURVE_SATURATION] = {"saturation", IQ_SATURATION_MOD,
                          MI3_ISP_SATURATION_AUTO_OFF + MI3_ISP_SATURATION_ALLSTR_OFF,
                          MI3_ISP_SATURATION_ENTRY_SIZE, 1, 1, MI3_ISP_SATURATION_ALLSTR_MAX,
                          I6C_CURVE_MUL, true},
    /*
     * The six pre-gains (three bands each of the undirectional and the
     * directional sharpener) lead every 368-byte entry, as they lead the manual
     * block. Everything after them -- coring, the edge gain, the motion and
     * state weights -- keeps the tuner's per-gain values, which is the part the
     * manual-mode knob lost.
     */
    [CURVE_SHARPNESS] = {"sharpness", IQ_SHARPNESS,
                         MI3_ISP_SHARPNESS_AUTO_OFF + MI3_ISP_SHARPNESS_STRENGTH_OFF,
                         MI3_ISP_SHARPNESS_ENTRY_SIZE, 1, MI3_ISP_SHARPNESS_STRENGTH_N,
                         MI3_ISP_SHARPNESS_STRENGTH_MAX, I6C_CURVE_MUL, false},
};

static uint16_t i6c_curve_off(const i6c_curve_t *c, unsigned int e, unsigned int f)
{
    return (uint16_t)(c->off + e * c->stride + f * c->width);
}

/* Read the tuning's entries, once per load, before anything of ours is in them. */
static void i6c_curve_learn(i6c_curve_t *c, const uint8_t *buf)
{
    unsigned int e, f;

    if (c->fresh)
        return;
    c->fresh = true;
    c->written = false;
    c->base_valid = false;
    c->tuned_on = i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4) != 0;
    c->tuned_manual = i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) != MI3_ISP_OP_TYPE_AUTO;

    for (e = 0; e < I6C_CURVE_ENTRIES; e++)
        for (f = 0; f < c->fields; f++) {
            uint32_t v = i6c_iq_read(buf, i6c_curve_off(c, e, f), c->width);

            /* Out of range is a layout that no longer matches, not a tuning. */
            if (v > (uint32_t)c->max) {
                HAL_LOG_WARN("isp: %s entry %u field %u reads %u, past its 0..%d -- the "
                             "module's layout does not match; leaving it alone",
                             c->name, e, f, v, c->max);
                return;
            }
            c->base[e * c->fields + f] = (uint16_t)v;
        }
    c->base_valid = true;
    HAL_LOG_DBG("isp: %s curve from the tuning, %u at the lowest gain and %u at the highest",
                c->name, c->base[0], c->base[(I6C_CURVE_ENTRIES - 1) * c->fields]);
}

/* What MUL may scale by before the tallest entry leaves the field, in knob units. */
static int32_t i6c_curve_gain_cap(const i6c_curve_t *c)
{
    int32_t mx = 0;
    unsigned int i;

    for (i = 0; i < (unsigned int)I6C_CURVE_ENTRIES * c->fields; i++)
        if (c->base[i] > mx)
            mx = c->base[i];

    return mx ? (c->max * I6C_CURVE_KNOB_UNITY) / mx : I6C_CURVE_KNOB_MAX;
}

static int32_t i6c_curve_entry(const i6c_curve_t *c, int32_t base, int32_t knob)
{
    int32_t v;

    if (c->op == I6C_CURVE_ADD)
        v = base + ((knob - I6C_CURVE_KNOB_UNITY) * c->max) / I6C_CURVE_KNOB_MAX;
    else
        v = (base * knob + I6C_CURVE_KNOB_UNITY / 2) / I6C_CURVE_KNOB_UNITY;

    if (v < 0)
        return 0;
    if (v > c->max)
        return c->max;
    return v;
}

/*
 * Write a knob into a curve, or hand the curve back to the tuning.
 *
 * RSS_ISP_AUTO puts the tuning's own entries and switch back, and is a no-op
 * when nothing of ours is there: a tuning reload has already put them back, and
 * an untouched module is not ours to write. Any other value switches the module
 * on if the tuning left it off, since a value written into a disabled module
 * reads back and changes nothing.
 *
 * 50 included: on a module the tuning left off, 50 turns on the tuner's own
 * entries, which the picture was not using, so neutral is not "no change"
 * there. A disabled module whose entries are all zero then renders zero at
 * every value of a scaling knob. The GC8613 tuning has all four modules on;
 * the vector rows above have the same rule.
 */
static int i6c_curve_apply(infinity6c_state_t *st, int which, const int *slot)
{
    i6c_curve_t *c = &g_curve[which];
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    unsigned int e, f;
    int knob;
    int ret;

    ret = i6c_iq_fetch(st, c->row, buf);
    if (ret != RSS_OK)
        return ret;
    i6c_curve_learn(c, buf);

    /* The knob is read after the fetch, not before, so a set from another
     * thread that lands while this one fetches is the value written, as in
     * i6c_strat_apply. */
    knob = *slot;

    if (knob == RSS_ISP_AUTO) {
        if (!c->written)
            return RSS_OK;
        if (!c->base_valid)
            return RSS_ERR_NOTSUP;
        for (e = 0; e < I6C_CURVE_ENTRIES; e++)
            for (f = 0; f < c->fields; f++)
                i6c_iq_write(buf, i6c_curve_off(c, e, f), c->width, c->base[e * c->fields + f]);
        i6c_iq_write(buf, MI3_ISP_IQ_ENABLE_OFF, 4, c->tuned_on ? 1u : 0u);
        ret = i6c_iq_store(st, c->row, buf);
        if (ret == RSS_OK) {
            c->written = false;
            HAL_LOG_DBG("isp: %s curve handed back to the tuning", c->name);
        }
        return ret;
    }

    if (!c->base_valid)
        return RSS_ERR_NOTSUP;

    if (c->op == I6C_CURVE_MUL && c->cap_gain) {
        int32_t cap = i6c_curve_gain_cap(c);

        if (knob > cap)
            knob = cap;
    }

    /*
     * A tuning that ships the module in manual is reading stManual, so the
     * entries written here are not the ones in use. Said, not corrected, as
     * for a gain run.
     */
    if (i6c_iq_read(buf, MI3_ISP_IQ_OP_TYPE_OFF, 4) != MI3_ISP_OP_TYPE_AUTO)
        HAL_LOG_WARN("isp: %s -- this tuning has the module in manual, so the per-gain entries "
                     "written here are not the ones the ISP reads",
                     c->name);

    for (e = 0; e < I6C_CURVE_ENTRIES; e++)
        for (f = 0; f < c->fields; f++)
            i6c_iq_write(buf, i6c_curve_off(c, e, f), c->width,
                         (uint32_t)i6c_curve_entry(c, c->base[e * c->fields + f], knob));
    if (!i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4)) {
        HAL_LOG_INFO("isp: %s is disabled in this tuning and is switched on for the value; auto "
                     "hands the switch back",
                     c->name);
        i6c_iq_write(buf, MI3_ISP_IQ_ENABLE_OFF, 4, 1);
    }

    ret = i6c_iq_store(st, c->row, buf);
    if (ret == RSS_OK) {
        c->written = true;
        HAL_LOG_DBG("isp: %s = %d on the tuning's curve (%u -> %d at the lowest gain)", c->name,
                    knob, c->base[0], i6c_curve_entry(c, c->base[0], knob));
    }
    return ret;
}

/* Whether a curve has a tuning to move: its module answered and its layout read. */
static bool i6c_curve_usable(int which)
{
    return g_curve[which].base_valid;
}

/* Arm every curve to re-read its tuning at the next fetch, as a load requires. */
static void i6c_curves_stale(void)
{
    size_t i;

    for (i = 0; i < CURVE_COUNT; i++) {
        g_curve[i].fresh = false;
        g_curve[i].written = false;
    }
}

/*
 * The state of the knobs defined with the image knobs below and applied by the
 * flush above them: sharpness's value, the exposure strategy's two offsets
 * over the tuning's block, and the white balance asked for.
 */
static int g_sharp_val = RSS_ISP_AUTO;

static struct {
    uint8_t tuning[MI3_ISP_AE_STRATEGY_EX_SIZE];
    bool fresh;   /* tuning[] read since the last load */
    bool written; /* the block holds a value of ours */
    int hlc;
    int blc;
} g_strat;

static struct {
    rss_wb_config_t cfg;
    bool set;            /* asked for since start; the flush re-applies it after a reload */
    bool fresh;          /* tuned_mode read since the last load */
    uint32_t tuned_mode; /* the tuning's own AWB mode, which auto hands back */
} g_wb = {{RSS_WB_AUTO, 0, 0, 0}, false, false, 0};

static int i6c_strat_apply(infinity6c_state_t *st);
static int i6c_wb_apply(infinity6c_state_t *st);

/* ================================================================
 * THE COLOUR TRANSFORM
 * ================================================================ */

/*
 * Brightness, contrast and saturation, composed into one 3x3 matrix.
 *
 * WHY NOT MI'S OWN THREE MODULES
 *
 * Because reaching any of them costs the tuning file's per-gain curve for it.
 * MI_ISP_IQ_{Brightness,Contrast,Saturation}Type_t are auto/manual modules and
 * enOpType has exactly two states, so any value but the tuner's own replaces
 * sixteen gain-indexed entries with one constant for the whole gain range. That
 * is not an adjustment, it is a discard, and here it discards something real:
 * saturation's AllStr varies across the entries in all six shipped tunings --
 * 28..40 on gc4653, 28..36 on imx335, 30..45 on imx415 -- which is the tuner
 * pulling colour back as gain climbs so that amplified chroma noise does not
 * come with it. Contrast and brightness carry curves of their own on this
 * sensor. Pinning one value spends exactly that, which is why saturation was
 * withdrawn here rather than published, and why the other two were published
 * on a claim about flat curves that does not hold on IMX335.
 *
 * The colour transform has no such curve to spend. MI_ISP_IQ_ColorTransType_t
 * is bEnable and one manual block, with no enOpType and no stAuto at all: it
 * holds one conversion for every gain because that is what an RGB-to-YUV matrix
 * is. So scaling its rows is a control the tuning does not pay for, and the
 * three MI modules keep running on the tuner's terms underneath -- the knob
 * multiplies what their curves produce instead of replacing it.
 *
 * WHY ONE WRITER AND NOT THREE ROWS
 *
 * Because the three knobs share a block and two of them share a field. Contrast
 * scales the luma row, which darkens as well as flattens unless the offset
 * compensates; brightness is that same offset. Three independent writers would
 * each fetch, change their own part and store, and the last one would carry a
 * stale version of the others.
 *
 * THE ARITHMETIC
 *
 * With b, c and s the three knobs normalised so that the neutral 50 is 1.0:
 *
 *     Y row  = baseline * c            U row, V row = baseline * s
 *     Y_OFST = baseline + 512 * (1 - c) + 4 * b8
 *
 * The 512 term is the contrast pivot. Scaling the luma row alone pivots on
 * black, so raising contrast would darken the whole picture; contrast has to
 * pivot on mid-grey, and Y' = c*(Y - 128) + 128 = c*Y + 128*(1 - c) in eight
 * bits. The offset field is a quarter-count domain -- Y_OFST 64 raises luma by
 * 16 -- so 128 there is 512 here, and the 4 on the brightness term is the same
 * factor.
 *
 * Chroma needs no pivot term, and that is a property of the hardware rather
 * than a simplification: the 128 pedestal is added after the matrix and not
 * through U_OFST/V_OFST, which a shipped tuning confirms by leaving both at
 * zero while colour renders correctly. So scaling the two chroma rows pivots on
 * neutral grey by itself, and the offsets are left exactly as found.
 *
 * The baseline the three are scaled from is not always the matrix the block
 * holds -- switching the module on can change the output's range. See
 * i6c_ct_capture, which is where that is measured and undone.
 *
 * WHAT IT COSTS
 *
 * Rounding, and only rounding. Each coefficient is an integer, so the finest
 * gain change that moves anything is one count on the row's largest entry: 1 in
 * 150 for luma and 1 in 128 for chroma, both finer than one count of a 0..100
 * knob. Hue is not at risk from it -- the whole row is scaled by one gain, and
 * where a gain would drive any entry out of the field the *gain* is clamped
 * rather than the entry, since clamping entries one at a time is precisely what
 * would tilt a row.
 */

typedef enum { CT_BRIGHTNESS, CT_CONTRAST, CT_SATURATION, CT_KNOB_COUNT } i6c_ct_knob_t;

/*
 * raptor's published units for all three, and the neutral it centres them on.
 * Unchanged from what the MI rows published for brightness and contrast, so
 * this is a change of mechanism and not of interface; saturation joins them on
 * the same scale rather than on MI's 0..127 about 32, since the field it used
 * to name is not the field being written any more.
 */
#define I6C_CT_KNOB_MAX 100
#define I6C_CT_KNOB_UNITY 50

/* Eight-bit luma each way at the ends of the brightness knob. */
#define I6C_CT_BRIGHT_SPAN 64

/* The offset field's domain: four counts to one count of eight-bit luma. */
#define I6C_CT_OFST_PER_LUMA 4

/* Mid-grey, which is what contrast pivots on. */
#define I6C_CT_LUMA_MID 128

/*
 * Limited-range BT.601, which is the conversion the ISP runs while the module
 * is disabled -- see i6c_ct_capture. Luma spans 16..235 of 255 and chroma
 * 16..240, so both rows are narrowed and the luma gets a 16-count pedestal.
 */
#define I6C_CT_LIMITED_Y 219
#define I6C_CT_LIMITED_C 224
#define I6C_CT_SWING_DEN 255
#define I6C_CT_PEDESTAL 16

/*
 * The matrix field's unity, which is also what a full-range luma row sums to:
 * full-range BT.601's coefficients sum to one, and the field is over 256.
 *
 * The swing is told apart at the midpoint between the two rather than at 256
 * exactly, so a tuning a count or two off either textbook value still lands on
 * the right one.
 */
#define I6C_CT_MAT_UNITY 256
#define I6C_CT_SWING_SPLIT ((I6C_CT_MAT_UNITY + I6C_CT_LIMITED_Y) / 2)

/* Eight luma counts of pedestal, which no full-range matrix would carry. */
#define I6C_CT_PEDESTAL_SPLIT (8 * I6C_CT_OFST_PER_LUMA)

/* The matrix field's bounds, from its 10-bit two's complement. */
#define I6C_CT_MAT_MAX (MI3_ISP_CT_MATRIX_MOD / 2 - 1)
#define I6C_CT_MAT_MIN (-(MI3_ISP_CT_MATRIX_MOD / 2))

/* The offset field's, from its 11-bit one. */
#define I6C_CT_OFST_MAX (MI3_ISP_CT_OFFSET_MOD / 2 - 1)
#define I6C_CT_OFST_MIN (-(MI3_ISP_CT_OFFSET_MOD / 2))

/* Where each row of the matrix begins. */
#define I6C_CT_ROW_Y 0
#define I6C_CT_ROW_U 3
#define I6C_CT_ROW_V 6
#define I6C_CT_ROW_LEN 3

static struct {
    /*
     * The transform as the tuning binary left it, which is what every knob is
     * expressed against. Read once per tuning load and never from a value of
     * ours: scaling from whatever is in the field now would compound, so a knob
     * nudged four times would end up somewhere a knob set once could not reach.
     * This is the same reasoning as a vector row's base[], and the same flag
     * discipline -- see i6c_isp_flush_knobs.
     */
    int16_t matrix[MI3_ISP_CT_MATRIX_N];
    int16_t ofst[3];
    bool base_valid;

    /*
     * Whether that baseline is a colour transform at all. A module the tuning
     * never populated reads back as zeros, and enabling it then would put out a
     * black picture -- so the composer declines instead, and the caps say so.
     */
    bool usable;

    /*
     * Whether the tuning enables ColorTransEX, the preset selector that takes
     * the matrix out of the path (i6c_ct_check_ex). The knobs then go to the
     * vendor's own Brightness, Contrast and Saturation modules instead (THE
     * VENDOR CURVES), and only a knob whose module cannot be used is reported
     * overridden.
     */
    bool preset;

    /*
     * The largest value each knob can take on this tuning, which is the
     * published maximum unless a row's own coefficients run out of field first.
     * Derived with the baseline rather than at each write, because it is a
     * property of the tuning and not of what was asked for.
     */
    int32_t cap[CT_KNOB_COUNT];

    /* What the operator asked for. RSS_ISP_AUTO until they have asked. */
    int val[CT_KNOB_COUNT];
} g_ct = {
    .val = {RSS_ISP_AUTO, RSS_ISP_AUTO, RSS_ISP_AUTO},
};

static const char *const i6c_ct_name[CT_KNOB_COUNT] = {"brightness", "contrast", "saturation"};

/*
 * The two fields are unsigned in the vendor's struct and signed in what they
 * mean, so every read out of one and write into one goes through these.
 */
static int32_t i6c_ct_signed(uint32_t raw, int32_t wrap)
{
    return (int32_t)raw >= wrap / 2 ? (int32_t)raw - wrap : (int32_t)raw;
}

static uint32_t i6c_ct_unsigned(int32_t v, int32_t wrap)
{
    return (uint32_t)(v < 0 ? v + wrap : v);
}

static int32_t i6c_ct_clamp(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;

    return v;
}

/* base * gain, with the knob's neutral as unity and rounding away from zero so
 * that the two halves of the range are symmetric. */
static int32_t i6c_ct_scale(int32_t base, int32_t gain)
{
    int32_t n = base * gain;
    int32_t half = I6C_CT_KNOB_UNITY / 2;

    return (n >= 0 ? n + half : n - half) / I6C_CT_KNOB_UNITY;
}

/*
 * The largest gain a row can take before any of its entries leaves the field,
 * in knob units.
 *
 * Asked of the row rather than of each entry because a matrix row is a
 * direction and not three independent numbers: clamping the entries one at a
 * time keeps the picture in range by tilting the row, which on a chroma row is
 * a hue shift and on the luma row a colour cast. Clamping the gain instead
 * costs only the amount of the knob's range that this tuning cannot carry.
 *
 * A row of zeros has no bound to state -- nothing scaled by anything leaves the
 * field -- so it reports the whole range rather than a division by zero.
 */
static int32_t i6c_ct_gain_cap(const int16_t *m, int row)
{
    int32_t mx = 0;
    int i;

    for (i = row; i < row + I6C_CT_ROW_LEN; i++) {
        int32_t a = m[i] < 0 ? -(int32_t)m[i] : (int32_t)m[i];

        if (a > mx)
            mx = a;
    }
    if (!mx)
        return I6C_CT_KNOB_MAX;

    return (I6C_CT_MAT_MAX * I6C_CT_KNOB_UNITY) / mx;
}

/*
 * Read the tuning's own transform back out, before anything of ours has been
 * written over it.
 *
 * Both halves of what the module holds are needed and they are not the same
 * kind of thing: the matrix is what the knobs scale, and the offsets are what
 * the brightness and contrast terms are added to. Neither is knowable without a
 * tuning, which is why this runs from the flush and not from bring-up.
 */
static void i6c_ct_capture(const uint8_t *buf)
{
    int32_t ysum;
    int i;

    for (i = 0; i < MI3_ISP_CT_MATRIX_N; i++)
        g_ct.matrix[i] = (int16_t)i6c_ct_signed(i6c_iq_read(buf, MI3_ISP_CT_MATRIX_OFF + 2 * i, 2),
                                                MI3_ISP_CT_MATRIX_MOD);
    for (i = 0; i < 3; i++)
        g_ct.ofst[i] = (int16_t)i6c_ct_signed(i6c_iq_read(buf, MI3_ISP_CT_Y_OFFSET_OFF + 2 * i, 2),
                                              MI3_ISP_CT_OFFSET_MOD);

    /*
     * A luma row that does not sum to something positive is not a conversion:
     * either the module was never populated, or the header no longer describes
     * it. Either way the knobs have nothing to scale, and switching the module
     * on with it would be the one failure worth refusing outright.
     */
    ysum =
        g_ct.matrix[I6C_CT_ROW_Y] + g_ct.matrix[I6C_CT_ROW_Y + 1] + g_ct.matrix[I6C_CT_ROW_Y + 2];
    g_ct.usable = ysum > 0;
    if (!g_ct.usable) {
        g_ct.base_valid = true;
        HAL_LOG_ERR("isp: the colour transform holds no conversion (luma row %d %d %d), so "
                    "brightness, contrast and saturation have nothing to scale and are inert",
                    g_ct.matrix[0], g_ct.matrix[1], g_ct.matrix[2]);
        return;
    }

    /*
     * THE BLOCK DOES NOT ALWAYS HOLD THE CONVERSION IN EFFECT
     *
     * Every knob here is a departure from what the tuning was already
     * producing, so the baseline has to be that rendering and not merely what
     * the module's fields contain -- and on this family the two differ.
     *
     * Measured on an SSC377QE + IMX335 by running the same build with and
     * without the enable, three interleaved pairs: the ISP puts out
     * limited-range BT.601 with the module disabled, and the limited-range
     * prediction from the enabled picture matched the disabled one to 0.07 of a
     * luma count. So a stored transform that is not already limited range is
     * not the no-op it looks like -- enabling it moves the stream's range with
     * nothing telling a decoder the range changed.
     *
     * The stored block can be short of that rendering in two independent ways,
     * so they are corrected separately.
     *
     * What the corrected baseline has to come to is BT.601 for 16-235 output: the
     * full-range matrix narrowed to 219 and 224 of 255, 66 129 25 / -38 -74 112 /
     * 112 -94 -18 in the usual integer form, with the Y offset 64 beside it.
     * Narrowing full-range BT.601 here gives that to the count on eight of the
     * nine coefficients, and one off on the ninth, where the integer form
     * truncates and this rounds.
     *
     * The stored block can fall short of that in two independent ways, so they
     * are corrected separately rather than as one step.
     *
     * The rows, first. SigmaStar's own IMX335 tuning carries the narrowed
     * ones; a tuning carrying full-range BT.601 instead has what
     * the documentation gives as its *other* example, so that is a defaulted
     * block rather than a tuned one.
     *
     * The pedestal, second, and neither vendor bin has it -- both store Y_OFST
     * 0 beside rows the same document pairs with 64, which is a block that
     * ships disabled and has therefore never had to be complete. Supplied here
     * when the stored offset does not already carry it, so a vendor block and a
     * defaulted one both land on the documented conversion, which is also the
     * one the ISP was measurably already running.
     */
    if (ysum >= I6C_CT_SWING_SPLIT) {
        for (i = 0; i < MI3_ISP_CT_MATRIX_N; i++) {
            int32_t num = i < I6C_CT_ROW_U ? I6C_CT_LIMITED_Y : I6C_CT_LIMITED_C;
            int32_t v = (int32_t)g_ct.matrix[i] * num;

            g_ct.matrix[i] =
                (int16_t)((v >= 0 ? v + I6C_CT_SWING_DEN / 2 : v - I6C_CT_SWING_DEN / 2) /
                          I6C_CT_SWING_DEN);
        }
        HAL_LOG_INFO("isp: the tuning's colour transform is full range (luma row sums to %d), "
                     "so the knobs are composed over the limited-range form of it -- which is "
                     "what the ISP puts out with the module disabled, and what SigmaStar's own "
                     "tuning for this sensor stores",
                     ysum);
    }

    if (g_ct.ofst[0] < I6C_CT_PEDESTAL_SPLIT) {
        g_ct.ofst[0] = (int16_t)(g_ct.ofst[0] + I6C_CT_PEDESTAL * I6C_CT_OFST_PER_LUMA);
        HAL_LOG_INFO("isp: the tuning's colour transform carries no luma pedestal; the knobs "
                     "are composed over one, since the picture the module was not in has it");
    }

    /*
     * Brightness is an offset and not a gain, so it has the whole range; the
     * other two are bounded by the row they scale, and saturation by the
     * tighter of its two.
     */
    g_ct.cap[CT_BRIGHTNESS] = I6C_CT_KNOB_MAX;
    g_ct.cap[CT_CONTRAST] = i6c_ct_gain_cap(g_ct.matrix, I6C_CT_ROW_Y);
    g_ct.cap[CT_SATURATION] = i6c_ct_gain_cap(g_ct.matrix, I6C_CT_ROW_U);
    if (i6c_ct_gain_cap(g_ct.matrix, I6C_CT_ROW_V) < g_ct.cap[CT_SATURATION])
        g_ct.cap[CT_SATURATION] = i6c_ct_gain_cap(g_ct.matrix, I6C_CT_ROW_V);
    g_ct.base_valid = true;

    HAL_LOG_DBG("isp: colour transform baseline %d %d %d / %d %d %d / %d %d %d, "
                "offsets %d %d %d",
                g_ct.matrix[0], g_ct.matrix[1], g_ct.matrix[2], g_ct.matrix[3], g_ct.matrix[4],
                g_ct.matrix[5], g_ct.matrix[6], g_ct.matrix[7], g_ct.matrix[8], g_ct.ofst[0],
                g_ct.ofst[1], g_ct.ofst[2]);

    /*
     * Said once per tuning load rather than per write, because it is the tuning
     * that decides it: a knob whose ceiling this brings below the published
     * maximum simply stops moving before the end of its range, which is worth
     * knowing before it looks like the knob has broken.
     */
    for (i = 0; i < CT_KNOB_COUNT; i++)
        if (g_ct.cap[i] < I6C_CT_KNOB_MAX)
            HAL_LOG_INFO("isp: this tuning's coefficients limit %s to %d of %d", i6c_ct_name[i],
                         g_ct.cap[i], I6C_CT_KNOB_MAX);
}

/*
 * Say so when the preset selector has taken the matrix out of the path.
 *
 * ColorTransEX chooses a fixed conversion, and a tuning that enables it makes
 * every write below correct and invisible -- the read-back agrees with what was
 * asked for and the picture does not move. That is the failure mode this file
 * calls the worse of the two answers, and there is nothing in the picture to
 * distinguish it from a knob that is working, so it is worth a line in the log.
 *
 * Reported rather than corrected. Which conversion the ISP runs is the tuning
 * binary's decision, and switching a module off behind the tuner's back to make
 * raptor's knobs work is a bigger change than the knobs are worth. The three
 * knobs go to the vendor's own modules instead (i6c_ct_apply_curves), and the
 * caps report overridden only for a knob whose module cannot be used, so a
 * client can show it as not applied instead of offering a control that does
 * nothing.
 */
static void i6c_ct_check_ex(infinity6c_state_t *st)
{
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];

    g_ct.preset = false;
    if (i6c_iq_fetch(st, IQ_COLORTRANS_EX, buf) != RSS_OK)
        return;

    if (!i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4))
        return;

    g_ct.preset = true;

    HAL_LOG_INFO("isp: this tuning enables the colour transform preset (type %u), which "
                 "overrides the custom matrix -- brightness, contrast and saturation move the "
                 "tuning's own Brightness, Contrast and Saturation curves instead",
                 i6c_iq_read(buf, MI3_ISP_CT_EX_MODE_OFF, 1));
}

/*
 * The three knobs on the vendor's own modules, for a tuning whose ColorTransEX
 * preset takes the matrix out of the path.
 *
 * The matrix is not written at all then: the preset decides the conversion, and
 * a block of ours behind it would only be something to explain later. Each knob
 * moves its module's per-gain curve about the tuning's own, so an untouched knob
 * leaves its module exactly as the tuning loaded it. All three are applied; the
 * error returned is the one of the knob being set (which), or the first of the
 * three for the flush (which < 0), so a sibling's unreadable module does not
 * fail a knob that was written.
 */
static int i6c_ct_apply_curves(infinity6c_state_t *st, int which)
{
    static const int curve[CT_KNOB_COUNT] = {CURVE_BRIGHTNESS, CURVE_CONTRAST, CURVE_SATURATION};
    int first = RSS_OK;
    int i;

    for (i = 0; i < CT_KNOB_COUNT; i++) {
        int ret = i6c_curve_apply(st, curve[i], &g_ct.val[i]);

        if (ret != RSS_OK && first == RSS_OK && (which < 0 || which == i))
            first = ret;
    }
    return first;
}

/*
 * Compose the three knobs into the module and write it.
 *
 * Always the whole block, and always from the captured baseline rather than
 * from what is in the field, so any one knob moving re-derives the other two
 * and the result does not depend on the order they were set in.
 *
 * The module is switched on whether or not a knob has left neutral. Enabling it
 * lazily, at the first non-neutral value, would fold the cost of the enable
 * into whatever the operator happened to nudge first -- so a brightness moved
 * by one count would carry whatever the enable itself does, which is the one
 * thing a knob must not do. Enabled from the first frame, every knob is a pure
 * delta from a rendering that does not move again.
 *
 * Under a ColorTransEX preset none of that happens: the preset takes this
 * module out of the path, so nothing is written to it, and the three knobs go
 * to the vendor's own modules (i6c_ct_apply_curves).
 */
static int i6c_ct_apply(infinity6c_state_t *st, int which)
{
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int32_t gain[CT_KNOB_COUNT];
    int32_t pivot;
    int32_t yofst;
    int i;
    int ret;

    ret = i6c_iq_fetch(st, IQ_COLORTRANS, buf);
    if (ret != RSS_OK)
        return ret;

    if (!g_ct.base_valid) {
        i6c_ct_capture(buf);
        i6c_ct_check_ex(st);
    }
    if (g_ct.preset)
        return i6c_ct_apply_curves(st, which);
    if (!g_ct.usable)
        return RSS_ERR_NOTSUP;

    /* Auto is the tuning's own rendering, which is the baseline exactly -- so
     * it is unity here, and differs from a knob set to 50 only in what the
     * getter reports. Capped where this tuning cannot carry the whole published
     * range; i6c_ct_capture says so when that happens. */
    for (i = 0; i < CT_KNOB_COUNT; i++) {
        gain[i] = g_ct.val[i] == RSS_ISP_AUTO ? I6C_CT_KNOB_UNITY : g_ct.val[i];
        if (gain[i] > g_ct.cap[i])
            gain[i] = g_ct.cap[i];
    }

    for (i = 0; i < MI3_ISP_CT_MATRIX_N; i++) {
        int32_t v = i6c_ct_scale(g_ct.matrix[i],
                                 i < I6C_CT_ROW_U ? gain[CT_CONTRAST] : gain[CT_SATURATION]);

        i6c_iq_write(buf, MI3_ISP_CT_MATRIX_OFF + 2 * i, 2,
                     i6c_ct_unsigned(i6c_ct_clamp(v, I6C_CT_MAT_MIN, I6C_CT_MAT_MAX),
                                     MI3_ISP_CT_MATRIX_MOD));
    }

    /*
     * The pivot term and the brightness term, both in the offset's quarter-count
     * domain. Clamped as a sum rather than a term at a time: neither is a
     * direction the way a matrix row is, so a clamp here costs range at the far
     * corner of two knobs and distorts nothing.
     *
     * The pivot is the luma row's own contribution at mid-grey, not a constant.
     * What contrast has to leave alone is wherever the baseline puts mid-grey,
     * and that is only mid-grey itself for a conversion with no pedestal: a
     * limited-range one maps 128 to 126, and pivoting on 128 there would tilt
     * the whole picture as the knob moved. Derived this way it comes to 512 for
     * a full-range matrix, which is the constant it replaces.
     */
    pivot = (I6C_CT_LUMA_MID * I6C_CT_OFST_PER_LUMA *
             (g_ct.matrix[I6C_CT_ROW_Y] + g_ct.matrix[I6C_CT_ROW_Y + 1] +
              g_ct.matrix[I6C_CT_ROW_Y + 2])) /
            I6C_CT_MAT_UNITY;

    yofst = g_ct.ofst[0];
    yofst += pivot * (I6C_CT_KNOB_UNITY - gain[CT_CONTRAST]) / I6C_CT_KNOB_UNITY;
    yofst += (I6C_CT_BRIGHT_SPAN * I6C_CT_OFST_PER_LUMA) *
             (gain[CT_BRIGHTNESS] - I6C_CT_KNOB_UNITY) / I6C_CT_KNOB_UNITY;
    i6c_iq_write(buf, MI3_ISP_CT_Y_OFFSET_OFF, 2,
                 i6c_ct_unsigned(i6c_ct_clamp(yofst, I6C_CT_OFST_MIN, I6C_CT_OFST_MAX),
                                 MI3_ISP_CT_OFFSET_MOD));

    i6c_iq_write(buf, MI3_ISP_IQ_ENABLE_OFF, 4, 1);

    ret = i6c_iq_store(st, IQ_COLORTRANS, buf);
    if (ret == RSS_OK)
        HAL_LOG_DBG("isp: colour transform at brightness %d contrast %d saturation %d, "
                    "Y offset %d",
                    gain[CT_BRIGHTNESS], gain[CT_CONTRAST], gain[CT_SATURATION], yofst);

    return ret;
}

/*
 * Queue-or-apply, as i6c_iq_set is for a row.
 *
 * The value is recorded whether or not it could be applied: a tuning reload
 * puts the tuner's matrix back, and the last value asked for is what the flush
 * has to compose over it again.
 */
static int i6c_ct_set(void *ctx, int which, int val)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st)
        return RSS_ERR_INVAL;
    if (val != RSS_ISP_AUTO && (val < 0 || val > I6C_CT_KNOB_MAX))
        return RSS_ERR_INVAL;

    g_ct.val[which] = val;

    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: %s = %d held until the tuning has loaded", i6c_ct_name[which], val);
        return RSS_OK;
    }

    return i6c_ct_apply(st, which);
}

/*
 * Read a knob back, from the record rather than from the hardware -- which is
 * the one place this differs from a row, and deliberately.
 *
 * A row can answer from the module because the field it wrote is the value it
 * was given. Here three knobs share nine coefficients and an offset, and while
 * the arithmetic does invert, inverting it would be a second implementation of
 * the composition that could disagree with the first. There is also nothing in
 * the module to distinguish auto from a knob set to the neutral, because the
 * two write the same bytes on purpose; only the record knows which was asked
 * for.
 */
static int i6c_ct_get(void *ctx, int which, int *val)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st || !val)
        return RSS_ERR_INVAL;

    *val = g_ct.val[which];
    return RSS_OK;
}

/*
 * The rate the camera is configured to hold, as distinct from the rate it is
 * managing right now.
 *
 * Deliberately not the rate the sensor reports. MI_SNR_GetFps answers from the
 * frame length currently programmed, and the frame length is exactly what the AE
 * stretches to buy a longer exposure -- so the sensor's answer moves with the
 * light, and only these two fields say what was asked for.
 *
 * Both are needed. st->fps is the rate that was programmed and snr_fps_req the
 * rate that was asked for; rvd sets the rate while it is still building the
 * pipeline, which on this backend runs before the sensor is enabled, so early on
 * only the latter has anything in it.
 *
 * 0 when nothing has asked for a rate yet.
 *
 * THERE IS NO SHUTTER CEILING HERE ANY MORE
 *
 * This used to feed a cap that held the AE's maximum shutter to one frame period, rewritten
 * after every tuning load. It is gone: on this camera the exposure is worth more
 * than the frame rate, because the light it buys is what keeps the AE off the
 * gain, and gain is where the noise comes from. Denoise cannot be turned up here
 * to compensate -- see the sinter note further down -- so the lever that is left
 * is the exposure itself.
 *
 * What it costs, measured on an SSC377QE + IMX335 before the removal: the
 * tuning's own ceiling is 100 ms, and 90 ms of shutter stretches VMAX 4950 ->
 * 11139, taking 25 fps down to about 11. So a dark scene now runs slow and
 * blurred instead of fast and noisy. That is the trade, chosen deliberately, and
 * it is the thing to undo first if the frame rate turns out to matter more.
 *
 * Anyone restoring it should read the git history rather than start over: the
 * cap had to derive its rate from these two fields and not from MI_SNR_GetFps,
 * because a ceiling decided from a rate the AE had already depressed declines to
 * cap and then latches -- measured at 9 fps reported against a 111 ms frame,
 * with nothing to recover it but the scene brightening on its own.
 */
static unsigned int i6c_isp_nominal_fps(const infinity6c_state_t *st)
{
    return st->fps ? st->fps : st->snr_fps_req;
}

void i6c_isp_flush_knobs(infinity6c_state_t *st)
{
    size_t i;

    if (!st)
        return;

    /*
     * Everything read out of the tuning is stale now the tuning has just
     * loaded, and the fetches below are where it is re-read. Marked before the
     * ISP goes live, not after: a knob set from another thread in between would
     * otherwise read the fresh tuning, write over it, and then have its own
     * write taken for the tuning by the invalidation that followed. Every row, not
     * just the ones that learn a baseline: a module's switch has to be re-read
     * too, and a tuning load is exactly when it can have changed.
     *
     * A vector row's base[] is not separately invalidated here, and does not
     * need to be: every read of it goes through i6c_iq_baseline, every caller
     * of that has just been through i6c_iq_fetch, and a fetch with tuning_stale
     * set relearns the run before it returns. So the stale values cannot be
     * reached -- one flag, not two that could disagree.
     */
    for (i = 0; i < IQ_PARAM_COUNT; i++)
        g_iq[i].tuning_stale = true;
    g_ct.base_valid = false;
    i6c_curves_stale();
    g_strat.fresh = false;
    g_wb.fresh = false;

    /*
     * Set before the loop rather than after, so a knob changed from another
     * thread while this runs takes the direct path instead of being queued for a
     * flush that has already passed it.
     */
    st->isp_knobs_live = true;

    for (i = 0; i < IQ_PARAM_COUNT; i++) {
        i6c_iq_param_t *p = &g_iq[i];

        if (!p->has_pending)
            continue;

        i6c_iq_apply(st, (int)i, p->pending, p->pending_is_raw);
    }

    /*
     * The colour transform last, unconditionally rather than only when a knob
     * has been set: it re-reads the tuner's matrix through the flag cleared
     * above, and it switches the module on, which happens at neutral too. See
     * i6c_ct_apply for why the enable is not deferred to the first non-neutral
     * value. Under a ColorTransEX preset it writes nothing to that module and
     * hands the three knobs to their curves instead.
     */
    i6c_ct_apply(st, -1);

    /*
     * The curve knobs and the exposure strategy re-read their tuning through the
     * flags cleared above; an untouched one only reads. White balance only if it
     * was ever asked for: the tuning's AWB attributes are otherwise not ours.
     */
    i6c_curve_apply(st, CURVE_SHARPNESS, &g_sharp_val);
    i6c_strat_apply(st);
    if (g_wb.set)
        i6c_wb_apply(st);

    /*
     * Anti-flicker (FlickerEx) rides the same gate: it is an AE call that would
     * oops the kernel if issued before now, so a mode set during pipeline bringup
     * was held and is applied here. See hal_isp_set_antiflicker.
     */
    i6c_isp_flush_flicker(st);
}

void i6c_isp_forget_knobs(void)
{
    size_t i;

    /*
     * The cached pointers belong to the library handle about to be closed, so
     * they go with it. The pending values stay: they are what the operator asked
     * for, and a pipeline rebuilt in the same process has to put them back.
     */
    for (i = 0; i < IQ_PARAM_COUNT; i++) {
        g_iq[i].fn_get = NULL;
        g_iq[i].fn_set = NULL;
        g_iq[i].tuning_stale = false;
        g_iq[i].overridden = false;
    }
    g_ct.base_valid = false;
    i6c_curves_stale();
    g_strat.fresh = false;
    g_wb.fresh = false;
}

/* ================================================================
 * IMAGE KNOBS
 * ================================================================ */

/*
 * Brightness, contrast and saturation, all three composed into the colour
 * transform rather than written to the MI module of the same name, unless the
 * tuning's ColorTransEX preset takes the transform out of the path; then they
 * move those modules' curves (i6c_ct_apply_curves). The reasons are above
 * i6c_ct_apply; what matters here is that the published range and
 * neutral are the ones brightness and contrast always had, so this is a change
 * of mechanism and not of interface.
 *
 * Saturation is published for the first time on this family. It was withdrawn
 * while the only way to reach it was MI's own module, whose per-gain curve is
 * the tuner pulling colour back as gain climbs and which manual mode replaces
 * with one constant. Composed here it costs that curve nothing -- the module
 * keeps running in auto and this scales what it produces -- so the reason for
 * the withdrawal is gone rather than overruled.
 */
int hal_isp_set_brightness(void *ctx, int val)
{
    return i6c_ct_set(ctx, CT_BRIGHTNESS, val);
}

int hal_isp_set_contrast(void *ctx, int val)
{
    return i6c_ct_set(ctx, CT_CONTRAST, val);
}

int hal_isp_set_saturation(void *ctx, int val)
{
    return i6c_ct_set(ctx, CT_SATURATION, val);
}

int hal_isp_get_brightness(void *ctx, int *val)
{
    return i6c_ct_get(ctx, CT_BRIGHTNESS, val);
}

int hal_isp_get_contrast(void *ctx, int *val)
{
    return i6c_ct_get(ctx, CT_CONTRAST, val);
}

int hal_isp_get_saturation(void *ctx, int *val)
{
    return i6c_ct_get(ctx, CT_SATURATION, val);
}

/*
 * NO SINTER HERE, DELIBERATELY
 *
 * Spatial luma denoise -- raptor's "sinter", MI's NrLumaAdv -- was published
 * here as a second vector row and is not any more, because the knob could not
 * be given a range that means anything on this family.
 *
 * The field it reaches is u16Strength[2], the module's blend weight: how much of
 * the filtered luma replaces the original, per level, out of 256 for a full
 * swap. That is the only part of a 208-byte parameter block the row could
 * address, and it is not where the denoising strength lives -- the filter's own
 * radii and thresholds are, and nothing here moves them.
 *
 * What settles it is what the shipped tunings ask for. Read out of the per-sensor
 * bins in /etc/sensors, every one of the six has the module enabled and in AUTO,
 * and imx335 -- the sensor this was chased on -- pins its whole 16-entry
 * gain-indexed table flat at 255 of 256. So the tuner already asked for
 * essentially the maximum blend at every gain, and raptor's knob had exactly two
 * positions that were not worse than doing nothing: 128, which restores AUTO,
 * and 255, which writes 256 and draws level with it. Everything between was a
 * quiet downgrade -- 192 lands on 129, half the blend the tuning wanted -- and
 * everything below 128 was off.
 *
 * A knob whose whole usable range is its own default is not a knob. The module
 * keeps running on the tuning's terms, which is what it was doing at 128
 * anyway, and rvd gets RSS_ERR_NOTSUP for a set: what is missing here is a
 * useful range, not a way to reach the module.
 *
 * Temporal denoise is unpublished too, on its own grounds rather than these --
 * see the comment above hal_isp_get_knob_caps.
 */
int hal_isp_set_drc_strength(void *ctx, int val)
{
    return i6c_iq_set_scalar(ctx, IQ_DRC, val);
}

int hal_isp_get_drc_strength(void *ctx, int *val)
{
    return i6c_iq_get_scalar(ctx, IQ_DRC, val);
}

int hal_isp_set_temper_strength(void *ctx, int val)
{
    return i6c_iq_set_scalar(ctx, IQ_NR3D, val);
}

int hal_isp_get_temper_strength(void *ctx, int *val)
{
    return i6c_iq_get_scalar(ctx, IQ_NR3D, val);
}

/*
 * Sharpness, published at last, as a curve knob (THE VENDOR CURVES).
 *
 * It was withheld while the only way to reach the six band gains was the manual
 * block, because what swaps in with it is a far weaker sharpener: on the IMX335
 * tuning stManual differs from the interpolated auto curve in 24 of its 39
 * fields, EdgeGain 40 -> 8 and the state weights 180/256 -> 32 among them, and
 * on an SSC377QE every point of the manual knob measured softer than not
 * touching it (gradient energy 4790 in auto, 1224 to 1794 across the knob).
 *
 * The curve knob never leaves auto. It scales the six pre-gains in each of the
 * sixteen gain entries about the tuner's own values -- 0 is no pre-gain at any
 * gain, 50 the tuning, 100 twice it -- and every other field of every entry,
 * EdgeGain and the weights included, stays the tuner's. That is the shape the
 * note here used to describe as the version that would work.
 *
 * Clamped per field at 127 rather than by capping the gain: a tuning that sets
 * one band to the maximum would otherwise leave the knob nothing above neutral.
 *
 * The IQ_SHARPNESS row stays as the holder of the symbols and payload; its
 * manual-block vector apply is no longer reached from here.
 */
int hal_isp_set_sharpness(void *ctx, int val)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st)
        return RSS_ERR_INVAL;
    if (val != RSS_ISP_AUTO && (val < 0 || val > I6C_CURVE_KNOB_MAX))
        return RSS_ERR_INVAL;

    g_sharp_val = val;
    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: sharpness = %d held until the tuning has loaded", val);
        return RSS_OK;
    }
    return i6c_curve_apply(st, CURVE_SHARPNESS, &g_sharp_val);
}

int hal_isp_get_sharpness(void *ctx, int *val)
{
    if (!i6c_state(ctx) || !val)
        return RSS_ERR_INVAL;

    *val = g_sharp_val;
    return RSS_OK;
}

/*
 * Highlight and backlight compensation, both through the AE's extended
 * exposure strategy (MI_ISP_AE_SetStrategyEx), the one AE lever on this
 * generation that moves the exposure by what is in the picture.
 *
 * The plain strategy call (MI_ISP_AE_SetStrategy) is what the vendor's own
 * application drives for its HLC, and on the 1230 library it does nothing:
 * the call succeeds and reads back all zeros, and the AE does not move. The
 * extended form works, and it has the two halves these knobs want:
 *
 *   bright tone   when enough of the frame is above a luma threshold, the AE
 *                 may lower its target by up to BT_MaxOffsetDown -- highlight
 *                 compensation
 *   dark tone     when enough of it is below one, the AE may raise its target
 *                 by up to DT_MaxOffsetUp -- backlight compensation
 *
 * Each knob is that offset, in the AE's own luma counts (its 10-bit average,
 * ae_luma times four), 0..255. Measured on an MC-A85 module (GC8613 tuning, AE at
 * rest near 370), AE luma against each offset: highlight 50 -> -51, 100 -> -103,
 * 200 -> -204; backlight 100 -> +97, 200 -> +205. Highlight 200 also took the
 * top percentile of the picture from 236 to 208.
 *
 * The ceiling of 255 is chosen, not documented. A large highlight offset on a
 * dim scene can take the AE's luma down to where ric reads night: 400 on that
 * bench took ae_luma to 12, under ric's 20, and ric switched the unit to night.
 * 255 keeps the offset well short of that; it was not run on the same scene.
 *
 * In target mode, which the GC8613 tuning uses, a set says that the brightest
 * (or darkest) given share of the statistics should average to its target; the
 * Y threshold of each point only counts in count mode, and is written so a set
 * of ours still reads sensibly there.
 *
 * The bright-tone set is the tuning's own (the GC8613 bin: the brightest 4 %
 * toward Y 40, threshold Y 140, at all sixteen brightness points), and
 * highlight writes its offset into every point of that set. A tuning with no
 * bright-tone set gets that one.
 *
 * The dark-tone set is the tuning's placeholder: sixteen points, of which only
 * the first is filled (the darkest 5 % toward Y 1.0, threshold Y 5), so an
 * offset written into it moves nothing -- measured, backlight 200 left the
 * picture where it was. Backlight therefore brings a set of its own while it is
 * on: one point, the darkest 30 % lifted toward Y 80 (threshold Y 40), in
 * target mode. A
 * tuning whose own dark-tone set was tuned loses it while backlight is on, and
 * gets it back at 0. Both at once use priority 2, which the vendor's IQ tool
 * names HDR auto and its API document does not list (it lists 0 and 1). 0 for both hands the block
 * back exactly as the tuning loaded it.
 *
 * Each knob alone also sets the priority to its own tone (0 bright, 1 dark), and
 * backlight's target mode is the whole block's: on a tuning that enables the
 * strategy with another priority, or keeps a bright-tone set in count mode, those
 * are replaced while the knob is on. The GC8613 tuning has the strategy off and
 * in target mode; the IMX335, IMX415 and GC4653 blocks were not read.
 */
#define I6C_STRAT_MAX 255
#define I6C_STRAT_DT_THDY 40
#define I6C_STRAT_DT_PERCENTX10 300
#define I6C_STRAT_DT_TARGETX10 800
#define I6C_STRAT_MODE_TARGET 1
#define I6C_STRAT_PRIO_BRIGHT 0
#define I6C_STRAT_PRIO_DARK 1
#define I6C_STRAT_PRIO_HDR_AUTO 2

static void i6c_strat_fill(uint8_t *buf, uint16_t off, uint32_t v)
{
    unsigned int i;

    for (i = 0; i < MI3_ISP_AE_STRATEGY_EX_N; i++)
        i6c_iq_write(buf, (uint16_t)(off + 4 * i), 4, v);
}

static int i6c_strat_apply(infinity6c_state_t *st)
{
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    uint32_t prio;
    int ret;

    ret = i6c_iq_fetch(st, AE_STRATEGY_EX, buf);
    if (ret != RSS_OK)
        return ret;
    if (!g_strat.fresh) {
        memcpy(g_strat.tuning, buf, sizeof(g_strat.tuning));
        g_strat.fresh = true;
        g_strat.written = false;
    }

    if (!g_strat.hlc && !g_strat.blc) {
        if (!g_strat.written)
            return RSS_OK;
        memcpy(buf, g_strat.tuning, sizeof(g_strat.tuning));
        ret = i6c_iq_store(st, AE_STRATEGY_EX, buf);
        if (ret == RSS_OK) {
            g_strat.written = false;
            HAL_LOG_DBG("isp: exposure strategy handed back to the tuning");
        }
        return ret;
    }

    memcpy(buf, g_strat.tuning, sizeof(g_strat.tuning));
    i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_ENABLE_OFF, 4, 1);

    if (g_strat.hlc) {
        /* A tuning with no bright-tone set gets the GC8613's one. */
        if (!i6c_iq_read(buf, MI3_ISP_AE_STRATEGY_EX_BT_NUM_OFF, 2)) {
            i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_BT_NUM_OFF, 2, 1);
            i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_BT_THDY_OFF, 4, 140);
            i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_BT_PERCENT_OFF, 4, 40);
            i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_BT_TARGET_OFF, 4, 400);
            i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_MODE_OFF, 4, I6C_STRAT_MODE_TARGET);
        }
        i6c_strat_fill(buf, MI3_ISP_AE_STRATEGY_EX_BT_OFFSET_DOWN_OFF, (uint32_t)g_strat.hlc);
    }
    if (g_strat.blc) {
        /* One point of ours in place of the tuning's placeholder (see above). */
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_NUM_OFF, 2, 1);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_BV_OFF, 4, 0);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_THDY_OFF, 4, I6C_STRAT_DT_THDY);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_PERCENT_OFF, 4, I6C_STRAT_DT_PERCENTX10);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_TARGET_OFF, 4, I6C_STRAT_DT_TARGETX10);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_DT_OFFSET_UP_OFF, 4, (uint32_t)g_strat.blc);
        i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_MODE_OFF, 4, I6C_STRAT_MODE_TARGET);
    }
    prio = g_strat.hlc && g_strat.blc ? I6C_STRAT_PRIO_HDR_AUTO
           : g_strat.blc              ? I6C_STRAT_PRIO_DARK
                                      : I6C_STRAT_PRIO_BRIGHT;
    i6c_iq_write(buf, MI3_ISP_AE_STRATEGY_EX_PRIORITY_OFF, 4, prio);

    ret = i6c_iq_store(st, AE_STRATEGY_EX, buf);
    if (ret == RSS_OK) {
        g_strat.written = true;
        HAL_LOG_DBG("isp: exposure strategy highlight %d backlight %d (priority %u)", g_strat.hlc,
                    g_strat.blc, prio);
    }
    return ret;
}

static int i6c_strat_set(void *ctx, int *slot, int val, const char *what)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st)
        return RSS_ERR_INVAL;
    if (val < 0 || val > I6C_STRAT_MAX)
        return RSS_ERR_INVAL;

    *slot = val;
    (void)what; /* used only by HAL_LOG_DBG, which a build without DEBUG drops */
    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: %s = %d held until the tuning has loaded", what, val);
        return RSS_OK;
    }
    return i6c_strat_apply(st);
}

int hal_isp_set_highlight_depress(void *ctx, int val)
{
    return i6c_strat_set(ctx, &g_strat.hlc, val, "highlight_depress");
}

int hal_isp_get_highlight_depress(void *ctx, int *val)
{
    if (!i6c_state(ctx) || !val)
        return RSS_ERR_INVAL;
    *val = g_strat.hlc;
    return RSS_OK;
}

int hal_isp_set_backlight_comp(void *ctx, int val)
{
    return i6c_strat_set(ctx, &g_strat.blc, val, "backlight_comp");
}

int hal_isp_get_backlight_comp(void *ctx, int *val)
{
    if (!i6c_state(ctx) || !val)
        return RSS_ERR_INVAL;
    *val = g_strat.blc;
    return RSS_OK;
}

/*
 * White balance: auto, or manual gains, through the AWB's attribute block.
 *
 * Gains are MI's own, 1024 per unit and 0..8191 (MI3_ISP_AWB_GAIN_MAX; the library
 * drops a write of 8192 whole) -- the units get-exposure's
 * wb_rgain and wb_bgain already report, so a client can read the gains auto
 * has settled on and pin them. A gain given as 0 keeps the one already set;
 * green writes both Gr and Gb. The preset modes (daylight, cloudy and the rest)
 * are not offered: they would need a colour temperature per name, which is the
 * tuning's to know, so they answer not supported.
 *
 * Measured on an MC-A85 module: auto settles near R 1725, B 2111; manual R 2048,
 * G 1024, B 1024 took the picture's B/G from 0.95 to 0.20 (strongly yellow),
 * and auto brought it back to 0.94.
 */
#define I6C_WB_UNITY 1024

static int i6c_wb_apply(infinity6c_state_t *st)
{
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    int ret;

    ret = i6c_iq_fetch(st, AWB_ATTR, buf);
    if (ret != RSS_OK)
        return ret;
    if (!g_wb.fresh) {
        g_wb.tuned_mode = i6c_iq_read(buf, MI3_ISP_AWB_ATTR_MODE_OFF, 4);
        g_wb.fresh = true;
    }

    /*
     * Auto hands back the tuning's own mode -- auto, or the colour-temperature
     * manual mode (2) a tuning may ship, which get-wb also reports as auto --
     * and plain auto only where the tuning itself shipped manual gains.
     */
    if (g_wb.cfg.mode == RSS_WB_AUTO) {
        i6c_iq_write(buf, MI3_ISP_AWB_ATTR_MODE_OFF, 4, g_wb.tuned_mode == 1 ? 0 : g_wb.tuned_mode);
    } else {
        if (g_wb.cfg.r_gain)
            i6c_iq_write(buf, MI3_ISP_AWB_ATTR_RGAIN_OFF, 2, g_wb.cfg.r_gain);
        if (g_wb.cfg.g_gain) {
            i6c_iq_write(buf, MI3_ISP_AWB_ATTR_GRGAIN_OFF, 2, g_wb.cfg.g_gain);
            i6c_iq_write(buf, MI3_ISP_AWB_ATTR_GBGAIN_OFF, 2, g_wb.cfg.g_gain);
        }
        if (g_wb.cfg.b_gain)
            i6c_iq_write(buf, MI3_ISP_AWB_ATTR_BGAIN_OFF, 2, g_wb.cfg.b_gain);
        i6c_iq_write(buf, MI3_ISP_AWB_ATTR_MODE_OFF, 4, 1);
    }

    ret = i6c_iq_store(st, AWB_ATTR, buf);
    if (ret == RSS_OK)
        HAL_LOG_DBG("isp: white balance %s r=%u g=%u b=%u",
                    g_wb.cfg.mode == RSS_WB_AUTO ? "auto" : "manual", g_wb.cfg.r_gain,
                    g_wb.cfg.g_gain, g_wb.cfg.b_gain);
    return ret;
}

int hal_isp_set_wb(void *ctx, const rss_wb_config_t *wb)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st || !wb)
        return RSS_ERR_INVAL;
    if (wb->mode != RSS_WB_AUTO && wb->mode != RSS_WB_MANUAL)
        return RSS_ERR_NOTSUP;
    /* The gains only mean something in manual; auto ignores whatever came with it. */
    if (wb->mode == RSS_WB_MANUAL &&
        (wb->r_gain > MI3_ISP_AWB_GAIN_MAX || wb->g_gain > MI3_ISP_AWB_GAIN_MAX ||
         wb->b_gain > MI3_ISP_AWB_GAIN_MAX))
        return RSS_ERR_INVAL;

    g_wb.cfg = *wb;
    g_wb.set = true;
    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: white balance held until the tuning has loaded");
        return RSS_OK;
    }
    return i6c_wb_apply(st);
}

/*
 * The mode the AWB is in, and its gains: the manual ones in manual, and in auto
 * the ones it has settled on, from the CUS3A status, so the reply is something
 * a client can pin with set-wb.
 */
int hal_isp_get_wb(void *ctx, rss_wb_config_t *wb)
{
    infinity6c_state_t *st = i6c_state(ctx);
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    mi3_isp_cus3a_awb_info_t awb;

    if (!st || !wb)
        return RSS_ERR_INVAL;

    if (!st->isp_knobs_live || i6c_iq_fetch(st, AWB_ATTR, buf) != RSS_OK) {
        *wb = g_wb.cfg;
        return RSS_OK;
    }

    memset(wb, 0, sizeof(*wb));
    if (i6c_iq_read(buf, MI3_ISP_AWB_ATTR_MODE_OFF, 4) == 1) {
        wb->mode = RSS_WB_MANUAL;
        wb->r_gain = (uint16_t)i6c_iq_read(buf, MI3_ISP_AWB_ATTR_RGAIN_OFF, 2);
        wb->g_gain = (uint16_t)i6c_iq_read(buf, MI3_ISP_AWB_ATTR_GRGAIN_OFF, 2);
        wb->b_gain = (uint16_t)i6c_iq_read(buf, MI3_ISP_AWB_ATTR_BGAIN_OFF, 2);
        return RSS_OK;
    }

    /* Auto, and the colour-temperature manual mode (2) a tuning may ship, which
     * this interface has no word for: both report the gains AWB has settled on. */
    wb->mode = RSS_WB_AUTO;
    if (st->isp.awb_status && st->isp.awb_status(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &awb) == 0) {
        wb->r_gain = (uint16_t)awb.cur_r_gain;
        wb->g_gain = (uint16_t)awb.cur_g_gain;
        wb->b_gain = (uint16_t)awb.cur_b_gain;
    } else {
        wb->g_gain = I6C_WB_UNITY;
    }
    return RSS_OK;
}

/*
 * Defog, which is two ops onto one module: the switch is the module's bEnable and
 * the level is its manual strength. Setting the level does not enable it, and
 * enabling it does not choose a level -- which is the vendor's split, not one
 * invented here.
 */
int hal_isp_set_defog(void *ctx, int enable)
{
    return i6c_iq_set_raw(ctx, IQ_DEFOG_EN, enable ? 1u : 0u);
}

int hal_isp_set_defog_strength(void *ctx, int val)
{
    return i6c_iq_set_scalar(ctx, IQ_DEFOG, val);
}

/*
 * The same level through the op rvd actually calls from its [image] block. The
 * argument is opaque in the vtable because Ingenic's own entry point takes a void
 * pointer, and what rvd passes through it is the address of a uint8_t -- so that
 * is what this reads, and it is the only caller.
 */
int hal_isp_set_defog_strength_adv(void *ctx, const void *defog_attr)
{
    if (!defog_attr)
        return RSS_ERR_INVAL;

    return i6c_iq_set_scalar(ctx, IQ_DEFOG, *(const uint8_t *)defog_attr);
}

int hal_isp_get_defog_strength(void *ctx, int *val)
{
    return i6c_iq_get_scalar(ctx, IQ_DEFOG, val);
}

int hal_isp_set_ae_comp(void *ctx, int val)
{
    return i6c_iq_set_scalar(ctx, AE_EVCOMP, val);
}

/*
 * The one row whose MI field is signed, and now the only getter with nothing
 * to undo on the way out: EV compensation is reported in MI's own EV steps,
 * which is what the caller asked for in.
 */
int hal_isp_get_ae_comp(void *ctx, int *val)
{
    return i6c_iq_get_scalar(ctx, AE_EVCOMP, val);
}

/*
 * Anti-flicker through FlickerEx, not the legacy MI_ISP_AE_SetFlicker.
 *
 * This GC8613 tuning runs the vendor's newer FlickerEx, and the vendor
 * documents (and the board confirms: -22) that the legacy MI_ISP_AE_SetFlicker
 * is ignored while FlickerEx is enabled. So drive FlickerEx directly: a manual
 * lock at the configured mains frequency. Measured banding at a forced 12 ms
 * shutter was 3.8 DN unlocked, 0.03 DN locked. Symbols are resolved at call
 * time -- a drop without them simply has no anti-flicker control.
 *
 * Deferred exactly like the IQ knobs (i6c_iq_set): a FlickerEx Get/Set issued
 * before the first frame reaches the ISP's API store before MI has initialised
 * the per-device semaphore behind it, and MI_ISP_IMPL_GetIQApiData then downs an
 * uninitialised semaphore and oopses the kernel. rvd sets anti-flicker from the
 * [sensor] block during pipeline bringup, i.e. before the first frame, so the
 * mode is recorded here and applied by i6c_isp_flush_knobs at the first frame,
 * alongside the tuning load and the knob flush. The generic IQ path (i6c_iq_set)
 * carries this gate already; the FlickerEx path has to carry it itself.
 */

/*
 * The last anti-flicker mode asked for, and whether one has been. File scope to
 * match g_iq: the pending state is per process, which is one HAL context. Held
 * here until isp_knobs_live, then applied -- and kept, so a tuning reload (which
 * resets the AE) can be followed by putting it back from i6c_isp_flush_knobs.
 */
static rss_antiflicker_t g_flicker_mode = RSS_ANTIFLICKER_OFF;
static bool g_flicker_pending;

/* The MI call itself, once the ISP is keeping writes. */
static int i6c_flicker_apply(infinity6c_state_t *st, rss_antiflicker_t mode)
{
    i6c_isp_cmd_fn get_fx, set_fx;
    mi3_isp_ae_flicker_ex_t fx;
    int ret;

    if (!st || !st->isp.lib)
        return RSS_ERR_INVAL;

    get_fx = (i6c_isp_cmd_fn)i6c_mi_sym("i6c_isp", st->isp.lib, "MI_ISP_AE_GetFlickerEx");
    set_fx = (i6c_isp_cmd_fn)i6c_mi_sym("i6c_isp", st->isp.lib, "MI_ISP_AE_SetFlickerEx");
    if (!get_fx || !set_fx)
        return RSS_ERR_NOTSUP;

    /* Read-modify-write so the tuning's detection thresholds survive. */
    memset(&fx, 0, sizeof(fx));
    if ((ret = get_fx(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &fx)) != 0) {
        HAL_LOG_WARN("isp: MI_ISP_AE_GetFlickerEx failed: %d", ret);
        return RSS_ERR_IO;
    }

    if (mode == RSS_ANTIFLICKER_OFF) {
        fx.enable = 0;
    } else {
        fx.enable = 1;
        fx.op_type = MI3_ISP_OP_TYPE_MANUAL;
        fx.flicker_type = (mode == RSS_ANTIFLICKER_50HZ) ? MI3_ISP_AE_FLICKER_DETECT_50HZ
                                                         : MI3_ISP_AE_FLICKER_DETECT_60HZ;
    }

    if ((ret = set_fx(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &fx)) != 0) {
        HAL_LOG_WARN("isp: MI_ISP_AE_SetFlickerEx failed: %d", ret);
        return RSS_ERR_IO;
    }

    HAL_LOG_INFO("isp: anti-flicker %s (FlickerEx manual lock)", mode == RSS_ANTIFLICKER_OFF ? "off"
                                                                 : mode == RSS_ANTIFLICKER_50HZ
                                                                     ? "50 Hz"
                                                                     : "60 Hz");
    return RSS_OK;
}

/* Applied by i6c_isp_flush_knobs at the first frame if one was asked for. */
void i6c_isp_flush_flicker(infinity6c_state_t *st)
{
    if (st && g_flicker_pending)
        i6c_flicker_apply(st, g_flicker_mode);
}

int hal_isp_set_antiflicker(void *ctx, rss_antiflicker_t mode)
{
    infinity6c_state_t *st = i6c_state(ctx);

    if (!st || !st->isp.lib)
        return RSS_ERR_INVAL;
    if (mode != RSS_ANTIFLICKER_OFF && mode != RSS_ANTIFLICKER_50HZ &&
        mode != RSS_ANTIFLICKER_60HZ) {
        HAL_LOG_WARN("isp: antiflicker mode %d out of range", (int)mode);
        return RSS_ERR_INVAL;
    }

    g_flicker_mode = mode;
    g_flicker_pending = true;

    if (!st->isp_knobs_live) {
        HAL_LOG_DBG("isp: anti-flicker %d held until the tuning has loaded", (int)mode);
        return RSS_OK;
    }

    return i6c_flicker_apply(st, mode);
}

int hal_isp_get_antiflicker(void *ctx, rss_antiflicker_t *mode)
{
    infinity6c_state_t *st = i6c_state(ctx);
    i6c_isp_cmd_fn get_fx;
    mi3_isp_ae_flicker_ex_t fx;

    if (!mode)
        return RSS_ERR_INVAL;
    if (!st || !st->isp.lib)
        return RSS_ERR_INVAL;

    /*
     * Before the first frame the hardware cannot be asked (that is the oops this
     * whole gate avoids), so the queued value is the honest answer -- what the
     * operator last set, or OFF if nothing was set.
     */
    if (!st->isp_knobs_live) {
        *mode = g_flicker_pending ? g_flicker_mode : RSS_ANTIFLICKER_OFF;
        return RSS_OK;
    }

    get_fx = (i6c_isp_cmd_fn)i6c_mi_sym("i6c_isp", st->isp.lib, "MI_ISP_AE_GetFlickerEx");
    if (!get_fx)
        return RSS_ERR_NOTSUP;

    memset(&fx, 0, sizeof(fx));
    if (get_fx(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &fx) != 0)
        return RSS_ERR_IO;

    if (!fx.enable)
        *mode = RSS_ANTIFLICKER_OFF;
    else
        *mode = (fx.flicker_type == MI3_ISP_AE_FLICKER_DETECT_50HZ) ? RSS_ANTIFLICKER_50HZ
                                                                    : RSS_ANTIFLICKER_60HZ;
    return RSS_OK;
}

/*
 * Day and night.
 *
 * Colour or monochrome, and nothing else: there is no second IQ profile to switch
 * to on this backend, and the IR-cut filter and the illuminator are GPIOs that ric
 * drives itself. So night mode here is MI_ISP_IQ_SetColorToGray, which is what a
 * mono night mode is -- and which stops the AWB gains from tinting a scene lit
 * entirely by an infrared LED.
 */
int hal_isp_set_running_mode(void *ctx, rss_isp_mode_t mode)
{
    int ret = i6c_iq_set_raw(ctx, IQ_GRAY, mode == RSS_ISP_NIGHT ? 1u : 0u);

    if (ret == RSS_OK)
        HAL_LOG_INFO("isp: %s mode", mode == RSS_ISP_NIGHT ? "night (monochrome)" : "day (colour)");

    return ret;
}

int hal_isp_get_running_mode(void *ctx, rss_isp_mode_t *mode)
{
    uint32_t raw;
    int ret;

    if (!mode)
        return RSS_ERR_INVAL;

    ret = i6c_iq_get_raw(ctx, IQ_GRAY, &raw);
    if (ret == RSS_OK)
        *mode = raw ? RSS_ISP_NIGHT : RSS_ISP_DAY;

    return ret;
}

/* ================================================================
 * THE ISP CHANNEL PARAMETER BLOCK
 * ================================================================ */

/*
 * Orientation and the 3DNR level, which are fields of the ISP channel rather than
 * tuning modules -- so they are not queued: they take effect when written and are
 * unaffected by a tuning load.
 *
 * Read-modify-write, because MI_ISP_SetChnParam sets the block whole and the SDK
 * mutates what it is given (the 3DNR level is clamped to the per-chip maximum
 * internally), so a blind write would put this file's last idea of every other
 * field back over it.
 *
 * Orientation lives here rather than on the sensor deliberately. MI_SNR_SetOrien
 * only stores the value and sets a dirty flag, leaving the AE's frame notification
 * to write the register -- so it lands on the next notification if 3A is running
 * and sits pending if it is not, and MI_SNR_GetOrien cannot say which, because the
 * vendor driver answers from its static mode table rather than the live value.
 * i6c_snr_bringup leaves the sensor unflipped for that reason.
 *
 * The block also carries `rotate`, and it is not used from here -- nothing in
 * this backend turns a picture. The scaler cannot on this family, so there is no
 * fs_set_rotation to defer to any more; this field is where rotation would be
 * implemented if it ever is. See the note at param.rotate in hal_framesource.c.
 */
static int i6c_isp_chn_param(infinity6c_state_t *st, mi3_isp_chn_param_t *para)
{
    int ret;

    if (!st->isp.get_chn_param || !st->isp.set_chn_param)
        return RSS_ERR_NOTSUP;
    if (!st->pipeline_up)
        return RSS_ERR_NOENT;

    memset(para, 0, sizeof(*para));
    ret = st->isp.get_chn_param(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, para);
    if (ret) {
        HAL_LOG_WARN("isp: MI_ISP_GetChnParam failed: %d", ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * Send the block with orientation and 3DNR as the state asks for them.
 *
 * Held rather than refused before there is a channel to write to, which is where
 * rvd applies all of this: it drives its [image] block during pipeline setup, and
 * on this backend the ISP channel is not created until the first framesource
 * channel is. i6c_isp_bringup fills the block from the same three fields, so a
 * request made early lands then instead of being lost.
 *
 * Which turns out to be the only way any of it lands: a running channel refuses
 * the write. That makes the early path the working one and a live `raptorctl rvd
 * set-hflip` the one that cannot be honoured -- so the failure explains itself
 * rather than returning a bare error, and the request is rolled back rather than
 * held for a later rebuild, since a command that reports failure and then quietly
 * takes effect minutes later is worse than one that simply fails.
 */
static int i6c_isp_apply_chn_param(infinity6c_state_t *st)
{
    mi3_isp_chn_param_t para;
    int ret;

    if (!st->pipeline_up)
        return RSS_OK;

    ret = i6c_isp_chn_param(st, &para);
    if (ret != RSS_OK)
        return ret;

    if (para.mirror == (st->isp_mirror_req ? 1 : 0) && para.flip == (st->isp_flip_req ? 1 : 0) &&
        para.level_3dnr == st->isp_nr3d_req)
        return RSS_OK;

    para.mirror = (char)(st->isp_mirror_req ? 1 : 0);
    para.flip = (char)(st->isp_flip_req ? 1 : 0);
    para.level_3dnr = st->isp_nr3d_req;

    ret = st->isp.set_chn_param(I6C_DEV_ID(I6C_ISP_DEV), I6C_ISP_CHN, &para);
    if (ret) {
        /*
         * A running channel refuses this, measured: with the pipeline up every
         * call returns -1610121208, and bring-up accepts the same values. So
         * orientation and the 3DNR level are creation-time settings on this part
         * rather than runtime ones, and the caller is told where they do work
         * instead of being left with a vendor error code to look up. Said once,
         * because rvd re-applies its whole [image] block on demand.
         */
        static bool explained;

        HAL_LOG_WARN("isp: MI_ISP_SetChnParam(mirror=%d flip=%d 3dnr=%d) failed: %d", para.mirror,
                     para.flip, para.level_3dnr, ret);
        if (!explained) {
            explained = true;
            HAL_LOG_WARN("isp: this part takes orientation and 3DNR only while the ISP channel is "
                         "being created -- set hflip and vflip in the config and restart the "
                         "stream. The SDK refuses a live change; it is not being dropped here");
        }
        return RSS_ERR_IO;
    }

    HAL_LOG_DBG("isp: mirror=%d flip=%d 3dnr=%d", para.mirror, para.flip, para.nr3d_level);
    return RSS_OK;
}

int hal_isp_set_hflip(void *ctx, int enable)
{
    rss_hal_ctx_t *c = (rss_hal_ctx_t *)ctx;
    infinity6c_state_t *st = i6c_state(ctx);
    int prev;
    int ret;

    if (!st)
        return RSS_ERR_INVAL;

    prev = st->isp_mirror_req;
    st->isp_mirror_req = enable ? 1 : 0;
    ret = i6c_isp_apply_chn_param(st);
    if (ret != RSS_OK)
        st->isp_mirror_req = prev;
    else
        c->hflip_state[0] = st->isp_mirror_req;

    return ret;
}

int hal_isp_set_vflip(void *ctx, int enable)
{
    rss_hal_ctx_t *c = (rss_hal_ctx_t *)ctx;
    infinity6c_state_t *st = i6c_state(ctx);
    int prev;
    int ret;

    if (!st)
        return RSS_ERR_INVAL;

    prev = st->isp_flip_req;
    st->isp_flip_req = enable ? 1 : 0;
    ret = i6c_isp_apply_chn_param(st);
    if (ret != RSS_OK)
        st->isp_flip_req = prev;
    else
        c->vflip_state[0] = st->isp_flip_req;

    return ret;
}

int hal_isp_get_hvflip(void *ctx, int *hflip, int *vflip)
{
    rss_hal_ctx_t *c = (rss_hal_ctx_t *)ctx;
    infinity6c_state_t *st = i6c_state(ctx);
    mi3_isp_chn_param_t para;

    if (!st)
        return RSS_ERR_INVAL;

    /*
     * The hardware when there is any, the request otherwise. Asking is worth the
     * round trip rather than answering from the shadow throughout: the driver can
     * refuse an orientation -- its flip and rotate predicates are gated on the
     * 3DNR level -- and a shadow cannot tell that it did.
     */
    if (i6c_isp_chn_param(st, &para) == RSS_OK) {
        st->isp_mirror_req = para.mirror ? 1 : 0;
        st->isp_flip_req = para.flip ? 1 : 0;
    }

    c->hflip_state[0] = st->isp_mirror_req;
    c->vflip_state[0] = st->isp_flip_req;

    if (hflip)
        *hflip = c->hflip_state[0];
    if (vflip)
        *vflip = c->vflip_state[0];

    return RSS_OK;
}

/*
 * Temporal noise reduction, which is published here now and was not before.
 *
 * What has not changed is the ISP channel's e3DNRLevel: it picks the 3DNR
 * reference frame's bit depth rather than a strength, most of its range just
 * switches the engine off, and that engine is what mirror and flip run on. It is
 * still not a knob. st->isp_nr3d_req stays a fixed seed from hal_common for
 * exactly that reason -- the driver's flip and rotate predicates are gated on
 * 3DNR being on (RotFlipRelyOn3Dnr), and a level of zero can refuse an
 * orientation that would otherwise be accepted.
 *
 * What changed is the tuning's NR3D module. The objection to it was that
 * reaching its strength meant going manual and discarding the sixteen-entry
 * gain curve -- true of stManual, and not true of the entries themselves.
 * IQ_GAINRUN writes u8TfStrY into all sixteen and leaves enOpType alone, so the
 * curve is still what MI interpolates and only the one field raptor names is
 * different from what the tuner wrote.
 *
 * u8TfStrY is the right field for the knob, and this took a wrong turn first.
 * MdGain is what ramps with gain and it is what earlier noise work reached for,
 * but the vendor's tuning SOP calls it a motion scale -- 值越大 motion
 * information 越小，NR3D 越强 -- so it decides how much of the frame is filtered.
 * TfStrY is the strength itself: 值越大 denoise 强度越强, with 64 documented as
 * 1x gain in isp_api.xml. See the row in the table for the rest.
 */

/* ================================================================
 * KNOB CAPABILITIES
 * ================================================================ */

/*
 * The daemon's key name for each row it publishes.
 *
 * Kept separate from i6c_iq_param_t::name because the two are not the same
 * vocabulary and pretending otherwise would be a quiet lie: the table calls
 * the WDR module "drc" and the Defog module "defog", where the config and the
 * control protocol call them "drc_strength" and "defog_strength". Only the
 * keys named here answer, which keeps the caps reply and hal_common.c's ops
 * table describing the same set -- something this platform declines to publish,
 * like hue, is absent from both. Sharpness and the exposure strategy's two
 * offsets answer ahead of the table, from their own state.
 *
 * Two kinds of knob answer through it, which is why there are two columns. A
 * row's caps are the MI field's own bounds; the three composed into the colour
 * transform have no single field to take them from and carry raptor's units
 * directly.
 */
static const struct {
    const char *key;
    int idx; /* a g_iq row, or -1 for a knob composed into the colour transform */
    int ct;  /* an i6c_ct_knob_t, or -1 for a row */
} i6c_knob_keys[] = {
    {"brightness", -1, CT_BRIGHTNESS}, {"contrast", -1, CT_CONTRAST},
    {"saturation", -1, CT_SATURATION}, {"defog_strength", IQ_DEFOG, -1},
    {"drc_strength", IQ_DRC, -1},      {"ae_comp", AE_EVCOMP, -1},
    {"temper", IQ_NR3D, -1},
};

int hal_isp_get_knob_caps(void *ctx, const char *name, rss_isp_knob_t *caps)
{
    infinity6c_state_t *st = i6c_state(ctx);
    uint8_t buf[I6C_IQ_PAYLOAD_MAX];
    i6c_iq_param_t *p;
    size_t i;

    if (!st || !name || !caps)
        return RSS_ERR_INVAL;

    /*
     * Sharpness is a curve knob, on the composed knobs' 0..100 about 50; the
     * module's switch is whatever the tuning left it, so enabled is assumed
     * until the curve has read it. Highlight and backlight compensation are
     * the exposure strategy's offsets, 0..255 AE luma counts, where 0 is the
     * tuning's own strategy and so the neutral -- they have no auto beyond it.
     */
    if (strcmp(name, "sharpness") == 0) {
        caps->min = 0;
        caps->max = I6C_CURVE_KNOB_MAX;
        caps->neutral = I6C_CURVE_KNOB_UNITY;
        caps->has_auto = true;
        /* Before the first frame enabled is assumed; after it, the module must
         * have been read and recognised. A tuning that ships it in manual reads
         * none of the entries the knob moves: overridden. */
        caps->enabled = !st->isp_knobs_live ||
                        (g_curve[CURVE_SHARPNESS].fresh && g_curve[CURVE_SHARPNESS].base_valid);
        caps->overridden = g_curve[CURVE_SHARPNESS].fresh && g_curve[CURVE_SHARPNESS].tuned_manual;
        return RSS_OK;
    }
    if (strcmp(name, "highlight_depress") == 0 || strcmp(name, "backlight_comp") == 0) {
        caps->min = 0;
        caps->max = I6C_STRAT_MAX;
        caps->neutral = 0;
        caps->has_auto = false;
        caps->enabled = !st->isp_knobs_live || g_strat.fresh;
        caps->overridden = false;
        return RSS_OK;
    }

    for (i = 0; i < sizeof(i6c_knob_keys) / sizeof(i6c_knob_keys[0]); i++)
        if (strcmp(i6c_knob_keys[i].key, name) == 0)
            break;
    if (i == sizeof(i6c_knob_keys) / sizeof(i6c_knob_keys[0]))
        return RSS_ERR_NOTSUP;

    /*
     * The composed knobs answer from constants rather than from a row, and two
     * of the five fields differ from a row's in what they can mean. has_auto is
     * true because auto is the tuning's own rendering and the composer writes
     * exactly that; enabled is whether the tuning left a transform there to
     * scale, which is the one way these three can be unavailable, and
     * overridden whether a ColorTransEX preset has taken the matrix out of
     * the path and the knob's own vendor module cannot carry it instead
     * (unreadable, or shipped in manual so its entries are not read).
     */
    if (i6c_knob_keys[i].idx < 0) {
        /* Under the preset, each knob by its own module: one unreadable module
         * overrides that knob only. */
        static const int curve[CT_KNOB_COUNT] = {CURVE_BRIGHTNESS, CURVE_CONTRAST,
                                                 CURVE_SATURATION};
        const i6c_curve_t *cv = &g_curve[curve[i6c_knob_keys[i].ct]];
        bool usable = g_ct.preset ? i6c_curve_usable(curve[i6c_knob_keys[i].ct]) : g_ct.usable;

        caps->min = 0;
        caps->max = I6C_CT_KNOB_MAX;
        caps->neutral = I6C_CT_KNOB_UNITY;
        caps->has_auto = true;
        caps->enabled = !g_ct.base_valid || usable;
        caps->overridden =
            g_ct.base_valid && g_ct.preset && (!usable || (cv->fresh && cv->tuned_manual));
        return RSS_OK;
    }

    p = &g_iq[i6c_knob_keys[i].idx];
    caps->min = p->mi_floor;
    caps->max = p->mi_max;
    caps->neutral = p->mi_unity;
    caps->has_auto = I6C_IQ_HAS_AUTO(p);
    caps->enabled = true;
    caps->overridden = false;

    /*
     * Two of the five fields are properties of the loaded tuning rather than of
     * the SoC, so they can only be answered once there is a tuning to read: a
     * row whose neutral is learned does not know it yet, and whether the module
     * is switched on is the binary's business entirely. Before the first frame
     * the static row is the best available answer and enabled is assumed --
     * which is the optimistic direction, so a client draws the control and the
     * later reply corrects it, rather than hiding a control that does work.
     */
    if (!st->isp_knobs_live)
        return RSS_OK;

    if (i6c_iq_fetch(st, i6c_knob_keys[i].idx, buf) != RSS_OK)
        return RSS_OK;

    /*
     * The live switch, not the tuning's: a knob given a value switches its
     * module on, so a client that sets one sees enabled go true, and auto
     * hands the switch back and can put it false again.
     *
     * Only where there is one to read. The { bEnable, enOpType, auto[16],
     * manual } shape belongs to the IQ modules; a flat row like EV
     * compensation is a bare value, and offset zero there is the value itself
     * -- read as an enable it says "disabled" for every tuning that leaves EV
     * at 0, which is all of them.
     */
    if (I6C_IQ_HAS_AUTO(p))
        caps->enabled = i6c_iq_read(buf, MI3_ISP_IQ_ENABLE_OFF, 4) != 0;
    if (p->unity_from_tuning)
        caps->neutral = i6c_iq_baseline(p, p->report);

    return RSS_OK;
}

/* ================================================================
 * SENSOR RATE
 * ================================================================ */

/*
 * The sensor's own frame rate, which is neither a tuning module nor a channel
 * parameter but a sensor call.
 *
 * Applied live when the sensor is up and recorded for bring-up when it is not:
 * rvd sets the rate during pipeline setup, and on this backend the sensor is not
 * enabled until the first framesource channel is created. Without the record the
 * request would land on nothing and the sensor would run at whatever the mode
 * table chose.
 */
int hal_isp_set_sensor_fps(void *ctx, uint32_t fps_num, uint32_t fps_den)
{
    infinity6c_state_t *st = i6c_state(ctx);
    unsigned int fps;
    int ret;

    if (!st)
        return RSS_ERR_INVAL;
    if (!fps_num)
        return RSS_ERR_INVAL;

    fps = fps_den ? (fps_num + fps_den / 2) / fps_den : fps_num;
    if (!fps)
        return RSS_ERR_INVAL;

    if (!st->snr.set_fps)
        return RSS_ERR_NOTSUP;

    /* Recorded either way, not only when it cannot be applied: a pipeline rebuilt
     * in this process picks its rate from here, and a rate applied live would
     * otherwise be forgotten by the rebuild. */
    st->snr_fps_req = fps;

    if (!st->pipeline_up) {
        HAL_LOG_DBG("isp: sensor rate %u fps held until the sensor is enabled", fps);
        return RSS_OK;
    }

    if (st->snr_mode_max_fps && fps > st->snr_mode_max_fps) {
        HAL_LOG_WARN("isp: sensor rate %u fps is past the selected mode's %u; running at %u", fps,
                     st->snr_mode_max_fps, st->snr_mode_max_fps);
        fps = st->snr_mode_max_fps;
    }

    ret = st->snr.set_fps(I6C_DEV_ID(I6C_SNR_PAD), fps);
    if (ret) {
        HAL_LOG_WARN("isp: MI_SNR_SetFps(%u) failed: %d", fps, ret);
        return RSS_ERR_IO;
    }

    st->fps = fps;
    HAL_LOG_INFO("isp: sensor rate %u fps", fps);

    return RSS_OK;
}

/*
 * The rate in force. Answered from the sensor when it can be, since the driver
 * may have clamped the request to what the selected mode supports, and from the
 * cache before the sensor exists -- which is where rvd asks, and where a "cannot
 * report the rate" answer would send it to a 25 fps fallback.
 */
int hal_isp_get_sensor_fps(void *ctx, uint32_t *fps_num, uint32_t *fps_den)
{
    infinity6c_state_t *st = i6c_state(ctx);
    unsigned int fps = 0;

    if (!st || !fps_num || !fps_den)
        return RSS_ERR_INVAL;

    /*
     * The sensor's own answer first, since the driver may clamp a request to
     * what the selected mode supports and this backend does not check the mode
     * itself. What it must not do is cache that answer: it moves with the AE
     * (see i6c_isp_nominal_fps), while st->fps is what the pipeline binds its
     * rates to, so letting a dark frame overwrite it would carry a stretched
     * rate into the next bind_ext.
     */
    if (!(st->pipeline_up && st->snr.get_fps &&
          st->snr.get_fps(I6C_DEV_ID(I6C_SNR_PAD), &fps) == 0 && fps))
        fps = i6c_isp_nominal_fps(st);

    if (!fps)
        return RSS_ERR_BUSY;

    *fps_num = fps;
    *fps_den = 1;
    return RSS_OK;
}

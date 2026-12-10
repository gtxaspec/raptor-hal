/*
 * Host-side test of the argument checks in the Ingenic src/hal_isp.c.
 *
 * RSS_ISP_AUTO is INT_MIN, and every setter here begins by clamping: without
 * the guard, a clamp turns INT_MIN into a perfectly ordinary 0, so
 * `set-saturation auto` answers ok and produces a greyscale image on every
 * T-series part. This suite holds the setters to the caps they publish.
 *
 * Includes the real translation unit rather than a copy, so what is tested is
 * what ships. Built twice: for T31, the middle generation (scalar SDK args, no
 * IMPVI_NUM, every knob settable), and for T41, the newest (IMPVI_NUM, and seven
 * of the knobs have no setter at all). The auto guard sits above the #ifdef that
 * chooses between generations; the caps follow each platform's setters, which
 * is why the second build exists.
 *
 * libimp is not here and is not needed: see imp_stubs.c, which all but one
 * vendor entry point resolves to and which aborts if a test ever reaches one.
 * The exception is SetBrightness, faked below, because half of what is claimed
 * here is that a legal value still arrives.
 */

#if !defined(PLATFORM_T41)
#define PLATFORM_T31 1
#endif
#define HAL_MODULE_VIDEO 1

#include "hal_isp.c"

#include <stdio.h>
#include <string.h>

/*
 * hal_caps.c is not part of this suite -- it is a table of per-SoC constants
 * with no logic to test -- but hal_isp.c reads it, so the flags the setters and
 * the caps check are copied here from each platform's row: all five on T31,
 * none on T41.
 */
#if defined(PLATFORM_T41)
const rss_hal_caps_t g_hal_caps;
#else
const rss_hal_caps_t g_hal_caps = {
    .has_sinter = true,
    .has_temper = true,
    .has_dpc = true,
    .has_drc = true,
    .has_defog = true,
};
#endif

/* The HAL's logging indirection, which libraptor_hal normally provides. Silent:
 * these tests drive refusal paths on purpose and the noise would bury them. */
static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
}

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

/*
 * The one vendor entry point this suite fakes for real rather than stubbing out
 * -- see imp_stubs.c, where it is deliberately absent.
 *
 * Everything else aborts on being reached, which is right for a suite whose
 * claims are all about refusing before the SDK. But "refuses the sentinel" is
 * only half the contract; the other half is that a legal value still gets
 * through, and that cannot be shown by a call that never arrives. So this one
 * records what it was handed.
 *
 * The prototype has to match the header, which this translation unit does
 * include: T31's is Gen2, a scalar unsigned char; T41's takes the sensor and a
 * pointer.
 */
static int g_bright_calls;
static unsigned char g_bright_last;

#if defined(PLATFORM_T41)
int32_t IMP_ISP_Tuning_SetBrightness(IMPVI_NUM num, unsigned char *bright)
{
    (void)num;
    g_bright_calls++;
    g_bright_last = *bright;
    return 0;
}
#else
int IMP_ISP_Tuning_SetBrightness(unsigned char bright)
{
    g_bright_calls++;
    g_bright_last = bright;
    return 0;
}
#endif

static int failures;

#if defined(PLATFORM_T41)
#define TEST_PLATFORM "T41"
#else
#define TEST_PLATFORM "T31"
#endif

#define CHECK(cond, fmt, ...)                                                                      \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__);                    \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

/*
 * Every knob that can be handed RSS_ISP_AUTO must refuse it.
 *
 * The list is the [image] knobs rvd drives through ISP_IF_ASKED plus their
 * per-sensor variants, which is the whole set a config file or a raptorctl
 * command can reach. Named individually rather than looped through the vtable
 * so that adding a setter and forgetting the guard fails here rather than
 * quietly widening the hole.
 *
 * A test that reaches the SDK aborts in imp_stubs.c, so a passing CHECK here is
 * also evidence the guard returned before the vendor call rather than after it.
 */
static void test_every_knob_refuses_auto(void)
{
    CHECK(hal_isp_set_brightness(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "brightness");
    CHECK(hal_isp_set_contrast(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "contrast");
    CHECK(hal_isp_set_saturation(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "saturation");
    CHECK(hal_isp_set_sharpness(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "sharpness");
    CHECK(hal_isp_set_hue(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "hue");
    CHECK(hal_isp_set_sinter_strength(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "sinter");
    CHECK(hal_isp_set_temper_strength(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "temper");
    CHECK(hal_isp_set_dpc_strength(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "dpc");
    CHECK(hal_isp_set_drc_strength(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "drc");
    CHECK(hal_isp_set_defog_strength(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "defog");
    CHECK(hal_isp_set_highlight_depress(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "highlight");
    CHECK(hal_isp_set_backlight_comp(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "backlight");
    CHECK(hal_isp_set_ae_comp(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL, "ae_comp");

    CHECK(hal_isp_set_brightness_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "brightness_n");
    CHECK(hal_isp_set_contrast_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "contrast_n");
    CHECK(hal_isp_set_saturation_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "saturation_n");
    CHECK(hal_isp_set_sharpness_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "sharpness_n");
    CHECK(hal_isp_set_hue_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "hue_n");
    CHECK(hal_isp_set_sinter_strength_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "sinter_n");
    CHECK(hal_isp_set_temper_strength_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "temper_n");
    CHECK(hal_isp_set_ae_comp_n(NULL, 0, RSS_ISP_AUTO) == RSS_ERR_INVAL, "ae_comp_n");
}

/*
 * ae_comp is the one that could not be caught by a clamp even in principle: it
 * takes a bare int and handed it straight to the SDK, so the sentinel arrived
 * as INT_MIN rather than as 0. Worth its own test because the fix for the
 * others -- refuse before clamping -- reads like it is about the clamp, and a
 * later simplification that folded the guard into hal_clamp_u8 would silently
 * drop this one.
 */
static void test_ae_comp_refuses_auto_though_it_never_clamps(void)
{
    CHECK(hal_isp_set_ae_comp(NULL, RSS_ISP_AUTO) == RSS_ERR_INVAL,
          "the unclamped knob must refuse the sentinel too");
}

/*
 * The refusal must be exactly the sentinel and nothing near it. INT_MIN + 1 is
 * still a nonsense brightness, but it is nonsense the clamp is entitled to
 * absorb -- turning it into a refusal instead would be a second, undocumented
 * contract.
 */
static void test_only_the_sentinel_is_refused(void)
{
    g_bright_calls = 0;

    CHECK(hal_isp_set_brightness(NULL, RSS_ISP_AUTO + 1) != RSS_ERR_INVAL,
          "INT_MIN + 1 is not the sentinel and must not be refused as one");
    CHECK(g_bright_calls == 1, "and must still reach the SDK, %d calls", g_bright_calls);
    CHECK(g_bright_last == 0, "clamped to the floor, got %u", g_bright_last);
}

/*
 * The guard must not have cost the ordinary path. Easy to get wrong in the
 * direction that looks safe -- a refusal that fires one value too wide, or a
 * guard placed after the clamp so it never matches -- and both leave every
 * other test here passing.
 */
static void test_a_legal_value_still_reaches_the_sdk(void)
{
    g_bright_calls = 0;

    CHECK(hal_isp_set_brightness(NULL, 140) == 0, "a legal value must be accepted");
    CHECK(g_bright_calls == 1, "exactly one vendor call, got %d", g_bright_calls);
    CHECK(g_bright_last == 140, "carrying the value unchanged, got %u", g_bright_last);

    CHECK(hal_isp_set_brightness(NULL, 0) == 0, "the floor is legal");
    CHECK(g_bright_last == 0, "and arrives as 0, got %u", g_bright_last);

    CHECK(hal_isp_set_brightness(NULL, 255) == 0, "the ceiling is legal");
    CHECK(g_bright_last == 255, "and arrives as 255, got %u", g_bright_last);
}

/*
 * And the capability answer must agree with the refusal, which is the whole
 * claim: a client reads caps to decide whether to offer the word at all, so
 * has_auto false and a refusing setter have to be the same fact stated twice.
 *
 * The inverse -- a knob reporting has_auto true here -- would be the real bug,
 * because nothing on this family has an auto/manual op_type to hand back to.
 */
static void test_caps_never_claim_an_auto_this_family_does_not_have(void)
{
    static const char *const knobs[] = {"brightness",
                                        "contrast",
                                        "saturation",
                                        "sharpness",
                                        "hue",
                                        "sinter",
                                        "temper",
                                        "dpc_strength",
                                        "drc_strength",
                                        "defog_strength",
                                        "highlight_depress",
                                        "backlight_comp"};
    size_t i;

    for (i = 0; i < sizeof(knobs) / sizeof(knobs[0]); i++) {
        rss_isp_knob_t caps;

        memset(&caps, 0xff, sizeof(caps)); /* every field must be written */
        if (hal_isp_get_knob_caps(NULL, knobs[i], &caps) != RSS_OK)
            continue; /* not settable here: test_caps_follow_the_setters */
        CHECK(!caps.has_auto, "%s must not claim an auto mode", knobs[i]);
        CHECK(caps.enabled, "%s: IMP has no per-module enable to be false", knobs[i]);
        CHECK(!caps.overridden, "%s: nothing overrides an IMP knob", knobs[i]);
        CHECK(caps.min <= caps.neutral && caps.neutral <= caps.max, "%s: neutral %d outside %d..%d",
              knobs[i], caps.neutral, caps.min, caps.max);
    }
}

/*
 * The caps and the setters are the same fact stated twice: a knob whose setter
 * answers NOTSUP on this platform has no caps, and a knob with caps has a setter.
 * On T41 the seven below have no setter (IMP sets denoising, DPC, DRC, defog
 * and the backlight through SetModule_Ratio and the advanced attrs instead), so
 * a client must not be offered them; on T31 every knob is settable.
 *
 * Driven with a legal value: on T41 the setter must refuse before the SDK (a
 * stub reached would abort), and on T31 only the caps are asked, because a legal
 * value there would reach the SDK.
 */
static void test_caps_follow_the_setters(void)
{
    static const struct {
        const char *name;
        int (*set)(void *, int);
    } knobs[] = {
        {"sinter", hal_isp_set_sinter_strength},
        {"temper", hal_isp_set_temper_strength},
        {"dpc_strength", hal_isp_set_dpc_strength},
        {"drc_strength", hal_isp_set_drc_strength},
        {"defog_strength", hal_isp_set_defog_strength},
        {"highlight_depress", hal_isp_set_highlight_depress},
        {"backlight_comp", hal_isp_set_backlight_comp},
    };
    static const char *const always[] = {"brightness", "contrast", "saturation", "sharpness",
                                         "hue"};
    size_t i;
    rss_isp_knob_t caps;

    for (i = 0; i < sizeof(always) / sizeof(always[0]); i++)
        CHECK(hal_isp_get_knob_caps(NULL, always[i], &caps) == RSS_OK, "%s has caps", always[i]);

    for (i = 0; i < sizeof(knobs) / sizeof(knobs[0]); i++) {
        int got = hal_isp_get_knob_caps(NULL, knobs[i].name, &caps);
#if defined(PLATFORM_T41)
        CHECK(knobs[i].set(NULL, 1) == RSS_ERR_NOTSUP, "%s: T41 has no setter", knobs[i].name);
        CHECK(got == RSS_ERR_NOTSUP, "%s: no setter, so no caps (got %d)", knobs[i].name, got);
#else
        CHECK(got == RSS_OK, "%s: T31 sets it, so it has caps (got %d)", knobs[i].name, got);
#endif
    }
}

/*
 * A knob the platform does not describe answers NOTSUP rather than inventing a
 * range. ae_comp is the live example and the reason the distinction matters:
 * IMP_ISP_Tuning_SetAeComp takes a bare int with no documented bound, so the
 * table deliberately has no row for it, and a client is told "no better
 * information" rather than handed a guess.
 */
static void test_an_undescribed_knob_says_so(void)
{
    rss_isp_knob_t caps;

    CHECK(hal_isp_get_knob_caps(NULL, "ae_comp", &caps) == RSS_ERR_NOTSUP,
          "ae_comp has no documented range on this family and must not claim one");
    CHECK(hal_isp_get_knob_caps(NULL, "no_such_knob", &caps) == RSS_ERR_NOTSUP,
          "an unknown name is NOTSUP");
    CHECK(hal_isp_get_knob_caps(NULL, NULL, &caps) == RSS_ERR_INVAL, "NULL name is refused");
    CHECK(hal_isp_get_knob_caps(NULL, "brightness", NULL) == RSS_ERR_INVAL, "NULL caps is refused");
}

/*
 * The two rows whose neutral is not the midpoint, asserted by name. A client
 * that centres its control on the neutral gets these wrong unless told, and
 * "off" is a different neutral from "half".
 */
static void test_the_strengths_whose_neutral_is_off(void)
{
    rss_isp_knob_t caps;

#if defined(PLATFORM_T41)
    return; /* neither is settable on T41: test_caps_follow_the_setters */
#endif

    CHECK(hal_isp_get_knob_caps(NULL, "highlight_depress", &caps) == RSS_OK, "caps");
    CHECK(caps.neutral == 0, "highlight_depress is off at neutral, got %d", caps.neutral);

    CHECK(hal_isp_get_knob_caps(NULL, "backlight_comp", &caps) == RSS_OK, "caps");
    CHECK(caps.neutral == 0, "backlight_comp is off at neutral, got %d", caps.neutral);
    CHECK(caps.max == 10, "backlight_comp is the vendor's 0..10, got 0..%d", caps.max);
}

int main(void)
{
    test_every_knob_refuses_auto();
    test_ae_comp_refuses_auto_though_it_never_clamps();
    test_only_the_sentinel_is_refused();
    test_a_legal_value_still_reaches_the_sdk();
    test_caps_never_claim_an_auto_this_family_does_not_have();
    test_caps_follow_the_setters();
    test_an_undescribed_knob_says_so();
    test_the_strengths_whose_neutral_is_off();

    if (failures) {
        printf("test_isp_imp (%s): %d failure(s)\n", TEST_PLATFORM, failures);
        return 1;
    }
    printf("test_isp_imp (%s): ok\n", TEST_PLATFORM);
    return 0;
}

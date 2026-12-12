/*
 * Host-side test of the argument checks in the Ingenic src/hal_isp.c.
 *
 * RSS_ISP_AUTO is INT_MIN, and every setter here begins by clamping: without
 * the guard, a clamp turns INT_MIN into a perfectly ordinary 0, so
 * `set-saturation auto` answers ok and produces a greyscale image on every
 * T-series part. This suite holds the setters to the caps they publish.
 *
 * Includes the real translation unit rather than a copy, so what is tested is
 * what ships. Built once per Ingenic platform (ISP_FAMILIES in the Makefile,
 * which passes PLATFORM_* and TEST_PLATFORM): the auto guard sits above the
 * #ifdef that chooses between generations, but which knobs have a setter differs
 * by platform -- every knob on T23 and T31, no hue and fewer others on T10 to T30,
 * seven fewer on T32, T33, T40 and T41 -- and the caps must follow it on each.
 *
 * libimp is not here and is not needed: see imp_stubs.c, which all but one
 * vendor entry point resolves to and which aborts if a test ever reaches one.
 * The exception is SetBrightness, faked below, because half of what is claimed
 * here is that a legal value still arrives.
 */

#define HAL_MODULE_VIDEO 1

#include "hal_isp.c"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

/*
 * isp_get_knob_caps was added to rss_hal_ops_t after the table's last member,
 * so every member that predates it keeps its offset.
 */
_Static_assert(offsetof(rss_hal_ops_t, isp_get_knob_caps) >
                   offsetof(rss_hal_ops_t, mem_pool_virt_to_phys),
               "isp_get_knob_caps comes after every older member of rss_hal_ops_t");

/*
 * g_hal_caps is the real one: the Makefile links src/hal_caps.c, so the flags
 * the setters and the caps check are each platform's own row, not a copy.
 */

/* imp_stubs.c: set to let a call reach the SDK, which then counts it. */
extern int imp_stub_let_through;
extern int imp_stub_arrivals;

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
 * include: up to T31 it is a scalar unsigned char; on T32, T33, T40 and T41 it
 * takes the sensor and a pointer.
 */
static int g_bright_calls;
static unsigned char g_bright_last;

#if defined(HAL_ISP_PTR_ARGS)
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

#if !defined(TEST_PLATFORM)
#error "build through tests/Makefile, which defines PLATFORM_* and TEST_PLATFORM"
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
 * The caps and the setters are the same fact stated twice: a knob with caps has
 * a setter that takes a value, and a knob whose setter answers NOTSUP on this
 * platform has no caps, so a client is never offered a control the camera
 * refuses. Asked of every row of the caps table, on every platform built.
 *
 * Driven with a legal value and the stubs letting calls through: a settable
 * knob must arrive at the SDK, and a knob without caps must answer NOTSUP
 * before it.
 *
 * The count is stated per platform as well, from the vendor headers, so that a
 * knob losing both its setter and its caps together does not pass unnoticed.
 */
#if defined(PLATFORM_T23) || defined(PLATFORM_T31)
#define SETTABLE_KNOBS 12 /* every knob */
#elif defined(PLATFORM_T21)
#define SETTABLE_KNOBS 8 /* the four, sinter, temper, highlight_depress, drc_strength */
#elif defined(PLATFORM_T10) || defined(PLATFORM_T20) || defined(PLATFORM_T30)
#define SETTABLE_KNOBS 7 /* the four, sinter, temper, highlight_depress */
#else
#define SETTABLE_KNOBS 5 /* T32, T33, T40, T41: the four and hue */
#endif

static void test_caps_follow_the_setters(void)
{
    static const struct {
        const char *name;
        int (*set)(void *, int);
    } setters[] = {
        {"brightness", hal_isp_set_brightness},
        {"contrast", hal_isp_set_contrast},
        {"saturation", hal_isp_set_saturation},
        {"sharpness", hal_isp_set_sharpness},
        {"hue", hal_isp_set_hue},
        {"sinter", hal_isp_set_sinter_strength},
        {"temper", hal_isp_set_temper_strength},
        {"dpc_strength", hal_isp_set_dpc_strength},
        {"drc_strength", hal_isp_set_drc_strength},
        {"defog_strength", hal_isp_set_defog_strength},
        {"highlight_depress", hal_isp_set_highlight_depress},
        {"backlight_comp", hal_isp_set_backlight_comp},
    };
    size_t i, j;
    int settable = 0;

    for (i = 0; i < sizeof(imp_knob_caps) / sizeof(imp_knob_caps[0]); i++) {
        const char *name = imp_knob_caps[i].key;
        int (*set)(void *, int) = NULL;
        rss_isp_knob_t caps;
        int got, ret, before;

        for (j = 0; j < sizeof(setters) / sizeof(setters[0]); j++)
            if (strcmp(setters[j].name, name) == 0)
                set = setters[j].set;
        CHECK(set != NULL, "%s: a caps row with no setter in this test", name);
        if (!set)
            continue;

        got = hal_isp_get_knob_caps(NULL, name, &caps);
        before = imp_stub_arrivals + g_bright_calls;
        imp_stub_let_through = 1;
        ret = set(NULL, got == RSS_OK ? caps.neutral : 1);
        imp_stub_let_through = 0;

        if (got == RSS_OK) {
            settable++;
            CHECK(ret != RSS_ERR_NOTSUP, "%s has caps, so its setter must take a value (got %d)",
                  name, ret);
            CHECK(imp_stub_arrivals + g_bright_calls == before + 1,
                  "%s has caps, so its value must reach the SDK", name);
        } else {
            CHECK(got == RSS_ERR_NOTSUP, "%s: caps answer %d", name, got);
            CHECK(ret == RSS_ERR_NOTSUP,
                  "%s has no caps, so its setter must answer NOTSUP (got %d)", name, ret);
            CHECK(imp_stub_arrivals + g_bright_calls == before,
                  "%s has no caps, so nothing may reach the SDK", name);
        }
    }
    CHECK(settable == SETTABLE_KNOBS, "%d knobs have caps on " TEST_PLATFORM ", expected %d",
          settable, SETTABLE_KNOBS);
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

    /* Where a platform cannot set one, it has no caps: test_caps_follow_the_setters. */
    if (hal_isp_get_knob_caps(NULL, "highlight_depress", &caps) == RSS_OK)
        CHECK(caps.neutral == 0, "highlight_depress is off at neutral, got %d", caps.neutral);

    if (hal_isp_get_knob_caps(NULL, "backlight_comp", &caps) == RSS_OK) {
        CHECK(caps.neutral == 0, "backlight_comp is off at neutral, got %d", caps.neutral);
        CHECK(caps.max == 10, "backlight_comp is the vendor's 0..10, got 0..%d", caps.max);
    }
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

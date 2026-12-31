/*
 * Host-side test of the region alpha in the Ingenic src/hal_osd.c.
 *
 * On the T32 and T33 a picture region with the group's global alpha on is
 * blended whole: its transparent pixels are drawn opaque, and an empty overlay
 * the size of the frame blacks out the stream. This suite holds
 * hal_osd_show_region to the picture's own alpha there, and to the global alpha
 * for a cover and on every other platform.
 *
 * Includes the real translation unit, built once per Ingenic platform
 * (ISP_FAMILIES in the Makefile, which passes PLATFORM_* and TEST_PLATFORM).
 * The region calls are faked below: they keep what libimp would keep, a
 * region's type and the attributes it is shown with. Every other vendor entry
 * point is imp_stubs.c's, which aborts if one is reached.
 */

#define HAL_MODULE_VIDEO 1

#include "hal_osd.c"

#include <stdio.h>
#include <string.h>

static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
}

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

#define RGN 3
#define GRP 1

static IMPOSDRgnAttr fake_rgn;
static IMPOSDGrpRgnAttr fake_grp;
static int fake_get_ret;
static int fake_set_ret;

IMPRgnHandle IMP_OSD_CreateRgn(IMPOSDRgnAttr *prAttr)
{
    (void)prAttr;
    memset(&fake_rgn, 0, sizeof(fake_rgn));
    memset(&fake_grp, 0xa5, sizeof(fake_grp));
    return RGN;
}

int IMP_OSD_RegisterRgn(IMPRgnHandle handle, int grpNum, IMPOSDGrpRgnAttr *pgrAttr)
{
    (void)pgrAttr;
    return handle == RGN && grpNum == GRP ? 0 : -1;
}

int IMP_OSD_SetRgnAttr(IMPRgnHandle handle, IMPOSDRgnAttr *prAttr)
{
    if (handle != RGN)
        return -1;
    fake_rgn = *prAttr;
    return 0;
}

int IMP_OSD_GetRgnAttr(IMPRgnHandle handle, IMPOSDRgnAttr *prAttr)
{
    *prAttr = fake_rgn;
    if (handle != RGN || fake_get_ret != 0)
        return -1;
    return 0;
}

int IMP_OSD_SetGrpRgnAttr(IMPRgnHandle handle, int grpNum, IMPOSDGrpRgnAttr *pgrAttr)
{
    if (handle != RGN || grpNum != GRP || fake_set_ret != 0)
        return -1;
    fake_grp = *pgrAttr;
    return 0;
}

static int failures;

#define CHECK(cond, ...)                                                                           \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d ", TEST_PLATFORM, __LINE__);                                        \
            printf(__VA_ARGS__);                                                                   \
            printf("\n");                                                                          \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

/* What a picture region is shown with: its own alpha on the T32 and T33. */
#if defined(PLATFORM_T32) || defined(PLATFORM_T33)
#define PICTURE_ALPHA_EN 0
#else
#define PICTURE_ALPHA_EN 1
#endif

/* The order rvd makes a region in: create, register, attributes, show. */
static void make_region(rss_osd_type_t type)
{
    static const uint8_t bitmap[4];
    rss_osd_region_t region = {
        .type = type,
        .width = 640,
        .height = 360,
        .bitmap_fmt = RSS_PIXFMT_BGRA,
        .bitmap_data = type == RSS_OSD_COVER ? NULL : bitmap,
        .cover_color = 0xff000000,
    };
    int handle = -1;

    CHECK(hal_osd_create_region(NULL, &handle, &region) == 0 && handle == RGN, "create");
    CHECK(hal_osd_register_region(NULL, handle, GRP) == 0, "register");
    CHECK(hal_osd_set_region_attr(NULL, handle, &region) == 0, "set attributes");
}

static void check_shown(const char *what, int show, int layer, int alpha_en)
{
    memset(&fake_grp, 0xa5, sizeof(fake_grp));
    CHECK(hal_osd_show_region(NULL, RGN, GRP, show, layer) == 0, "%s: show", what);
    CHECK(fake_grp.gAlphaEn == alpha_en, "%s, show %d: gAlphaEn %d, want %d", what, show,
          fake_grp.gAlphaEn, alpha_en);
    CHECK(fake_grp.show == show && fake_grp.layer == layer, "%s: show %d layer %d", what,
          fake_grp.show, fake_grp.layer);
    CHECK(fake_grp.fgAlhpa == 0xff && fake_grp.bgAlhpa == 0, "%s: fg %d bg %d", what,
          fake_grp.fgAlhpa, fake_grp.bgAlhpa);
}

int main(void)
{
    /* rvd registers a region hidden and shows it once it has a picture. */
    make_region(RSS_OSD_PIC);
    check_shown("picture", 0, 1, PICTURE_ALPHA_EN);
    check_shown("picture", 1, 1, PICTURE_ALPHA_EN);

    make_region(RSS_OSD_PIC_RMEM);
    check_shown("rmem picture", 1, 2, PICTURE_ALPHA_EN);

    /* The privacy cover, off and on. */
    make_region(RSS_OSD_COVER);
    check_shown("cover", 0, 0, 1);
    check_shown("cover", 1, 0, 1);

    /* A region without attributes yet has no type: not a picture. */
    make_region(RSS_OSD_PIC);
    fake_rgn.type = OSD_REG_INV;
    check_shown("region without a type", 1, 1, 1);

    /* A region whose type cannot be read may be a cover. */
    make_region(RSS_OSD_PIC);
    fake_get_ret = -1;
    check_shown("unreadable region", 1, 1, 1);
    fake_get_ret = 0;

    fake_set_ret = -1;
    CHECK(hal_osd_show_region(NULL, RGN, GRP, 1, 1) != 0, "a refused show is reported");
    fake_set_ret = 0;

    printf("%s OSD region alpha: %s\n", TEST_PLATFORM, failures ? "FAILED" : "ok");
    return failures != 0;
}

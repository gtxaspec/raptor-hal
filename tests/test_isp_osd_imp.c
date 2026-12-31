/*
 * What the HAL tells the ISP about a picture it lays over the video, for every
 * platform whose ISP can do that: the real src/hal_osd.c with the vendor call
 * recorded. The pictures are BGRA in memory on all of them, and the byte order
 * goes out as 0 on all of them. The T41 headers number the types the other way
 * round since 1.2.0, so there 0 is not called BGRA but ARGB.
 */
#include "../src/hal_osd.c"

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

static IMPIspOsdAttrAsm sent;
static int calls;

#if defined(PLATFORM_T40)
#define ARGB_TYPE(a) ((a).stsinglepicAttr.osd_argb_type)
#else
#define ARGB_TYPE(a) ((a).stsinglepicAttr.chnOSDAttr.osd_argb_type)
#endif

int IMP_ISP_Tuning_SetOsdRgnAttr(int chn, int handle, IMPIspOsdAttrAsm *attr)
{
    (void)chn;
    (void)handle;
    calls++;
    sent = *attr;
    return 0;
}

int main(void)
{
    static uint8_t pixels[32 * 16 * 4];
    rss_osd_region_t reg = {.x = 9, .y = 5, .width = 32, .height = 16, .bitmap_data = pixels};
    int bad = 0;

    if (hal_isp_osd_set_region_attr(NULL, 0, 1, 0, &reg) != 0 || calls != 1) {
        printf("FAIL %s: the attributes did not reach the ISP\n", TEST_PLATFORM);
        return 1;
    }
    if (ARGB_TYPE(sent) != 0) {
        printf("FAIL %s: byte order %d, want 0\n", TEST_PLATFORM, (int)ARGB_TYPE(sent));
        bad = 1;
    }
    if (sent.stsinglepicAttr.pic.osd_left != 8 || sent.stsinglepicAttr.pic.osd_top != 4 ||
        sent.stsinglepicAttr.pic.osd_stride != 32 * 4) {
        printf("FAIL %s: position or stride\n", TEST_PLATFORM);
        bad = 1;
    }
    if (!bad)
        printf("test_isp_osd_imp (%s): ok\n", TEST_PLATFORM);
    return bad;
}

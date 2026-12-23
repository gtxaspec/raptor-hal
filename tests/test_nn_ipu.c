/*
 * Host-side test of the Infinity6C IPU backend of the NN API: the real
 * src/hal_nn_ipu.c and src/hal_nn.c, with the runtime wrapper (ipu_rt.c)
 * replaced by one that publishes descriptors made here. Its NV12 copy, which
 * needs no device, is ipu_rt.c's own. ipu_rt.c's bring-up runs by itself against
 * a vendor library made here.
 */

#include "../src/hal_nn_ipu.c"

#define ipu_rt_open real_ipu_rt_open
#define ipu_rt_close real_ipu_rt_close
#define ipu_rt_invoke real_ipu_rt_invoke
void real_ipu_rt_close(ipu_rt *rt);
#include <dlfcn.h>
static void *fake_dlopen(const char *name, int flags);
static void *fake_dlsym(void *lib, const char *name);
#define dlopen fake_dlopen
#define dlsym fake_dlsym
#include "../src/infinity6c/ipu/ipu_rt.c"
#undef dlopen
#undef dlsym
#undef ipu_rt_open
#undef ipu_rt_close
#undef ipu_rt_invoke

#include <math.h>
#include <stdarg.h>
#include <unistd.h>

static void quiet_log(int level, const char *file, int line, const char *fmt, ...)
{
    (void)level;
    (void)file;
    (void)line;
    (void)fmt;
}

rss_hal_log_func_t rss_hal_log_fn = quiet_log;

static int failures;

#define CHECK(cond, fmt, ...)                                                                      \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__);                    \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

/* ================================================================
 * THE RUNTIME
 * ================================================================ */

#define IN_W 64
#define IN_H 32
#define PER 7 /* x y w h objectness and two classes */

static MI_IPU_TensorDescSet g_desc;
static short *g_out[IPU_MAX_HEADS];
static uint8_t g_nv12[96 * 48 * 3 / 2]; /* the device's input, room for padding */
static int g_opened, g_closed, g_open_fails, g_no_plane, g_invoke_ret;

int ipu_rt_open(ipu_rt *rt, const char *model)
{
    (void)model;
    memset(rt, 0, sizeof(*rt));
    if (g_open_fails)
        return -1;
    g_opened++;
    rt->chn_ok = 1;
    rt->desc = g_desc;
    rt->in.tensors[0].virt[0] = g_nv12;
    for (int k = 0; k < IPU_MAX_HEADS; k++)
        rt->out.tensors[k].virt[0] = g_no_plane ? NULL : g_out[k];
    return 0;
}

void ipu_rt_close(ipu_rt *rt)
{
    if (rt->chn_ok)
        g_closed++;
    rt->chn_ok = 0;
}

int ipu_rt_invoke(ipu_rt *rt)
{
    (void)rt;
    return g_invoke_ret;
}

/* Head k at stride 8 << k with `inner` INT16 a cell, the last ones padding. */
static void set_head(int k, int na, int inner)
{
    MI_IPU_TensorDesc *d = &g_desc.out[k];
    int gh = IN_H / (8 << k), gw = IN_W / (8 << k);
    int n = na * gh * gw * inner;

    memset(d, 0, sizeof(*d));
    d->fmt = MI_IPU_FMT_INT16;
    d->ndim = 5;
    d->dims[0] = 1;
    d->dims[1] = (unsigned)na;
    d->dims[2] = (unsigned)gh;
    d->dims[3] = (unsigned)gw;
    d->dims[4] = PER;
    d->bytes = (unsigned)n * 2;
    d->q_scale = 0.5f;
    d->q_zero = 3;
    free(g_out[k]);
    g_out[k] = malloc((size_t)n * 2);
    for (int i = 0; i < n; i++)
        g_out[k][i] = i % inner < PER ? (short)(i + 100 * k) : -30000;
}

static void model_reset(void)
{
    MI_IPU_TensorDesc *in = &g_desc.in[0];

    memset(&g_desc, 0, sizeof(g_desc));
    g_desc.n_in = 1;
    g_desc.n_out = 2;
    in->fmt = MI_IPU_FMT_NV12;
    in->ndim = 4;
    in->dims[0] = 1;
    in->dims[1] = IN_H;
    in->dims[2] = IN_W;
    in->dims[3] = 3;
    in->bytes = IN_W * IN_H * 3 / 2;
    set_head(0, 3, 8);
    set_head(1, 3, PER);
    g_opened = g_closed = g_open_fails = g_no_plane = g_invoke_ret = 0;
}

/* ================================================================
 * CASES
 * ================================================================ */

static void test_tensors_are_what_rai_allocates(void)
{
    rss_nn_tensor_t in, out[3];
    rss_nn_t *nn;

    model_reset();
    nn = hal_nn_load("m.img");
    CHECK(nn != NULL, "model refused");
    if (!nn)
        return;
    CHECK(!strcmp(hal_nn_backend(nn), "ipu"), "backend %s", hal_nn_backend(nn));
    CHECK(hal_nn_inputs(nn, &in, 1) == 1, "inputs");
    CHECK(in.dtype == RSS_NN_U8 && in.dims[0] == IN_H && in.dims[1] == IN_W && in.dims[2] == 3,
          "input %d x %d x %d", in.dims[0], in.dims[1], in.dims[2]);
    CHECK(in.bytes == IN_W * IN_H * 3, "input bytes %zu", (size_t)in.bytes);
    CHECK(hal_nn_outputs(nn, out, 3) == 2, "outputs");
    CHECK(out[0].dtype == RSS_NN_F32 && out[0].dims[0] == 4 && out[0].dims[1] == 8 &&
              out[0].dims[2] == 3 * PER,
          "head 0 %d x %d x %d", out[0].dims[0], out[0].dims[1], out[0].dims[2]);
    CHECK(out[1].dims[0] == 2 && out[1].dims[1] == 4, "head 1 %d x %d", out[1].dims[0],
          out[1].dims[1]);
    hal_nn_free(nn);
    CHECK(g_opened == 1 && g_closed == 1, "opened %d closed %d", g_opened, g_closed);
}

/* The device's order is anchor, row, column with padded cells; the decoder reads
 * row, column, anchor. */
static void test_heads_are_reordered_and_dequantised(void)
{
    static uint8_t rgb[IN_W * IN_H * 3];
    const void *in[1] = {rgb}, *out[3] = {0};
    rss_nn_t *nn;

    model_reset();
    nn = hal_nn_load("m.img");
    CHECK(nn && hal_nn_run(nn, in, out) == RSS_OK, "run failed");
    if (!nn || !out[1])
        return;
    for (int k = 0; k < 2; k++) {
        int gh = IN_H / (8 << k), gw = IN_W / (8 << k), inner = k ? PER : 8;
        const float *f = out[k];

        for (int a = 0; a < 3; a++)
            for (int y = 0; y < gh; y++)
                for (int x = 0; x < gw; x++)
                    for (int i = 0; i < PER; i++) {
                        short q = g_out[k][((a * gh + y) * gw + x) * inner + i];
                        float got = f[((y * gw + x) * 3 + a) * PER + i];

                        CHECK(got == (float)(q - 3) * 0.5f, "head %d a%d y%d x%d i%d: %f", k, a, y,
                              x, i, (double)got);
                    }
    }
    hal_nn_free(nn);
}

/* A flat image comes back as its own luma and chroma, full range. */
static void test_rgb_becomes_nv12(void)
{
    static const struct {
        uint8_t r, g, b, y, u, v;
    } c[] = {
        {0, 0, 0, 0, 128, 128},   {255, 255, 255, 255, 128, 128}, {128, 128, 128, 128, 128, 128},
        {255, 0, 0, 77, 85, 255}, {0, 255, 0, 149, 43, 21},       {0, 0, 255, 29, 255, 107},
    };
    static uint8_t rgb[IN_W * IN_H * 3];
    const void *in[1] = {rgb}, *out[3];
    rss_nn_t *nn;

    model_reset();
    nn = hal_nn_load("m.img");
    if (!nn)
        return;
    for (size_t n = 0; n < sizeof(c) / sizeof(c[0]); n++) {
        const uint8_t *uv = g_nv12 + IN_W * IN_H;

        for (int i = 0; i < IN_W * IN_H; i++) {
            rgb[i * 3] = c[n].r;
            rgb[i * 3 + 1] = c[n].g;
            rgb[i * 3 + 2] = c[n].b;
        }
        CHECK(hal_nn_run(nn, in, out) == RSS_OK, "run failed");
        CHECK(abs(g_nv12[0] - c[n].y) <= 1 && g_nv12[IN_W * IN_H - 1] == g_nv12[0],
              "colour %zu: y %d, want %d", n, g_nv12[0], c[n].y);
        CHECK(abs(uv[0] - c[n].u) <= 1 && abs(uv[1] - c[n].v) <= 1,
              "colour %zu: uv %d %d, want %d %d", n, uv[0], uv[1], c[n].u, c[n].v);
        CHECK(!memcmp(uv, uv + IN_W * IN_H / 2 - 2, 2), "colour %zu: last uv differs", n);
    }
    hal_nn_free(nn);
}

/* A tensor whose rows and height are padded: 64x32 as 96x48, chroma after row 48. */
static void test_a_padded_input_is_laid_out(void)
{
    static uint8_t rgb[IN_W * IN_H * 3];
    const void *in[1] = {rgb}, *out[3];
    const size_t stride = 96, rows = 48;
    rss_nn_t *nn;

    model_reset();
    g_desc.in[0].w_align = 48;
    g_desc.in[0].h_align = 48;
    g_desc.in[0].bytes = (unsigned)(stride * rows * 3 / 2);
    memset(rgb, 200, sizeof(rgb));
    memset(g_nv12, 77, sizeof(g_nv12));
    nn = hal_nn_load("m.img");
    CHECK(nn && hal_nn_run(nn, in, out) == RSS_OK, "a padded input failed");
    for (size_t i = 0; i < stride * rows; i++) {
        int want = i % stride < IN_W && i / stride < IN_H ? 200 : 0;

        if (g_nv12[i] != want) {
            CHECK(0, "luma %zu,%zu is %d", i % stride, i / stride, g_nv12[i]);
            break;
        }
    }
    for (size_t i = stride * rows; i < stride * rows * 3 / 2; i++)
        if (g_nv12[i] != 128) {
            CHECK(0, "chroma byte %zu is %d", i - stride * rows, g_nv12[i]);
            break;
        }
    hal_nn_free(nn);
}

#define REFUSED(what, change)                                                                      \
    do {                                                                                           \
        rss_nn_t *nn_;                                                                             \
        model_reset();                                                                             \
        change;                                                                                    \
        nn_ = hal_nn_load("m.img");                                                                \
        CHECK(!nn_, "%s: accepted", what);                                                         \
        CHECK(g_opened == g_closed, "%s: opened %d closed %d", what, g_opened, g_closed);          \
        hal_nn_free(nn_);                                                                          \
    } while (0)

static void test_other_models_are_refused(void)
{
    REFUSED("no runtime", g_open_fails = 1);
    REFUSED("two inputs", g_desc.n_in = 2);
    REFUSED("RGB input", g_desc.in[0].fmt = MI_IPU_FMT_U8);
    REFUSED("batch of two", g_desc.in[0].dims[0] = 2);
    REFUSED("odd width", g_desc.in[0].dims[2] = IN_W - 1);
    REFUSED("no height", g_desc.in[0].dims[1] = 0);
    REFUSED("huge input", g_desc.in[0].dims[1] = 0x7ffffffe);
    REFUSED("short input buffer", g_desc.in[0].bytes--);
    REFUSED("no heads", g_desc.n_out = 0);
    REFUSED("four heads", g_desc.n_out = 4);
    REFUSED("8-bit head", g_desc.out[1].fmt = MI_IPU_FMT_U8);
    REFUSED("4-D head", g_desc.out[1].ndim = 4);
    REFUSED("four anchors", g_desc.out[1].dims[1] = 4);
    REFUSED("two anchors", set_head(1, 2, PER));
    REFUSED("rows padded past the buffer", g_desc.in[0].w_align = 48);
    REFUSED("a senseless alignment", g_desc.in[0].h_align = 0xffffffffu);
    REFUSED("grid off the strides", g_desc.out[1].dims[3] = 5);
    REFUSED("classes differ between heads", g_desc.out[1].dims[4] = PER + 1);
    REFUSED("too many classes", g_desc.out[0].dims[4] = 0x80000000u);
    REFUSED("batch of two in a head", g_desc.out[0].dims[0] = 2);
    REFUSED("no class", g_desc.out[0].dims[4] = 5);
    REFUSED("zero point past INT16", g_desc.out[1].q_zero = 40000);
    REFUSED("no scale", g_desc.out[1].q_scale = 0.0f);
    REFUSED("negative scale", g_desc.out[1].q_scale = -0.5f);
    REFUSED("scale not a number", g_desc.out[1].q_scale = NAN);
    REFUSED("infinite scale", g_desc.out[1].q_scale = INFINITY);
    REFUSED("another cell size than the buffer's", g_desc.out[1].inner_bytes = PER * 2 + 4);
    REFUSED("short head buffer", g_desc.out[0].bytes = 3 * 4 * 8 * (PER - 1) * 2);
    REFUSED("huge grid", g_desc.out[0].dims[2] = 0x7fffffff);
}

static void test_a_failed_run_is_reported(void)
{
    static uint8_t rgb[IN_W * IN_H * 3];
    const void *in[1] = {rgb}, *out[3];
    rss_nn_t *nn;

    model_reset();
    g_no_plane = 1;
    nn = hal_nn_load("m.img");
    CHECK(nn && hal_nn_run(nn, in, out) != RSS_OK, "a run without outputs succeeded");
    hal_nn_free(nn);

    model_reset();
    g_invoke_ret = -1;
    nn = hal_nn_load("m.img");
    CHECK(nn && hal_nn_run(nn, in, out) != RSS_OK, "a failed Invoke succeeded");
    hal_nn_free(nn);
}

/* ================================================================
 * THE VENDOR LIBRARY
 *
 * One call at a time fails. What was opened before it has to be closed again,
 * once each.
 * ================================================================ */

static const char *g_fails; /* the call, library or symbol that fails */
static int g_dlopens, g_libs, g_kept, g_sys, g_dev, g_chn, g_in, g_outs;
/* the model's working buffer by GetOfflineModeStaticInfo, -1: no such call */
static long long g_static_info;
static unsigned int g_work_buf;
static int g_flushed;

static int vendor(const char *call, int *count, int step)
{
    if (g_fails && !strcmp(g_fails, call))
        return 9;
    *count += step;
    return 0;
}

static int v_sys_init(unsigned short soc)
{
    (void)soc;
    return vendor("MI_SYS_Init", &g_sys, 1);
}

static int v_sys_exit(unsigned short soc)
{
    (void)soc;
    return vendor("MI_SYS_Exit", &g_sys, -1);
}

static int v_flush(void *va, unsigned int size)
{
    (void)va;
    (void)size;
    g_flushed++;
    return 0;
}

static int v_static_info(MI_IPU_ReadFn read, char *model, unsigned int *info)
{
    int none = 0;

    (void)read;
    (void)model;
    info[0] = (unsigned int)g_static_info;
    return vendor("MI_IPU_GetOfflineModeStaticInfo", &none, 0);
}

static int v_create_device(MI_IPU_DevAttr *attr, MI_IPU_ReadFn read, char *fw, unsigned int size)
{
    g_work_buf = attr->work_buf_bytes;
    (void)read;
    (void)fw;
    (void)size;
    return vendor("MI_IPU_CreateDevice", &g_dev, 1);
}

static int v_destroy_device(void)
{
    return vendor("MI_IPU_DestroyDevice", &g_dev, -1);
}

static int v_create_chn(unsigned int *chn, MI_IPU_ChnAttr *attr, MI_IPU_ReadFn read, char *model)
{
    (void)attr;
    (void)read;
    (void)model;
    *chn = 0;
    return vendor("MI_IPU_CreateCHN", &g_chn, 1);
}

static int v_destroy_chn(unsigned int chn)
{
    (void)chn;
    return vendor("MI_IPU_DestroyCHN", &g_chn, -1);
}

static int v_desc(unsigned int chn, MI_IPU_TensorDescSet *set)
{
    int none = 0;

    (void)chn;
    *set = g_desc;
    return vendor("MI_IPU_GetInOutTensorDesc", &none, 0);
}

static int v_get_in(unsigned int chn, MI_IPU_TensorVector *in)
{
    (void)chn;
    in->tensors[0].virt[0] = g_nv12;
    return vendor("MI_IPU_GetInputTensors", &g_in, 1);
}

static int v_put_in(unsigned int chn, MI_IPU_TensorVector *in)
{
    (void)chn;
    (void)in;
    return vendor("MI_IPU_PutInputTensors", &g_in, -1);
}

static int v_get_out(unsigned int chn, MI_IPU_TensorVector *out)
{
    (void)chn;
    for (int k = 0; k < 2; k++)
        out->tensors[k].virt[0] = g_out[k];
    return vendor("MI_IPU_GetOutputTensors", &g_outs, 1);
}

static int v_put_out(unsigned int chn, MI_IPU_TensorVector *out)
{
    (void)chn;
    (void)out;
    return vendor("MI_IPU_PutOutputTensors", &g_outs, -1);
}

static int v_invoke(unsigned int chn, MI_IPU_TensorVector *in, MI_IPU_TensorVector *out)
{
    int none = 0;

    (void)chn;
    (void)in;
    (void)out;
    return vendor("MI_IPU_Invoke", &none, 0);
}

static const struct {
    const char *name;
    void *fn;
} g_syms[] = {
    {"MI_SYS_Init", (void *)v_sys_init},
    {"MI_SYS_Exit", (void *)v_sys_exit},
    {"MI_SYS_FlushInvCache", (void *)v_flush},
    {"MI_IPU_CreateDevice", (void *)v_create_device},
    {"MI_IPU_DestroyDevice", (void *)v_destroy_device},
    {"MI_IPU_CreateCHN", (void *)v_create_chn},
    {"MI_IPU_DestroyCHN", (void *)v_destroy_chn},
    {"MI_IPU_GetInOutTensorDesc", (void *)v_desc},
    {"MI_IPU_GetInputTensors", (void *)v_get_in},
    {"MI_IPU_PutInputTensors", (void *)v_put_in},
    {"MI_IPU_GetOutputTensors", (void *)v_get_out},
    {"MI_IPU_PutOutputTensors", (void *)v_put_out},
    {"MI_IPU_Invoke", (void *)v_invoke},
};
static const char *g_no_symbol;

static void *fake_dlopen(const char *name, int flags)
{
    (void)flags;
    g_dlopens++;
    return vendor(name, &g_libs, 1) ? NULL : g_nv12;
}

static void *fake_dlsym(void *lib, const char *name)
{
    (void)lib;
    for (size_t i = 0; i < sizeof(g_syms) / sizeof(g_syms[0]); i++)
        if (!strcmp(g_syms[i].name, name) && (!g_no_symbol || strcmp(g_no_symbol, name)))
            return g_syms[i].fn;
    if (g_static_info >= 0 && !strcmp(name, "MI_IPU_GetOfflineModeStaticInfo"))
        return (void *)v_static_info;
    return NULL;
}

#define ALL_CLOSED(what)                                                                           \
    CHECK(g_libs == g_kept && !g_sys && !g_dev && !g_chn && !g_in && !g_outs,                      \
          "%s: left %d libs, %d sys, %d dev, %d chn, %d in, %d out", what, g_libs, g_sys, g_dev,   \
          g_chn, g_in, g_outs)

static void test_a_vendor_call_that_fails_closes_the_rest(void)
{
    static const char *const calls[] = {
        "libcam_os_wrapper.so",
        "libcam_fs_wrapper.so",
        "libmi_common.so",
        "libmi_sys.so",
        "libmi_ipu.so",
        "MI_SYS_Init",
        "MI_IPU_CreateDevice",
        "MI_IPU_CreateCHN",
        "MI_IPU_GetInOutTensorDesc",
        "MI_IPU_GetInputTensors",
        "MI_IPU_GetOutputTensors",
    };
    static ipu_rt rt;

    model_reset();
    g_static_info = -1;
    CHECK(!g_dlopens, "a library was loaded before a model");
    for (size_t i = 0; i < sizeof(calls) / sizeof(calls[0]); i++) {
        g_fails = calls[i];
        g_kept = i < N_LIB ? (int)i : N_LIB; /* the ones before it are in, and stay */
        CHECK(real_ipu_rt_open(&rt, "m.img") == -1, "%s failed and open did not", calls[i]);
        ALL_CLOSED(calls[i]);
    }
    g_fails = NULL;
    CHECK(g_dlopens == 2 * N_LIB, "%d dlopen calls: each fails once and is opened once", g_dlopens);
    g_dlopens = 0;
    for (size_t i = 0; i < sizeof(g_syms) / sizeof(g_syms[0]); i++) {
        g_no_symbol = g_syms[i].name;
        CHECK(real_ipu_rt_open(&rt, "m.img") == -1, "opened without %s", g_no_symbol);
        ALL_CLOSED(g_no_symbol);
    }
    g_no_symbol = NULL;

    CHECK(real_ipu_rt_open(&rt, "m.img") == 0, "open");
    g_flushed = 0;
    CHECK(real_ipu_rt_invoke(&rt) == 0, "Invoke");
    CHECK(g_flushed == 3, "%d cache flushes for one input and two outputs", g_flushed);
    g_fails = "MI_IPU_Invoke";
    CHECK(real_ipu_rt_invoke(&rt) == -1, "Invoke failed and nobody said so");
    g_fails = NULL;
    real_ipu_rt_close(&rt);
    ALL_CLOSED("close");
    CHECK(!g_dlopens, "loaded libraries that were in already");
}

/* The model says how large a working buffer it needs. A library or a model that
 * does not say gets 4 MiB. One that asks for more than any model needs is
 * damaged, and the driver must not see it. */
static void test_the_working_buffer_is_the_models(void)
{
    static const struct {
        int info;
        const char *fails;
        unsigned int want;
    } c[] = {
        {0x196000, NULL, 0x196000},
        {0, NULL, 4u << 20},
        {-1, NULL, 4u << 20},
        {0x196000, "MI_IPU_GetOfflineModeStaticInfo", 4u << 20},
    };
    static ipu_rt rt;

    model_reset();
    for (size_t i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        g_static_info = c[i].info;
        g_fails = c[i].fails;
        CHECK(real_ipu_rt_open(&rt, "m.img") == 0, "case %zu: open", i);
        CHECK(g_work_buf == c[i].want, "case %zu: %#x bytes, want %#x", i, g_work_buf, c[i].want);
        real_ipu_rt_close(&rt);
    }
    g_fails = NULL;

    static const unsigned int large[] = {(64u << 20) + 1, 0x7fffffff, 0xffffffff};

    g_static_info = 64 << 20;
    CHECK(real_ipu_rt_open(&rt, "m.img") == 0, "64 MiB refused");
    real_ipu_rt_close(&rt);
    for (size_t i = 0; i < sizeof(large) / sizeof(large[0]); i++) {
        g_static_info = large[i];
        g_work_buf = 0;
        CHECK(real_ipu_rt_open(&rt, "m.img") == -1, "%#x bytes accepted", large[i]);
        CHECK(!g_work_buf, "%#x bytes reached the driver", large[i]);
        ALL_CLOSED("a working buffer too large");
    }
    g_static_info = -1;
}

/* What the library reads the model through: all of what it asked for, or -1. */
static void test_the_model_is_read_whole(void)
{
    char path[] = "/tmp/test_nn_ipu.XXXXXX", none[] = "", buf[8] = "";
    int fd = mkstemp(path);

    if (fd < 0 || write(fd, "0123456789", 10) != 10) {
        perror(path);
        exit(1);
    }
    close(fd);
    CHECK(read_cb(buf, 6, 4, path) == 0 && !memcmp(buf, "6789", 4), "read %.4s", buf);
    CHECK(read_cb(buf, 7, 4, path) == -1, "a short read passed");
    CHECK(read_cb(buf, -1, 4, path) == -1, "a negative offset");
    CHECK(read_cb(buf, 0, -1, path) == -1, "a negative size");
    CHECK(read_cb(buf, 0, 4, none) == -1, "no path");
    CHECK(read_cb(buf, 0, 0, none) == 0, "nothing asked for");
    unlink(path);
    CHECK(read_cb(buf, 0, 4, path) == -1, "no file");
}

int main(void)
{
    test_tensors_are_what_rai_allocates();
    test_heads_are_reordered_and_dequantised();
    test_rgb_becomes_nv12();
    test_a_padded_input_is_laid_out();
    test_other_models_are_refused();
    test_a_failed_run_is_reported();
    test_a_vendor_call_that_fails_closes_the_rest();
    test_the_working_buffer_is_the_models();
    test_the_model_is_read_whole();
    for (int k = 0; k < IPU_MAX_HEADS; k++)
        free(g_out[k]);

    if (failures) {
        printf("test_nn_ipu: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_nn_ipu: ok\n");
    return 0;
}

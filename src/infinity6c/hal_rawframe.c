/*
 * hal_rawframe.c -- raw NV12 frames of the sub stream for a reader in this
 * process (rvd's nn ring and its save command)
 *
 * As a VENC cascade off the main one the sub stream holds no SCL port, so its
 * frames come from a spare port set to its size, taken when the frame depth goes
 * above 0 and given back at 0. With RSS_I6C_SUB_SOURCE=port it has a port of its
 * own, which feeds the encoder whole uncompressed frames, and the reader shares
 * those: no second port and no more buffers. The main stream's port feeds the
 * encoder's ring compressed and has no readable frames: it answers
 * RSS_ERR_NOTSUP.
 *
 * One channel, one frame at a time. The calls for a channel come from one
 * thread, as rvd makes them; opening and closing are safe against another
 * channel's (raw_lock), and taking the port against a snapshot's
 * (i6c_fs_take_port).
 *
 * An open reader keeps the depth it was opened with. On a stream's own port a
 * depth above 1, which rvd does not ask for, is 1 again once the stream restarts.
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: MIT
 */

#include "i6c_internal.h"
#include "infinity6c_state.h"

#include <pthread.h>
#include <sys/select.h>

#define I6C_RAW_WAIT_S 1

/* st->raw belongs to one channel at a time: who has it is settled under this. */
static pthread_mutex_t raw_lock = PTHREAD_MUTEX_INITIALIZER;

/*
 * What MI_SYS_ChnOutputPortGetBuf fills in, the fields read here. Measured on
 * SDK drop 1230, whose record is 488 bytes; the tail leaves room for a longer
 * one. Addresses are the target's 32 bits.
 */
typedef struct {
    uint64_t pts; /* us */
    uint8_t rsvd0[8];
    uint32_t type;
    uint8_t rsvd1[36];
    uint16_t width;
    uint16_t height;
    uint32_t virt[3];
    uint64_t phys[3];
    uint32_t stride[3];
    uint8_t rsvd2[916];
} i6c_buf_info_t;

#define I6C_BUF_FRAME 1

_Static_assert(offsetof(i6c_buf_info_t, type) == 0x10, "type");
_Static_assert(offsetof(i6c_buf_info_t, width) == 0x38, "width");
_Static_assert(offsetof(i6c_buf_info_t, virt) == 0x3c, "virt");
_Static_assert(offsetof(i6c_buf_info_t, phys) == 0x48, "phys");
_Static_assert(offsetof(i6c_buf_info_t, stride) == 0x60, "stride");
_Static_assert(sizeof(i6c_buf_info_t) == 1024, "size");

static mi3_chn_port_t raw_port(const infinity6c_raw_t *raw)
{
    return (mi3_chn_port_t){.mod_id = MI3_MODULE_ID_SCL,
                            .dev_id = I6C_SCL_DEV,
                            .chn_id = I6C_SCL_CHN,
                            .port_id = (uint32_t)raw->port};
}

static void raw_close(infinity6c_state_t *st, int chn)
{
    infinity6c_raw_t *raw = &st->raw;

    if (raw->depth <= 0 || raw->chn != chn)
        return;
    if (raw->held)
        st->sys.put_buf(raw->handle);
    if (raw->fd >= 0)
        st->sys.close_fd(raw->fd);
    /* The stream's own port goes on feeding its encoder. */
    i6c_set_output_depth(st, MI3_MODULE_ID_SCL, I6C_SCL_DEV, I6C_SCL_CHN, (unsigned int)raw->port,
                         0, 3);
    if (!raw->shared)
        i6c_fs_release_port(st, raw->port);
    free(raw->packed);
    memset(raw, 0, sizeof(*raw));
}

void i6c_raw_close(infinity6c_state_t *st, int chn)
{
    pthread_mutex_lock(&raw_lock);
    raw_close(st, chn);
    pthread_mutex_unlock(&raw_lock);
}

static int raw_open(infinity6c_state_t *st, int chn, int depth)
{
    infinity6c_raw_t *raw = &st->raw;
    int own = st->fs_port_of[chn];
    unsigned short w = own >= 0 ? st->fs[own].width : st->fs[chn].sub_w;
    unsigned short h = own >= 0 ? st->fs[own].height : st->fs[chn].sub_h;
    mi3_chn_port_t port;
    int ret;

    if (raw->depth > 0)
        return raw->chn == chn ? RSS_OK : RSS_ERR_BUSY;
    if (!w || !h || w % 2 || h % 2)
        return RSS_ERR_INVAL;
    if (own >= 0 && st->fs[own].pixfmt != MI3_SYS_PIXEL_FRAME_YUV_SEMIPLANAR_420)
        return RSS_ERR_NOTSUP;

    /* From the top: the low ports are the ones wide enough for a full-size snapshot. */
    ret = own >= 0 ? own : i6c_fs_take_port(st, w, h, MI3_SYS_PIXEL_FRAME_YUV_SEMIPLANAR_420, true);
    if (ret < 0) {
        HAL_LOG_ERR("fs chn %d: no SCL output port for %ux%u raw frames: %d", chn, w, h, ret);
        return ret;
    }
    raw->chn = chn;
    raw->port = ret;
    raw->shared = own >= 0;
    raw->depth = depth;
    raw->width = w;
    raw->height = h;
    raw->fd = -1;
    raw->packed = malloc((size_t)w * h * 3 / 2);
    if (!raw->packed) {
        raw_close(st, chn);
        return RSS_ERR_NOMEM;
    }

    /* The reader's frames plus two for the scaler to go on writing. Without the
     * depth no frame ever reaches a reader, so here a refusal is an error. A
     * shared port is started and stopped with its stream, not from here. */
    port = raw_port(raw);
    ret = raw->shared ? RSS_OK : i6c_fs_enable_port(st, raw->port);
    if (ret == RSS_OK) {
        ret = st->sys.get_fd(&port, &raw->fd);
        if (ret == 0 && raw->fd < 0)
            ret = RSS_ERR_IO;
        if (ret != 0)
            raw->fd = -1; /* not ours to close */
    }
    if (ret == RSS_OK)
        ret = st->sys.set_output_depth(I6C_SOC_ID, &port, (uint32_t)depth, (uint32_t)depth + 2);
    if (ret != RSS_OK) {
        HAL_LOG_ERR("fs chn %d: cannot read SCL port %d: %d", chn, raw->port, ret);
        raw_close(st, chn);
        return RSS_ERR_IO;
    }
    HAL_LOG_INFO("infinity6c: fs chn %d %s SCL port %d for %ux%u raw frames", chn,
                 raw->shared ? "shares its" : "takes", raw->port, w, h);
    return RSS_OK;
}

int hal_fs_set_frame_depth(void *ctx, int chn, int depth)
{
    int ret;

    I6C_ENTER(ctx, chn, st);

    if (depth <= 0) {
        i6c_raw_close(st, chn);
        return RSS_OK;
    }
    if ((!st->fs[chn].shadow && st->fs_port_of[chn] < 0) || !st->sys.get_buf || !st->sys.put_buf ||
        !st->sys.get_fd || !st->sys.close_fd || !st->sys.set_output_depth)
        return RSS_ERR_NOTSUP;

    pthread_mutex_lock(&raw_lock);
    ret = raw_open(st, chn, depth);
    pthread_mutex_unlock(&raw_lock);
    return ret;
}

int hal_fs_get_frame_depth(void *ctx, int chn, int *depth)
{
    I6C_ENTER(ctx, chn, st);

    if (!depth)
        return RSS_ERR_INVAL;
    *depth = st->raw.chn == chn ? st->raw.depth : 0;
    return RSS_OK;
}

/* The frame as one packed NV12 image: MI's own buffer when it is one, else a copy. */
static void *raw_packed(infinity6c_raw_t *raw, const i6c_buf_info_t *bi)
{
    const uint8_t *y = (const uint8_t *)(uintptr_t)bi->virt[0];
    const uint8_t *uv = (const uint8_t *)(uintptr_t)bi->virt[1];
    size_t w = raw->width, h = raw->height;

    if (bi->stride[0] == w && bi->stride[1] == w && uv == y + w * h)
        return (void *)(uintptr_t)y;
    for (size_t i = 0; i < h; i++)
        memcpy(raw->packed + i * w, y + i * bi->stride[0], w);
    for (size_t i = 0; i < h / 2; i++)
        memcpy(raw->packed + (h + i) * w, uv + i * bi->stride[1], w);
    return raw->packed;
}

int hal_fs_get_frame(void *ctx, int chn, void **frame_data, rss_frame_info_t *info)
{
    struct timeval tv = {.tv_sec = I6C_RAW_WAIT_S};
    infinity6c_raw_t *raw;
    mi3_chn_port_t port;
    i6c_buf_info_t bi;
    fd_set fds;
    int ret;

    I6C_ENTER(ctx, chn, st);
    raw = &st->raw;

    if (!frame_data || !info || raw->depth <= 0 || raw->chn != chn || raw->held)
        return RSS_ERR_INVAL;

    FD_ZERO(&fds);
    FD_SET(raw->fd, &fds);
    if (select(raw->fd + 1, &fds, NULL, NULL, &tv) <= 0)
        return RSS_ERR_TIMEOUT;

    memset(&bi, 0, sizeof(bi));
    port = raw_port(raw);
    if ((ret = st->sys.get_buf(&port, &bi, &raw->handle)) != 0) {
        HAL_LOG_DBG("MI_SYS_ChnOutputPortGetBuf(port %d) failed: %d", raw->port, ret);
        return RSS_ERR_IO;
    }
    if (bi.type != I6C_BUF_FRAME || bi.width != raw->width || bi.height != raw->height ||
        !bi.virt[0] || !bi.virt[1] || bi.stride[0] < raw->width || bi.stride[1] < raw->width) {
        HAL_LOG_ERR("fs chn %d: not a %ux%u NV12 frame (type %u, %ux%u, stride %u)", chn,
                    raw->width, raw->height, bi.type, bi.width, bi.height, bi.stride[0]);
        st->sys.put_buf(raw->handle);
        return RSS_ERR_IO;
    }
    raw->held = true;

    memset(info, 0, sizeof(*info));
    info->width = raw->width;
    info->height = raw->height;
    info->pixfmt = RSS_PIXFMT_NV12;
    info->timestamp = (int64_t)bi.pts;
    info->phys_addr = (uint32_t)bi.phys[0];
    info->virt_addr = raw_packed(raw, &bi);
    info->size = (uint32_t)raw->width * raw->height * 3 / 2;
    *frame_data = raw;
    return RSS_OK;
}

int hal_fs_release_frame(void *ctx, int chn, void *frame_data)
{
    infinity6c_raw_t *raw;
    int ret;

    I6C_ENTER(ctx, chn, st);
    raw = &st->raw;

    if (frame_data != raw || raw->chn != chn || !raw->held)
        return RSS_ERR_INVAL;
    raw->held = false;
    if ((ret = st->sys.put_buf(raw->handle)) != 0) {
        HAL_LOG_ERR("MI_SYS_ChnOutputPortPutBuf(port %d) failed: %d", raw->port, ret);
        return RSS_ERR_IO;
    }
    return RSS_OK;
}

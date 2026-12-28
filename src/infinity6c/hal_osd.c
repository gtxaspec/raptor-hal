/*
 * infinity6c/hal_osd.c -- OSD/overlay ops for Infinity6C, over MI_RGN (MI 3.0).
 *
 * Regions are created once, attached per channel port, and their bitmaps
 * replaced in place; the two things MI 3.0 does differently from MI 2.x are
 * written out here.
 *
 * WHERE THE OVERLAY ATTACHES
 *
 * Two places, chosen by what the region is rather than which stream asked for it.
 * Both are overlay paths in the vendor RGN documentation's per-chip table, which
 * also settles the split: the scaler has cover layers and the encoder does not.
 *
 * Text and images go on the stream's own VENC input port (MI3_MODULE_ID_VENC,
 * port 0). That is the first point a stream's frame exists apart from every
 * other's, and it is the reason not to use the scaler port here: a second H.26x
 * stream is ringed off the first (see i6c_bind_scl_to_venc), so anything overlaid
 * on the shared scaler port arrives in the second stream as well, scaled by the
 * cascade -- board-checked as a legible timestamp on the main and a four-times
 * smaller copy of it above the sub's own. Per-channel attach gives each stream
 * exactly its own regions, at its own size.
 *
 * Covers go on the scaler output port that feeds the stream, the port recorded in
 * osd_src_port[] as rvd's FS -> OSD bind names it, because the encoder has no
 * cover layer to put one on (VENC0's cover layer count is NA in that table). Here
 * the cascade works in our favour: a cover on the scaler port is upstream of the
 * ring, so one privacy mask covers every stream, which is what a privacy mask has
 * to do. A cascaded stream therefore needs no cover of its own and gets none --
 * its osd_src_port names a shadow framesource rather than a live port.
 *
 * A snapshot is the one picture that cover does not reach: a JPEG channel is fed
 * from a scaler port of its own (hal_enc_register_channel), beside the ring rather
 * than below it. So a cover goes on that port too, for as long as the snapshot
 * channel holds it. See i6c_osd_cover_snapshot.
 *
 * The earlier reading of this backend, that MI_RGN refuses a ring-fed VENC channel
 * and so only the scaler would do, came from an attach rejected with RGN
 * ILLEGAL_PARAM while the region was ARGB8888 -- a format no path on this part
 * accepts (see i6c_osd_probe_pixfmt). It was the format being refused, not the
 * module.
 *
 * WHY ATTACH IS DEFERRED
 *
 * rvd creates and registers every region before the port or channel that carries
 * a stream is live. register_region records the intent; i6c_osd_flush_pending
 * performs the attach from i6c_bind_scl_to_venc, once there is something to
 * attach to.
 *
 * The SoC id leads every MI_RGN call (I6C_SOC_ID).
 *
 * Copyright (C) 2026 Thingino Project
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "infinity6c_state.h"

#include <stdlib.h>
#include <string.h>

/*
 * No HAL_MODULE_VIDEO guard, deliberately: the Makefile passes that flag only to
 * hal_common_{video,audio}.o, so a guard here would compile the file away and
 * the ops table would fail to link. Membership in VIDEO_SRCS keeps it out of the
 * audio archive.
 */

static infinity6c_state_t *osd_state(void *ctx)
{
    rss_hal_ctx_t *hal = (rss_hal_ctx_t *)ctx;

    return hal ? (infinity6c_state_t *)hal->platform : NULL;
}

static unsigned int i6c_osd_bpp(mi3_rgn_pixel_format_t fmt)
{
    return fmt == MI3_RGN_PIXEL_FORMAT_ARGB8888 ? 4 : 2;
}

static const char *i6c_osd_fmt_name(mi3_rgn_pixel_format_t fmt)
{
    switch (fmt) {
    case MI3_RGN_PIXEL_FORMAT_ARGB8888:
        return "ARGB8888";
    case MI3_RGN_PIXEL_FORMAT_ARGB4444:
        return "ARGB4444";
    case MI3_RGN_PIXEL_FORMAT_ARGB1555:
        return "ARGB1555";
    default:
        return "?";
    }
}

static infinity6c_osd_region_t *i6c_osd_region(infinity6c_state_t *st, int handle)
{
    if (!st || handle < 0 || handle >= I6C_OSD_REGION_MAX)
        return NULL;
    if (!st->osd[handle].used)
        return NULL;

    return &st->osd[handle];
}

/*
 * The port a region attaches to, and whether that port is an encoder input
 * rather than a scaler output. The region's type decides, not its stream.
 *
 * A cover goes on the scaler port feeding the stream -- the port rvd's FS -> OSD
 * bind recorded in osd_src_port[], which is the whole reason that array exists --
 * because the scaler is the only module on this part with cover layers. A cover on
 * a cascaded stream has no port of its own to go on: osd_src_port names a shadow
 * framesource, not a live one. It needs none, since a cover on the scaler port is
 * upstream of the ring the cascade is fed by and so reaches every stream already.
 *
 * Everything else goes on the stream's own VENC input port, which is where its
 * frame first exists apart from any other stream's. Overlaying text on the scaler
 * port instead would put the main stream's glyphs, scaled by the cascade, into the
 * sub as well as the sub's own.
 *
 * Returns false while the chosen target does not exist yet, which is the normal
 * case during rvd's OSD setup and the reason attach is deferred.
 */
static bool i6c_osd_target_port(infinity6c_state_t *st, const infinity6c_osd_region_t *r,
                                mi3_chn_port_t *port, bool *on_venc)
{
    int grp = r->grp;
    int src;

    if (!st || grp < 0 || grp >= I6C_MAX_CHN)
        return false;

    memset(port, 0, sizeof(*port));

    if (r->type != RSS_OSD_COVER) {
        if (!st->enc[grp].created)
            return false;

        port->mod_id = MI3_MODULE_ID_VENC;
        port->dev_id = st->enc[grp].device;
        port->chn_id = (unsigned int)grp;
        port->port_id = 0;
        *on_venc = true;
        return true;
    }

    src = st->osd_src_port[grp];
    if (src < 0 || src >= I6C_MAX_CHN || st->fs[src].shadow)
        return false;

    port->mod_id = MI3_MODULE_ID_SCL;
    port->dev_id = I6C_SCL_DEV;
    port->chn_id = I6C_SCL_CHN;
    port->port_id = (unsigned int)src;
    *on_venc = false;

    return true;
}

/*
 * A cover's colour, from rvd's 0xAARRGGBB to the VYU444 word MI_RGN wants: V in
 * bits 23-16, Y in 15-8, U in 7-0. Passing the caller's RGB through unconverted
 * turns the usual opaque black into a flat green, 0x000000 being Y=0 U=0 V=0.
 * BT.601 studio swing, matching the range the encoder is fed.
 */
static unsigned int i6c_osd_cover_vyu(unsigned int argb)
{
    int r = (int)((argb >> 16) & 0xff);
    int g = (int)((argb >> 8) & 0xff);
    int b = (int)(argb & 0xff);
    int y = (((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
    int u = (((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128);
    int v = (((112 * r - 94 * g - 18 * b + 128) >> 8) + 128);

    y = y < 0 ? 0 : (y > 255 ? 255 : y);
    u = u < 0 ? 0 : (u > 255 ? 255 : u);
    v = v < 0 ? 0 : (v > 255 ? 255 : v);

    return ((unsigned int)v << 16) | ((unsigned int)y << 8) | (unsigned int)u;
}

/*
 * Fill the per-channel display attr MI wants from a tracked region. frame_w and
 * frame_h are the size of the frame at the target port, needed only to scale a
 * cover; pass zero where there is no cover to place.
 */
static void i6c_osd_fill_chn(const infinity6c_osd_region_t *r, mi3_rgn_chn_param_t *chn,
                             unsigned int frame_w, unsigned int frame_h)
{
    memset(chn, 0, sizeof(*chn));
    chn->show = r->show ? 1 : 0;
    chn->point.x = (unsigned int)r->x;
    chn->point.y = (unsigned int)r->y;

    if (r->type == RSS_OSD_COVER) {
        /*
         * A cover's size is not in pixels: it is a fraction of the frame in
         * 8192ths, so a full-frame cover is 8192x8192 whatever the stream's
         * dimensions. Handing MI the pixel count instead scales the cover by
         * frame/8192 -- a 2560x1920 stream asking to be covered entirely got a box
         * over the top-left third of it. The starting point *is* in pixels, which
         * the documentation leaves implicit and only a cover placed away from the
         * origin would expose.
         */
        chn->cover_chn_port.layer = (unsigned int)r->layer;
        chn->cover_chn_port.size.width =
            frame_w ? (unsigned int)r->width * 8192u / frame_w : (unsigned int)r->width;
        chn->cover_chn_port.size.height =
            frame_h ? (unsigned int)r->height * 8192u / frame_h : (unsigned int)r->height;
        chn->cover_chn_port.color = i6c_osd_cover_vyu(r->cover_color);
        return;
    }

    chn->osd_chn_port.layer = (unsigned int)r->layer;
    /*
     * PIXEL_ALPHA, not CONSTANT_ALPHA: the bitmap's own alpha channel is what
     * blends antialiased glyph edges, and constant alpha replaces it with one
     * value for the whole rectangle -- which, since rvd sends bg_alpha 0 for text
     * regions, would paint every overlay fully transparent. MI 2.x had the same
     * choice as a bool; MI 3.0 names it an alpha mode. argb1555_alpha is
     * {background, foreground}, applied per pixel
     * according to the bitmap's alpha. A caller wanting a uniform-alpha rectangle
     * wants a COVER region, which is the branch above.
     */
    chn->osd_chn_port.osd_alpha_attr.alpha_mode = MI3_RGN_PIXEL_ALPHA;
    chn->osd_chn_port.osd_alpha_attr.alpha_para.argb1555_alpha.bg_alpha = r->bg_alpha;
    chn->osd_chn_port.osd_alpha_attr.alpha_para.argb1555_alpha.fg_alpha = r->fg_alpha;
}

/*
 * Ask the driver which pixel format it will accept, once.
 *
 * The accepted set is decided in mi_rgn.ko and cannot be
 * known statically, so probe by creating and destroying a 2x2 region,
 * cheapest-conversion-first. RSS_I6C_OSD_PIXFMT narrows the list for bring-up.
 *
 * ARGB8888 is not a candidate on this part, even though it is the one format that
 * needs no conversion from rvd's BGRA. The RGN chapter of the vendor
 * documentation gives a per-chip table of formats each overlay path accepts, and
 * for this one (Maruko) every path -- SCL0-3, VENC0, JPE0, DISP0 -- lists
 * ARGB1555, ARGB4444, I2, I4 and I8 as supported and ARGB8888 and RGB565 as not.
 * The probe cannot discover that: MI_RGN_Create *accepts* an ARGB8888 region, and
 * the format only fails later, in the blend. It fails by hanging rather than by
 * complaining -- the attached port stops draining, VIF parks in
 * MI_SYS_InferGraph_EnsureInputPortFifoEmpty, and every stream on the device
 * stalls -- and it does so only at some frame sizes, which makes an unsupported
 * format look like a resolution limit.
 */
static int i6c_osd_probe_pixfmt(infinity6c_state_t *st)
{
    static const mi3_rgn_pixel_format_t tries[] = {MI3_RGN_PIXEL_FORMAT_ARGB4444,
                                                   MI3_RGN_PIXEL_FORMAT_ARGB1555};
    const unsigned int probe_handle = I6C_OSD_REGION_MAX;
    const char *want = getenv("RSS_I6C_OSD_PIXFMT");
    unsigned int i;

    if (st->rgn_fmt_known)
        return RSS_OK;

    for (i = 0; i < sizeof(tries) / sizeof(tries[0]); i++) {
        mi3_rgn_attr_t cnf;
        int ret;

        if (want && want[0] && strcmp(want, i6c_osd_fmt_name(tries[i])) != 0)
            continue;

        memset(&cnf, 0, sizeof(cnf));
        cnf.type = MI3_RGN_TYPE_OSD;
        cnf.pixel_fmt = tries[i];
        cnf.size.width = 2;
        cnf.size.height = 2;

        ret = st->rgn.create(I6C_SOC_ID, probe_handle, &cnf);
        if (ret) {
            /* INFO not DBG: a rejected probe makes mi_rgn.ko print its own
             * "Check osd attr error" to the kernel log, and this is the line that
             * explains it. Once per rejected format per boot. */
            HAL_LOG_INFO("osd: %s rejected by MI_RGN_Create: %#x "
                         "(the kernel's \"Check osd attr error\" is this probe)",
                         i6c_osd_fmt_name(tries[i]), (unsigned int)ret);
            continue;
        }

        st->rgn.destroy(I6C_SOC_ID, probe_handle);
        st->rgn_fmt = tries[i];
        st->rgn_fmt_known = true;
        HAL_LOG_INFO("osd: using %s%s", i6c_osd_fmt_name(tries[i]),
                     want && want[0] ? " (RSS_I6C_OSD_PIXFMT)" : "");
        return RSS_OK;
    }

    if (want && want[0])
        HAL_LOG_ERR("osd: RSS_I6C_OSD_PIXFMT=%s matched no probeable format, or MI_RGN_Create "
                    "rejected it (ARGB4444 or ARGB1555)",
                    want);
    else
        HAL_LOG_ERR("osd: MI_RGN_Create rejected every pixel format tried "
                    "(ARGB4444, ARGB1555)");
    return RSS_ERR_NOTSUP;
}

/* Bring MI_RGN up on first use. */
static int i6c_osd_ensure_init(infinity6c_state_t *st)
{
    int ret;

    if (!st->rgn_loaded) {
        ret = i6c_rgn_load(&st->rgn);
        if (ret) {
            /* i6c_rgn_load logs which symbol or library was missing. */
            return ret;
        }
        st->rgn_loaded = true;
    }

    if (!st->rgn_inited) {
        /* The palette only matters for the I2/I4/I8 formats, which this backend
         * never selects. MI still wants the argument, so pass a zeroed one. */
        mi3_rgn_palette_t pal;

        memset(&pal, 0, sizeof(pal));
        ret = st->rgn.init(I6C_SOC_ID, &pal);
        if (ret) {
            HAL_LOG_ERR("MI_RGN_Init failed: %#x", (unsigned int)ret);
            return RSS_ERR_IO;
        }
        st->rgn_inited = true;
    }

    return RSS_OK;
}

/*
 * Whether a cover registered to group r->grp hides what video channel `grp` shows.
 * Its own channel, and through the ring every channel that cascades off it.
 */
static bool i6c_osd_cover_reaches(const infinity6c_state_t *st, const infinity6c_osd_region_t *r,
                                  int grp)
{
    const infinity6c_venc_chn_t *enc;

    if (r->type != RSS_OSD_COVER || r->grp < 0 || grp < 0 || grp >= I6C_MAX_CHN)
        return false;
    if (r->grp == grp)
        return true;

    /* cascade_pending: a sub between two mains, which takes the next one. */
    enc = &st->enc[grp];
    return st->enc[r->grp].uses_ring && (enc->cascade || enc->cascade_pending);
}

/*
 * A cover's display attr on a snapshot port. The geometry is the cover's place in
 * its own stream, and the snapshot can be another size: a main cover on the sub's
 * snapshot port is.
 */
static void i6c_osd_snap_chn(const infinity6c_state_t *st, const infinity6c_osd_region_t *r,
                             int port, mi3_chn_port_t *dst, mi3_rgn_chn_param_t *chn)
{
    unsigned int w = st->enc[r->grp].width;
    unsigned int h = st->enc[r->grp].height;

    memset(dst, 0, sizeof(*dst));
    dst->mod_id = MI3_MODULE_ID_SCL;
    dst->dev_id = I6C_SCL_DEV;
    dst->chn_id = I6C_SCL_CHN;
    dst->port_id = (unsigned int)port;

    i6c_osd_fill_chn(r, chn, w, h);
    if (w && h) {
        chn->point.x = (unsigned int)r->x * st->fs[port].width / w;
        chn->point.y = (unsigned int)r->y * st->fs[port].height / h;
    }
}

static int i6c_osd_attach_snap(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r,
                               int port)
{
    mi3_chn_port_t dst;
    mi3_rgn_chn_param_t chn;
    int ret;

    if (r->snap_ports & (1u << port))
        return RSS_OK;

    i6c_osd_snap_chn(st, r, port, &dst, &chn);
    ret = st->rgn.attach(I6C_SOC_ID, (unsigned int)handle, &dst, &chn);
    if (ret) {
        HAL_LOG_WARN("MI_RGN_AttachToChn(cover %d, snapshot SCL port %d) failed: %#x -- privacy "
                     "will not cover those snapshots",
                     handle, port, (unsigned int)ret);
        return RSS_ERR_IO;
    }
    r->snap_ports |= 1u << port;
    return RSS_OK;
}

/*
 * Cover a snapshot port with what covers the stream it is a snapshot of. Called by
 * hal_enc_register_channel before the port is enabled, so a snapshot channel made
 * while privacy is on never sees an uncovered frame. A cover registered later finds
 * the port itself, in i6c_osd_try_attach.
 */
void i6c_osd_cover_snapshot(infinity6c_state_t *st, int port, int grp)
{
    int i;

    if (!st || !st->rgn_inited || port < 0 || port >= I6C_MAX_CHN)
        return;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++) {
        if (st->osd[i].used && i6c_osd_cover_reaches(st, &st->osd[i], grp))
            i6c_osd_attach_snap(st, i, &st->osd[i], port);
    }
}

/* Put one cover on every snapshot port it should reach and is not on yet. */
static int i6c_osd_attach_snaps(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    int result = RSS_OK;
    int i;

    for (i = 0; i < I6C_MAX_CHN; i++) {
        if (st->enc[i].owns_port && i6c_osd_cover_reaches(st, r, st->enc[i].snap_grp) &&
            i6c_osd_attach_snap(st, handle, r, st->enc[i].src_port) != RSS_OK)
            result = RSS_ERR_IO;
    }

    return result;
}

static void i6c_osd_detach_snap(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r,
                                int port)
{
    mi3_chn_port_t dst;
    int ret;

    if (!(r->snap_ports & (1u << port)))
        return;

    memset(&dst, 0, sizeof(dst));
    dst.mod_id = MI3_MODULE_ID_SCL;
    dst.dev_id = I6C_SCL_DEV;
    dst.chn_id = I6C_SCL_CHN;
    dst.port_id = (unsigned int)port;
    ret = st->rgn.detach(I6C_SOC_ID, (unsigned int)handle, &dst);
    if (ret)
        HAL_LOG_WARN("MI_RGN_DetachFromChn(cover %d, snapshot SCL port %d) failed: %#x", handle,
                     port, (unsigned int)ret);
    r->snap_ports &= ~(1u << port);
}

/* The snapshot channel is giving its port back; the next one to hold it may be
 * another stream's. */
void i6c_osd_uncover_snapshot(infinity6c_state_t *st, int port)
{
    int i;

    if (!st || port < 0 || port >= I6C_MAX_CHN)
        return;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++)
        i6c_osd_detach_snap(st, i, &st->osd[i], port);
}

/* Attach one region to its group's overlay port, if that port exists yet. */
static int i6c_osd_attach_own(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    mi3_chn_port_t port;
    mi3_rgn_chn_param_t chn;
    bool on_venc = false;
    int ret;

    if (r->grp < 0 || r->attached)
        return RSS_OK;
    if (!i6c_osd_target_port(st, r, &port, &on_venc)) {
        /*
         * A cover on a cascaded stream is the one case that will never resolve,
         * as opposed to merely not yet. Say so once, at INFO: the stream is still
         * covered, by the scaler-port cover the cascade carries down to it.
         */
        if (r->type == RSS_OSD_COVER && st->enc[r->grp].created && st->enc[r->grp].cascade &&
            !r->cover_declined) {
            HAL_LOG_INFO("osd: region %d is a cover on cascaded stream %d, which has no scaler "
                         "port of its own -- the cover on the scaler-fed stream reaches it "
                         "through the cascade",
                         handle, r->grp);
            r->cover_declined = true;
        }
        return RSS_OK; /* Deferred, not failed. */
    }

    i6c_osd_fill_chn(r, &chn, on_venc ? 0 : st->fs[port.port_id].width,
                     on_venc ? 0 : st->fs[port.port_id].height);

    ret = st->rgn.attach(I6C_SOC_ID, (unsigned int)handle, &port, &chn);
    if (ret) {
        HAL_LOG_WARN("MI_RGN_AttachToChn(region %d, %s %u) failed: %#x", handle,
                     on_venc ? "VENC chn" : "SCL port", on_venc ? port.chn_id : port.port_id,
                     (unsigned int)ret);
        return RSS_ERR_IO;
    }

    r->attached = true;
    HAL_LOG_DBG("osd: region %d attached to %s %u (group %d), layer %d, alpha bg/fg %u/%u", handle,
                on_venc ? "VENC chn" : "SCL port", on_venc ? port.channel : port.port, r->grp,
                r->layer, r->bg_alpha, r->fg_alpha);

    return RSS_OK;
}

/* That port, and a cover's snapshot ports. A refused snapshot port is logged, and no
 * reason to refuse the stream its region. */
static int i6c_osd_try_attach(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    i6c_osd_attach_snaps(st, handle, r);

    return i6c_osd_attach_own(st, handle, r);
}

static void i6c_osd_detach(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    mi3_chn_port_t port;
    bool on_venc = false;
    int i;

    for (i = 0; i < I6C_MAX_CHN; i++)
        i6c_osd_detach_snap(st, handle, r, i);

    if (!r->attached)
        return;

    if (i6c_osd_target_port(st, r, &port, &on_venc))
        st->rgn.detach(I6C_SOC_ID, (unsigned int)handle, &port);

    r->attached = false;
}

/* Push a cover's tracked display attr to its snapshot ports. */
static int i6c_osd_push_snaps(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    int result = i6c_osd_attach_snaps(st, handle, r);
    int i;

    for (i = 0; i < I6C_MAX_CHN; i++) {
        mi3_chn_port_t dst;
        mi3_rgn_chn_param_t chn;
        int ret;

        if (!(r->snap_ports & (1u << i)))
            continue;

        i6c_osd_snap_chn(st, r, i, &dst, &chn);
        ret = st->rgn.set_display_attr(I6C_SOC_ID, (unsigned int)handle, &dst, &chn);
        if (ret) {
            HAL_LOG_WARN("MI_RGN_SetDisplayAttr(cover %d, snapshot SCL port %d) failed: %#x",
                         handle, i, (unsigned int)ret);
            result = RSS_ERR_IO;
        }
    }

    return result;
}

/*
 * Push the tracked display attr to MI for an attached region. A cover some port
 * refused is tried there again first: privacy going on must not rest on an attach
 * that failed when the stream was made.
 */
static int i6c_osd_push_chn(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    mi3_chn_port_t port;
    mi3_rgn_chn_param_t chn;
    bool on_venc = false;
    int snaps = i6c_osd_push_snaps(st, handle, r);
    int ret;

    if (!r->attached && r->type == RSS_OSD_COVER) {
        ret = i6c_osd_attach_own(st, handle, r);
        return ret ? ret : snaps;
    }
    if (!r->attached)
        return snaps;
    if (!i6c_osd_target_port(st, r, &port, &on_venc))
        return snaps;

    i6c_osd_fill_chn(r, &chn, on_venc ? 0 : st->fs[port.port_id].width,
                     on_venc ? 0 : st->fs[port.port_id].height);

    ret = st->rgn.set_display_attr(I6C_SOC_ID, (unsigned int)handle, &port, &chn);
    if (ret) {
        HAL_LOG_WARN("MI_RGN_SetDisplayAttr(region %d) failed: %#x", handle, (unsigned int)ret);
        return RSS_ERR_IO;
    }

    return snaps;
}

/* Create the MI region behind a tracked slot. */
static int i6c_osd_create_mi(infinity6c_state_t *st, int handle, infinity6c_osd_region_t *r)
{
    mi3_rgn_attr_t cnf;
    int ret;

    memset(&cnf, 0, sizeof(cnf));
    cnf.type = r->type == RSS_OSD_COVER ? MI3_RGN_TYPE_COVER : MI3_RGN_TYPE_OSD;
    cnf.pixel_fmt = st->rgn_fmt;
    cnf.size.width = (unsigned int)r->width;
    cnf.size.height = (unsigned int)r->height;

    ret = st->rgn.create(I6C_SOC_ID, (unsigned int)handle, &cnf);
    if (ret) {
        HAL_LOG_ERR("MI_RGN_Create(region %d, %dx%d, %s) failed: %#x", handle, r->width, r->height,
                    i6c_osd_fmt_name(st->rgn_fmt), (unsigned int)ret);
        return RSS_ERR_IO;
    }

    return RSS_OK;
}

/*
 * Attach every region whose group is this VENC channel. Called from
 * i6c_bind_scl_to_venc with the SCL port enabled and not yet bound. Failures are
 * logged and not propagated: a region that will not attach costs an overlay, and
 * taking the stream down over it would be worse than the missing text.
 */
void i6c_osd_flush_pending(infinity6c_state_t *st, int chn)
{
    int i;

    if (!st || !st->rgn_inited)
        return;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++) {
        if (st->osd[i].used && st->osd[i].grp == chn)
            i6c_osd_try_attach(st, i, &st->osd[i]);
    }
}

/*
 * Release everything OSD-side. Called at the head of i6c_teardown_all, before
 * the VENC channels are destroyed. Detach, destroy, then deinit -- MI_RGN_DeInit
 * with regions still attached leaves the driver holding references.
 */
void i6c_osd_release_all(infinity6c_state_t *st)
{
    int i;

    if (!st || !st->rgn_loaded)
        return;

    for (i = 0; i < I6C_OSD_REGION_MAX; i++) {
        infinity6c_osd_region_t *r = &st->osd[i];

        if (!r->used)
            continue;

        i6c_osd_detach(st, i, r);
        st->rgn.destroy(I6C_SOC_ID, (unsigned int)i);
        free(r->bmp);
        memset(r, 0, sizeof(*r));
    }

    if (st->rgn_inited) {
        st->rgn.deinit(I6C_SOC_ID);
        st->rgn_inited = false;
    }

    i6c_rgn_unload(&st->rgn);
    st->rgn_loaded = false;
    st->rgn_fmt_known = false;
}

/* ---- ops ------------------------------------------------------------- */

/*
 * MI allocates a region's memory at create and exposes no size control, so there
 * is nothing to set. Reported once and accepted rather than refused: rvd asks
 * because Ingenic needs a pool, and NOTSUP would make its osd-restart path log a
 * failure for a step that was never necessary here.
 */
int hal_osd_set_pool_size(void *ctx, uint32_t bytes)
{
    infinity6c_state_t *st = osd_state(ctx);

    (void)bytes;

    if (!st)
        return RSS_ERR_INVAL;

    HAL_LOG_DBG("osd: pool size %u ignored -- MI allocates per region", bytes);

    return RSS_OK;
}

int hal_osd_create_group(void *ctx, int grp)
{
    infinity6c_state_t *st = osd_state(ctx);
    int ret;

    if (!st)
        return RSS_ERR_INVAL;
    if (grp < 0 || grp >= I6C_MAX_CHN) {
        HAL_LOG_ERR("osd: group %d out of range (0..%d)", grp, I6C_MAX_CHN - 1);
        return RSS_ERR_INVAL;
    }

    ret = i6c_osd_ensure_init(st);
    if (ret)
        return ret;

    st->osd_grp[grp] = true;

    return RSS_OK;
}

int hal_osd_destroy_group(void *ctx, int grp)
{
    infinity6c_state_t *st = osd_state(ctx);
    int i;

    if (!st)
        return RSS_ERR_INVAL;
    if (grp < 0 || grp >= I6C_MAX_CHN)
        return RSS_ERR_INVAL;

    /* Regions are global MI objects that outlive the group, so destroying a group
     * detaches its members and leaves them created -- what rvd expects when it
     * tears one stream down and leaves another running. */
    for (i = 0; i < I6C_OSD_REGION_MAX; i++) {
        if (st->osd[i].used && st->osd[i].grp == grp)
            i6c_osd_detach(st, i, &st->osd[i]);
    }

    st->osd_grp[grp] = false;

    return RSS_OK;
}

/*
 * No MI equivalent: there is no group object to start or stop, and whether an
 * overlay is composited is the per-region `show` flag osd_show_region owns.
 * Accepted as a no-op rather than refused, because rvd calls both around every
 * stream.
 */
int hal_osd_start(void *ctx, int grp)
{
    (void)grp;

    return osd_state(ctx) ? RSS_OK : RSS_ERR_INVAL;
}

int hal_osd_stop(void *ctx, int grp)
{
    (void)grp;

    return osd_state(ctx) ? RSS_OK : RSS_ERR_INVAL;
}

int hal_osd_create_region(void *ctx, int *handle, const rss_osd_region_t *attr)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r;
    int slot;
    int ret;

    if (!st || !handle || !attr)
        return RSS_ERR_INVAL;
    if (attr->width <= 0 || attr->height <= 0) {
        HAL_LOG_ERR("osd: region geometry %dx%d is empty", attr->width, attr->height);
        return RSS_ERR_INVAL;
    }

    ret = i6c_osd_ensure_init(st);
    if (ret)
        return ret;

    ret = i6c_osd_probe_pixfmt(st);
    if (ret)
        return ret;

    for (slot = 0; slot < I6C_OSD_REGION_MAX; slot++) {
        if (!st->osd[slot].used)
            break;
    }
    if (slot == I6C_OSD_REGION_MAX) {
        HAL_LOG_ERR("osd: all %d region slots in use", I6C_OSD_REGION_MAX);
        return RSS_ERR_NOMEM;
    }

    r = &st->osd[slot];
    memset(r, 0, sizeof(*r));
    r->type = attr->type;
    r->x = attr->x;
    r->y = attr->y;
    r->width = attr->width;
    r->height = attr->height;
    r->layer = attr->layer;
    r->global_alpha_en = attr->global_alpha_en;
    r->fg_alpha = attr->fg_alpha;
    r->bg_alpha = attr->bg_alpha;
    r->cover_color = attr->cover_color;
    r->grp = -1;
    r->show = false;

    ret = i6c_osd_create_mi(st, slot, r);
    if (ret) {
        memset(r, 0, sizeof(*r));
        return ret;
    }

    r->used = true;
    *handle = slot;

    HAL_LOG_DBG("osd: region %d created, %dx%d at %d,%d layer %d", slot, r->width, r->height, r->x,
                r->y, r->layer);

    return RSS_OK;
}

int hal_osd_destroy_region(void *ctx, int handle)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);
    int ret;

    if (!st)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;

    i6c_osd_detach(st, handle, r);

    ret = st->rgn.destroy(I6C_SOC_ID, (unsigned int)handle);
    if (ret)
        HAL_LOG_WARN("MI_RGN_Destroy(region %d) failed: %#x", handle, (unsigned int)ret);

    free(r->bmp);
    memset(r, 0, sizeof(*r));

    return ret ? RSS_ERR_IO : RSS_OK;
}

int hal_osd_register_region(void *ctx, int handle, int grp)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);

    if (!st)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;
    if (grp < 0 || grp >= I6C_MAX_CHN)
        return RSS_ERR_INVAL;

    if (r->grp >= 0 && r->grp != grp) {
        /* One region, one channel. Silently leaving it on the old one would be
         * worse than saying so. */
        HAL_LOG_WARN("osd: region %d moving from group %d to %d", handle, r->grp, grp);
        i6c_osd_detach(st, handle, r);
    }

    r->grp = grp;

    /* Succeeds now if the channel already exists (a runtime region), defers to
     * i6c_osd_flush_pending if this is startup. */
    return i6c_osd_try_attach(st, handle, r);
}

int hal_osd_unregister_region(void *ctx, int handle, int grp)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);

    if (!st)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;
    if (grp >= 0 && r->grp != grp)
        return RSS_ERR_INVAL;

    i6c_osd_detach(st, handle, r);
    r->grp = -1;

    return RSS_OK;
}

/*
 * Geometry, position, alpha and layer in one call.
 *
 * A size change cannot be applied in place -- MI fixes a region's dimensions at
 * create -- so it becomes destroy + create + re-attach. Everything else is a
 * display-attr push.
 */
int hal_osd_set_region_attr(void *ctx, int handle, const rss_osd_region_t *attr)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);
    bool resized;
    int grp;
    int ret;

    if (!st || !attr)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;
    if (attr->width <= 0 || attr->height <= 0)
        return RSS_ERR_INVAL;

    resized = attr->width != r->width || attr->height != r->height || attr->type != r->type;

    r->x = attr->x;
    r->y = attr->y;
    r->layer = attr->layer;
    r->global_alpha_en = attr->global_alpha_en;
    r->fg_alpha = attr->fg_alpha;
    r->bg_alpha = attr->bg_alpha;
    r->cover_color = attr->cover_color;

    if (!resized)
        return i6c_osd_push_chn(st, handle, r);

    grp = r->grp;
    i6c_osd_detach(st, handle, r);
    st->rgn.destroy(I6C_SOC_ID, (unsigned int)handle);

    r->type = attr->type;
    r->width = attr->width;
    r->height = attr->height;

    /* The old bitmap is the wrong size now; the next update reallocates. */
    free(r->bmp);
    r->bmp = NULL;
    r->bmp_size = 0;
    r->bmp_logged = false;

    ret = i6c_osd_create_mi(st, handle, r);
    if (ret) {
        free(r->bmp);
        memset(r, 0, sizeof(*r));
        return ret;
    }

    r->grp = grp;

    return i6c_osd_try_attach(st, handle, r);
}

/*
 * BGRA8888 from rvd -> whatever MI accepted.
 *
 * rvd's "BGRA, width*height*4" is byte order in memory, so as a little-endian
 * 32-bit word each pixel is already 0xAARRGGBB -- MI's ARGB8888, which is why
 * that case is a plain copy. No overlay path on this part accepts ARGB8888
 * though (see i6c_osd_probe_pixfmt), so the formats actually reached here are the
 * 16-bit two.
 */
static void i6c_osd_convert(const uint8_t *src, void *dst, int pixels, mi3_rgn_pixel_format_t fmt)
{
    int i;

    if (fmt == MI3_RGN_PIXEL_FORMAT_ARGB8888) {
        memcpy(dst, src, (size_t)pixels * 4);
        return;
    }

    if (fmt == MI3_RGN_PIXEL_FORMAT_ARGB4444) {
        uint16_t *out = (uint16_t *)dst;

        for (i = 0; i < pixels; i++) {
            uint8_t b = src[i * 4 + 0];
            uint8_t g = src[i * 4 + 1];
            uint8_t rr = src[i * 4 + 2];
            uint8_t a = src[i * 4 + 3];

            out[i] = (uint16_t)(((a >> 4) << 12) | ((rr >> 4) << 8) | ((g >> 4) << 4) | (b >> 4));
        }
        return;
    }

    /* ARGB1555: alpha collapses to one bit. Anything not fully transparent is
     * drawn, which keeps thin antialiased strokes visible instead of dropping
     * them. */
    {
        uint16_t *out = (uint16_t *)dst;

        for (i = 0; i < pixels; i++) {
            uint8_t b = src[i * 4 + 0];
            uint8_t g = src[i * 4 + 1];
            uint8_t rr = src[i * 4 + 2];
            uint8_t a = src[i * 4 + 3];

            out[i] = (uint16_t)((a ? 0x8000 : 0) | ((rr >> 3) << 10) | ((g >> 3) << 5) | (b >> 3));
        }
    }
}

int hal_osd_update_region_data(void *ctx, int handle, const uint8_t *data)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);
    mi3_rgn_bitmap_t bmp;
    size_t need;
    int pixels;
    int ret;

    if (!st)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;
    if (!data) {
        /* rvd's Ingenic sequence sets the attr with a NULL data pointer before it
         * has anything to draw. Nothing to push. */
        return RSS_OK;
    }
    if (r->type == RSS_OSD_COVER) {
        /* A cover is a solid rectangle; its colour is in the display attr and MI
         * has no bitmap for it. */
        return RSS_ERR_NOTSUP;
    }

    pixels = r->width * r->height;
    need = (size_t)pixels * i6c_osd_bpp(st->rgn_fmt);

    if (r->bmp_size < need) {
        void *nb = realloc(r->bmp, need);

        if (!nb)
            return RSS_ERR_NOMEM;
        r->bmp = nb;
        r->bmp_size = need;
    }

    i6c_osd_convert(data, r->bmp, pixels, st->rgn_fmt);

    memset(&bmp, 0, sizeof(bmp));
    bmp.pixel_format = st->rgn_fmt;
    bmp.size.width = (unsigned int)r->width;
    bmp.size.height = (unsigned int)r->height;
    bmp.data = r->bmp;

    ret = st->rgn.set_bitmap(I6C_SOC_ID, (unsigned int)handle, &bmp);
    if (ret) {
        HAL_LOG_WARN("MI_RGN_SetBitMap(region %d) failed: %#x", handle, (unsigned int)ret);
        return RSS_ERR_IO;
    }

    if (!r->bmp_logged) {
        r->bmp_logged = true;
        HAL_LOG_DBG("osd: region %d first bitmap accepted, %dx%d %s", handle, r->width, r->height,
                    i6c_osd_fmt_name(st->rgn_fmt));
    }

    return RSS_OK;
}

/*
 * Show/hide plus z-order. rvd passes the layer here as well as in the region
 * attr, and this is the call it makes per frame when visibility changes, so both
 * are recorded and pushed together.
 */
int hal_osd_show_region(void *ctx, int handle, int grp, int show, int layer)
{
    infinity6c_state_t *st = osd_state(ctx);
    infinity6c_osd_region_t *r = i6c_osd_region(st, handle);

    if (!st)
        return RSS_ERR_INVAL;
    if (!r)
        return RSS_ERR_NOENT;
    if (grp >= 0 && r->grp >= 0 && r->grp != grp)
        return RSS_ERR_INVAL;

    r->show = show ? true : false;
    if (layer >= 0)
        r->layer = layer;

    return i6c_osd_push_chn(st, handle, r);
}

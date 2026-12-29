// SPDX-License-Identifier: GPL-2.0
/*
 * Pixel path of the Titan 480 IFE (SM8250), continuous.
 *
 * CSID IPP -> CAMIF -> pixel pipeline -> write masters. This file owns the geometry, the buffers and
 * the interrupts. How the pipeline makes a picture (shading, white balance, demosaic, colours, tone
 * curve, scalers) is up to userspace: it supplies the registers of the pipeline's modules, checked
 * against a list without any that hold an address.
 */
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include "camss.h"
#include "camss-pix-480.h"
#include "camss-rawdump-480.h"
#include "camss-vfe-480-pix.h"

#define MAX_REGS		8192U
#define MAX_NEXT_REGS		1024U
#define MAX_IMPORTS		40U

#define BUS_IRQ_STATUS0		0xaa28
#define WM(n)			(0xac00 + 0x100 * (n))
#define WM_VID			0
#define WM_DISP			4
#define WM_RAW			23
#define WM_STATS		12
#define STATS_NUM		9

/* Bits of the bus interrupt: composite group n is done; a register update took effect. */
#define GROUP(n)		BIT(6 + (n))
#define GROUP_VID		GROUP(0)
#define GROUP_DISP		GROUP(1)
#define GROUP_RAW		GROUP(11)
#define RUP_PIX			BIT(0)
#define RUP_RDI0		BIT(3)
#define BUS_ERRORS		(BIT(31) | BIT(30))

/* Register update command */
#define UPDATE_PIX		(BIT(0) | BIT(6))	/* CAMIF and what hangs on it */
#define UPDATE_RDI0		BIT(1)

#define IPP_CFG0		0x200
#define IPP_CTRL		0x208
#define IPP_STATUS		0x254
#define IPP_ENABLE		BIT(31)
#define IPP_HALT_NOW		2

/* A buffer of somebody else, mapped for the VFE. */
struct pix480_import {
	struct list_head list;		/* the last one used comes first */
	struct dma_buf *buf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	dma_addr_t addr;
};

/* Where a picture goes in place of its own plane. */
struct pix480_dest {
	struct pix480_import *import;	/* NULL: into its own plane */
	dma_addr_t y, uv;
};

struct pix480 {
	struct pix480_setup setup;
	bool configured, running;
	u32 wanted, done;			/* groups of a complete frame, those seen of the current one */
	struct pix480_status count;

	u32 (*regs)[2];				/* for the start of the stream */
	u32 nregs;
	u32 (*next)[2];				/* for the next frame, under vfe->output_lock */
	u32 nnext;

	struct list_head imports;		/* these under the queue's lock */
	u32 nimports;
	struct pix480_dest dest[VIDEO_MAX_FRAME][2];	/* not changed while the buffer is queued */
};

struct pix480 *pix480_create(struct device *dev)
{
	struct pix480 *p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);

	if (!p)
		return NULL;
	INIT_LIST_HEAD(&p->imports);
	p->regs = devm_kcalloc(dev, MAX_REGS, sizeof(*p->regs), GFP_KERNEL);
	p->next = devm_kcalloc(dev, MAX_NEXT_REGS, sizeof(*p->next), GFP_KERNEL);
	return p->regs && p->next ? p : NULL;
}

static bool has(const struct pix480 *p, enum pix480_plane plane)
{
	return p->setup.planes & BIT(plane);
}

/* Without pictures only the receiver and a write master run, as for any RDI. */
static bool has_picture(const struct pix480 *p)
{
	return has(p, PIX480_VID) || has(p, PIX480_DISP);
}

/* ---- geometry ---- */

int pix480_try_fmt(struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	pix->pixelformat = V4L2_PIX_FMT_ISP480;
	pix->width = clamp(pix->width, 64U, 8192U);
	pix->height = clamp(pix->height, 64U, 8192U);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->flags = 0;
	if (pix->num_planes != PIX480_PLANES)
		memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->num_planes = PIX480_PLANES;
	for (i = 0; i < PIX480_PLANES; i++) {
		struct v4l2_plane_pix_format *plane = &pix->plane_fmt[i];

		plane->bytesperline = min(plane->bytesperline, 65535U);
		plane->sizeimage = clamp(plane->sizeimage, (u32)PAGE_SIZE, (u32)SZ_64M);
	}
	return 0;
}

static bool picture_ok(const struct pix480_picture *o, u32 in_w, u32 in_h)
{
	return o->width >= 32 && o->width <= min(in_w, 4096U) && !(o->width & 1) &&
	       o->height >= 32 && o->height <= min(in_h, 4096U) && !(o->height & 1) &&
	       o->stride >= o->width && o->stride <= 16384 && !(o->stride & 15) &&
	       o->uv_offset >= o->stride * o->height && !(o->uv_offset & 15) &&
	       o->uv_offset <= SZ_64M;
}

static int check_setup(const struct pix480_setup *s)
{
	unsigned int i;

	if (s->planes >= BIT(PIX480_PLANES) ||
	    !(s->planes & (BIT(PIX480_VID) | BIT(PIX480_DISP) | BIT(PIX480_RAW))))
		return -EINVAL;
	if ((s->x & 3) || (s->y & 1) || (s->width & 3) || (s->height & 1) || s->width < 64 ||
	    s->height < 64 || s->width > 8192 || s->height > 8192 || s->x > 8192 || s->y > 8192)
		return -EINVAL;
	for (i = 0; i < 2; i++)
		if ((s->planes & BIT(i)) && !picture_ok(&s->picture[i], s->width, s->height))
			return -EINVAL;
	if ((s->planes & BIT(PIX480_RAW)) &&
	    (!s->raw_stride || s->raw_stride > 32768 || !s->raw_height || s->raw_height > 8192))
		return -EINVAL;
	if ((s->planes & BIT(PIX480_STATS)) &&
	    (s->stats_slot < SZ_4K || s->stats_slot > SZ_1M || (s->stats_slot & 0xff)))
		return -EINVAL;
	/* Only groups of statistics: 5..10 */
	if (s->stats_done & ~GENMASK(16, 11))
		return -EINVAL;
	return 0;
}

/* Everything fits into the planes of the buffers. */
int pix480_check(struct camss_video *video)
{
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct pix480 *p = to_vfe(line)->pix480;
	const struct v4l2_pix_format_mplane *pix = &video->active_fmt.fmt.pix_mp;
	const struct pix480_setup *s = &p->setup;
	unsigned int i;

	if (!p->configured)
		return -EINVAL;
	if (s->x + s->width > line->fmt[MSM_VFE_PAD_SINK].width ||
	    s->y + s->height > line->fmt[MSM_VFE_PAD_SINK].height)
		return -EPIPE;
	for (i = 0; i < 2; i++)
		if (has(p, i) && pix->plane_fmt[i].sizeimage < s->picture[i].uv_offset +
		    s->picture[i].stride * s->picture[i].height / 2)
			return -ENOSPC;
	if (has(p, PIX480_RAW) &&
	    (s->raw_height != line->fmt[MSM_VFE_PAD_SINK].height ||
	     pix->plane_fmt[PIX480_RAW].sizeimage < s->raw_stride * s->raw_height))
		return -ENOSPC;
	if (has(p, PIX480_STATS) &&
	    pix->plane_fmt[PIX480_STATS].sizeimage < STATS_NUM * s->stats_slot)
		return -ENOSPC;
	return 0;
}

/* ---- write masters ---- */

static void wm_common(void __iomem *wm)
{
	writel_relaxed(0xf, wm + 0x64);		/* burst limit */
	writel_relaxed(0, wm + 0x10);
	writel_relaxed(0, wm + 0x30);		/* an interrupt for every frame */
	writel_relaxed(1, wm + 0x34);
	writel_relaxed(0, wm + 0x38);		/* no frame dropped */
	writel_relaxed(1, wm + 0x3c);
}

static void wm_picture(void __iomem *base, unsigned int n, const struct pix480_picture *o)
{
	unsigned int c;

	for (c = 0; c < 2; c++) {
		void __iomem *wm = base + WM(n + c);
		u32 height = o->height >> c;

		wm_common(wm);
		writel_relaxed(height << 16 | o->width, wm + 0x0c);
		writel_relaxed(o->stride, wm + 0x14);
		writel_relaxed(3, wm + 0x18);		/* NV12, 8 bit */
		writel_relaxed(o->stride * height, wm + 0x08);
		writel_relaxed(1, wm);
	}
}

static void write_regs(void __iomem *base, u32 (*regs)[2], u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		writel_relaxed(regs[i][1], base + regs[i][0]);
	/* All of them before what follows, the update command above all. */
	wmb();
}

/* From the start of the stream, vfe->output_lock held, the VFE fresh from its reset. */
void pix480_start(struct vfe_device *vfe)
{
	struct pix480 *p = vfe->pix480;
	const struct pix480_setup *s = &p->setup;
	void __iomem *base = vfe->base;
	unsigned int n;

	p->wanted = s->stats_done;
	if (has(p, PIX480_VID))
		p->wanted |= GROUP_VID;
	if (has(p, PIX480_DISP))
		p->wanted |= GROUP_DISP;
	if (has(p, PIX480_RAW))
		p->wanted |= GROUP_RAW;
	p->done = 0;
	p->nnext = 0;
	memset(&p->count, 0, sizeof(p->count));

	writel_relaxed(0x3ffffff, base + 0xaa08);	/* no clock gating at the bus input */
	writel_relaxed(0, base + 0xaadc);
	if (!has_picture(p))
		goto raw;
	writel_relaxed(0x78000000, base + 0x2c);
	writel_relaxed(0, base + 0x30);
	writel_relaxed(0x101, base + 0x2660);		/* CAMIF and its way to the pipeline */
	writel_relaxed(0, base + 0x2670);
	writel_relaxed(0, base + 0x2674);
	writel_relaxed(0, base + 0x2678);
	writel_relaxed(~0U, base + 0x267c);
	writel_relaxed((20U << 16) | ((s->height - 1) / 4), base + 0x2680);

	if (has(p, PIX480_STATS))
		for (n = 0; n < STATS_NUM; n++) {
			void __iomem *wm = base + WM(WM_STATS + n);

			writel_relaxed(0, wm);		/* userspace turns on what it wants */
			wm_common(wm);
			writel_relaxed(0, wm + 0x0c);
			writel_relaxed(1, wm + 0x14);
			writel_relaxed(0, wm + 0x18);
			writel_relaxed(0, wm + 0x28);
			writel_relaxed(0, wm + 0x08);
		}
	write_regs(base, p->regs, p->nregs);

	if (has(p, PIX480_VID))
		wm_picture(base, WM_VID, &s->picture[PIX480_VID]);
	if (has(p, PIX480_DISP))
		wm_picture(base, WM_DISP, &s->picture[PIX480_DISP]);
raw:
	if (has(p, PIX480_RAW)) {
		void __iomem *wm = base + WM(WM_RAW);

		wm_common(wm);
		writel_relaxed(0xffff, wm + 0x0c);
		writel_relaxed(s->raw_stride, wm + 0x14);
		writel_relaxed(0, wm + 0x18);
		writel_relaxed(s->raw_stride * s->raw_height, wm + 0x08);
		writel_relaxed(BIT(0) | BIT(16), wm);	/* lines as they come */
	}
	p->running = true;
}

void pix480_stop(struct vfe_device *vfe)
{
	unsigned int n;

	vfe->pix480->running = false;
	for (n = 0; n < 2; n++) {
		writel_relaxed(0, vfe->base + WM(WM_VID + n));
		writel_relaxed(0, vfe->base + WM(WM_DISP + n));
	}
	for (n = 0; n < STATS_NUM; n++)
		writel_relaxed(0, vfe->base + WM(WM_STATS + n));
	writel_relaxed(0, vfe->base + WM(WM_RAW));
}

/* Where the next frame goes, and the settings that wait for it. The update command follows. */
bool pix480_buffer(struct vfe_device *vfe, struct camss_buffer *buf)
{
	const struct pix480_dest *dest = vfe->pix480->dest[buf->vb.vb2_buf.index];
	struct pix480 *p = vfe->pix480;
	void __iomem *base = vfe->base;
	unsigned int i;

	if (p->nnext) {
		write_regs(base, p->next, p->nnext);
		p->nnext = 0;
	}
	for (i = 0; i < 2; i++) {
		void __iomem *wm = base + WM(i == PIX480_VID ? WM_VID : WM_DISP);

		if (!has(p, i))
			continue;
		writel_relaxed(dest[i].import ? dest[i].y : buf->addr[i], wm + 0x04);
		writel_relaxed(dest[i].import ? dest[i].uv :
			       buf->addr[i] + p->setup.picture[i].uv_offset, wm + 0x104);
	}
	if (has(p, PIX480_RAW))
		writel_relaxed(buf->addr[PIX480_RAW], base + WM(WM_RAW) + 0x04);
	if (has(p, PIX480_STATS))
		for (i = 0; i < STATS_NUM; i++)
			writel_relaxed(buf->addr[PIX480_STATS] + i * p->setup.stats_slot,
				       base + WM(WM_STATS + i) + 0x04);
	wmb();
	return true;
}

u32 pix480_update_bits(struct vfe_device *vfe)
{
	return (has_picture(vfe->pix480) ? UPDATE_PIX : 0) |
	       (has(vfe->pix480, PIX480_RAW) ? UPDATE_RDI0 : 0);
}

/* ---- interrupts ---- */

u32 pix480_irq_mask(struct vfe_device *vfe)
{
	struct pix480 *p = vfe->pix480;
	u32 mask = BUS_ERRORS | p->setup.stats_done;

	if (has_picture(p))
		mask |= RUP_PIX | GROUP_VID | GROUP_DISP;
	if (has(p, PIX480_RAW))
		mask |= GROUP_RAW | RUP_RDI0;
	return mask;
}

static void read_state(struct vfe_device *vfe, struct pix480_status *s)
{
	void __iomem *base = vfe->base;

	s->bus = readl(base + BUS_IRQ_STATUS0);
	s->bus1 = readl(base + 0xaa2c);
	s->top[0] = readl(base + 0x54);
	s->top[1] = readl(base + 0x58);
	s->top[2] = readl(base + 0x5c);
	s->overflow = readl(base + 0xaa68);
	s->size = readl(base + 0xaa70);
	s->violation = readl(base + 0x74);
	s->ipp = readl(vfe->camss->csid[vfe->id].base + IPP_STATUS);
	s->camif = readl(base + 0x2604);
}

/* The settings and addresses of the last update command are in use. */
bool pix480_updated(struct vfe_device *vfe, u32 status)
{
	return status & (has_picture(vfe->pix480) ? RUP_PIX : RUP_RDI0);
}

/* True when a frame is complete. */
bool pix480_isr(struct vfe_device *vfe, u32 status)
{
	struct pix480 *p = vfe->pix480;
	u32 now;

	if (!p || !p->running)
		return false;
	if (status & BUS_ERRORS) {
		p->count.errors++;
		read_state(vfe, &p->count);
		p->count.last_error = status;
		dev_err_ratelimited(vfe->camss->dev,
				    "IFE%u: bus %#x overflow %#x size %#x violation %#x top %#x/%#x/%#x\n",
				    vfe->id, status, p->count.overflow, p->count.size,
				    p->count.violation, p->count.top[0], p->count.top[1],
				    p->count.top[2]);
	}
	now = status & p->wanted;
	if (!now)
		return false;
	if (p->done & now) {
		/* The same output twice: another one was missing in the frame before. */
		p->count.broken++;
		p->done = 0;
	}
	p->done |= now;
	if (p->done != p->wanted)
		return false;
	p->done = 0;
	p->count.frames++;
	return true;
}

/* ---- receiver ---- */

bool pix480_csid(struct csid_device *csid, bool enable)
{
	struct pix480 *p = csid->id < csid->camss->res->vfe_num ?
			   csid->camss->vfe[csid->id].pix480 : NULL;
	struct vfe480_pix_plan crop;
	u32 val;

	if (!p || !p->configured)
		return false;
	if (!has_picture(p))
		return has(p, PIX480_RAW);
	if (!enable) {
		writel(IPP_HALT_NOW, csid->base + IPP_CTRL);
		readl_poll_timeout(csid->base + IPP_STATUS, val, val & BIT(0), 200, 5000);
		writel(readl(csid->base + IPP_CFG0) & ~IPP_ENABLE, csid->base + IPP_CFG0);
		return has(p, PIX480_RAW);
	}
	crop.hcrop = (p->setup.x + p->setup.width - 1) << 16 | p->setup.x;
	crop.vcrop = (p->setup.y + p->setup.height - 1) << 16 | p->setup.y;
	raw480_ipp_setup(csid->base, &crop);
	writel(1, csid->base + IPP_CTRL);	/* from the next frame on */
	return has(p, PIX480_RAW);
}

/* ---- pictures into other buffers ---- */

static void import_drop(struct pix480 *p, struct pix480_import *im)
{
	list_del(&im->list);
	p->nimports--;
	dma_buf_unmap_attachment_unlocked(im->attach, im->sgt, DMA_FROM_DEVICE);
	dma_buf_detach(im->buf, im->attach);
	dma_buf_put(im->buf);
	kfree(im);
}

static bool import_used(const struct pix480 *p, const struct pix480_import *im)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(p->dest); i++)
		if (p->dest[i][0].import == im || p->dest[i][1].import == im)
			return true;
	return false;
}

/* The write masters take one address: the mapping has to be in one piece. */
static bool in_one_piece(struct sg_table *sgt, size_t size)
{
	dma_addr_t next = sg_dma_address(sgt->sgl);
	struct scatterlist *sg;
	size_t len = 0;
	int i;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (sg_dma_address(sg) != next)
			return false;
		next += sg_dma_len(sg);
		len += sg_dma_len(sg);
	}
	return len >= size;
}

static struct pix480_import *import_get(struct vfe_device *vfe, int fd)
{
	struct pix480 *p = vfe->pix480;
	struct pix480_import *im, *tmp;
	struct dma_buf *buf = dma_buf_get(fd);
	int ret;

	if (IS_ERR(buf))
		return ERR_CAST(buf);
	list_for_each_entry(im, &p->imports, list)
		if (im->buf == buf) {
			dma_buf_put(buf);
			list_move(&im->list, &p->imports);
			return im;
		}
	if (p->nimports >= MAX_IMPORTS)
		list_for_each_entry_safe_reverse(im, tmp, &p->imports, list)
			if (!import_used(p, im)) {
				import_drop(p, im);
				break;
			}
	im = p->nimports < MAX_IMPORTS ? kzalloc(sizeof(*im), GFP_KERNEL) : NULL;
	if (!im) {
		ret = -ENOMEM;
		goto put;
	}
	im->buf = buf;
	im->attach = dma_buf_attach(buf, vfe->camss->dev);
	if (IS_ERR(im->attach)) {
		ret = PTR_ERR(im->attach);
		goto free;
	}
	im->sgt = dma_buf_map_attachment_unlocked(im->attach, DMA_FROM_DEVICE);
	if (IS_ERR(im->sgt)) {
		ret = PTR_ERR(im->sgt);
		goto detach;
	}
	if (!in_one_piece(im->sgt, buf->size)) {
		dma_buf_unmap_attachment_unlocked(im->attach, im->sgt, DMA_FROM_DEVICE);
		ret = -EINVAL;
		goto detach;
	}
	im->addr = sg_dma_address(im->sgt->sgl);
	list_add(&im->list, &p->imports);
	p->nimports++;
	return im;

detach:
	dma_buf_detach(buf, im->attach);
free:
	kfree(im);
put:
	dma_buf_put(buf);
	return ERR_PTR(ret);
}

static bool fits(const struct dma_buf *buf, u32 offset, u32 size)
{
	return !(offset & 15) && offset <= buf->size && size <= buf->size - offset;
}

static int set_place(struct camss_video *video, struct vfe_device *vfe, const struct pix480_place *l)
{
	struct pix480 *p = vfe->pix480;
	struct pix480_dest dest[2] = {};
	struct vb2_buffer *vb;
	unsigned int i;

	if (l->index >= ARRAY_SIZE(p->dest) || (l->planes & ~(BIT(PIX480_VID) | BIT(PIX480_DISP))))
		return -EINVAL;
	vb = vb2_get_buffer(&video->vb2_q, l->index);
	if (!vb)
		return -EINVAL;
	if (vb->state != VB2_BUF_STATE_DEQUEUED)
		return -EBUSY;
	/* First of all nothing, so that a failure leaves the buffer with its own planes. */
	memset(p->dest[l->index], 0, sizeof(p->dest[l->index]));
	for (i = 0; i < 2; i++) {
		const struct pix480_picture *o = &p->setup.picture[i];
		u32 size = o->stride * o->height;

		if (!(l->planes & BIT(i)))
			continue;
		if (!has(p, i))
			return -EINVAL;
		dest[i].import = import_get(vfe, l->to[i].fd);
		if (IS_ERR(dest[i].import))
			return PTR_ERR(dest[i].import);
		if (!fits(dest[i].import->buf, l->to[i].y, size) ||
		    !fits(dest[i].import->buf, l->to[i].uv, size / 2))
			return -EINVAL;
		dest[i].y = dest[i].import->addr + l->to[i].y;
		dest[i].uv = dest[i].import->addr + l->to[i].uv;
	}
	/*
	 * Nothing was dropped for the second import: the first is the last one used, and the list
	 * holds far more than two.
	 */
	memcpy(p->dest[l->index], dest, sizeof(dest));
	return 0;
}

/* The stream has stopped, the hardware writes nowhere any more. */
void pix480_forget(struct camss_video *video)
{
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct pix480 *p = to_vfe(line)->pix480;
	struct pix480_import *im, *tmp;

	if (!p)
		return;
	memset(p->dest, 0, sizeof(p->dest));
	list_for_each_entry_safe(im, tmp, &p->imports, list)
		import_drop(p, im);
}

/* ---- userspace ---- */
static int set_regs(struct vfe_device *vfe, bool streaming, const struct pix480_regs *r)
{
	struct pix480 *p = vfe->pix480;
	bool next = r->flags & PIX480_REGS_NEXT;
	u32 (*regs)[2];
	unsigned long flags;
	u32 i;
	int ret = 0;

	if (r->flags & ~PIX480_REGS_NEXT)
		return -EINVAL;
	if (r->count > (streaming && next ? MAX_NEXT_REGS : MAX_REGS))
		return -E2BIG;
	regs = vmemdup_user(u64_to_user_ptr(r->regs), array_size(r->count, sizeof(*regs)));
	if (IS_ERR(regs))
		return PTR_ERR(regs);
	for (i = 0; i < r->count; i++)
		if ((regs[i][0] & PIX480_FULL_READ) || !pix480_reg_allowed(regs[i][0], true)) {
			ret = -EACCES;
			goto free;
		}
	if (!streaming) {
		memcpy(p->regs, regs, r->count * sizeof(*regs));
		p->nregs = r->count;
	} else if (!next) {
		write_regs(vfe->base, regs, r->count);
	} else {
		spin_lock_irqsave(&vfe->output_lock, flags);
		/* Settings that no frame has taken yet stay, the new ones go over them. */
		if (p->nnext + r->count > MAX_NEXT_REGS)
			p->nnext = 0;
		memcpy(p->next + p->nnext, regs, r->count * sizeof(*regs));
		p->nnext += r->count;
		spin_unlock_irqrestore(&vfe->output_lock, flags);
	}
free:
	kvfree(regs);
	return ret;
}

long pix480_ioctl(struct camss_video *video, unsigned int cmd, void *arg)
{
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct vfe_device *vfe = to_vfe(line);
	struct pix480 *p = vfe->pix480;
	bool streaming;
	long ret = 0;

	/* Not while the stream starts or stops. */
	mutex_lock(&video->q_lock);
	streaming = vb2_is_streaming(&video->vb2_q) && p->running;
	switch (cmd) {
	case _IOW('V', BASE_VIDIOC_PRIVATE + 19, struct pix480_setup):
		ret = vb2_is_streaming(&video->vb2_q) ? -EBUSY : check_setup(arg);
		if (!ret) {
			p->setup = *(struct pix480_setup *)arg;
			p->configured = true;
		}
		break;
	case _IOW('V', BASE_VIDIOC_PRIVATE + 20, struct pix480_regs):
		ret = vb2_is_streaming(&video->vb2_q) && !streaming ? -EBUSY :
		      set_regs(vfe, streaming, arg);
		break;
	case _IOR('V', BASE_VIDIOC_PRIVATE + 21, struct pix480_status): {
		struct pix480_status *s = arg;

		*s = p->count;
		if (streaming && !s->errors)
			read_state(vfe, s);
		break;
	}
	case _IOW('V', BASE_VIDIOC_PRIVATE + 22, struct pix480_place):
		ret = streaming ? set_place(video, vfe, arg) : -EINVAL;
		break;
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&video->q_lock);
	return ret;
}

MODULE_IMPORT_NS("DMA_BUF");

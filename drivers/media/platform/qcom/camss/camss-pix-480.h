/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Pixel path of the Titan 480 IFE (SM8250): the hardware makes the pictures.
 *
 * One video node for each full IFE. Every buffer of it holds what the IFE makes of one frame of the
 * sensor: up to two NV12 pictures with scalers of their own, the RAW frame and the statistics.
 */
#ifndef CAMSS_PIX_480_H
#define CAMSS_PIX_480_H

#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_PIX_FMT_ISP480	v4l2_fourcc('Q', '4', '8', '0')

/* The planes of a buffer. One that is not in pix480_setup.planes stays as it is. */
enum pix480_plane {
	PIX480_VID,	/* NV12, "video" output */
	PIX480_DISP,	/* NV12, "display" output */
	PIX480_RAW,	/* the sensor's packed RAW frame */
	PIX480_STATS,	/* nine slots: HDR BE, HDR BHIST, TL BG, AWB BG, BHIST, RS, CS, IHIST, BF */
	PIX480_PLANES
};

struct pix480_picture {
	__u32 width, height;
	__u32 stride;		/* bytes, for both planes */
	__u32 uv_offset;	/* of the CbCr plane from the start of the buffer's plane */
};

/* BASE_VIDIOC_PRIVATE + 19, before the stream starts. */
struct pix480_setup {
	__u32 planes;		/* BIT(PIX480_*) */
	__u32 x, y, width, height;	/* the part of the sensor's frame that enters the IFE */
	struct pix480_picture picture[2];	/* PIX480_VID, PIX480_DISP */
	__u32 raw_stride, raw_height;
	__u32 stats_slot;	/* bytes for each of the statistics */
	__u32 stats_done;	/* groups of the bus to wait for besides the pictures, BIT(6 + n) */
	__u32 reserved[4];
};

/*
 * BASE_VIDIOC_PRIVATE + 20: registers of the pixel pipeline. Before the stream starts they are kept
 * and written when it does, each call replacing the last. Later they are written at once, or with
 * PIX480_REGS_NEXT together with the next buffer, for the frame after this one.
 */
#define PIX480_REGS_NEXT	(1U << 0)
struct pix480_regs {
	__u32 flags;
	__u32 count;
	__u64 regs;		/* array of {offset, value} */
};

/* BASE_VIDIOC_PRIVATE + 21 */
struct pix480_status {
	__u32 frames;		/* complete ones */
	__u32 broken;		/* where an output was missing */
	__u32 errors;		/* interrupts that reported a violation */
	__u32 bus, bus1, top[3], overflow, size, violation, ipp, camif, last_error;
	__u32 reserved[4];
};

/*
 * BASE_VIDIOC_PRIVATE + 22: pictures of one buffer's next frame go into other buffers, NV12 with the
 * stride of the setup, in place of the buffer's own planes. Only while the stream runs and for a
 * buffer that isn't queued. It holds until the next call for the same buffer; planes 0 undoes it.
 * What was imported is kept until the stream stops.
 */
struct pix480_place {
	__u32 index;		/* of the V4L2 buffer */
	__u32 planes;		/* BIT(PIX480_VID) | BIT(PIX480_DISP) */
	struct {
		__s32 fd;	/* dma-buf */
		__u32 y, uv;	/* offsets in it */
		__u32 reserved;
	} to[2];
};

#ifdef __KERNEL__
struct vfe_device;
struct vfe_line;
struct csid_device;
struct camss_buffer;
struct camss_video;

struct pix480 *pix480_create(struct device *dev);
int pix480_try_fmt(struct v4l2_format *f);
int pix480_check(struct camss_video *video);
long pix480_ioctl(struct camss_video *video, unsigned int cmd, void *arg);
void pix480_start(struct vfe_device *vfe);
void pix480_stop(struct vfe_device *vfe);
bool pix480_buffer(struct vfe_device *vfe, struct camss_buffer *buf);
void pix480_forget(struct camss_video *video);
u32 pix480_update_bits(struct vfe_device *vfe);
u32 pix480_irq_mask(struct vfe_device *vfe);
bool pix480_isr(struct vfe_device *vfe, u32 bus_status);
bool pix480_updated(struct vfe_device *vfe, u32 bus_status);
/* The receiver's side. Returns whether RDI0 is wanted for the RAW frame. */
bool pix480_csid(struct csid_device *csid, bool enable);
bool pix480_reg_allowed(u32 off, bool stats);
#endif

#endif

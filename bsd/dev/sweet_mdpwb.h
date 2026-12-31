/* sweet_mdpwb.c: the display writeback as hardware scaler (relish45). MIT. */
#ifndef _DEV_SWEET_MDPWB_H_
#define _DEV_SWEET_MDPWB_H_
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { SWEET_MDPWB_CSC_601_VIDEO, SWEET_MDPWB_CSC_601_FULL, SWEET_MDPWB_CSC_709_VIDEO, SWEET_MDPWB_CSC_709_FULL,
	SWEET_MDPWB_CSC_2020_VIDEO, SWEET_MDPWB_CSC_2020_FULL };
struct sweet_mdpwb_frame {
	uint32_t csc;                   /* SWEET_MDPWB_CSC_* */
	uint32_t src_w, src_h;          /* the NV12 surface */
	uint32_t sx, sy, sw, sh;        /* the rectangle read (even) */
	uint32_t src0, src1, sp0, sp1;  /* IOVAs of the Y and CbCr planes' starts, pitches */
	uint32_t dst, dp, dw, dh;       /* IOVA of the destination rectangle's first pixel, pitch, size */
	uint32_t dst_rgba;              /* 0: BGRA in memory, 1: RGBA */
	/* relish46 */
	uint32_t src_rgb;               /* 0: NV12 source; 1: BGRA, 2: RGBA (src1/sp1 unused) */
	uint32_t dst_yuv;               /* 1: NV12 destination through CDM0 (dst/dp: Y plane, dst1/dp1: CbCr plane) */
	uint32_t dst1, dp1, dst_csc;    /* dst_csc: SWEET_MDPWB_CSC_* of the destination (RGB -> YUV) */
	/* relish47: 10-bit 4:2:0 (P010: 16-bit samples, MSB-aligned; 'x420' / 'xf20') */
	uint32_t src_p010, dst_p010;
};
extern int sweet_mdpwb_on;
extern int sweet_mdpwb_p010_bad;         /* relish48: a 10-bit frame failed: 10-bit stays on the CPU */
int sweet_mdpwb_begin(void);            /* 0: ready and locked (call sweet_mdpwb_end) */
uint32_t sweet_mdpwb_map(const uint64_t *pa4k, uint32_t n);     /* 4 KiB pages -> IOVA (0: no room) */
int sweet_mdpwb_frame(const struct sweet_mdpwb_frame *f);       /* 0: written */
void sweet_mdpwb_end(void);
/*
 * relish56: a '420v'/'420f' surface scanned out as a layer of its own on VIG3, under the UI (SweetFramebuffer.cpp
 * presentGPU; proven with ProjectRelish tools/mdp/mdplayer.c). The panel's CTL0/LM0/LM1; the writeback keeps VIG2.
 */
#define SWEET_MDPVID_SLOTS      8u              /* surfaces mapped at once */
#define SWEET_MDPVID_PAGES      2048u           /* 8 MB each: 2560x1440 4:2:0 is 5.3 */
struct sweet_mdpvid {
	uint32_t src_w, src_h, sx, sy, sw, sh;  /* the surface, the rectangle read (even) */
	uint32_t y, c, yp, cp;                  /* IOVAs of the planes, pitches */
	uint32_t dx, dy, dw, dh;                /* panel pixels, across both mixers */
	uint32_t full;                          /* full range ('420f'); BT.709 either way, as the CPU path */
};
int sweet_mdpvid_ready(void);           /* 1: the SMMU bank is up and the panel's path is as probed */
uint32_t sweet_mdpvid_map(unsigned slot, const uint64_t *pa4k, uint32_t n);     /* IOVA, 0: no */
uint32_t sweet_mdpvid_stage(const struct sweet_mdpvid *v, int ui);      /* registers written; the CTL0 FLUSH bits to add */
void sweet_mdpvid_panic(void);
uint32_t sweet_mdp_window(unsigned first, const uint64_t *pa4k, uint32_t n);    /* relish123: ordinary memory for the display to read, in a row, from slot first on; 0: no */
int sweet_mdp_clock(int fast);          /* 460 MHz with MMCX at NOM (1) or 345 (0); 0: done */
int sweet_mmcx_vote(unsigned client, unsigned corner);  /* sweet_venus.c: 0 Venus, 1 the display; the higher wins */
#ifdef __cplusplus
}
#endif
#endif

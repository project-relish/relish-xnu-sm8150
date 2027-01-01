/*
 * relish136: light for the fingerprint sensor under the screen. The sensor is a camera; the finger has to be lit by the panel, far brighter than iOS
 * ever drives it. A helper (ios/fp, relish-fpd) says when it waits for a finger and where:
 *   kern.sweet_fp = "arm X Y R [RRGGBB]"	panel pixels; "off"; "light MS" (the light alone, to look at it)
 * From then on, until "off", a thin ring shows the place and a finger that comes down there is not iOS's. It makes, on a thread of its own:
 *   1. the picture darker, by as much as the panel is about to get brighter (the UI's blend stage in both mixers), and a round spot on a display pipe
 *      of its own above it (DMA2, which nothing else uses on iOS);
 *   2. the panel's high brightness, with the panel's own commands for it (the phone's device tree, panel samsung_oneplus_dsc, 90 Hz);
 *   3. two frames later the message "ready". When the finger leaves, or after 4 s, all of it goes back.
 * relish138: while it waits, new fingers up to FP_AROUND from the middle are kept from iOS as well (the lock screen took a finger beside the ring for
 * a long press and offered other wallpapers). 3003: the display went on or off; before it goes off everything here is put back.
 * relish139: "arm X Y R RRGGBB bare" shows no ring: SpringBoard draws something nicer there (ios/jb/sbglass.m).
 * The messages go to who waits for the soft interrupts 3000 (down), 3001 (ready), 3002 (gone) in /dev/pmem. Read, kern.sweet_fp says what there was.
 * MIT, as the rest of bsd/dev/sweet_*.
 */
#include <pexpert/arm64/board_config.h>
#if defined(ARM64_BOARD_CONFIG_SWEET) && !XNU_TARGET_OS_OSX
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>

extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void IOSleep(unsigned int milliseconds);
extern void sweet_pmem_post(uint32_t id);
extern int sweet_display_off;
extern int sweet_panel_lit(int on, unsigned *level);    /* sweet_sleep.c */
int sweet_fp_touch(unsigned id, int down, int x, int y);
void sweet_fp_screen(int off);

#define FP_DOWN         3000u
#define FP_READY        3001u
#define FP_GONE         3002u
#define FP_SCREEN       3003u
#define FP_NEAR         40                      /* a finger's middle may be so far outside the spot */
#define FP_AROUND       300

#define MDSS_PA         0x0ae00000ull           /* the MDP block is at +0x1000 */
#define MDSS_BYTES      0x4c000u
#define CTL0            0x01000u
#define FLUSH           (CTL0 + 0x18u)
#define EXT2            (CTL0 + 0x70u)          /* DMA2's stage in bits 3:0, one word a mixer */
#define VIG0            0x04000u
#define DMA2            0x28000u
#define LM0             0x44000u
#define LM1             0x45000u
#define UI_BLEND        0x68u                   /* the UI's stage, as the bootloader left it (sweet_mdpwb.c) */
#define SPOT_FIELD      6u                      /* the one above */
#define SPOT_BLEND      0x80u
#define LM_BITS         (1u << 17 | 1u << 7 | 1u << 6)
#define DMA2_BIT        (1u << 24)
/* past the second frame in the bootloader's display memory, which the display controller may read and XNU does not use */
#define SPOT_PA         0x9e330000ull
#define SPOT_SIDE       320u
#define SPOT_BYTES      (SPOT_SIDE * SPOT_SIDE * 4)     /* two pictures: the ring, the spot */
#define PANEL_W         1440
#define PANEL_H         3120

static LCK_GRP_DECLARE(fp_grp, "sweet_fp");
static LCK_MTX_DECLARE(fp_lock, &fp_grp);
static volatile uint32_t *fp_mdp, *fp_pix;
static struct {
	bool armed, want, started, busy;        /* busy: the thread is at the display */
	bool bare;                              /* armed, but somebody else draws the ring */
	int shown;                              /* 0 nothing, 1 the ring, 2 the light */
	bool dimmed;
	uint32_t dim;
	int x, y, r;
	uint32_t colour, drawn_colour;
	int drawn_r;
	int finger;                             /* -1: none */
	uint32_t kept;                          /* other fingers around the ring, a bit each */
	uint64_t until;                         /* not lit for longer */
	uint32_t ui_op[2], ui_const[2];
	unsigned downs, lights, failed, level;
	uint32_t ms;                            /* finger to "ready" */
	const char *why;
} fp = { .finger = -1, .r = 130, .colour = 0x00ffffu, .why = "" };

static uint32_t rd(uint32_t o) { return fp_mdp[o / 4]; }
static void wr(uint32_t o, uint32_t v) { fp_mdp[o / 4] = v; }

/* what is left of a picture's value, of 255, for the panel's level (0 to 1023) at the same light: (430 nit * level / 1023 / 600 nit) ^ (1 / 2.2) */
static uint32_t
fp_keep(unsigned level)
{
	static const struct { uint16_t level, keep; } t[] = { 
		{ 0, 9 }, { 1, 9 }, { 2, 13 }, { 4, 18 }, { 8, 24 }, { 16, 33 }, { 32, 45 }, { 64, 62 }, { 96, 75 }, { 128, 85 }, { 192, 102 }, { 256, 117 }, { 384, 140 }, { 512, 160 }, { 640, 177 }, { 768, 192 }, { 896, 206 }, { 1023, 219 }  };
	const unsigned n = sizeof(t) / sizeof(t[0]);
	for (unsigned i = 1; i < n; i++) {
		if (level <= t[i].level) {
			return t[i - 1].keep + (uint32_t)(t[i].keep - t[i - 1].keep) * (level - t[i - 1].level) / (uint32_t)(t[i].level - t[i - 1].level);
		}
	}
	return t[n - 1].keep;
}

/* the ring and the round spot, with soft edges, premultiplied */
static uint32_t
fp_pixel(uint32_t colour, uint32_t a)
{
	uint32_t p = a << 24;
	for (unsigned s = 0; s < 24; s += 8) {
		p |= ((colour >> s & 0xffu) * a / 255u) << s;
	}
	return p;
}

static uint32_t
fp_inside(int d, int r)                         /* d: distance squared in half pixels */
{
	const int in = 4 * r * r, out = 4 * (r + 2) * (r + 2);
	return d <= in ? 255u : d >= out ? 0u : (uint32_t)(255 * (out - d) / (out - in));
}

static void
fp_draw(void)
{
	const int c = (int)SPOT_SIDE / 2, r = fp.r;
	if (fp.drawn_r == r && fp.drawn_colour == fp.colour) {
		return;
	}
	for (int y = 0; y < (int)SPOT_SIDE; y++) {
		for (int x = 0; x < (int)SPOT_SIDE; x++) {
			const int dx = 2 * (x - c) + 1, dy = 2 * (y - c) + 1, d = dx * dx + dy * dy;
			const uint32_t at = (uint32_t)y * SPOT_SIDE + (uint32_t)x, a = fp_inside(d, r);
			fp_pix[at] = fp_pixel(0xffffffu, (a - a * fp_inside(d, r - 10) / 255u) * 3 / 4);
			fp_pix[SPOT_BYTES / 4 + at] = fp_pixel(fp.colour, a);
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	fp.drawn_r = r;
	fp.drawn_colour = fp.colour;
}

static bool
fp_flush(uint32_t bits)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(FLUSH, rd(FLUSH) | bits);
	for (unsigned i = 0; i < 60; i++) {
		if (!(rd(FLUSH) & bits)) {
			return true;
		}
		IOSleep(1);
	}
	return false;
}

/* show: 0 nothing, 1 the ring over iOS's picture, 2 the spot over a darker one */
static void
fp_spot(int show)
{
	static const uint16_t as[] = { 0x48, 0x4c, 0x60, 0x64, 0x6c, 0x74, 0x78 };      /* fetch, danger, safe, creq: as the UI's pipe */
	const uint32_t size = SPOT_SIDE << 16 | SPOT_SIDE;
	uint32_t bits = LM_BITS;
	if (show) {
		for (unsigned i = 0; i < sizeof(as) / sizeof(as[0]); i++) {
			wr(DMA2 + as[i], rd(VIG0 + as[i]));
		}
		wr(DMA2 + 0x00, size);
		wr(DMA2 + 0x04, size);
		wr(DMA2 + 0x08, 0);
		wr(DMA2 + 0x0c, size);
		wr(DMA2 + 0x10, (uint32_t)(fp.y - (int)SPOT_SIDE / 2) << 16 | (uint32_t)(fp.x - (int)SPOT_SIDE / 2));
		wr(DMA2 + 0x14, (uint32_t)SPOT_PA + (show == 2 ? SPOT_BYTES : 0));
		wr(DMA2 + 0x18, 0);
		wr(DMA2 + 0x1c, 0);
		wr(DMA2 + 0x20, 0);
		wr(DMA2 + 0x24, SPOT_SIDE * 4);
		wr(DMA2 + 0x28, 0);
		wr(DMA2 + 0x30, 0x000237ffu);           /* BGRA 8888, linear, with alpha */
		wr(DMA2 + 0x34, 0x03020001u);
		wr(DMA2 + 0x38, 0x80000000u);
		wr(DMA2 + 0x3c, 0);
		wr(DMA2 + 0x170, 0);
		for (uint32_t c = 0; c < 3; c++) {
			wr(DMA2 + 0x100 + 0x10 * c, 0);
			wr(DMA2 + 0x104 + 0x10 * c, 0);
			wr(DMA2 + 0x108 + 0x10 * c, size);
		}
		bits |= DMA2_BIT;
	}
	const bool dim = show == 2;
	for (uint32_t m = 0; m < 2; m++) {
		const uint32_t lm = m ? LM1 : LM0;
		if (dim && !fp.dimmed) {
			if (m == 0) {
				fp.dim = fp_keep(fp.level) << 16;
			}
			fp.ui_op[m] = rd(lm + UI_BLEND);
			fp.ui_const[m] = rd(lm + UI_BLEND + 4);
			wr(lm + UI_BLEND + 4, fp.dim);
			wr(lm + UI_BLEND, 0x100u);      /* the picture times that, nothing of what is below */
		} else if (!dim && fp.dimmed && rd(lm + UI_BLEND + 4) == fp.dim) {      /* a video layer may have set its own meanwhile */
			wr(lm + UI_BLEND + 4, fp.ui_const[m]);
			wr(lm + UI_BLEND, fp.ui_op[m]);
		}
		if (show) {
			wr(lm + SPOT_BLEND + 4, 0x00ff00ffu);
			wr(lm + SPOT_BLEND, 0x600u);    /* spot + picture * (1 - its alpha) */
		}
		wr(EXT2 + 4 * m, show ? SPOT_FIELD : 0);
	}
	fp.dimmed = dim;
	if (!fp_flush(bits)) {
		fp.failed++;
		fp.why = show ? "the display did not take the spot" : "the display did not take the spot away";
	}
}

static bool
fp_ready(void)
{
	if (fp_mdp == NULL) {
		/* not ml_io_map: its part of the address space is small (sweet_pmem.c, pm_io) */
		const vm_offset_t m = ml_io_map_unmappable((vm_offset_t)MDSS_PA, MDSS_BYTES, VM_WIMG_IO);
		fp_mdp = m != 0 ? (volatile uint32_t *)(m + 0x1000) : NULL;
	}
	if (fp_pix == NULL) {
		fp_pix = (volatile uint32_t *)ml_io_map_unmappable((vm_offset_t)SPOT_PA, (2 * SPOT_BYTES + PAGE_MASK) & ~(vm_size_t)PAGE_MASK, VM_WIMG_IO);
	}
	if (fp_mdp == NULL || fp_pix == NULL) {
		fp.why = "no memory";
	} else if (sweet_display_off) {
		fp.why = "the display is off";
	} else if ((rd(CTL0) & 7u) != 5u || rd(LM1) != 0x80000000u || (fp.shown == 0 && ((rd(EXT2) | rd(EXT2 + 4)) & 0xfu) != 0)) {
		fp.why = "the display is set up in another way";
	} else {
		return true;
	}
	fp.failed++;
	return false;
}

static uint64_t
fp_in_ms(uint32_t ms)
{
	uint64_t t;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &t);
	return t;
}

static void
fp_thread(__unused void *arg, __unused wait_result_t r)
{
	for (;;) {
		lck_mtx_lock(&fp_lock);
		if (fp.want && mach_absolute_time() >= fp.until) {
			fp.want = false;
		}
		const int was = fp.shown;
		int now = fp.want ? 2 : fp.armed && !fp.bare ? 1 : 0;
		if (now == was) {
			if (now == 2) {
				(void)assert_wait_deadline((event_t)&fp, THREAD_UNINT, fp.until);
			} else {
				(void)assert_wait((event_t)&fp, THREAD_UNINT);
			}
			lck_mtx_unlock(&fp_lock);
			(void)thread_block(THREAD_CONTINUE_NULL);
			continue;
		}
		const uint64_t began = mach_absolute_time();
		if (now > was && !fp_ready()) {
			fp.want = false;
			fp.armed = fp.armed && (was == 1 || fp.bare);
			lck_mtx_unlock(&fp_lock);
			continue;
		}
		if (now) {
			fp_draw();
		}
		fp.busy = true;
		fp.shown = now;
		lck_mtx_unlock(&fp_lock);               /* fingers come and go meanwhile; only this thread touches the light */
		if (was == 2) {
			(void)sweet_panel_lit(0, NULL);
		}
		if (now == 2) {
			(void)sweet_panel_lit(2, &fp.level);    /* only asks */
		}
		fp_spot(now);
		if (now == 2) {
			if (!sweet_panel_lit(1, NULL)) {
				fp.failed++;
				fp.why = "the panel did not take its high brightness";
			}
			IOSleep(24);                    /* two frames at that light */
			uint64_t ns;
			absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
			fp.ms = (uint32_t)(ns / 1000000);
			fp.lights++;
			if (fp.want && fp.finger >= 0) {
				sweet_pmem_post(FP_READY);
			}
		}
		fp.busy = false;
	}
}

/* a finger of the touch controller's, before iOS sees it; down: 1 new, 2 moved, 0 up. 1: it is not iOS's.
 * Only new ones are taken: iOS would wait for the end of one it knows */
int
sweet_fp_touch(unsigned id, int down, int x, int y)
{
	int ours = 0;
	if (!fp.armed && fp.finger < 0 && fp.kept == 0) {
		return 0;
	}
	lck_mtx_lock(&fp_lock);
	const int dx = x - fp.x, dy = y - fp.y, d = dx * dx + dy * dy;
	if (fp.finger == (int)id) {
		ours = 1;
		if (!down) {
			fp.finger = -1;
		}
		if (fp.want && (!down || d > 4 * fp.r * fp.r)) {        /* up, or slid away */
			fp.want = false;
			sweet_pmem_post(FP_GONE);
			thread_wakeup((event_t)&fp);
		}
	} else if (fp.kept & (1u << id)) {
		ours = 1;
		if (!down) {
			fp.kept &= ~(1u << id);
		}
	} else if (down == 1 && fp.armed && fp.finger < 0 && !fp.want && !sweet_display_off && d <= (fp.r + FP_NEAR) * (fp.r + FP_NEAR)) {
		ours = 1;
		fp.finger = (int)id;
		fp.want = true;
		fp.until = fp_in_ms(4000);
		fp.downs++;
		sweet_pmem_post(FP_DOWN);
		thread_wakeup((event_t)&fp);
	} else if (down == 1 && fp.armed && d <= FP_AROUND * FP_AROUND) {
		ours = 1;
		fp.kept |= 1u << id;
	}
	lck_mtx_unlock(&fp_lock);
	return ours;
}

/* the display goes off (before it does) or is on again */
void
sweet_fp_screen(int off)
{
	static int was = -1;
	if (off && (fp.armed || fp.want || fp.shown != 0)) {
		lck_mtx_lock(&fp_lock);
		if (fp.want) {
			sweet_pmem_post(FP_GONE);
		}
		fp.armed = false;
		fp.want = false;
		thread_wakeup((event_t)&fp);
		lck_mtx_unlock(&fp_lock);
		for (unsigned i = 0; i < 60 && (*(volatile int *)&fp.shown != 0 || *(volatile bool *)&fp.busy); i++) {
			IOSleep(5);
		}
	}
	if (off != was) {
		was = off;
		sweet_pmem_post(FP_SCREEN);
	}
}

static int
fp_number(const char **p, int base)
{
	int v = 0, any = 0;
	while (**p == ' ') {
		(*p)++;
	}
	for (;; (*p)++, any = 1) {
		const char c = **p;
		const int n = c >= '0' && c <= '9' ? c - '0' : base == 16 && c >= 'a' && c <= 'f' ? c - 'a' + 10 : base == 16 && c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
		if (n < 0 || v > 0xffffff) {
			return any ? v : -1;
		}
		v = v * base + n;
	}
}

static int
sysctl_sweet_fp(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[256];
	int err = 0;
	if (req->newptr != USER_ADDR_NULL) {
		if (req->newlen == 0 || req->newlen >= 64) {
			return EINVAL;
		}
		if ((err = SYSCTL_IN(req, s, req->newlen)) != 0) {
			return err;
		}
		s[req->newlen] = 0;
		lck_mtx_lock(&fp_lock);
		if (!fp.started) {
			thread_t t = THREAD_NULL;
			fp.started = kernel_thread_start(fp_thread, NULL, &t) == KERN_SUCCESS;
			if (t != THREAD_NULL) {
				thread_deallocate(t);
			}
		}
		if (strncmp(s, "arm ", 4) == 0 || strncmp(s, "light", 5) == 0) {
			const bool arm = s[0] == 'a';
			const char *p = s + (arm ? 4 : 5);
			if (arm) {
				const int x = fp_number(&p, 10), y = fp_number(&p, 10), r = fp_number(&p, 10), c = fp_number(&p, 16);
				const int half = (int)SPOT_SIDE / 2;
				if (fp.want || fp.shown == 2) {
					err = EBUSY;
				} else if (r < 20 || r > half - 4 || x < half || x > PANEL_W - half || y < half || y > PANEL_H - half) {
					err = EINVAL;
				} else {
					fp.x = x;
					fp.y = y;
					fp.r = r;
					fp.colour = c >= 0 ? (uint32_t)c & 0xffffffu : 0x00ffffu;	/* cyan, as other systems for these sensors */
					while (*p == ' ') {
						p++;
					}
					fp.bare = c >= 0 && strncmp(p, "bare", 4) == 0;
					fp.armed = true;
					thread_wakeup((event_t)&fp);
				}
			} else {
				const int ms = fp_number(&p, 10);
				if (fp.x == 0) {
					err = EINVAL;
				} else {
					fp.want = true;
					fp.until = fp_in_ms(ms > 0 && ms <= 4000 ? (uint32_t)ms : 1000);
					thread_wakeup((event_t)&fp);
				}
			}
		} else if (strncmp(s, "off", 3) == 0) {
			fp.armed = false;
			fp.want = false;
			thread_wakeup((event_t)&fp);
		} else {
			err = EINVAL;
		}
		lck_mtx_unlock(&fp_lock);
		if (err != 0) {
			return err;
		}
	}
	snprintf(s, sizeof(s), "%s%s at %d %d, %d wide, colour %06x | fingers %u, lights %u (last ready after %u ms, panel level %u), failed %u%s%s",
	    fp.armed ? "armed" : "off", fp.shown == 2 ? ", lit" : fp.shown || (fp.armed && fp.bare) ? ", shown" : "", fp.x, fp.y, 2 * fp.r, fp.colour, fp.downs, fp.lights, fp.ms, fp.level, fp.failed,
	    fp.why[0] ? ": " : "", fp.why);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fp, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fp, "A",
    "the light for the fingerprint sensor: arm X Y R [RRGGBB], light MS, off");
#endif /* ARM64_BOARD_CONFIG_SWEET */

/*
 * Built-in IOMobileFramebuffer for SWEET: the ABL's continuous-splash
 * framebuffer (1080x2400 a8r8g8b8 in RAM, the panel scans it out by
 * itself) as the main display, driven by CoreAnimation's CPU renderer.
 *
 * IOMobileFramebuffer.framework (iOS 16.7) counts /arm-io children with
 * device_type "display-subsystem", waits for that many services matching
 * IOServiceMatching("IOMobileFramebuffer"), opens each with type 0 and
 * reads canvas-width/canvas-height from the service's provider. The class
 * here (AppleCLCD, an IOMobileFramebuffer) matches the /arm-io/disp0 nub.
 *
 * User client selectors used by CoreAnimation:
 *   3  GetLayerDefaultSurface [layer, ?] -> [IOSurface port name]
 *   4  SwapBegin -> [swap id]
 *   5  SwapEnd, struct 0x46c: +0x50 swap id, +0x54 IOSurface id per layer
 *      (4 layers), +0x64 rect a / +0xc4 rect b per layer (int x,y,w,h),
 *      +0x104 enabled layer mask
 *   6  SwapWait, 7 GetID, 8 GetDisplaySize -> [w, h],
 *   12 RequestPowerChange [state]: 0 = display off (backboardd, power
 *      button / auto-lock), else on. Off fades the panel out over a few
 *      vsyncs (halving each pixel) and keeps it black until on again;
 *      the panel itself stays powered (AMOLED black pixels are off).
 *   18 IsMainDisplay,
 *   28 GetDotPitch, 72 Enable/DisableNotifications [func, refcon, type, 0]
 * Everything else is accepted and logged once.
 *
 * SwapEnd copies the enabled layers' surfaces into the panel memory (no
 * scaling, CPU copy). Vsync (notification type 5) is a 60 Hz timer that
 * sends (count, mach_absolute_time, 0) as 32-bit halves to clients that
 * enabled it, through the port they registered (IOConnectSetNotificationPort).
 *
 * The panel memory itself is published as an IOSurface and returned as the
 * default framebuffer surface. The kernel text console keeps drawing over
 * the GUI by default: boot-arg sweetfb_noconsole=1 stops drawing it from
 * the first swap on (it still reaches the persistent log; panics draw).
 */
#include "SweetSurface.h"
static void sweet_video_link_init(void);     /* relish57 */
extern "C" void sweet_hitch_swap(uint64_t now);
#include "../../../bsd/dev/sweet_mdpwb.h"      /* relish56: the video layer */

extern "C" int sweet_console_muted;     /* osfmk/console/serial_console.c */
extern "C" void sweet_bootpic_draw(uintptr_t base, uint32_t rowbytes, uint32_t width, uint32_t height);
extern "C" bool sweet_recovery_on(void);
extern "C" void sweet_bootpic_stop(void);       /* osfmk/console/sweet_bootpic.c */
extern "C" uint32_t redwood_gpu_last(void);                                     /* bsd/dev/sweet_gpu.c */
extern "C" bool redwood_gpu_ready(void);
extern "C" int sweet_gpu_window_alloc(uint64_t bytes, uint64_t *base);         /* 0144 */
extern "C" int sweet_gpu_map_at(uint64_t iova, const uint64_t *pages, uint32_t npages);
extern "C" void sweet_gpu_unmap_at(uint64_t iova, uint64_t bytes);              /* relish106 */
extern "C" uint32_t sweet_gpu_submit_v2(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy);
extern "C" int sweet_gpu_pool_alloc(uint64_t bytes, uint64_t *pa);
extern "C" void sweet_play_flip(uint64_t now);          /* bsd/dev/sweet_touch.c */
extern "C" int sweet_gpu_pool_alloc_below(uint64_t bytes, uint64_t align, uint64_t limit, uint64_t *pa);
extern "C" int sweet_gpu_wait_fence_ns(uint32_t fence, uint64_t timeout_ns);   /* 0144 */
static bool sweet_fb_metal;     /* 0145: sweetmtl=2 */
static bool sweet_fb_present_at_swap = true; /* 0157: test immediate GPU present vs. vsync-only */
static bool sweet_fb_scanout_diag;
/*
 * 0169: frame hand-over between CoreAnimation and the display (boot-arg sweetfbsync, default 1; 0 = as before).
 * A swap waits (at most 4 ms) for the swapping process's drawing to reach the GPU ring when none has arrived
 * since its last swap; the CPU copy waits for that process's own last job (not everyone's) and never shows a
 * frame whose drawing has not finished before 60 vsyncs (was 6); SwapWait (selector 6) blocks until the swap is
 * on the panel (at most 50 ms). The 5 s statistics count all of this with or without the boot-arg.
 */
static bool sweet_fb_sync = true;
/*
 * 2026-11-19: what SwapWait waits for, switchable at run time (no boot-arg room): sysctl kern.sweet_fb_swapwait=
 * 1 (default, as 0169): until the named swap is on the panel; 2: the same, except a wait on the newest swap returns at
 * once (the frame just handed over is not waited for, earlier ones still are); 0: never waits. The 5 s statistics
 * count which swap the calls name and how long they blocked, whatever the mode.
 */
static int sweet_fb_swapwait_mode = 1;
/*
 * 0170: frames of more than one layer (Subway Surfers: the game's Metal layer plus another, every few frames)
 * took present(): each layer pasted opaque in turn straight into the scanned panel memory, its alpha and its
 * source size (rect a) ignored, while a GPU blit of the previous one-layer frame could still land on top
 * later. With sweetfbcompose (default 1) they are composed in a cached buffer first (scaled from rect a to
 * rect b, upper layers premultiplied source-over), the GPU's blits are waited for, then one scaled copy.
 * sweetfbcompose=0: present() as before. The GPU blit takes rect a's size as its source too.
 */
static bool sweet_fb_compose = true;
static bool sweet_fb_opaque_flag = true;   /* 0172: sweetfbopaqueflag, see sweet_fb_layer_is_opaque */
/*
 * 0184: IOMobileFramebuffer layers persist across swaps. A swap carries only the layers it sets (rec+0x104; a NULL
 * surface = enable bit with id 0 = layer off); one it does not mention keeps its previous surface and rects.
 * CoreAnimation sends just its own layer (1) when only the UI changed and leaves the game's (0) as it was: the kernel
 * took each swap as the whole screen and showed CA's layer alone, with a transparent hole where the game is ->
 * black (Subway Surfers: every "other top layer" frame was layer 1 alone). Boot-arg sweetfbpersist=0: as before.
 */
static bool sweet_fb_persist = true;
/*
 * 0185: layer order. With 0184's persistent layers Subway Surfers "froze": the game paused under an overlay that
 * CoreAnimation drew in its own layer 1 while it kept the game's layer 0 on; 0171 drew layer 0 on top and hid it
 * (killing the game brought the home screen back). So the higher index is the TOP: the app's Metal layer lies under
 * CA's layer, which is transparent where the game shows. (0171's opposite conclusion came from 0170 treating an
 * all-alpha-0 layer as opaque.) An upper layer whose samples are all alpha 0 is left out (GPU path: the lower layer
 * alone); a partly transparent one is blended on the CPU. Boot-arg sweetfbtop=0: layer 0 on top, as 0171.
 */
static bool sweet_fb_high_on_top = true;
/*
 * 0236: the Dynamic Island over a full-screen game. 0225 sent every game frame whose (otherwise transparent)
 * CoreAnimation layer had a visible pixel in its top/bottom edge band to the CPU blend: the game ran much slower,
 * and the island still did not show (presentComposed's own 8x8 alpha grid left the layer out). Now the frame stays
 * on the GPU: the game layer is blitted whole except a box around the visible pixels of the top band (the
 * island), which is copied from the CoreAnimation layer. The box's transparent corners show black (the island
 * is black). The bottom band (home indicator) is not drawn, as before 0225. Boot-arg sweetfbisland=0: off.
 */
static bool sweet_fb_island = true;
static bool sweet_fb_yuv = true;       /* sweetfbyuv: draw '420v'/'420f' video layers (presentComposed) */
/*
 * 0171: layer order. Subway Surfers (0170 log): layer 0 = the game's drawable (flag byte 0x467+layer = 1),
 * layer 1 = CoreAnimation's own framebuffer surface (2/3), fully opaque or fully transparent. Drawing layer 0
 * lowest hid the game (all black). The record's layer 0 is the TOP: composition goes from the highest
 * index up. And a top layer covering the whole display with opaque samples needs nothing below it: the GPU
 * blits it alone (no CPU composition).
 */
extern "C" int proc_selfpid(void);
extern "C" uint64_t sweet_avoid_moves;  /* osfmk/kern/sched_clutch.c: threads moved off a little core */
extern "C" uint32_t sweet_mtl_pid_submits(int pid, uint32_t *last_fence);      /* SweetAccelerator.cpp, 0169 */
/* relish109: frames promised before their drawing is on the GPU's ring (SweetAccelerator.cpp, SweetMethodFramePromise) */
extern "C" uint32_t sweet_frame_open(int pid);
extern "C" bool sweet_frame_is_kept(uint32_t ticket);
extern "C" bool sweet_fb_frame_surface(uint32_t id);
extern "C" void sweet_fb_frame_kept(void);
extern "C" bool sweet_try_skips(int what);      /* relish117, bsd/dev/sweet_ufs.c */
extern "C" void sweet_mark(const char *what, uint64_t a, uint64_t b);
/* 0151: frame statistics, logged every 5 s while frames come (swaps; shown at the swap, at a vsync; GPU busy) */
static struct {
	uint64_t window_start, last_swap, max_gap;
	uint32_t swaps, at_swap, at_vsync, busy;
	/* 0153: what CoreAnimation does between frames: vsyncs delivered, gaps between swaps, every selector */
	uint32_t vsync_sent, gap17, gap34, gap50, gap_more;
	uint32_t ticks, gpu_busy_ticks;         /* 0155: vsync ticks, and those with GPU work still running */
	/*
	 * 0169: nowork: swaps with no GPU job from the swapping process since its previous swap; late: of those, a
	 * job came within the 4 ms wait; forced: frames copied by the CPU before their drawing finished; reswap: a
	 * swap naming a surface of the frame still waiting to be shown (CoreAnimation draws into it again);
	 * cpu_metal: Metal frames the CPU copied; gpu_skip: why (setup, layers, no layer, surface, bounds, slot);
	 * swapwait / swapwait_to: SwapWait calls, and those that ran out.
	 */
	uint32_t nowork, late, forced, reswap, cpu_metal, gpu_skip[6], swapwait, swapwait_to;
	/*
	 * 2026-11-19 (UI at ~29 fps with no stage saturated): which swap each SwapWait names, against the newest swap at
	 * the call (newest = the one just swapped, previous = one before, older, never begun / not waited), and the time
	 * the calls blocked in all (absolute time).
	 */
	uint32_t sw_newest, sw_previous, sw_older, sw_nowait;
	uint64_t sw_blocked;
	/* 0170: composed frames, their layers drawn opaque / blended, GPU blits still running before one, its cost */
	uint32_t composed, comp_opaque, comp_blend, comp_skipped, comp_gpu_wait;
	uint32_t top_only;                      /* 0171: multi-layer frames shown as their opaque top layer, on the GPU */
	uint32_t persisted;                     /* 0184: swaps that kept a layer from earlier swaps */
	uint32_t top_clear;                     /* 0185: two-layer frames whose top layer was all transparent */
	uint32_t island;                        /* 0236: of those, frames drawn with the top band's visible box */
	/* Phase 1 for DPU planes: exclusive reason for CPU composition and inclusive CPU time. */
	uint32_t cpu_compose_reason[4];          /* video, translucent top, >2 layers, other */
	uint64_t cpu_compose_time[4];            /* mach_absolute_time ticks */
	/*
	 * 0173: what the display reads. Top layer sampled (8x8 RGB) as the GPU blit is queued: frames of the game's
	 * flagged layer / of any other top layer, and those with >= 16 of 64 samples black.
	 */
	uint32_t seen_game, black_game, seen_other, black_other;
	uint64_t comp_time;
	uint32_t sel[128];
} sweet_fb_stats;

enum {
	SWEET_FB_COMPOSE_VIDEO = 0,
	SWEET_FB_COMPOSE_TRANSLUCENT = 1,
	SWEET_FB_COMPOSE_LAYERS3 = 2,
	SWEET_FB_COMPOSE_OTHER = 3,
};

#if defined(SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <IOKit/system.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>
#include <kern/kern_types.h>   /* 0169: THREAD_UNINT, THREAD_TIMED_OUT */
#include <sys/proc.h>
#include <sys/sysctl.h>    /* 2026-11-19: kern.sweet_fb_swapwait */
static int sweet_fb_promise = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_promise, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_promise, 0,
    "CoreAnimation goes on before its frame's GPU work is put together; the display holds the frame until it is (1), or it waits as before (0)");
static struct {
	uint64_t asked, granted, held, in_time, forced, ns, max_ns;     /* asked: by the driver; held: swaps that came before their work */
} sweet_fbp;
static struct { uint32_t id; uint64_t at; } sweet_fbp_shown[16];        /* surfaces swapped lately */
static uint32_t sweet_fbp_next;

static uint32_t sweet_fbp_queued(uint32_t *stuck, bool *third);        /* relish111 */

static int
sysctl_sweet_fb_promise_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[448];
	uint32_t stuck = 0;
	bool third = false;
	const uint32_t queued = sweet_fbp_queued(&stuck, &third);
	const uint64_t n = sweet_fbp.held;
	snprintf(s, sizeof(s), "promises asked for %llu, given %llu; swaps with their work there %llu, held %llu: average %llu us, longest %llu us, shown without %llu"
	    " | panel buffers %u: frames copied behind a flip not yet taken %u, looks with no buffer free %u",
	    sweet_fbp.asked, sweet_fbp.granted, sweet_fbp.in_time, n, n ? sweet_fbp.ns / n / 1000 : 0, sweet_fbp.max_ns / 1000, sweet_fbp.forced,
	    third ? 3 : 2, queued, stuck);
	if (req->newptr != USER_ADDR_NULL) {
		bzero(&sweet_fbp, sizeof(sweet_fbp));
	}
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_promise_stats, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_promise_stats, "A",
    "frames promised by the GPU driver (kern.sweet_fb_promise); any write starts it again");

/* 2026-11-19: the SwapWait mode above, at run time */
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_swapwait, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_swapwait_mode, 0,
    "SweetFramebuffer SwapWait: 1 until shown (default), 2 not on the newest swap, 0 never");

static int
sysctl_sweet_fb_compose_stats SYSCTL_HANDLER_ARGS
{
	char buf[256];
	uint64_t ns[4];
	for (unsigned i = 0; i < 4; i++) {
		absolutetime_to_nanoseconds(sweet_fb_stats.cpu_compose_time[i], &ns[i]);
	}
	int n = snprintf(buf, sizeof(buf),
	    "video %u/%llu us translucent %u/%llu us layers3 %u/%llu us other %u/%llu us",
	    sweet_fb_stats.cpu_compose_reason[0], ns[0] / 1000,
	    sweet_fb_stats.cpu_compose_reason[1], ns[1] / 1000,
	    sweet_fb_stats.cpu_compose_reason[2], ns[2] / 1000,
	    sweet_fb_stats.cpu_compose_reason[3], ns[3] / 1000);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_compose_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_fb_compose_stats, "A", "SweetFramebuffer CPU software composition/display counts and time in current 5s window");

static void
sweet_fb_compose_record(unsigned reason, uint64_t began)
{
	if (reason < 4) {
		sweet_fb_stats.cpu_compose_reason[reason]++;
		sweet_fb_stats.cpu_compose_time[reason] += mach_absolute_time() - began;
	}
}

#define SWEET_FB_OFF_CLEARS 30u        /* 0259: vsyncs the panel is cleared again after display off */

enum {
	kSweetFBGetLayerDefaultSurface  = 3,
	kSweetFBSwapBegin               = 4,
	kSweetFBSwapEnd                 = 5,
	kSweetFBSwapWait                = 6,
	kSweetFBGetID                   = 7,
	kSweetFBGetDisplaySize          = 8,
	kSweetFBRequestPowerChange      = 12,
	kSweetFBSetDigitalOutMode       = 23,   /* 0x17 [color ID, timing ID] (macOS; order seen 2026-12-30) */
	kSweetFBGetDigitalOutState      = 25,   /* 0x19 -> [plugged in] (relish119) */
	kSweetFBIsMainDisplay           = 18,
	kSweetFBGetDotPitch             = 28,
	kSweetFBNotifications           = 72,
};

#define SWEET_FB_SWAP_REC_SIZE          0x46c
#define SWEET_FB_LAYERS                 4
#define SWEET_FB_NOTIFY_TYPES           8
#define SWEET_FB_NOTIFY_VSYNC           5
#define SWEET_FB_NOTIFY_HOTPLUG         0       /* IOMobileFramebufferEnableHotPlugDetectNotifications */
#define SWEET_FB_VSYNC_US               16667
extern "C" int sweet_quiet;             /* kern.sweet_quiet (bsd/dev/sweet_sleep.c): bit 1, no panel refresh while off */
extern "C" int sweet_panel(int what);   /* the panel's sleep (same file): 0 in, 1 out but dark, 2 light */
#if !XNU_TARGET_OS_OSX
extern "C" void sweet_fp_screen(int off);        /* bsd/dev/sweet_fp.c */
#endif
extern "C" void sweet_mdss_rest(int rest);      /* the display controller's (bsd/dev/sweet_mdpwb.c) */
extern "C" int sweet_mdss_resting;
extern "C" void sweet_gpu_power(int on);        /* its sleep (same file) */
extern "C" void sweet_gpu_memory(int low);      /* the memory's speed (bsd/dev/sweet_gpu.c) */
extern "C" int sweet_display_off;       /* kern.sweet_display_off (bsd/dev/sweet_keys.c): slpid's raise to wake */
extern "C" int sweet_lowpower;          /* bsd/dev/sweet_cpufreq.c: Low Power Mode, set by sweet-displayd */
extern "C" void sweet_cpufreq_frame(void);   /* bsd/dev/sweet_cpufreq.c frame boost */
static uint32_t sweet_fb_vsync_us = SWEET_FB_VSYNC_US; /* adjustable synthetic display tick */
static uint32_t sweet_fb_timer_fallbacks;
#if XNU_TARGET_OS_OSX
/* Panel line-counter phase lock is useful while healthy, but never let it stall the software clock. */
static uint64_t sweet_fb_last_timer_tick;
static bool sweet_fb_force_timer_vsync;
#endif
/*
 * 0198: the panel's own refresh. The OnePlus 7 Pro's panel runs in DSI command mode and paces itself: the display
 * controller's INTF1 tear check (0x0ae6b800 + 0x280..) sends a frame each time the panel's TE says so (autorefresh
 * +0x2b4 = 80000001), measured 16.706-16.712 ms = 59.84-59.86 Hz (vsyncprobe, 2026-11-09). The 60.000 Hz this
 * driver published made CoreAnimation's own frame clock (it never asks for vsync notifications, 0154) drift one
 * frame against the panel every ~7 s. At start the line counter (+0x2b0, 0 .. height once a frame) is read for
 * ~100 ms: the measured period is published (IOMFBDisplayRefresh, modes) and runs the vsync timer, which also keeps
 * its ticks at the frame's start from then on. Boot-arg sweetfblock=0: as before (60 Hz timer, nothing read).
 */
#define SWEET_FB_INTF1_PAGE     0x0ae6b000ull
#define SWEET_FB_INTF1_OFF      0x800u
#define SWEET_FB_TE_HEIGHT      0x294u          /* tear check: the frame's lines (0c30 = 3120) */
#define SWEET_FB_TE_LINE        0x2b0u          /* line counter */
#define SWEET_FB_TE_AUTOREFRESH 0x2b4u          /* bit 31: autorefresh on */
static volatile uint32_t *sweet_fb_te;          /* INTF1's registers, mapped for good (NULL: not locked) */
static uint32_t sweet_fb_te_height;
static uint64_t sweet_fb_period_ns;             /* measured frame period (0: none) */
/*
 * 2026-12-19: on hotdogg (iOS) the measurement failed at boot and the driver published 60.000 Hz with an unlocked
 * 60 Hz timer, while the panel ran at 89.70 Hz (vsyncprobe refresh263: 11.148 ms, autorefresh 80000001, 3120 lines,
 * line counter cycling): CoreAnimation's 60 fps landed on 1 or 2 panel refreshes unevenly, small hitches everywhere.
 * The boot log had already rotated, so the reason is kept: kern.sweet_fb_refresh shows the result, each failed
 * attempt's reason and the attempt count. The measurement is retried (6 attempts, 100 ms apart: right after the 90 Hz
 * command the panel may not have settled), and kern.sweet_fb_relock=1 measures again at run time, locks the timer and
 * republishes IOMFBDisplayRefresh (backboardd reads it when it starts: respring after).
 */
static char sweet_fb_refresh_why[256];
static unsigned sweet_fb_refresh_tries;
static bool sweet_fb_vsync_arg;                 /* boot-arg sweetfb_vsync: a fixed rate, never locked */
static void
sweet_fb_refresh_note(const char *what)
{
	size_t n = strnlen(sweet_fb_refresh_why, sizeof(sweet_fb_refresh_why));
	if (n + 2 < sizeof(sweet_fb_refresh_why)) {
		snprintf(sweet_fb_refresh_why + n, sizeof(sweet_fb_refresh_why) - n, "%s%s", n ? "; " : "", what);
	}
	IOLog("SWEET FB: panel refresh: %s\n", what);
}

static bool
sweet_fb_measure_refresh(void)
{
	uint32_t lock = 1;
	(void)PE_parse_boot_argn("sweetfblock", &lock, sizeof(lock));
	if (!lock) {
		sweet_fb_refresh_note("not measured (sweetfblock=0)");
		return false;
	}
	/* measured again at run time (kern.sweet_fb_relock): the registers already mapped for good */
	IOMemoryDescriptor *md = NULL;
	IOMemoryMap *map = NULL;
	volatile uint32_t *te = sweet_fb_te;
	if (te == NULL) {
		md = IOMemoryDescriptor::withPhysicalAddress(SWEET_FB_INTF1_PAGE, 0x1000, kIODirectionInOut);
		map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
		if (map == NULL) {
			sweet_fb_refresh_note("INTF1 not mapped");
			OSSafeReleaseNULL(md);
			return false;
		}
		te = (volatile uint32_t *)(map->getVirtualAddress() + SWEET_FB_INTF1_OFF);
	}
	uint32_t height = te[SWEET_FB_TE_HEIGHT / 4] & 0xffff, autorefresh = te[SWEET_FB_TE_AUTOREFRESH / 4];
	if (!(autorefresh & 0x80000000u) || height < 1000 || height > 4000) {
		char why[96];
		snprintf(why, sizeof(why), "tear check not as probed (autorefresh %08x, height %u)", autorefresh, height);
		sweet_fb_refresh_note(why);
		OSSafeReleaseNULL(map);
		OSSafeReleaseNULL(md);
		return false;
	}
	/*
	 * Frame starts = the line counter going back down, for 300 ms. 2026-12-19 (relish20, hotdogg): the average over
	 * 7 starts came out 29.7 and 24.2 ms while the panel ran at 11.15 ms (vsyncprobe): frames were missed, and 24.2 ms
	 * was taken as the period (41 Hz published). A missed frame only makes an interval a multiple of the period, so
	 * the period is the SHORTEST interval, taken only when at least 3 intervals agree with it within 2%.
	 */
	uint64_t began = mach_absolute_time(), limit, prevStart = 0, t;
	nanoseconds_to_absolutetime(300 * NSEC_PER_MSEC, &limit);
	uint64_t iv[40];
	unsigned starts = 0, n = 0;
	uint32_t prev = te[SWEET_FB_TE_LINE / 4] & 0xffff;
	while (n < 40 && (t = mach_absolute_time()) - began < limit) {
		uint32_t line = te[SWEET_FB_TE_LINE / 4] & 0xffff;
		if (line + 16 < prev) {
			if (starts++ != 0) {
				iv[n++] = t - prevStart;
			}
			prevStart = t;
		}
		prev = line;
	}
	uint64_t shortest = 0;
	for (unsigned i = 0; i < n; i++) {
		uint64_t ins = 0;
		absolutetime_to_nanoseconds(iv[i], &ins);
		iv[i] = ins;
		if (ins >= 5000000 && (shortest == 0 || ins < shortest)) {      /* < 5 ms: not a frame (200 Hz) */
			shortest = ins;
		}
	}
	unsigned agree = 0;
	uint64_t sum = 0;
	for (unsigned i = 0; i < n; i++) {
		if (shortest != 0 && iv[i] >= shortest && iv[i] <= shortest + shortest / 50) {
			agree++;
			sum += iv[i];
		}
	}
	uint64_t ns = agree != 0 ? sum / agree : 0;
	if (agree < 3 || ns < 8000000 || ns > 25000000) {       /* 40 - 125 Hz */
		char why[160];
		snprintf(why, sizeof(why), "%u frame starts in 300 ms, shortest %llu ns, %u agree (%llu %llu %llu %llu ns ...)",
		    starts, shortest, agree, n > 0 ? iv[0] : 0, n > 1 ? iv[1] : 0, n > 2 ? iv[2] : 0, n > 3 ? iv[3] : 0);
		sweet_fb_refresh_note(why);
		OSSafeReleaseNULL(map);
		OSSafeReleaseNULL(md);
		return false;
	}
	if (sweet_fb_te == NULL) {
		sweet_fb_te = te;               /* md and map stay for good */
	}
	sweet_fb_te_height = height;
	sweet_fb_period_ns = ns;
	char got[128];
	snprintf(got, sizeof(got), "measured %llu ns from %u of %u intervals (%u frame starts)", ns, agree, n, starts);
	sweet_fb_refresh_note(got);
	IOLog("SWEET FB: panel refresh measured: %llu ns a frame = %llu.%03llu Hz (%u lines, %u of %u intervals)\n", ns,
	    1000000000000ull / ns / 1000, 1000000000000ull / ns % 1000, height, agree, n);
	return true;
}

/* 2026-12-19: up to 6 attempts, 100 ms apart (see sweet_fb_refresh_why); force: measure even when already locked */
static bool
sweet_fb_measure_refresh_retry(bool force)
{
	if (!force && sweet_fb_te != NULL) {
		return true;
	}
	sweet_fb_refresh_why[0] = 0;
	for (sweet_fb_refresh_tries = 1; sweet_fb_refresh_tries <= 6; sweet_fb_refresh_tries++) {
		if (sweet_fb_measure_refresh()) {
			return true;
		}
		uint32_t lock = 1;
		(void)PE_parse_boot_argn("sweetfblock", &lock, sizeof(lock));
		if (!lock) {
			return false;
		}
		IOSleep(100);
	}
	sweet_fb_refresh_tries = 6;
	return false;
}

static int
sysctl_sweet_fb_refresh SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[400];
	uint64_t ns = sweet_fb_period_ns;
	int n;
	if (sweet_fb_te != NULL && ns != 0) {
		n = snprintf(buf, sizeof(buf), "locked to the panel: %llu ns = %llu.%03llu Hz, timer %u us, %u attempt(s)%s%s",
		    ns, 1000000000000ull / ns / 1000, 1000000000000ull / ns % 1000, sweet_fb_vsync_us, sweet_fb_refresh_tries,
		    sweet_fb_refresh_why[0] ? "; earlier: " : "", sweet_fb_refresh_why);
	} else {
		n = snprintf(buf, sizeof(buf), "NOT locked (%s): timer %u us, %u attempt(s); %s",
		    sweet_fb_vsync_arg ? "sweetfb_vsync" : "measurement failed", sweet_fb_vsync_us, sweet_fb_refresh_tries,
		    sweet_fb_refresh_why[0] ? sweet_fb_refresh_why : "no reason recorded");
	}
	if (n < 0) {
		n = 0;
	} else if ((size_t)n >= sizeof(buf)) {
		n = sizeof(buf) - 1;
	}
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_refresh, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_fb_refresh, "A", "SweetFramebuffer: the panel refresh lock, and why it failed if it did (2026-12-19)");

/*
 * 0199: the panel's 90 Hz mode. The OnePlus 7 Pro's Samsung panel takes DCS 0x53 (write CTRL display) 0x30 for
 * 90 Hz and 0x20 for 60 Hz, as the Pixel 4 XL's S6E3HC2 (Google kernel/msm dsi-panel-s6e3hc2-dsc-wqhd-cmd.dtsi; same
 * link clock in both modes). Tested by hand 2026-11-09 (userland/jb/panelbright raw 53 30): frames 11.368 ms apart
 * (87.97 Hz), each sent in 10.41 ms. Sent here before the refresh is measured, so 0198 finds and publishes 88 Hz.
 * The command goes over DSI0 as the bootloader's own (its last packet: c0390003 89b80051, DCS long write 0x51):
 * embedded DMA from a buffer just past the splash frame, software trigger, CMD_DMA_DONE awaited (<= 100 ms),
 * the DSI registers put back. Boot-arg sweetfb90=0: the bootloader's 60 Hz.
 */
#define SWEET_FB_DSI0_PAGE      0x0ae94000ull
#define SWEET_FB_DSI_CTRL       0x004u
#define SWEET_FB_DSI_DMA_CTRL   0x03cu
#define SWEET_FB_DSI_DMA_BASE   0x048u
#define SWEET_FB_DSI_DMA_LEN    0x04cu
#define SWEET_FB_DSI_TRIG_CTRL  0x084u
#define SWEET_FB_DSI_TRIG_DMA   0x090u
#define SWEET_FB_DSI_INTR_CTRL  0x110u
#define SWEET_FB_DSI_BUF        0x9d124000ull   /* 0x9c000000 + 3120 * 5760, page up: never used by XNU */

static void
sweet_fb_panel_90hz(void)
{
	uint32_t want = 1;
	(void)PE_parse_boot_argn("sweetfb90", &want, sizeof(want));
	if (!want) {
		IOLog("SWEET FB: panel left at the bootloader's refresh (sweetfb90=0)\n");
		return;
	}
	IOMemoryDescriptor *dmd = IOMemoryDescriptor::withPhysicalAddress(SWEET_FB_DSI0_PAGE, 0x1000, kIODirectionInOut);
	IOMemoryMap *dmap = dmd != NULL ? dmd->map(kIOMapInhibitCache) : NULL;
	IOMemoryDescriptor *bmd = IOMemoryDescriptor::withPhysicalAddress(SWEET_FB_DSI_BUF, 0x1000, kIODirectionInOut);
	IOMemoryMap *bmap = bmd != NULL ? bmd->map(kIOMapInhibitCache) : NULL;
	if (dmap == NULL || bmap == NULL) {
		IOLog("SWEET FB: 90 Hz: DSI0 or the command buffer not mapped\n");
	} else {
		volatile uint32_t *dsi = (volatile uint32_t *)dmap->getVirtualAddress();
		volatile uint32_t *buf = (volatile uint32_t *)bmap->getVirtualAddress();
		uint32_t ver = dsi[0], ctrl = dsi[SWEET_FB_DSI_CTRL / 4];
		if ((ver >> 24) != 0x20 || !(ctrl & 1) || !(ctrl & 4)) {
			IOLog("SWEET FB: 90 Hz: DSI0 not as probed (version %08x, CTRL %08x): left at 60 Hz\n", ver, ctrl);
		} else {
			/* header: WC 2, DCS long write 0x39, last + long; payload 0x53 0x30, 0xff 0xff */
			buf[0] = 0xc0390002u;
			buf[1] = 0xffff3053u;
			__builtin_arm_dsb(0xf);
			uint32_t dmaCtrl = dsi[SWEET_FB_DSI_DMA_CTRL / 4], trig = dsi[SWEET_FB_DSI_TRIG_CTRL / 4];
			dsi[SWEET_FB_DSI_INTR_CTRL / 4] = dsi[SWEET_FB_DSI_INTR_CTRL / 4] | 1;
			dsi[SWEET_FB_DSI_DMA_CTRL / 4] = (dmaCtrl & ~((1u << 31) | (1u << 30) | (1u << 26))) | (1u << 28);
			if ((trig & 7) != 4) {
				dsi[SWEET_FB_DSI_TRIG_CTRL / 4] = (trig & ~7u) | 4;
			}
			dsi[SWEET_FB_DSI_DMA_BASE / 4] = (uint32_t)SWEET_FB_DSI_BUF;
			dsi[SWEET_FB_DSI_DMA_LEN / 4] = 8;
			__builtin_arm_dsb(0xf);
			dsi[SWEET_FB_DSI_TRIG_DMA / 4] = 1;
			bool done = false;
			for (int i = 0; i < 500 && !(done = (dsi[SWEET_FB_DSI_INTR_CTRL / 4] & 1) != 0); i++) {
				IODelay(200);
			}
			dsi[SWEET_FB_DSI_INTR_CTRL / 4] = dsi[SWEET_FB_DSI_INTR_CTRL / 4] | 1;
			if ((trig & 7) != 4) {
				dsi[SWEET_FB_DSI_TRIG_CTRL / 4] = trig;
			}
			dsi[SWEET_FB_DSI_DMA_CTRL / 4] = dmaCtrl;
			if (done) {
				IOSleep(60);            /* a few frames at the new rate before 0198 times them */
				IOLog("SWEET FB: panel switched to 90 Hz (DCS 53 30)\n");
			} else {
				IOLog("SWEET FB: 90 Hz: no CMD_DMA_DONE after 100 ms (INTR_CTRL %08x): left as it was\n",
				    dsi[SWEET_FB_DSI_INTR_CTRL / 4]);
			}
		}
	}
	OSSafeReleaseNULL(dmap);
	OSSafeReleaseNULL(dmd);
	OSSafeReleaseNULL(bmap);
	OSSafeReleaseNULL(bmd);
}

#if XNU_TARGET_OS_OSX
/* DMA0 scans the composed desktop through CTL1 on the external display. */
#include <IOKit/IOBufferMemoryDescriptor.h>
extern "C" void sweet_hid_set_clamshell(int active, uint32_t width, uint32_t height);
extern "C" void sweet_hid_set_screen(uint32_t rot, uint32_t width, uint32_t height);   /* relish118 */
#define FBDP_W                  1920u
#define FBDP_H                  1080u
#define FBDP_MDP_PA             0x0ae02000ull   /* base for CTL1 and DMA0 */
#define FBDP_MDP_BYTES          0x26000u
#define FBDP_CTL1_FLUSH         0x0218u
#define FBDP_DMA0_SRC_SIZE      0x23000u
#define FBDP_DMA0_SRC0          0x23014u
#define FBDP_DMA0_STRIDE        0x23024u
#define FBDP_DMA1_SRC0          0x25014u        /* the right half, when dpaux uses two mixers (sweet_fbdp_dual) */
#define FBDP_SPLASH_PA          0x9d200000ull   /* cont-splash 0x9c000000 + 0x1200000 */
#define FBDP_SPLASH_END         0x9e400000ull   /* cont-splash end (0x2400000 long) */
static uint32_t sweet_fbdp_mode;                /* boot-arg sweetfb_dp (macOS default 1: DP allowed) */
static int sweet_fbdp_on;                       /* kern.sweet_fb_dp_on */
/*
 * 2026-12-14: DP display modes. The DP desktop was 1920x1080 at 60 Hz for the whole boot (boot-arg sweetfb_dp), the
 * phone panel showed it stretched when undocked, and macOS saw one mode. Now the mode follows the monitor: dpaux
 * writes the EDID modes it can drive (kern.sweet_fb_dp_modes) and the mode it trained (kern.sweet_fb_dp_mode) before
 * it turns the DP desktop on; the framebuffer then takes that size, publishes the monitor's modes (TimingElements)
 * and tells WindowServer (hotplug notification). A mode WindowServer picks (SetDigitalOutMode, selector 0x17) is left
 * in kern.sweet_fb_dp_want for relish-dockd, which retimes the link with dpaux. Undocked, the panel at its own size.
 * sweet_fbdp_retiming: frames are held while dpaux changes the timing (the panel stays off, no hotplug).
 */
static uint32_t sweet_fbdp_w = FBDP_W, sweet_fbdp_h = FBDP_H, sweet_fbdp_mhz = 60000;
static int sweet_fbdp_retiming;
static uint32_t sweet_fbdp_dual;                /* 1: left half DMA0/LM2, right half DMA1/LM3 (2560x1440 at 120 Hz: more than one pipe draws at 460 MHz) */
struct sweet_fbdp_modeent {
	uint32_t w, h, mhz;
	bool pref;
};
#define SWEET_FBDP_MODES        24
#define SWEET_FBDP_ID0          100u            /* TimingElements ID of DP mode 0 (the panel's mode is ID 1) */
static struct sweet_fbdp_modeent sweet_fbdp_modes[SWEET_FBDP_MODES];
static unsigned sweet_fbdp_nmodes;
static uint32_t sweet_fbdp_want_id;             /* a DP mode WindowServer chose that is not on the link yet */
static uint64_t sweet_fbdp_panel_pa, sweet_fbdp_panel_bytes;    /* the panel's memory: second buffer while docked */
static uintptr_t sweet_fbdp_panel_cpu;
static inline bool
sweet_fbdp_active(void)
{
	return sweet_fbdp_on || sweet_fbdp_retiming;    /* the DP desktop owns the frames (and the panel's memory) */
}
static void sweet_fbdp_changed(int on, bool retimed);   /* after the class: the framebuffer takes the new state */
static struct {
	IOMemoryMap *bufmap[2];
	uint64_t pa[2];
	uint8_t *cpu[2];
	uint32_t pitch;
	IOMemoryMap *regmap;                    /* the splash region's upper half, mapped once */
	uint8_t *regcpu;
	unsigned front;                         /* the buffer DMA0 was last flipped to */
	volatile uint32_t *mdp;
	IOMemoryMap *map;
	uint64_t flips, waits, dropped;
	const uint32_t *last;                   /* the compose buffer, for the first frame on enable */
	bool borrows;                           /* pa[1] is the panel's memory: the panel cannot be drawn */
} sweet_fbdp;
/* relish123: docked, and the panel's memory is the monitor's: nothing may be drawn there. Otherwise the panel goes on beside the monitor */
static inline bool
sweet_fbdp_has_panel(void)
{
	return sweet_fbdp_active() && sweet_fbdp.borrows;
}

/*
 * relish106: docked frames copied by the GPU (fbdp_gpu_frame, below the panel's blit). How the frames were made, and how long from the
 * swap to the flip: kern.sweet_fb_dp_frames.
 */
enum {
	FBDPG_SHOWN,            /* by the GPU */
	FBDPG_OFF,              /* kern.sweet_fb_dp_gpu=0, or no GPU */
	FBDPG_LAYERS,           /* not the desktop alone, or with one small unscaled layer (the cursor) over it */
	FBDPG_RECT,             /* scaled, moved or smaller than the desktop */
	FBDPG_SURFACE,          /* not a BGRA surface, or too small for its rectangle */
	FBDPG_PITCH,            /* rows or a start the blit cannot address (64 bytes) */
	FBDPG_MAP,              /* no GPU address for the surface or the DP buffers */
	FBDPG_BUSY,             /* an earlier blit that never ended, or the ring full */
	FBDPG_LATE,             /* the blit did not end in time */
	FBDPG_FLIP,             /* the flip before not taken yet */
	FBDPG_WRONG,            /* the copy is not what the surface holds (fbout_check) */
	FBDPG_TIMER,            /* shown by the vsync timer (kern.sweet_fb_dp_at_swap=0) */
	FBDPG_MOVED,            /* not a CPU frame: only the cursor changed, the desktop stayed as it was */
	FBDPG_COUNT
};
static struct {
	uint64_t frames[FBDPG_COUNT];
	uint64_t n[3], ns[3], max_ns[3];        /* swap to flip: [0] GPU frames, [1] CPU frames, [2] cursor only */
	uint64_t blended;                       /* GPU frames whose cursor the CPU blended in (no pipe for it) */
} sweet_fbdp_frames[2];                         /* [0] the monitor, [1] relish107: the phone's panel */
static void fbdp_gpu_drop(unsigned sc);
static void sweet_fbdp_quiet(void);

/*
 * relish107: the same for the phone's own panel, undocked. Every macOS frame there was composed and copied by the CPU into the one buffer the
 * panel is refreshed from. Now, as iOS does it (fbflip_*): two buffers, the panel's own and the upper half of the splash region (the DP buffers'
 * place: only one of the two is in use, fbpan_home), the GPU copies the desktop into the hidden one, turned and enlarged as the boot-args ask, and
 * VIG0 and VIG1 are pointed at it. Self-contained: sweet_fbflip stays off on macOS, and after fbpan_home everything is as before relish107.
 * The panel must never stay black or old: a flip not taken within 100 ms, a display not set up as known, copies that come out wrong (fbout_check)
 * or do not end: back to the CPU path by itself (broken), until kern.sweet_fb_panel_gpu=1 is written again.
 */
static int sweet_fbpan_on = 1, sweet_fbpan_cursor_on = 1;
static struct {
	bool active;                    /* the pipes are ours (under the present lock) */
	bool broken;
	const char *why;
	unsigned front;
	uint32_t pending;               /* CTL0 flush bits not seen to be taken */
	unsigned bad;                   /* copies in a row that did not work */
	uint64_t hold;                  /* not before this time (mach_absolute_time): dpaux at work, or a start that failed */
} sweet_fbpan;
/* where frames go: set by fbdp_layout or fbpan_start, under the present lock */
static struct {
	bool panel;
	uint32_t w, h;                  /* the desktop */
	uint32_t pw, ph, pitch;         /* the buffers */
	uint32_t rot, k;                /* as fRot (0, 1, 3), and how many times larger; 0 and 1 for DP */
	uint64_t pa[2];
	uint8_t *cpu[2];
	unsigned checks, wrong;         /* copies still to be compared, and those found wrong */
	IOBufferMemoryDescriptor *own;  /* relish130: cpu[1]'s memory when pa[1] is an address for the display only (sweet_mdp_window) */
} sweet_fbouts[2];                      /* relish130: [0] the monitor, [1] the phone's panel, each under its own present lock: both run at once when docked */
#define sweet_fbout     sweet_fbouts[sc]
#define FBPAN_CTL0              0x01000u
#define FBPAN_VIG0              0x04000u
#define FBPAN_VIG1              0x06000u
#define FBPAN_LM0               0x44000u
#define FBPAN_LM1               0x45000u
#define FBPAN_CHECKS            30

/* a rectangle of the desktop on the buffers */
static void
fbout_rect(unsigned sc, int32_t *x, int32_t *y, uint32_t *w, uint32_t *h)
{
	const int32_t k = (int32_t)sweet_fbout.k, ox = *x, oy = *y, ow = (int32_t)*w, oh = (int32_t)*h;
	if (sweet_fbout.rot == 0) {
		*x = ox * k;
		*y = oy * k;
	} else if (sweet_fbout.rot == 1) {
		*x = (int32_t)sweet_fbout.pw - (oy + oh) * k;
		*y = ox * k;
	} else {
		*x = oy * k;
		*y = (int32_t)sweet_fbout.ph - (ox + ow) * k;
	}
	*w = (uint32_t)((sweet_fbout.rot ? oh : ow) * k);
	*h = (uint32_t)((sweet_fbout.rot ? ow : oh) * k);
}

/* the pixel (lx, ly) of a w x h picture that its turned and enlarged copy shows at (bx, by): fRotA, fRotB */
static inline void
fbout_from(unsigned sc, uint32_t w, uint32_t h, uint32_t bx, uint32_t by, uint32_t *lx, uint32_t *ly)
{
	const uint32_t k = sweet_fbout.k;
	if (sweet_fbout.rot == 0) {
		*lx = bx / k;
		*ly = by / k;
	} else if (sweet_fbout.rot == 1) {
		*lx = by / k;
		*ly = h - 1 - bx / k;
	} else {
		*lx = w - 1 - by / k;
		*ly = bx / k;
	}
}

/*
 * relish106: the hardware cursor. macOS sends its cursor as a second layer (128x128, premultiplied BGRA), so nearly every docked frame has two. It
 * gets a display pipe of its own above the desktop: DMA2 on LM2, and DMA3 on LM3 for the right half of a two-mixer mode. Free: the panel has VIG0
 * and VIG1, the desktop DMA0 and DMA1, sweet_mdpwb VIG2 (and VIG3 on iOS); fbdpc_ready looks at the other CTLs before the first use.
 * Registers as the panel's video layer (sweet_mdpwb.c) and Linux (dpu_hw_ctl.c: DMA2 and DMA3 are bits 3:0 and 7:4 of LAYER_EXT2, flush bits 24, 25).
 * All of it under the present lock. kern.sweet_fb_dp_cursor=0: the CPU blends it into the frame.
 */
#define FBDPC_MDP_PA            0x0ae01000ull
#define FBDPC_MDP_BYTES         0x48000u
#define FBDPC_CTL1              0x01200u
#define FBDPC_LM2               0x46000u
#define FBDPC_LM3               0x47000u
#define FBDPC_DMA0              0x24000u
#define FBDPC_DMA1              0x26000u
#define FBDPC_DMA2              0x28000u
#define FBDPC_DMA3              0x2a000u
#define FBDPC_MAX               256u
static int sweet_fbdp_cursor_on = 0;            /* relish118: off until it is known what stops the monitor's pixels (scripts/macos/dock-try.sh) */
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_dp_cursor, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fbdp_cursor_on, 0,
    "SweetFramebuffer DP: the cursor on a display pipe of its own (1) or blended into the frame (0)");
static struct {
	volatile uint32_t *mdp;
	uint32_t *next, *shadow;        /* FBDPC_MAX squared: the pixels wanted, and those in buffer shadow_buf */
	uint32_t shadow_w, shadow_h, side;      /* side: the buffers are side x side pixels; 0: no room for them */
	unsigned shadow_buf, scan;      /* scan: the buffer the pipes read */
	uint64_t pa[2];
	uint8_t *cpu[2];
	uint32_t ext[2];                /* LAYER_EXT2 of LM2 and LM3 as last written */
	uint32_t pending;               /* flush bits written for the cursor and not seen to be taken */
	bool checked, broken;
	unsigned sc;                    /* relish130: whose it is, as sweet_fbouts; the other's cursor is blended */
} sweet_fbdpc;
/* what WindowServer had written when it swapped: the frame waiting (under fLock), and the one taken (under the present lock) */
struct sweet_fbdp_work {
	int pid;
	uint32_t submits, fence;        /* its GPU jobs so far and the last of them */
};
static struct sweet_fbdp_work sweet_fbdp_pends[2], sweet_fbdp_takens[2];
#define sweet_fbdp_pend  sweet_fbdp_pends[sc]
#define sweet_fbdp_taken sweet_fbdp_takens[sc]
static uint32_t sweet_fbdp_scaled;      /* pictures the scaler has written (sweet_video_unlink) */
/* the desktop in the buffer on screen, when nothing else is in it */
static struct {
	bool valid;
	bool moved;                     /* shown again since for the cursor alone: the vsync timer looks for late drawing */
	uint32_t late;
	uint32_t id, sx, sy, pitch, offset, seed, scaled;
	uint64_t pa0;
	struct sweet_fbdp_work work;
} sweet_fbdp_desks[2];
#define sweet_fbdp_desk sweet_fbdp_desks[sc]

/* the two cursor buffers: behind the DP buffers in the splash region, which the display controller reads anyway; used: bytes taken there */
static void
fbdpc_layout(uint64_t used)
{
	const uint64_t region = FBDP_SPLASH_END - FBDP_SPLASH_PA, at = (used + 0xffffull) & ~0xffffull;
	const uint64_t left = at < region ? region - at : 0;
	sweet_fbdpc.side = left >= 2 * 256 * 256 * 4 ? 256 : left >= 2 * 128 * 128 * 4 ? 128 : 0;
	for (unsigned i = 0; i < 2; i++) {
		const uint64_t off = at + (uint64_t)i * sweet_fbdpc.side * sweet_fbdpc.side * 4;
		sweet_fbdpc.pa[i] = FBDP_SPLASH_PA + off;
		sweet_fbdpc.cpu[i] = sweet_fbdp.regcpu + off;
	}
	sweet_fbdpc.shadow_w = 0;       /* nothing known to be in them */
}

/* the DP desktop comes on (dpaux has cleared CTL1's layers), or the panel's path */
static void
fbdpc_reset(unsigned sc)
{
	sweet_fbdpc.sc = sc;
	sweet_fbdpc.ext[0] = sweet_fbdpc.ext[1] = 0;
	sweet_fbdpc.pending = 0;
	sweet_fbdpc.shadow_w = 0;
	sweet_fbdpc.checked = sweet_fbdpc.broken = false;
	sweet_fbdp_desk.valid = sweet_fbdp_desk.moved = false;
}

static bool
fbdpc_map(void)
{
	if (sweet_fbdpc.mdp == NULL) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(FBDPC_MDP_PA, FBDPC_MDP_BYTES, kIODirectionInOut);
		IOMemoryMap *map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
		if (map != NULL) {
			sweet_fbdpc.mdp = (volatile uint32_t *)map->getVirtualAddress();        /* md and map stay for good */
		} else {
			OSSafeReleaseNULL(md);
		}
	}
	return sweet_fbdpc.mdp != NULL;
}

/* can the pipes show it? */
static bool
fbdpc_ready(unsigned sc)
{
	if (sweet_fbdpc.sc != sc || !(sweet_fbout.panel ? sweet_fbpan_cursor_on && !sweet_try_skips(1) : sweet_fbdp_cursor_on) || sweet_fbdpc.broken || sweet_fbdpc.side == 0) {
		return false;
	}
	if (sweet_fbdpc.next == NULL) {
		sweet_fbdpc.next = (uint32_t *)IOMallocData(FBDPC_MAX * FBDPC_MAX * 4);
	}
	if (sweet_fbdpc.shadow == NULL) {
		sweet_fbdpc.shadow = (uint32_t *)IOMallocData(FBDPC_MAX * FBDPC_MAX * 4);
	}
	(void)fbdpc_map();
	if (sweet_fbdpc.next == NULL || sweet_fbdpc.shadow == NULL || sweet_fbdpc.mdp == NULL) {
		sweet_fbdpc.broken = true;
		return false;
	}
	if (!sweet_fbdpc.checked) {
		sweet_fbdpc.checked = true;
		for (uint32_t c = 0; c < 6; c++) {
			for (uint32_t lm = 0; lm < 6; lm++) {
				if (sweet_fbdpc.mdp[(0x1000u + 0x200u * c + 0x70u + 4 * lm) / 4] & 0xffu) {
					sweet_fbdpc.broken = true;      /* DMA2 or DMA3 staged by someone else */
				}
			}
		}
		if (sweet_fbout.panel && sweet_fbdpc.mdp[FBPAN_LM1 / 4] != 0x80000000u) {
			sweet_fbdpc.broken = true;      /* LM1 not the right half of a pair: one pipe does not reach across both */
		}
	}
	return !sweet_fbdpc.broken;
}

/* w x h pixels of buffer buf from (sx, sy) on, at (ox, oy) of the mixer: DMA2 or DMA3, fetching as the desktop's own pipe does */
static void
fbdpc_pipe(uint32_t pipe, uint32_t like, unsigned buf, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h, uint32_t ox, uint32_t oy)
{
	volatile uint32_t *mdp = sweet_fbdpc.mdp, *q = mdp + pipe / 4;
	static const uint32_t as[] = { 0x48, 0x4c, 0x60, 0x64, 0x6c, 0x74, 0x78 };      /* fetch, danger, safe, creq */
	const uint32_t size = h << 16 | w;
	for (unsigned i = 0; i < sizeof(as) / sizeof(as[0]); i++) {
		q[as[i] / 4] = mdp[(like + as[i]) / 4];
	}
	q[0x00 / 4] = size;
	q[0x04 / 4] = sweet_fbdpc.side << 16 | sweet_fbdpc.side;
	q[0x08 / 4] = sy << 16 | sx;
	q[0x0c / 4] = size;
	q[0x10 / 4] = oy << 16 | ox;
	q[0x14 / 4] = (uint32_t)sweet_fbdpc.pa[buf];
	q[0x18 / 4] = q[0x1c / 4] = q[0x20 / 4] = 0;
	q[0x24 / 4] = sweet_fbdpc.side * 4;
	q[0x28 / 4] = 0;
	q[0x30 / 4] = 0x000237ffu;      /* BGRA 8888, linear, with alpha */
	q[0x34 / 4] = 0x03020001u;
	q[0x38 / 4] = 0x80000000u;      /* the pixel extension below holds */
	q[0x3c / 4] = 0;
	q[0x170 / 4] = 0;               /* one rectangle */
	for (unsigned c = 0; c < 3; c++) {
		q[(0x100 + 0x10 * c) / 4] = 0;
		q[(0x104 + 0x10 * c) / 4] = 0;
		q[(0x108 + 0x10 * c) / 4] = size;
	}
}

/*
 * relish107: on the panel. DMA2 alone, on both mixers, placed from the panel's left edge, as iOS's video layer has VIG3 (sweet_mdpwb.c): LM1 is
 * marked as the right half and takes what lies there. The stage above the UI's (field 5): field 6, its blend registers at +0x80.
 */
static uint32_t
fbpan_program(bool on, int32_t x, int32_t y, uint32_t w, uint32_t h, unsigned buf)
{
	const unsigned sc = 1;          /* the panel */
	volatile uint32_t *mdp = sweet_fbdpc.mdp;
	const int32_t x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y, pw = (int32_t)sweet_fbout.pw, ph = (int32_t)sweet_fbout.ph;
	const int32_t x1 = x + (int32_t)w > pw ? pw : x + (int32_t)w, y1 = y + (int32_t)h > ph ? ph : y + (int32_t)h;
	uint32_t flush = 0, ext = 0;
	if (on && x1 > x0 && y1 > y0) {
		fbdpc_pipe(FBDPC_DMA2, FBPAN_VIG0, buf, (uint32_t)(x0 - x), (uint32_t)(y0 - y), (uint32_t)(x1 - x0), (uint32_t)(y1 - y0),
		    (uint32_t)x0, (uint32_t)y0);
		ext = 6;
		flush = 1u << 24;
	}
	if (ext != sweet_fbdpc.ext[0]) {
		for (unsigned m = 0; m < 2; m++) {
			const uint32_t lm = m ? FBPAN_LM1 : FBPAN_LM0;
			mdp[(lm + 0x84) / 4] = 0x00ff00ffu;
			mdp[(lm + 0x80) / 4] = 0x600u;          /* premultiplied: cursor + desktop * (1 - its alpha) */
			mdp[(FBPAN_CTL0 + 0x70 + 4 * m) / 4] = ext;
			sweet_fbdpc.ext[m] = ext;
		}
		flush |= 1u << 17 | 1u << 7 | 1u << 6;          /* CTL, LM1, LM0 */
	}
	if (on) {
		sweet_fbdpc.scan = buf;
	}
	return flush;
}

/*
 * The cursor's place and pixels (w x h of buffer buf, its corner at x, y of the desktop, clipped here), or none: written to the pipes, nothing
 * taken before the flush. Returns the flush bits. The bits of the flush before must have been taken.
 */
static uint32_t
fbdpc_program(unsigned sc, bool on, int32_t x, int32_t y, uint32_t w, uint32_t h, unsigned buf)
{
	volatile uint32_t *mdp = sweet_fbdpc.mdp;
	if (sweet_fbdpc.sc != sc || mdp == NULL || (!on && sweet_fbdpc.ext[0] == 0 && sweet_fbdpc.ext[1] == 0)) {
		return 0;
	}
	if (sweet_fbout.panel) {
		return fbpan_program(on, x, y, w, h, buf);
	}
	const unsigned halves = sweet_fbdp_dual ? 2 : 1;
	const int32_t part = (int32_t)(sweet_fbdp_w / halves), y0 = y < 0 ? 0 : y;
	const int32_t y1 = y + (int32_t)h > (int32_t)sweet_fbdp_h ? (int32_t)sweet_fbdp_h : y + (int32_t)h;
	/* as dpaux set up DMA1 (as the bootloader did the panel's right half): staged on both mixers or on LM3 only, placed from the desktop's left
	 * edge or from the half's */
	const bool both = halves == 2 && ((mdp[(FBDPC_CTL1 + 0x008) / 4] >> 21) & 7) != 0;
	const uint32_t right = halves == 2 ? mdp[(FBDPC_DMA1 + 0x10) / 4] & 0xffffu : 0;
	uint32_t flush = 0, ext[2] = { 0, 0 };
	for (unsigned p = 0; on && p < halves; p++) {
		const int32_t from = (int32_t)p * part;
		const int32_t x0 = x < from ? from : x, x1 = x + (int32_t)w > from + part ? from + part : x + (int32_t)w;
		if (x1 <= x0 || y1 <= y0) {
			continue;
		}
		fbdpc_pipe(p ? FBDPC_DMA3 : FBDPC_DMA2, FBDPC_DMA0, buf, (uint32_t)(x0 - x), (uint32_t)(y0 - y), (uint32_t)(x1 - x0),
		    (uint32_t)(y1 - y0), (uint32_t)(x0 - from) + (p ? right : 0), (uint32_t)y0);
		const uint32_t stage = 2u << (4 * p);           /* the one above the base, where DMA0 and DMA1 are */
		ext[p] |= stage;
		if (both) {
			ext[p ^ 1u] |= stage;
		}
		flush |= 1u << (24 + p);
	}
	if (ext[0] != sweet_fbdpc.ext[0] || ext[1] != sweet_fbdpc.ext[1]) {
		for (unsigned p = 0; p < halves; p++) {
			const uint32_t lm = p ? FBDPC_LM3 : FBDPC_LM2;
			mdp[(lm + 0x24) / 4] = 0x00ff00ffu;
			mdp[(lm + 0x20) / 4] = 0x600u;          /* premultiplied: cursor + desktop * (1 - its alpha) */
			mdp[(FBDPC_CTL1 + 0x78 + 4 * p) / 4] = ext[p];
			sweet_fbdpc.ext[p] = ext[p];
		}
		flush |= 1u << 17 | 1u << 8 | (halves == 2 ? 1u << 9 : 0);      /* CTL, LM2, LM3 */
	}
	if (on) {
		sweet_fbdpc.scan = buf;
	}
	return flush;
}

/* off the screen, and seen to be: before an undock and before the buffers move */
static void
fbdpc_off(void)
{
	const unsigned sc = 0;          /* the monitor */
	sweet_fbdp_desk.valid = sweet_fbdp_desk.moved = false;
	if (sweet_fbdpc.sc != sc) {
		return;                 /* fbpan_home does it, on the panel's CTL */
	}
	volatile uint32_t *ctl = sweet_fbdp.mdp;
	const uint32_t bits = fbdpc_program(sc, false, 0, 0, 0, 0, 0);
	if (bits != 0 && ctl != NULL) {
		__asm__ volatile ("dsb sy" ::: "memory");
		ctl[FBDP_CTL1_FLUSH / 4] = ctl[FBDP_CTL1_FLUSH / 4] | bits;
		for (unsigned i = 0; i < 50 && (ctl[FBDP_CTL1_FLUSH / 4] & bits) != 0; i++) {
			IOSleep(1);
		}
	}
	sweet_fbdpc.pending = 0;
}

/*
 * relish123: the second buffer of a mode too large for two in the splash region (3840x1080, 2560x1440). It was the panel's own memory, so the
 * phone's screen went dark on docking; now it is ordinary memory, mapped for the display by its SMMU bank. Taken at the start, when there still are
 * 19 MB in one piece (the display then finds its way with fewer looks into the tables); mapped when it is first needed.
 */
#define FBDP_OWN_BYTES          ((uint32_t)round_page_64(FBDP_SPLASH_END - FBDP_SPLASH_PA))
static struct {
	IOBufferMemoryDescriptor *md;
	uint32_t at;                    /* where the display reads it; 0: not to be had */
	bool tried;
} sweet_fbown[2];                       /* relish130: as sweet_fbouts; the panel's is for docked, when the monitor has the splash region */
static void
fbdp_own_memory(unsigned sc)
{
	const IOOptionBits how = kIODirectionInOut | kIOMapWriteCombineCache;
	IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, how | kIOMemoryPhysicallyContiguous, FBDP_OWN_BYTES, 0x10000);
	const bool whole = md != NULL;
	if (md == NULL) {
		md = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, how, FBDP_OWN_BYTES, PAGE_SIZE);
	}
	if (md != NULL && md->prepare() != kIOReturnSuccess) {
		OSSafeReleaseNULL(md);
	}
	sweet_fbown[sc].md = md;
	IOLog("SWEET FB: DP: %u KB for a second buffer (%s): %s\n", FBDP_OWN_BYTES >> 10, sc ? "panel" : "monitor", md == NULL ? "none" : whole ? "in one piece" : "in pieces");
}

/* false: not to be had */
static bool
fbdp_own(unsigned sc)
{
	static_assert(FBDP_SPLASH_END - FBDP_SPLASH_PA <= 4u * SWEET_MDPVID_PAGES * 4096u, "half of the display's window each");
	if (!sweet_fbown[sc].tried && sweet_fbown[sc].md != NULL) {
		const uint32_t n = FBDP_OWN_BYTES >> 12;
		uint64_t *pa = (uint64_t *)IOMallocData(n * sizeof(uint64_t));
		bool ok = pa != NULL;
		sweet_fbown[sc].tried = true;
		for (uint32_t i = 0; ok && i < n; i++) {
			IOByteCount len = 0;
			pa[i] = sweet_fbown[sc].md->getPhysicalSegment((IOByteCount)i << 12, &len, kIOMemoryMapperNone);
			ok = pa[i] != 0 && len >= 0x1000;
		}
		sweet_fbown[sc].at = ok ? sweet_mdp_window(sc * 4, pa, n) : 0;
		if (pa != NULL) {
			IOFreeData(pa, n * sizeof(uint64_t));
		}
		IOLog("SWEET FB: DP: the second buffer for the display (%s): %#x%s\n", sc ? "panel" : "monitor", sweet_fbown[sc].at, sweet_fbown[sc].at != 0 ? "" : " (not mapped)");
	}
	return sweet_fbown[sc].at != 0;
}

/*
 * The DP buffers for a w x h desktop (2026-12-14: any size, was 1920x1080 only). Both in the upper half of the
 * splash region when two fit (up to ~1920x1200); otherwise buffer 0 there and buffer 1 in the panel's own memory,
 * which nothing shows while docked (up to ~2560x1600). false: the size does not fit; nothing changed.
 */
static bool
fbdp_layout(uint32_t w, uint32_t h)
{
	const unsigned sc = 0;          /* the monitor */
	if (sweet_fbdp.regcpu == NULL || w < 320 || h < 200 || w > 4096 || h > 4096) {
		return false;
	}
	const uint32_t pitch = w * 4;
	const uint64_t len = round_page_64((uint64_t)pitch * h), region = FBDP_SPLASH_END - FBDP_SPLASH_PA;
	const uint64_t second = (len + 0xffffull) & ~0xffffull;
	uint64_t pa1;
	uint8_t *cpu1;
	bool own = false, borrows = false;
	if (second + len <= region) {
		pa1 = FBDP_SPLASH_PA + second;
		cpu1 = sweet_fbdp.regcpu + second;
	} else if (len <= region && fbdp_own(0)) {
		pa1 = sweet_fbown[0].at;
		cpu1 = (uint8_t *)sweet_fbown[0].md->getBytesNoCopy();
		own = true;
	} else if (len <= region && sweet_fbdp_panel_cpu != 0 && len <= sweet_fbdp_panel_bytes) {
		pa1 = sweet_fbdp_panel_pa;
		cpu1 = (uint8_t *)sweet_fbdp_panel_cpu;
		borrows = true;
	} else {
		IOLog("SWEET FB: DP: %ux%u does not fit the buffers (%llu KB each)\n", w, h, len >> 10);
		return false;
	}
	fbdpc_off();                    /* relish106: no pipe on the old cursor buffers */
	fbdp_gpu_drop(sc);                /* ... and no blit into the old DP buffers from here on */
	sweet_fbdp.pa[0] = FBDP_SPLASH_PA;
	sweet_fbdp.cpu[0] = sweet_fbdp.regcpu;
	sweet_fbdp.pa[1] = pa1;
	sweet_fbdp.cpu[1] = cpu1;
	sweet_fbdp.borrows = borrows;
	sweet_fbdp.pitch = pitch;
	sweet_fbdp_w = w;
	sweet_fbdp_h = h;
	bzero(sweet_fbdp.cpu[0], (size_t)pitch * h);
	bzero(sweet_fbdp.cpu[1], (size_t)pitch * h);
	sweet_fbdpc.sc = 0;
	fbdpc_layout(pa1 == FBDP_SPLASH_PA + second ? second + len : len);
	bzero(&sweet_fbout, sizeof(sweet_fbout));
	sweet_fbout.w = sweet_fbout.pw = w;
	sweet_fbout.h = sweet_fbout.ph = h;
	sweet_fbout.pitch = pitch;
	sweet_fbout.k = 1;
	sweet_fbout.own = own ? sweet_fbown[0].md : NULL;
	sweet_fbout.checks = FBPAN_CHECKS;
	for (unsigned b = 0; b < 2; b++) {
		sweet_fbout.pa[b] = sweet_fbdp.pa[b];
		sweet_fbout.cpu[b] = sweet_fbdp.cpu[b];
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	IOLog("SWEET FB: DP: buffers %#llx and %#llx for %ux%u (pitch %u)%s\n", sweet_fbdp.pa[0], sweet_fbdp.pa[1], w, h, pitch,
	    borrows ? "; the second is the panel's, which goes dark" : "");
	return true;
}

static bool
fbdp_region(void)
{
	if (sweet_fbdp.regcpu == NULL) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(FBDP_SPLASH_PA, FBDP_SPLASH_END - FBDP_SPLASH_PA, kIODirectionInOut);
		IOMemoryMap *map = md != NULL ? md->map(kIOMapWriteCombineCache) : NULL;
		if (map == NULL) {
			IOLog("SWEET FB: DP: splash region %#llx not mapped\n", FBDP_SPLASH_PA);
			OSSafeReleaseNULL(md);
			return false;
		}
		sweet_fbdp.regmap = map;
		sweet_fbdp.regcpu = (uint8_t *)map->getVirtualAddress();
	}
	return true;
}

static void
fbdp_alloc(void)
{
	/*
	 * In the upper half of the bootloader's 36 MB cont-splash region (0x9c000000 + 0x2400000, reserved, never XNU's):
	 * the panel frame ends at 0x9d122000, the DSI packet page is 0x9d124000. The display controller already reads
	 * this region (its IOMMU may map only the splash). 2026-12-09 v52: a contiguous IOBufferMemoryDescriptor below
	 * 4 GB was not available at boot (pa 0). 2026-12-14: the whole upper half mapped once; fbdp_layout cuts it up.
	 */
	if (!fbdp_region()) {
		return;
	}
	for (unsigned k = 0; k < 2; k++) {
		if (sweet_fbown[k].md == NULL) {
			fbdp_own_memory(k);
		}
	}
	if (!fbdp_layout(sweet_fbdp_w, sweet_fbdp_h)) {
		sweet_fbdp.pa[0] = sweet_fbdp.pa[1] = 0;
	}
}

/* DMA0 (and DMA1: the right half) to this buffer at the next vsync; its pixels are in memory. cursor: fbdpc_program's bits, taken with it */
static void
fbdp_flip(unsigned back, uint32_t cursor)
{
	const unsigned sc = 0;          /* the monitor */
	volatile uint32_t *mdp = sweet_fbdp.mdp;
	__asm__ volatile ("dsb sy" ::: "memory");
	mdp[FBDP_DMA0_SRC0 / 4] = (uint32_t)sweet_fbdp.pa[back];
	if (sweet_fbdp_dual) {
		mdp[FBDP_DMA1_SRC0 / 4] = (uint32_t)sweet_fbdp.pa[back] + sweet_fbdp_w / 2 * 4;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	mdp[FBDP_CTL1_FLUSH / 4] = (1u << 11) | (sweet_fbdp_dual ? 1u << 12 : 0) | cursor;      /* SSPP DMA0, DMA1 */
	sweet_fbdpc.pending = cursor;
	sweet_fbdp_desk.valid = sweet_fbdp_desk.moved = false;  /* fbdp_gpu_frame knows better */
	sweet_fbdp.front = back;
	sweet_fbdp.flips++;
}

/* relish118: a w x h picture as large as it fits in the DP buffer, in the middle, black around it (nearest pixel) */
static bool
fbdp_fit(uint8_t *to, const uint32_t *frame, uint32_t w, uint32_t h)
{
	static uint32_t *map, *line;            /* under the present lock */
	static uint32_t map_w, map_out;
	const uint32_t dw = sweet_fbdp_w, dh = sweet_fbdp_h, pitch = sweet_fbdp.pitch;
	const bool tall = (uint64_t)w * dh <= (uint64_t)h * dw;
	const uint32_t ow = tall ? (uint32_t)((uint64_t)w * dh / h) : dw, oh = tall ? dh : (uint32_t)((uint64_t)h * dw / w);
	const uint32_t x0 = (dw - ow) / 2, y0 = (dh - oh) / 2;
	if (map == NULL) {
		map = (uint32_t *)IOMallocData(4096 * 4);
	}
	if (line == NULL) {
		line = (uint32_t *)IOMallocData(4096 * 4);
	}
	if (map == NULL || line == NULL || dw > 4096 || ow == 0 || oh == 0) {
		return false;
	}
	if (map_w != w || map_out != ow) {
		for (uint32_t x = 0; x < ow; x++) {
			map[x] = (uint32_t)((uint64_t)x * w / ow);
		}
		map_w = w;
		map_out = ow;
	}
	bzero(line, (size_t)dw * 4);
	uint32_t have = ~0u;
	for (uint32_t y = 0; y < dh; y++) {
		if (y < y0 || y >= y0 + oh) {
			bzero(to + (uint64_t)y * pitch, (size_t)dw * 4);
			continue;
		}
		const uint32_t ly = (uint32_t)((uint64_t)(y - y0) * h / oh);
		if (ly != have) {
			const uint32_t *src = frame + (uint64_t)ly * w;
			for (uint32_t x = 0; x < ow; x++) {
				line[x0 + x] = src[map[x]];
			}
			have = ly;
		}
		memcpy(to + (uint64_t)y * pitch, line, (size_t)dw * 4);
	}
	return true;
}

/* one composed frame of any size into the hidden buffer, then DMA0 flipped to it; false: not on */
static bool
fbdp_present(const uint32_t *frame, uint32_t w, uint32_t h)
{
	const unsigned sc = 0;          /* the monitor */
	if (!sweet_fbdp_on || sweet_fbdp.mdp == NULL || frame == NULL || w == 0 || h == 0) {
		return false;
	}
	volatile uint32_t *mdp = sweet_fbdp.mdp;
	/* the last flip must have been taken (FLUSH bit 11 reads 0 again), or the hidden buffer is still on screen */
	unsigned spins = 0;
	while ((mdp[FBDP_CTL1_FLUSH / 4] & (1u << 11)) && spins < 250) {
		IODelay(100);
		spins++;
	}
	if (spins) {
		sweet_fbdp.waits++;
	}
	if (mdp[FBDP_CTL1_FLUSH / 4] & (1u << 11)) {
		sweet_fbdp.dropped++;
		return true;
	}
	unsigned back = sweet_fbdp.front ^ 1u;
	if (w == sweet_fbdp_w && h == sweet_fbdp_h) {
		memcpy(sweet_fbdp.cpu[back], frame, (size_t)w * h * 4);
	} else if (!fbdp_fit(sweet_fbdp.cpu[back], frame, w, h)) {
		return true;
	}
	fbdp_flip(back, fbdpc_program(sc, false, 0, 0, 0, 0, 0));   /* the cursor is in the frame */
	return true;
}

static int
sysctl_sweet_fb_dp SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[256];
	int n = snprintf(buf, sizeof(buf), "mode %u w %u h %u pitch %u pa0 %#llx pa1 %#llx on %d front %u flips %llu waits %llu "
	    "dropped %llu dma0", sweet_fbdp_mode, sweet_fbdp_w, sweet_fbdp_h, sweet_fbdp.pitch, sweet_fbdp.pa[0], sweet_fbdp.pa[1], sweet_fbdp_on,
	    sweet_fbdp.front, sweet_fbdp.flips, sweet_fbdp.waits, sweet_fbdp.dropped);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
/* a line of its own: dpaux reads kern.sweet_fb_dp into 256 bytes. Any write starts the counting again. */
static int
sysctl_sweet_fb_dp_frames SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1)
	const unsigned panel = arg2 != 0;
	if (req->newptr != USER_ADDR_NULL) {
		bzero(&sweet_fbdp_frames[panel], sizeof(sweet_fbdp_frames[panel]));
		return 0;
	}
	const uint64_t *f = sweet_fbdp_frames[panel].frames;
	uint64_t cpu = 0, us[3], max[3];
	for (unsigned i = FBDPG_OFF; i < FBDPG_MOVED; i++) {
		cpu += f[i];
	}
	for (unsigned i = 0; i < 3; i++) {
		us[i] = sweet_fbdp_frames[panel].n[i] ? sweet_fbdp_frames[panel].ns[i] / sweet_fbdp_frames[panel].n[i] / 1000 : 0;
		max[i] = sweet_fbdp_frames[panel].max_ns[i] / 1000;
	}
	char state[160] = "";
	if (panel) {
		snprintf(state, sizeof(state), "%s%s%s, ", sweet_fbpan.active ? "on" : !sweet_fbpan_on ? "off" : sweet_fbpan.broken ? "gave up" : "waiting",
		    sweet_fbpan.why != NULL ? ": " : "", sweet_fbpan.why != NULL ? sweet_fbpan.why : "");
	}
	const bool ours = sweet_fbdpc.sc == panel;
	const char *pipe = !(panel ? sweet_fbpan_cursor_on : sweet_fbdp_cursor_on) ? "off" : !ours ? "idle" : sweet_fbdpc.broken ? "failed" :
	    sweet_fbdpc.side == 0 ? "no room" : sweet_fbdpc.ext[0] | sweet_fbdpc.ext[1] ? "shown" : "idle";
	char buf[800];
	int n = snprintf(buf, sizeof(buf), "%sgpu %llu cursor only %llu cpu %llu (off %llu layers %llu rect %llu surface %llu pitch %llu map %llu busy %llu late %llu "
	    "flip %llu wrong %llu timer %llu) cursor blended %llu pipe %s; swap to flip us: gpu avg %llu max %llu cursor only avg %llu max %llu "
	    "cpu avg %llu max %llu", state, f[FBDPG_SHOWN], f[FBDPG_MOVED], cpu, f[FBDPG_OFF],
	    f[FBDPG_LAYERS], f[FBDPG_RECT], f[FBDPG_SURFACE], f[FBDPG_PITCH], f[FBDPG_MAP], f[FBDPG_BUSY], f[FBDPG_LATE], f[FBDPG_FLIP],
	    f[FBDPG_WRONG], f[FBDPG_TIMER], sweet_fbdp_frames[panel].blended, pipe, us[0], max[0], us[2], max[2], us[1], max[1]);
	n = n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1;
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_frames, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_dp_frames, "A",
    "SweetFramebuffer DP: frames copied by the GPU, by the CPU and why, and the time from swap to flip");
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_panel_frames, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 1, sysctl_sweet_fb_dp_frames, "A",
    "SweetFramebuffer: the same for the phone's panel, undocked (relish107)");
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_panel_cursor, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fbpan_cursor_on, 0,
    "SweetFramebuffer: the cursor on a display pipe of its own on the phone's panel (1) or blended into the frame (0)");
static void fbpan_leave(uint64_t hold_ms);
static void fbpan_home(void);
static int
sysctl_sweet_fb_panel_gpu SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = sweet_fbpan_on;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	sweet_fbpan_on = v != 0;
	sweet_fbpan.broken = false;
	sweet_fbpan.why = NULL;
	sweet_fbpan.bad = 0;
	if (!sweet_fbpan_on) {
		fbpan_leave(0);
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_panel_gpu, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_panel_gpu, "I",
    "SweetFramebuffer: undocked macOS frames copied by the GPU into a hidden buffer (1) or by the CPU as before (0)");

SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_dp, "A",
    "SweetFramebuffer DisplayPort desktop buffers");

static int
sysctl_sweet_fb_dp_on SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int v = sweet_fbdp_on;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (v == 0) {
		bool was = sweet_fbdp_active();
		sweet_fbdp_on = 0;
		sweet_fbdp_retiming = 0;
		sweet_fbdp_quiet();     /* relish106 */
		fbpan_leave(3000);      /* relish107: dpaux takes the DP path down now; its buffer is the panel's second one */
		/* Restore absolute touch mapping as the external scanout is taken offline. */
		sweet_hid_set_clamshell(0, 0, 0);
		IOLog("SWEET FB: DP: off (%llu flips)\n", sweet_fbdp.flips);
		if (was) {
			sweet_fbdp_changed(0, false);   /* back to the panel's mode, WindowServer told */
		}
		return 0;
	}
	if (!sweet_fbdp_mode || sweet_fbdp.pa[0] == 0 || sweet_fbdp.pa[1] == 0) {
		return ENODEV;
	}
	if (sweet_fbdp.mdp == NULL) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(FBDP_MDP_PA, FBDP_MDP_BYTES, kIODirectionInOut);
		IOMemoryMap *map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
		if (map == NULL) {
			OSSafeReleaseNULL(md);
			return ENOMEM;
		}
		sweet_fbdp.map = map;
		sweet_fbdp.mdp = (volatile uint32_t *)map->getVirtualAddress();
	}
	volatile uint32_t *mdp = sweet_fbdp.mdp;
	uint32_t size = mdp[FBDP_DMA0_SRC_SIZE / 4], src = mdp[FBDP_DMA0_SRC0 / 4], stride = mdp[FBDP_DMA0_STRIDE / 4];
	if (size != ((sweet_fbdp_h << 16) | (sweet_fbdp_dual ? sweet_fbdp_w / 2 : sweet_fbdp_w)) || stride != sweet_fbdp.pitch || (src != (uint32_t)sweet_fbdp.pa[0] &&
	    src != (uint32_t)sweet_fbdp.pa[1])) {
		IOLog("SWEET FB: DP: DMA0 not set up for the DP buffers (size %08x src %08x stride %u): not on\n", size, src,
		    stride);
		return EINVAL;
	}
	if (sweet_fbpan.active && sweet_fbouts[1].own == NULL) {
		fbpan_leave(3000);
		return EBUSY;           /* no kern.sweet_fb_dp_mode before this: the buffers are not laid out for DP */
	}
	sweet_fbdp.front = src == (uint32_t)sweet_fbdp.pa[1] ? 1u : 0u;
	bool retimed = sweet_fbdp_retiming != 0;
	sweet_fbdp_retiming = 0;
	fbdpc_reset(0);
	sweet_fbdp_on = 1;
	/* Switch the same touch stream before reporting the external scanout active. */
	sweet_hid_set_clamshell(1, sweet_fbdp_w, sweet_fbdp_h);
	IOLog("SWEET FB: DP: on at %ux%u %u.%03u Hz, DMA0 on buffer %u%s\n", sweet_fbdp_w, sweet_fbdp_h, sweet_fbdp_mhz / 1000,
	    sweet_fbdp_mhz % 1000, sweet_fbdp.front, retimed ? " (retimed)" : "");
	uint64_t soon = 0;
	nanoseconds_to_absolutetime(2000ull * NSEC_PER_MSEC, &soon);
	sweet_fbpan.hold = mach_absolute_time() + soon; /* relish130: then the panel by the GPU too, beside the monitor */
	sweet_fbdp_changed(1, retimed);         /* the desktop takes the DP size; WindowServer told unless it asked */
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_on, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_dp_on, "I",
    "SweetFramebuffer: frames to the DisplayPort buffers");
#endif

#if XNU_TARGET_OS_OSX
/*
 * 2026-12-13: DP frames at swap. A swap's frame waited for the 60 Hz timer below, which composed it and flipped the
 * DisplayPort buffer; SwapWait held WindowServer until then (12 ms a call, 5 s of every 5 s while a window was
 * dragged), and the timer itself slipped to ~48 Hz (each timeout counted from after the tick's own 3.4 ms compose):
 * 215 of 314 swaps shown, ~43 fps. With kern.sweet_fb_dp_at_swap=1 (default) a swap wakes the DP present worker
 * (sweet_fbdp_worker, 2026-12-14), which waits for the frame's GPU work, composes and flips at once; the MDP takes the
 * flip at its own vsync, and the timer only shows what a busy present left behind. 0: at the timer only, as before.
 */
static int sweet_fb_dp_at_swap = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_dp_at_swap, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_dp_at_swap, 0,
    "SweetFramebuffer DP: no effect since relish119, a frame always goes out at its swap");
/* relish106 */
static int sweet_fbdp_gpu_on = 1;                /* relish130: on again, for every size; the cursor is blended in */
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_dp_gpu, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fbdp_gpu_on, 0,
    "SweetFramebuffer DP: a frame of one layer that fills the desktop is copied by the GPU (1, default) or by the CPU (0)");
static uint64_t sweet_fbdp_swappeds[2];         /* when the pending frame was swapped (under fLock) */
#define sweet_fbdp_swapped sweet_fbdp_swappeds[sc]
static int sweet_fbdp_worker_wake;              /* the event swap() wakes */
static int sweet_fbdp_worker_running[2];        /* it takes every frame of its screen; the timer leaves them alone */
#endif

#if !XNU_TARGET_OS_OSX
static uint32_t sweet_fb_refresh_kept;           /* the autorefresh setting while it is off with the display */
static uint32_t sweet_fb_off_ticks;              /* 10 Hz ticks since then */
#endif

/* 0198: the vsync timer's next timeout, so that it fires at the start of the panel's next frame */
static uint32_t
sweet_fb_next_tick_us(void)
{
#if XNU_TARGET_OS_OSX
	if ((sweet_fbdp_on && sweet_fbdp.borrows) || sweet_fb_force_timer_vsync) {   /* relish123: else the panel is refreshed as ever */
		/*
		 * DP: the panel's TE no longer runs. Ticks on a fixed 16.667 ms grid (2026-12-13): a timeout counted
		 * from the end of the tick's work ran the timer at ~48 Hz; a missed tick is skipped, not crowded in.
		 */
		static uint64_t next;
		uint64_t period = 0;
		/* 2026-12-14: at the DP mode's refresh (kern.sweet_fb_dp_mode), 60 Hz otherwise */
		uint32_t mhz = sweet_fbdp_on && sweet_fbdp_mhz >= 24000 && sweet_fbdp_mhz <= 240000 ? sweet_fbdp_mhz : 60000;
		nanoseconds_to_absolutetime(1000000000000ull / mhz, &period);
		uint64_t now = mach_absolute_time();
		next = (next == 0 || next + period < now) ? now + period : next + period;
		while (next <= now) {
			next += period;
		}
		uint64_t ns = 0;
		absolutetime_to_nanoseconds(next - now, &ns);
		return (uint32_t)(ns / 1000) + 1;
	}
#endif
	if (sweet_fb_te == NULL) {
		return sweet_fb_vsync_us;
	}
	uint32_t line = sweet_fb_te[SWEET_FB_TE_LINE / 4] & 0xffff;
	if (line > sweet_fb_te_height) {
		line = sweet_fb_te_height;
	}
	uint64_t us = (uint64_t)sweet_fb_vsync_us * (sweet_fb_te_height - line) / sweet_fb_te_height;
	if (us < sweet_fb_vsync_us / 4) {
		us += sweet_fb_vsync_us;        /* nearly there: the one after (no double tick) */
	}
	return (uint32_t)us + 50;               /* just past the start */
}
#define SWEET_FB_DOT_PITCH              (sweet_fb_logical_w >= 1179 && sweet_fb_logical_w <= 1320 ? 460 : 458)     /* ppi: iPhone 14 Pro and the Pro Max ones 460, iPhone X 458 */
/*
 * The iOS userland only has status bar / layout data for real iPhone
 * screens (UIKit: "No status bar visual provider for screen", the red
 * rdar://45025538 bar for 360x800 points). The display is therefore
 * presented as the iPhone X panel, 1125x2436 (375x812 points @3x), and the
 * centered 1080x2400 part of it is shown on the 1080x2400 panel.
 * Boot-arg sweetfb_native=1 presents the real panel size instead.
 *
 * A panel LARGER than the iPhone X (OnePlus 7 Pro: 1440x3120, the same
 * 19.5:9 aspect) is driven the other way round: userland still sees
 * 1125x2436 and present() scales every layer up by panel/logical
 * (x1.28) with a nearest-neighbour column table. A native 1440x3120 @3x
 * screen (480x1040 points) matches no iPhone (first guacamole boot:
 * PosterBoard trapped with sig 5, likely because of it).
 */
/*
 * 0240: boot-arg sweetfb_scale=2 presents the iPhone X screen at @2x, 750x1624 (the same 375x812 points), as
 * hakios does: 2.25x fewer pixels for CoreAnimation and the apps to draw, upscaled to the panel by the GPU blit.
 * Needs an ADT with display-scale 2 and canvas 750x1624 (mkadt.py --scale2) and MobileGestalt's cache cleared.
 */
#define SWEET_FB_LOGICAL_W              sweet_fb_logical_w
#define SWEET_FB_LOGICAL_H              sweet_fb_logical_h
static uint32_t sweet_fb_logical_w = 1125, sweet_fb_logical_h = 2436;
#define SWEET_FB_FORMAT_BGRA            0x42475241
/*
 * macOS 27: WindowServer's framebuffer surface is '&BGA' (0x26424741, CoreVideo's lossless-compressed BGRA name),
 * 828x1792, 4 bytes a pixel, rows of 3328 bytes: a linear layout. Our IOSurface and the Metal plugin implement no
 * Apple compression, so what Turnip renders into it is plain BGRA. Only the GPU blit (which waits for the frame's GPU
 * work) accepted 'BGRA'; '&BGA' fell back to the CPU copy and the panel showed blocky garbage (2026-11-21; whether the
 * CPU copy read it before the GPU's writes or the contents are not linear is what this test tells). On macOS the GPU
 * path takes both.
 */
static inline bool
sweet_fb_gpu_bgra(uint32_t format)
{
#if XNU_TARGET_OS_OSX
	return format == SWEET_FB_FORMAT_BGRA || format == 0x26424741u;
#else
	return format == SWEET_FB_FORMAT_BGRA;
#endif
}

/*
 * The row pitch the pixels really have. macOS 27 (2026-11-22): WindowServer's 1440x3120 '&BGA' frames carry a
 * surface-level bytesPerRow of 5760 (width * 4) but one plane whose bytesPerRow is 5888 (padded), and the GPU writes
 * them at 5888. Reading at 5760 shifted every row 32 pixels further left: the panel showed the desktop sheared into
 * near-horizontal streaks while the frame in memory was correct. A single-plane surface's plane pitch is the real one.
 */
static inline uint32_t
sweet_fb_bpr(const SweetSurface *s)
{
#if XNU_TARGET_OS_OSX
	if (s->planeCount == 1 && s->planes[0].bytesPerRow >= s->width * s->bytesPerElement) {
		return s->planes[0].bytesPerRow;
	}
#endif
	return s->bytesPerRow;
}

class IOMobileFramebuffer : public IOService {
	OSDeclareDefaultStructors(IOMobileFramebuffer);
};

OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);

class IOMobileFramebufferUserClient;
class AppleCLCD;
static AppleCLCD *gSweetCLCD;           /* the framebuffer, for the DP mode sysctls (2026-12-14) and kern.sweet_fb_relock */

#define SWEET_FB_BORDER         0xffffffffu     /* fRotA, fRotB: black there */
#if XNU_TARGET_OS_OSX
/*
 * relish119: the monitor on the dock is a display of its own, as on a Mac: a second framebuffer service with "external" set, there from the start and
 * plugged in by dpaux (kern.sweet_fb_dp_on). QuartzCore registers for hotplug on such a display only, reads its modes at each plug, and hands a mode
 * chosen in Displays to the kernel (SetDigitalOutMode) only while it is plugged in; the built-in panel's frame never changes size, so relish118's one
 * display for both was drawn 3120x1440 whatever was chosen, the smaller desktop inside it, black around.
 */
static AppleCLCD *gSweetMon;
static uint32_t sweet_fbdp_chosen[3];           /* W H mHz of the last mode chosen for the monitor: kern.sweet_fb_desk */
static struct {
	uint32_t v[8];                          /* maker, product, serial, week, year, width cm, height cm, 1 when set */
	char ven[8], uuid[40], name[32];
} sweet_fbdp_mon;                               /* kern.sweet_fb_dp_monitor */
#endif

class AppleCLCD : public IOMobileFramebuffer {
	OSDeclareDefaultStructors(AppleCLCD);

	IOWorkLoop         *fWorkLoop;
	IOTimerEventSource *fVsync;
	uint64_t            fVsyncCount;
	IOTimerEventSource *fFlipTimer;         /* 2026-11-17: drives page flips and the frame waiting for one */

	static void vsyncFired(OSObject *owner, IOTimerEventSource *sender);
	static void flipFired(OSObject *owner, IOTimerEventSource *sender);

public:
	uint64_t      fPhys;
	uint32_t      fWidth, fHeight, fRowBytes;
	uint32_t      fLogicalW, fLogicalH;     /* size reported to userland */
	int32_t       fOffX, fOffY;             /* logical origin of the panel */
	uintptr_t     fPixels;          /* kernel mapping of the panel memory */
	IOMemoryMap  *fMap;
	SweetSurface *fSurface;         /* the panel memory as an IOSurface */
	IOLock       *fLock;            /* swaps and client list */
	IOLock       *fPresentLock;     /* 0150: one GPU present at a time (swap and vsync both present) */
	OSArray      *fClients;
	uint32_t      fSwapID;
	bool          fConsolePaused;
	uint8_t       fPending[SWEET_FB_SWAP_REC_SIZE];     /* latest swap, not yet shown */
	bool          fDirty;
	uint32_t      fPendingFence;  /* 0145: the GPU's last submit when that swap came */
	uint32_t      fFenceTicks;    /* 0145: vsyncs it has waited for that fence */
	bool          fScaleUp;       /* panel > logical: scale layers up */
	uint16_t     *fColMap;        /* panel x -> logical x (fScaleUp) */
	uint32_t      fFlushTicks;    /* vsync ticks between panel copies */
	bool          fPowerOff;      /* RequestPowerChange(0) */
	void          tickSoon(void) { fVsync->setTimeoutUS(1000); }     /* relish81: out of the slow ticks of a display that is off */
	uint32_t      fShownSwapID;   /* 0169: the latest swap on the panel (or queued on the GPU behind its drawing) */
	bool          fHeld;          /* relish109: fPending's drawing is promised, not there yet: nobody shows it (fLock) */
	uint32_t      fTicket;        /* the promise it waits for */
	uint64_t      fHeldAt;
	bool          heldLocked(void);
	void          frameKept(void);
	void          presentAtSwap(const uint8_t *rec);
	uint32_t      fSwapSubmits;   /* 0169: the swapping process's GPU job count at its previous swap */
	uint8_t       fLayers[SWEET_FB_SWAP_REC_SIZE];  /* 0184: the screen's layers as the swaps so far left them */
	uint32_t      fLayerMask;     /* 0184: layers in fLayers that are on (a surface set) */
	void          shown(const uint8_t *rec);
	uint32_t      fFadeStep;      /* fade-out steps done while off */

	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void addClient(IOMobileFramebufferUserClient *client);
	void removeClient(IOMobileFramebufferUserClient *client);
	void swap(const uint8_t *rec);
	void present(const uint8_t *rec);
	int presentGPU(const uint8_t *rec);
	bool presentComposed(const uint8_t *rec, uintptr_t dst = 0, bool force = false);
	uint32_t     *fCompose;       /* 0170: fLogicalW x fLogicalH BGRA, cached */
	uint32_t     *fComposeX;      /* 0170: per destination column of a layer, its source column */
	uint32_t      fRot;           /* macOS: 0 portrait, 1/3 landscape (sweetfb_rot) */
	uint32_t     *fRotA, *fRotB;  /* macOS: panel x / panel y -> parts of the fCompose index (rotated, scaled) */
	void          presentRotated(uintptr_t dst);
	void pauseConsole(void);
	void publishRefresh(void);
	uint32_t      fPanelLW, fPanelLH;       /* macOS: the panel's logical size (the undocked mode) */
	bool          fExt;                     /* macOS, relish119: the monitor (gSweetMon), not the panel */
	bool          fPlugged;                 /* ... and it is there */
	/* relish124: a frame the CPU copied is copied once more when nothing came after it for 100 ms: drawing that reached the GPU only after its swap
	 * stayed unseen for ever (old edges of windows left on the phone's screen, 2026-12-30). Under fLock, but for fAgainSum (the present lock) */
	uint64_t      fAgainAt;                 /* when that frame was shown; 0: seen twice */
	bool          fAgain;                   /* the pending frame is that second look */
	uint32_t      fAgainSum;                /* samples of the picture, to know if the second look was worth it */
	void lookAgainLocked(uint64_t now);
	void lookedLocked(void);
	void lookSum(void);
	bool          startMonitor(AppleCLCD *panel);
	void          publishMonitor(void);
	void          publishAlignment(void);
	static void   monitorTick(OSObject *owner, IOTimerEventSource *sender);
	bool          fNative;                  /* macOS, relish118: the desktop has that size, drawn without borders */
	bool          presentTurned(const uint8_t *rec, uintptr_t dst);         /* relish125 */
	bool          fTurned;                  /* the last frame went that way: fCompose is older */
	void          fitPanel(uint32_t lw, uint32_t lh);
	vm_size_t     fComposeBytes, fComposeXBytes;    /* what fCompose / fComposeX were allocated with */
	void          applyDisplayMode(uint32_t w, uint32_t h);
	int           setLogicalSize(uint32_t w, uint32_t h, uint32_t scale);
	void          notifyHotplug(uint64_t a0, uint64_t a1);
	bool presentScaled(SweetSurface *s, int32_t sx, int32_t sy, int32_t dx, int32_t dy,
	    int32_t w, int32_t h);
};

/*
 * From ios-topaz 0138 (topaz-0138, MakrSas/ios-topaz): the graphics
 * accelerator's service class. QuartzCore (CAMetalContextCreate, once per
 * process) polls IOServiceMatching("IOAcceleratorES") 300 times, 100 ms
 * apart: thirty seconds at every backboardd start. One without
 * MetalPluginName/MetalPluginClassName is found and then passed over by
 * Metal (MTLRegisterDevices), which leaves the renderers as they were.
 * Boot-arg sweetaccel=0 turns it off.
 */
#if XNU_TARGET_OS_OSX
/*
 * macOS 27: Metal's discovery (IOGPU's +[IOGPUMetalDevice registerAcceleratorService:]) matches
 * IOServiceMatching("IOAccelerator"), IOGraphicsFamily's base, not IOAcceleratorES; without it WindowServer logged
 * "No suitable Metal devices present after 30 seconds" and aborted every 30 s. Here IOAcceleratorES (and so
 * AGXAccelerator) derives from an IOAccelerator, as UniXNU's OriginalAcceleratorABI.h does on macOS. IOGPU's own open
 * of it (type 5, IOGPUDeviceUserClient) stays refused (SweetAccelerator.cpp); the plugin opens with its own type.
 */
class IOAccelerator : public IOService {
	OSDeclareDefaultStructors(IOAccelerator);
};

OSDefineMetaClassAndStructors(IOAccelerator, IOService);

class IOAcceleratorES : public IOAccelerator {
	OSDeclareDefaultStructors(IOAcceleratorES);
};

OSDefineMetaClassAndStructors(IOAcceleratorES, IOAccelerator);
#else
class IOAcceleratorES : public IOService {
	OSDeclareDefaultStructors(IOAcceleratorES);
};

OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);
#endif

/*
 * sweetmtl=3 (iOS 26): the accelerator is published as class AGXAccelerator, an IOAcceleratorES (as UniXNU's
 * drivers/Adreno740/NativeAdrenoAccelerator.cpp on iPadOS 27): Metal's discovery still matches IOAcceleratorES and reads
 * MetalPluginName, while backboardd/CoreAnimation look the GPU up by IOProviderClass AGXAccelerator and sandbox profiles
 * name that class. Nothing of Apple's AGX driver is involved.
 */
class AGXAccelerator : public IOAcceleratorES {
	OSDeclareDefaultStructors(AGXAccelerator);
};

OSDefineMetaClassAndStructors(AGXAccelerator, IOAcceleratorES);
OSDefineMetaClassAndStructors(AppleCLCD, IOMobileFramebuffer);

class IOMobileFramebufferUserClient : public IOUserClient {
	OSDeclareDefaultStructors(IOMobileFramebufferUserClient);

public:
	AppleCLCD          *fFB;
	task_t              fTask;
	mach_port_t         fPort;
	io_user_reference_t fFunc[SWEET_FB_NOTIFY_TYPES];
	io_user_reference_t fRefcon[SWEET_FB_NOTIFY_TYPES];

	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) APPLE_KEXT_OVERRIDE;
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn clientDied(void) APPLE_KEXT_OVERRIDE;
	IOReturn registerNotificationPort(mach_port_t port, UInt32 type,
	    io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
	void notify(uint32_t type, const uint64_t *values, uint32_t count);
};

OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

static uint32_t
get32(const uint8_t *p, uint32_t off)
{
	uint32_t v;
	memcpy(&v, p + off, 4);
	return v;
}

bool
AppleCLCD::start(IOService *provider)
{
	PE_Video video;

	if (sweet_recovery_on()) {            /* recovery (bsd/dev/sweet_recovery.c) draws on the panel itself */
		return false;
	}
	if (!IOService::start(provider)) {
		return false;
	}
#if XNU_TARGET_OS_OSX
	if (fExt) {
		return true;                    /* startMonitor does the rest */
	}
#endif
	PE_current_console(&video);
	fPhys = video.v_baseAddr;
	fWidth = (uint32_t)video.v_width;
	fHeight = (uint32_t)video.v_height;
	fRowBytes = (uint32_t)video.v_rowBytes;
	if (fPhys == 0 || fWidth == 0 || fHeight == 0 || fRowBytes < fWidth * 4) {
		IOLog("SWEET FB: no boot framebuffer\n");
		return false;
	}
	int native = 0;
	PE_parse_boot_argn("sweetfb_native", &native, sizeof(native));
	uint32_t pscale = 3;
	PE_parse_boot_argn("sweetfb_scale", &pscale, sizeof(pscale));
	if (pscale == 2) {
		/*
		 * 0241: 828x1792 (414x896 points @2x, iPhone XR / 11), not 750x1624: UIKit has status bar layouts only
		 * for real iPhone screens, and 375x812 @2x is none (image B showed the red rdar://45025538 bar).
		 */
		sweet_fb_logical_w = 828;
		sweet_fb_logical_h = 1792;
	}
	/*
	 * The presented size follows the ADT's /arm-io/disp0 canvas-width/height (mkadt.py writes the size of the
	 * identity: 1125x2436 for d22, 1179x2556 for d73, 828x1792 with --scale2), the size CoreAnimation renders at
	 * (MobileGestalt reads the same node). With the fixed 1125x2436 an iOS 27 (d73) frame of 1179x2556 lost its
	 * right 54 and bottom 120 pixels. Boot-arg sweetfb_canvas=0 keeps the fixed sizes above.
	 */
	uint32_t useCanvas = 1;
	(void)PE_parse_boot_argn("sweetfb_canvas", &useCanvas, sizeof(useCanvas));
	if (useCanvas && provider != NULL) {
		OSData *cw = OSDynamicCast(OSData, provider->getProperty("canvas-width"));
		OSData *ch = OSDynamicCast(OSData, provider->getProperty("canvas-height"));
		uint32_t w = 0, h = 0;
		if (cw != NULL && ch != NULL && cw->getLength() >= 4 && ch->getLength() >= 4) {
			bcopy(cw->getBytesNoCopy(), &w, 4);
			bcopy(ch->getBytesNoCopy(), &h, 4);
		}
		if (w >= 320 && h >= 480 && w <= 4096 && h <= 4096) {
			sweet_fb_logical_w = w;
			sweet_fb_logical_h = h;
		} else {
			IOLog("SWEET FB: no usable canvas-width/height on %s (%u x %u): fixed size\n", provider->getName(), w, h);
		}
	}
#if XNU_TARGET_OS_OSX
	/* macOS should render against the actual panel's mode. The iOS identity's
	 * canvas is an app-layout compatibility mode and otherwise limits WindowServer
	 * to 828x1792 even though scanout is 1440x3120. */
	sweet_fb_logical_w = fWidth;
	sweet_fb_logical_h = fHeight;
	/*
	 * 2026-11-22: landscape and a lower resolution. Boot-arg sweetfb_rot: 1 (default) landscape with the panel's
	 * right edge (power button) up, 3 the other way, 0 portrait. sweetfb_div (default 2): the panel is divided by it,
	 * so WindowServer draws 1560x720 for the 3120x1440 panel and every logical pixel covers div x div panel
	 * pixels. The CPU present (presentComposed) rotates and scales up (presentRotated); the touch pointer turns
	 * with the same boot-arg (SweetHID.cpp). sweetfb_rot=0 sweetfb_div=1: the native 1440x3120 portrait mode.
	 */
	fRot = 1;
	uint32_t div = 2;
	(void)PE_parse_boot_argn("sweetfb_rot", &fRot, sizeof(fRot));
	(void)PE_parse_boot_argn("sweetfb_div", &div, sizeof(div));
	if (fRot != 0 && fRot != 1 && fRot != 3) {
		fRot = 1;
	}
	if (div < 1 || div > 4) {
		div = 2;
	}
	if (fRot != 0) {
		sweet_fb_logical_w = fHeight / div;
		sweet_fb_logical_h = fWidth / div;
	} else {
		sweet_fb_logical_w = fWidth / div;
		sweet_fb_logical_h = fHeight / div;
	}
	/*
	 * 2026-12-14: DP is allowed by default (sweetfb_dp=0 turns it off), and the desktop no longer takes the DP size
	 * for the whole boot: undocked it is the panel's (sweetfb_rot/sweetfb_div above; rot 0 div 1 = native 1440x3120,
	 * drawn 1:1), docked the monitor's mode (sweet_fbdp_changed).
	 */
	sweet_fbdp_mode = 1;
	(void)PE_parse_boot_argn("sweetfb_dp", &sweet_fbdp_mode, sizeof(sweet_fbdp_mode));
	sweet_fbdp_mode = sweet_fbdp_mode ? 1 : 0;
	/* relish118: always there, any desktop size is fitted to the panel with them (fitPanel) */
	fRotA = (uint32_t *)IOMallocData((vm_size_t)fWidth * 4);
	fRotB = (uint32_t *)IOMallocData((vm_size_t)fHeight * 4);
	if (fRotA == NULL || fRotB == NULL) {
		IOLog("SWEET FB: no memory for the rotation tables: native portrait\n");
		if (fRotA != NULL) {
			IOFreeData(fRotA, (vm_size_t)fWidth * 4);
		}
		if (fRotB != NULL) {
			IOFreeData(fRotB, (vm_size_t)fHeight * 4);
		}
		fRotA = fRotB = NULL;
		fRot = 0;
		sweet_fb_logical_w = fWidth;
		sweet_fb_logical_h = fHeight;
	} else {
		fitPanel(sweet_fb_logical_w, sweet_fb_logical_h);
	}
	if (sweet_fbdp_mode) {
		fbdp_alloc();
	}
	IOLog("SWEET FB: macOS screen %ux%u, rotation %u, panel %ux%u divided by %u\n", sweet_fb_logical_w,
	    sweet_fb_logical_h, fRot, fWidth, fHeight, div);
#endif
	IOLog("SWEET FB: presented screen %ux%u (@%ux, 0240)\n", sweet_fb_logical_w, sweet_fb_logical_h, pscale == 2 ? 2u : 3u);
	fLogicalW = fWidth;
	fLogicalH = fHeight;
#if XNU_TARGET_OS_OSX
	fLogicalW = sweet_fb_logical_w;
	fLogicalH = sweet_fb_logical_h;
#endif
	if (!native && fWidth <= SWEET_FB_LOGICAL_W && fHeight <= SWEET_FB_LOGICAL_H) {
		fLogicalW = SWEET_FB_LOGICAL_W;
		fLogicalH = SWEET_FB_LOGICAL_H;
	}
	fScaleUp = false;
	fColMap = NULL;
#if !defined(XNU_TARGET_OS_OSX) || !XNU_TARGET_OS_OSX
	if (!native && fWidth > SWEET_FB_LOGICAL_W && fHeight > SWEET_FB_LOGICAL_H &&
	    fWidth < 0x10000 && fHeight < 0x10000) {
		fColMap = (uint16_t *)IOMalloc(fWidth * sizeof(uint16_t));
		if (fColMap != NULL) {
			for (uint32_t x = 0; x < fWidth; x++) {
				fColMap[x] = (uint16_t)(((uint64_t)x * SWEET_FB_LOGICAL_W) / fWidth);
			}
			fLogicalW = SWEET_FB_LOGICAL_W;
			fLogicalH = SWEET_FB_LOGICAL_H;
			fScaleUp = true;
		}
	}
#endif
	fOffX = fScaleUp ? 0 : (int32_t)(fLogicalW - fWidth) / 2;
	fOffY = fScaleUp ? 0 : (int32_t)(fLogicalH - fHeight) / 2;
	fLock = IOLockAlloc();
	fPresentLock = IOLockAlloc();
	sweet_video_link_init();
	fClients = OSArray::withCapacity(4);
	fSurface = sweet_surface_create_physical(fPhys, fWidth, fHeight, fRowBytes, SWEET_FB_FORMAT_BGRA);
	fPixels = fSurface != NULL ? fSurface->kernelAddress() : 0;
#if XNU_TARGET_OS_OSX
	/* 2026-12-14: the panel's mode, to return to on undock; the panel's memory as the second DP buffer */
	fPanelLW = fLogicalW;
	fPanelLH = fLogicalH;
	sweet_fbdp_panel_pa = fPhys;
	sweet_fbdp_panel_cpu = fPixels;
	sweet_fbdp_panel_bytes = (uint64_t)fRowBytes * fHeight;
#endif
	gSweetCLCD = this;
	fWorkLoop = IOWorkLoop::workLoop();
	if (fLock == NULL || fClients == NULL || fPixels == 0 || fWorkLoop == NULL) {
		IOLog("SWEET FB: setup failed\n");
		OSSafeReleaseNULL(fSurface);    /* stays published: also held by the table */
		OSSafeReleaseNULL(fWorkLoop);
		return false;
	}
#if XNU_TARGET_OS_OSX
	/* Mute the boot console as soon as scanout exists; no boot-arg required. 2026-11-23: mute only. The full
	 * pauseConsole (clear the panel, stop the boot picture) waits for the first GUI frame, so the boot picture stays
	 * until then (it used to be wiped here, a second into the boot). */
	sweet_console_muted = 1;
#endif
	/* the boot picture again, in case set-up (console, scaler, buffers) painted over it */
	sweet_bootpic_draw(fPixels, fRowBytes, fWidth, fHeight);
	fVsync = IOTimerEventSource::timerEventSource(this, &AppleCLCD::vsyncFired);
	if (fVsync == NULL || fWorkLoop->addEventSource(fVsync) != kIOReturnSuccess) {
		IOLog("SWEET FB: no vsync timer\n");
		return false;
	}
	fFlipTimer = IOTimerEventSource::timerEventSource(this, &AppleCLCD::flipFired);
	if (fFlipTimer != NULL && fWorkLoop->addEventSource(fFlipTimer) != kIOReturnSuccess) {
		OSSafeReleaseNULL(fFlipTimer);
	}
	uint32_t hz = 10;
	PE_parse_boot_argn("sweetfb_hz", &hz, sizeof(hz));
	uint32_t vsyncHz = 60;
	bool vsyncArg = PE_parse_boot_argn("sweetfb_vsync", &vsyncHz, sizeof(vsyncHz));
	if (vsyncHz < 1 || vsyncHz > 240) {
		vsyncHz = 60;
	}
	sweet_fb_vsync_us = 1000000 / vsyncHz;
	sweet_fb_panel_90hz();                          /* 0199: before the panel's refresh is measured */
	sweet_fb_vsync_arg = vsyncArg;
	if (!vsyncArg && sweet_fb_measure_refresh_retry(false)) {   /* 0198; 2026-12-19: retried, not measured at all with sweetfb_vsync */
		sweet_fb_vsync_us = (uint32_t)(sweet_fb_period_ns / 1000);
		IOLog("SWEET FB: vsync from the panel: %u us, at each frame's start\n", sweet_fb_vsync_us);
	} else {
		if (vsyncArg) {
			sweet_fb_te = NULL;     /* the boot-arg's rate: no phase lock to a different panel rate */
		}
		IOLog("SWEET FB: synthetic vsync %u Hz (%u us)\n", vsyncHz, sweet_fb_vsync_us);
	}
	uint32_t presentAtSwap = 1;
	(void)PE_parse_boot_argn("sweetfbatswap", &presentAtSwap, sizeof(presentAtSwap));
	sweet_fb_present_at_swap = presentAtSwap != 0;
	uint32_t sync = 1;
	(void)PE_parse_boot_argn("sweetfbsync", &sync, sizeof(sync));
	sweet_fb_sync = sync != 0;
	uint32_t compose = 1;
	(void)PE_parse_boot_argn("sweetfbcompose", &compose, sizeof(compose));
	sweet_fb_compose = compose != 0;
	uint32_t opaqueFlag = 1;
	(void)PE_parse_boot_argn("sweetfbopaqueflag", &opaqueFlag, sizeof(opaqueFlag));
	sweet_fb_opaque_flag = opaqueFlag != 0;
	uint32_t persist = 1;
	(void)PE_parse_boot_argn("sweetfbpersist", &persist, sizeof(persist));
	sweet_fb_persist = persist != 0;
	uint32_t highTop = 1;
	(void)PE_parse_boot_argn("sweetfbtop", &highTop, sizeof(highTop));
	sweet_fb_high_on_top = highTop != 0;
	uint32_t island = 1;
	(void)PE_parse_boot_argn("sweetfbisland", &island, sizeof(island));
	sweet_fb_island = island != 0;
	uint32_t yuv = 1;
	(void)PE_parse_boot_argn("sweetfbyuv", &yuv, sizeof(yuv));
	sweet_fb_yuv = yuv != 0;
	IOLog("SWEET FB: layers persist across swaps %s (0184)\n", sweet_fb_persist ? "on" : "off");
	IOLog("SWEET FB: multi-layer composition %s (0170)\n", sweet_fb_compose ? "on" : "off");
	IOLog("SWEET FB: frame hand-over sync %s (0169)\n", sweet_fb_sync ? "on" : "off");
	IOLog("SWEET FB: GPU present mode %s\n", sweet_fb_present_at_swap ? "at-swap" : "vsync-only");
	fFlushTicks = (hz == 0 || hz >= 60) ? 1 : 60 / hz;
	fVsync->setTimeoutUS(sweet_fb_next_tick_us());

	setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient");
#if XNU_TARGET_OS_OSX
	/* Match the synthetic main display to SweetHIDTouch's displayUUID so
	 * WindowServer can associate the digitizer with this panel. macOS only:
	 * iOS backboardd uses digitizer displayUUID for routing and has no "main" display UUID. */
	setProperty("displayUUID", "main");
#endif
	uint32_t scanoutDiag = 0;
	(void)PE_parse_boot_argn("sweetfb_scanoutdiag", &scanoutDiag, sizeof(scanoutDiag));
	sweet_fb_scanout_diag = scanoutDiag != 0;
	if (sweet_fb_scanout_diag)
		IOLog("SWEET FB: scanout memory sampling enabled at %ux%u stride %u address 0x%llx\n",
		    fWidth, fHeight, fRowBytes, (uint64_t)fPixels);
	setProperty("external", false);
	publishRefresh();
	setProperty("DisplayPipePlaneBaseAlignment", 64ULL, 32);
	/*
	 * 0256: VideoToolbox's _FigGetAlignmentForIOSurfaceOutputToDisplayService reads AppleCLCD's
	 * DisplayPipePlaneBaseAlignment as a DICTIONARY (key PlaneBaseAlignmentLinear) and DisplayPipeStrideRequirements
	 * (key StrideLinearHorizontal): a plain number made mediaserverd abort on "-[__NSCFNumber objectForKey:]" for
	 * every video (Safari, 2026-11-11; research/video/README.md). 64 is the framework's own fallback for both.
	 */
	publishAlignment();
	registerService();
	IOLog("SWEET FB: AppleCLCD %ux%u stride %u at 0x%llx, default surface %u, presented as %ux%u%s\n",
	    fWidth, fHeight, fRowBytes, fPhys, fSurface->id, fLogicalW, fLogicalH,
	    fScaleUp ? " (scaled up)" : "");
#if XNU_TARGET_OS_OSX
	if (sweet_fbdp_mode) {          /* boot option "No dock / external display": sweetfb_dp=0 */
		/*
		 * relish120: macOS's IOMobileFramebuffer counts the display hardware in the device tree (children of /arm-io whose device_type is
		 * "display-subsystem" or "ext-display-subsystem") and hands out its list of displays as soon as it has found that many services. With the one
		 * node there was, that was the monitor's alone, by chance the first found: WindowServer never opened the panel (relish119).
		 */
		IORegistryEntry *armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
		IORegistryEntry *node = armio != NULL ? OSTypeAlloc(IORegistryEntry) : NULL;
		bool counted = false;
		if (node != NULL && node->init()) {
			static const char type[] = "ext-display-subsystem";
			node->setName("dispext0");
			(void)node->setProperty("device_type", (void *)(uintptr_t)type, sizeof(type));
			(void)node->setProperty("name", (void *)(uintptr_t)"dispext0", sizeof("dispext0"));
			counted = node->attachToParent(armio, gIODTPlane);
		}
		OSSafeReleaseNULL(node);
		OSSafeReleaseNULL(armio);
		AppleCLCD *mon = counted ? OSTypeAlloc(AppleCLCD) : NULL;
		if (mon != NULL && mon->init()) {
			mon->fExt = true;
			if (!mon->attach(provider) || !mon->start(provider) || !mon->startMonitor(this)) {
				IOLog("SWEET FB: no display for a monitor\n");
			}
		} else {
			IOLog("SWEET FB: no device tree node or memory for the monitor's display: left out\n");
		}
	}
#endif
	uint32_t accelOn = 1;
	(void)PE_parse_boot_argn("sweetaccel", &accelOn, sizeof(accelOn));
	uint32_t mtl = 0;
	(void)PE_parse_boot_argn("sweetmtl", &mtl, sizeof(mtl));
	IOAcceleratorES *accel = !accelOn ? NULL : mtl == 3 ? (IOAcceleratorES *)OSTypeAlloc(AGXAccelerator) :
	    OSTypeAlloc(IOAcceleratorES);
	if (accel != NULL && accel->init()) {
		accel->setName("sgx");
		/*
		 * 0144, sweetmtl=2: Metal's device. Metal loads /System/Library/Extensions/<MetalPluginName>.bundle,
		 * takes MetalPluginClassName and opens this service's user client (SweetAccelerator.cpp: Turnip's
		 * darwin backend, under metal2vulkan in SweetMetal2.bundle). As ios-flame's SweetAccelerator::start.
		 */
		if (mtl == 3) {
			/*
			 * iOS 26: UniXNU's AdrenoMetal plugin (NativeAdrenoMetal.bundle, principal class NativeAdrenoMetalDevice,
			 * initWithAcceleratorPort:) over Turnip's darwin backend, which opens this service with type 0x4147 and
			 * tunnels the NativeAdreno ABI 2 through one admitted selector (SweetAccelerator.cpp).
			 */
			sweet_fb_metal = true;
			accel->setProperty("MetalPluginName", "NativeAdrenoMetal");
			accel->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
			accel->setProperty("IOGLBundleName", "NativeAdrenoMetal");
			/*
			 * 2026-11-27: OpenGL ES. libGFXShared (gfxGetPlugins) loads /System/Library/Extensions/<name>.bundle,
			 * <name> from this service's IOGLESMetalBundleName (or IOGLESBundleName when com.apple.opengl UseMetal
			 * and IOGLESDefaultUseMetal are both off). Without them every EAGLContext init returned nil (Balatro,
			 * Geometry Dash, Angry Birds). AppleMetalGLRenderer is iOS's GL-on-Metal renderer: it draws through
			 * our Metal device.
			 */
			accel->setProperty("IOGLESBundleName", "AppleMetalGLRenderer");
			accel->setProperty("IOGLESMetalBundleName", "AppleMetalGLRenderer");
			accel->setProperty("IOGLESDefaultUseMetal", kOSBooleanTrue);
			accel->setProperty("model", "Adreno 640");
			accel->setProperty(kIOUserClientClassKey, "SweetAcceleratorUserClient");
		} else if (mtl == 2) {
			sweet_fb_metal = true;
			accel->setProperty("MetalPluginName", "SweetMetal2");
			accel->setProperty("MetalPluginClassName", "SweetMTL2Device");
			accel->setProperty("IOGLBundleName", "SweetMetal2");
			accel->setProperty("model", "Adreno 640");
			accel->setProperty(kIOUserClientClassKey, "SweetAcceleratorUserClient");
		}
		if (accel->attach(this)) {
			accel->registerService();
			IOLog("SWEET FB: %s published (%s)\n", mtl == 3 ? "AGXAccelerator (IOAcceleratorES)" : "IOAcceleratorES",
			    mtl == 3 ? "Metal: NativeAdrenoMetal, ABI 2" : mtl == 2 ? "Metal: SweetMetal2" :
			    "empty: no 30 s wait in CAMetalContextCreate");
		}
	}
	OSSafeReleaseNULL(accel);
	return true;
}

/* Read-only probe of the physical framebuffer scanned by the panel. Five bands,
 * each four full-width rows; run once a second only when explicitly enabled. */
/*
 * 2026-11-17 page flip. The panel (DSI command mode) is refreshed from ONE buffer, ABL's splash at 0x9c000000, which the
 * display controller re-reads on every TE (INTF1 autorefresh, 59.86 Hz); the GPU present wrote CoreAnimation's frame
 * into that same buffer whenever a swap came, and its writes leave the colour cache 64 bytes at a time over a few
 * milliseconds, so a refresh taken meanwhile sent the panel a scatter of old and new lines (user photos 11-17: dashes
 * and trails where things move; iOS screenshots of the same moments are clean). Now two buffers: the blit goes into
 * the one the pipes do not read, and once its fence has passed the two source pipes are pointed at it (VIG0 feeds LM0,
 * the left 720 columns; VIG1 feeds LM1 with SRC_XY 720: scanprobe 11-17, both SRC0_ADDR 0x9c000000, stride 5760),
 * CTL0 FLUSH bits 0|1, which the controller takes at the next frame start (FLUSH reads 0 again then). A buffer is
 * written again only after the flip away from it was taken. The second buffer is 18 MB into ABL's 36 MB cont-splash
 * region (msmnile: 0x9c000000 + 0x2400000), which XNU does not use (its RAM is the high bank) and which the display
 * already reads from (the DSI packet buffer at 0x9d124000 lies past the first frame). CPU paths (compose, present,
 * the power-off clear) still write the first buffer: they flip back to it first.
 * Boot-arg sweetfbflip=0: one buffer, as before.
 */
#define FBFLIP_MDP_PA           0x0ae00000ull   /* MDSS; the MDP block is at +0x1000 */
#define FBFLIP_MDP_BYTES        0x8000u
#define FBFLIP_CTL0_LAYER0      0x2000u
#define FBFLIP_CTL0_LAYER1      0x2004u
#define FBFLIP_CTL0_FLUSH       0x2018u
#define FBFLIP_VIG0             0x5000u
#define FBFLIP_VIG1             0x7000u
#define FBFLIP_SRC0_ADDR        0x014u
#define FBFLIP_YSTRIDE0         0x024u
#define FBFLIP_FLUSH_BITS       0x3u            /* VIG0 | VIG1 */
#define FBFLIP_SECOND           0x1200000ull

static struct {
	bool tried, ok;
	volatile uint32_t *mdp;
	uint64_t pa[3];
	uintptr_t cpu[2];               /* CPU views: 0 = the panel surface (fPixels), 1 = the second buffer (write-combined) */
	/*
	 * relish111: the third buffer. With two, a frame could not be copied before the one ahead of it was on the glass: one that missed a
	 * refresh held up the next one too, and CoreAnimation's render thread stood in SwapWait for up to 17 ms with its own work and
	 * SpringBoard's done in time (hitch 1229-052339). Now the copy goes on while a flip waits for the panel. The GPU writes it, never the CPU.
	 */
	bool third;
	unsigned old;                   /* while latching: the buffer the display still reads */
	uint32_t queued, stuck;         /* since boot: frames copied behind a flip not yet taken, looks that found no buffer free */
	unsigned front;                 /* the buffer the pipes read (once taken) */
	unsigned pending;               /* 1 + the buffer to flip to once pending_fence passes; 0: none */
	uint32_t pending_fence;
	bool latching;                  /* flip written, FLUSH bits not yet taken */
	uint32_t mask;                  /* relish56: the FLUSH bits the last flip wrote */
	uint32_t flips, busy, cpu_back, slow, cpu_flip;
} sweet_fbflip;

static uint32_t
sweet_fbp_queued(uint32_t *stuck, bool *third)
{
	*stuck = sweet_fbflip.stuck;
	*third = sweet_fbflip.third;
	return sweet_fbflip.queued;
}

/*
 * relish56: video as a hardware layer. iOS hands a decoded picture over as a layer of its own ('420v'/'420f'); until
 * now sweet_fb_draw_nv12 converted, scaled and blended it on the CPU, every pixel of every frame. Now VIG3 scans the
 * surface out under the UI (bsd/dev/sweet_mdpwb.c sweet_mdpvid_stage), and the UI's layer goes into the page-flip buffer
 * with its alpha, which the display blends over the video. Both change with the same CTL0 FLUSH. What it does not take
 * (more than one other layer, one that does not cover the display, odd geometry) goes to the CPU path as before.
 * All of this is under fPresentLock. A surface stays held until the flip that replaced it was taken.
 */
struct sweet_fbvid {
	SweetSurface *s;                /* held; NULL: no video layer */
	bool ui;                        /* the UI's pipes over it */
	struct sweet_mdpvid v;
};
static struct sweet_fbvid fbvid_build, fbvid_next, fbvid_cur, fbvid_prev;      /* being made, with the pending flip, scanned, before */
static struct { SweetSurface *s; uint32_t iova; uint64_t used; } fbvid_slot[SWEET_MDPVID_SLOTS];
static uint64_t fbvid_off_at, fbvid_seq;
#if XNU_TARGET_OS_OSX
static int sweet_fb_video_hw = 0;       /* the docked desktop shares LM0/CTL0: not tried there */
#else
static int sweet_fb_video_hw = 1;
#endif
extern "C" char sweet_fb_video_why[128];        /* kern.sweet_fb_video (sweet_mdpwb.c) */
char sweet_fb_video_why[128] = "none";
extern "C" uint64_t sweet_fb_video_cpu;
uint64_t sweet_fb_video_cpu;
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_video_hw, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_video_hw, 0,
    "video layers scanned out by the display (1) or composed on the CPU (0)");

static void
fbvid_drop(struct sweet_fbvid *f)
{
	if (f->s != NULL) {
		sweet_surface_unhold(f->s);
	}
	bzero(f, sizeof(*f));
}

/*
 * relish57: the full picture behind the small copy. backboardd has each decoded picture scaled into a surface as wide as
 * the UI's logical screen (828 pixels) and shows that; the panel has 1440. The scaler links the copy to its picture (in
 * landscape: to the picture turned at its own size, in a buffer from fbvid_turned), held so that the decoder does not
 * reuse it, and fbvid_prepare scans the picture. The copy is still made: for what falls back to it (a small player, two
 * videos, the CPU path). Showing a copy drops the links made before it; the rest go after 0.5 s without being shown.
 */
#define FBVID_LINKS     4
#define FBVID_TURNED    8
struct fbvid_link_s {
	SweetSurface *full, *copy;      /* held, retained; NULL: free */
	struct sweet_video_rect from, to;
	uint64_t seq, at;
};
static IOLock *fbvid_link_lock;         /* taken alone or under fPresentLock, nothing but surfaces under it */
static struct fbvid_link_s fbvid_links[FBVID_LINKS];
static SweetSurface *fbvid_turned[FBVID_TURNED];
static uint64_t fbvid_turned_at, fbvid_link_seq;
static bool fbvid_link_any;
#if XNU_TARGET_OS_OSX
static int sweet_fb_video_full = 0;
#else
static int sweet_fb_video_full = 1;
#endif
extern "C" uint64_t sweet_fb_video_nfull, sweet_fb_video_nlink, sweet_fb_video_noturn;
uint64_t sweet_fb_video_nfull, sweet_fb_video_nlink, sweet_fb_video_noturn;
extern "C" char sweet_fb_video_full_why[128];
char sweet_fb_video_full_why[128] = "none";
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_video_full, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_video_full, 0,
    "video layers from the decoded picture (1) or from CoreAnimation's smaller copy (0)");

static void
sweet_video_link_init(void)
{
	if (fbvid_link_lock == NULL) {
		fbvid_link_lock = IOLockAlloc();
	}
}

static void
fbvid_link_free(struct fbvid_link_s *l)
{
	if (l->full != NULL) {
		sweet_surface_unhold(l->full);
		l->copy->release();
	}
	bzero(l, sizeof(*l));
}

void
sweet_video_unlink(SweetSurface *copy)
{
#if XNU_TARGET_OS_OSX
	__atomic_add_fetch(&sweet_fbdp_scaled, 1, __ATOMIC_RELEASE);    /* relish106: the scaler is about to write a picture */
#endif
	if (fbvid_link_lock == NULL || !fbvid_link_any) {
		return;
	}
	IOLockLock(fbvid_link_lock);
	for (unsigned i = 0; i < FBVID_LINKS; i++) {
		if (fbvid_links[i].copy == copy) {
			fbvid_link_free(&fbvid_links[i]);
		}
	}
	IOLockUnlock(fbvid_link_lock);
}

void
sweet_video_link(SweetSurface *full, const struct sweet_video_rect *from, SweetSurface *copy, const struct sweet_video_rect *to)
{
	if (fbvid_link_lock == NULL || full == NULL || copy == NULL || !from->w || !from->h || !to->w || !to->h) {
		return;
	}
	IOLockLock(fbvid_link_lock);
	unsigned k = 0;
	for (unsigned i = 0; i < FBVID_LINKS; i++) {
		if (fbvid_links[i].copy == copy) {
			k = i;
			break;
		}
		if (fbvid_links[i].seq < fbvid_links[k].seq) {  /* a free one is 0 */
			k = i;
		}
	}
	fbvid_link_free(&fbvid_links[k]);
	sweet_surface_hold(full);
	copy->retain();
	fbvid_links[k].full = full;
	fbvid_links[k].copy = copy;
	fbvid_links[k].from = *from;
	fbvid_links[k].to = *to;
	fbvid_links[k].seq = ++fbvid_link_seq;
	fbvid_links[k].at = mach_absolute_time();
	fbvid_link_any = true;
	sweet_fb_video_nlink++;
	IOLockUnlock(fbvid_link_lock);
}

SweetSurface *
sweet_video_turn_buffer(uint32_t w, uint32_t h, uint32_t pixelFormat)
{
	SweetSurface *r = NULL;
	if (fbvid_link_lock == NULL) {
		return NULL;
	}
	IOLockLock(fbvid_link_lock);
	int spare = -1;
	for (int i = 0; i < FBVID_TURNED && r == NULL; i++) {
		SweetSurface *q = fbvid_turned[i];
		if (q != NULL && sweet_surface_in_use(q)) {
			continue;
		}
		if (q != NULL && q->width == w && q->height == h && q->pixelFormat == pixelFormat) {
			r = q;
		} else if (spare < 0 || (q == NULL && fbvid_turned[spare] != NULL)) {
			spare = i;
		}
	}
	if (r == NULL && spare >= 0 && (r = sweet_surface_create_yuv(w, h, pixelFormat)) != NULL) {
		OSSafeReleaseNULL(fbvid_turned[spare]);
		fbvid_turned[spare] = r;
	}
	if (r != NULL) {
		sweet_surface_hold(r);
		fbvid_turned_at = mach_absolute_time();
		fbvid_link_any = true;
	} else {
		sweet_fb_video_noturn++;
	}
	IOLockUnlock(fbvid_link_lock);
	return r;
}

/* the picture behind copy (held) and its rectangles; the links made before it are over */
static SweetSurface *
fbvid_link_find(SweetSurface *copy, struct sweet_video_rect *from, struct sweet_video_rect *to)
{
	SweetSurface *r = NULL;
	if (fbvid_link_lock == NULL || !sweet_fb_video_full) {
		return NULL;
	}
	IOLockLock(fbvid_link_lock);
	for (unsigned i = 0; i < FBVID_LINKS && r == NULL; i++) {
		struct fbvid_link_s *l = &fbvid_links[i];
		if (l->copy != copy) {
			continue;
		}
		r = l->full;
		sweet_surface_hold(r);
		*from = l->from;
		*to = l->to;
		l->at = mach_absolute_time();
		for (unsigned k = 0; k < FBVID_LINKS; k++) {
			if (fbvid_links[k].full != NULL && fbvid_links[k].seq < l->seq) {
				fbvid_link_free(&fbvid_links[k]);
			}
		}
	}
	IOLockUnlock(fbvid_link_lock);
	return r;
}

/* every vsync, under fPresentLock: links nobody shows, and the turned pictures 3 s after the last one was made */
static void
fbvid_links_idle(uint64_t now)
{
	if (!fbvid_link_any || fbvid_link_lock == NULL || !IOLockTryLock(fbvid_link_lock)) {
		return;
	}
	bool any = false;
	uint64_t ns = 0;
	for (unsigned i = 0; i < FBVID_LINKS; i++) {
		struct fbvid_link_s *l = &fbvid_links[i];
		if (l->full == NULL) {
			continue;
		}
		absolutetime_to_nanoseconds(now > l->at ? now - l->at : 0, &ns);
		if (ns > 500000000ull && l->full != fbvid_cur.s && l->full != fbvid_next.s) {   /* a paused video keeps its own */
			fbvid_link_free(l);
		} else {
			any = true;
		}
	}
	absolutetime_to_nanoseconds(now > fbvid_turned_at ? now - fbvid_turned_at : 0, &ns);
	for (unsigned i = 0; i < FBVID_TURNED; i++) {
		if (fbvid_turned[i] == NULL) {
			continue;
		}
		if (ns > 3000000000ull && !sweet_surface_in_use(fbvid_turned[i])) {
			OSSafeReleaseNULL(fbvid_turned[i]);
		} else {
			any = true;
		}
	}
	fbvid_link_any = any;
	IOLockUnlock(fbvid_link_lock);
}

static inline uint32_t
fbflip_rd(uint32_t off)
{
	return sweet_fbflip.mdp[off / 4];
}

static inline void
fbflip_wr(uint32_t off, uint32_t v)
{
	sweet_fbflip.mdp[off / 4] = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * 2026-11-17 hardware scaling. Every frame was stretched from CoreAnimation's logical 828x1792 to the 1440x3120 panel by
 * the GPU blit (18 MB written a frame) and the display then read 18 MB a refresh. Each VIG pipe has a QSEED3 scaler
 * (scanprobe 11-17: version 0x1004 at VIG + 0xa00, off, steps 1.0, preload x4 y3). Now the two page-flip buffers hold
 * the logical frame (pitch rounded to 64 bytes), the GPU copies 1:1 and each pipe scales its half: VIG0 source columns
 * [0, W/2) -> LM0's 720, VIG1 [W/2, W) -> LM1's 720 (828/1440 * 720 = 414 exactly: the halves meet without a phase
 * offset). Bilinear (filter 3, alpha 1, no coefficient tables), steps in 1/2^21 (Linux dpu_plane.c, dpu_hw_util.c
 * dpu_hw_setup_scaler3; separate INIT_* registers as the version is not 0x1002). The pipes are switched over on the
 * first flip after setup (fbflip_program), together with the first logical frame. A panic restores the 1:1 setup on
 * buffer 0 for the panic screen (sweet_console_panic_hook, serial_console.c). Boot-arg sweetfbhwscale=0: off.
 * 2026-12-27 (relish96): odd widths too (1125, 1179): the halves meet in the middle of a source column, so both pipes read
 * that column: `half` is rounded up, the right pipe starts at W/2 rounded down with half a column as its first phase.
 */
#define FBSCALE_QSEED3          0xa00u          /* VIG + 0xa00 */
#define FBSCALE_SRC_SIZE        0x000u
#define FBSCALE_SRC_XY          0x008u
#define FBSCALE_OUT_SIZE        0x00cu
#define FBSCALE_REQ_C0          0x108u          /* SSPP_SW_PIX_EXT_C0_REQ_PIXELS; C1C2 +0x10, C3 +0x20 */

static struct {
	bool on;                        /* the buffers hold logical frames (the next flip switches the pipes over) */
	bool programmed;                /* the pipes scale */
	uint32_t lw, lh, half, pitch, outw, outh, version;
	uint32_t save_size[2], save_xy[2], save_stride[2], save_req[2][3], save_op[2];
} sweet_fbscale;

bool
sweet_video_link_wanted(uint32_t w, uint32_t h)
{
	const uint32_t lw = sweet_fbscale.lw, lh = sweet_fbscale.lh;
	return sweet_fb_video_hw && sweet_fb_video_full && fbvid_link_lock != NULL && w >= 64 && h >= 64 &&
	       w <= 2560 && h <= 2560 && !(w == lw && h == lh) && !(w == lh && h == lw);
}

static void
fbscale_program_pipes(void)
{
	static const uint32_t vig[2] = { FBFLIP_VIG0, FBFLIP_VIG1 };
	const uint32_t size = (sweet_fbscale.lh << 16) | sweet_fbscale.half;
	const uint32_t step_h = (uint32_t)(((uint64_t)sweet_fbscale.lw << 20) / sweet_fbscale.outw);    /* W/2 over 720 */
	const uint32_t step_v = (uint32_t)(((uint64_t)sweet_fbscale.lh << 21) / sweet_fbscale.outh);
	for (unsigned p = 0; p < 2; p++) {
		const uint32_t v = vig[p], q = vig[p] + FBSCALE_QSEED3;
		fbflip_wr(v + FBSCALE_SRC_SIZE, size);
		fbflip_wr(v + FBSCALE_SRC_XY, p * (sweet_fbscale.lw / 2));
		const uint32_t phase_h = p != 0 && (sweet_fbscale.lw & 1) ? 1u << 20 : 0;
		fbflip_wr(v + FBFLIP_YSTRIDE0, sweet_fbscale.pitch);
		for (unsigned c = 0; c < 3; c++) {
			fbflip_wr(v + FBSCALE_REQ_C0 + 0x10 * c, size);
		}
		fbflip_wr(q + 0x90, phase_h);           /* PHASE_INIT_Y_H, _Y_V, _UV_H, _UV_V */
		fbflip_wr(q + 0x94, 0);
		fbflip_wr(q + 0x98, phase_h);
		fbflip_wr(q + 0x9c, 0);
		fbflip_wr(q + 0x10, step_h);            /* PHASE_STEP_Y_H */
		fbflip_wr(q + 0x14, step_v);            /* PHASE_STEP_Y_V */
		fbflip_wr(q + 0x18, step_h);            /* PHASE_STEP_UV_H */
		fbflip_wr(q + 0x1c, step_v);            /* PHASE_STEP_UV_V */
		fbflip_wr(q + 0x20, 0x03040304u);       /* PRELOAD: x 4, y 3 (QSEED3) */
		fbflip_wr(q + 0x40, size);              /* SRC_SIZE_Y_RGB_A */
		fbflip_wr(q + 0x44, size);              /* SRC_SIZE_UV */
		fbflip_wr(q + 0x48, (sweet_fbscale.outh << 16) | sweet_fbscale.outw);   /* DST_SIZE */
		/* OP_MODE last: enable, Y/RGB bilinear (3 << 16), not DX (bit 14), alpha (bit 10) bilinear (1 << 29), blend (31) */
		fbflip_wr(q + 0x04, 1u | (3u << 16) | (1u << 14) | (1u << 10) | (1u << 29) | (1u << 31));
	}
	sweet_fbscale.programmed = true;
}

/* sweet_console_panic_hook: the panic screen is drawn 1:1 into buffer 0: the pipes back to how ABL set them */
extern "C" void (*sweet_console_panic_hook)(void);
static void
fbscale_panic_restore(void)
{
	static const uint32_t vig[2] = { FBFLIP_VIG0, FBFLIP_VIG1 };
	if (!sweet_fbflip.ok || sweet_fbflip.mdp == NULL || sweet_mdss_resting) {     /* resting: no clocks, and the panel sleeps */
		return;
	}
	sweet_mdpvid_panic();
	for (unsigned p = 0; p < 2; p++) {
		const uint32_t v = vig[p];
		fbflip_wr(v + FBSCALE_QSEED3 + 0x04, sweet_fbscale.save_op[p]);
		fbflip_wr(v + FBSCALE_SRC_SIZE, sweet_fbscale.save_size[p]);
		fbflip_wr(v + FBSCALE_SRC_XY, sweet_fbscale.save_xy[p]);
		fbflip_wr(v + FBFLIP_YSTRIDE0, sweet_fbscale.save_stride[p]);
		for (unsigned c = 0; c < 3; c++) {
			fbflip_wr(v + FBSCALE_REQ_C0 + 0x10 * c, sweet_fbscale.save_req[p][c]);
		}
		fbflip_wr(v + FBFLIP_SRC0_ADDR, (uint32_t)sweet_fbflip.pa[0]);
	}
	fbflip_wr(FBFLIP_CTL0_FLUSH, FBFLIP_FLUSH_BITS);
	sweet_fbscale.on = sweet_fbscale.programmed = false;
	sweet_fbflip.front = 0;
}

/*
 * relish51: tap to picture. Each finger down (a key's pop-up) and up (its letter) is timed until CoreAnimation's next
 * swap and until the next page flip is given to the panel (which shows it at its next refresh). kern.sweet_touch_lag:
 * median / 90% / worst, then the last 64. The first frame after a tap is taken as its answer: something else moving
 * on the screen (a video, a scroll) makes the numbers look better than they are, and a flip still on its way from the
 * frame before can count (at most a frame early). Times from the driver's reading: the touch IC and the 4 ms poll come on
 * top.
 */
#define TLAG_N 64
static struct { uint64_t t, swap, flip; uint32_t x, y; bool up; } tlag[TLAG_N];
static uint32_t tlag_count;

extern "C" void sweet_touch_lag(int up, int x, int y);
extern "C" void
sweet_touch_lag(int up, int x, int y)
{
	uint32_t n = tlag_count, i = n % TLAG_N;        /* one writer: the touch thread */
	tlag[i].t = 0;
	__asm__ volatile ("dmb ish" ::: "memory");
	tlag[i].swap = tlag[i].flip = 0;
	tlag[i].x = (uint32_t)x;
	tlag[i].y = (uint32_t)y;
	tlag[i].up = up != 0;
	__asm__ volatile ("dmb ish" ::: "memory");
	tlag[i].t = mach_absolute_time();
	__atomic_store_n(&tlag_count, n + 1, __ATOMIC_RELEASE);
}

static void
tlag_mark(bool flip)
{
	uint32_t c = __atomic_load_n(&tlag_count, __ATOMIC_ACQUIRE);
	uint64_t now = mach_absolute_time();
	for (uint32_t k = 0; k < 8 && k < c; k++) {     /* the newest few: older ones have their answer */
		uint32_t i = (c - 1 - k) % TLAG_N;
		if (tlag[i].t == 0) {
			continue;
		}
		if (!flip && tlag[i].swap == 0) {
			tlag[i].swap = now;
		} else if (flip && tlag[i].swap != 0 && tlag[i].flip == 0) {
			tlag[i].flip = now;
		}
	}
}

static uint32_t
tlag_us(uint64_t from, uint64_t to)
{
	uint64_t ns = 0;
	if (from == 0 || to <= from) {
		return 0;
	}
	absolutetime_to_nanoseconds(to - from, &ns);
	return ns / 1000 > 0xffffffffull ? 0xffffffffu : (uint32_t)(ns / 1000);
}

static int
sysctl_sweet_touch_lag SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	const size_t cap = 8192;
	char *b = (char *)IOMallocZeroData(cap);
	if (b == NULL) {
		return ENOMEM;
	}
	uint32_t c = __atomic_load_n(&tlag_count, __ATOMIC_ACQUIRE), have = c < TLAG_N ? c : TLAG_N;
	size_t n = (size_t)snprintf(b, cap, "%u finger downs and ups since boot, the last %u:\n", c, have);
	for (unsigned up = 0; up < 2; up++) {
		uint32_t v[2][TLAG_N], m[2] = { 0, 0 };
		for (uint32_t k = 0; k < have; k++) {
			uint32_t i = (c - 1 - k) % TLAG_N;
			if ((unsigned)tlag[i].up != up) {
				continue;
			}
			for (unsigned w = 0; w < 2; w++) {
				uint32_t us = tlag_us(tlag[i].t, w ? tlag[i].flip : tlag[i].swap), j;
				if (us == 0) {
					continue;
				}
				for (j = m[w]++; j > 0 && v[w][j - 1] > us; j--) {
					v[w][j] = v[w][j - 1];
				}
				v[w][j] = us;
			}
		}
		for (unsigned w = 0; w < 2 && n < cap - 200; w++) {
			if (m[w] != 0) {
				n += (size_t)snprintf(b + n, cap - n, "finger %s -> %s: median %u.%u ms, 90%% %u.%u ms, worst %u.%u ms (%u)\n",
				    up ? "up" : "down", w ? "panel flip" : "next frame", v[w][m[w] / 2] / 1000, v[w][m[w] / 2] / 100 % 10,
				    v[w][m[w] * 9 / 10] / 1000, v[w][m[w] * 9 / 10] / 100 % 10, v[w][m[w] - 1] / 1000,
				    v[w][m[w] - 1] / 100 % 10, m[w]);
			}
		}
	}
	for (uint32_t k = have; k > 0 && n < cap - 120; k--) {
		uint32_t i = (c - k) % TLAG_N, a = tlag_us(tlag[i].t, tlag[i].swap), f = tlag_us(tlag[i].t, tlag[i].flip);
		n += (size_t)snprintf(b + n, cap - n, "%s %u,%u: frame %u.%u ms, flip %u.%u ms\n", tlag[i].up ? "up  " : "down",
		    tlag[i].x, tlag[i].y, a / 1000, a / 100 % 10, f / 1000, f / 100 % 10);
	}
	int error = SYSCTL_OUT(req, b, strlen(b) + 1);
	IOFreeData(b, cap);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_touch_lag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_touch_lag, "A", "finger down / up to the next frame and to the panel flip (relish51)");

static void
fbflip_program(unsigned b)
{
	if (sweet_fbscale.on && !sweet_fbscale.programmed) {
		fbscale_program_pipes();        /* flushed together with the first logical frame's address below */
	}
	fbflip_wr(FBFLIP_VIG0 + FBFLIP_SRC0_ADDR, (uint32_t)sweet_fbflip.pa[b]);
	fbflip_wr(FBFLIP_VIG1 + FBFLIP_SRC0_ADDR, (uint32_t)sweet_fbflip.pa[b]);
	/* relish56: the video layer that goes with this frame, or none, in the same flush */
	sweet_fbflip.mask = FBFLIP_FLUSH_BITS | sweet_mdpvid_stage(fbvid_next.s != NULL ? &fbvid_next.v : NULL, fbvid_next.ui);
	fbflip_wr(FBFLIP_CTL0_FLUSH, sweet_fbflip.mask);
	fbvid_drop(&fbvid_build);
	fbvid_drop(&fbvid_prev);
	fbvid_prev = fbvid_cur;
	fbvid_cur = fbvid_next;
	bzero(&fbvid_next, sizeof(fbvid_next));
	if (fbvid_prev.s != NULL && fbvid_cur.s == NULL) {
		fbvid_off_at = mach_absolute_time();
	}
	sweet_fbflip.old = sweet_fbflip.front;
	sweet_fbflip.front = b;
	sweet_fbflip.latching = true;
	sweet_fbflip.flips++;
	tlag_mark(true);
	sweet_play_flip(mach_absolute_time());  /* relish112: the frames of played swipes (bsd/dev/sweet_touch.c) */
}

/* Advance: program a flip whose blit has finished, notice a flip taken. True when nothing is outstanding. */
static bool
fbflip_settled(void)
{
	if (!sweet_fbflip.ok) {
		return true;
	}
	/* relish111: the flip before first; with a third buffer a copy may be waiting behind it */
	if (sweet_fbflip.latching) {
		if (fbflip_rd(FBFLIP_CTL0_FLUSH) & sweet_fbflip.mask) {
			return false;
		}
		sweet_fbflip.latching = false;
		fbvid_drop(&fbvid_prev);                /* the display has left it */
	}
	if (sweet_fbflip.pending != 0) {
		if (sweet_gpu_wait_fence_ns(sweet_fbflip.pending_fence, 0) != 0) {
			return false;
		}
		fbflip_program(sweet_fbflip.pending - 1);
		sweet_fbflip.pending = 0;
		return false;
	}
	return true;
}

/* relish111: not settled, but a buffer is free: only the flip itself is outstanding. Not with a video layer (its surfaces go flip by flip). */
static bool
fbflip_room(void)
{
	return sweet_fbflip.third && sweet_fbflip.pending == 0 && fbvid_cur.s == NULL && fbvid_prev.s == NULL && fbvid_next.s == NULL;
}

/* the buffer for the next frame's copy (settled, or fbflip_room) */
static unsigned
fbflip_free(void)
{
	const unsigned n = sweet_fbflip.third ? 3 : 2;
	for (unsigned b = 0; b < n; b++) {
		if (b != sweet_fbflip.front && !(sweet_fbflip.latching && b == sweet_fbflip.old)) {
			return b;
		}
	}
	return sweet_fbflip.front == 0 ? 1 : 0;
}

/* settled only: the one of the first two (those the CPU can write) that is not shown */
static unsigned
fbflip_cpu_free(void)
{
	return sweet_fbflip.front == 0 ? 1 : 0;
}

/* relish56: no video layer for 2 s: the display's clock back down, the mapped surfaces let go */
static void
fbvid_idle(uint64_t now)
{
	if (fbvid_off_at == 0 || fbvid_cur.s != NULL || fbvid_next.s != NULL || sweet_fbflip.latching) {
		return;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(now - fbvid_off_at, &ns);
	if (now < fbvid_off_at || ns < 2000000000ull) {
		return;
	}
	fbvid_off_at = 0;
	fbvid_drop(&fbvid_build);
	for (unsigned i = 0; i < SWEET_MDPVID_SLOTS; i++) {
		OSSafeReleaseNULL(fbvid_slot[i].s);
	}
	(void)sweet_mdp_clock(0);
}

/*
 * Up to ms milliseconds for the last flip to be programmed and taken (polling: a nonzero fence timeout would count as a
 * hang). Called before a blit into the other buffer: the swap waits for the previous frame to reach the panel, as a
 * double-buffered swap does, instead of leaving it to the next vsync tick (which halved the frame rate).
 */
static bool
fbflip_wait(unsigned ms)
{
	for (unsigned i = 0; i < ms; i++) {
		if (fbflip_settled()) {
			return true;
		}
		IOSleep(1);
	}
	return fbflip_settled();
}

/*
 * 2026-11-17 (dashes back with the scheduler change): the CPU fallback (frames the GPU present cannot take: video
 * layers, a translucent top layer, more than two layers) flipped back to buffer 0 and then wrote the frame into the
 * buffer being scanned out: the original dash bug, now frequent. Instead it composes the whole frame into the buffer
 * the pipes do not read and flips to it, like the GPU present. Returns that buffer's index and CPU address once
 * every earlier flip has been taken (up to 20 ms), else false (the caller falls back to the old way).
 */
static bool
fbflip_cpu_back(unsigned *b, uintptr_t *dst)
{
	if (!sweet_fbflip.ok || sweet_fbflip.cpu[0] == 0 || sweet_fbflip.cpu[1] == 0 || !fbflip_wait(20)) {
		return false;
	}
	*b = fbflip_cpu_free();
	*dst = sweet_fbflip.cpu[*b];
	return true;
}

/* Before the CPU writes the panel (it writes the first buffer): everything settled, the pipes back on buffer 0. */
static void
fbflip_for_cpu(void)
{
	if (!sweet_fbflip.ok) {
		return;
	}
	for (int i = 0; i < 100 && !fbflip_settled(); i++) {
		IODelay(1000);
	}
	if (sweet_fbflip.pending != 0 || sweet_fbflip.latching) {
		sweet_fbflip.slow++;
		sweet_fbflip.pending = 0;
		fbvid_drop(&fbvid_next);
	}
	if (sweet_fbflip.front != 0 || fbvid_cur.s != NULL) {
		fbflip_program(0);
		for (int i = 0; i < 50 && (fbflip_rd(FBFLIP_CTL0_FLUSH) & sweet_fbflip.mask); i++) {
			IODelay(1000);
		}
		sweet_fbflip.latching = false;
		fbvid_drop(&fbvid_prev);
		sweet_fbflip.cpu_back++;
	}
}

static void fbflip_setup(uint64_t panel_pa, uint32_t row_bytes, uint64_t panel_bytes, uintptr_t panel_cpu, uint32_t panel_w,
    uint32_t panel_h, uint32_t logical_w, uint32_t logical_h);

static void
sweet_fb_scanout_sample(AppleCLCD *fb, uint64_t tick)
{
	if (!sweet_fb_scanout_diag || tick % 60 != 0 || fb->fPixels == 0 ||
	    fb->fWidth == 0 || fb->fHeight < 16 || fb->fRowBytes < fb->fWidth * 4) {
		return;
	}
	volatile const uint32_t *base = (volatile const uint32_t *)fb->fPixels;
	static const uint32_t bandPermille[5] = { 80, 250, 500, 750, 920 };
	for (unsigned band = 0; band < 5; band++) {
		uint32_t y0 = (uint32_t)((uint64_t)(fb->fHeight - 4) * bandPermille[band] / 1000);
		uint64_t hash = 1469598103934665603ull;
		uint64_t light = 0;
		uint32_t nonblack = 0;
		for (uint32_t y = y0; y < y0 + 4; y++) {
			volatile const uint32_t *row = base + (uint64_t)y * fb->fRowBytes / 4;
			for (uint32_t x = 0; x < fb->fWidth; x++) {
				uint32_t px = row[x];
				uint32_t rgb = ((px >> 16) & 0xff) + ((px >> 8) & 0xff) + (px & 0xff);
				hash = (hash ^ px) * 1099511628211ull;
				light += rgb;
				if (rgb > 24) nonblack++;
			}
		}
		IOLog("SWEET FB: scanout tick %llu band %u y=%u hash=%016llx nonblack=%u/%u mean=%llu\n",
		    tick, band, y0, hash, nonblack, fb->fWidth * 4, light / ((uint64_t)fb->fWidth * 4 * 3));
	}
}

/*
 * 2026-11-17 async flip: every 0.5 ms while a flip is outstanding. Programs it once the blit's fence has passed, notices
 * when the display took it, and then shows the frame that came in meanwhile (the latest swap, fDirty), as the swap
 * itself would have. Runs on the work loop, like vsyncFired.
 */
#if XNU_TARGET_OS_OSX
static bool fbpan_wants(AppleCLCD *fb);
static bool fbcpu_wants(AppleCLCD *fb);
static void fbpan_home(void);
#endif

void
AppleCLCD::flipFired(OSObject *owner, IOTimerEventSource *sender)
{
	AppleCLCD *fb = (AppleCLCD *)owner;
	if (!sweet_fbflip.ok || fb->fPresentLock == NULL) {
		return;
	}
	if (!IOLockTryLock(fb->fPresentLock)) {
		sender->setTimeoutUS(500);
		return;
	}
	const bool settled = fbflip_settled();
	const bool room = settled || fbflip_room();
	IOLockUnlock(fb->fPresentLock);
	if (!settled) {
		sender->setTimeoutUS(500);
		if (!room) {
			return;
		}
	}
	uint8_t *rec = NULL;
	IOLockLock(fb->fLock);
	if (fb->fDirty && !fb->fPowerOff && sweet_fb_metal && !fb->heldLocked()) {
		rec = (uint8_t *)IOMallocData(SWEET_FB_SWAP_REC_SIZE);
		if (rec != NULL) {
			memcpy(rec, fb->fPending, SWEET_FB_SWAP_REC_SIZE);
		}
	}
	IOLockUnlock(fb->fLock);
	if (rec == NULL) {
		return;
	}
	int shown = 0;
	if (IOLockTryLock(fb->fPresentLock)) {
		shown = fb->presentGPU(rec);           /* re-arms this timer itself when it has to wait again */
		IOLockUnlock(fb->fPresentLock);
	} else {
		sender->setTimeoutUS(500);
	}
	if (shown > 0) {
		sweet_fb_stats.at_swap++;
		IOLockLock(fb->fLock);
		if (memcmp(fb->fPending, rec, SWEET_FB_SWAP_REC_SIZE) == 0) {
			fb->fDirty = false;
		}
		IOLockUnlock(fb->fLock);
		fb->shown(rec);
	}
	IOFreeData(rec, SWEET_FB_SWAP_REC_SIZE);
}

#if XNU_TARGET_OS_OSX
/* a frame for the cursor alone, and its process has drawn since: after three ticks the frame again, whole (fLock held) */
static void
fbdp_late_drawing(AppleCLCD *fb)
{
	const unsigned sc = !fb->fExt;
	uint32_t last = 0;
	const uint32_t submits = sweet_mtl_pid_submits(sweet_fbdp_pend.pid, &last);
	if (submits == sweet_fbdp_pend.submits && last == sweet_fbdp_pend.fence) {
		sweet_fbdp_desk.late = 0;
	} else if (++sweet_fbdp_desk.late >= 3) {
		sweet_fbdp_desk.late = 0;
		sweet_fbdp_pend.submits = submits;
		sweet_fbdp_pend.fence = fb->fPendingFence = last;
		sweet_fbdp_swapped = mach_absolute_time();
		fb->fDirty = true;
		thread_wakeup((event_t)&sweet_fbdp_worker_wake);
	}
}
#endif

#if XNU_TARGET_OS_OSX
static uint64_t sweet_fb_looks, sweet_fb_looks_new;

void
AppleCLCD::lookAgainLocked(uint64_t now)
{
	if (fAgainAt == 0 || fDirty || fPowerOff) {
		return;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(now - fAgainAt, &ns);
	if (ns >= 100000000ull) {
		fAgainAt = 0;
		fAgain = fDirty = fLayerMask != 0;
	}
}

/* the CPU has shown the frame that was pending */
void
AppleCLCD::lookedLocked(void)
{
	fAgainAt = fAgain ? 0 : mach_absolute_time();
	fAgain = false;
}

/* a picture has been composed: another one than before? Present lock held */
void
AppleCLCD::lookSum(void)
{
	uint32_t sum = 0;
	if (fCompose == NULL || fTurned) {
		return;
	}
	for (uint32_t y = 5; y < fLogicalH; y += 11) {
		const uint32_t *row = fCompose + (uint64_t)y * fLogicalW;
		for (uint32_t x = y % 37; x < fLogicalW; x += 37) {
			sum = ((sum << 5) | (sum >> 27)) ^ row[x];
		}
	}
	if (fAgain) {
		sweet_fb_looks++;
		sweet_fb_looks_new += sum != fAgainSum;
	}
	fAgainSum = sum;
}

static int
sysctl_sweet_fb_again SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[96];
	int n = snprintf(buf, sizeof(buf), "%llu second looks, %llu found another picture", sweet_fb_looks, sweet_fb_looks_new);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_again, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_again, "A",
    "SweetFramebuffer: frames copied once more after 100 ms, and how often that showed something new");
#endif

void
AppleCLCD::vsyncFired(OSObject *owner, IOTimerEventSource *sender)
{
	AppleCLCD *fb = (AppleCLCD *)owner;
	uint64_t now = mach_absolute_time();
#if XNU_TARGET_OS_OSX
	if (sweet_fb_last_timer_tick != 0) {
		uint64_t elapsed_ns = 0;
		absolutetime_to_nanoseconds(now - sweet_fb_last_timer_tick, &elapsed_ns);
		if (elapsed_ns > 100000000ull && !sweet_fb_force_timer_vsync) {
			sweet_fb_force_timer_vsync = true;
			sweet_fb_timer_fallbacks++;
			IOLog("SWEET FB: panel vsync stalled %llu ms; falling back to synthetic 60 Hz timer\n",
			    elapsed_ns / 1000000ull);
		}
	}
	sweet_fb_last_timer_tick = now;
#endif
	uint64_t count = ++fb->fVsyncCount;
	if (sweet_fbflip.ok && fb->fPresentLock != NULL && IOLockTryLock(fb->fPresentLock)) {
		(void)fbflip_settled();                 /* a finished blit's flip goes in now, taken at the next frame */
		fbvid_idle(now);
		fbvid_links_idle(now);
		IOLockUnlock(fb->fPresentLock);
	}
	sweet_fb_scanout_sample(fb, count);
	if (sweet_fb_stats.window_start == 0) {
		sweet_fb_stats.window_start = now;
	}
	/* 0155: is the GPU still on what was last submitted (anyone's)? Sampled 60 times a second */
	sweet_fb_stats.ticks++;
	{
		uint32_t last = redwood_gpu_last();
		if (last != 0 && sweet_gpu_wait_fence_ns(last, 0) != 0) {
			sweet_fb_stats.gpu_busy_ticks++;
		}
	}
	uint64_t window_ns = 0;
	absolutetime_to_nanoseconds(now - sweet_fb_stats.window_start, &window_ns);
	if (window_ns >= 5000000000ull) {
		IOLog("SWEET FB: 5s: timer ticks %u (~%u Hz), synthetic fallbacks %u\n", sweet_fb_stats.ticks,
		    (uint32_t)(sweet_fb_stats.ticks * 1000000000ull / window_ns), sweet_fb_timer_fallbacks);
		sweet_fb_timer_fallbacks = 0;
		if (sweet_fb_stats.swaps != 0) {
			uint64_t gap_us = 0;
			absolutetime_to_nanoseconds(sweet_fb_stats.max_gap, &gap_us);
			IOLog("SWEET FB: 5s: %u swaps (%u.%u/s), shown at swap %u, at vsync %u, GPU busy %u; longest gap %llu ms\n",
			    sweet_fb_stats.swaps, (uint32_t)(sweet_fb_stats.swaps * 10ull * 1000000000ull / window_ns) / 10,
			    (uint32_t)(sweet_fb_stats.swaps * 10ull * 1000000000ull / window_ns) % 10, sweet_fb_stats.at_swap,
			    sweet_fb_stats.at_vsync, sweet_fb_stats.busy, gap_us / 1000000);
			char sels[256];
			int at = 0;
			for (unsigned i = 0; i < 128 && at < (int)sizeof(sels) - 16; i++) {
				if (sweet_fb_stats.sel[i] != 0) {
					at += snprintf(sels + at, sizeof(sels) - (size_t)at, " %u:%u", i, sweet_fb_stats.sel[i]);
				}
			}
			sels[at] = 0;
			IOLog("SWEET FB: 5s: vsyncs sent %u (registered client notifications); swap gaps <17 ms %u, <34 %u, <50 %u, more %u; GPU busy at %u%% of vsyncs; selectors%s\n",
			    sweet_fb_stats.vsync_sent, sweet_fb_stats.gap17, sweet_fb_stats.gap34, sweet_fb_stats.gap50,
			    sweet_fb_stats.gap_more,
			    sweet_fb_stats.ticks ? sweet_fb_stats.gpu_busy_ticks * 100 / sweet_fb_stats.ticks : 0, sels);
			IOLog("SWEET FB: 5s: sync %u; no new GPU work at swap %u (late %u); forced unfinished %u; re-swapped pending surface %u; "
			    "CPU-copied Metal frames %u (skip setup %u, layers %u, none %u, surface %u, bounds %u, slot %u); SwapWait %u (timed out %u)\n",
			    sweet_fb_sync, sweet_fb_stats.nowork, sweet_fb_stats.late, sweet_fb_stats.forced, sweet_fb_stats.reswap,
			    sweet_fb_stats.cpu_metal, sweet_fb_stats.gpu_skip[0], sweet_fb_stats.gpu_skip[1], sweet_fb_stats.gpu_skip[2],
			    sweet_fb_stats.gpu_skip[3], sweet_fb_stats.gpu_skip[4], sweet_fb_stats.gpu_skip[5], sweet_fb_stats.swapwait,
			    sweet_fb_stats.swapwait_to);
			{
				uint64_t blocked_us = 0;
				absolutetime_to_nanoseconds(sweet_fb_stats.sw_blocked, &blocked_us);
				blocked_us /= 1000;
				IOLog("SWEET FB: 5s: SwapWait mode %d: on the newest swap %u, the previous %u, older %u, not waited %u; "
				    "blocked %llu ms in all (%llu us a call)\n", sweet_fb_swapwait_mode, sweet_fb_stats.sw_newest,
				    sweet_fb_stats.sw_previous, sweet_fb_stats.sw_older, sweet_fb_stats.sw_nowait, blocked_us / 1000,
				    sweet_fb_stats.swapwait ? blocked_us / sweet_fb_stats.swapwait : 0);
			}
			if (sweet_fb_stats.composed != 0) {
				uint64_t us = 0;
				absolutetime_to_nanoseconds(sweet_fb_stats.comp_time, &us);
				us /= 1000;
				IOLog("SWEET FB: 5s: composed %u frames (%llu us each): layers opaque %u, blended %u, skipped %u; waited for GPU blit %u\n",
				    sweet_fb_stats.composed, us / sweet_fb_stats.composed, sweet_fb_stats.comp_opaque,
				    sweet_fb_stats.comp_blend, sweet_fb_stats.comp_skipped, sweet_fb_stats.comp_gpu_wait);
			}
			if (sweet_fb_stats.cpu_compose_reason[0] || sweet_fb_stats.cpu_compose_reason[1] ||
			    sweet_fb_stats.cpu_compose_reason[2] || sweet_fb_stats.cpu_compose_reason[3]) {
				uint64_t us[4];
				for (unsigned i = 0; i < 4; i++) {
					absolutetime_to_nanoseconds(sweet_fb_stats.cpu_compose_time[i], &us[i]);
					us[i] /= 1000;
				}
				IOLog("SWEET FB: 5s: CPU compose video %u/%llu us translucent %u/%llu us layers>2 %u/%llu us other %u/%llu us\n",
				    sweet_fb_stats.cpu_compose_reason[0], us[0], sweet_fb_stats.cpu_compose_reason[1], us[1],
				    sweet_fb_stats.cpu_compose_reason[2], us[2], sweet_fb_stats.cpu_compose_reason[3], us[3]);
			}
			uint64_t moves = __atomic_exchange_n(&sweet_avoid_moves, 0, __ATOMIC_RELAXED);
			if (moves != 0) {
				IOLog("SWEET SCHED: 5s: %llu threads moved off a little core to an idle big one\n", moves);
			}
			IOLog("SWEET FB: 5s: display-time samples: game layer %u frames, %u black; other top layer %u frames, %u black\n",
			    sweet_fb_stats.seen_game, sweet_fb_stats.black_game, sweet_fb_stats.seen_other, sweet_fb_stats.black_other);
			if (sweet_fb_stats.top_clear != 0) {
				IOLog("SWEET FB: 5s: two-layer frames with a transparent top layer (lower layer alone): %u\n",
				    sweet_fb_stats.top_clear);
			}
			if (sweet_fb_stats.island != 0) {
				IOLog("SWEET FB: 5s: of those, drawn with the top layer's island box (0236): %u\n", sweet_fb_stats.island);
			}
			if (sweet_fb_stats.persisted != 0) {
				IOLog("SWEET FB: 5s: swaps that kept an earlier layer: %u\n", sweet_fb_stats.persisted);
			}
			if (sweet_fbflip.ok) {
				IOLog("SWEET FB: 5s: page flips %u (CPU-composed into the hidden buffer %u), frames that waited for a flip %u, "
				    "back to buffer 0 for the CPU %u, slow %u\n", sweet_fbflip.flips, sweet_fbflip.cpu_flip, sweet_fbflip.busy,
				    sweet_fbflip.cpu_back, sweet_fbflip.slow);
				sweet_fbflip.flips = sweet_fbflip.busy = sweet_fbflip.cpu_back = sweet_fbflip.slow = sweet_fbflip.cpu_flip = 0;
			}
			if (sweet_fb_stats.top_only != 0) {
				IOLog("SWEET FB: 5s: multi-layer frames shown on the GPU (opaque top layer, bottom layer around it): %u\n",
				    sweet_fb_stats.top_only);
			}
		}
		uint64_t keep = sweet_fb_stats.last_swap;
		bzero(&sweet_fb_stats, sizeof(sweet_fb_stats));
		sweet_fb_stats.window_start = now;
		sweet_fb_stats.last_swap = keep;
	}
	/*
	 * 0147: the refresh period after the vsync time: CoreAnimation's IOMFBServer::vsync_callback takes
	 * the next vsync as time + period, and with 0 every frame deadline was already past (ios-flame 0121:
	 * 15.8 -> 21 fps there).
	 */
	static uint64_t period;
	if (period == 0) {
		nanoseconds_to_absolutetime((uint64_t)sweet_fb_vsync_us * 1000, &period);
	}
	uint64_t values[6] = {
		(uint32_t)count, (uint32_t)(count >> 32),
		(uint32_t)now, (uint32_t)(now >> 32),
		(uint32_t)period, (uint32_t)(period >> 32),
	};

	IOLockLock(fb->fLock);
	for (unsigned int i = 0; i < fb->fClients->getCount(); i++) {
		IOMobileFramebufferUserClient *client =
		    (IOMobileFramebufferUserClient *)fb->fClients->getObject(i);
		client->notify(SWEET_FB_NOTIFY_VSYNC, values, 6);
	}
	if (fb->fPowerOff) {
		/*
		 * Black. 0132: the fade (halving every pixel on 7 vsyncs) read back the
		 * write-combined panel memory, slowly enough to be seen frame by frame.
		 * 0259: not just once: a GPU present that was already queued when the display went off (backboardd's
		 * dimmed last frame, 0150 presents at swap time) can land after the first clear and stay on the panel
		 * ("locks, dims a bit, does not go black"). So clear again on the next SWEET_FB_OFF_CLEARS vsyncs
		 * (~0.5 s), each under fPresentLock so no present runs at the same time; nothing presents while off.
		 */
		uint32_t step = fb->fFadeStep;
#if !XNU_TARGET_OS_OSX
		/*
		 * relish81: the panel keeps its last picture by itself. Once it is black for sure, the display controller stops
		 * sending it 90 times a second and this timer runs at 10 Hz. RequestPowerChange turns both on again.
		 */
		if (step >= SWEET_FB_OFF_CLEARS && sweet_fb_te != NULL && (sweet_quiet & 2)) {
			if (sweet_fb_refresh_kept == 0 && !sweet_mdss_resting) {
				uint32_t was = sweet_fb_te[SWEET_FB_TE_AUTOREFRESH / 4];
				if (was & 0x80000000u) {
					sweet_fb_refresh_kept = was;
					sweet_fb_te[SWEET_FB_TE_AUTOREFRESH / 4] = 0;
					__asm__ volatile ("dsb sy" ::: "memory");
				}
			}
			const uint32_t ticks = ++sweet_fb_off_ticks;
			IOLockUnlock(fb->fLock);
			/* relish83: both check that the display is still off, under their own locks */
			if (ticks == 10 && (sweet_quiet & 4)) {
				sweet_gpu_memory(1);
			}
			if (ticks == 20 && (sweet_quiet & 8)) {
				(void)sweet_panel(0);
			}
			if (ticks >= 30 && ticks % 50 == 30) {  /* 3 s, then every 5: work may have woken it */
				sweet_gpu_power(0);
				sweet_mdss_rest(1);     /* kern.sweet_mdss */
			}
			sender->setTimeoutUS(100000);
			return;
		}
		if (sweet_fb_refresh_kept != 0) {       /* kern.sweet_quiet changed meanwhile */
			sweet_mdss_rest(0);
			sweet_fb_te[SWEET_FB_TE_AUTOREFRESH / 4] = sweet_fb_refresh_kept;
			sweet_fb_refresh_kept = 0;
		}
#endif
#if XNU_TARGET_OS_OSX
		if (sweet_fbdp_has_panel()) {
			step = SWEET_FB_OFF_CLEARS;     /* 2026-12-14: docked, the panel's memory may be a DP buffer */
		}
#endif
		if (step < SWEET_FB_OFF_CLEARS) {
			fb->fFadeStep = step + 1;
		}
		IOLockUnlock(fb->fLock);
		if (step < SWEET_FB_OFF_CLEARS) {
			if (fb->fPresentLock != NULL) {
				IOLockLock(fb->fPresentLock);
			}
#if XNU_TARGET_OS_OSX
			fbpan_home();           /* relish107: the panel's own buffer on screen, without a cursor over it */
#endif
			fbflip_for_cpu();
			for (uint32_t y = 0; y < fb->fHeight; y++) {
				bzero((void *)(fb->fPixels + (uint64_t)y * fb->fRowBytes), (size_t)fb->fWidth * 4);
			}
			if (fb->fPresentLock != NULL) {
				IOLockUnlock(fb->fPresentLock);
			}
		}
		sender->setTimeoutUS(sweet_fb_next_tick_us());   /* 0198 */
		return;
	}
#if XNU_TARGET_OS_OSX
	fb->lookAgainLocked(now);
#endif
	bool flush = fb->fDirty && (count % fb->fFlushTicks) == 0 && !fb->heldLocked();
#if XNU_TARGET_OS_OSX
	/* relish119: docked, the panel is dark and its memory may be a DP buffer: its frames count as shown (the last one is drawn after the undocking) */
	if (flush && sweet_fbdp_has_panel()) {
		const uint32_t id = get32(fb->fPending, 0x50);
		fb->fDirty = false;
		if ((int32_t)(id - fb->fShownSwapID) > 0) {
			fb->fShownSwapID = id;
		}
		IOLockWakeup(fb->fLock, &fb->fShownSwapID, false);
		flush = false;
	}
	/* relish106: the DP present worker shows it (it may be waiting for the last flip: this thread would copy the frame by CPU meanwhile) */
	if (flush && (fbpan_wants(fb) || fbcpu_wants(fb)) && __atomic_load_n(&sweet_fbdp_worker_running[1], __ATOMIC_ACQUIRE)) {
		flush = false;
		thread_wakeup((event_t)&sweet_fbdp_worker_wake);
	}
	/*
	 * A frame for the cursor alone left the desktop as it was, because WindowServer had drawn nothing since. Drawing that reached the GPU only
	 * after that swap would stay unseen: three ticks without another swap, and the frame is shown again, whole.
	 */
	if (sweet_fbpan.active && sweet_fbdp_desks[1].moved && !fb->fDirty) {
		fbdp_late_drawing(fb);
	}
#endif
	/*
	 * 0145: with Metal (sweetmtl=2) backboardd swaps once CoreAnimation has submitted a frame, not once
	 * the GPU has drawn it (eagl.c finished every frame first): the copy below showed frames half drawn
	 * (mtl2 run 7: flicker whenever something moves). The frame waits for the GPU's last submit at its
	 * swap, the previous one staying on the panel; after 6 vsyncs it is shown anyway (a hung GPU).
	 */
	if (flush && fb->fPendingFence != 0 && sweet_gpu_wait_fence_ns(fb->fPendingFence, 0) != 0) {
		/* 0169: with sweetfbsync an unfinished frame waits up to a second (a hung GPU), not 6 vsyncs */
		if (++fb->fFenceTicks < (sweet_fb_sync ? 60u : 6u)) {
			flush = false;
		} else {
			sweet_fb_stats.forced++;
		}
	}
	uint8_t *rec = NULL;
	if (flush) {
		rec = (uint8_t *)IOMallocData(SWEET_FB_SWAP_REC_SIZE);
		if (rec != NULL) {
			memcpy(rec, fb->fPending, SWEET_FB_SWAP_REC_SIZE);
			fb->fDirty = false;
		}
	}
	IOLockUnlock(fb->fLock);
	if (rec != NULL) {
		/* 0132: what showing a frame costs (sweetfb_hz: can the CPU keep up at 60?) */
		static uint64_t shown, spent;
		uint64_t began = mach_absolute_time();
		int gpu = -1;
		if (fb->fPresentLock == NULL || IOLockTryLock(fb->fPresentLock)) {
			gpu = fb->presentGPU(rec);
			if (fb->fPresentLock != NULL) {
				IOLockUnlock(fb->fPresentLock);
			}
		}
		if (gpu < 0) {
			sweet_fb_stats.busy++;
			/* 0149: the GPU's previous blit still runs: this frame waits for the next vsync */
			IOLockLock(fb->fLock);
			fb->fDirty = true;
			IOLockUnlock(fb->fLock);
			IOFreeData(rec, SWEET_FB_SWAP_REC_SIZE);
			sender->setTimeoutUS(sweet_fb_next_tick_us());   /* 0198 */
			return;
		}
		if (gpu == 0) {
			if (sweet_fb_metal) {
				sweet_fb_stats.cpu_metal++;
			}
			unsigned back = 0;
			uintptr_t dst = 0;
			bool flipped = false;
			if (sweet_fbflip.ok && fb->fPresentLock != NULL) {
				/* the whole frame into the hidden buffer, then flip (fbflip_cpu_back) */
				IOLockLock(fb->fPresentLock);
				if (fbflip_cpu_back(&back, &dst) && fb->presentComposed(rec, dst, true)) {
					if (back == 0 && fb->fSurface != NULL && fb->fSurface->memory != NULL) {
						/* buffer 0 is the panel surface's (cached) mapping: clean it to memory first */
						fb->fSurface->memory->performOperation(kIOMemoryIncoherentIOStore, 0,
						    fb->fSurface->memory->getLength());
					}
					__asm__ volatile ("dsb sy" ::: "memory");
					fbflip_program(back);
					sweet_fbflip.cpu_flip++;
					flipped = true;
				}
				if (!flipped && !sweet_fbscale.on) {
					fbflip_for_cpu();       /* the CPU writes buffer 0: show buffer 0 */
				}
				IOLockUnlock(fb->fPresentLock);
			}
			if (!flipped && sweet_fbscale.on) {
				/* the pipes scale logical frames: a panel-sized CPU frame cannot be shown; try again next vsync */
				sweet_fb_stats.busy++;
				IOLockLock(fb->fLock);
				fb->fDirty = true;
				IOLockUnlock(fb->fLock);
				IOFreeData(rec, SWEET_FB_SWAP_REC_SIZE);
				sender->setTimeoutUS(sweet_fb_next_tick_us());
				return;
			}
			/* 2026-12-13: under the present lock (a DP frame at swap composes in fCompose too) */
#if XNU_TARGET_OS_OSX
			if (!sweet_fbdp_active()) {
				sweet_fbdp_frames[1].frames[FBDPG_TIMER]++;
			}
#endif
			if (!flipped) {
				if (fb->fPresentLock != NULL) {
					IOLockLock(fb->fPresentLock);
				}
				if (!fb->presentComposed(rec)) {        /* 0170 */
					fb->present(rec);
				}
#if XNU_TARGET_OS_OSX
				fb->lookSum();
				IOLockLock(fb->fLock);
				if (!fb->fDirty) {
					fb->lookedLocked();
				}
				IOLockUnlock(fb->fLock);
#endif
				if (fb->fPresentLock != NULL) {
					IOLockUnlock(fb->fPresentLock);
				}
			}
		}
		fb->shown(rec);                         /* 0169 */
		sweet_fb_stats.at_vsync++;
		IOFreeData(rec, SWEET_FB_SWAP_REC_SIZE);
		spent += mach_absolute_time() - began;
		if (++shown % 300 == 0) {
			uint64_t ns;
			absolutetime_to_nanoseconds(spent, &ns);
			IOLog("SWEET FB: %llu frames shown, %llu us each (last 300), every %u vsync(s)\n", shown,
			    ns / 1000 / 300, fb->fFlushTicks);
			spent = 0;
		}
	}
	sender->setTimeoutUS(sweet_fb_next_tick_us());   /* 0198 */
}

void
AppleCLCD::addClient(IOMobileFramebufferUserClient *client)
{
	IOLockLock(fLock);
	fClients->setObject(client);
	IOLockUnlock(fLock);
}

void
AppleCLCD::removeClient(IOMobileFramebufferUserClient *client)
{
	IOLockLock(fLock);
	unsigned int i = fClients->getNextIndexOfObject(client, 0);
	if (i != (unsigned int)-1) {
		fClients->removeObject(i);
	}
	IOLockUnlock(fLock);
}

static uint32_t sweet_fb_swaps_logged;
static uint64_t sweet_fb_swap_count;

/* 0169: this swap (and every earlier one) is on the panel, or queued on the GPU behind its own drawing */
void
AppleCLCD::shown(const uint8_t *rec)
{
	uint32_t id = get32(rec, 0x50);
	IOLockLock(fLock);
	if ((int32_t)(id - fShownSwapID) > 0) {
		fShownSwapID = id;
	}
	IOLockWakeup(fLock, &fShownSwapID, false);
	IOLockUnlock(fLock);
}

/* 0169: does layer surface id appear among rec's enabled layers? */
static bool
sweet_fb_rec_has_surface(const uint8_t *rec, uint32_t id)
{
	uint32_t mask = get32(rec, 0x104);
	for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
		if ((mask & (1u << l)) && get32(rec, 0x54 + 4 * l) == id) {
			return true;
		}
	}
	return false;
}

/* Copy each enabled layer's surface into the panel memory (no scaling). */
/*
 * A swap only records the frame: copying 10 MB into the panel on every
 * swap (backboardd presents at 60 Hz) took the whole CPU. The vsync timer
 * shows the latest frame every fFlushTicks ticks (boot-arg sweetfb_hz,
 * default 10 Hz).
 */
static void
put32(uint8_t *p, uint32_t off, uint32_t v)
{
	memcpy(p + off, &v, 4);
}

static uint32_t sweet_fb_persist_logged;

#if XNU_TARGET_OS_OSX
/*
 * 2026-12-14: the DP present worker (sweet_fb_dp_at_swap). relish18 composed and flipped in the swapping thread itself:
 * WindowServer then waited there for its frame's GPU work, the 3.4 ms compose and the flip of the frame before (13 ms
 * a swap), and its frames came every 45-50 ms instead of 24. Now swap() only wakes this kernel thread, which takes the
 * newest pending frame, waits for its GPU work (at most 50 ms), composes and flips; SwapWait waits for that, not for
 * a timer tick.
 * relish106: the desktop is copied by the GPU (fbdp_gpu_frame), behind its own drawing on the ring, the cursor has a pipe of its own, and this
 * thread waits for the copy. The present lock is held from the frame's choice to its flip: a mode change or an undock, which take it
 * too, find no copy running.
 */
static int sweet_fbdp_worker_started[2];

static unsigned fbdp_gpu_frame(AppleCLCD *fb, const uint8_t *rec);
static bool fbpan_begin(AppleCLCD *fb);
static void fbpan_cpu(AppleCLCD *fb, const uint8_t *rec);

/* the last flip taken, the cursor's too (or 50 ms gone): only then are the hidden buffers off the screen. Asleep between looks. */
static void
fbdp_wait_taken(unsigned sc)
{
	if (sc == 1) {
		volatile uint32_t *pan = sweet_fbdpc.mdp;
		uint64_t end = 0;
		clock_interval_to_deadline(100, NSEC_PER_MSEC, &end);
		while (sweet_fbpan.active && (pan[(FBPAN_CTL0 + 0x18) / 4] & sweet_fbpan.pending) && mach_absolute_time() < end) {
			uint64_t until = 0;
			clock_interval_to_deadline(200, NSEC_PER_USEC, &until);
			assert_wait_deadline((event_t)&sweet_fbdp_worker_started[sc], THREAD_UNINT, until);
			thread_block(THREAD_CONTINUE_NULL);
		}
		return;
	}
	volatile uint32_t *mdp = sweet_fbdp.mdp;
	uint64_t end = 0;
	clock_interval_to_deadline(50, NSEC_PER_MSEC, &end);
	bool waited = false;
	const uint32_t cursor = sweet_fbdpc.pending;
	while (mdp != NULL && sweet_fbdp_on && (mdp[FBDP_CTL1_FLUSH / 4] & (1u << 11 | cursor)) && mach_absolute_time() < end) {
		uint64_t until = 0;
		clock_interval_to_deadline(200, NSEC_PER_USEC, &until);
		assert_wait_deadline((event_t)&sweet_fbdp_worker_started[sc], THREAD_UNINT, until);
		thread_block(THREAD_CONTINUE_NULL);
		waited = true;
	}
	if (waited) {
		sweet_fbdp.waits++;
	}
	if (mdp != NULL && sweet_fbdp_on && cursor != 0) {
		const uint32_t left = mdp[FBDP_CTL1_FLUSH / 4];
		if ((left & (1u << 11 | cursor)) == 0) {
			sweet_fbdpc.pending = 0;
		} else if ((left & (1u << 11)) == 0) {
			sweet_fbdpc.broken = true;      /* the desktop's was taken, the cursor's was not: blended from now on, until the next dock */
			sweet_fbdpc.pending = 0;
		}
	}
}

static void
sweet_fbdp_worker(void *arg, wait_result_t wr __unused)
{
	AppleCLCD *const fb = (AppleCLCD *)arg;         /* relish130: its screen, for good */
	const unsigned sc = !fb->fExt;
	unsigned unfinished = 0;
	uint8_t *rec = (uint8_t *)IOMallocData(SWEET_FB_SWAP_REC_SIZE);
	if (rec == NULL) {
		IOLog("SWEET FB: DP present worker: no memory; frames at the timer only\n");
		__atomic_store_n(&sweet_fbdp_worker_started[sc], 0, __ATOMIC_RELAXED);
		return;
	}
	IOLog("SWEET FB: present worker running (%s)\n", sc ? "panel" : "monitor");
	__atomic_store_n(&sweet_fbdp_worker_running[sc], 1, __ATOMIC_RELEASE);
	for (;;) {
		IOLockLock(fb->fLock);
		bool have = fb->fDirty && !fb->fPowerOff && (fb->fExt ? sweet_fbdp_on != 0 : fbpan_wants(fb) || fbcpu_wants(fb));
		if (!have) {
			assert_wait((event_t)&sweet_fbdp_worker_wake, THREAD_UNINT);
		}
		IOLockUnlock(fb->fLock);
		if (!have) {
			thread_block(THREAD_CONTINUE_NULL);
			continue;
		}
		/* relish106: first the flip before this one, then the newest frame there is by now */
		fbdp_wait_taken(sc);
		uint32_t fence = 0;
		uint64_t swapped = 0;
		IOLockLock(fb->fPresentLock);
		IOLockLock(fb->fLock);
		have = fb->fDirty && !fb->fPowerOff && (fb->fExt ? sweet_fbdp_on != 0 : fbpan_wants(fb) || fbcpu_wants(fb));
		if (have) {
			memcpy(rec, fb->fPending, SWEET_FB_SWAP_REC_SIZE);
			fence = fb->fPendingFence;
			swapped = sweet_fbdp_swapped;
			sweet_fbdp_taken = sweet_fbdp_pend;
			fb->fDirty = false;
		}
		IOLockUnlock(fb->fLock);
		if (have) {
			const uint64_t flips = sweet_fbdp.flips;
			const bool panel = sc == 1;
			const unsigned why = panel && (!fbpan_wants(fb) || !fbpan_begin(fb)) ? (unsigned)FBDPG_OFF : fbdp_gpu_frame(fb, rec);
			if (why != FBDPG_SHOWN && why != FBDPG_MOVED) {
				sweet_mark("by the CPU: why, fence", why, fence);
				/*
				 * relish124: a frame that is not drawn yet is not copied (after 50 ms it was: half a picture on the monitor); the last one
				 * stays, a second at most. The locks are let go in between, and a newer frame is taken instead when there is one.
				 */
				if (fence != 0 && sweet_gpu_wait_fence_ns(fence, 50000000ull) != 0) {
					if (++unfinished < 20) {
						IOLockLock(fb->fLock);
						fb->fDirty = true;
						IOLockUnlock(fb->fLock);
						IOLockUnlock(fb->fPresentLock);
						continue;
					}
					sweet_fb_stats.forced++;
				}
				unfinished = 0;
				if (panel) {
					fbpan_cpu(fb, rec);
				} else if (!fb->presentComposed(rec)) {
					fb->present(rec);
				}
				if (!panel || !sweet_fbpan.active) {
					fb->lookSum();
					IOLockLock(fb->fLock);
					if (!fb->fDirty) {
						fb->lookedLocked();
					}
					IOLockUnlock(fb->fLock);
				}
			}
			if (panel || sweet_fbdp.flips != flips || why == FBDPG_MOVED) {
				const unsigned c = why == FBDPG_SHOWN ? 0 : why == FBDPG_MOVED ? 2 : 1;
				uint64_t ns = 0;
				absolutetime_to_nanoseconds(mach_absolute_time() - swapped, &ns);
				sweet_fbdp_frames[panel].frames[why]++;
				sweet_fbdp_frames[panel].n[c]++;
				sweet_fbdp_frames[panel].ns[c] += ns;
				if (ns > sweet_fbdp_frames[panel].max_ns[c]) {
					sweet_fbdp_frames[panel].max_ns[c] = ns;
				}
			}
		}
		IOLockUnlock(fb->fPresentLock);
		if (have) {
			sweet_fb_stats.at_swap++;
			fb->shown(rec);
		}
	}
}
#endif

/* relish109: is the pending frame still waiting for its promised work? 100 ms at most, then it goes on screen anyway. fLock held. */
bool
AppleCLCD::heldLocked(void)
{
	if (!fHeld) {
		return false;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - fHeldAt, &ns);
	if (ns < 100000000ull) {
		return true;
	}
	fHeld = false;
	sweet_fbp.forced++;
	return false;
}

/* The driver has put promised work on the ring: the frame held for it, if there is one, is shown now, on this thread (the driver's). */
void
AppleCLCD::frameKept(void)
{
	uint8_t rec[SWEET_FB_SWAP_REC_SIZE];
	uint32_t fence = 0;
	IOLockLock(fLock);
	if (!fHeld || !fDirty || !sweet_frame_is_kept(fTicket)) {
		IOLockUnlock(fLock);
		return;
	}
	fHeld = false;
	const uint32_t submits = sweet_mtl_pid_submits(proc_selfpid(), &fence);
	if (submits != 0) {
		fSwapSubmits = submits;
	}
	if (fence != 0) {
		fPendingFence = fence;
	}
	fFenceTicks = 0;
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - fHeldAt, &ns);
	sweet_fbp.ns += ns;
	if (ns > sweet_fbp.max_ns) {
		sweet_fbp.max_ns = ns;
	}
	memcpy(rec, fPending, sizeof(rec));
	IOLockUnlock(fLock);
	presentAtSwap(rec);
}

void
sweet_fb_frame_kept(void)
{
	AppleCLCD *fb = gSweetCLCD;
	if (fb != NULL) {
		fb->frameKept();
	}
#if XNU_TARGET_OS_OSX
	if (gSweetMon != NULL && gSweetMon->fPlugged) {
		gSweetMon->frameKept();
	}
#endif
}

/* One of the surfaces swapped in the last second: what is drawn into it is seen through a swap only. */
bool
sweet_fb_frame_surface(uint32_t id)
{
	sweet_fbp.asked++;
	if (!sweet_fb_promise || !sweet_fb_metal || !sweet_fb_sync || id == 0) {
		return false;
	}
	const uint64_t now = mach_absolute_time();
	for (unsigned i = 0; i < 16; i++) {
		if (sweet_fbp_shown[i].id == id) {
			uint64_t ns = 0;
			absolutetime_to_nanoseconds(now - sweet_fbp_shown[i].at, &ns);
			if (ns < 1000000000ull) {
				sweet_fbp.granted++;
				return true;
			}
		}
	}
	return false;
}

static void
fbp_note_shown(const uint8_t *rec)
{
	const uint32_t mask = get32(rec, 0x104);
	const uint64_t now = mach_absolute_time();
	for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
		const uint32_t id = get32(rec, 0x54 + 4 * l);
		if (!(mask & (1u << l)) || id == 0) {
			continue;
		}
		unsigned i = 0;
		while (i < 16 && sweet_fbp_shown[i].id != id) {
			i++;
		}
		if (i == 16) {
			i = sweet_fbp_next++ % 16;
			sweet_fbp_shown[i].id = 0;
		}
		sweet_fbp_shown[i].at = now;
		sweet_fbp_shown[i].id = id;
	}
}

/*
 * 0150: the GPU present right away. The blit goes on the ring behind the frame's own drawing, which
 * CoreAnimation submitted before this swap, so the GPU orders them and nothing waits here; the vsync
 * timer waited for the next tick and then for the fence (0145), and a frame whose GPU work missed a
 * tick waited a whole one more: 30 fps with backboardd and SpringBoard both idle 2/3 of the time
 * (mtl2 run 12, tsample). The panel refreshes on its own clock anyway. A busy blit slot (or another
 * present under way) leaves the frame to the vsync timer, as before.
 */
void
AppleCLCD::presentAtSwap(const uint8_t *rec)
{
	if (sweet_fb_metal && sweet_fb_present_at_swap && !fPowerOff && fPresentLock != NULL && IOLockTryLock(fPresentLock)) {
		/* relish109: two threads come here (the swapping one, the driver's): never an older frame after a newer one */
		IOLockLock(fLock);
		const bool newest = fDirty && !fHeld && memcmp(fPending, rec, SWEET_FB_SWAP_REC_SIZE) == 0;
		IOLockUnlock(fLock);
		int shown = newest ? presentGPU(rec) : 0;
		IOLockUnlock(fPresentLock);
		if (shown > 0) {
			sweet_fb_stats.at_swap++;
			IOLockLock(fLock);
			if (memcmp(fPending, rec, SWEET_FB_SWAP_REC_SIZE) == 0) {
				fDirty = false;
			}
			IOLockUnlock(fLock);
			this->shown(rec);               /* 0169 */
		}
	}
}

void
AppleCLCD::swap(const uint8_t *rec_in)
{
	#if XNU_TARGET_OS_OSX
	const unsigned sc = !fExt;
#endif
#if XNU_TARGET_OS_OSX
	/* The macOS GUI owns this service; stop the video console on its first submitted frame, before vsync presentation. */
	pauseConsole();
#endif
	/*
	 * 0184: the layers this swap does not set keep what earlier swaps gave them (surface, rects, transform, the
	 * opaque flag byte); rec+0x108 (cleared by kern_SwapSetLayer) is taken as "turn this layer off".
	 */
	uint8_t merged[SWEET_FB_SWAP_REC_SIZE];
	const uint8_t *rec = rec_in;
	if (sweet_fb_persist) {
		memcpy(merged, rec_in, sizeof(merged));
		uint32_t set = get32(rec_in, 0x104), clear = get32(rec_in, 0x108), mask = set, kept = 0;
		IOLockLock(fLock);
		for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
			uint32_t bit = 1u << l;
			if ((set & bit) || (clear & bit) || !(fLayerMask & bit)) {
				continue;
			}
			memcpy(merged + 0x54 + 4 * l, fLayers + 0x54 + 4 * l, 4);
			memcpy(merged + 0x64 + 16 * l, fLayers + 0x64 + 16 * l, 16);
			memcpy(merged + 0xc4 + 16 * l, fLayers + 0xc4 + 16 * l, 16);
			memcpy(merged + 0x114 + 4 * l, fLayers + 0x114 + 4 * l, 4);
			merged[0x467 + l] = fLayers[0x467 + l];
			mask |= bit;
			kept |= bit;
		}
		put32(merged, 0x104, mask);
		memcpy(fLayers, merged, sizeof(merged));
		fLayerMask = 0;
		for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
			if ((mask & (1u << l)) && get32(merged, 0x54 + 4 * l) != 0) {
				fLayerMask |= 1u << l;
			}
		}
		uint32_t on = fLayerMask;
		IOLockUnlock(fLock);
		if (kept) {
			sweet_fb_stats.persisted++;
		}
		if ((kept || clear) && sweet_fb_persist_logged < 30) {
			sweet_fb_persist_logged++;
			IOLog("SWEET FB: swap %u sets %#x, off %#x, kept %#x -> layers on %#x (surfaces %u %u %u %u)\n",
			    get32(rec_in, 0x50), set, clear, kept, on, get32(merged, 0x54), get32(merged, 0x58), get32(merged, 0x5c),
			    get32(merged, 0x60));
		}
		rec = merged;
	}
	/*
	 * 0169: which GPU job ends this frame's drawing. The global last job (0145) is anyone's: a game's frames
	 * kept CPU copies of backboardd's frames waiting. And CoreAnimation may swap before its Metal command
	 * buffer reached the ring (metal2vulkan submits on its own thread): no job of the swapping process since its
	 * previous swap then means the frame's drawing is still on its way, and a blit queued now would run before
	 * it. Wait for it briefly (sweetfbsync); count it either way.
	 */
	uint32_t fence = redwood_gpu_last();
#if XNU_TARGET_OS_OSX
	if (fExt) {
		/* a desktop of another size than we think (QuartzCore's own idea of the preferred mode's): that one, whole. Video letterboxed by itself is not at 0,0 */
		const uint32_t base = sweet_fb_high_on_top ? 0 : 1;
		for (uint32_t k = 0; k < 2; k++) {
			const uint32_t l = k ? 1 - base : base;
			const uint8_t *b = rec + 0xc4 + 16 * l;
			const uint32_t bw = get32(b, 8), bh = get32(b, 12);
			if (!(get32(rec, 0x104) & (1u << l)) || get32(rec, 0x54 + 4 * l) == 0 || get32(b, 0) != 0 || get32(b, 4) != 0) {
				continue;
			}
			if ((bw != fLogicalW || bh != fLogicalH) && bw >= 640 && bh >= 400 && bw <= 8192 && bh <= 4096) {
				applyDisplayMode(bw, bh);
				sweet_hid_set_screen(0, bw, bh);
			}
			break;
		}
	}
	/* relish106: the same desktop surface again, docked: a frame for the cursor has no drawing to wait for (late drawing: the vsync timer looks) */
	struct sweet_fbdp_work work = { 0, 0, 0 };
	bool still = false;
	if ((fExt ? sweet_fbdp_on != 0 : sweet_fbpan.active) && sweet_fbdp_desk.valid) {
		const uint32_t low = sweet_fb_high_on_top ? 0 : 1;
		IOLockLock(fLock);
		still = get32(rec, 0x54 + 4 * low) != 0 && get32(rec, 0x54 + 4 * low) == get32(fPending, 0x54 + 4 * low);
		IOLockUnlock(fLock);
	}
#endif
	const uint32_t ticket = sweet_fb_metal ? sweet_frame_open(proc_selfpid()) : 0;
	if (ticket == 0) {
		sweet_fbp.in_time++;
	}
	if (sweet_fb_metal && ticket == 0) {    /* (with one: frameKept looks for the frame's last job once it is there) */
		int pid = proc_selfpid();
		uint32_t pidFence = 0;
		uint32_t submits = sweet_mtl_pid_submits(pid, &pidFence);
		if (submits != 0) {
			if (submits == fSwapSubmits) {
				sweet_fb_stats.nowork++;
#if XNU_TARGET_OS_OSX
				if (sweet_fb_sync && !still) {
#else
				if (sweet_fb_sync) {
#endif
					uint64_t deadline = 0;
					clock_interval_to_deadline(4, NSEC_PER_MSEC, &deadline);
					while (submits == fSwapSubmits && mach_absolute_time() < deadline) {
						IODelay(100);
						submits = sweet_mtl_pid_submits(pid, &pidFence);
					}
					if (submits != fSwapSubmits) {
						sweet_fb_stats.late++;
					}
				}
			}
			fSwapSubmits = submits;
#if XNU_TARGET_OS_OSX
			work.pid = pid;
			work.submits = submits;
			work.fence = pidFence;
#endif
			if (sweet_fb_sync && pidFence != 0) {
				fence = pidFence;
			}
		}
	}
	IOLockLock(fLock);
	if (fDirty) {
		/* the frame still waiting names a surface CoreAnimation now swaps again: it drew into it meanwhile */
		uint32_t mask = get32(fPending, 0x104);
		for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
			uint32_t id = get32(fPending, 0x54 + 4 * l);
			if ((mask & (1u << l)) && id != 0 && sweet_fb_rec_has_surface(rec, id)) {
				sweet_fb_stats.reswap++;
				break;
			}
		}
	}
	memcpy(fPending, rec, SWEET_FB_SWAP_REC_SIZE);
	fDirty = true;
	fAgain = false;                         /* relish124: a new frame, not the second look at the last */
#if XNU_TARGET_OS_OSX
	sweet_fbdp_swapped = mach_absolute_time();
	sweet_fbdp_pend = work;
	sweet_fbdp_desk.late = 0;
#endif
	fPendingFence = fence;
	fFenceTicks = 0;
	fHeld = ticket != 0;
	fTicket = ticket;
	fHeldAt = mach_absolute_time();
	if (ticket != 0) {
		sweet_fbp.held++;
	}
	fbp_note_shown(rec);
	IOLockUnlock(fLock);
	if ((++sweet_fb_swap_count % 1000) == 0) {
		IOLog("SWEET FB: %llu swaps\n", sweet_fb_swap_count);
	}
	uint64_t now = mach_absolute_time();
	if (sweet_fb_stats.last_swap != 0 && now - sweet_fb_stats.last_swap > sweet_fb_stats.max_gap) {
		sweet_fb_stats.max_gap = now - sweet_fb_stats.last_swap;
	}
	if (sweet_fb_stats.last_swap != 0) {
		uint64_t gap_ns = 0;
		absolutetime_to_nanoseconds(now - sweet_fb_stats.last_swap, &gap_ns);
		if (gap_ns < 17000000ull) {
			sweet_fb_stats.gap17++;
		} else if (gap_ns < 34000000ull) {
			sweet_fb_stats.gap34++;
		} else if (gap_ns < 50000000ull) {
			sweet_fb_stats.gap50++;
		} else {
			sweet_fb_stats.gap_more++;
		}
	}
	sweet_fb_stats.last_swap = now;
	sweet_fb_stats.swaps++;
	tlag_mark(false);
	sweet_hitch_swap(now);          /* relish58: was this frame late, and why (bsd/dev/sweet_hitch.c) */
	sweet_cpufreq_frame();          /* 2026-12-07: keep the touch boost while touch-driven frames come (sweet_cpufreq.c) */
	if (ticket == 0) {
		presentAtSwap(rec);
	} else {
		frameKept();            /* it may have been kept since we looked */
	}
#if XNU_TARGET_OS_OSX
	/* DP frames at swap: the present worker (sweet_fbdp_worker above) takes it; this thread goes on at once */
	if ((fExt ? sweet_fbdp_on != 0 : fbpan_wants(this) || fbcpu_wants(this)) && !fPowerOff && fPresentLock != NULL) {
		int zero = 0;
		if (__atomic_compare_exchange_n(&sweet_fbdp_worker_started[sc], &zero, 1, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
			thread_t t = THREAD_NULL;
			if (kernel_thread_start(sweet_fbdp_worker, this, &t) == KERN_SUCCESS) {
				thread_deallocate(t);
			} else {
				IOLog("SWEET FB: DP present worker did not start; frames at the timer only\n");
			}
		}
		thread_wakeup((event_t)&sweet_fbdp_worker_wake);
	}
#endif
}

/*
 * One layer, logical rect (dx,dy,w,h) <- surface rect (sx,sy), drawn on a
 * panel bigger than the logical display: every panel pixel takes the
 * logical pixel it falls in (nearest neighbour). Pixels go directly
 * from the (cached) surface into the panel, so the
 * write-combined panel memory is never read back.
 */
bool
AppleCLCD::presentScaled(SweetSurface *s, int32_t sx, int32_t sy, int32_t dx, int32_t dy,
    int32_t w, int32_t h)
{
	uintptr_t src = s->kernelAddress();
	uint32_t bpe = s->bytesPerElement ? s->bytesPerElement : 4;

	if (src == 0 || bpe != 4 || s->elementWidth != 1 || s->elementHeight != 1 ||
	    s->memory == NULL || sx < 0 || sy < 0) {
		return false;
	}
	if (w <= 0 || h <= 0) {
		w = (int32_t)s->width;
		h = (int32_t)s->height;
	}
	/* clip in logical space: to the surface and to the logical display */
	if (w > (int32_t)s->width - sx) {
		w = (int32_t)s->width - sx;
	}
	if (h > (int32_t)s->height - sy) {
		h = (int32_t)s->height - sy;
	}
	if (w > (int32_t)fLogicalW - dx) {
		w = (int32_t)fLogicalW - dx;
	}
	if (h > (int32_t)fLogicalH - dy) {
		h = (int32_t)fLogicalH - dy;
	}
	if (w <= 0 || h <= 0) {
		return false;
	}
	uint64_t last = (uint64_t)s->offset + (uint64_t)(sy + h - 1) * sweet_fb_bpr(s) +
	    (uint64_t)(sx + w) * 4;
	if (last > s->memory->getLength()) {
		return false;
	}
	/* panel range covered: first panel pixel whose logical coord >= d,
	 * up to the first whose logical coord >= d + w */
	uint32_t px0 = (uint32_t)(((uint64_t)dx * fWidth + fLogicalW - 1) / fLogicalW);
	uint32_t px1 = (uint32_t)(((uint64_t)(dx + w) * fWidth + fLogicalW - 1) / fLogicalW);
	uint32_t py0 = (uint32_t)(((uint64_t)dy * fHeight + fLogicalH - 1) / fLogicalH);
	uint32_t py1 = (uint32_t)(((uint64_t)(dy + h) * fHeight + fLogicalH - 1) / fLogicalH);
	if (px1 > fWidth) {
		px1 = fWidth;
	}
	if (py1 > fHeight) {
		py1 = fHeight;
	}
	const uintptr_t base = src + s->offset + (uint64_t)sx * 4;
	for (uint32_t py = py0; py < py1; py++) {
		uint32_t ly = (uint32_t)(((uint64_t)py * fLogicalH) / fHeight);
		const uint32_t *srow = (const uint32_t *)(base + (uint64_t)(sy + (int32_t)ly - dy) * sweet_fb_bpr(s));
		uint32_t *drow = (uint32_t *)(fPixels + (uint64_t)py * fRowBytes);
		for (uint32_t px = px0; px < px1; px++) {
			drow[px] = srow[fColMap[px] - (uint32_t)dx];
		}
	}
	return true;
}

/*
 * 0149: the present on the GPU's 2D engine (CP_BLIT, BLIT_OP_SCALE: bilinear scale of CoreAnimation's
 * 1125x2436 surface onto the 1440x3120 panel), queued behind the frame's own drawing on the same ring.
 * The CPU copy (present/presentScaled) took 21 ms a frame (mtl2 run 9: cache flush of 11 MB, nearest-
 * neighbour scale, 18 MB into write-combined panel memory), more than a 60 Hz vsync. Register values:
 * ios-flame's a6_blit_ib (NWylynko/ios-flame, MIT: turnip's r2d path for vkCmdBlitImage captured on the
 * same A640), field layouts in Mesa's a6xx.xml. Only for one enabled BGRA layer with 64-byte rows while
 * Metal draws (sweetmtl=2); anything else takes the CPU path. Boot-arg sweetfbgpu=0 keeps the CPU path.
 *
 * GPU VA: one 256 MB window of 0144's: +0 the command buffers and scratch (64 KB of the pool),
 * +16 MB the panel memory, +64 MB four 16 MB slots for CoreAnimation's surfaces (it rotates three).
 */
#define FBGPU_IB_BYTES          0x4000u
#define FBGPU_PANEL_OFF         0x1000000ull
#define FBGPU_SLOT_OFF          0x4000000ull
#define FBGPU_THIRD_OFF         0xc000000ull    /* relish111: the third panel buffer, behind the slots */
#define FBGPU_SLOT_BYTES        0x1000000ull
#define FBGPU_SLOTS             8       /* 0172: was 4; two layers of three surfaces each rotate */

static struct {
	bool tried, ok;
	uint64_t win;
	uint32_t *ib[2];                /* CPU view (write-combined) */
	uint32_t fence[2];
	unsigned next;
	struct { uint32_t id; uint64_t pa0, len; } slot[FBGPU_SLOTS];
	unsigned victim;
	uint64_t *pages;                /* FBGPU_SLOT_BYTES / 4K */
} sweet_fbgpu;

static uint32_t
fbgpu_parity(uint32_t v)
{
	return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^
	    (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static uint32_t
fbgpu_pkt4(uint32_t reg, uint32_t cnt)
{
	return 0x40000000u | cnt | (fbgpu_parity(cnt) << 7) | ((reg & 0x3ffffu) << 8) | (fbgpu_parity(reg) << 27);
}

static uint32_t
fbgpu_pkt7(uint32_t op, uint32_t cnt)
{
	return 0x70000000u | cnt | (fbgpu_parity(cnt) << 15) | ((op & 0x7fu) << 16) | (fbgpu_parity(op) << 23);
}

/* Map n bytes of physically contiguous memory at iova */
static bool
fbgpu_map_contig(uint64_t iova, uint64_t pa, uint64_t bytes)
{
	for (uint64_t off = 0; off < bytes;) {
		uint32_t n = 0;
		uint64_t start = off;
		for (; n < FBGPU_SLOT_BYTES / 4096 && off < bytes; n++, off += 4096) {
			sweet_fbgpu.pages[n] = pa + off;
		}
		if (sweet_gpu_map_at(iova + start, sweet_fbgpu.pages, n)) {
			return false;
		}
	}
	return true;
}

/* Once: the window, the command buffers, the panel mapping */
static bool
fbgpu_setup(uint64_t panel_pa, uint64_t panel_bytes)
{
	if (sweet_fbgpu.tried) {
		return sweet_fbgpu.ok;
	}
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetfbgpu", &on, sizeof(on));
	if (!on || !redwood_gpu_ready()) {
		if (!on) {
			sweet_fbgpu.tried = true;
		}
		return false;
	}
	sweet_fbgpu.tried = true;
	uint64_t pa = 0;
	sweet_fbgpu.pages = IONew(uint64_t, FBGPU_SLOT_BYTES / 4096);
	IOMemoryDescriptor *md = NULL;
	IOMemoryMap *map = NULL;
	if (sweet_fbgpu.pages == NULL || panel_bytes > FBGPU_SLOT_OFF - FBGPU_PANEL_OFF ||
	    sweet_gpu_window_alloc(0x10000000ull, &sweet_fbgpu.win) || sweet_gpu_pool_alloc(0x10000, &pa) ||
	    (md = IOMemoryDescriptor::withPhysicalAddress(pa, 0x10000, kIODirectionInOut)) == NULL ||
	    (map = md->map(kIOMapWriteCombineCache)) == NULL ||
	    !fbgpu_map_contig(sweet_fbgpu.win, pa, 0x10000) ||
	    !fbgpu_map_contig(sweet_fbgpu.win + FBGPU_PANEL_OFF, panel_pa, round_page_64(panel_bytes))) {
		IOLog("SWEET FB: GPU present unavailable: the CPU copies frames\n");
		return false;
	}
	uint8_t *cpu = (uint8_t *)map->getVirtualAddress();
	bzero(cpu, 0x10000);
	sweet_fbgpu.ib[0] = (uint32_t *)cpu;
	sweet_fbgpu.ib[1] = (uint32_t *)(cpu + FBGPU_IB_BYTES);
	sweet_fbgpu.ok = true;
	IOLog("SWEET FB: GPU present: window %#llx, panel at +%#llx (%llu KB)\n", sweet_fbgpu.win, FBGPU_PANEL_OFF,
	    panel_bytes >> 10);
	return true;            /* md and map stay for good */
}

static void
fbflip_setup(uint64_t panel_pa, uint32_t row_bytes, uint64_t panel_bytes, uintptr_t panel_cpu, uint32_t panel_w,
    uint32_t panel_h, uint32_t logical_w, uint32_t logical_h)
{
	if (sweet_fbflip.tried) {
		return;
	}
	sweet_fbflip.tried = true;
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetfbflip", &on, sizeof(on));
	if (!on) {
		IOLog("SWEET FB: page flip off (sweetfbflip=0): one panel buffer\n");
		return;
	}
	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(FBFLIP_MDP_PA, FBFLIP_MDP_BYTES, kIODirectionInOut);
	IOMemoryMap *map = md != NULL ? md->map(kIOMapInhibitCache) : NULL;
	if (map == NULL) {
		IOLog("SWEET FB: page flip: display controller not mapped\n");
		OSSafeReleaseNULL(md);
		return;
	}
	sweet_fbflip.mdp = (volatile uint32_t *)map->getVirtualAddress();
	uint32_t ver = fbflip_rd(0), l0 = fbflip_rd(FBFLIP_CTL0_LAYER0), l1 = fbflip_rd(FBFLIP_CTL0_LAYER1);
	uint32_t a0 = fbflip_rd(FBFLIP_VIG0 + FBFLIP_SRC0_ADDR), a1 = fbflip_rd(FBFLIP_VIG1 + FBFLIP_SRC0_ADDR);
	uint32_t s0 = fbflip_rd(FBFLIP_VIG0 + FBFLIP_YSTRIDE0), s1 = fbflip_rd(FBFLIP_VIG1 + FBFLIP_YSTRIDE0);
	if ((ver >> 28) != 5 || l0 != 0x01000005u || l1 != 0x01000028u || a0 != (uint32_t)panel_pa ||
	    a1 != (uint32_t)panel_pa || panel_pa >> 32 || s0 != row_bytes || s1 != row_bytes ||
	    round_page_64(panel_bytes) > FBFLIP_SECOND ||
	    FBGPU_PANEL_OFF + FBFLIP_SECOND + round_page_64(panel_bytes) > FBGPU_SLOT_OFF) {
		IOLog("SWEET FB: page flip: display not as probed (MDSS %08x, LAYER %08x %08x, SRC0 %08x %08x, stride %u %u): "
		    "one panel buffer\n", ver, l0, l1, a0, a1, s0, s1);
		return;         /* the map stays: harmless */
	}
	uint64_t second = panel_pa + FBFLIP_SECOND;
	IOMemoryDescriptor *smd = IOMemoryDescriptor::withPhysicalAddress(second, round_page_64(panel_bytes), kIODirectionInOut);
	IOMemoryMap *smap = smd != NULL ? smd->map(kIOMapWriteCombineCache) : NULL;
	if (smap == NULL || !fbgpu_map_contig(sweet_fbgpu.win + FBGPU_PANEL_OFF + FBFLIP_SECOND, second, round_page_64(panel_bytes))) {
		IOLog("SWEET FB: page flip: second buffer at %#llx not mapped: one panel buffer\n", second);
		OSSafeReleaseNULL(smap);
		OSSafeReleaseNULL(smd);
		return;
	}
	/* the second buffer starts as a copy of what is shown, for any part a later frame does not cover */
	memcpy((void *)smap->getVirtualAddress(), (const void *)panel_cpu, (size_t)panel_bytes);
	__asm__ volatile ("dsb sy" ::: "memory");
	sweet_fbflip.pa[0] = panel_pa;
	sweet_fbflip.pa[1] = second;
	sweet_fbflip.cpu[0] = panel_cpu;
	sweet_fbflip.cpu[1] = smap->getVirtualAddress();
	sweet_fbflip.front = 0;
	/* relish111: 18 MB of the GPU's own memory below 4 GB: the display's addresses are 32 bits, and it reaches all of that */
	uint64_t third = 0;
	const uint64_t bytes = round_page_64(panel_bytes);
	if (sweet_gpu_pool_alloc_below(bytes, 0x100000, 0x100000000ull, &third) == 0) {
		IOMemoryDescriptor *tmd = IOMemoryDescriptor::withPhysicalAddress(third, bytes, kIODirectionInOut);
		IOMemoryMap *tmap = tmd != NULL ? tmd->map(kIOMapWriteCombineCache) : NULL;
		if (third >= 0x80000000ull && tmap != NULL && fbgpu_map_contig(sweet_fbgpu.win + FBGPU_THIRD_OFF, third, bytes)) {
			bzero((void *)tmap->getVirtualAddress(), (size_t)bytes);
			__asm__ volatile ("dsb sy" ::: "memory");
			sweet_fbflip.pa[2] = third;
			sweet_fbflip.third = true;
		}
		OSSafeReleaseNULL(tmap);
		OSSafeReleaseNULL(tmd);         /* (not mapped: the memory stays taken, it happens once a boot) */
	}
	sweet_fbflip.ok = true;
	IOLog("SWEET FB: page flip on: buffers %#llx, %#llx and %#llx (%llu KB; the last 0: none), pipes VIG0/VIG1, CTL0 flush %#x\n",
	    panel_pa, second, sweet_fbflip.pa[2], panel_bytes >> 10, FBFLIP_FLUSH_BITS);

	/* hardware scaling (fbscale_program_pipes): only on the layout scanprobe saw */
	uint32_t hw = 1;
	(void)PE_parse_boot_argn("sweetfbhwscale", &hw, sizeof(hw));
	const uint32_t half = (logical_w + 1) / 2, outw = panel_w / 2, pitch = (logical_w * 4 + 63) & ~63u;
	const uint32_t ver0 = fbflip_rd(FBFLIP_VIG0 + FBSCALE_QSEED3), ver1 = fbflip_rd(FBFLIP_VIG1 + FBSCALE_QSEED3);
	const uint32_t panel_half = (panel_h << 16) | outw;
	if (!hw || (panel_w & 1) || logical_w >= panel_w || logical_h >= panel_h ||
	    (uint64_t)pitch * logical_h > FBFLIP_SECOND || ver0 != ver1 || (ver0 >> 12) != 1 || ver0 == 0x1002 ||
	    fbflip_rd(FBFLIP_VIG0 + FBSCALE_SRC_SIZE) != panel_half || fbflip_rd(FBFLIP_VIG1 + FBSCALE_SRC_SIZE) != panel_half ||
	    fbflip_rd(FBFLIP_VIG0 + FBSCALE_SRC_XY) != 0 || fbflip_rd(FBFLIP_VIG1 + FBSCALE_SRC_XY) != outw ||
	    fbflip_rd(FBFLIP_VIG0 + FBSCALE_OUT_SIZE) != panel_half || fbflip_rd(FBFLIP_VIG1 + FBSCALE_OUT_SIZE) != panel_half ||
	    (fbflip_rd(FBFLIP_VIG0 + FBSCALE_QSEED3 + 0x04) & 1) || (fbflip_rd(FBFLIP_VIG1 + FBSCALE_QSEED3 + 0x04) & 1)) {
		IOLog("SWEET FB: hardware scaling off (sweetfbhwscale=%u, QSEED3 %08x %08x, logical %ux%u, panel %ux%u): GPU scaling\n",
		    hw, ver0, ver1, logical_w, logical_h, panel_w, panel_h);
		return;
	}
	static const uint32_t vig[2] = { FBFLIP_VIG0, FBFLIP_VIG1 };
	for (unsigned p = 0; p < 2; p++) {
		sweet_fbscale.save_size[p] = fbflip_rd(vig[p] + FBSCALE_SRC_SIZE);
		sweet_fbscale.save_xy[p] = fbflip_rd(vig[p] + FBSCALE_SRC_XY);
		sweet_fbscale.save_stride[p] = fbflip_rd(vig[p] + FBFLIP_YSTRIDE0);
		sweet_fbscale.save_op[p] = fbflip_rd(vig[p] + FBSCALE_QSEED3 + 0x04);
		for (unsigned c = 0; c < 3; c++) {
			sweet_fbscale.save_req[p][c] = fbflip_rd(vig[p] + FBSCALE_REQ_C0 + 0x10 * c);
		}
	}
	sweet_fbscale.lw = logical_w;
	sweet_fbscale.lh = logical_h;
	sweet_fbscale.half = half;
	sweet_fbscale.pitch = pitch;
	sweet_fbscale.outw = outw;
	sweet_fbscale.outh = panel_h;
	sweet_fbscale.version = ver0;
	sweet_console_panic_hook = fbscale_panic_restore;
	__asm__ volatile ("dmb sy" ::: "memory");
	sweet_fbscale.on = true;
	IOLog("SWEET FB: hardware scaling on: %ux%u frames (pitch %u) scaled by the VIG pipes' QSEED3 (v%04x) to 2 x %ux%u\n",
	    logical_w, logical_h, pitch, ver0, outw, panel_h);
}

/*
 * The slot holding this surface (mapped now if it is new): the GPU VA of its byte 0, or 0. A slot is
 * remapped only while no blit of ours is queued (busy: *busy, the frame waits a vsync).
 */
static uint64_t
fbgpu_surface_va(SweetSurface *s, bool *busy, int avoid, int *slot)
{
	IOByteCount seg = 0;
	uint64_t len = round_page_64(s->memory->getLength());
	uint64_t pa0 = s->memory->getPhysicalSegment(0, &seg, kIOMemoryMapperNone);
	if (pa0 == 0 || len > FBGPU_SLOT_BYTES) {
		return 0;
	}
	for (unsigned i = 0; i < FBGPU_SLOTS; i++) {
		if (sweet_fbgpu.slot[i].id == s->id && sweet_fbgpu.slot[i].pa0 == pa0 && sweet_fbgpu.slot[i].len == len) {
			*slot = (int)i;
			return sweet_fbgpu.win + FBGPU_SLOT_OFF + i * FBGPU_SLOT_BYTES;
		}
	}
	for (unsigned k = 0; k < 2; k++) {
		if (sweet_fbgpu.fence[k] != 0 && sweet_gpu_wait_fence_ns(sweet_fbgpu.fence[k], 0) != 0) {
			*busy = true;
			return 0;
		}
	}
	unsigned i = sweet_fbgpu.victim++ % FBGPU_SLOTS;
	if ((int)i == avoid) {
		i = sweet_fbgpu.victim++ % FBGPU_SLOTS;  /* 0172: not the slot this frame's other layer is in */
	}
	uint32_t n = 0;
	for (uint64_t off = 0; off < len; off += 4096, n++) {
		addr64_t pa = s->memory->getPhysicalSegment(off, &seg, kIOMemoryMapperNone);
		if (pa == 0 || (pa & 4095)) {
			return 0;
		}
		sweet_fbgpu.pages[n] = pa;
	}
	uint64_t va = sweet_fbgpu.win + FBGPU_SLOT_OFF + i * FBGPU_SLOT_BYTES;
	sweet_fbgpu.slot[i].id = 0;
	if (sweet_gpu_map_at(va, sweet_fbgpu.pages, n)) {
		return 0;
	}
	sweet_fbgpu.slot[i].id = s->id;
	sweet_fbgpu.slot[i].pa0 = pa0;
	sweet_fbgpu.slot[i].len = len;
	*slot = (int)i;
	return va;
}

/* The A640 state turnip writes before any work (tu6_init_hw), as ios-flame captured it */
static const uint32_t fbgpu_init[][2] = {
	{ 0x9804, 0x1f }, { 0x9805, 1 }, { 0xa0f8, 1 }, { 0xb600, 0x8000 }, { 0x8600, 0 },
	{ 0xae03, 0x420 }, { 0xae00, 0 }, { 0xbe04, 0 }, { 0x9600, 0x2000000 }, { 0x0e12, 1 },
	{ 0x8e01, 1 }, { 0x8e04, 0x4100000 }, { 0xae04, 0 }, { 0xae0f, 0x3f }, { 0xb605, 0x44 },
	{ 0xbe00, 0x80 }, { 0xbe01, 0 }, { 0xab20, 0 }, { 0xb182, 0 }, { 0xbb11, 0 }, { 0xa9a8, 0 },
	{ 0xab00, 5 }, { 0xa009, 3 }, { 0x8811, 0x10 }, { 0x8110, 0 }, { 0x8818, 0 }, { 0x8819, 0 },
	{ 0x881a, 0 }, { 0x881b, 0 }, { 0x881c, 0 }, { 0x881d, 0 }, { 0x881e, 0 }, { 0x88f0, 0 },
	{ 0x9236, 0 }, { 0x9300, 0 }, { 0x9306, 1 }, { 0xb183, 0 }, { 0x80af, 0 }, { 0x8099, 0 },
	{ 0x980a, 0 }, { 0x9210, 0 }, { 0x9211, 0 }, { 0x9602, 0 }, { 0x9e72, 0 }, { 0xb309, 0xa2 },
	{ 0xb986, 0xfc }, { 0xa007, 0 }, { 0x8864, 0 }, { 0xb800, 0x102 },
	{ 0x8e07, 0x10000000 },         /* RB_CCU_CNTL: sysmem, full CCU */
};

#if XNU_TARGET_OS_OSX
/*
 * relish106: a docked frame copied by the GPU. The CPU copied every DP frame twice (into fCompose, then into the hidden DP buffer): 3.4 ms at
 * 1920x1080, and a frame at 120 Hz has 8.3 ms for more than twice the pixels. One layer that fills the desktop needs neither.
 * The panel's blit (above, presentGPU) with a window of its own: 3840x1080 is 16.6 MB, which leaves nothing for what a surface has behind its
 * rows in the panel's 16 MB slots; and the DP buffers come and go with the mode.
 * 256 MB: +0 the commands (64 KB of the pool), +32 MB the two DP buffers, +96 MB five slots of 32 MB for WindowServer's surfaces.
 * Everything here runs under the present lock, one blit at a time.
 */
#define FBDPG_BUF_OFF           0x2000000ull
#define FBDPG_SLOT_OFF          0x6000000ull
#define FBDPG_SLOT_BYTES        0x2000000ull
#define FBDPG_SLOTS             5
static struct {
	bool tried, ok, mapped;
	uint64_t win;
	uint32_t *ib;                   /* CPU view (write-combined) */
	uint64_t *pages;                /* FBDPG_SLOT_BYTES / 4K */
	uint32_t fence;                 /* the blit that has not been seen to end; 0: none */
	uint64_t since;                 /* relish128: when it was handed over */
	SweetSurface *held;             /* what it reads */
	struct { uint32_t id; uint64_t pa0, len; } slot[FBDPG_SLOTS];
	unsigned victim;
} sweet_fbdpgs[2];                      /* relish130: as sweet_fbouts */
#define sweet_fbdpg     sweet_fbdpgs[sc]

static bool
fbdp_gpu_idle(unsigned sc, uint64_t ns)
{
	if (sweet_fbdpg.fence != 0 && sweet_gpu_wait_fence_ns(sweet_fbdpg.fence, ns) != 0) {
		return false;
	}
	sweet_fbdpg.fence = 0;
	OSSafeReleaseNULL(sweet_fbdpg.held);
	return true;
}

/* relish128: a copy that waits behind a lot of drawing is no broken one (while macOS starts, five of over 50 ms ended the path for good): a second */
static bool
fbdp_gpu_stuck(unsigned sc)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - sweet_fbdpg.since, &ns);
	return sweet_fbdpg.fence != 0 && ns > 1000000000ull;
}

/* before the DP buffers move or go back to the panel: a blit into them ended, their GPU addresses gone (a hung one then has none to write to) */
static void
fbdp_gpu_drop(unsigned sc)
{
	(void)fbdp_gpu_idle(sc, 200000000ull);
	if (sweet_fbdpg.mapped) {
		sweet_fbdpg.mapped = false;
		sweet_gpu_unmap_at(sweet_fbdpg.win + FBDPG_BUF_OFF, 2 * FBDPG_SLOT_BYTES);
	}
}

static bool
fbdp_gpu_setup(unsigned sc)
{
	if (!sweet_fbdpg.tried) {
		uint32_t on = 1;
		(void)PE_parse_boot_argn("sweetfbgpu", &on, sizeof(on));
		if (on && !redwood_gpu_ready()) {
			return false;           /* not yet */
		}
		sweet_fbdpg.tried = true;
		uint64_t pa = 0;
		IOMemoryDescriptor *md = NULL;
		IOMemoryMap *map = NULL;
		if (!on || (sweet_fbdpg.pages = IONew(uint64_t, FBDPG_SLOT_BYTES / 4096)) == NULL ||
		    sweet_gpu_window_alloc(0x10000000ull, &sweet_fbdpg.win) || sweet_gpu_pool_alloc(0x10000, &pa) ||
		    (md = IOMemoryDescriptor::withPhysicalAddress(pa, 0x10000, kIODirectionInOut)) == NULL ||
		    (map = md->map(kIOMapWriteCombineCache)) == NULL) {
			return false;
		}
		sweet_mark("GPU setup: window, command memory", sweet_fbdpg.win, pa);
		for (unsigned i = 0; i < 16; i++) {
			sweet_fbdpg.pages[i] = pa + 4096ull * i;
		}
		if (sweet_gpu_map_at(sweet_fbdpg.win, sweet_fbdpg.pages, 16)) {
			return false;
		}
		sweet_fbdpg.ib = (uint32_t *)map->getVirtualAddress();
		bzero(sweet_fbdpg.ib, 0x10000);
		sweet_mark("GPU setup: command memory mapped and written", 0, 0);
		sweet_fbdpg.ok = true;          /* md and map stay for good */
	}
	if (!sweet_fbdpg.ok) {
		return false;
	}
	if (!sweet_fbdpg.mapped) {
		const uint64_t len = round_page_64((uint64_t)sweet_fbout.pitch * sweet_fbout.ph);
		if (len == 0 || len > FBDPG_SLOT_BYTES) {
			return false;
		}
		sweet_fbdpg.mapped = true;      /* one of the two may be there when the other fails: fbdp_gpu_drop takes both */
		for (unsigned b = 0; b < 2; b++) {
			for (uint64_t off = 0; off < len; off += 4096) {
				IOByteCount got = 0;
				sweet_fbdpg.pages[off / 4096] = b == 1 && sweet_fbout.own != NULL ? sweet_fbout.own->getPhysicalSegment((IOByteCount)off, &got, kIOMemoryMapperNone) :
				    sweet_fbout.pa[b] + off;
			}
			if (sweet_gpu_map_at(sweet_fbdpg.win + FBDPG_BUF_OFF + b * FBDPG_SLOT_BYTES, sweet_fbdpg.pages, (uint32_t)(len / 4096))) {
				fbdp_gpu_drop(sc);
				return false;
			}
			sweet_mark("GPU setup: panel buffer mapped", b, sweet_fbout.pa[b]);
		}
	}
	return true;
}

/* the GPU address of a surface's byte 0, or 0; no blit of ours runs */
static uint64_t
fbdp_gpu_surface(unsigned sc, SweetSurface *s)
{
	IOByteCount seg = 0;
	const uint64_t len = round_page_64(s->memory->getLength());
	const uint64_t pa0 = s->memory->getPhysicalSegment(0, &seg, kIOMemoryMapperNone);
	if (pa0 == 0 || len > FBDPG_SLOT_BYTES) {
		return 0;
	}
	for (unsigned i = 0; i < FBDPG_SLOTS; i++) {
		if (sweet_fbdpg.slot[i].id == s->id && sweet_fbdpg.slot[i].pa0 == pa0 && sweet_fbdpg.slot[i].len == len) {
			return sweet_fbdpg.win + FBDPG_SLOT_OFF + i * FBDPG_SLOT_BYTES;
		}
	}
	uint32_t n = 0;
	for (uint64_t off = 0; off < len; off += 4096, n++) {
		addr64_t pa = s->memory->getPhysicalSegment(off, &seg, kIOMemoryMapperNone);
		if (pa == 0 || (pa & 4095)) {
			return 0;
		}
		sweet_fbdpg.pages[n] = pa;
	}
	sweet_mark("surface: its pages known, how many, the first", n, pa0);
	const unsigned i = sweet_fbdpg.victim++ % FBDPG_SLOTS;
	const uint64_t va = sweet_fbdpg.win + FBDPG_SLOT_OFF + i * FBDPG_SLOT_BYTES;
	sweet_fbdpg.slot[i].id = 0;
	if (sweet_gpu_map_at(va, sweet_fbdpg.pages, n)) {
		return 0;
	}
	sweet_mark("surface: mapped for the GPU", i, va);
	sweet_fbdpg.slot[i].id = s->id;
	sweet_fbdpg.slot[i].pa0 = pa0;
	sweet_fbdpg.slot[i].len = len;
	return va;
}

/* w x h pixels from (sx, sy) of the source over a whole buffer, turned and enlarged as it wants: the commands, as presentGPU has them; how many */
static uint32_t
fbdp_gpu_commands(unsigned sc, uint64_t src, uint32_t sw, uint32_t sh, uint32_t spitch, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h, uint64_t dst, uint32_t dpitch)
{
	const uint64_t border = sweet_fbdpg.win + 0x8000, ts = border + 0x100;
	uint32_t *dw = sweet_fbdpg.ib, n = 0;
#define EV(e)           do { dw[n++] = fbgpu_pkt7(0x46, 1); dw[n++] = (e); } while (0)
#define EV_TS(e)        do { dw[n++] = fbgpu_pkt7(0x46, 4); dw[n++] = (e); dw[n++] = (uint32_t)ts; \
	                     dw[n++] = (uint32_t)(ts >> 32); dw[n++] = 0; } while (0)
#define REG(r, v)       do { dw[n++] = fbgpu_pkt4((r), 1); dw[n++] = (v); } while (0)
#define REG64(r, v)     do { dw[n++] = fbgpu_pkt4((r), 2); dw[n++] = (uint32_t)(v); dw[n++] = (uint32_t)((v) >> 32); } while (0)
	EV(0x31);                               /* CACHE_INVALIDATE */
	REG(0xbb08, 0xfffff);                   /* SP_UPDATE_CNTL */
	dw[n++] = fbgpu_pkt7(0x26, 0);          /* CP_WAIT_FOR_IDLE */
	for (unsigned i = 0; i < sizeof(fbgpu_init) / sizeof(fbgpu_init[0]); i++) {
		REG(fbgpu_init[i][0], fbgpu_init[i][1]);
	}
	REG64(0xb302, border);                  /* TPL1_GFX_BORDER_COLOR_BASE */
	REG64(0xb180, border);                  /* TPL1_CS_BORDER_COLOR_BASE */
	EV_TS(0x1d);                            /* PC_CCU_FLUSH_COLOR_TS */
	EV(0x19);                               /* PC_CCU_INVALIDATE_COLOR */
	EV(0x31);
	dw[n++] = fbgpu_pkt7(0x26, 0);
	REG(0x8c01, 0);                         /* RB_A2D_PIXEL_CNTL: no blend */
	/* ROTATE in bits 2:0 is fRot itself: 1 (90) shows source (y, h - 1 - x), 3 (270) source (w - 1 - y, x) (SweetM2Scaler.cpp) */
	REG(0x8c00, 0x00f03000 | sweet_fbout.rot);      /* RB_A2D_BLT_CNTL: 8888 UNORM, mask f */
	REG(0x8400, 0x00f03000 | sweet_fbout.rot);      /* GRAS_A2D_BLT_CNTL */
	REG(0xacc0, 0xf180);                    /* SP_A2D_OUTPUT_INFO */
	dw[n++] = fbgpu_pkt4(0x8405, 2);        /* GRAS_A2D_DEST_TL, _BR (inclusive) */
	dw[n++] = 0;
	dw[n++] = (sweet_fbout.pw - 1) | ((sweet_fbout.ph - 1) << 16);
	dw[n++] = fbgpu_pkt4(0x8401, 4);        /* GRAS_A2D_SRC_XMIN..YMAX, 24.8 fixed, inclusive */
	dw[n++] = sx << 8;
	dw[n++] = (sx + w - 1) << 8;
	dw[n++] = sy << 8;
	dw[n++] = (sy + h - 1) << 8;
	dw[n++] = fbgpu_pkt4(0xb4c0, 5);        /* TPL1_A2D_SRC_TEXTURE_INFO, SIZE, BASE, PITCH */
	dw[n++] = 0x00500430;                   /* 8888, linear, WXYZ; nearest */
	dw[n++] = sw | (sh << 15);
	dw[n++] = (uint32_t)src;
	dw[n++] = (uint32_t)(src >> 32);
	dw[n++] = spitch << 3;
	dw[n++] = fbgpu_pkt4(0xb4ca, 3);        /* TPL1_A2D_SRC_TEXTURE_FLAG_BASE, _PITCH */
	dw[n++] = (uint32_t)src;
	dw[n++] = (uint32_t)(src >> 32);
	dw[n++] = 0;
	dw[n++] = fbgpu_pkt4(0x8c17, 4);        /* RB_A2D_DEST_BUFFER_INFO, BASE, PITCH (64 B units) */
	dw[n++] = 0x430;
	dw[n++] = (uint32_t)dst;
	dw[n++] = (uint32_t)(dst >> 32);
	dw[n++] = dpitch >> 6;
	dw[n++] = fbgpu_pkt4(0x8c20, 3);        /* RB_A2D_DEST_FLAG_BUFFER_BASE, _PITCH */
	dw[n++] = (uint32_t)dst;
	dw[n++] = (uint32_t)(dst >> 32);
	dw[n++] = 0;
	dw[n++] = fbgpu_pkt7(0x2c, 1);          /* CP_BLIT */
	dw[n++] = 3;                            /* BLIT_OP_SCALE */
	EV_TS(0x1d);                            /* PC_CCU_FLUSH_COLOR_TS */
	EV_TS(0x1c);                            /* PC_CCU_FLUSH_DEPTH_TS */
	EV_TS(0x04);                            /* CACHE_FLUSH_TS */
#undef EV
#undef EV_TS
#undef REG
#undef REG64
	__asm__ volatile ("dsb sy" ::: "memory");
	return n;
}

static inline uint32_t sweet_fb_over(uint32_t src, uint32_t dst);

/* a layer's rectangles, checked: a plain BGRA surface shown one to one. Retained in s, or a reason */
struct fbdp_layer {
	SweetSurface *s;
	uint32_t sx, sy, w, h, pitch;
	int32_t dx, dy;
	bool opaque;
};
static unsigned
fbdp_layer_get(AppleCLCD *fb, const uint8_t *rec, uint32_t l, struct fbdp_layer *o)
{
	SweetSurface *s = sweet_surface_copy(get32(rec, 0x54 + 4 * l));
	if (s == NULL || s == fb->fSurface || s->memory == NULL || !sweet_fb_gpu_bgra(s->pixelFormat) || s->bytesPerElement != 4 ||
	    s->elementWidth != 1 || s->elementHeight != 1 || s->width >= 0x8000 || s->height >= 0x8000) {
		OSSafeReleaseNULL(s);
		return FBDPG_SURFACE;
	}
	const uint8_t *a = rec + 0x64 + 16 * l, *b = rec + 0xc4 + 16 * l;
	uint32_t dw = get32(b, 8), dh = get32(b, 12);
	o->sx = get32(a, 0);
	o->sy = get32(a, 4);
	o->w = get32(a, 8);
	o->h = get32(a, 12);
	o->dx = (int32_t)get32(b, 0);
	o->dy = (int32_t)get32(b, 4);
	o->pitch = sweet_fb_bpr(s);
	o->opaque = sweet_fb_opaque_flag && rec[0x467 + l] != 0;
	if (o->w == 0 || o->h == 0) {
		o->w = s->width;
		o->h = s->height;
	}
	if (dw == 0 || dh == 0) {
		dw = o->w;
		dh = o->h;
	}
	if (dw != o->w || dh != o->h) {
		s->release();
		return FBDPG_RECT;
	}
	if (o->sx > s->width || o->w > s->width - o->sx || o->sy > s->height || o->h > s->height - o->sy ||
	    (uint64_t)s->offset + (uint64_t)(o->sy + o->h - 1) * o->pitch + (uint64_t)(o->sx + o->w) * 4 > s->memory->getLength()) {
		s->release();
		return FBDPG_SURFACE;
	}
	o->s = s;
	return FBDPG_SHOWN;
}

/* the cursor's pixels into a buffer the pipes do not read, unless the one they read has them already; which. A pixel without alpha shows nothing. */
static unsigned
fbdpc_pixels(unsigned sc, const struct fbdp_layer *c)
{
	const uint8_t *base = (const uint8_t *)(c->s->kernelAddress() + c->s->offset);
	const uint32_t side = sweet_fbdpc.side;
	uint32_t *px = sweet_fbdpc.next;
	c->s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, c->s->memory->getLength());
	bzero(px, (size_t)side * side * 4);
	const uint32_t k = sweet_fbout.k, bw = (sweet_fbout.rot ? c->h : c->w) * k, bh = (sweet_fbout.rot ? c->w : c->h) * k;
	for (uint32_t y = 0; y < bh; y++) {
		for (uint32_t x = 0; x < bw; x++) {
			uint32_t lx, ly;
			fbout_from(sc, c->w, c->h, x, y, &lx, &ly);
			const uint32_t p = ((const uint32_t *)(base + (uint64_t)(c->sy + ly) * c->pitch))[c->sx + lx];
			px[y * side + x] = c->opaque ? p | 0xff000000u : (p >> 24) != 0 ? p : 0;
		}
	}
	const unsigned scan = sweet_fbdpc.scan;
	if (sweet_fbdpc.shadow_w == c->w && sweet_fbdpc.shadow_h == c->h && sweet_fbdpc.shadow_buf == scan &&
	    memcmp(px, sweet_fbdpc.shadow, (size_t)side * side * 4) == 0) {
		return scan;
	}
	memcpy(sweet_fbdpc.cpu[scan ^ 1u], px, (size_t)side * side * 4);
	sweet_fbdpc.next = sweet_fbdpc.shadow;
	sweet_fbdpc.shadow = px;
	sweet_fbdpc.shadow_w = c->w;
	sweet_fbdpc.shadow_h = c->h;
	sweet_fbdpc.shadow_buf = scan ^ 1u;
	return scan ^ 1u;
}

/* no pipe: the cursor blended into the hidden buffer, over the desktop's pixels from its surface (the buffers are slow to read) */
static void
fbdpc_blend(unsigned sc, const struct fbdp_layer *c, const struct fbdp_layer *d, unsigned back)
{
	const uint8_t *cbase = (const uint8_t *)(c->s->kernelAddress() + c->s->offset), *dbase = (const uint8_t *)d->s->kernelAddress();
	int32_t x0 = c->dx < 0 ? 0 : c->dx, y0 = c->dy < 0 ? 0 : c->dy;
	const int32_t x1 = c->dx + (int32_t)c->w > (int32_t)d->w ? (int32_t)d->w : c->dx + (int32_t)c->w;
	const int32_t y1 = c->dy + (int32_t)c->h > (int32_t)d->h ? (int32_t)d->h : c->dy + (int32_t)c->h;
	uint32_t out[FBDPC_MAX];
	if (x1 <= x0 || y1 <= y0) {
		return;
	}
	const uint32_t w = (uint32_t)(x1 - x0), h = (uint32_t)(y1 - y0);        /* the part on the desktop, from (x0, y0) */
	const uint64_t at = (uint64_t)d->s->offset + (uint64_t)(d->sy + (uint32_t)y0) * d->pitch + (uint64_t)(d->sx + (uint32_t)x0) * 4;
	c->s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, c->s->memory->getLength());
	for (uint32_t y = 0; y < h; y++) {
		d->s->memory->performOperation(kIOMemoryIncoherentIOFlush, at + (uint64_t)y * d->pitch, (size_t)w * 4);
	}
	cbase += (uint64_t)(c->sy + (uint32_t)(y0 - c->dy)) * c->pitch + (uint64_t)(c->sx + (uint32_t)(x0 - c->dx)) * 4;
	int32_t bx = x0, by = y0;
	uint32_t bw = w, bh = h;
	fbout_rect(sc, &bx, &by, &bw, &bh);
	for (uint32_t y = 0; y < bh; y++) {
		uint8_t *to = sweet_fbout.cpu[back] + (uint64_t)((uint32_t)by + y) * sweet_fbout.pitch + (uint64_t)(uint32_t)bx * 4;
		for (uint32_t x = 0, n = 0; x < bw; x += n, n = 0) {
			for (; n < FBDPC_MAX && x + n < bw; n++) {
				uint32_t lx, ly;
				fbout_from(sc, w, h, x + n, y, &lx, &ly);
				const uint32_t p = *(const uint32_t *)(cbase + (uint64_t)ly * c->pitch + (uint64_t)lx * 4), alpha = p >> 24;
				const uint32_t under = *(const uint32_t *)(dbase + at + (uint64_t)ly * d->pitch + (uint64_t)lx * 4);
				out[n] = c->opaque || alpha == 255u ? p : alpha != 0 ? sweet_fb_over(p, under) : under;
			}
			memcpy(to + (uint64_t)x * 4, out, (size_t)n * 4);
		}
	}
}

/*
 * relish107: is the copy what the surface holds? 256 places of the first copies after a start: turning and enlarging in one blit was never seen on
 * this GPU, and a wrong picture must not stay on a screen nobody can work at. false: a wrong one.
 */
static bool
fbout_check(unsigned sc, const struct fbdp_layer *d, unsigned back)
{
	if (sweet_fbout.checks == 0 || d->s->kernelAddress() == 0) {
		return true;
	}
	sweet_fbout.checks--;
	const uint8_t *base = (const uint8_t *)d->s->kernelAddress();
	unsigned bad = 0;
	uint32_t at = sweet_fbout.checks * 7919u + 1;
	for (unsigned i = 0; i < 256; i++) {
		at = at * 1664525u + 1013904223u;
		const uint32_t x = (at >> 8) % sweet_fbout.pw, y = (at >> 12) % sweet_fbout.ph;
		uint32_t lx, ly, a, b;
		fbout_from(sc, sweet_fbout.w, sweet_fbout.h, x, y, &lx, &ly);
		const uint64_t off = (uint64_t)d->s->offset + (uint64_t)(d->sy + ly) * d->pitch + (uint64_t)(d->sx + lx) * 4;
		d->s->memory->performOperation(kIOMemoryIncoherentIOFlush, off, 4);
		memcpy(&a, base + off, 4);
		memcpy(&b, sweet_fbout.cpu[back] + (uint64_t)y * sweet_fbout.pitch + (uint64_t)x * 4, 4);
		bad += ((a ^ b) & 0x00ffffffu) != 0;
	}
	if (bad <= 16) {
		return true;
	}
	sweet_fbout.wrong++;
	return false;
}

/* the flip before has been taken: the hidden buffer is off the screen */
static bool
fbout_settled(unsigned sc)
{
	if (sweet_fbout.panel) {
		return (sweet_fbdpc.mdp[(FBPAN_CTL0 + 0x18) / 4] & sweet_fbpan.pending) == 0;
	}
	return (sweet_fbdp.mdp[FBDP_CTL1_FLUSH / 4] & (1u << 11)) == 0;
}

/* flush for the cursor alone */
static void
fbout_flush(unsigned sc, uint32_t bits)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	if (sweet_fbout.panel) {
		sweet_fbdpc.mdp[(FBPAN_CTL0 + 0x18) / 4] = bits;
		sweet_fbpan.pending = bits;
	} else {
		sweet_fbdp.mdp[FBDP_CTL1_FLUSH / 4] = bits;
		sweet_fbdpc.pending = bits;
	}
}

static void
fbout_flip(unsigned sc, unsigned back, uint32_t cursor)
{
	if (!sweet_fbout.panel) {
		fbdp_flip(back, cursor);
		return;
	}
	volatile uint32_t *mdp = sweet_fbdpc.mdp;
	__asm__ volatile ("dsb sy" ::: "memory");
	mdp[(FBPAN_VIG0 + 0x14) / 4] = (uint32_t)sweet_fbout.pa[back];
	mdp[(FBPAN_VIG1 + 0x14) / 4] = (uint32_t)sweet_fbout.pa[back];
	fbout_flush(sc, 3u | cursor);
	sweet_fbdp_desk.valid = sweet_fbdp_desk.moved = false;
	sweet_fbpan.front = back;
}

/* the cursor's pixels and place to its pipes; the flush bits */
static uint32_t
fbdpc_show(unsigned sc, const struct fbdp_layer *c)
{
	const unsigned buf = fbdpc_pixels(sc, c);
	int32_t x = c->dx, y = c->dy;
	uint32_t w = c->w, h = c->h;
	fbout_rect(sc, &x, &y, &w, &h);
	return fbdpc_program(sc, true, x, y, w, h, buf);
}

/* IOSurface's count of CPU writes (SweetSurface.cpp SWEET_SURFACE_STATE_SEED) */
static uint32_t
fbdp_seed(SweetSurface *s)
{
	return s->state != NULL ? *(volatile uint32_t *)((uint8_t *)s->state->getBytesNoCopy() + 0xc) : 0;
}

/*
 * A frame into the hidden DP buffer and on screen, or why the CPU has to do it (FBDPG_*). The present lock is held. The desktop's blit goes on the
 * ring behind the frame's drawing (swap() has seen to it that this is there: fPendingFence), so nothing waits for that first.
 * Two layers: the upper one is the cursor, on its pipes (fbdpc_program) or, without them, blended in once the blit has ended.
 * The desktop is not copied when it is certain that it is the one on screen: the same surface and place, no CPU write to it, no GPU job of
 * WindowServer's since that frame's swap, and nothing from the scaler. FBDPG_MOVED then.
 */
static unsigned
fbdp_gpu_frame(AppleCLCD *fb, const uint8_t *rec)
{
	const unsigned sc = !fb->fExt;
	const bool panel = sweet_fbout.panel;
	const uint32_t w = sweet_fbout.w, h = sweet_fbout.h, mask = get32(rec, 0x104);
	uint32_t at[2] = { 0, 0 }, layers = 0;
	if (!(panel ? sweet_fbpan.active : sweet_fbdp_gpu_on && sweet_fbdp_on && sweet_fbdp.mdp != NULL) || fb->fLogicalW != w || fb->fLogicalH != h ||
	    sweet_fbout.wrong >= 3) {
		return FBDPG_OFF;
	}
	for (uint32_t i = 0; i < SWEET_FB_LAYERS; i++) {
		if ((mask & (1u << i)) && get32(rec, 0x54 + 4 * i) != 0) {
			if (layers < 2) {
				at[layers] = i;
			}
			layers++;
		}
	}
	if (layers < 1 || layers > 2) {
		return FBDPG_LAYERS;
	}
	const bool two = layers == 2;
	const uint32_t low = two && !sweet_fb_high_on_top ? at[1] : at[0], high = low == at[0] ? at[1] : at[0];
	if (sweet_fbout.pitch & 63) {
		return FBDPG_PITCH;             /* 1366 wide, say */
	}
	/* the lowest layer has nothing under it: its alpha means nothing, and the CPU path copies it as it is, too */
	struct fbdp_layer d = {}, c = {};
	unsigned why = fbdp_layer_get(fb, rec, low, &d);
	if (why != FBDPG_SHOWN) {
		return why;
	}
	sweet_mark("layer: surface, size", d.s->id, (uint64_t)d.s->width << 32 | d.s->height);
	if (d.dx != 0 || d.dy != 0 || d.w != w || d.h != h) {
		d.s->release();
		return FBDPG_RECT;
	}
	if (two && (fbdp_layer_get(fb, rec, high, &c) != FBDPG_SHOWN || c.w > FBDPC_MAX || c.h > FBDPC_MAX || c.dx < -0x4000 || c.dx > 0x4000 ||
	    c.dy < -0x4000 || c.dy > 0x4000 || c.s->kernelAddress() == 0 || d.s->kernelAddress() == 0)) {
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_LAYERS;
	}
	if ((d.pitch & 63) || (d.s->offset & 63)) {
		why = FBDPG_PITCH;
	} else if (!fbdp_gpu_idle(sc, 20000000ull)) {
		why = FBDPG_BUSY;               /* (FBDPG_LATE before this one) */
	} else if (!fbout_settled(sc)) {
		why = FBDPG_FLIP;               /* the hidden buffer is still on screen */
	}
	if (why != FBDPG_SHOWN) {
		sweet_fbpan.bad += panel && why == FBDPG_BUSY && fbdp_gpu_stuck(sc);
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return why;
	}
	/* a cursor flush not taken yet: its registers and its hidden buffer are not ours to write */
	const bool settled = panel || (sweet_fbdp.mdp[FBDP_CTL1_FLUSH / 4] & sweet_fbdpc.pending) == 0;
	const bool pipe = two && settled && fbdpc_ready(sc) && c.w * sweet_fbout.k <= sweet_fbdpc.side && c.h * sweet_fbout.k <= sweet_fbdpc.side;
	IOByteCount seg = 0;
	const uint64_t pa0 = d.s->memory->getPhysicalSegment(0, &seg, kIOMemoryMapperNone);
	const uint32_t seed = fbdp_seed(d.s), scaled = __atomic_load_n(&sweet_fbdp_scaled, __ATOMIC_ACQUIRE);
	const struct sweet_fbdp_work now = sweet_fbdp_taken;
	if (sweet_fbdp_desk.valid && (two ? pipe : settled) && now.submits != 0 && now.pid == sweet_fbdp_desk.work.pid &&
	    now.submits == sweet_fbdp_desk.work.submits && now.fence == sweet_fbdp_desk.work.fence && scaled == sweet_fbdp_desk.scaled &&
	    seed == sweet_fbdp_desk.seed && d.s->id == sweet_fbdp_desk.id && pa0 == sweet_fbdp_desk.pa0 && d.sx == sweet_fbdp_desk.sx &&
	    d.sy == sweet_fbdp_desk.sy && d.pitch == sweet_fbdp_desk.pitch && d.s->offset == sweet_fbdp_desk.offset) {
		uint32_t bits = 0;
		if (two) {
			bits = fbdpc_show(sc, &c);
		} else {
			bits = fbdpc_program(sc, false, 0, 0, 0, 0, 0);
		}
		if (bits != 0) {
			fbout_flush(sc, bits);
		}
		sweet_fbdp_desk.moved = true;
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_MOVED;
	}
	uint64_t src = 0;
	if (!fbdp_gpu_setup(sc) || (src = fbdp_gpu_surface(sc, d.s)) == 0) {
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_MAP;
	}
	const unsigned back = (panel ? sweet_fbpan.front : sweet_fbdp.front) ^ 1u;
	const uint32_t n = fbdp_gpu_commands(sc, src + d.s->offset, d.s->width, d.s->height, d.pitch, d.sx, d.sy, w, h,
	    sweet_fbdpg.win + FBDPG_BUF_OFF + back * FBDPG_SLOT_BYTES, sweet_fbout.pitch);
	fb->pauseConsole();
	static unsigned marks;
	const bool mark = marks < 4;
	if (mark) {
		marks++;
		sweet_mark("frame copy to the GPU, buffer, layers", back, layers);
	}
	bool busy = false;
	const uint32_t fence = sweet_gpu_submit_v2(&sweet_fbdpg.win, &n, 1, &busy);
	if (fence == 0) {
		sweet_fbpan.bad += panel;
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_BUSY;
	}
	if (mark) {
		sweet_mark("frame copy handed over, fence", fence, n);
	}
	sweet_fbdpg.fence = fence;
	sweet_fbdpg.since = mach_absolute_time();
	d.s->retain();
	sweet_fbdpg.held = d.s;                 /* released once the blit has ended */
	if (!fbdp_gpu_idle(sc, 50000000ull)) {
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_LATE;              /* the CPU writes the same frame into the same buffer: the blit coming after all does no harm */
	}
	if (mark) {
		sweet_mark("frame copy done by the GPU", back, 0);
	}
	if (!fbout_check(sc, &d, back)) {
		OSSafeReleaseNULL(c.s);
		d.s->release();
		return FBDPG_WRONG;
	}
	if (panel || sweet_fbdp_on) {
		uint32_t bits = 0;
		if (pipe) {
			bits = fbdpc_show(sc, &c);
		} else {
			if (two) {
				fbdpc_blend(sc, &c, &d, back);
				sweet_fbdp_frames[panel].blended++;
			}
			bits = fbdpc_program(sc, false, 0, 0, 0, 0, 0);
		}
		if (mark) {
			sweet_mark("frame copied, flip to buffer, cursor bits", back, bits);
		}
		fbout_flip(sc, back, bits);
		if (mark) {
			sweet_mark("flipped", back, 0);
		}
		if (panel) {
			sweet_fbpan.bad = 0;
		}
		if (!two || pipe) {
			sweet_fbdp_desk.id = d.s->id;
			sweet_fbdp_desk.pa0 = pa0;
			sweet_fbdp_desk.sx = d.sx;
			sweet_fbdp_desk.sy = d.sy;
			sweet_fbdp_desk.pitch = d.pitch;
			sweet_fbdp_desk.offset = d.s->offset;
			sweet_fbdp_desk.seed = seed;
			sweet_fbdp_desk.scaled = scaled;
			sweet_fbdp_desk.work = now;
			sweet_fbdp_desk.valid = true;
		}
	}
	OSSafeReleaseNULL(c.s);
	d.s->release();
	return FBDPG_SHOWN;                     /* turned off meanwhile: dpaux has the pipe, and the frame comes again with the next mode */
}
/* ------------------------------------------------------------------ relish107: the phone's panel, undocked */

/* should the worker show the panel's frames? No lock needed; fbpan_begin decides for good */
static bool
fbpan_wants(AppleCLCD *fb)
{
	return sweet_fbpan_on && !fb->fExt && fb->fNative && fb->fLogicalW == fb->fPanelLW && !sweet_try_skips(2) && !sweet_fbpan.broken && !sweet_fbdp_has_panel() && sweet_fb_metal && !fb->fPowerOff && redwood_gpu_ready() &&
	       fb->fPresentLock != NULL && mach_absolute_time() >= sweet_fbpan.hold;
}

/* relish125: the CPU's frames for the panel, too, are shown by the worker as soon as their drawing is done, not at the timer's next tick */
static int sweet_fb_soon = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_soon, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_soon, 0, "relish125: macOS's frames copied by the CPU go on the panel at once (0: at the timer)");
static bool
fbcpu_wants(AppleCLCD *fb)
{
	return sweet_fb_soon && !fb->fExt && fb->fRotA != NULL && sweet_fb_metal && !sweet_fbdp_has_panel() && !fb->fPowerOff &&
	       fb->fPresentLock != NULL;
}

/* a panic: its text is drawn into the panel's own buffer */
static void
fbpan_panic(void)
{
	const unsigned sc = 1;          /* the panel */
	volatile uint32_t *mdp = sweet_fbdpc.mdp;
	if (sweet_fbpan.active && mdp != NULL) {
		mdp[(FBPAN_VIG0 + 0x14) / 4] = (uint32_t)sweet_fbout.pa[0];
		mdp[(FBPAN_VIG1 + 0x14) / 4] = (uint32_t)sweet_fbout.pa[0];
		mdp[(FBPAN_CTL0 + 0x70) / 4] = 0;
		mdp[(FBPAN_CTL0 + 0x74) / 4] = 0;
		__asm__ volatile ("dsb sy" ::: "memory");
		mdp[(FBPAN_CTL0 + 0x18) / 4] = 1u << 17 | 1u << 7 | 1u << 6 | 3u;
	}
}

/* is the panel being refreshed by itself (INTF1 autorefresh)? Not while dpaux has paused it: no flip is taken then, and none is missed */
static bool
fbpan_refreshing(void)
{
	return sweet_fb_te != NULL && (sweet_fb_te[SWEET_FB_TE_AUTOREFRESH / 4] & 0x80000000u) != 0;
}

/* back to one buffer, the panel's own, without the cursor: as before relish107. The present lock is held. */
static void
fbpan_home(void)
{
	const unsigned sc = 1;          /* the panel */
	if (!sweet_fbpan.active) {
		return;
	}
	volatile uint32_t *ctl = &sweet_fbdpc.mdp[(FBPAN_CTL0 + 0x18) / 4];
	for (unsigned i = 0; i < 50 && !fbout_settled(sc); i++) {
		IOSleep(1);
	}
	/* bits of an earlier flush still set stay set: everything goes in together then */
	const uint32_t left = *ctl & sweet_fbpan.pending;
	fbout_flip(sc, 0, fbdpc_program(sc, false, 0, 0, 0, 0, 0) | left);
	for (unsigned i = 0; i < 100 && !fbout_settled(sc); i++) {
		IOSleep(1);
	}
	fbdp_gpu_drop(sc);
	sweet_fbpan.active = false;
}

/* the same, taking the lock; the desktop is drawn again, and the GPU path stays off for hold_ms */
static void
fbpan_leave(uint64_t hold_ms)
{
	AppleCLCD *fb = gSweetCLCD;
	uint64_t t = 0;
	nanoseconds_to_absolutetime(hold_ms * NSEC_PER_MSEC, &t);
	sweet_fbpan.hold = mach_absolute_time() + t;
	if (fb == NULL || fb->fPresentLock == NULL) {
		return;
	}
	IOLockLock(fb->fPresentLock);
	const bool was = sweet_fbpan.active;
	fbpan_home();
	IOLockUnlock(fb->fPresentLock);
	if (was) {
		IOLockLock(fb->fLock);
		fb->fDirty = fb->fLayerMask != 0;
		IOLockUnlock(fb->fLock);
	}
}

static bool
fbpan_give_up(const char *why)
{
	sweet_fbpan.broken = true;
	sweet_fbpan.why = why;
	fbpan_home();
	return false;
}

/* Before each frame, the present lock held: the path set up, and the flip before taken. false: the CPU shows this frame, as before relish107. */
static bool
fbpan_begin(AppleCLCD *fb)
{
	uint64_t t = 0;
	const unsigned sc = 1;          /* the panel */
	if (sweet_fbpan.active) {
		if (!fbout_settled(sc)) {
			if (fbpan_refreshing()) {
				if (sweet_fbdpc.mdp[(FBPAN_CTL0 + 0x18) / 4] & 3u) {
					return fbpan_give_up("a flip was not taken");
				}
				sweet_fbdpc.broken = true;      /* the desktop's was, only the cursor's pipe hangs: blended from now on */
				sweet_fbpan.pending = 0;
				return true;
			}
			fbpan_home();           /* paused: later again */
			sweet_fbpan.why = "the panel is paused";
		} else if (sweet_fbpan.bad >= 5) {
			return fbpan_give_up("the GPU's copies do not end");
		} else if (sweet_fbout.wrong >= 3) {
			return fbpan_give_up("the GPU's copies are wrong");
		} else if (fb->fLogicalW == sweet_fbout.w && fb->fLogicalH == sweet_fbout.h) {
			return true;
		} else {
			fbpan_home();
		}
	} else if (!fbpan_refreshing()) {
		sweet_fbpan.why = "the panel is not refreshed by itself";
	} else {
		const bool turned = fb->fRot != 0;
		const uint32_t lw = turned ? fb->fLogicalH : fb->fLogicalW, lh = turned ? fb->fLogicalW : fb->fLogicalH;
		const uint32_t k = lw ? fb->fWidth / lw : 0;
		const uint64_t len = round_page_64((uint64_t)fb->fRowBytes * fb->fHeight);
		const bool docked = sweet_fbdp_active();        /* relish130: the splash region is the monitor's then */
		if (docked && (len > FBDP_OWN_BYTES || !fbdp_own(1))) {
			sweet_fbpan.why = "docked, and no memory of its own";
			nanoseconds_to_absolutetime(10000ull * NSEC_PER_MSEC, &t);
			sweet_fbpan.hold = mach_absolute_time() + t;
			return false;
		}
		if (k < 1 || k > 4 || lw * k != fb->fWidth || lh * k != fb->fHeight || fb->fPixels == 0 || (fb->fPhys >> 32) != 0 ||
		    len > FBDP_SPLASH_END - FBDP_SPLASH_PA || (fb->fPhys < FBDP_SPLASH_END && fb->fPhys + len > FBDP_SPLASH_PA)) {
			return fbpan_give_up("a size it cannot make");
		}
		if (!fbdp_region() || !fbdpc_map()) {
			return fbpan_give_up("no memory");
		}
		volatile uint32_t *mdp = sweet_fbdpc.mdp;
		sweet_mark("panel by the GPU: looking at the display", fb->fPhys, len);
		/* as the bootloader left it (fbflip_setup): VIG0 on LM0, VIG1 on LM1, both reading the panel's buffer 1:1 */
		if (mdp[(FBPAN_CTL0 + 0x00) / 4] != 0x01000005u || mdp[(FBPAN_CTL0 + 0x04) / 4] != 0x01000028u ||
		    mdp[(FBPAN_VIG0 + 0x14) / 4] != (uint32_t)fb->fPhys || mdp[(FBPAN_VIG1 + 0x14) / 4] != (uint32_t)fb->fPhys ||
		    mdp[(FBPAN_VIG0 + 0x24) / 4] != fb->fRowBytes || mdp[(FBPAN_VIG1 + 0x24) / 4] != fb->fRowBytes) {
			return fbpan_give_up("the display is not set up as known");
		}
		sweet_mark("the display is as known", mdp[(FBPAN_CTL0 + 0x18) / 4], (uint64_t)(uintptr_t)sweet_fbdp.regcpu);    /* relish118: finer (relish117 went down after the one above) */
		fbdp_gpu_drop(sc);
		bzero(&sweet_fbout, sizeof(sweet_fbout));
		sweet_fbout.panel = true;
		sweet_fbout.w = fb->fLogicalW;
		sweet_fbout.h = fb->fLogicalH;
		sweet_fbout.pw = fb->fWidth;
		sweet_fbout.ph = fb->fHeight;
		sweet_fbout.pitch = fb->fRowBytes;
		sweet_fbout.rot = fb->fRot;
		sweet_fbout.k = k;
		sweet_fbout.pa[0] = fb->fPhys;
		sweet_fbout.cpu[0] = (uint8_t *)fb->fPixels;
		if (docked) {
			sweet_fbout.pa[1] = sweet_fbown[1].at;
			sweet_fbout.cpu[1] = (uint8_t *)sweet_fbown[1].md->getBytesNoCopy();
			sweet_fbout.own = sweet_fbown[1].md;
			sweet_fbdp_desk.valid = sweet_fbdp_desk.moved = false;
		} else {
			sweet_fbout.pa[1] = FBDP_SPLASH_PA;
			sweet_fbout.cpu[1] = sweet_fbdp.regcpu;
			fbdpc_layout(len);
			fbdpc_reset(1);
		}
		sweet_fbout.checks = FBPAN_CHECKS;
		fb->pauseConsole();
		sweet_fbpan.front = 0;
		sweet_fbpan.pending = 0;
		sweet_fbpan.bad = 0;
		sweet_fbpan.why = NULL;
		sweet_fbpan.active = true;
		sweet_console_panic_hook = fbpan_panic;
		return true;
	}
	nanoseconds_to_absolutetime(1000ull * NSEC_PER_MSEC, &t);
	sweet_fbpan.hold = mach_absolute_time() + t;    /* the timer shows frames meanwhile */
	return false;
}

/* a frame the GPU does not take: composed into the hidden buffer and flipped, or, with the path not up, straight onto the panel as before */
static void
fbpan_cpu(AppleCLCD *fb, const uint8_t *rec)
{
	const unsigned sc = 1;          /* the panel */
	if (sweet_fbpan.active && fbout_settled(sc)) {
		const unsigned back = sweet_fbpan.front ^ 1u;
		if (fb->presentComposed(rec, (uintptr_t)sweet_fbout.cpu[back], true)) {
			sweet_mark("composed, flip to buffer", back, sweet_fbout.pa[back]);
			fbout_flip(sc, back, fbdpc_program(sc, false, 0, 0, 0, 0, 0));  /* the cursor is in the frame */
			return;
		}
	}
	fbpan_home();
	if (!fb->presentComposed(rec)) {
		fb->present(rec);
	}
}
#endif

static void
sweet_fb_number(OSDictionary *d, const char *key, uint64_t value)
{
	OSNumber *n = OSNumber::withNumber(value, 64);
	if (n != NULL) {
		d->setObject(key, n);
		n->release();
	}
}

/*
 * 0154: the refresh CoreAnimation clocks its frames by. iOS 16's window server never asks this driver for vsync
 * notifications (mtl2 run 14: selector 72 never called, 0 vsyncs sent; per frame SwapBegin, SwapEnd, two
 * SwapWait); it runs a clock of its own at the rate it reads from the property IOMFBDisplayRefresh
 * (displayMinRefreshInterval, displayMaxRefreshInterval, displayRefreshStep in 2^-32 s; displayRefreshStepMachTime
 * in mach_absolute_time ticks), and takes the display's modes from TimingElements/ColorElements (SyncRate 16.16 Hz).
 * We published neither, and swaps came 34-50 ms apart with the CPU and the GPU idle. What hakios's
 * MiniIOMobileFramebuffer found for the same userland (oosexgang/hakios-xnu-kernel, publishRefresh/publishModes,
 * APSL), written here for this driver. Boot-arg sweetfb_refresh=N (default 60).
 */
/* one TimingElements entry (SkyLight reads ID, Score, IsVirtual, HorizontalAttributes and VerticalAttributes: Active and
 * PreciseSyncRate, Hz in 16.16; the rest as hakios published them) */
static OSDictionary *
sweet_fb_timing(uint32_t id, uint32_t w, uint32_t h, uint64_t rate16, uint32_t score, OSArray *colors)
{
	OSDictionary *timing = OSDictionary::withCapacity(8);
	OSDictionary *horizontal = OSDictionary::withCapacity(4);
	OSDictionary *vertical = OSDictionary::withCapacity(4);
	if (timing == NULL || horizontal == NULL || vertical == NULL) {
		OSSafeReleaseNULL(timing);
		OSSafeReleaseNULL(horizontal);
		OSSafeReleaseNULL(vertical);
		return NULL;
	}
	sweet_fb_number(horizontal, "Active", w);
	sweet_fb_number(horizontal, "Total", w);
	sweet_fb_number(horizontal, "SyncRate", rate16);
	sweet_fb_number(horizontal, "PreciseSyncRate", rate16);
	sweet_fb_number(vertical, "Active", h);
	sweet_fb_number(vertical, "Total", h);
	sweet_fb_number(vertical, "SyncRate", rate16);
	sweet_fb_number(vertical, "PreciseSyncRate", rate16);
	sweet_fb_number(timing, "ID", id);
	sweet_fb_number(timing, "Score", score);
	timing->setObject("IsVirtual", kOSBooleanFalse);
	timing->setObject("IsOverscanned", kOSBooleanFalse);
	timing->setObject("HorizontalAttributes", horizontal);
	timing->setObject("VerticalAttributes", vertical);
	timing->setObject("ColorModes", colors);
	horizontal->release();
	vertical->release();
	return timing;
}

/*
 * 0154: the refresh CoreAnimation clocks its frames by. iOS 16's window server never asks this driver for vsync
 * notifications (mtl2 run 14: selector 72 never called, 0 vsyncs sent; per frame SwapBegin, SwapEnd, two
 * SwapWait); it runs a clock of its own at the rate it reads from the property IOMFBDisplayRefresh
 * (displayMinRefreshInterval, displayMaxRefreshInterval, displayRefreshStep in 2^-32 s; displayRefreshStepMachTime
 * in mach_absolute_time ticks), and takes the display's modes from TimingElements/ColorElements (SyncRate 16.16 Hz).
 * We published neither, and swaps came 34-50 ms apart with the CPU and the GPU idle. What hakios's
 * MiniIOMobileFramebuffer found for the same userland (oosexgang/hakios-xnu-kernel, publishRefresh/publishModes,
 * APSL), written here for this driver. Boot-arg sweetfb_refresh=N (default 60).
 * macOS 2026-12-14: called again on every dock, undock and DP mode change. Undocked: the panel's one mode (native,
 * drawn 1:1; macOS offers its own scaled "looks like" sizes on top, the 2x fake mode is gone: it was a 720x1560
 * pixel mode, drawn blurry). Docked: the monitor's modes from dpaux (IDs from SWEET_FBDP_ID0, the EDID's preferred
 * one Score 90, the others 10), at the DP mode's refresh.
 */
void
AppleCLCD::publishRefresh(void)
{
	uint32_t hz = 60;
	bool hzArg = PE_parse_boot_argn("sweetfb_refresh", &hz, sizeof(hz));
	if (hz < 1 || hz > 240) {
		hz = 60;
	}
	/* 0198: the panel's measured period, unless sweetfb_refresh asks for a rate */
	uint64_t period_ns = (!hzArg && sweet_fb_period_ns != 0) ? sweet_fb_period_ns : NSEC_PER_SEC / hz;
#if XNU_TARGET_OS_OSX
	if (fExt && sweet_fbdp_mhz >= 24000 && sweet_fbdp_mhz <= 240000) {
		period_ns = 1000000000000ull / sweet_fbdp_mhz;
	}
#endif
	uint64_t ticks = 0;
	nanoseconds_to_absolutetime(period_ns, &ticks);
	const uint64_t interval = (period_ns << 32) / NSEC_PER_SEC;
	const uint64_t rate16 = ((uint64_t)NSEC_PER_SEC << 16) / period_ns;      /* Hz, 16.16 */
	OSDictionary *refresh = OSDictionary::withCapacity(4);
	OSDictionary *color = OSDictionary::withCapacity(8);
	OSArray *timings = OSArray::withCapacity(32);
	OSArray *colors = OSArray::withCapacity(1);
	unsigned n = 0;
	if (refresh != NULL && color != NULL && timings != NULL && colors != NULL) {
		sweet_fb_number(refresh, "displayMinRefreshInterval", interval);
		sweet_fb_number(refresh, "displayMaxRefreshInterval", interval);
		sweet_fb_number(refresh, "displayRefreshStep", interval);
		sweet_fb_number(refresh, "displayRefreshStepMachTime", ticks);
		setProperty("IOMFBDisplayRefresh", refresh);

		sweet_fb_number(color, "ID", 1);
		sweet_fb_number(color, "PixelEncoding", 0);     /* RGB 4:4:4 */
		sweet_fb_number(color, "Depth", 8);
		sweet_fb_number(color, "Colorimetry", 1);
		/* relish121: 0 (standard range) for the monitor: QuartzCore leaves out an external display's 8-bit RGB modes with any other, and WindowServer
		 * switches a display without modes off again; for a built-in one it does not look */
		uint32_t eotf = 1;
#if XNU_TARGET_OS_OSX
		eotf = fExt ? 0 : 1;
#endif
		sweet_fb_number(color, "EOTF", eotf);
		sweet_fb_number(color, "DynamicRange", 0);
		sweet_fb_number(color, "Score", 1);
		color->setObject("IsVirtual", kOSBooleanFalse);
		colors->setObject(color);
#if XNU_TARGET_OS_OSX
		/* relish119: the panel's one mode, the monitor has its own (IDs from SWEET_FBDP_ID0, the EDID's resolution Score 90, always
		 * the same one for a monitor: QuartzCore keeps the size it read first for the preferred mode) */
		const unsigned modes = fExt ? sweet_fbdp_nmodes : 1;
		bool pref = false;
		for (unsigned i = 0; i < modes; i++) {
			const struct sweet_fbdp_modeent *m = &sweet_fbdp_modes[i];
			OSDictionary *t = fExt ? sweet_fb_timing(SWEET_FBDP_ID0 + i, m->w, m->h, ((uint64_t)m->mhz << 16) / 1000, m->pref && !pref ? 90 : 10, colors) :
			    sweet_fb_timing(1, fPanelLW, fPanelLH, rate16, 90, colors);
			pref |= m->pref;
#else
		{
			OSDictionary *t = sweet_fb_timing(1, fLogicalW, fLogicalH, rate16, 90, colors);
#endif
			if (t != NULL) {
				timings->setObject(t);
				t->release();
				n++;
			}
		}
		setProperty("TimingElements", timings);
		setProperty("ColorElements", colors);
		IOLog("SWEET FB: IOMFBDisplayRefresh %llu.%03llu Hz (interval %llu of 2^-32 s, %llu ticks), %ux%u, %u mode(s)\n",
		    rate16 >> 16, ((rate16 & 0xffff) * 1000) >> 16, interval, ticks, fLogicalW, fLogicalH, n);
	}
	OSSafeReleaseNULL(refresh);
	OSSafeReleaseNULL(color);
	OSSafeReleaseNULL(timings);
	OSSafeReleaseNULL(colors);
}

/*
 * 2026-12-19: kern.sweet_fb_relock. 1: measure the panel's refresh again (even when locked: the boot-time measurement
 * can be wrong, relish20 locked to 41 Hz on an 89.7 Hz panel); N >= 4000: take N us as the period (vsyncprobe's
 * figure) and keep the timer's ticks at the frame's start. Then the timer runs at it and IOMFBDisplayRefresh is
 * republished; backboardd reads that when it starts, so respring after (killall backboardd). Reads back the period
 * in us (0: not locked). Nothing happens with boot-arg sweetfb_vsync (a fixed rate).
 */
static int
sysctl_sweet_fb_relock SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = sweet_fb_te != NULL ? (int)(sweet_fb_period_ns / 1000) : 0;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL || v <= 0 || sweet_fb_vsync_arg) {
		return err;
	}
	if (v >= 4000) {
		if (v > 50000) {
			return EINVAL;
		}
		if (sweet_fb_te == NULL && !sweet_fb_measure_refresh_retry(false)) {
			/* not even the registers: a plain timer at that rate */
			sweet_fb_vsync_us = (uint32_t)v;
			sweet_fb_period_ns = (uint64_t)v * 1000;
		} else {
			sweet_fb_period_ns = (uint64_t)v * 1000;
			sweet_fb_vsync_us = (uint32_t)v;
		}
		char why[64];
		snprintf(why, sizeof(why), "set by hand to %d us", v);
		sweet_fb_refresh_note(why);
	} else if (!sweet_fb_measure_refresh_retry(true)) {
		IOLog("SWEET FB: relock: not measured (%s)\n", sweet_fb_refresh_why);
		return 0;
	} else {
		sweet_fb_vsync_us = (uint32_t)(sweet_fb_period_ns / 1000);
	}
	IOLog("SWEET FB: relock: vsync %u us\n", sweet_fb_vsync_us);
	if (gSweetCLCD != NULL) {
		gSweetCLCD->publishRefresh();
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_relock, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_fb_relock, "I", "SweetFramebuffer: 1 = measure the panel refresh again; N >= 4000 = N us (2026-12-19)");

#if !XNU_TARGET_OS_OSX
/*
 * relish96: the size iOS draws at, without a reboot. The device tree's answers (canvas size, display scale), the frame buffers' layout,
 * the pipes' scaling and the CPU path's column table all follow; the panel keeps its own mode. Only screens iOS has layouts for.
 * backboardd, SpringBoard and the apps read the size when they start, so the caller resprings (relish-userland/ios/settings).
 */
static const struct { uint32_t w, h, scale; } sweet_fb_sizes[] = {
	{ 828, 1792, 2 }, { 1125, 2436, 3 }, { 1179, 2556, 3 },
	{ 1290, 2796, 3 }, { 1320, 2868, 3 },   /* relish97: iPhone 14 Pro Max, 16 Pro Max */
};

int
AppleCLCD::setLogicalSize(uint32_t w, uint32_t h, uint32_t scale)
{
	const uint32_t pitch = (w * 4 + 63) & ~63u;
	if (!fScaleUp || fColMap == NULL || fPresentLock == NULL || !sweet_fbflip.ok || !sweet_fbscale.on || w >= fWidth || h >= fHeight ||
	    (uint64_t)pitch * h > (uint64_t)fRowBytes * fHeight) {
		return ENOTSUP;
	}
	IOLockLock(fPresentLock);
	if (!fbflip_wait(50)) {
		IOLockUnlock(fPresentLock);
		return EBUSY;
	}
	IOLockLock(fLock);
	const uint32_t ow = fLogicalW, oh = fLogicalH;
	fDirty = false;                         /* the old size's frames are not shown any more */
	fLayerMask = 0;
	bzero(fLayers, sizeof(fLayers));
	if (fCompose != NULL) {
		IOFreeData(fCompose, fComposeBytes);
	}
	if (fComposeX != NULL) {
		IOFreeData(fComposeX, fComposeXBytes);
	}
	fCompose = NULL;
	fComposeX = NULL;
	fComposeBytes = fComposeXBytes = 0;
	fLogicalW = sweet_fb_logical_w = w;
	fLogicalH = sweet_fb_logical_h = h;
	for (uint32_t x = 0; x < fWidth; x++) {
		fColMap[x] = (uint16_t)(((uint64_t)x * w) / fWidth);
	}
	/* the buffer that is not shown: black, at the new pitch; the pipes go over to the new size with the flip to it */
	const unsigned back = fbflip_cpu_free();
	bzero((void *)sweet_fbflip.cpu[back], (size_t)pitch * h);
	__asm__ volatile ("dsb sy" ::: "memory");
	sweet_fbscale.lw = w;
	sweet_fbscale.lh = h;
	sweet_fbscale.half = (w + 1) / 2;
	sweet_fbscale.pitch = pitch;
	sweet_fbscale.programmed = false;
	IOLockUnlock(fLock);
	if (!sweet_mdss_resting) {              /* off: with the first flip after */
		fbvid_drop(&fbvid_next);
		fbflip_program(back);
		(void)fbflip_wait(50);
	}
	IOLockUnlock(fPresentLock);
	IOService *node = getProvider();
	if (node != NULL) {
		node->setProperty("canvas-width", &w, sizeof(w));
		node->setProperty("canvas-height", &h, sizeof(h));
	}
	IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
	if (chosen != NULL) {
		chosen->setProperty("display-scale", &scale, sizeof(scale));
		chosen->release();
	}
	publishRefresh();
	IOLog("SWEET FB: iOS draws at %ux%u @%ux (was %ux%u)%s\n", w, h, scale, ow, oh, chosen == NULL ? "; no /chosen" : "");
	return 0;
}

static int
sysctl_sweet_fb_size SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	char s[32];
	snprintf(s, sizeof(s), "%ux%u", sweet_fb_logical_w, sweet_fb_logical_h);
	int err = sysctl_handle_string(oidp, s, sizeof(s), req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	s[sizeof(s) - 1] = 0;
	for (unsigned i = 0; i < sizeof(sweet_fb_sizes) / sizeof(sweet_fb_sizes[0]); i++) {
		char t[32];
		snprintf(t, sizeof(t), "%ux%u", sweet_fb_sizes[i].w, sweet_fb_sizes[i].h);
		if (strncmp(s, t, sizeof(t)) == 0) {
			if (sweet_fb_sizes[i].w == sweet_fb_logical_w) {
				return 0;
			}
			return gSweetCLCD == NULL ? ENODEV : gSweetCLCD->setLogicalSize(sweet_fb_sizes[i].w, sweet_fb_sizes[i].h,
			    sweet_fb_sizes[i].scale);
		}
	}
	return EINVAL;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_size, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_fb_size, "A", "the size iOS draws at: 828x1792, 1125x2436, 1179x2556, 1290x2796 or 1320x2868; respring after a change");
#endif

#if XNU_TARGET_OS_OSX
/*
 * relish118: the tables presentRotated draws with, for a desktop of lw x lh: panel pixel (px, py) shows fCompose[fRotA[px] + fRotB[py]], or black
 * where one of them is SWEET_FB_BORDER. As large as it fits, in the middle, turned by fRot (2560x1440 on 3120x1440: pixel for pixel).
 * Under the present lock, or before anything is drawn.
 */
void
AppleCLCD::fitPanel(uint32_t lw, uint32_t lh)
{
	const uint32_t aw = fRot ? fHeight : fWidth, ah = fRot ? fWidth : fHeight;       /* the panel as the desktop lies on it */
	const bool tall = (uint64_t)lw * ah <= (uint64_t)lh * aw;
	const uint32_t ow = tall ? (uint32_t)((uint64_t)lw * ah / lh) : aw, oh = tall ? ah : (uint32_t)((uint64_t)lh * aw / lw);
	const uint32_t x0 = (aw - ow) / 2, y0 = (ah - oh) / 2;
	for (uint32_t i = 0; i < fWidth; i++) {
		if (fRot == 0) {
			fRotA[i] = i < x0 || i >= x0 + ow ? SWEET_FB_BORDER : (uint32_t)((uint64_t)(i - x0) * lw / ow);
		} else {
			const uint32_t y = fRot == 1 ? fWidth - 1 - i : i;
			fRotA[i] = y < y0 || y >= y0 + oh ? SWEET_FB_BORDER : (uint32_t)((uint64_t)(y - y0) * lh / oh) * lw;
		}
	}
	for (uint32_t i = 0; i < fHeight; i++) {
		if (fRot == 0) {
			fRotB[i] = i < y0 || i >= y0 + oh ? SWEET_FB_BORDER : (uint32_t)((uint64_t)(i - y0) * lh / oh) * lw;
		} else {
			const uint32_t x = fRot == 1 ? i : fHeight - 1 - i;
			fRotB[i] = x < x0 || x >= x0 + ow ? SWEET_FB_BORDER : (uint32_t)((uint64_t)(x - x0) * lw / ow);
		}
	}
	fNative = ow == aw && oh == ah;
}

/*
 * 2026-12-14: the desktop takes a new size (dock, undock, DP mode change). Under the present lock, so no compose runs
 * with the old buffers; fCompose and fComposeX are allocated again at the new size by the next compose.
 */
void
AppleCLCD::applyDisplayMode(uint32_t w, uint32_t h)
{
	const unsigned sc = !fExt;
	IOLockLock(fPresentLock);
	IOLockLock(fLock);
	uint32_t ow = fLogicalW, oh = fLogicalH;
	if (w != fLogicalW || h != fLogicalH) {
		if (fCompose != NULL) {
			IOFreeData(fCompose, fComposeBytes);
		}
		if (fComposeX != NULL) {
			IOFreeData(fComposeX, fComposeXBytes);
		}
		fCompose = NULL;
		fComposeX = NULL;
		fComposeBytes = fComposeXBytes = 0;
		sweet_fbdp.last = NULL;
		fLogicalW = w;
		fLogicalH = h;
		if (!fExt) {
			sweet_fb_logical_w = w;
			sweet_fb_logical_h = h;
		}
		if (fRotA != NULL) {
			fitPanel(w, h);
		}
		fDirty = fLayerMask != 0;       /* the screen's layers again, at the new size */
	} else {
		fDirty = fLayerMask != 0;       /* relish106: another refresh, same size: fbdp_layout blacked both buffers; relish118: or the panel again */
	}
	sweet_fbdp_swapped = mach_absolute_time();
	IOLockUnlock(fLock);
	IOLockUnlock(fPresentLock);
	IOLog("SWEET FB: desktop %ux%u -> %ux%u (%s)\n", ow, oh, w, h, fExt ? "monitor" : "panel");
}

/* hotplug notification (type 0) to every client that asked for it: WindowServer reads the modes again */
void
AppleCLCD::notifyHotplug(uint64_t a0, uint64_t a1)
{
	uint64_t values[2] = { a0, a1 };
	unsigned sent = 0;
	IOLockLock(fLock);
	for (unsigned int i = 0; i < fClients->getCount(); i++) {
		IOMobileFramebufferUserClient *client = (IOMobileFramebufferUserClient *)fClients->getObject(i);
		if (client->fFunc[SWEET_FB_NOTIFY_HOTPLUG] != 0) {
			client->notify(SWEET_FB_NOTIFY_HOTPLUG, values, 2);
			sent++;
		}
	}
	IOLockUnlock(fLock);
	IOLog("SWEET FB: hotplug notification (%llu, %llu) to %u client(s)\n", a0, a1, sent);
}

/* relish106: undocked: the frame the worker is at has ended, the cursor's pipes are off, and the GPU no longer reaches the DP buffers (one is the panel's memory) */
static void
sweet_fbdp_quiet(void)
{
	AppleCLCD *fb = gSweetMon != NULL ? gSweetMon : gSweetCLCD;
	if (fb != NULL && fb->fPresentLock != NULL) {
		IOLockLock(fb->fPresentLock);
		fbdpc_off();
		fbdp_gpu_drop(0);
		IOLockUnlock(fb->fPresentLock);
	}
}

/* the monitor is there or gone (kern.sweet_fb_dp_on), or has the mode that was chosen for it (retimed) */
static void
sweet_fbdp_changed(int on, bool retimed)
{
	AppleCLCD *fb = gSweetCLCD, *mon = gSweetMon;
	if (fb == NULL) {
		return;
	}
	if (!on) {
		sweet_fbdp_want_id = 0;
		if (mon != NULL) {
			mon->fPlugged = false;
			mon->notifyHotplug(0, 0);
			IOLockLock(mon->fLock);
			mon->fPowerOff = true;          /* no SwapWait for frames nobody shows */
			mon->fDirty = mon->fHeld = false;
			mon->fLayerMask = 0;
			IOLockWakeup(mon->fLock, &mon->fShownSwapID, false);
			IOLockUnlock(mon->fLock);
		}
		fb->applyDisplayMode(fb->fLogicalW, fb->fLogicalH);     /* the same: drawn again */
		sweet_hid_set_screen(fb->fRot, fb->fLogicalW, fb->fLogicalH);
		return;
	}
	if (mon == NULL) {
		return;
	}
	uint32_t w = sweet_fbdp_w, h = sweet_fbdp_h;
	bool same = false;
	if (sweet_fbdp_want_id >= SWEET_FBDP_ID0 && sweet_fbdp_want_id < SWEET_FBDP_ID0 + sweet_fbdp_nmodes) {
		const struct sweet_fbdp_modeent *m = &sweet_fbdp_modes[sweet_fbdp_want_id - SWEET_FBDP_ID0];
		same = m->w == w && m->h == h && m->mhz == sweet_fbdp_mhz;
	}
	if (same) {
		sweet_fbdp_want_id = 0;
	}
	if (sweet_fbdp_nmodes == 0) {           /* no list from dpaux: the one on the link */
		sweet_fbdp_modes[0].w = w;
		sweet_fbdp_modes[0].h = h;
		sweet_fbdp_modes[0].mhz = sweet_fbdp_mhz;
		sweet_fbdp_modes[0].pref = true;
		sweet_fbdp_nmodes = 1;
	}
	if (!retimed) {
		/* QuartzCore starts with the preferred mode, then WindowServer sets the one that was chosen for this monitor before */
		for (unsigned i = 0; i < sweet_fbdp_nmodes; i++) {
			if (sweet_fbdp_modes[i].pref) {
				w = sweet_fbdp_modes[i].w;
				h = sweet_fbdp_modes[i].h;
				break;
			}
		}
		mon->applyDisplayMode(w, h);
		mon->publishMonitor();
		mon->publishRefresh();
		IOLockLock(mon->fLock);
		mon->fPowerOff = false;
		IOLockUnlock(mon->fLock);
		mon->fPlugged = true;
		mon->notifyHotplug(1, 0);
	} else {
		mon->applyDisplayMode(mon->fLogicalW, mon->fLogicalH);
		mon->publishRefresh();
	}
	sweet_hid_set_screen(0, mon->fLogicalW, mon->fLogicalH);
	mon->tickSoon();
}

/* who the monitor is, as an IOMobileFramebuffer on a Mac says it (SkyLight's virtual displays use the same keys) */
void
AppleCLCD::publishMonitor(void)
{
	OSDictionary *attr = OSDictionary::withCapacity(8), *prod = OSDictionary::withCapacity(8);
	if (attr != NULL && prod != NULL && sweet_fbdp_mon.v[7] != 0) {
		const uint32_t *v = sweet_fbdp_mon.v;
		OSString *name = OSString::withCString(sweet_fbdp_mon.name[0] != 0 ? sweet_fbdp_mon.name : "Monitor");
		OSString *ven = OSString::withCString(sweet_fbdp_mon.ven);
		if (name != NULL) {
			prod->setObject("ProductName", name);
		}
		if (ven != NULL) {
			prod->setObject("ManufacturerID", ven);
		}
		sweet_fb_number(prod, "LegacyManufacturerID", v[0]);
		sweet_fb_number(prod, "ProductID", v[1]);
		sweet_fb_number(prod, "SerialNumber", v[2]);
		sweet_fb_number(prod, "WeekOfManufacture", v[3]);
		sweet_fb_number(prod, "YearOfManufacture", v[4]);
		attr->setObject("ProductAttributes", prod);
		sweet_fb_number(attr, "MaxHorizontalImageSize", v[5]);
		sweet_fb_number(attr, "MaxVerticalImageSize", v[6]);
		sweet_fb_number(attr, "NativeFormatHorizontalPixels", fLogicalW);
		sweet_fb_number(attr, "NativeFormatVerticalPixels", fLogicalH);
		setProperty("DisplayAttributes", attr);
		setProperty("IOMFBUUID", sweet_fbdp_mon.uuid);
		OSSafeReleaseNULL(name);
		OSSafeReleaseNULL(ven);
	}
	OSSafeReleaseNULL(attr);
	OSSafeReleaseNULL(prod);
}

/* the monitor's service: no memory of its own (frames go into the DP buffers, fbdp_*), its own size, clients and swaps; the present lock is the panel's,
 * which everything that lays out or leaves the DP buffers takes */
bool
AppleCLCD::startMonitor(AppleCLCD *panel)
{
	fLock = IOLockAlloc();
	fPresentLock = panel->fPresentLock;
	fClients = OSArray::withCapacity(4);
	fWorkLoop = panel->fWorkLoop;
	fSurface = panel->fSurface;             /* the default surface: not drawn */
	if (fLock == NULL || fClients == NULL) {
		return false;
	}
	fVsync = IOTimerEventSource::timerEventSource(this, &AppleCLCD::monitorTick);
	if (fVsync == NULL || fWorkLoop->addEventSource(fVsync) != kIOReturnSuccess) {
		return false;
	}
	fWidth = fLogicalW = 1920;
	fHeight = fLogicalH = 1080;
	fRowBytes = fWidth * 4;
	fFlushTicks = 1;
	fPowerOff = true;
	fConsolePaused = true;                  /* nothing of the console's is there */
	setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient");
	setProperty("external", true);
	publishAlignment();
	publishRefresh();
	gSweetMon = this;
	registerService();
	IOLog("SWEET FB: a display for the dock's monitor (external, not plugged in)\n");
	return true;
}

/* the monitor's vsync, while there is one: at its rate, on a grid */
void
AppleCLCD::monitorTick(OSObject *owner, IOTimerEventSource *sender)
{
	const unsigned sc = 0;          /* the monitor */
	AppleCLCD *fb = (AppleCLCD *)owner;
	static uint64_t next;
	if (!sweet_fbdp_active()) {
		return;                         /* sweet_fbdp_changed starts it again */
	}
	const uint32_t mhz = sweet_fbdp_mhz >= 24000 && sweet_fbdp_mhz <= 240000 ? sweet_fbdp_mhz : 60000;
	uint64_t period = 0, now = mach_absolute_time();
	nanoseconds_to_absolutetime(1000000000000ull / mhz, &period);
	if (sweet_fbdp_on) {
		const uint64_t count = ++fb->fVsyncCount;
		uint64_t values[6] = {
			(uint32_t)count, (uint32_t)(count >> 32),
			(uint32_t)now, (uint32_t)(now >> 32),
			(uint32_t)period, (uint32_t)(period >> 32),
		};
		IOLockLock(fb->fLock);
		for (unsigned int i = 0; i < fb->fClients->getCount(); i++) {
			((IOMobileFramebufferUserClient *)fb->fClients->getObject(i))->notify(SWEET_FB_NOTIFY_VSYNC, values, 6);
		}
		if (!fb->fPowerOff) {
			fb->lookAgainLocked(now);
			if (fb->fDirty && !fb->heldLocked()) {
				thread_wakeup((event_t)&sweet_fbdp_worker_wake);        /* one that waited for its drawing, or for the mode */
			} else if (!fb->fDirty && sweet_fbdp_desk.moved) {
				fbdp_late_drawing(fb);
			}
		}
		IOLockUnlock(fb->fLock);
	}
	now = mach_absolute_time();
	next = (next == 0 || next + period < now || next > now + 2 * period) ? now + period : next + period;
	while (next <= now) {
		next += period;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(next - now, &ns);
	sender->setTimeoutUS((uint32_t)(ns / 1000) + 1);
}

static int
sweet_fbdp_parse_uints(const char *s, uint32_t *v, unsigned max)
{
	unsigned n = 0;
	while (*s != 0 && n < max) {
		while (*s != 0 && (*s < '0' || *s > '9')) {
			s++;
		}
		if (*s == 0) {
			break;
		}
		uint64_t x = 0;
		while (*s >= '0' && *s <= '9') {
			x = x * 10 + (uint64_t)(*s - '0');
			if (x > 0xffffffffull) {
				return -1;
			}
			s++;
		}
		v[n++] = (uint32_t)x;
	}
	return (int)n;
}

/*
 * kern.sweet_fb_dp_modes: the monitor modes dpaux can drive, "WxH@mHz" each, "*" after the EDID's preferred one,
 * separated by spaces (written by dpaux before it turns the DP desktop on; read back the same way).
 */
static int
sysctl_sweet_fb_dp_modes SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[SWEET_FBDP_MODES * 24 + 1];
	int at = 0;
	for (unsigned i = 0; i < sweet_fbdp_nmodes && at < (int)sizeof(buf) - 24; i++) {
		at += snprintf(buf + at, sizeof(buf) - (size_t)at, "%s%ux%u@%u%s", i ? " " : "", sweet_fbdp_modes[i].w,
		    sweet_fbdp_modes[i].h, sweet_fbdp_modes[i].mhz, sweet_fbdp_modes[i].pref ? "*" : "");
	}
	buf[at] = 0;
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, buf, (size_t)at + 1);
	}
	char in[SWEET_FBDP_MODES * 24 + 1];
	size_t len = req->newlen < sizeof(in) - 1 ? req->newlen : sizeof(in) - 1;
	int err = SYSCTL_IN(req, in, len);
	if (err != 0) {
		return err;
	}
	in[len] = 0;
	struct sweet_fbdp_modeent list[SWEET_FBDP_MODES];
	unsigned n = 0;
	const char *p = in;
	while (*p != 0 && n < SWEET_FBDP_MODES) {
		uint32_t v[3];
		const char *tok = p;
		while (*p != 0 && *p != ' ' && *p != ',' && *p != ';' && *p != '\n') {
			p++;
		}
		char one[32];
		size_t tl = (size_t)(p - tok) < sizeof(one) - 1 ? (size_t)(p - tok) : sizeof(one) - 1;
		memcpy(one, tok, tl);
		one[tl] = 0;
		while (*p == ' ' || *p == ',' || *p == ';' || *p == '\n') {
			p++;
		}
		if (tl == 0 || sweet_fbdp_parse_uints(one, v, 3) != 3) {
			continue;
		}
		if (v[0] < 320 || v[1] < 200 || v[0] > 4096 || v[1] > 4096 || v[2] < 24000 || v[2] > 240000) {
			continue;
		}
		list[n].w = v[0];
		list[n].h = v[1];
		list[n].mhz = v[2];
		list[n].pref = strchr(one, '*') != NULL;
		n++;
	}
	memcpy(sweet_fbdp_modes, list, sizeof(list[0]) * n);
	sweet_fbdp_nmodes = n;
	sweet_fbdp_want_id = 0;
	IOLog("SWEET FB: DP: %u monitor mode(s) from dpaux\n", n);
	if (sweet_fbdp_on && gSweetMon != NULL) {
		gSweetMon->publishRefresh();
		gSweetMon->notifyHotplug(1, 0);
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_modes, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_dp_modes, "A", "SweetFramebuffer DP: monitor modes dpaux drives, WxH@mHz (* = preferred)");

/*
 * kern.sweet_fb_dp_mode: "W H mHz [2 mixers: 1]", the mode dpaux is about to drive (before kern.sweet_fb_dp_on=1; the DP buffers
 * are laid out for it and kern.sweet_fb_dp shows where). Written while the DP desktop is on (a retime): frames are
 * held until dpaux turns it on again with the new timing; the panel stays off and WindowServer is not told.
 */
static int
sysctl_sweet_fb_dp_mode SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[48];
	int n = snprintf(buf, sizeof(buf), "%u %u %u", sweet_fbdp_w, sweet_fbdp_h, sweet_fbdp_mhz);
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, buf, (size_t)n + 1);
	}
	char in[48];
	size_t len = req->newlen < sizeof(in) - 1 ? req->newlen : sizeof(in) - 1;
	int err = SYSCTL_IN(req, in, len);
	if (err != 0) {
		return err;
	}
	in[len] = 0;
	uint32_t v[4] = { 0, 0, 0, 0 };
	if (sweet_fbdp_parse_uints(in, v, 4) < 3 || v[3] > 1 || (v[3] && v[0] % 4 != 0) || v[2] < 24000 || v[2] > 240000) {
		return EINVAL;
	}
	AppleCLCD *fb = gSweetCLCD;
	if (fb == NULL || fb->fPresentLock == NULL) {
		return ENODEV;
	}
	int was = sweet_fbdp_on;
	if (was) {
		sweet_fbdp_retiming = 1;        /* the DP desktop keeps the frames (never the panel) while held */
		sweet_fbdp_on = 0;
	}
	fbpan_leave(60000);             /* relish107: until kern.sweet_fb_dp_on says more */
	IOLockLock(fb->fPresentLock);
	fbpan_home();
	IOLockUnlock(fb->fPresentLock);
	IOLock *lock = gSweetMon != NULL && gSweetMon->fPresentLock != NULL ? gSweetMon->fPresentLock : fb->fPresentLock;
	IOLockLock(lock);               /* relish130: the monitor's buffers are under the monitor's lock */
	bool ok = fbdp_layout(v[0], v[1]);
	if (ok) {
		sweet_fbdp_mhz = v[2];
		sweet_fbdp_dual = v[3];
	}
	IOLockUnlock(lock);
	if (!ok) {
		if (was) {
			sweet_fbdp_retiming = 0;
			sweet_fbdp_on = 1;      /* the old timing is still on the link: carry on */
		}
		return EINVAL;
	}
	IOLog("SWEET FB: DP: mode %ux%u %u.%03u Hz%s\n", v[0], v[1], v[2] / 1000, v[2] % 1000,
	    was ? " (retime: frames held until kern.sweet_fb_dp_on=1)" : "");
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_mode, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_dp_mode, "A", "SweetFramebuffer DP: the mode on the link, W H mHz");

/* kern.sweet_fb_dp_want: "ID W H mHz" of the mode WindowServer picked that the link does not have yet, "0" when
 * none (relish-dockd retimes with dpaux); any write clears it */
static int
sysctl_sweet_fb_dp_want SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[64];
	int n;
	uint32_t id = sweet_fbdp_want_id;
	if (id >= SWEET_FBDP_ID0 && id < SWEET_FBDP_ID0 + sweet_fbdp_nmodes) {
		const struct sweet_fbdp_modeent *m = &sweet_fbdp_modes[id - SWEET_FBDP_ID0];
		n = snprintf(buf, sizeof(buf), "%u %u %u %u", id, m->w, m->h, m->mhz);
	} else {
		n = snprintf(buf, sizeof(buf), "0");
	}
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, buf, (size_t)n + 1);
	}
	sweet_fbdp_want_id = 0;
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_want, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_dp_want, "A", "SweetFramebuffer DP: the mode WindowServer asked for (ID W H mHz) or 0");

/* relish119: kern.sweet_fb_desk: "W H mHz", the mode chosen for the monitor last (0 0 0: none since the start). dpaux docks in it straight away if the monitor has it */
static int
sysctl_sweet_fb_desk SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[48];
	int n = snprintf(buf, sizeof(buf), "%u %u %u", sweet_fbdp_chosen[0], sweet_fbdp_chosen[1], sweet_fbdp_chosen[2]);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_desk, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_desk, "A", "SweetFramebuffer: the monitor's mode chosen last, W H mHz");

/* kern.sweet_fb_dp_monitor: "maker product serial week year widthcm heightcm|SAM|UUID|name" from the EDID (dpaux, before the monitor is plugged in) */
static int
sysctl_sweet_fb_dp_monitor SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, sweet_fbdp_mon.name, strnlen(sweet_fbdp_mon.name, sizeof(sweet_fbdp_mon.name) - 1) + 1);
	}
	char in[200];
	size_t len = req->newlen < sizeof(in) - 1 ? req->newlen : sizeof(in) - 1;
	int err = SYSCTL_IN(req, in, len);
	if (err != 0) {
		return err;
	}
	in[len] = 0;
	char *part[4] = { in, NULL, NULL, NULL };
	for (unsigned i = 1; i < 4; i++) {
		char *bar = strchr(part[i - 1], '|');
		if (bar == NULL) {
			return EINVAL;
		}
		*bar = 0;
		part[i] = bar + 1;
	}
	uint32_t v[7] = { 0 };
	if (sweet_fbdp_parse_uints(part[0], v, 7) != 7) {
		return EINVAL;
	}
	memcpy(sweet_fbdp_mon.v, v, sizeof(v));
	strlcpy(sweet_fbdp_mon.ven, part[1], sizeof(sweet_fbdp_mon.ven));
	strlcpy(sweet_fbdp_mon.uuid, part[2], sizeof(sweet_fbdp_mon.uuid));
	strlcpy(sweet_fbdp_mon.name, part[3], sizeof(sweet_fbdp_mon.name));
	sweet_fbdp_mon.v[7] = 1;
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_dp_monitor, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_dp_monitor, "A", "SweetFramebuffer DP: who the monitor is, from its EDID");

/* kern.sweet_fb_hotplug: "A0 A1" publishes the modes again and sends a hotplug notification with these values (a
 * test: how WindowServer takes a mode list change) */
static int
sysctl_sweet_fb_hotplug SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (req->newptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, "", 1);
	}
	char in[48];
	size_t len = req->newlen < sizeof(in) - 1 ? req->newlen : sizeof(in) - 1;
	int err = SYSCTL_IN(req, in, len);
	if (err != 0) {
		return err;
	}
	in[len] = 0;
	uint32_t v[2] = { 1, 0 };
	(void)sweet_fbdp_parse_uints(in, v, 2);
	if (gSweetMon == NULL) {
		return ENODEV;
	}
	gSweetMon->publishRefresh();
	gSweetMon->notifyHotplug(v[0], v[1]);
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_hotplug, CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_hotplug, "A", "SweetFramebuffer: publish the modes and send a hotplug notification, A0 A1");
#endif

void
AppleCLCD::publishAlignment(void)
{
	OSDictionary *align = OSDictionary::withCapacity(1), *stride = OSDictionary::withCapacity(1);
	OSNumber *n64 = OSNumber::withNumber(64ULL, 32);
	if (align != NULL && stride != NULL && n64 != NULL) {
		align->setObject("PlaneBaseAlignmentLinear", n64);
		stride->setObject("StrideLinearHorizontal", n64);
		setProperty("DisplayPipePlaneBaseAlignment", align);
		setProperty("DisplayPipeStrideRequirements", stride);
	}
	OSSafeReleaseNULL(align);
	OSSafeReleaseNULL(stride);
	OSSafeReleaseNULL(n64);
}

/* From the first macOS GUI swap: the kernel video console stops drawing over the GUI. */
void
AppleCLCD::pauseConsole(void)
{
	if (!fConsolePaused) {
		fConsolePaused = true;
		sweet_bootpic_stop();           /* the GUI draws from here on: the boot picture is not put back */
		/*
		 * 2026-12-11 (Relish): on both OSes the first GUI present owns scanout: the video console stops drawing
		 * (verbose boot text stops at the GUI instead of painting over it); serial, the persistent log and panic
		 * output stay. Boot-arg sweetconsole_gui=1 keeps drawing over the GUI (old iOS -v behaviour).
		 */
		uint32_t over_gui = 0;
		(void)PE_parse_boot_argn("sweetconsole_gui", &over_gui, sizeof(over_gui));
		if (!over_gui) {
			sweet_console_muted = 1;
			IOLog("SWEET FB: video console muted on first GUI swap\n");
		}
#if XNU_TARGET_OS_OSX
		if (fPixels != 0 && fRowBytes != 0 && fHeight != 0) {
			/* Discard the boot console's last pixels before the first GUI swap. */
			bzero((void *)fPixels, (size_t)fRowBytes * fHeight);
			if (fSurface != NULL && fSurface->memory != NULL) {
				fSurface->memory->performOperation(kIOMemoryIncoherentIOStore, 0, fSurface->memory->getLength());
			}
			__asm__ volatile ("dsb sy" ::: "memory");
		}
#else
		int quiet = 0;
		if (PE_parse_boot_argn("sweetfb_noconsole", &quiet, sizeof(quiet)) && quiet != 0) {
			/* Not PE_initialize_console(kPEDisableScreen): its console switch
			 * writes the read-only-late cons_ops_index and panics. */
			sweet_console_muted = 1;
		}
#endif
	}
}

/*
 * 0171: are all 64 alpha samples of this layer's source rectangle 255? Each sampled row is cache-invalidated
 * on its own (the GPU wrote it), not the whole surface.
 */
static bool
sweet_fb_layer_opaque(SweetSurface *s, const uint8_t *a)
{
	int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
	int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
	uintptr_t src = s->kernelAddress();
	if (sw <= 0 || sh <= 0) {
		sw = (int32_t)s->width;
		sh = (int32_t)s->height;
	}
	if (src == 0 || s->memory == NULL || s->bytesPerElement != 4 || s->elementWidth != 1 || s->elementHeight != 1 ||
	    sx < 0 || sy < 0 || sx + sw > (int32_t)s->width || sy + sh > (int32_t)s->height ||
	    (uint64_t)s->offset + (uint64_t)(sy + sh - 1) * sweet_fb_bpr(s) + (uint64_t)(sx + sw) * 4 > s->memory->getLength()) {
		return false;
	}
	for (int32_t j = 0; j < 8; j++) {
		uint64_t off = (uint64_t)s->offset + (uint64_t)(sy + (sh * (2 * j + 1)) / 16) * sweet_fb_bpr(s) + (uint64_t)sx * 4;
		s->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)sw * 4);
		const uint32_t *row = (const uint32_t *)(src + off);
		for (int32_t i = 0; i < 8; i++) {
			if ((row[(sw * (2 * i + 1)) / 16] >> 24) != 255u) {
				return false;
			}
		}
	}
	return true;
}

/*
 * 0172: is layer l opaque? The flag byte rec[0x467 + l] (kern_SwapSetLayer flag bit 9) is set on the game's
 * Metal layer only, whose alpha is not all 255 (Subway Surfers: 255:61 mid:3): read as CoreAnimation's "opaque"
 * (alpha ignored). Boot-arg sweetfbopaqueflag=0 ignores the byte (alpha samples only).
 */
static bool
sweet_fb_layer_is_opaque(const uint8_t *rec, uint32_t l, SweetSurface *s)
{
	if (sweet_fb_opaque_flag && rec[0x467 + l] != 0) {
		return true;
	}
	return s != NULL && sweet_fb_layer_opaque(s, rec + 0x64 + 16 * l);
}

/* 0172: one CP_BLIT: a source rectangle (24.8 fixed, inclusive) scaled onto a panel rectangle [px0,px1) x [py0,py1) */
struct sweet_fb_blit {
	uint64_t src;
	uint32_t sw, sh, spitch;
	uint32_t sx0, sx1, sy0, sy1;
	uint32_t px0, px1, py0, py1;
};

/*
 * 0172: a layer's part [x0,x1) x [y0,y1) of the logical display (inside its rect b) as a blit: the matching part
 * of its source rect a, the panel pixels presentScaled's rounding gives that logical part. False: empty.
 */
static bool
sweet_fb_part(const AppleCLCD *fb, uint64_t src, SweetSurface *s, int32_t sx, int32_t sy, int32_t aw, int32_t ah,
    int32_t dx, int32_t dy, int32_t w, int32_t h, int32_t x0, int32_t y0, int32_t x1, int32_t y1, struct sweet_fb_blit *o)
{
	if (x1 <= x0 || y1 <= y0) {
		return false;
	}
	/* hardware scaling: the buffers are logical-sized, so the blit is 1:1 */
	const uint32_t tw = sweet_fbscale.on ? fb->fLogicalW : fb->fWidth, th = sweet_fbscale.on ? fb->fLogicalH : fb->fHeight;
	o->px0 = (uint32_t)(((uint64_t)x0 * tw + fb->fLogicalW - 1) / fb->fLogicalW);
	o->px1 = (uint32_t)(((uint64_t)x1 * tw + fb->fLogicalW - 1) / fb->fLogicalW);
	o->py0 = (uint32_t)(((uint64_t)y0 * th + fb->fLogicalH - 1) / fb->fLogicalH);
	o->py1 = (uint32_t)(((uint64_t)y1 * th + fb->fLogicalH - 1) / fb->fLogicalH);
	o->px1 = o->px1 > tw ? tw : o->px1;
	o->py1 = o->py1 > th ? th : o->py1;
	if (o->px1 <= o->px0 || o->py1 <= o->py0) {
		return false;
	}
	o->src = src;
	o->sw = s->width;
	o->sh = s->height;
	o->spitch = sweet_fb_bpr(s);
	/* source edges in 1/256 pixel; the end is inclusive as before ((sx + aw - 1) << 8 for the whole layer) */
	o->sx0 = (uint32_t)(sx * 256 + (int32_t)(((int64_t)(x0 - dx) * aw * 256) / w));
	o->sx1 = (uint32_t)(sx * 256 + (int32_t)(((int64_t)(x1 - dx) * aw * 256) / w) - 256);
	o->sy0 = (uint32_t)(sy * 256 + (int32_t)(((int64_t)(y0 - dy) * ah * 256) / h));
	o->sy1 = (uint32_t)(sy * 256 + (int32_t)(((int64_t)(y1 - dy) * ah * 256) / h) - 256);
	if ((int32_t)o->sx1 < (int32_t)o->sx0) {
		o->sx1 = o->sx0;
	}
	if ((int32_t)o->sy1 < (int32_t)o->sy0) {
		o->sy1 = o->sy0;
	}
	return true;
}

/* 0185: are all 64 alpha samples of the layer 0 (rows cache-invalidated): nothing of it would show */
static bool
sweet_fb_layer_transparent(SweetSurface *s, const uint8_t *a)
{
	int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
	int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
	uintptr_t src = s->kernelAddress();
	if (sw <= 0 || sh <= 0) {
		sw = (int32_t)s->width;
		sh = (int32_t)s->height;
	}
	if (src == 0 || s->memory == NULL || s->bytesPerElement != 4 || sx < 0 || sy < 0 || sx + sw > (int32_t)s->width ||
	    sy + sh > (int32_t)s->height ||
	    (uint64_t)s->offset + (uint64_t)(sy + sh - 1) * sweet_fb_bpr(s) + (uint64_t)(sx + sw) * 4 > s->memory->getLength()) {
		return false;
	}
	for (int32_t j = 0; j < 8; j++) {
		uint64_t off = (uint64_t)s->offset + (uint64_t)(sy + (sh * (2 * j + 1)) / 16) * sweet_fb_bpr(s) + (uint64_t)sx * 4;
		s->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)sw * 4);
		const uint32_t *row = (const uint32_t *)(src + off);
		for (int32_t i = 0; i < 8; i++) {
			if ((row[(sw * (2 * i + 1)) / 16] >> 24) != 0) {
				return false;
			}
		}
	}
	return true;
}

/*
 * 0236/0239: the island in the layer's top band (the top 1/16 of its source rect, every 2nd row, every 4th pixel,
 * rows cache-invalidated). 0237 counted only opaque (alpha >= 0xf0) black (RGB sum <= 48) pixels. 0239: the
 * island is a pill, and copying its bounding box unblended showed the transparent corners as a black rectangle.
 * It is now cut into up to SWEET_FB_ISLAND_STRIPS horizontal strips, each only as wide as the island in its rows,
 * so the rounded ends are drawn as a fine staircase over the game. In source pixels, ends exclusive.
 */
#define SWEET_FB_ISLAND_STRIPS  16      /* blits[] on the stack: 4 + 3 * 16 */
struct sweet_fb_island {
	int32_t n;
	int32_t y0[SWEET_FB_ISLAND_STRIPS], y1[SWEET_FB_ISLAND_STRIPS];
	int32_t x0[SWEET_FB_ISLAND_STRIPS], x1[SWEET_FB_ISLAND_STRIPS];     /* x0 == x1: nothing in the strip */
};

static bool
sweet_fb_top_band_box(SweetSurface *s, const uint8_t *a, struct sweet_fb_island *isl)
{
	int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
	int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
	uintptr_t src = s->kernelAddress();
	isl->n = 0;
	if (sw <= 0 || sh <= 0) {
		sw = (int32_t)s->width;
		sh = (int32_t)s->height;
	}
	if (src == 0 || s->memory == NULL || s->bytesPerElement != 4 || sx < 0 || sy < 0 || sx + sw > (int32_t)s->width ||
	    sy + sh > (int32_t)s->height ||
	    (uint64_t)s->offset + (uint64_t)(sy + sh - 1) * sweet_fb_bpr(s) + (uint64_t)(sx + sw) * 4 > s->memory->getLength()) {
		return false;
	}
	enum { ROWS = 128 };
	int16_t rmin[ROWS], rmax[ROWS];
	int32_t band = sh / 16, nrows = 0, first = -1, last = -1;
	band = band > 2 * ROWS ? 2 * ROWS : band;
	for (int32_t y = 0; y < band; y += 2, nrows++) {
		uint64_t off = (uint64_t)s->offset + (uint64_t)(sy + y) * sweet_fb_bpr(s) + (uint64_t)sx * 4;
		s->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)sw * 4);
		const uint32_t *row = (const uint32_t *)(src + off);
		int32_t lo = -1, hi = -1;
		for (int32_t x = 0; x < sw; x += 4) {
			uint32_t p = row[x];
			if ((p >> 24) >= 0xf0 && ((p >> 16) & 0xff) + ((p >> 8) & 0xff) + (p & 0xff) <= 48) {
				lo = lo < 0 ? x : lo;
				hi = x;
			}
		}
		rmin[nrows] = (int16_t)lo;
		rmax[nrows] = (int16_t)hi;
		if (lo >= 0) {
			first = first < 0 ? nrows : first;
			last = nrows;
		}
	}
	if (first < 0) {
		return false;
	}
	int32_t rows = last - first + 1;
	int32_t per = (rows + SWEET_FB_ISLAND_STRIPS - 1) / SWEET_FB_ISLAND_STRIPS;
	for (int32_t r = first; r <= last; r += per) {
		int32_t lo = sw, hi = -1;
		for (int32_t q = r; q < r + per && q <= last; q++) {
			if (rmin[q] >= 0) {
				lo = rmin[q] < lo ? rmin[q] : lo;
				hi = rmax[q] > hi ? rmax[q] : hi;
			}
		}
		int32_t k = isl->n++;
		isl->y0[k] = sy + 2 * r;
		isl->y1[k] = sy + 2 * (r + per < last + 1 ? r + per : last + 1);
		isl->x0[k] = hi < 0 ? sx + sw : sx + lo;
		isl->x1[k] = hi < 0 ? sx + sw : sx + (hi + 4 < sw ? hi + 4 : sw);
	}
	return true;
}

/* 0173: of 64 samples of the layer's source rectangle (rows cache-invalidated), how many are black (RGB sum <= 24) */
static uint32_t
sweet_fb_layer_black(SweetSurface *s, const uint8_t *a)
{
	int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
	int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
	uintptr_t src = s->kernelAddress();
	if (sw <= 0 || sh <= 0) {
		sw = (int32_t)s->width;
		sh = (int32_t)s->height;
	}
	if (src == 0 || s->memory == NULL || s->bytesPerElement != 4 || sx < 0 || sy < 0 || sx + sw > (int32_t)s->width ||
	    sy + sh > (int32_t)s->height ||
	    (uint64_t)s->offset + (uint64_t)(sy + sh - 1) * sweet_fb_bpr(s) + (uint64_t)(sx + sw) * 4 > s->memory->getLength()) {
		return 0;
	}
	uint32_t black = 0;
	for (int32_t j = 0; j < 8; j++) {
		uint64_t off = (uint64_t)s->offset + (uint64_t)(sy + (sh * (2 * j + 1)) / 16) * sweet_fb_bpr(s) + (uint64_t)sx * 4;
		s->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)sw * 4);
		const uint32_t *row = (const uint32_t *)(src + off);
		for (int32_t i = 0; i < 8; i++) {
			uint32_t p = row[(sw * (2 * i + 1)) / 16];
			if (((p >> 16) & 0xff) + ((p >> 8) & 0xff) + (p & 0xff) <= 24) {
				black++;
			}
		}
	}
	return black;
}

static uint32_t sweet_fb_black_logged;
static uint32_t sweet_fb_island_logged;   /* 0239 */

static inline bool
fbvid_format(uint32_t f)
{
	return f == 0x34323076u || f == 0x34323066u;            /* '420v', '420f' */
}

/* the IOVA of the surface's byte 0 in the display's window (mapped now if it is new), 0: no */
static uint32_t
fbvid_map(SweetSurface *s)
{
	int free_slot = -1;
	for (unsigned i = 0; i < SWEET_MDPVID_SLOTS; i++) {
		SweetSurface *q = fbvid_slot[i].s;
		if (q == s) {
			fbvid_slot[i].used = ++fbvid_seq;
			return fbvid_slot[i].iova;
		}
		if (q != NULL && (q == fbvid_cur.s || q == fbvid_prev.s || q == fbvid_next.s)) {
			continue;                       /* being scanned */
		}
		if (free_slot < 0 || (fbvid_slot[free_slot].s != NULL && (q == NULL || fbvid_slot[i].used < fbvid_slot[free_slot].used))) {
			free_slot = (int)i;
		}
	}
	const uint64_t len = s->memory->getLength();
	const uint32_t n = (uint32_t)((len + 0xfff) >> 12);
	if (free_slot < 0 || len == 0 || len > (uint64_t)SWEET_MDPVID_PAGES << 12) {
		return 0;
	}
	uint64_t *pa = IONew(uint64_t, n);
	if (pa == NULL) {
		return 0;
	}
	bool ok = true;
	for (uint32_t i = 0; i < n && ok;) {
		IOByteCount seg = 0;
		addr64_t p = s->memory->getPhysicalSegment((uint64_t)i << 12, &seg, kIOMemoryMapperNone);
		ok = p != 0 && (p & 0xfff) == 0 && seg != 0;
		for (uint64_t o = 0; ok && o < seg && i < n; o += 0x1000) {
			pa[i++] = p + o;
		}
	}
	OSSafeReleaseNULL(fbvid_slot[free_slot].s);
	const uint32_t iova = ok ? sweet_mdpvid_map((unsigned)free_slot, pa, n) : 0;
	IODelete(pa, uint64_t, n);
	if (iova != 0) {
		s->retain();
		fbvid_slot[free_slot].s = s;            /* retained: the address is this surface's as long as it is here */
		fbvid_slot[free_slot].iova = iova;
		fbvid_slot[free_slot].used = ++fbvid_seq;
	}
	return iova;
}

/* logical [d, d + n) of size ln onto pn panel pixels, clipped to the panel (even), and the matching part of the source */
static bool
fbvid_axis(int32_t d, int32_t n, uint32_t ln, uint32_t pn, int32_t s, int32_t sn, uint32_t *od, uint32_t *on, uint32_t *os, uint32_t *osn)
{
	int64_t p0 = ((int64_t)d * pn + (int64_t)ln / 2) / ln, p1 = ((int64_t)(d + n) * pn + (int64_t)ln / 2) / ln;
	p0 &= ~1ll;
	p1 = (p1 + 1) & ~1ll;
	int64_t c0 = p0 < 0 ? 0 : p0, c1 = p1 > (int64_t)pn ? (int64_t)pn : p1;
	if (p1 <= p0 || c1 - c0 < 16) {
		return false;
	}
	int64_t s0 = s + (c0 - p0) * sn / (p1 - p0), s1 = s + (c1 - p0) * sn / (p1 - p0);
	s0 = (s0 + 1) & ~1ll;
	s1 &= ~1ll;
	if (s1 - s0 < 16) {
		return false;
	}
	*od = (uint32_t)c0;
	*on = (uint32_t)(c1 - c0);
	*os = (uint32_t)s0;
	*osn = (uint32_t)(s1 - s0);
	return true;
}

/* s (the surface, or the picture it was made from) shown from sx,sy sw x sh at logical dx,dy dw x dh; into fbvid_build */
static bool
fbvid_try(AppleCLCD *fb, SweetSurface *s, int32_t sx, int32_t sy, int32_t sw, int32_t sh, int32_t dx, int32_t dy, int32_t dw,
    int32_t dh, bool full, char *why, size_t whylen)
{
#define FBVID_NO(...)   do { snprintf(why, whylen, __VA_ARGS__); return false; } while (0)
	if (s->memory == NULL || s->planeCount < 2) {
		FBVID_NO("no surface");
	}
	const struct sweet_surface_plane *py = &s->planes[0], *pc = &s->planes[1];
	const uint64_t len = s->memory->getLength();
	if (py->bytesPerElement != 1 || pc->bytesPerElement != 2 || py->bytesPerRow == 0 || pc->bytesPerRow == 0 ||
	    py->bytesPerRow > 0xffff || pc->bytesPerRow > 0xffff || py->width > 4096 || py->height > 4096 || sx < 0 || sy < 0 ||
	    sw <= 0 || sh <= 0 ||
	    (int64_t)sx + sw > (int64_t)py->width || (int64_t)sy + sh > (int64_t)py->height || dw > 16384 || dh > 16384 ||
	    dx < -16384 || dy < -16384 || dx > 16384 || dy > 16384 ||
	    (uint64_t)py->offset + (uint64_t)py->height * py->bytesPerRow > len ||
	    (uint64_t)pc->offset + (uint64_t)((py->height + 1) / 2) * pc->bytesPerRow > len) {
		FBVID_NO("surface %ux%u rows %u/%u, a %d,%d %dx%d", py->width, py->height, py->bytesPerRow, pc->bytesPerRow, sx, sy, sw, sh);
	}
	struct sweet_mdpvid v;
	bzero(&v, sizeof(v));
	if (!fbvid_axis(dx, dw, fb->fLogicalW, fb->fWidth, sx, sw, &v.dx, &v.dw, &v.sx, &v.sw) ||
	    !fbvid_axis(dy, dh, fb->fLogicalH, fb->fHeight, sy, sh, &v.dy, &v.dh, &v.sy, &v.sh)) {
		FBVID_NO("too small: a %dx%d b %d,%d %dx%d", sw, sh, dx, dy, dw, dh);
	}
	/* one pipe: at most 2x down at full width at 460 MHz (measured: the time is the output's pixels up to 3x down) */
	if (v.sw > 2560 || v.sw > 3 * v.dw || v.sh > 2 * v.dh || v.dw > 20 * v.sw || v.dh > 20 * v.sh) {
		FBVID_NO("scale %ux%u -> %ux%u", v.sw, v.sh, v.dw, v.dh);
	}
	if (sweet_mdp_clock(1) != 0) {
		FBVID_NO("display clock not raised");
	}
	const uint32_t iova = fbvid_map(s);
	if (iova == 0) {
		FBVID_NO("surface not mapped (%llu bytes)", len);
	}
	v.src_w = py->width;
	v.src_h = py->height;
	v.y = iova + py->offset;
	v.c = iova + pc->offset;
	v.yp = py->bytesPerRow;
	v.cp = pc->bytesPerRow;
	v.full = s->pixelFormat == 0x34323066u;
	if (!full) {                            /* what the CPU wrote, to memory; the scaler did it for the full picture */
		s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, len);
	}
	sweet_surface_hold(s);
	fbvid_build.s = s;
	fbvid_build.ui = true;
	fbvid_build.v = v;
	return true;
#undef FBVID_NO
}

/* layer l of rec into fbvid_build; false (sweet_fb_video_why): for the CPU path */
static bool
fbvid_prepare(AppleCLCD *fb, const uint8_t *rec, uint32_t l)
{
	fbvid_drop(&fbvid_build);
	if (!sweet_fb_video_hw || !sweet_fb_yuv) {
		snprintf(sweet_fb_video_why, sizeof(sweet_fb_video_why), "switched off");
		return false;
	}
	if (!sweet_fbflip.ok || !sweet_fbscale.on || !sweet_mdpvid_ready()) {
		snprintf(sweet_fb_video_why, sizeof(sweet_fb_video_why), "display not ready for it");
		return false;
	}
	SweetSurface *s = sweet_surface_copy(get32(rec, 0x54 + 4 * l));
	if (s == NULL) {
		snprintf(sweet_fb_video_why, sizeof(sweet_fb_video_why), "no surface");
		return false;
	}
	const uint8_t *a = rec + 0x64 + 16 * l, *b = rec + 0xc4 + 16 * l;
	int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4), sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
	int32_t dx = (int32_t)get32(b, 0), dy = (int32_t)get32(b, 4), dw = (int32_t)get32(b, 8), dh = (int32_t)get32(b, 12);
	if (sw <= 0 || sh <= 0) {
		sw = (int32_t)s->width;
		sh = (int32_t)s->height;
	}
	if (dw <= 0 || dh <= 0) {
		dw = sw;
		dh = sh;
	}
	bool ok = false;
	struct sweet_video_rect from, to;
	SweetSurface *full = fbvid_link_find(s, &from, &to);
	if (full != NULL) {
		/* the part of the copy that is shown, in the picture's pixels */
		const int64_t x0 = (int64_t)sx - to.x, y0 = (int64_t)sy - to.y, x1 = x0 + sw, y1 = y0 + sh;
		if (x0 < 0 || y0 < 0 || x1 > (int64_t)to.w || y1 > (int64_t)to.h) {
			snprintf(sweet_fb_video_full_why, sizeof(sweet_fb_video_full_why), "shows %d,%d %dx%d of a copy written at %u,%u %ux%u",
			    sx, sy, sw, sh, to.x, to.y, to.w, to.h);
		} else {
			const int32_t fx0 = (int32_t)(x0 * from.w / to.w), fx1 = (int32_t)(x1 * from.w / to.w);
			const int32_t fy0 = (int32_t)(y0 * from.h / to.h), fy1 = (int32_t)(y1 * from.h / to.h);
			ok = fbvid_try(fb, full, (int32_t)from.x + fx0, (int32_t)from.y + fy0, fx1 - fx0, fy1 - fy0, dx, dy, dw, dh, true,
			    sweet_fb_video_full_why, sizeof(sweet_fb_video_full_why));
			sweet_fb_video_nfull += ok;
		}
		sweet_surface_unhold(full);
	}
	if (!ok) {
		ok = fbvid_try(fb, s, sx, sy, sw, sh, dx, dy, dw, dh, false, sweet_fb_video_why, sizeof(sweet_fb_video_why));
	}
	s->release();
	return ok;
}

/* 1 shown (queued on the GPU), 0 not for the GPU (the CPU path shows it), -1 the GPU is busy: next vsync */
int
AppleCLCD::presentGPU(const uint8_t *rec)
{
	if (!sweet_fb_metal) {
		return 0;
	}
#if XNU_TARGET_OS_OSX
	if (fExt) {
		return 0;                       /* the monitor's: fbdp_gpu_frame */
	}
#endif
	if (!fScaleUp || !fbgpu_setup(fPhys, (uint64_t)fRowBytes * fHeight)) {
		sweet_fb_stats.gpu_skip[0]++;           /* 0169: why a Metal frame took the CPU path */
		return 0;
	}
	fbflip_setup(fPhys, fRowBytes, (uint64_t)fRowBytes * fHeight, fPixels, fWidth, fHeight, fLogicalW, fLogicalH);
	/*
	 * 2026-11-17 (async flip): the previous frame not on the panel yet no longer blocks the swap (up to 20 ms of
	 * CoreAnimation's render thread, mostly waiting for the panel's next frame start, while the GPU sat idle: 55-63%
	 * busy at 22-29 fps). The frame stays pending (fDirty) and flipFired presents it the moment the flip is taken.
	 */
	const bool settled = fbflip_settled();
	if (!settled && !fbflip_room()) {
		sweet_fbflip.busy++;
		sweet_fbflip.stuck++;
		if (fFlipTimer != NULL) {
			fFlipTimer->setTimeoutUS(500);
			return -1;
		}
		if (!fbflip_wait(20)) {
			return -1;
		}
	}
	pauseConsole();
	/* 0171: the lowest index is the top layer. 0172: up to two layers, the top one opaque */
	uint32_t mask = get32(rec, 0x104), order[SWEET_FB_LAYERS], layers = 0;
	for (uint32_t n = 0; n < SWEET_FB_LAYERS; n++) {
		uint32_t l = sweet_fb_high_on_top ? SWEET_FB_LAYERS - 1 - n : n;      /* 0185: order[0] is the top */
		if ((mask & (1u << l)) && get32(rec, 0x54 + 4 * l) != 0) {
			order[layers++] = l;
		}
	}
	if (layers == 0) {
		sweet_fb_stats.gpu_skip[2]++;
		return 0;
	}
	/* relish56: a video layer goes to the display's own pipe, underneath (as presentComposed draws it) */
	bool video = false;
	for (uint32_t i = 0; i < layers; i++) {
		SweetSurface *s = sweet_surface_copy(get32(rec, 0x54 + 4 * order[i]));
		const bool yuv = s != NULL && fbvid_format(s->pixelFormat);
		OSSafeReleaseNULL(s);
		if (!yuv) {
			continue;
		}
		if (!settled && !fbflip_settled()) {    /* relish111: a video layer waits for the flip before, as with two buffers */
			if (fFlipTimer != NULL) {
				fFlipTimer->setTimeoutUS(500);
			}
			return -1;
		}
		if (!fbvid_prepare(this, rec, order[i])) {
			sweet_fb_stats.gpu_skip[1]++;
			return 0;
		}
		video = true;
		layers--;
		for (uint32_t k = i; k < layers; k++) {
			order[k] = order[k + 1];
		}
		break;
	}
	if (video && layers == 0) {
		/* nothing over it: the UI's pipes off, no blit */
		fbvid_build.ui = false;
		fbvid_next = fbvid_build;
		bzero(&fbvid_build, sizeof(fbvid_build));
		fbflip_program(sweet_fbflip.front);
		if (fFlipTimer != NULL) {
			fFlipTimer->setTimeoutUS(500);
		}
		return 1;
	}
	if (video) {
		const uint8_t *b = rec + 0xc4 + 16 * order[0];
		if (layers > 1 || get32(b, 0) != 0 || get32(b, 4) != 0 ||
		    (get32(b, 8) != 0 && (get32(b, 8) != fLogicalW || get32(b, 12) != fLogicalH))) {
			snprintf(sweet_fb_video_why, sizeof(sweet_fb_video_why), "%u other layers, the first %d,%d %ux%u", layers,
			    (int32_t)get32(b, 0), (int32_t)get32(b, 4), get32(b, 8), get32(b, 12));
			sweet_fb_stats.gpu_skip[1]++;
			return 0;
		}
	}
	struct sweet_fb_island island;
	island.n = 0;
	bool has_island = false;
	/* 0239: the island's strips in logical pixels (rows [ly0, ly1), island [lx0, lx1)) */
	int32_t ly0[SWEET_FB_ISLAND_STRIPS], ly1[SWEET_FB_ISLAND_STRIPS], lx0[SWEET_FB_ISLAND_STRIPS], lx1[SWEET_FB_ISLAND_STRIPS];
	if (layers == 2 && sweet_fb_compose) {
		/* 0185: a top layer with nothing visible (all alpha 0, not flagged opaque): the lower layer alone */
		SweetSurface *top = sweet_surface_copy(get32(rec, 0x54 + 4 * order[0]));
		bool clear = top != NULL && !(sweet_fb_opaque_flag && rec[0x467 + order[0]] != 0) &&
		    sweet_fb_layer_transparent(top, rec + 0x64 + 16 * order[0]);
		/* 0236: a visible island in its top band: drawn as a box over the lower layer (below) */
		has_island = clear && sweet_fb_island && sweet_fb_top_band_box(top, rec + 0x64 + 16 * order[0], &island);
		OSSafeReleaseNULL(top);
		if (has_island) {
			sweet_fb_stats.top_clear++;
			sweet_fb_stats.island++;
		} else if (clear) {
			order[0] = order[1];
			layers = 1;
			sweet_fb_stats.top_clear++;
		}
	}
	if (layers > 2 || (layers == 2 && !sweet_fb_compose)) {
		sweet_fb_stats.gpu_skip[1]++;
		return 0;
	}
	unsigned k = sweet_fbgpu.next;
	if (sweet_fbgpu.fence[k] != 0 && sweet_gpu_wait_fence_ns(sweet_fbgpu.fence[k], 0) != 0) {
		return -1;
	}
	struct sweet_fb_blit blits[4 + 3 * SWEET_FB_ISLAND_STRIPS];
	unsigned nblits = 0;
	int32_t tx0 = 0, ty0 = 0, tx1 = 0, ty1 = 0;     /* the top layer's logical rectangle (clipped) */
	int avoid = -1;
	for (uint32_t i = 0; i < layers; i++) {
		uint32_t l = order[i];
		SweetSurface *s = sweet_surface_copy(get32(rec, 0x54 + 4 * l));
		if (s == NULL || s == fSurface || s->memory == NULL || !sweet_fb_gpu_bgra(s->pixelFormat) ||
		    s->bytesPerElement != 4 || s->elementWidth != 1 || s->elementHeight != 1 || (sweet_fb_bpr(s) & 63) ||
		    (s->offset & 63)) {
			OSSafeReleaseNULL(s);
			sweet_fb_stats.gpu_skip[3]++;
			return 0;
		}
		if (i == 0 && layers == 2 && !has_island && !sweet_fb_layer_is_opaque(rec, l, s)) {
			s->release();
			sweet_fb_stats.gpu_skip[1]++;   /* a translucent top layer: the CPU path blends it */
			return 0;
		}
		const uint8_t *a = rec + 0x64 + 16 * l;
		const uint8_t *b = rec + 0xc4 + 16 * l;
		int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
		int32_t dx = (int32_t)get32(b, 0), dy = (int32_t)get32(b, 4);
		int32_t w = (int32_t)get32(b, 8), h = (int32_t)get32(b, 12);
		if (w <= 0 || h <= 0) {
			w = (int32_t)s->width;
			h = (int32_t)s->height;
		}
		/* 0170: the source rectangle's own size (rect a); the blit scales it onto rect b */
		int32_t aw = (int32_t)get32(a, 8), ah = (int32_t)get32(a, 12);
		if (!sweet_fb_compose || aw <= 0 || ah <= 0) {
			aw = w;
			ah = h;
		}
		if (sx < 0 || sy < 0 || dx < 0 || dy < 0 || aw > (int32_t)s->width - sx || ah > (int32_t)s->height - sy ||
		    w > (int32_t)fLogicalW - dx || h > (int32_t)fLogicalH - dy) {
			OSSafeReleaseNULL(s);
			sweet_fb_stats.gpu_skip[4]++;
			return 0;
		}
		bool busy = false;
		int slot = -1;
		uint64_t src = fbgpu_surface_va(s, &busy, avoid, &slot);
		src += src ? s->offset : 0;
		if (src == 0) {
			s->release();
			if (!busy) {
				sweet_fb_stats.gpu_skip[5]++;
			}
			return busy ? -1 : 0;
		}
		avoid = slot;
		if (i == 0) {
			/* 0173: is the picture the display is about to copy black already? */
			uint32_t black = has_island || video ? 0 : sweet_fb_layer_black(s, a);
			bool game = rec[0x467 + l] != 0;
			if (game) {
				sweet_fb_stats.seen_game++;
			} else {
				sweet_fb_stats.seen_other++;
			}
			if (black >= 16) {
				if (game) {
					sweet_fb_stats.black_game++;
				} else {
					sweet_fb_stats.black_other++;
				}
				/* 0183: the first 40, then every 150th (the first ones had rolled out of the log by the time it was read) */
				uint32_t nb = ++sweet_fb_black_logged;
				if (nb <= 40 || nb % 150 == 0) {
					IOLog("SWEET FB: black at display #%u: swap %u layer %u surface %u (%s, %u layer(s)) %u/64 black\n",
					    nb, get32(rec, 0x50), l, s->id, game ? "game" : "other", layers, black);
					/* every enabled layer of that swap: surface, size, rects, the flag bytes */
					uint32_t m = get32(rec, 0x104);
					for (uint32_t q = 0; q < SWEET_FB_LAYERS; q++) {
						uint32_t qid = get32(rec, 0x54 + 4 * q);
						if (!(m & (1u << q))) {
							continue;
						}
						const uint8_t *qa = rec + 0x64 + 16 * q, *qb = rec + 0xc4 + 16 * q;
						IOLog("SWEET FB:   layer %u surface %u a %d,%d %dx%d b %d,%d %dx%d xform %u flags %02x %02x %02x %02x %02x %02x\n",
						    q, qid, (int32_t)get32(qa, 0), (int32_t)get32(qa, 4), (int32_t)get32(qa, 8), (int32_t)get32(qa, 12),
						    (int32_t)get32(qb, 0), (int32_t)get32(qb, 4), (int32_t)get32(qb, 8), (int32_t)get32(qb, 12),
						    get32(rec, 0x114 + 4 * q), rec[0x2ca + q], rec[0x2cc + q], rec[0x2e3 + q], rec[0x2e5 + q],
						    rec[0x2e6 + q], rec[0x467 + q]);
					}
				}
			}
			/* the top layer whole (0236: only the island's box, mapped from source to logical pixels) */
			tx0 = dx;
			ty0 = dy;
			tx1 = dx + w;
			ty1 = dy + h;
			if (has_island) {
				/* 0239: each strip, mapped with one rounding so neighbouring strips meet exactly */
#define SWEET_LX(v)     (dx + (int32_t)(((int64_t)((v) - sx) * w) / aw))
#define SWEET_LY(v)     (dy + (int32_t)(((int64_t)((v) - sy) * h) / ah))
				tx0 = dx + w;
				tx1 = dx;
				for (int32_t q = 0; q < island.n; q++) {
					ly0[q] = SWEET_LY(island.y0[q]);
					ly1[q] = SWEET_LY(island.y1[q]);
					lx0[q] = SWEET_LX(island.x0[q]);
					lx1[q] = SWEET_LX(island.x1[q]);
					ly0[q] = ly0[q] < dy ? dy : (ly0[q] > dy + h ? dy + h : ly0[q]);
					ly1[q] = ly1[q] < dy ? dy : (ly1[q] > dy + h ? dy + h : ly1[q]);
					lx0[q] = lx0[q] < dx ? dx : (lx0[q] > dx + w ? dx + w : lx0[q]);
					lx1[q] = lx1[q] < dx ? dx : (lx1[q] > dx + w ? dx + w : lx1[q]);
					if (lx1[q] > lx0[q]) {
						tx0 = lx0[q] < tx0 ? lx0[q] : tx0;
						tx1 = lx1[q] > tx1 ? lx1[q] : tx1;
					}
					if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, lx0[q], ly0[q], lx1[q], ly1[q],
					    &blits[nblits])) {
						nblits++;
					}
				}
#undef SWEET_LX
#undef SWEET_LY
				ty0 = island.n ? ly0[0] : dy;
				ty1 = island.n ? ly1[island.n - 1] : dy;
				if (sweet_fb_island_logged < 4 || (sweet_fb_stats.island % 600) == 1) {
					sweet_fb_island_logged++;
					IOLog("SWEET FB: island: %d strips, logical box %d,%d - %d,%d (top layer b %d,%d %dx%d, a %dx%d)\n",
					    island.n, tx0, ty0, tx1, ty1, dx, dy, w, h, aw, ah);
				}
			} else if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, tx0, ty0, tx1, ty1, &blits[nblits])) {
				nblits++;
			}
		} else {
			/*
			 * the bottom layer only where the top one is not: every panel pixel written once, so the panel
			 * never scans the bottom layer where the game is (no black flash between two blits)
			 */
			int32_t bx0 = dx, by0 = dy, bx1 = dx + w, by1 = dy + h;
			if (has_island) {
				/* 0239: above and below the island's rows, then left and right of it in each strip */
				int32_t c2[2][4] = {
					{ bx0, by0, bx1, by1 < ty0 ? by1 : ty0 },
					{ bx0, by0 > ty1 ? by0 : ty1, bx1, by1 },
				};
				for (unsigned c = 0; c < 2; c++) {
					if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, c2[c][0], c2[c][1], c2[c][2],
					    c2[c][3], &blits[nblits])) {
						nblits++;
					}
				}
				for (int32_t q = 0; q < island.n; q++) {
					int32_t r0 = ly0[q] < by0 ? by0 : ly0[q], r1 = ly1[q] > by1 ? by1 : ly1[q];
					int32_t l1 = lx1[q] > lx0[q] ? lx0[q] : bx1;    /* an empty strip: the whole row */
					l1 = l1 > bx1 ? bx1 : l1;
					int32_t rt0 = lx1[q] > lx0[q] ? lx1[q] : bx1;
					rt0 = rt0 < bx0 ? bx0 : rt0;
					if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, bx0, r0, l1, r1, &blits[nblits])) {
						nblits++;
					}
					if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, rt0, r0, bx1, r1, &blits[nblits])) {
						nblits++;
					}
				}
				s->release();
				continue;
			}
			int32_t my0 = by0 > ty0 ? by0 : ty0, my1 = by1 < ty1 ? by1 : ty1;
			int32_t cut[4][4] = {
				{ bx0, by0, bx1, by1 < ty0 ? by1 : ty0 },                       /* above */
				{ bx0, by0 > ty1 ? by0 : ty1, bx1, by1 },                       /* below */
				{ bx0, my0, bx1 < tx0 ? bx1 : tx0, my1 },                       /* left */
				{ bx0 > tx1 ? bx0 : tx1, my0, bx1, my1 },                       /* right */
			};
			for (unsigned c = 0; c < 4; c++) {
				if (sweet_fb_part(this, src, s, sx, sy, aw, ah, dx, dy, w, h, cut[c][0], cut[c][1], cut[c][2],
				    cut[c][3], &blits[nblits])) {
					nblits++;
				}
			}
		}
		s->release();
	}
	if (nblits == 0) {
		sweet_fb_stats.gpu_skip[4]++;
		return 0;
	}
	const unsigned target = sweet_fbflip.ok ? fbflip_free() : 0;
	uint64_t dst = sweet_fbgpu.win + FBGPU_PANEL_OFF + (target < 2 ? target * FBFLIP_SECOND : FBGPU_THIRD_OFF - FBGPU_PANEL_OFF);
	uint64_t border = sweet_fbgpu.win + 2 * FBGPU_IB_BYTES, ts = border + 0x100;
	uint32_t *dw = sweet_fbgpu.ib[k], n = 0;
#define EV(e)           do { dw[n++] = fbgpu_pkt7(0x46, 1); dw[n++] = (e); } while (0)
#define EV_TS(e)        do { dw[n++] = fbgpu_pkt7(0x46, 4); dw[n++] = (e); dw[n++] = (uint32_t)ts; \
	                     dw[n++] = (uint32_t)(ts >> 32); dw[n++] = 0; } while (0)
#define REG(r, v)       do { dw[n++] = fbgpu_pkt4((r), 1); dw[n++] = (v); } while (0)
	EV(0x31);                               /* CACHE_INVALIDATE */
	REG(0xbb08, 0xfffff);                   /* SP_UPDATE_CNTL */
	dw[n++] = fbgpu_pkt7(0x26, 0);          /* CP_WAIT_FOR_IDLE */
	for (unsigned i = 0; i < sizeof(fbgpu_init) / sizeof(fbgpu_init[0]); i++) {
		REG(fbgpu_init[i][0], fbgpu_init[i][1]);
	}
	dw[n++] = fbgpu_pkt4(0xb302, 2);        /* TPL1_GFX_BORDER_COLOR_BASE */
	dw[n++] = (uint32_t)border;
	dw[n++] = (uint32_t)(border >> 32);
	dw[n++] = fbgpu_pkt4(0xb180, 2);        /* TPL1_CS_BORDER_COLOR_BASE */
	dw[n++] = (uint32_t)border;
	dw[n++] = (uint32_t)(border >> 32);
	EV_TS(0x1d);                            /* PC_CCU_FLUSH_COLOR_TS */
	EV(0x19);                               /* PC_CCU_INVALIDATE_COLOR */
	EV(0x31);
	dw[n++] = fbgpu_pkt7(0x26, 0);
	REG(0x8c01, 0);                         /* RB_A2D_PIXEL_CNTL: no blend */
	REG(0x8c00, 0x00f03000);                /* RB_A2D_BLT_CNTL: 8888 UNORM, mask f */
	REG(0x8400, 0x00f03000);                /* GRAS_A2D_BLT_CNTL */
	REG(0xacc0, 0xf180);                    /* SP_A2D_OUTPUT_INFO */
	for (unsigned j = 0; j < nblits; j++) {
		const struct sweet_fb_blit *o = &blits[j];
		dw[n++] = fbgpu_pkt4(0x8405, 2);        /* GRAS_A2D_DEST_TL, _BR (inclusive) */
		dw[n++] = o->px0 | (o->py0 << 16);
		dw[n++] = (o->px1 - 1) | ((o->py1 - 1) << 16);
		dw[n++] = fbgpu_pkt4(0x8401, 4);        /* GRAS_A2D_SRC_XMIN..YMAX, 24.8 fixed, inclusive */
		dw[n++] = o->sx0;
		dw[n++] = o->sx1;
		dw[n++] = o->sy0;
		dw[n++] = o->sy1;
		dw[n++] = fbgpu_pkt4(0xb4c0, 5);        /* TPL1_A2D_SRC_TEXTURE_INFO, SIZE, BASE, PITCH */
		dw[n++] = 0x00500430 | 0x10000;         /* 8888, linear, WXYZ; bilinear */
		dw[n++] = o->sw | (o->sh << 15);
		dw[n++] = (uint32_t)o->src;
		dw[n++] = (uint32_t)(o->src >> 32);
		dw[n++] = o->spitch << 3;
		dw[n++] = fbgpu_pkt4(0xb4ca, 3);        /* TPL1_A2D_SRC_TEXTURE_FLAG_BASE, _PITCH */
		dw[n++] = (uint32_t)o->src;
		dw[n++] = (uint32_t)(o->src >> 32);
		dw[n++] = 0;
		dw[n++] = fbgpu_pkt4(0x8c17, 4);        /* RB_A2D_DEST_BUFFER_INFO, BASE, PITCH (64 B units) */
		dw[n++] = 0x430;
		dw[n++] = (uint32_t)dst;
		dw[n++] = (uint32_t)(dst >> 32);
		dw[n++] = (sweet_fbscale.on ? sweet_fbscale.pitch : fRowBytes) >> 6;
		dw[n++] = fbgpu_pkt4(0x8c20, 3);        /* RB_A2D_DEST_FLAG_BUFFER_BASE, _PITCH */
		dw[n++] = (uint32_t)dst;
		dw[n++] = (uint32_t)(dst >> 32);
		dw[n++] = 0;
		dw[n++] = fbgpu_pkt7(0x2c, 1);          /* CP_BLIT */
		dw[n++] = 3;                            /* BLIT_OP_SCALE */
	}
	EV_TS(0x1d);                            /* PC_CCU_FLUSH_COLOR_TS */
	EV_TS(0x1c);                            /* PC_CCU_FLUSH_DEPTH_TS */
	EV_TS(0x04);                            /* CACHE_FLUSH_TS */
#undef EV
#undef EV_TS
#undef REG
	__asm__ volatile ("dsb sy" ::: "memory");
	uint64_t iova = sweet_fbgpu.win + (uint64_t)k * FBGPU_IB_BYTES;
	bool busy = false;
	uint32_t fence = sweet_gpu_submit_v2(&iova, &n, 1, &busy);
	if (fence == 0) {
		return busy ? -1 : 0;
	}
	sweet_fbgpu.fence[k] = fence;
	sweet_fbgpu.next = k ^ 1;
	if (sweet_fbflip.ok) {
		if (sweet_fbflip.latching) {
			sweet_fbflip.queued++;
		}
		sweet_fbflip.pending = 1u + target;     /* shown once the blit is done (fbflip_settled) */
		sweet_fbflip.pending_fence = fence;
		fbvid_drop(&fbvid_next);
		if (video) {
			fbvid_next = fbvid_build;       /* on screen with this frame (fbflip_program) */
			bzero(&fbvid_build, sizeof(fbvid_build));
		}
		if (fFlipTimer != NULL) {
			fFlipTimer->setTimeoutUS(500);  /* program the flip as soon as the blit is done, not at the next tick */
		}
	}
	if (layers > 1) {
		sweet_fb_stats.top_only++;
	}
	static bool said, said2;
	if (!said || (layers > 1 && nblits > 1 && !said2)) {
		said = true;
		said2 = said2 || (layers > 1 && nblits > 1);
		IOLog("SWEET FB: GPU present: %u layer(s), %u blit(s), first -> panel %u,%u-%u,%u (%u dwords, fence %u)\n",
		    layers, nblits, blits[0].px0, blits[0].py0, blits[0].px1, blits[0].py1, n, fence);
	}
	return 1;
}

/*
 * 0170: alpha of a layer's source rectangle, sampled on an 8x8 grid: how many samples are 0, 255, between.
 * CoreAnimation's surfaces are premultiplied BGRA. An upper layer whose samples are all 0 carries no alpha
 * at all (an opaque Metal drawable may leave it 0): it is drawn opaque, not blended away.
 */
static void
sweet_fb_alpha_samples(const uint8_t *base, uint32_t bpr, int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    uint32_t *zero, uint32_t *full, uint32_t *part)
{
	*zero = *full = *part = 0;
	for (int32_t j = 0; j < 8; j++) {
		const uint32_t *row = (const uint32_t *)(base + (uint64_t)(sy + (sh * (2 * j + 1)) / 16) * bpr);
		for (int32_t i = 0; i < 8; i++) {
			uint32_t alpha = row[sx + (sw * (2 * i + 1)) / 16] >> 24;
			if (alpha == 0) {
				(*zero)++;
			} else if (alpha == 255) {
				(*full)++;
			} else {
				(*part)++;
			}
		}
	}
}

/* premultiplied source-over, one channel pair at a time (a = 1..254) */
static inline uint32_t
sweet_fb_over(uint32_t src, uint32_t dst)
{
	uint32_t inv = 255u - (src >> 24);
	uint32_t rb = (dst & 0x00ff00ffu) * inv;
	uint32_t ag = ((dst >> 8) & 0x00ff00ffu) * inv;
	rb = ((rb + 0x00800080u + ((rb >> 8) & 0x00ff00ffu)) >> 8) & 0x00ff00ffu;
	ag = ((ag + 0x00800080u + ((ag >> 8) & 0x00ff00ffu)) >> 8) & 0x00ff00ffu;
	uint32_t out = rb | (ag << 8);
	/* add the source with per-channel saturation */
	uint32_t sum = 0;
	for (unsigned c = 0; c < 32; c += 8) {
		uint32_t v = ((out >> c) & 0xffu) + ((src >> c) & 0xffu);
		sum |= (v > 255u ? 255u : v) << c;
	}
	return sum;
}

static uint32_t sweet_fb_comp_logged;

/*
 * 2026-11-17: video. iOS 27 hands decoded video (VideoToolbox -> '420v' / '420f' bi-planar YUV 4:2:0, NV12 layout:
 * plane 0 Y, plane 1 interleaved Cb Cr at half size) to the display as its own layer, as an iPhone's display
 * controller scans those out directly; the compositor only took BGRA and skipped it: black video with sound
 * (Safari, local files). Here such a layer is converted to BGRA while it is drawn, scaled like any other layer,
 * opaque. BT.709 (HD and YouTube's default), video range for '420v', full range for '420f'; fixed point x256.
 * Boot-arg sweetfbyuv=0: skip them as before.
 */
#define SWEET_FB_FORMAT_420V            0x34323076u     /* '420v' */
#define SWEET_FB_FORMAT_420F            0x34323066u     /* '420f' */
static uint32_t sweet_fb_yuv_layers;

static inline uint32_t
sweet_fb_clamp8(int32_t v)
{
	return v < 0 ? 0u : v > 255 ? 255u : (uint32_t)v;
}

/* the source rectangle (sx, sy, sw, sh) of an NV12 surface, scaled into (dx, dy, dw, dh) of dst (dstW wide) */
static bool
sweet_fb_draw_nv12(SweetSurface *s, uintptr_t src, int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t dx, int32_t dy, int32_t dw, int32_t dh, uint32_t *dst, uint32_t dstW, uint32_t dstH, uint32_t *colx)
{
	if (!sweet_fb_yuv || (s->pixelFormat != SWEET_FB_FORMAT_420V && s->pixelFormat != SWEET_FB_FORMAT_420F) ||
	    s->planeCount < 2 || s->memory == NULL || src == 0) {
		return false;
	}
	const struct sweet_surface_plane *py = &s->planes[0], *pc = &s->planes[1];
	if (py->bytesPerElement != 1 || pc->bytesPerElement != 2 || py->bytesPerRow == 0 || pc->bytesPerRow == 0 ||
	    sx < 0 || sy < 0 || sw <= 0 || sh <= 0 || sx + sw > (int32_t)py->width || sy + sh > (int32_t)py->height ||
	    (uint64_t)py->offset + (uint64_t)(sy + sh - 1) * py->bytesPerRow + (uint64_t)(sx + sw) > s->memory->getLength() ||
	    (uint64_t)pc->offset + (uint64_t)((sy + sh - 1) / 2) * pc->bytesPerRow + (uint64_t)((sx + sw + 1) / 2) * 2 >
	    s->memory->getLength()) {
		return false;
	}
	bool full = s->pixelFormat == SWEET_FB_FORMAT_420F;
	/* Y' scale and offset; chroma coefficients (BT.709) */
	const int32_t ky = full ? 256 : 298, oy = full ? 0 : 16;
	const int32_t rv = full ? 403 : 459, gu = full ? 48 : 55, gv = full ? 120 : 136, bu = full ? 475 : 541;
	s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, s->memory->getLength());
	const uint8_t *ybase = (const uint8_t *)(src + py->offset), *cbase = (const uint8_t *)(src + pc->offset);
	int32_t x0 = dx < 0 ? 0 : dx, y0 = dy < 0 ? 0 : dy;
	int32_t x1 = dx + dw > (int32_t)dstW ? (int32_t)dstW : dx + dw;
	int32_t y1 = dy + dh > (int32_t)dstH ? (int32_t)dstH : dy + dh;
	for (int32_t x = x0; x < x1; x++) {
		colx[x] = (uint32_t)(sx + (int32_t)(((int64_t)(x - dx) * sw) / dw));
	}
	for (int32_t y = y0; y < y1; y++) {
		int32_t yy = sy + (int32_t)(((int64_t)(y - dy) * sh) / dh);
		const uint8_t *yrow = ybase + (uint64_t)yy * py->bytesPerRow;
		const uint8_t *crow = cbase + (uint64_t)(yy / 2) * pc->bytesPerRow;
		uint32_t *drow = dst + (uint64_t)y * dstW;
		for (int32_t x = x0; x < x1; x++) {
			uint32_t xx = colx[x];
			int32_t c = ky * ((int32_t)yrow[xx] - oy) + 128;
			int32_t u = (int32_t)crow[(xx & ~1u)] - 128, v = (int32_t)crow[(xx & ~1u) + 1] - 128;
			uint32_t r = sweet_fb_clamp8((c + rv * v) >> 8);
			uint32_t g = sweet_fb_clamp8((c - gu * u - gv * v) >> 8);
			uint32_t b = sweet_fb_clamp8((c + bu * u) >> 8);
			drow[x] = 0xff000000u | (r << 16) | (g << 8) | b;
		}
	}
	if (sweet_fb_yuv_layers++ < 4) {
		IOLog("SWEET FB: video layer: surface %u %ux%u '%c%c%c%c' (%s range) drawn at %d,%d %dx%d\n", s->id,
		    py->width, py->height, (char)(s->pixelFormat >> 24), (char)(s->pixelFormat >> 16),
		    (char)(s->pixelFormat >> 8), (char)s->pixelFormat, full ? "full" : "video", dx, dy, dw, dh);
	}
	return true;
}

/*
 * 0170: a frame of two or more layers (or one whose source and destination sizes differ), composed in the
 * cached fCompose from the highest layer index up (0171: the record's layer 0 is the top), then copied once into the panel memory,
 * scaled by fColMap. False: not for this path (present() shows it).
 */
bool
AppleCLCD::presentComposed(const uint8_t *rec, uintptr_t dst, bool force)
{
	if (!sweet_fb_compose) {
		return false;
	}
#if XNU_TARGET_OS_OSX
	/* The macOS mode is panel-native (composed 1:1) or rotated/scaled by presentRotated (2026-11-22). */
	if ((fLogicalW != fWidth || fLogicalH != fHeight) && fRotA == NULL && !fExt) {
		return false;
	}
	if (fRotA != NULL || fExt) {
		force = true;           /* every frame goes through fCompose, one layer or not (DP: always) */
	}
	static uint32_t macosComposeRouteLogged;
	if (macosComposeRouteLogged < 16) {
		macosComposeRouteLogged++;
		IOLog("SWEET FB: macOS native compose swap %u mask %#x panel %ux%u logical %ux%u force %u\n",
		    get32(rec, 0x50), get32(rec, 0x104), fWidth, fHeight, fLogicalW, fLogicalH, force ? 1u : 0u);
	}
#else
	if (!fScaleUp || fColMap == NULL) {
		return false;
	}
#endif
#if XNU_TARGET_OS_OSX
	if (presentTurned(rec, dst != 0 ? dst : fPixels)) {
		return true;
	}
#endif
	/* If the logical frame cannot be scaled into a supplied back buffer, skip the
	 * otherwise-wasted CPU compose and let present() count/do the direct fallback. */
	if (sweet_fbscale.on && dst == 0) {
		return false;
	}
	uint32_t mask = get32(rec, 0x104), layers = 0, topLayer = 0;
	bool scaled = false;
	bool haveTop = false;
	for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
		if ((mask & (1u << l)) && get32(rec, 0x54 + 4 * l) != 0) {
			layers++;
			if (!haveTop || (sweet_fb_high_on_top ? l > topLayer : l < topLayer)) {
				topLayer = l;
				haveTop = true;
			}
			const uint8_t *a = rec + 0x64 + 16 * l, *b = rec + 0xc4 + 16 * l;
			if (get32(a, 8) != 0 && get32(a, 12) != 0 && (get32(a, 8) != get32(b, 8) || get32(a, 12) != get32(b, 12))) {
				scaled = true;
			}
		}
	}
	unsigned composeReason = layers > 2 ? SWEET_FB_COMPOSE_LAYERS3 : SWEET_FB_COMPOSE_OTHER;
	if (layers == 0 || (layers == 1 && !scaled && !force)) {
		return false;
	}
	if (fCompose == NULL) {
		fComposeBytes = (vm_size_t)fLogicalW * fLogicalH * 4;
		fComposeXBytes = (vm_size_t)fLogicalW * 4;
		fCompose = (uint32_t *)IOMallocData(fComposeBytes);
		fComposeX = (uint32_t *)IOMallocData(fComposeXBytes);
		if (fCompose == NULL || fComposeX == NULL) {
			IOLog("SWEET FB: no memory to compose frames: layers pasted as before\n");
			sweet_fb_compose = false;
			return false;
		}
	}
	pauseConsole();
	uint64_t began = mach_absolute_time();
	bzero(fCompose, (size_t)fLogicalW * fLogicalH * 4);
	bool log = sweet_fb_comp_logged < 12 || (sweet_fb_stats.composed == 0 && sweet_fb_comp_logged < 200);
	if (log) {
		sweet_fb_comp_logged++;
	}
	bool first = true;
	/*
	 * 2026-11-17: video layers ('420v'/'420f') go underneath everything: the page above has a transparent hole
	 * where the video shows and draws the playback controls over it (drawn on top, the video hid the controls).
	 * The layers above are then blended even when flagged opaque.
	 */
	uint32_t videoMask = 0;
	bool videoLayerPresent = false;
	for (uint32_t l = 0; l < SWEET_FB_LAYERS && sweet_fb_yuv; l++) {
		uint32_t id = get32(rec, 0x54 + 4 * l);
		if (!(mask & (1u << l)) || id == 0) {
			continue;
		}
		SweetSurface *s = sweet_surface_copy(id);
		if (s == NULL || s == fSurface ||
		    (s->pixelFormat != SWEET_FB_FORMAT_420V && s->pixelFormat != SWEET_FB_FORMAT_420F)) {
			OSSafeReleaseNULL(s);
			continue;
		}
		videoLayerPresent = true;
		const uint8_t *a = rec + 0x64 + 16 * l, *b = rec + 0xc4 + 16 * l;
		int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
		int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
		int32_t dx = (int32_t)get32(b, 0), dy = (int32_t)get32(b, 4);
		int32_t dw = (int32_t)get32(b, 8), dh = (int32_t)get32(b, 12);
		if (sw <= 0 || sh <= 0) {
			sw = (int32_t)s->width;
			sh = (int32_t)s->height;
		}
		if (dw <= 0 || dh <= 0) {
			dw = sw;
			dh = sh;
		}
		if (sweet_fb_draw_nv12(s, s->kernelAddress(), sx, sy, sw, sh, dx, dy, dw, dh, fCompose, fLogicalW,
		    fLogicalH, fComposeX)) {
			videoMask |= 1u << l;
			sweet_fb_stats.comp_opaque++;
			first = false;
		}
		OSSafeReleaseNULL(s);
	}
	if (videoLayerPresent) {
		sweet_fb_video_cpu++;
		composeReason = SWEET_FB_COMPOSE_VIDEO;
	}
	for (uint32_t n = 0; n < SWEET_FB_LAYERS; n++) {
		/* 0185: drawn bottom first: layer 0 first when the higher index is on top (0171: the reverse) */
		uint32_t l = sweet_fb_high_on_top ? n : SWEET_FB_LAYERS - 1 - n;
		uint32_t id = get32(rec, 0x54 + 4 * l);
		if (!(mask & (1u << l)) || id == 0) {
			continue;
		}
		const uint8_t *a = rec + 0x64 + 16 * l, *b = rec + 0xc4 + 16 * l;
		int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
		int32_t sw = (int32_t)get32(a, 8), sh = (int32_t)get32(a, 12);
		int32_t dx = (int32_t)get32(b, 0), dy = (int32_t)get32(b, 4);
		int32_t dw = (int32_t)get32(b, 8), dh = (int32_t)get32(b, 12);
		SweetSurface *s = sweet_surface_copy(id);
		uintptr_t src = s != NULL ? s->kernelAddress() : 0;
		if (s != NULL && (sw <= 0 || sh <= 0)) {
			sw = (int32_t)s->width;
			sh = (int32_t)s->height;
		}
		if (dw <= 0 || dh <= 0) {
			dw = sw;
			dh = sh;
		}
		if (videoMask & (1u << l)) {
			OSSafeReleaseNULL(s);          /* drawn first, underneath (above) */
			continue;
		}
		bool ok = s != NULL && s != fSurface && src != 0 && s->memory != NULL && s->elementWidth == 1 &&
		    s->elementHeight == 1 && (s->bytesPerElement == 4 || s->bytesPerElement == 0) && sx >= 0 && sy >= 0 &&
		    sw > 0 && sh > 0 && sx + sw <= (int32_t)s->width && sy + sh <= (int32_t)s->height &&
		    (uint64_t)s->offset + (uint64_t)(sy + sh - 1) * sweet_fb_bpr(s) + (uint64_t)(sx + sw) * 4 <= s->memory->getLength();
		uint32_t zero = 0, full = 0, part = 0;
		bool blend = false;
		if (ok) {
			s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, s->memory->getLength());
			const uint8_t *base = (const uint8_t *)(src + s->offset);
			sweet_fb_alpha_samples(base, sweet_fb_bpr(s), sx, sy, sw, sh, &zero, &full, &part);
			/* 0172: a layer flagged opaque is copied, its alpha ignored */
			bool flagged = sweet_fb_opaque_flag && rec[0x467 + l] != 0 && videoMask == 0;
			blend = !first && !flagged && (full != 64 || videoMask != 0);   /* over video: always per pixel */
			if (l == topLayer && blend && composeReason != SWEET_FB_COMPOSE_VIDEO) {
				composeReason = SWEET_FB_COMPOSE_TRANSLUCENT;
			}
			if (!first && !flagged && zero == 64) {
				/* 0185: an upper layer with nothing visible is left out (0170 drew it opaque: black) */
				sweet_fb_stats.comp_skipped++;
				OSSafeReleaseNULL(s);
				continue;
			}
			/* destination clipped to the logical display; each kept column/row maps back to the source */
			int32_t x0 = dx < 0 ? 0 : dx, y0 = dy < 0 ? 0 : dy;
			int32_t x1 = dx + dw > (int32_t)fLogicalW ? (int32_t)fLogicalW : dx + dw;
			int32_t y1 = dy + dh > (int32_t)fLogicalH ? (int32_t)fLogicalH : dy + dh;
			if (x1 <= x0 || y1 <= y0) {
				x1 = x0;
				y1 = y0;                /* off the display: nothing to draw */
			}
			for (int32_t x = x0; x < x1; x++) {
				fComposeX[x] = (uint32_t)(sx + (int32_t)(((int64_t)(x - dx) * sw) / dw));
			}
			for (int32_t y = y0; y < y1; y++) {
				const uint32_t *srow = (const uint32_t *)(base +
				    (uint64_t)(sy + (int32_t)(((int64_t)(y - dy) * sh) / dh)) * sweet_fb_bpr(s));
				uint32_t *drow = fCompose + (uint64_t)y * fLogicalW;
				if (!blend) {
					if (sw == dw) {
						memcpy(drow + x0, srow + fComposeX[x0], (size_t)(x1 - x0) * 4);
					} else {
						for (int32_t x = x0; x < x1; x++) {
							drow[x] = srow[fComposeX[x]];
						}
					}
					continue;
				}
				for (int32_t x = x0; x < x1; x++) {
					uint32_t p = srow[fComposeX[x]];
					uint32_t alpha = p >> 24;
					if (alpha == 255u) {
						drow[x] = p;
					} else if (alpha != 0) {
						drow[x] = sweet_fb_over(p, drow[x]);
					}
				}
			}
			if (blend) {
				sweet_fb_stats.comp_blend++;
			} else {
				sweet_fb_stats.comp_opaque++;
			}
			first = false;
		} else {
			sweet_fb_stats.comp_skipped++;
		}
		if (log) {
			/* per-layer flag bytes as kern_SwapSetLayer sets them (NOTES 2026-10-17), transform */
			IOLog("SWEET FB: compose swap %u layer %u surface %u %ux%u fmt 0x%x bpe %u bpr %u a %d,%d %dx%d b %d,%d %dx%d "
			    "xform %u flags %02x %02x %02x %02x %02x %02x alpha 0:%u 255:%u mid:%u -> %s\n",
			    get32(rec, 0x50), l, id, s ? s->width : 0, s ? s->height : 0, s ? s->pixelFormat : 0,
			    s ? s->bytesPerElement : 0, s ? sweet_fb_bpr(s) : 0, sx, sy, sw, sh, dx, dy, dw, dh,
			    get32(rec, 0x114 + 4 * l), rec[0x2ca + l], rec[0x2cc + l], rec[0x2e3 + l], rec[0x2e5 + l],
			    rec[0x2e6 + l], rec[0x467 + l], zero, full, part, !ok ? "skipped" : blend ? "blended" : "opaque");
		}
		OSSafeReleaseNULL(s);
	}
	/* a GPU blit of an earlier frame still running would land on top of this one later */
	for (unsigned k = 0; k < 2; k++) {
		if (sweet_fbgpu.fence[k] != 0 && sweet_gpu_wait_fence_ns(sweet_fbgpu.fence[k], 0) != 0) {
			sweet_fb_stats.comp_gpu_wait++;
			(void)sweet_gpu_wait_fence_ns(sweet_fbgpu.fence[k], 50000000ull);
		}
	}
	if (sweet_fbscale.on) {
		/* hardware scaling: the hidden buffer takes the logical frame as it is; the pipes scale it */
		for (uint32_t ly = 0; ly < fLogicalH; ly++) {
			memcpy((void *)(dst + (uint64_t)ly * sweet_fbscale.pitch), fCompose + (uint64_t)ly * fLogicalW, (size_t)fLogicalW * 4);
		}
		sweet_fb_stats.composed++;
		sweet_fb_stats.comp_time += mach_absolute_time() - began;
		sweet_fb_compose_record(composeReason, began);
		return true;
	}
#if XNU_TARGET_OS_OSX
	if (fExt || sweet_fbdp_has_panel()) {
		/* 2026-12-14: never onto the panel while docked (its memory may be the second DP buffer); during a retime nothing is drawn */
		if (fExt) {
			sweet_fbdp.last = fCompose;
			(void)fbdp_present(fCompose, fLogicalW, fLogicalH);
		}
		sweet_fb_stats.composed++;
		sweet_fb_stats.comp_time += mach_absolute_time() - began;
		sweet_fb_compose_record(composeReason, began);
		return true;
	}
	if (fRotA != NULL) {
		presentRotated(dst != 0 ? dst : fPixels);
		sweet_fb_stats.composed++;
		sweet_fb_stats.comp_time += mach_absolute_time() - began;
		sweet_fb_compose_record(composeReason, began);
		return true;
	}
#endif
	for (uint32_t py = 0; py < fHeight; py++) {
		uint32_t ly = (uint32_t)(((uint64_t)py * fLogicalH) / fHeight);
		const uint32_t *srow = fCompose + (uint64_t)ly * fLogicalW;
		uint32_t *drow = (uint32_t *)((dst != 0 ? dst : fPixels) + (uint64_t)py * fRowBytes);
		for (uint32_t px = 0; px < fWidth; px++) {
			uint32_t lx;
#if XNU_TARGET_OS_OSX
			lx = fColMap != NULL ? fColMap[px] : px;
#else
			lx = fColMap[px];
#endif
			drow[px] = srow[lx];
		}
	}
	sweet_fb_stats.composed++;
	sweet_fb_stats.comp_time += mach_absolute_time() - began;
	sweet_fb_compose_record(composeReason, began);
	return true;
}

#if XNU_TARGET_OS_OSX
/*
 * relish125: the usual frame on the phone's own screen, a desktop of the panel's size lying on its side and perhaps the cursor over it, straight from
 * WindowServer's surface into the panel. presentComposed went over the 18 MB four times (zeros into fCompose, the surface out of the caches, the copy
 * into fCompose, the turned copy by tables, a pixel at a time): 13 to 24 ms a frame, 25 frames a second with a window moving (move-prof.sh, 1230-120335).
 * Here it is the caches and one copy, 16 rows at a time: blocks of 2x2 pixels in general registers (the kernel keeps off the vector ones), 16 panel pixels = one 64-byte
 * line of the write-combined panel at a time. Where the cursor is, pixels come from a small picture made first, so it never blinks.
 * False: some other frame, nothing drawn. The present lock is held.
 */
#define FBTURN_CURSOR   256u
static int sweet_fb_turn_on = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_fb_turn, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fb_turn_on, 0, "relish125: macOS's usual frame straight from its surface to the panel");
static uint64_t sweet_fb_turn_n, sweet_fb_turn_clean, sweet_fb_turn_copy, sweet_fb_turn_max, sweet_fb_turn_not;

static int
sysctl_sweet_fb_turn_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char b[160];
	uint64_t c = 0, w = 0, m = 0;
	const uint64_t n = sweet_fb_turn_n ? sweet_fb_turn_n : 1;
	absolutetime_to_nanoseconds(sweet_fb_turn_clean / n, &c);
	absolutetime_to_nanoseconds(sweet_fb_turn_copy / n, &w);
	absolutetime_to_nanoseconds(sweet_fb_turn_max, &m);
	int k = snprintf(b, sizeof(b), "%llu frames: caches %llu us, copy %llu us, longest together %llu us; %llu others", sweet_fb_turn_n, c / 1000, w / 1000,
	    m / 1000, sweet_fb_turn_not);
	return SYSCTL_OUT(req, b, (size_t)k + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_turn_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_fb_turn_stats, "A",
    "relish125: frames copied that way since the start, and what they took");

static inline uint32_t sweet_fb_over(uint32_t src, uint32_t dst);

bool
AppleCLCD::presentTurned(const uint8_t *rec, uintptr_t dst)
{
	fTurned = false;
	const uint32_t W = fWidth, H = fHeight, mask = get32(rec, 0x104);
	if (!sweet_fb_turn_on || fExt || fRotA == NULL || (fRot != 1 && fRot != 3) || !fNative || fLogicalW != H || fLogicalH != W || (W & 15) || (H & 1) ||
	    dst == 0 || (dst & 7) || (fRowBytes & 7) || sweet_fbscale.on || sweet_fbdp_has_panel()) {
		sweet_fb_turn_not++;
		return false;
	}
	uint32_t at[2] = { 0, 0 }, layers = 0;
	for (uint32_t i = 0; i < SWEET_FB_LAYERS; i++) {
		if ((mask & (1u << i)) && get32(rec, 0x54 + 4 * i) != 0) {
			if (layers < 2) {
				at[layers] = i;
			}
			layers++;
		}
	}
	const bool two = layers == 2;
	if (layers < 1 || layers > 2) {
		sweet_fb_turn_not++;
		return false;
	}
	const uint32_t low = two && !sweet_fb_high_on_top ? at[1] : at[0], high = low == at[0] ? at[1] : at[0];
	struct fbdp_layer d = {}, c = {};
	if (fbdp_layer_get(this, rec, low, &d) != FBDPG_SHOWN) {
		sweet_fb_turn_not++;
		return false;
	}
	bool ok = d.dx == 0 && d.dy == 0 && d.w == fLogicalW && d.h == fLogicalH && d.s->kernelAddress() != 0 && (d.pitch & 7) == 0 &&
	    ((d.s->offset + d.sx * 4) & 7) == 0;
	if (ok && two) {
		ok = fbdp_layer_get(this, rec, high, &c) == FBDPG_SHOWN && c.w <= FBTURN_CURSOR && c.h <= FBTURN_CURSOR && c.s->kernelAddress() != 0;
	}
	static uint32_t *over;                  /* the cursor on what is under it; under the present lock */
	static uint8_t *strip;                  /* 16 rows of the desktop */
	if (ok && two && over == NULL) {
		over = (uint32_t *)IOMallocData(FBTURN_CURSOR * FBTURN_CURSOR * 4);
		ok = over != NULL;
	}
	if (ok && strip == NULL) {
		strip = (uint8_t *)IOMallocData((vm_size_t)H * 4 * 16);         /* the panel's size does not change */
		ok = strip != NULL;
	}
	if (!ok) {
		OSSafeReleaseNULL(c.s);
		d.s->release();
		sweet_fb_turn_not++;
		return false;
	}
	pauseConsole();
	const uint64_t t0 = mach_absolute_time();
	/* the GPU drew it past our caches */
	const uint64_t from = (uint64_t)d.s->offset + (uint64_t)d.sy * d.pitch;
	d.s->memory->performOperation(kIOMemoryIncoherentIOFlush, from, MIN((uint64_t)d.h * d.pitch, d.s->memory->getLength() - from));
	const uint8_t *base = (const uint8_t *)d.s->kernelAddress() + from + (uint64_t)d.sx * 4;
	const uint64_t t1 = mach_absolute_time();
	/* the cursor's place on the desktop, cut to it: [cx0, cx1) x [cy0, cy1) */
	int32_t cx0 = 0, cx1 = 0, cy0 = 0, cy1 = 0;
	if (two) {
		cx0 = MAX(c.dx, 0);
		cy0 = MAX(c.dy, 0);
		cx1 = MIN(c.dx + (int32_t)c.w, (int32_t)fLogicalW);
		cy1 = MIN(c.dy + (int32_t)c.h, (int32_t)fLogicalH);
		if (cx1 <= cx0 || cy1 <= cy0) {
			cx0 = cx1 = cy0 = cy1 = 0;
		}
		c.s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, c.s->memory->getLength());
		const uint8_t *cb = (const uint8_t *)c.s->kernelAddress() + c.s->offset;
		for (int32_t y = cy0; y < cy1; y++) {
			const uint32_t *under = (const uint32_t *)(base + (uint64_t)y * d.pitch);
			const uint32_t *p = (const uint32_t *)(cb + (uint64_t)(c.sy + (uint32_t)(y - c.dy)) * c.pitch) + c.sx;
			for (int32_t x = cx0; x < cx1; x++) {
				const uint32_t v = p[x - c.dx], alpha = v >> 24;
				over[(uint32_t)(y - cy0) * FBTURN_CURSOR + (uint32_t)(x - cx0)] = c.opaque || alpha == 255u ? v : alpha == 0 ? under[x] : sweet_fb_over(v, under[x]);
			}
		}
	}
	/*
	 * Panel pixel (px, py) shows the desktop's (x, y): fRot 1: x = py, y = W - 1 - px; fRot 3: x = H - 1 - py, y = px (fitPanel).
	 * A strip of 16 panel columns = 16 rows of the desktop, read along; two panel rows at a time.
	 */
	const bool one = fRot == 1;
	for (uint32_t px = 0; px < W; px += 16) {
		const uint8_t *r[16];
		int32_t ymin = (int32_t)W, ymax = -1;
		for (uint32_t k = 0; k < 16; k++) {
			const int32_t y = one ? (int32_t)(W - 1 - px - k) : (int32_t)(px + k);
			/* the surface is mapped uncached here: whole rows at a time first, the turning reads the cache */
			memcpy(strip + (uint64_t)k * H * 4, base + (uint64_t)y * d.pitch, (size_t)H * 4);
			r[k] = strip + (uint64_t)k * H * 4;
			ymin = MIN(ymin, y);
			ymax = MAX(ymax, y);
		}
		const bool near = cy1 > ymin && cy0 <= ymax;
		uint8_t *to = (uint8_t *)dst + (uint64_t)px * 4;
		for (uint32_t py = 0; py < H; py += 2) {
			const uint32_t x = one ? py : H - 2 - py;       /* the left one of the two desktop columns */
			uint64_t *a = (uint64_t *)(to + (uint64_t)py * fRowBytes), *b = (uint64_t *)(to + (uint64_t)(py + 1) * fRowBytes);
			uint64_t u[8], v[8];
			for (uint32_t k = 0; k < 8; k++) {
				const uint64_t p = *(const uint64_t *)(r[2 * k] + (uint64_t)x * 4), q = *(const uint64_t *)(r[2 * k + 1] + (uint64_t)x * 4);
				u[k] = (p & 0xffffffffull) | q << 32;                   /* column x */
				v[k] = p >> 32 | (q & 0xffffffff00000000ull);           /* column x + 1 */
			}
			if (near && (int32_t)x + 2 > cx0 && (int32_t)x < cx1) {
				for (uint32_t k = 0; k < 16; k++) {
					const int32_t y = one ? (int32_t)(W - 1 - px - k) : (int32_t)(px + k);
					if (y < cy0 || y >= cy1) {
						continue;
					}
					const uint32_t *o = over + (uint32_t)(y - cy0) * FBTURN_CURSOR;
					if ((int32_t)x >= cx0) {
						((uint32_t *)u)[k] = o[(int32_t)x - cx0];
					}
					if ((int32_t)x + 1 >= cx0 && (int32_t)x + 1 < cx1) {
						((uint32_t *)v)[k] = o[(int32_t)x + 1 - cx0];
					}
				}
			}
			for (uint32_t k = 0; k < 8; k++) {
				a[k] = one ? u[k] : v[k];
			}
			for (uint32_t k = 0; k < 8; k++) {
				b[k] = one ? v[k] : u[k];
			}
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	const uint64_t t2 = mach_absolute_time();
	sweet_fb_turn_n++;
	sweet_fb_turn_clean += t1 - t0;
	sweet_fb_turn_copy += t2 - t1;
	sweet_fb_turn_max = MAX(sweet_fb_turn_max, t2 - t0);
	sweet_fb_stats.composed++;
	sweet_fb_stats.comp_time += t2 - t0;
	sweet_fb_compose_record(two ? SWEET_FB_COMPOSE_TRANSLUCENT : SWEET_FB_COMPOSE_OTHER, t0);
	OSSafeReleaseNULL(c.s);
	d.s->release();
	fTurned = true;
	return true;
}
#endif

/*
 * macOS (2026-11-22): the composed logical frame onto the panel, rotated and scaled up (nearest neighbour) by the
 * tables start() made. In 64x32 panel tiles, so the logical pixels a tile reads (a few rows of fCompose, columns
 * when rotated) stay in the cache, and every panel row is written 256 bytes at a time.
 */
void
AppleCLCD::presentRotated(uintptr_t dst)
{
	enum { TW = 64, TH = 32 };
	for (uint32_t ty = 0; ty < fHeight; ty += TH) {
		const uint32_t yend = ty + TH < fHeight ? ty + TH : fHeight;
		for (uint32_t tx = 0; tx < fWidth; tx += TW) {
			const uint32_t xend = tx + TW < fWidth ? tx + TW : fWidth;
			for (uint32_t py = ty; py < yend; py++) {
				uint32_t *drow = (uint32_t *)(dst + (uint64_t)py * fRowBytes);
				if (fRotB[py] == SWEET_FB_BORDER) {
					bzero(drow + tx, (size_t)(xend - tx) * 4);
					continue;
				}
				const uint32_t *src = fCompose + fRotB[py];
				if (fNative) {
					for (uint32_t px = tx; px < xend; px++) {
						drow[px] = src[fRotA[px]];
					}
				} else {
					for (uint32_t px = tx; px < xend; px++) {
						drow[px] = fRotA[px] == SWEET_FB_BORDER ? 0 : src[fRotA[px]];
					}
				}
			}
		}
	}
}

void
AppleCLCD::present(const uint8_t *rec)
{
	uint32_t mask = get32(rec, 0x104);
#if XNU_TARGET_OS_OSX
	if (fRotA != NULL || fExt || sweet_fbdp_has_panel()) {
		return;                 /* rotated/scaled or docked: only presentComposed can draw it */
	}
#endif


	pauseConsole();
	uint64_t cpuBegan = mach_absolute_time();
	unsigned activeLayers = 0, topLayer = 0;
	bool haveTop = false;
	for (uint32_t l = 0; l < SWEET_FB_LAYERS; l++) {
		if ((mask & (1u << l)) && get32(rec, 0x54 + 4 * l) != 0) {
			activeLayers++;
			if (!haveTop || (sweet_fb_high_on_top ? l > topLayer : l < topLayer)) {
				topLayer = l;
				haveTop = true;
			}
		}
	}
	unsigned composeReason = activeLayers > 2 ? SWEET_FB_COMPOSE_LAYERS3 : SWEET_FB_COMPOSE_OTHER;
	bool cpuWrote = false;

	for (uint32_t layer = 0; layer < SWEET_FB_LAYERS; layer++) {
		uint32_t id = get32(rec, 0x54 + 4 * layer);
		const uint8_t *a = rec + 0x64 + 16 * layer;
		const uint8_t *b = rec + 0xc4 + 16 * layer;
		int32_t sx = (int32_t)get32(a, 0), sy = (int32_t)get32(a, 4);
		int32_t dx = (int32_t)get32(b, 0), dy = (int32_t)get32(b, 4);
		int32_t w = (int32_t)get32(b, 8), h = (int32_t)get32(b, 12);

		if (!(mask & (1u << layer)) || id == 0) {
			continue;
		}
		SweetSurface *s = sweet_surface_copy(id);
		if (sweet_fb_swaps_logged < 16) {
			sweet_fb_swaps_logged++;
			IOLog("SWEET FB: swap %u layer %u surface %u %ux%u fmt 0x%x bpr %u a %d,%d %ux%u b %d,%d %dx%d\n",
			    get32(rec, 0x50), layer, id, s ? s->width : 0, s ? s->height : 0,
			    s ? s->pixelFormat : 0, s ? sweet_fb_bpr(s) : 0, sx, sy, get32(a, 8),
			    get32(a, 12), dx, dy, w, h);
		}
		if (s == NULL || s == fSurface) {
			OSSafeReleaseNULL(s);
			continue;
		}
		uintptr_t src = s->kernelAddress();
		uint32_t bpe = s->bytesPerElement ? s->bytesPerElement : 4;
		if (w <= 0 || h <= 0) {
			w = (int32_t)s->width;
			h = (int32_t)s->height;
		}
		if (sx < 0 || sy < 0) {
			sx = sy = 0;
		}
		if (dx < 0 || dy < 0) {
			dx = dy = 0;
		}
		if ((s->drawn != 0 || sweet_fb_metal) && s->memory != NULL) {
			/*
			 * 0131: the GPU draws into surfaces (RedwoodGPU) past this processor's cache;
			 * what the cache still holds of this one is older than the memory. 0145: Metal's
			 * draws (Turnip, through 0144's imports) do not mark the surface: every one then.
			 */
			s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, s->memory->getLength());
		}
		if (fScaleUp) {
			if (presentScaled(s, sx, sy, dx, dy, w, h)) {
				cpuWrote = true;
			}
			if (s->pixelFormat == SWEET_FB_FORMAT_420F || s->pixelFormat == SWEET_FB_FORMAT_420V) {
				composeReason = SWEET_FB_COMPOSE_VIDEO;
			}
			s->release();
			continue;
		}
		/* Logical (presented) display coordinates -> panel coordinates. */
		dx -= fOffX;
		dy -= fOffY;
		if (dx < 0) {
			sx -= dx;
			w += dx;
			dx = 0;
		}
		if (dy < 0) {
			sy -= dy;
			h += dy;
			dy = 0;
		}
		if (w > (int32_t)s->width - sx) {
			w = (int32_t)s->width - sx;
		}
		if (h > (int32_t)s->height - sy) {
			h = (int32_t)s->height - sy;
		}
		if (w > (int32_t)fWidth - dx) {
			w = (int32_t)fWidth - dx;
		}
		if (h > (int32_t)fHeight - dy) {
			h = (int32_t)fHeight - dy;
		}
		uint64_t last = (uint64_t)s->offset + (uint64_t)(sy + h - 1) * sweet_fb_bpr(s) +
		    (uint64_t)(sx + w) * 4;
		if (w <= 0 || h <= 0 || s->elementWidth != 1 || s->elementHeight != 1 ||
		    s->memory == NULL || last > s->memory->getLength()) {
			src = 0;
		}
		if (src != 0 && bpe == 4) {
			for (int32_t y = 0; y < h; y++) {
				memcpy((void *)(fPixels + (uint64_t)(dy + y) * fRowBytes + (uint64_t)dx * 4),
				    (const void *)(src + s->offset + (uint64_t)(sy + y) * sweet_fb_bpr(s) + (uint64_t)sx * 4),
				    (size_t)w * 4);
			}
			cpuWrote = true;
			if (s->pixelFormat == SWEET_FB_FORMAT_420F || s->pixelFormat == SWEET_FB_FORMAT_420V) {
				composeReason = SWEET_FB_COMPOSE_VIDEO;
			} else if (activeLayers == 2 && layer == topLayer && !sweet_fb_layer_is_opaque(rec, layer, s) &&
			    composeReason != SWEET_FB_COMPOSE_VIDEO) {
				composeReason = SWEET_FB_COMPOSE_TRANSLUCENT;
			}
		}
		s->release();
	}
	/* present() is the legacy CPU fallback for unsupported/single-layer display
	 * requests; it copies/scales layers directly and was missing from phase-1
	 * counters. Count once per frame alongside presentComposed(). */
	if (cpuWrote) {
		sweet_fb_compose_record(composeReason, cpuBegan);
	}
}

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
		return false;
	}
	fTask = owningTask;
	fFB = NULL;
	fPort = MACH_PORT_NULL;
	bzero(fFunc, sizeof(fFunc));
	bzero(fRefcon, sizeof(fRefcon));
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService *provider)
{
	fFB = OSDynamicCast(AppleCLCD, provider);
	if (fFB == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fFB->addClient(this);
	return true;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	AppleCLCD *fb = fFB;
	fFB = NULL;
	if (fb != NULL) {
		fb->removeClient(this);
		IOLockLock(fb->fLock);
		mach_port_t old = fPort;
		fPort = MACH_PORT_NULL;
		bzero(fFunc, sizeof(fFunc));
		bzero(fRefcon, sizeof(fRefcon));
		IOLockUnlock(fb->fLock);
		if (old != MACH_PORT_NULL) {
			releaseNotificationPort(old);
		}
	}
	terminate();
	return kIOReturnSuccess;
}

IOReturn
IOMobileFramebufferUserClient::clientDied(void)
{
	IOLog("SWEET FB: user client task exited; detaching framebuffer client\n");
	return clientClose();
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, __unused UInt32 type,
    __unused io_user_reference_t refCon)
{
	mach_port_t old;
	IOLockLock(fFB->fLock);
	old = fPort;
	fPort = port;
	IOLockUnlock(fFB->fLock);
	if (old != MACH_PORT_NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

/* Called with the framebuffer lock held. */
void
IOMobileFramebufferUserClient::notify(uint32_t type, const uint64_t *values, uint32_t count)
{
	OSAsyncReference64 ref;

	if (type >= SWEET_FB_NOTIFY_TYPES || fFunc[type] == 0 || fPort == MACH_PORT_NULL) {
		return;
	}
	bzero(ref, sizeof(ref));
	if (type == SWEET_FB_NOTIFY_VSYNC) {
		sweet_fb_stats.vsync_sent++;
	}
	setAsyncReference64(ref, fPort, (mach_vm_address_t)fFunc[type], fRefcon[type], fTask);
	sendAsyncResult64WithOptions(ref, kIOReturnSuccess, (io_user_reference_t *)values, count,
	    kIOUserNotifyOptionCanDrop);
}

static uint64_t sweet_fb_logged;        /* selectors already logged (< 64) */

IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	if (selector < 128) {
		sweet_fb_stats.sel[selector]++;           /* 0153 */
	}
	IOReturn ret = kIOReturnSuccess;
	uint64_t out[2] = { 0, 0 };
	uint32_t outCount = 0;

	switch (selector) {
	case kSweetFBGetLayerDefaultSurface:
		out[0] = sweet_surface_port_in_task(fFB->fSurface, fTask);
		outCount = 1;
		break;
	case kSweetFBSwapBegin:
		/*
		 * 2026-11-26 Low Power Mode (kern.sweet_lowpower, bsd/dev/sweet_cpufreq.c): a frame begins at most every
		 * 33.3 ms, so the UI draws ~30 frames a second (fewer frames: less work, and the governor lowers the clocks).
		 * CoreAnimation is paced by its swaps here, not by the vsync notifications (none registered: "vsyncs sent 0").
		 */
		if (sweet_lowpower) {
			static uint64_t lp_next;
			uint64_t period, now = mach_absolute_time();
			nanoseconds_to_absolutetime(33333333ull, &period);
			if (lp_next > now) {
				uint64_t ns;
				absolutetime_to_nanoseconds(lp_next - now, &ns);
				IOSleep((unsigned)((ns + 999999ull) / 1000000ull));
				now = mach_absolute_time();
			}
			lp_next = lp_next + period > now ? lp_next + period : now + period;
		}
		IOLockLock(fFB->fLock);
		out[0] = ++fFB->fSwapID;
		IOLockUnlock(fFB->fLock);
		outCount = 1;
		break;
	case kSweetFBSwapEnd: {
		uint8_t rec[SWEET_FB_SWAP_REC_SIZE];
		if (args->structureInputDescriptor != NULL ||
		    args->structureInputSize < SWEET_FB_SWAP_REC_SIZE) {
			ret = kIOReturnBadArgument;
			break;
		}
		/*
		 * iOS 27.2 (24B119 IOMobileFramebuffer: SwapBegin zeroes 0x6e0 bytes at fb+0x18, id at fb+0xb0;
		 * kern_SwapSetLayer: surface ids fb+0xb4, rects fb+0xc4/+0x124, set/clear masks fb+0x164/+0x168,
		 * flags fb+0x174) = the iOS 26 offsets in a longer record: fold it the same way.
		 */
		if (args->structureInputSize == 0x588 || args->structureInputSize == 0x6e0) {
			/*
			 * iOS 26 (23F84 IOMobileFramebuffer: SwapEnd = IOConnectCallStructMethod(5, swap + 0x18, 0x588)):
			 * 0x48 more bytes before the swap id; from the id on the fields iOS 16 used keep their order (read
			 * off IOMobileFramebufferSwapBegin/SwapSetLayer: id +0x98, surface ids +0x9c, rects +0xac/+0x10c,
			 * set/clear masks +0x14c/+0x150, per-layer flags +0x15c). Fold it into the iOS 16 record.
			 */
			const uint8_t *in = (const uint8_t *)args->structureInput;
			memcpy(rec, in, 0x50);
			memcpy(rec + 0x50, in + 0x98, sizeof(rec) - 0x50);
		} else if (args->structureInputSize == 0x830) {
			/*
			 * iOS 27.3 (24C101 IOMobileFramebuffer, its kern_Swap functions beside 24B119's): 0x40 more bytes before the
			 * swap id (id +0xd8, surface ids +0xdc, rects +0xec/+0x14c, masks +0x18c/+0x190), and from 27.2's +0x2cc
			 * on 0x60 more. Read as the iOS 16 record every frame had no layers: a black screen (2026-12-31).
			 */
			const uint8_t *in = (const uint8_t *)args->structureInput;
			memcpy(rec, in, 0x50);
			memcpy(rec + 0x50, in + 0xd8, 0x284 - 0x50);
			memcpy(rec + 0x284, in + 0x284 + 0xa8, sizeof(rec) - 0x284);
		} else {
			/*
			 * A length not seen before (the next iOS): what the display needs follows the swap id in the same order in
			 * every version so far, so the id is looked for. At +0x50 (iOS 16) this is a plain copy.
			 */
			const uint8_t *in = (const uint8_t *)args->structureInput;
			uint32_t at = 0x50;
			IOLockLock(fFB->fLock);
			const uint32_t newest = fFB->fSwapID;
			IOLockUnlock(fFB->fLock);
			if (newest != 0 && get32(in, at) != newest) {
				for (uint32_t o = 0x54; o <= 0x180 && o + sizeof(rec) - 0x50 <= args->structureInputSize; o += 4) {
					if (get32(in, o) == newest) {
						at = o;
						break;
					}
				}
			}
			static uint32_t told;
			if (told != args->structureInputSize) {
				told = args->structureInputSize;
				IOLog("SWEET FB: swap record of %u bytes, not known; its id is at 0x%x\n", told, at);
			}
			memcpy(rec, in, 0x50);
			memcpy(rec + 0x50, in + at, sizeof(rec) - 0x50);
		}
		fFB->swap(rec);
		break;
	}
	case kSweetFBGetID:
		out[0] = 0;
		outCount = 1;
		break;
	case kSweetFBSetDigitalOutMode: {
#if XNU_TARGET_OS_OSX
		/* 2026-12-14: WindowServer's mode choice (a TimingElements ID); a DP mode not on the link is left for
		 * relish-dockd (kern.sweet_fb_dp_want), which retimes it with dpaux */
		/* relish122: the colour comes first (relish121's log: 1, 108), so no mode chosen in Displays was ever seen here */
		uint32_t cid = args->scalarInputCount >= 1 ? (uint32_t)args->scalarInput[0] : 0;
		uint32_t id = args->scalarInputCount >= 2 ? (uint32_t)args->scalarInput[1] : 0;
		const char *what = "kept";
		if (fFB->fExt && id >= SWEET_FBDP_ID0 && id < SWEET_FBDP_ID0 + sweet_fbdp_nmodes) {
			const struct sweet_fbdp_modeent *m = &sweet_fbdp_modes[id - SWEET_FBDP_ID0];
			sweet_fbdp_chosen[0] = m->w;
			sweet_fbdp_chosen[1] = m->h;
			sweet_fbdp_chosen[2] = m->mhz;
			fFB->applyDisplayMode(m->w, m->h);      /* fitted to the mode on the link until dpaux has changed that */
			sweet_hid_set_screen(0, m->w, m->h);
			if (m->w == sweet_fbdp_w && m->h == sweet_fbdp_h && m->mhz == sweet_fbdp_mhz) {
				sweet_fbdp_want_id = 0;
				what = "already on the link";
			} else {
				sweet_fbdp_want_id = id;
				what = "left for relish-dockd (kern.sweet_fb_dp_want)";
			}
		}
		IOLog("SWEET FB: SetDigitalOutMode timing %u color %u: %s\n", id, cid, what);
#endif
		break;
	}
	case kSweetFBGetDisplaySize:
		out[0] = fFB->fLogicalW;
		out[1] = fFB->fLogicalH;
		outCount = 2;
		break;
	case kSweetFBIsMainDisplay:
		out[0] = 1;
#if XNU_TARGET_OS_OSX
		out[0] = !fFB->fExt;
#endif
		outCount = 1;
		break;
#if XNU_TARGET_OS_OSX
	case kSweetFBGetDigitalOutState:        /* relish119: is the monitor there? */
		out[0] = fFB->fExt && fFB->fPlugged;
		outCount = 1;
		break;
#endif
	case kSweetFBGetDotPitch:
		out[0] = SWEET_FB_DOT_PITCH;
#if XNU_TARGET_OS_OSX
		if (fFB->fExt) {
			out[0] = 100;   /* 2026-12-14: a desk monitor, not the phone's 458 ppi (macOS sizes its UI by it) */
		}
#endif
		outCount = 1;
		break;
	case kSweetFBNotifications:
		if (args->scalarInputCount >= 3 && args->scalarInput[2] < SWEET_FB_NOTIFY_TYPES) {
			uint32_t type = (uint32_t)args->scalarInput[2];
			IOLockLock(fFB->fLock);
			fFunc[type] = args->scalarInput[0];
			fRefcon[type] = args->scalarInput[1];
#if XNU_TARGET_OS_OSX
			if (fFB->fExt && type == SWEET_FB_NOTIFY_HOTPLUG && fFunc[type] != 0) {
				const uint64_t there[2] = { fFB->fPlugged, 0 };
				notify(type, there, 2);         /* it asks after the monitor came: told at once */
			}
#endif
			IOLockUnlock(fFB->fLock);
			char name[32];
			proc_selfname(name, sizeof(name));
			IOLog("SWEET FB: %s notifications type %u %s\n", name, type,
			    args->scalarInput[0] ? "on" : "off");
		}
		break;
	case kSweetFBRequestPowerChange:
		if (args->scalarInputCount >= 1) {
			bool off = args->scalarInput[0] == 0;
#if XNU_TARGET_OS_OSX
			/* relish119: the panel's alone, and not while it is off because of the dock; the monitor is off when unplugged */
			if (!fFB->fExt && !(off && sweet_fbdp_has_panel())) {
				sweet_display_off = off;
			}
#else
			if (off) {
				sweet_fp_screen(1);     /* the fingerprint sensor's ring and light go first (sweet_fp.c) */
			}
			sweet_display_off = off;
#endif
#if !XNU_TARGET_OS_OSX
			int panelDark = 0;
			if (!off) {
				sweet_gpu_memory(0);
				sweet_mdss_rest(0);
				sweet_gpu_power(1);
				panelDark = sweet_panel(1);     /* ~11 ms, before its pictures start again */
			}
#endif
			IOLockLock(fFB->fLock);
#if !XNU_TARGET_OS_OSX
			if (off != fFB->fPowerOff) {
				sweet_fb_off_ticks = 0;
			}
			if (!off && sweet_fb_refresh_kept != 0) {
				sweet_fb_te[SWEET_FB_TE_AUTOREFRESH / 4] = sweet_fb_refresh_kept;
				__asm__ volatile ("dsb sy" ::: "memory");
				sweet_fb_refresh_kept = 0;
				fFB->tickSoon();
			}
#endif
			if (off != fFB->fPowerOff) {
				fFB->fPowerOff = off;
				fFB->fFadeStep = 0;
				fFB->fDirty = true;     /* on: redraw the latest frame */
			}
			IOLockUnlock(fFB->fLock);
#if !XNU_TARGET_OS_OSX
			if (panelDark) {
				(void)sweet_panel(2);
			}
			if (!off) {
				sweet_fp_screen(0);
			}
#endif
#if XNU_TARGET_OS_OSX
			if (fFB->fExt && off && fFB->fPresentLock != NULL) {    /* asleep: black, not the last picture for hours */
				IOLockLock(fFB->fPresentLock);
				if (fFB->fCompose != NULL && sweet_fbdp_on) {
					bzero(fFB->fCompose, fFB->fComposeBytes);
					(void)fbdp_present(fFB->fCompose, fFB->fLogicalW, fFB->fLogicalH);
				}
				IOLockUnlock(fFB->fPresentLock);
			}
#endif
			IOLog("SWEET FB: display %s%s\n", off ? "off" : "on", fFB->fPhys != 0 ? "" : " (the monitor)");
		}
		break;
	case kSweetFBSwapWait:
		/*
		 * 0169: [swap id, timeout, 0]: back once that swap is on the panel (or queued on the GPU behind its
		 * drawing), so CoreAnimation does not draw into a surface the display still has to read. At most
		 * 50 ms whatever the timeout says (its unit is not known); a swap never begun returns at once.
		 */
		if (sweet_fb_sync && args->scalarInputCount >= 1) {
			uint32_t want = (uint32_t)args->scalarInput[0];
			AbsoluteTime deadline;          /* a UInt64 on arm64; filled through its address either way */
			clock_interval_to_deadline(50, NSEC_PER_MSEC, (uint64_t *)&deadline);
			sweet_fb_stats.swapwait++;
			const uint64_t began = mach_absolute_time();
			const int mode = sweet_fb_swapwait_mode;
			IOLockLock(fFB->fLock);
			/* 2026-11-19: which swap the call names (fSwapID: the newest swap begun) */
			const int32_t behind = (int32_t)(fFB->fSwapID - want);
			bool waits = want != 0 && behind >= 0 && (int32_t)(fFB->fShownSwapID - want) < 0;
			if (!waits) {
				sweet_fb_stats.sw_nowait++;
			} else if (behind == 0) {
				sweet_fb_stats.sw_newest++;
			} else if (behind == 1) {
				sweet_fb_stats.sw_previous++;
			} else {
				sweet_fb_stats.sw_older++;
			}
			if (mode == 0 || (mode == 2 && behind == 0)) {
				waits = false;
			}
			while (waits && (int32_t)(fFB->fSwapID - want) >= 0 && !fFB->fPowerOff &&
			    (int32_t)(fFB->fShownSwapID - want) < 0) {
				if (IOLockSleepDeadline(fFB->fLock, &fFB->fShownSwapID, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) {
					sweet_fb_stats.swapwait_to++;
					break;
				}
			}
			IOLockUnlock(fFB->fLock);
			sweet_fb_stats.sw_blocked += mach_absolute_time() - began;
		}
		break;
	default:
		break;
	}

	for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = i < outCount ? out[i] : 0;
	}
	if (args->structureOutputDescriptor == NULL && args->structureOutput != NULL) {
		bzero(args->structureOutput, args->structureOutputSize);
	}
	if (selector >= 64 || !(sweet_fb_logged & (1ULL << selector))) {
		if (selector < 64) {
			sweet_fb_logged |= 1ULL << selector;
		}
		char name[32];
		proc_selfname(name, sizeof(name));
		IOLog("SWEET FB: %s sel %u in %u/%u out %u/%u -> 0x%x\n", name, selector,
		    args->scalarInputCount, args->structureInputSize,
		    args->scalarOutputCount, args->structureOutputSize, ret);
	}
	return ret;
}
#endif /* SWEET */

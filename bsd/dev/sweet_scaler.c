/*
 * sweet_scaler.c: sysctls for the CPU AppleM2ScalerCSCDriver stand-in (iokit/Kernel/arm/SweetM2Scaler.cpp).
 * 2026-11-19 (ios-sweet, Claude): landscape games were black because backboardd's QuartzCore copies its portrait
 * surface into landscape ones through the scaler (IOSurfaceAcceleratorTransformSurface, ~65 a second), which the
 * stand-in refused.
 *
 *   kern.sweet_scaler_rot   (rw) turned request transform: 0 copy, 1 clockwise, 2 counter-clockwise,
 *                           3 180 degrees, 4 horizontal flip, 5 vertical flip (default 1)
 *   kern.sweet_scaler_gpu   (rw) use Adreno A640 2D blit engine (default 1 on iOS; macOS stays CPU-only)
 *   kern.sweet_scaler_last  (r)  the latest refused or rotated request, 0x170 bytes in hex, with its surfaces
 *   kern.sweet_scaler_stats (r)  counters
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <kern/kalloc.h>

int sweet_scaler_rot = 1;
int sweet_scaler_gpu_enabled = 1; /* verification defaults on; GPU failures redo on CPU */
/* 2026-11-22: rectangle requests (SweetM2Scaler.cpp sweet_scaler_parse_rects, HEIC tile stitching). On by default on
 * macOS, and on iOS in mode 2: the first iOS build with it (mode 1) broke the GUI (garbled screen, no touch): backboardd's own per-frame
 * requests with rectangles were taken as tile copies. Boot-arg sweetscalerrect=0/1/2 or kern.sweet_scaler_rect: 0 off,
 * 1 on, 2 on except for backboardd (its own display copies; wallpaper tile stitching runs in other processes). */
#if XNU_TARGET_OS_OSX
int sweet_scaler_rects = 1;
#else
int sweet_scaler_rects = 2;    /* iOS: wallpaper tiles yes, backboardd's display copies no (tested 2026-11-23: lock screen wallpaper OK) */
#endif
SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_rect, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_rects, 0,
    "SweetM2Scaler rectangle requests: 0 refuse (as before), 1 do, 2 do except backboardd's");
/* 2026-11-23: direction of rectangle requests. 1 (default): +000 is the source (16.16 rectangle, size at +048), +004
 * the destination (pixel rectangle, size at +070): decoded HEIC tiles go INTO the whole picture. 0: the other way
 * round (the 2026-11-23 morning builds; macOS login came out solid green = an untouched '444f' picture, iOS home
 * screen black). Boot-arg sweetscalerswap=0 or kern.sweet_scaler_swap=0 goes back to that. */
int sweet_scaler_swap = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_swap, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_swap, 0,
    "SweetM2Scaler rectangle requests: 1 copy +000 into +004 (tiles into the picture), 0 copy +004 into +000");
/* 2026-11-23: ms to wait before a rectangle copy from a YUV tile. The HEIC decoder is still writing the tile when
 * the copy is asked for (macOS login wallpaper: mosaic at 0, clean from 32 ms). The real cause was IOSurface use counts
 * (the decoder reused a tile surface still in use); kept as a test knob. */
int sweet_scaler_wait_ms = 0;    /* 0 since IOSurface use counts work (SweetSurface.cpp, same day); 35 was the stopgap */
SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_wait_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_wait_ms, 0,
    "SweetM2Scaler: ms to wait before a rectangle copy from a YUV tile (test)");
/* relish54 (iOS), relish55 (macOS): iokit/Kernel/arm/SweetSurface.cpp sweet_surface_layout: 'l10r' surfaces keep their 10-bit format (1) or
 * become 'BGRA' as before (0). Applies to surfaces made afterwards. */
int sweet_surface_l10r = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_surface_l10r, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_surface_l10r, 0,
    "IOSurface: 1 keep 'l10r' (10-bit) as asked, 0 make it BGRA");
uint8_t sweet_scaler_last[0x170];
char sweet_scaler_last_what[160];
uint32_t sweet_scaler_last_n;
uint64_t sweet_scaler_count_copied, sweet_scaler_count_rotated, sweet_scaler_count_refused;
uint64_t sweet_scaler_count_gpu, sweet_scaler_count_cpu_fallback, sweet_scaler_gpu_total_ns, sweet_scaler_cpu_ns;
uint64_t sweet_scaler_cpu_samples, sweet_scaler_verify_cpu_ns, sweet_scaler_verify_cpu_samples;
uint64_t sweet_scaler_gpu_map_ns, sweet_scaler_gpu_encode_ns, sweet_scaler_gpu_wait_ns, sweet_scaler_gpu_timing_samples, sweet_scaler_count_ns;
uint64_t sweet_scaler_gpu_complete_samples;
uint64_t sweet_scaler_gpu_submit_ns, sweet_scaler_gpu_submit_max_ns, sweet_scaler_gpu_submit_samples, sweet_scaler_gpu_submit_over_10ms;
char sweet_scaler_gpu_submit_last[384] = "none";
uint64_t sweet_scaler_gpu_fallback_reason[10];
int sweet_scaler_gpu_verify = 1;
uint64_t sweet_scaler_gpu_verify_checks, sweet_scaler_gpu_verify_pass, sweet_scaler_gpu_verify_mismatch, sweet_scaler_gpu_verify_skipped, sweet_scaler_gpu_verify_tolerated;
uint64_t sweet_scaler_gpu_verify_redos;
char sweet_scaler_gpu_verify_mismatches[3][384] = {{"none"}, {"none"}, {"none"}};
char sweet_scaler_gpu_verify_tolerated_last[384] = "none";
uint64_t sweet_scaler_rect_refused;
char sweet_scaler_rect_last_reason[256] = "none";
uint64_t sweet_scaler_gpu_setup_ns, sweet_scaler_gpu_setup_max_ns, sweet_scaler_gpu_setup_samples;
uint64_t sweet_scaler_gpu_wait_max_ns, sweet_scaler_gpu_wait_over_10ms, sweet_scaler_gpu_wait_timeouts;
char sweet_scaler_gpu_wait_last[384] = "none";

SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_rot, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_rot, 0,
    "SweetM2Scaler: transform 0 copy, 1 clockwise, 2 counter-clockwise, 3 180, 4 horizontal flip, 5 vertical flip");
SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_gpu, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_gpu_enabled, 0,
    "SweetM2Scaler: use Adreno A640 2D engine (iOS only), 0 forces CPU path");
SYSCTL_INT(_kern, OID_AUTO, sweet_scaler_gpu_verify, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_scaler_gpu_verify, 0,
    "SweetM2Scaler: compare GPU results with the CPU's (which replace wrong ones): 0 never, 1 the first of each transform, 2 all");

static int
sysctl_sweet_scaler_last(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	const size_t cap = 2048;
	char *s = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (s == NULL) {
		return ENOMEM;
	}
	size_t n = (size_t)snprintf(s, cap, "#%u %s", sweet_scaler_last_n, sweet_scaler_last_what);
	for (uint32_t o = 0; o < sizeof(sweet_scaler_last) && n + 16 < cap; o += 4) {
		uint32_t v;
		bcopy(sweet_scaler_last + o, &v, sizeof(v));
		if (o % 32 == 0) {
			n += (size_t)snprintf(s + n, cap - n, "\n+%03x:", o);
		}
		n += (size_t)snprintf(s + n, cap - n, " %08x", v);
	}
	int e = SYSCTL_OUT(req, s, strlen(s) + 1);
	kfree_data(s, cap);
	return e;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_scaler_last, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_scaler_last, "A",
    "SweetM2Scaler: the latest refused or rotated request (hex)");

static int
sysctl_sweet_scaler_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
    char s[3072];
	uint64_t done = sweet_scaler_count_copied + sweet_scaler_count_rotated;
    uint64_t gpuAvgNs = sweet_scaler_gpu_complete_samples ? sweet_scaler_gpu_total_ns / sweet_scaler_gpu_complete_samples : 0;
	uint64_t cpuAvgNs = sweet_scaler_cpu_samples ? sweet_scaler_cpu_ns / sweet_scaler_cpu_samples : 0;
	uint64_t verifyCpuAvgNs = sweet_scaler_verify_cpu_samples ? sweet_scaler_verify_cpu_ns / sweet_scaler_verify_cpu_samples : 0;
    snprintf(s, sizeof(s), "copied %llu rotated %llu refused %llu | gpu %llu cpu-fallback %llu "
        "gpu-complete-avg %llu.%03llu us cpu-copy-avg %llu.%03llu us | fallback disabled/not-ready/format/layout/deep-scale/map/submit/inflight/verify/rect %llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu "
        "| gpu-stage setup/map/encode/submit/fence %llu.%03llu/%llu.%03llu/%llu.%03llu/%llu.%03llu/%llu.%03llu us "
        "| setup-max %llu.%03llu us submit-max %llu.%03llu us submit-over-10ms %llu submits %llu submit-last {%s} "
        "fence-max %llu.%03llu us fence-over-10ms %llu waits %llu timeouts %llu wait-last {%s} "
	    "| cpu-copy samples %llu verify-cpu avg %llu.%03llu us samples %llu "
	    "| verify %llu pass %llu mismatch %llu tolerated %llu skipped %llu redos %llu (enabled %d) mismatch1 {%s} mismatch2 {%s} mismatch3 {%s} scale-tolerance-last {%s} "
	    "| rect-refused %llu last {%s} "
        "| rot %d gpu-enabled %d | avg %llu.%03llu us per done request",
        sweet_scaler_count_copied, sweet_scaler_count_rotated, sweet_scaler_count_refused,
        sweet_scaler_count_gpu, sweet_scaler_count_cpu_fallback,
        gpuAvgNs / 1000, gpuAvgNs % 1000, cpuAvgNs / 1000, cpuAvgNs % 1000,
        sweet_scaler_gpu_fallback_reason[0], sweet_scaler_gpu_fallback_reason[1],
        sweet_scaler_gpu_fallback_reason[2], sweet_scaler_gpu_fallback_reason[3],
        sweet_scaler_gpu_fallback_reason[4], sweet_scaler_gpu_fallback_reason[5],
        sweet_scaler_gpu_fallback_reason[6], sweet_scaler_gpu_fallback_reason[7],
        sweet_scaler_gpu_fallback_reason[8], sweet_scaler_gpu_fallback_reason[9],
        sweet_scaler_gpu_setup_samples ? sweet_scaler_gpu_setup_ns / sweet_scaler_gpu_setup_samples / 1000 : 0,
        sweet_scaler_gpu_setup_samples ? sweet_scaler_gpu_setup_ns / sweet_scaler_gpu_setup_samples % 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_map_ns / sweet_scaler_gpu_timing_samples / 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_map_ns / sweet_scaler_gpu_timing_samples % 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_encode_ns / sweet_scaler_gpu_timing_samples / 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_encode_ns / sweet_scaler_gpu_timing_samples % 1000 : 0,
        sweet_scaler_gpu_submit_samples ? sweet_scaler_gpu_submit_ns / sweet_scaler_gpu_submit_samples / 1000 : 0,
        sweet_scaler_gpu_submit_samples ? sweet_scaler_gpu_submit_ns / sweet_scaler_gpu_submit_samples % 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_wait_ns / sweet_scaler_gpu_timing_samples / 1000 : 0,
        sweet_scaler_gpu_timing_samples ? sweet_scaler_gpu_wait_ns / sweet_scaler_gpu_timing_samples % 1000 : 0,
        sweet_scaler_gpu_setup_max_ns / 1000, sweet_scaler_gpu_setup_max_ns % 1000,
        sweet_scaler_gpu_submit_max_ns / 1000, sweet_scaler_gpu_submit_max_ns % 1000,
        sweet_scaler_gpu_submit_over_10ms, sweet_scaler_gpu_submit_samples, sweet_scaler_gpu_submit_last,
        sweet_scaler_gpu_wait_max_ns / 1000, sweet_scaler_gpu_wait_max_ns % 1000,
        sweet_scaler_gpu_wait_over_10ms, sweet_scaler_gpu_timing_samples, sweet_scaler_gpu_wait_timeouts, sweet_scaler_gpu_wait_last,
	    sweet_scaler_cpu_samples,
	    verifyCpuAvgNs / 1000, verifyCpuAvgNs % 1000, sweet_scaler_verify_cpu_samples,
        sweet_scaler_gpu_verify_checks, sweet_scaler_gpu_verify_pass, sweet_scaler_gpu_verify_mismatch,
        sweet_scaler_gpu_verify_tolerated, sweet_scaler_gpu_verify_skipped, sweet_scaler_gpu_verify_redos, sweet_scaler_gpu_verify,
        sweet_scaler_gpu_verify_mismatches[0], sweet_scaler_gpu_verify_mismatches[1],
        sweet_scaler_gpu_verify_mismatches[2], sweet_scaler_gpu_verify_tolerated_last,
	    sweet_scaler_rect_refused, sweet_scaler_rect_last_reason,
        sweet_scaler_rot, sweet_scaler_gpu_enabled,
        done ? sweet_scaler_count_ns / done / 1000 : 0, done ? sweet_scaler_count_ns / done % 1000 : 0);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_scaler_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_scaler_stats, "A",
    "SweetM2Scaler: counters");

/* relish43: kern.sweet_scaler_fast: how many YUV -> RGB conversions took the fast same-size loops (full surface,
 * rectangle) and how many the general per-pixel one, with the last reason a request missed the fast loops */
extern uint64_t sweet_scaler_fast_full, sweet_scaler_fast_rect, sweet_scaler_slow_yuv;
extern char sweet_scaler_slow_why[160];
static int
sysctl_sweet_scaler_fast(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[256];
	snprintf(s, sizeof(s), "fast full %llu, fast rect %llu, general %llu (last: %s)", sweet_scaler_fast_full,
	    sweet_scaler_fast_rect, sweet_scaler_slow_yuv, sweet_scaler_slow_why[0] ? sweet_scaler_slow_why : "none");
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_scaler_fast, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_scaler_fast, "A", "M2Scaler stand-in: fast YUV->RGB conversions and the last miss (relish43)");

#endif /* ARM64_BOARD_CONFIG_SWEET */

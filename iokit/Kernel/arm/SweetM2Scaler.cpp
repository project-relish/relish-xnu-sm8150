/*
 * CPU stand-in for Apple's AppleM2ScalerCSCDriver / IOSurfaceAccelerator.
 *
 * IOSurfaceAccelerator.framework opens the service with type 0 and sends
 * selector 1 via IOConnectCallStructMethod. The ordinary request contains
 * destination/source IOSurface IDs at byte offsets 0 and 4; the request is
 * 0x170 bytes. This fallback intentionally implements the common full-surface
 * copy/scale path. It supports packed 32-bit BGRA/RGBA and 420f/420v input
 * converted to packed output. Unknown options/rect encodings are logged and
 * rejected instead of silently corrupting a surface.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <sys/proc.h>
#include "SweetSurface.h"
#include "SweetTurn.h"
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include "../../../bsd/dev/sweet_mdpwb.h"

static IOLock *sweet_scaler_gpu_lock;

class AppleM2ScalerCSCDriver : public IOService {
    OSDeclareDefaultStructors(AppleM2ScalerCSCDriver);
public:
    bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleM2ScalerCSCDriver, IOService);

bool
AppleM2ScalerCSCDriver::start(IOService *provider)
{
    if (!IOService::start(provider)) return false;
    if (sweet_scaler_gpu_lock == NULL) sweet_scaler_gpu_lock = IOLockAlloc();
    setProperty(kIOUserClientClassKey, "AppleM2ScalerCSCDriverUserClient");
    setProperty("IONameMatched", "AppleM2ScalerCSCDriver");
    registerService();
    IOLog("SWEET SCALER: AppleM2ScalerCSCDriver registered (CPU fallback)\n");
    return true;
}

class AppleM2ScalerCSCDriverUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleM2ScalerCSCDriverUserClient);
public:
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
        IOExternalMethodDispatch *dispatch, OSObject *target,
        void *reference) APPLE_KEXT_OVERRIDE;
    /* 2026-11-22: without these every IOSurfaceAccelerator user leaked its connection (217 open after one boot) and
     * IOSurfaceAcceleratorCreate logged "Failed to set client property" (IOConnectSetCFProperties) for each one. */
    IOReturn clientClose(void) APPLE_KEXT_OVERRIDE { terminate(); return kIOReturnSuccess; }
    IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE { (void)properties; return kIOReturnSuccess; }
};
OSDefineMetaClassAndStructors(AppleM2ScalerCSCDriverUserClient, IOUserClient);

static uint32_t sweet_scaler_log_count;
/*
 * relish44: the CPU conversions read and write through cacheable kernel views (SweetSurface::kernelAddressCached):
 * the write-combined views made every read uncached, ~40 ms for a 2560x1440 YUV -> BGRA frame even with the fast loop.
 * Cache upkeep by hand: both surfaces' lines are flushed (cleaned + invalidated) before the work, so nothing stale is
 * read or written back over newer data, and the destination is cleaned to memory after it, for the GPU and display.
 */
extern "C" void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern "C" void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
struct sweet_scaler_cached {
    uintptr_t sb = 0, db = 0;
    size_t dn = 0;
    sweet_scaler_cached(SweetSurface *src, SweetSurface *dst, uintptr_t dstOverride)
    {
        sb = src ? src->kernelAddressCached() : 0;
        db = dstOverride ? dstOverride : (dst ? dst->kernelAddressCached() : 0);
        if (sb && src->allocSize) FlushPoC_DcacheRegion(sb, src->allocSize);
        if (db && !dstOverride && dst->allocSize) {
            FlushPoC_DcacheRegion(db, dst->allocSize);
            dn = dst->allocSize;
        }
        __builtin_arm_dsb(0xf);
    }
    ~sweet_scaler_cached()
    {
        if (dn) {
            CleanPoC_DcacheRegion(db, dn);
            __builtin_arm_dsb(0xf);
        }
    }
};
/* relish43: which CPU conversion ran, and the last refusal of the fast paths (kern.sweet_scaler_fast) */
extern "C" uint64_t sweet_scaler_fast_full, sweet_scaler_fast_rect, sweet_scaler_slow_yuv;
uint64_t sweet_scaler_fast_full, sweet_scaler_fast_rect, sweet_scaler_slow_yuv;
extern "C" char sweet_scaler_slow_why[160];
char sweet_scaler_slow_why[160];
static inline uint32_t
sweet_scaler_u32(const uint8_t *p)
{
    uint32_t v;
    bcopy(p, &v, sizeof(v));
    return v;
}

static inline bool
sweet_scaler_fourcc(uint32_t f, char a, char b, char c, char d)
{
    return f == (((uint32_t)(uint8_t)a << 24) | ((uint32_t)(uint8_t)b << 16) |
        ((uint32_t)(uint8_t)c << 8) | (uint32_t)(uint8_t)d);
}

static uint8_t
sweet_scaler_clamp(int v)
{
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static bool sweet_scaler_p010_is(SweetSurface *s);
static bool sweet_scaler_p010_whole(SweetSurface *src, SweetSurface *dst, uintptr_t dstOverride);

/* relish107: a 32-bit picture is the GPU's to draw; YUV ones come from the camera and the decoder. (dstOverride: a check after the GPU's own copy) */
static bool
sweet_scaler_gpu_drawn(SweetSurface *s)
{
    return s->planeCount <= 1 && s->bytesPerElement == 4;
}

static bool
sweet_scaler_convert(SweetSurface *src, SweetSurface *dst, uintptr_t dstOverride = 0)
{
    if (src != NULL && dstOverride == 0 && sweet_scaler_gpu_drawn(src)) sweet_surface_gpu_wait(src, 1, false);       /* relish107 */
    if (src == NULL || dst == NULL || !src->width || !src->height ||
        !dst->width || !dst->height || src->width > 16384 || src->height > 16384 ||
        dst->width > 16384 || dst->height > 16384) return false;
    if (sweet_scaler_p010_is(src) && sweet_scaler_p010_is(dst))
        return sweet_scaler_p010_whole(src, dst, dstOverride);   /* relish47 */
    sweet_scaler_cached view(src, dst, dstOverride);
    uintptr_t sb = view.sb, db = view.db;
    if (!sb || !db) return false;
    bool srcBGRA = sweet_scaler_fourcc(src->pixelFormat, 'B','G','R','A');
    bool srcRGBA = sweet_scaler_fourcc(src->pixelFormat, 'R','G','B','A');
    bool src420f = sweet_scaler_fourcc(src->pixelFormat, '4','2','0','f');
    bool src420v = sweet_scaler_fourcc(src->pixelFormat, '4','2','0','v');
    bool dstBGRA = sweet_scaler_fourcc(dst->pixelFormat, 'B','G','R','A');
    bool dstRGBA = sweet_scaler_fourcc(dst->pixelFormat, 'R','G','B','A');
    if ((!srcBGRA && !srcRGBA && !src420f && !src420v) || (!dstBGRA && !dstRGBA)) return false;

    uint32_t sw = src->width, sh = src->height, dw = dst->width, dh = dst->height;
    uint32_t sp = src->bytesPerRow, dp = dst->bytesPerRow;
    if (srcBGRA || srcRGBA) {
        if (sp < sw * 4 || dp < dw * 4) return false;
    } else {
        if (src->planeCount < 2 || src->planes[0].bytesPerRow < sw ||
            src->planes[1].bytesPerRow < ((sw + 1) & ~1u)) return false;
    }
    uint8_t *s = (uint8_t *)sb + src->offset;
    uint8_t *d = (uint8_t *)db + dst->offset;
    uint64_t srcEnd, dstEnd;
    uint64_t srcRowBytes = (srcBGRA || srcRGBA) ? (uint64_t)sw * 4 : sw;
    uint64_t dstRowBytes = (uint64_t)dw * 4;
    if (__builtin_mul_overflow((uint64_t)(sh - 1), (uint64_t)sp, &srcEnd) ||
        __builtin_add_overflow(srcEnd, srcRowBytes, &srcEnd) ||
        __builtin_add_overflow(srcEnd, (uint64_t)src->offset, &srcEnd) ||
        srcEnd > src->allocSize ||
        __builtin_mul_overflow((uint64_t)(dh - 1), (uint64_t)dp, &dstEnd) ||
        __builtin_add_overflow(dstEnd, dstRowBytes, &dstEnd) ||
        __builtin_add_overflow(dstEnd, (uint64_t)dst->offset, &dstEnd) ||
        dstEnd > dst->allocSize) return false;
    uint8_t *yplane = NULL, *uvplane = NULL;
    uint32_t yp = 0, uvp = 0;
    if (src420f || src420v) {
        uint64_t yEnd, uvEnd;
        yplane = (uint8_t *)sb + src->planes[0].offset;
        uvplane = (uint8_t *)sb + src->planes[1].offset;
        yp = src->planes[0].bytesPerRow;
        uvp = src->planes[1].bytesPerRow;
        uint64_t chromaRows = ((uint64_t)sh + 1) / 2;
        uint64_t chromaBytes = ((uint64_t)sw + 1) & ~1ull;
        if (__builtin_mul_overflow((uint64_t)(sh - 1), (uint64_t)yp, &yEnd) ||
            __builtin_add_overflow(yEnd, (uint64_t)sw, &yEnd) ||
            __builtin_add_overflow(yEnd, (uint64_t)src->planes[0].offset, &yEnd) ||
            yEnd > src->allocSize ||
            __builtin_mul_overflow(chromaRows - 1, (uint64_t)uvp, &uvEnd) ||
            __builtin_add_overflow(uvEnd, chromaBytes, &uvEnd) ||
            __builtin_add_overflow(uvEnd, (uint64_t)src->planes[1].offset, &uvEnd) ||
            uvEnd > src->allocSize) return false;
    }
    /*
     * relish42: same-size 420v/420f -> BGRA/RGBA (VideoToolbox's YUV -> RGB pixel transfer, e.g. AVAssetReader asking for
     * BGRA) without the general loop's two 64-bit divides and byte stores per pixel: a 2560x1440 frame took ~60 ms there
     * (kern.sweet_scaler_stats cpu-copy-avg 60343 us, relish41). Row pointers, one chroma pair per two pixels, 32-bit
     * stores; the same BT.601 integer maths as below, so the output is identical.
     */
    if ((src420f || src420v) && !(dw == sw && dh == sh && !(dp & 3) && !(((uintptr_t)d) & 3))) {
        sweet_scaler_slow_yuv++;
        snprintf(sweet_scaler_slow_why, sizeof(sweet_scaler_slow_why), "full: %ux%u -> %ux%u dst %08x bpr %u align %lu",
            sw, sh, dw, dh, dst->pixelFormat, dp, (unsigned long)(((uintptr_t)d) & 3));
    }
    if ((src420f || src420v) && dw == sw && dh == sh && !(dp & 3) && !(((uintptr_t)d) & 3)) {
        const bool bgra = dstBGRA;
        sweet_scaler_fast_full++;
        for (uint32_t y = 0; y < dh; y++) {
            const uint8_t *yr = yplane + (uint64_t)y * yp;
            const uint8_t *uvr = uvplane + (uint64_t)(y / 2) * uvp;
            uint32_t *q = (uint32_t *)(d + (uint64_t)y * dp);
            for (uint32_t x = 0; x < dw; x += 2) {
                int d1 = uvr[x] - 128, e1 = uvr[x + 1] - 128;
                int rv, gv, bv;
                if (src420v) {
                    rv = 409 * e1 + 128; gv = -100 * d1 - 208 * e1 + 128; bv = 516 * d1 + 128;
                } else {
                    rv = (359 * e1 + 128) >> 8; gv = -((88 * d1 + 183 * e1 + 128) >> 8); bv = (454 * d1 + 128) >> 8;
                }
                for (uint32_t k = 0; k < 2 && x + k < dw; k++) {
                    int yy = yr[x + k];
                    uint32_t r, g, b;
                    if (src420v) {
                        int c = 298 * (yy - 16);
                        r = sweet_scaler_clamp((c + rv) >> 8);
                        g = sweet_scaler_clamp((c + gv) >> 8);
                        b = sweet_scaler_clamp((c + bv) >> 8);
                    } else {
                        r = sweet_scaler_clamp(yy + rv);
                        g = sweet_scaler_clamp(yy + gv);
                        b = sweet_scaler_clamp(yy + bv);
                    }
                    q[x + k] = bgra ? (b | g << 8 | r << 16 | 0xff000000u) : (r | g << 8 | b << 16 | 0xff000000u);
                }
            }
        }
        return true;
    }
    /* Default API operation scales the full source to the full destination.
     * Rectangles are retained in the public 0x58 request but CA's snapshot
     * TransferSurface path supplies no rectangles; TransformSurface rectangle
     * encoding differs by API generation and is logged until field evidence is
     * available. */
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t sy = (uint32_t)((uint64_t)y * sh / dh);
        for (uint32_t x = 0; x < dw; x++) {
            uint32_t sx = (uint32_t)((uint64_t)x * sw / dw);
            uint8_t r, g, b, a = 255;
            if (srcBGRA || srcRGBA) {
                const uint8_t *p = s + (uint64_t)sy * sp + (uint64_t)sx * 4;
                if (srcBGRA) { b=p[0]; g=p[1]; r=p[2]; a=p[3]; }
                else { r=p[0]; g=p[1]; b=p[2]; a=p[3]; }
            } else {
                int yy = yplane[(uint64_t)sy * yp + sx];
                const uint8_t *uv = uvplane + (uint64_t)(sy / 2) * uvp + (sx & ~1u);
                int u = uv[0], v = uv[1];
                int c = src420v ? yy - 16 : yy;
                int d1 = u - 128, e1 = v - 128;
                /* BT.601: 420v is video range; 420f is full range. */
                if (src420v) {
                    r = sweet_scaler_clamp((298*c + 409*e1 + 128) >> 8);
                    g = sweet_scaler_clamp((298*c - 100*d1 - 208*e1 + 128) >> 8);
                    b = sweet_scaler_clamp((298*c + 516*d1 + 128) >> 8);
                } else {
                    r = sweet_scaler_clamp(yy + ((359 * e1 + 128) >> 8));
                    g = sweet_scaler_clamp(yy - ((88 * d1 + 183 * e1 + 128) >> 8));
                    b = sweet_scaler_clamp(yy + ((454 * d1 + 128) >> 8));
                }
            }
            uint8_t *q = d + (uint64_t)y * dp + (uint64_t)x * 4;
            if (dstBGRA) { q[0]=b; q[1]=g; q[2]=r; q[3]=a; }
            else { q[0]=r; q[1]=g; q[2]=b; q[3]=a; }
        }
    }
    return true;
}

struct sweet_scaler_rect { uint32_t x, y, w, h; };

static bool sweet_scaler_is32(SweetSurface *s);

/* 2026-11-19: a request whose destination is the source turned (W x H into H x W, both 32-bit RGB): QuartzCore's
 * copy_iosurface in landscape (backboardd, 828x1792 -> 1792x828 about 65 times a second). Its rectangles are not
 * decoded yet (they are nonzero); the whole surface is turned. Direction from kern.sweet_scaler_rot (bsd/dev/
 * sweet_scaler.c): 1 clockwise (the source's top row becomes the right column), 2 counter-clockwise. Done in 32x32
 * tiles so the column-wise reads stay in cache. */
extern "C" {
extern int sweet_scaler_rot;
extern int sweet_scaler_rects;
extern int sweet_scaler_swap;
extern int sweet_scaler_wait_ms;
extern uint8_t sweet_scaler_last[0x170];
extern char sweet_scaler_last_what[160];
extern uint32_t sweet_scaler_last_n;
extern uint64_t sweet_scaler_count_copied, sweet_scaler_count_rotated, sweet_scaler_count_refused;
extern uint64_t sweet_scaler_count_gpu, sweet_scaler_count_cpu_fallback, sweet_scaler_gpu_total_ns, sweet_scaler_cpu_ns;
extern uint64_t sweet_scaler_cpu_samples, sweet_scaler_verify_cpu_ns, sweet_scaler_verify_cpu_samples;
extern uint64_t sweet_scaler_gpu_map_ns, sweet_scaler_gpu_encode_ns, sweet_scaler_gpu_wait_ns, sweet_scaler_gpu_timing_samples, sweet_scaler_count_ns;
extern uint64_t sweet_scaler_gpu_complete_samples;
extern uint64_t sweet_scaler_gpu_fallback_reason[10];
extern int sweet_scaler_gpu_verify;
extern uint64_t sweet_scaler_gpu_verify_checks, sweet_scaler_gpu_verify_pass, sweet_scaler_gpu_verify_mismatch, sweet_scaler_gpu_verify_skipped, sweet_scaler_gpu_verify_tolerated;
extern uint64_t sweet_scaler_gpu_verify_redos;
extern char sweet_scaler_gpu_verify_mismatches[3][384];
extern char sweet_scaler_gpu_verify_tolerated_last[384];
extern uint64_t sweet_scaler_rect_refused;
extern char sweet_scaler_rect_last_reason[256];
extern uint64_t sweet_scaler_gpu_setup_ns, sweet_scaler_gpu_setup_max_ns, sweet_scaler_gpu_setup_samples;
extern uint64_t sweet_scaler_gpu_submit_ns, sweet_scaler_gpu_submit_max_ns, sweet_scaler_gpu_submit_samples, sweet_scaler_gpu_submit_over_10ms;
extern char sweet_scaler_gpu_submit_last[384];
extern uint64_t sweet_scaler_gpu_wait_max_ns, sweet_scaler_gpu_wait_over_10ms, sweet_scaler_gpu_wait_timeouts;
extern char sweet_scaler_gpu_wait_last[384];
extern int sweet_scaler_gpu_enabled;
}

/*
 * The A640's A2D/2D engine is the same one used by AppleCLCD::presentGPU.
 * Register definitions and rotation values are from Mesa Turnip's a6xx.xml;
 * packet and setup sequence match the local presentGPU path. Each operation
 * maps the surface's physical pages, waits for its fence, then unmaps them.
 */
extern "C" {
extern bool redwood_gpu_ready(void);
extern int sweet_gpu_window_alloc(uint64_t bytes, uint64_t *base);
extern void sweet_gpu_window_free(uint64_t base, uint64_t bytes);
extern int sweet_gpu_map_at(uint64_t iova, const uint64_t *pages, uint32_t npages);
extern int sweet_gpu_unmap_at(uint64_t iova, uint64_t bytes);
extern int sweet_gpu_pool_alloc(uint64_t bytes, uint64_t *pa);
extern void sweet_gpu_pool_free(uint64_t pa, uint64_t bytes);
extern uint32_t sweet_gpu_submit_v2(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy);
extern uint32_t sweet_gpu_submit_scaler(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy);
extern int sweet_gpu_wait_fence_ns(uint32_t fence, uint64_t timeout_ns);
extern void sweet_gpufreq_boost(void);
extern uint32_t sweet_gpu_current_level_khz(void);
extern void sweet_gpu_fence_snapshot(uint32_t *cached, uint32_t *uncached);
}

static struct {
    bool tried, ok;
    uint64_t pa, va;
    IOMemoryDescriptor *memory;
    IOMemoryMap *map;
    uint32_t *ib;
} sweet_scaler_gpu_ib;

enum {
    SWEET_SCALER_GPU_DISABLED = 0,
    SWEET_SCALER_GPU_NOT_READY,
    SWEET_SCALER_GPU_FORMAT,
    SWEET_SCALER_GPU_LAYOUT,
    SWEET_SCALER_GPU_SCALE,
    SWEET_SCALER_GPU_MAP,
    SWEET_SCALER_GPU_SUBMIT,
    SWEET_SCALER_GPU_INFLIGHT,
    SWEET_SCALER_GPU_VERIFY,
    SWEET_SCALER_GPU_RECT,
};
static bool sweet_scaler_gpu_failed;
/* relish71: the CPU check of a GPU copy costs far more than the copy (every pixel, twice): with kern.sweet_scaler_gpu_verify
 * 1 only until this many of a transform were right; after two wrong ones the CPU does that transform. 2: every copy. */
#define SWEET_SCALER_GPU_CHECKS 4
static uint32_t sweet_scaler_gpu_right[6], sweet_scaler_gpu_wrong[6];
static SweetSurface *sweet_scaler_gpu_quarantine[2];

/* The scaler lock serializes mapping lookup, submission, fence completion and eviction. */
#define SWEET_SCALER_GPU_MAP_CACHE 8
static struct {
    uint32_t id, last_use;
    SweetSurface *surface;
    IOMemoryDescriptor *memory;
    uint64_t iova, bytes;
} sweet_scaler_gpu_maps[SWEET_SCALER_GPU_MAP_CACHE];

static void
sweet_scaler_gpu_update_max(uint64_t *maximum, uint64_t value)
{
	uint64_t old = __atomic_load_n(maximum, __ATOMIC_RELAXED);
	while (old < value && !__atomic_compare_exchange_n(maximum, &old, value, false,
	    __ATOMIC_RELAXED, __ATOMIC_RELAXED)) { }
}
static uint32_t sweet_scaler_gpu_map_clock;

static void
sweet_scaler_gpu_map_drop(unsigned i)
{
    if (sweet_scaler_gpu_maps[i].surface != NULL) {
        sweet_gpu_window_free(sweet_scaler_gpu_maps[i].iova, sweet_scaler_gpu_maps[i].bytes);
        sweet_scaler_gpu_maps[i].surface->release();
        bzero(&sweet_scaler_gpu_maps[i], sizeof(sweet_scaler_gpu_maps[i]));
    }
}

static uint32_t
sweet_scaler_gpu_parity(uint32_t v)
{
    return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^
        (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static uint32_t
sweet_scaler_gpu_pkt4(uint32_t reg, uint32_t cnt)
{
    return 0x40000000u | cnt | (sweet_scaler_gpu_parity(cnt) << 7) |
        ((reg & 0x3ffffu) << 8) | (sweet_scaler_gpu_parity(reg) << 27);
}

static uint32_t
sweet_scaler_gpu_pkt7(uint32_t op, uint32_t cnt)
{
    return 0x70000000u | cnt | (sweet_scaler_gpu_parity(cnt) << 15) |
        ((op & 0x7fu) << 16) | (sweet_scaler_gpu_parity(op) << 23);
}

static const uint32_t sweet_scaler_gpu_init[][2] = {
    {0x9804,0x1f},{0x9805,1},{0xa0f8,1},{0xb600,0x8000},{0x8600,0},
    {0xae03,0x420},{0xae00,0},{0xbe04,0},{0x9600,0x2000000},{0x0e12,1},
    {0x8e01,1},{0x8e04,0x4100000},{0xae04,0},{0xae0f,0x3f},{0xb605,0x44},
    {0xbe00,0x80},{0xbe01,0},{0xab20,0},{0xb182,0},{0xbb11,0},{0xa9a8,0},
    {0xab00,5},{0xa009,3},{0x8811,0x10},{0x8110,0},{0x8818,0},{0x8819,0},
    {0x881a,0},{0x881b,0},{0x881c,0},{0x881d,0},{0x881e,0},{0x88f0,0},
    {0x9236,0},{0x9300,0},{0x9306,1},{0xb183,0},{0x80af,0},{0x8099,0},
    {0x980a,0},{0x9210,0},{0x9211,0},{0x9602,0},{0x9e72,0},{0xb309,0xa2},
    {0xb986,0xfc},{0xa007,0},{0x8864,0},{0xb800,0x102},{0x8e07,0x10000000},
};

static bool
sweet_scaler_gpu_setup_ib(void)
{
    if (sweet_scaler_gpu_ib.ok) return true;
    if (sweet_scaler_gpu_ib.tried) return false;
    sweet_scaler_gpu_ib.tried = true;
    uint64_t pa = 0, win = 0;
    IOMemoryDescriptor *md = NULL;
    IOMemoryMap *map = NULL;
    uint64_t pages[16];           /* 4 KB each, as sweet_gpu_map_at takes them (a VM page here is 16 KB) */
    if (sweet_gpu_pool_alloc(0x10000, &pa) != 0 ||
        (md = IOMemoryDescriptor::withPhysicalAddress(pa, 0x10000, kIODirectionInOut)) == NULL ||
        (map = md->map(kIOMapWriteCombineCache)) == NULL ||
        sweet_gpu_window_alloc(0x10000, &win) != 0) {
        if (map != NULL) map->release();
        if (md != NULL) md->release();
        if (pa != 0) sweet_gpu_pool_free(pa, 0x10000);
        if (win != 0) sweet_gpu_window_free(win, 0x10000);
        return false;
    }
    for (unsigned i = 0; i < 16; i++) pages[i] = pa + (uint64_t)i * 4096;
    if (sweet_gpu_map_at(win, pages, 16) != 0) {
        map->release(); md->release(); sweet_gpu_pool_free(pa, 0x10000); sweet_gpu_window_free(win, 0x10000);
        return false;
    }
    sweet_scaler_gpu_ib.pa = pa;
    sweet_scaler_gpu_ib.va = win;
    sweet_scaler_gpu_ib.memory = md;
    sweet_scaler_gpu_ib.map = map;
    sweet_scaler_gpu_ib.ib = (uint32_t *)map->getVirtualAddress();
    bzero(sweet_scaler_gpu_ib.ib, 0x10000);
    sweet_scaler_gpu_ib.ok = true;
    return true;
}

static bool
sweet_scaler_gpu_map_surface(SweetSurface *s, uint64_t *va, uint64_t *win, uint64_t *mapped)
{
    if (s == NULL || s->memory == NULL) return false;
    uint64_t len = s->memory->getLength();
    uint64_t bytes = (len + 4095) & ~4095ull;
    if (len == 0 || bytes > 0x10000000ull) return false;
    for (unsigned i = 0; i < SWEET_SCALER_GPU_MAP_CACHE; i++) {
        if (sweet_scaler_gpu_maps[i].surface == s && sweet_scaler_gpu_maps[i].id == s->id &&
            sweet_scaler_gpu_maps[i].memory == s->memory && sweet_scaler_gpu_maps[i].bytes == bytes) {
            sweet_scaler_gpu_maps[i].last_use = ++sweet_scaler_gpu_map_clock;
            *va = *win = sweet_scaler_gpu_maps[i].iova;
            *mapped = sweet_scaler_gpu_maps[i].bytes;
            return true;
        }
    }
    /* relish71: in 4 KB steps, the GPU's pages. iOS's VM pages are 16 KB, and this gave the first 4 KB of each as if they
     * followed one another: a quarter of the surface mapped, the rest not. backboardd's turned copy of the screen (every
     * frame of a landscape app) starts at the bottom row: an SMMU fault, a GPU reset, everyone's queued work dropped
     * (Balatro black, 2026-12-26: FAR = rows 1772-1789 of 828x1792). */
    uint32_t npages = (uint32_t)(bytes >> 12);
    uint64_t *pages = IONew(uint64_t, npages);
    if (pages == NULL) return false;
    IOByteCount seg = 0;
    bool ok = true;
    for (uint32_t i = 0; i < npages;) {
        addr64_t pa = s->memory->getPhysicalSegment((uint64_t)i << 12, &seg, kIOMemoryMapperNone);
        if (pa == 0 || (pa & 4095) != 0 || seg == 0) { ok = false; break; }
        do {
            pages[i++] = pa;
            pa += 4096;
            seg = seg > 4096 ? seg - 4096 : 0;
        } while (seg >= 4096 && i < npages);
    }
    if (ok && sweet_gpu_window_alloc(bytes, win) == 0) {
        if (sweet_gpu_map_at(*win, pages, npages) == 0) {
            *va = *win;
            *mapped = bytes;
            unsigned slot = 0;
            for (unsigned i = 0; i < SWEET_SCALER_GPU_MAP_CACHE; i++) {
                if (sweet_scaler_gpu_maps[i].surface == NULL) { slot = i; goto cache_slot_found; }
                if (sweet_scaler_gpu_maps[i].last_use < sweet_scaler_gpu_maps[slot].last_use) slot = i;
            }
cache_slot_found:
            sweet_scaler_gpu_map_drop(slot);
            s->retain();
            sweet_scaler_gpu_maps[slot].id = s->id;
            sweet_scaler_gpu_maps[slot].last_use = ++sweet_scaler_gpu_map_clock;
            sweet_scaler_gpu_maps[slot].surface = s;
            sweet_scaler_gpu_maps[slot].memory = s->memory;
            sweet_scaler_gpu_maps[slot].iova = *win;
            sweet_scaler_gpu_maps[slot].bytes = bytes;
        } else {
            sweet_gpu_window_free(*win, bytes);
            *win = 0;
            ok = false;
        }
    } else {
        ok = false;
    }
    IODelete(pages, uint64_t, npages);
    return ok;
}

/* 0: GPU copy done; otherwise reason suitable for the CPU-fallback counters. */
static uint32_t
sweet_scaler_gpu_blit(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr,
    const sweet_scaler_rect &dr, int rotation)
{
#if XNU_TARGET_OS_OSX
    (void)src; (void)dst; (void)sr; (void)dr; (void)rotation;
    return SWEET_SCALER_GPU_DISABLED; /* macOS keeps the established CPU path */
#else
    if (!sweet_scaler_gpu_enabled) return SWEET_SCALER_GPU_DISABLED;
    if (sweet_scaler_gpu_failed) return SWEET_SCALER_GPU_NOT_READY;
    if (sweet_scaler_gpu_verify == 1 && rotation >= 0 && rotation <= 5 && sweet_scaler_gpu_wrong[rotation] >= 2)
        return SWEET_SCALER_GPU_VERIFY;
    if (!redwood_gpu_ready()) return SWEET_SCALER_GPU_NOT_READY;
    if (src == NULL || dst == NULL || src == dst || !sweet_scaler_is32(src) || !sweet_scaler_is32(dst) ||
        src->memory == NULL || dst->memory == NULL || src->planeCount > 1 || dst->planeCount > 1 ||
        src->bytesPerElement != 4 || dst->bytesPerElement != 4 || src->elementWidth != 1 ||
        src->elementHeight != 1 || dst->elementWidth != 1 || dst->elementHeight != 1) return SWEET_SCALER_GPU_FORMAT;
    if (!src->width || !src->height || !dst->width || !dst->height || src->width > 32767 ||
        src->height > 32767 || dst->width > 32767 || dst->height > 32767 ||
        src->bytesPerRow < src->width * 4 || dst->bytesPerRow < dst->width * 4 ||
        (src->bytesPerRow & 7) || (dst->bytesPerRow & 63) || (src->offset & 63) || (dst->offset & 63) ||
        (uint64_t)src->offset + (uint64_t)(src->height - 1) * src->bytesPerRow + (uint64_t)src->width * 4 > src->allocSize ||
        (uint64_t)dst->offset + (uint64_t)(dst->height - 1) * dst->bytesPerRow + (uint64_t)dst->width * 4 > dst->allocSize ||
        !sr.w || !sr.h || !dr.w || !dr.h || (uint64_t)sr.x + sr.w > src->width ||
        (uint64_t)sr.y + sr.h > src->height || (uint64_t)dr.x + dr.w > dst->width ||
        (uint64_t)dr.y + dr.h > dst->height ||
        (src->bytesPerRow >> 3) > 0x7ffffu || (dst->bytesPerRow >> 6) > 0xffffu) return SWEET_SCALER_GPU_LAYOUT;
    if (rotation < 0 || rotation > 5 || ((rotation == 1 || rotation == 2 || rotation == 3) &&
        (sr.x != 0 || sr.y != 0 || dr.x != 0 || dr.y != 0 || sr.w != src->width || sr.h != src->height ||
         dr.w != dst->width || dr.h != dst->height))) return SWEET_SCALER_GPU_LAYOUT;
    if (((rotation == 1 || rotation == 2) && (dst->width != src->height || dst->height != src->width)) ||
        ((rotation >= 3) && (dst->width != src->width || dst->height != src->height)))
        return SWEET_SCALER_GPU_LAYOUT;
    /* A640's 2D filter is not reliable beyond a 2:1 reduction in one pass.
     * Keep the CPU reference behavior until a verified two-pass path exists. */
    if (rotation == 0 && (sr.w > dr.w * 2u || sr.h > dr.h * 2u))
        return SWEET_SCALER_GPU_SCALE;
    /* relish51: small copies are the CPU's (~0.1 ms; a GPU job costs more than that before it starts). relish50: a
     * mediaanalysisd 64x64 -> 256x256 blit waited 5 s for its fence and timed out; past 3 s the waiter resets the GPU,
     * which drops everyone's queued work (the screen's too). */
    if ((uint64_t)sr.w * sr.h <= 512u * 512u && (uint64_t)dr.w * dr.h <= 512u * 512u)
        return SWEET_SCALER_GPU_SCALE;
    uint64_t setupStart = mach_absolute_time();
    bool setupOK = sweet_scaler_gpu_setup_ib();
    uint64_t setupDone = mach_absolute_time();
    uint64_t setupNs = 0;
    absolutetime_to_nanoseconds(setupDone - setupStart, &setupNs);
    __atomic_add_fetch(&sweet_scaler_gpu_setup_ns, setupNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_setup_samples, 1, __ATOMIC_RELAXED);
    sweet_scaler_gpu_update_max(&sweet_scaler_gpu_setup_max_ns, setupNs);
    if (!setupOK) return SWEET_SCALER_GPU_MAP;

    uint64_t mapStart = setupDone;
    uint64_t srcwin = 0, dstwin = 0, srcva = 0, dstva = 0, srcbytes = 0, dstbytes = 0;
    if (!sweet_scaler_gpu_map_surface(src, &srcva, &srcwin, &srcbytes) ||
        !sweet_scaler_gpu_map_surface(dst, &dstva, &dstwin, &dstbytes)) {
        return SWEET_SCALER_GPU_MAP;
    }
    uint64_t mapDone = mach_absolute_time();
    /* Surface pages are cacheable in the CPU mapping. Clean+invalidate only
     * the rows this blit will read or write so dirty destination pixels cannot
     * later overwrite the GPU result. IOMemoryDescriptor's incoherent flush
     * uses the ARM64 DC CIVAC path (same IOSurface maintenance as SweetSurface). */
    for (uint32_t y = sr.y; y < sr.y + sr.h; y++) {
        uint64_t off = (uint64_t)src->offset + (uint64_t)y * src->bytesPerRow + (uint64_t)sr.x * 4;
        src->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)sr.w * 4);
    }
    for (uint32_t y = dr.y; y < dr.y + dr.h; y++) {
        uint64_t off = (uint64_t)dst->offset + (uint64_t)y * dst->bytesPerRow + (uint64_t)dr.x * 4;
        dst->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)dr.w * 4);
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t *dw = sweet_scaler_gpu_ib.ib, n = 0;
    uint64_t srcaddr = srcva + src->offset, dstaddr = dstva + dst->offset;
    /* Match Turnip tu_clear_blit.cc:r2d_coords(): keep the image base at the
     * surface origin and program absolute destination TL/BR coordinates.
     * Rebasing the base to the first pixel and resetting TL to zero caused
     * A640 sub-rects to be clipped or dropped. */
    uint64_t dstRectOffset = (uint64_t)dr.y * dst->bytesPerRow + (uint64_t)dr.x * 4;
    uint64_t dstRectEnd = (uint64_t)dst->offset + dstRectOffset +
        (uint64_t)(dr.h - 1) * dst->bytesPerRow + (uint64_t)dr.w * 4;
    if (dstRectEnd < dstRectOffset || dstRectEnd > dstbytes || (dstaddr & 63u) != 0)
        return SWEET_SCALER_GPU_LAYOUT;
    uint64_t border = sweet_scaler_gpu_ib.va + 0x800, ts = sweet_scaler_gpu_ib.va + 0x900;
#define SREG(r,v) do { dw[n++] = sweet_scaler_gpu_pkt4((r),1); dw[n++] = (v); } while (0)
#define SEV(e) do { dw[n++] = sweet_scaler_gpu_pkt7(0x46,1); dw[n++] = (e); } while (0)
#define SEVTS(e) do { dw[n++] = sweet_scaler_gpu_pkt7(0x46,4); dw[n++] = (e); dw[n++] = (uint32_t)ts; dw[n++] = (uint32_t)(ts >> 32); dw[n++] = 0; } while (0)
    SEV(0x31);
    SREG(0xbb08, 0xfffff);
    dw[n++] = sweet_scaler_gpu_pkt7(0x26, 0);
    for (unsigned i = 0; i < sizeof(sweet_scaler_gpu_init) / sizeof(sweet_scaler_gpu_init[0]); i++)
        SREG(sweet_scaler_gpu_init[i][0], sweet_scaler_gpu_init[i][1]);
    dw[n++] = sweet_scaler_gpu_pkt4(0xb302,2); dw[n++] = (uint32_t)border; dw[n++] = (uint32_t)(border >> 32);
    dw[n++] = sweet_scaler_gpu_pkt4(0xb180,2); dw[n++] = (uint32_t)border; dw[n++] = (uint32_t)(border >> 32);
    SEVTS(0x1d); SEV(0x19); SEV(0x31); dw[n++] = sweet_scaler_gpu_pkt7(0x26,0);
    SREG(0x8c01, 0);
    uint32_t rotate = rotation == 1 ? 1 : rotation == 2 ? 3 : rotation;
    uint32_t cntl = 0x00f03000u | rotate; /* 8888 UNORM, write RGBA, A6XX ROTATE[2:0] */
    SREG(0x8c00, cntl); SREG(0x8400, cntl); SREG(0xacc0, 0xf180);
    dw[n++] = sweet_scaler_gpu_pkt4(0x8405,2);
    dw[n++] = dr.x | (dr.y << 16);
    dw[n++] = (dr.x + dr.w - 1) | ((dr.y + dr.h - 1) << 16);
    dw[n++] = sweet_scaler_gpu_pkt4(0x8401,4);
    dw[n++] = sr.x << 8; dw[n++] = (sr.x + sr.w - 1) << 8;
    dw[n++] = sr.y << 8; dw[n++] = (sr.y + sr.h - 1) << 8;
    uint32_t srcInfo = 0x00500030u | (sweet_scaler_fourcc(src->pixelFormat,'B','G','R','A') ? 0x400u : 0u) | 0x10000u;
    uint32_t dstInfo = 0x00000030u | (sweet_scaler_fourcc(dst->pixelFormat,'B','G','R','A') ? 0x400u : 0u);
    dw[n++] = sweet_scaler_gpu_pkt4(0xb4c0,5); dw[n++] = srcInfo;
    dw[n++] = src->width | (src->height << 15); dw[n++] = (uint32_t)srcaddr; dw[n++] = (uint32_t)(srcaddr >> 32);
    dw[n++] = src->bytesPerRow << 3;
    dw[n++] = sweet_scaler_gpu_pkt4(0xb4ca,3); dw[n++] = (uint32_t)srcaddr; dw[n++] = (uint32_t)(srcaddr >> 32); dw[n++] = 0;
    dw[n++] = sweet_scaler_gpu_pkt4(0x8c17,4); dw[n++] = dstInfo;
    dw[n++] = (uint32_t)dstaddr; dw[n++] = (uint32_t)(dstaddr >> 32); dw[n++] = dst->bytesPerRow >> 6;
    dw[n++] = sweet_scaler_gpu_pkt4(0x8c20,3); dw[n++] = (uint32_t)dstaddr; dw[n++] = (uint32_t)(dstaddr >> 32); dw[n++] = 0;
    dw[n++] = sweet_scaler_gpu_pkt7(0x2c,1); dw[n++] = 3;
    SEVTS(0x1d); SEVTS(0x1c); SEVTS(0x04);
#undef SREG
#undef SEV
#undef SEVTS
    __asm__ volatile ("dsb sy" ::: "memory");
    uint64_t encodeDone = mach_absolute_time();
    uint64_t ibva = sweet_scaler_gpu_ib.va;
    bool busy = false;
    uint32_t levelBeforeSubmit = sweet_gpu_current_level_khz();
    uint64_t submitStart = mach_absolute_time();
    sweet_gpufreq_boost();
    static uint32_t rectProgramLog;
    if ((dr.x != 0 || dr.y != 0 || dr.w != dst->width || dr.h != dst->height) && rectProgramLog++ < 8) {
        IOLog("SWEET SCALER GPU RECT: dstBase=%#llx stride=%u dstTL=(%u,%u) dstBR=(%u,%u) srcTL=(%u,%u) srcBR=(%u,%u) Turnip=r2d_coords absolute\n",
            (unsigned long long)(dstva + dst->offset), dst->bytesPerRow, dr.x, dr.y,
            dr.x + dr.w - 1, dr.y + dr.h - 1, sr.x, sr.y, sr.x + sr.w - 1, sr.y + sr.h - 1);
    }
    uint32_t fence = sweet_gpu_submit_scaler(&ibva, &n, 1, &busy);
    uint64_t submitDone = mach_absolute_time();
    uint32_t levelAfterSubmit = sweet_gpu_current_level_khz();
    uint64_t submitNs = 0;
    absolutetime_to_nanoseconds(submitDone - submitStart, &submitNs);
    __atomic_add_fetch(&sweet_scaler_gpu_submit_ns, submitNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_submit_samples, 1, __ATOMIC_RELAXED);
    sweet_scaler_gpu_update_max(&sweet_scaler_gpu_submit_max_ns, submitNs);
    if (submitNs > 10000000ull) {
        __atomic_add_fetch(&sweet_scaler_gpu_submit_over_10ms, 1, __ATOMIC_RELAXED);
        snprintf(sweet_scaler_gpu_submit_last, sizeof(sweet_scaler_gpu_submit_last),
            "submit=%llu.%03llu us fence=%u levels=%u->%u kHz src=%08x %ux%u rect=%u,%u %ux%u dst=%08x %ux%u rect=%u,%u %ux%u rot=%d",
            submitNs / 1000, submitNs % 1000, fence, levelBeforeSubmit, levelAfterSubmit,
            src->pixelFormat, src->width, src->height, sr.x, sr.y, sr.w, sr.h,
            dst->pixelFormat, dst->width, dst->height, dr.x, dr.y, dr.w, dr.h, rotation);
    }
    if (fence == 0) {
        return SWEET_SCALER_GPU_SUBMIT;
    }
    uint32_t levelBefore = sweet_gpu_current_level_khz();
    uint64_t waitStart = mach_absolute_time();
    uint32_t fenceStartCached = 0, fenceStartUncached = 0;
    sweet_gpu_fence_snapshot(&fenceStartCached, &fenceStartUncached);
    int waitError = sweet_gpu_wait_fence_ns(fence, 5000000000ull);
    uint32_t fenceEndCached = 0, fenceEndUncached = 0;
    sweet_gpu_fence_snapshot(&fenceEndCached, &fenceEndUncached);
    uint64_t waitDone = mach_absolute_time();
    if (waitError != 0) IOLog("SWEET SCALER FENCE: want=%u start cached/uncached=%u/%u end=%u/%u waitError=%d\n",
        fence, fenceStartCached, fenceStartUncached, fenceEndCached, fenceEndUncached, waitError);
    uint32_t levelAfter = sweet_gpu_current_level_khz();
    uint64_t mapNs = 0, encodeNs = 0, waitNs = 0;
    absolutetime_to_nanoseconds(mapDone - mapStart, &mapNs);
    absolutetime_to_nanoseconds(encodeDone - mapDone, &encodeNs);
    absolutetime_to_nanoseconds(waitDone - waitStart, &waitNs);
    __atomic_add_fetch(&sweet_scaler_gpu_map_ns, mapNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_encode_ns, encodeNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_wait_ns, waitNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_timing_samples, 1, __ATOMIC_RELAXED);
    sweet_scaler_gpu_update_max(&sweet_scaler_gpu_wait_max_ns, waitNs);
    if (waitNs > 10000000ull) __atomic_add_fetch(&sweet_scaler_gpu_wait_over_10ms, 1, __ATOMIC_RELAXED);
    if (waitNs > 10000000ull || waitError != 0) {
        snprintf(sweet_scaler_gpu_wait_last, sizeof(sweet_scaler_gpu_wait_last),
            "fence=%u wait=%llu.%03llu us result=%d level=%u->%u kHz src=%08x %ux%u rect=%u,%u %ux%u dst=%08x %ux%u rect=%u,%u %ux%u rot=%d",
            fence, waitNs / 1000, waitNs % 1000, waitError, levelBefore, levelAfter,
            src->pixelFormat, src->width, src->height, sr.x, sr.y, sr.w, sr.h,
            dst->pixelFormat, dst->width, dst->height, dr.x, dr.y, dr.w, dr.h, rotation);
    }
    if (waitError != 0) {
        __atomic_add_fetch(&sweet_scaler_gpu_wait_timeouts, 1, __ATOMIC_RELAXED);
        /* The GPU may still be reading/writing these pages. Keep one retained
         * pair and both mappings alive; never run the CPU fallback over an
         * in-flight blit or hand its pages back to IOSurface. */
        if (sweet_scaler_gpu_quarantine[0] == NULL) {
            src->retain(); dst->retain();
            sweet_scaler_gpu_quarantine[0] = src;
            sweet_scaler_gpu_quarantine[1] = dst;
        }
        sweet_scaler_gpu_failed = true;
        return SWEET_SCALER_GPU_INFLIGHT;
    }
    for (uint32_t y = dr.y; y < dr.y + dr.h; y++) {
        uint64_t off = (uint64_t)dst->offset + (uint64_t)y * dst->bytesPerRow + (uint64_t)dr.x * 4;
        dst->memory->performOperation(kIOMemoryIncoherentIOFlush, off, (uint64_t)dr.w * 4);
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    /* Use the same converted stage intervals so request time and stage totals reconcile. */
    __atomic_add_fetch(&sweet_scaler_gpu_total_ns, mapNs + encodeNs + submitNs + waitNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_gpu_complete_samples, 1, __ATOMIC_RELAXED);
    return 0;
#endif
}

static bool
sweet_scaler_is32(SweetSurface *s)
{
    return s && (sweet_scaler_fourcc(s->pixelFormat, 'B','G','R','A') || sweet_scaler_fourcc(s->pixelFormat, 'R','G','B','A'));
}

static bool
sweet_scaler_turned(SweetSurface *src, SweetSurface *dst)
{
    return sweet_scaler_is32(src) && sweet_scaler_is32(dst) && src->width && src->height &&
        src->width != src->height && src->width == dst->height && src->height == dst->width;
}

static bool
sweet_scaler_rotate(SweetSurface *src, SweetSurface *dst, int dir, uintptr_t dstOverride = 0)
{
    if (src != NULL && dstOverride == 0 && sweet_scaler_gpu_drawn(src)) sweet_surface_gpu_wait(src, 1, false);       /* relish107 */
    if (dir < 1 || dir > 5) return false;
    uintptr_t sb = src->kernelAddress(), db = dstOverride ? dstOverride : dst->kernelAddress();
    if (!sb || !db) return false;
    uint32_t sw = src->width, sh = src->height, dw = dst->width, dh = dst->height;
    uint32_t sp = src->bytesPerRow, dp = dst->bytesPerRow;
    if ((dir == 1 || dir == 2) ? (dw != sh || dh != sw) : (dw != sw || dh != sh)) return false;
    if (sw > 16384 || sh > 16384 || sp < sw * 4 || dp < dw * 4) return false;
    uint64_t srcEnd = (uint64_t)(sh - 1) * sp + (uint64_t)sw * 4 + src->offset;
    uint64_t dstEnd = (uint64_t)(dh - 1) * dp + (uint64_t)dw * 4 + dst->offset;
    if (srcEnd > src->allocSize || dstEnd > dst->allocSize) return false;
    const uint8_t *s = (const uint8_t *)sb + src->offset;
    uint8_t *d = (uint8_t *)db + dst->offset;
    bool swapRB = src->pixelFormat != dst->pixelFormat;
    for (uint32_t ty = 0; ty < dh; ty += 32) {
        for (uint32_t tx = 0; tx < dw; tx += 32) {
            uint32_t ey = ty + 32 < dh ? ty + 32 : dh, ex = tx + 32 < dw ? tx + 32 : dw;
            for (uint32_t y = ty; y < ey; y++) {
                uint32_t *q = (uint32_t *)(d + (uint64_t)y * dp);
                for (uint32_t x = tx; x < ex; x++) {
                    /* Turnip A2D ROTATE: 90/270, 180 and the two axis flips. */
                    uint32_t sx, sy;
                    switch (dir) {
                    case 1: sx = y;        sy = sh - 1 - x; break; /* clockwise */
                    case 2: sx = sw - 1 - y; sy = x;        break; /* counter-clockwise */
                    case 3: sx = sw - 1 - x; sy = sh - 1 - y; break;
                    case 4: sx = sw - 1 - x; sy = y;        break;
                    default:sx = x;        sy = sh - 1 - y; break;
                    }
                    uint32_t v = *(const uint32_t *)(s + (uint64_t)sy * sp + (uint64_t)sx * 4);
                    if (swapRB) v = (v & 0xff00ff00u) | ((v >> 16) & 0xffu) | ((v & 0xffu) << 16);
                    q[x] = v;
                }
            }
        }
    }
    return true;
}

static void
sweet_scaler_note(const uint8_t *in, const char *what, SweetSurface *src, SweetSurface *dst, uint32_t srcID, uint32_t dstID)
{
    bcopy(in, sweet_scaler_last, sizeof(sweet_scaler_last));
    sweet_scaler_last_n++;
    snprintf(sweet_scaler_last_what, sizeof(sweet_scaler_last_what), "%s src=%u %08x %ux%u rows %u dst=%u %08x %ux%u rows %u", what,
        srcID, src ? src->pixelFormat : 0, src ? src->width : 0, src ? src->height : 0, src ? src->bytesPerRow : 0,
        dstID, dst ? dst->pixelFormat : 0, dst ? dst->width : 0, dst ? dst->height : 0, dst ? dst->bytesPerRow : 0);
}

/* 2026-11-22: rectangle requests (sub-rectangle of the source into a sub-rectangle of the destination). ImageIO
 * stitches HEIC grid tiles with these: each 512x512 tile (clipped at the right/bottom edge) goes to its place in the
 * whole picture. They were all refused, which left the wallpapers (iOS and macOS) with missing and stale squares.
 * Request layout, from a refused request (Sonoma Horizon, the bottom-right tile):
 *   +000 u32 source surface ID          +004 u32 destination surface ID
 *   +028 u64 source x   +030 u64 source y   +038 u64 source width   +040 u64 source height   (16.16 fixed point)
 *   +048 u32 source surface width       +04c u32 source surface height
 *   +060 u32 dest x  +064 dest y  +068 dest width  +06c dest height  (pixels)
 *   +070 u32 destination surface width  +074 u32 destination surface height
 * Taken only when both surfaces' sizes match +048/+070 (which also tells the IDs' order), so the full-surface and the
 * turned (copy_iosurface) paths below are unchanged (relish72: the turned one goes the same way as these now). Scaling is nearest-neighbour, formats as sweet_scaler_convert. */
static inline uint64_t
sweet_scaler_u64(const uint8_t *p)
{
    uint64_t v;
    bcopy(p, &v, sizeof(v));
    return v;
}

static bool
sweet_scaler_parse_rects(const uint8_t *in, SweetSurface *dst, SweetSurface *src, sweet_scaler_rect *sr,
    sweet_scaler_rect *dr, const char **why)
{
    if (why) *why = "unknown";
    /* 2026-11-23: +000 is the DESTINATION (as the rest of this file has it; the turned copy depends on it), with its
     * size at +048 and its rectangle at +028..+040 (16.16); the source is +004, size at +070, rectangle at +060..+06c
     * (pixels). Read the other way round (first version), the copies went from the empty tiles into the decoded
     * picture: wallpapers came out black. Example: dst 56x56 thumbnail <- src 128x64 whole (0,0 128x64).
     * Later the same day (macOS login solid green, iOS home screen black) the order of the logged copies showed the
     * first reading was right after all: the black then came from '420f' sources being refused part-way. Which way the
     * copy goes is now kern.sweet_scaler_swap (externalMethod); the names here stay +000 "dst", +004 "src". */
    uint32_t dW = sweet_scaler_u32(in + 0x48), dH = sweet_scaler_u32(in + 0x4c);
    uint32_t sW = sweet_scaler_u32(in + 0x70), sH = sweet_scaler_u32(in + 0x74);
    if (!dst || !src) { if (why) *why = "missing-surface"; return false; }
    if (!dW || !dH || !sW || !sH) { if (why) *why = "zero-declared-size"; return false; }
    if (dst->width != dW || dst->height != dH || src->width != sW || src->height != sH) {
        if (why) *why = "declared-size-mismatch";
        return false;
    }
    uint64_t dx = sweet_scaler_u64(in + 0x28) >> 16, dy = sweet_scaler_u64(in + 0x30) >> 16;
    uint64_t dw = sweet_scaler_u64(in + 0x38) >> 16, dh = sweet_scaler_u64(in + 0x40) >> 16;
    uint32_t sx = sweet_scaler_u32(in + 0x60), sy = sweet_scaler_u32(in + 0x64);
    uint32_t sw = sweet_scaler_u32(in + 0x68), sh = sweet_scaler_u32(in + 0x6c);
    /* a zero rectangle means the whole surface */
    if (!dw && !dh && !dx && !dy) { dw = dW; dh = dH; }
    if (!sw && !sh && !sx && !sy) { sw = sW; sh = sH; }
    if (!sw || !sh || !dw || !dh) { if (why) *why = "empty-rectangle"; return false; }
    if ((uint64_t)sx + sw > sW || (uint64_t)sy + sh > sH) {
        if (why) *why = "source-rect-out-of-bounds";
        return false;
    }
    if (dx + dw > dW || dy + dh > dH) {
        if (why) *why = "destination-rect-out-of-bounds";
        return false;
    }
    *sr = (sweet_scaler_rect){ sx, sy, sw, sh };
    *dr = (sweet_scaler_rect){ (uint32_t)dx, (uint32_t)dy, (uint32_t)dw, (uint32_t)dh };
    if (why) *why = "ok";
    return true;
}

/*
 * 2026-11-23: one YUV biplanar surface's planes, bounds-checked against the surface's allocation. sub: chroma
 * subsampling, 2 for '420f'/'420v' (one CbCr pair per 2x2 pixels), 1 for '444f'/'444v' (a pair per pixel; macOS's
 * login and desktop wallpapers and iOS's iPhone 14 Pro wallpapers come as '444f'). video: '...v' (16-235/240).
 */
struct sweet_scaler_yuv { uint8_t *y, *uv; uint32_t yp, uvp, sub; bool video; };

static bool
sweet_scaler_yuv_kind(uint32_t f, uint32_t *sub, bool *video)
{
    if (sweet_scaler_fourcc(f, '4','2','0','f')) { *sub = 2; *video = false; return true; }
    if (sweet_scaler_fourcc(f, '4','2','0','v')) { *sub = 2; *video = true; return true; }
    if (sweet_scaler_fourcc(f, '4','4','4','f')) { *sub = 1; *video = false; return true; }
    if (sweet_scaler_fourcc(f, '4','4','4','v')) { *sub = 1; *video = true; return true; }
    return false;
}

static bool
sweet_scaler_yuv_planes(SweetSurface *s, uintptr_t base, sweet_scaler_yuv *o)
{
    uint32_t w = s->width, h = s->height;
    if (!sweet_scaler_yuv_kind(s->pixelFormat, &o->sub, &o->video) || s->planeCount < 2) return false;
    uint64_t cw = ((uint64_t)w + o->sub - 1) / o->sub, ch = ((uint64_t)h + o->sub - 1) / o->sub;
    o->yp = s->planes[0].bytesPerRow;
    o->uvp = s->planes[1].bytesPerRow;
    if (o->yp < w || o->uvp < cw * 2) return false;
    if ((uint64_t)(h - 1) * o->yp + w + s->planes[0].offset > s->allocSize ||
        (ch - 1) * o->uvp + cw * 2 + s->planes[1].offset > s->allocSize) return false;
    o->y = (uint8_t *)base + s->planes[0].offset;
    o->uv = (uint8_t *)base + s->planes[1].offset;
    return true;
}

/*
 * relish47: 10-bit 4:2:0, 'x420' (video range) and 'xf20' (full range): P010 layout, 16-bit samples with the value in
 * the top 10 bits, Y plane then interleaved Cb Cr at half size. chronod (widgets) asked for 'xf20' -> 'xf20'
 * thumbnails (128x64 -> 56x56) 144 times in one session, all refused: those images were never drawn. The display
 * writeback reads and writes it; this nearest-neighbour copy is the fallback for 10-bit -> 10-bit.
 */
static bool
sweet_scaler_p010_kind(uint32_t f, bool *video)
{
    if (sweet_scaler_fourcc(f, 'x','4','2','0')) { *video = true; return true; }
    if (sweet_scaler_fourcc(f, 'x','f','2','0')) { *video = false; return true; }
    return false;
}

static bool
sweet_scaler_p010_is(SweetSurface *s)
{
    bool v;
    return s != NULL && sweet_scaler_p010_kind(s->pixelFormat, &v);
}

static bool
sweet_scaler_p010_planes(SweetSurface *s, uintptr_t base, sweet_scaler_yuv *o)
{
    uint32_t w = s->width, h = s->height;
    if (!sweet_scaler_p010_kind(s->pixelFormat, &o->video) || s->planeCount < 2 || !w || !h) return false;
    uint64_t cw = ((uint64_t)w + 1) / 2, ch = ((uint64_t)h + 1) / 2;
    o->sub = 2;
    o->yp = s->planes[0].bytesPerRow;
    o->uvp = s->planes[1].bytesPerRow;
    if (o->yp < w * 2u || o->uvp < cw * 4 || (o->yp & 1) || (o->uvp & 3) || (s->planes[0].offset & 1) ||
        (s->planes[1].offset & 3)) return false;
    if ((uint64_t)(h - 1) * o->yp + (uint64_t)w * 2 + s->planes[0].offset > s->allocSize ||
        (ch - 1) * o->uvp + cw * 4 + s->planes[1].offset > s->allocSize) return false;
    o->y = (uint8_t *)base + s->planes[0].offset;
    o->uv = (uint8_t *)base + s->planes[1].offset;
    return true;
}

static bool
sweet_scaler_p010_copy(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr, const sweet_scaler_rect &dr,
    uintptr_t dstOverride)
{
    if (!sr.w || !sr.h || !dr.w || !dr.h || (uint64_t)sr.x + sr.w > src->width || (uint64_t)sr.y + sr.h > src->height ||
        (uint64_t)dr.x + dr.w > dst->width || (uint64_t)dr.y + dr.h > dst->height) return false;
    sweet_scaler_cached view(src, dst, dstOverride);
    sweet_scaler_yuv a = {}, b = {};
    if (!view.sb || !view.db || !sweet_scaler_p010_planes(src, view.sb, &a) || !sweet_scaler_p010_planes(dst, view.db, &b))
        return false;
    for (uint32_t y = 0; y < dr.h; y++) {
        uint32_t sy = sr.y + (uint32_t)((uint64_t)y * sr.h / dr.h);
        const uint16_t *in = (const uint16_t *)(a.y + (uint64_t)sy * a.yp);
        uint16_t *out = (uint16_t *)(b.y + (uint64_t)(dr.y + y) * b.yp);
        for (uint32_t x = 0; x < dr.w; x++)
            out[dr.x + x] = in[sr.x + (uint32_t)((uint64_t)x * sr.w / dr.w)];
    }
    const uint32_t sch = (src->height + 1) / 2, scw = (src->width + 1) / 2, dch = (dst->height + 1) / 2,
        dcw = (dst->width + 1) / 2;
    for (uint32_t cy = 0; cy < (dr.h + 1) / 2 && dr.y / 2 + cy < dch; cy++) {
        uint32_t scy = (sr.y + (uint32_t)((uint64_t)(2 * cy) * sr.h / dr.h)) / 2;
        if (scy >= sch) scy = sch - 1;
        const uint16_t *in = (const uint16_t *)(a.uv + (uint64_t)scy * a.uvp);
        uint16_t *out = (uint16_t *)(b.uv + (uint64_t)(dr.y / 2 + cy) * b.uvp);
        for (uint32_t cx = 0; cx < (dr.w + 1) / 2 && dr.x / 2 + cx < dcw; cx++) {
            uint32_t scx = (sr.x + (uint32_t)((uint64_t)(2 * cx) * sr.w / dr.w)) / 2;
            if (scx >= scw) scx = scw - 1;
            out[2 * (dr.x / 2 + cx)] = in[2 * scx];
            out[2 * (dr.x / 2 + cx) + 1] = in[2 * scx + 1];
        }
    }
    return true;
}

static bool
sweet_scaler_p010_whole(SweetSurface *src, SweetSurface *dst, uintptr_t dstOverride)
{
    sweet_scaler_rect ws = {0, 0, src->width, src->height}, wd = {0, 0, dst->width, dst->height};
    return sweet_scaler_p010_copy(src, dst, ws, wd, dstOverride);
}

/*
 * relish47: a YUV 4:2:0 picture turned 90 degrees while it is scaled. In landscape backboardd asks for each video
 * frame (e.g. 854x480) in a surface with width and height swapped (the panel is portrait); scaled without turning,
 * the video came out squished and upright. The display writeback's pipes cannot turn on this chip (no inline
 * rotation before DPU 6), so this is done on the CPU, nearest neighbour, through cached views. Direction as the
 * turned 32-bit copies: kern.sweet_scaler_rot 1 clockwise (the source's top row becomes the right column, default),
 * 2 counter-clockwise. 8-bit NV12 in and out ('420v'/'420f'), the case video uses.
 */
static bool
sweet_scaler_turned_rect(const sweet_scaler_rect &fr, const sweet_scaler_rect &tr)
{
    return fr.w && fr.h && tr.w && tr.h && fr.w != fr.h && tr.w != tr.h && ((fr.w > fr.h) != (tr.w > tr.h));
}

static uint64_t sweet_scaler_turn_ns, sweet_scaler_turn_n;

static bool
sweet_scaler_yuv_turn(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &fr, const sweet_scaler_rect &tr,
    int dir, uint32_t xform = 0)
{
    /* relish48: the request carries the transform: +020 low 3 bits (backboardd: 0x3000 upright, 0x3007 landscape).
     * Read as bit 2 = turn 90 degrees clockwise, then bit 0 = mirror left-right, bit 1 = mirror top-bottom on the result:
     * 4 clockwise, 7 = 4 + both mirrors = counter-clockwise (relish47 turned 7 clockwise: video upside down). 5 and 6
     * (turn + one mirror) follow the same reading, not yet seen. Without a transform: kern.sweet_scaler_rot. */
    bool flipx = false, flipy = false;
    if (xform & 4u) {
        dir = 1;
        flipx = (xform & 1u) != 0;
        flipy = (xform & 2u) != 0;
    } else if (dir == 2) {
        flipx = flipy = true;
        dir = 1;
    }
    uint32_t ss = 0, ds = 0;
    bool sv, dv;
    if (src == NULL || dst == NULL || src == dst || (dir != 1 && dir != 2 && !(xform & 4u)) ||
        !sweet_scaler_yuv_kind(src->pixelFormat, &ss, &sv) || ss != 2 ||
        !sweet_scaler_yuv_kind(dst->pixelFormat, &ds, &dv) || ds != 2 || !sweet_scaler_turned_rect(fr, tr) ||
        (uint64_t)fr.x + fr.w > src->width || (uint64_t)fr.y + fr.h > src->height ||
        (uint64_t)tr.x + tr.w > dst->width || (uint64_t)tr.y + tr.h > dst->height || tr.w > 8192 || tr.h > 8192) return false;
    uint64_t t0 = mach_absolute_time();
    sweet_scaler_cached view(src, dst, 0);
    sweet_scaler_yuv a = {}, b = {};
    if (!view.sb || !view.db || !sweet_scaler_yuv_planes(src, view.sb, &a) || !sweet_scaler_yuv_planes(dst, view.db, &b))
        return false;
    /* destination (x, y) <- source (sxOfY[y], syOfX[x]) clockwise; (sxOfY'[y], syOfX'[x]) mirrored counter-clockwise */
    uint32_t *sxOfY = IONew(uint32_t, tr.h), *syOfX = IONew(uint32_t, tr.w);
    if (sxOfY == NULL || syOfX == NULL) {
        if (sxOfY) IODelete(sxOfY, uint32_t, tr.h);
        if (syOfX) IODelete(syOfX, uint32_t, tr.w);
        return false;
    }
    for (uint32_t y = 0; y < tr.h; y++) {
        uint32_t k = flipy ? tr.h - 1 - y : y;
        sxOfY[y] = fr.x + (uint32_t)(((uint64_t)k * fr.w) / tr.h);
    }
    for (uint32_t x = 0; x < tr.w; x++) {
        uint32_t k = flipx ? x : tr.w - 1 - x;
        syOfX[x] = fr.y + (uint32_t)(((uint64_t)k * fr.h) / tr.w);
    }
    for (uint32_t y = 0; y < tr.h; y++) {
        uint8_t *q = b.y + (uint64_t)(tr.y + y) * b.yp + tr.x;
        const uint8_t *col = a.y + sxOfY[y];
        for (uint32_t x = 0; x < tr.w; x++)
            q[x] = col[(uint64_t)syOfX[x] * a.yp];
    }
    const uint32_t scw = (src->width + 1) / 2, sch = (src->height + 1) / 2;
    for (uint32_t cy = 0; cy < tr.h / 2; cy++) {
        uint8_t *q = b.uv + (uint64_t)(tr.y / 2 + cy) * b.uvp + (tr.x & ~1u);
        uint32_t scx = sxOfY[2 * cy] / 2;
        if (scx >= scw) scx = scw - 1;
        for (uint32_t cx = 0; cx < tr.w / 2; cx++) {
            uint32_t scy = syOfX[2 * cx] / 2;
            if (scy >= sch) scy = sch - 1;
            const uint8_t *p = a.uv + (uint64_t)scy * a.uvp + 2u * scx;
            q[2 * cx] = p[0];
            q[2 * cx + 1] = p[1];
        }
    }
    IODelete(sxOfY, uint32_t, tr.h);
    IODelete(syOfX, uint32_t, tr.w);
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    sweet_scaler_turn_ns += ns;
    sweet_scaler_turn_n++;
    return true;
}

/*
 * A rectangle of the source into a rectangle of the destination, nearest neighbour.
 * Source: BGRA, RGBA, 420f, 420v, 444f, 444v. Destination: BGRA, RGBA, and (2026-11-23) the same YUV formats: PosterBoard's wallpaper tiles
 * are cut from the BGRA picture into '420f' tile surfaces; refusing those after other tiles had been done left the
 * wallpaper black. YUV <-> RGB as the full-surface path: BT.601, '420f' full range, '420v' video range. YUV -> YUV is
 * copied as it is (luma per pixel, chroma per 2x2 block).
 */
static bool
sweet_scaler_convert_rect(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr,
    const sweet_scaler_rect &dr, uintptr_t dstOverride = 0, const char **why = NULL)
{
    if (src != NULL && dstOverride == 0 && sweet_scaler_gpu_drawn(src)) sweet_surface_gpu_wait(src, 1, false);       /* relish107 */
    if (why) *why = "unknown";
    if (src == NULL || dst == NULL || src->width > 16384 || src->height > 16384 ||
        dst->width > 16384 || dst->height > 16384) { if (why) *why = "surface-size"; return false; }
    if (sweet_scaler_p010_is(src) && sweet_scaler_p010_is(dst)) {
        bool done = sweet_scaler_p010_copy(src, dst, sr, dr, dstOverride);
        if (why) *why = done ? "ok" : "p010-layout";
        return done;
    }
    sweet_scaler_cached view(src, dst, dstOverride);
    uintptr_t sb = view.sb, db = view.db;
    if (!sb || !db) { if (why) *why = "surface-not-mapped"; return false; }
    bool srcBGRA = sweet_scaler_fourcc(src->pixelFormat, 'B','G','R','A');
    bool srcRGBA = sweet_scaler_fourcc(src->pixelFormat, 'R','G','B','A');
    bool dstBGRA = sweet_scaler_fourcc(dst->pixelFormat, 'B','G','R','A');
    bool dstRGBA = sweet_scaler_fourcc(dst->pixelFormat, 'R','G','B','A');
    uint32_t ssub, dsub;
    bool svid, dvid;
    bool srcYUV = sweet_scaler_yuv_kind(src->pixelFormat, &ssub, &svid);
    bool dstYUV = sweet_scaler_yuv_kind(dst->pixelFormat, &dsub, &dvid);
    if ((!srcBGRA && !srcRGBA && !srcYUV) || (!dstBGRA && !dstRGBA && !dstYUV)) {
        if (why) *why = "unsupported-format";
        return false;
    }
    uint32_t sW = src->width, sH = src->height, dW = dst->width, dH = dst->height;
    uint32_t sp = src->bytesPerRow, dp = dst->bytesPerRow;
    const uint8_t *s = NULL;
    uint8_t *d = NULL;
    sweet_scaler_yuv sy4 = {}, dy4 = {};
    if (srcYUV) {
        if (!sweet_scaler_yuv_planes(src, sb, &sy4)) { if (why) *why = "source-yuv-layout"; return false; }
    } else {
        if (sp < sW * 4 || (uint64_t)(sH - 1) * sp + (uint64_t)sW * 4 + src->offset > src->allocSize) {
            if (why) *why = "source-stride-or-allocation";
            return false;
        }
        s = (const uint8_t *)sb + src->offset;
    }
    if (dstYUV) {
        if (!sweet_scaler_yuv_planes(dst, db, &dy4)) { if (why) *why = "destination-yuv-layout"; return false; }
    } else {
        if (dp < dW * 4 || (uint64_t)(dH - 1) * dp + (uint64_t)dW * 4 + dst->offset > dst->allocSize) {
            if (why) *why = "destination-stride-or-allocation";
            return false;
        }
        d = (uint8_t *)db + dst->offset;
    }
    bool same32 = (srcBGRA && dstBGRA) || (srcRGBA && dstRGBA);
    /* relish51: 32-bit pictures made more than 2x smaller are averaged (box filter; colours are premultiplied, so all four
     * channels alike), as a scaler does. Nearest neighbour kept 1 pixel in 16 of the lock screen poster's 828x1792 ->
     * 207x448 picture: aliasing, lines out of fine detail. Up to 2x stays as it was (the GPU path's reference). */
    if (!srcYUV && !dstYUV && sr.w && sr.h && dr.w && dr.h && (sr.w > dr.w * 2u || sr.h > dr.h * 2u)) {
        const bool swapRB = !same32;
        for (uint32_t y = 0; y < dr.h; y++) {
            uint32_t y0 = sr.y + (uint32_t)((uint64_t)y * sr.h / dr.h);
            uint32_t y1 = sr.y + (uint32_t)((uint64_t)(y + 1) * sr.h / dr.h);
            if (y1 <= y0) y1 = y0 + 1;
            uint8_t *q = d + (uint64_t)(dr.y + y) * dp + (uint64_t)dr.x * 4;
            for (uint32_t x = 0; x < dr.w; x++, q += 4) {
                uint32_t x0 = sr.x + (uint32_t)((uint64_t)x * sr.w / dr.w);
                uint32_t x1 = sr.x + (uint32_t)((uint64_t)(x + 1) * sr.w / dr.w);
                if (x1 <= x0) x1 = x0 + 1;
                uint64_t c0 = 0, c1 = 0, c2 = 0, c3 = 0, cnt = (uint64_t)(x1 - x0) * (y1 - y0);
                for (uint32_t yy = y0; yy < y1; yy++) {
                    const uint8_t *in = s + (uint64_t)yy * sp + (uint64_t)x0 * 4;
                    for (uint32_t xx = x0; xx < x1; xx++, in += 4) {
                        c0 += in[0]; c1 += in[1]; c2 += in[2]; c3 += in[3];
                    }
                }
                q[swapRB ? 2 : 0] = (uint8_t)((c0 + cnt / 2) / cnt);
                q[1] = (uint8_t)((c1 + cnt / 2) / cnt);
                q[swapRB ? 0 : 2] = (uint8_t)((c2 + cnt / 2) / cnt);
                q[3] = (uint8_t)((c3 + cnt / 2) / cnt);
            }
        }
        if (why) *why = "ok";
        return true;
    }
    /* relish43: the same fast same-size YUV 4:2:0 -> 32-bit loop as the full-surface path, for rectangle requests */
    if (srcYUV && !dstYUV && sy4.sub == 2 && sr.w == dr.w && sr.h == dr.h && !(sr.x & 1) && !(dp & 3) && !(((uintptr_t)d) & 3)) {
        sweet_scaler_fast_rect++;
        const bool bgra = dstBGRA, vid = sy4.video;
        for (uint32_t y = 0; y < dr.h; y++) {
            uint32_t syy = sr.y + y;
            const uint8_t *yr = sy4.y + (uint64_t)syy * sy4.yp + sr.x;
            const uint8_t *uvr = sy4.uv + (uint64_t)(syy / 2) * sy4.uvp + sr.x;
            uint32_t *q = (uint32_t *)(d + (uint64_t)(dr.y + y) * dp) + dr.x;
            for (uint32_t x = 0; x < dr.w; x += 2) {
                int d1 = uvr[x] - 128, e1 = uvr[x + 1] - 128, rv, gv, bv;
                if (vid) {
                    rv = 409 * e1 + 128; gv = -100 * d1 - 208 * e1 + 128; bv = 516 * d1 + 128;
                } else {
                    rv = (359 * e1 + 128) >> 8; gv = -((88 * d1 + 183 * e1 + 128) >> 8); bv = (454 * d1 + 128) >> 8;
                }
                for (uint32_t k = 0; k < 2 && x + k < dr.w; k++) {
                    int yy = yr[x + k];
                    uint32_t r, g, b;
                    if (vid) {
                        int c = 298 * (yy - 16);
                        r = sweet_scaler_clamp((c + rv) >> 8); g = sweet_scaler_clamp((c + gv) >> 8); b = sweet_scaler_clamp((c + bv) >> 8);
                    } else {
                        r = sweet_scaler_clamp(yy + rv); g = sweet_scaler_clamp(yy + gv); b = sweet_scaler_clamp(yy + bv);
                    }
                    q[x + k] = bgra ? (b | g << 8 | r << 16 | 0xff000000u) : (r | g << 8 | b << 16 | 0xff000000u);
                }
            }
        }
        if (why) *why = "ok";
        return true;
    }
    if (srcYUV && !dstYUV) {
        sweet_scaler_slow_yuv++;
        snprintf(sweet_scaler_slow_why, sizeof(sweet_scaler_slow_why), "rect: sub %u src %u,%u %ux%u -> dst %u,%u %ux%u bpr %u",
            sy4.sub, sr.x, sr.y, sr.w, sr.h, dr.x, dr.y, dr.w, dr.h, dp);
    }
    for (uint32_t y = 0; y < dr.h; y++) {
        uint32_t syy = sr.y + (uint32_t)((uint64_t)y * sr.h / dr.h);
        uint32_t py = dr.y + y;
        if (same32 && sr.w == dr.w) {
            bcopy(s + (uint64_t)syy * sp + (uint64_t)sr.x * 4, d + (uint64_t)py * dp + (uint64_t)dr.x * 4, (size_t)dr.w * 4);
            continue;
        }
        for (uint32_t x = 0; x < dr.w; x++) {
            uint32_t sx = sr.x + (uint32_t)((uint64_t)x * sr.w / dr.w);
            uint32_t px = dr.x + x;
            if (srcYUV && dstYUV && sy4.video == dy4.video) {
                dy4.y[(uint64_t)py * dy4.yp + px] = sy4.y[(uint64_t)syy * sy4.yp + sx];
                if (px % dy4.sub == 0 && py % dy4.sub == 0) {
                    const uint8_t *suv = sy4.uv + (uint64_t)(syy / sy4.sub) * sy4.uvp + (uint64_t)(sx / sy4.sub) * 2;
                    uint8_t *duv = dy4.uv + (uint64_t)(py / dy4.sub) * dy4.uvp + (uint64_t)(px / dy4.sub) * 2;
                    duv[0] = suv[0];
                    duv[1] = suv[1];
                }
                continue;
            }
            int r, g, b, a = 255;
            if (!srcYUV) {
                const uint8_t *q = s + (uint64_t)syy * sp + (uint64_t)sx * 4;
                if (srcBGRA) { b = q[0]; g = q[1]; r = q[2]; a = q[3]; }
                else { r = q[0]; g = q[1]; b = q[2]; a = q[3]; }
            } else {
                int yy = sy4.y[(uint64_t)syy * sy4.yp + sx];
                const uint8_t *uv = sy4.uv + (uint64_t)(syy / sy4.sub) * sy4.uvp + (uint64_t)(sx / sy4.sub) * 2;
                int d1 = uv[0] - 128, e1 = uv[1] - 128;
                if (sy4.video) {
                    int c = yy - 16;
                    r = sweet_scaler_clamp((298 * c + 409 * e1 + 128) >> 8);
                    g = sweet_scaler_clamp((298 * c - 100 * d1 - 208 * e1 + 128) >> 8);
                    b = sweet_scaler_clamp((298 * c + 516 * d1 + 128) >> 8);
                } else {
                    r = sweet_scaler_clamp(yy + ((359 * e1 + 128) >> 8));
                    g = sweet_scaler_clamp(yy - ((88 * d1 + 183 * e1 + 128) >> 8));
                    b = sweet_scaler_clamp(yy + ((454 * d1 + 128) >> 8));
                }
            }
            if (dstYUV) {
                /* BT.601 full range: Y = .299R + .587G + .114B, Cb/Cr centred on 128; '420v' squeezed to 16-235/240 */
                int Y = (77 * r + 150 * g + 29 * b + 128) >> 8;
                if (dy4.video) Y = 16 + ((Y * 219 + 127) / 255);
                dy4.y[(uint64_t)py * dy4.yp + px] = (uint8_t)sweet_scaler_clamp(Y);
                if (px % dy4.sub == 0 && py % dy4.sub == 0) {
                    int cb = ((-43 * r - 85 * g + 128 * b + 128) >> 8);
                    int cr = ((128 * r - 107 * g - 21 * b + 128) >> 8);
                    if (dy4.video) { cb = cb * 224 / 255; cr = cr * 224 / 255; }
                    uint8_t *duv = dy4.uv + (uint64_t)(py / dy4.sub) * dy4.uvp + (uint64_t)(px / dy4.sub) * 2;
                    duv[0] = (uint8_t)sweet_scaler_clamp(cb + 128);
                    duv[1] = (uint8_t)sweet_scaler_clamp(cr + 128);
                }
            } else {
                uint8_t *q = d + (uint64_t)py * dp + (uint64_t)px * 4;
                if (dstBGRA) { q[0] = (uint8_t)b; q[1] = (uint8_t)g; q[2] = (uint8_t)r; q[3] = (uint8_t)a; }
                else { q[0] = (uint8_t)r; q[1] = (uint8_t)g; q[2] = (uint8_t)b; q[3] = (uint8_t)a; }
            }
        }
    }
    if (why) *why = "ok";
    return true;
}

/* Return 1 for verified, 0 for mismatch (and replace destination with the CPU reference),
 * -1 when verification cannot safely run, and 2 when explicitly disabled by sysctl. */
static int
sweet_scaler_gpu_verify_result(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr,
    const sweet_scaler_rect &dr, int rotation, bool rectRequest)
{
    if (!sweet_scaler_gpu_verify) return 2;
    const bool counted = rotation >= 0 && rotation <= 5;
    if (sweet_scaler_gpu_verify == 1 && counted && sweet_scaler_gpu_right[rotation] >= SWEET_SCALER_GPU_CHECKS) return 2;
    if (src == NULL || dst == NULL || !sweet_scaler_is32(src) || !sweet_scaler_is32(dst) ||
        dst->allocSize == 0 || dst->allocSize > 0x1000000u) {
        __atomic_add_fetch(&sweet_scaler_gpu_verify_checks, 1, __ATOMIC_RELAXED);
        __atomic_add_fetch(&sweet_scaler_gpu_verify_skipped, 1, __ATOMIC_RELAXED);
        return -1;
    }
    uint8_t *expected = (uint8_t *)IOMallocData(dst->allocSize);
    uintptr_t actualBase = dst->kernelAddress();
    if (expected == NULL || actualBase == 0) {
        __atomic_add_fetch(&sweet_scaler_gpu_verify_checks, 1, __ATOMIC_RELAXED);
        if (expected != NULL) IOFreeData(expected, dst->allocSize);
        __atomic_add_fetch(&sweet_scaler_gpu_verify_skipped, 1, __ATOMIC_RELAXED);
        return -1;
    }
    dst->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, dst->memory->getLength());
    bcopy((const void *)actualBase, expected, dst->allocSize);
    bool cpuOK;
    uint64_t verifyCpuStart = mach_absolute_time();
    if (rotation != 0) {
        cpuOK = sweet_scaler_rotate(src, dst, rotation, (uintptr_t)expected);
    } else if (rectRequest) {
        cpuOK = sweet_scaler_convert_rect(src, dst, sr, dr, (uintptr_t)expected);
    } else {
        sweet_scaler_rect wholeSrc = {0, 0, src->width, src->height};
        sweet_scaler_rect wholeDst = {0, 0, dst->width, dst->height};
        cpuOK = sweet_scaler_convert_rect(src, dst, wholeSrc, wholeDst, (uintptr_t)expected);
    }
    uint64_t verifyCpuNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - verifyCpuStart, &verifyCpuNs);
    __atomic_add_fetch(&sweet_scaler_verify_cpu_ns, verifyCpuNs, __ATOMIC_RELAXED);
    __atomic_add_fetch(&sweet_scaler_verify_cpu_samples, 1, __ATOMIC_RELAXED);
    if (!cpuOK) {
        __atomic_add_fetch(&sweet_scaler_gpu_verify_checks, 1, __ATOMIC_RELAXED);
        IOFreeData(expected, dst->allocSize);
        __atomic_add_fetch(&sweet_scaler_gpu_verify_skipped, 1, __ATOMIC_RELAXED);
        return -1;
    }
    const uint8_t *actual = (const uint8_t *)actualBase + dst->offset;
    const uint8_t *reference = expected + dst->offset;
    uint32_t x0 = dr.x, y0 = dr.y, w = dr.w, h = dr.h;
    if (rotation != 0) { x0 = y0 = 0; w = dst->width; h = dst->height; }
    if (!w || !h || x0 + w > dst->width || y0 + h > dst->height) {
        __atomic_add_fetch(&sweet_scaler_gpu_verify_checks, 1, __ATOMIC_RELAXED);
        IOFreeData(expected, dst->allocSize);
        __atomic_add_fetch(&sweet_scaler_gpu_verify_skipped, 1, __ATOMIC_RELAXED);
        return -1;
    }
    __atomic_add_fetch(&sweet_scaler_gpu_verify_checks, 1, __ATOMIC_RELAXED);
    const bool scaled = rotation == 0 && (sr.w != dr.w || sr.h != dr.h);
    const unsigned tolerance = scaled ? 2u : 0u;
    bool match = true, hasDifference = false;
    uint32_t firstX = 0, firstY = 0, badX = 0, badY = 0;
    uint8_t firstGot[4] = {}, firstWant[4] = {}, got[4] = {}, want[4] = {};
    unsigned firstDelta = 0, badDelta = 0;
    for (uint32_t y = y0; y < y0 + h && match; y++) {
        for (uint32_t x = x0; x < x0 + w; x++) {
            const uint8_t *a = actual + (uint64_t)y * dst->bytesPerRow + (uint64_t)x * 4;
            const uint8_t *b = reference + (uint64_t)y * dst->bytesPerRow + (uint64_t)x * 4;
            unsigned maxDelta = 0;
            for (unsigned c = 0; c < 4; c++) {
                unsigned delta = a[c] > b[c] ? a[c] - b[c] : b[c] - a[c];
                if (delta > maxDelta) maxDelta = delta;
            }
            if (maxDelta != 0 && !hasDifference) {
                hasDifference = true;
                firstX = x; firstY = y; firstDelta = maxDelta;
                bcopy(a, firstGot, 4); bcopy(b, firstWant, 4);
            }
            if (maxDelta > tolerance) {
                match = false;
                if (badDelta == 0) {
                    badX = x; badY = y; badDelta = maxDelta;
                    bcopy(a, got, 4); bcopy(b, want, 4);
                }
            }
        }
    }
    const char *kind = rotation != 0 ? "rotate" : rectRequest ? "rect" : scaled ? "scale" : "copy";
    if (match) {
        if (hasDifference) {
            __atomic_add_fetch(&sweet_scaler_gpu_verify_tolerated, 1, __ATOMIC_RELAXED);
            snprintf(sweet_scaler_gpu_verify_tolerated_last, sizeof(sweet_scaler_gpu_verify_tolerated_last),
                "within-scale-tolerance kind=%s src=%08x:%ux%u sr=%u,%u %ux%u dst=%08x:%ux%u dr=%u,%u %ux%u rot=%d tol=%u first=%u,%u gpu=%02x%02x%02x%02x cpu=%02x%02x%02x%02x delta=%u",
                kind, src->pixelFormat, src->width, src->height, sr.x, sr.y, sr.w, sr.h,
                dst->pixelFormat, dst->width, dst->height, dr.x, dr.y, dr.w, dr.h, rotation,
                tolerance, firstX, firstY, firstGot[0], firstGot[1], firstGot[2], firstGot[3],
                firstWant[0], firstWant[1], firstWant[2], firstWant[3], firstDelta);
        }
        __atomic_add_fetch(&sweet_scaler_gpu_verify_pass, 1, __ATOMIC_RELAXED);
        if (counted) sweet_scaler_gpu_right[rotation]++;
    } else {
        if (counted) sweet_scaler_gpu_wrong[rotation]++;
        uint64_t mismatch = __atomic_add_fetch(&sweet_scaler_gpu_verify_mismatch, 1, __ATOMIC_RELAXED);
        char *detail = sweet_scaler_gpu_verify_mismatches[(mismatch - 1) % 3];
        snprintf(detail, sizeof(sweet_scaler_gpu_verify_mismatches[0]),
            "mismatch kind=%s src=%08x:%ux%u sr=%u,%u %ux%u dst=%08x:%ux%u dr=%u,%u %ux%u rot=%d tol=%u first=%u,%u gpu=%02x%02x%02x%02x cpu=%02x%02x%02x%02x d=%u bad=%u,%u gpu=%02x%02x%02x%02x cpu=%02x%02x%02x%02x d=%u",
            kind, src->pixelFormat, src->width, src->height, sr.x, sr.y, sr.w, sr.h,
            dst->pixelFormat, dst->width, dst->height, dr.x, dr.y, dr.w, dr.h, rotation,
            tolerance, firstX, firstY, firstGot[0], firstGot[1], firstGot[2], firstGot[3],
            firstWant[0], firstWant[1], firstWant[2], firstWant[3], firstDelta,
            badX, badY, got[0], got[1], got[2], got[3], want[0], want[1], want[2], want[3], badDelta);
        IOLog("SWEET SCALER GPU VERIFY: %s; restoring CPU reference\n", detail);
        bcopy(expected, (void *)actualBase, dst->allocSize);
        dst->memory->performOperation(kIOMemoryIncoherentIOStore, 0, dst->memory->getLength());
    }
    IOFreeData(expected, dst->allocSize);
    return match ? 1 : 0;
}

/*
 * relish45: YUV 4:2:0 -> BGRA/RGBA on the display controller's writeback (bsd/dev/sweet_mdpwb.c): 6 ms for 1080p
 * where the CPU took ~40. Both surfaces' pages are mapped into the writeback's SMMU window for the one request; their
 * cache lines are cleaned and invalidated before (nothing stale read, nothing dirty written back over the result)
 * and the destination's invalidated again after (lines the CPU may have fetched meanwhile). Anything it does not
 * take (other formats, odd rectangles, more than 4x down, wider than 2560) goes on to the GPU / CPU paths as before.
 */
static uint32_t
sweet_scaler_mdp_map(SweetSurface *s)
{
    if (s == NULL || s->memory == NULL) return 0;
    uint64_t len = s->memory->getLength();
    if (len == 0 || len > 0x10000000ull) return 0;
    uint32_t n = (uint32_t)((len + 0xfff) >> 12);
    uint64_t *pa = IONew(uint64_t, n);
    if (pa == NULL) return 0;
    bool ok = true;
    for (uint32_t i = 0; i < n;) {
        IOByteCount seg = 0;
        addr64_t p = s->memory->getPhysicalSegment((uint64_t)i << 12, &seg, kIOMemoryMapperNone);
        if (p == 0 || (p & 0xfff) || seg == 0) { ok = false; break; }
        for (uint64_t o = 0; o < seg && i < n; o += 0x1000) pa[i++] = p + o;
    }
    uint32_t iova = ok ? sweet_mdpwb_map(pa, n) : 0;
    IODelete(pa, uint64_t, n);
    return iova;
}

extern "C" char sweet_scaler_kinds[20480];     /* relish50: kern.sweet_scaler_kinds (bsd/dev/sweet_mdpwb.c) */
char sweet_scaler_kinds[20480];
extern "C" char sweet_scaler_mdp_why[96];
char sweet_scaler_mdp_why[96] = "none";

/*
 * relish47: the writeback's 10-bit output format is from Linux dpu_hw_wb.c, not yet seen working here; the first 8
 * frames are checked: every Y sample's low 6 bits must be 0 (P010 keeps its value in the top 10 bits) and the
 * samples must follow the source's (mean difference under 1/16 of the range). A failure sends 10-bit output to the
 * CPU from then on, and is logged.
 */
static bool sweet_scaler_p010_out_bad;
static uint32_t sweet_scaler_p010_checked;

static bool
sweet_scaler_p010_check(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr, const sweet_scaler_rect &dr,
    bool s10)
{
    sweet_scaler_p010_checked++;
    uintptr_t sb = src->kernelAddressCached(), db = dst->kernelAddressCached();
    sweet_scaler_yuv a = {}, b = {};
    uint32_t ssub = 0;
    bool sv = false;
    if (!sb || !db || !sweet_scaler_p010_planes(dst, db, &b) ||
        !(s10 ? sweet_scaler_p010_planes(src, sb, &a) :
          (sweet_scaler_yuv_kind(src->pixelFormat, &ssub, &sv) && sweet_scaler_yuv_planes(src, sb, &a)))) {
        return true;    /* nothing to check against (RGB source or no view): trusted */
    }
    FlushPoC_DcacheRegion(db, dst->allocSize);
    uint32_t lowbits = 0, n = 0;
    uint64_t diff = 0;
    for (uint32_t i = 0; i < 8; i++) {
        for (uint32_t j = 0; j < 8; j++) {
            uint32_t x = dr.w * (2 * j + 1) / 16, y = dr.h * (2 * i + 1) / 16;
            uint16_t got = *(const uint16_t *)(b.y + (uint64_t)(dr.y + y) * b.yp + 2u * (dr.x + x));
            uint32_t sx = sr.x + (uint32_t)((uint64_t)x * sr.w / dr.w), sy = sr.y + (uint32_t)((uint64_t)y * sr.h / dr.h);
            uint32_t want = s10 ? (*(const uint16_t *)(a.y + (uint64_t)sy * a.yp + 2u * sx) >> 6) :
                ((uint32_t)a.y[(uint64_t)sy * a.yp + sx] << 2);
            lowbits += (got & 0x3f) != 0;
            diff += (got >> 6) > want ? (got >> 6) - want : want - (got >> 6);
            n++;
        }
    }
    bool ok = lowbits == 0 && diff / n < 64;
    IOLog("SWEET SCALER MDP: 10-bit out check %u: %08x %ux%u -> %08x %ux%u: low bits set in %u of %u samples, mean "
        "difference %llu of 1023 -> %s\n", sweet_scaler_p010_checked, src->pixelFormat, sr.w, sr.h, dst->pixelFormat, dr.w,
        dr.h, lowbits, n, diff / n, ok ? "ok" : "FAILED: 10-bit out goes to the CPU");
    return ok;
}

static uint32_t
sweet_scaler_mdp_csc(bool video, bool fam709)
{
    if (!video) return fam709 ? SWEET_MDPWB_CSC_709_FULL : SWEET_MDPWB_CSC_601_FULL;
    return fam709 ? SWEET_MDPWB_CSC_709_VIDEO : SWEET_MDPWB_CSC_601_VIDEO;
}

/*
 * relish46: also YUV 4:2:0 -> YUV 4:2:0 (backboardd scales each decoded YouTube frame, 854x480 or 1280x720 '420v',
 * into the 828x466 '420v' surface it shows: 3497 such requests refused in one session, black video) and 32-bit ->
 * YUV 4:2:0, both through CDM0. YUV -> YUV keeps the source's matrix (709 for HD video range, else 601) both ways,
 * so the values come out as they went in, only scaled.
 */
/* relish48: a 4:2:0 rectangle on odd rows/columns (backboardd's lock screen: rows 1..1789 of 1792) is widened to the
 * even edges around it, kept inside the surface: one more row or column, written from the same scaled picture */
static sweet_scaler_rect
sweet_scaler_even(const sweet_scaler_rect &r, uint32_t w, uint32_t h)
{
    sweet_scaler_rect e = r;
    uint32_t x1 = r.x + r.w, y1 = r.y + r.h;
    e.x &= ~1u;
    e.y &= ~1u;
    x1 = (x1 + 1) & ~1u;
    y1 = (y1 + 1) & ~1u;
    if (x1 > (w & ~1u)) x1 = w & ~1u;
    if (y1 > (h & ~1u)) y1 = h & ~1u;
    e.w = x1 > e.x ? x1 - e.x : 0;
    e.h = y1 > e.y ? y1 - e.y : 0;
    return e;
}

static bool
sweet_scaler_mdp(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &sr_in, const sweet_scaler_rect &dr_in,
    bool rgbToRgb = false)
{
    const char *why = NULL;
    uint32_t ssub = 0, dsub = 0;
    bool svid = false, dvid = false;
    sweet_scaler_yuv s4 = {}, d4 = {};
    if (!sweet_mdpwb_on) return false;
    bool s10 = src && sweet_scaler_p010_kind(src->pixelFormat, &svid);
    bool d10 = dst && sweet_scaler_p010_kind(dst->pixelFormat, &dvid);
    /* relish48: 10-bit output timed out on the writeback (relish47: Linux's WB P010 value does not work here); it is
     * the CPU's (sweet_scaler_p010_copy). 10-bit input (ios-redfin's proven value) stays unless it fails too. */
    if (d10 || (s10 && sweet_mdpwb_p010_bad) || (d10 && sweet_scaler_p010_out_bad)) {
        snprintf(sweet_scaler_mdp_why, sizeof(sweet_scaler_mdp_why), "10-bit %s: CPU", d10 ? "out" : "in failed");
        return false;
    }
    bool sYUV = src && (s10 || (sweet_scaler_yuv_kind(src->pixelFormat, &ssub, &svid) && ssub == 2));
    bool dYUV = dst && (d10 || (sweet_scaler_yuv_kind(dst->pixelFormat, &dsub, &dvid) && dsub == 2));
    const sweet_scaler_rect sr = (sYUV && src) ? sweet_scaler_even(sr_in, src->width, src->height) : sr_in;
    const sweet_scaler_rect dr = (dYUV && dst) ? sweet_scaler_even(dr_in, dst->width, dst->height) : dr_in;
    bool s32 = src && sweet_scaler_is32(src) && src->planeCount <= 1 && src->bytesPerElement == 4;
    bool d32 = dst && sweet_scaler_is32(dst) && dst->planeCount <= 1 && dst->bytesPerElement == 4;
    uint32_t sp = src ? src->bytesPerRow : 0, dp = dst ? dst->bytesPerRow : 0;
    if (src == NULL || dst == NULL || src == dst || src->memory == NULL || dst->memory == NULL) why = "surfaces";
    /* relish50: 32-bit -> 32-bit only where asked (backboardd's screen pictures, e.g. 828x1792 -> 414x896 for a
     * blurred backdrop): the writeback writes alpha ff, right for the screen, not for surfaces with transparency */
    else if (!((sYUV && (d32 || dYUV)) || (s32 && dYUV) || (rgbToRgb && s32 && d32))) why = "format";
    else if (sYUV && !(s10 ? sweet_scaler_p010_planes(src, 0, &s4) : sweet_scaler_yuv_planes(src, 0, &s4))) why = "source layout";
    else if (dYUV && !(d10 ? sweet_scaler_p010_planes(dst, 0, &d4) : sweet_scaler_yuv_planes(dst, 0, &d4))) why = "destination layout";
    else if (sweet_scaler_turned_rect(sr_in, dr_in)) why = "turned (no rotation in the pipes)";
    else if (sYUV && ((sr.x | sr.y | sr.w | sr.h) & 1)) why = "odd source rectangle";
    else if (dYUV && ((dr.x | dr.y | dr.w | dr.h) & 1)) why = "odd destination rectangle";
    else if (!sr.w || !sr.h || (uint64_t)sr.x + sr.w > src->width || (uint64_t)sr.y + sr.h > src->height ||
        (uint64_t)dr.x + dr.w > dst->width || (uint64_t)dr.y + dr.h > dst->height) why = "rectangle outside";
    else if (dr.w < 16 || dr.h < 16 || dr.w > 2560 || sr.w > 4096 || sr.w > dr.w * 4u || sr.h > dr.h * 4u ||
        dr.w > sr.w * 16u || dr.h > sr.h * 16u) why = "size or scale";
    else if (s32 && (sp > 0xffff || sp < src->width * 4u || (sp & 3) || (src->offset & 3) ||
        (uint64_t)src->offset + (uint64_t)(src->height - 1) * sp + (uint64_t)src->width * 4 > src->allocSize)) why = "source pitch";
    else if (d32 && (dp > 0xffff || dp < dst->width * 4u || (dp & 3) || (dst->offset & 3) ||
        (uint64_t)dst->offset + (uint64_t)(dst->height - 1) * dp + (uint64_t)dst->width * 4 > dst->allocSize)) why = "destination pitch";
    else if ((sYUV && (s4.yp > 0xffff || s4.uvp > 0xffff)) || (dYUV && (d4.yp > 0xffff || d4.uvp > 0xffff))) why = "YUV pitch";
    if (why) {
        snprintf(sweet_scaler_mdp_why, sizeof(sweet_scaler_mdp_why), "%s (%08x -> %08x)", why,
            src ? src->pixelFormat : 0, dst ? dst->pixelFormat : 0);
        return false;
    }
    /* relish107: the display reads memory: the GPU has to be done with a picture it draws (a screen recording's are made here) */
    if (s32) sweet_surface_gpu_wait(src, 1, dYUV);
    if (sweet_mdpwb_begin() != 0) {
        snprintf(sweet_scaler_mdp_why, sizeof(sweet_scaler_mdp_why), "writeback off or not ready");
        return false;
    }
    uint64_t slen = src->memory->getLength(), dlen = dst->memory->getLength();
    src->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, slen);
    dst->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, dlen);
    __asm__ volatile ("dsb sy" ::: "memory");
    uint32_t siova = sweet_scaler_mdp_map(src), diova = siova ? sweet_scaler_mdp_map(dst) : 0;
    int rc = ENOMEM;
    if (siova && diova) {
        struct sweet_mdpwb_frame f = {};
        /* matrix family: an HD video-range picture is BT.709; SD and full-range pictures BT.601 (as ios-redfin) */
        const SweetSurface *yuvSide = sYUV ? src : dst;
        bool yuvVideo = sYUV ? svid : dvid;
        bool fam709 = yuvVideo && (yuvSide->width >= 1280 || yuvSide->height >= 720);
        if (sYUV && dYUV) fam709 = svid && (src->width >= 1280 || src->height >= 720);
        f.csc = sweet_scaler_mdp_csc(svid, fam709);
        f.dst_csc = sweet_scaler_mdp_csc(dvid, fam709);
        /* 10-bit pictures: BT.2020 (as ios-redfin); 10-bit -> 10-bit keeps it both ways */
        if (s10) f.csc = svid ? SWEET_MDPWB_CSC_2020_VIDEO : SWEET_MDPWB_CSC_2020_FULL;
        if (d10 && (s10 || !sYUV)) f.dst_csc = dvid ? SWEET_MDPWB_CSC_2020_VIDEO : SWEET_MDPWB_CSC_2020_FULL;
        f.src_p010 = s10 ? 1 : 0;
        f.dst_p010 = d10 ? 1 : 0;
        f.src_rgb = s32 ? (sweet_scaler_fourcc(src->pixelFormat, 'R','G','B','A') ? 2u : 1u) : 0u;
        f.src_w = src->width;
        f.src_h = src->height;
        f.sx = sr.x;
        f.sy = sr.y;
        f.sw = sr.w;
        f.sh = sr.h;
        if (sYUV) {
            f.src0 = siova + (uint32_t)(uintptr_t)s4.y;
            f.src1 = siova + (uint32_t)(uintptr_t)s4.uv;
            f.sp0 = s4.yp;
            f.sp1 = s4.uvp;
        } else {
            f.src0 = siova + src->offset;
            f.sp0 = sp;
        }
        f.dw = dr.w;
        f.dh = dr.h;
        if (dYUV) {
            f.dst_yuv = 1;
            const uint32_t bx = d10 ? dr.x * 2u : dr.x;        /* bytes into a row: Y, and Cb Cr pairs */
            f.dst = diova + (uint32_t)(uintptr_t)d4.y + dr.y * d4.yp + bx;
            f.dp = d4.yp;
            f.dst1 = diova + (uint32_t)(uintptr_t)d4.uv + (dr.y / 2) * d4.uvp + bx;
            f.dp1 = d4.uvp;
        } else {
            f.dst = diova + dst->offset + dr.y * dp + dr.x * 4u;
            f.dp = dp;
            f.dst_rgba = sweet_scaler_fourcc(dst->pixelFormat, 'R','G','B','A') ? 1 : 0;
        }
        rc = sweet_mdpwb_frame(&f);
    }
    sweet_mdpwb_end();
    dst->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, dlen);
    if (rc != 0) {
        snprintf(sweet_scaler_mdp_why, sizeof(sweet_scaler_mdp_why), "%s (%d)", siova && diova ? "frame failed" : "map failed", rc);
        return false;
    }
    if (d10 && sweet_scaler_p010_checked < 8 && !sweet_scaler_p010_check(src, dst, sr, dr, s10)) {
        sweet_scaler_p010_out_bad = true;
        snprintf(sweet_scaler_mdp_why, sizeof(sweet_scaler_mdp_why), "10-bit out failed its check: CPU");
        return false;          /* the caller's CPU path writes it again */
    }
    return true;
}

/*
 * relish57: a landscape video picture. It is turned once at its own size (SweetTurn.h, 8x8 blocks) into a buffer the
 * display can scan, and the small copy backboardd asked for is made from that by the writeback; before, the CPU picked
 * the copy's pixels out of the picture one by one, a new cache line for each. false: sweet_scaler_yuv_turn does it.
 */
extern "C" uint64_t sweet_scaler_full_turn_ns, sweet_scaler_full_turn_max, sweet_scaler_full_turn_n;
uint64_t sweet_scaler_full_turn_ns, sweet_scaler_full_turn_max, sweet_scaler_full_turn_n;

static bool
sweet_scaler_full_turn(SweetSurface *src, SweetSurface *dst, const sweet_scaler_rect &fr, const sweet_scaler_rect &tr,
    int dir, uint32_t xform)
{
    uint32_t ss = 0, ds = 0;
    bool sv = false, dv = false;
    if (src == NULL || dst == NULL || src == dst || src->memory == NULL || dst->memory == NULL ||
        !sweet_scaler_yuv_kind(src->pixelFormat, &ss, &sv) || ss != 2 ||
        !sweet_scaler_yuv_kind(dst->pixelFormat, &ds, &dv) || ds != 2 || !sweet_scaler_turned_rect(fr, tr) ||
        ((fr.x | fr.y | fr.w | fr.h) & 1) || (!(xform & 4u) && dir != 1 && dir != 2) ||
        (uint64_t)fr.x + fr.w > src->width || (uint64_t)fr.y + fr.h > src->height ||
        !sweet_video_link_wanted(fr.w, fr.h)) return false;
    /* as sweet_scaler_yuv_turn: clockwise, then the mirrors */
    const bool flipx = (xform & 4u) ? (xform & 1u) != 0 : dir == 2, flipy = (xform & 4u) ? (xform & 2u) != 0 : dir == 2;
    SweetSurface *t = sweet_video_turn_buffer(fr.h, fr.w, src->pixelFormat);
    if (t == NULL) return false;
    uint64_t t0 = mach_absolute_time();
    bool ok = false;
    {
        sweet_scaler_yuv a = {}, b = {};
        uintptr_t sb = src->kernelAddressCached(), tb = t->kernelAddressCached();
        if (sb && tb && sweet_scaler_yuv_planes(src, sb, &a) && sweet_scaler_yuv_planes(t, tb, &b)) {
            FlushPoC_DcacheRegion(sb, src->allocSize);
            __builtin_arm_dsb(0xf);
            sweet_turn_y(a.y + (uint64_t)fr.y * a.yp + fr.x, a.yp, fr.w, fr.h, b.y, b.yp, flipx, flipy);
            sweet_turn_uv(a.uv + (uint64_t)(fr.y / 2) * a.uvp + fr.x, a.uvp, fr.w / 2, fr.h / 2, b.uv, b.uvp, flipx, flipy);
            CleanPoC_DcacheRegion(tb, t->allocSize);
            __builtin_arm_dsb(0xf);
            ok = true;
        }
    }
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    if (ok) {
        sweet_scaler_full_turn_ns += ns;
        sweet_scaler_full_turn_n++;
        if (ns > sweet_scaler_full_turn_max) sweet_scaler_full_turn_max = ns;
        const sweet_scaler_rect whole = {0, 0, t->width, t->height};
        ok = sweet_scaler_mdp(t, dst, whole, tr) || sweet_scaler_yuv_turn(src, dst, fr, tr, dir, xform);
    }
    if (ok) {
        const struct sweet_video_rect from = {0, 0, t->width, t->height}, to = {tr.x, tr.y, tr.w, tr.h};
        sweet_video_link(t, &from, dst, &to);
    }
    sweet_surface_unhold(t);
    return ok;
}

static bool
sweet_scaler_mdp_whole(SweetSurface *src, SweetSurface *dst)
{
    if (src == NULL || dst == NULL) return false;
    sweet_scaler_rect ws = {0, 0, src->width, src->height}, wd = {0, 0, dst->width, dst->height};
    return sweet_scaler_mdp(src, dst, ws, wd);
}

IOReturn
AppleM2ScalerCSCDriverUserClient::externalMethod(uint32_t selector,
    IOExternalMethodArguments *args, __unused IOExternalMethodDispatch *dispatch,
    __unused OSObject *target, __unused void *reference)
{
    if (selector != 1 || args == NULL || args->structureInput == NULL ||
        args->structureInputSize < 0x170) {
        static uint32_t bad;
        if (++bad <= 16) {
            /* 2026-11-23: SecurityAgent sends selector 10 (24 bytes) and 4 (32 bytes) before every HEIC tile copy;
             * the bytes are logged to find out what they ask for (a wait for the decoder's write?) */
            char name[32]; proc_selfname(name, sizeof(name));
            char hex[3 * 48 + 1] = "";
            uint32_t n = 0;
            if (args && args->structureInput) {
                n = (uint32_t)args->structureInputSize;
                if (n > 48) n = 48;
                for (uint32_t i = 0; i < n; i++)
                    snprintf(hex + i * 3, 4, "%02x ", ((const uint8_t *)args->structureInput)[i]);
            }
            IOLog("SWEET SCALER BAD #%u: %s selector=%u in=%u out=%u scalars=%u [%llx %llx] %s\n", bad, name, selector,
                args ? (uint32_t)args->structureInputSize : 0, args ? (uint32_t)args->structureOutputSize : 0,
                args ? args->scalarInputCount : 0, args && args->scalarInputCount > 0 ? args->scalarInput[0] : 0ull,
                args && args->scalarInputCount > 1 ? args->scalarInput[1] : 0ull, hex);
        }
        return kIOReturnBadArgument;
    }
    const uint8_t *in = (const uint8_t *)args->structureInput;
    uint32_t dstID = sweet_scaler_u32(in + 0);
    uint32_t srcID = sweet_scaler_u32(in + 4);
    /* Rect fields are not fully decoded yet. TransferSurface's wrapper passes
     * null rectangles (all zero) at internal offsets 0x28 and 0x58; reject any
     * nonzero rect payload rather than silently ignoring a crop request. */
    bool fullSurface = true;
    for (uint32_t i = 0x28; i < 0x48; i++)
        if (in[i] != 0) fullSurface = false;
    for (uint32_t i = 0x58; i < 0x78; i++)
        if (in[i] != 0) fullSurface = false;
    SweetSurface *src = sweet_surface_copy(srcID);
    SweetSurface *dst = sweet_surface_copy(dstID);
    uint64_t began = mach_absolute_time();
    uint64_t cpuWorkNs = 0;
    SweetSurface *written = NULL;       /* relish116: where the copy went (src or dst) */
    bool rotated = false, rect = false;
    bool ok = false;
    bool didGPU = false;
    bool didMDP = false;
    bool gpuAttempted = false;
    uint32_t gpuReason = SWEET_SCALER_GPU_DISABLED;
    sweet_scaler_rect sr = {}, dr = {};
    /* rectangle request (see sweet_scaler_parse_rects): dst is in+0, src in+4, as everywhere in this file */
    static int rect_arg = -1;
    if (rect_arg < 0) {
        uint32_t v = 0;
        rect_arg = PE_parse_boot_argn("sweetscalerrect", &v, sizeof(v)) ? (int)(v > 2 ? 2 : v) : 3;
        if (rect_arg != 3) sweet_scaler_rects = rect_arg;
    }
    static int swap_arg = -1;
    if (swap_arg < 0) {
        uint32_t v = 0;
        swap_arg = PE_parse_boot_argn("sweetscalerswap", &v, sizeof(v)) ? (v ? 1 : 0) : 2;
        if (swap_arg != 2) sweet_scaler_swap = swap_arg;
    }
    static int gpu_arg = -1;
    if (gpu_arg < 0) {
        uint32_t v = 1;
        gpu_arg = PE_parse_boot_argn("sweetscalergpu", &v, sizeof(v)) ? (v ? 1 : 0) : 2;
        if (gpu_arg != 2) sweet_scaler_gpu_enabled = gpu_arg;
    }
    /* kern.sweet_scaler_rect: 0 refuse rectangle requests (as before), 1 do them, 2 do them except backboardd's
     * (its own per-frame display copies; the wallpapers' tile stitching runs in other processes) */
    char caller[32];
    proc_selfname(caller, sizeof(caller));
    bool rect_ok = sweet_scaler_rects == 1 || (sweet_scaler_rects == 2 && strcmp(caller, "backboardd") != 0);
    bool sameSizeTransform = sweet_scaler_rot >= 3 && sweet_scaler_rot <= 5 && src && dst &&
        src->width == dst->width && src->height == dst->height;
    const char *rectRefusalReason = NULL;
    if (!fullSurface && !sameSizeTransform && !sweet_scaler_turned(src, dst)) {
        const char *parseWhy = NULL;
        bool parsed = sweet_scaler_parse_rects(in, dst, src, &sr, &dr, &parseWhy);
        if (!parsed) {
            rectRefusalReason = parseWhy;
        } else {
        /* parse_rects names +000 "dst" and +004 "src"; with kern.sweet_scaler_swap=1 (default) the copy actually goes
         * from +000 into +004 (see bsd/dev/sweet_scaler.c): the decoded tile into its place in the whole picture */
        bool swap = sweet_scaler_swap != 0;
        SweetSurface *from = swap ? dst : src, *to = swap ? src : dst;
        const sweet_scaler_rect &fr = swap ? dr : sr, &tr = swap ? sr : dr;
        /* Mode 2 normally excludes backboardd's own per-frame transforms. Admit its unambiguous HEIC tile stitching
         * requests: a <=512x512 tile at its origin copied into a larger picture in a <=512x512 destination region. */
        bool tileStitch = swap && from && to && from->width <= 512 && from->height <= 512 &&
            (to->width > from->width || to->height > from->height) && fr.x == 0 && fr.y == 0 &&
            fr.w <= 512 && fr.h <= 512 && tr.w <= 512 && tr.h <= 512 &&
            (tr.x != 0 || tr.y != 0 || tr.w < to->width || tr.h < to->height);
        bool allowRect = rect_ok || (sweet_scaler_rects == 2 && strcmp(caller, "backboardd") == 0 && tileStitch);
        /* relish46: backboardd's scale/convert requests (YouTube: each decoded frame into the surface it shows) are taken
         * when the display writeback does them, whole surfaces or rectangles: the hardware is given the parsed
         * rectangles as they are. backboardd was excluded (2026-11-22) after the first rectangle build garbled its
         * display copies; that build also had the copy direction backwards (fixed the next day, sweet_scaler_swap).
         * What the writeback cannot do is still refused for backboardd (no CPU copy), and logged. */
        bool bbMdp = !allowRect && sweet_scaler_rects == 2 && strcmp(caller, "backboardd") == 0 && from && to;
        /* relish47: turned requests (landscape video) with the flags they carry, to decode +020/+024 */
        bool turnedReq = from && to && sweet_scaler_turned_rect(fr, tr);
        bool oddFlags = strcmp(caller, "backboardd") == 0 &&
            (sweet_scaler_u32(in + 0x20) != 0x3000u || sweet_scaler_u32(in + 0x24) != 0x200000u);
        if (turnedReq || oddFlags) {
            static uint32_t turnlog;
            if (turnlog++ < 12) {
                IOLog("SWEET SCALER TURN #%u%s: %s %08x %ux%u (%u,%u %ux%u) -> %08x %ux%u (%u,%u %ux%u) rot %d "
                    "+020 %08x %08x %08x %08x +050 %08x %08x %08x %08x +078 %08x %08x %08x %08x\n", turnlog,
                    turnedReq ? "" : " (flags only)", caller,
                    from->pixelFormat, from->width, from->height, fr.x, fr.y, fr.w, fr.h, to->pixelFormat, to->width,
                    to->height, tr.x, tr.y, tr.w, tr.h, sweet_scaler_rot, sweet_scaler_u32(in + 0x20),
                    sweet_scaler_u32(in + 0x24), sweet_scaler_u32(in + 0x28), sweet_scaler_u32(in + 0x2c),
                    sweet_scaler_u32(in + 0x50), sweet_scaler_u32(in + 0x54), sweet_scaler_u32(in + 0x58),
                    sweet_scaler_u32(in + 0x5c), sweet_scaler_u32(in + 0x78), sweet_scaler_u32(in + 0x7c),
                    sweet_scaler_u32(in + 0x80), sweet_scaler_u32(in + 0x84));
            }
        }
        if (to) sweet_video_unlink(to);         /* relish57: what it showed is about to go */
        if (to) to->kwritten++;                 /* relish107: not the GPU's picture */
        written = to;
        if (turnedReq && bbMdp && sweet_scaler_full_turn(from, to, fr, tr, sweet_scaler_rot,
            sweet_scaler_u32(in + 0x20) & 7u)) {
            rect = true;
            ok = true;
            rotated = true;
        } else if (turnedReq && (bbMdp || allowRect) && sweet_scaler_yuv_turn(from, to, fr, tr, sweet_scaler_rot,
            sweet_scaler_u32(in + 0x20) & 7u)) {
            rect = true;
            ok = true;
            rotated = true;
        } else if (bbMdp && sweet_scaler_mdp(from, to, fr, tr, true)) {
            rect = true;
            ok = true;
            didMDP = true;
            uint32_t fsub = 0, tsub = 0;
            bool fv = false, tv = false;
            if ((sweet_scaler_u32(in + 0x20) & 7u) == 0 && sweet_video_link_wanted(fr.w, fr.h) &&
                sweet_scaler_yuv_kind(from->pixelFormat, &fsub, &fv) && fsub == 2 &&
                sweet_scaler_yuv_kind(to->pixelFormat, &tsub, &tv) && tsub == 2) {
                const struct sweet_video_rect vf = {fr.x, fr.y, fr.w, fr.h}, vt = {tr.x, tr.y, tr.w, tr.h};
                sweet_video_link(from, &vf, to, &vt);           /* shown as video: the display scans the picture itself */
            }
            static uint32_t bblog;
            if (bblog++ < 8) {
                IOLog("SWEET SCALER MDP: backboardd %08x %ux%u (%u,%u %ux%u) -> %08x %ux%u (%u,%u %ux%u) by the writeback\n",
                    from->pixelFormat, from->width, from->height, fr.x, fr.y, fr.w, fr.h, to->pixelFormat, to->width,
                    to->height, tr.x, tr.y, tr.w, tr.h);
            }
        } else if (!allowRect) {
            rectRefusalReason = sweet_scaler_rects == 0 ? "rectangles-disabled" :
                (sweet_scaler_rects == 2 && strcmp(caller, "backboardd") == 0 ? "backboardd-rect-policy" : "rectangle-policy");
        } else {
        rect = true;
        /* kern.sweet_scaler_wait_ms (test, default 0): wait before copying from a YUV tile, in case the decoder is
         * still writing it (the macOS login wallpaper came out as a mosaic of misplaced and black tiles) */
        if (sweet_scaler_wait_ms > 0 && from && !sweet_scaler_is32(from))
            IOSleep((unsigned)(sweet_scaler_wait_ms > 1000 ? 1000 : sweet_scaler_wait_ms));
        if (sweet_scaler_mdp(from, to, fr, tr)) {
            ok = true;
            didMDP = true;
        } else {
        gpuReason = SWEET_SCALER_GPU_RECT;
        gpuAttempted = true;
        bool gpuFullRect = fr.x == 0 && fr.y == 0 && fr.w == from->width && fr.h == from->height &&
            tr.x == 0 && tr.y == 0 && tr.w == to->width && tr.h == to->height;
        if (gpuFullRect && sweet_scaler_gpu_verify && to->allocSize > 0x1000000u) {
            gpuReason = SWEET_SCALER_GPU_VERIFY;
        } else if (gpuFullRect && sweet_scaler_gpu_lock != NULL) {
            IOLockLock(sweet_scaler_gpu_lock);
            gpuReason = sweet_scaler_gpu_blit(from, to, fr, tr, 0);
            IOLockUnlock(sweet_scaler_gpu_lock);
        } else if (gpuFullRect) {
            gpuReason = SWEET_SCALER_GPU_NOT_READY;
        }
        if (gpuReason == 0) {
            int verified = sweet_scaler_gpu_verify_result(from, to, fr, tr, 0, true);
            if (verified == 1 || verified == 2) { ok = true; didGPU = true; }
            else if (verified == 0) { ok = true; gpuReason = SWEET_SCALER_GPU_VERIFY; __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED); }
            else {
                gpuReason = SWEET_SCALER_GPU_VERIFY;
                uint64_t cpuStart = mach_absolute_time();
                const char *copyWhy = NULL;
                ok = sweet_scaler_convert_rect(from, to, fr, tr, 0, &copyWhy);
                rectRefusalReason = ok ? NULL : copyWhy;
                absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
                if (ok) __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED);
            }
        } else if (gpuReason != SWEET_SCALER_GPU_INFLIGHT) {
            uint64_t cpuStart = mach_absolute_time();
            const char *copyWhy = NULL;
            ok = sweet_scaler_convert_rect(from, to, fr, tr, 0, &copyWhy);
            rectRefusalReason = ok ? NULL : copyWhy;
            absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
        }
        } /* !didMDP */
        static uint32_t rectlog;
        if (rectlog++ < 8) {
            IOLog("SWEET SCALER RECT%s: %s flags %08x from=%u %08x (%u,%u %ux%u) -> to=%u %08x (%u,%u %ux%u) -> %s\n",
                swap ? "" : " (unswapped)", caller, sweet_scaler_u32(in + 0x20), swap ? dstID : srcID,
                from ? from->pixelFormat : 0, fr.x, fr.y, fr.w, fr.h, swap ? srcID : dstID,
                to ? to->pixelFormat : 0, tr.x, tr.y, tr.w, tr.h, ok ? "copied" : "refused");
        }
        }
        }
    }
    if (!rect && src && dst) {
        bool transposed = sweet_scaler_turned(src, dst) && (sweet_scaler_rot == 1 || sweet_scaler_rot == 2);
        /* relish72: the copy goes from +000 to +004, as every other request (kern.sweet_scaler_swap). This path, the first
         * one written, went the other way: a landscape app drawn without Core Animation's compositor (OpenGL: 1792x828,
         * three surfaces in turn, at +000) is turned into the 828x1792 surface the display then shows (+004), and each
         * request instead put that surface, still empty, over the app's finished frame. Balatro showed only while the phone
         * was turning, when backboardd draws the app itself (2026-12-26).
         * relish50: +020 low bits 4 clockwise, 7 counter-clockwise, as the turned video (kern.sweet_scaler_rot 1). */
        SweetSurface *from = src, *to = dst;
        if (transposed && sweet_scaler_swap != 0) {
            from = dst;
            to = src;
        }
        sweet_video_unlink(to);
        to->kwritten++;                         /* relish107 */
        written = to;
        int rotDir = sweet_scaler_rot;
        if (transposed && (sweet_scaler_u32(in + 0x20) & 7u) == 7u) rotDir = 3 - sweet_scaler_rot;
        if (transposed || sameSizeTransform) {
            sweet_scaler_rect wholeSrc = {0, 0, from->width, from->height};
            sweet_scaler_rect wholeDst = {0, 0, to->width, to->height};
            gpuReason = SWEET_SCALER_GPU_MAP;
            gpuAttempted = true;
            if (sweet_scaler_gpu_verify && to->allocSize > 0x1000000u) {
                gpuReason = SWEET_SCALER_GPU_VERIFY;
            } else if (sweet_scaler_gpu_lock != NULL) {
                IOLockLock(sweet_scaler_gpu_lock);
                gpuReason = sweet_scaler_gpu_blit(from, to, wholeSrc, wholeDst, rotDir);
                IOLockUnlock(sweet_scaler_gpu_lock);
            }
            if (gpuReason == 0) {
                int verified = sweet_scaler_gpu_verify_result(from, to, wholeSrc, wholeDst, rotDir, false);
                if (verified == 1 || verified == 2) { ok = rotated = true; didGPU = true; }
                else if (verified == 0) { ok = rotated = true; gpuReason = SWEET_SCALER_GPU_VERIFY; __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED); }
                else {
                    gpuReason = SWEET_SCALER_GPU_VERIFY;
                    uint64_t cpuStart = mach_absolute_time();
                    ok = rotated = sweet_scaler_rotate(from, to, rotDir);
                    absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
                    if (ok) __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED);
                }
            } else if (gpuReason != SWEET_SCALER_GPU_INFLIGHT) {
                uint64_t cpuStart = mach_absolute_time();
                ok = sweet_scaler_rotate(from, to, rotDir);
                absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
            }
        } else if (fullSurface && sweet_scaler_mdp_whole(src, dst)) {
            ok = true;
            didMDP = true;
        } else if (fullSurface) {
            sweet_scaler_rect wholeSrc = {0, 0, src->width, src->height};
            sweet_scaler_rect wholeDst = {0, 0, dst->width, dst->height};
            gpuReason = SWEET_SCALER_GPU_MAP;
            gpuAttempted = true;
            if (sweet_scaler_gpu_verify && dst->allocSize > 0x1000000u) {
                gpuReason = SWEET_SCALER_GPU_VERIFY;
            } else if (sweet_scaler_gpu_lock != NULL) {
                IOLockLock(sweet_scaler_gpu_lock);
                gpuReason = sweet_scaler_gpu_blit(src, dst, wholeSrc, wholeDst, 0);
                IOLockUnlock(sweet_scaler_gpu_lock);
            }
            if (gpuReason == 0) {
                int verified = sweet_scaler_gpu_verify_result(src, dst, wholeSrc, wholeDst, 0, false);
                if (verified == 1 || verified == 2) { ok = true; didGPU = true; }
                else if (verified == 0) { ok = true; gpuReason = SWEET_SCALER_GPU_VERIFY; __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED); }
                else {
                    gpuReason = SWEET_SCALER_GPU_VERIFY;
                    uint64_t cpuStart = mach_absolute_time();
                    ok = sweet_scaler_convert(src, dst);
                    absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
                    if (ok) __atomic_add_fetch(&sweet_scaler_gpu_verify_redos, 1, __ATOMIC_RELAXED);
                }
            } else if (gpuReason != SWEET_SCALER_GPU_INFLIGHT) {
                uint64_t cpuStart = mach_absolute_time();
                ok = sweet_scaler_convert(src, dst);
                absolutetime_to_nanoseconds(mach_absolute_time() - cpuStart, &cpuWorkNs);
            }
        }
    }
    if (!fullSurface && !rect && rectRefusalReason == NULL) {
        rectRefusalReason = sameSizeTransform ? "transform-with-rectangles" :
            sweet_scaler_turned(src, dst) ? "turned-surfaces-with-rectangles" : "rectangle-not-dispatched";
    }
    if (!ok && !fullSurface) {
        if (rectRefusalReason == NULL) rectRefusalReason = "rectangle-copy-failed";
        __atomic_add_fetch(&sweet_scaler_rect_refused, 1, __ATOMIC_RELAXED);
        snprintf(sweet_scaler_rect_last_reason, sizeof(sweet_scaler_rect_last_reason),
            "caller=%s reason=%s src=%08x:%ux%u sr=%u,%u %ux%u dst=%08x:%ux%u dr=%u,%u %ux%u",
            caller, rectRefusalReason, src ? src->pixelFormat : 0, src ? src->width : 0, src ? src->height : 0,
            sr.x, sr.y, sr.w, sr.h, dst ? dst->pixelFormat : 0, dst ? dst->width : 0, dst ? dst->height : 0,
            dr.x, dr.y, dr.w, dr.h);
    }
    if (ok) {
        sweet_surface_written(written);
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
        sweet_scaler_count_ns += ns;
        if (didGPU) {
            sweet_scaler_count_gpu++;
        } else if (didMDP) {
            /* counted in kern.sweet_mdpwb */
        } else {
            sweet_scaler_cpu_ns += cpuWorkNs;
            if (cpuWorkNs != 0) sweet_scaler_cpu_samples++;
            sweet_scaler_count_cpu_fallback++;
            if (gpuReason < 10) sweet_scaler_gpu_fallback_reason[gpuReason]++;
        }
        if (rotated) sweet_scaler_count_rotated++; else sweet_scaler_count_copied++;
    } else {
        sweet_scaler_count_refused++;
        if (gpuAttempted && gpuReason < 10) sweet_scaler_gpu_fallback_reason[gpuReason]++;
    }
    if (!ok || rotated) sweet_scaler_note(in, ok ? "rotated" : "refused", src, dst, srcID, dstID);
    if (sweet_scaler_log_count++ < 32) {
        char name[32]; proc_selfname(name, sizeof(name));
        IOLog("SWEET SCALER: %s selector=%u src=%u dst=%u size=%u srcfmt=%08x %ux%u dstfmt=%08x %ux%u srcrect=%08x,%08x,%08x,%08x dstrect=%08x,%08x,%08x,%08x -> %s\n",
            name, selector, srcID, dstID, (uint32_t)args->structureInputSize,
            src ? src->pixelFormat : 0, src ? src->width : 0, src ? src->height : 0,
            dst ? dst->pixelFormat : 0, dst ? dst->width : 0, dst ? dst->height : 0,
            sweet_scaler_u32(in+0x28), sweet_scaler_u32(in+0x2c),
            sweet_scaler_u32(in+0x30), sweet_scaler_u32(in+0x34),
            sweet_scaler_u32(in+0x58), sweet_scaler_u32(in+0x5c),
            sweet_scaler_u32(in+0x60), sweet_scaler_u32(in+0x64),
            rotated ? "rotated" : ok ? "copied" : "unsupported");
    }
    /* 2026-11-19: landscape games are black: QuartzCore's copy_iosurface sends IOSurfaceAcceleratorTransformSurface
     * requests (rectangles set) every frame and gets kIOReturnUnsupported; the 32-line log above is spent by then.
     * Every refused request is counted, and the first 6 (then every 1000th) are logged with the whole 0x170-byte
     * request in hex, to decode the rectangle and rotation fields. */
    if (!ok) {
        static uint32_t refused;
        uint32_t n = ++refused;
        if (n <= 6 || n % 1000 == 0) {
            char name[32]; proc_selfname(name, sizeof(name));
            IOLog("SWEET SCALER REFUSED #%u: %s src=%u %08x %ux%u rows %u dst=%u %08x %ux%u rows %u full=%d size=%u\n",
                n, name, srcID, src ? src->pixelFormat : 0, src ? src->width : 0, src ? src->height : 0,
                src ? src->bytesPerRow : 0, dstID, dst ? dst->pixelFormat : 0, dst ? dst->width : 0,
                dst ? dst->height : 0, dst ? dst->bytesPerRow : 0, fullSurface, (uint32_t)args->structureInputSize);
            if (n <= 6) {
                for (uint32_t o = 0; o < 0x170; o += 32) {
                    IOLog("SWEET SCALER REFUSED #%u +%03x: %08x %08x %08x %08x %08x %08x %08x %08x\n", n, o,
                        sweet_scaler_u32(in+o), sweet_scaler_u32(in+o+4), sweet_scaler_u32(in+o+8), sweet_scaler_u32(in+o+12),
                        sweet_scaler_u32(in+o+16), sweet_scaler_u32(in+o+20), sweet_scaler_u32(in+o+24), sweet_scaler_u32(in+o+28));
                }
            }
        }
    }
    /* relish49: every distinct kind of request once (caller, formats, sizes, rectangles, flags, the path taken), to see
     * what the lock screen's clock and wallpaper ask for: dmesg | grep -a "SWEET SCALER KIND" */
    {
        static uint64_t kinds[96];
        static uint32_t nkinds;
        const char *path = didMDP ? "writeback" : rotated ? "turned" : didGPU ? "gpu" : ok ? "cpu" : "REFUSED";
        uint64_t sig = 1469598103934665603ull;
        const uint32_t parts[] = { src ? src->pixelFormat : 0, src ? src->width : 0, src ? src->height : 0,
            dst ? dst->pixelFormat : 0, dst ? dst->width : 0, dst ? dst->height : 0, sweet_scaler_u32(in + 0x20),
            sweet_scaler_u32(in + 0x24), (uint32_t)fullSurface, sr.x, sr.y, sr.w, sr.h, dr.x, dr.y, dr.w, dr.h,
            (uint32_t)path[0] };
        for (uint32_t i = 0; i < sizeof(parts) / sizeof(parts[0]); i++) sig = (sig ^ parts[i]) * 1099511628211ull;
        for (const char *c = caller; *c; c++) sig = (sig ^ (uint8_t)*c) * 1099511628211ull;
        bool seen = false;
        for (uint32_t i = 0; i < nkinds; i++) seen |= kinds[i] == sig;
        if (!seen && nkinds < 96) {
            kinds[nkinds++] = sig;
            char line[224];
            snprintf(line, sizeof(line), "#%u %s +000 %08x %ux%u (%u,%u %ux%u) / +004 %08x %ux%u (%u,%u %ux%u) full %d "
                "+020 %08x +024 %08x -> %s\n", nkinds, caller, dst ? dst->pixelFormat : 0, dst ? dst->width : 0,
                dst ? dst->height : 0, dr.x, dr.y, dr.w, dr.h, src ? src->pixelFormat : 0, src ? src->width : 0,
                src ? src->height : 0, sr.x, sr.y, sr.w, sr.h, fullSurface, sweet_scaler_u32(in + 0x20),
                sweet_scaler_u32(in + 0x24), path);
            IOLog("SWEET SCALER KIND %s", line);
            size_t used = strnlen(sweet_scaler_kinds, sizeof(sweet_scaler_kinds));
            if (used + strlen(line) + 1 < sizeof(sweet_scaler_kinds))
                strlcpy(sweet_scaler_kinds + used, line, sizeof(sweet_scaler_kinds) - used);
        }
    }
    if (args->structureOutput != NULL && args->structureOutputSize)
        bzero(args->structureOutput, args->structureOutputSize);
    OSSafeReleaseNULL(src);
    OSSafeReleaseNULL(dst);
    return ok ? kIOReturnSuccess : kIOReturnUnsupported;
}
#endif /* SWEET */

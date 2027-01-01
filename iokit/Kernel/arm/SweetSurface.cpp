/*
 * Built-in IOSurface for SWEET.
 *
 * Apple's IOSurface kext is closed. IOSurface.framework (iOS 16.7) finds
 * IOServiceNameMatching("IOCoreSurfaceRoot"), opens it with type 0 and
 * talks to the user client below:
 *
 *   sel 13  limits: struct out 0x18, u16 at +0x16 must be 1 (ABI version),
 *           +0 offset alignment mask, +4 bytes-per-row alignment mask
 *   sel 0   create: scalar [parent id], struct in = serialized property
 *           dictionary (binary or XML), struct out = lock result (0xa68)
 *   sel 4   lookup by id: scalar [id], struct out = lock result
 *   sel 34  lookup by mach port: scalar [port name], struct out = lock result
 *   sel 35  create mach port: scalars [id, options], scalar out [port name]
 *   traps   0/1 use count +/- (id, category), 2 lock / 3 unlock
 *           (id, options, &seed), 4/5 release (id)
 *
 * The lock result tells the library where the surface lives in the
 * caller's address space: +0 pixels, +8 shared state page (registry id,
 * seed at +0xc), +0x10 timestamps, then id, sizes and geometry (layout in
 * sweet_surface_fill_result). Every surface is wired kernel memory mapped
 * into each task that creates or looks it up; mappings are counted per
 * client and dropped on release or close.
 *
 * Values (but the alpha mode), notifications, accelerators and shared events are accepted and
 * ignored (logged once per selector).
 */
#include "SweetSurface.h"

#if defined(SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <libkern/OSAtomic.h>
#include <IOKit/IOLocks.h>
#include <IOKit/system.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSUnserialize.h>
#include <kern/backtrace.h>
#include <sys/proc.h>
#include <sys/sysctl.h>

enum {
	kSweetSurfaceCreate             = 0,
	kSweetSurfaceLookup             = 4,
	kSweetSurfaceWrapClientImage    = 6,
	kSweetSurfaceWrapClientMemory   = 7,
	kSweetSurfaceLimits             = 13,
	kSweetSurfaceSetValues          = 27,
	kSweetSurfaceLookupFromPort     = 34,
	kSweetSurfaceCreatePort         = 35,
};

enum {
	kSweetSurfaceTrapIncrementUse   = 0,
	kSweetSurfaceTrapDecrementUse   = 1,
	kSweetSurfaceTrapLock           = 2,
	kSweetSurfaceTrapUnlock         = 3,
	kSweetSurfaceTrapRelease        = 4,
	kSweetSurfaceTrapReleaseFailed  = 5,
	kSweetSurfaceTrapRemoveValues   = 9,
};

#define SWEET_SURFACE_RESULT_SIZE       0xa68
#define SWEET_SURFACE_MAX_ID            4096
#define SWEET_SURFACE_MAX_DIM           16384
#define SWEET_SURFACE_MAX_ALLOC         (256u << 20)
#define SWEET_SURFACE_MAX_PROPS         (64u << 10)
#define SWEET_SURFACE_ROW_ALIGN         64
#define SWEET_SURFACE_TIMESTAMPS        0x800   /* offset in the state page */
#define SWEET_SURFACE_STATE_SEED        0xc     /* u32 in the state page */
/*
 * 2026-11-23: use counts. IOSurfaceIsInUse(ForCategory) reads the state page (client+0x70) at +0x18: u32 for category
 * 0, u32 for category 1 at +0x1c; nonzero = in use (research: outputs/usecount-dis.txt, IOSurfaceClientIsInUse). The
 * framework counts per process (client+0x8) and calls trap 0 (increment) / 1 (decrement) with (id, category) only
 * on 0 -> 1 and 1 -> 0, so the page holds how many processes use the surface. These traps did nothing: every
 * surface looked unused, buffer pools handed out a surface still in use, and VTDecoderXPCService decoded the next
 * HEIC tiles into the one SecurityAgent was still copying (macOS login wallpaper: mosaic, or tiles 3 places early).
 */
#define SWEET_SURFACE_STATE_USE         0x18    /* u32[2] in the state page */
/*
 * relish142: the values of IOSurfaceSetBulkAttachments2 (iOS 27.3.1 IOSurface.framework). Every reader takes them from
 * the state page at +0x34 (0x84 bytes, IOSurfaceClientGetBulkAttachments); a writer sends selector 27 with 0xa0 bytes:
 * the values, +0x88 their size, +0x90 a mask of the changed ones, +0x98 the surface's id. Trap 9 (id, mask) removes some.
 * Only the alpha mode is kept (mask bit 14, one byte at +0x64: 1 straight, 2 premultiplied); the others (colour
 * space, clean aperture, ...) are still ignored. Without it CoreAnimation took the wallpaper's picture, whose back sheets
 * have colour with alpha 0, for a premultiplied one, and added them a second time over the lock screen's background.
 */
#define SWEET_SURFACE_STATE_VALUES      0x34
#define SWEET_SURFACE_VALUES_MSG        0xa0
#define SWEET_SURFACE_VALUES_MASK       0x90    /* u64 in the message */
#define SWEET_SURFACE_VALUES_ID         0x98    /* u32 in the message */
#define SWEET_SURFACE_VALUE_ALPHA       0x64    /* u8 */
#define SWEET_SURFACE_VALUE_ALPHA_BIT   (1ull << 14)
#define kIOSurfaceLockReadOnly          0x1

static IOLock       *sweet_surface_lock;
static SweetSurface *sweet_surface_table[SWEET_SURFACE_MAX_ID];
static uint32_t      sweet_surface_users[SWEET_SURFACE_MAX_ID];
static uint32_t      sweet_surface_next_id = 1;
static uint32_t      sweet_surface_creates_logged;
static uint64_t      sweet_surface_wired;       /* bytes of buffer surfaces */
static uint64_t      sweet_surface_refused;     /* creates that failed for want of memory */
SYSCTL_QUAD(_kern, OID_AUTO, sweet_surface_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_surface_wired, "memory held by IOSurfaces");
SYSCTL_QUAD(_kern, OID_AUTO, sweet_surface_refused, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_surface_refused, "IOSurfaces refused for want of memory or address space");
#if XNU_TARGET_OS_OSX
#define SWEET_SURFACE_WIRED_MAX         (1536ull << 20)
#else
#define SWEET_SURFACE_WIRED_MAX         (2304ull << 20) /* relish99: iOS at 1320x2868, 15 MB a full screen; kmem_data_shared_range is ~2.9 GB */
#endif

static void sweet_surface_clean(SweetSurface *s, unsigned why);

OSDefineMetaClassAndStructors(SweetSurface, OSObject);

void
SweetSurface::free()
{
	if (OSDynamicCast(IOBufferMemoryDescriptor, memory) != NULL) {
		OSAddAtomic64(-(SInt64)allocSize, (volatile SInt64 *)&sweet_surface_wired);
	}
	OSSafeReleaseNULL(kernelMap);
	OSSafeReleaseNULL(kernelMapCached);
	if (wrapped && memory != NULL) {
		memory->complete();
	}
	OSSafeReleaseNULL(memory);
	OSSafeReleaseNULL(state);
	OSObject::free();
}

uintptr_t
SweetSurface::kernelAddress()
{
	IOBufferMemoryDescriptor *buffer = OSDynamicCast(IOBufferMemoryDescriptor, memory);
	if (buffer != NULL) {
		return (uintptr_t)buffer->getBytesNoCopy();
	}
	IOLockLock(sweet_surface_lock);
	if (kernelMap == NULL && memory != NULL) {
		/* a task's own (cached) memory keeps its cache mode: no WC alias */
		kernelMap = memory->map((wrapped ? kIOMapDefaultCache : kIOMapWriteCombineCache) |
		    (readOnly ? kIOMapReadOnly : 0));
	}
	IOLockUnlock(sweet_surface_lock);
	return kernelMap != NULL ? (uintptr_t)kernelMap->getVirtualAddress() : 0;
}

uintptr_t
SweetSurface::kernelAddressCached()
{
	IOBufferMemoryDescriptor *buffer = OSDynamicCast(IOBufferMemoryDescriptor, memory);
	if (buffer != NULL || wrapped) {
		return kernelAddress();                         /* already a cacheable mapping */
	}
	IOLockLock(sweet_surface_lock);
	if (kernelMapCached == NULL && memory != NULL) {
		kernelMapCached = memory->map(kIOMapDefaultCache | (readOnly ? kIOMapReadOnly : 0));
	}
	IOLockUnlock(sweet_surface_lock);
	return kernelMapCached != NULL ? (uintptr_t)kernelMapCached->getVirtualAddress() : 0;
}

static uint32_t *
sweet_surface_seed(SweetSurface *s)
{
	return (uint32_t *)((uint8_t *)s->state->getBytesNoCopy() + SWEET_SURFACE_STATE_SEED);
}

void
sweet_surface_written(SweetSurface *s)
{
	if (s != NULL && s->state != NULL) {
		OSIncrementAtomic((volatile SInt32 *)sweet_surface_seed(s));
	}
}

/*
 * Give the surface an id and a table slot; the table holds one retain and a
 * user count (creators, client mappings, kernel holders). Lock held.
 */
static bool
sweet_surface_insert_locked(SweetSurface *s)
{
	for (uint32_t n = 0; n < SWEET_SURFACE_MAX_ID - 1; n++) {
		uint32_t id = sweet_surface_next_id;
		sweet_surface_next_id = id + 1 < SWEET_SURFACE_MAX_ID ? id + 1 : 1;
		if (sweet_surface_table[id] == NULL) {
			s->id = id;
			s->retain();
			sweet_surface_table[id] = s;
			sweet_surface_users[id] = 1;
			*(uint64_t *)s->state->getBytesNoCopy() = id;   /* registry id */
			return true;
		}
	}
	return false;
}

/* Add a user to a surface that may have left the table (port lookups). */
static bool
sweet_surface_get(SweetSurface *s)
{
	bool ok = true;
	IOLockLock(sweet_surface_lock);
	if (sweet_surface_table[s->id] == s) {
		sweet_surface_users[s->id]++;
	} else if (sweet_surface_table[s->id] == NULL) {
		s->retain();
		sweet_surface_table[s->id] = s;
		sweet_surface_users[s->id] = 1;
	} else {
		ok = false;
	}
	IOLockUnlock(sweet_surface_lock);
	return ok;
}

/* Drop a user; the last one removes the surface from the table. */
static void
sweet_surface_put(SweetSurface *s)
{
	bool drop = false;
	IOLockLock(sweet_surface_lock);
	if (sweet_surface_table[s->id] == s && --sweet_surface_users[s->id] == 0) {
		sweet_surface_table[s->id] = NULL;
		drop = true;
	}
	IOLockUnlock(sweet_surface_lock);
	if (drop) {
		s->release();
	}
}

SweetSurface *
sweet_surface_copy(uint32_t id)
{
	SweetSurface *s = NULL;
	if (id == 0 || id >= SWEET_SURFACE_MAX_ID || sweet_surface_lock == NULL) {
		return NULL;
	}
	IOLockLock(sweet_surface_lock);
	s = sweet_surface_table[id];
	if (s != NULL) {
		s->retain();
	}
	IOLockUnlock(sweet_surface_lock);
	return s;
}

/* The table lock; the framebuffer may publish a surface before the root starts. */
static void
sweet_surface_init_lock(void)
{
	if (sweet_surface_lock == NULL) {
		IOLock *lock = IOLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, lock, &sweet_surface_lock)) {
			IOLockFree(lock);
		}
	}
}

static SweetSurface *
sweet_surface_alloc(void)
{
	sweet_surface_init_lock();
	SweetSurface *s = OSTypeAlloc(SweetSurface);
	if (s == NULL || !s->init()) {
		OSSafeReleaseNULL(s);
		return NULL;
	}
	s->state = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
	    kIODirectionInOut | kIOMemoryKernelUserShared, page_size, page_size);
	if (s->state == NULL) {
		s->release();
		return NULL;
	}
	bzero(s->state->getBytesNoCopy(), page_size);
	return s;
}

static bool
sweet_surface_publish(SweetSurface *s)
{
	bool ok;
	IOLockLock(sweet_surface_lock);
	ok = sweet_surface_insert_locked(s);
	IOLockUnlock(sweet_surface_lock);
	return ok;
}

SweetSurface *
sweet_surface_create_physical(uint64_t phys, uint32_t width, uint32_t height,
    uint32_t bytesPerRow, uint32_t pixelFormat)
{
	SweetSurface *s = sweet_surface_alloc();
	if (s == NULL) {
		return NULL;
	}
	s->width = width;
	s->height = height;
	s->bytesPerRow = bytesPerRow;
	s->bytesPerElement = 4;
	s->elementWidth = s->elementHeight = 1;
	s->pixelFormat = pixelFormat;
	s->allocSize = (uint32_t)round_page(bytesPerRow * height);
	s->memory = IOMemoryDescriptor::withPhysicalAddress(phys, s->allocSize, kIODirectionInOut);
	s->mapCache = kIOMapWriteCombineCache;
	if (s->memory == NULL || !sweet_surface_publish(s)) {
		s->release();
		return NULL;
	}
	return s;
}

mach_port_name_t
sweet_surface_port_in_task(SweetSurface *s, task_t task)
{
	mach_port_name_t name = 0;
	IOUserClient::copyPortNameForObjectInTask(task, s, &name);
	return name;
}

static uint32_t
sweet_dict_u32(OSDictionary *dict, const char *key, uint32_t def)
{
	OSNumber *n = OSDynamicCast(OSNumber, dict->getObject(key));
	return n != NULL ? n->unsigned32BitValue() : def;
}

static uint32_t
sweet_div_up(uint32_t a, uint32_t b)
{
	return b > 1 ? (a + b - 1) / b : a;
}

static uint32_t
sweet_row_bytes(uint32_t width, uint32_t ew, uint32_t bpe)
{
	uint64_t row = (uint64_t)sweet_div_up(width, ew) * bpe;
	return (uint32_t)((row + SWEET_SURFACE_ROW_ALIGN - 1) & ~(uint64_t)(SWEET_SURFACE_ROW_ALIGN - 1));
}

extern "C" int sweet_surface_l10r;      /* kern.sweet_surface_l10r (bsd/dev/sweet_scaler.c) */

/* Geometry from the creation properties (IOSurface.h keys). */
static IOReturn
sweet_surface_layout(SweetSurface *s, OSDictionary *props)
{
	uint64_t end;

	s->width = sweet_dict_u32(props, "IOSurfaceWidth", 0);
	s->height = sweet_dict_u32(props, "IOSurfaceHeight", 0);
	s->bytesPerElement = (uint16_t)sweet_dict_u32(props, "IOSurfaceBytesPerElement", 4);
	s->elementWidth = (uint8_t)sweet_dict_u32(props, "IOSurfaceElementWidth", 1);
	s->elementHeight = (uint8_t)sweet_dict_u32(props, "IOSurfaceElementHeight", 1);
	s->pixelFormat = sweet_dict_u32(props, "IOSurfacePixelFormat", 0);
	/*
	 * 10-bit wide-colour formats the iPhone X userland asks for ('w30r',
	 * 'l10r', 'w30R', and 'b3a8' with its separate alpha plane) become
	 * one-plane BGRA: the panel is 8-bit sRGB, the display path copies 4-byte
	 * BGRA pixels, and the GL renderer (userland/gpu/eagl.c) can only draw
	 * into BGRA. The client reads the format back from the lock result and
	 * draws accordingly. G4 run gl3: CoreAnimation's screen surface was
	 * 'b3a8', eagl.c could not attach it, every frame went nowhere (black).
	 * From topaz (MakrSas/ios-topaz) 0900, which took it from HackiOS; APSL.
	 * Boot-arg sweetsurf10=1 keeps the formats as asked.
	 */
	bool one_plane = false;
	static int keep10 = -1;
	if (keep10 < 0) {
		int v = 0;
		keep10 = PE_parse_boot_argn("sweetsurf10", &v, sizeof(v)) ? v : 0;
	}
	/*
	 * 0141: sweetsurf10=3 keeps the 10-bit formats for WebKit's GPU process only. It draws
	 * Safari's page tiles ('w30r', 'b3a8') and leaves every remapped one empty (0140, wifi27/29:
	 * "pixels set 0"), while the BGRA surfaces it asks for get pixels.
	 */
	char who10[32] = "";
	if (keep10 == 3) {
		proc_selfname(who10, sizeof(who10));
	}
	/*
	 * relish54 (iOS), relish55 (macOS too): 'l10r' is kept (BGR10A2, Metal format 94). The GPU drivers narrow the wide-colour formats
	 * (550-555) to BGRA8 on both sides, but not 94: SpringBoard drew the lock screen clock's distance map as real
	 * 10-bit texels, backboardd read this surface's 'BGRA' and sampled them as 8-bit (red = the low 4 bits of the
	 * distance over the top 4 of green: one-pixel lines 4 px apart in the glass digits, with every GPU driver).
	 * macOS: not for a screen-sized surface of WindowServer's own: SweetFramebuffer.cpp shows 8-bit frames only
	 * (its frames are '&BGA' as far as seen, which never came through here).
	 */
	bool keep_l10r = false;
	if (s->pixelFormat == 0x6C313072u && sweet_surface_l10r != 0) {
		static uint32_t said = 0;
		char who[32] = "";
		proc_selfname(who, sizeof(who));
		keep_l10r = true;
#if XNU_TARGET_OS_OSX
		uint32_t lo = s->width < s->height ? s->width : s->height;
		uint32_t hi = s->width < s->height ? s->height : s->width;
		if (strcmp(who, "WindowServer") == 0 && lo >= 1080 && hi >= 2340) {
			keep_l10r = false;
		}
#endif
		if (said < 12) {
			said++;
			IOLog("SWEET SURF: 'l10r' %s for %s: %ux%u\n", keep_l10r ? "kept" : "made BGRA", who, s->width, s->height);
		}
	}
	if (!keep_l10r && (keep10 == 0 || (keep10 == 3 && strcmp(who10, "com.apple.WebKit.GPU") != 0))) {
		if (s->pixelFormat == 0x77333072u || s->pixelFormat == 0x6C313072u ||
		    s->pixelFormat == 0x77333052u) {
			s->pixelFormat = 0x42475241u;           /* 'BGRA' */
		} else if (s->pixelFormat == 0x62336138u) {
			s->pixelFormat = 0x42475241u;
			one_plane = true;
		}
	}
	s->cacheMode = sweet_dict_u32(props, "IOSurfaceCacheMode", 0);
	s->offset = sweet_dict_u32(props, "IOSurfaceOffset", 0);
	if (s->width > SWEET_SURFACE_MAX_DIM || s->height > SWEET_SURFACE_MAX_DIM ||
	    s->bytesPerElement > 64 || s->elementWidth == 0 || s->elementHeight == 0) {
		return kIOReturnBadArgument;
	}
	s->bytesPerRow = sweet_dict_u32(props, "IOSurfaceBytesPerRow",
	    sweet_row_bytes(s->width, s->elementWidth, s->bytesPerElement));
	if (s->bytesPerRow < (uint64_t)sweet_div_up(s->width, s->elementWidth) * s->bytesPerElement) {
		return kIOReturnBadArgument;
	}
	end = (uint64_t)s->offset + (uint64_t)s->bytesPerRow * sweet_div_up(s->height, s->elementHeight);

	OSArray *planes = one_plane ? NULL : OSDynamicCast(OSArray, props->getObject("IOSurfacePlaneInfo"));
	s->planeCount = 0;
	if (planes != NULL) {
		uint64_t next = s->offset;
		if (planes->getCount() > SWEET_SURFACE_MAX_PLANES) {
			return kIOReturnBadArgument;
		}
		for (unsigned int i = 0; i < planes->getCount(); i++) {
			OSDictionary *pd = OSDynamicCast(OSDictionary, planes->getObject(i));
			struct sweet_surface_plane *p = &s->planes[i];
			if (pd == NULL) {
				return kIOReturnBadArgument;
			}
			p->width = sweet_dict_u32(pd, "IOSurfacePlaneWidth", s->width);
			p->height = sweet_dict_u32(pd, "IOSurfacePlaneHeight", s->height);
			p->bytesPerElement = (uint16_t)sweet_dict_u32(pd, "IOSurfacePlaneBytesPerElement", 1);
			p->elementWidth = (uint8_t)sweet_dict_u32(pd, "IOSurfacePlaneElementWidth", 1);
			p->elementHeight = (uint8_t)sweet_dict_u32(pd, "IOSurfacePlaneElementHeight", 1);
			if (p->width > SWEET_SURFACE_MAX_DIM || p->height > SWEET_SURFACE_MAX_DIM ||
			    p->bytesPerElement > 64 || p->elementWidth == 0 || p->elementHeight == 0) {
				return kIOReturnBadArgument;
			}
			p->bytesPerRow = sweet_dict_u32(pd, "IOSurfacePlaneBytesPerRow",
			    sweet_row_bytes(p->width, p->elementWidth, p->bytesPerElement));
			p->offset = sweet_dict_u32(pd, "IOSurfacePlaneOffset", (uint32_t)next);
			p->size = sweet_dict_u32(pd, "IOSurfacePlaneSize",
			    p->bytesPerRow * sweet_div_up(p->height, p->elementHeight));
			next = round_page((uint64_t)p->offset + p->size);
			if ((uint64_t)p->offset + p->size > end) {
				end = (uint64_t)p->offset + p->size;
			}
		}
		s->planeCount = planes->getCount();
	}
	/*
	 * 0143: a 'b3a8' made one-plane BGRA kept no plane at all, so IOSurfaceGetBytesPerRowOfPlane(0)
	 * was 0 for it. WebKit's GPU process builds CGImages from plane 0 of its 'b3a8' tiles: 526
	 * "CGImageCreate: invalid image bits/pixel or bytes/row" in one Safari session (jb1), pages
	 * black. For WebKit's processes that plane is the whole BGRA surface (backboardd's GL path
	 * keeps the plane-less layout it was written for).
	 */
	if (one_plane && s->planeCount == 0) {
		char who[32] = "";
		proc_selfname(who, sizeof(who));
		if (strncmp(who, "com.apple.WebKit", 16) == 0) {
			struct sweet_surface_plane *p = &s->planes[0];
			p->width = s->width;
			p->height = s->height;
			p->bytesPerElement = s->bytesPerElement;
			p->elementWidth = s->elementWidth;
			p->elementHeight = s->elementHeight;
			p->bytesPerRow = s->bytesPerRow;
			p->offset = s->offset;
			p->size = s->bytesPerRow * sweet_div_up(s->height, s->elementHeight);
			s->planeCount = 1;
		}
	}

	uint64_t alloc = sweet_dict_u32(props, "IOSurfaceAllocSize", 0);
	if (alloc < end) {
		alloc = end;
	}
	alloc = round_page(alloc);
	if (alloc == 0 || alloc > SWEET_SURFACE_MAX_ALLOC) {
		return kIOReturnNoMemory;
	}
	s->allocSize = (uint32_t)alloc;
	return kIOReturnSuccess;
}

/* Per-client mapping of one surface. */
class SweetSurfaceRef : public OSObject {
	OSDeclareDefaultStructors(SweetSurfaceRef);

public:
	SweetSurface *surface;
	IOMemoryMap  *data;
	IOMemoryMap  *state;
	uint32_t      count;
	uint32_t      use[2];       /* this client's use counts (trap 0/1) per category, taken back on free */

	bool init() APPLE_KEXT_OVERRIDE { use[0] = use[1] = 0; return OSObject::init(); }
	void free() APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetSurfaceRef, OSObject);

static void
sweet_surface_use_add(SweetSurface *s, uint32_t category, int32_t delta)
{
	if (s == NULL || s->state == NULL || category > 1) {
		return;
	}
	volatile SInt32 *c = (volatile SInt32 *)((uint8_t *)s->state->getBytesNoCopy() + SWEET_SURFACE_STATE_USE + 4 * category);
	OSAddAtomic(delta, c);
}

void
sweet_surface_hold(SweetSurface *s)
{
	s->retain();
	sweet_surface_use_add(s, 0, 1);
}

void
sweet_surface_unhold(SweetSurface *s)
{
	sweet_surface_use_add(s, 0, -1);
	s->release();
}

bool
sweet_surface_in_use(SweetSurface *s)
{
	return *(volatile SInt32 *)((uint8_t *)s->state->getBytesNoCopy() + SWEET_SURFACE_STATE_USE) != 0;
}

SweetSurface *
sweet_surface_create_yuv(uint32_t width, uint32_t height, uint32_t pixelFormat)
{
	SweetSurface *s = sweet_surface_alloc();
	if (s == NULL) {
		return NULL;
	}
	const uint32_t row = (width + 255u) & ~255u, rows = (height + 31u) & ~31u;
	const uint32_t size = (uint32_t)round_page(row * rows + row * ((rows + 1) / 2));
	IOBufferMemoryDescriptor *mem = NULL;
	if ((uint64_t)OSAddAtomic64(size, (volatile SInt64 *)&sweet_surface_wired) + size <= SWEET_SURFACE_WIRED_MAX) {
		mem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, size, page_size);
	}
	if (mem == NULL) {
		OSAddAtomic64(-(SInt64)size, (volatile SInt64 *)&sweet_surface_wired);
		s->release();
		return NULL;
	}
	s->memory = mem;                /* free() takes allocSize off the wired count */
	s->allocSize = size;
	s->mapCache = kIOMapDefaultCache;
	s->width = width;
	s->height = height;
	s->bytesPerRow = row;
	s->bytesPerElement = 1;
	s->elementWidth = s->elementHeight = 1;
	s->pixelFormat = pixelFormat;
	s->planeCount = 2;
	for (uint32_t i = 0; i < 2; i++) {
		s->planes[i].width = i ? (width + 1) / 2 : width;
		s->planes[i].height = i ? (height + 1) / 2 : height;
		s->planes[i].bytesPerRow = row;
		s->planes[i].offset = i ? row * rows : 0;
		s->planes[i].size = i ? row * ((rows + 1) / 2) : row * rows;
		s->planes[i].bytesPerElement = i ? 2 : 1;
		s->planes[i].elementWidth = s->planes[i].elementHeight = 1;
	}
	return s;
}

void
SweetSurfaceRef::free()
{
	OSSafeReleaseNULL(data);
	OSSafeReleaseNULL(state);
	if (surface != NULL) {
		/* a process that goes away (or drops the surface) with uses left stops counting as a user */
		for (uint32_t c = 0; c < 2; c++) {
			if (use[c] != 0) {
				sweet_surface_use_add(surface, c, -(int32_t)use[c]);
				use[c] = 0;
			}
		}
		sweet_surface_put(surface);
		surface->release();
		surface = NULL;
	}
	OSObject::free();
}

class IOCoreSurfaceRoot : public IOService {
	OSDeclareDefaultStructors(IOCoreSurfaceRoot);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOCoreSurfaceRoot, IOService);

bool
IOCoreSurfaceRoot::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	sweet_surface_init_lock();
	setProperty(kIOUserClientClassKey, "IOSurfaceRootUserClient");
#if XNU_TARGET_OS_OSX
	/* macOS's IOSurface.framework looks up IOServiceNameMatching("IOSurfaceRoot") (iOS: "IOCoreSurfaceRoot") and
	 * sleeps in a retry loop until it appears: WindowServer hung there in CAWindowServer _detectDisplays. */
	setName("IOSurfaceRoot");
#endif
	registerService();
	IOLog("SWEET SURF: IOCoreSurfaceRoot registered as %s\n", getName());
	return true;
}

class IOSurfaceRootUserClient : public IOUserClient {
	OSDeclareDefaultStructors(IOSurfaceRootUserClient);

	task_t   fTask;
	IOLock  *fLock;
	OSArray *fRefs;

	SweetSurfaceRef *findRef(uint32_t id, unsigned int *index);
	IOReturn addRef(SweetSurface *s, SweetSurfaceRef **refOut, bool *existing);
	IOReturn returnSurface(SweetSurface *s, IOExternalMethodArguments *args);
	IOReturn create(IOExternalMethodArguments *args);
	IOReturn wrapClient(uint32_t selector, IOExternalMethodArguments *args);

public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) APPLE_KEXT_OVERRIDE;
	void free() APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
	IOExternalTrap *getTargetAndTrapForIndex(IOService **targetP, UInt32 index) APPLE_KEXT_OVERRIDE;

	IOReturn trapUseCount(void *id, void *category, void *, void *, void *, void *);
	IOReturn trapUseDecrement(void *id, void *category, void *, void *, void *, void *);
	IOReturn useCount(uint32_t id, uint32_t category, int32_t delta);
	IOReturn setAlphaMode(uint32_t id, uint8_t mode);
	IOReturn trapRemoveValues(void *id, void *mask, void *, void *, void *, void *);
	IOReturn trapLock(void *id, void *options, void *seedOut, void *, void *, void *);
	IOReturn trapUnlock(void *id, void *options, void *seedOut, void *, void *, void *);
	IOReturn trapRelease(void *id, void *, void *, void *, void *, void *);
};

OSDefineMetaClassAndStructors(IOSurfaceRootUserClient, IOUserClient);

static uint64_t sweet_surf_logged;      /* selectors / traps already logged (< 64) */

/*
 * Boot-arg sweetsurflog=WxH: what every task does with surfaces of that size
 * (mapped by create/lookup/wrap, port made, lock, unlock), at most 200 lines.
 * G4 run gl8: the home screen's icons are 180 x 180 surfaces backboardd makes
 * for CoreAnimation's deferred image slots, and they stay all zero.
 */
static void
sweet_surf_watch(const char *what, SweetSurface *s, uint64_t extra)
{
	static int parsed;
	static uint32_t want_w, want_h, lines;
	if (!parsed) {
		char spec[32] = "";
		parsed = 1;
		if (PE_parse_boot_arg_str("sweetsurflog", spec, sizeof(spec))) {
			const char *x = strchr(spec, 'x');
			want_w = (uint32_t)strtoul(spec, NULL, 10);
			want_h = x != NULL ? (uint32_t)strtoul(x + 1, NULL, 10) : 0;
		}
	}
	if (want_w == 0 || s == NULL || s->width != want_w || s->height != want_h || lines >= 200) {
		return;
	}
	lines++;
	char name[32];
	proc_selfname(name, sizeof(name));
	/* 0127: how much of the pixels is not zero now (what a lock for writing left there) */
	uint64_t set = 0, size = (uint64_t)s->bytesPerRow * s->height;
	const uint8_t *pixels = (const uint8_t *)s->kernelAddress();
	if (pixels != NULL && s->memory != NULL && size <= s->memory->getLength()) {
		pixels += s->wrapDelta;
		for (uint64_t i = 0; i < size; i++) {
			set += pixels[i] != 0;
		}
	}
	IOLog("SWEET SURF: watch %s %s id %u seed %u %#llx: %llu of %llu bytes set\n", name, what, s->id,
	    s->state != NULL ? *(uint32_t *)((uint8_t *)s->state->getBytesNoCopy() + SWEET_SURFACE_STATE_SEED) : 0,
	    (unsigned long long)extra, (unsigned long long)set, (unsigned long long)size);
	/*
	 * 0128: and for a lock or unlock, who in the task asked (its user stack, raw addresses:
	 * subtract the dyld cache slide libsweet-bbd logs). Interposing IOSurfaceLock in
	 * backboardd did not catch CoreAnimation's write lock of the icon surfaces (gl11).
	 */
	if (strncmp(what, "lock", 4) == 0 || strncmp(what, "unlock", 6) == 0) {
		uintptr_t frames[10];
		struct backtrace_user_info info = BTUINFO_INIT;
		unsigned int n = backtrace_user(frames, 10, NULL, &info);
		char chain[200];
		size_t used = 0;
		chain[0] = 0;
		for (unsigned int i = 0; i < n && used < sizeof(chain); i++) {
			used += (size_t)snprintf(chain + used, sizeof(chain) - used, " %#lx", (unsigned long)frames[i]);
		}
		IOLog("SWEET SURF: watch %s %s id %u from%s\n", name, what, s->id, chain);
	}
}

/*
 * 0140: Safari's page area stays black (wifi25/26) while its own UI draws. Who in WebKit makes
 * which surfaces, who maps them later (backboardd? MobileSafari?), and whether WebContent's
 * pixels are there when it unlocks: at most 240 lines. The first 64 creates of the boot are
 * all logged anyway, WebKit's processes start after them.
 */
static uint32_t sweet_wk_ids[64];
static uint32_t sweet_wk_n, sweet_wk_lines;

static bool
sweet_wk_proc(char *name, size_t len)
{
	proc_selfname(name, (int)len);
	return strncmp(name, "com.apple.WebKit", 16) == 0 || strcmp(name, "MobileSafari") == 0;
}

static void
sweet_wk_log(const char *what, SweetSurface *s, IOReturn ret)
{
	char name[32];
	bool wk = sweet_wk_proc(name, sizeof(name));
	bool known = false;
	for (uint32_t i = 0; s != NULL && i < sweet_wk_n && i < 64; i++) {
		known |= sweet_wk_ids[i] == s->id;
	}
	if ((!wk && !known) || s == NULL || sweet_wk_lines >= 240) {
		return;
	}
	if (wk && !known && strcmp(what, "create") == 0 && sweet_wk_n < 64) {
		sweet_wk_ids[sweet_wk_n++] = s->id;
	}
	uint64_t set = 0, size = 0;
	if (strcmp(what, "unlock") == 0 && s->memory != NULL) {
		size = (uint64_t)s->bytesPerRow * s->height;
		const uint8_t *pixels = (const uint8_t *)s->kernelAddress();
		if (pixels != NULL && size <= s->memory->getLength()) {
			pixels += s->wrapDelta;
			for (uint64_t i = 0; i < size; i += 4) {
				set += *(const uint32_t *)(const void *)(pixels + i) != 0;
			}
		}
	}
	sweet_wk_lines++;
	IOLog("SWEET SURF: wk %s %s id %u %ux%u fmt 0x%x bpr %u -> 0x%x%s pixels set %llu of %llu\n", name, what,
	    s->id, s->width, s->height, s->pixelFormat, s->bytesPerRow, ret, known && !wk ? " (a WebKit surface)" : "",
	    (unsigned long long)set, (unsigned long long)(size / 4));
}

static void
sweet_surf_log_once(const char *what, uint32_t n)
{
	uint32_t bit = (what[0] == 't' ? 48 : 0) + n;
	if (bit >= 64 || (sweet_surf_logged & (1ULL << bit))) {
		return;
	}
	sweet_surf_logged |= 1ULL << bit;
	char name[32];
	proc_selfname(name, sizeof(name));
	IOLog("SWEET SURF: %s %s %u\n", name, what, n);
}

bool
IOSurfaceRootUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
		return false;
	}
	fTask = owningTask;
	fLock = IOLockAlloc();
	fRefs = OSArray::withCapacity(16);
	return fLock != NULL && fRefs != NULL;
}

void
IOSurfaceRootUserClient::free()
{
	OSSafeReleaseNULL(fRefs);
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOSurfaceRootUserClient::clientClose(void)
{
	IOLockLock(fLock);
	fRefs->flushCollection();
	IOLockUnlock(fLock);
	terminate();
	return kIOReturnSuccess;
}

/* Lock held. */
SweetSurfaceRef *
IOSurfaceRootUserClient::findRef(uint32_t id, unsigned int *index)
{
	for (unsigned int i = 0; i < fRefs->getCount(); i++) {
		SweetSurfaceRef *ref = (SweetSurfaceRef *)fRefs->getObject(i);
		if (ref->surface->id == id) {
			if (index != NULL) {
				*index = i;
			}
			return ref;
		}
	}
	return NULL;
}

/*
 * Count one more create/lookup of s by this client, mapping it into the
 * task the first time. Takes over the caller's user count on s.
 *
 * A lookup of a surface this client already has maps nothing and counts
 * nothing (*existing): IOSurface.framework then gets base address -1 in the
 * lock result and reuses its cached IOSurfaceClient. Counting it instead
 * made the framework build a second client for the same id; releasing that
 * one (traps 4 + 5) unmapped the memory under the first (backboardd
 * snapshot crash in CGDataProviderCreateWithData).
 */
IOReturn
IOSurfaceRootUserClient::addRef(SweetSurface *s, SweetSurfaceRef **refOut, bool *existing)
{
	*existing = false;
	IOLockLock(fLock);
	SweetSurfaceRef *ref = findRef(s->id, NULL);
	if (ref != NULL && ref->surface == s) {
		IOLockUnlock(fLock);
		sweet_surface_put(s);
		*refOut = ref;
		*existing = true;
		return kIOReturnSuccess;
	}
	IOLockUnlock(fLock);

	ref = OSTypeAlloc(SweetSurfaceRef);
	if (ref == NULL || !ref->init()) {
		OSSafeReleaseNULL(ref);
		sweet_surface_put(s);
		return kIOReturnNoMemory;
	}
	s->retain();
	ref->surface = s;
	ref->count = 1;
	ref->data = s->memory->createMappingInTask(fTask, 0, kIOMapAnywhere | s->mapCache |
	    (s->readOnly ? kIOMapReadOnly : 0));
	ref->state = s->state->createMappingInTask(fTask, 0, kIOMapAnywhere | kIOMapReadOnly);
	if (ref->data == NULL || ref->state == NULL) {
		ref->release();
		return kIOReturnVMError;
	}
	IOLockLock(fLock);
	SweetSurfaceRef *raced = findRef(s->id, NULL);
	if (raced != NULL && raced->surface == s) {
		/* Another thread mapped it meanwhile: count there, drop ours. */
		raced->count++;
		IOLockUnlock(fLock);
		ref->release();
		*refOut = raced;
		return kIOReturnSuccess;
	}
	fRefs->setObject(ref);
	IOLockUnlock(fLock);
	ref->release();         /* fRefs holds it */
	*refOut = ref;
	return kIOReturnSuccess;
}

static void
put32(uint8_t *p, uint32_t off, uint32_t v)
{
	memcpy(p + off, &v, 4);
}

static void
put64(uint8_t *p, uint32_t off, uint64_t v)
{
	memcpy(p + off, &v, 8);
}

/* IOSurface.framework's lock result (copied to IOSurfaceClient + 0x68). */
static void
sweet_surface_fill_result(SweetSurface *s, SweetSurfaceRef *ref, uint8_t *out)
{
	bzero(out, SWEET_SURFACE_RESULT_SIZE);
	put64(out, 0x00, ref->data->getAddress() + s->wrapDelta);
	put64(out, 0x08, ref->state->getAddress());
	put64(out, 0x10, ref->state->getAddress() + SWEET_SURFACE_TIMESTAMPS);
	put32(out, 0x18, s->id);
	put32(out, 0x1c, s->allocSize);
	put32(out, 0x20, s->width);
	put32(out, 0x24, s->height);
	put32(out, 0x28, s->bytesPerRow);
	put32(out, 0x2c, s->offset);
	put32(out, 0x30, s->pixelFormat);
	put32(out, 0x34, s->allocSize);
	put32(out, 0x38, s->planeCount);
	memcpy(out + 0x40, &s->bytesPerElement, 2);
	out[0x42] = s->elementWidth;
	out[0x43] = s->elementHeight;
	put32(out, 0x44, s->cacheMode);
	put32(out, 0x50, s->parentID);
	put32(out, 0x54, 1);
	for (uint32_t i = 0; i < s->planeCount; i++) {
		uint8_t *p = out + 0x68 + i * 0x80;
		const struct sweet_surface_plane *pl = &s->planes[i];
		put32(p, 0x00, pl->width);
		put32(p, 0x04, pl->height);
		put32(p, 0x08, pl->bytesPerRow);
		put32(p, 0x0c, pl->offset);
		/*
		 * 0215: IOSurface.framework reads a plane's row bytes at +0x10 of its record, not +0x08
		 * (IOSurfaceClientGetBytesPerRowOfPlane: client + 0xd0 + 0x80 * i + 0x10; the record is this result
		 * block's +0x68, copied to the client's +0x68; research/iosurface/IOSurface). Every planar surface
		 * answered IOSurfaceGetBytesPerRowOfPlane = 0: PhotosPosterProvider's '420f' photo (606x1145, planes at
		 * 64 and 737344, rows 640) was read with the whole surface's 968, and whatever wrote its planes by the
		 * plane's row wrote with 0. Width +0, height +4, offset +0xc, size +0x14, bytes per element +0x18 and
		 * element width/height +0x1a/+0x1b were right. +0x08 is kept as it was (its meaning is not known here).
		 */
		put32(p, 0x10, pl->bytesPerRow);
		put32(p, 0x14, pl->size);
		memcpy(p + 0x18, &pl->bytesPerElement, 2);
		p[0x1a] = pl->elementWidth;
		p[0x1b] = pl->elementHeight;
	}
}

/*
 * iOS 26 (23F84 IOSurface.framework): the lock result is 0xc68 bytes (copied to IOSurfaceClient + 0x70), with
 * 64-bit sizes and 20 plane records of 0x98 from +0x88. Read off the 23F84 accessors (client offset - 0x70):
 * +0 pixels, +8 state page, +0x10 timestamps, +0x18 id, +0x20 alloc size (u64), +0x28 width, +0x30 height,
 * +0x38 bytes per row, +0x40 offset (u64 each; base address = pixels + offset), +0x48 pixel format, +0x58 plane
 * count, +0x60 bytes per element (u16), +0x62/+0x63 element width/height, +0x64 cache mode, +0x70 parent id,
 * +0x74 slice count. Plane: +0 width, +8 height, +0x18 offset, +0x20 bytes per row, +0x28 size (u64 each),
 * +0x30 bytes per element (u16), +0x32/+0x33 element width/height, +0x6c compressed flag (0). An existing
 * mapping still answers ~0 at +0 with the id at +0x18 (lookup checks cmn x, #1).
 */
#define SWEET_SURFACE_RESULT_SIZE_26    0xc68

static void
sweet_surface_fill_result26(SweetSurface *s, SweetSurfaceRef *ref, uint8_t *out)
{
	bzero(out, SWEET_SURFACE_RESULT_SIZE_26);
	put64(out, 0x00, ref->data->getAddress() + s->wrapDelta);
	put64(out, 0x08, ref->state->getAddress());
	put64(out, 0x10, ref->state->getAddress() + SWEET_SURFACE_TIMESTAMPS);
	put32(out, 0x18, s->id);
	put64(out, 0x20, s->allocSize);
	put64(out, 0x28, s->width);
	put64(out, 0x30, s->height);
	put64(out, 0x38, s->bytesPerRow);
	put64(out, 0x40, s->offset);
	put32(out, 0x48, s->pixelFormat);
	put32(out, 0x58, s->planeCount);
	memcpy(out + 0x60, &s->bytesPerElement, 2);
	out[0x62] = s->elementWidth;
	out[0x63] = s->elementHeight;
	put32(out, 0x64, s->cacheMode);
	put32(out, 0x70, s->parentID);
	put32(out, 0x74, 1);
	for (uint32_t i = 0; i < s->planeCount && i < 20; i++) {
		uint8_t *p = out + 0x88 + i * 0x98;
		const struct sweet_surface_plane *pl = &s->planes[i];
		put64(p, 0x00, pl->width);
		put64(p, 0x08, pl->height);
		put64(p, 0x18, pl->offset);
		put64(p, 0x20, pl->bytesPerRow);
		put64(p, 0x28, pl->size);
		memcpy(p + 0x30, &pl->bytesPerElement, 2);
		p[0x32] = pl->elementWidth;
		p[0x33] = pl->elementHeight;
	}
}

/* the caller's lock result buffer: iOS 26's (0xc68) or iOS 16's (0xa68) */
static bool
sweet_surface_result26(IOExternalMethodArguments *args)
{
	uint64_t room = args->structureOutputDescriptor != NULL ? args->structureOutputDescriptor->getLength() :
	    (args->structureOutput != NULL ? args->structureOutputSize : 0);
	return room >= SWEET_SURFACE_RESULT_SIZE_26;
}

static IOReturn
sweet_struct_out(IOExternalMethodArguments *args, const void *buf, uint32_t len)
{
	if (args->structureOutputDescriptor != NULL) {
		if (len > args->structureOutputDescriptor->getLength()) {
			return kIOReturnNoSpace;
		}
		args->structureOutputDescriptor->writeBytes(0, buf, len);
		args->structureOutputDescriptorSize = len;
		return kIOReturnSuccess;
	}
	if (args->structureOutput == NULL || len > args->structureOutputSize) {
		return kIOReturnNoSpace;
	}
	memcpy(args->structureOutput, buf, len);
	args->structureOutputSize = len;
	return kIOReturnSuccess;
}

/* Map s for this client and answer with its lock result. Takes s's user count. */
IOReturn
IOSurfaceRootUserClient::returnSurface(SweetSurface *s, IOExternalMethodArguments *args)
{
	SweetSurfaceRef *ref = NULL;
	bool existing = false;
	IOReturn ret = addRef(s, &ref, &existing);
	if (ret != kIOReturnSuccess) {
		return ret;
	}
	sweet_surf_watch(existing ? "map (already)" : "map", s, ref->data->getAddress());
	sweet_wk_log(existing ? "map (already)" : "map", s, kIOReturnSuccess);
	const bool v26 = sweet_surface_result26(args);
	const uint32_t rsize = v26 ? SWEET_SURFACE_RESULT_SIZE_26 : SWEET_SURFACE_RESULT_SIZE;
	uint8_t *out = (uint8_t *)IOMallocZeroData(rsize);
	if (out == NULL) {
		ret = kIOReturnNoMemory;
	} else {
		if (v26) {
			sweet_surface_fill_result26(s, ref, out);
		} else {
			sweet_surface_fill_result(s, ref, out);
		}
		if (existing) {
			put64(out, 0x00, ~0ULL);        /* "already yours": use the cached client */
		}
		ret = sweet_struct_out(args, out, rsize);
		IOFreeData(out, rsize);
	}
	if (ret != kIOReturnSuccess && !existing) {
		/* The caller never learns the id: undo this create/lookup. */
		trapRelease((void *)(uintptr_t)s->id, NULL, NULL, NULL, NULL, NULL);
	}
	return ret;
}

static IOMemoryDescriptor *sweet_wrap_range(task_t task, uint64_t at, uint64_t length, bool *readOnly);

IOReturn
IOSurfaceRootUserClient::create(IOExternalMethodArguments *args)
{
	const char *buf = (const char *)args->structureInput;
	uint32_t len = args->structureInputSize;
	char *copy = NULL;
	IOReturn ret;

	if (args->structureInputDescriptor != NULL) {
		len = (uint32_t)args->structureInputDescriptor->getLength();
		if (len == 0 || len > SWEET_SURFACE_MAX_PROPS) {
			return kIOReturnBadArgument;
		}
		copy = (char *)IOMallocData(len);
		if (copy == NULL) {
			return kIOReturnNoMemory;
		}
		args->structureInputDescriptor->readBytes(0, copy, len);
		buf = copy;
	}
	OSObject *obj = (buf != NULL && len > 0) ? OSUnserializeXML(buf, len) : NULL;
	if (copy != NULL) {
		IOFreeData(copy, len);
	}
	OSDictionary *props = OSDynamicCast(OSDictionary, obj);
	if (props == NULL) {
		OSSafeReleaseNULL(obj);
		IOLog("SWEET SURF: create: bad property dictionary (%u bytes)\n", len);
		return kIOReturnBadArgument;
	}

	SweetSurface *s = sweet_surface_alloc();
	if (s == NULL) {
		props->release();
		return kIOReturnNoMemory;
	}
	s->parentID = args->scalarInputCount > 0 ? (uint32_t)args->scalarInput[0] : 0;
	ret = sweet_surface_layout(s, props);
	/*
	 * 0129: "IOSurfaceAddress" asks for a surface around the caller's own memory.
	 * CoreAnimation's GL renderer makes one so for an image whose format has no IOSurface
	 * pixel format (CA::Render::Image::retain_iosurface: IOSurfaceCreate with the image's
	 * data address, then only a lock and an unlock): the home screen's app icons. This used
	 * to get fresh zeroed memory instead, and the icons were drawn from zeros (G4 runs
	 * gl8-gl12). The range is wired for the surface's life, as for selectors 6 and 7.
	 */
	OSNumber *address = OSDynamicCast(OSNumber, props->getObject("IOSurfaceAddress"));
	if (ret == kIOReturnSuccess && address != NULL && address->unsigned64BitValue() != 0) {
		uint64_t at = address->unsigned64BitValue();
		uint64_t need = sweet_dict_u32(props, "IOSurfaceAllocSize", 0);
		if (need == 0) {
			need = (uint64_t)s->offset + (uint64_t)s->bytesPerRow * sweet_div_up(s->height, s->elementHeight);
		}
		uint64_t first = trunc_page_64(at);
		bool readOnly = false;
		IOMemoryDescriptor *md = sweet_wrap_range(fTask, at, need, &readOnly);
		if (md != NULL) {
			s->memory = md;
			s->wrapped = true;
			s->readOnly = readOnly;
			s->wrapDelta = (uint32_t)(at - first);
			s->mapCache = kIOMapDefaultCache;
			sweet_surface_clean(s, 1);      /* the caller filled it before asking */
			if (!sweet_surface_publish(s)) {
				ret = kIOReturnNoResources;
			}
		} else {
			IOLog("SWEET SURF: create: IOSurfaceAddress %#llx: fresh memory instead\n", (unsigned long long)at);
			address = NULL;
		}
	} else {
		address = NULL;
	}
	if (ret == kIOReturnSuccess && address == NULL) {
		IOBufferMemoryDescriptor *mem = NULL;
		if ((uint64_t)OSAddAtomic64(s->allocSize, (volatile SInt64 *)&sweet_surface_wired) +
		    s->allocSize <= SWEET_SURFACE_WIRED_MAX) {
			mem = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
			    kIODirectionInOut | kIOMemoryKernelUserShared, s->allocSize, page_size);
		}
		if (mem == NULL) {
			OSAddAtomic64(-(SInt64)s->allocSize, (volatile SInt64 *)&sweet_surface_wired);
			OSIncrementAtomic64((volatile SInt64 *)&sweet_surface_refused);
			ret = kIOReturnNoMemory;
		} else {
			bzero(mem->getBytesNoCopy(), s->allocSize);
			s->memory = mem;
			s->mapCache = kIOMapDefaultCache;
			if (!sweet_surface_publish(s)) {
				ret = kIOReturnNoResources;
			}
		}
	}
	if (ret != kIOReturnSuccess || sweet_surface_creates_logged < 64) {
		char name[32];
		proc_selfname(name, sizeof(name));
		sweet_surface_creates_logged++;
		IOLog("SWEET SURF: %s create id %u %ux%u fmt 0x%x bpe %u bpr %u planes %u size %u keys %u -> 0x%x\n",
		    name, s->id, s->width, s->height, s->pixelFormat, s->bytesPerElement,
		    s->bytesPerRow, s->planeCount, s->allocSize, props->getCount(), ret);
	}
	char wkname[32];
	if (sweet_wk_proc(wkname, sizeof(wkname)) && sweet_wk_lines < 240) {
		OSArray *pl = OSDynamicCast(OSArray, props->getObject("IOSurfacePlaneInfo"));
		OSDictionary *p0 = pl != NULL ? OSDynamicCast(OSDictionary, pl->getObject(0)) : NULL;
		IOLog("SWEET SURF: wk %s asked fmt 0x%x %ux%u bpe %u bpr %u ew %u planes %u (0: bpe %u bpr %u %ux%u) -> bpe %u planes %u\n",
		    wkname, sweet_dict_u32(props, "IOSurfacePixelFormat", 0), sweet_dict_u32(props, "IOSurfaceWidth", 0),
		    sweet_dict_u32(props, "IOSurfaceHeight", 0), sweet_dict_u32(props, "IOSurfaceBytesPerElement", 0),
		    sweet_dict_u32(props, "IOSurfaceBytesPerRow", 0), sweet_dict_u32(props, "IOSurfaceElementWidth", 0),
		    pl != NULL ? pl->getCount() : 0, p0 != NULL ? sweet_dict_u32(p0, "IOSurfacePlaneBytesPerElement", 0) : 0,
		    p0 != NULL ? sweet_dict_u32(p0, "IOSurfacePlaneBytesPerRow", 0) : 0,
		    p0 != NULL ? sweet_dict_u32(p0, "IOSurfacePlaneWidth", 0) : 0,
		    p0 != NULL ? sweet_dict_u32(p0, "IOSurfacePlaneHeight", 0) : 0, s->bytesPerElement, s->planeCount);
	}
	sweet_wk_log("create", s, ret);
	props->release();
	if (ret != kIOReturnSuccess) {
		s->release();
		return ret;
	}
	ret = returnSurface(s, args);   /* takes the creator's user count */
	s->release();
	return ret;
}

/*
 * 0130: wire [at, at + length) of task for a wrapped surface. Image data CoreAnimation got from
 * a client is mapped read-only in backboardd, so wiring it for writing fails (gl13: every
 * IOSurfaceAddress create "not wired"); then it is wired for reading only and *readOnly says
 * so (the surface is mapped read-only everywhere).
 */
static IOMemoryDescriptor *
sweet_wrap_range(task_t task, uint64_t at, uint64_t length, bool *readOnly)
{
	uint64_t first = trunc_page_64(at);
	uint64_t size = round_page_64(at + length) - first;
	IOReturn err = kIOReturnNoMemory;
	for (int pass = 0; pass < 2; pass++) {
		IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(first, size,
		    pass == 0 ? kIODirectionInOut : kIODirectionOut, task);
		if (md == NULL) {
			continue;
		}
		err = md->prepare(pass == 0 ? kIODirectionInOut : kIODirectionOut);
		if (err == kIOReturnSuccess) {
			*readOnly = pass == 1;
			return md;
		}
		md->release();
	}
	IOLog("SWEET SURF: wrap %#llx (%llu bytes): not wired (%#x)\n", (unsigned long long)at,
	    (unsigned long long)length, err);
	return NULL;
}

/*
 * IOSurfaceWrapClientImage (6, struct in of 0x20 bytes: +0 address, +8 width,
 * +0xc height, +0x10 pixel format, +0x14 bytes per element, +0x18 bytes per
 * row; layout read off iOS 16.7.16's IOSurfaceClientWrapClientImage) and
 * IOSurfaceWrapClientMemory (7: scalars address, size): a surface made of the
 * caller's own memory. CoreAnimation's GL renderer wraps images so, app icons
 * among them (G4 run gl4: icons missing while 0123 refused these calls). The
 * range stays prepared (wired) for as long as the surface lives; every task
 * maps it as usual. From topaz (MakrSas/ios-topaz) 0132, APSL 2.0.
 */
IOReturn
IOSurfaceRootUserClient::wrapClient(uint32_t selector, IOExternalMethodArguments *args)
{
	uint64_t address, size;
	uint32_t width, height, format = 0, bpe, bpr;

	if (selector == kSweetSurfaceWrapClientImage) {
		const uint8_t *in = (const uint8_t *)args->structureInput;
		if (in == NULL || args->structureInputSize < 0x1c) {
			return kIOReturnBadArgument;
		}
		memcpy(&address, in, 8);
		memcpy(&width, in + 0x08, 4);
		memcpy(&height, in + 0x0c, 4);
		memcpy(&format, in + 0x10, 4);
		memcpy(&bpe, in + 0x14, 4);
		memcpy(&bpr, in + 0x18, 4);
		if (width == 0 || height == 0 || bpe == 0 || bpe > 16 || bpr < (uint64_t)width * bpe) {
			return kIOReturnBadArgument;
		}
		size = (uint64_t)bpr * height;
	} else {
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		address = args->scalarInput[0];
		size = args->scalarInput[1];
		width = (uint32_t)size;
		height = 1;
		bpe = 1;
		bpr = (uint32_t)size;
	}
	if (address == 0 || size == 0 || size > (256ull << 20)) {
		return kIOReturnBadArgument;
	}
	uint64_t first = trunc_page_64(address);
	bool readOnly = false;
	IOMemoryDescriptor *md = sweet_wrap_range(fTask, address, size, &readOnly);
	if (md == NULL) {
		return kIOReturnVMError;
	}
	SweetSurface *s = sweet_surface_alloc();
	if (s == NULL) {
		md->complete();
		md->release();
		return kIOReturnNoMemory;
	}
	s->memory = md;
	s->wrapped = true;
	s->readOnly = readOnly;
	s->wrapDelta = (uint32_t)(address - first);
	s->mapCache = kIOMapDefaultCache;
	sweet_surface_clean(s, 1);              /* the caller filled it before asking */
	s->width = width;
	s->height = height;
	s->pixelFormat = format;
	s->bytesPerElement = (uint16_t)bpe;
	s->elementWidth = 1;
	s->elementHeight = 1;
	s->bytesPerRow = bpr;
	s->allocSize = (uint32_t)size;
	s->planeCount = 0;
	if (!sweet_surface_publish(s)) {
		s->release();
		return kIOReturnNoResources;
	}
	static uint32_t logged;
	if (logged < 8) {
		logged++;
		IOLog("SWEET SURF: wrap %s id %u %ux%u fmt 0x%x bpe %u bpr %u size %llu at +0x%x\n",
		    selector == kSweetSurfaceWrapClientImage ? "image" : "memory", s->id, width, height,
		    format, bpe, bpr, size, s->wrapDelta);
	}
	IOReturn ret = returnSurface(s, args);  /* takes the creator's user count */
	s->release();
	return ret;
}

IOReturn
IOSurfaceRootUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	uint64_t arg0 = args->scalarInputCount > 0 ? args->scalarInput[0] : 0;

	switch (selector) {
	case kSweetSurfaceLimits: {
		uint8_t limits[0x18] = { 0 };
		put32(limits, 0x0, SWEET_SURFACE_ROW_ALIGN - 1);
		put32(limits, 0x4, SWEET_SURFACE_ROW_ALIGN - 1);
		/*
		 * 0214: the maxima. IOSurface.framework (__iosConnectInitalize, research/iosurface/) keeps this block as
		 * _ioSurfaceLimits and IOSurfaceGetPropertyMaximum answers BytesPerRow (+0x08), Width (+0x0c) and Height
		 * (+0x10) from it as-is (their Plane* keys too). They were 0, so every size was over the maximum:
		 * BaseBoard's +[IOSurface bs_IOSurfaceWithWidth:height:options:] returns nil when width or height exceeds
		 * it, and PosterBoard snapshotted the wallpaper over no surface (black lock and home screens, every
		 * poster). The values are what create() already enforces: SWEET_SURFACE_MAX_DIM a side, and the widest
		 * row of that many 16-byte texels (an allocation over SWEET_SURFACE_MAX_ALLOC is still refused there).
		 */
		put32(limits, 0x8, SWEET_SURFACE_MAX_DIM * 16);
		put32(limits, 0xc, SWEET_SURFACE_MAX_DIM);
		put32(limits, 0x10, SWEET_SURFACE_MAX_DIM);
		limits[0x16] = 1;
		sweet_surf_log_once("sel", selector);
		if (args->structureOutput != NULL && args->structureOutputDescriptor == NULL &&
		    args->structureOutputSize >= 0x28) {
			/*
			 * iOS 26 (23F84 __iosConnectInitialize): 0x28 bytes, ABI version u16 at +0x22 must be 1 (else
			 * "IOSurface.framework versus IOSurface.kext version mismatch", the connection is closed and every
			 * IOSurface creation fails: CAIOSurfaceCreate 53k times, CoreAnimation swaps with no layers).
			 * +0/+4 alignment masks (u32), +8/+0x10/+0x18 bytes-per-row/width/height maxima (u64),
			 * +0x20 detach/indexed-timestamp support (u8, 0).
			 */
			uint8_t l26[0x28] = { 0 };
			put32(l26, 0x0, SWEET_SURFACE_ROW_ALIGN - 1);
			put32(l26, 0x4, SWEET_SURFACE_ROW_ALIGN - 1);
			put64(l26, 0x8, (uint64_t)SWEET_SURFACE_MAX_DIM * 16);
			put64(l26, 0x10, SWEET_SURFACE_MAX_DIM);
			put64(l26, 0x18, SWEET_SURFACE_MAX_DIM);
			l26[0x22] = 1;
			return sweet_struct_out(args, l26, sizeof(l26));
		}
		return sweet_struct_out(args, limits, sizeof(limits));
	}
	case kSweetSurfaceCreate:
		return create(args);
	case kSweetSurfaceWrapClientImage:
	case kSweetSurfaceWrapClientMemory:
		sweet_surf_log_once("sel", selector);
		return wrapClient(selector, args);
	case kSweetSurfaceLookup: {
		SweetSurface *s = sweet_surface_copy((uint32_t)arg0);
		IOReturn ret = kIOReturnNotFound;
		if (s != NULL) {
			ret = sweet_surface_get(s) ? returnSurface(s, args) : kIOReturnNotFound;
			s->release();
		}
		sweet_surf_log_once("sel", selector);
		return ret;
	}
	case kSweetSurfaceLookupFromPort: {
		OSObject *obj = NULL;
		IOReturn ret = IOUserClient::copyObjectForPortNameInTask(fTask, (mach_port_name_t)arg0, &obj);
		SweetSurface *s = OSDynamicCast(SweetSurface, obj);
		if (ret == kIOReturnSuccess) {
			ret = (s != NULL && sweet_surface_get(s)) ? returnSurface(s, args) : kIOReturnBadArgument;
		}
		OSSafeReleaseNULL(obj);
		sweet_surf_log_once("sel", selector);
		return ret;
	}
	case kSweetSurfaceCreatePort: {
		SweetSurface *s = sweet_surface_copy((uint32_t)arg0);
		if (s == NULL || args->scalarOutputCount < 1) {
			OSSafeReleaseNULL(s);
			return kIOReturnNotFound;
		}
		args->scalarOutput[0] = sweet_surface_port_in_task(s, fTask);
		args->scalarOutputCount = 1;
		sweet_surf_watch("port", s, args->scalarOutput[0]);
		s->release();
		sweet_surf_log_once("sel", selector);
		return kIOReturnSuccess;
	}
	case kSweetSurfaceSetValues: {
		const uint8_t *in = (const uint8_t *)args->structureInput;
		uint64_t mask;
		uint32_t id;
		sweet_surf_log_once("sel", selector);
		if (in == NULL || args->structureInputSize != SWEET_SURFACE_VALUES_MSG) {
			return kIOReturnSuccess;        /* another system's layout: ignored, as before */
		}
		memcpy(&mask, in + SWEET_SURFACE_VALUES_MASK, sizeof(mask));
		memcpy(&id, in + SWEET_SURFACE_VALUES_ID, sizeof(id));
		if (mask & SWEET_SURFACE_VALUE_ALPHA_BIT) {
			(void)setAlphaMode(id, in[SWEET_SURFACE_VALUE_ALPHA]);
		}
		return kIOReturnSuccess;
	}
	default:
		/*
		 * A call that answers with a lock result (wrap client image 6 and
		 * memory 7) must not succeed with zeroes: IOSurface.framework builds
		 * a client from it with no shared state page, and CoreAnimation's
		 * GL renderer then reads the EDR factor there
		 * (IOSurfaceClientGetBulkAttachments, client+0x70 = 0): backboardd
		 * crashed at 0x30, 108 times (G4 run gl2). Refused, the framework
		 * returns NULL and CoreAnimation takes its other path. From topaz
		 * (MakrSas/ios-topaz) 0131, same SweetSurface lineage, APSL 2.0.
		 */
		if ((args->structureOutputDescriptor != NULL &&
		    args->structureOutputDescriptor->getLength() >= SWEET_SURFACE_RESULT_SIZE) ||
		    (args->structureOutput != NULL && args->structureOutputSize >= SWEET_SURFACE_RESULT_SIZE)) {
			sweet_surf_log_once("sel (refused: lock result)", selector);
			return kIOReturnUnsupported;
		}
		/* Values, notifications, ownership, timestamps...: accept and ignore. */
		for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
			args->scalarOutput[i] = 0;
		}
		if (args->structureOutput != NULL) {
			bzero(args->structureOutput, args->structureOutputSize);
		}
		sweet_surf_log_once("sel", selector);
		return kIOReturnSuccess;
	}
}

IOReturn
IOSurfaceRootUserClient::useCount(uint32_t id, uint32_t category, int32_t delta)
{
	if (category > 1) {
		return kIOReturnBadArgument;
	}
	IOLockLock(fLock);
	SweetSurfaceRef *ref = findRef(id, NULL);
	if (ref == NULL || (delta < 0 && ref->use[category] == 0)) {
		IOLockUnlock(fLock);
		sweet_surf_log_once(delta > 0 ? "use+ (no surface)" : "use- (none held)", (delta > 0 ? 40 : 42) + category);
		return ref == NULL ? kIOReturnNotFound : kIOReturnSuccess;
	}
	ref->use[category] += delta;
	sweet_surface_use_add(ref->surface, category, delta);
	IOLockUnlock(fLock);
	return kIOReturnSuccess;
}

/* Only for a surface this task has: the value is seen by every task that maps it. */
IOReturn
IOSurfaceRootUserClient::setAlphaMode(uint32_t id, uint8_t mode)
{
	IOLockLock(fLock);
	SweetSurfaceRef *ref = findRef(id, NULL);
	if (ref != NULL) {
		*((volatile uint8_t *)ref->surface->state->getBytesNoCopy() + SWEET_SURFACE_STATE_VALUES + SWEET_SURFACE_VALUE_ALPHA) = mode;
	}
	IOLockUnlock(fLock);
	return ref != NULL ? kIOReturnSuccess : kIOReturnNotFound;
}

/* trap 9: IOSurfaceRemoveBulkAttachments (id, mask) */
IOReturn
IOSurfaceRootUserClient::trapRemoveValues(void *id, void *mask, void *, void *, void *, void *)
{
	if ((uint64_t)(uintptr_t)mask & SWEET_SURFACE_VALUE_ALPHA_BIT) {
		return setAlphaMode((uint32_t)(uintptr_t)id, 0);
	}
	return kIOReturnSuccess;
}

/* trap 0: IOSurfaceIncrementUseCount(ForCategory), trap 1: Decrement (id, category) */
IOReturn
IOSurfaceRootUserClient::trapUseCount(void *id, void *category, void *, void *, void *, void *)
{
	return useCount((uint32_t)(uintptr_t)id, (uint32_t)(uintptr_t)category, 1);
}

IOReturn
IOSurfaceRootUserClient::trapUseDecrement(void *id, void *category, void *, void *, void *, void *)
{
	return useCount((uint32_t)(uintptr_t)id, (uint32_t)(uintptr_t)category, -1);
}

/*
 * 2026-11-17 GPU corruption (photos: icons and widgets with 16-pixel horizontal dashes, trails of an app card): CPU
 * cache lines that never reached memory. Surfaces are mapped cacheable (mapCache kIOMapDefaultCache) and the
 * GPU imports them without the CPU's caches (SweetAccelerator: "imports pin the client's own pages, whose CPU
 * caches the client maintains itself"), but the iOS 27 NativeAdrenoMetal frontend does no maintenance (its
 * kSurfaceFlush is false: on iPadOS 27 sys_dcache_flush is only a barrier, and UniXNU's own kernel maintains imports
 * at every submit). So the GPU sampled what DRAM held under the writer's dirty lines: one stale 64-byte line (16
 * BGRA pixels) here and there. The IOSurface protocol gives the moment: CPU access is bracketed by lock / unlock,
 * both traps here. A writing unlock (and a wrap of memory the caller already filled: CoreAnimation's icon images)
 * cleans the surface to memory; with bit 1 of the boot-arg a lock also cleans and invalidates first, so a CPU reader
 * gets what the GPU wrote. Write-combined surfaces hold no line and are skipped.
 * Boot-arg sweetsurfclean: 1 (default) unlock + wrap, 3 lock as well, 0 off.
 */
static uint32_t sweet_surf_clean_mode = 1, sweet_surf_clean_read;
static uint64_t sweet_surf_clean_n, sweet_surf_clean_bytes, sweet_surf_clean_ns, sweet_surf_clean_last;

static void
sweet_surface_clean(SweetSurface *s, unsigned why)      /* why: 1 unlock/wrap, 2 lock */
{
	if (!sweet_surf_clean_read) {
		uint32_t v;
		if (PE_parse_boot_argn("sweetsurfclean", &v, sizeof(v))) {
			sweet_surf_clean_mode = v;
		}
		sweet_surf_clean_read = 1;
	}
	if (!(sweet_surf_clean_mode & why) || s == NULL || s->memory == NULL || s->mapCache == kIOMapWriteCombineCache) {
		return;
	}
	uint64_t t0 = mach_absolute_time(), len = s->memory->getLength();
	s->memory->performOperation(kIOMemoryIncoherentIOFlush, 0, len);
	uint64_t ns, total;
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	OSAddAtomic64(1, (volatile SInt64 *)&sweet_surf_clean_n);
	OSAddAtomic64((SInt64)len, (volatile SInt64 *)&sweet_surf_clean_bytes);
	total = (uint64_t)OSAddAtomic64((SInt64)ns, (volatile SInt64 *)&sweet_surf_clean_ns) + ns;
	/* one line a minute: how much the CPU-cache cleaning costs */
	uint64_t now = mach_absolute_time(), last = sweet_surf_clean_last, gap;
	absolutetime_to_nanoseconds(now - last, &gap);
	if (gap >= 60ull * NSEC_PER_SEC && OSCompareAndSwap64(last, now, (volatile UInt64 *)&sweet_surf_clean_last) && last != 0) {
		IOLog("SWEET SURF: cache clean (mode %u): %llu surfaces, %llu MB, %llu ms in the last minute\n", sweet_surf_clean_mode,
		    sweet_surf_clean_n, sweet_surf_clean_bytes >> 20, total / NSEC_PER_MSEC);
		sweet_surf_clean_n = sweet_surf_clean_bytes = sweet_surf_clean_ns = 0;
	} else if (last == 0) {
		(void)OSCompareAndSwap64(0, now, (volatile UInt64 *)&sweet_surf_clean_last);
	}
}

static IOReturn
sweet_surface_seed_out(SweetSurface *s, void *seedOut, bool bump)
{
	uint32_t seed = bump ? OSIncrementAtomic((volatile SInt32 *)sweet_surface_seed(s)) + 1 :
	    *sweet_surface_seed(s);
	if (seedOut != NULL && copyout(&seed, (user_addr_t)seedOut, sizeof(seed)) != 0) {
		return kIOReturnBadArgument;
	}
	return kIOReturnSuccess;
}

/* Retained surface this client created or looked up, or NULL. */
static SweetSurface *
sweet_surface_held(IOLock *lock, OSArray *refs, uint32_t id)
{
	SweetSurface *s = NULL;
	IOLockLock(lock);
	for (unsigned int i = 0; i < refs->getCount(); i++) {
		SweetSurfaceRef *ref = (SweetSurfaceRef *)refs->getObject(i);
		if (ref->surface->id == id) {
			s = ref->surface;
			s->retain();
			break;
		}
	}
	IOLockUnlock(lock);
	return s;
}

IOReturn
IOSurfaceRootUserClient::trapLock(void *id, void *options, void *seedOut,
    void *, void *, void *)
{
	SweetSurface *s = sweet_surface_held(fLock, fRefs, (uint32_t)(uintptr_t)id);
	if (s == NULL) {
		return kIOReturnNotFound;
	}
	sweet_surface_clean(s, 2);
	IOReturn ret = sweet_surface_seed_out(s, seedOut, false);
	sweet_surf_watch("lock", s, (uintptr_t)options);
	s->release();
	return ret;
}

IOReturn
IOSurfaceRootUserClient::trapUnlock(void *id, void *options, void *seedOut,
    void *, void *, void *)
{
	SweetSurface *s = sweet_surface_held(fLock, fRefs, (uint32_t)(uintptr_t)id);
	if (s == NULL) {
		return kIOReturnNotFound;
	}
	if (!((uintptr_t)options & kIOSurfaceLockReadOnly)) {
		sweet_surface_clean(s, 1);
	}
	IOReturn ret = sweet_surface_seed_out(s, seedOut,
	    !((uintptr_t)options & kIOSurfaceLockReadOnly));
	sweet_surf_watch("unlock", s, (uintptr_t)options);
	sweet_wk_log("unlock", s, kIOReturnSuccess);
	s->release();
	return ret;
}

IOReturn
IOSurfaceRootUserClient::trapRelease(void *id, void *, void *, void *, void *, void *)
{
	unsigned int index;
	IOLockLock(fLock);
	SweetSurfaceRef *ref = findRef((uint32_t)(uintptr_t)id, &index);
	if (ref != NULL && --ref->count == 0) {
		fRefs->removeObject(index);     /* unmaps and drops the user count */
	}
	IOLockUnlock(fLock);
	return ref != NULL ? kIOReturnSuccess : kIOReturnNotFound;
}

static IOExternalTrap sweet_surface_traps[] = {
	[kSweetSurfaceTrapIncrementUse]  = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapUseCount },
	[kSweetSurfaceTrapDecrementUse]  = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapUseDecrement },
	[kSweetSurfaceTrapLock]          = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapLock },
	[kSweetSurfaceTrapUnlock]        = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapUnlock },
	[kSweetSurfaceTrapRelease]       = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapRelease },
	[kSweetSurfaceTrapReleaseFailed] = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapRelease },
};

IOExternalTrap *
IOSurfaceRootUserClient::getTargetAndTrapForIndex(IOService **targetP, UInt32 index)
{
	if (index == kSweetSurfaceTrapRemoveValues) {
		static IOExternalTrap remove = { NULL, (IOTrap) & IOSurfaceRootUserClient::trapRemoveValues };
		*targetP = this;
		return &remove;
	}
	if (index >= sizeof(sweet_surface_traps) / sizeof(sweet_surface_traps[0])) {
		sweet_surf_log_once("trap", index);
		return NULL;
	}
	sweet_surf_log_once("trap", index);
	*targetP = this;
	return &sweet_surface_traps[index];
}
#endif /* SWEET */

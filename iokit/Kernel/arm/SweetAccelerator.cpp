/*
 * 0144: the GPU user client Turnip's darwin backend speaks (userland/turnip: Mesa + UniXNU's
 * turnip-darwin-kmd.patch, tu_knl_darwin.cc), for Metal through metal2vulkan (userland/metal2,
 * SweetMetal2.bundle). The NativeAdreno ABI v1 (SweetGPUABI.h): struct methods, selector = method,
 * or tunnelled as {'NTNL', method, payload} through any selector.
 *
 * Adapted from ios-flame (NWylynko/ios-flame, MIT) xnu/patches 0096/0115/0116/0117/0122
 * (iokit/Kernel/arm/SweetAccelerator.cpp, v2 part), on the Pixel 4's same Adreno 640; here on
 * guacamole's GPU core (bsd/dev/sweet_gpu.c: sweet_gpu_* of 0144 over redwood_gpu_*). ios-flame's
 * v1 (template SweetMetal) is not carried.
 *
 * The client picks GPU addresses inside its own window (sweet_gpu_window_alloc). Buffers come from
 * the GPU pool (RAM XNU does not manage), write-combined for the CPU, non-cacheable for the GPU;
 * imports pin the client's own pages (IOSurfaces), whose CPU caches the client maintains itself.
 * Submits take up to 16 IBs (msm's a6xx_submit wrapping).
 *
 * Metal finds the GPU through IOAcceleratorES (SweetFramebuffer.cpp publishes it): with boot-arg
 * sweetmtl=2 it carries MetalPluginName SweetMetal2 / MetalPluginClassName SweetMTL2Device and
 * this user client, and Metal loads /System/Library/Extensions/SweetMetal2.bundle.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>     /* 2026-12-11: unified GPU memory fallback */
#include <pexpert/pexpert.h>
#include "SweetGPUABI.h"
#include "SweetSurface.h"     /* relish107: sweet_surface_gpu_wait */
#include <sys/sysctl.h>     /* 2026-12-07: kern.sweet_gpu_surfgen */

extern "C" {
void proc_selfname(char *buf, int size);
bool redwood_gpu_ready(void);
int sweet_gpu_window_alloc(uint64_t bytes, uint64_t *base);
void sweet_gpu_window_free(uint64_t base, uint64_t bytes);
int sweet_gpu_map_at(uint64_t iova, const uint64_t *pages, uint32_t npages);
void sweet_gpu_unmap_at(uint64_t iova, uint64_t bytes);
uint32_t sweet_gpu_submit_v2(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy);
int sweet_gpu_wait_fence_ns(uint32_t fence, uint64_t timeout_ns);
uint64_t sweet_gpu_timestamp(void);
int sweet_gpu_pool_alloc(uint64_t bytes, uint64_t *pa);
uint64_t sweet_gpu_pool_avail(void);
void sweet_gpu_pool_free(uint64_t pa, uint64_t bytes);
int proc_selfpid(void);
uint32_t sweet_mtl_pid_submits(int pid, uint32_t *last_fence);
uint32_t redwood_gpu_last(void);
uint32_t sweet_gpu_done_fence(void);            /* 0175, sweet_gpu.c */
}

/*
 * 0169: the last GPU job each process queued, and how many it has queued. The display (SweetFramebuffer.cpp)
 * reads it for the process that swaps (backboardd): which fence a frame's drawing ends at, and whether that
 * drawing reached the ring before the swap. A small table; a pid not in it reads as no submits.
 */
#define SWEET_MTL_PIDS  16
static struct {
	int pid;
	uint32_t fence, submits;
} sweet_mtl_pid[SWEET_MTL_PIDS];
static unsigned sweet_mtl_pid_next;

static void
sweet_mtl_note_submit(int pid, uint32_t fence)
{
	unsigned i;
	for (i = 0; i < SWEET_MTL_PIDS; i++) {
		if (sweet_mtl_pid[i].pid == pid) {
			break;
		}
	}
	if (i == SWEET_MTL_PIDS) {
		/* a new process: take the oldest slot (two first submits at once may both land: harmless counts) */
		i = __atomic_fetch_add(&sweet_mtl_pid_next, 1, __ATOMIC_RELAXED) % SWEET_MTL_PIDS;
		__atomic_store_n(&sweet_mtl_pid[i].submits, 0, __ATOMIC_RELAXED);
		__atomic_store_n(&sweet_mtl_pid[i].pid, pid, __ATOMIC_RELEASE);
	}
	__atomic_store_n(&sweet_mtl_pid[i].fence, fence, __ATOMIC_RELEASE);
	__atomic_add_fetch(&sweet_mtl_pid[i].submits, 1, __ATOMIC_RELEASE);
}

uint32_t
sweet_mtl_pid_submits(int pid, uint32_t *last_fence)
{
	for (unsigned i = 0; i < SWEET_MTL_PIDS; i++) {
		if (__atomic_load_n(&sweet_mtl_pid[i].pid, __ATOMIC_ACQUIRE) == pid) {
			*last_fence = __atomic_load_n(&sweet_mtl_pid[i].fence, __ATOMIC_ACQUIRE);
			return __atomic_load_n(&sweet_mtl_pid[i].submits, __ATOMIC_ACQUIRE);
		}
	}
	*last_fence = 0;
	return 0;
}

#define SWEET_V2_OPEN_TYPE      0x4147  /* the darwin backend's default ('AG', as the AGX plugin's) */
#define SWEET_V2_OPEN_DIRECT    2
#define SWEET_V2_TUNNEL         0x4e544e4cu     /* 'NTNL' */

/*
 * 2026-12-07 surface write generations (UniXNU Adreno740 NativeAdrenoSubmit SurfaceGenTable, M4.8 3D-4, ported): the
 * render server keeps tiled copies of the surfaces it samples (metal2vulkan "Over" images, uploaded only when the
 * surface changed) instead of sampling linear surfaces, which cost the home screen ~1.5 ms a frame on this Adreno
 * (outputs/frames.trace). A GPU write into a surface by another process does not change its IOSurface seed, so the
 * kernel counts them: Turnip sends a submit manifest (method 19: the submit record, then up to 40 {handle, pages,
 * read/write, cpu tag} accesses); each written import bumps the generation of its pages (keyed by its first, middle
 * and last physical page and its length, the same in every process that imports the surface); method 20 reads it as
 * (epoch << 32) | generation. Whatever cannot be accounted for (a manifest that is not complete, a plain submit, a
 * table slot reused) moves the epoch, which changes every generation: a copy is uploaded again rather than kept stale.
 * Offered to Turnip (query flags 8 | 16) only with sysctl kern.sweet_gpu_surfgen=1, read when a process opens the GPU.
 */
enum { SweetMethodSubmitManifest = 19, SweetMethodGetSurfaceGen = 20 };
/*
 * relish109: frames promised. The render server's command buffers are put together on a thread of the driver's, and CoreAnimation
 * waited for that before every swap: up to a third of its render thread's time in short late frames (hitch 1229-023648). Now the driver
 * promises the frame instead (method 21: the surface it draws; answered with a ticket when that surface is one the display shows, 0:
 * wait as before; bit 63 set: only asked, 1 or 0, no promise) and says when its work has reached the ring (22). A swap that comes in between is held by the display
 * (SweetFramebuffer.cpp) until then: shown without that, the screen flickered (relish-gpu 349).
 */
enum { SweetMethodFramePromise = 21, SweetMethodFrameKept = 22 };
extern "C" {
bool sweet_fb_frame_surface(uint32_t id);       /* SweetFramebuffer.cpp: swapped lately? */
void sweet_fb_frame_kept(void);
uint32_t sweet_frame_open(int pid);             /* the newest ticket promised and not kept; 0: none */
bool sweet_frame_is_kept(uint32_t ticket);
}
static int sweet_frame_pid;
static uint32_t sweet_frame_promised, sweet_frame_kept;

uint32_t
sweet_frame_open(int pid)
{
	if (__atomic_load_n(&sweet_frame_pid, __ATOMIC_ACQUIRE) != pid) {
		return 0;
	}
	const uint32_t p = __atomic_load_n(&sweet_frame_promised, __ATOMIC_ACQUIRE);
	return (int32_t)(p - __atomic_load_n(&sweet_frame_kept, __ATOMIC_ACQUIRE)) > 0 ? p : 0;
}

bool
sweet_frame_is_kept(uint32_t ticket)
{
	return (int32_t)(ticket - __atomic_load_n(&sweet_frame_kept, __ATOMIC_ACQUIRE)) <= 0;
}
enum { SweetParamsSubmitManifest = 8, SweetParamsSubmitManifestSeed = 16 };
struct SweetAbiSubmitAccess {
	uint64_t handle;
	uint32_t offset_pages;
	uint32_t pages_and_flags;       /* [29:0] pages, bit 30 read, bit 31 write */
	uint64_t cpu_tag;
};
struct SweetAbiManifestTail {
	uint32_t manifest_flags;        /* bit0 has, bit1 complete, bit2 cpu tags, [15:8] reasons */
	uint32_t access_count;          /* up to 40 */
	uint64_t manifest_seq;
	SweetAbiSubmitAccess accesses[40];
};
#define SWEET_SUBMIT2_BYTES     (__builtin_offsetof(NativeAdrenoAbiSubmit, buffers) + 128 * sizeof(NativeAdrenoAbiSubmitBuffer))
#define SWEET_MANIFEST_BYTES    (SWEET_SUBMIT2_BYTES + sizeof(SweetAbiManifestTail))
static_assert(sizeof(SweetAbiSubmitAccess) == 24, "manifest access layout");
static_assert(SWEET_SUBMIT2_BYTES + sizeof(SweetAbiManifestTail) == 4080, "submit manifest layout");
#define SWEET_SG_SLOTS          256
static struct SweetSurfaceGen {
	uint64_t pa[3], bytes;
	uint32_t gen, lru;
} sweet_sg[SWEET_SG_SLOTS];
static uint32_t sweet_sg_epoch = 1, sweet_sg_lru;
static IOSimpleLock *sweet_sg_lock;
static int sweet_gpu_surfgen;           /* sysctl kern.sweet_gpu_surfgen */
static uint64_t sweet_sg_stats[8];      /* manifests, complete, plain submits, writes, epoch moves, queries, hits, slot reuses */

static IOSimpleLock *
sweet_sg_lock_get(void)
{
	if (sweet_sg_lock == NULL) {
		IOSimpleLock *l = IOSimpleLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, l, (void * volatile *)&sweet_sg_lock)) {
			IOSimpleLockFree(l);
		}
	}
	return sweet_sg_lock;
}

static void
sweet_sg_move_epoch_locked(void)
{
	if (++sweet_sg_epoch == 0) {
		sweet_sg_epoch = 1;
	}
	sweet_sg_stats[4]++;
}

static void
sweet_sg_move_epoch(void)
{
	IOSimpleLock *l = sweet_sg_lock_get();
	IOSimpleLockLock(l);
	sweet_sg_move_epoch_locked();
	IOSimpleLockUnlock(l);
}

static void
sweet_sg_write(const uint64_t pa[3], uint64_t bytes)
{
	IOSimpleLock *l = sweet_sg_lock_get();
	IOSimpleLockLock(l);
	sweet_sg_stats[3]++;
	unsigned free_slot = SWEET_SG_SLOTS, oldest = 0;
	uint32_t oldest_lru = 0xffffffffu;
	for (unsigned i = 0; i < SWEET_SG_SLOTS; i++) {
		struct SweetSurfaceGen *e = &sweet_sg[i];
		if (e->gen != 0 && e->pa[0] == pa[0] && e->pa[1] == pa[1] && e->pa[2] == pa[2] && e->bytes == bytes) {
			if (++e->gen == 0) {
				e->gen = 1;
				sweet_sg_move_epoch_locked();
			}
			e->lru = ++sweet_sg_lru;
			IOSimpleLockUnlock(l);
			return;
		}
		if (e->gen == 0) {
			if (free_slot == SWEET_SG_SLOTS) {
				free_slot = i;
			}
		} else if (e->lru < oldest_lru) {
			oldest_lru = e->lru;
			oldest = i;
		}
	}
	if (free_slot == SWEET_SG_SLOTS) {
		free_slot = oldest;             /* the forgotten surface's next query must not match an old value */
		sweet_sg_move_epoch_locked();
		sweet_sg_stats[7]++;
	}
	struct SweetSurfaceGen *n = &sweet_sg[free_slot];
	n->pa[0] = pa[0];
	n->pa[1] = pa[1];
	n->pa[2] = pa[2];
	n->bytes = bytes;
	n->gen = 1;
	n->lru = ++sweet_sg_lru;
	IOSimpleLockUnlock(l);
}

static uint64_t
sweet_sg_query(const uint64_t pa[3], uint64_t bytes)
{
	IOSimpleLock *l = sweet_sg_lock_get();
	IOSimpleLockLock(l);
	sweet_sg_stats[5]++;
	uint64_t gen = (uint64_t)sweet_sg_epoch << 32;
	for (unsigned i = 0; i < SWEET_SG_SLOTS; i++) {
		const struct SweetSurfaceGen *e = &sweet_sg[i];
		if (e->gen != 0 && e->pa[0] == pa[0] && e->pa[1] == pa[1] && e->pa[2] == pa[2] && e->bytes == bytes) {
			gen |= e->gen;
			sweet_sg_stats[6]++;
			break;
		}
	}
	IOSimpleLockUnlock(l);
	return gen;
}

static int
sysctl_sweet_sg_stats SYSCTL_HANDLER_ARGS
{
	char buf[256];
	int n = snprintf(buf, sizeof(buf), "surfgen %d epoch %u | manifests %llu complete %llu | plain submits %llu | "
	    "surface writes %llu | epoch moves %llu (slot reuses %llu) | queries %llu matched %llu", sweet_gpu_surfgen,
	    sweet_sg_epoch, sweet_sg_stats[0], sweet_sg_stats[1], sweet_sg_stats[2], sweet_sg_stats[3], sweet_sg_stats[4],
	    sweet_sg_stats[7], sweet_sg_stats[5], sweet_sg_stats[6]);
	return SYSCTL_OUT(req, buf, (size_t)n + 1);
}
/*
 * hotdogg 2026-12-07: the GPU pool a process other than backboardd/SpringBoard may hold, in MB (was a fixed 256 MB: ANGLE games
 * such as Balatro need more and crashed in Turnip when BoAlloc was refused at 255 MB). The compositor's own reserve
 * (sweetgpureserve, 256 MB) is still kept out of reach. 0 = no cap.
 */
static int sweet_gpu_cap_mb = 1024;
/*
 * 2026-12-11 unified GPU memory, step 1 (default off: boot-arg sweetgpuum=1 or kern.sweet_gpu_um=1).
 * When the carved pool has no run long enough, a buffer object comes from ordinary XNU pages instead: an
 * IOBufferMemoryDescriptor (wired, any 4K pages; BoMap already maps a descriptor segment by segment, as it does for
 * imports). The pages' cacheable physmap alias is zeroed, then cleaned and invalidated to PoC and never touched again;
 * the client still maps them write-combined (clientMemoryForType), the GPU non-cacheable, like pool memory.
 * Per-process caps (sweetgpucap) still apply. kern.sweet_gpu_um_bytes: XNU bytes held by GPU buffers now.
 * Step 2 (2026-12-11): sweetgpuum=2 takes XNU pages first and the pool only when that fails (build.sh -gpuum, with the
 * pool's high range given to XNU). kern.sweet_gpu_um_stats: buffers made from XNU pages, from the pool, and refusals.
 */
extern "C" void flush_dcache64(addr64_t addr, unsigned count, int phys);
extern "C" int sweet_gpu_um_adt(void);
static int sweet_gpu_um = -1;           /* -1: boot-arg not read yet */
static int64_t sweet_gpu_um_bytes;
static uint64_t sweet_gpu_um_count[4];  /* XNU-page buffers, pool buffers, XNU allocations failed, refused outright */
/* relish11 had 677 failed of 1148: why (IOBMD, bad segment, too many ranges, range descriptor, owner table) */
static uint64_t sweet_gpu_um_why[5];
static uint64_t sweet_gpu_um_contig;    /* buffers asked as one physical span (always pool) */
static void
sweet_um_fail(unsigned why, uint64_t len, uint64_t detail)
{
	static const char *const name[5] = { "IOBMD", "segment", "ranges", "descriptor", "owner table" };
	uint64_t n = OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_why[why]);
	OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_count[2]);
	if (n < 8) {
		printf("SWEET GPU: unified memory: %s failed for %llu bytes (%#llx)\n", name[why], len, detail);
	}
}
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_um, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_um, 0,
    "GPU buffers from XNU pages: 0 never, 1 when the pool is full, 2 first (pool as fallback)");
SYSCTL_QUAD(_kern, OID_AUTO, sweet_gpu_um_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_gpu_um_bytes,
    "bytes of XNU memory held by GPU buffers");

static bool
sweet_um_enabled(void)
{
	if (sweet_gpu_um < 0) {
		int v = sweet_gpu_um_adt();     /* the device tree's default (mkadt --gpuum), then the boot-arg */
		v = v < 0 ? 0 : v;
		(void)PE_parse_boot_argn("sweetgpuum", &v, sizeof(v));
		sweet_gpu_um = v < 0 ? 0 : v > 2 ? 2 : v;
		printf("SWEET GPU: unified memory %s\n", sweet_gpu_um == 2 ? "first (XNU pages, pool as fallback)" :
		    sweet_gpu_um == 1 ? "as the pool's fallback" : "off");
	}
	return sweet_gpu_um > 0;
}

/*
 * 2026-12-11 (relish9 test: wallpaper gone, corruption with sweetgpuum=2): the client's mapping of an
 * IOBufferMemoryDescriptor follows the descriptor's own cache mode (fixed when it is made), so clientMemoryForType's
 * kIOMapWriteCombineCache did nothing: a cacheable CPU view the GPU (non-cacheable) does not see.
 * relish10 made the buffer itself write-combined: some allocations failed and the boot stopped at the logo.
 * Now (relish11) the pages come from an ordinary cacheable IOBufferMemoryDescriptor (the "owner", kept by the kernel,
 * zeroed and cleaned + invalidated to PoC, then never touched) and the buffer object is a physical-ranges descriptor over
 * those pages: mapped exactly like pool memory (write-combined for the client, non-cacheable for the GPU).
 * kern.sweet_gpu_um_wc=0: the relish9 behaviour (the owner itself as the buffer), for comparison.
 */
static int sweet_gpu_um_wc = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_um_wc, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_um_wc, 0,
    "unified GPU buffers mapped like pool memory (1) or cacheable as in relish9 (0)");

/* physical-ranges descriptor -> its owner, so freeing the buffer frees the pages */
struct sweet_um_owner {
	IOMemoryDescriptor *md;
	IOBufferMemoryDescriptor *owner;
};
static IOLock *sweet_um_lock;
static OSArray *sweet_um_owners;        /* OSData {sweet_um_owner} */

static bool
sweet_um_remember(IOMemoryDescriptor *md, IOBufferMemoryDescriptor *owner)
{
	if (sweet_um_lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, l, &sweet_um_lock)) {
			IOLockFree(l);
		}
	}
	struct sweet_um_owner o = { md, owner };
	IOLockLock(sweet_um_lock);
	if (sweet_um_owners == NULL) {
		sweet_um_owners = OSArray::withCapacity(256);
	}
	OSData *d = OSData::withBytes(&o, sizeof(o));
	bool ok = d != NULL && sweet_um_owners != NULL && sweet_um_owners->setObject(d);
	OSSafeReleaseNULL(d);
	IOLockUnlock(sweet_um_lock);
	return ok;
}

/* before md->release(): takes md's owner out of the table (NULL if md has none: a relish9-style buffer) */
static IOBufferMemoryDescriptor *
sweet_um_take_owner(IOMemoryDescriptor *md)
{
	IOBufferMemoryDescriptor *owner = NULL;
	if (sweet_um_lock == NULL) {
		return NULL;
	}
	IOLockLock(sweet_um_lock);
	for (unsigned i = 0; sweet_um_owners != NULL && i < sweet_um_owners->getCount(); i++) {
		OSData *d = OSDynamicCast(OSData, sweet_um_owners->getObject(i));
		const struct sweet_um_owner *o = d != NULL ? (const struct sweet_um_owner *)d->getBytesNoCopy() : NULL;
		if (o != NULL && o->md == md) {
			owner = o->owner;
			sweet_um_owners->removeObject(i);
			break;
		}
	}
	IOLockUnlock(sweet_um_lock);
	return owner;
}

/* frees a buffer made by sweet_um_alloc */
static void
sweet_um_free(IOMemoryDescriptor *md, uint64_t len)
{
	IOBufferMemoryDescriptor *owner = sweet_um_take_owner(md);
	md->release();
	if (owner != NULL) {
		owner->complete();      /* unwire the client-task pages */
		owner->release();
	}
	OSAddAtomic64(-(SInt64)len, &sweet_gpu_um_bytes);
}

/*
 * relish12: relish11's kernel IOBufferMemoryDescriptors failed 677 times of 1148 (and IOSurface creation, which uses the
 * same kind of kernel buffer, then failed in WindowServer: WSIOSurfaceDebugTallyAndAbort): the kernel's shared-data VA
 * range is the likely limit. The pages now belong to the client task (pageable memory there, wired by prepare(): no
 * kernel VA, and they count in the app's own footprint); the client never learns that mapping's address, and the
 * buffer it uses is the physical-ranges descriptor below. The pages are cleaned + invalidated to PoC by physical address
 * once wired (the VM zeroed them through the cacheable physmap).
 */
static IOMemoryDescriptor *
sweet_um_alloc(uint64_t len, task_t task)
{
	if (!sweet_um_enabled()) {
		return NULL;
	}
	const bool phys = sweet_gpu_um_wc != 0;
	IOBufferMemoryDescriptor *b = NULL;
	if (!phys) {                    /* relish9: a kernel buffer, the buffer object itself */
		b = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, len, 4096);
		void *va = b != NULL ? b->getBytesNoCopy() : NULL;
		if (va == NULL || b->getLength() < len) {
			sweet_um_fail(0, len, b != NULL ? b->getLength() : 0);
			OSSafeReleaseNULL(b);
			return NULL;
		}
		bzero(va, len);
		flush_dcache64((addr64_t)(uintptr_t)va, (unsigned)len, 0);
		__asm__ volatile ("dsb sy" ::: "memory");
		OSAddAtomic64((SInt64)len, &sweet_gpu_um_bytes);
		OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_count[0]);
		return b;
	}
	b = IOBufferMemoryDescriptor::inTaskWithOptions(task, kIODirectionInOut | kIOMemoryPageable, len, page_size);
	if (b == NULL || b->getLength() < len) {
		sweet_um_fail(0, len, b != NULL ? b->getLength() : 0);
		OSSafeReleaseNULL(b);
		return NULL;
	}
	if (b->prepare() != kIOReturnSuccess) {
		sweet_um_fail(0, len, 1);
		b->release();
		return NULL;
	}
	/* the pages as physical ranges, contiguous runs merged */
	uint32_t max = (uint32_t)(len / 4096), n = 0;
	IOAddressRange *r = (IOAddressRange *)IOMalloc(max * sizeof(IOAddressRange));
	unsigned why = r != NULL ? 9 : 2;
	uint64_t detail = 0;
	for (uint64_t off = 0; why == 9 && off < len;) {
		IOByteCount seg = 0;
		addr64_t pa = b->getPhysicalSegment(off, &seg, kIOMemoryMapperNone);
		if (pa == 0 || seg == 0 || (pa & 4095)) {
			why = 1;
			detail = pa ? pa : off;
			break;
		}
		if (seg > len - off) {
			seg = len - off;
		}
		flush_dcache64(pa, (unsigned)seg, 1);   /* the VM zeroed it through the cacheable physmap */
		if (n && r[n - 1].address + r[n - 1].length == pa) {
			r[n - 1].length += seg;
		} else if (n < max) {
			r[n].address = pa;
			r[n].length = seg;
			n++;
		} else {
			why = 2;
			detail = n;
		}
		off += seg;
	}
	IOMemoryDescriptor *md = why == 9 ? IOMemoryDescriptor::withAddressRanges(r, n, kIODirectionInOut, TASK_NULL) : NULL;
	if (why == 9 && md == NULL) {
		why = 3;
		detail = n;
	}
	if (r != NULL) {
		IOFree(r, max * sizeof(IOAddressRange));
	}
	if (md != NULL && !sweet_um_remember(md, b)) {
		why = 4;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	if (why != 9) {
		sweet_um_fail(why, len, detail);
		OSSafeReleaseNULL(md);
		b->complete();
		b->release();
		return NULL;
	}
	OSAddAtomic64((SInt64)len, &sweet_gpu_um_bytes);
	OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_count[0]);
	return md;
}

static int
sysctl_sweet_gpu_um_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char buf[320];
	int n = snprintf(buf, sizeof(buf), "mode %d | XNU-page buffers %llu (%lld MB held) | pool buffers %llu | "
	    "XNU allocations failed %llu (IOBMD %llu, segment %llu, ranges %llu, descriptor %llu, owner %llu) | refused %llu"
	    " | contiguous asks %llu",
	    sweet_gpu_um, sweet_gpu_um_count[0], sweet_gpu_um_bytes >> 20, sweet_gpu_um_count[1], sweet_gpu_um_count[2],
	    sweet_gpu_um_why[0], sweet_gpu_um_why[1], sweet_gpu_um_why[2], sweet_gpu_um_why[3], sweet_gpu_um_why[4],
	    sweet_gpu_um_count[3], sweet_gpu_um_contig);
	(void)n;
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_um_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_gpu_um_stats, "A", "unified GPU memory counters");

SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_cap_mb, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_cap_mb, 0,
    "GPU pool a non-system process may hold, MB (0 = no cap)");
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_surfgen, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_surfgen, 0,
    "offer GPU submit manifests and surface write generations to processes that open the GPU from now on: 1, 0 = off");
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_surfgen_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_sg_stats, "A", "surface write generations: manifests, plain submits, writes, epoch moves, queries");
#define SWEET_V2_MAX_BOS        65536
#define SWEET_V2_PAGEBUF        1024            /* 4K pages per sweet_gpu_map_at call */
/* relish108: GPU VA is 256 GB (sweet_gpu.c GVA_USER_END); it was 64, with 4, 2 and 1 GB of it for these */
#define SWEET_V2_WIN_SYSTEM     0x200000000ull  /* the compositor (backboardd, SpringBoard, WindowServer): 8 GB */
#define SWEET_V2_WIN_CLIENT     0x100000000ull  /* everyone else: 4 GB */
#define SWEET_V2_WIN_SMALL      0x40000000ull   /* when there is no such room left: 1 GB */

/* One buffer object (slot + 1 = handle = CPU-map token) */
struct SweetV2BO {
	IOMemoryDescriptor *md;         /* NULL: free slot */
	uint64_t bytes;                 /* 4K multiple, as asked */
	uint64_t iova;                  /* GPU address while mapped, else 0 */
	uint64_t pool_pa;               /* allocated: its memory in the GPU pool */
	bool imported;                  /* the client's own pages (no CPU-map token) */
	uint64_t key_pa[3];             /* 2026-12-07 surface generations: an import's first, middle and last page */
};

class SweetAcceleratorUserClient : public IOUserClient {
	OSDeclareDefaultStructors(SweetAcceleratorUserClient);

	task_t   fTask;
	IOLock  *fLock;
	uint32_t fLastFence;            /* waited for before this client's memory is unmapped */
	uint64_t fWinBase, fWinSize;    /* this connection's GPU addresses */
	SweetV2BO *fBO;
	uint32_t fBOCap;
	uint64_t *fPageBuf;
	uint64_t fFaults;
	uint64_t fPoolBytes, fPoolPeak; /* GPU pool memory this client holds */
	char fName[32];
	bool fSystem;                   /* the compositor (backboardd / SpringBoard / WindowServer): no pool cap, the reserve is theirs */
	uint32_t fFailLogs;             /* 0174: failed methods logged */
	int fPid;                       /* 2026-11-15: for the GPU pool census */
	bool fInManifest;               /* 2026-12-07: the submit being run came with a manifest (method 19) */

	bool v2PoolAllowed(uint64_t len);
	void v2PoolUnreserve(uint64_t bytes);
public:
	void censusLine(uint64_t *listed);
	bool drawsInto(const uint64_t *pa, unsigned n, uint32_t *fence, int *pid);      /* relish107 */
private:
	IOReturn v2Method(uint32_t method, const void *in, uint32_t inSize, void *out, uint32_t *outSize);
	SweetV2BO *v2Find(uint64_t handle);
	IOReturn v2NewSlot(IOMemoryDescriptor *md, uint64_t bytes, bool imported, uint64_t *handle);
	void v2Release(SweetV2BO *bo, const char *caller);

public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetAcceleratorUserClient, IOUserClient);

/* The open hook registers this client before the census implementation below. */
static void sweet_census_add(SweetAcceleratorUserClient *c);

bool
SweetAcceleratorUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
		return false;
	}
	if (type != SWEET_V2_OPEN_TYPE && type != SWEET_V2_OPEN_DIRECT) {
		return false;   /* Metal's own open types (Apple's AGX) are not served */
	}
	if (!redwood_gpu_ready()) {
		/*
		 * iOS 26: the GPU backend comes up ~95 s after boot (sweet_gpu.c starts at sweetgpudelay = 60 s), but
		 * backboardd's Metal discovery opens us at ~20-40 s and, refused, runs without a device for good (no
		 * software renderer on iOS 26). iOS 16 waited in libsweet-bbd's constructor (sweetglwait); there is no
		 * such wrapper on the iOS 26 root, so the open itself waits, up to sweetmtlwait seconds (default 150),
		 * when the GPU is enabled (sweetgpu != 0).
		 */
		uint32_t stage = 0, wait_s = 150;
		(void)PE_parse_boot_argn("sweetgpu", &stage, sizeof(stage));
		(void)PE_parse_boot_argn("sweetmtlwait", &wait_s, sizeof(wait_s));
		if (stage != 0 && wait_s != 0) {
			char who[20];
			proc_selfname(who, sizeof(who));
			IOLog("SWEET MTL: %s waits for the GPU (up to %u s)\n", who, wait_s);
			for (uint32_t ms = 0; ms < wait_s * 1000u && !redwood_gpu_ready(); ms += 100) {
				IOSleep(100);
			}
			IOLog("SWEET MTL: %s: GPU %s\n", who, redwood_gpu_ready() ? "ready" : "still not ready");
		}
		if (!redwood_gpu_ready()) {
			IOLog("SWEET MTL: GPU not ready: no client\n");
			return false;
		}
	}
	fTask = owningTask;
	fLock = IOLockAlloc();
	fBOCap = 256;
	fBO = IONewZero(SweetV2BO, fBOCap);
	fPageBuf = IONew(uint64_t, SWEET_V2_PAGEBUF);
	proc_selfname(fName, sizeof(fName));
	/*
	 * The compositor: backboardd and SpringBoard on iOS, WindowServer on macOS. On macOS WindowServer was held to
	 * the per-app cap, kept out of the reserve that exists for the compositor, and given a 1 GB window: when the Dock,
	 * Spotlight and iconservicesagent redrew at once, its next 4 MB command-ring block was refused and Mesa crashed
	 * on the NULL (relish-gpu, 2026-12-13).
	 */
	fSystem = !strcmp(fName, "backboardd") || !strcmp(fName, "SpringBoard") || !strcmp(fName, "WindowServer");
	/*
	 * mtl2 run 3: Safari's GPU process ran out of 256 MB with 130 MB of buffers and ~8 MB tiles
	 * (OutOfMemory(Device)); run 4: WebContent too, once it draws the pages itself
	 */
	fWinSize = fSystem ? SWEET_V2_WIN_SYSTEM : SWEET_V2_WIN_CLIENT;
	bool window = sweet_gpu_window_alloc(fWinSize, &fWinBase) == 0;
	if (!window) {
		fWinSize = SWEET_V2_WIN_SMALL;
		window = sweet_gpu_window_alloc(fWinSize, &fWinBase) == 0;
	}
	if (fLock == NULL || fBO == NULL || fPageBuf == NULL || !window) {
		if (window) {
			sweet_gpu_window_free(fWinBase, fWinSize);
		}
		IOLog("SWEET MTL: %s: no GPU window\n", fName);
		fWinSize = 0;
		return false;
	}
	IOLog("SWEET MTL: %s opened: GPU VA %#llx + %llu MB\n", fName, fWinBase, fWinSize >> 20);
	fPid = proc_selfpid();
	sweet_census_add(this);
	return true;
}

#define SWEET_CENSUS_MAX 128
static IOLock *sweet_census_lock;
static SweetAcceleratorUserClient *sweet_census[SWEET_CENSUS_MAX];
static IOLock *sweet_census_lock_get(void);
static void sweet_census_log(const char *why);
static void sweet_census_add(SweetAcceleratorUserClient *c);
static void sweet_census_remove(SweetAcceleratorUserClient *c);

/*
 * The GPU pool is shared by every process: one app must not take what the compositor needs.
 * Others hold at most sweetgpucap MB per process (default 256) and never take the last sweetgpureserve MB
 * (default 256), which stay for the compositor (backboardd and SpringBoard; WindowServer on macOS). A refused buffer is
 * VK_ERROR_OUT_OF_DEVICE_MEMORY in Turnip.
 */
/*
 * 2026-11-15 (wallpaper lock screen): the pool was down to ~300 MB free after a respring with no client
 * holding much in the log's window. Every open client is listed here; a refusal prints them all (at most
 * every 10 s) with the pool memory still waiting as zombies, so the holder shows.
 */
bool
SweetAcceleratorUserClient::v2PoolAllowed(uint64_t len)
{
	static uint32_t reserve_mb;
	static bool parsed;
	if (!parsed) {
		/* sweetgpucap= still overrides the default; kern.sweet_gpu_cap_mb changes it at run time (0 = no cap) */
		uint32_t v = (uint32_t)sweet_gpu_cap_mb;
		if (PE_parse_boot_argn("sweetgpucap", &v, sizeof(v))) {
			sweet_gpu_cap_mb = (int)v;
		}
		reserve_mb = 256;
		PE_parse_boot_argn("sweetgpureserve", &reserve_mb, sizeof(reserve_mb));
		parsed = true;
	}
	const uint32_t cap_mb = sweet_gpu_cap_mb > 0 ? (uint32_t)sweet_gpu_cap_mb : 0xffffffffu;
	uint64_t process_bytes = 0;
	bool found_self = false;
	/* fPoolBytes includes in-flight reservations; account all GPU-client connections for this PID. */
	IOLockLock(sweet_census_lock_get());
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		SweetAcceleratorUserClient *c = sweet_census[i];
		if (c != NULL && c->fPid == fPid) {
			process_bytes += c->fPoolBytes;
			found_self |= c == this;
		}
	}
	if (!found_self) {
		process_bytes += fPoolBytes;
	}
	IOLockUnlock(sweet_census_lock);
	if (!fSystem && process_bytes + len > ((uint64_t)cap_mb << 20)) {
		sweet_census_log("process GPU-pool cap");
		return false;
	}
	/*
	 * 0146: Turnip's command streams and small state buffers (1 MB or less) may use the reserve:
	 * Turnip does not check them (tu_cs_reserve asserts) and wrote through NULL when one was refused
	 * (mtl2 run 8: web.telegram.org's WebContent at 224 MB, "the compositor's reserve", SIGSEGV in
	 * tu_init_hw). Textures, which metal2vulkan refuses cleanly, still keep out of it.
	 */
	const char *why = NULL;
	uint64_t avail = sweet_gpu_pool_avail();
	if (!fSystem && len <= (1ULL << 20) && avail >= len + (16ULL << 20)) {
		why = NULL; /* small command/state buffers may use the reserve, but still count against the per-process cap */
	} else if (!fSystem && avail < len + ((uint64_t)reserve_mb << 20)) {
		why = "the compositor's reserve";
	} else if (fSystem && avail < len) {
		why = "the GPU pool is empty";
	}
	if (why != NULL) {
		sweet_census_log(why);
		return false;
	}

	/* Reserve under the census lock so simultaneous connections from one PID cannot overshoot the cap. */
	IOLockLock(sweet_census_lock);
	process_bytes = 0;
	found_self = false;
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		SweetAcceleratorUserClient *c = sweet_census[i];
		if (c != NULL && c->fPid == fPid) {
			process_bytes += c->fPoolBytes;
			found_self |= c == this;
		}
	}
	if (!found_self) {
		process_bytes += fPoolBytes;
	}
	if (!fSystem && process_bytes + len > ((uint64_t)cap_mb << 20)) {
		IOLockUnlock(sweet_census_lock);
		sweet_census_log("process GPU-pool cap");
		return false;
	}
	fPoolBytes += len;
	IOLockUnlock(sweet_census_lock);
	return true;
}

void
SweetAcceleratorUserClient::v2PoolUnreserve(uint64_t bytes)
{
	IOLockLock(sweet_census_lock_get());
	if (fPoolBytes >= bytes) {
		fPoolBytes -= bytes;
	} else {
		fPoolBytes = 0;
	}
	IOLockUnlock(sweet_census_lock);
}

/* ------------------------------------------------------------------ relish107: pictures read while the GPU draws them */

/* does this process have memory with one of these pages on the GPU? Its last job then. A client busy with its own lock counts as one that has. */
bool
SweetAcceleratorUserClient::drawsInto(const uint64_t *pa, unsigned n, uint32_t *fence, int *pid)
{
	bool has = false;
	if (!IOLockTryLock(fLock)) {            /* (others take the list's lock with this one held: never wait here) */
		has = true;
	} else {
		for (uint32_t i = 0; i < fBOCap && !has; i++) {
			const SweetV2BO *bo = &fBO[i];
			for (unsigned k = 0; bo->md != NULL && bo->imported && k < n && !has; k++) {
				has = pa[k] != 0 && (bo->key_pa[0] == pa[k] || bo->key_pa[2] == pa[k]);
			}
		}
		IOLockUnlock(fLock);
	}
	*fence = fLastFence;
	*pid = fPid;
	return has;
}

static struct sweet_capture_stats {
	uint64_t pictures, elsewhere, waited, wait_ns, wait_max, timeouts, late, late_came;
} sweet_cap[2];                                 /* [0] the encoder, [1] the scaler */
static struct {
	uint64_t copies, copy_ns, copy_max, first, last, gaps;
	uint32_t w, h, format;
	char reader[2][20];
	int drawer[2];
} sweet_cap_enc;
static int sweet_cap_pid;
static uint32_t sweet_cap_submits;              /* its jobs when the last picture was read */

/* the newest job still running of a process that has the surface on the GPU, else 0; pid: such a process, the one with the newest job */
static uint32_t
sweet_cap_job(const uint64_t *pa, unsigned n, bool idle, int *pid)
{
	uint32_t want = 0, newest = 0;
	*pid = 0;
	IOLockLock(sweet_census_lock_get());
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		SweetAcceleratorUserClient *c = sweet_census[i];
		uint32_t fence = 0;
		int p = 0;
		if (c == NULL) {
			continue;
		}
		(void)c->drawsInto(NULL, 0, &fence, &p);        /* only its last job: most have none running */
		const bool running = fence != 0 && sweet_gpu_wait_fence_ns(fence, 0) != 0;
		if (fence == 0 || (!running && !idle) || !c->drawsInto(pa, n, &fence, &p)) {
			continue;
		}
		if (*pid == 0 || (int32_t)(fence - newest) > 0) {
			newest = fence;
			*pid = p;
		}
		if (running && (want == 0 || (int32_t)(fence - want) > 0)) {
			want = fence;
		}
	}
	IOLockUnlock(sweet_census_lock);
	return want;
}

void
sweet_surface_gpu_wait(SweetSurface *s, unsigned who, bool late)
{
	struct sweet_capture_stats *st = &sweet_cap[who & 1];
	const uint64_t now = mach_absolute_time();
	OSAddAtomic64(1, (volatile SInt64 *)&st->pictures);
	proc_selfname(sweet_cap_enc.reader[who & 1], sizeof(sweet_cap_enc.reader[0]));
	if (who == 0) {
		uint64_t gap = 0;
		if (sweet_cap_enc.last != 0) {
			absolutetime_to_nanoseconds(now - sweet_cap_enc.last, &gap);
		}
		if (sweet_cap_enc.first == 0) {
			sweet_cap_enc.first = now;
		}
		sweet_cap_enc.gaps += gap > 50000000ull;
		sweet_cap_enc.last = now;
		sweet_cap_enc.w = s->width;
		sweet_cap_enc.h = s->height;
		sweet_cap_enc.format = s->pixelFormat;
	}
	const uint32_t seed = s->state != NULL ? *(volatile uint32_t *)((uint8_t *)s->state->getBytesNoCopy() + 0xc) : 0;       /* SWEET_SURFACE_STATE_SEED */
	const bool other = seed != s->readSeed || s->kwritten != s->readKwritten;
	s->readSeed = seed;
	s->readKwritten = s->kwritten;
	if (other || s->memory == NULL) {
		OSAddAtomic64(1, (volatile SInt64 *)&st->elsewhere);
		return;                         /* the camera, a decoder, the scaler: the GPU at most looks at it */
	}
	/* a process maps the whole surface or a plane of it */
	uint64_t pa[4] = {};
	const uint64_t len = s->memory->getLength();
	const uint64_t at[4] = { 0, s->planeCount > 0 ? s->planes[0].offset : 0, s->planeCount > 1 ? s->planes[1].offset : 0, len != 0 ? len - 1 : 0 };
	for (unsigned k = 0; k < 4; k++) {
		IOByteCount seg = 0;
		pa[k] = at[k] < len ? s->memory->getPhysicalSegment(at[k] & ~4095ull, &seg, kIOMemoryMapperNone) : 0;
	}
	int pid = 0;
	uint32_t last = 0, want = sweet_cap_job(pa, 4, late, &pid);
	if (want == 0 && late && pid != 0 && pid == sweet_cap_pid && sweet_mtl_pid_submits(pid, &last) == sweet_cap_submits) {
		/* nothing drawn since the last picture: this one's drawing is still on its way to the ring */
		OSAddAtomic64(1, (volatile SInt64 *)&st->late);
		for (unsigned i = 0; i < 20 && sweet_mtl_pid_submits(pid, &last) == sweet_cap_submits; i++) {
			uint64_t until = 0;
			clock_interval_to_deadline(200, NSEC_PER_USEC, &until);
			assert_wait_deadline((event_t)&sweet_cap_submits, THREAD_UNINT, until);
			thread_block(THREAD_CONTINUE_NULL);
		}
		if (sweet_mtl_pid_submits(pid, &last) != sweet_cap_submits) {
			OSAddAtomic64(1, (volatile SInt64 *)&st->late_came);
			want = last;
		}
	}
	if (pid != 0) {
		sweet_cap_enc.drawer[who & 1] = pid;
		sweet_cap_submits = sweet_mtl_pid_submits(pid, &last);
		sweet_cap_pid = pid;
	}
	if (want != 0 && sweet_gpu_wait_fence_ns(want, 30000000ull) != 0) {
		OSAddAtomic64(1, (volatile SInt64 *)&st->timeouts);
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - now, &ns);
	if (want != 0) {
		OSAddAtomic64(1, (volatile SInt64 *)&st->waited);
		OSAddAtomic64((SInt64)ns, (volatile SInt64 *)&st->wait_ns);
		if (ns > st->wait_max) {
			st->wait_max = ns;
		}
	}
}

void
sweet_capture_copied(uint64_t ns)
{
	sweet_cap_enc.copies++;
	sweet_cap_enc.copy_ns += ns;
	if (ns > sweet_cap_enc.copy_max) {
		sweet_cap_enc.copy_max = ns;
	}
}

extern "C" uint32_t sweet_venus_enc_counts(uint32_t *dropped);          /* bsd/dev/sweet_venus.c: encoded, refused */
static int
sysctl_sweet_capture SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (req->newptr != USER_ADDR_NULL) {
		bzero(sweet_cap, sizeof(sweet_cap));
		bzero(&sweet_cap_enc, sizeof(sweet_cap_enc));
		return 0;
	}
	char b[1100];
	int n = 0;
	for (unsigned i = 0; i < 2; i++) {
		const struct sweet_capture_stats *t = &sweet_cap[i];
		n += snprintf(b + n, sizeof(b) - (size_t)n, "%s: pictures %llu (by %s, drawn by pid %d), not the GPU's %llu, waited for the GPU %llu, "
		    "avg %llu us, longest %llu us, timeouts %llu, not on the ring yet %llu (came %llu)\n", i ? "scaler" : "encoder", t->pictures,
		    sweet_cap_enc.reader[i][0] ? sweet_cap_enc.reader[i] : "-", sweet_cap_enc.drawer[i], t->elsewhere, t->waited,
		    t->waited ? t->wait_ns / t->waited / 1000 : 0, t->wait_max / 1000, t->timeouts, t->late, t->late_came);
	}
	uint64_t span = 0;
	uint32_t refused = 0;
	const uint32_t encoded = sweet_venus_enc_counts(&refused), f = sweet_cap_enc.format;
	absolutetime_to_nanoseconds(sweet_cap_enc.last - sweet_cap_enc.first, &span);
	const uint64_t c = sweet_cap_enc.copies, fps10 = span && sweet_cap[0].pictures > 1 ? (sweet_cap[0].pictures - 1) * 10000000000ull / span : 0;
	n += snprintf(b + n, sizeof(b) - (size_t)n, "encoder's pictures: %ux%u '%c%c%c%c', %llu.%llu a second, %llu gaps over 50 ms; copy avg %llu us, "
	    "longest %llu us; encoded %u, refused %u (since boot)\n", sweet_cap_enc.w, sweet_cap_enc.h, f >> 24 ? (int)(f >> 24 & 0x7f) : '-',
	    f >> 16 & 0x7f ? (int)(f >> 16 & 0x7f) : '-', f >> 8 & 0x7f ? (int)(f >> 8 & 0x7f) : '-', f & 0x7f ? (int)(f & 0x7f) : '-', fps10 / 10,
	    fps10 % 10, sweet_cap_enc.gaps, c ? sweet_cap_enc.copy_ns / c / 1000 : 0, sweet_cap_enc.copy_max / 1000, encoded, refused);
	n = n < (int)sizeof(b) ? n : (int)sizeof(b) - 1;
	return SYSCTL_OUT(req, b, (size_t)n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_capture, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_capture, "A",
    "screen recording: pictures read by the encoder and the scaler, waits for the GPU, copy times; any write starts it again (relish107)");

IOReturn
SweetAcceleratorUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

void
SweetAcceleratorUserClient::free(void)
{
	sweet_census_remove(this);              /* first (relish107): who finds it in the list may look at its buffers */
	/*
	 * Submits are asynchronous: a client that exits (or crashes) may leave work queued. Unmapping its
	 * memory under the GPU would fault, or hand the VAs and pages to someone else while the GPU still
	 * writes them: wait for its last fence first.
	 */
	if (fLastFence != 0 && sweet_gpu_wait_fence_ns(fLastFence, 2000000000ULL)) {
		IOLog("SWEET MTL: %s freed with fence %u still pending\n", fName, fLastFence);
	}
	if (fBO != NULL) {
		IOLog("SWEET MTL: %s closed (GPU pool: %llu MB held, peak %llu MB)\n", fName, fPoolBytes >> 20, fPoolPeak >> 20);
		for (uint32_t i = 0; i < fBOCap; i++) {
			v2Release(&fBO[i], "client teardown");
		}
		IODelete(fBO, SweetV2BO, fBOCap);
		fBO = NULL;
	}
	if (fPageBuf != NULL) {
		IODelete(fPageBuf, uint64_t, SWEET_V2_PAGEBUF);
		fPageBuf = NULL;
	}
	if (fWinSize != 0) {
		sweet_gpu_window_free(fWinBase, fWinSize);
		fWinSize = 0;
	}
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	IOUserClient::free();
}

IOReturn
SweetAcceleratorUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	/* token = slot + 1; write-combined, as the buffer was made (imports keep the client's own mapping) */
	IOLockLock(fLock);
	IOMemoryDescriptor *md = type >= 1 && type <= fBOCap && !fBO[type - 1].imported ? fBO[type - 1].md : NULL;
	if (md != NULL) {
		md->retain();
	}
	IOLockUnlock(fLock);
	if (md == NULL) {
		return kIOReturnBadArgument;
	}
	*options = (*options & ~kIOMapCacheMask) | kIOMapWriteCombineCache;
	*memory = md;
	return kIOReturnSuccess;
}

IOReturn
SweetAcceleratorUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target, __unused void *reference)
{
	/* struct methods: tunnelled {'NTNL', method, payload} through any selector, or selector = method */
	const uint32_t *w = (const uint32_t *)args->structureInput;
	uint32_t isz = args->structureInput != NULL ? args->structureInputSize : 0;
	void *o = args->structureOutputDescriptor == NULL ? args->structureOutput : NULL;
	uint32_t osz = o != NULL ? args->structureOutputSize : 0;
	IOReturn r;
	if (isz >= 8 && w[0] == SWEET_V2_TUNNEL) {
		r = w[1] == 0xffffffffu ? kIOReturnSuccess : v2Method(w[1], w + 2, isz - 8, o, &osz);
	} else {
		r = v2Method(selector, isz ? args->structureInput : NULL, isz, o, &osz);
	}
	if (o != NULL) {
		args->structureOutputSize = osz;
	}
	/*
	 * 0174: every refused method, by client (the first 40, then every 1000th): Turnip turns a refused submit or a
	 * timed-out wait into VK_ERROR_DEVICE_LOST for good (backboardd: "commandBuffer refused: DeviceLost", then
	 * every composition it draws is black).
	 */
	if (r != kIOReturnSuccess) {
		/*
		 * 0175: a WaitFence with timeout 0 is Turnip polling ("done yet?"): its kIOReturnTimeout is the normal
		 * "not yet", thousands a second, not a failure. Only real waits that ran out, and everything else, are logged.
		 */
		bool tunnel = isz >= 8 && w[0] == SWEET_V2_TUNNEL;
		uint32_t method = tunnel ? w[1] : selector;
		const void *payload = tunnel ? (const void *)(w + 2) : (const void *)args->structureInput;
		uint32_t psz = tunnel ? isz - 8 : isz;
		uint64_t timeout_ns = 0, fence = 0;
		if (method == NativeAdrenoMethodWaitFence && payload != NULL && psz >= sizeof(NativeAdrenoAbiWaitFence)) {
			const NativeAdrenoAbiWaitFence *wf = (const NativeAdrenoAbiWaitFence *)payload;
			fence = wf->fence;
			timeout_ns = wf->timeout_ns;
		}
		/* 0179: Turnip's 1 ms wait loop is polling too (hundreds of lines a second pushed everything else out) */
		bool poll = method == NativeAdrenoMethodWaitFence && r == kIOReturnTimeout && timeout_ns < 20000000ull;
		if (!poll) {
			uint32_t n = ++fFailLogs;
			if (n <= 60 || n % 100 == 0) {
				IOLog("SWEET MTL: %s method %u failed: 0x%x (#%u; fence %llu, wait %llu ms; GPU done %u of %u; pool free %llu MB)\n",
				    fName, method, r, n, fence, timeout_ns / 1000000ull, sweet_gpu_done_fence(), redwood_gpu_last(),
				    sweet_gpu_pool_avail() >> 20);
			}
		}
	}
	return r;
}

/* ---- the NativeAdreno ABI (SweetGPUABI.h) ---- */

SweetV2BO *
SweetAcceleratorUserClient::v2Find(uint64_t handle)
{
	return handle >= 1 && handle <= fBOCap && fBO[handle - 1].md != NULL ? &fBO[handle - 1] : NULL;
}

/* With fLock held: the first free slot (the table doubles when full) */
IOReturn
SweetAcceleratorUserClient::v2NewSlot(IOMemoryDescriptor *md, uint64_t bytes, bool imported, uint64_t *handle)
{
	uint32_t i = 0;
	while (i < fBOCap && fBO[i].md != NULL) {
		i++;
	}
	if (i == fBOCap) {
		if (fBOCap >= SWEET_V2_MAX_BOS) {
			return kIOReturnNoResources;
		}
		SweetV2BO *n = IONewZero(SweetV2BO, fBOCap * 2);
		if (n == NULL) {
			return kIOReturnNoMemory;
		}
		memcpy(n, fBO, sizeof(*n) * fBOCap);
		IODelete(fBO, SweetV2BO, fBOCap);
		fBO = n;
		fBOCap *= 2;
	}
	fBO[i].md = md;
	fBO[i].bytes = bytes;
	fBO[i].iova = 0;
	fBO[i].imported = imported;
	*handle = i + 1;
	return kIOReturnSuccess;
}

/*
 * Pool memory still mapped into some task (a client that freed a buffer before unmapping it, or one
 * that died): its descriptor waits here until IOKit has dropped every mapping (retain count back to
 * ours), then the memory goes back to the pool. Swept on every allocation.
 */
static IOLock *sweet_zombie_lock;
static OSArray *sweet_zombies;          /* OSData {IOMemoryDescriptor *, pa} */

struct sweet_zombie {
	IOMemoryDescriptor *md;
	uint64_t pa;
};

static void
sweet_zombie_sweep(void)
{
	if (sweet_zombie_lock == NULL) {
		return;
	}
	IOLockLock(sweet_zombie_lock);
	for (unsigned i = 0; sweet_zombies != NULL && i < sweet_zombies->getCount();) {
		OSData *d = OSDynamicCast(OSData, sweet_zombies->getObject(i));
		const struct sweet_zombie *z = d != NULL ? (const struct sweet_zombie *)d->getBytesNoCopy() : NULL;
		if (z != NULL && z->md->getRetainCount() <= 1) {
			uint64_t len = z->md->getLength(), pa = z->pa;
			if (pa != 0) {
				z->md->release();
				sweet_gpu_pool_free(pa, len);
			} else {
				sweet_um_free(z->md, len);
			}
			sweet_zombies->removeObject(i);
			continue;
		}
		i++;
	}
	IOLockUnlock(sweet_zombie_lock);
}

static bool
sweet_pool_release(IOMemoryDescriptor *md, uint64_t pa)
{
	if (md->getRetainCount() <= 1) {
		uint64_t len = md->getLength();
		if (pa != 0) {
			md->release();
			sweet_gpu_pool_free(pa, len);
		} else {
			sweet_um_free(md, len);
		}
		return true;
	}
	if (sweet_zombie_lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, l, &sweet_zombie_lock)) {
			IOLockFree(l);
		}
	}
	if (sweet_zombie_lock == NULL) {
		return false;
	}
	IOLockLock(sweet_zombie_lock);
	if (sweet_zombies == NULL) {
		sweet_zombies = OSArray::withCapacity(16);
	}
	struct sweet_zombie z = {};
	z.md = md;
	z.pa = pa;
	OSData *d = OSData::withBytes(&z, sizeof(z));
	bool queued = sweet_zombies != NULL && d != NULL;
	if (queued) {
		sweet_zombies->setObject(d);
	}
	OSSafeReleaseNULL(d);
	IOLockUnlock(sweet_zombie_lock);
	return queued;
}

static IOLock *
sweet_census_lock_get(void)
{
	if (sweet_census_lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, l, &sweet_census_lock)) {
			IOLockFree(l);
		}
	}
	return sweet_census_lock;
}

static void
sweet_census_add(SweetAcceleratorUserClient *c)
{
	IOLockLock(sweet_census_lock_get());
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		if (sweet_census[i] == NULL) {
			sweet_census[i] = c;
			break;
		}
	}
	IOLockUnlock(sweet_census_lock);
}

static void
sweet_census_remove(SweetAcceleratorUserClient *c)
{
	IOLockLock(sweet_census_lock_get());
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		if (sweet_census[i] == c) {
			sweet_census[i] = NULL;
		}
	}
	IOLockUnlock(sweet_census_lock);
}

static void
sweet_census_log(const char *why)
{
	static uint64_t last_ns;
	uint64_t now_ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	if (last_ns != 0 && now_ns - last_ns < 60ULL * NSEC_PER_SEC) {
		return;
	}
	last_ns = now_ns;
	uint64_t zombie_bytes = 0, zombies = 0;
	if (sweet_zombie_lock != NULL) {
		IOLockLock(sweet_zombie_lock);
		for (unsigned i = 0; sweet_zombies != NULL && i < sweet_zombies->getCount(); i++) {
			OSData *d = OSDynamicCast(OSData, sweet_zombies->getObject(i));
			const struct sweet_zombie *z = d != NULL ? (const struct sweet_zombie *)d->getBytesNoCopy() : NULL;
			if (z != NULL) {
				zombies++;
				zombie_bytes += z->md->getLength();
			}
		}
		IOLockUnlock(sweet_zombie_lock);
	}
	uint64_t listed = 0;
	IOLog("SWEET MTL census (%s): pool free %llu MB; zombies %llu holding %llu MB\n", why,
	    sweet_gpu_pool_avail() >> 20, zombies, zombie_bytes >> 20);
	IOLockLock(sweet_census_lock_get());
	for (unsigned i = 0; i < SWEET_CENSUS_MAX; i++) {
		SweetAcceleratorUserClient *c = sweet_census[i];
		if (c != NULL) {
			c->censusLine(&listed);
		}
	}
	IOLockUnlock(sweet_census_lock);
	IOLog("SWEET MTL census: clients hold %llu MB in all\n", listed >> 20);
}

void
SweetAcceleratorUserClient::censusLine(uint64_t *listed)
{
	*listed += fPoolBytes;
	IOLog("SWEET MTL census:   %s[%d] holds %llu MB (peak %llu MB)\n", fName, fPid, fPoolBytes >> 20, fPoolPeak >> 20);
}

/* Unmap from the GPU, unwire, drop (pool memory: once no task maps it any more) */
void
SweetAcceleratorUserClient::v2Release(SweetV2BO *bo, const char *caller __unused)
{
	if (bo->md == NULL) {
		return;
	}
	if (bo->iova != 0) {
		sweet_gpu_unmap_at(bo->iova, bo->bytes);
	}
	if (bo->imported) {
		bo->md->complete();
		bo->md->release();
	} else {
		uint64_t len = bo->md->getLength();
		IOLockLock(sweet_census_lock_get());
		fPoolBytes = fPoolBytes >= len ? fPoolBytes - len : 0;
		IOLockUnlock(sweet_census_lock);
		(void)sweet_pool_release(bo->md, bo->pool_pa);
	}
	bzero(bo, sizeof(*bo));
}

IOReturn
SweetAcceleratorUserClient::v2Method(uint32_t method, const void *in, uint32_t inSize, void *out, uint32_t *outSize)
{
	static uint32_t logged;
#define V2_IN(T)        if (in == NULL || inSize != sizeof(T)) return kIOReturnBadArgument; const T *rq = (const T *)in
#define V2_OUT(T)       if (out == NULL || *outSize < sizeof(T)) return kIOReturnBadArgument; T *rp = (T *)out; \
	                bzero(rp, sizeof(T)); *outSize = sizeof(T)
	if (!(logged & (1u << (method & 31)))) {
		logged |= 1u << (method & 31);
		IOLog("SWEET MTL: method %u first used by %s (in %u)\n", method, fName, inSize);
	}
	switch (method) {
	case NativeAdrenoMethodQuery: {
		V2_OUT(NativeAdrenoAbiParams);
		/*
		 * iOS 26 (UniXNU AdrenoMetal/Turnip, NativeAdreno ABI 2): the same records plus SetPriority (17) and Note (18);
		 * that Turnip refuses any other version. sweetmtl=3 (or boot-arg sweetgpuabi=2) answers 2, else 1 (iOS 16's).
		 */
		{
			uint32_t abi = 0, mtl = 0;
			(void)PE_parse_boot_argn("sweetgpuabi", &abi, sizeof(abi));
			(void)PE_parse_boot_argn("sweetmtl", &mtl, sizeof(mtl));
			rp->abi_version = abi ? abi : (mtl == 3 ? 2 : NativeAdrenoAbiVersion);
		}
		rp->input_bits = 38;            /* the GPU context's TCR T0SZ = 26 (sweet_gpu.c stage 7, relish108) */
		rp->output_bits = 36;
		rp->flags = NativeAdrenoParamsHostImport |
		    (sweet_gpu_surfgen ? (SweetParamsSubmitManifest | SweetParamsSubmitManifestSeed) : 0);
		rp->max_bo_bytes = 1ULL << NativeAdrenoAbiMaxBoBytesShift;
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodGetDeviceInfo: {
		V2_OUT(NativeAdrenoAbiDeviceInfo);
		/* what sweet_gpu.c programs (redwood_gpu_parameter): GMEM 1 MB at 0x100000, UBWC hbb 15, swizzle 6 */
		rp->chip_id = 0x06040001;
		rp->gmem_bytes = 0x100000;
		rp->gmem_base = 0x100000;
		rp->uche_trap_base = 0x1fffffffff000ULL;
		rp->va_start = fWinBase;
		rp->va_size = fWinSize;
		rp->highest_bank_bit = 15;
		rp->ubwc_swizzle = 0x6;
		rp->macrotile_mode = 0;
		rp->ubwc_version = 3;
		rp->flags = NativeAdrenoDeviceClientIova;
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodBoAlloc: {
		V2_IN(NativeAdrenoAbiBoAlloc);
		V2_OUT(NativeAdrenoAbiBoAllocReply);
		if (rq->bytes == 0 || (rq->bytes & 4095) || rq->bytes > (1ULL << NativeAdrenoAbiMaxBoBytesShift) ||
		    rq->align_log2 < 12 || rq->align_log2 > 24 || rq->contiguous > 1) {
			return kIOReturnBadArgument;
		}
		/* memory XNU does not manage (no cacheable alias), zeroed through a WC kernel view */
		sweet_zombie_sweep();
		uint64_t len = round_page_64(rq->bytes), pa = 0;
		if (!v2PoolAllowed(len)) {
			return kIOReturnNoMemory;
		}
		IOMemoryDescriptor *md = NULL;
		/* reads sweetgpuum on the first allocation, so the sysctl shows 0/1/2 from then on; pa 0 = XNU pages */
		/* relish13: a buffer asked as one physical span (rq->contiguous) always comes from the pool, as before */
		if (sweet_um_enabled() && sweet_gpu_um >= 2 && !rq->contiguous) {
			md = sweet_um_alloc(len, fTask);
		}
		if (rq->contiguous) {
			OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_contig);
		}
		if (md == NULL && sweet_gpu_pool_alloc(len, &pa)) {
			pa = 0;
			md = sweet_gpu_um == 1 && !rq->contiguous ? sweet_um_alloc(len, fTask) : NULL;
			if (md == NULL) {
				OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_count[3]);
				sweet_census_log(sweet_gpu_um ? "no XNU pages and no run of free pool chunks that long" :
				    "no run of free pool chunks that long");
				v2PoolUnreserve(len);
				return kIOReturnNoMemory;
			}
		} else if (md == NULL) {
			OSIncrementAtomic64((volatile SInt64 *)&sweet_gpu_um_count[1]);
			md = IOMemoryDescriptor::withPhysicalAddress(pa, len, kIODirectionInOut);
			IOMemoryMap *km = md != NULL ? md->map(kIOMapWriteCombineCache) : NULL;
			if (km == NULL) {
				OSSafeReleaseNULL(md);
				sweet_gpu_pool_free(pa, len);
				v2PoolUnreserve(len);
				return kIOReturnNoMemory;
			}
			bzero((void *)km->getVirtualAddress(), len);
			__asm__ volatile ("dsb sy" ::: "memory");
			km->release();
		}
		IOLockLock(fLock);
		uint64_t h = 0;
		IOReturn r = v2NewSlot(md, rq->bytes, false, &h);
		if (r == kIOReturnSuccess) {
			fBO[h - 1].pool_pa = pa;
			IOLockLock(sweet_census_lock_get());
			if (fPoolBytes > fPoolPeak) {
				fPoolPeak = fPoolBytes;
			}
			IOLockUnlock(sweet_census_lock);
		}
		IOLockUnlock(fLock);
		if (r != kIOReturnSuccess) {
			if (pa != 0) {
				md->release();
				sweet_gpu_pool_free(pa, len);
			} else {
				sweet_um_free(md, len);
			}
			v2PoolUnreserve(len);
			return r;
		}
		rp->handle = h;
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodBoImport: {
		V2_IN(NativeAdrenoAbiBoImport);
		V2_OUT(NativeAdrenoAbiBoAllocReply);
		if (rq->address == 0 || ((rq->address | rq->bytes) & 4095) || rq->bytes == 0 ||
		    rq->bytes > (1ULL << NativeAdrenoAbiMaxBoBytesShift)) {
			return kIOReturnBadArgument;
		}
		IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(rq->address, rq->bytes, kIODirectionInOut, fTask);
		if (md != NULL && md->prepare() != kIOReturnSuccess) {
			md->release();  /* read-only pages: pinned for reading */
			md = IOMemoryDescriptor::withAddressRange(rq->address, rq->bytes, kIODirectionOut, fTask);
			if (md != NULL && md->prepare() != kIOReturnSuccess) {
				md->release();
				md = NULL;
			}
		}
		if (md == NULL) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		uint64_t h = 0;
		IOReturn r = v2NewSlot(md, rq->bytes, true, &h);
		IOLockUnlock(fLock);
		if (r != kIOReturnSuccess) {
			md->complete();
			md->release();
			return r;
		}
		rp->handle = h;
		{
			/* the surface's identity for its write generation: its first, middle and last 4K page */
			const uint64_t at[3] = { 0, (rq->bytes / 2) & ~4095ULL, rq->bytes - 4096 };
			IOLockLock(fLock);
			SweetV2BO *bo = v2Find(h);
			for (unsigned k = 0; bo != NULL && k < 3; k++) {
				IOByteCount seg = 0;
				bo->key_pa[k] = md->getPhysicalSegment(at[k], &seg, kIOMemoryMapperNone);
			}
			IOLockUnlock(fLock);
		}
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodBoMap: {
		V2_IN(NativeAdrenoAbiBoMap);
		V2_OUT(NativeAdrenoAbiBoMapReply);
		if (!(rq->permissions & 1) || (rq->permissions & ~3u) || (rq->iova & 4095) || rq->reserved) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		SweetV2BO *bo = v2Find(rq->handle);
		IOReturn r = kIOReturnSuccess;
		if (bo == NULL) {
			r = kIOReturnBadArgument;
		} else if (bo->iova != 0) {
			r = kIOReturnBusy;
		} else if (rq->iova < fWinBase || rq->iova + bo->bytes > fWinBase + fWinSize || rq->iova + bo->bytes < rq->iova) {
			r = kIOReturnBadArgument;
		}
		/* the pages in 4K steps (16K VM pages, any 4K-aligned import), mapped in pieces */
		for (uint64_t off = 0; r == kIOReturnSuccess && off < bo->bytes;) {
			uint32_t n = 0;
			uint64_t start = off;
			/* 2026-11-27: each physical segment once, then its 4K pages (a pool buffer is one segment) */
			while (n < SWEET_V2_PAGEBUF && off < bo->bytes) {
				IOByteCount seg = 0;
				addr64_t pa = bo->md->getPhysicalSegment(off, &seg, kIOMemoryMapperNone);
				if (pa == 0 || (pa & 4095) || seg < 4096) {
					r = kIOReturnVMError;
					break;
				}
				for (; seg >= 4096 && n < SWEET_V2_PAGEBUF && off < bo->bytes; n++, off += 4096, pa += 4096, seg -= 4096) {
					fPageBuf[n] = pa;
				}
			}
			if (r == kIOReturnSuccess && sweet_gpu_map_at(rq->iova + start, fPageBuf, n)) {
				r = kIOReturnNoResources;
			}
		}
		if (r == kIOReturnSuccess) {
			bo->iova = rq->iova;
			rp->iova = rq->iova;
		} else if (bo != NULL && bo->iova == 0 && r != kIOReturnBadArgument && r != kIOReturnBusy) {
			sweet_gpu_unmap_at(rq->iova, bo->bytes);
		}
		IOLockUnlock(fLock);
		return r;
	}
	case NativeAdrenoMethodBoFree: {
		V2_IN(NativeAdrenoAbiBoFree);
		IOLockLock(fLock);
		SweetV2BO *bo = v2Find(rq->handle);
		if (bo != NULL) {
			v2Release(bo, "externalMethod:BoFree(4)");
		}
		IOLockUnlock(fLock);
		return bo != NULL ? kIOReturnSuccess : kIOReturnBadArgument;
	}
	case NativeAdrenoMethodBoCpuMap: {
		V2_IN(NativeAdrenoAbiBoCpuMap);
		V2_OUT(NativeAdrenoAbiBoCpuMapReply);
		IOLockLock(fLock);
		SweetV2BO *bo = v2Find(rq->handle);
		IOReturn r = bo == NULL || bo->imported ? kIOReturnBadArgument : kIOReturnSuccess;
		if (r == kIOReturnSuccess) {
			rp->token = (uint32_t)rq->handle;       /* clientMemoryForType type */
			rp->bytes = bo->md->getLength();
		}
		IOLockUnlock(fLock);
		return r;
	}
	case NativeAdrenoMethodBoCpuUnmap:
		return kIOReturnSuccess;        /* the mapping is the client's (IOConnectUnmapMemory64) */
	case NativeAdrenoMethodSubmit: {
		/*
		 * ABI 1 records hold 16 buffers (416 bytes); ABI 2 (UniXNU Adreno740/NativeAdrenoABI.h) holds 128
		 * (32 + 24 * 128 = 3104 bytes: the first iOS 26 submits failed 0xe00002c2 on the size). Same header, same
		 * buffer records; the backend takes up to 128 IBs a job.
		 */
		enum { SubmitMax2 = 128 };
		if (in == NULL || (inSize != sizeof(NativeAdrenoAbiSubmit) &&
		    inSize != __builtin_offsetof(NativeAdrenoAbiSubmit, buffers) + SubmitMax2 * sizeof(NativeAdrenoAbiSubmitBuffer))) {
			return kIOReturnBadArgument;
		}
		const NativeAdrenoAbiSubmit *rq = (const NativeAdrenoAbiSubmit *)in;
		const uint32_t maxBuffers = inSize == sizeof(NativeAdrenoAbiSubmit) ? NativeAdrenoAbiMaxBuffers : SubmitMax2;
		V2_OUT(NativeAdrenoAbiSubmitReply);
		if (rq->buffer_count == 0 || rq->buffer_count > maxBuffers || rq->reserved) {
			return kIOReturnBadArgument;
		}
		const NativeAdrenoAbiSubmitBuffer *bufs = (const NativeAdrenoAbiSubmitBuffer *)
		    ((const uint8_t *)in + __builtin_offsetof(NativeAdrenoAbiSubmit, buffers));
		uint64_t iova[SubmitMax2];
		uint32_t dw[SubmitMax2];
		for (uint32_t i = 0; i < rq->buffer_count; i++) {
			const NativeAdrenoAbiSubmitBuffer *b = &bufs[i];
			if ((b->bytes & 3) || b->bytes == 0 || b->bytes / 4 > 0xfffff || b->iova < fWinBase ||
			    b->iova + b->bytes > fWinBase + fWinSize) {
				return kIOReturnBadArgument;
			}
			iova[i] = b->iova;
			dw[i] = (uint32_t)(b->bytes / 4);
		}
		if (rq->wait_fence != 0 && sweet_gpu_wait_fence_ns((uint32_t)rq->wait_fence, rq->wait_timeout_ns)) {
			return kIOReturnTimeout;
		}
		bool busy = false;
		uint32_t fence = sweet_gpu_submit_v2(iova, dw, rq->buffer_count, &busy);
		/*
		 * 0174: a full ring is not an error: the GPU is behind (a game plus backboardd plus the display's blits),
		 * and refusing made Turnip declare the device lost. Wait for room, up to 2 s (a hung GPU stays an error).
		 */
		/*
		 * 0176: only with boot-arg sweetmtlringwait=1. With the wait the GPU hung for good in Subway Surfers (UI
		 * frozen, done fence stuck one job into the game's work): off by default again until that is understood.
		 */
		static int ringWait = -1;
		if (ringWait < 0) {
			uint32_t on = 0;
			(void)PE_parse_boot_argn("sweetmtlringwait", &on, sizeof(on));
			ringWait = on != 0;
		}
		for (unsigned waited = 0; ringWait && fence == 0 && busy && waited < 2000; waited++) {
			IOSleep(1);
			fence = sweet_gpu_submit_v2(iova, dw, rq->buffer_count, &busy);
			if (fence != 0 && waited >= 20) {
				IOLog("SWEET MTL: %s waited %u ms for ring space\n", fName, waited + 1);
			}
		}
		if (fence == 0) {
			return busy ? kIOReturnBusy : kIOReturnNotReady;
		}
		fLastFence = fence;
		sweet_mtl_note_submit(proc_selfpid(), fence);  /* 0169 */
		rp->fence = fence;
		if (sweet_gpu_surfgen && !fInManifest) {
			/* writes not listed: every surface may have changed */
			sweet_sg_stats[2]++;
			sweet_sg_move_epoch();
		}
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodWaitFence: {
		V2_IN(NativeAdrenoAbiWaitFence);
		return sweet_gpu_wait_fence_ns((uint32_t)rq->fence, rq->timeout_ns) ? kIOReturnTimeout : kIOReturnSuccess;
	}
	case NativeAdrenoMethodGetTimestamp: {
		V2_OUT(NativeAdrenoAbiTimestamp);
		rp->ticks = sweet_gpu_timestamp();
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodGetStatus: {
		V2_OUT(NativeAdrenoAbiStatus);
		rp->faults = fFaults;           /* no GPU recovery here yet: nothing is lost */
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodSetMetadata:
		return kIOReturnSuccess;        /* only for dma-buf exports, which Darwin has not */
	case NativeAdrenoMethodGetMetadata: {
		V2_OUT(NativeAdrenoAbiMetadata);
		return kIOReturnSuccess;        /* bytes 0 */
	}
	case NativeAdrenoMethodCreateQueue: {
		V2_OUT(NativeAdrenoAbiQueueReply);
		rp->queue = 1;                  /* one ring: every queue is queue 0 */
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodCloseQueue:
		return kIOReturnSuccess;
	case SweetMethodSubmitManifest: {
		if (in == NULL || inSize != SWEET_MANIFEST_BYTES) {
			return kIOReturnBadArgument;
		}
		const SweetAbiManifestTail *m = (const SweetAbiManifestTail *)((const uint8_t *)in + SWEET_SUBMIT2_BYTES);
		fInManifest = true;
		IOReturn r = v2Method(NativeAdrenoMethodSubmit, in, (uint32_t)SWEET_SUBMIT2_BYTES, out, outSize);
		fInManifest = false;
		if (r != kIOReturnSuccess) {
			return r;
		}
		sweet_sg_stats[0]++;
		const bool complete = (m->manifest_flags & 3) == 3 && m->access_count <= 40;
		if (!complete) {
			sweet_sg_move_epoch();
			return r;
		}
		sweet_sg_stats[1]++;
		for (uint32_t i = 0; i < m->access_count; i++) {
			const SweetAbiSubmitAccess *a = &m->accesses[i];
			if (!(a->pages_and_flags & (1u << 31))) {
				continue;
			}
			uint64_t key[3] = {}, bytes = 0;
			bool imported = false;
			IOLockLock(fLock);
			SweetV2BO *bo = v2Find(a->handle);
			if (bo != NULL && bo->imported) {
				imported = true;
				bytes = bo->bytes;
				memcpy(key, bo->key_pa, sizeof(key));
			}
			IOLockUnlock(fLock);
			if (imported && (key[0] | key[1] | key[2]) != 0) {
				sweet_sg_write(key, bytes);
			}
		}
		return r;
	}
	case SweetMethodGetSurfaceGen: {
		V2_IN(uint64_t);
		V2_OUT(uint64_t);
		uint64_t key[3] = {}, bytes = 0;
		bool imported = false;
		IOLockLock(fLock);
		SweetV2BO *bo = v2Find(*rq);
		if (bo != NULL && bo->imported) {
			imported = true;
			bytes = bo->bytes;
			memcpy(key, bo->key_pa, sizeof(key));
		}
		IOLockUnlock(fLock);
		*rp = imported && (key[0] | key[1] | key[2]) != 0 ? sweet_sg_query(key, bytes) : 0;
		return kIOReturnSuccess;
	}
	case SweetMethodFramePromise: {
		V2_IN(uint64_t);
		V2_OUT(uint64_t);
#if !XNU_TARGET_OS_OSX
		uint64_t since = ~0ull;                 /* a screen recording reads the surfaces themselves: only finished work for it */
		if (sweet_cap_enc.last != 0) {
			absolutetime_to_nanoseconds(mach_absolute_time() - sweet_cap_enc.last, &since);
		}
		if (fSystem && !strcmp(fName, "backboardd") && since > 2000000000ull && sweet_fb_frame_surface((uint32_t)*rq)) {
			if (*rq >> 63) {
				*rp = 1;
				return kIOReturnSuccess;
			}
			if (__atomic_load_n(&sweet_frame_pid, __ATOMIC_ACQUIRE) != fPid) {      /* a new render server: what the last one owed is void */
				__atomic_store_n(&sweet_frame_kept, __atomic_load_n(&sweet_frame_promised, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
				__atomic_store_n(&sweet_frame_pid, fPid, __ATOMIC_RELEASE);
			}
			uint32_t t = __atomic_add_fetch(&sweet_frame_promised, 1, __ATOMIC_ACQ_REL);
			if (t == 0) {
				t = __atomic_add_fetch(&sweet_frame_promised, 1, __ATOMIC_ACQ_REL);
			}
			*rp = t;
		}
#endif
		return kIOReturnSuccess;
	}
	case SweetMethodFrameKept: {
		V2_IN(uint64_t);
		const uint32_t t = (uint32_t)*rq;
		uint32_t k = __atomic_load_n(&sweet_frame_kept, __ATOMIC_ACQUIRE);
		if (t == 0 || fPid != __atomic_load_n(&sweet_frame_pid, __ATOMIC_ACQUIRE) ||
		    (int32_t)(t - __atomic_load_n(&sweet_frame_promised, __ATOMIC_ACQUIRE)) > 0) {
			return kIOReturnBadArgument;
		}
		while ((int32_t)(t - k) > 0 && !__atomic_compare_exchange_n(&sweet_frame_kept, &k, t, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		}
		sweet_fb_frame_kept();
		return kIOReturnSuccess;
	}
	case 17:        /* ABI 2 SetPriority {u32 foreground, u32 background}: one ring here, accepted */
	case 18:        /* ABI 2 Note {kind, count, words[30]}: diagnostics only */
		return kIOReturnSuccess;
	default:
		return kIOReturnUnsupported;
	}
#undef V2_IN
#undef V2_OUT
}
#endif /* SWEET */

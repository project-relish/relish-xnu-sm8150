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
#include <pexpert/pexpert.h>
#include "SweetGPUABI.h"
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
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_cap_mb, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_cap_mb, 0,
    "GPU pool a non-system process may hold, MB (0 = no cap)");
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_surfgen, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpu_surfgen, 0,
    "offer GPU submit manifests and surface write generations to processes that open the GPU from now on: 1, 0 = off");
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_surfgen_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_sg_stats, "A", "surface write generations: manifests, plain submits, writes, epoch moves, queries");
#define SWEET_V2_MAX_BOS        65536
#define SWEET_V2_PAGEBUF        1024            /* 4K pages per sweet_gpu_map_at call */
/* 0148: GPU VA is 64 GB now (sweet_gpu.c GVA_USER_END) */
#define SWEET_V2_WIN_SYSTEM     0x100000000ull  /* backboardd, SpringBoard: 4 GB (every app's layers) */
#define SWEET_V2_WIN_WEBKIT     0x80000000ull   /* WebKit's processes: 2 GB (pool buffers plus every imported page tile) */
#define SWEET_V2_WIN_CLIENT     0x40000000ull   /* everyone else: 1 GB */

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
	bool fSystem;                   /* backboardd / SpringBoard: no pool cap, and the reserve is theirs */
	uint32_t fFailLogs;             /* 0174: failed methods logged */
	int fPid;                       /* 2026-11-15: for the GPU pool census */
	bool fInManifest;               /* 2026-12-07: the submit being run came with a manifest (method 19) */

	bool v2PoolAllowed(uint64_t len);
	void v2PoolUnreserve(uint64_t bytes);
public:
	void censusLine(uint64_t *listed);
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
	fSystem = !strcmp(fName, "backboardd") || !strcmp(fName, "SpringBoard");
	/*
	 * mtl2 run 3: Safari's GPU process ran out of 256 MB with 130 MB of buffers and ~8 MB tiles
	 * (OutOfMemory(Device)); run 4: WebContent too, once it draws the pages itself
	 */
	fWinSize = fSystem ? SWEET_V2_WIN_SYSTEM : !strncmp(fName, "com.apple.WebKit.", 17) ? SWEET_V2_WIN_WEBKIT :
	    SWEET_V2_WIN_CLIENT;
	if (fLock == NULL || fBO == NULL || fPageBuf == NULL || sweet_gpu_window_alloc(fWinSize, &fWinBase)) {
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
 * (default 256), which stay for backboardd and SpringBoard. A refused buffer is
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

IOReturn
SweetAcceleratorUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

void
SweetAcceleratorUserClient::free(void)
{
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
	sweet_census_remove(this);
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
			z->md->release();
			sweet_gpu_pool_free(pa, len);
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
		md->release();
		sweet_gpu_pool_free(pa, len);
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
		rp->input_bits = 36;            /* the GPU context's TCR T0SZ = 28 (sweet_gpu.c stage 7, 0148) */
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
		if (sweet_gpu_pool_alloc(len, &pa)) {
			sweet_census_log("no run of free pool chunks that long");
			v2PoolUnreserve(len);
			return kIOReturnNoMemory;
		}
		IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(pa, len, kIODirectionInOut);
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
			md->release();
			sweet_gpu_pool_free(pa, len);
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

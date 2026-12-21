/*
 * Read-only APFS probe media backed by the GPT partition named "macos".
 * This is an opt-in second disk; the BSD rd=ufsroot0 HFS+ path is untouched.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOBlockStorageDriver.h>
#include <IOKit/storage/IOMedia.h>
#include <IOKit/storage/IOStorage.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <mach/vm_map.h>
#include <kern/debug.h>
#include <sys/errno.h>
#include <libkern/libkern.h>

#if defined(ARM64_BOARD_CONFIG_SWEET) /* 2026-12-08: macOS on SWEET roots on APFS like iOS */

/*
 * A prelinked APFS import that has no 12377 provider is redirected here by
 * the offline sparse-prelink builder.  Keep this ABI C-callable and present
 * in the unstripped kernel so each generated per-target thunk can pass the
 * original target and its caller without relying on PAC or a GOT lookup.
 */
extern "C" __attribute__((used, noinline, noreturn)) void
sweet_apfs_unmapped_import_panic(uint64_t target, uint64_t caller)
{
	panic("SWEET APFS: unresolved import target=%#llx caller=%#llx",
	    (unsigned long long)target, (unsigned long long)caller);
}

#if !XNU_TARGET_OS_OSX /* 2026-12-08: iOS layout only; macOS builds IOStorageFamily in its macOS variant */
static_assert(sizeof(IOStorage) == 144, "IOStorageFamily-331 IOStorage ABI size mismatch");
static_assert(sizeof(IOMedia) == 208, "IOStorageFamily-331 IOMedia ABI size mismatch");
static_assert(sizeof(IOBlockStorageDevice) == 144, "IOStorageFamily-331 IOBlockStorageDevice ABI size mismatch");
#endif

extern "C" int sweet_ufs_partition_size_bytes(const char *, uint64_t *);
extern "C" int sweet_ufs_read_partition(const char *, uint64_t, uint32_t, void **);
extern "C" void sweet_ufs_free_partition_buffer(void *, uint32_t);
extern "C" int sweet_ufs_write_partition(const char *, uint64_t, uint32_t, const void *);
extern "C" int sweet_ufs_sync(void);
/* 2026-12-07 (APFS root): the root device (ufsroot partition or root file) as the APFS disk */
extern "C" int sweet_ufs_root_io(uint64_t off, uint32_t count, void *kbuf, int write);
extern "C" uint64_t sweet_ufs_size_bytes(void);
/* 2026-12-21: the root's fast path (bsd/dev/sweet_ufs.c): DMA straight to the request's pages, several commands in
 * flight, completion on the sweet_ufs thread. ENOTSUP: not taken, use sweet_ufs_root_io. */
struct sweet_ufs_seg {
	uint64_t pa;
	uint32_t len;
	uint32_t pad;
};
extern "C" int sweet_ufs_root_dma(uint64_t off, uint32_t count, const struct sweet_ufs_seg *segs, uint32_t nsegs,
    int write, void (*done)(void *ctx, int error), void *ctx);
static bool gSweetAPFSRoot;
extern "C" void sweet_root_status(const char *fmt, ...);
/* 2026-12-07: 4 KiB blocks (the UFS device block). With 512-byte sectors a read at a 512-byte offset inside a
 * 4 KiB block returned the block's start; writes need exact addressing. */
#define SAPFS_BLOCK 4096u
extern "C" void sweet_log_sync(uint32_t ms);

/* 2026-12-07: the probe resets the phone without a panic; put every trace line on the ios27 partition
 * before taking the next step (the ring writer otherwise loses the last second). */
/* 2026-12-07: not for the APFS root, where every sync (up to 1.5 s) slowed the root lookup to minutes. */
#define SAPFS_SYNC() do { if (!gSweetAPFSRoot) sweet_log_sync(1500); } while (0)
static uint32_t gSweetAPFSReads;
/* 2026-12-07: shown by the repeating SWEET ROOT status line (bsd/dev/sweet_ufs.c) */
extern "C" { uint32_t sweet_apfs_io_count; uint64_t sweet_apfs_io_last; }

static const char kSweetAPFSHint[] = "7C3457EF-0000-11AA-AA11-00306543ECAC";
static uint64_t gSweetAPFSBytes;

class SweetAPFSDisk : public IOBlockStorageDevice {
	OSDeclareDefaultStructors(SweetAPFSDisk);
public:
	IOReturn doEjectMedia() override { return kIOReturnNotPermitted; }
	IOReturn doFormatMedia(UInt64) override { return kIOReturnNotPermitted; }
	UInt32 doGetFormatCapacities(UInt64 *caps, UInt32 count) const override {
		if (caps && count) caps[0] = gSweetAPFSBytes;
		return 1;
	}
	char *getVendorString() override { return (char *)"SWEET"; }
	char *getProductString() override { return (char *)"APFS Probe"; }
	char *getRevisionString() override { return (char *)"1"; }
	char *getAdditionalDeviceInfoString() override {
		return (char *)(gSweetAPFSRoot ? "iOS root container (ufsroot0)" : "macos GPT partition (APFS test)");
	}
	IOReturn reportBlockSize(UInt64 *v) override { if (!v) return kIOReturnBadArgument; *v = SAPFS_BLOCK; return kIOReturnSuccess; }
	IOReturn reportEjectability(bool *v) override { if (!v) return kIOReturnBadArgument; *v = false; return kIOReturnSuccess; }
	IOReturn reportMaxValidBlock(UInt64 *v) override { if (!v || !gSweetAPFSBytes) return kIOReturnBadArgument; *v = gSweetAPFSBytes / SAPFS_BLOCK - 1; return kIOReturnSuccess; }
	IOReturn reportMediaState(bool *present, bool *changed = 0) override {
		/* Fixed media must not generate a change event on every driver poll. */
		if (!present) return kIOReturnBadArgument;
		*present = true;
		if (changed) *changed = false;
		return kIOReturnSuccess;
	}
	IOReturn reportRemovability(bool *v) override { if (!v) return kIOReturnBadArgument; *v = false; return kIOReturnSuccess; }
	IOReturn reportWriteProtection(bool *v) override { if (!v) return kIOReturnBadArgument; *v = false; return kIOReturnSuccess; }
	IOReturn doSynchronize(UInt64, UInt64, IOStorageSynchronizeOptions) override { return sweet_ufs_sync() ? kIOReturnIOError : kIOReturnSuccess; }
	IOReturn doAsyncReadWrite(IOMemoryDescriptor *, UInt64, UInt64, IOStorageAttributes *, IOStorageCompletion *) override;
};
OSDefineMetaClassAndStructors(SweetAPFSDisk, IOBlockStorageDevice);

class SweetAPFSMediaDriver : public IOBlockStorageDriver {
	OSDeclareDefaultStructors(SweetAPFSMediaDriver);
public:
	IOMedia *instantiateMediaObject(UInt64 base, UInt64 size, UInt32 blockSize, char *name) override {
		kprintf("SWEET APFS TRACE: disk24 media candidate name=%s base=%llu size=%llu block=%u\n",
		    name ? name : "(unnamed)", base, size, blockSize); SAPFS_SYNC();
		IOMedia *media = IOBlockStorageDriver::instantiateMediaObject(base, size, blockSize, name);
		if (media) {
			/* APFS root: the whole disk is disk0, as on an iPhone (MobileGestalt's capacity reads disk0). */
			const unsigned long long unit = gSweetAPFSRoot ? 0 : 24;
			media->setProperty(kIOMediaContentHintKey, kSweetAPFSHint);
			media->setProperty(kIOMediaContentKey, kSweetAPFSHint);
			/* Stable physical-store ID; repeated media-change reports had cleared it in DA. */
			if (gSweetAPFSRoot) {
				media->setProperty(kIOMediaUUIDKey, "17DD0CA8-0F58-4C7F-9FFF-975DC3300617");
			}
			media->setProperty(kIOBSDNameKey, gSweetAPFSRoot ? "disk0" : "disk24");
			media->setProperty(kIOBSDUnitKey, unit, 32);
			kprintf("SWEET APFS TRACE: disk24 IOMedia published name=%s base=%llu size=%llu\n",
			    name ? name : "(unnamed)", base, size); SAPFS_SYNC();
		}
		return media;
	}
};
OSDefineMetaClassAndStructors(SweetAPFSMediaDriver, IOBlockStorageDriver);

static bool sweet_apfs_try_fast(IOMemoryDescriptor *buffer, UInt64 block, UInt64 total, bool write,
    IOStorageCompletion *completion, uint32_t nread);

IOReturn
SweetAPFSDisk::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
	IOStorageAttributes *, IOStorageCompletion *completion)
{
	IOReturn result = kIOReturnSuccess;
	const UInt64 nb = gSweetAPFSBytes / SAPFS_BLOCK;
	UInt64 total = nblks * SAPFS_BLOCK;
	UInt64 pos = 0;
	const bool write = buffer && buffer->getDirection() == kIODirectionOut;
	uint32_t nread = ++gSweetAPFSReads;
	sweet_apfs_io_count = nread;
	sweet_apfs_io_last = block;
	if (nread <= 64 || (nread & 255) == 0 || (write && nread <= 256)) {
		kprintf("SWEET APFS TRACE: io #%u %s block=%llu nblks=%llu (4K)\n", nread, write ? "WRITE" : "read", block, nblks);
		SAPFS_SYNC();
	}
	if (!buffer || block > nb || nblks > nb - block || total > buffer->getLength() ||
	    (buffer->getDirection() != kIODirectionIn && buffer->getDirection() != kIODirectionOut)) {
		result = kIOReturnNotPermitted;
	} else if (gSweetAPFSRoot && sweet_apfs_try_fast(buffer, block, total, write, completion, nread)) {
		return kIOReturnSuccess;        /* 2026-12-21: completes on the sweet_ufs thread */
	} else if (gSweetAPFSRoot) {
		/*
		 * 2026-12-07: the bounce chunk is sized to the request (most APFS I/O is 4-64 KiB). It was a 4 MiB
		 * IOMallocData + free for every I/O: a VM allocation per 4 KiB read, and the root ran so slowly that Wi-Fi
		 * (wland) took ~3 minutes to come up instead of <15 s on the HFS root.
		 */
		const UInt32 chunk_bytes = (UInt32)(total > (4u << 20) ? (4u << 20) : (total ? total : SAPFS_BLOCK));
		void *chunk = IOMallocData(chunk_bytes);
		if (chunk == NULL) {
			result = kIOReturnNoMemory;
		}
		while (chunk != NULL && pos < total) {
			UInt32 bytes = (UInt32)((total - pos) > (4u << 20) ? (4u << 20) : (total - pos));
			if (write && buffer->readBytes(pos, chunk, bytes) != bytes) { result = kIOReturnUnderrun; break; }
			int err = sweet_ufs_root_io(block * SAPFS_BLOCK + pos, bytes, chunk, write);
			if (err) {
				sweet_root_status("APFS disk0 io #%u %s failed err=%d at block %llu", nread, write ? "WRITE" : "read",
				    err, block + pos / SAPFS_BLOCK);
				result = kIOReturnIOError;
				break;
			}
			if (!write && buffer->writeBytes(pos, chunk, bytes) != bytes) { result = kIOReturnUnderrun; break; }
			pos += bytes;
		}
		if (chunk != NULL) {
			IOFreeData(chunk, chunk_bytes);
		}
	} else if (!write) {
		while (pos < total) {
			UInt32 bytes = (UInt32)((total - pos) > (4u << 20) ? (4u << 20) : (total - pos));
			void *chunk = NULL;
			int err = sweet_ufs_read_partition("macos", block * SAPFS_BLOCK + pos, bytes, &chunk);
			if (err) { result = kIOReturnIOError; break; }
			UInt64 copied = buffer->writeBytes(pos, chunk, bytes);
			sweet_ufs_free_partition_buffer(chunk, bytes);
			if (copied != bytes) { result = kIOReturnUnderrun; break; }
			pos += bytes;
		}
	} else {
		void *chunk = IOMallocData(4u << 20);
		if (chunk == NULL) {
			result = kIOReturnNoMemory;
		}
		while (chunk != NULL && pos < total) {
			UInt32 bytes = (UInt32)((total - pos) > (4u << 20) ? (4u << 20) : (total - pos));
			if (buffer->readBytes(pos, chunk, bytes) != bytes) { result = kIOReturnUnderrun; break; }
			int err = sweet_ufs_write_partition("macos", block * SAPFS_BLOCK + pos, bytes, chunk);
			if (err) {
				kprintf("SWEET APFS TRACE: io #%u WRITE failed err=%d at block %llu\n", nread, err, block + pos / SAPFS_BLOCK);
				result = kIOReturnIOError;
				break;
			}
			pos += bytes;
		}
		if (chunk != NULL) {
			IOFreeData(chunk, 4u << 20);
		}
	}
	if (nread <= 64 || result != kIOReturnSuccess || (write && nread <= 256)) {
		kprintf("SWEET APFS TRACE: io #%u done result=%#x bytes=%llu\n", nread, result,
		    result == kIOReturnSuccess ? total : pos);
		SAPFS_SYNC();
	}
	IOStorage::complete(completion, result, result == kIOReturnSuccess ? total : pos);
	return kIOReturnSuccess; /* completion has already been delivered */
}

static bool sweet_apfs_attach_disk(const char *what);

#define SAPFS_FAST_SEGS 512u
#define SAPFS_BOUNCE_MAX (1u << 20)
#include <IOKit/IOBufferMemoryDescriptor.h>
extern "C" void sweet_ufs_fast_note(unsigned why);
/* bsd/dev/sweet_ufs.c UF_WHY_*: why a request is not taken (or was bounced), counted for kern.sweet_ufs_stats */
enum { SAPFS_WHY_PREPARE = 8, SAPFS_WHY_BIG, SAPFS_WHY_FRAG, SAPFS_WHY_NOPHYS, SAPFS_WHY_BOUNCED, SAPFS_WHY_BOUNCE_FAIL };

struct SweetAPFSFast {
	IOMemoryDescriptor *buffer;
	IOBufferMemoryDescriptor *bounce;       /* 2026-12-21b: unaligned / fragmented requests up to 1 MiB */
	IOStorageCompletion completion;
	UInt64 total;
	UInt64 block;
	uint32_t nread;
	uint32_t nsegs;
	bool write;
	struct sweet_ufs_seg segs[SAPFS_FAST_SEGS];
};

static void
sweet_apfs_fast_done(void *p, int err)
{
	SweetAPFSFast *f = (SweetAPFSFast *)p;
	IOStorageCompletion completion = f->completion;
	UInt64 total = f->total;
	if (f->bounce) {
		if (!err && !f->write && f->buffer->writeBytes(0, f->bounce->getBytesNoCopy(), total) != total) {
			err = EIO;
		}
		f->bounce->release();
	}
	f->buffer->complete();
	f->buffer->release();
	if (err) {
		sweet_root_status("APFS disk0 io #%u %s failed err=%d at block %llu (fast path)", f->nread,
		    f->write ? "WRITE" : "read", err, f->block);
	}
	IOFreeType(f, SweetAPFSFast);
	IOStorage::complete(&completion, err ? kIOReturnIOError : kIOReturnSuccess, err ? 0 : total);
}

/* true: the request was taken (its completion runs later on the sweet_ufs_cb thread); false: use the polled path */
static bool
sweet_apfs_try_fast(IOMemoryDescriptor *buffer, UInt64 block, UInt64 total, bool write, IOStorageCompletion *completion,
    uint32_t nread)
{
	if (total == 0) {
		return false;
	}
	if (total > (64u << 20)) {
		sweet_ufs_fast_note(SAPFS_WHY_BIG);
		return false;
	}
	if (buffer->prepare() != kIOReturnSuccess) {
		sweet_ufs_fast_note(SAPFS_WHY_PREPARE);
		return false;
	}
	SweetAPFSFast *f = IOMallocType(SweetAPFSFast);
	if (!f) {
		buffer->complete();
		return false;
	}
	uint32_t n = 0;
	unsigned why = 0;                       /* 0: the pages themselves can be the DMA target */
	for (UInt64 off = 0; off < total;) {
		IOByteCount len = 0;
		addr64_t pa = buffer->getPhysicalSegment(off, &len, kIOMemoryMapperNone);
		if (!pa || !len) {
			why = SAPFS_WHY_NOPHYS;
			break;
		}
		if (len > total - off) {
			len = (IOByteCount)(total - off);
		}
		if (n && f->segs[n - 1].pa + f->segs[n - 1].len == pa && (uint64_t)f->segs[n - 1].len + len <= UINT32_MAX) {
			f->segs[n - 1].len += (uint32_t)len;
		} else if (n < SAPFS_FAST_SEGS && len <= UINT32_MAX) {
			f->segs[n].pa = pa;
			f->segs[n].len = (uint32_t)len;
			f->segs[n].pad = 0;
			n++;
		} else {
			why = SAPFS_WHY_FRAG;
			break;
		}
		off += len;
	}
	if (!why) {
		for (uint32_t i = 0; i < n; i++) {
			if ((f->segs[i].pa & 63) || (f->segs[i].len & 63)) {
				why = SAPFS_WHY_BOUNCED;       /* not 64-byte aligned: the host's DMA and the CPU caches would collide */
				break;
			}
		}
	}
	f->bounce = NULL;
	if (why) {
		/* a physically contiguous bounce buffer: one segment, page aligned */
		IOBufferMemoryDescriptor *b = total <= SAPFS_BOUNCE_MAX ?
		    IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous,
		    total, 0x0000000FFFFFF000ULL) : NULL;
		IOByteCount blen = 0;
		addr64_t bpa = b ? b->getPhysicalSegment(0, &blen, kIOMemoryMapperNone) : 0;
		if (!b || !bpa || blen < total || (write && buffer->readBytes(0, b->getBytesNoCopy(), total) != total)) {
			if (b) {
				b->release();
			}
			sweet_ufs_fast_note(why == SAPFS_WHY_BOUNCED ? SAPFS_WHY_BOUNCE_FAIL : why);
			IOFreeType(f, SweetAPFSFast);
			buffer->complete();
			return false;
		}
		f->bounce = b;
		f->segs[0].pa = bpa;
		f->segs[0].len = (uint32_t)total;
		f->segs[0].pad = 0;
		n = 1;
		sweet_ufs_fast_note(SAPFS_WHY_BOUNCED);
	}
	f->buffer = buffer;
	f->completion = *completion;
	f->total = total;
	f->block = block;
	f->nread = nread;
	f->nsegs = n;
	f->write = write;
	buffer->retain();
	int err = sweet_ufs_root_dma(block * SAPFS_BLOCK, (uint32_t)total, f->segs, n, write, sweet_apfs_fast_done, f);
	if (err == 0) {
		return true;
	}
	if (f->bounce) {
		f->bounce->release();
	}
	buffer->release();
	buffer->complete();
	IOFreeType(f, SweetAPFSFast);
	if (err == ENOTSUP) {
		return false;
	}
	sweet_root_status("APFS disk0 io #%u %s refused err=%d at block %llu (fast path)", nread, write ? "WRITE" : "read",
	    err, block);
	IOStorage::complete(completion, kIOReturnIOError, 0);
	return true;
}

/*
 * 2026-12-07: APFS root. Called from IOFindBSDRoot (iokit/bsddev/IOKitBSDInit.cpp) when the ufsroot0 device
 * (partition or root file) holds an APFS container: the same disk -> driver -> IOMedia chain as the test, on the
 * root device, published synchronously; IOFindBSDRoot then waits for the AppleAPFSVolume and roots on it.
 */
extern "C" int
sweet_apfs_root_publish(void)
{
	gSweetAPFSRoot = true;
	gSweetAPFSBytes = sweet_ufs_size_bytes();
	sweet_root_status("APFS disk0: %llu MiB container, attaching", gSweetAPFSBytes >> 20); SAPFS_SYNC();
	if (gSweetAPFSBytes < (1u << 20)) {
		return ENXIO;
	}
	return sweet_apfs_attach_disk("root") ? 0 : EIO;
}

static void
sweet_apfs_test_publish(thread_call_param_t, thread_call_param_t)
{
	uint32_t enabled = 0;
	if (!PE_parse_boot_argn("sweetapfstest", &enabled, sizeof(enabled)) || enabled != 1) return;
	if (gSweetAPFSRoot) return;     /* the root container is the APFS disk; no second (test) disk */
	kprintf("SWEET APFS TRACE: sda24 provider publish begin partition=macos\n"); SAPFS_SYNC();
	int err = sweet_ufs_partition_size_bytes("macos", &gSweetAPFSBytes);
	if (err || gSweetAPFSBytes < (1u << 20)) {
		kprintf("SWEET APFS TRACE: sda24 provider publish FAILED err=%d bytes=%llu\n", err, gSweetAPFSBytes); SAPFS_SYNC();
		IOLog("SWEET APFS TEST: no usable macos partition (err=%d bytes=%llu)\n", err, gSweetAPFSBytes);
		return;
	}
	sweet_apfs_attach_disk("macos");
}

static bool
sweet_apfs_attach_disk(const char *what)
{
	SweetAPFSDisk *disk = new SweetAPFSDisk;
	SweetAPFSMediaDriver *driver = new SweetAPFSMediaDriver;
	if (!disk || !driver || !disk->init(NULL) || !driver->init(NULL)) {
		(gSweetAPFSRoot ? sweet_root_status("APFS disk0: object allocation/init failed") : (void)printf("SWEET APFS: object allocation/init failed\n"));
		OSSafeReleaseNULL(disk); OSSafeReleaseNULL(driver); return false;
	}
	disk->setProperty("Vendor Name", "SWEET");
	disk->setProperty("Product Name", gSweetAPFSRoot ? "APFS Root" : "APFS Probe");
	disk->setProperty("Physical Block Size", (unsigned long long)SAPFS_BLOCK, 32);
	disk->setProperty("Medium Type", "Solid State");
	if (!disk->attach(IOService::getResourceService()) || !disk->start(IOService::getResourceService())) {
		kprintf("SWEET APFS TRACE: sda24 provider start FAILED\n"); SAPFS_SYNC();
		(gSweetAPFSRoot ? sweet_root_status("APFS disk0: disk start failed") : (void)printf("SWEET APFS: disk start failed\n"));
		disk->release(); driver->release(); return false;
	}
	kprintf("SWEET APFS TRACE: sda24 IOBlockStorageDevice ready bytes=%llu read-write, 4K blocks\n", gSweetAPFSBytes); SAPFS_SYNC();
	kprintf("SWEET APFS TRACE: IOStorage provider publish sda24 begin\n"); SAPFS_SYNC();
	/* 2026-12-07: not disk->registerService(): with IOStorageFamily loaded as a kext, its stock
	 * IOBlockStorageDriver matched the bare disk first, opened it and made an un-hinted IOMedia (our driver's
	 * start then failed). Only our driver attaches; it registers the hinted IOMedia itself. */
	kprintf("SWEET APFS TRACE: IOStorage provider publish sda24 end\n"); SAPFS_SYNC();
	kprintf("SWEET APFS TRACE: APFS container/volume probe begin disk24 content=%s\n", kSweetAPFSHint); SAPFS_SYNC();
	if (!driver->attach(disk) || !driver->start(disk)) {
		kprintf("SWEET APFS TRACE: IOBlockStorageDriver attach/start FAILED\n"); SAPFS_SYNC();
		(gSweetAPFSRoot ? sweet_root_status("APFS disk0: IOBlockStorageDriver start failed") : (void)printf("SWEET APFS: IOBlockStorageDriver start failed\n"));
		driver->release(); disk->release(); return false;
	}
	IOLog("SWEET APFS TEST: read-only IOBlockStorageDevice -> IOBlockStorageDriver -> IOMedia; %llu MiB, Content Hint %s\n",
	    gSweetAPFSBytes >> 20, kSweetAPFSHint);
	kprintf("SWEET APFS TRACE: IOBlockStorageDriver start returned; SAPFS_SYNC(); waiting for APFS probe/match\n");
	driver->release(); disk->release();
	if (gSweetAPFSRoot) sweet_root_status("APFS disk0 attached, waiting for APFS to match it"); else printf("SWEET APFS: %s disk attached\n", what); SAPFS_SYNC();
	return true;
}

extern "C" void sweet_kstack_watch_start(void);

extern "C" void
sweet_apfs_test_start(void)
{
	uint32_t enabled = 0;
	if (!PE_parse_boot_argn("sweetapfstest", &enabled, sizeof(enabled)) || enabled != 1) return;
	sweet_kstack_watch_start();   /* 2026-12-07: stacks of threads stuck in APFS / umount, every 10 s */
	thread_call_t call = thread_call_allocate(sweet_apfs_test_publish, NULL);
	if (!call) { IOLog("SWEET APFS TEST: could not allocate publish call\n"); return; }
	uint64_t deadline;
	clock_interval_to_deadline(5, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(call, deadline);
}

#endif /* !XNU_TARGET_OS_OSX && ARM64_BOARD_CONFIG_SWEET */

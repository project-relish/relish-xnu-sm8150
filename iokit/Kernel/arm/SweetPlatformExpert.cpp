/*
 * Minimal device-tree platform expert for Redmi Note 10 Pro (sweet).
 * Uses XNU's normal platform, power-domain and nub initialization. Hardware
 * interrupt and power-management services are supplied by separate drivers.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/libkern.h>

class SweetPlatformExpert : public IODTPlatformExpert {
	OSDeclareDefaultStructors(SweetPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void processTopLevel(IORegistryEntry *root) APPLE_KEXT_OVERRIDE;
	const char *deleteList(void) APPLE_KEXT_OVERRIDE;
	const char *excludeList(void) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetPlatformExpert, IODTPlatformExpert);

bool
SweetPlatformExpert::start(IOService *provider)
{
	IOLog("SWEET: starting device-tree platform expert\n");
	if (!IODTPlatformExpert::start(provider)) {
		return false;
	}
	registerService();
	IOLog("SWEET: platform expert registered\n");
	return true;
}

const char *
SweetPlatformExpert::deleteList(void)
{
	return "()";
}

const char *
SweetPlatformExpert::excludeList(void)
{
	return "('chosen', 'defaults', 'cpus', 'options')";
}

#if XNU_TARGET_OS_OSX
/*
 * IODTNVRAM reads its image from /chosen, as iBoot leaves it: nvram-bank-size/-count/-current-bank and
 * nvram-proxy-data (2026-11-20: without them "IONVRAMCHRPHandler creation failed" panics; the CHRP handler also needs a
 * valid image, it reads the partitions from it). One 64 KiB v1 bank, empty: the Apple "nvram" header, a "common"
 * partition up to 32 KiB and a "system" partition of 32 KiB, adler32 as IONVRAMCHRPHandler.cpp checks it.
 */
#define SWEET_NVRAM_BANK 0x10000u

static uint8_t
sweet_chrp_cksum(const uint8_t *hdr)
{
	uint16_t sum = hdr[0];
	for (int i = 2; i < 16; i++) {
		sum += hdr[i];
	}
	while (sum > 0xff) {
		sum = (sum & 0xff) + (sum >> 8);
	}
	return (uint8_t)sum;
}

static void
sweet_chrp_part(uint8_t *at, uint8_t sig, uint32_t bytes, const char *name)
{
	uint16_t len = (uint16_t)(bytes / 16);
	at[0] = sig;
	memcpy(at + 2, &len, sizeof(len));
	strlcpy((char *)at + 4, name, 12);
	at[1] = sweet_chrp_cksum(at);
}

static void
sweet_nvram_chosen(IORegistryEntry *rootEntry)
{
	IORegistryEntry *chosen = rootEntry->childFromPath("chosen", gIODTPlane);
	if (chosen == NULL) {
		return;
	}
	OSObject *have = chosen->copyProperty("nvram-proxy-data");
	if (have != NULL) {
		have->release();
		chosen->release();
		return;
	}
	uint8_t *img = (uint8_t *)IOMallocZeroData(SWEET_NVRAM_BANK);
	if (img != NULL) {
		sweet_chrp_part(img, 0x5a, 0x20, "nvram");                       /* Apple header: 16 + adler + generation */
		uint32_t generation = 1;
		memcpy(img + 20, &generation, sizeof(generation));
		sweet_chrp_part(img + 0x20, 0x70, 0x8000 - 0x20, "common");
		sweet_chrp_part(img + 0x8000, 0x70, 0x8000, "system");
		uint32_t lo = 1, hi = 0;
		for (uint32_t i = 20; i < SWEET_NVRAM_BANK; i++) {              /* adler32 from the generation field on */
			lo = (lo + img[i]) % 65521u;
			hi = (hi + lo) % 65521u;
		}
		uint32_t adler = (hi << 16) | lo;
		memcpy(img + 16, &adler, sizeof(adler));
		OSData *d = OSData::withBytes(img, SWEET_NVRAM_BANK);
		if (d != NULL) {
			chosen->setProperty("nvram-proxy-data", d);
			d->release();
		}
		IOFreeData(img, SWEET_NVRAM_BANK);
	}
	uint32_t v[3] = { SWEET_NVRAM_BANK, 1, 0 };
	const char *keys[3] = { "nvram-bank-size", "nvram-bank-count", "nvram-current-bank" };
	for (int i = 0; i < 3; i++) {
		OSData *d = OSData::withBytes(&v[i], sizeof(v[i]));
		if (d != NULL) {
			chosen->setProperty(keys[i], d);
			d->release();
		}
	}
	chosen->release();
}
#endif /* XNU_TARGET_OS_OSX */

void
SweetPlatformExpert::processTopLevel(IORegistryEntry *rootEntry)
{
	/*
	 * The stock implementation requires an Apple NVRAM /options node.
	 * SWEET has no NVRAM controller; publish real CPU/device nodes without
	 * inventing one. createNubs adds the topology's logical CPU/cluster IDs.
	 */
#if XNU_TARGET_OS_OSX
	/*
	 * 2026-11-20, macOS 27: kernelmanagerd and kmutil stop at once with "NVRAM.swift:123: Fatal error: NVRAM isn't
	 * supported on this system" when IODeviceTree:/options is missing. Give macOS the stock NVRAM object on an empty
	 * /options node: publishNVRAM -> IOPlatformExpertDevice::createNVRAM -> IODTNVRAM. There is no NVRAM controller,
	 * so variables live in memory only and are gone at the next boot. iOS keeps running without /options.
	 */
	sweet_nvram_chosen(rootEntry);
	if (IORegistryEntry *existing = rootEntry->childFromPath("options", gIODTPlane)) {
		existing->release();
	} else {
		IORegistryEntry *options = new IORegistryEntry;
		if (options != NULL && options->init()) {
			options->setName("options");
			options->attachToParent(rootEntry, gIODTPlane);
		}
		OSSafeReleaseNULL(options);
	}
	publishNVRAM();	/* IODTPlatformExpert's own dtNVRAM is private and stays NULL: its readNVRAM* helpers say unsupported */
#endif /* XNU_TARGET_OS_OSX */
	IORegistryEntry *cpus = rootEntry->childFromPath("cpus", gIODTPlane);
	if (cpus != NULL) {
		createNubs(this, IODTFindMatchingEntries(cpus, kIODTExclusive, NULL));
		cpus->release();
	}
	createNubs(this, IODTFindMatchingEntries(rootEntry, kIODTExclusive, excludeList()));

	/*
	 * No AppleARMIO driver publishes the /arm-io children: do it here so
	 * built-in drivers (the display, AppleCLCD) can match them. The GIC is
	 * driven by the platform code and gets no nub. The nubs hang off this
	 * platform expert: IOPlatformDevice::compareName asks its provider.
	 * (Forward-ported from the iOS 16 kernel.)
	 */
	IORegistryEntry *armio = rootEntry->childFromPath("arm-io", gIODTPlane);
	if (armio != NULL) {
		createNubs(this, IODTFindMatchingEntries(armio, kIODTExclusive, "('gic')"));

		/*
		 * The Bluetooth UART service is a child of uart1 in Apple's device tree,
		 * not a top-level /arm-io child. The hardware UART driver normally
		 * publishes that child as an IOService nub. SWEET has no such driver, so
		 * publish the service explicitly; bluetoothd's Marconi lookup otherwise
		 * reports that it cannot match a Bluetooth service even when a flattened
		 * /arm-io/bluetooth IOPlatformDevice exists.
		 */
		IORegistryEntry *uart1 = armio->childFromPath("uart1", gIODTPlane);
		if (uart1 != NULL) {
			createNubs(this, IODTFindMatchingEntries(uart1, kIODTExclusive, NULL));
			uart1->release();
		}
		armio->release();
	}
}

/*
 * hw.target / hw.product come from IODTPlatformExpert: the first root
 * "compatible" string and "model" in the ADT (iPhone15,2 for iOS 26),
 * which is what the iPhone userland (MobileGestalt) expects. The earlier
 * "sweet" / "Redmi Note 10 Pro" overrides are gone for that reason.
 */

/*
 * 2026-11-26: /dev/pmem PMEM_MAP (bsd/dev/sweet_pmem.c). Maps physical memory the kernel does not manage
 * (registers, carve-outs, the wland/adspd pools) into the calling process as device memory, the same attributes
 * /dev/pmem's own windows use (VM_WIMG_IO), so wland/adspd/btbridge read and write it with plain loads and stores
 * instead of one pread/pwrite per access (~48,000 system calls a second at idle). The IOMemoryMap is kept here,
 * with the pid; maps of processes that are gone are released when a new map is asked for.
 */
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <sys/proc.h>
#include <sys/errno.h>

#define SWEET_UMAPS 256
static struct {
	int pid;
	IOMemoryMap *map;
} sweet_umaps[SWEET_UMAPS];
static IOLock *sweet_umap_lock;

extern "C" int sweet_pmem_map_user(uint64_t pa, uint64_t size, uint64_t *uaddr);

extern "C" int
sweet_pmem_map_user(uint64_t pa, uint64_t size, uint64_t *uaddr)
{
	if (sweet_umap_lock == NULL) {
		IOLock *l = IOLockAlloc();
		if (!OSCompareAndSwapPtr(NULL, l, (void * volatile *)&sweet_umap_lock)) {
			IOLockFree(l);
		}
	}
	IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(pa, size, kIODirectionInOut, TASK_NULL);
	if (md == NULL) {
		return ENOMEM;
	}
	IOMemoryMap *map = md->createMappingInTask(current_task(), 0, kIOMapAnywhere | kIOMapInhibitCache);
	md->release();
	if (map == NULL) {
		return ENOMEM;
	}
	int pid = proc_selfpid(), slot = -1;
	IOLockLock(sweet_umap_lock);
	for (int i = 0; i < SWEET_UMAPS; i++) {
		if (sweet_umaps[i].map != NULL) {
			proc_t p = proc_find(sweet_umaps[i].pid);
			if (p == NULL) {
				sweet_umaps[i].map->release();
				sweet_umaps[i].map = NULL;
			} else {
				proc_rele(p);
			}
		}
		if (sweet_umaps[i].map == NULL && slot < 0) {
			slot = i;
		}
	}
	if (slot >= 0) {
		sweet_umaps[slot].pid = pid;
		sweet_umaps[slot].map = map;
	}
	IOLockUnlock(sweet_umap_lock);
	if (slot < 0) {
		map->release();
		return ENOSPC;
	}
	*uaddr = map->getAddress();
	return 0;
}

#endif /* SWEET */

/*
 * SWEET, macOS 27 only: a stand-in for IOHIDFamily's IOHIDSystem (2026-11-20).
 *
 * WindowServer (SkyLight) starts with "IOHIDSystem not found e00002be / Cannot open the HID and display/cursor
 * system." and exits 1 when no IOHIDSystem service exists. On a Mac that class comes from the IOHIDFamily kext; iOS
 * has no such class and this kernel has no kexts. This file publishes a service of that name and answers what the
 * classic event-driver interface (IOKit/hidsystem/IOHIDShared.h) offers:
 *
 *   IOServiceOpen types kIOHIDServerConnectType (0), kIOHIDParamConnectType (1), kIOHIDEventSystemConnectType (3):
 *     one user client class; every external method is accepted (scalar and structure outputs zeroed) and the first
 *     calls per selector are logged ("SWEET HIDSystem: ...") so the next round can see what WindowServer asks for.
 *   clientMemoryForType(kIOHIDGlobalMemory): the shared EvOffsets + EvGlobals block, initialized as
 *     IOHIDSystem::initShmem does (version, structSize, the low-level event queue's free list).
 *   setProperties (HIDParameters): accepted.
 *
 * No events are posted yet; touch as a pointer comes later through this object.
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_SWEET) && XNU_TARGET_OS_OSX

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSContainers.h>
#include "IOHIDShared.h"

extern "C" void proc_selfname(char *buf, int size);

#define SWEET_HIDSYS_PRIVATE_SHMEM  4096u       /* the drivers' zone after EvGlobals (screens register into it) */

class IOHIDSystem : public IOService {
	OSDeclareDefaultStructors(IOHIDSystem);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
	    IOUserClient **handler) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
	IOBufferMemoryDescriptor *shmem(void);
private:
	IOBufferMemoryDescriptor *fShmem;
};

class SweetHIDSystemUserClient : public IOUserClient {
	OSDeclareDefaultStructors(SweetHIDSystemUserClient);
public:
	bool init(IOHIDSystem *owner, task_t task, UInt32 type);
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
	virtual IOService *getService(void) APPLE_KEXT_OVERRIDE;
private:
	IOHIDSystem *fOwner;
	UInt32 fType;
};

OSDefineMetaClassAndStructors(IOHIDSystem, IOService);

/*
 * HID parameters with a Mac's defaults (IOKit/hidsystem/IOHIDParameter.h). IOKit's IOHIDCopyCFTypeParameter
 * (NXClickTime, IOHIDGetParameter, ...) reads the IOHIDSystem service's HIDParameters dictionary, then the key as a
 * property of its own, and only when both miss asks com.apple.iohideventsystem synchronously. WindowServer asks for
 * HIDClickTime in createSessionWithOwner, before it checks that service in itself: without these it deadlocked there.
 * Times are nanoseconds; accelerations are IOFixed; HIDClickSpace is UInt32 x, y.
 */
static const struct {
	const char *key;
	uint64_t value;
} sweet_hidsys_numbers[] = {
	{ "HIDClickTime", 500000000ULL },
	{ "HIDKeyRepeat", 83333333ULL },
	{ "HIDInitialKeyRepeat", 500000000ULL },
	{ "HIDIdleTime", 0 },
	{ "HIDWaitCursorFrameInterval", 16666667ULL },
	{ "HIDPointerAcceleration", 0xB000 },
	{ "HIDMouseAcceleration", 0xB000 },
	{ "HIDTrackpadAcceleration", 0xB000 },
	{ "HIDScrollAcceleration", 0x5000 },
	{ "HIDMouseScrollAcceleration", 0x5000 },
	{ "HIDTrackpadScrollAcceleration", 0x5000 },
	{ "HIDPointerResolution", 400ULL << 16 },
	{ "HIDScrollResolution", 10ULL << 16 },
	{ "HIDPointerButtonMode", 2 },
	{ "HIDScrollMouseButton", 0 },
	{ "HIDFKeyMode", 0 },
	{ "HIDF12EjectDelay", 250 },
	{ "HIDSlowKeysDelay", 0 },
	{ "HIDStickyKeysDisabled", 0 },
	{ "HIDStickyKeysOn", 0 },
	{ "HIDStickyKeysShiftToggles", 0 },
	{ "HIDMouseKeysOptionToggles", 0 },
	{ "HIDMouseKeysOn", 0 },
	{ "HIDUseKeyswitch", 0 },
	{ "HIDKeyboardModifierMappingPairs", 0 },
	{ "AutoDimThreshold", 0 },
	{ "AutoDimTime", 0 },
	{ "IdleDimTime", 0 },
	{ "Brightness", 64 },
	{ "AutoDimBrightness", 64 },
	{ "HIDDefaultParameters", 1 },
};

static void
sweet_hidsys_publish_parameters(IOService *svc)
{
	OSDictionary *params = OSDictionary::withCapacity(40);
	if (!params) {
		return;
	}
	for (unsigned i = 0; i < sizeof(sweet_hidsys_numbers) / sizeof(sweet_hidsys_numbers[0]); i++) {
		OSNumber *n = OSNumber::withNumber(sweet_hidsys_numbers[i].value, 64);
		if (n) {
			params->setObject(sweet_hidsys_numbers[i].key, n);
			svc->setProperty(sweet_hidsys_numbers[i].key, n);	/* the second lookup: the key on the service itself */
			n->release();
		}
	}
	static const UInt32 clickSpace[2] = { 4, 4 };
	OSData *d = OSData::withBytes(clickSpace, sizeof(clickSpace));
	if (d) {
		params->setObject("HIDClickSpace", d);
		svc->setProperty("HIDClickSpace", d);
		d->release();
	}
	svc->setProperty("HIDParameters", params);
	params->release();
}
OSDefineMetaClassAndStructors(SweetHIDSystemUserClient, IOUserClient);

/* Per (connect type, selector): log the first few calls only. */
static uint8_t sweet_hidsys_seen[4][64];

bool
IOHIDSystem::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setProperty(kIOHIDSystemClass, true);
	sweet_hidsys_publish_parameters(this);
	registerService();
	IOLog("SWEET HIDSystem: published (stand-in for IOHIDFamily's IOHIDSystem; EvGlobals %u bytes, version %u; HIDParameters set)\n",
	    (unsigned)sizeof(EvGlobals), (unsigned)kIOHIDCurrentShmemVersion);
	return true;
}

IOBufferMemoryDescriptor *
IOHIDSystem::shmem(void)
{
	if (fShmem) {
		return fShmem;
	}
	vm_size_t size = round_page(sizeof(EvOffsets) + sizeof(EvGlobals) + SWEET_HIDSYS_PRIVATE_SHMEM);
	fShmem = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared, size, page_size);
	if (!fShmem) {
		return NULL;
	}
	uint8_t *base = (uint8_t *)fShmem->getBytesNoCopy();
	bzero(base, size);
	EvOffsets *off = (EvOffsets *)base;
	off->evGlobalsOffset = sizeof(EvOffsets);
	off->evShmemOffset = (int)(off->evGlobalsOffset + sizeof(EvGlobals));
	EvGlobals *evg = (EvGlobals *)(base + off->evGlobalsOffset);
	evg->version = kIOHIDCurrentShmemVersion;
	evg->structSize = sizeof(EvGlobals);
	/* The low-level event queue: an empty ring (IOHIDSystem::initShmem). */
	for (int i = 0; i < LLEQSIZE; i++) {
		evg->lleq[i].next = (i + 1) % LLEQSIZE;
	}
	evg->LLEHead = 1;
	evg->LLETail = 1;
	evg->LLELast = 0;
	evg->movedMask = 0;
	IOLog("SWEET HIDSystem: shared memory %lu bytes (EvGlobals at %d, private zone at %d)\n",
	    (unsigned long)size, off->evGlobalsOffset, off->evShmemOffset);
	return fShmem;
}

IOReturn
IOHIDSystem::newUserClient(task_t owningTask, void *securityID __unused, UInt32 type, OSDictionary *properties __unused,
    IOUserClient **handler)
{
	char name[20] = "?";
	proc_selfname(name, sizeof(name));
	IOLog("SWEET HIDSystem: %s opens connect type %u\n", name, (unsigned)type);
	if (type != kIOHIDServerConnectType && type != kIOHIDParamConnectType && type != kIOHIDEventSystemConnectType) {
		return kIOReturnBadArgument;
	}
	SweetHIDSystemUserClient *client = OSTypeAlloc(SweetHIDSystemUserClient);
	if (!client) {
		return kIOReturnNoMemory;
	}
	if (!client->init(this, owningTask, type) || !client->attach(this)) {
		client->release();
		return kIOReturnUnsupported;
	}
	if (!client->start(this)) {
		client->detach(this);
		client->release();
		return kIOReturnUnsupported;
	}
	*handler = client;
	return kIOReturnSuccess;
}

IOReturn
IOHIDSystem::setProperties(OSObject *properties __unused)
{
	return kIOReturnSuccess;
}

bool
SweetHIDSystemUserClient::init(IOHIDSystem *owner, task_t task, UInt32 type)
{
	if (!IOUserClient::initWithTask(task, NULL, type)) {
		return false;
	}
	fOwner = owner;
	fType = type;
	return true;
}

IOReturn
SweetHIDSystemUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

IOReturn
SweetHIDSystemUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *dispatch __unused, OSObject *target __unused, void *reference __unused)
{
	unsigned t = fType < 4 ? fType : 3;
	unsigned s = selector < 64 ? selector : 63;
	if (sweet_hidsys_seen[t][s] < 3) {
		char name[20] = "?";
		sweet_hidsys_seen[t][s]++;
		proc_selfname(name, sizeof(name));
		IOLog("SWEET HIDSystem: %s type %u selector %u: in %u scalars (%llu %llu %llu) / %u bytes, out %u scalars / %u bytes\n",
		    name, (unsigned)fType, selector, args->scalarInputCount,
		    args->scalarInputCount > 0 ? args->scalarInput[0] : 0, args->scalarInputCount > 1 ? args->scalarInput[1] : 0,
		    args->scalarInputCount > 2 ? args->scalarInput[2] : 0, args->structureInputSize,
		    args->scalarOutputCount, args->structureOutputSize);
	}
	for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = 0;
	}
	if (args->structureOutput && args->structureOutputSize) {
		bzero(args->structureOutput, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}

IOReturn
SweetHIDSystemUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	IOLog("SWEET HIDSystem: clientMemoryForType %u (connect type %u)\n", (unsigned)type, (unsigned)fType);
	if (type != kIOHIDGlobalMemory) {
		return kIOReturnBadArgument;
	}
	IOBufferMemoryDescriptor *md = fOwner->shmem();
	if (!md) {
		return kIOReturnNoMemory;
	}
	md->retain();
	*options = 0;
	*memory = md;
	return kIOReturnSuccess;
}

IOReturn
SweetHIDSystemUserClient::registerNotificationPort(mach_port_t port __unused, UInt32 type, io_user_reference_t refCon __unused)
{
	IOLog("SWEET HIDSystem: notification port type %u (connect type %u)\n", (unsigned)type, (unsigned)fType);
	return kIOReturnSuccess;
}

IOReturn
SweetHIDSystemUserClient::setProperties(OSObject *properties __unused)
{
	return kIOReturnSuccess;
}

/*
 * IOConnectGetService: IOUserClient's default answers none (kIOReturnUnsupported). IOKit's IOHIDCopyCFTypeParameter
 * needs the IOHIDSystem behind the connection to read HIDParameters from the registry; without it it went straight
 * to the com.apple.iohideventsystem request that deadlocks WindowServer (IOHIDFamily's user clients return the owner).
 */
IOService *
SweetHIDSystemUserClient::getService(void)
{
	return fOwner;
}

#endif /* ARM64_BOARD_CONFIG_SWEET && XNU_TARGET_OS_OSX */

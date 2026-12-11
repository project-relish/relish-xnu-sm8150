/*
 * Minimal built-in class identities for the opt-in 24B119 APFS probe.
 *
 * The APFS test disk is read-only and does not start the hardware kexts from
 * its dependency closure. These classes preserve the OSMetaClass identities
 * needed by the verified GOT bindings; methods not provided by the native
 * kernel are routed to per-target panic trampolines by the offline prelinker.
 */
#include <IOKit/IOService.h>

#if defined(ARM64_BOARD_CONFIG_SWEET) /* 2026-12-08: macOS on SWEET roots on APFS like iOS */

class AppleEffaceableStorage : public IOService {
	OSDeclareDefaultStructors(AppleEffaceableStorage);
#if XNU_TARGET_OS_OSX
public:
	/* 2026-12-08 (macOS 27 APFS from the 26B123 KDK, bound by name): no effaceable storage on this phone, and the
	 * root is not encrypted: no locker exists and none can be made. */
	IOReturn getLocker(unsigned int type, void *buf, unsigned long long *len, bool unused);
	IOReturn setLocker(unsigned int type, const void *buf, unsigned long long len, bool unused);
	IOReturn spaceForLocker(unsigned int type, unsigned long long *len);
	IOReturn effaceLocker(unsigned int type, bool unused);
#endif
};
OSDefineMetaClassAndStructors(AppleEffaceableStorage, IOService);

class CoreAnalyticsHub : public IOService {
	OSDeclareDefaultStructors(CoreAnalyticsHub);
#if XNU_TARGET_OS_OSX
public:
	bool analyticsSendEventLazy(OSString *event, OSObject *payload);    /* 2026-12-08: analytics are dropped */
#endif
};
OSDefineMetaClassAndStructors(CoreAnalyticsHub, IOService);

#if XNU_TARGET_OS_OSX
IOReturn
AppleEffaceableStorage::getLocker(unsigned int, void *, unsigned long long *len, bool)
{
	if (len) {
		*len = 0;
	}
	return kIOReturnNotFound;
}

IOReturn
AppleEffaceableStorage::setLocker(unsigned int, const void *, unsigned long long, bool)
{
	return kIOReturnUnsupported;
}

IOReturn
AppleEffaceableStorage::spaceForLocker(unsigned int, unsigned long long *len)
{
	if (len) {
		*len = 0;
	}
	return kIOReturnUnsupported;
}

IOReturn
AppleEffaceableStorage::effaceLocker(unsigned int, bool)
{
	return kIOReturnUnsupported;
}

bool
CoreAnalyticsHub::analyticsSendEventLazy(OSString *, OSObject *)
{
	return false;
}
#endif

#endif

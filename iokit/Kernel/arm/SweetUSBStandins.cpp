/*
 * SWEET (macOS 27 on hotdogg, 2026-12-08): built-in stand-ins for the Apple-platform classes that the native USB
 * host stack from the 26B123 KDK (IOUSBHostFamily, AppleUSBXHCI; tools/kext-prelink.py binds them by name) refers to.
 *
 * On a Mac these live in IOAccessoryManager.kext (the IOPort* classes: Type-C port / transport-state objects that
 * port controllers publish), AppleSMC, AppleARMPlatform. This phone has none of that hardware, so no instance of
 * any of these classes ever exists: the USB stack only casts registry objects to them (metaClass) and calls the
 * static lookups below, which all answer "no port here". The instance methods exist so the bindings resolve;
 * nothing can call them without an instance.
 *
 * IOPortFamily::s_plane: the port plane IOUSBHostFamily walks; created at IOKit startup (IOStartIOKit.cpp ->
 * sweet_usb_standins_init) so it is valid before any kext runs. It stays empty.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSSet.h>
#include <libkern/c++/OSData.h>

#if defined(ARM64_BOARD_CONFIG_SWEET) && XNU_TARGET_OS_OSX

/* enum types: only their names matter (they appear in the mangled symbols); passed in w registers */
enum IOPortType : uint32_t { kSweetIOPortTypeUnknown = 0 };
enum IOPortNumber : uint32_t { kSweetIOPortNumberUnknown = 0 };
enum IOPortFeatureType : uint32_t { kSweetIOPortFeatureNone = 0 };
enum IOPortTransportStateDriverStatus : uint32_t { kSweetIOPortDriverStatusNone = 0 };
enum IOPortTransportStateTransportType : uint32_t { kSweetIOPortTransportNone = 0 };
enum IOPortTransportStateUSB2DataRate : uint32_t { kSweetUSB2DataRateNone = 0 };
enum IOPortTransportStateUSB3DataRate : uint32_t { kSweetUSB3DataRateNone = 0 };
enum IOPortTransportStateUSBDataRole : uint32_t { kSweetUSBDataRoleNone = 0 };
enum IOPortTransportStateUSB3TunnelAdapterType : uint32_t { kSweetUSB3TunnelNone = 0 };

static const char *const kNone = "None";

static void
sweet_usb_standin_note(const char *what)
{
	IOLog("SWEET USB stand-in: %s (no such hardware on this phone)\n", what);
}

/* ---- IOPort ---- */
class IOPort : public IOService {
	OSDeclareDefaultStructors(IOPort);
public:
	static OSDictionary *portMatching(IOPortType type, unsigned int number);
	static const char *getPortTypeString(IOPortType type);
	static IOPort *copyParentPortForService(const IOService *service);
	static IORegistryEntry *findPortPropertiesForRegistryEntry(const IORegistryEntry *entry, unsigned char depth,
	    IOPortType *type, IOPortNumber *number);
	OSObject *copyFeature(IOPortFeatureType type) const;
	IOPortType getPortType() const;
	IOPortNumber getPortNumber() const;
	const char *getPortTypeString() const;
};
OSDefineMetaClassAndStructors(IOPort, IOService);

OSDictionary *
IOPort::portMatching(IOPortType, unsigned int)
{
	/* a matching dictionary for a class with no instances: lookups find nothing, notifications never fire */
	return IOService::serviceMatching("IOPort");
}

const char *
IOPort::getPortTypeString(IOPortType)
{
	return kNone;
}

IOPort *
IOPort::copyParentPortForService(const IOService *)
{
	return NULL;
}

IORegistryEntry *
IOPort::findPortPropertiesForRegistryEntry(const IORegistryEntry *, unsigned char, IOPortType *type, IOPortNumber *number)
{
	if (type) {
		*type = kSweetIOPortTypeUnknown;
	}
	if (number) {
		*number = kSweetIOPortNumberUnknown;
	}
	return NULL;
}

OSObject *
IOPort::copyFeature(IOPortFeatureType) const
{
	return NULL;
}

IOPortType
IOPort::getPortType() const
{
	return kSweetIOPortTypeUnknown;
}

IOPortNumber
IOPort::getPortNumber() const
{
	return kSweetIOPortNumberUnknown;
}

const char *
IOPort::getPortTypeString() const
{
	return kNone;
}

/* ---- the port plane ---- */
class IOPortFamily {
public:
	static const IORegistryPlane *s_plane;
};
const IORegistryPlane *IOPortFamily::s_plane = NULL;

/* ---- transport states ---- */
class IOPortTransportState : public IOService {
	OSDeclareDefaultStructors(IOPortTransportState);
public:
	static OSDictionary *transportMatching(IOPortTransportStateTransportType transport, IOPortType portType,
	    unsigned int portNumber, IOPortType parentType, unsigned int parentNumber, int a, int b);
	void setDriverStatus(IOPortTransportStateDriverStatus status);
	void setHash(const OSData *hash);
	void setNominalSignalingFrequencies(OSSet *frequencies);
	bool isTRMSupported() const;
	const char *getTransportTypeString() const;
	bool isActive() const;
	bool isTunneled() const;
};
OSDefineMetaClassAndStructors(IOPortTransportState, IOService);

OSDictionary *
IOPortTransportState::transportMatching(IOPortTransportStateTransportType, IOPortType, unsigned int, IOPortType,
    unsigned int, int, int)
{
	return IOService::serviceMatching("IOPortTransportState");
}

void
IOPortTransportState::setDriverStatus(IOPortTransportStateDriverStatus)
{
	sweet_usb_standin_note("IOPortTransportState::setDriverStatus");
}

void
IOPortTransportState::setHash(const OSData *)
{
}

void
IOPortTransportState::setNominalSignalingFrequencies(OSSet *)
{
}

bool
IOPortTransportState::isTRMSupported() const
{
	return false;
}

const char *
IOPortTransportState::getTransportTypeString() const
{
	return kNone;
}

bool
IOPortTransportState::isActive() const
{
	return false;
}

bool
IOPortTransportState::isTunneled() const
{
	return false;
}

class IOPortTransportStateUSB : public IOPortTransportState {
	OSDeclareDefaultStructors(IOPortTransportStateUSB);
public:
	IOPortTransportStateUSBDataRole getDataRole() const;
	const char *getDataRoleString() const;
};
OSDefineMetaClassAndStructors(IOPortTransportStateUSB, IOPortTransportState);

IOPortTransportStateUSBDataRole
IOPortTransportStateUSB::getDataRole() const
{
	return kSweetUSBDataRoleNone;
}

const char *
IOPortTransportStateUSB::getDataRoleString() const
{
	return kNone;
}

class IOPortTransportStateUSB2 : public IOPortTransportStateUSB {
	OSDeclareDefaultStructors(IOPortTransportStateUSB2);
public:
	void setDataRate(IOPortTransportStateUSB2DataRate rate);
	IOPortTransportStateUSB2DataRate getDataRate() const;
};
OSDefineMetaClassAndStructors(IOPortTransportStateUSB2, IOPortTransportStateUSB);

void
IOPortTransportStateUSB2::setDataRate(IOPortTransportStateUSB2DataRate)
{
}

IOPortTransportStateUSB2DataRate
IOPortTransportStateUSB2::getDataRate() const
{
	return kSweetUSB2DataRateNone;
}

class IOPortTransportStateUSB3 : public IOPortTransportStateUSB {
	OSDeclareDefaultStructors(IOPortTransportStateUSB3);
public:
	void setDataRate(IOPortTransportStateUSB3DataRate rate);
	IOPortTransportStateUSB3DataRate getDataRate() const;
	IOPortTransportStateUSB3TunnelAdapterType getTunnelAdapterType() const;
};
OSDefineMetaClassAndStructors(IOPortTransportStateUSB3, IOPortTransportStateUSB);

void
IOPortTransportStateUSB3::setDataRate(IOPortTransportStateUSB3DataRate)
{
}

IOPortTransportStateUSB3DataRate
IOPortTransportStateUSB3::getDataRate() const
{
	return kSweetUSB3DataRateNone;
}

IOPortTransportStateUSB3TunnelAdapterType
IOPortTransportStateUSB3::getTunnelAdapterType() const
{
	return kSweetUSB3TunnelNone;
}

/* ---- port features ---- */
class IOPortFeature : public OSObject {
	OSDeclareDefaultStructors(IOPortFeature);
};
OSDefineMetaClassAndStructors(IOPortFeature, OSObject);

class IOPortFeatureRFCoEx : public IOPortFeature {
	OSDeclareDefaultStructors(IOPortFeatureRFCoEx);
public:
	IOReturn waitForTransportSignalingDeferral(IOPortTransportState *state, unsigned short *ms, const char **why) const;
};
OSDefineMetaClassAndStructors(IOPortFeatureRFCoEx, IOPortFeature);

IOReturn
IOPortFeatureRFCoEx::waitForTransportSignalingDeferral(IOPortTransportState *, unsigned short *ms, const char **why) const
{
	if (ms) {
		*ms = 0;
	}
	if (why) {
		*why = kNone;
	}
	return kIOReturnSuccess;
}

/* ---- class identities only (casts) ---- */
class IOAccessoryManager : public IOService {
	OSDeclareDefaultStructors(IOAccessoryManager);
};
OSDefineMetaClassAndStructors(IOAccessoryManager, IOService);

class IOAccessoryManagerUSBC : public IOAccessoryManager {
	OSDeclareDefaultStructors(IOAccessoryManagerUSBC);
};
OSDefineMetaClassAndStructors(IOAccessoryManagerUSBC, IOAccessoryManager);

class AppleSMCFamily : public IOService {
	OSDeclareDefaultStructors(AppleSMCFamily);
};
OSDefineMetaClassAndStructors(AppleSMCFamily, IOService);

class AppleARMIODevice : public IOService {
	OSDeclareDefaultStructors(AppleARMIODevice);
};
OSDefineMetaClassAndStructors(AppleARMIODevice, IOService);

extern "C" void sweet_usb_standins_init(void);

void
sweet_usb_standins_init(void)
{
	IOPortFamily::s_plane = IORegistryEntry::makePlane("IOPort");
	if (IOPortFamily::s_plane == NULL) {
		panic("SWEET USB stand-ins: cannot create the IOPort registry plane");
	}
}

#endif /* ARM64_BOARD_CONFIG_SWEET && XNU_TARGET_OS_OSX */

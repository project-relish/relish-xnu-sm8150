/*
 * SweetBluetooth: a stand-in IOBluetoothHCIController for macOS 27's bluetoothd (2026-11-22, macOS only).
 *
 * On a Mac, IOBluetoothFamily.kext publishes IOBluetoothHCIController. bluetoothd's HID shim waits for that service
 * on its main thread (bluetoothd 27.2 arm64e 0x100567508: IOServiceAddMatchingNotification + a 5 s run loop, for
 * ever: "Couldn't find IOBluetoothHCIController service, waiting for it to appear -- HIDShim") and then opens it
 * (IOServiceOpen, type 0). This kernel has no IOBluetoothFamily, so the stack never got past it. The controller
 * itself is reached elsewhere: bluetoothd's H4 transport over the pty btbridge makes (userland/bt/btbridge.c -p,
 * BT_HCI_TRANSPORT=H4:POSIX). This object only lets the shim find and open something; its calls are logged (the
 * first 16, with sizes) and answered kIOReturnUnsupported until we know which ones matter.
 * relish118: that was not enough for bluetoothd 27.2, which ends 10 s after 10 s without (0x10055c760, [MacUserClient][start]): it registers a
 * notification port (type 'BluT', its pid as reference) and maps two memory areas (types 0xfe and 0xff: 4 KB queues with two 32-bit positions in
 * front, for the L2CAP data of keyboards and mice that the kext would make HID devices of). It gets both; the areas stay empty and nothing is
 * ever sent to the port, so Bluetooth keyboards and mice need more than this. Everything else goes through the pty.
 * Boot-arg sweetbtctl=0 leaves it out.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <sys/proc.h>
#include <pexpert/pexpert.h>

#if XNU_TARGET_OS_OSX

class IOBluetoothHCIController : public IOService {
	OSDeclareDefaultStructors(IOBluetoothHCIController);
public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(IOBluetoothHCIController, IOService);

class SweetBluetoothHCIUserClient : public IOUserClient {
	OSDeclareDefaultStructors(SweetBluetoothHCIUserClient);
public:
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE { terminate(); return kIOReturnSuccess; }
	IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE { (void)properties; return kIOReturnSuccess; }
	IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;

private:
	mach_port_t fPort;
	IOBufferMemoryDescriptor *fQueue[2];
};
OSDefineMetaClassAndStructors(SweetBluetoothHCIUserClient, IOUserClient);

static uint32_t sweet_bthci_log;
#define SWEET_BTHCI_QUEUE       0xfeu           /* 0xfe and 0xff */
#define SWEET_BTHCI_QUEUE_BYTES 0x4000u         /* 8 + 4096 are used */

/* one thread (bluetoothd's main one) calls these, once each */
IOReturn
SweetBluetoothHCIUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	if (fPort != MACH_PORT_NULL) {
		releaseNotificationPort(fPort);
	}
	fPort = port;           /* its send right is ours now */
	IOLog("SWEET BTHCI: notification port, type %#x, reference %#llx\n", (unsigned)type, (unsigned long long)refCon);
	return kIOReturnSuccess;
}

IOReturn
SweetBluetoothHCIUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	const uint32_t i = (uint32_t)type - SWEET_BTHCI_QUEUE;
	if (i > 1) {
		IOLog("SWEET BTHCI: memory type %#x -> unsupported\n", (unsigned)type);
		return kIOReturnUnsupported;
	}
	if (fQueue[i] == NULL) {
		fQueue[i] = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared, SWEET_BTHCI_QUEUE_BYTES, page_size);
		if (fQueue[i] == NULL) {
			return kIOReturnNoMemory;
		}
		bzero(fQueue[i]->getBytesNoCopy(), SWEET_BTHCI_QUEUE_BYTES);
	}
	fQueue[i]->retain();
	*options = 0;
	*memory = fQueue[i];
	IOLog("SWEET BTHCI: memory type %#x mapped\n", (unsigned)type);
	return kIOReturnSuccess;
}

void
SweetBluetoothHCIUserClient::free(void)
{
	if (fPort != MACH_PORT_NULL) {
		releaseNotificationPort(fPort);
		fPort = MACH_PORT_NULL;
	}
	OSSafeReleaseNULL(fQueue[0]);
	OSSafeReleaseNULL(fQueue[1]);
	IOUserClient::free();
}

bool
IOBluetoothHCIController::start(IOService *provider)
{
	uint32_t on = 1;
	PE_parse_boot_argn("sweetbtctl", &on, sizeof(on));
	if (!on || !IOService::start(provider)) {
		return false;
	}
	setProperty(kIOUserClientClassKey, "SweetBluetoothHCIUserClient");
	setProperty("SweetStandIn", "bluetoothd HID shim; HCI goes through btbridge's pty");
	registerService();
	IOLog("SWEET BTHCI: IOBluetoothHCIController stand-in registered\n");
	return true;
}

IOReturn
SweetBluetoothHCIUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target, __unused void *reference)
{
	if (sweet_bthci_log++ < 16) {
		char name[32];
		proc_selfname(name, sizeof(name));
		IOLog("SWEET BTHCI: %s selector %u scalars in %u out %u struct in %u out %u -> unsupported\n", name, selector,
		    args ? args->scalarInputCount : 0, args ? args->scalarOutputCount : 0,
		    args ? (uint32_t)args->structureInputSize : 0, args ? (uint32_t)args->structureOutputSize : 0);
	}
	return kIOReturnUnsupported;
}

#endif /* XNU_TARGET_OS_OSX */

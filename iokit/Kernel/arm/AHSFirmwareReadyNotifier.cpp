/*
 * Advertise the SWEET AW8697-backed haptic actuator as firmware-ready.
 * AudioToolbox's HapticServerManager matches this exact IOService class name
 * (AHSFirmwareReadyNotifier) before it opens com.apple.audio.hapticd.
 */
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <kern/thread.h>

extern "C" int sweet_haptic_ready(void);

class AHSFirmwareReadyNotifier : public IOService {
	OSDeclareDefaultStructors(AHSFirmwareReadyNotifier);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	static void waitForActuator(void *arg, wait_result_t result);
};

OSDefineMetaClassAndStructors(AHSFirmwareReadyNotifier, IOService);

bool
AHSFirmwareReadyNotifier::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	thread_t thread;
	kern_return_t kr = kernel_thread_start(&AHSFirmwareReadyNotifier::waitForActuator, this, &thread);
	if (kr != KERN_SUCCESS) {
		IOLog("SWEET HAPTIC: cannot start firmware-ready notifier worker: %d\n", kr);
		return false;
	}
	thread_deallocate(thread);
	return true;
}

void
AHSFirmwareReadyNotifier::waitForActuator(void *arg, wait_result_t result __unused)
{
	AHSFirmwareReadyNotifier *self = (AHSFirmwareReadyNotifier *)arg;
	while (!sweet_haptic_ready()) {
		IOSleep(250);
	}
	self->setProperty("FirmwareReady", kOSBooleanTrue);
	self->registerService();
	IOLog("SWEET HAPTIC: AHSFirmwareReadyNotifier registered after actuator initialization\n");
	thread_terminate(current_thread());
}

#endif /* ARM64_BOARD_CONFIG_SWEET */

/*
 * SWEET: HID event services for the iOS userland (backboardd's HID event
 * system).
 *
 * Orientation event behavior is adapted from DenialOfGravity/ios-redfin,
 * branch redfin-int, patches 0971 and 1031 (MIT license):
 * https://github.com/DenialOfGravity/ios-redfin
 *
 * backboardd watches for IOService objects with HIDServiceSupport = true,
 * opens them with IOServiceOpen type 'esuc' (IOHIDEventServiceUserClient,
 * compiled here from IOHIDFamily-1915.140.3, the version the iOS 16.7
 * userland ships) and reads serialized IOHIDEvents from the user client's
 * shared queue. This file has the minimal IOHIDEventService base class and
 * services:
 *
 *   SweetHIDButtons  consumer-control keys (power, volume, home)
 *   SweetHIDTouch    the built-in touch screen (digitizer collections)
 *   SweetHIDProximity and SweetHIDAmbientLight SLPI-fed environment sensors
 *   SweetHIDMotion*  accelerometer, gyro, compass and device orientation
 *
 * Hardware drivers feed them through the C entry points sweet_hid_key()
 * and sweet_hid_touch(). Boot-arg sweethidtest=N (seconds) presses Home
 * every N seconds, to test the event path without input hardware.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>

#include "IOHIDEventService.h"
#include "IOHIDEventServiceUserClient.h"
#include "IOHIDEvent.h"
#include "IOHIDEventData.h"
#include "IOHIDKeys.h"
#include "IOHIDPrivateKeys.h"
#include "IOHIDUsageTables.h"
#if XNU_TARGET_OS_OSX
#include "SweetPad.h"
#endif

/* IOHIDFamily IOHIDUsageTables.h; the trimmed copy here has no Telephony page. */
#ifndef kHIDPage_Telephony
#define kHIDPage_Telephony              0x0B
#endif
/* Telephony 0x2E: backboardd's BKButtonHIDEventProcessor routes page 0xB usage 0x2E (only) to
 * _processRingerSwitchEvent; 0x2D (RingEnable) it logs as "Unknown page". */
#define SWEET_HID_RINGER_SWITCH         0x2E

extern "C" uint64_t mach_absolute_time(void);
extern "C" int sweet_hid_motion(const void *bytes, size_t length);
extern "C" void sweet_cpufreq_boost(void);
extern "C" int sweet_display_off;               /* bsd/dev/sweet_keys.c, set by SweetFramebuffer.cpp */
static volatile bool gSweetProximityNear;       /* the last proximity sample from slpid */
extern "C" volatile int sweet_tenth_lux;         /* the last ambient light sample, in tenths of a lux; -1: none yet (kern.sweet_wake_lux) */
extern "C" int sweet_tap_wake, sweet_wake_dark; /* kern.*, bsd/dev/sweet_keys.c */
#if XNU_TARGET_OS_OSX
static void sweet_usb_input_boost(uint64_t now);    /* below (macOS): USB mice and keyboards boost like a touch */
#endif

/* One open client: the user client and its event callback. */
class IOHIDEventServiceClient : public OSObject {
	OSDeclareDefaultStructors(IOHIDEventServiceClient);
public:
	bool                       initClient() { return OSObject::init(); }
	IOService                 *client;
	void                      *context;
	IOHIDEventService::Action  action;
};
OSDefineMetaClassAndStructors(IOHIDEventServiceClient, OSObject);

#define super IOService
OSDefineMetaClassAndStructors(IOHIDEventService, IOService);

bool
IOHIDEventService::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}
	_clientLock = IOLockAlloc();
	_clients = OSArray::withCapacity(2);
	_hidWorkLoop = getWorkLoop();
	if (!_clientLock || !_clients || !_hidWorkLoop) {
		return false;
	}
	_hidWorkLoop->retain();
	_hidGate = IOCommandGate::commandGate(this);
	if (!_hidGate || _hidWorkLoop->addEventSource(_hidGate) != kIOReturnSuccess) {
		return false;
	}

	OSString *transport = getTransport();
	OSString *product = getProduct();
	setProperty(kIOHIDTransportKey, transport);
	setProperty(kIOHIDProductKey, product);
	setProperty(kIOHIDManufacturerKey, "Sweet");
	setProperty(kIOHIDVendorIDKey, getVendorID(), 32);
	setProperty(kIOHIDProductIDKey, getProductID(), 32);
	setProperty(kIOHIDLocationIDKey, (unsigned long long)getProductID(), 32);
	setProperty(kIOHIDReportIntervalKey, getReportInterval(), 32);
	setProperty(kIOHIDPrimaryUsagePageKey, getPrimaryUsagePage(), 32);
	setProperty(kIOHIDPrimaryUsageKey, getPrimaryUsage(), 32);
	setProperty(kIOHIDBuiltInKey, kOSBooleanTrue);
	OSSafeReleaseNULL(transport);
	OSSafeReleaseNULL(product);

	OSDictionary *pair = OSDictionary::withCapacity(2);
	OSArray *pairs = OSArray::withCapacity(1);
	OSNumber *page = OSNumber::withNumber(getPrimaryUsagePage(), 32);
	OSNumber *usage = OSNumber::withNumber(getPrimaryUsage(), 32);
	if (pair && pairs && page && usage) {
		pair->setObject(kIOHIDDeviceUsagePageKey, page);
		pair->setObject(kIOHIDDeviceUsageKey, usage);
		pairs->setObject(pair);
		setProperty(kIOHIDDeviceUsagePairsKey, pairs);
	}
	OSSafeReleaseNULL(pair);
	OSSafeReleaseNULL(pairs);
	OSSafeReleaseNULL(page);
	OSSafeReleaseNULL(usage);

	/* What IOHIDFamily's "IOHIDEventServiceUserClient" personality merges in. */
	setProperty("HIDServiceSupport", kOSBooleanTrue);
	setProperty("IOUserClientClass", "IOHIDEventServiceUserClient");
	return true;
}

void
IOHIDEventService::free(void)
{
	if (_hidGate && _hidWorkLoop) {
		_hidWorkLoop->removeEventSource(_hidGate);
	}
	OSSafeReleaseNULL(_hidGate);
	OSSafeReleaseNULL(_hidWorkLoop);
	OSSafeReleaseNULL(_clients);
	if (_clientLock) {
		IOLockFree(_clientLock);
		_clientLock = NULL;
	}
	super::free();
}

bool
IOHIDEventService::open(IOService *client, IOOptionBits options, void *context, Action action)
{
	IOHIDEventServiceClient *data = OSTypeAlloc(IOHIDEventServiceClient);
	bool ok = false;

	if (data && data->initClient()) {
		data->client = client;
		data->context = context;
		data->action = action;
		ok = super::open(client, options, data);
	}
	OSSafeReleaseNULL(data);
	IOLog("SWEET HID: %s open by %s -> %d\n", getName(), client ? client->getName() : "?", ok);
	return ok;
}

void
IOHIDEventService::close(IOService *forClient, IOOptionBits options)
{
	super::close(forClient, options);
}

bool
IOHIDEventService::handleOpen(IOService *client, IOOptionBits options __unused, void *argument)
{
	IOHIDEventServiceClient *data = OSDynamicCast(IOHIDEventServiceClient, (OSObject *)argument);
	bool ok = false;

	if (!data) {
		return false;
	}
	IOLockLock(_clientLock);
	if (!handleIsOpenLocked(client)) {
		/* Copy on write: dispatchEvent iterates a snapshot without the lock. */
		OSArray *next = OSArray::withArray(_clients, _clients->getCount() + 1);
		if (next && next->setObject(data)) {
			_clients->release();
			_clients = next;
			ok = true;
		} else {
			OSSafeReleaseNULL(next);
		}
	}
	IOLockUnlock(_clientLock);
	return ok;
}

void
IOHIDEventService::handleClose(IOService *client, IOOptionBits options __unused)
{
	IOLockLock(_clientLock);
	OSArray *next = OSArray::withCapacity(_clients->getCount());
	if (next) {
		for (unsigned int i = 0; i < _clients->getCount(); i++) {
			IOHIDEventServiceClient *data = (IOHIDEventServiceClient *)_clients->getObject(i);
			if (data->client != client) {
				next->setObject(data);
			}
		}
		_clients->release();
		_clients = next;
	}
	IOLockUnlock(_clientLock);
}

bool
IOHIDEventService::handleIsOpenLocked(const IOService *client) const
{
	for (unsigned int i = 0; i < _clients->getCount(); i++) {
		IOHIDEventServiceClient *data = (IOHIDEventServiceClient *)_clients->getObject(i);
		if (client == NULL || data->client == client) {
			return true;
		}
	}
	return false;
}

bool
IOHIDEventService::handleIsOpen(const IOService *client) const
{
	IOLockLock(_clientLock);
	bool open = handleIsOpenLocked(client);
	IOLockUnlock(_clientLock);
	return open;
}

void
IOHIDEventService::dispatchEvent(IOHIDEvent *event, IOOptionBits options)
{
	OSArray *clients;

	event->setSenderID(getRegistryEntryID());
	IOLockLock(_clientLock);
	clients = _clients;
	clients->retain();
	IOLockUnlock(_clientLock);

	for (unsigned int i = 0; i < clients->getCount(); i++) {
		IOHIDEventServiceClient *data = (IOHIDEventServiceClient *)clients->getObject(i);
		if (data->action) {
			(*data->action)(data->client, this, data->context, event, options);
		}
	}
	clients->release();
}

IOHIDEvent *
IOHIDEventService::copyEvent(IOHIDEventType type __unused, IOHIDEvent *matching __unused, IOOptionBits options __unused)
{
	return NULL;
}

IOHIDEvent *
IOHIDEventService::copyMatchingEvent(OSDictionary *matching __unused)
{
	return NULL;
}

IOReturn
IOHIDEventService::setElementValue(UInt32 usagePage __unused, UInt32 usage __unused, UInt32 value __unused)
{
	return kIOReturnUnsupported;
}

IOReturn
IOHIDEventService::setProperties(OSObject *properties)
{
	/* The event system pushes its settings here; nothing to configure. */
	return OSDynamicCast(OSDictionary, properties) ? kIOReturnSuccess : kIOReturnBadArgument;
}

UInt32
IOHIDEventService::getPrimaryUsagePage()
{
	return 0;
}

UInt32
IOHIDEventService::getPrimaryUsage()
{
	return 0;
}

OSString *
IOHIDEventService::getTransport()
{
	return OSString::withCString("SPU");
}

OSString *
IOHIDEventService::getProduct()
{
	return OSString::withCString(getName());
}

UInt32
IOHIDEventService::getVendorID()
{
	return 0x05ac;
}

UInt32
IOHIDEventService::getProductID()
{
	return 0;
}

UInt32
IOHIDEventService::getReportInterval()
{
	return 10000;	/* us */
}

IOReturn
IOHIDEventService::newUserClient(task_t owningTask, void *securityID, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
	IOUserClient *client;

	if (type != kIOHIDEventServiceUserClientType) {
		IOLog("SWEET HID: %s user client type 0x%x unsupported\n", getName(), (unsigned)type);
		return super::newUserClient(owningTask, securityID, type, properties, handler);
	}
	client = OSTypeAlloc(IOHIDEventServiceUserClient);
	if (!client) {
		return kIOReturnNoMemory;
	}
	if (!client->initWithTask(owningTask, securityID, type)) {
		client->release();
		IOLog("SWEET HID: %s user client init refused\n", getName());
		return kIOReturnBadArgument;
	}
	if (!client->attach(this)) {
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

/*
 * Buttons. iOS takes the side/volume/home buttons as consumer-control
 * keyboard events (AppleM68Buttons publishes the same usage pair).
 */
class SweetHIDButtons : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDButtons);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void key(UInt32 usage, bool down, UInt32 page = kHIDPage_Consumer);
	unsigned clients() { return _clients ? _clients->getCount() : 0; }
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return kHIDPage_Consumer; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return kHIDUsage_Csmr_ConsumerControl; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 1; }
private:
	static void testFired(OSObject *owner, IOTimerEventSource *sender);
	IOTimerEventSource *fTest;
	UInt32 fTestSecs;
	UInt32 fTestCount;
};
OSDefineMetaClassAndStructors(SweetHIDButtons, IOHIDEventService);

/* A keyboard collection separate from the consumer-control buttons above. */
class SweetHIDKeyboard : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDKeyboard);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void key(UInt32 usage, bool down);
protected:
	/* A keyboard is Generic Desktop / Keyboard (1/6); KeyboardOrKeypad / 6 is the C key, and WindowServer
	 * neither attaches its keyboard filter to nor registers an event source for such a service (2026-11-22). */
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return kHIDPage_GenericDesktop; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return kHIDUsage_GD_Keyboard; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 4; }
};
OSDefineMetaClassAndStructors(SweetHIDKeyboard, IOHIDEventService);
#if XNU_TARGET_OS_OSX
/*
 * macOS has no touch screens: WindowServer takes our digitizer ("acquired main display digitizer") and drops its
 * touches. What it does understand is an absolute pointer (a tablet, a virtual machine's mouse). This service turns
 * the first finger into one: the pointer goes where the finger is, button 1 is down while the finger is (2026-11-22).
 * Positions are normalised 0..1 like the digitizer's; boot-arg sweetptrpx=1 sends panel pixels instead.
 */
class SweetHIDPointer : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDPointer);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void point(IOFixed nx, IOFixed ny, int px, int py, bool down, bool was);
	void pad(int count, const IOFixed *nx, const IOFixed *ny);
	void setClamshell(bool active, uint32_t width, uint32_t height);
	void usbMouse(int dx, int dy, int wheel, int hwheel, uint32_t buttons);
	volatile bool fPad;     /* trackpad mode (default); false = absolute pointer (touchscreen) */
	bool fModeLatch;        /* a five-finger toggle happened: ignore touches until every finger is up */
	void toggleMode(void);  /* 2026-12-10: five fingers switch trackpad <-> touchscreen */
	uint32_t fUsbButtons;   /* buttons held on USB mice (usbMouse) */
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return kHIDPage_GenericDesktop; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return kHIDUsage_GD_Mouse; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 5; }
private:
	bool fPixels;
	/* trackpad: SweetPad.h says what the fingers mean, the pad*() below send it */
	struct sweet_pad fGesture;
	IOLock *fGestureLock;           /* the touch thread, the coasting timer, dock and mode changes */
	IOTimerEventSource *fCoastTimer;
	void padStop(void);
	void padUnits(void);
	static void coastFired(OSObject *owner, IOTimerEventSource *sender);
	static void padMove(void *c, int dx, int dy);
	static void padButtons(void *c, uint32_t mask);
	static void padScroll(void *c, int32_t x, int32_t y, int phase, int coast);
	static void padZoom(void *c, int32_t by, int phase);
	static void padSwipe(void *c, int motion, int32_t progress, int32_t speed, int phase);
	static void padTick(void *c);
	static const struct pad_out sPadOut;
	uint32_t fButtons;
	int fScreenW, fScreenH;
	int fPanelW, fPanelH;           /* the panel's pointer bounds (restored when the external display goes) */
	void buttons(uint32_t b);
	void tick(void);                /* haptic click (sweet_haptic.c), sweetpadhaptic */
	void toScreen(IOFixed nx, IOFixed ny, int64_t *sx, int64_t *sy);
};
OSDefineMetaClassAndStructors(SweetHIDPointer, IOHIDEventService);
#endif

/*
 * Touch screen: digitizer collection events with finger children,
 * coordinates normalized to 0..1 like IOHIDEventDriver produces for
 * absolute digitizers.
 */
#define SWEET_TOUCH_FINGERS 10
/*
 * Contacts that start this close to a panel edge (pixels, ~3 mm) carry
 * kIOHIDDigitizerEventFromEdgeTip for their whole life, as Apple's touch
 * firmware reports them. UIKit derives UITouch's edge type from that bit
 * (_UIEventHIDTouchEdgeTypeForHIDEvent); without it there is no home or
 * app-switcher gesture.
 */
#define SWEET_TOUCH_EDGE_PX 63	/* GUACAMOLE: ~3 mm at 516 ppi (sweet: 48 @395) */
class SweetHIDTouch : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDTouch);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void touch(int finger, bool down, int x, int y);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return kHIDPage_Digitizer; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return kHIDUsage_Dig_TouchScreen; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 2; }
private:
	IOLock *fLock;
	int fLogicalW, fLogicalH, fOffX, fOffY;
	bool fDown[SWEET_TOUCH_FINGERS];
	bool fEdge[SWEET_TOUCH_FINGERS];
	bool fWake[SWEET_TOUCH_FINGERS];
	bool tapWakes(int finger, bool was, bool down, int x, int y, uint64_t now);
	bool fTapClean;                         /* the finger that is down may be the first of two taps */
	int fTapX, fTapY;
	uint64_t fTapDown, fTapUp;              /* when the first tap began and ended */
	IOFixed fX[SWEET_TOUCH_FINGERS];
	IOFixed fY[SWEET_TOUCH_FINGERS];
};
OSDefineMetaClassAndStructors(SweetHIDTouch, IOHIDEventService);

/* CoreMotion 27 matches the Apple motion page used by its HID adapter. */
#define SWEET_HID_PAGE_APPLE_MOTION 0xFF0Cu
#define SWEET_HID_PAGE_APPLE_VENDOR 0xFF00u
#define SWEET_HID_USAGE_ACCEL        3u
#define SWEET_HID_USAGE_GYRO         4u
#define SWEET_HID_USAGE_MAGNETOMETER 5u
#define SWEET_HID_USAGE_GYRO_6AXIS  21u
#define SWEET_HID_USAGE_MOTION_6AXIS 26u
#define SWEET_HID_USAGE_ORIENTATION 20u
#define SWEET_HID_USAGE_DEVICE_STATE 22u
#define SWEET_HID_PAGE_SENSOR       0x0020u
#define SWEET_HID_USAGE_SENSOR_ORIENTATION 0x008Au
#define SWEET_HID_USAGE_ALS 4u
#define SWEET_HID_USAGE_PROX 8u
struct sweet_motion_sample {
	uint32_t kind, orient;
	uint64_t ts;
	float v[3];
	uint32_t status;
};

class SweetHIDMotionService : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDMotionService);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
	virtual IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *matching = nullptr,
	    IOOptionBits options = 0) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	void emit(const sweet_motion_sample *sample);
	void emitReport(UInt64 timestamp, const UInt8 *data, UInt32 length);
protected:
	IOHIDEvent *fLastEvent;
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE {
		return SWEET_HID_PAGE_APPLE_MOTION;
	}
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE;
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE;
	virtual UInt32 getKind() { return 0; }
	virtual UInt32 getSlot() { return getKind(); }
};
OSDefineMetaClassAndStructors(SweetHIDMotionService, IOHIDEventService);

#define SWEET_HID_MOTION_CLASS(className, classKind, sensorUsage, productID) \
class className : public SweetHIDMotionService { \
	OSDeclareDefaultStructors(className); \
protected: \
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return sensorUsage; } \
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return productID; } \
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return classKind; } \
}; \
OSDefineMetaClassAndStructors(className, SweetHIDMotionService)

SWEET_HID_MOTION_CLASS(SweetHIDAccelerometer, 1, SWEET_HID_USAGE_ACCEL, 10);
SWEET_HID_MOTION_CLASS(SweetHIDGyroscope, 2, SWEET_HID_USAGE_GYRO, 11);
SWEET_HID_MOTION_CLASS(SweetHIDCompass, 3, SWEET_HID_USAGE_MAGNETOMETER, 12);
SWEET_HID_MOTION_CLASS(SweetHIDOrientation, 4, SWEET_HID_USAGE_ORIENTATION, 13);
#undef SWEET_HID_MOTION_CLASS

class SweetHIDAmbientLight : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDAmbientLight);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return SWEET_HID_PAGE_APPLE_VENDOR; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_ALS; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 20; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 5; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 14; }
};
OSDefineMetaClassAndStructors(SweetHIDAmbientLight, SweetHIDMotionService);

class SweetHIDProximity : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDProximity);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return SWEET_HID_PAGE_APPLE_VENDOR; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_PROX; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 3; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 6; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 15; }
};
OSDefineMetaClassAndStructors(SweetHIDProximity, SweetHIDMotionService);

/* locationd's iOS 27 matcher asks for both the standard Sensor-page
 * Device Orientation collection and Apple's motion-page DeviceState source.
 * They carry the same orientation event from slpid's kind-4 stream.
 */
class SweetHIDSensorOrientation : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDSensorOrientation);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return SWEET_HID_PAGE_SENSOR; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_SENSOR_ORIENTATION; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 30; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 4; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 11; }
};
OSDefineMetaClassAndStructors(SweetHIDSensorOrientation, SweetHIDMotionService);

/* Keep the standard HID Sensor-page 3D accelerometer alongside the Apple
 * motion-page service used by CoreMotion. Both are fed by slpid kind 1. */
class SweetHIDSensorAccelerometer : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDSensorAccelerometer);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return SWEET_HID_PAGE_SENSOR; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return 0x0073u; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 32; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 1; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 13; }
};
OSDefineMetaClassAndStructors(SweetHIDSensorAccelerometer, SweetHIDMotionService);

class SweetHIDDeviceState : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDDeviceState);
protected:
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_DEVICE_STATE; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 31; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 4; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 12; }
};
OSDefineMetaClassAndStructors(SweetHIDDeviceState, SweetHIDMotionService);

/* These locationd matches are opened to satisfy its per-device interface
 * setup. They intentionally publish no events until a real source is known.
 */
class SweetHIDPlaceholder : public IOHIDEventService {
	OSDeclareDefaultStructors(SweetHIDPlaceholder);
public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE;
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE;
	virtual const char *getServiceName() { return "Sweet HID placeholder"; }
};
OSDefineMetaClassAndStructors(SweetHIDPlaceholder, IOHIDEventService);

#define SWEET_HID_PLACEHOLDER(className, page, usage, productID, serviceName) \
class className : public SweetHIDPlaceholder { \
	OSDeclareDefaultStructors(className); \
protected: \
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return page; } \
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return usage; } \
public: \
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return productID; } \
	virtual const char *getServiceName() APPLE_KEXT_OVERRIDE { return serviceName; } \
}; \
OSDefineMetaClassAndStructors(className, SweetHIDPlaceholder)

SWEET_HID_PLACEHOLDER(SweetHIDPlaceApple41, 0xFF00u, 41u, 41, "Sweet Apple proximity placeholder");
SWEET_HID_PLACEHOLDER(SweetHIDPlaceTelephony1, 0x000Bu, 1u, 42, "Sweet telephony placeholder");
SWEET_HID_PLACEHOLDER(SweetHIDPlaceMotion7, SWEET_HID_PAGE_APPLE_MOTION, 7u, 43, "Sweet motion usage 7 placeholder");
SWEET_HID_PLACEHOLDER(SweetHIDPlaceMotion24, SWEET_HID_PAGE_APPLE_MOTION, 24u, 44, "Sweet motion usage 24 placeholder");
SWEET_HID_PLACEHOLDER(SweetHIDPlaceApple50, 0xFF00u, 50u, 50, "Sweet Apple usage 50 placeholder");
#undef SWEET_HID_PLACEHOLDER

/* CoreMotion requests these as distinct primary usage pairs, not gyro aliases. */
class SweetHIDGyroscope6Axis : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDGyroscope6Axis);
protected:
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_GYRO_6AXIS; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 14; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 2; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 5; }
};
OSDefineMetaClassAndStructors(SweetHIDGyroscope6Axis, SweetHIDMotionService);

class SweetHIDMotion6Axis : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDMotion6Axis);
protected:
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return SWEET_HID_USAGE_MOTION_6AXIS; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 15; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 1; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 6; }
};
OSDefineMetaClassAndStructors(SweetHIDMotion6Axis, SweetHIDMotionService);

/* locationd/CoreMotion also requests these older and vendor-page identities.
 * They forward the corresponding live sensor stream with its typed HID event.
 */
#define SWEET_HID_MOTION_ALIAS(className, classKind, usagePage, usage, slot, productID) \
class className : public SweetHIDMotionService { \
	OSDeclareDefaultStructors(className); \
protected: \
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return usagePage; } \
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return usage; } \
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return productID; } \
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return classKind; } \
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return slot; } \
}; \
OSDefineMetaClassAndStructors(className, SweetHIDMotionService)

SWEET_HID_MOTION_ALIAS(SweetHIDVendorAccelerometer, 1, SWEET_HID_PAGE_APPLE_VENDOR, 3, 7, 16);
SWEET_HID_MOTION_ALIAS(SweetHIDVendorCompass, 3, SWEET_HID_PAGE_APPLE_VENDOR, 10, 8, 17);
SWEET_HID_MOTION_ALIAS(SweetHIDMotionAccelerometer, 1, SWEET_HID_PAGE_APPLE_MOTION, 1, 9, 18);
SWEET_HID_MOTION_ALIAS(SweetHIDMotionGyro, 2, SWEET_HID_PAGE_APPLE_MOTION, 8, 10, 19);
#undef SWEET_HID_MOTION_ALIAS

static SweetHIDButtons *gSweetButtons;
static SweetHIDKeyboard *gSweetKeyboard;
static SweetHIDTouch *gSweetTouch;
/* CLGyro's own service (deg/s): iOS 27.2's CoreMotion opens the gyro only here */
class SweetHIDVendorGyro : public SweetHIDMotionService {
	OSDeclareDefaultStructors(SweetHIDVendorGyro);
protected:
	virtual UInt32 getPrimaryUsagePage() APPLE_KEXT_OVERRIDE { return SWEET_HID_PAGE_APPLE_VENDOR; }
	virtual UInt32 getPrimaryUsage() APPLE_KEXT_OVERRIDE { return 9; }
	virtual UInt32 getProductID() APPLE_KEXT_OVERRIDE { return 20; }
	virtual UInt32 getKind() APPLE_KEXT_OVERRIDE { return 2; }
	virtual UInt32 getSlot() APPLE_KEXT_OVERRIDE { return 16; }
};
OSDefineMetaClassAndStructors(SweetHIDVendorGyro, SweetHIDMotionService);

#define SWEET_MOTION_SLOTS 17
static SweetHIDMotionService *gSweetMotion[SWEET_MOTION_SLOTS];
static volatile UInt32 gSweetMotionInterval[SWEET_MOTION_SLOTS];        /* us, what the HID system last asked for; 0: nobody */
static volatile UInt32 gSweetMotionSequence[7];
/*
 * relish59: slots that stay registered but send nothing, a bit each. CoreMotion 27.2's own table of what lives at each page and
 * usage (disassembled) says these are not motion sensors: FF0C/3 (slot 1) is the wake-gesture service, FF0C/21 (5) the MagSafe
 * mount, FF0C/1 (9) the camera's motion data and the home hub, FF0C/22 (12) inertial odometry. CLGestureService got an event
 * for every accelerometer sample, could not decode it, logged it, and then acted on a gesture made from uninitialized memory:
 * audiomxd aborted in +[CMWakeGestureManager toPropertyC:] seconds to minutes after every start. The accelerometer
 * CoreMotion opens is FF00/3 (slot 7), its gyro FF00/9 (16), its magnetometer FF00/10 (8), the orientation 20/8A (11): they
 * send. FF0C/4 (slot 2), FF0C/5 (3) and FF0C/26 (6) take finished device motion, not samples: sweet_hid_motion_report.
 * relish61: 26 is the lock screen's ("6AxisAlwaysOnSPU"); our samples there were "Bad device motion report", 50 a second, and
 * no parallax. FF0C/8 (10) is another such report, one we do not make: it sends nothing.
 */
static uint32_t gSweetMotionMute = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 6) | (1u << 9) |
    (1u << 10) | (1u << 12);
SYSCTL_UINT(_kern, OID_AUTO, sweet_hid_motion_mute, CTLFLAG_RW | CTLFLAG_LOCKED, &gSweetMotionMute, 0,
    "motion services that send no events, a bit per slot (SweetHID.cpp gSweetMotion)");
static IOLock *gSweetMotionPropertyLock;
static OSArray *gSweetMotionLoggedProperties;
static volatile UInt32 gSweetOrientation = 1;
static volatile UInt32 gSweetOrientationPayloadLogged;
static volatile UInt32 gSweetHIDStressRan;
static void sweet_hid_event_stress_if_requested(void);
#if XNU_TARGET_OS_OSX
static SweetHIDPointer *gSweetPointer;
/* trackpad click haptics (SweetHIDPointer::tick; sysctls kern.sweet_pad_haptic_gain / _wave) */
static unsigned int gPadTickGain = 0x80, gPadTickWave = 10;     /* 2026-11-22: what felt right on the phone */
#endif

bool
SweetHIDButtons::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) {
		return false;
	}
	if (PE_parse_boot_argn("sweethidtest", &fTestSecs, sizeof(fTestSecs)) && fTestSecs) {
		fTest = IOTimerEventSource::timerEventSource(this, &SweetHIDButtons::testFired);
		if (fTest && _hidWorkLoop->addEventSource(fTest) == kIOReturnSuccess) {
			fTest->setTimeoutMS(fTestSecs * 1000);
		}
	}
	gSweetButtons = this;
	registerService();
	IOLog("SWEET HID: buttons registered (test every %u s)\n", fTestSecs);
	return true;
}

void
SweetHIDButtons::key(UInt32 usage, bool down, UInt32 page)
{
	IOHIDEvent *event = IOHIDEvent::keyboardEvent(mach_absolute_time(), page, usage, down);

	if (event) {
		/* Off by default (it repeats for the Alert Slider and buries the boot log); boot-arg sweethidlog=1. */
		static int log_keys = -1;
		if (log_keys < 0) {
			int v = 0;
			log_keys = (PE_parse_boot_argn("sweethidlog", &v, sizeof(v)) && v) ? 1 : 0;
		}
		if (log_keys) {
			IOLog("SWEET HID: key 0x%x:0x%x %s (%u clients)\n", (unsigned)page, (unsigned)usage, down ? "down" : "up",
			    clients());
		}
		dispatchEvent(event);
		event->release();
	}
}

bool
SweetHIDKeyboard::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) {
		return false;
	}
	setProperty(kIOHIDProductKey, "Sweet login keyboard");
	gSweetKeyboard = this;
	registerService();
	IOLog("SWEET HID: keyboard injection service registered\n");
	return true;
}

void
SweetHIDKeyboard::key(UInt32 usage, bool down)
{
#if XNU_TARGET_OS_OSX
	if (down) {
		sweet_usb_input_boost(mach_absolute_time());    /* a key press boosts the CPU like a touch (sweet_usb_input_boost) */
	}
#endif
	IOHIDEvent *event = IOHIDEvent::keyboardEvent(mach_absolute_time(), kHIDPage_KeyboardOrKeypad, usage, down);
	if (event) {
		dispatchEvent(event);
		event->release();
	}
}

/* Map only the requested printable ASCII subset to USB HID keyboard usages. */
static bool
sweet_hid_ascii_key(unsigned char ch, UInt32 *usage, bool *shift)
{
	*shift = false;
	if (ch >= 'a' && ch <= 'z') {
		*usage = kHIDUsage_KeyboardA + (ch - 'a');
		return true;
	}
	if (ch >= 'A' && ch <= 'Z') {
		*usage = kHIDUsage_KeyboardA + (ch - 'A');
		*shift = true;
		return true;
	}
	if (ch >= '1' && ch <= '9') {
		*usage = kHIDUsage_Keyboard1 + (ch - '1');
		return true;
	}
	if (ch == '0') {
		*usage = kHIDUsage_Keyboard0;
		return true;
	}
	if (ch == ' ') {
		*usage = kHIDUsage_KeyboardSpacebar;
		return true;
	}
	if (ch == '\n' || ch == '\r') {
		*usage = kHIDUsage_KeyboardReturnOrEnter;
		return true;
	}
	return false;
}

/* Called only by the root-only, write-only kern.sweet_hid_type sysctl. */
extern "C" int
sweet_hid_type(const char *text, size_t length)
{
	if (!text || length == 0 || length > 63) {
		return EINVAL;
	}
	UInt32 usages[63];
	bool shifts[63];
	for (size_t i = 0; i < length; ++i) {
		if (!sweet_hid_ascii_key((unsigned char)text[i], &usages[i], &shifts[i])) {
			return EINVAL;
		}
	}
	SweetHIDKeyboard *keyboard = gSweetKeyboard;
	if (!keyboard) {
		return ENXIO;
	}
	for (size_t i = 0; i < length; ++i) {
		if (shifts[i]) {
			keyboard->key(kHIDUsage_KeyboardLeftShift, true);
			IOSleep(8);
		}
		keyboard->key(usages[i], true);
		IOSleep(25);
		keyboard->key(usages[i], false);
		if (shifts[i]) {
			IOSleep(8);
			keyboard->key(kHIDUsage_KeyboardLeftShift, false);
		}
		IOSleep(20);
	}
	return 0;
}

void
SweetHIDButtons::testFired(OSObject *owner, IOTimerEventSource *sender)
{
	SweetHIDButtons *self = (SweetHIDButtons *)owner;

	/*
	 * Home (Menu) press, then the release 100 ms later; Setup's "Hello"
	 * screen waits for it. Even counts press, odd counts release.
	 */
	bool press = (self->fTestCount & 1) == 0;
	self->key(kHIDUsage_Csmr_Menu, press);
	if (++self->fTestCount < 60) {
		sender->setTimeoutMS(press ? 100 : self->fTestSecs * 1000);
	}
}

#if XNU_TARGET_OS_OSX
bool
SweetHIDPointer::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) {
		return false;
	}
	int v = 0;
	fPixels = PE_parse_boot_argn("sweetptrpx", &v, sizeof(v)) && v;
	/*
	 * The panel is an absolute pointer while undocked. Docking switches this service to trackpad mode: one finger
	 * moves the pointer by how far it slides; a tap clicks; tap, then touch again
	 * and slide, drags; two fingers slide to scroll; a two-finger tap is a right click; three fingers down hold the
	 * button and slide to drag (move windows by the title bar); two fingers zoom, four swipe (SweetPad.h).
	 * The screen size follows SweetFramebuffer's sweetfb_rot / sweetfb_div (1560x720 by default).
	 */
	uint32_t rot = 1, div = 2;
	(void)PE_parse_boot_argn("sweetfb_rot", &rot, sizeof(rot));
	(void)PE_parse_boot_argn("sweetfb_div", &div, sizeof(div));
	if (div < 1 || div > 4) {
		div = 2;
	}
	/* 2026-12-10: trackpad mode by default, docked or not; boot-arg sweetpad=0 starts as a touchscreen. Five fingers
	 * down together switch between the two at any time (toggleMode). */
	int padDefault = 1;
	(void)PE_parse_boot_argn("sweetpad", &padDefault, sizeof(padDefault));
	fPad = padDefault != 0;
	fModeLatch = false;
	(void)PE_parse_boot_argn("sweetpadhaptic", &gPadTickGain, sizeof(gPadTickGain));
	fScreenW = (int)((rot == 0 ? 1440u : 3120u) / div);
	fScreenH = (int)((rot == 0 ? 3120u : 1440u) / div);
	fPanelW = fScreenW;
	fPanelH = fScreenH;
	fGesture.out = &sPadOut;
	fGesture.c = this;
	fGestureLock = IOLockAlloc();
	fCoastTimer = IOTimerEventSource::timerEventSource(this, &SweetHIDPointer::coastFired);
	if (!fGestureLock || !fCoastTimer || _hidWorkLoop->addEventSource(fCoastTimer) != kIOReturnSuccess) {
		return false;
	}
	padUnits();
	setProperty(kIOHIDProductKey, "Sweet touch pointer");
	setProperty("HIDPointerAccelerationType", "HIDMouseAcceleration");
	gSweetPointer = this;
	registerService();
	IOLog("SWEET HID: touch pointer registered (%s, screen %dx%d)\n", fPad ? "trackpad" : fPixels ? "pixel positions" :
	    "normalised positions", fScreenW, fScreenH);
	return true;
}

/* how the desktop lies on the panel: boot-arg sweetfb_rot (default 1, landscape), as SweetFramebuffer.cpp */
static int
sweet_hid_rot(void)
{
	static int rot = -1;
	if (rot < 0) {
		uint32_t r = 1;
		(void)PE_parse_boot_argn("sweetfb_rot", &r, sizeof(r));
		rot = (r == 0 || r == 3) ? (int)r : 1;
	}
	return rot;
}

void
SweetHIDPointer::point(IOFixed nx, IOFixed ny, int px, int py, bool down, bool was)
{
	/* 2026-11-22: the screen is turned by boot-arg sweetfb_rot (SweetFramebuffer.cpp, default 1): so is the pointer */
	const int rot = sweet_hid_rot();
	const IOFixed one = 0x10000;
	IOFixed rx = nx, ry = ny;
	if (rot == 1) {
		rx = ny;
		ry = one - nx;
	} else if (rot == 3) {
		rx = one - ny;
		ry = nx;
	}
	rx = rx < 0 ? 0 : (rx > one ? one : rx);
	ry = ry < 0 ? 0 : (ry > one ? one : ry);
	IOFixed x = fPixels ? (IOFixed)(px << 16) : rx;
	IOFixed y = fPixels ? (IOFixed)(py << 16) : ry;
	IOHIDEvent *event;
	/*
	 * 2026-11-22: a touch puts the pointer somewhere new and presses in the same instant. A mouse never does; the
	 * press is sent as its own event after a move-only one, so the press is taken where the finger is.
	 */
	if (down && !was) {
		event = IOHIDEvent::absolutePointerEvent(mach_absolute_time(), x, y, 0, 0, 0);
		if (event) {
			dispatchEvent(event);
			event->release();
		}
	}
	event = IOHIDEvent::absolutePointerEvent(mach_absolute_time(), x, y, 0, down ? 1 : 0, was ? 1 : 0);
	if (event) {
		dispatchEvent(event);
		event->release();
	}
	static uint32_t logged;
	if (down != was && logged < 40) {
		logged++;
		IOLog("SWEET HID: pointer %s at %d.%03d, %d.%03d (panel %d,%d)\n", down ? "down" : "up",
		    x >> 16, (int)(((x & 0xffff) * 1000) >> 16), y >> 16, (int)(((y & 0xffff) * 1000) >> 16), px, py);
	}
}
#endif

#if XNU_TARGET_OS_OSX
/* Normalised panel position -> screen pixels << 8, turned as the screen is (sweetfb_rot). */
void
SweetHIDPointer::toScreen(IOFixed nx, IOFixed ny, int64_t *sx, int64_t *sy)
{
	const int rot = sweet_hid_rot();
	const IOFixed one = 0x10000;
	IOFixed rx = nx, ry = ny;
	if (rot == 1) {
		rx = ny;
		ry = one - nx;
	} else if (rot == 3) {
		rx = one - ny;
		ry = nx;
	}
	*sx = ((int64_t)rx * fScreenW) >> 8;
	*sy = ((int64_t)ry * fScreenH) >> 8;
}

/*
 * 2026-12-13: the wheel's speed. The scroll goes to WindowServer as is (this IOHIDSystem stand-in takes no
 * HIDParameters, so System Settings' scrolling speed and com.apple.scrollwheel.scaling never reach it): one line per
 * notch was slow. kern.sweet_scroll_lines: lines per notch (default 4, 1..40). kern.sweet_scroll_accel: notches
 * coming fast scroll further, x2 under 60 ms apart and x3 under 25 ms (1 on, 0 off).
 */
static uint32_t gScrollLines = 4, gScrollAccel = 1;
SYSCTL_UINT(_kern, OID_AUTO, sweet_scroll_lines, CTLFLAG_RW | CTLFLAG_LOCKED, &gScrollLines, 0,
    "lines a mouse wheel notch scrolls (1..40)");
SYSCTL_UINT(_kern, OID_AUTO, sweet_scroll_accel, CTLFLAG_RW | CTLFLAG_LOCKED, &gScrollAccel, 0,
    "mouse wheel acceleration: fast notches scroll further (0 off)");

/*
 * 2026-12-13: USB mice and keyboards boost the CPU like a touch does. The governor (bsd/dev/sweet_cpufreq.c) holds the
 * A76 domains up for 300 ms after a touch and renews it on every frame for 2 s after one; docked on macOS there is no
 * touch, so dragging a window ran on whatever rows the 20 ms load samples had reached (WindowServer's frames at
 * 27-32 ms). At most one boost call per 50 ms.
 */
static void
sweet_usb_input_boost(uint64_t now)
{
	static uint64_t last, gap;
	if (gap == 0) {
		nanoseconds_to_absolutetime(50 * NSEC_PER_MSEC, &gap);
	}
	if (now - last >= gap) {
		last = now;
		sweet_cpufreq_boost();
	}
}

static int
sweet_scroll_scale(int notches, uint64_t now, uint64_t *last)
{
	if (!notches) {
		return 0;
	}
	uint32_t lines = gScrollLines < 1 ? 1 : (gScrollLines > 40 ? 40 : gScrollLines);
	uint32_t mul = 1;
	if (gScrollAccel && *last) {
		uint64_t ns;
		absolutetime_to_nanoseconds(now - *last, &ns);
		mul = ns < 25 * NSEC_PER_MSEC ? 3 : (ns < 60 * NSEC_PER_MSEC ? 2 : 1);
	}
	*last = now;
	return notches * (int)(lines * mul);
}

/*
 * 2026-12-09: USB boot-protocol mice (userland/usb/sweet-usbhidd.m reads them, kern.sweet_usbhid below): a relative
 * move with the mouse's buttons (bit 0 left, 1 right, 2 middle), then the wheel(s) as a scroll in lines
 * (sweet_scroll_scale: kern.sweet_scroll_lines per notch, faster when the notches come fast).
 */
void
SweetHIDPointer::usbMouse(int dx, int dy, int wheel, int hwheel, uint32_t b)
{
	uint64_t now = mach_absolute_time();
	sweet_usb_input_boost(now);
	if (dx || dy || b != fUsbButtons) {
		IOHIDEvent *event = IOHIDEvent::relativePointerEvent(now, dx, dy, 0, b, fUsbButtons);
		if (event) {
			dispatchEvent(event);
			event->release();
		}
		fUsbButtons = b;
	}
	if (wheel || hwheel) {
		static uint64_t lastV, lastH;
		wheel = sweet_scroll_scale(wheel, now, &lastV);
		hwheel = sweet_scroll_scale(hwheel, now, &lastH);
		IOHIDEvent *event = IOHIDEvent::scrollEvent(now, hwheel, wheel, 0);
		if (event) {
			dispatchEvent(event);
			event->release();
		}
	}
}

void
SweetHIDPointer::buttons(uint32_t b)
{
	IOHIDEvent *event = IOHIDEvent::relativePointerEvent(mach_absolute_time(), 0, 0, 0, b, fButtons);
	if (event) {
		dispatchEvent(event);
		event->release();
	}
	fButtons = b;
}

/*
 * 2026-11-22: a light click from the vibration motor for each trackpad click and drag start, as a MacBook's trackpad
 * gives. The lightest tap waveform (2) at a low gain, played from a thread call (sweet_haptic.c) so the touch thread
 * never waits on the motor's I2C. Boot-arg sweetpadhaptic=N sets the gain (0 = off; Android's strongest is 0x80).
 */
extern "C" int sweet_haptic_tick(unsigned wave, unsigned gain);

/*
 * Tunable while running: sysctl -w kern.sweet_pad_haptic_gain=N (0 = off .. 128) and kern.sweet_pad_haptic_wave=W
 * (OnePlus RAM waveforms: 2 light, 5 medium, 20 heavy tap, 10 the buzz, played once here). Default: waveform 10 at
 * 0x80, chosen on the phone (waveform 2 at 0x20 was too faint).
 */
SYSCTL_UINT(_kern, OID_AUTO, sweet_pad_haptic_gain, CTLFLAG_RW | CTLFLAG_LOCKED, &gPadTickGain, 0,
    "trackpad click strength (0 off .. 128)");
SYSCTL_UINT(_kern, OID_AUTO, sweet_pad_haptic_wave, CTLFLAG_RW | CTLFLAG_LOCKED, &gPadTickWave, 0,
    "trackpad click waveform (2 light, 5 medium, 20 heavy)");

void
SweetHIDPointer::tick(void)
{
	unsigned g = gPadTickGain > 0x80 ? 0x80 : gPadTickGain;
	if (g) {
		(void)sweet_haptic_tick(gPadTickWave ? gPadTickWave : 10, g);
	}
}

/*
 * 2026-12-28: the gestures of a Mac's trackpad (SweetPad.h). Scrolling has phases and coasts, two fingers zoom, four swipe between spaces, to Mission Control
 * and to the app's windows. Apple's own way is a multitouch device whose raw frames MultitouchSupport turns into these events; ours come ready-made, as
 * IOHIDFamily defines them (IOHIDEventTypes.h): WindowServer gets the same event types either way.
 * kern.sweet_pad_gestures: 1 zoom, 2 four-finger swipes, 4 scroll phases and coasting (7: all; 0: as before). kern.sweet_pad_flip turns a swipe's direction
 * round: 1 sideways, 2 up and down, 4 apart and together.
 */
static unsigned int gPadGestures = 7, gPadFlip = 0;
SYSCTL_UINT(_kern, OID_AUTO, sweet_pad_gestures, CTLFLAG_RW | CTLFLAG_LOCKED, &gPadGestures, 0,
    "trackpad: 1 zoom, 2 four-finger swipes, 4 scroll phases and coasting");
SYSCTL_UINT(_kern, OID_AUTO, sweet_pad_flip, CTLFLAG_RW | CTLFLAG_LOCKED, &gPadFlip, 0,
    "trackpad swipes the other way: 1 sideways, 2 up and down, 4 apart and together");

static uint64_t
sweet_pad_now(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

void
SweetHIDPointer::padMove(void *c, int dx, int dy)
{
	SweetHIDPointer *self = (SweetHIDPointer *)c;
	IOHIDEvent *event = IOHIDEvent::relativePointerEvent(mach_absolute_time(), dx, dy, 0, self->fButtons, self->fButtons);
	if (event) {
		self->dispatchEvent(event);
		event->release();
	}
}

void
SweetHIDPointer::padButtons(void *c, uint32_t mask)
{
	((SweetHIDPointer *)c)->buttons(mask);
}

void
SweetHIDPointer::padScroll(void *c, int32_t x, int32_t y, int phase, int coast)
{
	SweetHIDPointer *self = (SweetHIDPointer *)c;
	IOOptionBits options = 0;
	if (gPadGestures & 4) {
		static const IOOptionBits momentum[] = {
			[PAD_COAST_NONE] = 0,
			[PAD_COAST_START] = (IOOptionBits)kIOHIDEventScrollMomentumStart << kIOHIDEventScrollMomentumShift,
			[PAD_COAST_GO] = (IOOptionBits)kIOHIDEventScrollMomentumContinue << kIOHIDEventScrollMomentumShift,
			[PAD_COAST_END] = (IOOptionBits)kIOHIDEventScrollMomentumEnd << kIOHIDEventScrollMomentumShift,
			[PAD_COAST_CUT] = ((IOOptionBits)kIOHIDEventScrollMomentumEnd << kIOHIDEventScrollMomentumShift) |
			    ((IOOptionBits)kIOHIDEventScrollMomentumInterrupted << kIOHIDEventScrollMomentumLowerShift),
			[PAD_COAST_WILL] = (IOOptionBits)kIOHIDEventScrollMomentumWillBegin << kIOHIDEventScrollMomentumLowerShift,
		};
		options = ((IOOptionBits)phase << kIOHIDEventEventOptionPhaseShift) | momentum[coast];
	} else if (coast != PAD_COAST_NONE || (x == 0 && y == 0)) {
		return;
	}
	IOHIDEvent *event = IOHIDEvent::scrollEventWithFixed(mach_absolute_time(), (IOFixed)x, (IOFixed)y, 0, options);
	if (event) {
		self->dispatchEvent(event);
		event->release();
	}
	static unsigned said;
	if ((phase == PAD_BEGAN || phase == PAD_ENDED) && said < 12) {
		said++;
		IOLog("SWEET PAD: scroll %s\n", phase == PAD_BEGAN ? "begins" : coast == PAD_COAST_WILL ? "ends, coasting" : "ends");
	}
}

void
SweetHIDPointer::padZoom(void *c, int32_t by, int phase)
{
	SweetHIDPointer *self = (SweetHIDPointer *)c;
	if (!(gPadGestures & 1)) {
		return;
	}
	/* the same on every axis: which one WindowServer reads is not written down anywhere */
	IOHIDEvent *event = IOHIDEvent::zoomEvent(mach_absolute_time(), (IOFixed)by, (IOFixed)by, (IOFixed)by,
	    (IOOptionBits)phase << kIOHIDEventEventOptionPhaseShift);
	if (event) {
		self->dispatchEvent(event);
		event->release();
	}
	static unsigned said;
	if (phase != PAD_CHANGED && said < 12) {
		said++;
		IOLog("SWEET PAD: zoom %s\n", phase == PAD_BEGAN ? "begins" : "ends");
	}
}

void
SweetHIDPointer::padSwipe(void *c, int motion, int32_t progress, int32_t speed, int phase)
{
	SweetHIDPointer *self = (SweetHIDPointer *)c;
	if (!(gPadGestures & 2)) {
		return;
	}
	if (gPadFlip & (motion == PAD_HORIZONTAL ? 1u : motion == PAD_VERTICAL ? 2u : 4u)) {
		progress = -progress;
		speed = -speed;
	}
	const uint64_t now = mach_absolute_time();
	const IOOptionBits options = (IOOptionBits)phase << kIOHIDEventEventOptionPhaseShift;
	IOHIDEvent *event = IOHIDEvent::withType(kIOHIDEventTypeDockSwipe, options);
	if (!event) {
		return;
	}
	event->setTimeStamp(now);
	event->setPhase((IOHIDEventPhaseBits)phase);
	event->setIntegerValue(kIOHIDEventFieldDockSwipeMotion, motion);
	event->setIntegerValue(kIOHIDEventFieldDockSwipeFlavor, kIOHIDGestureFlavorDockPrimary);
	event->setFixedValue(kIOHIDEventFieldDockSwipeProgress, (IOFixed)progress);
	event->setFixedValue(motion == PAD_VERTICAL ? kIOHIDEventFieldDockSwipePositionY : kIOHIDEventFieldDockSwipePositionX, (IOFixed)progress);
	if (phase == PAD_ENDED) {
		/* which way, and how fast: decides whether the next space is taken */
		const uint32_t mask = motion == PAD_HORIZONTAL ? (progress > 0 ? kIOHIDSwipeRight : kIOHIDSwipeLeft) :
		    motion == PAD_VERTICAL ? (progress > 0 ? kIOHIDSwipeDown : kIOHIDSwipeUp) : (progress > 0 ? kIOHIDScaleExpand : kIOHIDScaleContract);
		event->setIntegerValue(kIOHIDEventFieldDockSwipeMask, mask);
		IOHIDEvent *velocity = IOHIDEvent::withType(kIOHIDEventTypeVelocity);
		if (velocity) {
			velocity->setTimeStamp(now);
			velocity->setFixedValue(motion == PAD_VERTICAL ? kIOHIDEventFieldVelocityY : motion == PAD_SCALE ? kIOHIDEventFieldVelocityZ :
			    kIOHIDEventFieldVelocityX, (IOFixed)speed);
			event->appendChild(velocity);
			velocity->release();
		}
	}
	self->dispatchEvent(event);
	event->release();
	static unsigned said;
	if (phase != PAD_CHANGED && said < 24) {
		said++;
		IOLog("SWEET PAD: %s swipe %s at %d%%\n", motion == PAD_HORIZONTAL ? "sideways" : motion == PAD_VERTICAL ? "up/down" : "pinch",
		    phase == PAD_BEGAN ? "begins" : phase == PAD_ENDED ? "ends" : "is cancelled", (int)((int64_t)progress * 100 / PAD_ONE));
	}
}

void
SweetHIDPointer::padTick(void *c)
{
	((SweetHIDPointer *)c)->tick();
}

const struct pad_out SweetHIDPointer::sPadOut = {
	.move = SweetHIDPointer::padMove,
	.buttons = SweetHIDPointer::padButtons,
	.scroll = SweetHIDPointer::padScroll,
	.zoom = SweetHIDPointer::padZoom,
	.swipe = SweetHIDPointer::padSwipe,
	.tick = SweetHIDPointer::padTick,
};

/* a swipe's whole way (the next space) is 35 mm of the glass (71 x 154 mm), whatever the screen's size in pixels */
void
SweetHIDPointer::padUnits(void)
{
	const int rot = sweet_hid_rot();
	fGesture.unit_x = PAD_PX(fScreenW) * 35 / (rot == 0 ? 71 : 154);
	fGesture.unit_y = PAD_PX(fScreenH) * 35 / (rot == 0 ? 154 : 71);
}

void
SweetHIDPointer::coastFired(OSObject *owner, IOTimerEventSource *sender)
{
	SweetHIDPointer *self = OSDynamicCast(SweetHIDPointer, owner);
	if (!self) {
		return;
	}
	/* never wait here: this runs inside the work loop's gate, and the touch thread, with the lock, sends events that need the gate */
	if (!IOLockTryLock(self->fGestureLock)) {
		sender->setTimeoutMS(2);
		return;
	}
	pad_coast(&self->fGesture, sweet_pad_now());
	const bool more = self->fGesture.coasting;
	IOLockUnlock(self->fGestureLock);
	if (more) {
		sender->setTimeoutMS(8);
	}
}

void
SweetHIDPointer::pad(int count, const IOFixed *nx, const IOFixed *ny)
{
	int64_t x[PAD_FINGERS], y[PAD_FINGERS];
	for (int i = 0; i < count && i < PAD_FINGERS; i++) {
		toScreen(nx[i], ny[i], &x[i], &y[i]);
	}
	IOLockLock(fGestureLock);
	const bool was = fGesture.coasting;
	pad_frame(&fGesture, sweet_pad_now(), count, x, y);
	const bool now = fGesture.coasting;
	IOLockUnlock(fGestureLock);
	if (now && !was) {
		if (gPadGestures & 4) {
			fCoastTimer->setTimeoutMS(8);
		} else {
			padStop();
		}
	}
}

/* nothing held, nothing half done: the screen or the mode changes */
void
SweetHIDPointer::padStop(void)
{
	IOLockLock(fGestureLock);
	pad_reset(&fGesture, sweet_pad_now());
	IOLockUnlock(fGestureLock);
	if (fButtons != 0) {
		buttons(0);
	}
}

void
SweetHIDPointer::setClamshell(bool active, uint32_t width, uint32_t height)
{
	if (active && (width < 320 || height < 240 || width > 8192 || height > 8192)) {
		IOLog("SWEET HID: refusing invalid clamshell pointer bounds %ux%u\n", width, height);
		return;
	}
	/* Do not carry a held click or a partial gesture across display removal. */
	padStop();
	/* 2026-12-10: the external display only changes the pointer's bounds; the mode (trackpad / touchscreen) is the
	 * user's, switched with five fingers (toggleMode). */
	fScreenW = active ? (int)width : fPanelW;
	fScreenH = active ? (int)height : fPanelH;
	padUnits();
	IOLog("SWEET HID: touch bounds %dx%d (%s), mode %s\n", fScreenW, fScreenH, active ? "external display" : "panel",
	    fPad ? "trackpad" : "touchscreen");
}

void
SweetHIDPointer::toggleMode(void)
{
	/* end whatever the current mode was doing: no held button or half gesture carries over */
	padStop();
	fPad = !fPad;
	fModeLatch = true;
	tick();
	IOLog("SWEET HID: five fingers: touch is now a %s\n", fPad ? "trackpad" : "touchscreen");
}

/* relish118: the desktop's size, the pointer's bounds, wherever it is shown */
extern "C" void sweet_hid_set_screen(uint32_t rot, uint32_t width, uint32_t height);
extern "C" void
sweet_hid_set_screen(__unused uint32_t rot, uint32_t width, uint32_t height)
{
	if (gSweetPointer != NULL) {
		gSweetPointer->setClamshell(true, width, height);
	}
}

extern "C" void
sweet_hid_set_clamshell(int active, uint32_t width, uint32_t height)
{
	if (gSweetPointer != NULL) {
		gSweetPointer->setClamshell(active != 0, width, height);
	}
}
#endif

bool
SweetHIDTouch::start(IOService *provider)
{
	fLock = IOLockAlloc();
	if (!fLock || !IOHIDEventService::start(provider)) {
		return false;
	}
	/* GUACAMOLE: the 1440x3120 panel shows the whole display (scaled up by
	 * SweetFramebuffer, or native with sweetfb_native=1), so panel pixels
	 * normalise directly against the panel size. */
	fLogicalW = 1440;
	fLogicalH = 3120;
	fOffX = 0;
	fOffY = 0;
	/* The digitizer covers the main display (backboardd maps it 1:1). */
	setProperty("DisplayIntegrated", kOSBooleanTrue);
#if XNU_TARGET_OS_OSX
	/* WindowServer maps digitizers to displays by this property. The synthetic
	 * built-in panel is the primary display (the HID/display logs call it "main").
	 * macOS only (2026-11-22): on iOS backboardd maps digitizers by it too, "main" is no iOS display, and every
	 * touch was dropped (the first iOS kernel built after the macOS work had no touch). */
	setProperty("displayUUID", "main");
#endif
	setProperty("SurfaceWidth", (unsigned long long)(71 << 16), 32);	/* mm, 16.16: 1440 px @516 ppi */
	setProperty("SurfaceHeight", (unsigned long long)(154 << 16), 32);	/* 3120 px @516 ppi */
	gSweetTouch = this;
	registerService();
	IOLog("SWEET HID: touch registered\n");
	return true;
}

/*
 * relish141: with the display off two taps wake, not one (a pocket did too often): each short and in one place, the second soon after the first and near
 * it, with one finger. Nothing may lie over the proximity sensor and it may not be dark around the phone. kern.sweet_tap_wake: 2 (the default), 1 one tap is
 * enough, 0 none; kern.sweet_wake_dark: darker than so many tenths of a lux (5), 0 never mind. True: this finger coming down wakes the phone. fLock held.
 */
bool
SweetHIDTouch::tapWakes(int finger, bool was, bool down, int x, int y, uint64_t now)
{
	const int near_px = 320, still_px = 110;        /* 16 and 5 mm */
	uint64_t ns;
	if (!sweet_display_off) {
		fTapClean = false;
		fTapUp = 0;
		return false;
	}
	if (down && was) {
		if (__builtin_abs(x - fTapX) > still_px || __builtin_abs(y - fTapY) > still_px) {
			fTapClean = false;
		}
		return false;
	}
	if (!down) {
		absolutetime_to_nanoseconds(now - fTapDown, &ns);
		fTapUp = fTapClean && ns < 350 * NSEC_PER_MSEC ? now : 0;
		fTapClean = false;
		return false;
	}
	bool alone = true;
	for (int i = 0; i < SWEET_TOUCH_FINGERS; i++) {
		alone = alone && (i == finger || !fDown[i]);
	}
	const bool dark = sweet_wake_dark > 0 && sweet_tenth_lux >= 0 && sweet_tenth_lux < sweet_wake_dark;
	if (!alone || gSweetProximityNear || dark || sweet_tap_wake <= 0) {
		fTapClean = false;
		fTapUp = 0;
		return false;
	}
	absolutetime_to_nanoseconds(now - fTapUp, &ns);
	const bool second = fTapUp != 0 && ns < 450 * NSEC_PER_MSEC && __builtin_abs(x - fTapX) < near_px && __builtin_abs(y - fTapY) < near_px;
	fTapClean = !second;
	fTapUp = 0;
	fTapX = x;
	fTapY = y;
	fTapDown = now;
	return second || sweet_tap_wake == 1;
}

void
SweetHIDTouch::touch(int finger, bool down, int x, int y)
{
	uint64_t now = mach_absolute_time();
	IOHIDEvent *collection;
	bool any = false;

	if (finger < 0 || finger >= SWEET_TOUCH_FINGERS) {
		return;
	}
	/* GUACAMOLE: clamp to the 1440x3120 panel, not sweet's 1080x2400 (that
	 * clamp hid the right quarter and the bottom quarter of the screen,
	 * including the home-indicator swipe). */
	x = x < 0 ? 0 : (x > fLogicalW - 1 ? fLogicalW - 1 : x);
	y = y < 0 ? 0 : (y > fLogicalH - 1 ? fLogicalH - 1 : y);

	IOLockLock(fLock);
	bool was = fDown[finger];
	/* Panel pixels -> normalised display coordinates (whole panel = whole display). */
	IOFixed nx = (IOFixed)(((int64_t)(x + fOffX) << 16) / fLogicalW);
	IOFixed ny = (IOFixed)(((int64_t)(y + fOffY) << 16) / fLogicalH);
	bool moved = down && (nx != fX[finger] || ny != fY[finger]);
	if (was == down && !moved) {
		IOLockUnlock(fLock);
		return;
	}
#if !XNU_TARGET_OS_OSX
	const bool wakes = tapWakes(finger, was, down, x, y, now);
#endif
	if (!was && down) {
		fEdge[finger] = x < SWEET_TOUCH_EDGE_PX || x > fLogicalW - 1 - SWEET_TOUCH_EDGE_PX ||
		    y < SWEET_TOUCH_EDGE_PX || y > fLogicalH - 1 - SWEET_TOUCH_EDGE_PX;
		/*
		 * relish63, tap to wake: with the backlight off backboardd ignores every touch ("ignoring touch event (backlight
		 * dim/off)") but those whose event mask has the Tap bit, as Apple's controller sets it on a tap in its low-power
		 * mode ("received tapToWake"). The finger that wakes the phone (tapWakes) carries it until it lifts.
		 */
		fWake[finger] = false;
#if !XNU_TARGET_OS_OSX
		fWake[finger] = wakes;
#endif
	}

	collection = IOHIDEvent::digitizerEvent(now, 0, kIOHIDDigitizerTransducerTypeHand, false, 0, 0, 0);
	if (!collection) {
		IOLockUnlock(fLock);
		return;
	}
	collection->setIntegerValue(kIOHIDEventFieldDigitizerCollection, TRUE);

	UInt32 cmask = 0;
	for (int i = 0; i < SWEET_TOUCH_FINGERS; i++) {
		bool d = (i == finger) ? down : fDown[i];
		if (i != finger && !d) {
			continue;
		}
		IOFixed fx = (i == finger && down) ? nx : fX[i];
		IOFixed fy = (i == finger && down) ? ny : fY[i];
		IOHIDEvent *child = IOHIDEvent::digitizerEvent(now, (UInt32)i + 2, kIOHIDDigitizerTransducerTypeFinger,
		    d, d ? 1 : 0, fx, fy);
		if (!child) {
			continue;
		}
		UInt32 mask = fEdge[i] ? kIOHIDDigitizerEventFromEdgeTip : 0;
		if (i == finger) {
			if (was != down) {
				mask |= kIOHIDDigitizerEventTouch | kIOHIDDigitizerEventRange;
			}
			if (moved) {
				mask |= kIOHIDDigitizerEventPosition;
			}
			if (!was && down) {
				mask |= kIOHIDDigitizerEventIdentity;
			}
			if (fWake[i]) {
				mask |= kIOHIDDigitizerEventTap;
			}
		}
		child->setIntegerValue(kIOHIDEventFieldDigitizerIndex, i);
		child->setIntegerValue(kIOHIDEventFieldDigitizerIdentity, i + 2);
		child->setIntegerValue(kIOHIDEventFieldDigitizerTouch, d);
		child->setIntegerValue(kIOHIDEventFieldDigitizerEventMask, mask);
		/* iOS 26: backboardd copies this event bit into the touches it delivers
		 * (UIKit takes a touch without it as indirect); IOHIDEventDriver sets it
		 * for touch screens. The service property alone is no longer enough. */
		child->setIntegerValue(kIOHIDEventFieldDigitizerIsDisplayIntegrated, 1);
		collection->appendChild(child);
		child->release();
		cmask |= mask;
		any |= d;
	}
	fDown[finger] = down;
	/*
	 * 2026-11-22: the pointer releases where the finger last was. A lift's own coordinates are not a position (often
	 * 0,0), so the mouse-up went to a corner: menus and buttons, which act on mouse-up, never got the click; only
	 * things that act on mouse-down (the keyboard panel's keys) did.
	 */
	const IOFixed pnx = down ? nx : fX[finger], pny = down ? ny : fY[finger];
	if (down) {
		fX[finger] = nx;
		fY[finger] = ny;
	}
#if XNU_TARGET_OS_OSX
	/* trackpad: the fingers down after this event (fDown is updated below) and the first five positions */
	int padCount = 0;
	IOFixed padX[PAD_FINGERS] = {}, padY[PAD_FINGERS] = {};
	for (int i = 0; i < SWEET_TOUCH_FINGERS; i++) {
		if ((i == finger) ? down : fDown[i]) {
			if (padCount < PAD_FINGERS) {
				padX[padCount] = fX[i];
				padY[padCount] = fY[i];
			}
			padCount++;
		}
	}
#endif
	collection->setFixedValue(kIOHIDEventFieldDigitizerX, nx);
	collection->setFixedValue(kIOHIDEventFieldDigitizerY, ny);
	collection->setIntegerValue(kIOHIDEventFieldDigitizerRange, any);
	collection->setIntegerValue(kIOHIDEventFieldDigitizerTouch, any);
	collection->setIntegerValue(kIOHIDEventFieldDigitizerEventMask, cmask);
	collection->setIntegerValue(kIOHIDEventFieldDigitizerButtonMask, any ? 1 : 0);
	collection->setIntegerValue(kIOHIDEventFieldDigitizerIsDisplayIntegrated, 1);
	IOLockUnlock(fLock);
	if (!was && down) {
		sweet_cpufreq_boost();
	}

#if XNU_TARGET_OS_OSX
	/*
	 * 2026-11-22: on macOS WindowServer also takes this display-integrated digitizer as a pointing device, with the
	 * panel's (unrotated) positions: a second click stream besides SweetHIDPointer's, somewhere else in landscape.
	 * The pointer alone is the input; boot-arg sweettouchdigi=1 sends the digitizer events too, as before.
	 */
	static int digi = -1;
	if (digi < 0) {
		int v = 0;
		digi = PE_parse_boot_argn("sweettouchdigi", &v, sizeof(v)) && v ? 1 : 0;
	}
	if (digi) {
		dispatchEvent(collection);
	}
#else
	dispatchEvent(collection);
#endif
#if XNU_TARGET_OS_OSX
	if (gSweetPointer && padCount >= 5 && !gSweetPointer->fModeLatch) {
		/* release the absolute pointer's button first if finger 0 is holding it */
		if (!gSweetPointer->fPad && fDown[0]) {
			gSweetPointer->point(fX[0], fY[0], x, y, false, true);
		}
		gSweetPointer->toggleMode();
	}
	if (gSweetPointer && gSweetPointer->fModeLatch) {
		if (padCount == 0) {
			gSweetPointer->fModeLatch = false;      /* all fingers up: the new mode starts with the next touch */
		}
	} else {
		if (finger == 0 && gSweetPointer) {
			if (!gSweetPointer->fPad) {
				gSweetPointer->point(pnx, pny, x, y, down, was);
			}
		}
		if (gSweetPointer && gSweetPointer->fPad) {
			gSweetPointer->pad(padCount, padX, padY);
		}
	}
#endif
	if (was != down) {
		/* SWEET diagnostics: per client, queue head/tail after this event, notifications,
		 * events enqueued, enqueue failures, open state. head catching up with tail = the
		 * client (backboardd) reads the queue. */
		char q[160];
		int qn = 0;
		q[0] = 0;
		IOLockLock(_clientLock);
		OSArray *cl = _clients;
		cl->retain();
		IOLockUnlock(_clientLock);
		for (unsigned int ci = 0; ci < cl->getCount() && ci < 3; ci++) {
			IOHIDEventServiceClient *data = (IOHIDEventServiceClient *)cl->getObject(ci);
			IOHIDEventServiceUserClient *uc = data ? OSDynamicCast(IOHIDEventServiceUserClient, data->client) : NULL;
			if (!uc) {
				continue;
			}
			uint32_t h, t, dr;
			uint64_t no, ev;
			int st;
			uc->sweetQueueStats(&h, &t, &no, &ev, &dr, &st);
			qn += snprintf(q + qn, sizeof(q) - (size_t)qn, " [q h=%u t=%u notes=%llu ev=%llu drop=%u st=%d]",
			    h, t, (unsigned long long)no, (unsigned long long)ev, dr, st);
			if (qn >= (int)sizeof(q)) {
				break;
			}
		}
		cl->release();
		IOLog("SWEET HID: touch %d %s at %d,%d%s%s\n", finger, down ? "down" : "up", x, y,
		    fEdge[finger] ? " edge" : "", q);
	}
	collection->release();
}

UInt32
SweetHIDMotionService::getPrimaryUsage()
{
	return 0;
}

UInt32
SweetHIDMotionService::getProductID()
{
	return 0;
}

void
SweetHIDMotionService::free(void)
{
	OSSafeReleaseNULL(fLastEvent);
	IOHIDEventService::free();
}

IOHIDEvent *
SweetHIDMotionService::copyEvent(IOHIDEventType type, IOHIDEvent *matching __unused,
	IOOptionBits options __unused)
{
	UInt32 kind = getKind();
	IOHIDEventType expected = kind == 4 ? kIOHIDEventTypeOrientation :
	    kind == 5 ? kIOHIDEventTypeAmbientLightSensor : kind == 6 ? kIOHIDEventTypeProximity : kIOHIDEventTypeNULL;
	if (!expected || (type != expected && type != kIOHIDEventTypeNULL)) {
		return NULL;
	}
	if (gSweetMotionPropertyLock) IOLockLock(gSweetMotionPropertyLock);
	IOHIDEvent *event = fLastEvent;
	if (event) event->retain();
	if (gSweetMotionPropertyLock) IOLockUnlock(gSweetMotionPropertyLock);
	if (!event) {
		UInt64 timestamp = mach_absolute_time();
		if (kind == 4) {
			event = IOHIDEvent::orientationEvent(timestamp, kIOHIDOrientationTypeCMUsage);
		} else if (kind == 5) {
			event = IOHIDEvent::ambientLightSensorEvent(timestamp, 100, 0, 0, 0, 0);
			if (event) event->setDoubleValue(kIOHIDEventFieldAmbientLightSensorIlluminance, 100.0, 0);
		} else {
			event = IOHIDEvent::proximityEvent(timestamp, 0, 0);
		}
		if (kind == 4 && event) {
			event->setIntegerValue(kIOHIDEventFieldOrientationDeviceOrientationUsage, 0x65);
			UInt64 sensorTime = timestamp;
			IOHIDEvent *child = IOHIDEvent::vendorDefinedEvent(timestamp, 0xff15, 2, 0,
			    (UInt8 *)&sensorTime, (UInt32)sizeof(sensorTime));
			if (!child) {
				event->release();
				event = NULL;
			} else {
				event->appendChild(child);
				child->release();
			}
		}
	}
	return event;
}

static bool
sweet_hid_log_property_once(const OSString *key)
{
	if (!key || !gSweetMotionPropertyLock || !gSweetMotionLoggedProperties) return false;
	bool first = true;
	IOLockLock(gSweetMotionPropertyLock);
	for (unsigned i = 0; i < gSweetMotionLoggedProperties->getCount(); i++) {
		OSString *saved = OSDynamicCast(OSString, gSweetMotionLoggedProperties->getObject(i));
		if (saved && saved->isEqualTo(key)) {
			first = false;
			break;
		}
	}
	if (first && gSweetMotionLoggedProperties->getCount() < 64) {
		gSweetMotionLoggedProperties->setObject((OSObject *)key);
	} else if (gSweetMotionLoggedProperties->getCount() >= 64) {
		first = false;
	}
	IOLockUnlock(gSweetMotionPropertyLock);
	return first;
}

bool
SweetHIDMotionService::start(IOService *provider)
{
	fLastEvent = NULL;
	if (!IOHIDEventService::start(provider)) {
		return false;
	}
	if (!gSweetMotionPropertyLock) gSweetMotionPropertyLock = IOLockAlloc();
	if (!gSweetMotionLoggedProperties) gSweetMotionLoggedProperties = OSArray::withCapacity(16);
	UInt32 kind = getKind();
	if (kind < 1 || kind > 6) {
		return false;
	}
	/* Slot values are also the gSweetMotion routing indices. Keep each product
	 * name aligned with its class/usage; the old array was short and shifted. */
	static const char *const products[SWEET_MOTION_SLOTS] = {
		"", "Sweet accelerometer", "Sweet gyroscope", "Sweet compass",
		"Sweet Apple motion orientation", "Sweet 6-axis gyroscope", "Sweet 6-axis motion",
		"Sweet vendor accelerometer", "Sweet vendor compass", "Sweet motion accelerometer",
		"Sweet motion gyro", "Sweet Sensor-page orientation", "Sweet Apple device state",
		"Sweet Sensor-page accelerometer", "Sweet Apple ambient light", "Sweet Apple proximity",
		"Sweet vendor gyroscope"
	};
	UInt32 slot = getSlot();
	if (slot >= sizeof(gSweetMotion) / sizeof(gSweetMotion[0]) || slot >= sizeof(products) / sizeof(products[0])) return false;
	setProperty(kIOHIDProductKey, products[slot]);
	/* relish61: the HID system takes this as the interval when no app gives one, and set the 10 ms default on the accelerometer,
	 * gyro and magnetometer for good: slpid ran the sensors at 100 Hz all the time. 20 Hz unless somebody asks for more. */
	if (kind <= 3) setProperty("ReportInterval", 50000ULL, 32);
	if (kind == 5) setProperty("ReportInterval", 100000ULL, 32);
	if (kind == 6) {
		/* Redfin 0971: locationd/backboardd require these before accepting built-in proximity. */
		setProperty("DisplayIntegrated", kOSBooleanTrue);
		setProperty("ProtectedAccess", kOSBooleanFalse);
		setProperty("SensorPropertySupported", kOSBooleanTrue);
		setProperty("ReportInterval", 100000ULL, 32);
	}
	/* AppleSPU's iOS service matcher queries these descriptor keys directly as
	 * well as DeviceUsagePairs; keep them explicit for its CoreMotion plugin.
	 */
	setProperty(kIOHIDDeviceUsagePageKey, getPrimaryUsagePage(), 32);
	setProperty(kIOHIDDeviceUsageKey, getPrimaryUsage(), 32);
	/* locationd groups the component IMUs using this integer property. */
	setProperty("IMULocationID", 1, 32);
	if (kind == 2) {
		/* GYTT is a CFData/NSData property containing factory gyro temperature
		 * calibration points. An empty data object explicitly means no factory
		 * table is available; it carries no invented bias or temperature data.
		 */
		UInt8 empty = 0;
		OSData *gytt = OSData::withBytes(&empty, 0);
		if (gytt) {
			setProperty("GYTT", gytt);
			gytt->release();
		}
	}
	/* Each advertised pair is a primary service identity of its own. */
	{
		OSArray *pairs = OSArray::withCapacity(1);
		OSDictionary *pair = OSDictionary::withCapacity(2);
		OSNumber *page = OSNumber::withNumber(getPrimaryUsagePage(), 32);
		OSNumber *usage = OSNumber::withNumber(getPrimaryUsage(), 32);
		if (pair != NULL && page != NULL && usage != NULL) {
			pair->setObject(kIOHIDDeviceUsagePageKey, page);
			pair->setObject(kIOHIDDeviceUsageKey, usage);
			if (pairs != NULL) pairs->setObject(pair);
		}
		if (pairs != NULL) setProperty(kIOHIDDeviceUsagePairsKey, pairs);
		OSSafeReleaseNULL(pair);
		OSSafeReleaseNULL(page);
		OSSafeReleaseNULL(usage);
		OSSafeReleaseNULL(pairs);
	}
	if (slot == 8) {
		/* relish61: locationd and CoreLocation (CLPlatformInfo::supportsCompass) say the phone has a compass only when a
		 * service matches IOPropertyMatch { name = compass }, as the magnetometer of Apple's sensor coprocessor does;
		 * MobileGestalt looks for one by that name. Without it: "Compass service missing" and no heading at all. */
		setName("compass");
		setProperty("name", "compass");
	}
	gSweetMotion[slot] = this;
	registerService();
	static const char *const eventTypes[] = { "none", "accelerometer", "gyro", "compass", "orientation", "ambient-light", "proximity" };
	IOLog("SWEET HID: service %s page=0x%x usage=0x%x event=%s posts kind=%u\n",
	    products[slot], (unsigned)getPrimaryUsagePage(), (unsigned)getPrimaryUsage(),
	    eventTypes[kind], (unsigned)kind);
	if (slot == 1) {
		sweet_hid_event_stress_if_requested();
	}
	return true;
}

IOReturn
SweetHIDMotionService::setProperties(OSObject *properties)
{
	OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
	if (!dictionary) return kIOReturnBadArgument;
	OSCollectionIterator *iterator = OSCollectionIterator::withCollection(dictionary);
	if (!iterator) return kIOReturnNoMemory;
	OSString *key;
	while ((key = OSDynamicCast(OSString, iterator->getNextObject())) != NULL) {
		OSObject *value = dictionary->getObject(key);
		if (value) setProperty(key, value);
		OSNumber *number = OSDynamicCast(OSNumber, value);
		if (number && key->isEqualTo("ReportInterval") && getSlot() < SWEET_MOTION_SLOTS) {
			gSweetMotionInterval[getSlot()] = number->unsigned32BitValue();
		}
		if (sweet_hid_log_property_once(key)) {
			IOLog("SWEET HID: stored motion property %s\n", key->getCStringNoCopy());
		}
	}
	iterator->release();
	return kIOReturnSuccess;
}

bool
SweetHIDPlaceholder::start(IOService *provider)
{
	if (!IOHIDEventService::start(provider)) return false;
	IOLog("SWEET HID: placeholder service registered page=%u usage=%u\n",
	    (unsigned)getPrimaryUsagePage(), (unsigned)getPrimaryUsage());
	return true;
}

UInt32
SweetHIDPlaceholder::getPrimaryUsagePage()
{
	return 0;
}

UInt32
SweetHIDPlaceholder::getPrimaryUsage()
{
	return 0;
}

IOReturn
SweetHIDPlaceholder::setProperties(OSObject *properties)
{
	OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
	if (!dictionary) return kIOReturnBadArgument;
	OSCollectionIterator *iterator = OSCollectionIterator::withCollection(dictionary);
	if (!iterator) return kIOReturnNoMemory;
	OSString *key;
	while ((key = OSDynamicCast(OSString, iterator->getNextObject())) != NULL) {
		OSObject *value = dictionary->getObject(key);
		if (value) setProperty(key, value);
		if (sweet_hid_log_property_once(key)) {
			IOLog("SWEET HID: stored motion property %s\n", key->getCStringNoCopy());
		}
	}
	iterator->release();
	return kIOReturnSuccess;
}

static bool
sweet_hid_motion_fixed(float value, IOFixed *fixed)
{
	/* IOHID motion fields are signed 16.16. Reject NaN/inf and unrepresentable input. */
	if (value != value || value < -32768.0f || value > 32767.0f) {
		return false;
	}
	*fixed = (IOFixed)(value * 65536.0f);
	return true;
}

static bool
sweet_hid_append_orientation_child(IOHIDEvent *parent, UInt64 timestamp, UInt8 orientation)
{
	if (!parent || orientation < 1 || orientation > 5) {
		return false;
	}
	IOHIDEvent *child = IOHIDEvent::vendorDefinedEvent(timestamp,
	    SWEET_HID_PAGE_APPLE_MOTION, SWEET_HID_USAGE_ORIENTATION, 0,
	    &orientation, sizeof(orientation));
	if (!child) {
		return false;
	}
	/* appendChild stores a retained reference; release our construction ref. */
	parent->appendChild(child);
	child->release();
	return true;
}

/* Redfin 0971/1031: CLOrientationNotifier expects 0x64 + UIDeviceOrientation
 * (not the plain 1..6 value) and reads a monotonic 64-bit sensor timestamp
 * from child 0, vendor usage {0xff15, 2}. */
static IOHIDEvent *
sweet_hid_orientation_event(UInt64 timestamp, UInt32 orientation)
{
	if (orientation < 1 || orientation > 6) return NULL;
	IOHIDEvent *event = IOHIDEvent::orientationEvent(timestamp, kIOHIDOrientationTypeCMUsage);
	if (!event) return NULL;
	event->setIntegerValue(kIOHIDEventFieldOrientationDeviceOrientationUsage,
	    (SInt32)(0x64u + orientation));
	UInt64 sensorTime = timestamp;
	IOHIDEvent *child = IOHIDEvent::vendorDefinedEvent(timestamp, 0xff15, 2, 0,
	    (UInt8 *)&sensorTime, (UInt32)sizeof(sensorTime));
	if (!child) {
		event->release();
		return NULL;
	}
	event->appendChild(child);
	child->release();
	return event;
}

static bool
sweet_hid_serialized_orientation_child(OSData *serialized, UInt8 expected,
	    UInt32 *payloadLength)
{
	if (payloadLength) {
		*payloadLength = 0;
	}
	if (!serialized) {
		return false;
	}
	const UInt8 *bytes = (const UInt8 *)serialized->getBytesNoCopy();
	IOByteCount total = serialized->getLength();
	IOByteCount rootOffset = sizeof(IOHIDSystemQueueElement);
	if (!bytes || total < rootOffset + sizeof(IOHIDEventData)) {
		return false;
	}
	IOHIDEventData root;
	bcopy(bytes + rootOffset, &root, sizeof(root));
	if (root.type != kIOHIDEventTypeAccelerometer ||
	    root.size < sizeof(IOHIDEventData)) {
		return false;
	}
	IOByteCount childOffset = rootOffset + root.size;
	/* ABI 26 writes a queue header before every child record. Older mode does not. */
	for (unsigned form = 0; form < 2; form++) {
		IOByteCount recordOffset = childOffset + (form ? sizeof(IOHIDSystemQueueElement) : 0);
		if (recordOffset > total || total - recordOffset < sizeof(IOHIDVendorDefinedEventData)) {
			continue;
		}
		IOHIDVendorDefinedEventData vendor;
		bcopy(bytes + recordOffset, &vendor, sizeof(vendor));
		if (vendor.type != kIOHIDEventTypeVendorDefined ||
		    vendor.size < sizeof(vendor) ||
		    vendor.size > total - recordOffset ||
		    vendor.length > vendor.size - sizeof(vendor) ||
		    vendor.length == 0) {
			continue;
		}
		if (payloadLength) {
			*payloadLength = vendor.length;
		}
		return vendor.length == 1 && bytes[recordOffset + sizeof(vendor)] == expected;
	}
	return false;
}

static void
sweet_hid_event_stress_if_requested(void)
{
	int enabled = 0;
	PE_parse_boot_argn("sweethidstress", &enabled, sizeof(enabled));
	if (!enabled || __atomic_exchange_n(&gSweetHIDStressRan, 1, __ATOMIC_RELAXED)) {
		return;
	}
	IOLog("SWEET HID: event stress start count=10000\n");
	for (UInt32 i = 0; i < 10000; i++) {
		UInt8 orientation = (UInt8)(1 + (i % 5));
		IOHIDEvent *parent = IOHIDEvent::accelerometerEvent(mach_absolute_time(), 0, 0, -(1 << 16),
		    kIOHIDMotionTypeNormal, (IOHIDMotionPath)0, i + 1);
		if (!parent || !sweet_hid_append_orientation_child(parent, mach_absolute_time(), orientation)) {
			OSSafeReleaseNULL(parent);
			IOLog("SWEET HID: event stress failed at %u (event/append)\n", (unsigned)i);
			return;
		}
		OSData *serialized = parent->createBytes();
		UInt32 payloadLength = 0;
		bool valid = sweet_hid_serialized_orientation_child(serialized, orientation, &payloadLength);
		OSSafeReleaseNULL(serialized);
		parent->release();
		if (!valid) {
			IOLog("SWEET HID: event stress failed at %u (serialized length=%u expected=1)\n",
			    (unsigned)i, (unsigned)payloadLength);
			return;
		}
		if (((i + 1) % 1000) == 0) {
			IOLog("SWEET HID: event stress progress %u/10000\n", (unsigned)(i + 1));
		}
	}
	IOLog("SWEET HID: event stress PASS count=10000\n");
}

void
SweetHIDMotionService::emit(const sweet_motion_sample *sample)
{
	if (!sample) {
		return;
	}
	UInt32 kind = getKind();
	UInt64 timestamp = sample->ts ? sample->ts : mach_absolute_time();
	UInt32 seq = __atomic_add_fetch(&gSweetMotionSequence[kind], 1, __ATOMIC_RELAXED);
	IOHIDEvent *event = NULL;
	if (kind == 4) {
		if (sample->orient < 1 || sample->orient > 6) {
			return;
		}
		/* The provisional-orientation payload accepts values 1..5. Keep the
		 * last supported value while the platform is face-down (UIDevice 6).
		 */
		if (sample->orient <= 5) {
			__atomic_store_n(&gSweetOrientation, sample->orient, __ATOMIC_RELAXED);
		}
		event = sweet_hid_orientation_event(timestamp, sample->orient);
	} else if (kind == 5) {
		float lux = sample->v[0];
		float cct = sample->v[1];
		if (lux != lux || lux < 0.0f) lux = 0.0f;
		if (cct != cct || cct < 0.0f) cct = 0.0f;
		UInt32 level = lux >= 4294967040.0f ? 0xffffffffu : (UInt32)(lux + 0.5f);
		/* Qualcomm sns_ambient_light: data[0]=lux, data[1]=raw ADC; slpid places
		 * optional CCT in v[1] and the raw channel in v[2]. */
		float rawf = sample->v[2];
		UInt32 raw = rawf != rawf || rawf < 0.0f ? 0u : rawf >= 4294967040.0f ? 0xffffffffu : (UInt32)(rawf + 0.5f);
		event = IOHIDEvent::ambientLightSensorEvent(timestamp, level, raw, 0, 0, 0);
		if (event) {
			event->setDoubleValue(kIOHIDEventFieldAmbientLightSensorIlluminance, lux, 0);
			if (cct > 0.0f) event->setDoubleValue(kIOHIDEventFieldAmbientLightSensorColorTemperature, cct, 0);
		}
	} else if (kind == 6) {
		bool near = sample->v[0] != 0.0f;
		float rawf = sample->v[1];
		UInt32 raw = rawf != rawf || rawf < 0.0f ? 0u : rawf >= 4294967040.0f ? 0xffffffffu : (UInt32)(rawf + 0.5f);
		IOHIDProximityDetectionMask mask = near ?
		    (kIOHIDProximityDetectionLargeBodyContact | kIOHIDProximityDetectionReceiver) : 0;
		event = IOHIDEvent::proximityEvent(timestamp, mask, raw);
	} else {
		IOFixed x, y, z;
		if (!sweet_hid_motion_fixed(sample->v[0], &x) ||
		    !sweet_hid_motion_fixed(sample->v[1], &y) ||
	    	    !sweet_hid_motion_fixed(sample->v[2], &z)) {
			return;
		}
		switch (kind) {
		case 1:
			event = IOHIDEvent::accelerometerEvent(timestamp, x, y, z, kIOHIDMotionTypeNormal,
			    (IOHIDMotionPath)0, seq);
			if (event) {
				/* CoreMotion's CLProvisionalOrientationNotifier receives the
				 * accelerometer event and searches its event tree for a
				 * vendor-defined payload. _IOHIDEventGetVendorDefinedData calls
				 * _IOHIDEventGetEventWithOptions(type=VendorDefined), which
				 * searches children; a separate top-level event is not found.
				 * Payload byte 0 is the current orientation (1..5). Timestamp is
				 * carried by the HID event, and no confidence field is read.
				 */
				UInt8 orientation = (UInt8)__atomic_load_n(&gSweetOrientation, __ATOMIC_RELAXED);
				if (sweet_hid_append_orientation_child(event, timestamp, orientation) &&
				    !__atomic_exchange_n(&gSweetOrientationPayloadLogged, 1, __ATOMIC_RELAXED)) {
					OSData *serialized = event->createBytes();
					UInt32 payloadLength = 0;
					bool valid = sweet_hid_serialized_orientation_child(serialized, orientation, &payloadLength);
					IOLog("SWEET HID: serialized accel orientation payload length=%u byte=%u valid=%u\n",
					    (unsigned)payloadLength, (unsigned)orientation, valid ? 1u : 0u);
					OSSafeReleaseNULL(serialized);
				}
			}
			break;
		case 2:
			if (getSlot() == 16) {  /* CLGyro takes degrees a second */
				const float deg = 57.2957795f;
				if (!sweet_hid_motion_fixed(sample->v[0] * deg, &x) || !sweet_hid_motion_fixed(sample->v[1] * deg, &y) ||
				    !sweet_hid_motion_fixed(sample->v[2] * deg, &z)) {
					return;
				}
			}
			event = IOHIDEvent::gyroEvent(timestamp, x, y, z, kIOHIDMotionTypeNormal,
			    (IOHIDMotionPath)0, seq);
			break;
		case 3:
			event = IOHIDEvent::compassEvent(timestamp, x, y, z, kIOHIDMotionTypeNormal,
			    (IOHIDMotionPath)0, seq);
			break;
		default:
			return;
		}
	}
	if (event) {
		if (kind == 4 || kind == 5 || kind == 6) {
			if (gSweetMotionPropertyLock) IOLockLock(gSweetMotionPropertyLock);
			IOHIDEvent *old = fLastEvent;
			fLastEvent = event;
			event->retain();
			if (gSweetMotionPropertyLock) IOLockUnlock(gSweetMotionPropertyLock);
			OSSafeReleaseNULL(old);
		}
		dispatchEvent(event);
		event->release();
	}
}

/* one of CoreMotion's own report formats (relish-userland ios/adsp/fusion.h) as a vendor event */
void
SweetHIDMotionService::emitReport(UInt64 timestamp, const UInt8 *data, UInt32 length)
{
	IOHIDEvent *event = IOHIDEvent::vendorDefinedEvent(timestamp, getPrimaryUsagePage(), getPrimaryUsage(), 0,
	    const_cast<UInt8 *>(data), length);
	if (event) {
		dispatchEvent(event);
		event->release();
	}
}

struct sweet_motion_report {
	uint32_t slot, len;
	uint64_t ts;
	uint8_t d[112];
};

/* device motion from slpid: slots 3 and 6 the six-axis report (60 bytes, type 3), slot 2 the nine-axis one (108 bytes, type 2) */
extern "C" int sweet_hid_motion_report(const void *bytes, size_t length);
extern "C" int
sweet_hid_motion_report(const void *bytes, size_t length)
{
	sweet_motion_report r;
	if (!bytes || length != sizeof(r)) {
		return EINVAL;
	}
	memcpy(&r, bytes, sizeof(r));
	/* CoreMotion trusts the type byte and the length: only the two pairs it takes */
	const bool wake = r.slot == 1 && r.len == 26 && r.d[0] == 6;    /* raise to wake: FF0C/3, relish-userland ios/adsp/raise.h */
	if (!wake && !((r.slot == 3 || r.slot == 6) && r.len == 60 && r.d[0] == 3) && !(r.slot == 2 && r.len == 108 && r.d[0] == 2)) {
		return EINVAL;
	}
	SweetHIDMotionService *service = gSweetMotion[r.slot];
	if (service == NULL || (!wake && gSweetMotionInterval[r.slot] == 0)) {
		return ENXIO;           /* nobody asked for it */
	}
	service->emitReport(r.ts ? r.ts : mach_absolute_time(), r.d, r.len);
	return 0;
}

/* the shortest interval asked of a service that sends, in us; 0: none. slpid sets the sensor DSP's rate by it */
extern "C" uint32_t sweet_hid_motion_want(void);
extern "C" uint32_t
sweet_hid_motion_want(void)
{
	static const UInt8 slots[] = { 2, 3, 6, 7, 8, 16 };
	uint32_t want = 0;
	for (unsigned i = 0; i < sizeof(slots); i++) {
		const uint32_t v = gSweetMotionInterval[slots[i]];
		if (v != 0 && (want == 0 || v < want)) {
			want = v;
		}
	}
	return want;
}

/* the same per slot, for slpid-install.sh --log: "slot:us" of every service somebody set an interval on */
extern "C" size_t sweet_hid_motion_asked(char *buf, size_t size);
extern "C" size_t
sweet_hid_motion_asked(char *buf, size_t size)
{
	size_t n = 0;
	buf[0] = 0;
	for (unsigned i = 1; i < SWEET_MOTION_SLOTS && n + 24 < size; i++) {
		if (gSweetMotionInterval[i] != 0) {
			n += (size_t)scnprintf(buf + n, size - n, "%s%u:%u", n ? " " : "", i, (unsigned)gSweetMotionInterval[i]);
		}
	}
	return n;
}

extern "C" int
sweet_hid_motion(const void *bytes, size_t length)
{
	if (!bytes || length != sizeof(sweet_motion_sample)) {
		return EINVAL;
	}
	sweet_motion_sample sample;
	memcpy(&sample, bytes, sizeof(sample));
	if (sample.kind < 1 || sample.kind > 6) {
		return EINVAL;
	}
	if (sample.kind == 6) {
		gSweetProximityNear = sample.v[0] > 0.5f;
	}
	if (sample.kind == 5) {
		sweet_tenth_lux = sample.v[0] >= 0.0f && sample.v[0] < 100000.0f ? (int)(sample.v[0] * 10.0f) : -1;
	}
	bool found = false;
	static const UInt32 slotsByKind[7][5] = {
		{ 0, 0, 0, 0, 0 }, { 1, 6, 7, 9, 13 }, { 2, 5, 10, 16, 0 },
		{ 3, 8, 0, 0, 0 }, { 4, 11, 12, 0, 0 }, { 14, 0, 0, 0, 0 }, { 15, 0, 0, 0, 0 }
	};
	for (unsigned i = 0; i < 5; i++) {
		UInt32 slot = slotsByKind[sample.kind][i];
		if (slot == 0) continue;
		SweetHIDMotionService *service = gSweetMotion[slot];
		if (service != NULL) {
			found = true;
			if (gSweetMotionMute & (1u << slot)) continue;
			service->emit(&sample);
		}
	}
	if (!found) return ENXIO;
	return 0;
}

#if XNU_TARGET_OS_OSX
/*
 * 2026-12-09: kern.sweet_usbhid (write, root): USB keyboards and mice from userland/usb/sweet-usbhidd.m, which reads
 * their boot-protocol reports through IOUSBHost.framework (no IOHIDFamily in this kernel: its classes would collide
 * with the IOHIDEvent / IOHIDEventService stand-ins here). type 1: mouse a=dx b=dy c=wheel d=hwheel e=buttons;
 * type 2: key a=usage (Keyboard/Keypad page, modifiers 0xE0-0xE7) b=down.
 */
struct sweet_usbhid_event {
	int32_t type, a, b, c, d;
	uint32_t e;
};

static int
sweet_usbhid_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	struct sweet_usbhid_event ev[16];
	if (req->newptr == 0) {
		return SYSCTL_OUT(req, "", 0);
	}
	size_t len = req->newlen;
	if (len == 0 || len > sizeof(ev) || len % sizeof(ev[0])) {
		return EINVAL;
	}
	int err = SYSCTL_IN(req, ev, len);
	if (err) {
		return err;
	}
	static uint32_t logged;
	for (size_t i = 0; i < len / sizeof(ev[0]); i++) {
		if (logged < 12) {
			logged++;
			IOLog("SWEET HID: usb %s %d %d %d %d %u\n", ev[i].type == 1 ? "mouse" : "key", ev[i].a, ev[i].b,
			    ev[i].c, ev[i].d, ev[i].e);
		}
		if (ev[i].type == 1 && gSweetPointer) {
			gSweetPointer->usbMouse(ev[i].a, ev[i].b, ev[i].c, ev[i].d, ev[i].e);
		} else if (ev[i].type == 2 && gSweetKeyboard && ev[i].a > 0 && ev[i].a < 0x100) {
			gSweetKeyboard->key((UInt32)ev[i].a, ev[i].b != 0);
		} else if (ev[i].type != 1 && ev[i].type != 2) {
			return EINVAL;
		}
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_usbhid, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, NULL, 0,
    sweet_usbhid_sysctl, "S", "USB keyboard/mouse events (sweet-usbhidd)");
#endif

/* key: 0 power (side button), 1 volume up, 2 volume down, 3 home */
extern "C" void
sweet_hid_key(int key, int down)
{
	static const UInt32 usages[] = {
		kHIDUsage_Csmr_Power, kHIDUsage_Csmr_VolumeIncrement,
		kHIDUsage_Csmr_VolumeDecrement, kHIDUsage_Csmr_Menu,
	};

	if (gSweetButtons && key >= 0 && key < (int)(sizeof(usages) / sizeof(usages[0]))) {
		gSweetButtons->key(usages[key], down != 0);
	}
}

/*
 * Ring/silent switch: a level, not a press, on the Telephony page, usage 0x2E.
 * backboardd takes ringerState = down and names 0 "silent", 1 "tone1", so the
 * value is 1 while the switch is at ring. Returns the number of HID clients so
 * the caller can repeat the initial state until backboardd listens.
 */
extern "C" unsigned
sweet_hid_ringer(int silent)
{
	if (!gSweetButtons) {
		return 0;
	}
	gSweetButtons->key(SWEET_HID_RINGER_SWITCH, silent == 0, kHIDPage_Telephony);
	return gSweetButtons->clients();
}

extern "C" void
sweet_hid_touch(int finger, int down, int x, int y)
{
	if (gSweetTouch) {
		gSweetTouch->touch(finger, down != 0, x, y);
	}
}

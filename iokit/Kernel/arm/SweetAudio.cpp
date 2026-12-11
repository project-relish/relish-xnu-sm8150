/*
 * Built-in IOAudio2 stand-in for SWEET (0226): a silent "IOAudio2Device" so CoreAudio has a built-in device.
 *
 * Why: on iOS every audio route (speaker, receiver, Bluetooth A2DP/HFP) is a port of VirtualAudio's default virtual
 * device ('vdef'), which aggregates the physical built-in devices. On an iPhone X those are IOAudio2 devices of the
 * CS42L75 codec / CS35L26 amp kexts (not in this kernel), so VirtualAudio crashed (image v12 removed it) and
 * Bluetooth headphones could be listed but never selected ("Unable to find endpoint", "Couldn't get the VAD",
 * -66680 Default-InputOutput; research/audio/README.md).
 *
 * Contract (research/audio/coreaudio-ioa2-client-contract.md, iOS 16.7 CoreAudio HALS_IOA2*): matched by class name
 * IOServiceMatching("IOAudio2Device"), user client type 0; registry: device UID / device name / input streams /
 * output streams / controls / clock domain / io buffer frame size / transport type / latencies / safety offsets;
 * stream dictionaries with stream ID, ring buffer frame size and format dictionaries; selectors 2 set control
 * (2 scalars in, 1 out), 3 config change ack (32-byte struct), 5 set stream format (1 scalar + 40-byte ASBD),
 * 6 set stream active (2 scalars), 10 / 11 start / stop IO with flags (1 scalar in, 1 out); memory type 0 = engine
 * status page (>= 0x28 bytes), 0x10000000 + stream ID = that stream's ring.
 *
 * NOT known and guessed here (first round, to be corrected from logs): the identity values (UID/name), the format
 * dictionary layout, and the status page fields. The page is written as AOP's status page is read: 0x00 sample time
 * of the last ring wrap, 0x08 host time (mach_absolute_time) of it, 0x10 and 0x18 an equal sequence counter.
 * Output is discarded, input is zeros; a thread call advances the clock once per ring pass.
 * Every selector, memory type and format is logged ("SWEET AUDIO: ..."). Boot-arg sweetaudio=0: not published.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/proc.h>
#include <mach/message.h>

#define SWEET_AUDIO_RATE        48000u
#define SWEET_AUDIO_RING        4096u           /* frames per ring pass: 85.3 ms */
#define SWEET_AUDIO_IN_STREAM   1u              /* IOAudio2 convention: 1 input, 2 output */
#define SWEET_AUDIO_OUT_STREAM  2u
/*
 * 0233: 4 output channels. VirtualAudio's codec setup looks for the HAL properties ('mute','outp', element 4 / 3)
 * (speaker / receiver); with 2 channels CoreAudio did not turn 0228's mute controls on elements 3 and 4 into those
 * properties (no "creating a speaker port"; apps then failed with AQMEIO "Error -1 getting output port ID").
 */
#define SWEET_AUDIO_OUT_CH      4u

static void
sweet_set_num(OSDictionary *d, const char *key, uint64_t v)
{
	OSNumber *n = OSNumber::withNumber(v, 64);
	if (n != NULL) {
		d->setObject(key, n);
		n->release();
	}
}

static void
sweet_set_str(OSDictionary *d, const char *key, const char *v)
{
	OSString *s = OSString::withCString(v);
	if (s != NULL) {
		d->setObject(key, s);
		s->release();
	}
}

/*
 * one linear PCM format: signed 16-bit packed, interleaved. 0227: "sample rate" is 32.32 fixed point (CoreAudio's
 * HALS_IOA2UCDevice::GetStreamInfoByID_CurrentFormat reads a UInt64; research/audio/device-tree-virtualaudio-identities.md)
 */
static OSDictionary *
sweet_audio_format(uint32_t channels)
{
	OSDictionary *f = OSDictionary::withCapacity(10);
	if (f == NULL) {
		return NULL;
	}
	/*
	 * 0231: min / max as 32.32 too. Plain 48000 read as 32.32 is 0 Hz: VirtualAudio's list of physical formats held
	 * [16/0/2] only, so it "did not contain the current physical stream format" [16/48000/2], set 16/0/2 and timed
	 * out after 2 s waiting for it ("property [pft /glob/0]", "Error 'what' ensuring valid physical stream format").
	 */
	sweet_set_num(f, "sample rate", (uint64_t)SWEET_AUDIO_RATE << 32);
	sweet_set_num(f, "min sample rate", (uint64_t)SWEET_AUDIO_RATE << 32);
	sweet_set_num(f, "max sample rate", (uint64_t)SWEET_AUDIO_RATE << 32);
	sweet_set_num(f, "format ID", 0x6c70636d)  /* 'lpcm' */;
	sweet_set_num(f, "format flags", 0x4 | 0x8);    /* signed integer, packed */
	sweet_set_num(f, "bytes per packet", 2 * channels);
	sweet_set_num(f, "frames per packet", 1);
	sweet_set_num(f, "bytes per frame", 2 * channels);
	sweet_set_num(f, "channels per frame", channels);
	sweet_set_num(f, "bits per channel", 16);
	return f;
}

static OSDictionary *
sweet_audio_stream(uint32_t id, uint32_t channels, uint32_t terminal)
{
	OSDictionary *s = OSDictionary::withCapacity(12);
	OSDictionary *f = sweet_audio_format(channels);
	OSArray *formats = f != NULL ? OSArray::withObjects((const OSObject **)&f, 1, 1) : NULL;
	if (s == NULL || f == NULL || formats == NULL) {
		OSSafeReleaseNULL(s);
		OSSafeReleaseNULL(f);
		OSSafeReleaseNULL(formats);
		return NULL;
	}
	sweet_set_num(s, "stream ID", id);
	sweet_set_num(s, "ring buffer frame size", SWEET_AUDIO_RING);
	sweet_set_num(s, "latency", 0);
	sweet_set_num(s, "safety offset", 64);
	sweet_set_num(s, "min sample rate", (uint64_t)SWEET_AUDIO_RATE << 32);   /* 0231: 32.32 */
	sweet_set_num(s, "max sample rate", (uint64_t)SWEET_AUDIO_RATE << 32);
	/*
	 * the current format both as a dictionary and as the first supported / available one. 0227: CoreAudio reads it
	 * as "current format" ("there is no current format" with 0226's "format") and wants "starting channel" (UInt32,
	 * "there is no starting channel number"); channels of each direction start at 1.
	 */
	s->setObject("format", f);
	s->setObject("current format", f);
	sweet_set_num(s, "starting channel", 1);
	sweet_set_num(s, "terminal type", terminal);   /* 0228: 'spkr' / 'micr' (CoreAudio key "terminal type") */
	s->setObject("supported formats", formats);
	s->setObject("available formats", formats);
	f->release();
	formats->release();
	return s;
}

class IOAudio2Device : public IOService {
	OSDeclareDefaultStructors(IOAudio2Device);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;

	IOBufferMemoryDescriptor *status;
	IOBufferMemoryDescriptor *ring[3];      /* by stream ID (1 input, 2 output) */
	thread_call_t clockCall;
	uint64_t anchor, period, passes, seq;
	bool running;

	void publish(void);
	void tick(void);
	void startIO(void);
	void stopIO(void);
};

OSDefineMetaClassAndStructors(IOAudio2Device, IOService);

static IOAudio2Device *sweet_audio;
static IOLock *sweet_audio_lock;

static void
sweet_audio_tick(thread_call_param_t p0, __unused thread_call_param_t p1)
{
	((IOAudio2Device *)p0)->tick();
}

void
IOAudio2Device::publish(void)
{
	volatile uint64_t *w = (volatile uint64_t *)status->getBytesNoCopy();
	seq++;
	w[2] = seq;
	__builtin_arm_dmb(0xb);                 /* ish: counter before the values (seqlock writer) */
	w[0] = passes * SWEET_AUDIO_RING;
	w[1] = anchor + passes * period;
	__builtin_arm_dmb(0xb);
	w[3] = seq;
}

void
IOAudio2Device::tick(void)
{
	IOLockLock(sweet_audio_lock);
	if (running) {
		/* catch up if the call ran late, so sample and host time stay on one line */
		uint64_t now = mach_absolute_time();
		while (anchor + (passes + 1) * period <= now) {
			passes++;
		}
		/* input stays silent: the ring is never written */
		publish();
		thread_call_enter_delayed(clockCall, anchor + (passes + 1) * period);
	}
	IOLockUnlock(sweet_audio_lock);
}

void
IOAudio2Device::startIO(void)
{
	IOLockLock(sweet_audio_lock);
	if (!running) {
		running = true;
		anchor = mach_absolute_time();
		passes = 0;
		publish();
		thread_call_enter_delayed(clockCall, anchor + period);
	}
	IOLockUnlock(sweet_audio_lock);
}

void
IOAudio2Device::stopIO(void)
{
	IOLockLock(sweet_audio_lock);
	running = false;
	IOLockUnlock(sweet_audio_lock);
	thread_call_cancel(clockCall);
}

bool
IOAudio2Device::start(IOService *provider)
{
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetaudio", &on, sizeof(on));
	if (!on) {
		IOLog("SWEET AUDIO: off (sweetaudio=0)\n");
		return false;
	}
	if (sweet_audio != NULL || !IOService::start(provider)) {
		return false;
	}
	sweet_audio_lock = IOLockAlloc();
	status = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared, page_size, page_size);
	ring[SWEET_AUDIO_IN_STREAM] = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared,
	    round_page(SWEET_AUDIO_RING * 2), page_size);
	ring[SWEET_AUDIO_OUT_STREAM] = IOBufferMemoryDescriptor::withOptions(kIODirectionInOut | kIOMemoryKernelUserShared,
	    round_page(SWEET_AUDIO_RING * 2 * SWEET_AUDIO_OUT_CH), page_size);
	clockCall = thread_call_allocate_with_options(sweet_audio_tick, this, THREAD_CALL_PRIORITY_HIGH, THREAD_CALL_OPTIONS_ONCE);
	if (sweet_audio_lock == NULL || status == NULL || ring[1] == NULL || ring[2] == NULL || clockCall == NULL) {
		IOLog("SWEET AUDIO: out of memory\n");
		return false;
	}
	bzero(status->getBytesNoCopy(), page_size);
	bzero(ring[1]->getBytesNoCopy(), ring[1]->getLength());
	bzero(ring[2]->getBytesNoCopy(), ring[2]->getLength());
	nanoseconds_to_absolutetime((uint64_t)SWEET_AUDIO_RING * NSEC_PER_SEC / SWEET_AUDIO_RATE, &period);

	/*
	 * 0234: terminal types from boot-args too (FourCC as a number), so other device personalities can be tried with
	 * only a new boot image: e.g. sweetaudiotp=0x6d627573 ('mbus') sweetaudioterm=0x68647068 ('hdph')
	 * sweetaudiointerm=0x686d6963 ('hmic') for a wired-headset-like device. Defaults as 0228: 'spkr' / 'micr'.
	 */
	uint32_t outTerm = 0x73706b72, inTerm = 0x6d696372;     /* 'spkr', 'micr' */
	(void)PE_parse_boot_argn("sweetaudioterm", &outTerm, sizeof(outTerm));
	(void)PE_parse_boot_argn("sweetaudiointerm", &inTerm, sizeof(inTerm));
	OSDictionary *in = sweet_audio_stream(SWEET_AUDIO_IN_STREAM, 1, inTerm);
	OSDictionary *out = sweet_audio_stream(SWEET_AUDIO_OUT_STREAM, SWEET_AUDIO_OUT_CH, outTerm);
	OSArray *ins = in != NULL ? OSArray::withObjects((const OSObject **)&in, 1, 1) : NULL;
	OSArray *outs = out != NULL ? OSArray::withObjects((const OSObject **)&out, 1, 1) : NULL;
	/*
	 * 0228: VirtualAudio's codec setup creates "Built-In Speaker" only if the device has the property ('mute',
	 * 'outp', element 4), "Built-In Receiver" for element 3 (research/audio/devicefactory-codec-addendum.md). CoreAudio
	 * turns IOAudio2 controls into those properties; keys per codec-controls-addendum.md.
	 */
	OSArray *controls = OSArray::withCapacity(2);
	for (uint32_t el = 3; controls != NULL && el <= 4; el++) {
		OSDictionary *c = OSDictionary::withCapacity(6);
		if (c == NULL) {
			break;
		}
		sweet_set_num(c, "control ID", 1000 + el);
		sweet_set_num(c, "class", 0x6d757465);         /* 'mute' */
		sweet_set_num(c, "base class", 0x6374726c);    /* 'ctrl': IOAudio2 control base class */
		sweet_set_num(c, "scope", 0x6f757470);         /* 'outp' */
		sweet_set_num(c, "element", el);
		sweet_set_num(c, "value", 0);
		controls->setObject(c);
		c->release();
	}
	if (ins != NULL) {
		setProperty("input streams", ins);
	}
	if (outs != NULL) {
		setProperty("output streams", outs);
	}
	if (controls != NULL) {
		setProperty("controls", controls);
	}
	OSSafeReleaseNULL(in);
	OSSafeReleaseNULL(out);
	OSSafeReleaseNULL(ins);
	OSSafeReleaseNULL(outs);
	OSSafeReleaseNULL(controls);
	setProperty("device UID", "SweetBuiltInAudio");
	setProperty("device name", "Built-In Audio");
	setProperty("clock domain", 1ULL, 32);
	/*
	 * 0254: boot-args sweetaudiouid=STRING / sweetaudioname=STRING replace the device UID / name. On the real D22 the
	 * built-in audio comes from audio-data IOAudio2 devices whose ADT "data-sources" carry the names "Codec",
	 * "Halogen", "Loopback", "Actuator", "Baseband" (research/ipsw-x/d22ap.adt), and VirtualAudio's configuration
	 * factory (research/audio/codec-identity-2235.md) builds its Codec object (speaker / receiver / built-in mic ports)
	 * from entries keyed "Codec", "Speaker", "Voice", "Reference", ... Test: sweetaudiouid=Codec with the transport
	 * left at 'bltn' (sweetaudiotp=0x626c746e), which DeviceFactory_Aspen leaves to that configuration path.
	 */
	{
		char uid[64], nm[64];
		if (PE_parse_boot_arg_str("sweetaudiouid", uid, sizeof(uid)) && uid[0] != 0) {
			setProperty("device UID", uid);
		}
		if (PE_parse_boot_arg_str("sweetaudioname", nm, sizeof(nm)) && nm[0] != 0) {
			setProperty("device name", nm);
		}
	}
	/*
	 * 0232: the device's own nominal rate (32.32). Without it CoreAudio reported kAudioDevicePropertyNominalSampleRate
	 * 0 for the device: VirtualAudio set 48000, read 0, waited 2 s ("timed out ... [nsrt/glob/0] ... on id 33", "Error
	 * 'what' setting sample rate to 48000.000000 Hz on HAL device 33"), fell back to 44100 and failed. The IOAudio2
	 * key is not confirmed, so the likely names are all published (an unread key is harmless).
	 */
	setProperty("sample rate", (unsigned long long)SWEET_AUDIO_RATE << 32, 64);
	setProperty("nominal sample rate", (unsigned long long)SWEET_AUDIO_RATE << 32, 64);
	setProperty("current sample rate", (unsigned long long)SWEET_AUDIO_RATE << 32, 64);
	setProperty("io buffer frame size", 512ULL, 32);
	/*
	 * 0228: VirtualAudio's DeviceFactory_Aspen has no case for 'bltn' (no device object: listed, never adopted).
	 * Handled values: null pci thun strk dprt hdmi mbus usb vlri pair blue. Default 'null' (Device_Null_Aspen, after
	 * which the common codec setup checks the mute elements); boot-arg sweetaudiotp=<32-bit FourCC value> overrides.
	 */
	uint32_t tp = 0x6e756c6c;                       /* 'null' */
	(void)PE_parse_boot_argn("sweetaudiotp", &tp, sizeof(tp));
	setProperty("transport type", (unsigned long long)tp, 32);
	IOLog("SWEET AUDIO: transport %#x, out terminal %#x, in terminal %#x (boot-args sweetaudiotp / sweetaudioterm / "
	    "sweetaudiointerm)\n", tp, outTerm, inTerm);
	setProperty("input latency", 0ULL, 32);
	setProperty("output latency", 0ULL, 32);
	setProperty("input safety offset", 64ULL, 32);
	setProperty("output safety offset", 64ULL, 32);
	setProperty(kIOUserClientClassKey, "IOAudio2DeviceUserClient");
	sweet_audio = this;
	registerService();
	IOLog("SWEET AUDIO: IOAudio2Device \"SweetBuiltInAudio\" registered (silent: %u Hz, out stream %u %u ch, in stream %u "
	    "1 ch, s16, ring %u frames)\n", SWEET_AUDIO_RATE, SWEET_AUDIO_OUT_STREAM, SWEET_AUDIO_OUT_CH, SWEET_AUDIO_IN_STREAM,
	    SWEET_AUDIO_RING);
	return true;
}

/*
 * 0229: CoreAudio writes registry properties (HALB_UCObject::SetProperty -> IORegistryEntrySetCFProperties); the
 * IOService default answers kIOReturnUnsupported, and VirtualAudio then dropped the device: "Could not add
 * PhysicalDevice ID: 33 UID: SweetBuiltInAudio. Reason: CAException (-536870201)" (2026-11-10). Accept every key,
 * keep it as a property of the object written to, log the first 24 writes.
 */
static uint32_t sweet_audio_setprops_logged;

static IOReturn
sweet_audio_set_properties(IORegistryEntry *entry, const char *what, OSObject *properties)
{
	OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
	if (dict == NULL) {
		return kIOReturnBadArgument;
	}
	OSCollectionIterator *it = OSCollectionIterator::withCollection(dict);
	if (it == NULL) {
		return kIOReturnNoMemory;
	}
	char name[32];
	proc_selfname(name, sizeof(name));
	while (OSSymbol *key = OSDynamicCast(OSSymbol, it->getNextObject())) {
		OSObject *value = dict->getObject(key);
		if (sweet_audio_setprops_logged < 24) {
			OSNumber *n = OSDynamicCast(OSNumber, value);
			OSString *s = OSDynamicCast(OSString, value);
			if (n != NULL) {
				IOLog("SWEET AUDIO: %s sets %s property \"%s\" = %llu (%#llx)\n", name, what, key->getCStringNoCopy(),
				    n->unsigned64BitValue(), n->unsigned64BitValue());
			} else {
				IOLog("SWEET AUDIO: %s sets %s property \"%s\" = %s\n", name, what, key->getCStringNoCopy(),
				    s != NULL ? s->getCStringNoCopy() : value != NULL ? value->getMetaClass()->getClassName() : "null");
			}
			sweet_audio_setprops_logged++;
		}
		if (value != NULL) {
			entry->setProperty(key, value);
		}
	}
	it->release();
	return kIOReturnSuccess;
}

IOReturn
IOAudio2Device::setProperties(OSObject *properties)
{
	return sweet_audio_set_properties(this, "device", properties);
}

class IOAudio2DeviceUserClient : public IOUserClient {
	OSDeclareDefaultStructors(IOAudio2DeviceUserClient);

public:
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target,
	    void *reference) APPLE_KEXT_OVERRIDE;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
	bool started;
	mach_port_t notifyPort;                 /* 0230: from registerNotificationPort */
	uint32_t notifyRef;
	void notify(uint32_t type, uint32_t arg0);
};

OSDefineMetaClassAndStructors(IOAudio2DeviceUserClient, IOUserClient);

static uint64_t sweet_audio_logged;     /* selectors already logged (< 64) */
static uint32_t sweet_audio_maps_logged;

IOReturn
IOAudio2DeviceUserClient::setProperties(OSObject *properties)
{
	return sweet_audio_set_properties(this, "user client", properties);
}

IOReturn
IOAudio2DeviceUserClient::clientClose(void)
{
	if (started && sweet_audio != NULL) {
		sweet_audio->stopIO();
	}
	if (notifyPort != MACH_PORT_NULL) {
		releaseNotificationPort(notifyPort);
		notifyPort = MACH_PORT_NULL;
	}
	terminate();
	return kIOReturnSuccess;
}

/*
 * 0230: IOAudio2 notifications, as the HAL's receive handler parses them (research/audio/coreaudio-ioa2-client-
 * contract.md): 24-byte Mach header, refCon (4 bytes) at 0x18, event count (4) at 0x1c, then 32-byte events from
 * 0x20: ID (4), FourCC type (4), 24-byte payload. A real driver sends 'conf' after a configuration change (the HAL
 * hands it back unchanged with selector 3), 'goin' after start and 'halt' after stop. 0226-0229 sent none, and the
 * HAL looped: set format, 2 s, StopIOProcID, "CAException ... ProcessRoute: 'what'", never starting IO.
 */
struct sweet_audio_event {
	uint32_t id;
	uint32_t type;
	uint32_t arg[6];
};
struct sweet_audio_msg {
	mach_msg_header_t header;
	uint32_t refCon;
	uint32_t count;
	struct sweet_audio_event event;
};

static uint32_t sweet_audio_notes_logged;

void
IOAudio2DeviceUserClient::notify(uint32_t type, uint32_t arg0)
{
	if (notifyPort == MACH_PORT_NULL) {
		return;
	}
	struct sweet_audio_msg m;
	bzero(&m, sizeof(m));
	m.header.msgh_bits = MACH_MSGH_BITS(MACH_MSG_TYPE_COPY_SEND, 0);
	m.header.msgh_size = sizeof(m);
	m.header.msgh_remote_port = notifyPort;
	m.header.msgh_local_port = MACH_PORT_NULL;
	m.header.msgh_id = 0;
	m.refCon = notifyRef;
	m.count = 1;
	m.event.id = 0;
	m.event.type = type;
	m.event.arg[0] = arg0;
	mach_msg_return_t kr = mach_msg_send_from_kernel_with_options(&m.header, sizeof(m),
	    (mach_msg_option64_t)MACH_SEND_TIMEOUT, MACH_MSG_TIMEOUT_NONE);
	if (sweet_audio_notes_logged < 40) {
		IOLog("SWEET AUDIO: sent '%c%c%c%c' (arg %u) -> %#x\n", (char)(type >> 24), (char)(type >> 16), (char)(type >> 8),
		    (char)type, arg0, kr);
		sweet_audio_notes_logged++;
	}
}

IOReturn
IOAudio2DeviceUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	char name[32];
	proc_selfname(name, sizeof(name));
	if (notifyPort != MACH_PORT_NULL && notifyPort != port) {
		releaseNotificationPort(notifyPort);
	}
	notifyPort = port;
	notifyRef = (uint32_t)refCon;
	IOLog("SWEET AUDIO: %s notification port type %u refCon %#llx (0230: conf / goin / halt are sent)\n", name, type,
	    (unsigned long long)refCon);
	return kIOReturnSuccess;
}

IOReturn
IOAudio2DeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	IOBufferMemoryDescriptor *md = NULL;
	if (sweet_audio != NULL) {
		if (type == 0) {
			md = sweet_audio->status;
		} else if (type == 0x10000000 + SWEET_AUDIO_IN_STREAM || type == 0x10000000 + SWEET_AUDIO_OUT_STREAM) {
			md = sweet_audio->ring[type - 0x10000000];
		}
	}
	if (sweet_audio_maps_logged < 16) {
		char name[32];
		proc_selfname(name, sizeof(name));
		IOLog("SWEET AUDIO: %s map type %#x -> %s\n", name, type, md != NULL ? "ok" : "unsupported");
		sweet_audio_maps_logged++;
	}
	if (md == NULL) {
		return kIOReturnUnsupported;
	}
	md->retain();
	*memory = md;
	*options = 0;
	return kIOReturnSuccess;
}

IOReturn
IOAudio2DeviceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target,
    __unused void *reference)
{
	for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = 0;
	}
	char name[32];
	proc_selfname(name, sizeof(name));
	switch (selector) {
	case 2:         /* set control value: echo the requested value */
		if (args->scalarInputCount >= 2 && args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = args->scalarInput[1];
		}
		break;
	case 5:         /* set stream format: log the ASBD (only the one published format exists) */
		if (args->structureInputSize >= 40 && args->structureInput != NULL) {
			const uint8_t *a = (const uint8_t *)args->structureInput;
			uint64_t rate;
			uint32_t fmt, flags, bpf, ch, bits;
			memcpy(&rate, a, 8);
			memcpy(&fmt, a + 8, 4);
			memcpy(&flags, a + 12, 4);
			memcpy(&bpf, a + 24, 4);
			memcpy(&ch, a + 28, 4);
			memcpy(&bits, a + 32, 4);
			IOLog("SWEET AUDIO: %s set format stream %llu: rate bits %#llx fmt %#x flags %#x %u B/frame %u ch %u bits\n",
			    name, args->scalarInputCount ? args->scalarInput[0] : 0ULL, rate, fmt, flags, bpf, ch, bits);
		}
		notify(0x636f6e66 /* 'conf' */, args->scalarInputCount ? (uint32_t)args->scalarInput[0] : 0);
		break;
	case 4:         /* 0232: set sample rate (32.32): only 48000 exists; logged, confirmed with 'conf' as a real driver does */
		IOLog("SWEET AUDIO: %s set sample rate %#llx (%llu Hz)\n", name, args->scalarInputCount ? args->scalarInput[0] : 0ULL,
		    args->scalarInputCount ? args->scalarInput[0] >> 32 : 0ULL);
		notify(0x636f6e66 /* 'conf' */, 0);
		break;
	case 3:         /* 0230: the HAL acknowledges a 'conf' */
		IOLog("SWEET AUDIO: %s config change ack (%u bytes)\n", name, args->structureInputSize);
		break;
	case 6:         /* 0230: stream active */
		IOLog("SWEET AUDIO: %s stream %llu active %llu\n", name, args->scalarInputCount ? args->scalarInput[0] : 0ULL,
		    args->scalarInputCount > 1 ? args->scalarInput[1] : 0ULL);
		break;
	case 10:        /* start IO */
		if (sweet_audio != NULL) {
			sweet_audio->startIO();
			started = true;
		}
		IOLog("SWEET AUDIO: %s start IO (flags %#llx)\n", name, args->scalarInputCount ? args->scalarInput[0] : 0ULL);
		notify(0x676f696e /* 'goin' */, 0);
		break;
	case 11:        /* stop IO */
		if (sweet_audio != NULL && started) {
			sweet_audio->stopIO();
			started = false;
		}
		IOLog("SWEET AUDIO: %s stop IO (flags %#llx)\n", name, args->scalarInputCount ? args->scalarInput[0] : 0ULL);
		notify(0x68616c74 /* 'halt' */, 0);
		break;
	default:        /* anything else: accepted */
		break;
	}
	if (selector >= 64 || !(sweet_audio_logged & (1ULL << selector))) {
		if (selector < 64) {
			sweet_audio_logged |= 1ULL << selector;
		}
		IOLog("SWEET AUDIO: %s sel %u in %u/%u out %u/%u -> ok\n", name, selector,
		    args->scalarInputCount, args->structureInputSize,
		    args->scalarOutputCount, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}
#endif /* SWEET */

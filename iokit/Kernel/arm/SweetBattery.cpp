/*
 * Built-in iOS battery bring-up service. Default: 100%, AC, not charging.
 * sweetbattery=1: read-only PM6150 polling every 30 seconds; voltage-derived
 * SOC is an UNCALIBRATED estimate, not a replacement for the Linux QG algo.
 * See report.md for binary evidence, register provenance and integration.
 *
 * sweetbattery=2 (guacamole, OnePlus 7 Pro): read-only PM8150B (SPMI SID 2)
 * polling every 30 seconds. The state of charge is the fuel gauge's own
 * (FG gen4, which runs on the battery profile Android loaded into it), so it
 * is the phone's real percentage, not an estimate. Registers and scales from
 * Linux drivers/power/supply/qcom (fg-reg.h, fg-util.c, smb5-reg.h of the
 * OnePlus SM8150 kernel): monotonic SOC 0x4009 (copy 0x400a), raw 0..255;
 * VBATT 0x41a0 (copy 0x41a6), 122.070 uV; IBATT 0x41a2 (copy 0x41a8),
 * signed, 488.281 uA, positive = discharging. The SMB5 charger registers are
 * those of PM6150 above, on SID 2. Temperature: BATT_INFO_BATT_TEMP 0x4150
 * (11 bits, quarter kelvin, fg-gen3's formula); used only when plausible.
 *
 * 0167, sweetcharge=1 (with sweetbattery=2): nothing set the SMB5 input current limit, so iOS charged
 * at the USB default (~0.5 A into the battery idle, and drained 0.72 A on the charger with video
 * playing). Once APSD is done on an attached input, the USB ICL is set by the source as smb5-lib.c's
 * smblib_set_icl_current() does in high-current mode (USBIN_CURRENT_LIMIT_CFG in 50 mA steps,
 * USBIN_MODE_CHG, no ICL override, ICL_OVERRIDE_AFTER_APSD): a computer's port (SDP) is left at its
 * 500 mA, Type-C Rp 3.0 A 2000 mA, DCP/CDP/OCP or Rp 1.5 A 1500 mA, anything else 1000 mA; the
 * fast charge current is raised to 2000 mA (0.5 C of 4000 mAh) where it is lower. The float voltage
 * is only logged; the charger's own JEITA and AICL stay in charge. Registers: smb5-reg.h of the
 * OnePlus SM8150 kernel.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <device/device_types.h> /* io_buf_ptr_t for private OSKext headers */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
/* bsd/dev/sweet_spmi.c */
extern "C" int sweet_spmi_init(void);
extern "C" int sweet_spmi_read(unsigned sid, unsigned addr, uint8_t *out);
extern "C" int sweet_spmi_write(unsigned sid, unsigned addr, uint8_t value);
/* bsd/dev/sweet_gauge.c: the BQ27541 (2026-11-26, battery health) */
struct sweet_gauge {
	unsigned fcc, design, remaining, cycles, soc, mv, flags;
	int ma, decikelvin;
	unsigned ra_ok;
	uint16_t ra[15];
};
extern "C" int sweet_gauge_read(struct sweet_gauge *g);
extern "C" void sweet_typec_note(const char *fmt, ...) __printflike(1, 2);
#if XNU_TARGET_OS_OSX
/* bsd/dev/sweet_pd.c: USB Power Delivery (2026-12-09) */
extern "C" int sweet_pd_start(void);
extern "C" int sweet_pd_owns_port(void);
extern "C" unsigned sweet_pd_contract_ma(void);
#endif
/* USB-C messages: the kernel log and sysctl kern.sweet_typec */
#define TC_LOG(...) do { IOLog(__VA_ARGS__); sweet_typec_note(__VA_ARGS__); } while (0)

/*
 * 2026-11-27: powerd's battery health reads per-pack data from an "AppleSmartBatteryPack" service (IOServiceMatching,
 * property "ID" = pack index, dictionary "BatteryData" with "Serial" and the capacities; powerd 27.2 ~0x10004a228).
 * On an iPhone that is the battery driver's child; here SweetBattery makes one and keeps its BatteryData current.
 * It carries the same gauge readings as SweetBattery itself and claims nothing else.
 */
class AppleSmartBatteryPack : public IOService {
	OSDeclareDefaultStructors(AppleSmartBatteryPack);
};
OSDefineMetaClassAndStructors(AppleSmartBatteryPack, IOService);
/*
 * 2026-11-27: powerd reads the cell resistance (WeightedRa) per bank: the pack's "BankCount" and its
 * AppleSmartBatteryBank children (found by order), each with its own "BatteryData" (powerd 27.2,
 * _findBankEntryByIndex / _readPackAndBankBatteryData / _batteryBankDataForPack). One cell, one bank.
 */
class AppleSmartBatteryBank : public IOService {
	OSDeclareDefaultStructors(AppleSmartBatteryBank);
};
OSDefineMetaClassAndStructors(AppleSmartBatteryBank, IOService);

class SweetBattery : public IOPMPowerSource {
	OSDeclareDefaultStructors(SweetBattery);
public:
	bool init(OSDictionary *dictionary = NULL) APPLE_KEXT_OVERRIDE;
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;
private:
	IOWorkLoop *fLoop;
	IOTimerEventSource *fTimer;
	bool fTimerAdded, fRunning, fReal, fCharge;
	uint8_t fChargeSeen[3];          /* 0167: APSD result, Rp and ICL last logged */
	int fLastMode, fKind;           /* sweetbattery: 1 PM6150, 2 PM8150B */
	unsigned fDesign, fPolls;       /* design capacity (mAh); polls so far */
	unsigned fTemperature;          /* centidegrees C */
	int fLastUsbIn;                 /* 2026-11-26: USBIN present at the last 1 s check (-1 not read yet) */
	unsigned fTicks;                /* 1 s checks since the last full poll */
	unsigned fContract;             /* 2026-12-28 macOS: the PD contract's mA last acted on */
	unsigned fGaugeFcc, fGaugeDesign, fCycles;  /* 2026-11-26: BQ27541 learned capacity, its design, cycles */
	bool fGaugeOK;
	bool fGaugeSocOK;               /* macOS 2026-12-09: the BQ27541's own state of charge is the percentage */
	unsigned fGaugeSoc;
	unsigned fFuelFailures, fLastFuelFailureAddress;
	int fLastFuelFailureError;
	bool fHaveFuelSample, fFuelExternal, fFuelCapable, fFuelCharging, fFuelFull, fFuelCurrentValid;
	unsigned fFuelPercent, fFuelMV;
	int fFuelMA;
	void pollGauge(void);
	bool fRaOK;                     /* 2026-11-27: the gauge's R_a table (resistance per depth of discharge) */
	uint16_t fRa[15];
	unsigned fWeightedRa;
	AppleSmartBatteryPack *fPack;   /* 2026-11-27: powerd's pack service (see above) */
	AppleSmartBatteryBank *fBank;   /* its one bank */
	bool fOtg, fOtgOn;              /* 2026-11-26: USB-C source role allowed (sweetotg); our 5 V VBUS is on */
	uint8_t fTypecSeen[3];
	uint8_t fDetachSamples;         /* macOS v36: consecutive detached samples with our VBUS on */
	uint8_t fDcdcRtSeen;            /* macOS v36: last DCDC_INT_RT_STS (0x1110) logged */
	void setupTypec(void);
	void checkTypec(void);
	void putNumber(const char *key, UInt32 value);
	void putBool(const char *key, bool value);
	void publish(unsigned percent, unsigned mv, int ma, bool external,
	    bool capable, bool charging, bool full, bool measured, bool currentValid);
	void poll(void);
	void pollFuelGauge(void);
	void configureCharging(void);
	static int readShadow(unsigned address, unsigned copy, uint16_t *value, unsigned *failedAddress);
	static void timerFired(OSObject *owner, IOTimerEventSource *sender);
	static IOReturn stopPolling(OSObject *owner, void *, void *, void *, void *);
	static bool readWord(unsigned address, uint16_t *value);
	static unsigned estimatePercent(unsigned mv);
};
OSDefineMetaClassAndStructors(SweetBattery, IOPMPowerSource);

bool
SweetBattery::init(OSDictionary *dictionary)
{
	/* IOCatalogue calls init(dictionary). This XNU's IOPMPowerSource only
	 * overrides init(void): explicitly run it to allocate its PS dictionary
	 * and symbols, then copy the matching personality into the registry. */
	if (!IOPMPowerSource::init()) {
		return false;
	}
	fLoop = NULL;
	fTimer = NULL;
	fTimerAdded = fRunning = fReal = false;
	if (dictionary) {
		OSCollectionIterator *it = OSCollectionIterator::withCollection(dictionary);
		if (!it) {
			return false;
		}
		OSObject *object;
		bool ok = true;
		while ((object = it->getNextObject())) {
			const OSSymbol *key = OSDynamicCast(OSSymbol, object);
			if (!key || !setProperty(key, dictionary->getObject(key))) {
				ok = false;
				break;
			}
		}
		it->release();
		if (!ok) {
			return false;
		}
	}
	fLastMode = -1;
	fKind = 0;
	fCharge = false;
	fChargeSeen[0] = fChargeSeen[1] = fChargeSeen[2] = 0xff;   /* the first configuration is logged */
	fDesign = 5020;
	fPolls = 0;
	fTemperature = 2500;
	fLastUsbIn = -1;
	fContract = 0;
	fTicks = 0;
	fGaugeFcc = fGaugeDesign = fCycles = 0;
	fGaugeOK = false;
	fFuelFailures = 0;
	fLastFuelFailureAddress = ~0u;
	fLastFuelFailureError = 0;
	fHaveFuelSample = false;
	fFuelExternal = fFuelCapable = fFuelCharging = fFuelFull = fFuelCurrentValid = false;
	fFuelPercent = fFuelMV = 0;
	fFuelMA = 0;
	fRaOK = false;
	fWeightedRa = 0;
	fPack = NULL;
	fBank = NULL;
	fOtg = fOtgOn = false;
	fTypecSeen[0] = fTypecSeen[1] = fTypecSeen[2] = 0xff;
	fDetachSamples = 0;
	fDcdcRtSeen = 0xff;
	return true;
}

void
SweetBattery::putNumber(const char *key, UInt32 value)
{
	const OSSymbol *symbol = OSSymbol::withCString(key);
	OSNumber *number = OSNumber::withNumber(value, 32);
	if (symbol && number) {
		setPSProperty(symbol, number);
	}
	OSSafeReleaseNULL(number);
	OSSafeReleaseNULL(symbol);
}

void
SweetBattery::putBool(const char *key, bool value)
{
	const OSSymbol *symbol = OSSymbol::withCString(key);
	if (symbol) {
		setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
		symbol->release();
	}
}

void
SweetBattery::publish(unsigned percent, unsigned mv, int ma, bool external,
    bool capable, bool charging, bool full, bool measured, bool currentValid)
{
	/*
	 * Use consistent mAh units. powerd computes C*100/M. 2026-11-26: with the BQ27541 read (pollGauge), the
	 * maximum is its learned full charge capacity and the design its design capacity (battery health =
	 * max / design); otherwise both are fDesign.
	 */
	const unsigned design = fGaugeOK ? fGaugeDesign : fDesign;
	const unsigned max = fGaugeOK ? fGaugeFcc : fDesign;
	const unsigned capacity = (max * percent + 50u) / 100u;
	setBatteryInstalled(true);
	setCurrentCapacity(capacity);
	setMaxCapacity(max);
	setExternalConnected(external);
	setExternalChargeCapable(capable);
	setIsCharging(charging);
	setAtWarnLevel(false);
	/* An uncalibrated voltage curve must not assert a critical shutdown. */
	setAtCriticalLevel(false);
	setVoltage(mv);
	setAmperage(ma);
	setTimeRemaining(-1); /* Unknown; never publish zero minutes on error. */
	setCycleCount(fCycles);  /* the BQ27541's cycle count (0 until read) */
	putBool("FullyCharged", full);
	putBool("AppleRawExternalConnected", external);
	putNumber("AppleRawCurrentCapacity", capacity);
	putNumber("AppleRawMaxCapacity", max);
	putNumber("NominalChargeCapacity", max);
	putNumber("DesignCapacity", design);
	putNumber("DesignCycleCount9C", 1000);
	putNumber("MaximumCapacityPercent", design ? (max * 100u + design / 2u) / design : 100u);
	/*
	 * 2026-11-27: powerd's battery health (pack data) finds this service by its "ID" (pack 0) and reads its
	 * "BatteryData" dictionary: Serial (17-19 characters), RemainingCapacity, MaxCapacity, DesignCapacity,
	 * Voltage, AverageCurrent, CycleCount, NominalChargeCapacity, FullyCharged, StateOfCharge,
	 * DesignCycleCount70 / 9C (powerd 27.2, around 0x10004a4a4). Without a Serial: "Failed to get serial
	 * number from pack" and Settings' Battery Health has no data. The BQ27411 has no serial number, so a
	 * fixed ID that is plainly not an Apple serial: it only lets powerd see the same battery across boots.
	 */
	putNumber("ID", 0);
	if (fKind == 2) {
		OSDictionary *data = OSDictionary::withCapacity(12);
		if (data) {
			const char *keys[] = {"CycleCount", "DesignCapacity", "NominalChargeCapacity", "MaxCapacity",
			    "RemainingCapacity", "MaximumCapacityPercent", "StateOfCharge", "Voltage", "AverageCurrent",
			    "DesignCycleCount70", "DesignCycleCount9C"};
			UInt32 values[] = {fCycles, design, max, max, capacity, design ? (max * 100u + design / 2u) / design : 100u,
			    percent, mv, (UInt32)ma, 1000, 1000};
			for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
				OSNumber *number = OSNumber::withNumber(values[i], 32);
				if (number) {
					data->setObject(keys[i], number);
					number->release();
				}
			}
			data->setObject("FullyCharged", full ? kOSBooleanTrue : kOSBooleanFalse);
			if (fRaOK) {
				OSNumber *w = OSNumber::withNumber(fWeightedRa, 32);
				if (w) {
					data->setObject("WeightedRa", w);
					w->release();
				}
				for (unsigned i = 0; i < 15; ++i) {
					char key[8];
					snprintf(key, sizeof(key), "Ra%02u", i);
					OSNumber *n = OSNumber::withNumber(fRa[i], 32);
					if (n) {
						data->setObject(key, n);
						n->release();
					}
				}
			}
			OSString *serial = OSString::withCString("GUAC-BQ27411-0001");
			if (serial) {
				data->setObject("Serial", serial);
				const OSSymbol *serialKey = OSSymbol::withCString("Serial");
				if (serialKey) {
					setPSProperty(serialKey, serial);
					serialKey->release();
				}
				serial->release();
			}
			const OSSymbol *symbol = OSSymbol::withCString("BatteryData");
			if (symbol) {
				setPSProperty(symbol, data);
				symbol->release();
			}
			if (fPack) {
				fPack->setProperty("BatteryData", data);
			}
			if (fBank) {
				fBank->setProperty("BatteryData", data);
			}
			data->release();
		}
	}
	putNumber("InstantAmperage", (UInt32)ma);
	/* iOS battery convention: centidegrees C; 25 C unless measured (fKind 2). */
	putNumber("Temperature", fTemperature);
	putBool("SweetBatteryHardwareSampleValid", measured);
	putBool("SweetBatteryCurrentValid", currentValid);
	putBool("SweetBatterySOCEstimated", measured);
	putBool("SweetBatteryTemperatureEstimated", fTemperature == 2500);
	putBool("SweetBatteryFallback", !measured);
	putNumber("SweetBatteryPercent", percent);

	/* IOPMCopyBatteryInfo's per-source compatibility dictionary. */
	OSDictionary *legacy = OSDictionary::withCapacity(7);
	if (legacy) {
		const char *keys[] = {kIOBatteryCurrentChargeKey, kIOBatteryCapacityKey,
		    kIOBatteryVoltageKey, kIOBatteryAmperageKey, kIOBatteryCycleCountKey,
		    kIOBatteryFlagsKey};
		UInt32 values[] = {capacity, max, mv, (UInt32)ma, fCycles,
		    (UInt32)(kIOBatteryInstalled | (external ? kIOBatteryChargerConnect : 0) |
		    (charging ? kIOBatteryCharge : 0))};
		for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
			OSNumber *number = OSNumber::withNumber(values[i], 32);
			if (number) {
				legacy->setObject(keys[i], number);
				number->release();
			}
		}
		setLegacyIOBatteryInfo(legacy);
		legacy->release();
	}
	updateStatus(); /* Flush PS properties and send 0xe0024100 on change. */
	int mode = measured ? fKind : 0;
	/* Every change of source, and every 10th poll (5 min) for the fuel gauge. */
	if (mode != fLastMode || (mode == 2 && fPolls % 10 == 0)) {
		IOLog("SWEET BATTERY: %s, %u%% %umV %dmA %u.%02uC external=%d charging=%d full=%d\n",
		    mode == 2 ? "PM8150B fuel gauge" : measured ? "PM6150 / estimated SOC" : "static fallback",
		    percent, mv, ma, fTemperature / 100, fTemperature % 100, external, charging, full);
		fLastMode = mode;
	}
}

/* Keep the proven single-byte observer command. Read two matching whole
 * words to reject most torn ADC samples without writing the QG HOLD bit.
 * This is a bounded consistency check, not a hardware snapshot guarantee. */
bool
SweetBattery::readWord(unsigned address, uint16_t *value)
{
	uint16_t previous = 0;
	for (unsigned attempt = 0; attempt < 4; ++attempt) {
		uint8_t lo, hi;
		if (sweet_spmi_read(0, address, &lo) ||
		    sweet_spmi_read(0, address + 1, &hi)) {
			return false;
		}
		uint16_t next = (uint16_t)((unsigned)lo | ((unsigned)hi << 8));
		if (attempt && next == previous) {
			*value = next;
			return true;
		}
		previous = next;
	}
	return false;
}

unsigned
SweetBattery::estimatePercent(unsigned mv)
{
	/* Generic single-cell curve, intentionally NOT advertised as QG SOC.
	 * Load sag, temperature, aging and charging introduce large errors. */
	static const unsigned volts[] = {3400, 3500, 3600, 3700, 3800, 3900,
	    4000, 4100, 4200, 4350};
	static const unsigned soc[] = {1, 5, 10, 20, 40, 60, 75, 85, 93, 100};
	if (mv <= volts[0]) {
		return soc[0];
	}
	for (unsigned i = 1; i < sizeof(volts) / sizeof(volts[0]); ++i) {
		if (mv < volts[i]) {
			return soc[i - 1] + (mv - volts[i - 1]) * (soc[i] - soc[i - 1]) /
			       (volts[i] - volts[i - 1]);
		}
	}
	return 100;
}

/* A 16-bit little-endian FG value and its shadow copy, read until they agree. */
int
SweetBattery::readShadow(unsigned address, unsigned copy, uint16_t *value, unsigned *failedAddress)
{
	for (unsigned attempt = 0; attempt < 4; ++attempt) {
		uint8_t lo, hi, lo2, hi2;
		const unsigned regs[] = {address, address + 1, copy, copy + 1};
		uint8_t *values[] = {&lo, &hi, &lo2, &hi2};
		for (unsigned i = 0; i < 4; ++i) {
			int error = sweet_spmi_read(2, regs[i], values[i]);
			if (error) {
				if (failedAddress) {
					*failedAddress = regs[i];
				}
				return error;
			}
		}
		if (lo == lo2 && hi == hi2) {
			*value = (uint16_t)((unsigned)lo | ((unsigned)hi << 8));
			return 0;
		}
	}
	if (failedAddress) {
		*failedAddress = address;
	}
	return EAGAIN;
}

void
SweetBattery::pollFuelGauge(void)
{
	uint8_t soc = 0, socCopy = 1, usb = 0, path = 0, charger = 0, error = 0, limits = 0, tlo = 0, thi = 0;
	uint16_t rawVoltage = 0, rawCurrent = 0;
	int sampleError = 0;
	unsigned failedAddress = 0;
	for (unsigned attempt = 0; attempt < 4 && soc != socCopy; ++attempt) {
		sampleError = sweet_spmi_read(2, 0x4009, &soc);
		if (sampleError) {
			failedAddress = 0x4009;
			break;
		}
		sampleError = sweet_spmi_read(2, 0x400a, &socCopy);
		if (sampleError) {
			failedAddress = 0x400a;
			break;
		}
	}
	if (!sampleError && soc != socCopy) {
		sampleError = EAGAIN;
		failedAddress = 0x4009;
	}
	if (!sampleError) {
		sampleError = readShadow(0x41a0, 0x41a6, &rawVoltage, &failedAddress);
	}
#define READ_FUEL_REG(reg, dst) do { \
	if (!sampleError) { \
		sampleError = sweet_spmi_read(2, (reg), &(dst)); \
		if (sampleError) failedAddress = (reg); \
	} \
} while (0)
	READ_FUEL_REG(0x1310, usb);
	READ_FUEL_REG(0x110b, path);
	READ_FUEL_REG(0x1006, charger);
	READ_FUEL_REG(0x1007, error);
	READ_FUEL_REG(0x100d, limits);
	/* Keep current coherent with the rest of the held sample; never substitute zero on a failed ADC read. */
	if (!sampleError) {
		sampleError = readShadow(0x41a2, 0x41a8, &rawCurrent, &failedAddress);
	}
	READ_FUEL_REG(0x4150, tlo);
	READ_FUEL_REG(0x4151, thi);
#undef READ_FUEL_REG
	unsigned mv = (unsigned)(((uint64_t)rawVoltage * 122070u) / 1000000u);
	if (!sampleError && (mv < 2800 || mv > 4600)) {
		sampleError = ERANGE;
		failedAddress = 0x41a0;
	}
	fPolls++;
#if XNU_TARGET_OS_OSX
	if (fPolls % 2 == 0) {          /* macOS: the BQ27541 is the percentage (below): every minute */
		pollGauge();
	}
#else
	if (fPolls % 10 == 2) {         /* the gauge: the first timer poll (30-60 s after start), then every 5 min */
		pollGauge();
	}
#endif
	if (sampleError) {
		fFuelFailures++;
		if (failedAddress != fLastFuelFailureAddress || sampleError != fLastFuelFailureError) {
			IOLog("SWEET BATTERY: SPMI poll read %#x failed (%d), consecutive=%u\n",
			    failedAddress, sampleError, fFuelFailures);
			fLastFuelFailureAddress = failedAddress;
			fLastFuelFailureError = sampleError;
		}
		if (fHaveFuelSample && fFuelFailures < 10) {
			publish(fFuelPercent, fFuelMV, fFuelMA, fFuelExternal, fFuelCapable,
			    fFuelCharging, fFuelFull, true, fFuelCurrentValid);
		} else if (fFuelFailures == 10) {
			/* IOPMPowerSource has no unknown-SOC value. After five minutes, fall back to a voltage estimate
			 * from the last known voltage, with charging/external/full cleared; never invent 100% from the error. */
			fTemperature = 2500;
			unsigned fallbackMV = fHaveFuelSample ? fFuelMV : 4200u;
			unsigned fallbackPercent = fHaveFuelSample ? estimatePercent(fallbackMV) : 100u;
			publish(fallbackPercent, fallbackMV, 0, false, false, false, false, false, false);
		}
		return;
	}
	if (fFuelFailures) {
		IOLog("SWEET BATTERY: SPMI sample recovered after %u failed polls\n", fFuelFailures);
	}
	fFuelFailures = 0;
	fLastFuelFailureAddress = ~0u;
	fLastFuelFailureError = 0;
	/* fg_get_msoc(): 255 is full, 0 empty, 1..254 scaled to 1..99. */
	unsigned percent = soc == 255 ? 100 : soc == 0 ? 0 : ((soc - 1u) * 98u + 126u) / 253u + 1u;
#if XNU_TARGET_OS_OSX
	/*
	 * 2026-12-09 (hotdogg): the PM8150B fuel gauge's MSOC is not what OnePlus uses (no battery profile loaded: 1-2 %
	 * at 3.5 V, 1 % while charging); the BQ27541 is (13 % at the same moment). Use its state of charge when read.
	 */
	if (fGaugeSocOK) {
		percent = fGaugeSoc;
	}
#endif
	int signedRaw = (rawCurrent & 0x8000u) ? (int)rawCurrent - 65536 : (int)rawCurrent;
	/* FG: positive = discharging; IOPMPowerSource: positive = charging. */
	int ma = (int)(-((int64_t)signedRaw * 488281) / 1000000);
	bool currentValid = true;
	fTemperature = 2500;
	{
		int kelvin4 = (int)(((unsigned)(thi & 7u) << 8) | tlo);
		int centi = kelvin4 * 25 - 27315;
		if (centi >= 0 && centi <= 7000) {     /* below 0 C: left at 25 C */
			fTemperature = (unsigned)centi;
		}
	}
	bool external = (usb & 0x10u) != 0 && !fOtgOn;   /* our own OTG VBUS is not a charger */
	if (fCharge && external) {
		configureCharging();
	}
	bool capable = external && (path & 0x10u) && (path & 1u) && !(path & 0x40u);
	unsigned state = charger & 7u;
	bool charging = capable && state >= 1 && state <= 4 &&
	    !(error & 2u) && !(limits & 0x0cu);
	bool full = external && (state == 5 || percent == 100) && !(error & 2u);
	fHaveFuelSample = true;
	fFuelPercent = percent;
	fFuelMV = mv;
	fFuelMA = ma;
	fFuelExternal = external;
	fFuelCapable = capable;
	fFuelCharging = charging;
	fFuelFull = full;
	fFuelCurrentValid = currentValid;
	publish(percent, mv, ma, external, capable, charging, full, true, currentValid);
}

/*
 * 2026-11-26: battery health from the BQ27541 (bsd/dev/sweet_gauge.c): its learned full charge capacity, its
 * design capacity and its cycle count, used when plausible; a failed read keeps the last good values.
 */
void
SweetBattery::pollGauge(void)
{
	struct sweet_gauge g = {};
	int err = sweet_gauge_read(&g);
#if XNU_TARGET_OS_OSX
	{
		bool socOK = !err && g.soc <= 100 && g.mv >= 2800 && g.mv <= 4600;
		if (socOK != fGaugeSocOK || (socOK && g.soc != fGaugeSoc && fPolls % 20 == 0)) {
			IOLog("SWEET BATTERY: BQ27541 state of charge %u%% %umV %dmA (%s)\n", g.soc, g.mv, g.ma,
			    socOK ? "the percentage shown" : "not usable, the PMIC estimate is shown");
		}
		if (socOK) {
			fGaugeSoc = g.soc;
		}
		fGaugeSocOK = socOK;
	}
#endif
	bool ok = !err && g.design >= 1000 && g.design <= 10000 && g.fcc >= g.design / 4u &&
	    g.fcc <= g.design + g.design / 5u && g.cycles < 10000;
	if (ok && (!fGaugeOK || g.fcc != fGaugeFcc || g.cycles != fCycles || fPolls % 120 == 2)) {
		IOLog("SWEET BATTERY: BQ27541: full charge %u of %u mAh (%u%%), %u cycles, gauge %u%% %umV %dmA\n",
		    g.fcc, g.design, (g.fcc * 100u + g.design / 2u) / g.design, g.cycles, g.soc, g.mv, g.ma);
	} else if (!err && !ok) {
		IOLog("SWEET BATTERY: BQ27541 values not plausible: fcc %u design %u cycles %u; not used\n",
		    g.fcc, g.design, g.cycles);
	}
	/*
	 * 2026-11-27: powerd's battery health also wants the cell resistance: BatteryData "WeightedRa" (a battery under
	 * powerd's threshold, 492 here, is normal; above it, service; missing: health "not determined", which Settings
	 * shows as an endless spinner) and Ra00-Ra14. The BQ27411's own R_a table (TI units, about milliohms) is used;
	 * WeightedRa is the plain mean of Ra0-Ra12 (the last two only matter near empty). Apple's exact weighting is
	 * not public, so this is an approximation of the same quantity, from the real cell.
	 */
	if (!err && g.ra_ok && !fRaOK) {
		unsigned sum = 0;
		bool sane = true;
		for (unsigned i = 0; i < 15; ++i) {
			fRa[i] = g.ra[i];
			sane = sane && g.ra[i] > 0 && g.ra[i] < 5000;
			if (i < 13) {
				sum += g.ra[i];
			}
		}
		if (sane) {
			fWeightedRa = (sum + 6u) / 13u;
			fRaOK = true;
			IOLog("SWEET BATTERY: BQ27411 R_a table read, WeightedRa %u\n", fWeightedRa);
		}
	}
	if (ok) {
		fGaugeFcc = g.fcc;
		fGaugeDesign = g.design;
		fCycles = g.cycles;
		fGaugeOK = true;
	}
}

/*
 * 2026-11-26: USB-C host power (step 1 of USB accessories). OnePlus's Android kernel (qpnp-smb5.c,
 * smb5-lib.c op_set_prop_otg_switch, typec_sink_insertion; SM8150 P 9.0 source) keeps the port sink-only
 * (TYPE_C_MODE_CFG 0x1544 EN_SNK_ONLY) unless the OTG switch in Settings is on, which sets EN_TRY_SNK
 * (dual role, preferring sink: chargers and computers still see the phone as a device). When the Type-C
 * state machine is attached (0x1509 bit 5) in source mode (TYPE_C_MISC_STATUS 0x150b bit 6) to a sink
 * (TYPE_C_SRC_STATUS 0x1508: Rd-open or Rd-Ra), the dwc3 host start enables the "vbus_dwc3" regulator:
 * DCDC_CMD_OTG 0x1140 bit 0 (smblib_vbus_regulator_enable), under software control (DCDC_OTG_CFG 0x1153
 * bit 1 clear) with the DT's qcom,otg-cl-ua 1.5 A (DCDC_OTG_CURRENT_LIMIT_CFG 0x1152: (1500-500)/500 = 2).
 * Here: the same, checked every second from timerFired. No USB data yet (the host controller is step 2),
 * so an attached device gets power only. VCONN (e-marked adapters) is not driven. Boot-arg sweetotg=0
 * leaves the port sink-only as Android does by default.
 */
void
SweetBattery::setupTypec(void)
{
	int otg = 1;
	(void)PE_parse_boot_argn("sweetotg", &otg, sizeof(otg));
	uint8_t mode = 0, cfg = 0, cl = 0;
	if (sweet_spmi_read(2, 0x1544, &mode) || sweet_spmi_read(2, 0x1153, &cfg) || sweet_spmi_read(2, 0x1152, &cl)) {
		TC_LOG("SWEET TYPEC: PM8150B Type-C registers unreadable; off\n");
		return;
	}
	TC_LOG("SWEET TYPEC: mode cfg %#x otg cfg %#x otg limit %#x (sweetotg=%d)\n", mode, cfg, cl, otg);
	if (!otg) {
		return;
	}
	int we = sweet_spmi_write(2, 0x1140, 0);                  /* VBUS off until a sink is seen */
	int we2 = sweet_spmi_write(2, 0x1153, (uint8_t)(cfg & ~2u));   /* VBUS under software control */
	/*
	 * macOS v36: a USB 2 hub with a flash drive behind it reset every 0.2-0.4 s (root port connect changes, no
	 * Type-C detach) once the drive could be configured: the dock's 5 V sagging. The OTG limit was 0x3 (2 A, the
	 * PMIC's own setting) before this lowered it to OnePlus's DT 1.5 A; macOS keeps 2 A. Boot-arg sweetotgcl=N
	 * (0..5: 0.5 A .. 3 A in 0.5 A steps) chooses it on either OS.
	 */
	unsigned otgcl = 2;
#if XNU_TARGET_OS_OSX
	otgcl = 3;
#endif
	(void)PE_parse_boot_argn("sweetotgcl", &otgcl, sizeof(otgcl));
	if (otgcl > 5) {
		otgcl = 5;
	}
	int we3 = sweet_spmi_write(2, 0x1152, (uint8_t)((cl & ~7u) | otgcl));
	TC_LOG("SWEET TYPEC: OTG current limit %u mA\n", 500u + 500u * otgcl);
	if (we || we2 || we3) {
		TC_LOG("SWEET TYPEC: OTG register writes refused (%d %d %d)\n", we, we2, we3);
	}
	uint8_t now = 0;
	for (unsigned i = 0; i < 10; ++i) {                       /* OnePlus retries this write */
		(void)sweet_spmi_write(2, 0x1544, (uint8_t)((mode & ~0x1fu) | 0x10u));   /* EN_TRY_SNK */
		IOSleep(30);
		if (!sweet_spmi_read(2, 0x1544, &now) && (now & 0x1fu) == 0x10u) {
			fOtg = true;
			break;
		}
	}
	TC_LOG("SWEET TYPEC: dual role (try.SNK) %s, mode cfg %#x\n", fOtg ? "on" : "FAILED", now);
#if XNU_TARGET_OS_OSX
	if (fOtg) {
		(void)sweet_pd_start();        /* PD on top of the dual role port (boot-arg sweetpd=0: off) */
	}
#endif
}

void
SweetBattery::checkTypec(void)
{
	uint8_t sm = 0, misc = 0, src = 0;
	if (sweet_spmi_read(2, 0x1509, &sm) || sweet_spmi_read(2, 0x150b, &misc) || sweet_spmi_read(2, 0x1508, &src)) {
		return;
	}
	bool attached = (sm & 0x20u) != 0, source = attached && (misc & 0x40u);
	bool sink = source && (src & 0x0cu) != 0;                 /* Rd-open or Rd-Ra: a USB device */
	bool vbusError = (misc & 0x10u) != 0;
	bool want = sink && !vbusError;
#if XNU_TARGET_OS_OSX
	/*
	 * 2026-12-09: during and after a PD power role swap (sweet_pd.c) the PD engine drives VBUS and the Type-C mode;
	 * only follow what it did (fOtgOn feeds the charger-present test) and log state changes.
	 */
	if (sweet_pd_owns_port()) {
		uint8_t cmd = 0;
		if (!sweet_spmi_read(2, 0x1140, &cmd)) {
			fOtgOn = (cmd & 1u) != 0;
		}
		fDetachSamples = 0;
		if (sm != fTypecSeen[0] || misc != fTypecSeen[1] || src != fTypecSeen[2]) {
			TC_LOG("SWEET TYPEC: state %#x misc %#x src %#x (PD owns the port, our VBUS %s)\n", sm, misc, src,
			    fOtgOn ? "on" : "off");
			fTypecSeen[0] = sm;
			fTypecSeen[1] = misc;
			fTypecSeen[2] = src;
		}
		return;
	}
	/*
	 * macOS v36: a detach while our VBUS is on is acted on only when seen on two consecutive 1 s samples (a load
	 * step can blip the Type-C state machine; Linux debounces through its interrupts). The DCDC real-time status
	 * (0x1110: OTG fail / overcurrent bits) is logged when it changes, to see a sagging or tripping boost.
	 */
	if (fOtgOn && !want && !vbusError) {
		if (++fDetachSamples < 2) {
			want = true;
		}
	} else {
		fDetachSamples = 0;
	}
	{
		uint8_t rt = 0;
		if (!sweet_spmi_read(2, 0x1110, &rt) && rt != fDcdcRtSeen) {
			TC_LOG("SWEET TYPEC: DCDC_INT_RT_STS %#x (was %#x)\n", rt, fDcdcRtSeen);
			fDcdcRtSeen = rt;
		}
	}
#endif
	if (sm != fTypecSeen[0] || misc != fTypecSeen[1] || src != fTypecSeen[2]) {
		TC_LOG("SWEET TYPEC: state %#x misc %#x src %#x: %s%s%s\n", sm, misc, src,
		    !attached ? "detached" : source ? (sink ? "device attached (phone is host)" : "source role, no device") :
		    "phone is a device (charger / computer)", (misc & 2u) ? ", CC2" : attached ? ", CC1" : "",
		    vbusError ? ", VBUS ERROR" : "");
		fTypecSeen[0] = sm;
		fTypecSeen[1] = misc;
		fTypecSeen[2] = src;
	}
	if (want != fOtgOn) {
		uint8_t cmd = 0;
		(void)sweet_spmi_read(2, 0x1140, &cmd);
		(void)sweet_spmi_write(2, 0x1140, (uint8_t)(want ? (cmd | 1u) : (cmd & ~1u)));
		fOtgOn = want;
		TC_LOG("SWEET TYPEC: 5 V VBUS %s%s\n", want ? "on" : "off", vbusError ? " (VBUS error)" : "");
	}
}

/* 0167: the attached source's input current limit (the header comment). */
void
SweetBattery::configureCharging(void)
{
	uint8_t apsdStatus, apsd, rp, icl, options, override, load, fcc, fv;
	int error;
	if ((error = sweet_spmi_read(2, 0x1307, &apsdStatus)) != 0) {
		IOLog("SWEET CHARGE: SPMI read APSD_STATUS %#x failed (%d)\n", 0x1307u, error);
		return;
	}
	bool apsdDone = (apsdStatus & 1u) != 0; /* APSD_STATUS: DTC done */
#define CHARGE_READ(reg, name, value) do { \
	if ((error = sweet_spmi_read(2, (reg), &(value))) != 0) { \
		IOLog("SWEET CHARGE: SPMI read %s %#x failed (%d)\n", (name), (reg), error); \
		return; \
	} \
} while (0)
	if (apsdDone) {
		CHARGE_READ(0x1308, "APSD_RESULT", apsd);
		CHARGE_READ(0x1506, "TYPEC_RP", rp);
	} else {
		apsd = 0;
		CHARGE_READ(0x1506, "TYPEC_RP", rp);
	}
	CHARGE_READ(0x1370, "USBIN_CURRENT_LIMIT_CFG", icl);
	CHARGE_READ(0x1366, "USBIN_MODE_CHG", options);
	CHARGE_READ(0x1342, "ICL_OVERRIDE", override);
	CHARGE_READ(0x1365, "ICL_OVERRIDE_AFTER_APSD", load);
	CHARGE_READ(0x1061, "FCC_CFG", fcc);
	CHARGE_READ(0x1070, "FLOAT_VOLTAGE_CFG", fv);
#undef CHARGE_READ
	unsigned ma;
	if (!apsdDone) {
		if (rp & 0x02u) {                /* SNK_RP_3P0 */
			ma = 2000;
		} else if (rp & 0x04u) {         /* SNK_RP_1P5 */
			ma = 1500;
		} else {
			ma = 0;                 /* default Rp: leave ICL alone; may be a computer's SDP port */
		}
	} else if (apsd & 0x01u) {              /* SDP_CHARGER: a computer's port */
		ma = 0;
	} else if (rp & 0x02u) {                /* SNK_RP_3P0 */
		ma = 2000;
	} else if ((apsd & 0x0eu) || (rp & 0x04u)) { /* DCP, CDP, OCP; SNK_RP_1P5 */
		ma = 1500;
	} else {
		ma = 1000;
	}
#if XNU_TARGET_OS_OSX
	/*
	 * 2026-12-28: a USB-PD contract decides, not Rp: after the dock's power role swap Rp can stay at "default" (nothing was set then), and with PD 3.0 it
	 * says who may speak. At most 3 A (sweet_pd.c asks for no more); the battery's own limit (FCC) stays at 2 A, the rest runs the phone. The charger's
	 * AICL still backs off when the cable's voltage sags.
	 */
	if (unsigned contract = sweet_pd_contract_ma()) {
		ma = contract > 3000 ? 3000 : contract;
	}
#endif
	bool changed = false;
	if (ma && (icl != ma / 50u || !(options & 1u) || (override & 1u) || !(load & 0x10u))) {
		changed = !sweet_spmi_write(2, 0x1370, (uint8_t)(ma / 50u)) &&
		    !sweet_spmi_write(2, 0x1366, (uint8_t)(options | 1u)) &&            /* USBIN_MODE_CHG */
		    !sweet_spmi_write(2, 0x1342, (uint8_t)(override & ~1u)) &&          /* ICL_OVERRIDE off */
		    !sweet_spmi_write(2, 0x1365, (uint8_t)(load | 0x10u));              /* ICL_OVERRIDE_AFTER_APSD */
	}
	if (fcc < 2000u / 50u) {
		changed |= !sweet_spmi_write(2, 0x1061, (uint8_t)(2000u / 50u));
	}
	if (changed || fChargeSeen[0] != apsd || fChargeSeen[1] != rp || fChargeSeen[2] != icl) {
		uint8_t iclNow = icl, fccNow = fcc;
		(void)sweet_spmi_read(2, 0x1370, &iclNow);
		(void)sweet_spmi_read(2, 0x1061, &fccNow);
		IOLog("SWEET CHARGE: APSD %#x status %#x Rp %#x%s: ICL %u -> %u mA (options %#x override %#x load %#x), "
		    "FCC %u -> %u mA, float voltage raw %#x%s\n", apsd, apsdStatus, rp,
		    apsdDone ? "" : " from Rp, APSD not done", icl * 50u, iclNow * 50u, options,
		    override, load, fcc * 50u, fccNow * 50u, fv, ma ? "" : " (input limit left unchanged)");
		fChargeSeen[0] = apsd;
		fChargeSeen[1] = rp;
		fChargeSeen[2] = iclNow;
	}
}

void
SweetBattery::poll(void)
{
	if (fReal && fKind == 2) {
		pollFuelGauge();
		return;
	}
	uint8_t type, present, usb, path, charger, error, temperature;
	uint16_t rawVoltage;
	bool valid = fReal &&
	    !sweet_spmi_read(0, 0x4804, &type) && type == 0x0d &&
	    !sweet_spmi_read(0, 0x4808, &present) && (present & 1u) &&
	    readWord(0x48c0, &rawVoltage) && rawVoltage != 0x8000 &&
	    !sweet_spmi_read(0, 0x1310, &usb) &&
	    !sweet_spmi_read(0, 0x110b, &path) &&
	    !sweet_spmi_read(0, 0x1006, &charger) &&
	    !sweet_spmi_read(0, 0x1007, &error) &&
	    !sweet_spmi_read(0, 0x100d, &temperature);
	unsigned mv = valid ? (unsigned)(((uint64_t)rawVoltage * 194637u) / 1000000u) : 0;
	/* Zero, reset, floating, or implausible data cannot become 0% battery. */
	valid = valid && mv >= 2800 && mv <= 4600;
	if (!valid) {
		publish(100, 4200, 0, true, true, false, true, false, false);
		return;
	}
	bool external = (usb & 0x10u) != 0;
	bool capable = external && (path & 0x10u) && (path & 1u) && !(path & 0x40u);
	unsigned state = charger & 7u;
	bool charging = capable && state >= 1 && state <= 4 &&
	    !(error & 2u) && !(temperature & 0x0cu);
	/* Inhibit (0) does not by itself establish full capacity. */
	bool full = external && state == 5 && !(error & 2u);
	int ma = 0;
	uint8_t subtype;
	uint16_t rawCurrent;
	bool currentValid = !sweet_spmi_read(0, 0x4805, &subtype) &&
	    (subtype == 3 || subtype == 4) && readWord(0x48c2, &rawCurrent) &&
	    rawCurrent != 0x8000;
	if (currentValid) {
		int signedRaw = (rawCurrent & 0x8000u) ? (int)rawCurrent - 65536 : (int)rawCurrent;
		/* Linux: negative=charging; IOPMPowerSource: positive=charging, mA. */
		ma = (int)(-((int64_t)signedRaw * (subtype == 3 ? 152588 : 305176)) / 1000000);
	}
	publish(full ? 100 : estimatePercent(mv), mv, ma, external, capable,
	    charging, full, true, currentValid);
}

void
SweetBattery::timerFired(OSObject *owner, IOTimerEventSource *sender)
{
	SweetBattery *self = OSDynamicCast(SweetBattery, owner);
	if (self && self->fRunning) {
		/*
		 * 2026-11-26: a charger is seen within a second. Each second only the USBIN present bit (SMB5 USBIN
		 * 0x1310 bit 4, the same `external` the full poll uses) is read; when it changes the full poll runs at
		 * once and again 3 s later (charger type detection and the charge state settle by then). Otherwise the
		 * full poll every 30 s as before.
		 */
		if (self->fOtg) {
			self->checkTypec();
		}
		uint8_t usb = 0;
		int in = sweet_spmi_read(self->fKind == 2 ? 2 : 0, 0x1310, &usb) ? self->fLastUsbIn :
		    ((usb & 0x10u) != 0 && !self->fOtgOn);
		if (in != self->fLastUsbIn) {
			self->fLastUsbIn = in;
#if XNU_TARGET_OS_OSX
			self->fContract = 0;            /* the next contract is a new one, whatever its current */
#endif
			self->fTicks = 27;              /* the follow-up full poll in 3 s */
			self->poll();
#if XNU_TARGET_OS_OSX
		} else if (in == 1 && sweet_pd_contract_ma() != self->fContract) {
			self->fContract = sweet_pd_contract_ma();       /* a new contract: its current within a second */
			self->fTicks = 27;
			self->poll();
#endif
		} else if (++self->fTicks >= 30) {
			self->fTicks = 0;
			self->poll();
		}
		sender->setTimeoutMS(1000);
	}
}

bool
SweetBattery::start(IOService *provider)
{
	if (!IOPMPowerSource::start(provider)) {
		return false;
	}
	int real = 0;
	if (!PE_parse_boot_argn("sweetbattery", &real, sizeof(real))) {
		(void)PE_parse_boot_argn("sb", &real, sizeof(real));
	}
	fReal = (real == 1 || real == 2) && sweet_spmi_init() == 0;
	fKind = fReal ? real : 0;
	int charge = 0;
	if (!PE_parse_boot_argn("sweetcharge", &charge, sizeof(charge))) {
		(void)PE_parse_boot_argn("sc", &charge, sizeof(charge));
	}
	fCharge = fKind == 2 && charge == 1;
	IOLog("SWEET CHARGE: input current control %s\n", fCharge ? "on" : "off (sweetcharge=1 turns it on)");
	if (fKind == 2) {
		fDesign = 4000;         /* OnePlus 7 Pro: 4000 mAh (no capacity in its DT) */
		/* 2026-11-25: other boards give theirs in ADT /sweet-board battery-design-mah (mkadt.py; hotdogg 4085) */
		if (IORegistryEntry *board = IORegistryEntry::fromPath("/sweet-board", gIODTPlane)) {
			OSData *d = OSDynamicCast(OSData, board->getProperty("battery-design-mah"));
			if (d && d->getLength() == sizeof(UInt32)) {
				UInt32 mah = *(const UInt32 *)d->getBytesNoCopy();
				if (mah >= 1000 && mah <= 10000) {
					fDesign = mah;
				}
			}
			board->release();
		}
		IOLog("SWEET BATTERY: design capacity %u mAh\n", fDesign);
	}
	if (fKind == 2) {
		setupTypec();
		fPack = OSTypeAlloc(AppleSmartBatteryPack);
		if (fPack && fPack->init() && fPack->attach(this)) {
			fPack->setProperty("ID", 0ULL, 32);      /* registered after SweetBattery itself (end of start) */
			fPack->setProperty("BankCount", 1ULL, 32);
			fBank = OSTypeAlloc(AppleSmartBatteryBank);
			if (fBank && fBank->init() && fBank->attach(fPack)) {
				fBank->setProperty("ID", 0ULL, 32);
			} else {
				OSSafeReleaseNULL(fBank);
				IOLog("SWEET BATTERY: AppleSmartBatteryBank not created\n");
			}
		} else {
			OSSafeReleaseNULL(fPack);
			IOLog("SWEET BATTERY: AppleSmartBatteryPack not created\n");
		}
	}
	/* Publish a complete source BEFORE registerService wakes powerd. */
	poll();
	if (fReal) {
		fLoop = IOWorkLoop::workLoop();
		fTimer = IOTimerEventSource::timerEventSource(this, &SweetBattery::timerFired);
		if (fLoop && fTimer && fLoop->addEventSource(fTimer) == kIOReturnSuccess) {
			fTimerAdded = true;
			fRunning = true;
			fTimer->setTimeoutMS(1000);    /* 2026-11-26: the 1 s USBIN check (timerFired) */
		} else {
			fReal = false;
			poll();
			IOLog("SWEET BATTERY: timer unavailable; static fallback\n");
		}
	}
	registerService();
	if (fPack) {
		fPack->registerService();
	}
	if (fBank) {
		fBank->registerService();
	}
	return true;
}

void
SweetBattery::stop(IOService *provider)
{
	if (fLoop && fTimerAdded) {
		/* Serialize against a running timer callback, including rearming. */
		(void)fLoop->runAction(&SweetBattery::stopPolling, this);
		fLoop->removeEventSource(fTimer);
		fTimerAdded = false;
	}
	IOPMPowerSource::stop(provider);
}

IOReturn
SweetBattery::stopPolling(OSObject *owner, void *, void *, void *, void *)
{
	SweetBattery *self = OSDynamicCast(SweetBattery, owner);
	if (!self) {
		return kIOReturnBadArgument;
	}
	self->fRunning = false;
	self->fTimer->cancelTimeout();
	self->fTimer->disable();
	return kIOReturnSuccess;
}

void
SweetBattery::free(void)
{
	if (fBank) {
		fBank->detach(fPack);
		OSSafeReleaseNULL(fBank);
	}
	if (fPack) {
		fPack->detach(this);
		OSSafeReleaseNULL(fPack);
	}
	OSSafeReleaseNULL(fTimer);
	OSSafeReleaseNULL(fLoop);
	IOPMPowerSource::free();
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

/*
 * Minimal polled SWEET keys. Call once after the scheduler is running.
 * See hw-report.md: volume-up is PM6150L SID 4, NOT PM6150 SID 0.
 * GUACAMOLE (OnePlus 7 Pro, PM8150): power = PON KPDPWR (SID0 0x810 bit0),
 * volume-up = PM8150 GPIO6 (SID0 periph 0xc5), volume-down = PM8150 GPIO7
 * (periph 0xc6, gpio-keys in the live DT) OR PON RESIN (bit1, qcom,pon_2
 * linux,code 114 in the same DT); both GPIOs are active low.
 * PMIC access is READ ONLY: the sole MMIO write issues EXT_READL on an
 * observer channel. No PMIC config, IRQ acknowledge or reset writes exist.
 * Alert Slider (DT tri_state_key, "oneplus, tri-state-key"): TLMM gpio125
 * (guacamole top; hotdogg uses gpio61), gpio134 (middle), gpio27 (bottom;
 * physical order checked on the phone: silent at the top, ring at the bottom),
 * function gpio, bias-disable, active low: exactly one pin reads 0 per position.
 * Tiles from Linux pinctrl-sm8150.c (27 EAST, 61/134 SOUTH, 125 WEST; one 0x1000 page per pin,
 * GPIO_IN_OUT at +4 bit 0). The bootloader leaves them pulled down (cfg 0x1),
 * which reads 0 on all three; the one write is GPIO_CFG = 0 (gpio function,
 * 2 mA, input, no pull), the DT's tri_state_key_active that Android applies.
 * Top and middle (OnePlus silent / vibrate) are iOS silent, bottom rings.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern void sweet_hid_key(int key, int down);
extern void sweet_recovery_event(uint32_t type, uint32_t a, uint32_t down, int32_t x, int32_t y);        /* sweet_recovery.c */
extern unsigned sweet_hid_ringer(int silent);
extern int sweet_hid_type(const char *text, size_t length);
extern int sweet_hid_motion(const void *bytes, size_t length);
extern int sweet_hid_motion_report(const void *bytes, size_t length);
extern uint32_t sweet_hid_motion_want(void);
extern size_t sweet_hid_motion_asked(char *buf, size_t size);
extern unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);   /* sweet_sleep.c */
void sweet_keys_init(void);

#define KEYS_CORE_PA     0x0c440000u
#define KEYS_OBS_PA      0x0e600000u
#define KEYS_CNFG_PA     0x0c40a000u
#define KEYS_PON_RT      0x0810u
#define KEYS_VUP_RT      0xc510u    /* PM8150 GPIO6 INT_RT_STS */
#define KEYS_VDN_RT      0xc610u    /* PM8150 GPIO7 INT_RT_STS */
#define KEYS_NO_APID     0xffffu

#define SLIDER_PINS      3
static uint32_t slider_pa[SLIDER_PINS] = {
	0x03100000u + 125u * 0x1000u,   /* top, WEST */
	0x03d00000u + 134u * 0x1000u,   /* middle, SOUTH */
	0x03500000u + 27u * 0x1000u,    /* bottom, EAST */
};
static vm_offset_t slider_cfg[SLIDER_PINS];
static int slider_mode;             /* sweetslider: 0 off, 1 on, 2 inverted (silent rings) */

/*
 * Write-only keyboard input for the macOS login screen. The sysctl framework
 * restricts writes to root unless CTLFLAG_ANYBODY is set; we also enforce it
 * here. The input buffer is never logged or returned to userspace.
 */
static int
sysctl_sweet_hid_type(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	if (req->newptr == USER_ADDR_NULL || req->newlen == 0) {
		return EINVAL;
	}
	if (proc_suser(req->p) != 0) {
		return EPERM;
	}
	char text[64] = { 0 };
	int error = sysctl_io_string(req, text, sizeof(text), 0, NULL);
	if (error != 0) {
		return error;
	}
	size_t length = strnlen(text, sizeof(text));
	if (length == 0 || length >= sizeof(text)) {
		return EINVAL;
	}
	return sweet_hid_type(text, length);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hid_type, CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_hid_type, "A",
	"SWEET HID: inject ASCII letters, digits, space, and Return through the built-in keyboard service");

struct sweet_motion_sample {
	uint32_t kind, orient;
	uint64_t ts;
	float v[3];
	uint32_t status;
};
typedef char sweet_motion_sample_size_must_be_32[(sizeof(struct sweet_motion_sample) == 32) ? 1 : -1];

/* Root-only, write-only binary sample consumed by SweetHID's IOHIDEventServices. */
static int
sysctl_sweet_hid_motion(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	if (req->newptr == USER_ADDR_NULL || req->newlen != sizeof(struct sweet_motion_sample)) {
		return EINVAL;
	}
	if (proc_suser(req->p) != 0) {
		return EPERM;
	}
	struct sweet_motion_sample sample;
	int error = SYSCTL_IN(req, &sample, sizeof(sample));
	if (error != 0) {
		return error;
	}
	return sweet_hid_motion(&sample, sizeof(sample));
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hid_motion, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_hid_motion, "S,sweet_motion_sample",
	"SWEET HID: root-only 32-byte motion/ALS/proximity sample");

/* relish62: 1 while iOS has the display off (SweetFramebuffer.cpp, RequestPowerChange) */
int sweet_display_off;
SYSCTL_INT(_kern, OID_AUTO, sweet_display_off, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_display_off, 0,
	"SWEET FB: the display is off");

/* relish141: what wakes the phone from a pocket or a bag, and what does not (SweetHID.cpp; raise to wake: slpid) */
int sweet_tap_wake = 2, sweet_wake_dark = 5;
volatile int sweet_tenth_lux = -1;
SYSCTL_INT(_kern, OID_AUTO, sweet_wake_lux, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(int *, &sweet_tenth_lux), 0, "the light around the phone, in tenths of a lux; -1: not known");
SYSCTL_INT(_kern, OID_AUTO, sweet_tap_wake, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_tap_wake, 0, "display off: taps that wake, 2, 1 or 0");
SYSCTL_INT(_kern, OID_AUTO, sweet_wake_dark, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_wake_dark, 0, "no tap or raise wakes below so many tenths of a lux, 0: any");

/* relish60: device motion as CoreMotion's own reports, from slpid (SweetHID.cpp, sweet_hid_motion_report) */
static int
sysctl_sweet_hid_motion_report(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	uint64_t report[16];            /* struct sweet_motion_report: 128 bytes */
	if (req->newptr == USER_ADDR_NULL || req->newlen != sizeof(report)) {
		return EINVAL;
	}
	if (proc_suser(req->p) != 0) {
		return EPERM;
	}
	int error = SYSCTL_IN(req, report, sizeof(report));
	return error ? error : sweet_hid_motion_report(report, sizeof(report));
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hid_motion_report, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_hid_motion_report, "S,sweet_motion_report",
	"SWEET HID: root-only device motion report (slot 2 nine axes, 3 six axes)");

static int
sysctl_sweet_hid_motion_want(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	uint32_t us = sweet_hid_motion_want();
	return SYSCTL_OUT(req, &us, sizeof(us));
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hid_motion_want, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_hid_motion_want, "IU",
	"SWEET HID: the shortest motion interval an app asked for, us (0 none)");

static int
sysctl_sweet_hid_motion_asked(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	char buf[256];
	size_t n = sweet_hid_motion_asked(buf, sizeof(buf));
	return SYSCTL_OUT(req, buf, n + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hid_motion_asked, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_hid_motion_asked, "A", "SWEET HID: slot:interval (us) of the motion services in use");

static vm_offset_t keys_core, keys_obs, keys_cnfg;
static uint16_t keys_pon_apid = KEYS_NO_APID, keys_vup_apid = KEYS_NO_APID,
    keys_vdn_apid = KEYS_NO_APID;
static uint32_t keys_version, keys_last_status;
static bool keys_started;
static int keys_sleep_chan;

static uint32_t
keys_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

/* v5 can map one PPID more than once; prefer the apps-owned entry. */
static uint16_t
keys_find_apid(uint16_t ppid, uint32_t count)
{
	uint16_t found = KEYS_NO_APID;
	for (uint32_t i = 0; i < count; ++i) {
		uint32_t map = keys_rd(keys_core, 0x900u + 4u * i);
		if (map == 0 || ((map >> 8) & 0xfffu) != ppid) {
			continue;
		}
		uint32_t owner = keys_rd(keys_cnfg, 0x700u + 4u * i) & 7u;
		if (found == KEYS_NO_APID || owner == 0) {
			found = (uint16_t)i;
		}
	}
	return found;
}

static bool
keys_read(uint16_t apid, uint16_t addr, uint8_t *out)
{
	if (apid == KEYS_NO_APID) {
		return false;
	}
	uint32_t off = 0x80u * apid; /* obs + EE(0)*0x10000 */
	uint32_t cmd = (1u << 27) | ((uint32_t)(addr & 0xffu) << 4);
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(keys_obs + off) = cmd; /* EXT_READL, one byte */
	__asm__ volatile("dsb osh" ::: "memory");
	for (unsigned i = 0; i < 1000; ++i) {
		keys_last_status = keys_rd(keys_obs, off + 0x08u);
		if (keys_last_status & 1u) {
			if (keys_last_status & 0x0eu) {
				return false;
			}
			*out = (uint8_t)keys_rd(keys_obs, off + 0x18u);
			return true;
		}
		delay(1);
	}
	return false;
}

/* Position 0 top, 1 middle, 2 bottom; -1 while moving (no pin or two low). */
static int
slider_read(uint32_t *bits)
{
	int pos = -1, low = 0;
	*bits = 0;
	for (int i = 0; i < SLIDER_PINS; ++i) {
		uint32_t v = keys_rd(slider_cfg[i], 4) & 1u;
		*bits |= v << i;
		if (!v) {
			pos = i;
			++low;
		}
	}
	return low == 1 ? pos : -1;
}

/*
 * Reports a stable position once after it changes (three equal reads,
 * 60 ms), and keeps repeating the first one until a HID client (backboardd)
 * is listening, so iOS starts with the real switch state.
 */
static void
slider_poll(void)
{
	static int last = -2, count, sent = -2;
	static unsigned retries;
	uint32_t bits;
	int pos = slider_read(&bits);
	if (pos != last) {
		last = pos;
		count = 0;
		return;
	}
	if (pos < 0 || ++count < 3 || pos == sent) {
		return;
	}
	int silent = pos != 2;
	if (slider_mode == 2) {
		silent = !silent;
	}
	unsigned clients = sweet_hid_ringer(silent);
	if (sent != -2 || clients || (retries++ % 250u) == 0) {
		printf("SWEET KEYS: slider %s (pins %#x) -> %s, %u HID clients\n",
		    pos == 0 ? "top" : pos == 1 ? "middle" : "bottom", bits,
		    silent ? "silent" : "ring", clients);
	}
	if (clients) {
		sent = pos;
	}
}

static void
keys_wait(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(&keys_sleep_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
keys_thread(void *arg, wait_result_t result)
{
	int state[3] = {0, 0, 0};
	int pending[3] = {-1, -1, -1};  /* 2026-11-27: a change seen once, waiting for the next read to agree */
	unsigned glitches = 0;
	unsigned errors = 0, rounds = 0;
	bool still = false;
	(void)arg;
	(void)result;
	for (;;) {
		if (++rounds == 1500) {                 /* 30 s */
			extern void sweet_sleep_later(void);
			sweet_sleep_later();
		}
		uint8_t pon = 0, vup = 0xff, vdn = 0xff;
		bool pok = keys_read(keys_pon_apid, KEYS_PON_RT, &pon);
		/* relish85: with the display off and no key down, the volume keys only every fourth time: only the power key wakes it */
		const bool vol = !still || (rounds & 3u) == 0 || sweet_quiet_ms(0, 1) == 0;
		bool uok = vol && keys_read(keys_vup_apid, KEYS_VUP_RT, &vup);
		bool dok = vol && keys_read(keys_vdn_apid, KEYS_VDN_RT, &vdn);
		/* 0 power, 1 volume up, 2 volume down (sweet_hid_key numbering) */
		int now[3] = {
			pok && (pon & 1u),
			uok && !(vup & 1u),
			(pok && (pon & 2u)) || (dok && !(vdn & 1u)),
		};
		bool ok[3] = {pok, uok, pok || dok};
		if (!pok || (vol && keys_vup_apid != KEYS_NO_APID && !uok) ||
		    (vol && keys_vdn_apid != KEYS_NO_APID && !dok)) {
			if ((errors++ % 250u) == 0) {
				printf("SWEET KEYS: read error pon-ok=%d vup-ok=%d vdn-ok=%d arb-status=%#x\n",
				    pok, uok, dok, keys_last_status);
			}
		} else {
			errors = 0;
		}
		/*
		 * 2026-11-27: debounce. Phantom screen locks / volume presses: a single read that differs reached iOS as a
		 * full press. A change now counts only when two reads in a row (20 ms apart) agree; one-off differences
		 * are dropped and logged (glitch N), so a misread is visible in the log instead of locking the screen.
		 */
		for (int k = 0; k < 3; ++k) {
			if (!ok[k]) {
				continue;
			}
			if (now[k] == state[k]) {
				if (pending[k] >= 0) {
					glitches++;
					printf("SWEET KEYS: glitch %u: key=%d read %d once (pon=%#x gpio6=%#x gpio7=%#x), ignored\n",
					    glitches, k, pending[k], pon, vup, vdn);
				}
				pending[k] = -1;
			} else if (pending[k] != now[k]) {
				pending[k] = now[k];    /* first read of a change: wait for the next one */
			} else {
				pending[k] = -1;
				state[k] = now[k];
				printf("SWEET KEYS: key=%d down=%d pon=%#x gpio6=%#x gpio7=%#x\n",
				    k, state[k], pon, vup, vdn);
				sweet_hid_key(k, state[k]);
				sweet_recovery_event(0, (uint32_t)k, (uint32_t)state[k], 0, 0);
			}
		}
		if (slider_mode) {
			slider_poll();
		}
		/* relish81: half as often with the display off, until a key moves */
		still = !(state[0] | state[1] | state[2]) && pending[0] < 0 && pending[1] < 0 && pending[2] < 0;
		keys_wait(still ? sweet_quiet_ms(20, 40) : 20);
	}
}

void
sweet_keys_init(void)
{
	int enabled = 1;
	thread_t thread;
	if (keys_started) {
		return;
	}
	keys_started = true;
	(void)PE_parse_boot_argn("sweetkeys", &enabled, sizeof(enabled));
	if (!enabled) {
		printf("SWEET KEYS: disabled (sweetkeys=0)\n");
		return;
	}
	keys_core = ml_io_map(KEYS_CORE_PA, 0x2000);
	keys_cnfg = ml_io_map(KEYS_CNFG_PA, 0x1000);
	keys_obs = ml_io_map(KEYS_OBS_PA, 0x10000);
	if (!keys_core || !keys_cnfg || !keys_obs) {
		printf("SWEET KEYS: MMIO mapping failed\n");
		return;
	}
	slider_mode = 1;
	(void)PE_parse_boot_argn("sweetslider", &slider_mode, sizeof(slider_mode));
	const char *slider_board = "guacamole/default";
	DTEntry board;
	const void *board_name = NULL;
	unsigned board_name_size = 0;
	if (SecureDTLookupEntry(NULL, "/sweet-board", &board) == kSuccess &&
	    SecureDTGetProperty(board, "board", &board_name, &board_name_size) == kSuccess &&
	    board_name_size >= sizeof("hotdogg") - 1 &&
	    memcmp(board_name, "hotdogg", sizeof("hotdogg") - 1) == 0 &&
	    (board_name_size == sizeof("hotdogg") - 1 ||
	     ((const char *)board_name)[sizeof("hotdogg") - 1] == '\0')) {
		slider_pa[0] = 0x03d00000u + 61u * 0x1000u;
		slider_board = "hotdogg";
	}
	for (int i = 0; slider_mode && i < SLIDER_PINS; ++i) {
		slider_cfg[i] = ml_io_map(slider_pa[i], 0x1000);
		if (!slider_cfg[i]) {
			printf("SWEET KEYS: slider MMIO mapping failed\n");
			slider_mode = 0;
		}
	}
	if (slider_mode) {
		uint32_t was[SLIDER_PINS], bits;
		for (int i = 0; i < SLIDER_PINS; ++i) {
			was[i] = keys_rd(slider_cfg[i], 0);
			*(volatile uint32_t *)slider_cfg[i] = 0;
		}
		__asm__ volatile("dsb sy" ::: "memory");
		delay(1000);
		int pos = slider_read(&bits);
		printf("SWEET KEYS: slider cfg board=%s %#x/%#x/%#x -> 0, pins %#x position %d (mode %d)\n",
		    slider_board, was[0], was[1], was[2], bits, pos, slider_mode);
	}
	keys_version = keys_rd(keys_core, 0);
	uint32_t count = keys_rd(keys_core, 4) & 0x7ffu;
	if (keys_version < 0x50000000u || keys_version >= 0x70000000u ||
	    count == 0 || count > 512) {
		printf("SWEET KEYS: unsupported arbiter version=%#x apids=%u\n",
		    keys_version, count);
		return;
	}
	keys_pon_apid = keys_find_apid(0x008, count);
	keys_vup_apid = keys_find_apid(0x0c5, count);
	keys_vdn_apid = keys_find_apid(0x0c6, count);
	uint8_t pon = 0;
	bool pok = keys_read(keys_pon_apid, KEYS_PON_RT, &pon);
	printf("SWEET KEYS: arb=%#x apids=%u pon-apid=%u pon=%#x/%d gpio6-apid=%u gpio7-apid=%u\n",
	    keys_version, count, keys_pon_apid, pon, pok, keys_vup_apid, keys_vdn_apid);
	/* GPIO configuration belongs to firmware. Diagnose, never repair it here. */
	uint16_t *apids[2] = {&keys_vup_apid, &keys_vdn_apid};
	for (int g = 0; g < 2; ++g) {
		uint16_t base = (uint16_t)(0xc500u + 0x100u * (unsigned)g);
		uint8_t st = 0, mode = 0, en = 0, subtype = 0;
		bool rok = keys_read(*apids[g], base + 0x10u, &st);
		bool mok = keys_read(*apids[g], base + 0x40u, &mode);
		bool eok = keys_read(*apids[g], base + 0x46u, &en);
		bool sok = keys_read(*apids[g], base + 0x05u, &subtype);
		unsigned dir = subtype >= 0x10u && subtype <= 0x13u ?
		    mode & 3u : (mode >> 4) & 7u;
		printf("SWEET KEYS: gpio%d rt=%#x/%d mode=%#x/%d en=%#x/%d subtype=%#x/%d dir=%u\n",
		    6 + g, st, rok, mode, mok, en, eok, subtype, sok, dir);
		if (!rok || !eok || !mok || !sok || !(en & 0x80u) || (dir != 0 && dir != 2)) {
			printf("SWEET KEYS: gpio%d not confirmed enabled as input; withheld, PMIC unchanged\n", 6 + g);
			*apids[g] = KEYS_NO_APID;
		}
	}
	if (!pok && keys_vup_apid == KEYS_NO_APID && keys_vdn_apid == KEYS_NO_APID) {
		printf("SWEET KEYS: no readable keys; polling retained for recovery\n");
	}
	kern_return_t kr = kernel_thread_start(keys_thread, NULL, &thread);
	if (kr == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("SWEET KEYS: kernel_thread_start failed %d\n", kr);
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

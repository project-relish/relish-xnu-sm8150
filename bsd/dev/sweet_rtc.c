#if defined(ARM64_BOARD_CONFIG_SWEET)
/*
 * Wall clock from the PM8150 RTC (guacamole).
 *
 * The PMIC's RTC (SPMI SID 0, peripheral 0x60; live DT qcom,pm8150_rtc_rw@6000)
 * keeps counting seconds while the phone is off, but not from 1970: Android
 * set its clock to "1970-04-22 01:34:15 UTC (9596055)" from it and kept the
 * offset to real time in userdata (QTI time_daemon), which iOS has replaced.
 * So the time is RTC + an offset of ours, kept in OFFSET_FILE on the iOS root.
 *
 * Boot-arg sweettime=<unix seconds> (tools/guac-mkboot.sh puts the Mac's time
 * there when it builds an image) gives the offset afresh when it is later
 * than what the stored offset says; then it is stored. Without either, the
 * clock stays as it was (1970).
 *
 * Registers (Linux drivers/rtc/qpnp-rtc.c): RTC_CTRL +0x46 (bit 7 enabled),
 * RTC_READ +0x48..0x4b, little endian; the low byte is read again and the four
 * read anew if it moved on in between.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "sweet_spmi.h"

#define RTC_BASE        0x6000u
#define RTC_CTRL        (RTC_BASE + 0x46u)
#define RTC_READ        (RTC_BASE + 0x48u)
#define OFFSET_FILE     "/private/var/db/sweet-rtc-offset"
#define SANE_TIME       1600000000ll    /* 2020: anything earlier is not the time */

void sweet_rtc_init(void);

static int
rtc_read(uint32_t *secs)
{
	uint8_t b[4], again;
	for (int tries = 0; tries < 3; tries++) {
		for (unsigned i = 0; i < 4; i++) {
			if (sweet_spmi_read(0, RTC_READ + i, &b[i]) != 0) {
				return -1;
			}
		}
		if (sweet_spmi_read(0, RTC_READ, &again) != 0) {
			return -1;
		}
		if (again == b[0]) {
			*secs = (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
			return 0;
		}
	}
	return -1;
}

static int
offset_load(int64_t *offset)
{
	vfs_context_t ctx = vfs_context_kernel();
	struct vnode *vp = NULLVP;
	char text[32];
	if (vnode_open(OFFSET_FILE, FREAD, 0, 0, &vp, ctx) != 0) {
		return -1;
	}
	uio_t uio = uio_create(1, 0, UIO_SYSSPACE, UIO_READ);
	uio_addiov(uio, (user_addr_t)(uintptr_t)text, sizeof(text) - 1);
	int err = VNOP_READ(vp, uio, 0, ctx);
	size_t got = sizeof(text) - 1 - (size_t)uio_resid(uio);
	uio_free(uio);
	vnode_close(vp, FREAD, ctx);
	if (err != 0 || got == 0) {
		return -1;
	}
	text[got] = 0;
	*offset = (int64_t)strtoq(text, NULL, 10);
	return 0;
}

static void
offset_store(int64_t offset)
{
	vfs_context_t ctx = vfs_context_kernel();
	struct vnode *vp = NULLVP;
	char text[32];
	int n = snprintf(text, sizeof(text), "%lld\n", (long long)offset);
	int err = vnode_open(OFFSET_FILE, FWRITE | O_CREAT, 0644, 0, &vp, ctx);
	if (err == 0) {
		struct vnode_attr va;
		VATTR_INIT(&va);
		VATTR_SET(&va, va_data_size, 0);       /* vnode_open does not truncate (0119) */
		err = vnode_setattr(vp, &va, ctx);
		if (err == 0) {
			uio_t uio = uio_create(1, 0, UIO_SYSSPACE, UIO_WRITE);
			uio_addiov(uio, (user_addr_t)(uintptr_t)text, (user_size_t)n);
			err = VNOP_WRITE(vp, uio, 0, ctx);
			uio_free(uio);
		}
		vnode_close(vp, FWRITE, ctx);
	}
	printf("SWEET RTC: offset %lld stored in " OFFSET_FILE ": %d\n", (long long)offset, err);
}

/* bsd_init, after the root is mounted (the offset file lives there). */
void
sweet_rtc_init(void)
{
	uint8_t ctrl = 0;
	uint32_t rtc;
	if (sweet_spmi_init() != 0 || sweet_spmi_read(0, RTC_CTRL, &ctrl) != 0 || rtc_read(&rtc) != 0) {
		printf("SWEET RTC: PM8150 RTC not readable\n");
		return;
	}
	int64_t offset = 0;
	bool stored = offset_load(&offset) == 0;
	long long given = 0;
	char arg[24] = "";
	if (PE_parse_boot_arg_str("sweettime", arg, sizeof(arg))) {
		given = strtoq(arg, NULL, 10);
	}
	const char *from = stored ? "file" : "none";
	if (given >= SANE_TIME && (!stored || given > (long long)rtc + offset)) {
		offset = (int64_t)given - (int64_t)rtc;
		offset_store(offset);
		from = "boot-arg sweettime";
	}
	int64_t now = (int64_t)rtc + offset;
	printf("SWEET RTC: PM8150 RTC %u s (ctrl %#x), offset %lld (%s), time %lld\n", rtc, ctrl,
	    (long long)offset, from, (long long)now);
	if (now >= SANE_TIME) {
		clock_set_calendar_microtime((clock_sec_t)now, 0);
	}
}

/*
 * Power off and restart (2026-11-14): iOS's shutdown and restart got as far as "MACH Reboot" and then stopped,
 * because nothing set PE_halt_restart (IOPlatformExpert::haltRestart returns -1 without it). The SM8150's
 * firmware implements PSCI (SMC conduit, as Linux's psci node on this phone): SYSTEM_OFF 0x84000008,
 * SYSTEM_RESET 0x84000009. Only a requested halt/restart is handled here; panics keep their screen as before
 * (kPEPanicRestartCPU etc. still return -1). Boot-arg sweetpower=0: as before.
 */
extern int (*PE_halt_restart)(unsigned int type);
extern void sweet_log_sync(uint32_t ms);
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);

static uint64_t
sweet_psci(uint64_t fn)
{
	register uint64_t x0 __asm__("x0") = fn;
	register uint64_t x1 __asm__("x1") = 0;
	register uint64_t x2 __asm__("x2") = 0;
	register uint64_t x3 __asm__("x3") = 0;
	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10",
	    "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return x0;
}

/*
 * relish132: a power off has to say so to the PM8150 first. The bootloader leaves it at "warm reset" for when the SoC lets go of PS_HOLD
 * (rebootbl.c), so without this a power off is a restart. As OnePlus's kernel does (qpnp-power-on.c qpnp_pon_reset_config, msm-poweroff.c):
 * reset off, more than 10 sleep clocks, the type, reset on. Only written, never read: the keys' reader has this peripheral's read lane.
 */
#define PON_PS_HOLD_RST_CTL     0x085au         /* 1 warm reset, 4 shutdown, 7 hard reset */
#define PON_PS_HOLD_RST_CTL2    0x085bu         /* bit 7: on */
#define PS_HOLD_PA              0x0c264000u     /* sm8150.dtsi restart@c264000 */

static void
sweet_pmic_will_shut_down(void)
{
	int e0 = sweet_spmi_init();
	int e1 = e0 ? -1 : sweet_spmi_write(0, PON_PS_HOLD_RST_CTL2, 0x00);
	delay(500);
	int e2 = e0 ? -1 : sweet_spmi_write(0, PON_PS_HOLD_RST_CTL, 0x04);
	int e3 = e0 ? -1 : sweet_spmi_write(0, PON_PS_HOLD_RST_CTL2, 0x80);
	delay(500);
	printf("SWEET POWER: PM8150 set to shut down (%d %d %d %d)\n", e0, e1, e2, e3);
}

static int
sweet_halt_restart(unsigned int type)
{
	/* kPEHaltCPU 0, kPERestartCPU 1, kPEUPSDelayHaltCPU 3 (IOPlatformExpert.h) */
	if (type != 0 && type != 1 && type != 3) {
		return -1;
	}
	if (type != 1) {
		sweet_pmic_will_shut_down();
	}
	printf("SWEET POWER: %s through PSCI\n", type == 1 ? "restart" : "power off");
	sweet_log_sync(1500);           /* relish117: on the disk, so that an ordered restart is told from a reset; was 100 ms, less than the log's second */
	uint64_t r = sweet_psci(type == 1 ? 0x84000009ull : 0x84000008ull);
	/* only reached if the firmware refused */
	printf("SWEET POWER: PSCI %s returned %#llx\n", type == 1 ? "SYSTEM_RESET" : "SYSTEM_OFF", (unsigned long long)r);
	if (type != 1) {        /* as OnePlus's kernel: let go of PS_HOLD */
		vm_offset_t hold = ml_io_map(PS_HOLD_PA, 0x1000);
		if (hold) {
			*(volatile uint32_t *)hold = 0;
			__asm__ volatile ("dsb sy" : : : "memory");
			delay(1000000);
		}
	}
	return -1;
}

void sweet_power_init(void);
void
sweet_power_init(void)
{
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetpower", &on, sizeof(on));
	if (on && PE_halt_restart == NULL) {
		PE_halt_restart = sweet_halt_restart;
		printf("SWEET POWER: shutdown and restart through PSCI\n");
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

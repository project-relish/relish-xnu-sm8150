/*
 * What the phone does less of while the display is off (relish81, 2026-12-27), and its switches.
 *   kern.sweet_quiet  1: the drivers' polls are slower and touch waits for its interrupt (the interrupt with the display on
 *                     too); 2: the display controller stops sending the black picture to the panel; 4: the memory's
 *                     speed is voted low (sweet_gpu.c); 8: the panel sleeps (needs 2). All by default (15).
 *   kern.sweet_idle   0: idle cores only stop their clocks; 1: they are powered off while the display is off; 2: always
 *                     (osfmk/arm64/sweet_idle.c). kern.sweet_idle_cpus: which ones may. 1 from half a minute after the boot.
 *   kern.sweet_idle_stats, kern.sweet_irqs: how often and how long the cores were off; interrupts taken, by number.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/kalloc.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>

extern int sweet_idle_mode;
extern uint32_t sweet_idle_cpus;
extern int sweet_idle_setup(void);
extern int sweet_idle_text(char *buf, unsigned size);
extern int sweet_kthreads_text(char *buf, unsigned size);
void sweet_sleep_later(void);
extern uint32_t sweet_irq_count[1024];  /* osfmk/arm64/sleh.c */
extern int sweet_display_off;           /* sweet_keys.c */

int sweet_quiet = 15;
SYSCTL_INT(_kern, OID_AUTO, sweet_quiet, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_quiet, 0,
    "SWEET: less work with the display off: 1 polls, 2 panel refresh, 4 memory speed, 8 panel asleep");

/*
 * relish83: the panel's own sleep (69 mA). Its commands as Android's (qcom,mdss-dsi-off-command 28, 10 ms, 10; -on-command 11,
 * 10 ms, ..., 29), as DCS long writes of one byte over DSI0 from the page after the bootloader's frame, the way sweet-displayd sends the
 * brightness; sweet-displayd keeps off DSI while kern.sweet_panel_asleep is 1. The panel keeps its settings; touch is another chip.
 */
#define PANEL_DSI       0x0ae94000ull
#define PANEL_BUF       0x9d124000ull
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern void IOSleep(unsigned int milliseconds);
static LCK_GRP_DECLARE(sweet_panel_grp, "sweet_panel");
static LCK_MTX_DECLARE(sweet_panel_lock, &sweet_panel_grp);
static volatile uint32_t *panel_dsi, *panel_buf;
int sweet_panel_asleep;                 /* 0 awake, 1 asleep, 2 out of its sleep but still dark */
static uint64_t panel_slept;
static unsigned panel_failed;
static unsigned panel_level = 1023;     /* sweet-displayd's last brightness, from its packet in the buffer */
SYSCTL_INT(_kern, OID_AUTO, sweet_panel_asleep, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_panel_asleep, 0, "SWEET: the panel sleeps");

/* N bytes of packets from the buffer */
static int
panel_go(uint32_t n)
{
	volatile uint32_t *d = panel_dsi;
	const uint32_t ctrl = d[0x4 / 4], dma = d[0x3c / 4], trig = d[0x84 / 4];
	int done = 0;
	__builtin_arm_dsb(0xf);
	d[0x110 / 4] = d[0x110 / 4] | 1;
	d[0x4 / 4] = ctrl | 4;
	d[0x3c / 4] = (dma & ~((1u << 31) | (1u << 30) | (1u << 26))) | (1u << 28);
	d[0x84 / 4] = (trig & ~7u) | 4;
	d[0x48 / 4] = (uint32_t)PANEL_BUF;
	d[0x4c / 4] = n;
	__builtin_arm_dsb(0xf);
	d[0x90 / 4] = 1;
	for (int i = 0; i < 60 && !(done = d[0x110 / 4] & 1); i++) {
		IOSleep(1);
	}
	d[0x110 / 4] = d[0x110 / 4] | 1;
	d[0x84 / 4] = trig;
	d[0x3c / 4] = dma;
	d[0x4 / 4] = ctrl;
	__builtin_arm_dsb(0xf);
	return done;
}

/* a brightness on its way goes first; which one it is is kept */
static void
panel_free(void)
{
	for (int i = 0; i < 20 && (panel_dsi[0x8 / 4] & 2); i++) {
		IOSleep(1);
	}
	const uint32_t w = panel_buf[1];
	if (panel_buf[0] == 0xc0390003u && (w & 0xffu) == 0x51u) {
		panel_level = ((w >> 8 & 0xffu) << 8 | (w >> 16 & 0xffu)) & 0x3ffu;
	}
}

static int
panel_dcs(uint8_t cmd)
{
	panel_free();
	panel_buf[0] = 0xc0390001u;
	panel_buf[1] = 0xffffff00u | cmd;
	const int done = panel_go(8);
	if (!done) {
		panel_failed++;
		printf("SWEET PANEL: command %#x not sent\n", cmd);
	}
	return done;
}

static bool
panel_map(void)
{
	if (panel_dsi == NULL) {
		panel_dsi = (volatile uint32_t *)ml_io_map((vm_offset_t)PANEL_DSI, 0x1000);
		panel_buf = (volatile uint32_t *)ml_io_map((vm_offset_t)PANEL_BUF, 0x1000);
	}
	return panel_dsi != NULL && panel_buf != NULL;
}

/* what: 0 sleep; 1 out of it, still dark; 2 (after 1, with pictures coming again) light. 1: a 2 has to follow. */
int sweet_panel(int what);
int
sweet_panel(int what)
{
	int woke = 0;
	lck_mtx_lock(&sweet_panel_lock);
	if (what == 0) {
		(void)panel_map();
		/* sweet_display_off: it may have come on while we waited for the lock */
		if (sweet_panel_asleep == 0 && sweet_display_off && panel_failed == 0 && panel_dsi != NULL && panel_buf != NULL &&
		    (panel_dsi[0] >> 24) == 0x20 && (panel_dsi[0x4 / 4] & 1)) {
			sweet_panel_asleep = 1;
			(void)panel_dcs(0x28);
			IOSleep(10);
			(void)panel_dcs(0x10);
			panel_slept = mach_absolute_time();
		}
	} else if (what == 1 && sweet_panel_asleep == 1) {
		uint64_t ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time() - panel_slept, &ns);
		if (ns < 120000000ull) {        /* not sooner after going to sleep */
			IOSleep((unsigned)(120 - ns / 1000000ull));
		}
		if (!panel_dcs(0x11)) {
			(void)panel_dcs(0x11);
		}
		IOSleep(10);
		sweet_panel_asleep = 2;
		woke = 1;
	} else if (what == 2 && sweet_panel_asleep == 2) {
		IOSleep(20);                    /* a picture is in the panel */
		if (!panel_dcs(0x29)) {
			(void)panel_dcs(0x29);
		}
		sweet_panel_asleep = 0;
	}
	lck_mtx_unlock(&sweet_panel_lock);
	return woke;
}

/*
 * relish136: the panel's high brightness (600 nit; sweet_fp.c), with its own commands from the phone's device tree (samsung_oneplus_dsc, 1440x3120 at
 * 90 Hz: hbm-on-command-5, hbm-off-command): each a length and its bytes, all of a list in one transfer, with the waits the device tree asks for.
 * While it is on, kern.sweet_panel_asleep is 3: sweet-displayd keeps off DSI as when the panel sleeps, and sweet_panel() does nothing.
 */
static const uint8_t lit_on1[] = {
	3, 0xf0, 0x5a, 0x5a, 2, 0xb0, 0x02, 2, 0xb5, 0x93, 3, 0xf0, 0xa5, 0xa5, 3, 0xf0, 0x5a, 0x5a, 2, 0xc7, 0x27, 2, 0xb0, 0x34, 2, 0xb1, 0x4b,
	2, 0xb0, 0x06, 32, 0xb1, 0x10, 0x00, 0x00, 0x0f, 0x03, 0x06, 0x02, 0x0c, 0x18, 0x24, 0x3c, 0x77, 0x00, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x10, 0x02, 0x0c, 0x18, 0x24, 0x3c, 0x59, 0x77, 0x9b, 0xbe, 0xe2, 0x06, 2, 0xb0, 0x06, 24, 0xb5, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14,
	0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 2, 0xb0, 0x17, 2, 0x95, 0x30, 3, 0xf0,
	0xa5, 0xa5,
};
static const uint8_t lit_on2[] = {
	2, 0x53, 0x30, 3, 0x51, 0x0f, 0xff,
};
static const uint8_t lit_on3[] = {
	3, 0xf0, 0x5a, 0x5a, 2, 0x92, 0x00, 3, 0xf0, 0xa5, 0xa5, 2, 0x53, 0x30,
};
static const uint8_t lit_off[] = {
	3, 0xf0, 0x5a, 0x5a, 2, 0xb0, 0x02, 2, 0xb5, 0x13, 3, 0xf0, 0xa5, 0xa5, 3, 0xf0, 0x5a, 0x5a, 2, 0x92, 0x02, 3, 0xf0, 0xa5, 0xa5, 3, 0x51,
	0x03, 0xff, 3, 0xf0, 0x5a, 0x5a, 2, 0xc7, 0x23, 2, 0xb0, 0x34, 2, 0xb1, 0x6d, 2, 0xb0, 0x06, 32, 0xb1, 0x40, 0x00, 0x00, 0x1f, 0x0f, 0x18,
	0x08, 0x30, 0x60, 0x90, 0xf0, 0xdc, 0xfc, 0xfc, 0x00, 0x00, 0x01, 0x12, 0x23, 0x40, 0x08, 0x30, 0x60, 0x90, 0xf0, 0x66, 0xdc, 0x6c, 0xfa,
	0x8a, 0x18, 2, 0xb0, 0x06, 24, 0xb5, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50,
	0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 2, 0xb0, 0x17, 2, 0x95, 0x00, 3, 0xf0, 0xa5, 0xa5,
};

static int
panel_list(const uint8_t *c, unsigned n, unsigned wait)
{
	uint32_t w[96];
	uint8_t *b = (uint8_t *)w;
	unsigned at = 0;
	for (unsigned i = 0; i < n; i += 1u + c[i]) {
		const unsigned len = c[i], room = (len + 3u) & ~3u;
		if (len == 0 || i + 1u + len > n || at + 4 + room > sizeof(w)) {
			return 0;
		}
		b[at] = (uint8_t)len;
		b[at + 1] = 0;
		b[at + 2] = 0x39;                                       /* DCS long write */
		b[at + 3] = i + 1u + len == n ? 0xc0 : 0x40;            /* long; the last one */
		memset(b + at + 4, 0xff, room);
		memcpy(b + at + 4, c + i + 1, len);
		at += 4 + room;
	}
	for (unsigned i = 0; i < at / 4; i++) {
		panel_buf[i] = w[i];
	}
	const int done = panel_go(at);
	if (done && wait) {
		IOSleep(wait);
	}
	return done;
}

/* on: 1 high brightness, 0 back to sweet-displayd's, 2 nothing. *level: that one. 0: not done */
int sweet_panel_lit(int on, unsigned *level);
int
sweet_panel_lit(int on, unsigned *level)
{
	int ok = 0;
	lck_mtx_lock(&sweet_panel_lock);
	if (!panel_map() || (panel_dsi[0] >> 24) != 0x20 || !(panel_dsi[0x4 / 4] & 1)) {
		goto out;
	}
	if (on == 2) {
		if (sweet_panel_asleep == 0) {
			panel_free();
		}
		ok = 1;
	} else if (on && sweet_panel_asleep == 0) {
		sweet_panel_asleep = 3;
		panel_free();
		ok = panel_list(lit_on1, sizeof(lit_on1), 16) && panel_list(lit_on2, sizeof(lit_on2), 12) && panel_list(lit_on3, sizeof(lit_on3), 0);
	} else if (!on && sweet_panel_asleep == 3) {
		const uint8_t back[] = { 3, 0x51, (uint8_t)(panel_level >> 8), (uint8_t)panel_level };
		ok = panel_list(lit_off, sizeof(lit_off), 0) || panel_list(lit_off, sizeof(lit_off), 0);
		ok = panel_list(back, sizeof(back), 0) && ok;
		sweet_panel_asleep = 0;
	}
	if (!ok) {
		printf("SWEET PANEL: high brightness %d not done\n", on);
	}
out:
	if (level != NULL) {
		*level = panel_level;
	}
	lck_mtx_unlock(&sweet_panel_lock);
	return ok;
}

/* the drivers' wait: MS, or OFF_MS while the display is off */
unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);
unsigned
sweet_quiet_ms(unsigned ms, unsigned off_ms)
{
	return sweet_display_off && (sweet_quiet & 1) ? off_ms : ms;
}

static int
sysctl_sweet_idle(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int mode = sweet_idle_mode;
	int error = sysctl_handle_int(oidp, &mode, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (mode < 0 || mode > 2) {
		return EINVAL;
	}
	if (mode != 0 && (error = sweet_idle_setup()) != 0) {
		return error;
	}
	sweet_idle_mode = mode;
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_idle, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_idle, "I",
    "SWEET: idle cores are powered off: 0 no, 1 while the display is off, 2 always");
SYSCTL_UINT(_kern, OID_AUTO, sweet_idle_cpus, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_idle_cpus, 0,
    "SWEET: the cores that may be (bits)");

static int
sysctl_sweet_idle_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char buf[1400];
	(void)sweet_idle_text(buf, sizeof(buf));
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_idle_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_idle_stats, "A", "SWEET: how often and how long the cores were powered off");

/* sweet_keys.c, half a minute after the boot */
void
sweet_sleep_later(void)
{
	const int error = sweet_idle_setup();
	if (error == 0 && sweet_idle_mode == 0) {
		sweet_idle_mode = 1;
	}
	printf("SWEET IDLE: cores %#x are powered off when idle with the display off: %s\n", sweet_idle_cpus, error == 0 ? "on" : "NOT");
}

static int
sysctl_sweet_kthreads(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	const unsigned size = 32768;
	char *buf = kalloc_data(size, Z_WAITOK | Z_ZERO);
	if (buf == NULL) {
		return ENOMEM;
	}
	(void)sweet_kthreads_text(buf, size);
	const int error = SYSCTL_OUT(req, buf, strlen(buf) + 1);
	kfree_data(buf, size);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_kthreads, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_kthreads, "A",
    "SWEET: the kernel's threads: id, times switched to, name");

static int
sysctl_sweet_irqs(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char one[32];
	for (unsigned i = 0; i < 1024; i++) {
		if (sweet_irq_count[i] != 0) {
			int n = snprintf(one, sizeof(one), "%u:%u ", i, sweet_irq_count[i]);
			int error = SYSCTL_OUT(req, one, (size_t)n);
			if (error != 0) {
				return error;
			}
		}
	}
	return SYSCTL_OUT(req, "", 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_irqs, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_irqs, "A",
    "SWEET: interrupts taken, number:count (1 IPIs, 19 the cores' timers, 38 or 40 the shared one, 240 touch)");
#endif /* ARM64_BOARD_CONFIG_SWEET */

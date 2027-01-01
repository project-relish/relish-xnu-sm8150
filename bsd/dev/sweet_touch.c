/*
 * GUACAMOLE (OnePlus 7 Pro, SM8150) touch: Samsung S6SY761 at 0x48 on the
 * QUP wrapper-2 SE0 (DT qupv3_se17 i2c@0xc80000), ported from SWEET's SE7
 * FIFO I2C driver. Call once after the scheduler is running; all work runs
 * on one thread. Requires boot-firmware-loaded GENI I2C firmware (Android's
 * geni-i2c uses the same SE); votes L17A through sweet_rpmh.c.
 * Live-DT facts: reset GPIO54, IRQ GPIO122 (active low), 1.8 V load switch
 * GPIO119 (pull-up = on), SDA/SCL GPIO55/56 function qup17 (mux 1), all in
 * the TLMM SOUTH tile; vdd_2v8 = pm8150_l17 at 3.008 V; panel 1440x3120.
 * Protocol per Linux drivers/input/touchscreen/s6sy761.c. Only IC writes:
 * TOUCH_FUNCTION=touch and SENSE_ON. No firmware upload, no PMIC writes.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
/* Mach MIG declaration is not included by BSD's exported thread.h. */
extern kern_return_t thread_terminate(thread_t);
extern int sweet_rpmh_vreg_enable(const char *res, unsigned mv);
extern void sweet_hid_touch(int finger, int down, int x, int y);
extern void sweet_recovery_event(uint32_t type, uint32_t a, uint32_t down, int32_t x, int32_t y);        /* sweet_recovery.c */
extern void sweet_touch_lag(int up, int x, int y);      /* SweetFramebuffer.cpp, relish51 */
extern void sweet_hitch_touch(void);     /* sweet_hitch.c, relish58 */
#if XNU_TARGET_OS_OSX
#define sweet_fp_touch(id, down, x, y)  0
#else
extern int sweet_fp_touch(unsigned id, int down, int x, int y);  /* sweet_fp.c, relish136 */
#endif
extern void sweet_cpufreq_boost(void);	/* 2026-11-26: the A76 domains on top for 300 ms (sweet_cpufreq.c governor) */
extern void sweet_gpufreq_boost(void);
void sweet_touch_init(void);

#define TOUCH_SE_PA      0x00c80000u /* QUP wrapper 2, SE0 (qupv3_se17) */
#define TOUCH_GCC_PA     0x00100000u
#define TOUCH_SOUTH_PA   0x03d00000u /* TLMM SOUTH tile (ctl = 0x1000 * gpio) */
#define TOUCH_GCC_VOTE   0x52014u    /* APCS vote for QUP wrapper 2 */
/* bit1 S_AHB, bit2 M_AHB, bit4 S0 (Linux gcc-sm8150.c); bits 0/3 are the
 * wrapper-2 CORE/CORE_2X votes (same bits as sm8250's wrapper-2 register). */
#define TOUCH_GCC_MASK   0x1fu
#define TOUCH_RCG        0x1e148u    /* gcc_qupv3_wrap2_s0_clk_src */
#define TOUCH_GPIO_CFG(n) ((uint32_t)(n) * 0x1000u)
#define TOUCH_GPIO_IO(n)  (TOUCH_GPIO_CFG(n) + 4u)
/* the pin's interrupt (Linux pinctrl-sm8150.c): CFG bit 0 on, 1 active high, 2-3 edge (0: level), 4 raw status, 5-7 to
 * which processor (3: ours). All pins share one interrupt, SPI 208 */
#define TOUCH_GPIO_INT(n)  (TOUCH_GPIO_CFG(n) + 8u)
#define TOUCH_GPIO_INTS(n) (TOUCH_GPIO_CFG(n) + 0xcu)
#define TOUCH_INT_CFG     ((3u << 5) | (1u << 4))        /* level, low; + bit 0 */
#define TOUCH_INTID       (32u + 208u)
#define TOUCH_MAX        10u
#define TP_ADDR          0x48u
#define TP_RST           54u
#define TP_IRQ           122u
#define TP_1V8           119u
#define TP_SDA           55u
#define TP_SCL           56u
#define TP_W             1440u
#define TP_H             3120u
/* S6SY761 commands (Linux s6sy761.c) */
#define SY_SENSE_ON      0x10u
#define SY_FW_INTEGRITY  0x21u
#define SY_PANEL_INFO    0x23u
#define SY_TOUCH_FUNC    0x30u
#define SY_DEVICE_ID     0x52u
#define SY_BOOT_STATUS   0x55u
#define SY_READ_ONE      0x60u
#define SY_READ_ALL      0x61u
#define SY_CLEAR_STACK   0x62u
#define SY_EVENT         8u
#define SY_MORE_MAX      10u         /* 10 * 8 = 80 bytes <= 90-byte RX limit */

#define SE_STATUS       0x040u
#define SE_MCLK         0x048u
#define SE_FW           0x068u
#define SE_CLK_SEL      0x07cu
#define SE_DMA          0x258u
#define SE_TX_LEN       0x26cu
#define SE_RX_LEN       0x270u
#define SE_SCL          0x278u
#define SE_CMD          0x600u
#define SE_CTRL         0x604u
#define SE_IRQ          0x610u
#define SE_IRQ_EN       0x614u
#define SE_IRQ_CLR      0x618u
#define SE_TX           0x700u
#define SE_RX           0x780u
#define SE_TX_COUNT     0x800u
#define SE_RX_COUNT     0x804u
#define SE_HW_TX        0xe24u
#define SE_HW_RX        0xe28u
#define SE_TX_WM        0x80cu
#define SE_RX_WM_IRQ    (1u << 26)
#define SE_RX_LAST      (1u << 27)
#define SE_TX_WM_IRQ    (1u << 30)
#define SE_DONE         (1u << 0)
#define SE_NACK         (1u << 10)
#define SE_ERRORS       (0x3eu | (1u << 9) | (1u << 10) | (1u << 12) | \
                         (1u << 13) | (3u << 24) | (3u << 28))
#define SE_EVENTS       (SE_DONE | SE_ERRORS | SE_RX_WM_IRQ | SE_RX_LAST | SE_TX_WM_IRQ)
/* geni_se_config_packing(8, 4, true, true, true): start bits 7/15/23/31,
 * MSB-to-LSB, length 8, STOP only on vector 3. FIFO bytes remain LSB first. */
#define SE_PACK0        0x0007f8feu
#define SE_PACK1        0x000ffefeu

static struct {
	vm_offset_t se, gcc, gpio;
	bool started, dead, probing;
	int irq_hint;
	unsigned clk_sel;
	uint32_t irq_status, irq_last, active, empty, useless;
	bool woken;
	unsigned sent, got;
	int x[TOUCH_MAX], y[TOUCH_MAX];
} st;
static int touch_sleep_chan;
extern int sweet_quiet;                  /* sweet_sleep.c, relish81: bit 0, wait for the interrupt between touches */
extern int sweet_display_off;
extern unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);
extern int sweet_spi_register(uint32_t intid, void (*fn)(void *arg, uint32_t intid), void *arg);
extern int sweet_gic_enable_spi(uint32_t intid);
extern int sweet_spi_mask(uint32_t intid, int masked);
static int touch_irq_chan;
static bool touch_irq_ok;
static uint32_t touch_irqs, touch_strays;

static uint32_t
touch_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
touch_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = val;
	__asm__ volatile("dsb osh" ::: "memory");
}

static void
touch_wait(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(&touch_sleep_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static bool
touch_wait_clear(vm_offset_t base, uint32_t off, uint32_t mask)
{
	for (unsigned i = 0; i < 5000; ++i) {
		if (!(touch_rd(base, off) & mask)) {
			return true;
		}
		delay(1);
	}
	return false;
}

static void
touch_gpio(unsigned pin, unsigned mux, unsigned pull, unsigned drive, bool out, bool high)
{
	uint32_t off = TOUCH_GPIO_CFG(pin);
	uint32_t cfg = touch_rd(st.gpio, off);
	if (out) {
		/* Set the desired latch before enabling output (reset is active low). */
		touch_wr(st.gpio, TOUCH_GPIO_IO(pin),
		    (touch_rd(st.gpio, TOUCH_GPIO_IO(pin)) & ~2u) | (high ? 2u : 0u));
	}
	cfg &= ~0x3ffu;
	cfg |= (mux << 2) | pull | (drive << 6) | (out ? 0x200u : 0u);
	touch_wr(st.gpio, off, cfg);
}

static bool
touch_clocks(void)
{
	/* Vote on wrapper 2 + its SE0 only, preserving other clock users. */
	touch_wr(st.gcc, TOUCH_GCC_VOTE, touch_rd(st.gcc, TOUCH_GCC_VOTE) | TOUCH_GCC_MASK);
	uint32_t dfs = touch_rd(st.gcc, TOUCH_RCG + 0x14u);
	uint32_t cfg = touch_rd(st.gcc, TOUCH_RCG + 4u);
	printf("SWEET TOUCH: gcc vote=%#x rcg=%#x cfg=%#x dfs=%#x\n",
	    touch_rd(st.gcc, TOUCH_GCC_VOTE), touch_rd(st.gcc, TOUCH_RCG), cfg, dfs);
	st.clk_sel = 0;
	if (dfs & 1u) {
		/* DFS: pick a performance level that is XO/1 (19.2 MHz) via the SE's
		 * CLK_SEL; never rewrite the tables. */
		int level = -1;
		for (unsigned l = 0; l < 8; ++l) {
			uint32_t lc = touch_rd(st.gcc, TOUCH_RCG + 0x1cu + 4u * l);
			printf("SWEET TOUCH: DFS level%u cfg=%#x\n", l, lc);
			if (level < 0 && (lc & 0x371fu) == 1u) {
				level = (int)l;
			}
		}
		if (level < 0) {
			printf("SWEET TOUCH: no XO/1 DFS level; need clock integration\n");
			return false;
		}
		st.clk_sel = (unsigned)level;
	} else {
		/* XO parent 0, HID divider 1 => 19.2 MHz. No PLL or voltage change. */
		cfg = (cfg & ~(0x371fu | (1u << 20))) | 1u;
		touch_wr(st.gcc, TOUCH_RCG + 4u, cfg);
		touch_wr(st.gcc, TOUCH_RCG, touch_rd(st.gcc, TOUCH_RCG) | 1u);
		if (!touch_wait_clear(st.gcc, TOUCH_RCG, 1u)) {
			printf("SWEET TOUCH: RCG update timeout\n");
			return false;
		}
	}
	/* M_AHB, S_AHB, S0 branch halt bits (BRANCH_HALT_VOTED in Linux). */
	const uint32_t branches[] = {0x1e004, 0x1e008, 0x1e144};
	for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); ++i) {
		if (touch_wait_clear(st.gcc, branches[i], 1u << 31)) {
			continue;
		}
		uint32_t v = touch_rd(st.gcc, branches[i]);
		/* S_AHB has hardware clock gating (Linux: hwcg_reg 0x1e008, bit 1).
		 * In HWCG mode CLK_OFF follows bus activity, so Linux skips the halt
		 * check (branch_in_hwcg_mode); do the same. */
		if (branches[i] == 0x1e008u && (v & 2u)) {
			printf("SWEET TOUCH: GCC branch %#x in HW gating mode (%#x); not polled\n",
			    branches[i], v);
			continue;
		}
		printf("SWEET TOUCH: GCC branch %#x halted (%#x)\n", branches[i], v);
		return false;
	}
	return true;
}

/* Called only for a transfer started by this driver, including a stretched TX. */
static void
touch_abort(void)
{
	touch_wr(st.se, SE_CTRL, 2); /* abort M command, release held bus */
	bool done = false;
	for (unsigned i = 0; i < 5000; ++i) {
		if (touch_rd(st.se, SE_IRQ) & (1u << 5)) {
			done = true;
			break;
		}
		delay(1);
	}
	if (!done || !touch_wait_clear(st.se, SE_STATUS, 1u)) {
		st.dead = true;
		printf("SWEET TOUCH: abort failed status=%#x irq=%#x; stopping\n",
		    touch_rd(st.se, SE_STATUS), touch_rd(st.se, SE_IRQ));
	}
	/* Bound drain even if the hardware reports an impossible FIFO count. */
	for (unsigned i = 0; i < 64 && (touch_rd(st.se, SE_RX_COUNT) & 0x1ffffffu); ++i) {
		(void)touch_rd(st.se, SE_RX);
	}
	touch_wr(st.se, SE_IRQ_CLR, 0xffffffffu);
	if (touch_rd(st.se, SE_TX_COUNT) & 0xfffffffu) {
		st.dead = true;
		printf("SWEET TOUCH: TX FIFO not empty after abort; stopping\n");
	}
}

/* Keep all observed bits for diagnostics, even if a watermark was cleared. */
static uint32_t
touch_irq(void)
{
	st.irq_last = touch_rd(st.se, SE_IRQ);
	st.irq_status |= st.irq_last;
	return st.irq_last;
}

/* One Linux-style FIFO message. TX is at most 3 bytes; RX at most 90. */
static int
touch_msg_run(uint8_t addr, const uint8_t *tx, unsigned nt, uint8_t *rx,
    unsigned nr, bool stretch)
{
	if (st.dead || nt > 3 || nr > 90 || (nt && nr) || (!nt && !nr)) {
		return EIO;
	}
	if (!touch_wait_clear(st.se, SE_STATUS, 1u)) {
		st.dead = true; /* no other SE owner is supported */
		return EBUSY;
	}
	touch_wr(st.se, SE_IRQ_CLR, 0xffffffffu);
	touch_wr(st.se, SE_TX_WM, nt ? 1u : 0u);
	touch_wr(st.se, nr ? SE_RX_LEN : SE_TX_LEN, nr ? nr : nt);
	touch_wr(st.se, SE_CMD, ((nr ? 2u : 1u) << 27) |
	    ((uint32_t)addr << 9) | (stretch ? 4u : 0u));
	int err = ETIMEDOUT;
	for (unsigned i = 0; i < 20000; ++i) {
		uint32_t irq = touch_irq();
		if (irq & SE_ERRORS) {
			err = (irq & SE_NACK) ? ENXIO : EIO;
			/* A completed NACK is normal during address probing. Aborting an
			 * idle sequencer may never produce ABORT_DONE. Wait for completion
			 * and leave a clean idle engine available for the other IC. */
			for (unsigned j = 0; j < 5000 && !(irq & SE_DONE); ++j) {
				delay(1);
				irq = touch_irq();
			}
			if ((irq & SE_DONE) && !(touch_rd(st.se, SE_STATUS) & 1u) &&
			    !(touch_rd(st.se, SE_TX_COUNT) & 0xfffffffu) &&
			    !(touch_rd(st.se, SE_RX_COUNT) & 0x1ffffffu)) {
				touch_wr(st.se, SE_IRQ_CLR, irq);
				return err;
			}
			break;
		}
		if (nt && !st.sent && (irq & SE_TX_WM_IRQ)) {
			uint32_t word = 0;
			for (unsigned j = 0; j < nt; ++j) {
				word |= (uint32_t)tx[j] << (8u * j);
			}
			touch_wr(st.se, SE_TX, word);
			st.sent = nt;
			touch_wr(st.se, SE_TX_WM, 0);
		}
		uint32_t count = touch_rd(st.se, SE_RX_COUNT) & 0x1ffffffu;
		if (count > 64 || count > (nr - st.got + 3u) / 4u) {
			err = EIO;
			break;
		}
		while (count--) {
			uint32_t word = touch_rd(st.se, SE_RX);
			for (unsigned j = 0; j < 4 && st.got < nr; ++j) {
				rx[st.got++] = (uint8_t)(word >> (8u * j));
			}
		}
		/* DONE is checked after draining RX, so final short words aren't lost. */
		if (irq & SE_DONE) {
			/* Re-sample after the final drain; a late error must beat DONE. */
			irq = touch_irq();
			if (irq & SE_ERRORS) {
				continue;
			}
			touch_wr(st.se, SE_IRQ_CLR, irq);
			if (st.got == nr && st.sent == nt) {
				return 0;
			}
			err = EIO;
			break;
		}
		/* Preserve DONE/errors if they arrive during this iteration. */
		touch_wr(st.se, SE_IRQ_CLR, irq & (SE_RX_WM_IRQ | SE_RX_LAST | SE_TX_WM_IRQ));
		delay(1);
	}
	touch_abort();
	return err;
}

static int
touch_msg(uint8_t addr, const uint8_t *tx, unsigned nt, uint8_t *rx,
    unsigned nr, bool stretch)
{
	st.irq_status = st.irq_last = 0;
	st.sent = st.got = 0;
	int err = touch_msg_run(addr, tx, nt, rx, nr, stretch);
	if (st.probing) {
		printf("SWEET TOUCH: probe xfer addr=%#x %s len=%u stretch=%u err=%d irq=%#x seen=%#x tx=%u rx=%u status=%#x\n",
		    addr, nr ? "read" : "write", nr ? nr : nt, stretch ? 1u : 0u,
		    err, st.irq_last, st.irq_status, st.sent, st.got,
		    touch_rd(st.se, SE_STATUS));
	}
	return err;
}

static int
touch_read(uint8_t addr, uint16_t reg, bool wide, uint8_t *buf, unsigned len)
{
	uint8_t ptr[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
	int err = touch_msg(addr, wide ? ptr : ptr + 1, wide ? 2u : 1u,
	    NULL, 0, true);
	if (err) {
		return err;
	}
	/* STOP_STRETCH on the pointer write retains the bus for a repeated START. */
	return touch_msg(addr, NULL, 0, buf, len, false);
}

static void
touch_report(uint32_t mask, const int *x, const int *y)
{
	for (unsigned id = 0; id < TOUCH_MAX; ++id) {
		uint32_t bit = 1u << id;
		if (mask & bit) {
			if (!(st.active & bit) || x[id] != st.x[id] || y[id] != st.y[id]) {
				if (sweet_fp_touch(id, (st.active & bit) ? 2 : 1, x[id], y[id])) {      /* the fingerprint sensor's, not iOS's */
					st.x[id] = x[id];
					st.y[id] = y[id];
					sweet_cpufreq_boost();
					continue;
				}
				if (!(st.active & bit)) {
					sweet_touch_lag(0, x[id], y[id]);
				}
				sweet_hid_touch((int)id, 1, x[id], y[id]);
				sweet_recovery_event(1, id, 1, x[id], y[id]);
				sweet_hitch_touch();
				sweet_cpufreq_boost();
				sweet_gpufreq_boost();
			}
			st.x[id] = x[id];
			st.y[id] = y[id];
		} else if ((st.active & bit) && !sweet_fp_touch(id, 0, st.x[id], st.y[id])) {
			sweet_touch_lag(1, st.x[id], st.y[id]);
			sweet_hid_touch((int)id, 0, st.x[id], st.y[id]);
			sweet_recovery_event(1, id, 0, st.x[id], st.y[id]);
		}
	}
	st.active = mask;
}

static int
touch_write(const uint8_t *tx, unsigned nt)
{
	return touch_msg(TP_ADDR, tx, nt, NULL, 0, false);
}

static void
touch_hex(const char *what, const uint8_t *b, unsigned n)
{
	char line[3 * 16 + 1];
	unsigned k = n > 16 ? 16 : n;
	for (unsigned j = 0; j < k; ++j) {
		(void)snprintf(line + j * 3u, 4, "%02x ", b[j]);
	}
	line[k * 3u] = 0;
	printf("SWEET TOUCH: %s: %s\n", what, line);
}

/* One S6SY761 coordinate/status event; updates the running contact set. */
static int
touch_event(const uint8_t *e, uint32_t *mask, int *x, int *y)
{
	if ((e[0] & 3u) != 0) {
		return 0; /* status / info event: ignore */
	}
	unsigned tid = (e[0] & 0x3cu) >> 2;
	if (tid == 0 || tid > TOUCH_MAX) {
		return 0;
	}
	tid -= 1;
	unsigned state = e[0] >> 6;
	if (state == 3u) {          /* RELEASE */
		*mask &= ~(1u << tid);
	} else if (state == 1u || state == 2u) { /* PRESS / MOVE */
		unsigned px = ((unsigned)e[1] << 4) | (e[3] >> 4);
		unsigned py = ((unsigned)e[2] << 4) | (e[3] & 15u);
		if (px >= TP_W || py >= TP_H) {
			return EIO;
		}
		*mask |= 1u << tid;
		x[tid] = (int)px;
		y[tid] = (int)py;
	}
	return 0;
}

static int
touch_s6sy(void)
{
	uint8_t buf[SY_EVENT * (1u + SY_MORE_MAX)];
	int err = touch_read(TP_ADDR, SY_READ_ONE, false, buf, SY_EVENT);
	if (err) {
		return err;
	}
	if (buf[0] == 0) {
		st.empty++;
		return 0; /* no event pending */
	}
	st.empty = 0;
	unsigned left = buf[7] & 0x3fu, n = 1;
	if (left > SY_MORE_MAX) {
		/* More than we read in one go: drop the stack, release everything. */
		const uint8_t clr = SY_CLEAR_STACK;
		(void)touch_write(&clr, 1);
		touch_report(0, st.x, st.y);
		return EIO;
	}
	if (left) {
		err = touch_read(TP_ADDR, SY_READ_ALL, false, buf + SY_EVENT, left * SY_EVENT);
		if (err) {
			return err;
		}
		n += left;
	}
	uint32_t mask = st.active;
	int x[TOUCH_MAX], y[TOUCH_MAX];
	for (unsigned i = 0; i < TOUCH_MAX; ++i) {
		x[i] = st.x[i];
		y[i] = st.y[i];
	}
	for (unsigned i = 0; i < n; ++i) {
		const uint8_t *e = buf + i * SY_EVENT;
		if (e[0] == 0) {
			break;
		}
		if (touch_event(e, &mask, x, y)) {
			return EIO;
		}
	}
	touch_report(mask, x, y);
	return 0;
}

/* the panel has something to say: off until the thread has read it (level) */
static void
touch_line(__unused void *arg, uint32_t intid)
{
	uint32_t cfg = touch_rd(st.gpio, TOUCH_GPIO_INT(TP_IRQ));
	if (!(cfg & 1u) || !(touch_rd(st.gpio, TOUCH_GPIO_INTS(TP_IRQ)) & 1u)) {
		if (++touch_strays > 200) {     /* another pin's, which nobody serves */
			(void)sweet_spi_mask(intid, 1);
			touch_irq_ok = false;
			thread_wakeup((event_t)&touch_irq_chan);
		}
		return;
	}
	touch_wr(st.gpio, TOUCH_GPIO_INT(TP_IRQ), TOUCH_INT_CFG);
	touch_irqs++;
	thread_wakeup((event_t)&touch_irq_chan);
}

/*
 * No finger down: wait for the interrupt instead of asking every 4 ms. A look now and then all the same; the line low
 * at the end of a wait, or interrupts with nothing to read, and it is back to asking.
 */
static void
touch_wait_line(void)
{
	static unsigned missed;
	uint64_t deadline;
	clock_interval_to_deadline(sweet_quiet_ms(250, 2000), NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline((event_t)&touch_irq_chan, THREAD_UNINT, deadline);
	touch_wr(st.gpio, TOUCH_GPIO_INTS(TP_IRQ), 0);
	touch_wr(st.gpio, TOUCH_GPIO_INT(TP_IRQ), TOUCH_INT_CFG | 1u);
	wait_result_t r = thread_block(THREAD_CONTINUE_NULL);
	touch_wr(st.gpio, TOUCH_GPIO_INT(TP_IRQ), TOUCH_INT_CFG);
	if (r == THREAD_TIMED_OUT && !(touch_rd(st.gpio, TOUCH_GPIO_IO(TP_IRQ)) & 1u) && ++missed >= 3) {
		touch_irq_ok = false;
	} else if (r != THREAD_TIMED_OUT) {
		missed = 0;
	}
	st.woken = r != THREAD_TIMED_OUT;
	if (st.useless > 500) {                 /* it rings, and there is nothing to read */
		touch_irq_ok = false;
	}
	if (!touch_irq_ok) {
		printf("SWEET TOUCH: the interrupt does not work (%u, strays %u, useless %u, missed %u): asking again\n",
		    touch_irqs, touch_strays, st.useless, missed);
	}
}

static bool
touch_se_init(void)
{
	uint32_t fw = touch_rd(st.se, SE_FW);
	uint32_t tx = touch_rd(st.se, SE_HW_TX), rx = touch_rd(st.se, SE_HW_RX);
	printf("SWEET TOUCH: se fw=%#x proto=%u status=%#x tx=%#x rx=%#x ios=%#x\n",
	    fw, (fw >> 8) & 0xffu, touch_rd(st.se, SE_STATUS), tx, rx,
	    touch_rd(st.se, 0x908));
	if (((fw >> 8) & 0xffu) != 3u || (touch_rd(st.se, 0x64) & 1u) ||
	    ((tx >> 24) & 0x3fu) != 32u || ((rx >> 24) & 0x3fu) != 32u ||
	    ((tx >> 16) & 0x3fu) < 2u || ((rx >> 16) & 0x3fu) < 2u) {
		printf("SWEET TOUCH: need ABL-loaded I2C firmware and 32-bit FIFOs; probes skipped\n");
		return false;
	}
	if (touch_rd(st.se, SE_STATUS) & 0x1001u) {
		printf("SWEET TOUCH: SE already busy; probes skipped\n");
		return false;
	}
	touch_wr(st.se, 0xe18, 0); /* no GSI events */
	touch_wr(st.se, 0xe1c, 0); /* mask external IRQ routing; poll local status */
	touch_wr(st.se, 0x644, 0);
	touch_wr(st.se, SE_IRQ_CLR, 0xffffffffu);
	touch_wr(st.se, 0x648, 0xffffffffu);
	touch_wr(st.se, SE_DMA, 0);
	touch_wr(st.se, 0x28, touch_rd(st.se, 0x28) | 0x7fu);
	touch_wr(st.se, 0xe30, touch_rd(st.se, 0xe30) | 0x0fu);
	touch_wr(st.se, 0x24, 0x7f);
	touch_wr(st.se, 0x20, 1);
	touch_wr(st.se, SE_CLK_SEL, st.clk_sel);
	/*
	 * 0152: 400 kHz, as Android ran it (no clock-frequency in the live DT: downstream i2c-qcom-geni's
	 * default); Linux geni_i2c_clk_map for 19.2 MHz: div 2, t_high 5, t_low 12, t_cycle 24 (100 kHz:
	 * 7, 10, 11, 26). Boot-arg sweettouchkhz=100 keeps the old speed.
	 */
	uint32_t khz = 400;
	(void)PE_parse_boot_argn("sweettouchkhz", &khz, sizeof(khz));
	if (khz == 100) {
		touch_wr(st.se, SE_MCLK, (7u << 4) | 1u);
		touch_wr(st.se, SE_SCL, (10u << 20) | (11u << 10) | 26u);
	} else {
		touch_wr(st.se, SE_MCLK, (2u << 4) | 1u);
		touch_wr(st.se, SE_SCL, (5u << 20) | (12u << 10) | 24u);
	}
	/* Linux 8-bit I2C packing: MSB on the wire, LSB byte first in FIFO. */
	touch_wr(st.se, 0x254, 0);
	touch_wr(st.se, 0x260, SE_PACK0);
	touch_wr(st.se, 0x264, SE_PACK1);
	touch_wr(st.se, 0x284, SE_PACK0);
	touch_wr(st.se, 0x288, SE_PACK1);
	touch_wr(st.se, SE_TX_WM, 0);
	touch_wr(st.se, 0x810, 0);
	touch_wr(st.se, 0x814, ((rx >> 16) & 0x3fu) - 1u);
	touch_wr(st.se, SE_IRQ_EN, SE_EVENTS);
	printf("SWEET TOUCH: packing tx=%#x/%#x rx=%#x/%#x gran=%#x\n",
	    touch_rd(st.se, 0x260), touch_rd(st.se, 0x264),
	    touch_rd(st.se, 0x284), touch_rd(st.se, 0x288), touch_rd(st.se, 0x254));
	if (touch_rd(st.se, 0x260) != SE_PACK0 || touch_rd(st.se, 0x264) != SE_PACK1 ||
	    touch_rd(st.se, 0x284) != SE_PACK0 || touch_rd(st.se, 0x288) != SE_PACK1 ||
	    touch_rd(st.se, 0x254) != 0) {
		printf("SWEET TOUCH: packing readback mismatch; probes skipped\n");
		return false;
	}
	if ((touch_rd(st.se, SE_TX_COUNT) & 0xfffffffu) ||
	    (touch_rd(st.se, SE_RX_COUNT) & 0x1ffffffu)) {
		printf("SWEET TOUCH: inherited FIFO data; probes skipped\n");
		return false;
	}
	return true;
}

static void
touch_thread(void *arg, wait_result_t result)
{
	unsigned delay_s = 2;	/* 2026-11-26: was 45 s; the GPU starts at 2 s too */
	(void)arg;
	(void)result;
	/*
	 * Start late (boot-arg sweettouchdelay, seconds): if the bus access
	 * below hangs the SoC, the persistent log and the GUI got there first.
	 */
	(void)PE_parse_boot_argn("sweettouchdelay", &delay_s, sizeof(delay_s));
	printf("SWEET TOUCH: starting in %u s\n", delay_s);
	touch_wait(delay_s * 1000u);
	printf("SWEET TOUCH: mapping GCC/TLMM-south/SE (s6sy761 @%#x)\n", TP_ADDR);
	st.gcc = ml_io_map(TOUCH_GCC_PA, 0x60000);
	st.gpio = ml_io_map(TOUCH_SOUTH_PA, TOUCH_GPIO_CFG(TP_IRQ + 1));
	st.se = ml_io_map(TOUCH_SE_PA, 0x4000);
	if (!st.gcc || !st.gpio || !st.se) {
		printf("SWEET TOUCH: MMIO mapping failed\n");
		goto out;
	}
	printf("SWEET TOUCH: TLMM cfg/io rst=%#x/%#x irq=%#x/%#x 1v8=%#x/%#x sda=%#x scl=%#x\n",
	    touch_rd(st.gpio, TOUCH_GPIO_CFG(TP_RST)), touch_rd(st.gpio, TOUCH_GPIO_IO(TP_RST)),
	    touch_rd(st.gpio, TOUCH_GPIO_CFG(TP_IRQ)), touch_rd(st.gpio, TOUCH_GPIO_IO(TP_IRQ)),
	    touch_rd(st.gpio, TOUCH_GPIO_CFG(TP_1V8)), touch_rd(st.gpio, TOUCH_GPIO_IO(TP_1V8)),
	    touch_rd(st.gpio, TOUCH_GPIO_CFG(TP_SDA)), touch_rd(st.gpio, TOUCH_GPIO_CFG(TP_SCL)));
	if (!touch_clocks() || !touch_se_init()) {
		goto out;
	}
	/* Hold the IC in reset while the rails come up; IRQ stays an input. */
	touch_gpio(TP_IRQ, 0, 0, 3, false, false);    /* DT: bias-disable, 8 mA */
	touch_gpio(TP_RST, 0, 0, 3, true, false);     /* DT: 8 mA, low = reset */
	int power_error = sweet_rpmh_vreg_enable("ldoa17", 3008);
	if (power_error) {
		printf("SWEET TOUCH: L17A RPMh enable failed %d; probes skipped\n", power_error);
		goto out;
	}
	touch_gpio(TP_1V8, 0, 3, 3, false, false);    /* DT tp_1v8 active: pull-up */
	touch_wait(10);
	touch_gpio(TP_SDA, 1, 0, 0, false, false);    /* qup17, 2 mA, no bias */
	touch_gpio(TP_SCL, 1, 0, 0, false, false);
	touch_gpio(TP_RST, 0, 0, 3, true, true);      /* out of reset */
	touch_wait(300);                              /* Linux waits 140 ms */
	st.probing = true;
	uint8_t ev[SY_EVENT], bs = 0, id[3], panel[11], fw = 0;
	memset(ev, 0xa5, sizeof(ev));
	int e1 = touch_read(TP_ADDR, SY_READ_ONE, false, ev, SY_EVENT);
	if (!e1) {
		touch_hex("first event", ev, SY_EVENT);
	}
	int e2 = touch_read(TP_ADDR, SY_BOOT_STATUS, false, &bs, 1);
	int e3 = touch_read(TP_ADDR, SY_DEVICE_ID, false, id, sizeof(id));
	int e4 = touch_read(TP_ADDR, SY_PANEL_INFO, false, panel, sizeof(panel));
	int e5 = touch_read(TP_ADDR, SY_FW_INTEGRITY, false, &fw, 1);
	st.probing = false;
	printf("SWEET TOUCH: s6sy761 err=%d/%d/%d/%d/%d boot=%#x (app=0x20) devid=%02x%02x%02x fw=%#x (ok=0x80) irq-pin=%u\n",
	    e1, e2, e3, e4, e5, bs, id[0], id[1], id[2], fw,
	    touch_rd(st.gpio, TOUCH_GPIO_IO(TP_IRQ)) & 1u);
	if (!e4) {
		touch_hex("panel info", panel, sizeof(panel));
		printf("SWEET TOUCH: panel max x=%u y=%u tx=%u\n",
		    ((unsigned)panel[0] << 8) | panel[1], ((unsigned)panel[2] << 8) | panel[3], panel[8]);
	}
	if (st.dead || e2 || bs != 0x20u) {
		printf("SWEET TOUCH: S6SY761 not in application mode (dead=%d); stopping\n", st.dead);
		goto out;
	}
	const uint8_t func[3] = {SY_TOUCH_FUNC, 0x01, 0x00}; /* SMBus word, LE */
	const uint8_t on = SY_SENSE_ON;
	int w1 = touch_write(func, sizeof(func));
	int w2 = touch_write(&on, 1);
	/*
	 * 0152: every 4 ms (was 10): in a swipe CoreAnimation draws a frame when a touch sample has come, so
	 * the sample rate is the swipe's frame rate (mtl2 run 13: 22-26 frames a second, every frame shown at
	 * once, GPU never busy; hakios measured the same and went to 4 ms). Boot-arg sweettouchms.
	 */
	uint32_t poll_ms = 4;
	(void)PE_parse_boot_argn("sweettouchms", &poll_ms, sizeof(poll_ms));
	if (poll_ms < 1 || poll_ms > 50) {
		poll_ms = 4;
	}
	printf("SWEET TOUCH: touch-function=%d sense-on=%d; polling %u ms, %ux%u irq-hint=%d\n",
	    w1, w2, poll_ms, TP_W, TP_H, st.irq_hint);
	if (w2) {
		goto out;
	}
	unsigned errors = 0, idle_ticks = 0;
	touch_wr(st.gpio, TOUCH_GPIO_INT(TP_IRQ), TOUCH_INT_CFG);
	touch_wr(st.gpio, TOUCH_GPIO_INTS(TP_IRQ), 0);
	touch_irq_ok = sweet_spi_register(TOUCH_INTID, touch_line, NULL) == 0 && sweet_gic_enable_spi(TOUCH_INTID) == 0;
	while (!st.dead) {
		if (touch_irq_ok && (sweet_quiet & 1) && !st.irq_hint) {
			int err = touch_s6sy();
			if (err != 0) {
				if ((errors++ % 100u) == 0) {
					printf("SWEET TOUCH: report err=%d irq=%#x\n", err, st.irq_status);
				}
				if (errors == 10) {
					touch_report(0, st.x, st.y);
				}
			} else {
				errors = 0;
			}
			st.useless = st.woken && st.empty != 0 ? st.useless + 1 : st.empty == 0 ? 0 : st.useless;
			st.woken = false;
			/* more to read, a finger down or an error: soon again */
			if (err != 0 || st.active != 0 || st.empty == 0) {
				touch_wait(poll_ms);
			} else {
				touch_wait_line();
			}
			continue;
		}
		/* With an IRQ hint, idle touch sleeps 20 ms and checks the GPIO; poll the
		 * controller every 100 ms as a lost-edge rescan. Active touch keeps the
		 * configured high-rate sample interval. Without the hint retain polling. */
		bool idle_irq = st.irq_hint && !st.active;
		bool irq_low = st.irq_hint && !(touch_rd(st.gpio, TOUCH_GPIO_IO(TP_IRQ)) & 1u);
		if (!st.irq_hint || st.active || irq_low || (++idle_ticks % 5u) == 0) {
			int err = touch_s6sy();
			if (err) {
				if ((errors++ % 100u) == 0) {
					printf("SWEET TOUCH: report err=%d irq=%#x\n", err, st.irq_status);
				}
				if (errors == 10) {
					touch_report(0, st.x, st.y); /* release after persistent bad reads */
				}
			} else {
				errors = 0;
			}
		}
		touch_wait(idle_irq ? 20 : poll_ms);
	}
	touch_report(0, st.x, st.y);
out:
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

void
sweet_touch_init(void)
{
	int enabled = 1;
	thread_t thread;
	if (st.started) {
		return;
	}
	st.started = true;
	(void)PE_parse_boot_argn("sweettouch", &enabled, sizeof(enabled));
	(void)PE_parse_boot_argn("sweettouchirq", &st.irq_hint, sizeof(st.irq_hint));
	if (!enabled) {
		printf("SWEET TOUCH: disabled (sweettouch=0)\n");
		return;
	}
	kern_return_t kr = kernel_thread_start(touch_thread, NULL, &thread);
	if (kr == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("SWEET TOUCH: kernel_thread_start failed %d\n", kr);
	}
}

/*
 * relish112: the same swipes every time, for measuring stutter (ProjectRelish scripts/ios/swipe-test.sh). Root only.
 *   sysctl kern.sweet_touch_play="s X0 Y0 X1 Y1 MS; w MS; t X Y; ..."      s: swipe, w: wait, t: tap; panel pixels, 1440x3120
 *   ... "p; s ..."                         p: the power button, only if the display is off, and wait until it is on (relish113)
 *   sysctl kern.sweet_touch_play=stop
 *   sysctl -n kern.sweet_touch_play        what was played, and when the panel got each frame meanwhile (us since boot):
 *     play STATE DONE OF       STATE: playing, done, stopped (stop, a real finger or the display off)
 *     g US KIND X0 Y0 X1 Y1 MS     one for each swipe and tap
 *     f US US ...                  the page flips given to the panel (SweetFramebuffer.cpp)
 * The fingers go the way of the real ones (sweet_hid_touch and the boosts). A real finger on the glass ends it at once.
 */
#define PLAY_MAX        256u
#define PLAY_FLIPS      16384u          /* 180 s at 90 Hz */
#define PLAY_TEXT       8192u
extern int sweet_display_off;           /* sweet_keys.c */
extern void sweet_hid_key(int key, int down);   /* SweetHID.cpp; 0: power */
void sweet_play_flip(uint64_t now);

struct play_step {
	char kind;
	int v[5];                       /* x0 y0 x1 y1 ms */
	uint64_t at;
};
static struct play_step play_steps[PLAY_MAX];
static unsigned play_count, play_done;
static volatile int play_state;         /* 0 nothing yet, 1 playing, 2 done, 3 stopped */
static volatile int play_stop;
static uint32_t *play_flips;
static volatile uint32_t play_nflips;
static LCK_GRP_DECLARE(play_grp, "sweet_touch_play");
static LCK_MTX_DECLARE(play_lock, &play_grp);

static uint64_t
play_us(uint64_t t)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(t, &ns);
	return ns / 1000u;
}

/* every page flip (under the display's present lock: one at a time) */
void
sweet_play_flip(uint64_t now)
{
	const uint32_t n = play_nflips;
	if (play_state == 1 && play_flips != NULL && n < PLAY_FLIPS) {
		play_flips[n] = (uint32_t)play_us(now);
		play_nflips = n + 1;
	}
}

static bool
play_over(void)
{
	return play_stop != 0 || st.active != 0 || sweet_display_off != 0;
}

static void
play_finger(int down, int x, int y)
{
	sweet_hid_touch(0, down, x, y);
	if (down) {
		sweet_hitch_touch();
		sweet_cpufreq_boost();
		sweet_gpufreq_boost();
	}
}

static bool
play_wait(unsigned ms)
{
	while (ms != 0 && !play_over()) {
		const unsigned n = ms > 50 ? 50 : ms;
		touch_wait(n);
		ms -= n;
	}
	return !play_over();
}

static void
play_thread(__unused void *arg, __unused wait_result_t result)
{
	bool ok = play_steps[0].kind == 'p' || !play_over();
	for (unsigned i = 0; ok && i < play_count; i++) {
		struct play_step *g = &play_steps[i];
		if (g->kind == 'p') {
			if (sweet_display_off != 0 && st.active == 0) {
				sweet_hid_key(0, 1);
				touch_wait(100);
				sweet_hid_key(0, 0);
				for (unsigned k = 0; k < 40 && sweet_display_off != 0; k++) {
					touch_wait(100);
				}
				ok = play_wait(1000);           /* the lock screen comes up */
			}
			ok = ok && !play_over();
			play_done = i + 1;
			continue;
		}
		if (g->kind == 'w') {
			ok = play_wait((unsigned)g->v[4]);
			play_done = i + 1;
			continue;
		}
		const uint64_t from = mach_absolute_time();
		const int64_t us = (int64_t)g->v[4] * 1000;
		int x = g->v[0], y = g->v[1];
		g->at = from;
		play_finger(1, x, y);
		for (;;) {
			touch_wait(4);          /* as often as the real one is read */
			const int64_t t = (int64_t)play_us(mach_absolute_time() - from);
			ok = !play_over();
			if (!ok || t >= us) {
				break;
			}
			x = g->v[0] + (int)((int64_t)(g->v[2] - g->v[0]) * t / us);
			y = g->v[1] + (int)((int64_t)(g->v[3] - g->v[1]) * t / us);
			play_finger(1, x, y);
		}
		if (st.active == 0 || !(st.active & 1u)) {      /* (a real first finger has taken it over) */
			play_finger(0, x, y);
		}
		play_done = i + 1;
	}
	if (ok) {
		ok = play_wait(1000);           /* the last one's frames */
	}
	play_state = ok ? 2 : 3;
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

/* the next number at *p; false: there is none */
static bool
play_number(const char **p, int *v)
{
	const char *c = *p;
	while (*c == ' ') {
		c++;
	}
	if (*c < '0' || *c > '9') {
		return false;
	}
	int n = 0;
	while (*c >= '0' && *c <= '9' && n < 1000000) {
		n = n * 10 + (*c++ - '0');
	}
	*p = c;
	*v = n;
	return true;
}

static int
play_parse(const char *c)
{
	unsigned n = 0;
	uint64_t total = 0;
	for (;;) {
		while (*c == ' ' || *c == ';' || *c == '\n') {
			c++;
		}
		if (*c == 0) {
			break;
		}
		if (n == PLAY_MAX) {
			return E2BIG;
		}
		struct play_step *g = &play_steps[n];
		bzero(g, sizeof(*g));
		g->kind = *c++;
		bool ok = false;
		if (g->kind == 's') {
			ok = play_number(&c, &g->v[0]) && play_number(&c, &g->v[1]) && play_number(&c, &g->v[2]) &&
			    play_number(&c, &g->v[3]) && play_number(&c, &g->v[4]);
		} else if (g->kind == 't') {
			ok = play_number(&c, &g->v[0]) && play_number(&c, &g->v[1]);
			g->v[2] = g->v[0];
			g->v[3] = g->v[1];
			g->v[4] = 60;
		} else if (g->kind == 'w') {
			ok = play_number(&c, &g->v[4]);
		} else if (g->kind == 'p') {
			ok = true;
		}
		if (!ok || g->v[0] >= (int)TP_W || g->v[2] >= (int)TP_W || g->v[1] >= (int)TP_H || g->v[3] >= (int)TP_H || g->v[4] > 60000 ||
		    (g->kind == 's' && g->v[4] < 20)) {
			return EINVAL;
		}
		total += (unsigned)g->v[4];
		n++;
	}
	if (n == 0 || total > 170000) {
		return EINVAL;
	}
	play_count = n;
	return 0;
}

static int
sysctl_sweet_touch_play SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int err = 0;
	lck_mtx_lock(&play_lock);
	if (req->newptr != USER_ADDR_NULL) {
		if (req->newlen == 0 || req->newlen >= PLAY_TEXT) {
			err = EINVAL;
			goto out;
		}
		char *t = kalloc_data(PLAY_TEXT, Z_WAITOK | Z_ZERO);
		if (t == NULL) {
			err = ENOMEM;
			goto out;
		}
		err = SYSCTL_IN(req, t, req->newlen);
		if (err == 0 && strncmp(t, "stop", 4) == 0) {
			play_stop = 1;
		} else if (err == 0 && play_state == 1) {
			err = EBUSY;
		} else if (err == 0 && play_over() && play_stop == 0 && t[0] != 'p') {
			err = EAGAIN;           /* a finger is on the glass or the display is off */
		} else if (err == 0) {
			if (play_flips == NULL) {
				play_flips = kalloc_data(PLAY_FLIPS * sizeof(uint32_t), Z_WAITOK | Z_ZERO);
			}
			play_done = play_count = 0;
			err = play_flips == NULL ? ENOMEM : play_parse(t);
			if (err == 0) {
				thread_t thread;
				play_stop = 0;
				play_nflips = 0;
				play_state = 1;
				if (kernel_thread_start(play_thread, NULL, &thread) == KERN_SUCCESS) {
					thread_deallocate(thread);
				} else {
					play_state = 3;
					err = ENOMEM;
				}
			}
		}
		kfree_data(t, PLAY_TEXT);
		goto out;
	}
	const uint32_t flips = play_nflips;
	const size_t cap = 256 + (size_t)play_count * 64 + (size_t)flips * 12;
	char *b = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (b == NULL) {
		err = ENOMEM;
		goto out;
	}
	static const char *const what[] = { "nothing", "playing", "done", "stopped" };
	size_t n = (size_t)snprintf(b, cap, "play %s %u %u\n", what[play_state & 3], play_done, play_count);
	for (unsigned i = 0; i < play_done && i < play_count && n < cap - 100; i++) {
		const struct play_step *g = &play_steps[i];
		if (g->kind != 'w' && g->kind != 'p') {
			n += (size_t)snprintf(b + n, cap - n, "g %u %c %d %d %d %d %d\n", (uint32_t)play_us(g->at), g->kind, g->v[0], g->v[1],
			    g->v[2], g->v[3], g->v[4]);
		}
	}
	n += (size_t)snprintf(b + n, cap - n, "f");
	for (uint32_t i = 0; i < flips && n < cap - 20; i++) {
		n += (size_t)snprintf(b + n, cap - n, " %u", play_flips[i]);
	}
	err = SYSCTL_OUT(req, b, strlen(b) + 1);
	kfree_data(b, cap);
out:
	lck_mtx_unlock(&play_lock);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_touch_play, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_touch_play, "A",
    "play swipes and taps for a measurement (relish112; bsd/dev/sweet_touch.c)");
#endif /* ARM64_BOARD_CONFIG_SWEET */

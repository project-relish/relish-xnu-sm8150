/*
 * GUACAMOLE (OnePlus 7 Pro, SM8150) vibration motor: an Awinic AW8697 LRA driver at I2C 0x5a on QUP wrapper 0
 * SE7 (DT qupv3_se7_i2c, i2c@89c000). Patch 0248. Facts (research/haptics/README.md, live Android FDT, OnePlus's
 * GPL aw8697.c): SDA/SCL GPIO98/99 function qup7 (mux 1, 2 mA, no bias, TLMM south), reset-gpio TLMM 116 (south,
 * low = reset), irq-gpio TLMM 24 (east, input; unused: polled). Clocks: GCC vote 0x5200c bits 6 (m_ahb), 7 (s_ahb,
 * HW gated), 17 (SE7); SE7 RCG 0x17998 (DFS), branches 0x17004 / 0x17008 / 0x17994. Chip ID (reg 0) 0x97.
 *
 * Boot-arg sweethaptic: 0 off; 1 probe: clocks, SE, reset pulse, ID, register dump, nothing else written
 * to the chip; 2 also configures it as Android left it (dtb/haptics/aw8697-registers-android.txt), loads the RAM
 * waveforms from ADT /sweet-haptic "ram" (aw8697_haptic_168.bin: f0 168.9 Hz) and plays one click.
 * sysctl kern.sweet_haptic (write, mode 2 only): N in 1..127 plays RAM waveform N once; -M buzzes for M ms (the
 * long waveform 10 looped, as OnePlus's "activate"); 0 stops. Reads back the chip ID (0 = not ready).
 *
 * The I2C engine code is sweet_touch.c's (same GENI FIFO protocol), on its own SE and state.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/uio.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern kern_return_t thread_terminate(thread_t);
void sweet_haptic_init(void);

#define HAP_SE_PA        0x0089c000u /* QUP wrapper 0, SE7 */
#define HAP_GCC_PA       0x00100000u
#define HAP_SOUTH_PA     0x03d00000u
#define HAP_EAST_PA      0x03500000u
#define HAP_GCC_VOTE     0x5200cu
#define HAP_GCC_MASK     ((1u << 6) | (1u << 7) | (1u << 17))
#define HAP_RCG          0x17998u
#define HAP_GPIO_CFG(n)  ((uint32_t)(n) * 0x1000u)
#define HAP_GPIO_IO(n)   (HAP_GPIO_CFG(n) + 4u)
#define HAP_ADDR         0x5au
#define HAP_SDA          98u
#define HAP_SCL          99u
#define HAP_RST          116u        /* south */
#define HAP_IRQ          24u         /* east */
#define HAP_ID           0x97u

/* AW8697 registers (aw8697_reg.h) */
#define R_ID        0x00
#define R_SYSINT    0x02
#define R_SYSINTM   0x03
#define R_SYSCTRL   0x04
#define R_GO        0x05
#define R_WAVSEQ1   0x07
#define R_WAVSEQ2   0x08
#define R_WAVLOOP1  0x0f
#define R_MAINLOOP  0x13
#define R_BASEH     0x21
#define R_BASEL     0x22
#define R_FIFO_AEH  0x23
#define R_FIFO_AEL  0x24
#define R_FIFO_AFH  0x25
#define R_FIFO_AFL  0x26
#define R_RAMADDRH  0x40
#define R_RAMADDRL  0x41
#define R_RAMDATA   0x42
#define R_GLBSTATE  0x46
#define R_DATDBG    0x39
#define SYS_RAMINIT    (1u << 5)
#define SYS_MODE_MASK  (3u << 2)     /* play mode: 0 RAM, 1 RTP, 2 CONT */
#define SYS_BOOST      (1u << 1)
#define SYS_STANDBY    (1u << 0)
#define INTM_UVLO_OFF  (1u << 5)

/* GENI SE registers (as sweet_touch.c) */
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
#define SE_ERRORS       (0x3eu | (1u << 9) | (1u << 10) | (1u << 12) | (1u << 13) | (3u << 24) | (3u << 28))
#define SE_EVENTS       (SE_DONE | SE_ERRORS | SE_RX_WM_IRQ | SE_RX_LAST | SE_TX_WM_IRQ)
#define SE_PACK0        0x0007f8feu
#define SE_PACK1        0x000ffefeu

static struct {
	vm_offset_t gcc, south, east, se;
	unsigned clk_sel, mode;
	bool dead, ready;
	bool fresh;             /* 0252: set up by a play-time (re)configure since boot */
	unsigned idle_s;        /* 0252: boot-arg sweethapticidle: set up again before a play after this many idle s */
	uint64_t last;          /* 0252: mach_absolute_time of the last play */
	unsigned sent, got;
	uint32_t irq_last;
	lck_grp_t *grp;
	lck_mtx_t *lock;
} hp;
static int hap_sleep_chan;
static volatile unsigned hi_taps, hi_loops, hi_capped, hi_wedged;
static volatile uint32_t hi_last_peak, hi_last_wave;
static int hap_configure_locked(bool full, bool click);

static uint32_t
hap_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
hap_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = val;
	__asm__ volatile("dsb osh" ::: "memory");
}

static void
hap_wait(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(&hap_sleep_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static bool
hap_wait_clear(vm_offset_t base, uint32_t off, uint32_t mask)
{
	for (unsigned i = 0; i < 5000; ++i) {
		if (!(hap_rd(base, off) & mask)) {
			return true;
		}
		delay(1);
	}
	return false;
}

/* TLMM: mux, pull (0 none, 1 down, 3 up), drive code (0 = 2 mA), output, level */
static void
hap_gpio(vm_offset_t tile, unsigned pin, unsigned mux, unsigned pull, unsigned drive, bool out, bool high)
{
	uint32_t off = HAP_GPIO_CFG(pin);
	if (out) {
		hap_wr(tile, HAP_GPIO_IO(pin), (hap_rd(tile, HAP_GPIO_IO(pin)) & ~2u) | (high ? 2u : 0u));
	}
	uint32_t cfg = hap_rd(tile, off) & ~0x3ffu;
	cfg |= (mux << 2) | pull | (drive << 6) | (out ? 0x200u : 0u);
	hap_wr(tile, off, cfg);
}

static bool
hap_clocks(void)
{
	hap_wr(hp.gcc, HAP_GCC_VOTE, hap_rd(hp.gcc, HAP_GCC_VOTE) | HAP_GCC_MASK);
	uint32_t dfs = hap_rd(hp.gcc, HAP_RCG + 0x14u), cfg = hap_rd(hp.gcc, HAP_RCG + 4u);
	printf("SWEET HAPTIC: gcc vote=%#x rcg=%#x cfg=%#x dfs=%#x\n", hap_rd(hp.gcc, HAP_GCC_VOTE),
	    hap_rd(hp.gcc, HAP_RCG), cfg, dfs);
	hp.clk_sel = 0;
	if (dfs & 1u) {
		int level = -1;
		for (unsigned l = 0; l < 8; ++l) {
			uint32_t lc = hap_rd(hp.gcc, HAP_RCG + 0x1cu + 4u * l);
			if (level < 0 && (lc & 0x371fu) == 1u) {
				level = (int)l;
			}
		}
		if (level < 0) {
			printf("SWEET HAPTIC: no XO/1 DFS level\n");
			return false;
		}
		hp.clk_sel = (unsigned)level;
	} else {
		cfg = (cfg & ~(0x371fu | (1u << 20))) | 1u;
		hap_wr(hp.gcc, HAP_RCG + 4u, cfg);
		hap_wr(hp.gcc, HAP_RCG, hap_rd(hp.gcc, HAP_RCG) | 1u);
		if (!hap_wait_clear(hp.gcc, HAP_RCG, 1u)) {
			printf("SWEET HAPTIC: RCG update timeout\n");
			return false;
		}
	}
	const uint32_t branches[] = {0x17004, 0x17008, 0x17994};
	for (unsigned i = 0; i < 3; ++i) {
		if (hap_wait_clear(hp.gcc, branches[i], 1u << 31)) {
			continue;
		}
		uint32_t v = hap_rd(hp.gcc, branches[i]);
		if (branches[i] == 0x17008u && (v & 2u)) {
			continue;               /* S_AHB in HW clock gating: not polled (Linux) */
		}
		printf("SWEET HAPTIC: GCC branch %#x halted (%#x)\n", branches[i], v);
		return false;
	}
	return true;
}

static void
hap_abort(void)
{
	hap_wr(hp.se, SE_CTRL, 2);
	bool done = false;
	for (unsigned i = 0; i < 5000; ++i) {
		if (hap_rd(hp.se, SE_IRQ) & (1u << 5)) {
			done = true;
			break;
		}
		delay(1);
	}
	if (!done || !hap_wait_clear(hp.se, SE_STATUS, 1u)) {
		hp.dead = true;
		printf("SWEET HAPTIC: abort failed; stopping\n");
	}
	for (unsigned i = 0; i < 64 && (hap_rd(hp.se, SE_RX_COUNT) & 0x1ffffffu); ++i) {
		(void)hap_rd(hp.se, SE_RX);
	}
	hap_wr(hp.se, SE_IRQ_CLR, 0xffffffffu);
}

/* one FIFO message: TX at most 3 bytes or RX at most 64 */
static int
hap_msg(const uint8_t *tx, unsigned nt, uint8_t *rx, unsigned nr, bool stretch)
{
	if (hp.dead || nt > 3 || nr > 64 || (nt && nr) || (!nt && !nr)) {
		return EIO;
	}
	hp.sent = hp.got = 0;
	if (!hap_wait_clear(hp.se, SE_STATUS, 1u)) {
		hp.dead = true;
		return EBUSY;
	}
	hap_wr(hp.se, SE_IRQ_CLR, 0xffffffffu);
	hap_wr(hp.se, SE_TX_WM, nt ? 1u : 0u);
	hap_wr(hp.se, nr ? SE_RX_LEN : SE_TX_LEN, nr ? nr : nt);
	hap_wr(hp.se, SE_CMD, ((nr ? 2u : 1u) << 27) | ((uint32_t)HAP_ADDR << 9) | (stretch ? 4u : 0u));
	int err = ETIMEDOUT;
	for (unsigned i = 0; i < 20000; ++i) {
		uint32_t irq = hp.irq_last = hap_rd(hp.se, SE_IRQ);
		if (irq & SE_ERRORS) {
			err = (irq & SE_NACK) ? ENXIO : EIO;
			for (unsigned j = 0; j < 5000 && !(irq & SE_DONE); ++j) {
				delay(1);
				irq = hap_rd(hp.se, SE_IRQ);
			}
			if ((irq & SE_DONE) && !(hap_rd(hp.se, SE_STATUS) & 1u) &&
			    !(hap_rd(hp.se, SE_TX_COUNT) & 0xfffffffu) && !(hap_rd(hp.se, SE_RX_COUNT) & 0x1ffffffu)) {
				hap_wr(hp.se, SE_IRQ_CLR, irq);
				return err;
			}
			break;
		}
		if (nt && !hp.sent && (irq & SE_TX_WM_IRQ)) {
			uint32_t word = 0;
			for (unsigned j = 0; j < nt; ++j) {
				word |= (uint32_t)tx[j] << (8u * j);
			}
			hap_wr(hp.se, SE_TX, word);
			hp.sent = nt;
			hap_wr(hp.se, SE_TX_WM, 0);
		}
		uint32_t count = hap_rd(hp.se, SE_RX_COUNT) & 0x1ffffffu;
		if (count > 16 || (nr && count > (nr - hp.got + 3u) / 4u)) {
			err = EIO;
			break;
		}
		while (count--) {
			uint32_t word = hap_rd(hp.se, SE_RX);
			for (unsigned j = 0; j < 4 && hp.got < nr; ++j) {
				rx[hp.got++] = (uint8_t)(word >> (8u * j));
			}
		}
		if (irq & SE_DONE) {
			irq = hap_rd(hp.se, SE_IRQ);
			if (irq & SE_ERRORS) {
				continue;
			}
			hap_wr(hp.se, SE_IRQ_CLR, irq);
			if (hp.got == nr && hp.sent == nt) {
				return 0;
			}
			err = EIO;
			break;
		}
		hap_wr(hp.se, SE_IRQ_CLR, irq & (SE_RX_WM_IRQ | SE_RX_LAST | SE_TX_WM_IRQ));
		delay(1);
	}
	hap_abort();
	return err;
}

static int
hap_read(uint8_t reg, uint8_t *val)
{
	int err = hap_msg(&reg, 1, NULL, 0, true);
	return err ? err : hap_msg(NULL, 0, val, 1, false);
}

static int
hap_write(uint8_t reg, uint8_t val)
{
	uint8_t tx[2] = {reg, val};
	return hap_msg(tx, 2, NULL, 0, false);
}

/* reg = (reg & ~mask) | val */
static int
hap_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t v = 0;
	int err = hap_read(reg, &v);
	return err ? err : hap_write(reg, (uint8_t)((v & ~mask) | val));
}

static bool
hap_se_init(void)
{
	uint32_t fw = hap_rd(hp.se, SE_FW);
	uint32_t tx = hap_rd(hp.se, SE_HW_TX), rx = hap_rd(hp.se, SE_HW_RX);
	printf("SWEET HAPTIC: se fw=%#x proto=%u status=%#x tx=%#x rx=%#x\n", fw, (fw >> 8) & 0xffu,
	    hap_rd(hp.se, SE_STATUS), tx, rx);
	if (((fw >> 8) & 0xffu) != 3u || (hap_rd(hp.se, 0x64) & 1u) ||
	    ((tx >> 24) & 0x3fu) != 32u || ((rx >> 24) & 0x3fu) != 32u) {
		/* Linux's geni-i2c would load the SE's I2C firmware here; we cannot (yet): report and stop */
		printf("SWEET HAPTIC: SE7 has no I2C protocol firmware loaded by the boot chain (proto %u); stopping\n",
		    (fw >> 8) & 0xffu);
		return false;
	}
	if (hap_rd(hp.se, SE_STATUS) & 0x1001u) {
		printf("SWEET HAPTIC: SE7 busy; stopping\n");
		return false;
	}
	hap_wr(hp.se, 0xe18, 0);
	hap_wr(hp.se, 0xe1c, 0);
	hap_wr(hp.se, 0x644, 0);
	hap_wr(hp.se, SE_IRQ_CLR, 0xffffffffu);
	hap_wr(hp.se, 0x648, 0xffffffffu);
	hap_wr(hp.se, SE_DMA, 0);
	hap_wr(hp.se, 0x28, hap_rd(hp.se, 0x28) | 0x7fu);
	hap_wr(hp.se, 0xe30, hap_rd(hp.se, 0xe30) | 0x0fu);
	hap_wr(hp.se, 0x24, 0x7f);
	hap_wr(hp.se, 0x20, 1);
	hap_wr(hp.se, SE_CLK_SEL, hp.clk_sel);
	hap_wr(hp.se, SE_MCLK, (2u << 4) | 1u);             /* 400 kHz from 19.2 MHz (as touch) */
	hap_wr(hp.se, SE_SCL, (5u << 20) | (12u << 10) | 24u);
	hap_wr(hp.se, 0x254, 0);
	hap_wr(hp.se, 0x260, SE_PACK0);
	hap_wr(hp.se, 0x264, SE_PACK1);
	hap_wr(hp.se, 0x284, SE_PACK0);
	hap_wr(hp.se, 0x288, SE_PACK1);
	hap_wr(hp.se, SE_TX_WM, 0);
	hap_wr(hp.se, 0x810, 0);
	hap_wr(hp.se, 0x814, ((rx >> 16) & 0x3fu) - 1u);
	hap_wr(hp.se, SE_IRQ_EN, SE_EVENTS);
	return hap_rd(hp.se, 0x260) == SE_PACK0 && hap_rd(hp.se, 0x284) == SE_PACK0 &&
	       !(hap_rd(hp.se, SE_TX_COUNT) & 0xfffffffu) && !(hap_rd(hp.se, SE_RX_COUNT) & 0x1ffffffu);
}

static void
hap_dump(void)
{
	for (unsigned r = 0; r < 0x80; r += 16) {
		uint8_t v[16];
		memset(v, 0xee, sizeof(v));
		for (unsigned i = 0; i < 16; ++i) {
			(void)hap_read((uint8_t)(r + i), &v[i]);
		}
		printf("SWEET HAPTIC: reg %02x: %02x %02x %02x %02x %02x %02x %02x %02x  %02x %02x %02x %02x %02x %02x %02x %02x\n",
		    r, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15]);
	}
}

/*
 * Configuration as OnePlus's driver left it on Android (dtb/haptics/aw8697-registers-android.txt, idle):
 * the writable configuration registers only; not ID/status/interrupts (00-03 except SYSINTM), SYSCTRL/GO/RTP
 * (04-06, set per play), the RAM base / FIFO thresholds (21-26, set by the RAM load), RAM address/data (40-42),
 * GLB_STATE (46), the detection results (60-6b) and the undocumented 70-7f.
 */
static const uint8_t hap_cfg[][2] = {
	{0x03, 0xb9},
	{0x07, 0x0a}, {0x08, 0x00}, {0x09, 0x00}, {0x0a, 0x00}, {0x0b, 0x00}, {0x0c, 0x00}, {0x0d, 0x00},
	{0x0e, 0x00}, {0x0f, 0xf0}, {0x10, 0x00}, {0x11, 0x00}, {0x12, 0x00}, {0x13, 0x00},
	{0x14, 0x01}, {0x15, 0x01}, {0x16, 0x01}, {0x17, 0x02}, {0x18, 0x02}, {0x19, 0x02}, {0x1a, 0x1b},
	{0x1b, 0x2a}, {0x1c, 0x40},
	{0x20, 0xa4},
	{0x27, 0x3f}, {0x28, 0x05}, {0x29, 0x00}, {0x2a, 0x00}, {0x2b, 0xe0}, {0x2c, 0x00}, {0x2d, 0x20},
	{0x2e, 0xc1}, {0x2f, 0x20}, {0x31, 0x30}, {0x32, 0xeb}, {0x33, 0xd4}, {0x34, 0x07}, {0x35, 0x1f},
	{0x36, 0x29}, {0x37, 0x18}, {0x38, 0x00}, {0x39, 0x29}, {0x3a, 0x7e}, {0x3b, 0x00}, {0x3c, 0x04},
	{0x3d, 0x00}, {0x3e, 0x3f}, {0x3f, 0x12},
	{0x47, 0x01}, {0x48, 0x99}, {0x49, 0x08}, {0x4a, 0xd6}, {0x4b, 0x00}, {0x4c, 0x5d}, {0x4d, 0x12},
	{0x5b, 0x00}, {0x5d, 0x68}, {0x5e, 0x2c}, {0x5f, 0x60},
	{0x6d, 0x7f}, {0x6f, 0x87},
};

static int
hap_standby(void)
{
	int err = hap_bits(R_SYSINTM, INTM_UVLO_OFF, INTM_UVLO_OFF);
	return err ? err : hap_bits(R_SYSCTRL, SYS_STANDBY, SYS_STANDBY);
}

static int
hap_stop(void)
{
	int err = hap_bits(R_GO, 1, 0);
	bool idle = false;
	for (unsigned i = 0; !err && i < 60; ++i) {
		uint8_t st = 0;
		err = hap_read(R_GLBSTATE, &st);
		if (err) {
			break;
		}
		if ((st & 0x0f) == 0) {
			idle = true;
			break;
		}
		hap_wait(2);
	}
	if (err) {
		return err;
	}
	if (!idle) {
		uint8_t go = 0, ctrl = 0, state = 0;
		(void)hap_read(R_GO, &go);
		(void)hap_read(R_SYSCTRL, &ctrl);
		(void)hap_read(R_GLBSTATE, &state);
		++hi_wedged;
		printf("SWEET HAPTIC: wedged (GO %u SYSCTRL %#x GLB %#x), set up again\n", go & 1, ctrl, state);
		err = hap_configure_locked(true, false);
		return err ? err : ETIMEDOUT;
	}
	return hap_standby();
}

/* aw8697_haptic_play_mode(RAM) without auto boost, then the sequence and GO */
static int
hap_play_gain(uint8_t wave, uint8_t loops, uint8_t gain)
{
	uint8_t junk = 0;
	int err = hap_stop();
	err = err ? err : hap_bits(R_SYSCTRL, SYS_MODE_MASK | SYS_BOOST, 0);        /* RAM mode, boost bypass */
	err = err ? err : hap_bits(R_SYSCTRL, SYS_STANDBY, 0);                       /* active */
	err = err ? err : hap_read(R_SYSINT, &junk);                                 /* clear interrupts */
	err = err ? err : hap_bits(R_SYSINTM, INTM_UVLO_OFF, 0);
	err = err ? err : hap_bits(R_SYSCTRL, SYS_BOOST, SYS_BOOST);
	if (!err) {
		hap_wait(2);
	}
	err = err ? err : hap_write(R_WAVSEQ1, wave);
	err = err ? err : hap_write(R_WAVSEQ2, 0);
	err = err ? err : hap_bits(R_WAVLOOP1, 0xf0, (uint8_t)(loops << 4));
	err = err ? err : hap_write(R_MAINLOOP, 0);
	err = err ? err : (gain ? hap_write(R_DATDBG, gain) : 0);
	err = err ? err : hap_bits(R_GO, 1, 1);
	return err;
}

static int
hap_play(uint8_t wave, uint8_t loops)
{
	return hap_play_gain(wave, loops, 0);
}

/*
 * 0251: what the chip did with a play, 5 and 25 ms after GO: SYSST (01) / SYSINT (02), bits (aw8697_reg.h)
 * 7 BSTERR boost error, 6 OV, 5 UVL under-voltage, 4 FF_AE, 3 FF_AF, 2 OCD over-current, 1 OT over-temperature,
 * 0 DONE; GLB_STATE (46, low nibble 0 = standby / idle) and SYSCTRL (04). A play that never leaves state 0, or
 * that sets BSTERR / UVL / OCD / OT, is what a silent motor looks like.
 */
static void
hap_report(const char *what)
{
	uint8_t s1 = 0, i1 = 0, g1 = 0, c1 = 0, g2 = 0, i2 = 0;
	hap_wait(5);
	(void)hap_read(0x01, &s1);
	(void)hap_read(R_SYSINT, &i1);
	(void)hap_read(R_GLBSTATE, &g1);
	(void)hap_read(R_SYSCTRL, &c1);
	hap_wait(20);
	(void)hap_read(R_GLBSTATE, &g2);
	(void)hap_read(R_SYSINT, &i2);
	printf("SWEET HAPTIC: %s: +5ms sysst %#x sysint %#x glb %#x sysctrl %#x, +25ms glb %#x sysint %#x\n", what, s1, i1, g1,
	    c1, g2, i2);
}

static int
hap_ram_load(void)
{
	DTEntry node;
	const void *prop;
	unsigned int sz;
	if (SecureDTLookupEntry(NULL, "/sweet-haptic", &node) != kSuccess ||
	    SecureDTGetProperty(node, "ram", &prop, &sz) != kSuccess || sz < 8) {
		printf("SWEET HAPTIC: no ADT /sweet-haptic ram (mkadt: dtb/haptics/aw8697_haptic_168.bin)\n");
		return ENOENT;
	}
	const uint8_t *b = prop;
	unsigned sum = 0;
	for (unsigned i = 2; i < sz; ++i) {
		sum += b[i];
	}
	if ((sum & 0xffffu) != (((unsigned)b[0] << 8) | b[1])) {
		printf("SWEET HAPTIC: RAM image checksum mismatch\n");
		return EINVAL;
	}
	unsigned base = ((unsigned)b[2] << 8) | b[3];
	int err = hap_bits(R_SYSCTRL, SYS_RAMINIT, SYS_RAMINIT);
	err = err ? err : hap_write(R_BASEH, b[2]);
	err = err ? err : hap_write(R_BASEL, b[3]);
	err = err ? err : hap_write(R_FIFO_AEH, (uint8_t)((base >> 1) >> 8));
	err = err ? err : hap_write(R_FIFO_AEL, (uint8_t)((base >> 1) & 0xff));
	err = err ? err : hap_write(R_FIFO_AFH, (uint8_t)((base - (base >> 2)) >> 8));
	err = err ? err : hap_write(R_FIFO_AFL, (uint8_t)((base - (base >> 2)) & 0xff));
	err = err ? err : hap_write(R_RAMADDRH, b[2]);
	err = err ? err : hap_write(R_RAMADDRL, b[3]);
	for (unsigned i = 4; !err && i < sz; ++i) {
		err = hap_write(R_RAMDATA, b[i]);
	}
	int err2 = hap_bits(R_SYSCTRL, SYS_RAMINIT, 0);
	printf("SWEET HAPTIC: RAM: %u bytes at base %#x: %s\n", sz - 4, base, (err || err2) ? "FAILED" : "loaded");
	return err ? err : err2;
}

/*
 * 0251: reset + identify + (configure: soft reset, hap_cfg, RAM) + one click, then the register dump; at boot
 * (hap_thread, 50 s) and on demand (sysctl kern.sweet_haptic = 200, `haptic init`), so a cold-booted chip can be
 * inspected and set up again without catching the boot log. Called without hp.lock held. 0 = configured.
 */
static int
hap_configure(bool full, bool click)
{
	lck_mtx_lock(hp.lock);                                   /* 0252: the reset pulse too (vibrator thread vs sysctl) */
	int err = hap_configure_locked(full, click);
	lck_mtx_unlock(hp.lock);
	if (!err) {
		hp.fresh = true;
	}
	return err;
}

static int
hap_configure_locked(bool full, bool click)
{
	hap_gpio(hp.south, HAP_SDA, 1, 0, 0, false, false);      /* qup7, 2 mA, no bias */
	hap_gpio(hp.south, HAP_SCL, 1, 0, 0, false, false);
	hap_gpio(hp.east, HAP_IRQ, 0, 0, 0, false, false);       /* input */
	hap_gpio(hp.south, HAP_RST, 0, 0, 0, true, false);       /* reset: low 1 ms, high (aw8697_hw_reset) */
	hap_wait(2);
	hap_gpio(hp.south, HAP_RST, 0, 0, 0, true, true);
	hap_wait(3);
	uint8_t id = 0;
	int err = hap_read(R_ID, &id);
	printf("SWEET HAPTIC: AW8697 at %#x: id %#x (want %#x) err %d irq %#x\n", HAP_ADDR, id, HAP_ID, err, hp.irq_last);
	if (err || id != HAP_ID) {
		return err ? err : ENODEV;
	}
	hap_dump();
	if (!full) {
		printf("SWEET HAPTIC: probe only (mode 2 configures and plays)\n");
		return ENODEV;
	}
	err = hap_write(R_ID, 0xaa);                              /* soft reset (aw8697_haptic_softreset) */
	hap_wait(2);
	err = err ? err : hap_standby();
	for (unsigned i = 0; !err && i < sizeof(hap_cfg) / sizeof(hap_cfg[0]); ++i) {
		err = hap_write(hap_cfg[i][0], hap_cfg[i][1]);
	}
	err = err ? err : hap_ram_load();
	if (!err && click) {
		err = hap_play(1, 0);                             /* one short click as the sign */
		hap_report("click");
		hap_wait(60);
		(void)hap_stop();
	}
	printf("SWEET HAPTIC: configured %s (sysctl kern.sweet_haptic: N plays waveform N, -ms buzzes, 0 stops, 200 init)\n",
	    err ? "with ERRORS" : "OK");
	if (!err && click) {
		hap_dump();
	}
	return err;
}

/*
 * 0252: the chip set up at boot (50 s) is silent until `haptic init` sets it up again: plays run (GLB_STATE 7,
 * DONE, no faults) but the motor does not move. Not yet understood (haptic dump, 0251, before/after will say).
 * So the first play after boot sets the chip up again (hp.fresh), and with boot-arg sweethapticidle=S any play
 * after S idle seconds does too (default 0: off). ~0.7 s, mostly the RAM load. Called without hp.lock.
 */
static void
hap_ensure(const char *who)
{
	if (!hp.ready || hp.mode < 2) {
		return;
	}
	bool need = !hp.fresh;
	uint64_t now = mach_absolute_time();
	if (!need && hp.idle_s != 0 && hp.last != 0) {
		uint64_t idle_ns = 0;
		absolutetime_to_nanoseconds(now - hp.last, &idle_ns);
		need = idle_ns / NSEC_PER_SEC >= hp.idle_s;
	}
	if (need) {
		printf("SWEET HAPTIC: setting the chip up again before a play (%s, %s)\n", who, hp.fresh ? "idle" : "first since boot");
		if (hap_configure(true, false) != 0) {
			printf("SWEET HAPTIC: set-up FAILED\n");
		}
	}
	hp.last = mach_absolute_time();
}

/*
 * 0255: the motor for iOS's haptics as waveforms. The audio plug-in HakiosAudio.driver (userland/audio, from
 * ios-apollo / hakios-apollo) gives mediaserverd an "Actuator" device, the Taptic Engine of an iPhone X; iOS (VibeSynth,
 * Core Haptics, UIKit level 2, system sounds) plays its haptics on it as 48 kHz int16 mono, and the plug-in writes them
 * to /dev/apollo-haptic or /dev/hakios-haptic. Made here as /dev/hakios-haptic (0666). The service is ios-apollo's
 * (xnu 0146 sweet_haptic.c's serve(), from hakios-apollo's hakios.apollo_haptic.c, APSL 2.0) for the same AW8697,
 * on this driver's functions and OnePlus's RAM waveforms (research/haptics/README.md):
 *   a waveform of iOS's after a pause is a tap, once its first SETTLE_US say how strong: waveform 20 (heavy) from
 *   two thirds of full scale, 5 from a third, else 2; one that goes on past TAP_US, the looped buzz (waveform 10)
 *   until iOS stops, at most HAPTIC_MAX_MS; the gain (DATDBG) follows its strength. At most HAPTIC_MAX_MS of driving
 *   in any DUTY_WINDOW_MS, then a rest as long. iOS plays on the Actuator only with MobileGestalt
 *   DeviceSupportsClosedLoopHaptics true (ADT /product/haptics, tools/mkadt.py --guacamole).
 * Boot-arg sweethapticios=0 leaves /dev/hakios-haptic out.
 */
#define HI_ACTIVE_US            30000
#define HI_SILENT_BELOW         256
#define HI_TAP_US               60000
#define HI_SETTLE_US            8000
#define HI_FOLLOW_US            20000
#define HI_MAX_MS               1000
#define HI_WINDOW_MS            2000
#define HI_SLOT_MS              100
#define HI_SLOTS                (HI_WINDOW_MS / HI_SLOT_MS + 1)
#define HI_GAIN_TOP             0x80    /* Android's strongest (aw8697_haptic_effect_strength) */
static volatile uint64_t hi_heard_us, hi_quiet_us, hi_onset_us;
static int hi_idle_chan;
extern kern_return_t clear_wait(thread_t, wait_result_t);

/* relish84: nothing plays: until iOS starts to (hi_write), looking once a second, instead of every 4 ms */
static void
hi_idle_wait(uint64_t heard)
{
	uint64_t deadline;
	clock_interval_to_deadline(1000, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline((event_t)&hi_idle_chan, THREAD_UNINT, deadline);
	if (hi_heard_us != heard) {             /* it began just now */
		(void)clear_wait(current_thread(), THREAD_AWAKENED);
	}
	thread_block(THREAD_CONTINUE_NULL);
}
static volatile uint32_t hi_peak;
static uint64_t hi_last_log_us;

static uint64_t
hi_now_us(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

static int
hi_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;
	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;
		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		for (unsigned i = 0; i < bytes / 2; i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];
			peak = v > peak ? v : peak;
		}
		uint64_t now = hi_now_us();
		if (peak > HI_SILENT_BELOW) {
			const bool first = hi_heard_us == 0 || hi_quiet_us > hi_heard_us || now - hi_heard_us >= HI_ACTIVE_US;
			if (first) {
				hi_onset_us = now;
				hi_peak = 0;
			}
			hi_heard_us = now;
			if (peak > hi_peak) {
				hi_peak = peak;
			}
			if (first) {
				thread_wakeup((event_t)&hi_idle_chan);
			}
		} else {
			hi_quiet_us = now;
		}
	}
	return error;
}

static int
hi_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static const struct cdevsw hi_cdevsw = {
	.d_open = hi_open, .d_close = hi_open, .d_read = eno_rdwrt, .d_write = hi_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static uint8_t
hi_gain(uint32_t peak)
{
	uint32_t top = HI_GAIN_TOP, low = top / 4, third = 32767 / 3;
	return (uint8_t)(peak >= third ? top : low + (top - low) * peak / third);
}

/* hp.lock held */
static int
hi_start(uint8_t wave, bool forever, uint8_t gain)
{
	return hap_play_gain(wave, forever ? 15 : 0, gain);
}

static void
hi_thread(__unused void *arg, __unused wait_result_t result)
{
	enum { IDLE, TAP, LOOP, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, tap_onset = 0, followed = 0, oneshot_at = 0, health_at = 0;
	uint8_t playing_gain = 0;
	uint32_t driven[HI_SLOTS] = { 0 };
	uint64_t duty_slot = hi_now_us() / (HI_SLOT_MS * 1000), duty_last = hi_now_us();
	int major = cdevsw_add(-1, &hi_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		printf("SWEET HAPTIC: /dev/hakios-haptic cannot be made\n");
		thread_terminate(current_thread());
		return;
	}
	printf("SWEET HAPTIC: /dev/hakios-haptic: the motor plays iOS's Actuator (HakiosAudio.driver)\n");
	for (;;) {
		uint64_t now = hi_now_us(), slot = now / (HI_SLOT_MS * 1000), window = 0;
		const uint64_t heard = hi_heard_us;
		bool active = heard != 0 && (now <= heard || now - heard < HI_ACTIVE_US);
		uint32_t peak = hi_peak;
		uint8_t gain = hi_gain(peak);
		int err = 0;

		for (uint64_t s = duty_slot + 1; s <= slot && s <= duty_slot + HI_SLOTS; s++) {
			driven[s % HI_SLOTS] = 0;
		}
		duty_slot = slot;
		if (state == TAP || state == LOOP) {
			uint64_t spent = now - duty_last;
			driven[slot % HI_SLOTS] += spent > HI_WINDOW_MS * 1000ull ? HI_WINDOW_MS * 1000u : (uint32_t)spent;
		}
		duty_last = now;
		for (unsigned i = 0; i < HI_SLOTS; i++) {
			window += driven[i];
		}
		if ((state == TAP || state == LOOP) && window >= HI_MAX_MS * 1000ull) {
			lck_mtx_lock(hp.lock);
			(void)hap_stop();
			lck_mtx_unlock(hp.lock);
			++hi_capped;
			rest_until = now + HI_MAX_MS * 1000ull;
			state = REST;
			printf("SWEET HAPTIC: ios: %llu ms of driving in %u ms: stopped, rests %u ms\n", window / 1000, HI_WINDOW_MS,
			    HI_MAX_MS);
			hap_wait(4);
			continue;
		}
		switch (state) {
		case IDLE:
		case TAP:
			if (state == IDLE && oneshot_at && now - oneshot_at >= 300000 && now - health_at >= 250000) {
				uint8_t go = 0, glb = 0;
				health_at = now;
				lck_mtx_lock(hp.lock);
				(void)hap_read(R_GO, &go);
				(void)hap_read(R_GLBSTATE, &glb);
				if ((go & 1) && (glb & 0x0f) == 7) {
					uint8_t ctrl = 0;
					(void)hap_read(R_SYSCTRL, &ctrl);
					++hi_wedged;
					printf("SWEET HAPTIC: wedged (GO %u SYSCTRL %#x GLB %#x), set up again\n", go & 1, ctrl, glb);
					int rc = hap_configure_locked(true, false);
					hp.ready = rc == 0;
					hp.fresh = hp.ready;
				} else {
					oneshot_at = 0;
				}
				lck_mtx_unlock(hp.lock);
			}
			if (active && hi_onset_us != tap_onset && now - hi_onset_us >= HI_SETTLE_US) {
				uint64_t began = hi_onset_us;
				tap_onset = began;
				if (window >= HI_MAX_MS * 1000ull || !hp.ready) {
					break;
				}
				uint8_t wave = peak >= 32767u * 2 / 3 ? 20 : peak >= 32767u / 3 ? 5 : 2;
				hap_ensure("ios");
				lck_mtx_lock(hp.lock);
				err = hi_start(wave, false, gain ? gain : 1);
				lck_mtx_unlock(hp.lock);
				if (err) {
					break;
				}
				state = TAP;
				since = now;
				oneshot_at = now;
				health_at = now;
				++hi_taps;
				hi_last_peak = peak;
				hi_last_wave = wave;
				if (now - hi_last_log_us >= 1000000) {
					printf("SWEET HAPTIC: ios: tap %u: peak %u of 32768 -> waveform %u gain %#x\n", hi_taps, peak, wave,
					    gain);
					hi_last_log_us = now;
				}
				break;
			}
			if (state == IDLE) {
				break;
			}
			if (active && hi_quiet_us < tap_onset && now - since > HI_TAP_US) {
				lck_mtx_lock(hp.lock);
				err = hi_start(10, true, gain ? gain : 1);
				lck_mtx_unlock(hp.lock);
				if (!err) {
					state = LOOP;
					since = followed = now;
					oneshot_at = 0;
					playing_gain = gain ? gain : 1;
					hi_peak = 0;
					++hi_loops;
					hi_last_peak = peak;
					hi_last_wave = 10;
					if (now - hi_last_log_us >= 1000000) {
						printf("SWEET HAPTIC: ios: vibration %u: peak %u -> waveform 10 looped, gain %#x\n", hi_loops,
						    peak, playing_gain);
						hi_last_log_us = now;
					}
				}
			} else if (!active && now - since > HI_TAP_US) {
				lck_mtx_lock(hp.lock);
				(void)hap_stop();
				lck_mtx_unlock(hp.lock);
				state = IDLE;
			}
			break;
		case LOOP:
			if (active && now - followed >= HI_FOLLOW_US) {
				followed = now;
				hi_peak = 0;
				if (peak != 0 && (gain > playing_gain + 8 || gain + 8 < playing_gain)) {
					lck_mtx_lock(hp.lock);
					(void)hap_write(R_DATDBG, gain);
					lck_mtx_unlock(hp.lock);
					playing_gain = gain;
				}
			}
			if (!active || now - since > HI_MAX_MS * 1000ull) {
				bool cut = now - since > HI_MAX_MS * 1000ull;
				if (cut) {
					++hi_capped;
					rest_until = now + HI_MAX_MS * 1000ull;
				}
				lck_mtx_lock(hp.lock);
				(void)hap_stop();
				lck_mtx_unlock(hp.lock);
				oneshot_at = 0;
				state = rest_until > now ? REST : IDLE;
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		if (state == IDLE && !active && oneshot_at == 0) {
			hi_idle_wait(heard);
		} else {
			hap_wait(4);
		}
	}
}

static void
hi_start_service(void)
{
	uint32_t on = 1;
	thread_t t;
	(void)PE_parse_boot_argn("sweethapticios", &on, sizeof(on));
	if (on && kernel_thread_start(hi_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}

static void
hap_thread(void *arg, wait_result_t result)
{
	(void)arg;
	(void)result;
	unsigned delay_s = 4;	/* 2026-11-26: was 50 s; after touch and the GPU (2 s) */
	(void)PE_parse_boot_argn("sweethapticdelay", &delay_s, sizeof(delay_s));
	hap_wait(delay_s * 1000u);
	hp.gcc = ml_io_map(HAP_GCC_PA, 0x60000);
	hp.south = ml_io_map(HAP_SOUTH_PA, HAP_GPIO_CFG(HAP_RST + 1));
	hp.east = ml_io_map(HAP_EAST_PA, HAP_GPIO_CFG(HAP_IRQ + 1));
	hp.se = ml_io_map(HAP_SE_PA, 0x4000);
	if (!hp.gcc || !hp.south || !hp.east || !hp.se) {
		printf("SWEET HAPTIC: MMIO mapping failed\n");
		goto out;
	}
	printf("SWEET HAPTIC: TLMM before: sda %#x scl %#x rst %#x/%#x irq %#x/%#x\n",
	    hap_rd(hp.south, HAP_GPIO_CFG(HAP_SDA)), hap_rd(hp.south, HAP_GPIO_CFG(HAP_SCL)),
	    hap_rd(hp.south, HAP_GPIO_CFG(HAP_RST)), hap_rd(hp.south, HAP_GPIO_IO(HAP_RST)),
	    hap_rd(hp.east, HAP_GPIO_CFG(HAP_IRQ)), hap_rd(hp.east, HAP_GPIO_IO(HAP_IRQ)));
	if (!hap_clocks() || !hap_se_init()) {
		goto out;
	}
	if (hap_configure(hp.mode >= 2, true) == 0) {
		hp.ready = true;
		hp.fresh = false;                               /* 0252: set up again at the first play */
	}
	if (hp.ready) {
		hi_start_service();                             /* 0255: /dev/hakios-haptic */
	}
out:
	thread_terminate(current_thread());
}

/*
 * 0249: for iokit/Kernel/arm/SweetVibrator.cpp (the "vibrator" FigVibrator drives). 0 = done, else an errno;
 * ENODEV until the motor is configured (sweethaptic=2).
 */
int sweet_haptic_ready(void);
int sweet_haptic_wave(unsigned wave);
int sweet_haptic_buzz(int on);
unsigned sweet_haptic_stops(void);
/* 0250: `haptic stop` (sysctl 0) count: the vibrator's pattern player gives up when it changes */
static volatile unsigned hap_stops;

unsigned
sweet_haptic_stops(void)
{
	return hap_stops;
}

int
sweet_haptic_ready(void)
{
	return hp.ready;
}

int
sweet_haptic_wave(unsigned wave)
{
	if (!hp.ready || wave == 0 || wave > 127) {
		return ENODEV;
	}
	hap_ensure("vibrator");
	lck_mtx_lock(hp.lock);
	int err = hap_play((uint8_t)wave, 0);
	lck_mtx_unlock(hp.lock);
	return err;
}

#if XNU_TARGET_OS_OSX
/*
 * macOS (2026-11-22): a short click for the touchscreen trackpad (SweetHID.cpp), waveform `wave` at gain `gain`
 * (DATDBG), played from a thread call so the caller (the touch thread) never waits on the I2C. Clicks closer than
 * 40 ms together, or while one is still being started, are dropped.
 */
#include <kern/thread_call.h>
int sweet_haptic_tick(unsigned wave, unsigned gain);
static thread_call_t hap_tick_call;
static volatile uint32_t hap_tick_wave, hap_tick_gain, hap_tick_busy;
static uint64_t hap_tick_last;

static void
hap_tick_run(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	if (hp.ready) {
		hap_ensure("trackpad");
		lck_mtx_lock(hp.lock);
		(void)hap_play_gain((uint8_t)hap_tick_wave, 0, (uint8_t)hap_tick_gain);
		lck_mtx_unlock(hp.lock);
	}
	__atomic_store_n(&hap_tick_busy, 0, __ATOMIC_RELEASE);
}

int
sweet_haptic_tick(unsigned wave, unsigned gain)
{
	if (!hp.ready || wave == 0 || wave > 127 || gain == 0 || gain > 0x80) {
		return ENODEV;
	}
	uint64_t now = mach_absolute_time(), ns;
	absolutetime_to_nanoseconds(now - hap_tick_last, &ns);
	if (hap_tick_last != 0 && ns < 40 * NSEC_PER_MSEC) {
		return EBUSY;
	}
	if (__atomic_exchange_n(&hap_tick_busy, 1, __ATOMIC_ACQUIRE)) {
		return EBUSY;
	}
	if (hap_tick_call == NULL) {
		hap_tick_call = thread_call_allocate_with_options(hap_tick_run, NULL, THREAD_CALL_PRIORITY_USER, 0);
		if (hap_tick_call == NULL) {
			__atomic_store_n(&hap_tick_busy, 0, __ATOMIC_RELEASE);
			return ENOMEM;
		}
	}
	hap_tick_last = now;
	hap_tick_wave = wave;
	hap_tick_gain = gain;
	thread_call_enter(hap_tick_call);
	return 0;
}
#else
int sweet_haptic_tick(unsigned wave, unsigned gain);
int
sweet_haptic_tick(__unused unsigned wave, __unused unsigned gain)
{
	return ENODEV;
}
#endif

/* on: waveform 10 looped until buzz(0); off: stop whatever plays */
int
sweet_haptic_buzz(int on)
{
	if (!hp.ready) {
		return ENODEV;
	}
	if (on) {
		hap_ensure("vibrator");
	}
	lck_mtx_lock(hp.lock);
	int err = on ? hap_play(10, 15) : hap_stop();
	lck_mtx_unlock(hp.lock);
	return err;
}

static int
sysctl_sweet_haptic SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = hp.ready ? HAP_ID : 0;
	int err = sysctl_handle_int(oidp, &value, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (value == 201) {                                             /* 0251: `haptic dump`: nothing changed */
		if (hp.south == 0 || hp.gcc == 0 || hp.se == 0) {
			return ENODEV;
		}
		printf("SWEET HAPTIC: dump: gcc vote %#x (want bits %#x) rcg %#x branches %#x %#x %#x\n",
		    hap_rd(hp.gcc, HAP_GCC_VOTE), HAP_GCC_MASK, hap_rd(hp.gcc, HAP_RCG), hap_rd(hp.gcc, 0x17004),
		    hap_rd(hp.gcc, 0x17008), hap_rd(hp.gcc, 0x17994));
		printf("SWEET HAPTIC: dump: tlmm sda %#x scl %#x rst %#x/%#x irq %#x/%#x\n",
		    hap_rd(hp.south, HAP_GPIO_CFG(HAP_SDA)), hap_rd(hp.south, HAP_GPIO_CFG(HAP_SCL)),
		    hap_rd(hp.south, HAP_GPIO_CFG(HAP_RST)), hap_rd(hp.south, HAP_GPIO_IO(HAP_RST)),
		    hap_rd(hp.east, HAP_GPIO_CFG(HAP_IRQ)), hap_rd(hp.east, HAP_GPIO_IO(HAP_IRQ)));
		printf("SWEET HAPTIC: dump: se status %#x irq %#x fw %#x clk_sel %#x mclk %#x scl %#x dead %d ready %d\n",
		    hap_rd(hp.se, SE_STATUS), hap_rd(hp.se, SE_IRQ), hap_rd(hp.se, SE_FW), hap_rd(hp.se, SE_CLK_SEL),
		    hap_rd(hp.se, SE_MCLK), hap_rd(hp.se, SE_SCL), hp.dead, hp.ready);
		lck_mtx_lock(hp.lock);
		uint8_t id = 0;
		err = hap_read(R_ID, &id);
		printf("SWEET HAPTIC: dump: id %#x err %d irq %#x\n", id, err, hp.irq_last);
		if (!err) {
			hap_dump();
		}
		lck_mtx_unlock(hp.lock);
		return 0;
	}
	if (value == 200) {                                             /* 0251: `haptic init` */
		if (hp.mode < 2 || hp.south == 0) {
			return ENODEV;
		}
		hp.ready = false;
		err = hap_configure(true, true);
		hp.ready = err == 0;
		return err;
	}
	if ((value & ~0x1ffff) == 0x100000 && hp.south != 0) {      /* 0251: `haptic reg R [V]`: 0x100000 | w<<16 | R<<8 | V */
		uint8_t r = (uint8_t)(value >> 8), v = (uint8_t)value, now = 0;
		lck_mtx_lock(hp.lock);
		err = (value & 0x10000) ? hap_write(r, v) : 0;
		err = err ? err : hap_read(r, &now);
		lck_mtx_unlock(hp.lock);
		printf("SWEET HAPTIC: reg %#04x%s = %#04x (err %d)\n", r, (value & 0x10000) ? " written" : "", now, err);
		return err;
	}
	if (!hp.ready) {
		return ENODEV;
	}
	if (value > 127 || value < -10000) {
		return EINVAL;
	}
	if (value != 0) {
		hap_ensure("sysctl");                                   /* 0252 */
	}
	lck_mtx_lock(hp.lock);
	if (value == 0) {
		hap_stops++;                                            /* 0250: also ends SweetVibrator's pattern */
		err = hap_stop();
	} else if (value > 0) {
		err = hap_play((uint8_t)value, 0);
		hap_report("play");                                      /* 0251 */
	} else {
		err = hap_play(10, 15);                                  /* waveform 10, looped (OnePlus "activate") */
		hap_report("buzz");                                      /* 0251 */
		if (!err) {
			hap_wait((unsigned)-value);
			err = hap_stop();
		}
	}
	lck_mtx_unlock(hp.lock);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_haptic, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_haptic, "I", "AW8697 haptics: N plays RAM waveform N, -ms buzzes, 0 stops, 200 sets the chip up again, 201 dumps");

static int
sysctl_sweet_haptic_ios SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char status[128];
	snprintf(status, sizeof(status), "taps %u loops %u capped %u wedged %u last_peak %u last_wave %u",
	    hi_taps, hi_loops, hi_capped, hi_wedged, hi_last_peak, hi_last_wave);
	return sysctl_handle_string(oidp, status, sizeof(status), req);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_haptic_ios, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_haptic_ios, "A", "iOS AW8697 Actuator counters");

void
sweet_haptic_init(void)
{
	uint32_t mode = 2; /* Default to configured iOS haptics; no boot-arg needed. */
	(void)PE_parse_boot_argn("sweethaptic", &mode, sizeof(mode));
	if (mode == 0) {
		return;
	}
	hp.mode = mode;
	(void)PE_parse_boot_argn("sweethapticidle", &hp.idle_s, sizeof(hp.idle_s));
	hp.grp = lck_grp_alloc_init("sweet-haptic", LCK_GRP_ATTR_NULL);
	hp.lock = lck_mtx_alloc_init(hp.grp, LCK_ATTR_NULL);
	thread_t t;
	if (kernel_thread_start(hap_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}
#endif

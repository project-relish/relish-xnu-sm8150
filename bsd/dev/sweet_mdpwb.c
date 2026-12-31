/*
 * sweet_mdpwb.c: the display controller's writeback (WB2) as the hardware scaler / colour converter behind the
 * AppleM2ScalerCSCDriver stand-in (iokit/Kernel/arm/SweetM2Scaler.cpp). relish45, 2026-12-21.
 *
 * Proven first from userland (ProjectRelish tools/mdp/mdpwb.c, run 2 on hotdogg): NV12 -> BGRA 1080p in 6.0 ms
 * (the CPU stand-in: ~40 ms), within 2 levels of the BT.709 reference, the panel refreshing throughout.
 *
 * SMMU: the MDP's addresses are 32 bits and its stream (SID 0x800/0x420, hotdogg.dts mdss_mdp) ran through ABL's
 * translation-off bank, so it reached only physical memory below 4 GiB. At the first request it gets a translating
 * bank of its own (the SMR's S2CR is pointed at it):
 *   IOVA 0x80000000..0xffffffff = PA in 2 MiB blocks (cont-splash scanout and everything the display already reads),
 *   IOVA 0x40000000..0x7fffffff = 4 KiB pages mapped per request (the surfaces, anywhere in RAM),
 *   IOVA below 0x40000000 unmapped.
 * Path: VIG2 (CSC 10-bit, QSEED3) -> LM2 -> PP2 -> WB2 under CTL2, done = MDP INTR bit 4 + CTL2 FLUSH 0. The panel's
 * path (CTL0, VIG0/1, LM0/1) and DisplayPort's (CTL1, DMA0) are not touched. Register values: ios-redfin xnu
 * SweetM2Scaler.cpp / sweet_vmmu.c (MIT, SM7250, same writeback block); offsets from hotdogg.dts.
 *
 *   boot-arg sweetmdpwb=0 / kern.sweet_mdpwb_on=0   off (requests go to the GPU / CPU paths as before)
 *   kern.sweet_mdpwb                                state and counters
 * MIT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <arm/caches_internal.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include "sweet_mdpwb.h"

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void IOSleep(unsigned int milliseconds);
extern char sweet_scaler_mdp_why[96];   /* SweetM2Scaler.cpp: why the last request was not taken */

#define MDSS_PA         0x0ae00000ull
#define MDSS_SIZE       0x90000u
#define INTR_STATUS     0x1014u
#define INTR_CLEAR      0x1018u
#define INTR_WB2        (1u << 4)
#define CLK_VIG2        0x12bcu         /* MDP top 0x2bc, bit 0 */
#define CLK_WB2         0x13b8u         /* MDP top 0x3b8, bit 24 */
#define CTL1            0x2200u         /* the monitor's (dpaux) */
#define CTL2            0x2400u
#define VIG2            0x9000u
#define CSC             (VIG2 + 0x1a00u)
#define QSEED           (VIG2 + 0xa00u)
#define LM2             0x47000u
#define WB2             0x66000u
#define VBIF_PA         0x0aeb0000ull
#define CDM0            0x7a200u        /* hotdogg.dts sde-cdm-off; CSC 10-bit +0, CDWN2 +0x100, pack +0x200, MUX +0x224 */

#define SMMU_PA         0x15000000ull
#define MDP_SID         0x800u
#define MDP_MASK        0x420u
#define R_SCTLR         0x00001127u
#define R_TCR           (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define R_TCR2          (1u | (1u << 4) | (7u << 15))
#define R_MAIR0         0xf404ff44u
#define R_CBAR          ((1u << 16) | (3u << 8) | (0xfu << 12))
#define R_BLOCK         (1ull | (1ull << 6) | (2ull << 8) | (1ull << 10) | (1ull << 11))   /* NC, rw, SH, AF, nG */
#define R_PAGE          (R_BLOCK | 2ull)
#define FSR_FAULT       0xc00001feu     /* bit 10 reads set with no fault (hypervisor emulation; ABL's banks too) */
#define WIN_BASE        0x40000000ull
#define WIN_PAGES       (0x40000000ull >> 12)
#define VID_PAGES       ((uint64_t)SWEET_MDPVID_SLOTS * SWEET_MDPVID_PAGES)     /* the window's end: the video layer's slots */
#define WB_PAGES        (WIN_PAGES - VID_PAGES)
#define TAB_L3          0x4000u         /* L1 +0, window L2 +0x1000, identity L2s +0x2000/+0x3000, L3s from here */
#define TAB_SIZE        (TAB_L3 + WIN_PAGES * 8)
#define MAXSLOT         4

static LCK_GRP_DECLARE(mw_grp, "sweet_mdpwb");
static LCK_MTX_DECLARE(mw_lock, &mw_grp);

int sweet_mdpwb_on = 1;
int sweet_mdpwb_p010_bad;
static int mw_state;                    /* 0 not tried, 1 ready, -1 failed (mw_why) */
static char mw_why[192] = "not tried";
static vm_offset_t g_mdss, g_smmu, g_vbif, g_tab;
static uint64_t g_tab_pa;
static uint32_t g_psize, g_npage, g_cb, g_nslot, g_slot[MAXSLOT], g_old_s2cr[MAXSLOT];
static uint32_t g_next;                 /* window pages used by the current request */
static uint32_t g_fail_run;
static bool g_cdm_was = true;           /* flush CDM0 off once before the first RGB-out frame */
static uint64_t st_yuvout, st_rgbin;
static uint64_t st_frames, st_fail, st_timeout, st_fault, st_ns, st_max_ns, st_maps;
static char st_last[192] = "none";

static inline uint32_t
rd(vm_offset_t base, uint32_t off)
{
	uint32_t v;
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile ("ldr %w0, [%1]" : "=r"(v) : "r"(p) : "memory");
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static inline void
wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile ("str %w0, [%1]" : : "r"(v), "r"(p) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline uint32_t mrd(uint32_t off) { return rd(g_mdss, off); }
static inline void mwr(uint32_t off, uint32_t v) { wr(g_mdss, off, v); }
static inline uint32_t cbp(uint32_t cb) { return g_npage * g_psize + cb * g_psize; }

static void
tlbi(void)
{
	uint32_t b = cbp(g_cb);
	wr(g_smmu, b + 0x610, g_cb);            /* TLBIASID */
	wr(g_smmu, b + 0x7f0, 0);               /* TLBSYNC */
	for (int i = 0; i < 100000 && (rd(g_smmu, b + 0x7f4) & 1u); i++) {
		delay(1);
	}
}

static void
gsync(void)
{
	wr(g_smmu, 0x70, 0);
	for (int i = 0; i < 100000 && (rd(g_smmu, 0x74) & 1u); i++) {
		delay(1);
	}
}

static bool
smr_mdp(uint32_t smr)
{
	uint32_t id = smr & 0x7fff, m = (smr >> 16) & 0x7fff;
	return (smr >> 31) && ((id ^ MDP_SID) & ~(m | MDP_MASK) & 0x7fff) == 0;
}

static int
fail(const char *why, int err)
{
	snprintf(mw_why, sizeof(mw_why), "%s", why);
	printf("SWEET MDPWB: %s\n", why);
	mw_state = -1;
	return err;
}

/* the bank, the tables, the clocks; under mw_lock */
static int
mw_init(void)
{
	char why[192];
	g_mdss = ml_io_map(MDSS_PA, MDSS_SIZE);
	g_vbif = ml_io_map(VBIF_PA, 0x1000);
	if (!g_mdss || !g_vbif) {
		return fail("display controller not mapped", ENOMEM);
	}
	uint32_t ver = mrd(0), top = mrd(0x1000);
	if ((ver >> 28) != 5 || (top >> 28) != 5) {
		snprintf(why, sizeof(why), "MDSS %08x / MDP top %08x: not DPU 5.x", ver, top);
		return fail(why, ENODEV);
	}
	if (mrd(CTL2 + 0xf4) || mrd(CTL2 + 0x8)) {
		snprintf(why, sizeof(why), "CTL2 in use (INTF_ACTIVE %08x LAYER2 %08x)", mrd(CTL2 + 0xf4), mrd(CTL2 + 0x8));
		return fail(why, EBUSY);
	}
	vm_offset_t probe = ml_io_map(SMMU_PA, 0x1000);
	if (!probe) {
		return fail("SMMU not mapped", ENOMEM);
	}
	uint32_t id0 = rd(probe, 0x20), id1 = rd(probe, 0x24), nsmr = id0 & 0xffu, ncb = id1 & 0xffu;
	g_psize = (id1 >> 31) ? 0x10000u : 0x1000u;
	g_npage = 1u << (((id1 >> 28) & 7u) + 1u);
	g_smmu = ml_io_map(SMMU_PA, (vm_size_t)g_npage * g_psize * 2u);
	if (!g_smmu) {
		return fail("SMMU not mapped", ENOMEM);
	}
	uint64_t used[4] = { 0 };
	g_nslot = 0;
	for (uint32_t i = 0; i < nsmr && i < 128; i++) {
		uint32_t smr = rd(g_smmu, 0x800 + 4 * i), s2cr = rd(g_smmu, 0xc00 + 4 * i);
		if (!(smr >> 31)) {
			continue;
		}
		if (((s2cr >> 16) & 3u) == 0) {
			used[(s2cr & 0xffu) / 64] |= 1ull << ((s2cr & 0xffu) % 64);
		}
		if (smr_mdp(smr) && g_nslot < MAXSLOT) {
			g_slot[g_nslot] = i;
			g_old_s2cr[g_nslot++] = s2cr;
		}
	}
	if (g_nslot == 0) {
		return fail("no SMR routes the display's stream 0x800", ENODEV);
	}
	int cb = -1;
	for (uint32_t c = 0; c < ncb && c < 256; c++) {
		if (!(used[c / 64] & (1ull << (c % 64))) && !(rd(g_smmu, cbp(c)) & 1u) && rd(g_smmu, g_psize + 4 * c) == 0) {
			cb = (int)c;
			break;
		}
	}
	if (cb < 0) {
		return fail("no free SMMU bank", ENOSPC);
	}
	g_cb = (uint32_t)cb;
	wr(g_smmu, g_psize + 4 * g_cb, R_CBAR);   /* claimed */

	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, round_page(TAB_SIZE), PAGE_MASK, 0, 0, KMA_DATA | KMA_ZERO,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		wr(g_smmu, g_psize + 4 * g_cb, 0);
		return fail("page tables not allocated", ENOMEM);
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)va);
	g_tab = va;
	g_tab_pa = ptoa_64(pn) + (va & PAGE_MASK);
	uint64_t *l1 = (uint64_t *)g_tab, *l2w = (uint64_t *)(g_tab + 0x1000), *id2 = (uint64_t *)(g_tab + 0x2000),
	    *id3 = (uint64_t *)(g_tab + 0x3000);
	l1[1] = (g_tab_pa + 0x1000) | 3;
	l1[2] = (g_tab_pa + 0x2000) | 3;
	l1[3] = (g_tab_pa + 0x3000) | 3;
	for (uint64_t i = 0; i < 512; i++) {
		l2w[i] = (g_tab_pa + TAB_L3 + (i << 12)) | 3;
		id2[i] = (0x80000000ull + (i << 21)) | R_BLOCK;
		id3[i] = (0xc0000000ull + (i << 21)) | R_BLOCK;
	}
	CleanPoC_DcacheRegion(g_tab, round_page(TAB_SIZE));
	__builtin_arm_dsb(0xf);

	uint32_t b = cbp(g_cb);
	wr(g_smmu, b, 0);
	wr(g_smmu, g_psize + 0x800 + 4 * g_cb, 1);    /* CBA2R: AArch64 */
	wr(g_smmu, b + 0x58, 0xffffffffu);
	uint64_t ttbr = g_tab_pa | ((uint64_t)g_cb << 48);
	wr(g_smmu, b + 0x20, (uint32_t)ttbr);
	wr(g_smmu, b + 0x24, (uint32_t)(ttbr >> 32));
	wr(g_smmu, b + 0x28, 0);
	wr(g_smmu, b + 0x2c, 0);
	wr(g_smmu, b + 0x30, R_TCR);
	wr(g_smmu, b + 0x10, R_TCR2);
	wr(g_smmu, b + 0x38, R_MAIR0);
	wr(g_smmu, b + 0x3c, 0);
	wr(g_smmu, b + 0x618, 0);                     /* TLBIALL */
	tlbi();
	wr(g_smmu, b, R_SCTLR);
	for (uint32_t i = 0; i < g_nslot; i++) {
		wr(g_smmu, 0xc00 + 4 * g_slot[i], (g_old_s2cr[i] & ~0x300ffu) | g_cb);
	}
	gsync();
	IOSleep(50);
	uint32_t fsr = rd(g_smmu, b + 0x58) & FSR_FAULT, routed = 1;
	for (uint32_t i = 0; i < g_nslot; i++) {
		routed &= (rd(g_smmu, 0xc00 + 4 * g_slot[i]) & 0xffu) == g_cb;
	}
	if (fsr || !routed) {
		snprintf(why, sizeof(why), "bank CB%u: FSR %08x FAR %08x%08x routed %u: display put back on ABL's bank", g_cb,
		    rd(g_smmu, b + 0x58), rd(g_smmu, b + 0x64), rd(g_smmu, b + 0x60), routed);
		for (uint32_t i = 0; i < g_nslot; i++) {
			wr(g_smmu, 0xc00 + 4 * g_slot[i], g_old_s2cr[i]);
		}
		gsync();
		IOSleep(20);
		wr(g_smmu, b, 0);
		wr(g_smmu, g_psize + 4 * g_cb, 0);
		return fail(why, EIO);
	}
	/* clocks of the pipe and the writeback held on; write OT limit for WB2's VBIF client (xin 6) */
	mwr(CLK_VIG2, mrd(CLK_VIG2) | 1u);
	mwr(CLK_WB2, mrd(CLK_WB2) | (1u << 24));
	uint32_t lim = rd(g_vbif, 0xcc);
	if (((lim >> 16) & 0xffu) == 0) {
		wr(g_vbif, 0x200, rd(g_vbif, 0x200) | (1u << 6));
		for (int i = 0; i < 1000 && !(rd(g_vbif, 0x204) & (1u << 6)); i++) {
			delay(1);
		}
		wr(g_vbif, 0xcc, (lim & ~(0xffu << 16)) | (32u << 16));
		wr(g_vbif, 0x200, rd(g_vbif, 0x200) & ~(1u << 6));
	}
	snprintf(mw_why, sizeof(mw_why), "ready: SMR%u -> CB%u (was S2CR %08x), tables %#llx", g_slot[0], g_cb, g_old_s2cr[0],
	    g_tab_pa);
	printf("SWEET MDPWB: %s\n", mw_why);
	mw_state = 1;
	return 0;
}

/*
 * ===== relish93: the display controller's rest (2026-12-27) =====
 *
 * With the display off and the panel asleep (sweet_sleep.c) the controller still had all its clocks. Its registers keep what they hold as
 * long as its power domain (MDSS GDSC), its rail and its bus clock stay on, so what goes off comes back as it was, in the reverse order.
 * kern.sweet_mdss: 1 its clocks and those of DSI0; 2 the DSI PHY's PLL (needs 1); 4 DISPCC's PLL0 and the MMCX rail down to LOW_SVS (needs
 * 1). Sequences after Linux: dispcc-sm8150.c, clk-alpha-pll.c (Trion), mdss-dsi-pll-7nm.c. PLL1 feeds the bus clock and stays.
 * mw_lock guards it: a writeback job (sweet_mdpwb_begin) wakes it first. No display register may be touched while sweet_mdss_resting.
 */
#define DISPCC_BASE     0x0af00000ull
#define GCC_DISP_BASE   0x0010b000ull
#define DSI0_BASE       0x0ae94000ull
#define RCG_MDP         0x20c8u
#define RCG_ROT         0x20e0u
#define RCG_AHB         0x22bcu
#define PHY(r)          (0x400u + (r))
#define DPLL(r)         (0x900u + (r))
extern int sweet_display_off, sweet_panel_asleep;
extern int sweet_mmcx_vote(unsigned client, unsigned corner);
int sweet_mdss_resting;                 /* what is off now */
int sweet_mdss_want = 7;                /* what may go off; on by default since relish94 (4 rests, 0 failures, back in 20 ms) */
static int mdp_fast;
static vm_offset_t md_cc, md_gcc, md_dsi;
static const uint16_t md_branch[] = { 0x2004, 0x202c, 0x2028, 0x2038, 0x2024, 0x2014, 0x201c, 0x200c };
#define MD_BRANCHES     (sizeof(md_branch) / sizeof(md_branch[0]))
static uint32_t md_was[MD_BRANCHES], md_axi[2], md_rcg[3], md_user, md_cfg1, md_rbuf, md_ctrl0, md_mux;
static int md_asked;                     /* what sweet_mdss_resting was made from: a part may have been left on */
static uint32_t md_rests, md_fails;
static uint64_t md_wake_ns, md_since, md_total;
static char md_note[400];

static void
md_say(const char *what, uint32_t v)
{
	const size_t n = strlen(md_note);
	snprintf(md_note + n, sizeof(md_note) - n, "; %s %#x", what, v);
}

static void
md_cbc(vm_offset_t base, uint32_t off, uint32_t val, const char *name)
{
	wr(base, off, val);
	for (int i = 0; i < 500; i++) {
		if ((rd(base, off) >> 31) == !(val & 1u)) {
			return;
		}
		delay(1);
	}
	if (val & 1u) {
		md_say(name, rd(base, off));
		md_fails++;
	}
}

/* a clock's root to CFG, its two sources both running */
static bool
md_rcg_set(uint32_t rcg, uint32_t cfg)
{
	const uint32_t was = rd(md_cc, rcg) & 2u;
	wr(md_cc, rcg, rd(md_cc, rcg) | 2u);              /* ROOT_EN: or it does not take the change */
	wr(md_cc, rcg + 4, cfg);
	wr(md_cc, rcg, rd(md_cc, rcg) | 1u);
	for (int i = 0; i < 1000 && (rd(md_cc, rcg) & 1u); i++) {
		delay(1);
	}
	const bool ok = !(rd(md_cc, rcg) & 1u);
	if (!was) {
		wr(md_cc, rcg, rd(md_cc, rcg) & ~2u);
	}
	return ok;
}

/* mw_lock held */
static void
md_wake(void)
{
	const int off = sweet_mdss_resting;
	if (!off) {
		return;
	}
	const uint64_t t = mach_absolute_time();
	if (off & 4) {
		(void)sweet_mmcx_vote(1, mdp_fast ? 256 : 192);
		delay(200);
		if (!md_rcg_set(RCG_AHB, md_rcg[2])) {
			md_say("bus clock did not come back", rd(md_cc, RCG_AHB));
			md_fails++;
		}
		wr(md_cc, 0x38, 1);                       /* PLL0: OPMODE run */
		int i = 0;
		while (i < 2000 && !(rd(md_cc, 0) >> 31)) {
			delay(1);
			i++;
		}
		if (i >= 2000) {
			md_say("PLL0 not locked", rd(md_cc, 0));        /* its clocks stay on XO: registers answer */
			md_fails++;
		}
		wr(md_cc, 0xc, md_user);
		wr(md_cc, 0, rd(md_cc, 0) | 1u);
		delay(1);
		if (i < 2000 && (!md_rcg_set(RCG_MDP, md_rcg[0]) || !md_rcg_set(RCG_ROT, md_rcg[1]))) {
			md_say("MDP clock did not come back", rd(md_cc, RCG_MDP));
			md_fails++;
		}
	}
	if (off & 2) {
		bool lock = false;
		for (int t2 = 0; t2 < 3 && !lock; t2++) {
			wr(md_dsi, PHY(0x24), md_ctrl0 | (1u << 5));
			wr(md_dsi, DPLL(0x28), md_mux);
			delay(1);
			wr(md_dsi, PHY(0x3c), 1);
			for (int i = 0; i < 5000 && !(lock = rd(md_dsi, DPLL(0x1b0)) & 1u); i++) {
				delay(1);
			}
			if (!lock) {
				wr(md_dsi, PHY(0x3c), 0);
				delay(50);
			}
		}
		if (!lock) {
			md_say("DSI PLL not locked", rd(md_dsi, DPLL(0x1b0)));
			md_fails++;
		}
		wr(md_dsi, PHY(0x128), 1);                /* the PHY's digital part anew */
		wr(md_dsi, PHY(0x128), 0);
		wr(md_dsi, PHY(0x30), 4);
		wr(md_dsi, PHY(0x14), md_cfg1 | (1u << 5) | (1u << 4));
	}
	if (off & 1) {
		md_cbc(md_gcc, 0x38, md_axi[0], "HF AXI");
		md_cbc(md_gcc, 0x3c, md_axi[1], "SF AXI");
		for (unsigned k = MD_BRANCHES; k-- > 0;) {
			md_cbc(md_cc, md_branch[k], md_was[k], "clock");
		}
	}
	if (off & 2) {
		wr(md_dsi, PHY(0x1c), 0);                 /* its resync FIFO, after every change of its clocks */
		wr(md_dsi, PHY(0x1c), md_rbuf);
	}
	sweet_mdss_resting = 0;
	__asm__ volatile ("dsb sy" ::: "memory");
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &md_wake_ns);
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(t - md_since, &ns);
	md_total += ns;
}

/* mw_lock held */
static void
md_sleep(int want)
{
	if (!md_cc) {
		md_cc = ml_io_map(DISPCC_BASE, 0x5000);
		md_gcc = ml_io_map(GCC_DISP_BASE, 0x1000);
		md_dsi = ml_io_map(DSI0_BASE, 0x1000);
	}
	if (!md_cc || !md_gcc || !md_dsi || md_fails || (rd(md_cc, 0x2040) & 1u)) {     /* DisplayPort runs */
		return;
	}
	if (!(want & 1)) {
		return;
	}
	/* as probed, or that part stays: the PHY's PLL on; MDP and rotator from XO or PLL0, PLL0 not voted for by hardware */
	if ((want & 2) && (!(rd(md_dsi, PHY(0x3c)) & 1u) || !(rd(md_dsi, DPLL(0x1b0)) & 1u) || !(rd(md_dsi, PHY(0x14)) & (1u << 5)))) {
		want &= ~2;
	}
	md_rcg[0] = rd(md_cc, RCG_MDP + 4);
	md_rcg[1] = rd(md_cc, RCG_ROT + 4);
	const uint32_t s0 = (md_rcg[0] >> 8) & 7u, s1 = (md_rcg[1] >> 8) & 7u;
	if ((want & 4) && (s0 != 1 || s1 > 1 || (rd(md_cc, 0) & (1u << 20)) || !(rd(md_cc, 0) >> 31))) {
		want &= ~4;
	}
	sweet_mdss_resting = want;
	__asm__ volatile ("dsb sy" ::: "memory");
	md_since = mach_absolute_time();
	md_rests++;
	IOSleep(1);
	if (want & 4) {
		if (!md_rcg_set(RCG_MDP, 0) || !md_rcg_set(RCG_ROT, 0)) {
			md_say("MDP clock not to XO", rd(md_cc, RCG_MDP));
			want &= ~4;
			(void)md_rcg_set(RCG_MDP, md_rcg[0]);
			(void)md_rcg_set(RCG_ROT, md_rcg[1]);
			sweet_mdss_resting = want;
		}
	}
	for (unsigned k = 0; k < MD_BRANCHES; k++) {
		md_was[k] = rd(md_cc, md_branch[k]) & 0x7fffffffu;
		if (md_was[k] & 1u) {
			md_cbc(md_cc, md_branch[k], md_was[k] & ~1u, "clock off");
		}
	}
	md_axi[0] = rd(md_gcc, 0x38) & 0x0fffffffu;
	md_axi[1] = rd(md_gcc, 0x3c) & 0x0fffffffu;
	md_cbc(md_gcc, 0x38, md_axi[0] & ~1u, "HF AXI off");
	md_cbc(md_gcc, 0x3c, md_axi[1] & ~1u, "SF AXI off");
	if (want & 2) {
		md_cfg1 = rd(md_dsi, PHY(0x14));
		md_rbuf = rd(md_dsi, PHY(0x1c));
		md_ctrl0 = rd(md_dsi, PHY(0x24));
		md_mux = rd(md_dsi, DPLL(0x28));
		wr(md_dsi, PHY(0x14), md_cfg1 & ~(1u << 5));
		wr(md_dsi, PHY(0x3c), 0);
		wr(md_dsi, PHY(0x1c), 0);
		wr(md_dsi, DPLL(0x28), 0);
		wr(md_dsi, PHY(0x24), md_ctrl0 & ~(1u << 5));
	}
	if (want & 4) {
		md_user = rd(md_cc, 0xc);
		wr(md_cc, 0, rd(md_cc, 0) & ~1u);         /* PLL0: outputs, then standby */
		wr(md_cc, 0xc, md_user & ~7u);
		wr(md_cc, 0x38, 0);
		wr(md_cc, 0, rd(md_cc, 0) | (1u << 2));
		md_rcg[2] = rd(md_cc, RCG_AHB + 4);       /* the bus on XO: LOW_SVS is good for 19.2 MHz of it, not for 37.5 */
		if (md_rcg_set(RCG_AHB, 0)) {
			(void)sweet_mmcx_vote(1, 64);
		} else {
			md_say("bus clock not to XO", rd(md_cc, RCG_AHB));
		}
	}
}

/* rest: what may go off does (display off and panel asleep only); !rest: all of it on again */
void sweet_mdss_rest(int rest);
void
sweet_mdss_rest(int rest)
{
	lck_mtx_lock(&mw_lock);                 /* also when nothing rests: it may be about to */
	if (!rest) {
		md_wake();
	} else if ((sweet_mdss_resting ? md_asked : 0) != sweet_mdss_want && sweet_display_off && sweet_panel_asleep == 1) {
		md_wake();
		md_asked = sweet_mdss_want;
		md_sleep(md_asked);
	}
	lck_mtx_unlock(&mw_lock);
}

static int
sysctl_sweet_mdss SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = sweet_mdss_want;
	const int error = sysctl_handle_int(oidp, &v, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (v < 0 || v > 7) {
		return EINVAL;
	}
	sweet_mdss_want = v;
	sweet_mdss_rest(v != 0);                /* at once, if the display is off */
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_mdss, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_mdss, "I",
    "SWEET: what of the display controller goes off with the display: 1 clocks, 2 DSI PLL, 4 its own PLL and rail");

static int
sysctl_sweet_mdss_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[700];
	lck_mtx_lock(&mw_lock);
	int n = snprintf(s, sizeof(s), "off now %d, rested %u times for %llu ms, last wake %llu us, %u failures", sweet_mdss_resting, md_rests,
	    md_total / 1000000, md_wake_ns / 1000, md_fails);
	if (md_cc && md_gcc && md_dsi) {
		n += snprintf(s + n, sizeof(s) - (size_t)n, "; MDP %#x cfg %#x PLL0 %#x byte %#x axi %#x DSI PLL %#x/%#x", rd(md_cc, 0x200c),
		    rd(md_cc, RCG_MDP + 4), rd(md_cc, 0), rd(md_cc, 0x2028), rd(md_gcc, 0x38), rd(md_dsi, PHY(0x3c)), rd(md_dsi, DPLL(0x1b0)));
	}
	lck_mtx_unlock(&mw_lock);
	snprintf(s + n, sizeof(s) - (size_t)n, "%s", md_note);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_mdss_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_mdss_stats, "A",
    "SWEET: the display controller's rest, and how it came back");

int
sweet_mdpwb_begin(void)
{
	static int parsed;
	if (!parsed) {
		uint32_t v = 1;
		if (PE_parse_boot_argn("sweetmdpwb", &v, sizeof(v))) {
			sweet_mdpwb_on = v ? 1 : 0;
		}
		parsed = 1;
	}
	if (!sweet_mdpwb_on || mw_state < 0) {
		return ENODEV;
	}
	lck_mtx_lock(&mw_lock);
	md_wake();
	if (mw_state == 0) {
		(void)mw_init();
	}
	if (mw_state != 1 || !sweet_mdpwb_on) {
		lck_mtx_unlock(&mw_lock);
		return ENODEV;
	}
	/* relish123: a monitor on DisplayPort is drawn by the same mixer (LM2, under CTL1): the scaler's work goes to the CPU meanwhile */
	if (mrd(CTL1 + 0xf4) != 0 && mrd(CTL1 + 0x08) != 0) {
		lck_mtx_unlock(&mw_lock);
		return EBUSY;
	}
	g_next = 0;
	return 0;
}

/*
 * relish123: memory from anywhere for the display to read, n 4 KiB pages in a row at the address returned (0: no). It lies where the video layer's
 * surfaces go, from slot 0: for macOS, whose video is no layer of its own.
 */
uint32_t
sweet_mdp_window(unsigned first, const uint64_t *pa4k, uint32_t n)
{
	uint32_t at = 0;
	if (n == 0 || first >= SWEET_MDPVID_SLOTS || n > VID_PAGES - (uint64_t)first * SWEET_MDPVID_PAGES) {
		return 0;
	}
	if (sweet_mdpwb_begin() == 0) {
		sweet_mdpwb_end();
	}
	for (unsigned slot = 0; slot * SWEET_MDPVID_PAGES < n; slot++) {
		const uint32_t from = slot * SWEET_MDPVID_PAGES, left = n - from;
		const uint32_t v = sweet_mdpvid_map(first + slot, pa4k + from, left > SWEET_MDPVID_PAGES ? SWEET_MDPVID_PAGES : left);
		if (v == 0) {
			return 0;
		}
		if (slot == 0) {
			at = v;
		}
	}
	return at;
}

uint32_t
sweet_mdpwb_map(const uint64_t *pa4k, uint32_t n)
{
	if (n == 0 || g_next + n > WB_PAGES) {
		return 0;
	}
	uint64_t *l3 = (uint64_t *)(g_tab + TAB_L3) + g_next;
	for (uint32_t i = 0; i < n; i++) {
		l3[i] = (pa4k[i] & ~0xfffull) | R_PAGE;
	}
	CleanPoC_DcacheRegion((vm_offset_t)l3, (size_t)n * 8);
	uint32_t iova = (uint32_t)(WIN_BASE + ((uint64_t)g_next << 12));
	g_next += n;
	st_maps++;
	return iova;
}

void
sweet_mdpwb_end(void)
{
	if (g_next) {
		uint64_t *l3 = (uint64_t *)(g_tab + TAB_L3);
		bzero(l3, (size_t)g_next * 8);
		CleanPoC_DcacheRegion((vm_offset_t)l3, (size_t)g_next * 8);
		g_next = 0;
	}
	lck_mtx_unlock(&mw_lock);
}

/* S4.9 coefficients as ios-redfin's m2_vig_csc_mat: 601 video, 601 full, 709 video, 709 full */
static const uint32_t csc_mat[6][5] = {
	{ 0x00000254u, 0x02540331u, 0x1e601f37u, 0x04090254u, 0x00000000u },
	{ 0x00000200u, 0x020002ceu, 0x1e921f50u, 0x038b0200u, 0x00000000u },
	{ 0x00000254u, 0x02540395u, 0x1eef1f92u, 0x04390254u, 0x00000000u },
	{ 0x00000200u, 0x02000326u, 0x1f101fa0u, 0x03b60200u, 0x00000000u },
	{ 0x00000254u, 0x0254035bu, 0x1eb31fa0u, 0x04490254u, 0x00000000u },
	{ 0x00000200u, 0x020002f3u, 0x1edb1facu, 0x03c30200u, 0x00000000u },
};

/* RGB -> YUV for CDM0, as ios-redfin's m2_cdm_csc_mat (601 video, 601 full, 709 video, 709 full) */
static const uint32_t cdm_mat[6][5] = {
	{ 0x01020083u, 0x1fb50032u, 0x00e11f6cu, 0x1f4500e1u, 0x00001fdcu },
	{ 0x012d0099u, 0x1faa003au, 0x01001f56u, 0x1f2a0100u, 0x00001fd6u },
	{ 0x013a005du, 0x1fcc0020u, 0x00e11f53u, 0x1f3400e1u, 0x00001febu },
	{ 0x016e006du, 0x1fc50025u, 0x01001f3bu, 0x1f170100u, 0x00001fe9u },
	{ 0x013a005du, 0x1fcc0020u, 0x00e11f53u, 0x1f3400e1u, 0x00001febu },     /* 2020: as ios-redfin (709's) */
	{ 0x016e006du, 0x1fc50025u, 0x01001f3bu, 0x1f170100u, 0x00001fe9u },
};

static void
cdm_setup(const struct sweet_mdpwb_frame *f, uint32_t dsz)
{
	const bool full = f->dst_csc == SWEET_MDPWB_CSC_601_FULL || f->dst_csc == SWEET_MDPWB_CSC_709_FULL ||
	    f->dst_csc == SWEET_MDPWB_CSC_2020_FULL;
	const uint32_t *m = cdm_mat[f->dst_csc < 6 ? f->dst_csc : 0];
	for (uint32_t i = 0; i < 5; i++) {
		mwr(CDM0 + 0x04 + 4 * i, m[i]);
	}
	mwr(CDM0 + 0x18, 0x3ff);                /* pre clamp R G B */
	mwr(CDM0 + 0x1c, 0x3ff);
	mwr(CDM0 + 0x20, 0x3ff);
	mwr(CDM0 + 0x24, full ? 0x3ffu : (0x40u << 16) | 0x3acu);       /* post clamp Y Cb Cr */
	mwr(CDM0 + 0x28, full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
	mwr(CDM0 + 0x2c, full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
	mwr(CDM0 + 0x30, 0);                    /* pre bias */
	mwr(CDM0 + 0x34, 0);
	mwr(CDM0 + 0x38, 0);
	mwr(CDM0 + 0x3c, full ? 0 : 0x40u);     /* post bias Y, Cb, Cr */
	mwr(CDM0 + 0x40, 0x200u);
	mwr(CDM0 + 0x44, 0x200u);
	mwr(CDM0 + 0x00, 0x5u);                 /* CSC on, destination YUV */
	mwr(CDM0 + 0x130, dsz);                 /* CDWN2_OUT_SIZE */
	mwr(CDM0 + 0x104, 0x03ff0000u);         /* CDWN2_CLAMP_OUT */
	mwr(CDM0 + 0x100, f->dst_p010 ? 0x2fu : 0xafu);  /* CDWN2: on, H and V, averaging, 8 bit (bit 7) or 10 */
	mwr(CDM0 + 0x200, 0);                   /* HDMI_PACK_OP */
	mwr(CDM0 + 0x224, (mrd(CDM0 + 0x224) & ~0xfu) | 2u);    /* MUX: PINGPONG_2 */
}

static void
cdm_off(void)
{
	mwr(CDM0 + 0x00, 0);
	mwr(CDM0 + 0x100, 0);
	mwr(CDM0 + 0x224, (mrd(CDM0 + 0x224) & ~0xfu) | 0xfu);
}

int
sweet_mdpwb_frame(const struct sweet_mdpwb_frame *f)
{
	const bool full = f->csc == SWEET_MDPWB_CSC_601_FULL || f->csc == SWEET_MDPWB_CSC_709_FULL ||
	    f->csc == SWEET_MDPWB_CSC_2020_FULL;
	const bool rgb = f->src_rgb != 0;
	const uint32_t ssz = (f->sh << 16) | f->sw, dsz = (f->dh << 16) | f->dw;
	const uint32_t uvsz = rgb ? ssz : ((f->sh / 2) << 16) | (f->sw / 2);
	uint64_t t0 = mach_absolute_time();
	tlbi();
	/* VIG2: NV12 */
	mwr(VIG2 + 0x04, (f->src_h << 16) | f->src_w);   /* SRC_IMG */
	mwr(VIG2 + 0x00, ssz);
	mwr(VIG2 + 0x08, (f->sy << 16) | f->sx);
	mwr(VIG2 + 0x0c, dsz);
	mwr(VIG2 + 0x10, 0);
	mwr(VIG2 + 0x14, f->src0);
	mwr(VIG2 + 0x18, f->src1);
	mwr(VIG2 + 0x1c, 0);
	mwr(VIG2 + 0x20, 0);
	mwr(VIG2 + 0x24, f->sp0 | (f->sp1 << 16));
	mwr(VIG2 + 0x28, 0);
	/* NV12; P010 (ios-redfin M2_FMT_P010: 2 bytes a sample, MSB-aligned, DX) */
	mwr(VIG2 + 0x30, rgb ? 0x000237ffu : f->src_p010 ? 0x0194d23fu : 0x0192923fu);
	mwr(VIG2 + 0x34, rgb ? (f->src_rgb == 2 ? 0x03010002u : 0x03020001u) : 0x00000201u);
	mwr(VIG2 + 0x38, 0);
	mwr(VIG2 + 0x3c, 0);
	mwr(VIG2 + 0x40, 0);
	mwr(VIG2 + 0x170, 0);
	for (uint32_t k = 0; k < 3; k++) {
		mwr(VIG2 + 0x100 + 0x10 * k, 0);
		mwr(VIG2 + 0x104 + 0x10 * k, 0);
		mwr(VIG2 + 0x108 + 0x10 * k, k == 1 ? uvsz : ssz);
	}
	/* CSC (YUV sources only) */
	if (rgb) {
		mwr(CSC, 0);
	} else {
	const uint32_t *m = csc_mat[f->csc < 6 ? f->csc : 0];
	for (uint32_t i = 0; i < 5; i++) {
		mwr(CSC + 0x04 + 4 * i, m[i]);
	}
	mwr(CSC + 0x18, full ? 0x3ffu : (0x40u << 16) | 0x3acu);
	mwr(CSC + 0x1c, full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
	mwr(CSC + 0x20, full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
	mwr(CSC + 0x24, 0x3ff);
	mwr(CSC + 0x28, 0x3ff);
	mwr(CSC + 0x2c, 0x3ff);
	mwr(CSC + 0x30, full ? 0 : 0xffc0u);
	mwr(CSC + 0x34, 0xfe00u);
	mwr(CSC + 0x38, 0xfe00u);
	mwr(CSC + 0x3c, 0);
	mwr(CSC + 0x40, 0);
	mwr(CSC + 0x44, 0);
	mwr(CSC, 3);
	}
	/* QSEED3: bilinear, chroma upsampling */
	const uint32_t stx = (uint32_t)(((uint64_t)f->sw << 21) / f->dw), sty = (uint32_t)(((uint64_t)f->sh << 21) / f->dh);
	mwr(QSEED + 0x90, 0);
	mwr(QSEED + 0x94, 0);
	mwr(QSEED + 0x98, 0);
	mwr(QSEED + 0x9c, 0);
	mwr(QSEED + 0x10, stx & 0xffffffu);
	mwr(QSEED + 0x14, sty & 0xffffffu);
	mwr(QSEED + 0x18, (rgb ? stx : stx / 2) & 0xffffffu);
	mwr(QSEED + 0x1c, (rgb ? sty : sty / 2) & 0xffffffu);
	mwr(QSEED + 0x20, 0x03040304u);
	mwr(QSEED + 0x40, ssz);
	mwr(QSEED + 0x44, uvsz);
	mwr(QSEED + 0x48, dsz);
	if (!rgb) {
		mwr(QSEED + 0x04, 1u | (3u << 16) | (1u << 31) | (1u << 12) | (3u << 24));
	} else if (f->sw != f->dw || f->sh != f->dh) {
		mwr(QSEED + 0x04, 1u | (3u << 16) | (1u << 31) | (1u << 14) | (1u << 10) | (1u << 29));
	} else {
		mwr(QSEED + 0x04, 0);
	}
	/* CDM0: RGB -> NV12 for YUV destinations */
	if (f->dst_yuv) {
		cdm_setup(f, dsz);
	} else if (g_cdm_was) {
		cdm_off();
	}
	/* LM2 */
	mwr(LM2 + 0x00, 0);
	mwr(LM2 + 0x04, dsz);
	mwr(LM2 + 0x08, 0);
	mwr(LM2 + 0x10, 0);
	mwr(LM2 + 0x20, 0x400u);
	mwr(LM2 + 0x24, 0x00ff0000u);
	/* WB2: 32-bit, alpha ff */
	mwr(WB2 + 0x178, 1);
	mwr(WB2 + 0x150, (mrd(WB2 + 0x150) & ~0xfu) | 2u);
	mwr(WB2 + 0x078, 0xff);
	/* P010 out: Linux dpu_hw_wb_setup_format (align MSB bit 18, bpp 2, DX at bit 21 in the WB register; bit 14 there
	 * is DST_ALPHA_X); checked by the caller's first frames (SweetM2Scaler.cpp sweet_scaler_p010_check) */
	mwr(WB2 + 0x000, !f->dst_yuv ? 0x000277ffu : f->dst_p010 ? 0x01b4923fu : 0x0192923fu);
	mwr(WB2 + 0x004, 0);
	mwr(WB2 + 0x008, f->dst_yuv ? 0x00000201u : f->dst_rgba ? 0x03010002u : 0x03020001u);
	mwr(WB2 + 0x00c, f->dst);
	mwr(WB2 + 0x010, f->dst_yuv ? f->dst1 : 0);
	mwr(WB2 + 0x014, 0);
	mwr(WB2 + 0x018, 0);
	mwr(WB2 + 0x01c, f->dst_yuv ? (f->dp | (f->dp1 << 16)) : f->dp);
	mwr(WB2 + 0x020, 0);
	mwr(WB2 + 0x048, 0);
	mwr(WB2 + 0x084, 0xffff);
	mwr(WB2 + 0x088, 0xffff);
	mwr(WB2 + 0x090, 0);
	mwr(WB2 + 0x144, 0);
	mwr(WB2 + 0x154, 0);
	mwr(WB2 + 0x2b0, 0);
	mwr(WB2 + 0x2b4, 0);
	mwr(WB2 + 0x2c0, dsz);
	mwr(WB2 + 0x2c4, 0);
	mwr(WB2 + 0x074, dsz);
	/* CTL2 */
	mwr(CTL2 + 0x000, 0);
	mwr(CTL2 + 0x004, 0);
	mwr(CTL2 + 0x008, 0x01000000u | (2u << 6));
	mwr(CTL2 + 0x048, 0);
	mwr(CTL2 + 0x078, 0);
	mwr(CTL2 + 0x0a8, 0);
	mwr(CTL2 + 0x014, 1u << 17);
	mwr(CTL2 + 0x0e4, 0);
	mwr(CTL2 + 0x0f4, 0);
	mwr(CTL2 + 0x0ec, 1u << 2);
	const bool cdm_flush = f->dst_yuv || g_cdm_was;
	mwr(CTL2 + 0x0f8, f->dst_yuv ? 1u : 0u);         /* CDM_ACTIVE */
	mwr(INTR_CLEAR, INTR_WB2);
	mwr(CTL2 + 0x108, 1u << 2);
	if (cdm_flush) {
		mwr(CTL2 + 0x114, 1u);                  /* CDM_FLUSH */
	}
	mwr(CTL2 + 0x018, (1u << 2) | (1u << 8) | (1u << 16) | (1u << 17) | (cdm_flush ? (1u << 26) : 0u));
	mwr(CTL2 + 0x01c, 1);
	uint64_t limit, now;
	nanoseconds_to_absolutetime(100 * NSEC_PER_MSEC, &limit);
	bool done = false;
	for (uint32_t i = 0;; i++) {
		if ((mrd(INTR_STATUS) & INTR_WB2) && mrd(CTL2 + 0x018) == 0) {
			done = true;
			break;
		}
		now = mach_absolute_time();
		if (now - t0 > limit) {
			break;
		}
		if (i < 50) {
			delay(10);
		} else {
			IOSleep(1);
		}
	}
	mwr(INTR_CLEAR, INTR_WB2);
	g_cdm_was = f->dst_yuv || !done;
	uint32_t b = cbp(g_cb), fsr = rd(g_smmu, b + 0x58) & FSR_FAULT;
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	if (!done || fsr) {
		snprintf(st_last, sizeof(st_last), "%s: %s %ux%u(%u,%u %ux%u) -> %s %ux%u: FLUSH %08x INTR %08x FSR %08x FAR %08x%08x",
		    done ? "fault" : "timeout", rgb ? "RGB" : f->src_p010 ? "P010" : "NV12", f->src_w, f->src_h, f->sx, f->sy, f->sw, f->sh, !f->dst_yuv ? "RGB" : f->dst_p010 ? "P010" : "NV12", f->dw, f->dh,
		    mrd(CTL2 + 0x18),
		    mrd(INTR_STATUS), rd(g_smmu, b + 0x58), rd(g_smmu, b + 0x64), rd(g_smmu, b + 0x60));
		printf("SWEET MDPWB: %s\n", st_last);
		if (fsr) {
			wr(g_smmu, b + 0x58, 0xffffffffu);
			st_fault++;
		}
		if (!done) {
			st_timeout++;
			mwr(CTL2 + 0x030, 1);   /* SW_RESET */
			for (int i = 0; i < 200 && (mrd(CTL2 + 0x030) & 1u); i++) {
				delay(10);
			}
		}
		st_fail++;
		/* relish48: relish47's first 10-bit frames (chronod 'xf20' thumbnails) all timed out and the 4-in-a-row rule
		 * switched the whole writeback off, 8-bit video included: a 10-bit failure now only stops 10-bit */
		if (f->src_p010 || f->dst_p010) {
			sweet_mdpwb_p010_bad = 1;
			printf("SWEET MDPWB: 10-bit frame failed: 10-bit stays on the CPU from now on\n");
		} else if (++g_fail_run >= 4) {
			sweet_mdpwb_on = 0;
			printf("SWEET MDPWB: 4 failures in a row: off (kern.sweet_mdpwb_on=1 to try again)\n");
		}
		return done ? EFAULT : ETIMEDOUT;
	}
	g_fail_run = 0;
	st_frames++;
	st_yuvout += f->dst_yuv ? 1 : 0;
	st_rgbin += rgb ? 1 : 0;
	st_ns += ns;
	if (ns > st_max_ns) {
		st_max_ns = ns;
	}
	return 0;
}

/* ------------------------------------------------------------------ relish56: the video layer (VIG3 on CTL0) */

#define CTL0            0x2000u
#define VIG0            0x5000u
#define VIG3            0xb000u
#define V3_CSC          (VIG3 + 0x1a00u)
#define V3_QSEED        (VIG3 + 0xa00u)
#define LM0             0x45000u
#define LM1             0x46000u
#define CLK_VIG3        0x12c4u         /* bit 0 */
#define INTR_UR1        (1u << 26)      /* INTF1 underrun */
#define UI_LAYER0       0x01000005u     /* ABL: border colour, VIG0 on LM0 at field 5 (stage 3) */
#define UI_LAYER1       0x01000028u     /* VIG1 on LM1 at field 5 */
#define UI_BLEND        0x68u           /* stage 3 */
#define VID_FIELD       4u              /* stage 2, just under the UI */
#define VID_BLEND       0x50u
#define VID_FLUSH       ((1u << 17) | (1u << 18) | (1u << 7) | (1u << 6))       /* CTL, VIG3, LM1, LM0 */
#define DISPCC_PA       0x0af00000ull
#define MDP_RCG         0x20c8u

static bool vid_on, vid_ui = true, vid_copied;
static struct sweet_mdpvid vid_last;
static uint32_t vid_ui_op[2], vid_ui_const[2];
static uint64_t st_vid, st_vid_ur, st_vid_starts;
static vm_offset_t g_dispcc;
static char mdp_clk_why[96] = "345 MHz";

int
sweet_mdpvid_ready(void)
{
	static int ok;
	if (mw_state != 1) {
		if (sweet_mdpwb_begin() != 0) {
			return 0;
		}
		sweet_mdpwb_end();
	}
	if (ok == 0) {
		ok = mrd(CTL0) == UI_LAYER0 && mrd(CTL0 + 4) == UI_LAYER1 && mrd(LM1) == 0x80000000u ? 1 : -1;
		for (uint32_t m = 0; m < 2 && ok > 0; m++) {
			vid_ui_op[m] = mrd((m ? LM1 : LM0) + UI_BLEND);
			vid_ui_const[m] = mrd((m ? LM1 : LM0) + UI_BLEND + 4);
		}
		printf("SWEET MDPVID: %s (LAYER %08x %08x, LM1 OP %08x, UI blend %08x %08x)\n", ok > 0 ? "ready" : "display not as probed: off",
		    mrd(CTL0), mrd(CTL0 + 4), mrd(LM1), mrd(LM0 + UI_BLEND), mrd(LM0 + UI_BLEND + 4));
	}
	return ok > 0;
}

uint32_t
sweet_mdpvid_map(unsigned slot, const uint64_t *pa4k, uint32_t n)
{
	if (mw_state != 1 || slot >= SWEET_MDPVID_SLOTS || n == 0 || n > SWEET_MDPVID_PAGES) {
		return 0;
	}
	const uint64_t first = WB_PAGES + (uint64_t)slot * SWEET_MDPVID_PAGES;
	uint64_t *l3 = (uint64_t *)(g_tab + TAB_L3) + first;
	for (uint32_t i = 0; i < SWEET_MDPVID_PAGES; i++) {
		l3[i] = i < n ? (pa4k[i] & ~0xfffull) | R_PAGE : 0;
	}
	/* relish123: 64 KiB in one piece are one entry of the bank's TLB (the contiguous hint) */
	for (uint32_t i = 0; i + 16 <= n; i += 16) {
		bool run = (pa4k[i] & 0xffffull) == 0;
		for (uint32_t k = 1; k < 16 && run; k++) {
			run = pa4k[i + k] == pa4k[i] + ((uint64_t)k << 12);
		}
		for (uint32_t k = 0; k < 16 && run; k++) {
			l3[i + k] |= 1ull << 52;
		}
	}
	CleanPoC_DcacheRegion((vm_offset_t)l3, SWEET_MDPVID_PAGES * 8);
	__builtin_arm_dsb(0xf);
	tlbi();
	return (uint32_t)(WIN_BASE + (first << 12));
}

static void
vid_layers(bool on, bool ui)
{
	const uint32_t v = on ? VID_FIELD << 26 : 0;
	for (uint32_t m = 0; m < 2; m++) {
		const uint32_t lm = m ? LM1 : LM0;
		if (on) {
			mwr(lm + VID_BLEND + 4, 0x00ff0000u);
			mwr(lm + VID_BLEND, 0x100u);            /* opaque */
			mwr(lm + UI_BLEND + 4, 0x00ff00ffu);
			mwr(lm + UI_BLEND, 0x600u);             /* premultiplied: UI + video * (1 - UI alpha) */
		} else {
			mwr(lm + UI_BLEND + 4, vid_ui_const[m]);
			mwr(lm + UI_BLEND, vid_ui_op[m]);
		}
	}
	mwr(CTL0, (ui ? UI_LAYER0 : 0x01000000u) | v);
	mwr(CTL0 + 4, (ui ? UI_LAYER1 : 0x01000000u) | v);
}

/* under SweetFramebuffer's present lock, no flush of ours pending */
uint32_t
sweet_mdpvid_stage(const struct sweet_mdpvid *v, int ui)
{
	if (v == NULL) {
		if (!vid_on) {
			return 0;
		}
		vid_layers(false, true);
		vid_on = false;
		vid_ui = true;
		return VID_FLUSH;
	}
	if (mrd(INTR_STATUS) & INTR_UR1) {
		if (vid_on) {
			st_vid_ur++;
		}
		mwr(INTR_CLEAR, INTR_UR1);
	}
	mwr(VIG3 + 0x14, v->y);
	mwr(VIG3 + 0x18, v->c);
	st_vid++;
	struct sweet_mdpvid g = *v, l = vid_last;
	g.y = g.c = l.y = l.c = 0;
	const bool same = vid_on && memcmp(&g, &l, sizeof(g)) == 0;
	vid_last = *v;
	if (!same) {
		static const uint32_t as_vig0[] = { 0x4c, 0x60, 0x64, 0x6c, 0x74, 0x78 };       /* fetch, danger/safe/creq */
		const uint32_t ssz = (v->sh << 16) | v->sw, uvsz = ((v->sh / 2) << 16) | (v->sw / 2), dsz = (v->dh << 16) | v->dw;
		const uint32_t stx = (uint32_t)(((uint64_t)v->sw << 21) / v->dw), sty = (uint32_t)(((uint64_t)v->sh << 21) / v->dh);
		mwr(CLK_VIG3, mrd(CLK_VIG3) | 1u);
		if (!vid_copied) {
			for (uint32_t i = 0; i < sizeof(as_vig0) / sizeof(as_vig0[0]); i++) {
				mwr(VIG3 + as_vig0[i], mrd(VIG0 + as_vig0[i]));
			}
			vid_copied = true;
		}
		mwr(VIG3 + 0x04, (v->src_h << 16) | v->src_w);
		mwr(VIG3 + 0x00, ssz);
		mwr(VIG3 + 0x08, (v->sy << 16) | v->sx);
		mwr(VIG3 + 0x0c, dsz);
		mwr(VIG3 + 0x10, (v->dy << 16) | v->dx);
		mwr(VIG3 + 0x1c, 0);
		mwr(VIG3 + 0x20, 0);
		mwr(VIG3 + 0x24, v->yp | (v->cp << 16));
		mwr(VIG3 + 0x28, 0);
		mwr(VIG3 + 0x30, 0x0192923fu);          /* NV12 */
		mwr(VIG3 + 0x34, 0x00000201u);
		mwr(VIG3 + 0x38, 0);
		mwr(VIG3 + 0x3c, 0);
		mwr(VIG3 + 0x40, 0);
		mwr(VIG3 + 0x170, 0);
		for (uint32_t k = 0; k < 3; k++) {
			mwr(VIG3 + 0x100 + 0x10 * k, 0);
			mwr(VIG3 + 0x104 + 0x10 * k, 0);
			mwr(VIG3 + 0x108 + 0x10 * k, k == 1 ? uvsz : ssz);
		}
		const uint32_t *m = csc_mat[v->full ? SWEET_MDPWB_CSC_709_FULL : SWEET_MDPWB_CSC_709_VIDEO];
		for (uint32_t i = 0; i < 5; i++) {
			mwr(V3_CSC + 0x04 + 4 * i, m[i]);
		}
		mwr(V3_CSC + 0x18, v->full ? 0x3ffu : (0x40u << 16) | 0x3acu);
		mwr(V3_CSC + 0x1c, v->full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
		mwr(V3_CSC + 0x20, v->full ? 0x3ffu : (0x40u << 16) | 0x3c0u);
		mwr(V3_CSC + 0x24, 0x3ff);
		mwr(V3_CSC + 0x28, 0x3ff);
		mwr(V3_CSC + 0x2c, 0x3ff);
		mwr(V3_CSC + 0x30, v->full ? 0 : 0xffc0u);
		mwr(V3_CSC + 0x34, 0xfe00u);
		mwr(V3_CSC + 0x38, 0xfe00u);
		mwr(V3_CSC + 0x3c, 0);
		mwr(V3_CSC + 0x40, 0);
		mwr(V3_CSC + 0x44, 0);
		mwr(V3_CSC, 3);
		for (uint32_t o = 0x90; o <= 0x9c; o += 4) {
			mwr(V3_QSEED + o, 0);
		}
		mwr(V3_QSEED + 0x10, stx & 0xffffffu);
		mwr(V3_QSEED + 0x14, sty & 0xffffffu);
		mwr(V3_QSEED + 0x18, (stx / 2) & 0xffffffu);
		mwr(V3_QSEED + 0x1c, (sty / 2) & 0xffffffu);
		mwr(V3_QSEED + 0x20, 0x03040304u);
		mwr(V3_QSEED + 0x40, ssz);
		mwr(V3_QSEED + 0x44, uvsz);
		mwr(V3_QSEED + 0x48, dsz);
		mwr(V3_QSEED + 0x04, 1u | (3u << 16) | (1u << 31) | (1u << 12) | (3u << 24));
	}
	if (!vid_on || vid_ui != (ui != 0)) {
		if (!vid_on && st_vid_starts++ < 20) {
			printf("SWEET MDPVID: video layer on: %ux%u (%u,%u %ux%u) -> %u,%u %ux%u%s\n", v->src_w, v->src_h, v->sx, v->sy,
			    v->sw, v->sh, v->dx, v->dy, v->dw, v->dh, ui ? "" : ", alone");
		}
		vid_layers(true, ui != 0);
		vid_on = true;
		vid_ui = ui != 0;
	}
	return VID_FLUSH;
}

/* the panic screen: the UI's pipes alone and opaque again (SweetFramebuffer.cpp flushes VIG0/1 after this) */
void
sweet_mdpvid_panic(void)
{
	if (g_mdss && vid_on) {
		vid_layers(false, true);
		vid_on = false;
		mwr(CTL0 + 0x18, VID_FLUSH);
	}
}

static int mdp_hold;                    /* a monitor mode needs 460 MHz (sysctl kern.sweet_mdp_hold, dpaux): do not go below it */

int
sweet_mdp_clock(int fast)
{
	fast = fast || mdp_hold;
	if (fast == mdp_fast) {
		return 0;
	}
	if (sweet_mdss_resting) {
		return EBUSY;
	}
	if (!g_dispcc && !(g_dispcc = ml_io_map(DISPCC_PA, 0x4000))) {
		return ENOMEM;
	}
	const uint32_t cfg = rd(g_dispcc, MDP_RCG + 4), l = rd(g_dispcc, 4) & 0xffffu;
	if (((cfg >> 8) & 7u) != 1 || l != 0x47u) {
		snprintf(mdp_clk_why, sizeof(mdp_clk_why), "not on PLL0 at 1380 MHz (cfg %08x, L %#x): left alone", cfg, l);
		return ENODEV;
	}
	int e = fast ? sweet_mmcx_vote(1, 256) : 0;             /* NOM before the clock goes up */
	if (e) {
		snprintf(mdp_clk_why, sizeof(mdp_clk_why), "MMCX vote failed (%d): left at 345 MHz", e);
		return e;
	}
	if (fast) {
		delay(200);
	}
	wr(g_dispcc, MDP_RCG + 4, (cfg & ~0x1fu) | (fast ? 5u : 7u));   /* PLL0 / 3 or / 4 */
	wr(g_dispcc, MDP_RCG, rd(g_dispcc, MDP_RCG) | 1u);
	for (int i = 0; i < 1000 && (rd(g_dispcc, MDP_RCG) & 1u); i++) {
		delay(1);
	}
	if (rd(g_dispcc, MDP_RCG) & 1u) {
		snprintf(mdp_clk_why, sizeof(mdp_clk_why), "clock change did not latch");
		return EIO;
	}
	mdp_fast = fast;
	snprintf(mdp_clk_why, sizeof(mdp_clk_why), "%s MHz", fast ? "460" : "345");
	if (!fast) {
		(void)sweet_mmcx_vote(1, 192);                  /* SVS_L1: what 345 MHz needs */
	}
	return 0;
}

static int
sysctl_sweet_mdp_hold SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int v = mdp_hold;
	int error = sysctl_handle_int(oidp, &v, 0, req);

	if (error || !req->newptr) {
		return error;
	}
	mdp_hold = v != 0;
	error = sweet_mdp_clock(mdp_hold);
	if (error) {
		mdp_hold = 0;
	}
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_mdp_hold, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_mdp_hold, "I",
    "1: the display controller stays at 460 MHz (a fast monitor mode)");

extern char sweet_fb_video_why[128];    /* SweetFramebuffer.cpp */
extern uint64_t sweet_fb_video_cpu;
/* relish57 */
extern uint64_t sweet_fb_video_nfull, sweet_fb_video_nlink, sweet_fb_video_noturn;
extern char sweet_fb_video_full_why[128];
extern uint64_t sweet_scaler_full_turn_ns, sweet_scaler_full_turn_max, sweet_scaler_full_turn_n;       /* SweetM2Scaler.cpp */
static int
sysctl_sweet_fb_video SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char b[960];
	const struct sweet_mdpvid *v = &vid_last;
	uint32_t fsr = mw_state == 1 ? rd(g_smmu, cbp(g_cb) + 0x58) & FSR_FAULT : 0;
	int n = snprintf(b, sizeof(b), "layer %s; frames %llu in hardware, %llu on the CPU (last: %s); starts %llu, underruns %llu, SMMU FSR %08x; "
	    "MDP %s; last %ux%u (%u,%u %ux%u) -> %u,%u %ux%u%s\n", vid_on ? (vid_ui ? "on" : "on, alone") : "off", st_vid, sweet_fb_video_cpu,
	    sweet_fb_video_why, st_vid_starts, st_vid_ur, fsr, mdp_clk_why, v->src_w, v->src_h, v->sx, v->sy, v->sw, v->sh, v->dx, v->dy, v->dw,
	    v->dh, v->full ? " full range" : "");
	n = MIN(n, (int)sizeof(b) - 1);
	n += snprintf(b + n, sizeof(b) - (size_t)n, "full picture: shown %llu, linked %llu, last not shown: %s; turned %llu (average %llu us, max %llu us, no buffer %llu)\n",
	    sweet_fb_video_nfull, sweet_fb_video_nlink, sweet_fb_video_full_why, sweet_scaler_full_turn_n,
	    sweet_scaler_full_turn_n ? sweet_scaler_full_turn_ns / sweet_scaler_full_turn_n / 1000 : 0,
	    sweet_scaler_full_turn_max / 1000, sweet_fb_video_noturn);
	return SYSCTL_OUT(req, b, (size_t)MIN(n, (int)sizeof(b) - 1) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_fb_video, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_fb_video, "A", "video as a hardware display layer: state and counters (relish56)");

static int
sysctl_sweet_mdpwb SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char *s = kalloc_data(768, Z_WAITOK);
	if (!s) {
		return ENOMEM;
	}
	snprintf(s, 768, "%s %s; frames %llu (YUV out %llu, RGB in %llu; average %llu us, max %llu us), failed %llu (timeouts %llu, faults %llu), "
	    "windows %llu; 10-bit %s; last failure: %s; last request not taken: %s\n", sweet_mdpwb_on ? "on" : "off", mw_why, st_frames, st_yuvout, st_rgbin,
	    st_frames ? st_ns / st_frames / 1000 : 0, st_max_ns / 1000, st_fail, st_timeout, st_fault, st_maps, sweet_mdpwb_p010_bad ? "off (failed)" : "in only", st_last,
	    sweet_scaler_mdp_why);
	int error = SYSCTL_OUT(req, s, strlen(s) + 1);
	kfree_data(s, 768);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_mdpwb, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_mdpwb, "A", "display writeback scaler: state and counters (relish45)");

extern char sweet_scaler_kinds[20480];  /* SweetM2Scaler.cpp: every distinct kind of request, once */

static int
sysctl_sweet_scaler_kinds SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	size_t n = strnlen(sweet_scaler_kinds, sizeof(sweet_scaler_kinds));
	return SYSCTL_OUT(req, n ? sweet_scaler_kinds : "none\n", n ? n + 1 : 6);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_scaler_kinds, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_scaler_kinds, "A", "scaler: every distinct kind of request once, with the path taken (relish50)");

static int
sysctl_sweet_mdpwb_on SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = sweet_mdpwb_on, error = sysctl_handle_int(oidp, &v, 0, req);
	if (error || !req->newptr) {
		return error;
	}
	sweet_mdpwb_on = v ? 1 : 0;
	g_fail_run = 0;
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_mdpwb_on, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_mdpwb_on, "I", "display writeback scaler: 1 on (default), 0 off");

#endif /* ARM64_BOARD_CONFIG_SWEET */

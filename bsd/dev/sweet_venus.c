/*
 * SWEET VENUS (relish, 2026-12-21): Qualcomm Venus (IRIS1) video codec on SM8150, stage 1: power, clocks and the
 * firmware boot, step by step from a sysctl on a running phone. Design and register layout follow ios-redfin's
 * in-kernel driver (DenialOfGravity/ios-redfin xnu bsd/dev/sweet_venus.c, MIT, from Yofuness/ios-flame); every
 * SM8150 value here comes from hotdogg's own device tree (build/hotdogg.dts) or from Qualcomm's register tables
 * (videocc-sm8150 / gcc-sm8150): video_pll0 (Trion) at videocc +0x42c, iris RCG +0x7f0, GDSCs venus +0x814,
 * vcodec0 +0x874, branch clocks iris_ahb +0x8f4, mvsc_core +0x850, mvs0_core +0x890, xo +0x984; GCC video_axic /
 * axi0 / axi1 at 0x10b02c / 0x10b024 / 0x10b028; the mnoc SF TBU vote 0x17d054; vidc at 0xaa00000, PAS id 9,
 * firmware carve-out pil_video_region 0x90e00000 + 0x500000.
 *
 * kern.sweet_venus_step (write): 1 = power and clocks on, then read the codec's hardware version (proves the block
 * answers); 2 = 1 + the firmware (venus.mdt + venus.b00..b04 from /usr/standalone/firmware/sweet) through
 * TrustZone (PAS INIT_IMAGE, MEM_SETUP, AUTH_AND_RESET), then the core's status; 3 = shut the firmware down (PAS
 * SHUTDOWN) and power everything off again. Read: what each step did. Every step is logged ("SWEET VENUS:").
 * 4 (stage 2, 2026-12-21b) = from scratch: power, an apps-SMMU context bank for the codec's non-secure streams
 * (SIDs 0x2300/0x2320/0x2340/0x2360, the venus_ns bank of the device tree) translating a 4 MiB block of low memory
 * 1:1 (IOVA = PA: the firmware is 32-bit, and XNU's RAM is all above 4 GiB; the block comes from the GPU pool's low
 * ranges), the wrapper clock config, the firmware, TrustZone's content-protection ranges (MEM_PROTECT_VIDEO_VAR),
 * the HFI queue table (command, message and debug queues, SFR) and CTRL_INIT, then SYS_INIT and the firmware's
 * version string (SYS_GET_PROPERTY image version). Step 3 also gives the SMMU slots back.
 * Stage 1 test (relish29): steps 1-3 all worked (hardware version 0x5010002f, every PAS call status 0).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <stdarg.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <arm/caches_internal.h>
#include <kern/thread_call.h>
#include "sweet_venus_abi.h"
#include "sweet_board.h"
/* iokit/Kernel/arm/SweetVenus.cpp (relish38): copy a decoded NV12 picture (Venus layout) into IOSurface id */
extern void sweet_log_sync(uint32_t ms);      /* bsd/dev/sweet_ufs.c */
extern int sweet_venus_surf_read(uint32_t id, uint8_t *dst, uint32_t stride, uint32_t scanlines, uint32_t w, uint32_t h);
extern int sweet_venus_surf_place(uint32_t id, const uint8_t *src, uint32_t stride, uint32_t scanlines, uint32_t cx,
    uint32_t cy, uint32_t cw, uint32_t ch);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
static uint64_t
venus_fw_pa(void)
{
	return sweet_board_is("hotdogg") ? 0x90e00000ULL : 0x97200000ULL;
}

/* kern.sweet_board: the phone's codename, for programs whose hardware addresses depend on it (slpid) */
static int
sweet_board_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	const char *n = sweet_board_is("hotdogg") ? "hotdogg" : sweet_board_is("hotdog") ? "hotdog" : "guacamole";
	return SYSCTL_OUT(req, n, strlen(n) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_board, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sweet_board_sysctl, "A",
    "SWEET: which phone this is");

extern uint64_t sweet_scm_call(uint32_t svc, uint32_t cmd, uint32_t arginfo, uint64_t a2, uint64_t a3, uint64_t a4,
    uint64_t *res);                         /* bsd/dev/sweet_gpu.c */
extern int sweet_gpu_pool_alloc_below(uint64_t bytes, uint64_t align, uint64_t limit, uint64_t *pa);
extern void sweet_gpu_pool_free(uint64_t pa, uint64_t bytes);

#define SV_SAY(fmt, ...) printf("SWEET VENUS: " fmt, ##__VA_ARGS__)

/* GCC (video bus clocks and the TBU vote) */
#define GCC_VIDEO_PA     0x0010b000ULL
#define GCC_AXI0         0x024u
#define GCC_AXI1         0x028u
#define GCC_AXIC         0x02cu
#define GCC_TBU_PA       0x0017d000ULL
#define GCC_TBU_SF       0x054u          /* hlos1_vote_mmnoc_mmu_tbu_sf_gdsc */
/* video clock controller */
#define VCC_PA           0x0ab00000ULL
#define VCC_SZ           0x00010000ULL
#define PLL0             0x42cu
#define PLL_MODE         (PLL0 + 0x00u)
#define PLL_L            (PLL0 + 0x04u)
#define PLL_CAL_L        (PLL0 + 0x08u)
#define PLL_USER         (PLL0 + 0x0cu)
#define PLL_USER_U       (PLL0 + 0x10u)
#define PLL_USER_U1      (PLL0 + 0x14u)
#define PLL_CONFIG       (PLL0 + 0x18u)
#define PLL_CONFIG_U     (PLL0 + 0x1cu)
#define PLL_CONFIG_U1    (PLL0 + 0x20u)
#define PLL_TEST         (PLL0 + 0x24u)
#define PLL_TEST_U       (PLL0 + 0x28u)
#define PLL_TEST_U1      (PLL0 + 0x2cu)
#define PLL_OPMODE       (PLL0 + 0x38u)
#define PLL_ALPHA        (PLL0 + 0x40u)
#define PLL_OUTCTRL      (1u << 0)
#define PLL_RESET_N      (1u << 2)
#define PLL_UPDATE_BYPASS (1u << 23)
#define PLL_LOCK_DET     (1u << 31)
#define IRIS_RCG         0x7f0u
#define GDSC_VENUS       0x814u
#define GDSC_VCODEC0     0x874u
#define CBCR_IRIS_AHB    0x8f4u
#define CBCR_MVSC_CORE   0x850u
#define CBCR_MVS0_CORE   0x890u
#define CBCR_XO          0x984u
#define GDSC_SW_COLLAPSE (1u << 0)
#define GDSC_PWR_ON      (1u << 31)
#define CBCR_EN          (1u << 0)
#define CBCR_OFF         (1u << 31)
/* the codec (IRIS1 layout, as ios-redfin's lito) */
#define VIDC_PA          0x0aa00000ULL
#define VIDC_SZ          0x00100000ULL   /* up to the wrapper at +0xe0000 */
#define CS               0xd2000u
#define CS_CTRL_STATUS   (CS + 0x4cu)
#define CS_VERSION       (CS + 0x58u)
#define WRAP_HW_VER      0xe0000u
#define WRAP_CPU_STATUS  0xe2014u
/* TrustZone PAS */
#define PAS_VENUS        9u
/* pil_video_region, from each phone's live device tree: the 7T Pro 5G McLaren's is at 0x90e00000; the 7 Pro's (and, not
 * yet seen on a phone, the 7T Pro's) at 0x97200000. 0x90e00000 there is the middle of the running modem's memory. */
#define FW_PA            venus_fw_pa()
#define FW_SZ            0x00500000u
#define META_PA          0xf0008000ULL   /* after the GPU zap metadata (0xf0000000 + 16 KiB) */
#define META_SZ          0x4000u
/* stage 2: wrapper, CPU_CS registers, doorbell */
#define WRAP_INTR_STATUS 0xe000cu
#define WRAP_CLKCFG      0xe2000u
#define WRAP_CGCDIS      0xe2010u
#define CS_VMIMSG        (CS + 0x34u)
#define CS_VMIMSGAG0     (CS + 0x38u)
#define CS_VMIMSGAG1     (CS + 0x3cu)
#define CS_CTRL_INIT     (CS + 0x48u)
#define CS_QTBL_INFO     (CS + 0x50u)
#define CS_QTBL_ADDR     (CS + 0x54u)
#define CS_SFR_ADDR      (CS + 0x5cu)
#define CS_UC_ADDR       (CS + 0x64u)
#define CS_UC_SIZE       (CS + 0x68u)
#define IC_SOFTINT       0xdf018u
#define SOFTINT_H2A      (1u << 15)
#define ST_INIT          1u
#define ST_ERROR         0xfeu
#define INTR_A2HWD       0x10u
/* the queue block: 4 MiB of low memory, IOVA = PA */
#define QB_SIZE          0x400000u
#define QB_SHARED        0x300000u       /* the uncached region the firmware is told about */
#define QTBL_SIZE        0x1c8u
#define QHDR0            0x120u
#define QHDR_SIZE        0x38u
#define QSIZE            0xc8000u
#define QWORDS           (QSIZE / 4u)
#define SFR_OFF          0x2fe000u
#define SFR_SIZE         0x1000u
#define L1_OFF           0x3fe000u
#define L2_OFF           0x3ff000u
#define QH_RX_REQ        0x20u
#define QH_TX_REQ        0x24u
#define QH_READ          0x30u
#define QH_WRITE         0x34u
/* HFI */
#define HFI_SYS_INIT     0x10001u
#define HFI_SYS_SPROP    0x10005u
#define HFI_SYS_GPROP    0x10006u
#define HFI_M_SYS_INIT   0x20001u
#define HFI_M_SYS_PROP   0x2000au
#define HFI_M_EVENT      0x21001u
#define HFI_EV_SYS_ERR   1u
/* TrustZone content-protection ranges (venus_sec_non_pixel's IOVA pool; venus_ns starts at 0x25800000) */
#define CP_SIZE          0x25800000u
#define CP_NP_START      0x01000000u
#define CP_NP_SIZE       0x24800000u
/* apps SMMU (ARM SMMU-500) */
#define SMMU_PA          0x15000000ULL
#define R_SCTLR          0x00001127u
#define R_TCR            (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define R_TCR2           (1u | (1u << 4) | (7u << 15))
#define R_MAIR0          0xf404ff44u
#define R_CBAR           ((1u << 16) | (3u << 8) | (0xfu << 12))
#define R_BLOCK          (1ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))   /* attr 0 (NC), AP rw, SH, AF, nG */
static const uint32_t venus_sids[4] = { 0x2300, 0x2320, 0x2340, 0x2360 };

static vm_offset_t g_gcc, g_tbu, g_vcc, g_vidc;
static vm_offset_t g_smmu, g_qb;                 /* stage 2 */
static uint64_t g_qb_pa;
static uint32_t g_smmu_psize, g_smmu_npage, g_smmu_nsmr, g_smmu_ncb;
static int g_cb = -1;
static bool g_fw_up;                             /* PAS AUTH_AND_RESET done, SHUTDOWN not yet */
static struct {
	int slot;
	uint32_t smr, s2cr;
} g_saved[4];
static uint32_t g_saved_cbar, g_saved_cba2r, g_saved_sctlr;
static uint32_t g_pkt[3072];                     /* SYS_INIT_DONE carries the capabilities: several KiB */
static int g_stage;                              /* highest step done: 0, 1, 2 */
static char g_msg[2048] = "not run";
static LCK_GRP_DECLARE(sv_grp, "sweet_venus");
static LCK_MTX_DECLARE(sv_lock, &sv_grp);
/*
 * relish107: held by the sender of a picture to encode from its input buffer to its end, and by who opens or closes a session: the copy (and the
 * wait for the GPU before it) runs without sv_lock, so that finished output goes out meanwhile, and the buffer stays. Before sv_lock, never after.
 */
static LCK_MTX_DECLARE(sv_fill_lock, &sv_grp);
static int g_fill_wanted;                       /* someone wants to open or close: a sender waiting for a free buffer gives up */
static uint32_t g_enc_total, g_enc_refused;
static int g_uc_owner;                          /* below: the client that has the codec */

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

static bool
wait_bits(vm_offset_t base, uint32_t off, uint32_t mask, bool set, unsigned us)
{
	for (unsigned i = 0; i < us; i++) {
		uint32_t v = rd(base, off);
		if (set ? (v & mask) == mask : (v & mask) == 0) {
			return true;
		}
		delay(1);
	}
	return false;
}

static void
note(const char *fmt, ...) __printflike(1, 2);
static void
note(const char *fmt, ...)
{
	char line[200];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	SV_SAY("%s\n", line);
	size_t l = strlen(g_msg);
	if (strcmp(g_msg, "not run") == 0) {
		l = 0;
		g_msg[0] = 0;
	}
	/* relish42: when full, the oldest half goes (a later session no longer hides an earlier one's failure) */
	if (l + strlen(line) + 3 >= sizeof(g_msg)) {
		const char *cut = NULL;                         /* the kernel has no strstr */
		for (size_t i = l / 2; i + 1 < l && !cut; i++) {
			if (g_msg[i] == ';' && g_msg[i + 1] == ' ') {
				cut = g_msg + i;
			}
		}
		size_t keep = cut ? l - (size_t)(cut + 2 - g_msg) : 0;
		memmove(g_msg, "... ", 4);
		if (keep) {
			memmove(g_msg + 4, cut + 2, keep);
		}
		l = 4 + keep;
		g_msg[l] = 0;
	}
	snprintf(g_msg + l, sizeof(g_msg) - l, "%s%s", l ? "; " : "", line);
}

static bool
map_all(void)
{
	if (!g_gcc) {
		g_gcc = ml_io_map(GCC_VIDEO_PA, 0x1000);
		g_tbu = ml_io_map(GCC_TBU_PA, 0x1000);
		g_vcc = ml_io_map(VCC_PA, VCC_SZ);
		g_vidc = ml_io_map(VIDC_PA, VIDC_SZ);
	}
	return g_gcc && g_tbu && g_vcc && g_vidc;
}

static bool
branch(vm_offset_t base, uint32_t off, const char *name, bool on, bool check)
{
	uint32_t v = rd(base, off);
	wr(base, off, on ? (v | CBCR_EN) : (v & ~CBCR_EN));
	if (!check) {
		return true;
	}
	bool ok = wait_bits(base, off, CBCR_OFF, !on, 1000);
	if (!ok) {
		note("clock %s did not turn %s (cbcr %#x)", name, on ? "on" : "off", rd(base, off));
	}
	return ok;
}

static bool
gdsc(uint32_t off, const char *name, bool on)
{
	uint32_t v = rd(g_vcc, off);
	wr(g_vcc, off, on ? (v & ~GDSC_SW_COLLAPSE) : (v | GDSC_SW_COLLAPSE));
	bool ok = wait_bits(g_vcc, off, GDSC_PWR_ON, on, 5000);
	if (!ok) {
		note("GDSC %s did not power %s (gdscr %#x)", name, on ? "on" : "off", rd(g_vcc, off));
	}
	return ok;
}

/* video_pll0 (Trion) to 480 MHz: L 25 (25 x 19.2 MHz), no alpha; other words from the SM8150 table */
static bool
pll_on(void)
{
	if ((rd(g_vcc, PLL_MODE) & PLL_LOCK_DET) && (rd(g_vcc, PLL_MODE) & PLL_OUTCTRL)) {
		note("video PLL already running (mode %#x, L %u)", rd(g_vcc, PLL_MODE), rd(g_vcc, PLL_L));
		return true;
	}
	wr(g_vcc, PLL_L, 46);                           /* relish41: 19.2 MHz x 46.25 = 888 MHz (was 25: 480) */
	wr(g_vcc, PLL_ALPHA, 0x4000);                   /* .25 of 65536 */
	wr(g_vcc, PLL_CAL_L, 0x44);
	wr(g_vcc, PLL_USER, 0x00000000);
	wr(g_vcc, PLL_USER_U, 0x00000805);
	wr(g_vcc, PLL_USER_U1, 0x000000d0);
	wr(g_vcc, PLL_CONFIG, 0x20485699);
	wr(g_vcc, PLL_CONFIG_U, 0x00002267);
	wr(g_vcc, PLL_CONFIG_U1, 0x00000024);
	wr(g_vcc, PLL_TEST_U1, 0x00000020);
	wr(g_vcc, PLL_MODE, rd(g_vcc, PLL_MODE) | PLL_UPDATE_BYPASS);
	wr(g_vcc, PLL_MODE, rd(g_vcc, PLL_MODE) & ~PLL_OUTCTRL);
	wr(g_vcc, PLL_OPMODE, 0);                       /* standby */
	wr(g_vcc, PLL_MODE, rd(g_vcc, PLL_MODE) | PLL_RESET_N);
	wr(g_vcc, PLL_OPMODE, 1);                       /* run */
	if (!wait_bits(g_vcc, PLL_MODE, PLL_LOCK_DET, true, 2000)) {
		note("video PLL did not lock (mode %#x)", rd(g_vcc, PLL_MODE));
		return false;
	}
	wr(g_vcc, PLL_MODE, rd(g_vcc, PLL_MODE) | PLL_OUTCTRL);
	wr(g_vcc, PLL_USER, rd(g_vcc, PLL_USER) | 1u); /* main output */
	note("video PLL locked at 888 MHz (mode %#x)", rd(g_vcc, PLL_MODE));
	return true;
}

/* iris_clk_src: video_pll0 main / 2 = 240 MHz (the lowest of hotdogg's allowed rates) */
static bool
rcg_set(uint32_t hid)
{
	wr(g_vcc, IRIS_RCG + 4u, (1u << 8) | hid);      /* src 1 (PLL0 main); hid = 2 x divider - 1 */
	wr(g_vcc, IRIS_RCG, rd(g_vcc, IRIS_RCG) | 1u);  /* update */
	if (!wait_bits(g_vcc, IRIS_RCG, 1u, false, 1000)) {
		note("iris RCG did not take the update (cmd %#x cfg %#x)", rd(g_vcc, IRIS_RCG), rd(g_vcc, IRIS_RCG + 4u));
		return false;
	}
	return true;
}

static int
step_power(void)
{
	uint32_t tbu = rd(g_tbu, GCC_TBU_SF);
	if (tbu & 1u) {
		wr(g_tbu, GCC_TBU_SF, tbu & ~1u);           /* vote the mmnoc SF TBU on (the codec's memory path) */
	}
	if (!wait_bits(g_tbu, GCC_TBU_SF, GDSC_PWR_ON, true, 5000)) {
		note("mmnoc SF TBU not on (vote %#x)", rd(g_tbu, GCC_TBU_SF));
		return EIO;
	}
	wr(g_vcc, CBCR_XO, rd(g_vcc, CBCR_XO) | 1u);   /* video_cc_xo always on */
	if (!gdsc(GDSC_VENUS, "venus", true) || !gdsc(GDSC_VCODEC0, "vcodec0", true)) {
		return EIO;
	}
	if (!branch(g_gcc, GCC_AXIC, "gcc_video_axic", true, true) || !branch(g_gcc, GCC_AXI0, "gcc_video_axi0", true, true) ||
	    !branch(g_gcc, GCC_AXI1, "gcc_video_axi1", true, true)) {
		return EIO;
	}
	if (!pll_on() || !rcg_set(7)) {                /* relish41: 888 / 4 = 222 MHz until a session wants more */
		return EIO;
	}
	if (!branch(g_vcc, CBCR_IRIS_AHB, "iris_ahb", true, false) || !branch(g_vcc, CBCR_MVSC_CORE, "mvsc_core", true, true) ||
	    !branch(g_vcc, CBCR_MVS0_CORE, "mvs0_core", true, false)) {
		return EIO;
	}
	delay(10);
	note("power on: TBU vote %#x, GDSC venus %#x vcodec0 %#x, codec hardware version %#x, cpu status %#x",
	    rd(g_tbu, GCC_TBU_SF), rd(g_vcc, GDSC_VENUS), rd(g_vcc, GDSC_VCODEC0), rd(g_vidc, WRAP_HW_VER),
	    rd(g_vidc, WRAP_CPU_STATUS));
	return 0;
}

/*
 * relish41: the core clock follows the work. The PLL runs at 888 MHz; the iris RCG divides it glitch-free: 222 MHz
 * (/4) with Venus idle, 444 MHz (/2; SM8150's mvs0 "high" level, enough for 1440p60) while a session runs, with the
 * MMCX rail voted to TURBO first (cmd-db "mmcx.lvl", RPMh ARC) and back to SVS after. Until relish40 it ran at a fixed
 * 240 MHz with no vote of its own. kern.sweet_venus_mhz: 444 (default) or 222 (sessions stay at the idle clock).
 */
static uint32_t g_venus_mhz = 444, g_cur_mhz = 222;
SYSCTL_UINT(_kern, OID_AUTO, sweet_venus_mhz, CTLFLAG_RW | CTLFLAG_LOCKED, &g_venus_mhz, 0,
    "Venus core clock during sessions: 444 or 222 MHz (relish41)");
extern int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);
extern int sweet_cmd_db_aux(const char *res, uint16_t *out, unsigned max, unsigned *count);

static int
mmcx_write(unsigned corner)
{
	uint16_t aux[16];
	unsigned n = 0;
	int err = sweet_cmd_db_aux("mmcx.lvl", aux, 16, &n);
	if (err || !n) {
		return err ? err : ENOENT;
	}
	uint32_t off = 0, hl = n - 1;
	for (unsigned i = 0; i < n; i++) {
		if (aux[i] >= corner) {
			hl = i;
			break;
		}
	}
	for (int t = 0; t < 20; t++) {
		err = sweet_rpmh_write("mmcx.lvl", 1, &off, &hl);
		if (err != EBUSY) {
			break;
		}
		delay(500);
	}
	return err;
}

/*
 * relish56: one rail for Venus and the display: the higher of the two votes is what RPMh gets. Before, Venus dropped it
 * to SVS after a session, below what the display's own 345 MHz needs (SVS_L1, 192: its vote until it asks for more).
 */
static LCK_GRP_DECLARE(mmcx_grp, "sweet_mmcx");
static LCK_MTX_DECLARE(mmcx_lock, &mmcx_grp);
int sweet_mmcx_vote(unsigned client, unsigned corner);
int
sweet_mmcx_vote(unsigned client, unsigned corner)
{
	static unsigned votes[2] = { 0, 192 }, applied;
	int err = 0;
	if (client > 1) {
		return EINVAL;
	}
	lck_mtx_lock(&mmcx_lock);
	const unsigned old = votes[client];
	votes[client] = corner;
	const unsigned want = votes[0] > votes[1] ? votes[0] : votes[1];
	if (want != applied) {
		err = mmcx_write(want);
		if (err) {
			votes[client] = old;
		} else {
			applied = want;
		}
	}
	lck_mtx_unlock(&mmcx_lock);
	return err;
}

static int
mmcx_vote(unsigned corner)
{
	return sweet_mmcx_vote(0, corner);
}

static void
venus_speed(bool fast)
{
	uint32_t want = fast && g_venus_mhz >= 444 ? 444u : 222u;
	if (want == g_cur_mhz || !g_vcc) {
		return;
	}
	if (want == 444) {
		int e = mmcx_vote(384);                            /* TURBO before the clock goes up */
		if (e) {
			note("MMCX vote for 444 MHz failed (%d): staying at %u MHz", e, g_cur_mhz);
			return;
		}
		if (rcg_set(3)) {
			g_cur_mhz = 444;
		}
	} else {
		if (rcg_set(7)) {
			g_cur_mhz = 222;
		}
		(void)mmcx_vote(128);                              /* SVS after the clock came down */
	}
	note("core clock %u MHz", g_cur_mhz);
}

static void
step_power_off(void)
{
	if (g_cur_mhz != 222) {
		(void)rcg_set(7);
		(void)mmcx_vote(128);
		g_cur_mhz = 222;
	}
	branch(g_vcc, CBCR_MVS0_CORE, "mvs0_core", false, false);
	branch(g_vcc, CBCR_MVSC_CORE, "mvsc_core", false, false);
	branch(g_vcc, CBCR_IRIS_AHB, "iris_ahb", false, false);
	branch(g_gcc, GCC_AXI1, "gcc_video_axi1", false, false);
	branch(g_gcc, GCC_AXI0, "gcc_video_axi0", false, false);
	branch(g_gcc, GCC_AXIC, "gcc_video_axic", false, false);
	gdsc(GDSC_VCODEC0, "vcodec0", false);
	gdsc(GDSC_VENUS, "venus", false);
	note("power off: GDSC venus %#x vcodec0 %#x", rd(g_vcc, GDSC_VENUS), rd(g_vcc, GDSC_VCODEC0));
}

static uint8_t *
read_file(const char *path, size_t max, size_t *len)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	if (vnode_lookup(path, 0, &vp, ctx) != 0) {
		return NULL;
	}
	struct vnode_attr va;
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_data_size);
	if (vnode_getattr(vp, &va, ctx) != 0 || va.va_data_size == 0 || va.va_data_size > max) {
		vnode_put(vp);
		return NULL;
	}
	size_t sz = (size_t)va.va_data_size;
	uint8_t *buf = kalloc_data(sz, Z_WAITOK);
	int resid = 0;
	int err = buf ? vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)sz, 0, UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &resid,
	    vfs_context_proc(ctx)) : ENOMEM;
	vnode_put(vp);
	if (err || resid) {
		if (buf) {
			kfree_data(buf, sz);
		}
		return NULL;
	}
	*len = sz;
	return buf;
}

static int
step_firmware(void)
{
	size_t msz = 0;
	uint8_t *mdt = read_file("/usr/standalone/firmware/sweet/venus.mdt", META_SZ, &msz);
	if (!mdt || msz < 0x34 || mdt[0] != 0x7f || mdt[4] != 1) {
		note("venus.mdt missing or not ELF32");
		if (mdt) {
			kfree_data(mdt, msz);
		}
		return ENOENT;
	}
	uint32_t phoff = *(const uint32_t *)(mdt + 0x1c);
	unsigned phnum = *(const uint16_t *)(mdt + 0x2c);
	int err = 0;
	if (*(const uint16_t *)(mdt + 0x2a) != 32 || phnum > 8 || phoff + phnum * 32u > msz) {
		note("venus.mdt program headers unexpected");
		err = EINVAL;
		goto out;
	}
	uint32_t min_a = 0xffffffffu, max_a = 0;
	bool reloc = false;
	for (unsigned i = 0; i < phnum; i++) {
		const uint32_t *ph = (const uint32_t *)(mdt + phoff + 32u * i);
		if (ph[0] != 1 || (ph[6] & (7u << 24)) == (2u << 24) || !ph[5]) {
			continue;
		}
		reloc |= (ph[6] & (1u << 27)) != 0;
		min_a = MIN(min_a, ph[3]);
		max_a = MAX(max_a, (ph[3] + ph[5] + 0xfffu) & ~0xfffu);
	}
	if (min_a >= max_a || max_a - min_a > FW_SZ) {
		note("firmware extent %#x..%#x does not fit the %#x carve-out", min_a, max_a, FW_SZ);
		err = EINVAL;
		goto out;
	}
	vm_offset_t meta = ml_io_map(META_PA, META_SZ);
	vm_offset_t fw = ml_io_map(FW_PA, FW_SZ);
	if (!meta || !fw) {
		err = ENOMEM;
		goto out;
	}
	for (size_t i = 0; i + 4 <= msz; i += 4) {
		wr(meta, (uint32_t)i, *(const uint32_t *)(mdt + i));
	}
	uint64_t r = 0, st = sweet_scm_call(2, 1, 2u | (2u << 6), PAS_VENUS, META_PA, 0, &r);   /* INIT_IMAGE */
	note("PAS INIT_IMAGE: status %#llx result %#llx", st, r);
	if (st || r) {
		err = EIO;
		goto out;
	}
	if (reloc) {
		st = sweet_scm_call(2, 2, 3, PAS_VENUS, FW_PA, max_a - min_a, &r);                /* MEM_SETUP */
		note("PAS MEM_SETUP %#llx + %#x: status %#llx result %#llx", FW_PA, max_a - min_a, st, r);
		if (st || r) {
			err = EIO;
			goto out;
		}
	}
	uint32_t base = reloc ? min_a : (uint32_t)FW_PA;
	for (unsigned i = 0; i < phnum; i++) {
		const uint32_t *ph = (const uint32_t *)(mdt + phoff + 32u * i);
		if (ph[0] != 1 || (ph[6] & (7u << 24)) == (2u << 24) || !ph[4]) {
			continue;
		}
		char path[64];
		snprintf(path, sizeof(path), "/usr/standalone/firmware/sweet/venus.b%02u", i);
		size_t bsz = 0;
		uint8_t *seg = read_file(path, FW_SZ, &bsz);
		int64_t off = (int64_t)ph[3] - (int64_t)base;
		if (!seg || bsz < ph[4] || off < 0 || (uint64_t)off + ph[5] > FW_SZ) {
			note("segment %u (%s) missing, short or outside the carve-out", i, path);
			if (seg) {
				kfree_data(seg, bsz);
			}
			err = EINVAL;
			goto out;
		}
		for (uint32_t k = 0; k < ph[5]; k += 4) {       /* file bytes, then zeros up to memsz (bss) */
			uint32_t word = 0;
			if (k + 4 <= ph[4]) {
				word = *(const uint32_t *)(seg + k);
			} else if (k < ph[4]) {
				memcpy(&word, seg + k, ph[4] - k);
			}
			wr(fw, (uint32_t)off + k, word);
		}
		kfree_data(seg, bsz);
	}
	note("firmware: %u segments into %#llx (relocatable %d, extent %#x)", phnum, FW_PA, reloc, max_a - min_a);
	st = sweet_scm_call(2, 5, 1, PAS_VENUS, 0, 0, &r);                                       /* AUTH_AND_RESET */
	note("PAS AUTH_AND_RESET: status %#llx result %#llx", st, r);
	if (st || r) {
		err = EIO;
		goto out;
	}
	g_fw_up = true;
	delay(2000);
	note("after reset: cpu status %#x, ctrl status %#x, firmware version word %#x", rd(g_vidc, WRAP_CPU_STATUS),
	    rd(g_vidc, CS_CTRL_STATUS), rd(g_vidc, CS_VERSION));
out:
	kfree_data(mdt, msz);
	return err;
}

/* ---------------- stage 2 ---------------- */

static inline void
wr64(vm_offset_t base, uint32_t off, uint64_t v)
{
	volatile uint64_t *p = (volatile uint64_t *)(base + off);
	__asm__ volatile ("str %x0, [%1]" : : "r"(v), "r"(p) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

/* MEM_PROTECT_VIDEO_VAR (SIP svc 0x0c cmd 0x08): four arguments, one more than sweet_scm_call carries */
static uint64_t
scm_mp_video_var(uint32_t cp_start, uint32_t cp_size, uint32_t np_start, uint32_t np_size)
{
	register uint64_t x0 __asm__("x0") = 0x42000000u | (0x0cu << 8) | 0x08u;
	register uint64_t x1 __asm__("x1") = 4;
	register uint64_t x2 __asm__("x2") = cp_start;
	register uint64_t x3 __asm__("x3") = cp_size;
	register uint64_t x4 __asm__("x4") = np_start;
	register uint64_t x5 __asm__("x5") = np_size;
	register uint64_t x6 __asm__("x6") = 0;
	for (unsigned tries = 0; tries < 1000; tries++) {
		__asm__ volatile ("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6)
		    : : "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 != 1) {
			break;
		}
		x0 = 1;
	}
	return x0;
}

static vm_offset_t
cbp(int cb)
{
	return g_smmu + (vm_offset_t)g_smmu_npage * g_smmu_psize + (vm_offset_t)cb * g_smmu_psize;
}

static void
smmu_gsync(void)
{
	wr(g_smmu, 0x70, 0);
	for (int i = 0; i < 100000 && (rd(g_smmu, 0x74) & 1u); i++) {
		delay(1);
	}
}

static bool
smmu_map(void)
{
	if (g_smmu) {
		return true;
	}
	vm_offset_t probe = ml_io_map(SMMU_PA, 0x1000);
	if (!probe) {
		return false;
	}
	uint32_t id0 = rd(probe, 0x20), id1 = rd(probe, 0x24);
	g_smmu_nsmr = id0 & 0xffu;
	g_smmu_ncb = id1 & 0xffu;
	g_smmu_psize = (id1 >> 31) ? 0x10000u : 0x1000u;
	g_smmu_npage = 1u << (((id1 >> 28) & 7u) + 1u);
	g_smmu = ml_io_map(SMMU_PA, (vm_size_t)g_smmu_npage * g_smmu_psize * 2u);
	note("apps SMMU: %u stream match registers, %u context banks, page %#x x %u", g_smmu_nsmr, g_smmu_ncb,
	    g_smmu_psize, g_smmu_npage);
	return g_smmu != 0;
}

/* SMR matches sid? (mask bits are don't-care) */
static bool
smr_hits(uint32_t smr, uint32_t sid)
{
	uint32_t mask = (smr >> 16) & 0x7fffu, id = smr & 0x7fffu;
	return (smr >> 31) && ((id ^ sid) & ~mask & 0x7fffu) == 0;
}

static int
smmu_setup(void)
{
	if (!smmu_map()) {
		note("could not map the apps SMMU");
		return ENOMEM;
	}
	uint64_t used[4] = { 0 };
	for (uint32_t i = 0; i < g_smmu_nsmr && i < 128; i++) {
		uint32_t smr = rd(g_smmu, 0x800 + 4u * i), s2cr = rd(g_smmu, 0xc00 + 4u * i);
		if ((smr >> 31) && ((s2cr >> 16) & 3u) == 0) {
			used[(s2cr & 0xffu) / 64] |= 1ULL << ((s2cr & 0xffu) % 64);
		}
		for (unsigned k = 0; k < 4; k++) {
			if (smr_hits(smr, venus_sids[k])) {
				note("SMR%u (%#x, S2CR %#x) already routes SID %#x: left alone, not set up", i, smr, s2cr, venus_sids[k]);
				return EBUSY;
			}
		}
	}
	int cb = -1;
	vm_offset_t gr1 = g_smmu + g_smmu_psize;
	for (uint32_t c = 0; c < g_smmu_ncb && c < 256; c++) {
		uint32_t cbar = rd(gr1, 4u * c);
		if (!(used[c / 64] & (1ULL << (c % 64))) && !(rd(cbp((int)c), 0) & 1u) && (cbar == 0 || cbar == R_CBAR)) {
			cb = (int)c;
			break;
		}
	}
	if (cb < 0) {
		note("no free SMMU context bank");
		return ENOSPC;
	}
	for (unsigned k = 0; k < 4; k++) {
		g_saved[k].slot = -1;
		for (uint32_t i = 0; i < g_smmu_nsmr && i < 128 && g_saved[k].slot < 0; i++) {
			bool taken = false;
			for (unsigned j = 0; j < k; j++) {
				taken |= g_saved[j].slot == (int)i;
			}
			if (!(rd(g_smmu, 0x800 + 4u * i) >> 31) && !taken) {
				g_saved[k].slot = (int)i;
				g_saved[k].smr = rd(g_smmu, 0x800 + 4u * i);
				g_saved[k].s2cr = rd(g_smmu, 0xc00 + 4u * i);
			}
		}
		if (g_saved[k].slot < 0) {
			note("no free stream match register for SID %#x", venus_sids[k]);
			return ENOSPC;
		}
	}
	vm_offset_t b = cbp(cb);
	g_saved_cbar = rd(gr1, 4u * cb);
	g_saved_cba2r = rd(gr1, 0x800 + 4u * cb);
	g_saved_sctlr = rd(b, 0);

	/* the tables: L1 -> one L2 -> two 2 MiB blocks, IOVA = PA */
	vm_offset_t l1 = g_qb + L1_OFF, l2 = g_qb + L2_OFF;
	for (uint32_t i = 0; i < 512; i++) {
		wr64(l1, 8u * i, 0);
		wr64(l2, 8u * i, 0);
	}
	wr64(l1, 8u * (uint32_t)((g_qb_pa >> 30) & 0x1ffu), (g_qb_pa + L2_OFF) | 3ULL);
	for (uint64_t o = 0; o < QB_SIZE; o += 0x200000ULL) {
		wr64(l2, 8u * (uint32_t)(((g_qb_pa + o) >> 21) & 0x1ffu), (g_qb_pa + o) | R_BLOCK);
	}

	wr(b, 0, 0);
	wr(b, 0x58, 0xffffffffu);                                       /* FSR */
	wr64(b, 0x20, (g_qb_pa + L1_OFF) | ((uint64_t)cb << 48));     /* TTBR0, ASID = bank */
	wr64(b, 0x28, 0);
	wr(b, 0x30, R_TCR);
	wr(b, 0x10, R_TCR2);
	wr(b, 0x38, R_MAIR0);
	wr(b, 0x3c, 0);
	wr(gr1, 0x800 + 4u * cb, 1u);                                  /* CBA2R: AArch64 */
	wr(gr1, 4u * cb, R_CBAR);
	wr(b, 0x610, (uint32_t)cb);                                    /* TLBIASID */
	wr(b, 0x7f0, 0);                                               /* TLBSYNC */
	for (int i = 0; i < 100000 && (rd(b, 0x7f4) & 1u); i++) {
		delay(1);
	}
	wr(b, 0, R_SCTLR);
	for (unsigned k = 0; k < 4; k++) {
		wr(g_smmu, 0xc00 + 4u * g_saved[k].slot, (uint32_t)cb);       /* S2CR: translate in this bank */
		wr(g_smmu, 0x800 + 4u * g_saved[k].slot, 0x80000000u | venus_sids[k]);
	}
	smmu_gsync();
	g_cb = cb;
	note("SMMU bank CB%d for SIDs 0x2300..0x2360 (SMR%d..%d), %u MiB at IOVA = PA %#llx, SCTLR %#x", cb, g_saved[0].slot,
	    g_saved[3].slot, QB_SIZE >> 20, g_qb_pa, rd(b, 0));
	return 0;
}

static void
smmu_release(void)
{
	if (g_cb < 0) {
		return;
	}
	vm_offset_t b = cbp(g_cb), gr1 = g_smmu + g_smmu_psize;
	uint32_t fsr = rd(b, 0x58);
	if (fsr) {
		note("SMMU bank fault status %#x, address %#llx, syndrome %#x", fsr, (unsigned long long)rd(b, 0x60) |
		    ((unsigned long long)rd(b, 0x64) << 32), rd(b, 0x68));
	}
	for (unsigned k = 0; k < 4; k++) {
		if (g_saved[k].slot >= 0) {
			wr(g_smmu, 0x800 + 4u * g_saved[k].slot, g_saved[k].smr & ~0x80000000u);
			wr(g_smmu, 0xc00 + 4u * g_saved[k].slot, g_saved[k].s2cr);
		}
	}
	smmu_gsync();
	wr(b, 0, g_saved_sctlr);
	wr(gr1, 4u * g_cb, g_saved_cbar);
	wr(gr1, 0x800 + 4u * g_cb, g_saved_cba2r);
	note("SMMU bank CB%d given back", g_cb);
	g_cb = -1;
}

static inline uint32_t qrd(uint32_t off) { return rd(g_qb, off); }
static inline void qwr(uint32_t off, uint32_t v) { wr(g_qb, off, v); }
static uint32_t qhdr(unsigned q) { return QHDR0 + QHDR_SIZE * q; }
static uint32_t qstart(unsigned q) { return QTBL_SIZE + QSIZE * q; }

static void
print_sfr(void)
{
	char s[200];
	uint32_t n = 0;
	for (uint32_t i = 0; i + 1 < sizeof(s) && i < SFR_SIZE - 4; i += 4) {
		uint32_t w = qrd(SFR_OFF + 4 + i);
		memcpy(s + i, &w, MIN(4u, (uint32_t)sizeof(s) - 1 - i));
		n = i + 4;
	}
	s[MIN(n, sizeof(s) - 1)] = 0;
	for (unsigned i = 0; s[i]; i++) {
		if (s[i] < 0x20 || s[i] > 0x7e) {
			s[i] = '.';
		}
	}
	note("firmware SFR: \"%.120s\"", s);
}

static int
q_write(const uint32_t *w)
{
	uint32_t n = w[0] / 4u, r = qrd(qhdr(0) + QH_READ), wi = qrd(qhdr(0) + QH_WRITE);
	if (!n || r >= QWORDS || wi >= QWORDS) {
		note("command queue bad (read %u write %u)", r, wi);
		return EIO;
	}
	uint32_t room = (wi >= r) ? (QWORDS - (wi - r)) : (r - wi);
	if (room <= n) {
		note("command queue full");
		return EAGAIN;
	}
	for (uint32_t k = 0; k < n; k++) {
		qwr(qstart(0) + 4u * ((wi + k) % QWORDS), w[k]);
	}
	qwr(qhdr(0) + QH_WRITE, (wi + n) % QWORDS);
	if (qrd(qhdr(0) + QH_RX_REQ) == 1u) {
		wr(g_vidc, IC_SOFTINT, SOFTINT_H2A);                      /* doorbell */
	}
	return 0;
}

/* one packet of queue q into g_pkt: words read, 0 none, -1 error */
static int
q_read(unsigned q)
{
	uint32_t r = qrd(qhdr(q) + QH_READ), wi = qrd(qhdr(q) + QH_WRITE);
	uint32_t want_rx = q == 1u ? 1u : 0u;
	if (r == wi) {
		qwr(qhdr(q) + QH_RX_REQ, want_rx);
		return 0;
	}
	if (r >= QWORDS || wi >= QWORDS) {
		note("queue %u indexes out of range (read %u write %u)", q, r, wi);
		return -1;
	}
	uint32_t size = qrd(qstart(q) + 4u * r), n = size / 4u;
	if (!n || n > sizeof(g_pkt) / 4u) {
		note("queue %u packet of %u bytes at %u (write %u): dropped", q, size, r, wi);
		qwr(qhdr(q) + QH_READ, wi);
		return -1;
	}
	for (uint32_t k = 0; k < n; k++) {
		g_pkt[k] = qrd(qstart(q) + 4u * ((r + k) % QWORDS));
	}
	uint32_t nr = (r + n) % QWORDS;
	qwr(qhdr(q) + QH_RX_REQ, nr != wi ? 0u : want_rx);
	qwr(qhdr(q) + QH_READ, nr);
	if (qrd(qhdr(q) + QH_TX_REQ) == 1u) {
		wr(g_vidc, IC_SOFTINT, SOFTINT_H2A);
	}
	return (int)n;
}

static unsigned g_dbg_lines;

static void
drain_debug(void)
{
	for (int lim = 0; lim < 64; lim++) {
		int n = q_read(2);
		if (n <= 0) {
			break;
		}
		uint32_t len = g_pkt[4];
		if (n >= 6 && len > 0 && len < 200 && 20 + len <= g_pkt[0] && g_dbg_lines < 6) {
			char m[204];
			memcpy(m, g_pkt + 5, len);
			m[len] = 0;
			while (len && (m[len - 1] == '\n' || m[len - 1] == '\r')) {
				m[--len] = 0;
			}
			SV_SAY("FW: %s\n", m);
			g_dbg_lines++;
		}
	}
}

static int
wait_msg(uint32_t want, unsigned ms)
{
	for (unsigned t = 0; t < ms; t++) {
		if (rd(g_vidc, WRAP_INTR_STATUS) & INTR_A2HWD) {
			note("firmware watchdog (wrapper interrupt status %#x)", rd(g_vidc, WRAP_INTR_STATUS));
			print_sfr();
			return EIO;
		}
		drain_debug();
		int n;
		while ((n = q_read(1)) > 0) {
			if (g_pkt[1] == HFI_M_EVENT && n >= 4 && g_pkt[3] == HFI_EV_SYS_ERR) {
				note("firmware SYS_ERROR (%#x %#x)", n > 4 ? g_pkt[4] : 0, n > 5 ? g_pkt[5] : 0);
				print_sfr();
				return EIO;
			}
			if (g_pkt[1] == want) {
				return 0;
			}
		}
		if (n < 0) {
			note("message queue corrupt");
			return EIO;
		}
		delay(1000);
	}
	note("no HFI message %#x after %u ms", want, ms);
	return ETIMEDOUT;
}

static int
hfi_init(void)
{
	for (uint32_t i = 0; i < QB_SHARED; i += 4) {
		qwr(i, 0);
	}
	/* the queue table: header, then three queue headers (0 command, 1 message, 2 debug) */
	qwr(0x00, 0);
	qwr(0x04, QTBL_SIZE);
	qwr(0x08, QHDR0);
	qwr(0x0c, QHDR_SIZE);
	qwr(0x10, 3);
	qwr(0x14, 3);
	static const char name[16] = "msm_v4l2_vidc";
	for (unsigned i = 0; i < 16; i += 4) {
		uint32_t w;
		memcpy(&w, name + i, 4);
		qwr(0x20 + i, w);
	}
	for (unsigned q = 0; q < 3; q++) {
		uint32_t h = qhdr(q);
		qwr(h + 0x00, 1);                                         /* status: active */
		qwr(h + 0x04, (uint32_t)(g_qb_pa + qstart(q)));           /* start address (IOVA) */
		qwr(h + 0x08, 0x01010000u | q);                           /* type */
		qwr(h + 0x0c, QWORDS);                                    /* size in words */
		qwr(h + 0x18, 1);
		qwr(h + 0x1c, 1);
		qwr(h + 0x20, q == 2u ? 0u : 1u);                         /* rx request */
	}
	qwr(SFR_OFF, SFR_SIZE);
	uint32_t a = (uint32_t)g_qb_pa;
	wr(g_vidc, CS_UC_ADDR, a);
	wr(g_vidc, CS_UC_SIZE, QB_SHARED);
	wr(g_vidc, CS_QTBL_ADDR, a);
	wr(g_vidc, CS_QTBL_INFO, 1);
	wr(g_vidc, CS_SFR_ADDR, a + SFR_OFF);
	wr(g_vidc, CS_VMIMSG, a);
	wr(g_vidc, CS_VMIMSGAG0, a);
	wr(g_vidc, CS_VMIMSGAG1, QB_SHARED);
	wr(g_vidc, CS_CTRL_INIT, 1);
	uint32_t st = 0;
	for (unsigned t = 0; t < 1000; t++) {
		st = rd(g_vidc, CS_CTRL_STATUS);
		if (st & (ST_INIT | ST_ERROR)) {
			break;
		}
		delay(1000);
	}
	if (!(st & ST_INIT) || (st & ST_ERROR)) {
		note("CTRL_INIT not taken: ctrl status %#x, cpu status %#x", st, rd(g_vidc, WRAP_CPU_STATUS));
		print_sfr();
		return EIO;
	}
	note("CTRL_INIT taken: ctrl status %#x", st);
	uint32_t sys_init[3] = { 12, HFI_SYS_INIT, 1 };
	int err = q_write(sys_init);
	if (!err) {
		err = wait_msg(HFI_M_SYS_INIT, 1000);
	}
	if (err || g_pkt[2] != 0) {
		note("SYS_INIT failed (error %d, firmware status %#x)", err, err ? 0 : g_pkt[2]);
		return err ? err : EIO;
	}
	note("SYS_INIT done");
	uint32_t dbg[7] = { 28, HFI_SYS_SPROP, 1, 1, 0x18, 1, 0 };     /* debug config: errors and fatal */
	(void)q_write(dbg);
	uint32_t ver[4] = { 16, HFI_SYS_GPROP, 1, 6 };                 /* image version */
	if (q_write(ver) == 0 && wait_msg(HFI_M_SYS_PROP, 1000) == 0 && g_pkt[0] >= 16 + 64 && g_pkt[3] == 6u) {
		char v[129];
		memcpy(v, g_pkt + 4, 128);
		v[128] = 0;
		for (int k = 0; k < 128 && v[k]; k++) {
			if (v[k] < 0x20 || v[k] > 0x7e) {
				v[k] = ' ';
			}
		}
		note("firmware version: %.100s", v);
	}
	return 0;
}

static int
step_stage2(void)
{
	if (!g_qb) {
		if (sweet_gpu_pool_alloc_below(QB_SIZE, QB_SIZE, 0x100000000ULL, &g_qb_pa)) {
			note("no 4 MiB of low memory for the queues");
			return ENOMEM;
		}
		g_qb = ml_io_map(g_qb_pa, QB_SIZE);
		if (!g_qb) {
			sweet_gpu_pool_free(g_qb_pa, QB_SIZE);
			return ENOMEM;
		}
		note("queue block %#llx (4 MiB, low GPU pool)", g_qb_pa);
	}
	int err = step_power();
	if (!err) {
		err = smmu_setup();
	}
	if (!err) {
		wr(g_vidc, WRAP_CGCDIS, 0);
		wr(g_vidc, WRAP_CLKCFG, 0);
		err = step_firmware();
	}
	if (!err) {
		uint64_t st = scm_mp_video_var(0, CP_SIZE, CP_NP_START, CP_NP_SIZE);
		note("MEM_PROTECT_VIDEO_VAR: status %#llx", st);
		err = st ? EIO : 0;
	}
	if (!err) {
		err = hfi_init();
	}
	return err;
}

/* ---------------- stage 3 (2026-12-21c): an H.264 decode test in the kernel ----------------
 * kern.sweet_venus_step=5 (after 4): decodes /var/tmp/venus-test.264 (Annex B H.264), up to 30 frames, and writes
 * the first decoded picture (NV12, linear: stride x scanlines luma, then interleaved chroma) to
 * /var/tmp/venus-frame0.nv12; the state line says its size. Buffers come from a 96 MiB low-memory window (GPU pool,
 * IOVA = PA in the same SMMU bank, 2 MiB blocks) with a bump allocator, mapped uncached on the CPU (no cache upkeep).
 * Session sequence after ios-redfin's sv_dec_start_hfi (MIT): SESSION_INIT, frame size / formats (DPB NV12_UBWC,
 * OPB NV12 linear through MULTI_STREAM), buffer requirements, internal buffers, LOAD_RESOURCES, START, FTB / ETB,
 * then FLUSH, STOP, RELEASE_RESOURCES, the internal buffers back, SESSION_END. Step 3 frees the window.
 */
#define SESS_ID          0x76656e75u
#define HFI_SESS_INIT    0x10007u
#define HFI_SESS_END     0x10008u
#define HFI_M_SINIT      0x20006u
#define HFI_M_SEND       0x20007u
#define HFI_S_SET_PROP   0x11001u
#define HFI_S_SET_BUFS   0x11002u
#define HFI_S_LOAD       0x211001u
#define HFI_S_START      0x211002u
#define HFI_S_STOP       0x211003u
#define HFI_S_ETB        0x211004u
#define HFI_S_FTB        0x211005u
#define HFI_S_FLUSH      0x211008u
#define HFI_S_GET_PROP   0x211009u
#define HFI_S_REL_BUFS   0x21100bu
#define HFI_S_REL_RES    0x21100cu
#define HFI_S_CONTINUE   0x21100du
#define HFI_M_LOAD       0x221001u
#define HFI_M_START      0x221002u
#define HFI_M_STOP       0x221003u
#define HFI_M_FLUSH      0x221006u
#define HFI_M_EBD        0x221007u
#define HFI_M_FBD        0x221008u
#define HFI_M_PROP       0x221009u
#define HFI_M_RELRES     0x22100au
#define HFI_M_RELBUF     0x22100cu
#define P_FRAME_SIZE     0x1001u
#define P_FMT_SEL        0x1003u
#define P_WORK_MODE      0x1015u
#define P_WORK_ROUTE     0x1017u
#define P_MULTI_STREAM   0x1003001u
#define P_OUTPUT_ORDER   0x1203005u
#define ORDER_DECODE     0x1000002u
#define P_BUF_COUNT      0x201001u
#define P_BUF_SIZE_MIN   0x20100cu
#define P_BUF_REQ        0x202001u
#define DOMAIN_DEC       2u
#define CODEC_H264       2u
#define CODEC_HEVC       0x2000u
#define B_INPUT          1u
#define B_OUTPUT         2u
#define B_OUTPUT2        3u
#define F_EOS            0x1u
#define F_EOF            0x10u
#define F_READONLY       0x200u
#define F_DROP           0x20000000u
#define FLUSH_ALL        0x1000004u
#define CF_NV12          2u
#define CF_NV12_UBWC     0x8002u
#define EV_SESS_ERR      2u
#define EV_SEQ_CHG       0x1000003u
#define EV_REL_REF       0x1000006u

struct vbuf {
	uint32_t iova, size;
	int fw;
	vm_offset_t va;                              /* relish39: CPU mapping (inputs and pictures only), else 0 */
};
static struct {
	uint32_t req[16][8];
	int nreq;
	struct vbuf in[8], dpb[16], opb[16], intl[16];
	uint32_t intl_type[16];
	int nin, ndpb, nopb, nintl;
	int err, frames, eos, reconfig, ebds;
	uint32_t w, h, ystride, yscan;
	bool saved;
	uint32_t saved_len;
	/* relish35: the user client's session */
	bool uc;                                     /* pictures wait in ready[] for RECV instead of going back at once */
	bool open;                                   /* the HFI session is open */
	struct {
		int opb;
		uint32_t filled, flags, pic;
		uint32_t off, seq;                       /* relish41: encoder output (bitstream at off, filled bytes) */
		bool enc;
		uint64_t pts;
	} ready[16];
	int rh, rn;
	uint32_t hint_w, hint_h, aus, out;
	uint32_t cx, cy, cw, ch;                     /* relish36: the visible picture (SPS crop) */
	bool hevc;                                   /* relish38 */
	uint32_t cred[16];                           /* relish38: IOSurface ids the client lent for pictures */
	int cred_h, cred_n;
	uint32_t placed, copied;
	/* relish41: encoder */
	bool enc;
	uint32_t enc_qi, enc_qp, enc_fps_q16, enc_isz, enc_sent, enc_out, enc_cfg;
	struct {
		uint32_t tag, seq;
		uint64_t pts;
	} etag[32];
	uint32_t etag_next;
	bool eos_sent, eos_told, err_told;
} ds;

/*
 * relish38: the decode buffers live in up to 3 windows of low memory (GPU pool, below venus_ns's IOVA ceiling),
 * each inside one 1 GiB and mapped IOVA = PA with 2 MiB blocks; sized from the firmware's buffer requirements once
 * the session knows them (a 4K session needs ~450 MiB, more than one free low range holds). Level-2 tables: the queue
 * block's 1 GiB uses L2_OFF, two more 1 GiB regions use L2B_OFF / L2C_OFF.
 */
#define L2B_OFF          0x3fd000u
#define L2C_OFF          0x3fc000u
#define WIN_LIMIT        0xe0000000ULL   /* venus_ns's IOVA pool ends here (0x25800000 + 0xba800000) */
#define NWIN             3
static struct {
	uint64_t pa;
	uint32_t size, used;
} g_win[NWIN];
/*
 * relish39: only the buffers the CPU touches (inputs, pictures) get a kernel mapping, each its own: relish38 mapped
 * whole windows (~500 MiB for a 4K session) and the phone rebooted while setting up the first 4K session.
 */
#define NMAP             32
static struct {
	vm_offset_t va;
	uint32_t size;
} g_map[NMAP];
static uint64_t g_l2_gib[2] = { ~0ULL, ~0ULL };  /* the 1 GiB each spare level-2 table serves */

static vm_offset_t
l2_for(uint64_t pa, bool take)
{
	uint64_t gib = pa >> 30;
	if (gib == (g_qb_pa >> 30)) {
		return g_qb + L2_OFF;
	}
	static const uint32_t offs[2] = { L2B_OFF, L2C_OFF };
	for (int t = 0; t < 2; t++) {
		if (g_l2_gib[t] == gib) {
			return g_qb + offs[t];
		}
	}
	for (int t = 0; take && t < 2; t++) {
		if (g_l2_gib[t] == ~0ULL) {
			g_l2_gib[t] = gib;
			for (uint32_t e = 0; e < 512; e++) {
				wr64(g_qb + offs[t], 8u * e, 0);
			}
			wr64(g_qb + L1_OFF, 8u * (uint32_t)(gib & 0x1ffu), (g_qb_pa + offs[t]) | 3ULL);
			return g_qb + offs[t];
		}
	}
	return 0;
}

static void
smmu_tlbi(void)
{
	__builtin_arm_dsb(0xf);
	vm_offset_t b = cbp(g_cb);
	wr(b, 0x610, (uint32_t)g_cb);                          /* TLBIASID */
	wr(b, 0x7f0, 0);                                       /* TLBSYNC */
	for (int i = 0; i < 100000 && (rd(b, 0x7f4) & 1u); i++) {
		delay(1);
	}
}

static void
win_release(void)
{
	bool any = false;
	for (int m = 0; m < NMAP; m++) {
		if (g_map[m].va) {
			/* relish40: whole kernel pages (16 KiB here): pmap_remove panics on a range that is not page aligned
			 * (relish39: "invalid address range ...3000", a 4 KiB-aligned buffer's mapping) */
			vm_offset_t va = trunc_page(g_map[m].va);
			ml_io_unmap(va, round_page(g_map[m].va + g_map[m].size) - va);
			g_map[m].va = 0;
		}
	}
	for (int w = 0; w < NWIN; w++) {
		if (!g_win[w].size) {
			continue;
		}
		any = true;
		if (g_cb >= 0) {
			vm_offset_t l2 = l2_for(g_win[w].pa, false);
			for (uint64_t o = 0; l2 && o < g_win[w].size; o += 0x200000ULL) {
				wr64(l2, 8u * (uint32_t)(((g_win[w].pa + o) >> 21) & 0x1ffu), 0);
			}
		}
		sweet_gpu_pool_free(g_win[w].pa, g_win[w].size);
		bzero(&g_win[w], sizeof(g_win[w]));
	}
	if (any && g_cb >= 0) {
		static const uint32_t offs[2] = { L2B_OFF, L2C_OFF };
		for (int t = 0; t < 2; t++) {
			if (g_l2_gib[t] != ~0ULL) {
				wr64(g_qb + L1_OFF, 8u * (uint32_t)(g_l2_gib[t] & 0x1ffu), 0);
				wr64(g_qb + offs[t], 0, 0);
			}
			g_l2_gib[t] = ~0ULL;
		}
		smmu_tlbi();                                           /* nothing left pointing at the windows */
	}
	g_l2_gib[0] = g_l2_gib[1] = ~0ULL;
}

/* one window of (up to) size bytes, at least min: the largest that fits, in 32 MiB steps */
static int
win_add(uint32_t size, uint32_t min)
{
	int w = 0;
	while (w < NWIN && g_win[w].size) {
		w++;
	}
	if (w == NWIN) {
		return ENOSPC;
	}
	uint64_t pa = 0;
	uint32_t got = 0;
	for (uint32_t try = size; try >= min && try >= 0x200000u; try = try > 0x2000000u ? try - 0x2000000u : 0) {
		if (sweet_gpu_pool_alloc_below(try, 0x200000ULL, WIN_LIMIT, &pa) == 0) {
			if ((pa >> 30) == ((pa + try - 1) >> 30) && pa >= CP_SIZE && l2_for(pa, true)) {
				got = try;
				break;
			}
			sweet_gpu_pool_free(pa, try);
		}
		if (try <= 0x2000000u) {
			break;
		}
	}
	if (!got) {
		return ENOMEM;
	}
	vm_offset_t l2 = l2_for(pa, true);
	for (uint64_t o = 0; o < got; o += 0x200000ULL) {
		wr64(l2, 8u * (uint32_t)(((pa + o) >> 21) & 0x1ffu), (pa + o) | R_BLOCK);
	}
	g_win[w].pa = pa;
	g_win[w].size = got;
	g_win[w].used = 0;
	return 0;
}

/* windows for need bytes in all (a fresh set each session) */
static int
win_setup(uint64_t need)
{
	need = (need + 0x1fffffULL) & ~0x1fffffULL;
	win_release();
	uint64_t have = 0;
	while (have < need) {
		uint32_t want = (uint32_t)MIN(need - have, 0x1c000000ULL);    /* at most 448 MiB per window */
		if (win_add(want, MIN(want, 0x4000000u)) != 0) {
			note("no low memory for the decode buffers: %llu of %llu MiB", have >> 20, need >> 20);
			win_release();
			return ENOMEM;
		}
		have = 0;
		for (int w = 0; w < NWIN; w++) {
			have += g_win[w].size;
		}
	}
	smmu_tlbi();
	char line[160];
	int n = snprintf(line, sizeof(line), "decode windows for %llu MiB:", need >> 20);
	for (int w = 0; w < NWIN && n > 0 && n < (int)sizeof(line); w++) {
		if (g_win[w].size) {
			n += snprintf(line + n, sizeof(line) - (size_t)n, " %#llx+%u MiB", g_win[w].pa, g_win[w].size >> 20);
		}
	}
	note("%s (IOVA = PA)", line);
	return 0;
}

/* a picture the codec wrote: drop any (clean, possibly stale) CPU lines over it before reading */
static const uint8_t *
win_inval(const struct vbuf *b, uint32_t len)
{
	FlushPoC_DcacheRegion(b->va, MIN(len, b->size));
	__builtin_arm_dsb(0xf);
	return (const uint8_t *)b->va;
}

static uint32_t
win_used(void)
{
	uint32_t u = 0;
	for (int w = 0; w < NWIN; w++) {
		u += g_win[w].used;
	}
	return u;
}

/* cpu: the kernel reads or writes it (an input or a picture): mapped cacheable, with cache upkeep by hand (inputs
 * cleaned to PoC before ETB, pictures invalidated before reading); not ml_io_map, whose mappings are permanent */
static int
vb_alloc(struct vbuf *v, uint32_t size, bool cpu)
{
	/* relish40: every buffer on a kernel page boundary (16 KiB), so a CPU mapping starts and ends on whole pages */
	size = (uint32_t)round_page(size);
	for (int w = 0; size && w < NWIN; w++) {
		g_win[w].used = (uint32_t)round_page(g_win[w].used);
		if (g_win[w].size && g_win[w].used + size <= g_win[w].size) {
			uint64_t pa = g_win[w].pa + g_win[w].used;
			v->va = 0;
			if (cpu) {
				int m = 0;
				while (m < NMAP && g_map[m].va) {
					m++;
				}
				vm_offset_t va = m < NMAP ? ml_io_map_unmappable(pa, size, VM_WIMG_DEFAULT) : 0;
				if (!va) {
					note("no kernel mapping for a %u KiB buffer", size >> 10);
					return ENOMEM;
				}
				FlushPoC_DcacheRegion(va, size);
				g_map[m].va = va;
				g_map[m].size = size;
				v->va = va;
			}
			v->iova = (uint32_t)pa;
			v->size = size;
			v->fw = 0;
			g_win[w].used += size;
			return 0;
		}
	}
	note("decode windows full (%u used, %u more)", win_used(), size);
	return ENOMEM;
}

static int
sess_cmd(uint32_t type)
{
	uint32_t c[3] = { 12, type, SESS_ID };
	return q_write(c);
}

static void dec_pkt(int n);
static void enc_pkt(int n);

/* process messages for up to ms; 0 once `want` came (0: just drain), ETIMEDOUT, or EIO */
static int
pump(uint32_t want, unsigned ms)
{
	for (unsigned t = 0; t <= ms; t++) {
		if (rd(g_vidc, WRAP_INTR_STATUS) & INTR_A2HWD) {
			note("firmware watchdog");
			print_sfr();
			return EIO;
		}
		drain_debug();
		int n;
		while ((n = q_read(1)) > 0) {
			if (g_pkt[1] == HFI_M_EVENT && n >= 4 && g_pkt[3] == HFI_EV_SYS_ERR) {
				note("firmware SYS_ERROR (%#x %#x)", n > 4 ? g_pkt[4] : 0, n > 5 ? g_pkt[5] : 0);
				print_sfr();
				return EIO;
			}
			uint32_t type = g_pkt[1];
			if (ds.enc) {
				enc_pkt(n);
			} else {
				dec_pkt(n);
			}
			if (want && type == want) {
				return 0;
			}
		}
		if (n < 0) {
			return EIO;
		}
		if (t < ms) {
			delay(1000);
		}
	}
	return want ? ETIMEDOUT : 0;
}

static int
set_prop(uint32_t prop, uint32_t a, uint32_t b, uint32_t c, unsigned n)
{
	uint32_t p[8] = { 20 + 4 * n, HFI_S_SET_PROP, SESS_ID, 1, prop, a, b, c };
	if (q_write(p) || pump(0, 20) || ds.err) {
		note("property %#x refused (session error %#x)", prop, ds.err);
		return EIO;
	}
	return 0;
}

static int
get_bufreq(void)
{
	uint32_t g[5] = { 20, HFI_S_GET_PROP, SESS_ID, 1, P_BUF_REQ };
	if (q_write(g) || pump(HFI_M_PROP, 1000) || g_pkt[0] < 20 + 32 || g_pkt[4] != P_BUF_REQ) {
		note("no buffer requirements");
		return EIO;
	}
	ds.nreq = (int)MIN((g_pkt[0] - 20u) / 32u, 16u);
	for (int i = 0; i < ds.nreq; i++) {
		memcpy(ds.req[i], g_pkt + 5 + 8 * i, 32);
	}
	return 0;
}

static uint32_t *
req_of(uint32_t type)
{
	for (int i = 0; i < ds.nreq; i++) {
		if (ds.req[i][0] == type) {
			return ds.req[i];
		}
	}
	return NULL;
}

static int
buf_cmd(uint32_t type, uint32_t iova, uint32_t size, int release)
{
	int out = type == B_OUTPUT || type == B_OUTPUT2;
	uint32_t p[10] = { out ? 40u : 36u, release ? HFI_S_REL_BUFS : HFI_S_SET_BUFS, SESS_ID, type, size, 0,
		           release ? 1u : size, 1, iova, 0 };
	return q_write(p);
}

static int
ftb(uint32_t stream, struct vbuf *b)
{
	uint32_t p[11] = { 44, HFI_S_FTB, SESS_ID, stream, 0, b->size, 0, b->iova, b->iova, 0, 0 };
	b->fw = 1;
	return q_write(p);
}

static struct vbuf *
find_buf(struct vbuf *v, int n, uint32_t iova)
{
	for (int i = 0; i < n; i++) {
		if (v[i].iova == iova) {
			return &v[i];
		}
	}
	return NULL;
}

static void
save_frame(struct vbuf *b, uint32_t filled)
{
	uint32_t need = ds.ystride * ds.yscan * 3u / 2u, len = MIN(need, b->size);
	uint8_t *buf = kalloc_data(len, Z_WAITOK);
	if (!buf) {
		return;
	}
	memcpy(buf, win_inval(b, len), len);
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int err = vnode_open("/var/tmp/venus-frame0.nv12", O_CREAT | O_TRUNC | FWRITE, 0644, 0, &vp, ctx);
	if (!err) {
		int resid = 0;
		err = vn_rdwr(UIO_WRITE, vp, (caddr_t)buf, (int)len, 0, UIO_SYSSPACE, IO_SYNC, vfs_context_ucred(ctx), &resid,
		    vfs_context_proc(ctx));
		vnode_close(vp, FWRITE, ctx);
	}
	kfree_data(buf, len);
	ds.saved = err == 0;
	ds.saved_len = len;
	note("first picture (%u bytes filled): /var/tmp/venus-frame0.nv12, %ux%u, stride %u, scanlines %u (%s)", filled,
	    ds.w, ds.h, ds.ystride, ds.yscan, err ? "write failed" : "written");
}

static void
dec_pkt(int n)
{
	uint32_t *p = g_pkt;
	if (p[1] == HFI_M_EBD && n >= 10) {
		struct vbuf *b = find_buf(ds.in, ds.nin, p[7]);
		if (b) {
			b->fw = 0;
		}
		ds.ebds++;
	} else if (p[1] == HFI_M_FBD && n >= 25) {
		bool frame = p[3] == 1u;
		struct vbuf *b = frame ? find_buf(ds.opb, ds.nopb, p[23]) : find_buf(ds.dpb, ds.ndpb, p[23]);
		if (b) {
			b->fw = 0;
		}
		bool held = false;
		if (frame && b && p[13] && !(p[8] & F_DROP)) {
			if (ds.uc && ds.rn < 16) {
				int k = (ds.rh + ds.rn) % 16;
				ds.ready[k].enc = false;
				ds.ready[k].opb = (int)(b - ds.opb);
				ds.ready[k].filled = p[13];
				ds.ready[k].flags = p[8];
				ds.ready[k].pic = p[22];
				ds.ready[k].pts = ((uint64_t)p[6] << 32) | p[7];
				ds.rn++;
				held = true;
			} else if (!ds.uc && ds.frames == 0) {
				save_frame(b, p[13]);
			}
			ds.frames++;
		}
		if (p[8] & F_EOS) {
			ds.eos = 1;
		}
		if (b && !held && !(p[8] & F_READONLY) && !ds.eos) {
			(void)ftb(frame ? 1u : 0u, b);
		}
	} else if (p[1] == HFI_M_EVENT && n >= 6) {
		if (p[3] == EV_SESS_ERR) {
			if (p[4] != 0x1012u && p[4] != 0x1013u) {
				note("decode session error %#x (%#x)", p[4], p[5]);
				ds.err = (int)p[4];
			}
		} else if (p[3] == EV_SEQ_CHG) {
			ds.reconfig = 1;
			note("sequence changed event (%#x)", p[4]);
		} else if (p[3] == EV_REL_REF && n >= 9) {
			struct vbuf *b = find_buf(ds.opb, ds.nopb, p[6]);
			if (b && !b->fw && !ds.eos) {
				(void)ftb(1u, b);
			}
		}
	}
}

/* H.264 Annex B: the next access unit [*start, *end) from pos; false at the end */
static bool
next_au(const uint8_t *s, size_t len, size_t pos, size_t *start, size_t *end)
{
	size_t i = pos;
	while (i + 3 <= len && !(s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1)) {
		i++;
	}
	if (i + 3 > len) {
		return false;
	}
	*start = i > 0 && s[i - 1] == 0 ? i - 1 : i;
	bool seen_vcl = false;
	size_t j = i;
	while (j + 3 <= len) {
		if (s[j] == 0 && s[j + 1] == 0 && s[j + 2] == 1 && j + 3 < len) {
			uint8_t t = s[j + 3] & 0x1fu;
			bool vcl = t == 1 || t == 5;
			bool first_slice = vcl && j + 4 < len && (s[j + 4] & 0x80u);
			if (seen_vcl && (t == 9 || t == 7 || t == 8 || t == 6 || first_slice)) {
				*end = s[j - 1] == 0 ? j - 1 : j;
				return true;
			}
			seen_vcl |= vcl;
			j += 3;
			continue;
		}
		j++;
	}
	*end = len;
	return true;
}

static int
etb(const uint8_t *au, uint32_t len, bool eos, uint32_t seq, uint64_t pts, bool user)
{
	struct vbuf *b = NULL;
	for (int i = 0; i < ds.nin && !b; i++) {
		if (!ds.in[i].fw) {
			b = &ds.in[i];
		}
	}
	if (!b) {
		return EAGAIN;
	}
	uint32_t fill = 0, fl = eos ? F_EOS : F_EOF;
	if (!eos) {
		if (len > b->size) {
			return E2BIG;
		}
		void *dst = (void *)b->va;
		if (user) {
			if (copyin((user_addr_t)(uintptr_t)au, dst, len)) {
				return EFAULT;
			}
		} else {
			memcpy(dst, au, len);
		}
		CleanPoC_DcacheRegion((vm_offset_t)dst, len);
		fill = len;
	}
	__builtin_arm_dsb(0xf);
	uint32_t e[15] = { 60, HFI_S_ETB, SESS_ID, (uint32_t)(pts >> 32), (uint32_t)pts, fl, 0, 0, 0, b->size, fill, seq + 1u,
		           b->iova, 0, 0 };
	b->fw = 1;
	return q_write(e);
}

/*
 * 2026-12-24: pictures come back in decode order, each as soon as it is decoded, as Apple's decoders give them to
 * VideoToolbox (whoever shows them sorts by time stamp). In the firmware's default, display order, it holds pictures
 * back until enough follow. WebKit sends one frame and waits for its picture before the next: both waited for each
 * other, and YouTube in Safari stayed black until leaving the page flushed the decoder.
 * kern.sweet_venus_order=0: display order from the next session on (the CRC test clips are in that order).
 */
static int g_venus_order = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_order, CTLFLAG_RW | CTLFLAG_LOCKED, &g_venus_order, 0,
    "Venus: 1 = decoded pictures in decode order, at once; 0 = display order, held back");

static int
dec_order(void)
{
	if (!g_venus_order) {
		return 0;
	}
	uint32_t p[6] = { 24, HFI_S_SET_PROP, SESS_ID, 1, P_OUTPUT_ORDER, ORDER_DECODE };
	if (q_write(p) || pump(0, 20)) {
		return EIO;
	}
	if (ds.err) {
		note("decode order refused by the firmware (%#x): display order, players that wait for each picture stall", ds.err);
		ds.err = 0;
	} else {
		note("pictures in decode order, not held back");
	}
	return 0;
}

static int
dec_open(uint32_t w, uint32_t h, bool hevc)
{
	ds.w = w;
	ds.h = h;
	ds.ystride = (w + 127u) & ~127u;
	ds.yscan = (h + 31u) & ~31u;
	/* relish43: late messages of the previous session (same session id) are drained, not taken as this one's errors:
	 * a decode right after an encode failed on the encoder's close-time errors (0x1004) */
	(void)pump(0, 5);
	ds.err = 0;
	uint32_t si[5] = { 20, HFI_SESS_INIT, SESS_ID, DOMAIN_DEC, hevc ? CODEC_HEVC : CODEC_H264 };
	if (q_write(si) || pump(HFI_M_SINIT, 1000) || g_pkt[3] != 0) {
		note("SESSION_INIT failed (%#x)", g_pkt[3]);
		return EIO;
	}
	ds.open = true;
	note("decode session open (%ux%u)", w, h);
	venus_speed(true);
	if (set_prop(P_FRAME_SIZE, B_INPUT, w, h, 3) || set_prop(P_FMT_SEL, B_OUTPUT, CF_NV12_UBWC, 0, 2) ||
	    set_prop(P_MULTI_STREAM, B_OUTPUT2, 1, 0, 2) || set_prop(P_MULTI_STREAM, B_OUTPUT, 0, 0, 2) ||
	    set_prop(P_FRAME_SIZE, B_OUTPUT2, w, h, 3) || set_prop(P_FMT_SEL, B_OUTPUT2, CF_NV12, 0, 2) || dec_order() || get_bufreq()) {
		return EIO;
	}
	uint32_t *ri = req_of(B_INPUT);
	int nin = (ri && (int)ri[5] > 4) ? (int)MIN(ri[5], 8u) : 4;
	if (set_prop(P_BUF_COUNT, B_INPUT, (uint32_t)nin, (uint32_t)nin, 3) ||
	    set_prop(P_WORK_MODE, w * h <= 1280u * 720u ? 1u : 2u, 0, 0, 1) || set_prop(P_WORK_ROUTE, 2u, 0, 0, 1) ||
	    get_bufreq()) {
		return EIO;
	}
	static const uint32_t itypes[5] = { 6, 7, 8, 4, 5 };            /* scratch, scratch 1, scratch 2, persist 1, persist */
	/* relish38: every buffer's size and count first, then windows for exactly that */
	uint32_t *ro = req_of(B_OUTPUT), *r2 = req_of(B_OUTPUT2);
	if (!ro || !ro[1] || !r2 || !r2[1]) {
		note("no output buffer requirements");
		return EIO;
	}
	ri = req_of(B_INPUT);
	uint32_t isz = MAX(ri && ri[1] ? ri[1] : 0u, w * h > 1920u * 1088u ? 0x400000u : 0x200000u);
	int nd = (int)MIN(MAX(MAX(8u, ro[3]), ro[4]), 16u), no = (int)MIN(MAX(MAX(8u, r2[3]), r2[4]), 16u);
	uint32_t osz = MAX(r2[1], (ds.ystride * ds.yscan * 3u / 2u + 0xfffu) & ~0xfffu);
	uint32_t big = MAX(MAX(isz, ro[1]), osz);              /* a buffer never spans two windows: slack for 3 tails */
	uint64_t need = (uint64_t)nin * round_page(isz) + (uint64_t)nd * round_page(ro[1]) + (uint64_t)no * round_page(osz);
	for (unsigned t = 0; t < 5; t++) {
		uint32_t *r = req_of(itypes[t]);
		uint32_t cnt = (r && r[1]) ? (r[5] ? r[5] : r[3]) : 0;
		need += (uint64_t)cnt * round_page(r ? r[1] : 0);
		big = MAX(big, r ? r[1] : 0);
	}
	note("needs: DPB %u x %u (hold %u, min %u, actual %u), OPB %u x %u (hold %u, min %u, actual %u), %llu MiB in all",
	    (unsigned)nd, ro[1], ro[3], ro[4], ro[5], (unsigned)no, osz, r2[3], r2[4], r2[5], need >> 20);
	sweet_log_sync(300);                                   /* relish39: on disk before the big allocation (kern.sweet_log_prev) */
	if (win_setup(need + 3ull * round_page(big))) {
		return ENOMEM;
	}
	for (unsigned t = 0; t < 5; t++) {
		uint32_t *r = req_of(itypes[t]);
		uint32_t cnt = (r && r[1]) ? (r[5] ? r[5] : r[3]) : 0;
		for (uint32_t i = 0; i < cnt && ds.nintl < 16; i++) {
			if (vb_alloc(&ds.intl[ds.nintl], r[1], false) || buf_cmd(itypes[t], ds.intl[ds.nintl].iova, r[1], 0)) {
				return ENOMEM;
			}
			ds.intl[ds.nintl].size = r[1];
			ds.intl_type[ds.nintl++] = itypes[t];
		}
	}
	if (pump(0, 20) || ds.err) {
		return EIO;
	}
	for (int i = 0; i < nin; i++) {
		if (vb_alloc(&ds.in[i], isz, true)) {
			return ENOMEM;
		}
		ds.nin++;
	}
	if (set_prop(P_BUF_SIZE_MIN, B_OUTPUT, ro[1], 0, 2) || set_prop(P_BUF_COUNT, B_OUTPUT, (uint32_t)nd, (uint32_t)nd, 3) ||
	    set_prop(P_BUF_SIZE_MIN, B_OUTPUT2, osz, 0, 2) || set_prop(P_BUF_COUNT, B_OUTPUT2, (uint32_t)no, (uint32_t)no, 3)) {
		return EIO;
	}
	for (int i = 0; i < nd; i++) {
		if (vb_alloc(&ds.dpb[i], ro[1], false)) {
			return ENOMEM;
		}
		ds.ndpb++;
	}
	for (int i = 0; i < no; i++) {
		if (vb_alloc(&ds.opb[i], osz, true)) {
			return ENOMEM;
		}
		ds.nopb++;
	}
	note("buffers: %d internal, %d input x %u, %d DPB x %u, %d OPB x %u (%u MiB of the window)", ds.nintl, nin, isz, nd,
	    ro[1], no, osz, win_used() >> 20);
	if (sess_cmd(HFI_S_LOAD) || pump(HFI_M_LOAD, 1000)) {
		note("LOAD_RESOURCES not answered");
		return EIO;
	}
	if (sess_cmd(HFI_S_START) || pump(HFI_M_START, 1000) || ds.err) {
		note("START not answered");
		return EIO;
	}
	for (int i = 0; i < ds.ndpb; i++) {
		(void)ftb(0, &ds.dpb[i]);
	}
	for (int i = 0; i < ds.nopb; i++) {
		(void)ftb(1, &ds.opb[i]);
	}
	note("decoding");
	return 0;
}

static void
dec_close(void)
{
	ds.open = false;
	uint32_t fl[4] = { 16, HFI_S_FLUSH, SESS_ID, FLUSH_ALL };
	if (q_write(fl) || pump(HFI_M_FLUSH, 1000)) {
		note("FLUSH not answered");
	}
	if (sess_cmd(HFI_S_STOP) || pump(HFI_M_STOP, 1000)) {
		note("STOP not answered");
	}
	if (sess_cmd(HFI_S_REL_RES) || pump(HFI_M_RELRES, 1000)) {
		note("RELEASE_RESOURCES not answered");
	}
	for (int i = ds.nintl; i-- > 0;) {
		if (buf_cmd(ds.intl_type[i], ds.intl[i].iova, ds.intl[i].size, 1) || pump(HFI_M_RELBUF, 1000)) {
			note("RELEASE_BUFFERS not answered");
			break;
		}
	}
	if (sess_cmd(HFI_SESS_END) || pump(HFI_M_SEND, 1000)) {
		note("SESSION_END not answered");
	} else {
		note("session closed");
	}
	venus_speed(false);
}

/* ---------------- relish41 (2026-12-21): H.264 / HEVC encoder sessions ----------------
 * After ios-redfin's sv_enc_* (MIT, Copyright (c) 2026 dipa-studio): the same HFI properties and buffer sizes, constant
 * QP from the bit rate (the plug-in's host loop moves it with ENC_QP; no firmware rate control here). Frames come as
 * IOSurface ids (ENC_FRAME) and are copied by the kernel into Venus's NV12 input layout (no zero-copy yet: that needs
 * 4 KiB page mappings of the surfaces); the bitstream goes back through RECV as ENC_DATA (Annex B).
 */
static struct sweet_venus_msg *uc_ctl(uint16_t type, int32_t status, uint32_t seq);
static char g_uc_name[24];
#define VE_DOMAIN_ENC    1u
#define P_PROFILE        0x1005u
#define VE_P_FPS         0x2001u
#define VE_P_OPRATE      0x2003u
#define VE_P_NALFMT      0x100bu
#define VE_P_REALTIME    0x202002u
#define VE_P_ENTROPY     0x2005002u
#define VE_P_RC          0x2005004u
#define VE_P_SIGNAL      0x200501du
#define VE_P_8X8         0x2005025u
#define VE_P_RC_TS       0x2005027u
#define VE_P_CAC         0x2005038u
#define VE_P_IDR         0x2006002u
#define VE_P_INTRA       0x2006003u
#define VE_P_SYNCREQ     0x2006004u
#define VE_P_SEQHDR      0x2006008u
#define VE_P_PERF        0x200600eu
#define VE_P_BLUR        0x2006010u
#define VE_P_FRAMEQP     0x2006012u
#define VE_RC_OFF        0x1000001u
#define F_CODECCFG       0x80u

/* a property the firmware may refuse (some do not exist on this firmware): refusals are logged, not fatal */
static int
set_propv(uint32_t prop, const uint32_t *body, unsigned n)
{
	uint32_t p[13] = { 20 + 4 * n, HFI_S_SET_PROP, SESS_ID, 1, prop };
	memcpy(p + 5, body, 4 * MIN(n, 8u));
	if (q_write(p) || pump(0, 2)) {
		return EIO;
	}
	if (ds.err) {
		uint32_t e = (uint32_t)ds.err;
		/* relish42: only the properties an encode cannot do without fail the session (relish41's HEVC 1440p open
		 * failed on one; this firmware is Venus 5.1, older than the IRIS2 these settings came from) */
		bool needed = prop == P_FRAME_SIZE || prop == P_FMT_SEL || prop == VE_P_RC || prop == VE_P_FRAMEQP ||
		    prop == P_BUF_COUNT || prop == P_BUF_SIZE_MIN || prop == VE_P_NALFMT;
		if (!needed || e == 0x1007u || e == 0x1008u || e == 0x1002u) {
			note("encoder property %#x refused (%#x): going on", prop, e);
			ds.err = 0;
			return 0;
		}
		note("encoder property %#x failed (%#x)", prop, e);
		return EIO;
	}
	return 0;
}
#define EP(prop, a, b, c, n) ({ uint32_t _v[3] = { (a), (b), (c) }; set_propv((prop), _v, (n)); })

/* ios-redfin's integer QP from bits per pixel: q = 36 - 6 log2(bpp / 0.1) (34 for HEVC), 16..42 */
static void
enc_qp_for(uint32_t bitrate, uint32_t w, uint32_t h, uint32_t fps_q16, bool hevc, uint32_t *qi, uint32_t *qp)
{
	static const uint16_t log2_lut[17] = { 0, 22, 43, 64, 82, 100, 117, 134, 150, 165, 180, 194, 207, 220, 232, 244, 256 };
	int v = hevc ? 34 : 36;
	if (bitrate && w && h) {
		uint64_t fps = fps_q16 ? fps_q16 : (30u << 16), denom = (uint64_t)w * h * fps;
		uint64_t r_q16 = (((uint64_t)bitrate * 10ULL) << 16) / ((denom >> 16) ? (denom >> 16) : 1ULL);
		if (!r_q16) {
			r_q16 = 1;
		}
		int msb = 63 - __builtin_clzll(r_q16), exp_int = msb - 16;
		uint32_t frac = msb >= 8 ? (uint32_t)((r_q16 >> (msb - 8)) & 0xffu) : (uint32_t)((r_q16 << (8 - msb)) & 0xffu);
		uint32_t idx = frac >> 4, rem = frac & 0xfu;
		int log2_q8 = (exp_int << 8) + (int)log2_lut[idx] + (((int)log2_lut[idx + 1] - (int)log2_lut[idx]) * (int)rem + 8) / 16;
		int q_q8 = ((hevc ? 34 : 36) << 8) - 6 * log2_q8;
		v = q_q8 >= 0 ? (q_q8 + 128) >> 8 : -((-q_q8 + 128) >> 8);
	}
	v = MAX(16, MIN(42, v));
	*qi = (uint32_t)(v - 1);
	*qp = (uint32_t)(v + 1);
}

static uint32_t enc_uvscan(void) { return (((uint32_t)ds.h + 1u) / 2u + 15u) & ~15u; }
static uint32_t enc_insize(void) { return ds.ystride * ds.yscan + ds.ystride * enc_uvscan(); }

static int
enc_open(uint32_t W, uint32_t H, bool hevc, const struct sweet_venus_enc_open *eo)
{
	if (W < 32 || H < 32 || (W & 1) || (H & 1) || MAX(W, H) > 2560u || MIN(W, H) > 1440u) {
		note("client %s: encode %ux%u refused (up to 1440p)", g_uc_name, W, H);
		return EINVAL;
	}
	ds.enc = true;
	ds.hevc = hevc;
	ds.w = W;
	ds.h = H;
	ds.cx = ds.cy = 0;
	ds.cw = W;
	ds.ch = H;
	ds.ystride = (W + 127u) & ~127u;
	ds.yscan = (H + 31u) & ~31u;
	ds.enc_sent = ds.enc_out = ds.enc_cfg = 0;
	bzero(ds.etag, sizeof(ds.etag));
	ds.etag_next = 1;
	uint32_t fps_q16 = eo->fps_q16 ? eo->fps_q16 : (30u << 16), fps = (fps_q16 + 32768u) >> 16;
	ds.enc_fps_q16 = fps_q16;
	if (eo->qp_i) {
		ds.enc_qi = eo->qp_i;
		ds.enc_qp = eo->qp_p ? eo->qp_p : eo->qp_i + 2u;
	} else {
		enc_qp_for(eo->bitrate, W, H, fps_q16, hevc, &ds.enc_qi, &ds.enc_qp);
	}
	int32_t gop = eo->gop ? eo->gop : (int32_t)(MAX(fps, 1u) * 2u);
	(void)pump(0, 5);                               /* relish43: the previous session's late messages */
	ds.err = 0;
	uint32_t si[5] = { 20, HFI_SESS_INIT, SESS_ID, VE_DOMAIN_ENC, hevc ? CODEC_HEVC : CODEC_H264 };
	if (q_write(si) || pump(HFI_M_SINIT, 1000) || g_pkt[3] != 0) {
		note("encoder SESSION_INIT (%s) failed (%#x)", hevc ? "HEVC" : "H.264", g_pkt[3]);
		return EIO;
	}
	ds.open = true;
	venus_speed(true);
	uint32_t prof = eo->profile ? (uint32_t)eo->profile : (hevc ? 0x1u : 0x4u), lvl = (uint32_t)eo->level;
	if (hevc && !lvl) {
		lvl = W * H > 1920u * 1088u ? 0x80u : 0x40u;   /* relish42: level 5 / 4.1 (HFI bit per level), not 0 */
	}
	if (hevc && lvl && !(lvl >> 28)) {
		lvl |= 1u << 28;                                /* main tier */
	}
	uint32_t qp[6] = { (ds.enc_qi & 0xffu) | ((ds.enc_qp & 0xffu) << 8) | ((ds.enc_qp & 0xffu) << 16), 0xffu, 7, 0, 0, 0 };
	uint32_t sig[7] = { 1, 5, eo->full_range ? 1u : 0u, 1, (uint32_t)eo->primaries, (uint32_t)eo->transfer,
		            (uint32_t)eo->matrix };
	if (EP(P_FRAME_SIZE, B_INPUT, W, H, 3) || EP(P_FRAME_SIZE, B_OUTPUT, W, H, 3) || EP(VE_P_FPS, B_OUTPUT, fps_q16, 0, 2) ||
	    EP(VE_P_REALTIME, 1, 0, 0, 1) || EP(P_FMT_SEL, B_INPUT, CF_NV12, 0, 2) ||
	    EP(VE_P_SEQHDR, eo->seqhdr ? 1u : 0u, 0, 0, 1) || EP(P_PROFILE, prof, lvl, 0, 2) ||
	    (!hevc && (prof == 0x4u || prof == 0x40u) && EP(VE_P_8X8, 1, 0, 0, 1)) ||
	    (!hevc && prof != 0x1u && prof != 0x20u && EP(VE_P_ENTROPY, 2, 3, 0, 2)) ||
	    EP(VE_P_RC, VE_RC_OFF, 0, 0, 1) || EP(VE_P_CAC, 0, 0, 0, 1) || EP(VE_P_RC_TS, 0, 0, 0, 1) ||
	    EP(VE_P_NALFMT, 1, 0, 0, 1) || EP(VE_P_IDR, 1, 0, 0, 1) || EP(VE_P_INTRA, gop > 1 ? (uint32_t)gop - 1u : 0u, 0, 0, 2) ||
	    set_propv(VE_P_FRAMEQP, qp, 6) || (eo->primaries && set_propv(VE_P_SIGNAL, sig, 7)) ||
	    EP(VE_P_BLUR, B_INPUT, W, H, 3) || set_propv(VE_P_OPRATE, &fps_q16, 1) || get_bufreq()) {
		note("encoder setup stopped (session error %#x)", ds.err);
		return EIO;
	}
	uint32_t *ri = req_of(B_INPUT), *ro = req_of(B_OUTPUT);
	uint32_t aw = (W + 31u) & ~31u, ah = (H + 31u) & ~31u, osz = aw * ah * 3u;
	if ((aw / 16u) * (ah / 16u) > 1620u) {
		osz >>= 2;
	}
	osz <<= 1;
	if (hevc) {
		osz += osz >> 2;
	}
	osz = (uint32_t)round_page(MAX(osz, ro ? ro[1] : 0u));
	uint32_t isz = (uint32_t)round_page(MAX(enc_insize(), ri ? ri[1] : 0u));
	uint32_t perf = 1;
	if (EP(P_BUF_COUNT, B_INPUT, 8, 8, 3) || EP(P_BUF_COUNT, B_OUTPUT, 8, 8, 3) || EP(P_WORK_MODE, 2, 0, 0, 1) ||
	    EP(P_WORK_ROUTE, 2, 0, 0, 1) || set_propv(VE_P_PERF, &perf, 1) || get_bufreq() ||
	    EP(P_BUF_SIZE_MIN, B_OUTPUT, osz, 0, 2)) {
		note("encoder buffer setup stopped (session error %#x)", ds.err);
		return EIO;
	}
	static const uint32_t itypes[5] = { 6, 7, 8, 4, 5 };
	uint64_t need = 8ull * isz + 8ull * osz;
	uint32_t big = MAX(isz, osz);
	for (unsigned t = 0; t < 5; t++) {
		uint32_t *r = req_of(itypes[t]);
		uint32_t cnt = (r && r[1]) ? (r[5] ? r[5] : r[3]) : 0;
		need += (uint64_t)cnt * round_page(r ? r[1] : 0);
		big = MAX(big, r ? r[1] : 0);
	}
	note("encode %ux%u %s: input %u, output %u bytes x 8, %llu MiB in all, QP %u/%u, GOP %d", W, H, hevc ? "HEVC" : "H.264",
	    isz, osz, need >> 20, ds.enc_qi, ds.enc_qp, gop);
	if (win_setup(need + 3ull * round_page(big))) {
		return ENOMEM;
	}
	for (unsigned t = 0; t < 5; t++) {
		uint32_t *r = req_of(itypes[t]);
		uint32_t cnt = (r && r[1]) ? (r[5] ? r[5] : r[3]) : 0;
		for (uint32_t i = 0; i < cnt && ds.nintl < 16; i++) {
			if (vb_alloc(&ds.intl[ds.nintl], r[1], false) || buf_cmd(itypes[t], ds.intl[ds.nintl].iova, r[1], 0)) {
				return ENOMEM;
			}
			ds.intl[ds.nintl].size = r[1];
			ds.intl_type[ds.nintl++] = itypes[t];
		}
	}
	if (pump(0, 20) || ds.err) {
		return EIO;
	}
	for (int i = 0; i < 8; i++) {
		if (vb_alloc(&ds.in[i], isz, true)) {
			return ENOMEM;
		}
		ds.nin++;
	}
	for (int i = 0; i < 8; i++) {
		if (vb_alloc(&ds.opb[i], osz, true)) {
			return ENOMEM;
		}
		ds.nopb++;
	}
	ds.enc_isz = isz;
	if (sess_cmd(HFI_S_LOAD) || pump(HFI_M_LOAD, 1000)) {
		note("encoder LOAD_RESOURCES not answered");
		return EIO;
	}
	if (sess_cmd(HFI_S_START) || pump(HFI_M_START, 1000) || ds.err) {
		note("encoder START not answered");
		return EIO;
	}
	for (int i = 0; i < ds.nopb; i++) {
		(void)ftb(0, &ds.opb[i]);
	}
	note("encoding (stride %u, scanlines %u, CbCr at %u)", ds.ystride, ds.yscan, ds.ystride * ds.yscan);
	return 0;
}

static void
enc_pkt(int n)
{
	uint32_t *p = g_pkt;
	if (p[1] == HFI_M_EBD && n >= 10) {
		struct vbuf *b = find_buf(ds.in, ds.nin, p[7]);
		if (b) {
			b->fw = 0;
		}
		ds.ebds++;
	} else if (p[1] == HFI_M_FBD && n >= 18) {
		uint32_t flags = p[6], off = p[10], len = p[12], tag = p[13], ptype = p[15], iova = p[16];
		struct vbuf *b = find_buf(ds.opb, ds.nopb, iova);
		bool held = false;
		if (b) {
			b->fw = 0;
		}
		if (b && len && (uint64_t)off + len <= b->size && ds.rn < 16) {
			int k = (ds.rh + ds.rn) % 16;
			ds.ready[k].enc = true;
			ds.ready[k].opb = (int)(b - ds.opb);
			ds.ready[k].off = off;
			ds.ready[k].filled = len;
			ds.ready[k].flags = flags;
			ds.ready[k].pic = ptype;
			ds.ready[k].pts = ((uint64_t)p[3] << 32) | p[4];
			ds.ready[k].seq = 0;
			if (flags & F_CODECCFG) {
				ds.enc_cfg++;
			} else {
				for (int t = 0; t < 32; t++) {
					if (tag && ds.etag[t].tag == tag) {
						ds.ready[k].seq = ds.etag[t].seq;
						ds.ready[k].pts = ds.etag[t].pts;
						ds.etag[t].tag = 0;
						break;
					}
				}
				ds.enc_out++;
				g_enc_total++;
				ds.frames++;
			}
			ds.rn++;
			held = true;
		}
		if (flags & F_EOS) {
			ds.eos = 1;
		}
		if (b && !held && !ds.eos && !ds.err) {
			(void)ftb(0, b);
		}
	} else if (p[1] == HFI_M_EVENT && n >= 6 && p[3] == EV_SESS_ERR) {
		note("encode session error %#x (%#x)", p[4], p[5]);
		ds.err = (int)p[4];
	}
}

uint32_t sweet_venus_enc_counts(uint32_t *refused);
uint32_t
sweet_venus_enc_counts(uint32_t *refused)
{
	*refused = g_enc_refused;
	return g_enc_total;
}

/* one ENC_FRAME: the surface into a free input buffer (EAGAIN: none free yet). sv_fill_lock and sv_lock held; sv_lock is let go for the copy. */
static int
enc_frame(int cid, const struct sweet_venus_msg *m)
{
	int k = -1;
	for (int i = 0; i < ds.nin; i++) {
		if (!ds.in[i].fw) {
			k = i;
			break;
		}
	}
	if (k < 0) {
		return EAGAIN;
	}
	struct vbuf *b = &ds.in[k];
	const uint32_t fill = enc_insize(), stride = ds.ystride, scan = ds.yscan, w = ds.w, h = ds.h;
	b->fw = 1;                                      /* taken: the end of the stream looks for a free one, too */
	lck_mtx_unlock(&sv_lock);
	int e = sweet_venus_surf_read(m->surface, (uint8_t *)b->va, stride, scan, w, h);
	if (!e) {
		CleanPoC_DcacheRegion(b->va, fill);
		__builtin_arm_dsb(0xf);
	}
	lck_mtx_lock(&sv_lock);
	b->fw = 0;
	if (cid != g_uc_owner || !ds.open || !ds.enc) {
		return EPIPE;                           /* (cannot be: they wait for sv_fill_lock) */
	}
	if (!e && ds.eos_sent) {
		e = EINVAL;                             /* the stream ended meanwhile */
	}
	struct sweet_venus_msg *r = uc_ctl(SV_MSG_ENC_INDONE, e ? -e : 0, m->seq);
	r->surface = m->surface;
	if (e) {
		g_enc_refused++;
		return 0;                                       /* the client drops that frame */
	}
	if (ds.err) {
		return EIO;
	}
	uint32_t tag = ds.etag_next++;
	if (!tag) {
		tag = ds.etag_next++;
	}
	ds.etag[tag % 32].tag = tag;
	ds.etag[tag % 32].seq = m->seq;
	ds.etag[tag % 32].pts = m->pts;
	if (m->flags & 1u) {
		uint32_t pr[6] = { 24, HFI_S_SET_PROP, SESS_ID, 1, VE_P_SYNCREQ, 1 };
		if (q_write(pr)) {
			return EIO;
		}
	}
	uint64_t ts_us = ((uint64_t)ds.enc_sent * 1000000ULL * 65536ULL) / (ds.enc_fps_q16 ? ds.enc_fps_q16 : (30u << 16));
	uint32_t et[16] = { 64, HFI_S_ETB, SESS_ID, 0, (uint32_t)(ts_us >> 32), (uint32_t)ts_us, 0, 0, 0, b->size, fill, 0, tag,
		            b->iova, 0, 0 };
	b->fw = 1;
	ds.enc_sent++;
	return q_write(et);
}

/* relish42: kern.sweet_venus_encdump=1 appends every ENC_DATA payload (Annex B, as Venus wrote it) to
 * /var/tmp/venus-enc-raw.bin: tells the kernel's stream from the plug-in's conversion of it */
static int g_encdump;
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_encdump, CTLFLAG_RW | CTLFLAG_LOCKED, &g_encdump, 0,
    "Venus encoder: append each output to /var/tmp/venus-enc-raw.bin (debug)");

static void
enc_dump(const uint8_t *p, uint32_t len)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	if (vnode_open("/var/tmp/venus-enc-raw.bin", O_CREAT | O_APPEND | FWRITE, 0644, 0, &vp, ctx) == 0) {
		struct vnode_attr va;
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		off_t at = vnode_getattr(vp, &va, ctx) == 0 ? (off_t)va.va_data_size : 0;
		int resid = 0;
		(void)vn_rdwr(UIO_WRITE, vp, (caddr_t)(uintptr_t)p, (int)len, at, UIO_SYSSPACE, IO_APPEND, vfs_context_ucred(ctx),
		    &resid, vfs_context_proc(ctx));
		vnode_close(vp, FWRITE, ctx);
	}
}

static int
enc_eos(void)
{
	for (int i = 0; i < ds.nin; i++) {
		if (!ds.in[i].fw) {
			uint32_t et[16] = { 64, HFI_S_ETB, SESS_ID, 0, 0, 0, F_EOS, 0, 0, ds.in[i].size, 0, 0, 0, ds.in[i].iova, 0, 0 };
			ds.in[i].fw = 1;
			return q_write(et);
		}
	}
	return EAGAIN;
}
#undef EP

/* SPS parsing, from ios-redfin's sweet_venus.c (MIT, Copyright (c) 2026 dipa-studio): coded size and crop window */
struct sv_sps {
	int w, h, cx, cy, cw, ch;
};
struct sv_hevc_sps {
	int w, h, cx, cy, cw, ch;
	int profile, compat, chroma, depth_y, depth_c;
};

struct sv_bits { const uint8_t *p; size_t n, i; };

static uint32_t
sv_gb(struct sv_bits *b, int k)
{
	uint32_t v = 0;
	while (k-- > 0) {
		v <<= 1;
		if (b->i < 8 * b->n) {
			v |= (b->p[b->i >> 3] >> (7 - (b->i & 7))) & 1u;
		}
		b->i++;
	}
	return v;
}

static uint32_t
sv_ue(struct sv_bits *b)
{
	int z = 0;
	while (!sv_gb(b, 1) && z < 32) z++;
	return z >= 32 ? 0u : ((1u << z) - 1u) + sv_gb(b, z);
}

static int32_t
sv_se(struct sv_bits *b)
{
	uint32_t k = sv_ue(b);
	return (k & 1u) ? (int32_t)((k + 1u) / 2u) : -(int32_t)(k / 2u);
}

static int
sv_h264_sps_parse(const uint8_t *nal, size_t len, struct sv_sps *sp)
{
	uint8_t r[256];
	size_t n = 0;
	for (size_t i = 1; i < len && n < sizeof(r); i++) {
		if (i >= 3 && nal[i] == 3 && nal[i - 1] == 0 && nal[i - 2] == 0) continue;
		r[n++] = nal[i];
	}
	struct sv_bits b = { r, n, 0 };
	uint32_t profile = sv_gb(&b, 8), cfi = 1;
	(void)sv_gb(&b, 16);
	(void)sv_ue(&b);
	if (profile == 100 || profile == 110 || profile == 122 || profile == 244 || profile == 44 ||
	    profile == 83 || profile == 86 || profile == 118 || profile == 128 || profile == 138 ||
	    profile == 139 || profile == 134 || profile == 135) {
		cfi = sv_ue(&b);
		if (cfi == 3) (void)sv_gb(&b, 1);
		(void)sv_ue(&b);
		(void)sv_ue(&b);
		(void)sv_gb(&b, 1);
		if (sv_gb(&b, 1)) {
			for (int i = 0; i < (cfi == 3 ? 12 : 8); i++) {
				if (sv_gb(&b, 1)) {
					for (int j = 0, last = 8, next = 8; j < (i < 6 ? 16 : 64); j++) {
						if (next) next = (last + sv_se(&b) + 256) % 256;
						last = next ? next : last;
					}
				}
			}
		}
	}
	(void)sv_ue(&b);
	uint32_t poc = sv_ue(&b);
	if (poc == 0) {
		(void)sv_ue(&b);
	} else if (poc == 1) {
		(void)sv_gb(&b, 1);
		(void)sv_se(&b);
		(void)sv_se(&b);
		for (uint32_t i = 0, k = sv_ue(&b); i < k && i < 256; i++) (void)sv_se(&b);
	}
	(void)sv_ue(&b);
	(void)sv_gb(&b, 1);
	uint32_t wmb = sv_ue(&b) + 1u, hmu = sv_ue(&b) + 1u, fmo = sv_gb(&b, 1);
	if (!fmo) (void)sv_gb(&b, 1);
	(void)sv_gb(&b, 1);
	sp->w = (int)wmb * 16;
	sp->h = (int)((2u - fmo) * hmu * 16u);
	sp->cx = sp->cy = 0;
	sp->cw = sp->w;
	sp->ch = sp->h;
	if (sv_gb(&b, 1)) {
		uint32_t ux = cfi ? 2u : 1u, uy = (cfi ? 2u : 1u) * (2u - fmo);
		uint32_t l = sv_ue(&b), rr = sv_ue(&b), t = sv_ue(&b), bt = sv_ue(&b);
		sp->cx = (int)(l * ux);
		sp->cy = (int)(t * uy);
		sp->cw = sp->w - (int)((l + rr) * ux);
		sp->ch = sp->h - (int)((t + bt) * uy);
	}
	return (sp->w > 0 && sp->h > 0 && sp->w <= 4096 && sp->h <= 2304 && sp->cw > 0 && sp->ch > 0) ? 0 : -1;
}

static int
sv_hevc_sps_parse(const uint8_t *nal, size_t len, struct sv_hevc_sps *sp)
{
	uint8_t r[256];
	size_t n = 0;
	bzero(sp, sizeof(*sp));
	if (len < 3 || ((nal[0] >> 1) & 0x3fu) != 33u) return -1;
	for (size_t i = 2; i < len && n < sizeof(r); i++) {
		if (i >= 4 && nal[i] == 3 && nal[i - 1] == 0 && nal[i - 2] == 0) continue;
		r[n++] = nal[i];
	}
	struct sv_bits b = { r, n, 0 };
	(void)sv_gb(&b, 4);
	unsigned subl = sv_gb(&b, 3);
	(void)sv_gb(&b, 1);
	(void)sv_gb(&b, 3);
	sp->profile = (int)sv_gb(&b, 5);
	sp->compat = (int)sv_gb(&b, 32);
	b.i += 48;
	(void)sv_gb(&b, 8);
	unsigned pp[8], lp[8];
	for (unsigned i = 0; i < subl && i < 8; i++) {
		pp[i] = sv_gb(&b, 1);
		lp[i] = sv_gb(&b, 1);
	}
	if (subl) b.i += 2u * (8u - subl);
	for (unsigned i = 0; i < subl && i < 8; i++) {
		b.i += (pp[i] ? 88u : 0u) + (lp[i] ? 8u : 0u);
	}
	(void)sv_ue(&b);
	sp->chroma = (int)sv_ue(&b);
	if (sp->chroma == 3) (void)sv_gb(&b, 1);
	sp->w = (int)sv_ue(&b);
	sp->h = (int)sv_ue(&b);
	sp->cx = sp->cy = 0;
	sp->cw = sp->w;
	sp->ch = sp->h;
	if (sv_gb(&b, 1)) {
		int ux = (sp->chroma == 1 || sp->chroma == 2) ? 2 : 1;
		int uy = (sp->chroma == 1) ? 2 : 1;
		uint32_t l = sv_ue(&b), rr = sv_ue(&b), t = sv_ue(&b), bt = sv_ue(&b);
		sp->cx = (int)l * ux;
		sp->cy = (int)t * uy;
		sp->cw = sp->w - (int)(l + rr) * ux;
		sp->ch = sp->h - (int)(t + bt) * uy;
	}
	sp->depth_y = (int)sv_ue(&b) + 8;
	sp->depth_c = (int)sv_ue(&b) + 8;
	if (b.i > 8 * b.n) return -1;
	return (sp->w > 0 && sp->h > 0 && sp->w <= 4096 && sp->h <= 2304 &&
	    sp->cw > 0 && sp->ch > 0 && sp->cx >= 0 && sp->cy >= 0) ? 0 : -1;
}

/* the stream's first HEVC SPS (Annex B, NAL type 33); false if none parses */
static bool
hevc_sps(const uint8_t *s, size_t len, struct sv_hevc_sps *sp)
{
	for (size_t i = 0; i + 5 <= len; i++) {
		if (!(s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1) || ((s[i + 3] >> 1) & 0x3fu) != 33u) {
			continue;
		}
		size_t h = i + 3, e = h + 2;
		while (e + 3 <= len && !(s[e] == 0 && s[e + 1] == 0 && (s[e + 2] == 1 || s[e + 2] == 0))) {
			e++;
		}
		if (sv_hevc_sps_parse(s + h, (e + 3 <= len ? e : len) - h, sp) == 0) {
			return true;
		}
	}
	return false;
}

/* the stream's first SPS (Annex B); false if none parses */
static bool
h264_sps(const uint8_t *s, size_t len, struct sv_sps *sp)
{
	for (size_t i = 0; i + 4 <= len; i++) {
		if (!(s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1) || (s[i + 3] & 0x1fu) != 7u) {
			continue;
		}
		size_t h = i + 3, e = h + 1;
		while (e + 3 <= len && !(s[e] == 0 && s[e + 1] == 0 && (s[e + 2] == 1 || s[e + 2] == 0))) {
			e++;
		}
		if (sv_h264_sps_parse(s + h, (e + 3 <= len ? e : len) - h, sp) == 0) {
			return true;
		}
	}
	return false;
}

static int
step_decode_test(void)
{
	if (g_stage != 4) {
		note("run step 4 first");
		return EINVAL;
	}
	size_t len = 0;
	uint8_t *s = read_file("/var/tmp/venus-test.264", 64u << 20, &len);
	if (!s) {
		note("/var/tmp/venus-test.264 missing (Annex B H.264, up to 64 MiB)");
		return ENOENT;
	}
	bzero(&ds.req, sizeof(ds.req));
	ds.nreq = ds.nin = ds.ndpb = ds.nopb = ds.nintl = 0;
	ds.err = ds.frames = ds.eos = ds.reconfig = ds.ebds = 0;
	ds.saved = false;
	ds.uc = false;
	ds.hevc = false;
	ds.enc = false;
	uint32_t w = 1280, h = 720;
	struct sv_sps sps;
	if (h264_sps(s, len, &sps)) {
		w = (uint32_t)sps.w;
		h = (uint32_t)sps.h;
	}
	int err = dec_open(w, h, false);
	if (!err) {
		size_t pos = 0, a = 0, b = 0;
		uint32_t seq = 0;
		bool more = true;
		uint64_t t0 = mach_absolute_time();
		for (unsigned loops = 0; loops < 10000 && ds.frames < 30 && !ds.eos && !ds.err; loops++) {
			if (more && next_au(s, len, pos, &a, &b)) {
				int e = etb(s + a, (uint32_t)(b - a), false, seq, seq, false);
				if (e == 0) {
					seq++;
					pos = b;
				} else if (e != EAGAIN) {
					note("ETB failed (%d)", e);
					break;
				}
			} else if (more) {
				more = false;
				(void)etb(NULL, 0, true, seq, 0, false);
			}
			if (pump(0, 1)) {
				break;
			}
			if (ds.reconfig) {
				ds.reconfig = 0;
				(void)sess_cmd(HFI_S_CONTINUE);
			}
		}
		uint64_t ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		note("decoded %d pictures from %u access units in %llu ms (%d input buffers back)%s", ds.frames, seq,
		    ns / 1000000, ds.ebds, ds.err ? ", session error" : "");
		dec_close();
		if (!ds.frames) {
			err = EIO;
		}
	} else {
		dec_close();
	}
	kfree_data(s, len);
	return err;
}

/* ---------------- relish35 (2026-12-21): the SweetVenus user client (iokit/Kernel/arm/SweetVenus.cpp) ----------------
 * One client at a time owns the codec; everything runs under sv_lock on the caller's thread (no worker yet). SEND OPEN
 * powers Venus up (stage 4) and replies OPEN; the session itself opens at the first FRAME, sized from its SPS. FRAME:
 * the access unit is copied straight into a free input buffer (copyin into the write-combined window). RECV hands back
 * replies first, then pictures in decode order: the OPB stays with the client until RECV copied it out, then goes back
 * to the firmware. EOS -> EOS_DONE once every picture is out. CLOSE (or the client dying) closes the session and powers
 * the codec down again. H.264 only so far (HEVC: ENOTSUP).
 */
static int g_uc_owner = -1, g_uc_next;
static char g_uc_name[24];
static uint32_t g_uc_clients, g_uc_sessions, g_uc_frames_total;
static int32_t g_uc_last_err;
#define UC_NCTL 16
static struct sweet_venus_msg g_uc_ctl[UC_NCTL];
static int g_uc_nctl;
static volatile bool g_uc_stop;
static int g_venus_kernel = 1;                  /* kern.sweet_venus_kernel: ios-redfin's plug-ins use SweetVenus when != 0 */
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_kernel, CTLFLAG_RW | CTLFLAG_LOCKED, &g_venus_kernel, 0,
    "Venus: 1 = clients use the kernel's SweetVenus user client (relish36)");

static void
venus_down(void)
{
	if (ds.open) {
		dec_close();
	}
	if (g_fw_up) {
		uint64_t r = 0, st = sweet_scm_call(2, 6, 1, PAS_VENUS, 0, 0, &r);           /* SHUTDOWN */
		note("PAS SHUTDOWN: status %#llx result %#llx", st, r);
		g_fw_up = false;
	}
	win_release();
	smmu_release();
	if (g_stage >= 1) {
		step_power_off();
	}
	g_stage = 0;
}

static uint32_t g_power_ups;

static int
venus_up(void)
{
	g_dbg_lines = 0;
	note("power-up %u this boot", ++g_power_ups);
	int error = step_stage2();
	g_stage = error ? (g_fw_up ? 2 : 1) : 4;
	return error;
}

/* a reply / error / end message for RECV (sends always succeed when the message was understood: failures come back
 * this way, as ios-redfin's kernel driver does, so the plug-in can tell "frame dropped" from "connection lost") */
static struct sweet_venus_msg *
uc_ctl(uint16_t type, int32_t status, uint32_t seq)
{
	static struct sweet_venus_msg spare;
	if (g_uc_nctl >= UC_NCTL) {
		return &spare;
	}
	struct sweet_venus_msg *m = &g_uc_ctl[g_uc_nctl++];
	bzero(m, sizeof(*m));
	m->magic = SV_MAGIC;
	m->version = SV_PROTO_VERSION;
	m->type = type;
	m->status = status;
	m->seq = seq;
	m->width = ds.cw;
	m->height = ds.ch;
	m->frames = (uint32_t)ds.frames;
	if (status) {
		g_uc_last_err = status;
	}
	return m;
}

static void
uc_reset_session(void)
{
	bzero(&ds.req, sizeof(ds.req));
	ds.nreq = ds.nin = ds.ndpb = ds.nopb = ds.nintl = 0;
	ds.err = ds.frames = ds.eos = ds.reconfig = ds.ebds = 0;
	ds.rh = ds.rn = 0;
	ds.aus = ds.out = 0;
	ds.eos_sent = ds.eos_told = ds.err_told = false;
	ds.cred_h = ds.cred_n = 0;
	ds.placed = ds.copied = 0;
	ds.enc = false;
	ds.uc = true;
}

int
sweet_venus_uc_open(int *cid_out)
{
	if (!g_venus_kernel) {
		return ENODEV;
	}
	lck_mtx_lock(&sv_lock);
	if (g_uc_owner >= 0) {
		lck_mtx_unlock(&sv_lock);
		return EBUSY;
	}
	g_uc_owner = ++g_uc_next & 0x7fffffff;
	proc_selfname(g_uc_name, sizeof(g_uc_name));
	g_uc_clients++;
	g_uc_nctl = 0;
	g_uc_stop = false;
	ds.uc = false;
	*cid_out = g_uc_owner;
	lck_mtx_unlock(&sv_lock);
	return 0;
}

void
sweet_venus_uc_shutdown(__unused int cid)
{
	g_uc_stop = true;
}

void
sweet_venus_uc_close(int cid)
{
	g_uc_stop = true;
	lck_mtx_lock(&sv_fill_lock);            /* relish107: no copy into the session's buffers is running */
	lck_mtx_lock(&sv_lock);
	if (cid == g_uc_owner) {
		/*
		 * relish37: the codec stays up (stage 4) after its client goes; only the session and the buffer window are
		 * given back. relish36's phone went to Qualcomm crashdump when the VideoToolbox plug-in powered Venus up a
		 * second time in one boot (venus-uc-test had just powered it down): a second PAS start in one boot was never
		 * tested, so it is avoided here and tested on its own (steps 3 then 4) until it is understood.
		 */
		if (ds.open) {
			dec_close();
		}
		win_release();
		ds.uc = false;
		g_uc_owner = -1;
		g_uc_name[0] = 0;
	}
	lck_mtx_unlock(&sv_lock);
	lck_mtx_unlock(&sv_fill_lock);
}

static int
uc_open_session(uint64_t uaddr, uint32_t len)
{
	uint32_t w = ds.hint_w ? ds.hint_w : 1280u, h = ds.hint_h ? ds.hint_h : 720u;
	ds.cx = ds.cy = 0;
	ds.cw = w;
	ds.ch = h;
	uint8_t head[1024];
	uint32_t n = MIN(len, (uint32_t)sizeof(head));
	struct sv_sps sps;
	bool got = false;
	if (n && copyin((user_addr_t)uaddr, head, n) == 0) {
		if (ds.hevc) {
			struct sv_hevc_sps hs;
			if (hevc_sps(head, n, &hs)) {
				if (hs.chroma != 1 || hs.depth_y != 8 || hs.depth_c != 8) {
					note("client %s: HEVC profile %d, chroma %d, %d-bit: not supported (8-bit 4:2:0 only)", g_uc_name,
					    hs.profile, hs.chroma, hs.depth_y);
					return ENOTSUP;
				}
				sps = (struct sv_sps){ hs.w, hs.h, hs.cx, hs.cy, hs.cw, hs.ch };
				got = true;
			}
		} else {
			got = h264_sps(head, n, &sps);
		}
	}
	if (got) {
		w = (uint32_t)sps.w;
		h = (uint32_t)sps.h;
		ds.cx = (uint32_t)sps.cx;
		ds.cy = (uint32_t)sps.cy;
		ds.cw = (uint32_t)sps.cw;
		ds.ch = (uint32_t)sps.ch;
	}
	w = (w + 15u) & ~15u;
	h = (h + 15u) & ~15u;
	if (ds.cw > w || ds.ch > h || !ds.cw || !ds.ch) {
		ds.cx = ds.cy = 0;
		ds.cw = w;
		ds.ch = h;
	}
	/* relish39: up to 1440p (2560x1440 either way round), the most this phone uses it for; bigger goes to software */
	if (MAX(w, h) > 2560u || MIN(w, h) > 1440u) {
		note("client %s: %ux%u is over 1440p: not decoded here", g_uc_name, w, h);
		return ENOTSUP;
	}
	int err = dec_open(w, h, ds.hevc);
	if (err) {
		if (ds.open) {
			dec_close();
		}
		return err;
	}
	note("client %s: session %ux%u (visible %ux%u at %u,%u)", g_uc_name, w, h, ds.cw, ds.ch, ds.cx, ds.cy);
	g_uc_sessions++;
	return 0;
}

static void
uc_reconfig(void)
{
	if (ds.reconfig) {
		ds.reconfig = 0;
		(void)sess_cmd(HFI_S_CONTINUE);
	}
}

int
sweet_venus_uc_send(int cid, const struct sweet_venus_msg *m, uint64_t uaddr, uint32_t len, uint32_t timeout_ms)
{
	int err = 0;
	if (m->magic != SV_MAGIC) {
		return EINVAL;
	}
	/* relish107: pictures to encode one after the other; a session begins and ends with none half copied (sv_fill_lock) */
	const bool turn = m->type == SV_MSG_OPEN || m->type == SV_MSG_ENC_OPEN || m->type == SV_MSG_CLOSE, fills = turn || m->type == SV_MSG_ENC_FRAME;
	if (turn) {
		__atomic_add_fetch(&g_fill_wanted, 1, __ATOMIC_ACQ_REL);
	}
	if (fills) {
		lck_mtx_lock(&sv_fill_lock);
	}
	if (turn) {
		__atomic_sub_fetch(&g_fill_wanted, 1, __ATOMIC_ACQ_REL);
	}
	lck_mtx_lock(&sv_lock);
	if (cid != g_uc_owner) {
		lck_mtx_unlock(&sv_lock);
		if (fills) {
			lck_mtx_unlock(&sv_fill_lock);
		}
		return EPIPE;
	}
	switch (m->type) {
	case SV_MSG_OPEN:
		if (m->codec != SV_CODEC_H264 && m->codec != SV_CODEC_HEVC) {
			note("client %s: codec %u not supported", g_uc_name, m->codec);
			uc_ctl(SV_MSG_OPEN, -ENOTSUP, m->seq);
			break;
		}
		if (g_stage != 4) {
			if (!map_all()) {
				uc_ctl(SV_MSG_OPEN, -ENOMEM, m->seq);
				break;
			}
			venus_down();
			err = venus_up();
		} else if (ds.open) {
			dec_close();
		}
		uc_reset_session();
		ds.hevc = m->codec == SV_CODEC_HEVC;
		ds.hint_w = m->width;
		ds.hint_h = m->height;
		note("client %s: opened (%s)", g_uc_name, err ? "power-up failed" : "codec up");
		uc_ctl(SV_MSG_OPEN, err ? -err : 0, m->seq);
		err = 0;
		break;
	case SV_MSG_ENC_OPEN: {
		struct sweet_venus_enc_open eo;
		bzero(&eo, sizeof(eo));
		if (len && uaddr && copyin((user_addr_t)uaddr, &eo, MIN(len, (uint32_t)sizeof(eo)))) {
			err = EFAULT;
			break;
		}
		int e = 0;
		if (m->codec != SV_CODEC_H264 && m->codec != SV_CODEC_HEVC) {
			e = ENOTSUP;
		} else if (g_stage != 4) {
			if (!map_all()) {
				e = ENOMEM;
			} else {
				venus_down();
				e = venus_up();
			}
		} else if (ds.open) {
			dec_close();
		}
		if (!e) {
			uc_reset_session();
			e = enc_open(m->width, m->height, m->codec == SV_CODEC_HEVC, &eo);
			if (e && ds.open) {
				dec_close();
			}
		}
		struct sweet_venus_msg *r = uc_ctl(SV_MSG_ENC_OPEN, e ? -e : 0, m->seq);
		if (!e) {
			g_uc_sessions++;
			r->stride = ds.ystride;
			r->scanlines = ds.yscan;
			r->crop_x = ds.ystride * ds.yscan;
			r->filled = enc_insize();
			r->width = ds.w;
			r->height = ds.h;
			r->fbd_w = ds.enc_qi;
			r->fbd_h = ds.enc_qp;
			r->flags = 0;                               /* no firmware rate control: the client's QP loop runs */
		}
		break;
	}
	case SV_MSG_ENC_FRAME:
		if (!ds.enc || !ds.open || ds.eos_sent) {
			uc_ctl(SV_MSG_ENC_INDONE, -EINVAL, m->seq)->surface = m->surface;
			break;
		}
		for (uint32_t t = 0;; t++) {
			err = enc_frame(cid, m);
			if (err != EAGAIN || ds.err) {
				break;
			}
			if (pump(0, 0)) {
				err = EIO;
				break;
			}
			if (t >= timeout_ms || g_uc_stop || __atomic_load_n(&g_fill_wanted, __ATOMIC_ACQUIRE)) {
				break;
			}
			lck_mtx_unlock(&sv_lock);
			delay(1000);
			lck_mtx_lock(&sv_lock);
			if (cid != g_uc_owner || !ds.open) {
				err = EPIPE;
				break;
			}
		}
		if (err == EAGAIN) {
			err = g_uc_stop || g_fill_wanted ? ECANCELED : ETIMEDOUT;
		} else if (err && err != EPIPE) {
			ds.err = ds.err ? ds.err : -EIO;
			err = 0;
		}
		if (!err) {
			(void)pump(0, 0);
		}
		break;
	case SV_MSG_ENC_QP:
		if (ds.enc && ds.open && m->crop_x) {
			uint32_t qi = m->crop_x, qq = m->crop_y ? m->crop_y : qi + 2u;
			uint32_t pr[11] = { 44, HFI_S_SET_PROP, SESS_ID, 1, VE_P_FRAMEQP,
				            (qi & 0xffu) | ((qq & 0xffu) << 8) | ((qq & 0xffu) << 16), 0xffu, 7, 0, 0, 0 };
			(void)q_write(pr);
			ds.enc_qi = qi;
			ds.enc_qp = qq;
		}
		break;
	case SV_MSG_ENC_RATE:
		break;                                          /* firmware rate control is off: the QP loop does it */
	case SV_MSG_EOS:
		if (ds.enc) {
			if (!ds.open || ds.eos_sent) {
				uc_ctl(SV_MSG_EOS_DONE, 0, m->seq);
				break;
			}
			for (uint32_t t = 0;; t++) {
				err = enc_eos();
				if (err != EAGAIN || t >= timeout_ms || g_uc_stop) {
					break;
				}
				(void)pump(0, 0);
				lck_mtx_unlock(&sv_lock);
				delay(1000);
				lck_mtx_lock(&sv_lock);
			}
			if (!err) {
				ds.eos_sent = true;
			} else {
				err = err == EAGAIN ? ETIMEDOUT : err;
			}
			break;
		}
		__attribute__((fallthrough));
	case SV_MSG_FRAME: {
		bool eos = m->type == SV_MSG_EOS;
		if (g_stage != 4 || !ds.uc || ds.eos_sent) {
			uc_ctl(SV_MSG_ERROR, -EINVAL, m->seq);
			break;
		}
		if (eos && !ds.open) {
			ds.eos_sent = true;
			uc_ctl(SV_MSG_EOS_DONE, 0, m->seq);
			break;
		}
		if (!eos && (!len || !uaddr)) {
			uc_ctl(SV_MSG_ERROR, -EINVAL, m->seq);
			break;
		}
		if (!ds.open) {
			int e = uc_open_session(uaddr, len);
			if (e) {
				ds.err_told = true;
				uc_ctl(SV_MSG_ERROR, -e, m->seq);
				break;
			}
		}
		if (!eos && len > ds.in[0].size) {
			note("access unit of %u bytes > input buffer %u: dropped", len, ds.in[0].size);
			uc_ctl(SV_MSG_ERROR, -E2BIG, m->seq);
			break;
		}
		/* wait for a free input buffer without holding the lock, so a RECV thread keeps going */
		for (uint32_t t = 0;; t++) {
			err = etb(eos ? NULL : (const uint8_t *)(uintptr_t)uaddr, len, eos, ds.aus, m->pts, true);
			if (err != EAGAIN || ds.err) {
				break;
			}
			if (pump(0, 0)) {
				err = EIO;
				break;
			}
			uc_reconfig();
			if (t >= timeout_ms || g_uc_stop) {
				break;
			}
			lck_mtx_unlock(&sv_lock);
			delay(1000);
			lck_mtx_lock(&sv_lock);
			if (cid != g_uc_owner || !ds.open) {
				err = EPIPE;
				break;
			}
		}
		if (err == EAGAIN) {
			err = g_uc_stop ? ECANCELED : ETIMEDOUT;
		} else if (err == EFAULT) {
			/* a bad buffer address: the caller's mistake, an error for that frame only */
		} else if (err && err != EPIPE) {
			if (!ds.err) {
				ds.err = -EIO;
			}
			err = 0;                                /* reported as ERROR through RECV */
		}
		if (!err) {
			if (!ds.err) {
				ds.aus++;
				ds.eos_sent |= eos;
			}
			(void)pump(0, 0);
			uc_reconfig();
		}
		break;
	}
	case SV_MSG_CLOSE:
		if (ds.open) {
			dec_close();
		}
		ds.cred_h = ds.cred_n = 0;
		ds.eos_sent = false;
		uc_ctl(SV_MSG_CLOSE, 0, m->seq);
		break;
	case SV_MSG_CREDIT:
		/* relish38: the client lends an IOSurface of its pool; the next picture is placed straight into it */
		if (!ds.uc || !m->surface) {
			uc_ctl(SV_MSG_UNCREDIT, -EINVAL, m->seq)->surface = m->surface;
		} else if (ds.cred_n >= 16) {
			uc_ctl(SV_MSG_UNCREDIT, -ENOSPC, m->seq)->surface = m->surface;
		} else {
			ds.cred[(ds.cred_h + ds.cred_n++) % 16] = m->surface;
		}
		break;
	case SV_MSG_UNCREDIT:
		/* the client takes every credit back (a new pool): the reply says how many there were */
		uc_ctl(SV_MSG_UNCREDIT, 0, m->seq)->frames = (uint32_t)ds.cred_n;
		ds.cred_h = ds.cred_n = 0;
		break;
	default:
		uc_ctl(SV_MSG_ERROR, -EINVAL, m->seq);
	}
	lck_mtx_unlock(&sv_lock);
	if (fills) {
		lck_mtx_unlock(&sv_fill_lock);
	}
	return err;
}

static void
uc_msg(struct sweet_venus_msg *out, uint16_t type)
{
	bzero(out, sizeof(*out));
	out->magic = SV_MAGIC;
	out->version = SV_PROTO_VERSION;
	out->type = type;
	out->codec = ds.hevc ? SV_CODEC_HEVC : SV_CODEC_H264;
	out->width = ds.cw;
	out->height = ds.ch;
	out->frames = (uint32_t)ds.frames;
}

int
sweet_venus_uc_recv(int cid, struct sweet_venus_msg *out, uint64_t uaddr, uint32_t cap, uint32_t timeout_ms,
    uint32_t *needed)
{
	int err = ETIMEDOUT;
	*needed = 0;
	lck_mtx_lock(&sv_lock);
	for (uint32_t t = 0;; t++) {
		if (cid != g_uc_owner) {
			err = EPIPE;
			break;
		}
		if (g_uc_nctl) {
			*out = g_uc_ctl[0];
			memmove(&g_uc_ctl[0], &g_uc_ctl[1], sizeof(g_uc_ctl[0]) * (size_t)--g_uc_nctl);
			err = 0;
			break;
		}
		if (ds.open && !ds.rn && !ds.err && !ds.eos) {
			if (pump(0, 0)) {
				ds.err = -EIO;
			}
			uc_reconfig();
		}
		if (ds.open && ds.rn && ds.ready[ds.rh].enc) {
			struct vbuf *b = &ds.opb[ds.ready[ds.rh].opb];
			uint32_t len = ds.ready[ds.rh].filled, off = ds.ready[ds.rh].off;
			*needed = len;
			if (cap < len || !uaddr) {
				err = ENOSPC;
				break;
			}
			const uint8_t *src = win_inval(b, off + len) + off;
			if (g_encdump) {
				enc_dump(src, len);
			}
			if (copyout(src, (user_addr_t)uaddr, len)) {
				err = EFAULT;
				break;
			}
			bzero(out, sizeof(*out));
			out->magic = SV_MAGIC;
			out->version = SV_PROTO_VERSION;
			out->type = SV_MSG_ENC_DATA;
			out->len = len;
			out->flags = ds.ready[ds.rh].flags;
			out->pic_type = ds.ready[ds.rh].pic;
			out->pts = ds.ready[ds.rh].pts;
			out->seq = ds.ready[ds.rh].seq;
			out->frames = ds.enc_out;
			ds.rh = (ds.rh + 1) % 16;
			ds.rn--;
			if (!ds.eos) {
				(void)ftb(0, b);
			}
			err = 0;
			break;
		}
		if (ds.open && ds.rn) {
			uint32_t size = ds.ystride * ds.yscan * 3u / 2u;
			struct vbuf *b = &ds.opb[ds.ready[ds.rh].opb];
			uint64_t t0 = mach_absolute_time(), ns = 0;
			uint32_t surface = 0;
			/* relish38: into a lent IOSurface first (one cached copy in the kernel, nothing for the client to copy) */
			while (ds.cred_n && !surface) {
				uint32_t id = ds.cred[ds.cred_h];
				ds.cred_h = (ds.cred_h + 1) % 16;
				ds.cred_n--;
				int e = sweet_venus_surf_place(id, win_inval(b, size), ds.ystride, ds.yscan, ds.cx, ds.cy, ds.cw, ds.ch);
				if (e) {
					struct sweet_venus_msg *r = uc_ctl(SV_MSG_UNCREDIT, -e, 0);
					r->surface = id;
					r->width = ds.cw;
					r->height = ds.ch;
				} else {
					surface = id;
				}
			}
			if (!surface) {
				*needed = size;
				if (cap < size || !uaddr) {
					err = ENOSPC;
					break;
				}
				if (copyout(win_inval(b, size), (user_addr_t)uaddr, size)) {
					err = EFAULT;
					break;
				}
				ds.copied++;
			} else {
				ds.placed++;
			}
			absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
			uc_msg(out, SV_MSG_DECODED);
			out->surface = surface;
			out->len = surface ? 0 : size;
			out->pts = ds.ready[ds.rh].pts;
			out->flags = ds.ready[ds.rh].flags;
			out->stride = ds.ystride;
			out->scanlines = ds.yscan;
			out->crop_x = ds.cx;
			out->crop_y = ds.cy;
			out->filled = ds.ready[ds.rh].filled;
			out->pic_type = ds.ready[ds.rh].pic;
			out->seq = ds.out++;
			out->copy_us = (uint32_t)(ns / 1000);
			ds.rh = (ds.rh + 1) % 16;
			ds.rn--;
			g_uc_frames_total++;
			if (!ds.eos) {
				(void)ftb(1, b);
			}
			err = 0;
			break;
		}
		if (ds.err && !ds.err_told) {
			ds.err_told = true;
			ds.cred_h = ds.cred_n = 0;                 /* the client releases its lent surfaces at ERROR */
			uc_msg(out, SV_MSG_ERROR);
			out->status = ds.err > 0 ? -ds.err : ds.err;
			g_uc_last_err = out->status;
			err = 0;
			break;
		}
		if (ds.eos && !ds.rn && !ds.eos_told) {
			ds.eos_told = true;
			ds.cred_h = ds.cred_n = 0;                 /* ... and at EOS_DONE */
			note("client %s: %d pictures, %u into lent surfaces, %u copied out", g_uc_name, ds.frames, ds.placed,
			    ds.copied);
			uc_msg(out, SV_MSG_EOS_DONE);
			err = 0;
			break;
		}
		if (t >= timeout_ms || g_uc_stop) {
			break;
		}
		lck_mtx_unlock(&sv_lock);
		delay(1000);
		lck_mtx_lock(&sv_lock);
	}
	if (g_uc_stop && err == ETIMEDOUT) {
		err = ECANCELED;
	}
	lck_mtx_unlock(&sv_lock);
	return err;
}

void
sweet_venus_uc_info(struct sweet_venus_info *info)
{
	lck_mtx_lock(&sv_lock);
	info->abi_version = SWEET_VENUS_ABI_VERSION;
	info->kernel_active = (uint32_t)g_venus_kernel;
	info->hw_up = g_stage == 4;
	info->sess_state = ds.open ? 1u : 0u;
	info->clients = g_uc_owner >= 0 ? 1u : 0u;
	info->sessions_total = g_uc_sessions;
	info->frames_total = g_uc_frames_total;
	info->last_err = g_uc_last_err;
	info->width = ds.cw;
	info->height = ds.ch;
	lck_mtx_unlock(&sv_lock);
}

extern void sweet_venus_publish(void);          /* iokit/Kernel/arm/SweetVenus.cpp */
static thread_call_t g_publish_call;

static void
venus_publish_now(__unused thread_call_param_t a, __unused thread_call_param_t b)
{
	sweet_venus_publish();
}

/* called from sweet_ufs's start (both OSes): publishes the SweetVenus service; the hardware stays off */
void sweet_venus_start(void);
void
sweet_venus_start(void)
{
	if (!g_publish_call && (g_publish_call = thread_call_allocate(venus_publish_now, NULL)) != NULL) {
		thread_call_enter(g_publish_call);
	}
}

static int
sysctl_sweet_venus_state SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char *s = kalloc_data(2200, Z_WAITOK);
	if (!s) {
		return ENOMEM;
	}
	snprintf(s, 2200, "stage %d: %s\n", g_stage, g_msg);
	int error = SYSCTL_OUT(req, s, strlen(s) + 1);
	kfree_data(s, 2200);
	return error;
}

static int
sysctl_sweet_venus_step SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int v = g_stage, changed = 0;
	int error = sysctl_io_number(req, v, sizeof(v), &v, &changed);
	if (error || !changed) {
		return error;
	}
	lck_mtx_lock(&sv_lock);
	g_msg[0] = 0;
	if (!map_all()) {
		note("could not map the clock controllers / codec");
		error = ENOMEM;
	} else if (g_uc_owner >= 0) {
		note("a client (%s) has the codec: steps wait until it closes", g_uc_name);
		error = EBUSY;
	} else if (v == 1 || v == 2) {
		if (g_stage == 0) {
			error = step_power();
			if (!error) {
				g_stage = 1;
			}
		}
		if (!error && v == 2 && g_stage == 1) {
			error = step_firmware();
			if (!error) {
				g_stage = 2;
			}
		}
	} else if (v == 3 || v == 4) {
		venus_down();
		if (v == 4) {
			error = venus_up();
		}
	} else if (v == 5) {
		error = step_decode_test();
	} else {
		error = EINVAL;
	}
	lck_mtx_unlock(&sv_lock);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_venus_step, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_venus_step, "I", "Venus: 1 power, 2 + firmware boot, 3 shut down, 4 stage 2 (SMMU, queues, SYS_INIT), 5 H.264 decode test (2026-12-21)");
SYSCTL_PROC(_kern, OID_AUTO, sweet_venus_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_venus_state, "A", "Venus stage 1: what the last steps did (2026-12-21)");
#endif

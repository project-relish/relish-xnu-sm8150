/*
 * GUACAMOLE (OnePlus 7 Pro, SM8150): Adreno 640 bring-up, stage 1.
 *
 * sweetgpu=1: read-only state probe (default off).
 * sweetgpu=2: stage 1, then power the GPU CX domain and the GMU's clocks
 *   (gpll0 votes, GCC memnoc/snoc/axi, CX GDSC, GMU RCG 200 MHz from
 *   GPLL0_OUT_MAIN_DIV / 1.5 = CFG 0x602, gpucc ahb/cxo/cx_gmu/snoc/apb),
 *   read the GMU (CM3 held in reset), test ITCM/DTCM write/readback, and
 *   dump the GPU SMMU read-only. No firmware, no RPMh votes (the CPUs/UFS
 *   already hold CX), the GMU is never released from reset.
 * sweetgpu=3: stage 2, then GMU memory (icache/dcache/HFI/log/debug/dummy),
 *   the firmware's DDR blocks copied from ADT /sweet-gpu, and the GPU SMMU
 *   context bank 0 + exact SMRs for the GMU streams; GMU still in reset.
 * sweetgpu=4: stage 3, then HFI queue table, RSC/PDC microcode, TCM blocks,
 *   boot registers, release the GMU and wait for its init result.
 * sweetgpu=5: stage 4, then the HFI v2 handshake (perf table from cmd-db
 *   ARC levels, bw table, CORE_FW_START, START).
 * sweetgpu=6: stage 5, then a GX perf vote and OOB GPU_SET: the GMU powers
 *   GX; read RBBM/CP status (no GPU register writes).
 * sweetgpu=7: stage 6, then a GPU SMMU context (CB1), GPU memory (SQE,
 *   ring, RPTR shadow) and Linux hw_init's register programming; the CP is
 *   not started (CP_SQE_CNTL untouched).
 * sweetgpu=8: stage 7, then CP_SQE_CNTL = 1 and a ring with CP_ME_INIT +
 *   CP_WHERE_AM_I; wait for the read pointer to reach the write pointer.
 * sweetgpu=9: stage 8, then the a640 zap shader through SCM PAS (id 13) and
 *   CP_SET_SECURE_MODE(0).
 * sweetgpu=10: stage 9, then an indirect-buffer + fence self-test (the
 *   Mesa submit path, in the kernel).
 * sweetgpu=11: stage 10, then keep the GPU running and publish the
 *   redwood_gpu_* backend + RedwoodGPU user client for Mesa.
 * It reports how ABL leaves the GPU subsystem: the GCC clocks feeding the
 * GPU and its GMU, the GPU clock controller's CX/GX power domains (GDSCs)
 * and branch clocks, the GMU clock source, the speed bin fuse, and whether
 * the firmware files the next stages need are on the root volume. It never
 * writes a register and reads GMU/GPU-SMMU registers only if their power
 * domain and interface clocks are on (an unclocked block hangs the bus).
 *
 * Facts (registers only, no code copied):
 *  - live DT: kgsl-3d0 0x2c00000 (chipid 0x06040001), GMU 0x2c6a000 + 0x30000,
 *    GMU PDC cfg/seq 0xb290000/0xb490000, gpucc 0x2c90000 + 0x9000
 *    ("qcom,gpucc-sm8150"), GPU SMMU 0x2ca0000 (qsmmu-v500), speed bin
 *    qfprom 0x780000 + 0x4130 mask 0xe0000000 shift 29, zap "a640_zap".
 *  - Linux drivers/clk/qcom/gpucc-sm8150.c: CX GDSCR 0x106c (hw ctrl
 *    0x1540), GX GDSCR 0x100c, GMU RCG 0x1120, CBCRs cxo_aon 0x1004,
 *    gx_gmu 0x1064, ahb 0x1078, crc_ahb 0x107c, cx_apb 0x1088,
 *    cx_snoc_dvm 0x108c, cx_gmu 0x1098, cxo 0x109c.
 *  - Linux drivers/clk/qcom/gcc-sm8150.c: gpu_cfg_ahb 0x71004, memnoc_gfx
 *    0x7100c, snoc_dvm_gfx 0x71018, ddrss_gpu_axi 0x71154, gpu_iref
 *    0x8c010, gpll0 / gpll0_div votes 0x52004 bits 15 / 16.
 *  - The stage plan follows the A618 bring-up on SM7150 by mxtpasontop's
 *    ios-sweet gpu branch and Bergamota's GPU_A630_BRINGUP.md (structure
 *    only).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/vnode.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <arm/caches_internal.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern kern_return_t thread_terminate(thread_t);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern int sweet_cmd_db_aux(const char *res, uint16_t *out, unsigned max, unsigned *count);
extern lck_grp_t *lck_grp_alloc_init(const char *, lck_grp_attr_t *);
extern lck_mtx_t *lck_mtx_alloc_init(lck_grp_t *, lck_attr_t *);
extern void lck_mtx_lock(lck_mtx_t *);
extern void lck_mtx_unlock(lck_mtx_t *);
extern int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);
extern void IOSleep(unsigned milliseconds);
extern unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);  /* sweet_sleep.c */
static void gpu_ddr_vote(void);
extern void sweet_rpmh_vote_note(const char *name, int error);
void sweet_gpu_probe(void);

#define GCC_PA            0x00100000u
#define GCC_SIZE          0x00090000u
#define GPUCC_PA          0x02c90000u
#define GPUCC_SIZE        0x00009000u
#define QFPROM_PA         0x00780000u
#define QFPROM_SIZE       0x00007000u
#define SPEED_BIN_OFF     0x4130u
static unsigned gpu_speed_bin;
static unsigned gpu_top_level = 5;
static const uint32_t gpu_level_khz[] = {0, 257000, 345000, 427000, 499200, 585000, 675000};
static const unsigned gpu_level_vote[] = {0, 64, 128, 192, 224, 256, 320};

#define GMU_PA            0x02c6a000u
#define GMU_SIZE          0x00030000u
#define SMMU_PA           0x02ca0000u
#define SMMU_SIZE         0x00010000u
/* GMU registers: Linux a6xx_gmu.xml.h dword numbers, byte offset = n * 4
 * from the GMU block (KGSL numbers them from the GPU base: n*4 - 0x6a000). */
#define GMU_ITCM          (0x0c00u * 4)  /* CM3_ITCM_START, 16 KiB */
#define GMU_DTCM          (0x1c00u * 4)  /* CM3_DTCM_START, 16 KiB */
#define GMU_FW_INIT       (0x501cu * 4)  /* CM3_FW_INIT_RESULT (0090-0092 read 0x1cfa*4: wrong) */
#define GMU_SYSRESET      (0x5000u * 4)  /* CM3_SYSRESET: 1 = held in reset */
#define CBCR_CLK_OFF      (1u << 31)
#define GDSC_PWR_ON       (1u << 31)

static const struct { uint32_t off; const char *name; } gcc_regs[] = {
	{0x71004, "gpu_cfg_ahb"},
	{0x7100c, "gpu_memnoc_gfx"},
	{0x71018, "gpu_snoc_dvm_gfx"},
	{0x71154, "ddrss_gpu_axi"},
	{0x8c010, "gpu_iref"},
};

static const struct { uint32_t off; const char *name; } gpucc_cbcrs[] = {
	{0x1004, "cxo_aon"},
	{0x1064, "gx_gmu"},
	{0x1078, "ahb"},
	{0x107c, "crc_ahb"},
	{0x1088, "cx_apb"},
	{0x108c, "cx_snoc_dvm"},
	{0x1098, "cx_gmu"},
	{0x109c, "cxo"},
};

static const char *const gpu_fw[] = {
	"/usr/standalone/firmware/sweet/a640_gmu.bin",
	"/usr/standalone/firmware/sweet/a630_sqe.fw",
	"/usr/standalone/firmware/sweet/a640_zap.mdt",
	"/usr/standalone/firmware/sweet/a640_zap.b00",
	"/usr/standalone/firmware/sweet/a640_zap.b01",
	"/usr/standalone/firmware/sweet/a640_zap.b02",
};

/*
 * MMIO through explicit single-register LDR/STR with a base-only address:
 * always a valid ISS syndrome (ISV=1) if the access traps to a hypervisor
 * that emulates it (Qualcomm's QHEE does this for SMMU stage-2 state). A
 * plain volatile access may compile to post-indexed or paired forms in a
 * loop, which a trapping hypervisor cannot decode.
 */
static inline uint32_t
rd(vm_offset_t base, uint32_t off)
{
	uint32_t v;
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile ("ldr %w0, [%1]" : "=r"(v) : "r"(p) : "memory");
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static void
gpu_wait_ms(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&gpu_wait_ms, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
gpu_fw_report(void)
{
	vfs_context_t ctx = vfs_context_kernel();
	for (unsigned i = 0; i < sizeof(gpu_fw) / sizeof(gpu_fw[0]); ++i) {
		vnode_t vp = NULLVP;
		int err = vnode_lookup(gpu_fw[i], 0, &vp, ctx);
		if (err) {
			printf("SWEET GPU: fw %s: missing (%d)\n", gpu_fw[i], err);
			continue;
		}
		struct vnode_attr va;
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_data_size);
		err = vnode_getattr(vp, &va, ctx);
		printf("SWEET GPU: fw %s: %llu bytes (%d)\n", gpu_fw[i],
		    err ? 0ULL : (unsigned long long)va.va_data_size, err);
		vnode_put(vp);
	}
}


static bool
wait_bits(vm_offset_t base, uint32_t off, uint32_t mask, bool set, unsigned us)
{
	for (unsigned i = 0; i < us; ++i) {
		uint32_t v = rd(base, off);
		if (set ? (v & mask) == mask : (v & mask) == 0) {
			return true;
		}
		delay(1);
	}
	return false;
}

static inline void
wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile ("str %w0, [%1]" : : "r"(v), "r"(p) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

static bool
branch_on(vm_offset_t base, uint32_t off, const char *name, bool poll)
{
	wr(base, off, rd(base, off) | 1u);
	bool ok = !poll || wait_bits(base, off, CBCR_CLK_OFF, false, 200);
	printf("SWEET GPU: enable %-16s %#x = %#010x%s\n", name, off, rd(base, off),
	    ok ? "" : " (still off)");
	return ok;
}

/* With boot-arg ufslogsecs=1 the persistent log flushes every second: a
 * pause before a risky access keeps the last line if the access hangs.
 * 2026-11-26 (faster startup): the 2.5 s pause only when ufslogsecs is on the command line (bring-up debugging);
 * the 16 pauses were ~40 s of every boot. */
static void
gpu_checkpoint(const char *what)
{
	static int pause = -1;
	if (pause < 0) {
		unsigned secs;
		pause = PE_parse_boot_argn("ufslogsecs", &secs, sizeof(secs)) ? 1 : 0;
	}
	printf("SWEET GPU: checkpoint: %s\n", what);
	if (pause) {
		gpu_wait_ms(2500);
	}
}

static void
gpu_smmu_dump(void)
{
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	if (!smmu) {
		printf("SWEET GPU: SMMU map failed\n");
		return;
	}
	uint32_t cr0 = rd(smmu, 0x0), idr0 = rd(smmu, 0x20), idr1 = rd(smmu, 0x24);
	unsigned nsmr = idr0 & 0xffu;
	unsigned pgshift = (idr1 & (1u << 31)) ? 16 : 12;
	unsigned numpage = 1u << (((idr1 >> 28) & 7u) + 1);
	unsigned ncb = idr1 & 0xffu;
	uint32_t cbbase = numpage << pgshift;
	printf("SWEET GPU: smmu sCR0 %#x IDR0 %#x IDR1 %#x: %u SMRs, %u CBs at +%#x\n",
	    cr0, idr0, idr1, nsmr, ncb, cbbase);
	printf("SWEET GPU: smmu sGFSR %#x sGFSYNR0 %#x sGFAR %#x\n",
	    rd(smmu, 0x48), rd(smmu, 0x50), rd(smmu, 0x40));
	if (cbbase + 0x1000u <= SMMU_SIZE) {
		gpu_checkpoint("about to read context bank 0");
		printf("SWEET GPU: smmu CB0 SCTLR %#x TTBR0 %#x FSR %#x\n",
		    rd(smmu, cbbase + 0x0), rd(smmu, cbbase + 0x20), rd(smmu, cbbase + 0x58));
	}
	gpu_checkpoint("about to read SMR0 (one LDR)");
	printf("SWEET GPU: smmu SMR0 %#010x\n", rd(smmu, 0x800));
	gpu_checkpoint("SMR0 read survived; about to read S2CR0");
	printf("SWEET GPU: smmu S2CR0 %#010x\n", rd(smmu, 0xc00));
	for (unsigned i = 1; i < nsmr && i < 16; ++i) {
		printf("SWEET GPU: smmu SMR%u %#010x S2CR%u %#010x\n", i,
		    rd(smmu, 0x800 + 4 * i), i, rd(smmu, 0xc00 + 4 * i));
	}
}

static bool
gpu_stage2(vm_offset_t gcc, vm_offset_t gpucc)
{
	printf("SWEET GPU: stage 2: CX domain + GMU clocks\n");
	wr(gcc, 0x52004, rd(gcc, 0x52004) | (1u << 15) | (1u << 16)); /* gpll0, gpll0_div */
	printf("SWEET GPU: gcc vote 0x52004=%#x\n", rd(gcc, 0x52004));

	/* CX GDSC first: the GPU-side branches (snoc_dvm_gfx, gpucc cx_*) only
	 * report running once their domain is powered (v1 enabled snoc_dvm_gfx
	 * before CX and it stayed "off"). */
	wr(gpucc, 0x106c, rd(gpucc, 0x106c) & ~1u);
	bool cx = wait_bits(gpucc, 0x106c, GDSC_PWR_ON, true, 2000);
	printf("SWEET GPU: CX GDSC %s: gdscr %#010x hw-ctrl %#010x\n", cx ? "on" : "TIMEOUT",
	    rd(gpucc, 0x106c), rd(gpucc, 0x1540));
	if (!cx) {
		return false;
	}
	branch_on(gcc, 0x7100c, "gpu_memnoc_gfx", false);   /* BRANCH_VOTED */
	branch_on(gcc, 0x71018, "gpu_snoc_dvm_gfx", true);
	branch_on(gcc, 0x71154, "ddrss_gpu_axi", false);    /* BRANCH_VOTED */

	/* GMU RCG: GPLL0_OUT_MAIN_DIV (source 6) / 1.5 (HID 2) = 200 MHz. */
	wr(gpucc, 0x1124, (6u << 8) | 2u);
	wr(gpucc, 0x1120, rd(gpucc, 0x1120) | 1u);
	bool upd = wait_bits(gpucc, 0x1120, 1u, false, 500);
	printf("SWEET GPU: GMU RCG 200 MHz %s: cmd %#x cfg %#x\n", upd ? "set" : "UPDATE TIMEOUT",
	    rd(gpucc, 0x1120), rd(gpucc, 0x1124));
	if (!upd) {
		return false;
	}
	bool ok = branch_on(gpucc, 0x1078, "gpucc ahb", true);
	ok &= branch_on(gpucc, 0x109c, "gpucc cxo", true);
	ok &= branch_on(gpucc, 0x1098, "gpucc cx_gmu", true);
	branch_on(gpucc, 0x108c, "gpucc cx_snoc_dvm", true);
	branch_on(gpucc, 0x1088, "gpucc cx_apb", true);
	printf("SWEET GPU: GMU RCG after enable: cmd %#x (root %s)\n", rd(gpucc, 0x1120),
	    (rd(gpucc, 0x1120) & (1u << 31)) ? "off" : "on");
	if (!ok) {
		printf("SWEET GPU: GMU interface clocks not running: GMU not read\n");
		return false;
	}

	vm_offset_t gmu = ml_io_map(GMU_PA, GMU_SIZE);
	if (!gmu) {
		printf("SWEET GPU: GMU map failed\n");
		return false;
	}
	uint32_t rst = rd(gmu, GMU_SYSRESET);
	printf("SWEET GPU: GMU CM3_SYSRESET %#x (1 = in reset) FW_INIT_RESULT %#x\n",
	    rst, rd(gmu, GMU_FW_INIT));
	if (rst != 1) {
		printf("SWEET GPU: GMU core not held in reset: TCMs not touched\n");
	} else {
		const uint32_t pat[2] = {0x5a5aa5a5u, 0xc0ffee11u};
		const uint32_t tcm[2] = {GMU_ITCM, GMU_DTCM};
		for (unsigned i = 0; i < 2; ++i) {
			uint32_t old = rd(gmu, tcm[i]);
			wr(gmu, tcm[i], pat[i]);
			uint32_t back = rd(gmu, tcm[i]);
			wr(gmu, tcm[i], old);
			printf("SWEET GPU: %s write %#x read %#x: %s\n", i ? "DTCM" : "ITCM",
			    pat[i], back, back == pat[i] ? "ok" : "MISMATCH");
		}
	}
	uint32_t snoc = rd(gcc, 0x71018), apb = rd(gpucc, 0x1088);
	printf("SWEET GPU: recheck gpu_snoc_dvm_gfx %#010x (%s), gpucc cx_apb %#010x (%s)\n",
	    snoc, (snoc & CBCR_CLK_OFF) ? "off" : "on", apb, (apb & CBCR_CLK_OFF) ? "off" : "on");
	if (snoc & CBCR_CLK_OFF) {
		/* v1 crashed (CrashDump) right after reading the SMMU ID registers,
		 * with snoc_dvm_gfx (an SMMU clock in the live DT) still off. */
		printf("SWEET GPU: SMMU clock snoc_dvm_gfx off: SMMU not read\n");
	} else {
		gpu_checkpoint("about to read the GPU SMMU");
		gpu_smmu_dump();
	}
	printf("SWEET GPU: stage 2 done (CX and GMU clocks left on, GMU in reset)\n");
	return rst == 1;
}

/*
 * ===== Stage 3: GMU memory + GPU SMMU context for the GMU (no GMU boot) =====
 *
 * The A640 GMU firmware is in Linux's block format (a640_gmu.bin, ADT
 * /sweet-gpu gmu-firmware): blocks for ITCM (0x0, 16 KiB) and DTCM
 * (0x40000, 16 KiB) plus blocks for "icache" (GMU VA 0x4000, 256K-16K) and
 * "dcache" (VA 0x44000, 256K-16K) in DDR (Linux a6xx_gmu.c allocates these
 * for the a640 family). So, unlike the A618 (raw image, TCM only), the GMU
 * reaches DDR through the GPU SMMU from its first instruction: the SMMU
 * context must exist before it is released from reset (stage 4).
 *
 * Memory: one physically contiguous, cacheable 1 MiB block; the CPU writes
 * it and cleans it to PoC; the SMMU walks NC tables and the PTEs map the
 * pages Normal-NC, so the GMU sees DDR directly. (VM_WIMG_WCOMB via
 * pmap_set_cache_attributes is avoided: on this kernel its cache flush
 * truncates PAs above 4 GiB, see mxtpasontop's 0083.)
 * SMMU (ARM SMMU-500, 4 KiB pages, CBs at +0x8000): CB0, AArch64 stage 1
 * with stage 2 bypass, 32-bit VA, 3-level 4 KiB tables; exact SMRs for the
 * GMU stream IDs 4/5 (DT gmu_user/gmu_kernel, iommus mask 0x400, so also
 * 0x404/0x405) -> CB0. Masked SMRs did not stick on SM7150 (mxtpasontop).
 * All register numbers: ARM SMMUv2 architecture; layout: live DT + Linux.
 */
#define GMEM_SIZE        0x100000u
#define GMEM_PT          0x00000u   /* L1, L2a, L2b, L3a, L3b, L3c (4 KiB each) */
#define GMEM_ICACHE      0x10000u   /* GMU VA 0x4000,  0x3c000 */
#define GMEM_DCACHE      0x50000u   /* GMU VA 0x44000, 0x3c000 */
#define GMEM_HFI         0x90000u   /* GMU VA 0x60100000, 16 KiB */
#define GMEM_DUMMY       0x98000u   /* GMU VA 0x60000000, 4 KiB */
#define GMEM_DEBUG       0x9c000u   /* GMU VA 0x60200000, 16 KiB */
#define GMEM_LOG         0xa0000u   /* GMU VA 0x60300000, 16 KiB */
#define GVA_ICACHE       0x00004000u
#define GVA_DCACHE       0x00044000u
#define GVA_DUMMY        0x60000000u
#define GVA_HFI          0x60100000u
#define GVA_DEBUG        0x60200000u
#define GVA_LOG          0x60300000u
#define CACHE_SIZE       0x3c000u

#define PTE_TABLE        3ull
#define PTE_PAGE         3ull
#define PTE_AF           (1ull << 10)
#define PTE_SH_OS        (2ull << 8)
#define PTE_AP_UNPRIV    (1ull << 6)   /* EL0+EL1 RW; absent = privileged only */

static vm_offset_t gmem;      /* kernel VA of the block */
static uint64_t gmem_pa;

static inline void
wr64(vm_offset_t base, uint32_t off, uint64_t v)
{
	volatile uint64_t *p = (volatile uint64_t *)(base + off);
	__asm__ volatile ("str %x0, [%1]" : : "r"(v), "r"(p) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline uint64_t
rd64(vm_offset_t base, uint32_t off)
{
	uint64_t v;
	volatile uint64_t *p = (volatile uint64_t *)(base + off);
	__asm__ volatile ("ldr %x0, [%1]" : "=r"(v) : "r"(p) : "memory");
	return v;
}

static uint64_t *
pt(unsigned idx)
{
	return (uint64_t *)(gmem + GMEM_PT + idx * 0x1000u);
}

static uint64_t
pt_pa(unsigned idx)
{
	return gmem_pa + GMEM_PT + idx * 0x1000u;
}

/* Map [va, va+len) -> gmem offset off, 4 KiB pages, in the L3 table l3. */
static void
pt_map(unsigned l3, uint32_t va, uint32_t off, uint32_t len, bool priv)
{
	uint64_t *t = pt(l3);
	for (uint32_t o = 0; o < len; o += 0x1000u) {
		unsigned i = ((va + o) >> 12) & 0x1ffu;
		t[i] = (gmem_pa + off + o) | PTE_AF | PTE_SH_OS | (priv ? 0 : PTE_AP_UNPRIV) | PTE_PAGE;
	}
}

static bool
gpu_gmem_setup(void)
{
	if (gmem == 0) {
		vm_offset_t kva;
		if (kmem_alloc_contig(kernel_map, &kva, GMEM_SIZE, PAGE_MASK, 0, 0,
		    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			printf("SWEET GPU: no contiguous GMU memory\n");
			return false;
		}
		ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)kva);
		if (!pn) {
			printf("SWEET GPU: GMU memory has no physical page\n");
			return false;
		}
		gmem = kva;
		gmem_pa = ptoa_64(pn);
	}
	/* Tables: L1[0] -> L2a (0..1G), L1[1] -> L2b (1G..2G);
	 * L2a[0] -> L3a (0..2M); L2b[256] -> L3b (0x60000000..), L2b[257] -> L3c. */
	bzero(pt(0), 6 * 0x1000u);
	pt(0)[0] = pt_pa(1) | PTE_TABLE;
	pt(0)[1] = pt_pa(2) | PTE_TABLE;
	pt(1)[0] = pt_pa(3) | PTE_TABLE;
	pt(2)[256] = pt_pa(4) | PTE_TABLE;
	pt(2)[257] = pt_pa(5) | PTE_TABLE;
	pt_map(3, GVA_ICACHE, GMEM_ICACHE, CACHE_SIZE, true);   /* Linux: IOMMU_PRIV */
	pt_map(3, GVA_DCACHE, GMEM_DCACHE, CACHE_SIZE, true);
	pt_map(4, GVA_DUMMY, GMEM_DUMMY, 0x1000u, false);
	pt_map(4, GVA_HFI, GMEM_HFI, 0x4000u, false);
	pt_map(5, GVA_DEBUG, GMEM_DEBUG, 0x4000u, false);
	pt_map(5, GVA_LOG, GMEM_LOG, 0x4000u, false);
	flush_dcache64((addr64_t)gmem, GMEM_SIZE, FALSE);
	printf("SWEET GPU: GMU memory %#llx (+%#x), tables at %#llx\n", (unsigned long long)gmem_pa,
	    GMEM_SIZE, (unsigned long long)pt_pa(0));
	return true;
}

/* Firmware from ADT /sweet-gpu: report blocks, copy the DDR ones. */
static const uint32_t *gmu_fw;
static unsigned gmu_fw_size;

static bool
gpu_fw_blocks(bool copy)
{
	DTEntry node;
	const void *prop;
	unsigned int size;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, "gmu-firmware", &prop, &size) != kSuccess) {
		printf("SWEET GPU: no /sweet-gpu gmu-firmware in the ADT\n");
		return false;
	}
	gmu_fw = (const uint32_t *)prop;
	gmu_fw_size = size;
	unsigned nblk = 0, bad = 0;
	for (unsigned o = 0; o + 16u <= size; ) {
		const uint32_t *b = (const uint32_t *)((uintptr_t)prop + o);
		uint32_t addr = b[0], len = b[1];
		const char *where = "?";
		if (len & 3u || o + 16u + len > size) {
			printf("SWEET GPU: fw block at %#x: bad size %#x\n", o, len);
			return false;
		}
		if (addr < 0x4000u && addr + len <= 0x4000u) {
			where = "ITCM";
		} else if (addr >= 0x40000u && addr + len <= 0x44000u) {
			where = "DTCM";
		} else if (addr >= GVA_ICACHE && addr + len <= GVA_ICACHE + CACHE_SIZE) {
			where = "icache";
			if (copy) {
				memcpy((void *)(gmem + GMEM_ICACHE + (addr - GVA_ICACHE)), &b[4], len);
			}
		} else if (addr >= GVA_DCACHE && addr + len <= GVA_DCACHE + CACHE_SIZE) {
			where = "dcache";
			if (copy) {
				memcpy((void *)(gmem + GMEM_DCACHE + (addr - GVA_DCACHE)), &b[4], len);
			}
		} else {
			bad++;
		}
		printf("SWEET GPU: fw block %u addr %#x size %#x -> %s\n", nblk, addr, len, where);
		nblk++;
		o += 16u + len;
	}
	if (copy) {
		flush_dcache64((addr64_t)gmem, GMEM_SIZE, FALSE);
	}
	printf("SWEET GPU: gmu firmware %u bytes, %u blocks, %u unplaced\n", size, nblk, bad);
	return bad == 0;
}

/* SMMU: GR0 page 0, GR1 page 1, CB n at 0x8000 + n * 0x1000 (4 KiB pages). */
#define SMMU_GR1         0x1000u
#define SMMU_CB0         0x8000u
static const uint32_t gmu_sids[4] = {0x004u, 0x005u, 0x404u, 0x405u};

static bool
gpu_smmu_gmu_context(void)
{
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	if (!smmu) {
		return false;
	}
	/* CB0: disable while (re)programming. */
	wr(smmu, SMMU_CB0 + 0x000, 0);
	wr(smmu, SMMU_GR1 + 0x000, (1u << 16) | (0xfu << 12) | (3u << 8) | 1u); /* CBAR0: S1, WB, NSH, VMID 1 */
	wr(smmu, SMMU_GR1 + 0x800, 1u);                                         /* CBA2R0: VA64 */
	wr(smmu, SMMU_CB0 + 0x010, (7u << 15) | (1u << 4) | 1u);                /* TCR2: SEP, AS, PASIZE 36 */
	wr64(smmu, SMMU_CB0 + 0x020, pt_pa(0));                                 /* TTBR0, ASID 0 */
	wr64(smmu, SMMU_CB0 + 0x028, 0);                                        /* TTBR1 */
	wr(smmu, SMMU_CB0 + 0x030, 32u | (2u << 12) | (1u << 23));              /* TCR: T0SZ 32, NC walks, OS, 4K, EPD1 */
	wr(smmu, SMMU_CB0 + 0x034, 0);                                          /* CONTEXTIDR */
	wr(smmu, SMMU_CB0 + 0x038, 0xf404ff44u);                                /* MAIR0: NC, WB, DEV, INC_OCACHE */
	wr(smmu, SMMU_CB0 + 0x03c, 0);
	wr(smmu, SMMU_CB0 + 0x058, rd(smmu, SMMU_CB0 + 0x058));                 /* clear FSR */
	/* TLB: invalidate CB0, sync. */
	wr(smmu, SMMU_CB0 + 0x618, 0);
	wr(smmu, SMMU_CB0 + 0x7f0, 0);
	bool sync = wait_bits(smmu, SMMU_CB0 + 0x7f4, 1u, false, 1000);
	/* Streams: S2CR first (translate via CB0), then the exact SMR. */
	for (unsigned i = 0; i < 4; ++i) {
		wr(smmu, 0xc00 + 4 * i, 0u);
		wr(smmu, 0x800 + 4 * i, (1u << 31) | gmu_sids[i]);
	}
	/* Enable translation: M, TRE, AFE, CFRE, CFIE, ASIDPNE. */
	wr(smmu, SMMU_CB0 + 0x000, 0x1067u);
	printf("SWEET GPU: smmu CB0 TLB sync %s; CBAR0 %#x CBA2R0 %#x\n", sync ? "ok" : "TIMEOUT",
	    rd(smmu, SMMU_GR1 + 0x000), rd(smmu, SMMU_GR1 + 0x800));
	printf("SWEET GPU: smmu CB0 SCTLR %#x TCR %#x TCR2 %#x TTBR0 %#llx MAIR0 %#x FSR %#x\n",
	    rd(smmu, SMMU_CB0 + 0x000), rd(smmu, SMMU_CB0 + 0x030), rd(smmu, SMMU_CB0 + 0x010),
	    (unsigned long long)rd64(smmu, SMMU_CB0 + 0x020), rd(smmu, SMMU_CB0 + 0x038), rd(smmu, SMMU_CB0 + 0x058));
	bool stuck = true;
	for (unsigned i = 0; i < 4; ++i) {
		uint32_t smr = rd(smmu, 0x800 + 4 * i), s2cr = rd(smmu, 0xc00 + 4 * i);
		bool ok = smr == ((1u << 31) | gmu_sids[i]);
		stuck &= ok;
		printf("SWEET GPU: smmu SMR%u %#010x S2CR%u %#010x %s\n", i, smr, i, s2cr,
		    ok ? "" : "(did not stick)");
	}
	printf("SWEET GPU: smmu sGFSR %#x after setup\n", rd(smmu, 0x48));
	return sync && stuck;
}

static bool
gpu_stage3(void)
{
	printf("SWEET GPU: stage 3: GMU memory + SMMU context (GMU stays in reset)\n");
	if (!gpu_gmem_setup()) {
		return false;
	}
	bool fw = gpu_fw_blocks(true);
	gpu_checkpoint("about to program the GPU SMMU (CB0 + SMRs)");
	bool ctx = gpu_smmu_gmu_context();
	printf("SWEET GPU: stage 3 done: firmware %s, SMMU context %s\n",
	    fw ? "placed" : "MISSING/BAD", ctx ? "ok" : "FAILED");
	return fw && ctx;
}

/*
 * ===== Stage 4: cold-boot the GMU firmware =====
 *
 * Sequence and constants follow Linux v6.6 a6xx_gmu.c for the a640 family
 * (a6xx_hfi_init, a6xx_gmu_rpmh_init with pdc_address_offset 0x30090 and
 * TCS3 CMD1 data 3, a6xx_gmu_fw_start/_fw_load/_power_config/_start with
 * idle level ACTIVE); register numbers from a6xx_gmu.xml.h / a6xx.xml.h
 * (GMU: n*4 from 0x2c6a000, RSCC: GMU + 0x23000 + n*4, PDC cfg/seq:
 * 0xb290000/0xb490000 + n*4). Success is FW_INIT_RESULT & 0x1ff == 0x100
 * (0xbabeface for firmware versions <= 0x20010004, DTCM word 0xff8).
 * The GMU is left running, idle; no HFI messages yet (stage 5).
 */
#define GMU_R(n)          ((uint32_t)(n) * 4u)
#define RSCC_R(n)         (0x23000u + (uint32_t)(n) * 4u)
#define PDC_CFG_PA        0x0b290000u
#define PDC_SEQ_PA        0x0b490000u
#define A640_CHIPID       0x06040001u     /* live DT qcom,chipid */
static bool gpu_rewake;

static void
gpu_hfi_table_init(void)
{
	uint32_t *t = (uint32_t *)(gmem + GMEM_HFI);
	bzero(t, 0x4000u);
	/* table header: version, size (bytes as Linux writes it), qhdr0 offset
	 * and qhdr size in dwords, 2 queues, 2 active */
	t[0] = 0;
	t[1] = 24u + 2u * 48u;
	t[2] = 24u >> 2;
	t[3] = 48u >> 2;
	t[4] = 2;
	t[5] = 2;
	for (unsigned q = 0; q < 2; ++q) {
		uint32_t *h = t + 6u + q * 12u;
		h[0] = 1;                                  /* status */
		h[1] = GVA_HFI + 0x1000u * (q + 1u);       /* iova */
		h[2] = (10u << 8) | (q == 0 ? 0u : 1u);    /* type: cmd 0, gmu response 1 */
		h[3] = 0x1000u >> 2;                       /* size (dwords) */
		h[4] = 0;                                  /* msg_size */
		h[5] = 0;                                  /* dropped */
		h[6] = 1;                                  /* rx_watermark */
		h[7] = 1;                                  /* tx_watermark */
		h[8] = 1;                                  /* rx_request */
		h[9] = 0;                                  /* tx_request */
		h[10] = 0;                                 /* read_index */
		h[11] = 0;                                 /* write_index */
	}
	flush_dcache64((addr64_t)(gmem + GMEM_HFI), 0x4000u, FALSE);
}

static bool
gpu_rpmh_init(vm_offset_t gmu)
{
	vm_offset_t pdc = ml_io_map(PDC_CFG_PA, 0x10000);
	vm_offset_t seq = ml_io_map(PDC_SEQ_PA, 0x10000);
	if (!pdc || !seq) {
		printf("SWEET GPU: PDC map failed\n");
		return false;
	}
	wr(gmu, RSCC_R(0x004), 1u << 24);                 /* RSC_STATUS0_DRV0: no SDE clock gating */
	wr(gmu, RSCC_R(0x00b), 1);                        /* PDC_SLAVE_ID_DRV0 */
	wr(gmu, RSCC_R(0x00e), 0);                        /* HIDDEN_TCS_CMD0_DATA */
	wr(gmu, RSCC_R(0x00d), 0);                        /* HIDDEN_TCS_CMD0_ADDR */
	wr(gmu, RSCC_R(0x00e + 2), 0);
	wr(gmu, RSCC_R(0x00d + 2), 0);
	wr(gmu, RSCC_R(0x00e + 4), 0x80000000u);
	wr(gmu, RSCC_R(0x00d + 4), 0);
	wr(gmu, RSCC_R(0x100), 0);                        /* OVERRIDE_START_ADDR */
	wr(gmu, RSCC_R(0x008), 0x4520);                   /* PDC_SEQ_START_ADDR */
	wr(gmu, RSCC_R(0x009), 0x4510);                   /* PDC_MATCH_VALUE_LO */
	wr(gmu, RSCC_R(0x00a), 0x4514);                   /* PDC_MATCH_VALUE_HI */
	static const uint32_t rsc_seq[5] = {0xa7a506a0, 0xa1e6a6e7, 0xa2e081e1, 0xe9a982e2, 0x0020e8a8};
	for (unsigned i = 0; i < 5; ++i) {
		wr(gmu, RSCC_R(0x180 + i), rsc_seq[i]);       /* SEQ_MEM_0_DRV0 */
	}
	static const uint32_t pdc_seq[5] = {0xfebea1e1, 0xa5a4a3a2, 0x8382a6e0, 0xbce3e284, 0x002081fc};
	for (unsigned i = 0; i < 5; ++i) {
		wr(seq, i * 4u, pdc_seq[i]);                  /* PDC_GPU_SEQ_MEM_0 */
	}
	/* TCS1 (power down) and TCS3 (power up): cx/mx/gfx ARC levels */
	const uint32_t tcs[2] = {0x1572, 0x15d6};         /* TCSn_CONTROL; +1 ENABLE, +2 WAIT, +3.. CMD */
	const uint32_t data[2][3] = {{1, 0, 0}, {2, 3, 3}};
	const uint32_t addr[3] = {0x30010, 0x30000, 0x30090};
	for (unsigned t = 0; t < 2; ++t) {
		wr(pdc, (tcs[t] + 1) * 4u, 7);                /* CMD_ENABLE_BANK */
		wr(pdc, (tcs[t] + 2) * 4u, 0);                /* CMD_WAIT_FOR_CMPL_BANK */
		wr(pdc, (tcs[t] + 0) * 4u, 0);                /* CONTROL */
		for (unsigned c = 0; c < 3; ++c) {
			wr(pdc, (tcs[t] + 3 + 4 * c) * 4u, 0x10108);   /* CMDc_MSGID */
			wr(pdc, (tcs[t] + 4 + 4 * c) * 4u, addr[c]);   /* CMDc_ADDR */
			wr(pdc, (tcs[t] + 5 + 4 * c) * 4u, data[t][c]);/* CMDc_DATA */
		}
	}
	wr(pdc, 0x1148 * 4u, 0);                          /* PDC_GPU_SEQ_START_ADDR */
	wr(pdc, 0x1140 * 4u, 0x80000001u);                /* PDC_GPU_ENABLE_PDC */
	/* a6xx_rpmh_stop */
	wr(gmu, GMU_R(0x9307), 1);                        /* RSCC_CONTROL_REQ */
	bool off = wait_bits(gmu, RSCC_R(0x004), 1u << 16, true, 10000);
	wr(gmu, GMU_R(0x9307), 0);
	printf("SWEET GPU: RSC/PDC microcode loaded, RSC %s (status0 %#x)\n",
	    off ? "parked" : "PARK TIMEOUT", rd(gmu, RSCC_R(0x004)));
	return off;
}

static bool
gpu_rpmh_start(vm_offset_t gmu)
{
	wr(gmu, GMU_R(0x9307), 1u << 1);                  /* RSCC_CONTROL_REQ: power on */
	bool ack = wait_bits(gmu, GMU_R(0x9308), 1u << 1, true, 10000);
	bool idle = ack && wait_bits(gmu, RSCC_R(0x101), 0xffffffffu, false, 10000); /* SEQ_BUSY_DRV0 */
	wr(gmu, GMU_R(0x9307), 0);
	if (!gpu_rewake || !ack || !idle) printf("SWEET GPU: RSC power-on ack %s, sequencer %s (busy %#x)\n", ack ? "ok" : "TIMEOUT",
	    idle ? "idle" : "STUCK", rd(gmu, RSCC_R(0x101)));
	return ack && idle;
}

static void
gpu_fw_tcm_load(vm_offset_t gmu)
{
	for (unsigned o = 0; o + 16u <= gmu_fw_size; ) {
		const uint32_t *b = (const uint32_t *)((uintptr_t)gmu_fw + o);
		uint32_t a = b[0], len = b[1], base = 0;
		bool tcm = true;
		if (a < 0x4000u) {
			base = GMU_R(0x0c00) + a;                 /* CM3_ITCM_START */
		} else if (a >= 0x40000u && a < 0x44000u) {
			base = GMU_R(0x1c00) + (a - 0x40000u);    /* CM3_DTCM_START */
		} else {
			tcm = false;
		}
		if (tcm) {
			for (uint32_t i = 0; i < len / 4u; ++i) {
				wr(gmu, base + 4u * i, b[4 + i]);
			}
		}
		o += 16u + len;
	}
}

static void
gpu_gmu_report(vm_offset_t gmu, const char *when)
{
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	printf("SWEET GPU: [%s] FW_INIT_RESULT %#x SYSRESET %#x GMU2HOST %#x AO_HOST %#x\n", when,
	    rd(gmu, GMU_FW_INIT), rd(gmu, GMU_SYSRESET), rd(gmu, GMU_R(0x5192)), rd(gmu, GMU_R(0x9305)));
	if (smmu) {
		uint32_t fsr = rd(smmu, SMMU_CB0 + 0x058);
		printf("SWEET GPU: [%s] smmu CB0 FSR %#x FSYNR0 %#x FAR %#llx sGFSR %#x\n", when, fsr,
		    rd(smmu, SMMU_CB0 + 0x068), (unsigned long long)rd64(smmu, SMMU_CB0 + 0x060), rd(smmu, 0x48));
	}
	flush_dcache64((addr64_t)(gmem + GMEM_HFI), 0x4000u, FALSE);
	const uint32_t *h = (const uint32_t *)(gmem + GMEM_HFI);
	printf("SWEET GPU: [%s] hfi q0 status %u r/w %u/%u, q1 status %u r/w %u/%u\n", when,
	    h[6], h[16], h[17], h[18], h[28], h[29]);
}

static bool
gpu_stage4(void)
{
	vm_offset_t gmu = ml_io_map(GMU_PA, GMU_SIZE);
	if (!gmu || !gmu_fw) {
		printf("SWEET GPU: stage 4 needs the GMU map and the firmware\n");
		return false;
	}
	printf("SWEET GPU: stage 4: GMU cold boot\n");
	gpu_hfi_table_init();
	if (!gpu_rpmh_init(gmu)) {
		return false;
	}
	wr(gmu, GMU_R(0x51cc), 1);                        /* GENERAL_7: register retention */
	if (!gpu_rpmh_start(gmu)) {
		return false;
	}
	gpu_fw_tcm_load(gmu);
	uint32_t ver = rd(gmu, GMU_R(0x1c00 + 0xff8));
	bool legacy = ver <= 0x20010004u;
	printf("SWEET GPU: TCM blocks written; fw version word %#x -> expect %s\n", ver,
	    legacy ? "0xbabeface" : "init & 0x1ff == 0x100");
	wr(gmu, GMU_FW_INIT, 0);
	wr(gmu, GMU_R(0x5001), 0x02);                     /* CM3_BOOT_CONFIG */
	wr(gmu, GMU_R(0x5185), GVA_HFI);                  /* HFI_QTBL_ADDR */
	wr(gmu, GMU_R(0x5184), 1);                        /* HFI_QTBL_INFO */
	wr(gmu, GMU_R(0x9311), (1u << 31) | (0xau << 18) | 0xa0u); /* AHB_FENCE_RANGE_0 */
	wr(gmu, GMU_R(0x502d), 0x4052);                   /* CM3_CFG */
	uint32_t chipid = (A640_CHIPID & 0xffff0000u) | ((A640_CHIPID << 4) & 0xf000u) |
	    ((A640_CHIPID << 8) & 0x0f00u);
	wr(gmu, GMU_R(0x5182), chipid);                   /* HFI_SFR_ADDR: chip id */
	wr(gmu, GMU_R(0x5100), GVA_LOG | (0x4000u / 0x1000u - 1u)); /* PWR_COL_CP_MSG: log */
	/* a6xx_gmu_power_config, idle level ACTIVE */
	wr(gmu, GMU_R(0x4c0f), 1);                        /* SYS_BUS_CONFIG */
	wr(gmu, GMU_R(0x4c00), 1);                        /* ICACHE_CONFIG */
	wr(gmu, GMU_R(0x4c01), 1);                        /* DCACHE_CONFIG */
	wr(gmu, GMU_R(0x50c0), 0x9c40400);                /* PWR_COL_INTER_FRAME_CTRL */
	wr(gmu, GMU_R(0x50e8), rd(gmu, GMU_R(0x50e8)) | 0xf11u); /* RPMH_CTRL: interface + votes */
	gpu_gmu_report(gmu, "before release");
	gpu_checkpoint("about to release the GMU from reset");
	/* a6xx_gmu_start */
	wr(gmu, GMU_SYSRESET, 1);
	wr(gmu, GMU_R(0x5101), 0);                        /* PWR_COL_CP_RESP: log wptr */
	wr(gmu, GMU_SYSRESET, 0);
	uint32_t want = legacy ? 0xbabefaceu : 0x100u, mask = legacy ? 0xffffffffu : 0x1ffu, v = 0;
	unsigned us = 0;
	for (; us < 200000u; us += 10u) {
		v = rd(gmu, GMU_FW_INIT);
		if ((v & mask) == want) {
			break;
		}
		delay(10);
	}
	printf("SWEET GPU: GMU firmware init %s after %u us: FW_INIT_RESULT %#x\n",
	    (v & mask) == want ? "OK" : "TIMEOUT", us, v);
	gpu_gmu_report(gmu, "after release");
	gpu_wait_ms(1000);
	gpu_gmu_report(gmu, "+1 s");
	printf("SWEET GPU: stage 4 done (GMU left running, idle)\n");
	return (v & mask) == want;
}

/*
 * ===== Stage 5: HFI v2 handshake =====
 *
 * Linux v6.6 a6xx_hfi_start() for non-legacy GMUs (everything but the a630
 * family): PERF_TABLE (4), BW_TABLE (3), CORE_FW_START (14), START (10).
 * Header: seqnum << 20 | type(cmd 0) << 16 | dwords << 8 | id; writes pad
 * to 4 dwords with 0xfafafafa; HOST2GMU_INTR_SET bit 0 rings; responses
 * come on queue 1, GMU2HOST_INTR_INFO bit 0 (MSGQ), read index realigned
 * to 4. Perf votes: a6xx_gmu_rpmh_arc_votes_init() over the cmd-db ARC
 * tables ("gfx.lvl"/"cx.lvl" primary, "mx.lvl" secondary) with the
 * mainline sm8150 OPP levels (speed bin 0: 257/345/427/499.2/585 MHz at
 * LOW_SVS/SVS/SVS_L1/SVS_L2/NOM; GMU 200 MHz at MIN_SVS). BW table:
 * a640_build_bw_table() (one "off" level). The HFI memory is cacheable:
 * the CPU invalidates before reading and cleans after writing, and only
 * talks while the GMU has nothing outstanding.
 */
#define HFI_Q0            (GMEM_HFI + 0x1000u)
#define HFI_Q1            (GMEM_HFI + 0x2000u)
#define HFI_QSIZE         (0x1000u / 4u)

static unsigned hfi_seq;
static bool gpu_rewake;                 /* relish84: out of its sleep: the same steps as at boot, but quietly */
static vm_offset_t gpu_gmu_live;
static lck_grp_t *gpu_hfi_grp;
static lck_mtx_t *gpu_hfi_lock;
extern lck_grp_t *lck_grp_alloc_init(const char *, lck_grp_attr_t *);
extern lck_mtx_t *lck_mtx_alloc_init(lck_grp_t *, lck_attr_t *);
extern void lck_mtx_lock(lck_mtx_t *);
extern void lck_mtx_unlock(lck_mtx_t *);

static void
hfi_sync(void)
{
	flush_dcache64((addr64_t)(gmem + GMEM_HFI), 0x4000u, FALSE);
}

static int
hfi_send_unlocked(vm_offset_t gmu, unsigned id, uint32_t *msg, unsigned dwords, uint32_t *payload)
{
	uint32_t *t = (uint32_t *)(gmem + GMEM_HFI);
	uint32_t *q0h = t + 6, *q1h = t + 18;
	uint32_t *q0 = (uint32_t *)(gmem + HFI_Q0), *q1 = (uint32_t *)(gmem + HFI_Q1);
	unsigned seq = (++hfi_seq) % 0xfffu;
	msg[0] = (seq << 20) | (0u << 16) | (dwords << 8) | id;
	hfi_sync();
	uint32_t w = q0h[11], r = q0h[10];
	unsigned space = (r - w - 1u) & (HFI_QSIZE - 1u);
	if (space < dwords + 4u) {
		printf("SWEET GPU: hfi id %u: no queue space (r %u w %u)\n", id, r, w);
		return ENOSPC;
	}
	for (unsigned i = 0; i < dwords; ++i) {
		q0[w] = msg[i];
		w = (w + 1u) % HFI_QSIZE;
	}
	for (; w % 4u; w = (w + 1u) % HFI_QSIZE) {
		q0[w] = 0xfafafafau;
	}
	q0h[11] = w;
	hfi_sync();
	wr(gmu, GMU_R(0x5194), 1);                        /* HOST2GMU_INTR_SET */
	bool got = wait_bits(gmu, GMU_R(0x5192), 1u, true, 100000);  /* GMU2HOST_INTR_INFO.MSGQ */
	if (!got) {
		hfi_sync();
		printf("SWEET GPU: hfi id %u seq %u: no response (q0 r/w %u/%u, q1 r/w %u/%u, info %#x)\n",
		    id, seq, q0h[10], q0h[11], q1h[10], q1h[11], rd(gmu, GMU_R(0x5192)));
		return ETIMEDOUT;
	}
	wr(gmu, GMU_R(0x5191), 1);                        /* GMU2HOST_INTR_CLR */
	for (unsigned tries = 0; tries < 8; ++tries) {
		hfi_sync();
		uint32_t rr = q1h[10], ww = q1h[11];
		if (rr == ww) {
			printf("SWEET GPU: hfi id %u seq %u: response queue empty\n", id, seq);
			return ENOENT;
		}
		uint32_t resp[24] = {0};
		uint32_t hdr = q1[rr], n = (hdr >> 8) & 0xffu;
		for (unsigned i = 0; i < n && i < 24u; ++i) {
			resp[i] = q1[rr];
			rr = (rr + 1u) % HFI_QSIZE;
		}
		rr = ((rr + 3u) & ~3u) % HFI_QSIZE;
		q1h[10] = rr;
		hfi_sync();
		if ((hdr & 0xffu) == 100u) {                  /* HFI_F2H_MSG_ERROR */
			printf("SWEET GPU: hfi GMU error code %u (%#x %#x)\n", resp[1], resp[2], resp[3]);
			continue;
		}
		if (((resp[1] >> 20) & 0xfffu) != seq) {
			printf("SWEET GPU: hfi unexpected response hdr %#x ret %#x\n", hdr, resp[1]);
			continue;
		}
		if (!gpu_rewake) printf("SWEET GPU: hfi id %u seq %u -> ack hdr %#x error %u payload %#x\n",
		    id, seq, hdr, resp[2], resp[3]);
		if (payload) {
			*payload = resp[3];
		}
		return resp[2] ? EIO : 0;
	}
	return EIO;
}

/* All HFI queue traffic, including runtime GX votes, is serialized here. */
static int
hfi_send(vm_offset_t gmu, unsigned id, uint32_t *msg, unsigned dwords, uint32_t *payload)
{
	if (gpu_hfi_lock == NULL) {
		return ENXIO;
	}
	lck_mtx_lock(gpu_hfi_lock);
	int error = hfi_send_unlocked(gmu, id, msg, dwords, payload);
	lck_mtx_unlock(gpu_hfi_lock);
	return error;
}

static uint32_t
arc_vote(const uint16_t *pri, unsigned np, const uint16_t *sec, unsigned ns, unsigned level)
{
	unsigned pi = 0, si = 0, j;
	for (j = 0; j < np; ++j) {
		if (pri[j] >= level) {
			pi = j;
			break;
		}
	}
	if (j == np) {
		return 0xffffffffu;
	}
	for (j = 0; j < ns; ++j) {
		if (sec[j] >= level) {
			si = j;
			break;
		} else if (sec[j]) {
			si = j;
		}
	}
	return ((uint32_t)pri[pi] << 16) | (si << 8) | pi;
}

static bool
gpu_stage5(void)
{
	vm_offset_t gmu = gpu_rewake ? gpu_gmu_live : ml_io_map(GMU_PA, GMU_SIZE);
	if (!gmu) {
		return false;
	}
	if (gpu_hfi_lock == NULL) {
		gpu_hfi_grp = lck_grp_alloc_init("sweet-gpu-hfi", LCK_GRP_ATTR_NULL);
		if (gpu_hfi_grp != NULL) {
			gpu_hfi_lock = lck_mtx_alloc_init(gpu_hfi_grp, LCK_ATTR_NULL);
		}
	}
	if (gpu_hfi_lock == NULL) {
		printf("SWEET GPU: HFI serialization lock allocation failed\n");
		return false;
	}
	if (!gpu_rewake) printf("SWEET GPU: stage 5: HFI v2 handshake\n");
	uint16_t gfx[16], cx[16], mx[16];
	unsigned ng = 0, nc = 0, nm = 0;
	int e1 = sweet_cmd_db_aux("gfx.lvl", gfx, 16, &ng);
	int e2 = sweet_cmd_db_aux("cx.lvl", cx, 16, &nc);
	int e3 = sweet_cmd_db_aux("mx.lvl", mx, 16, &nm);
	if (!gpu_rewake) printf("SWEET GPU: cmd-db gfx.lvl %d/%u cx.lvl %d/%u mx.lvl %d/%u\n", e1, ng, e2, nc, e3, nm);
	if (e1 || e2 || e3 || !ng || !nc || !nm) {
		return false;
	}
	for (unsigned k = 0; k < ng; k += 8) {
		if (!gpu_rewake) printf("SWEET GPU: gfx.lvl[%u..] %u %u %u %u %u %u %u %u\n", k, gfx[k], gfx[k + 1],
		    gfx[k + 2], gfx[k + 3], gfx[k + 4], gfx[k + 5], gfx[k + 6], gfx[k + 7]);
	}
	static const uint32_t gmu_khz[2] = {0, 200000};
	static const unsigned gmu_lvl[2] = {0, 48};

	uint32_t perf[3 + 16 * 3 + 4 * 2];
	bzero(perf, sizeof(perf));
	perf[1] = gpu_top_level + 1;
	perf[2] = 2;
	for (unsigned i = 0; i <= gpu_top_level; ++i) {
		uint32_t v = arc_vote(gfx, ng, mx, nm, gpu_level_vote[i]);
		if (v == 0xffffffffu) {
			printf("SWEET GPU: gfx level %u kHz not in cmd-db\n", gpu_level_khz[i]);
			return false;
		}
		perf[3 + 3 * i] = v;
		perf[3 + 3 * i + 1] = 0xffffffffu;            /* acd: none */
		perf[3 + 3 * i + 2] = gpu_level_khz[i];
		if (!gpu_rewake) printf("SWEET GPU: gx level %u: %u kHz vote %#x\n", i, gpu_level_khz[i], v);
	}
	for (unsigned i = 0; i < 2; ++i) {
		uint32_t v = arc_vote(cx, nc, mx, nm, gmu_lvl[i]);
		if (v == 0xffffffffu) {
			printf("SWEET GPU: cx level %u not in cmd-db\n", gmu_lvl[i]);
			return false;
		}
		perf[3 + 48 + 2 * i] = v;
		perf[3 + 48 + 2 * i + 1] = gmu_khz[i];
		if (!gpu_rewake) printf("SWEET GPU: cx level %u: %u kHz vote %#x\n", i, gmu_khz[i], v);
	}

	uint32_t bw[1 + 5 + 6 + 12 + 8 + 128];
	bzero(bw, sizeof(bw));
	uint32_t *b = bw + 1;
	b[0] = 1;                                         /* bw_level_num */
	b[1] = 3;                                         /* cnoc_cmds_num */
	b[2] = 3;                                         /* ddr_cmds_num */
	b[3] = 1;                                         /* cnoc_wait_bitmask */
	b[4] = 1;                                         /* ddr_wait_bitmask */
	uint32_t *cnoc_addr = b + 5, *cnoc_data = b + 11, *ddr_addr = b + 23, *ddr_data = b + 31;
	cnoc_addr[0] = 0x50034;
	cnoc_addr[1] = 0x5007c;
	cnoc_addr[2] = 0x5004c;
	cnoc_data[0] = 0x40000000;
	cnoc_data[1] = 0x00000000;
	cnoc_data[2] = 0x40000000;
	cnoc_data[6 + 0] = 0x60000001;
	cnoc_data[6 + 1] = 0x20000001;
	cnoc_data[6 + 2] = 0x60000001;
	ddr_addr[0] = 0x50000;
	ddr_addr[1] = 0x5003c;
	ddr_addr[2] = 0x5000c;
	ddr_data[0] = 0x40000000;
	ddr_data[1] = 0x40000000;
	ddr_data[2] = 0x40000000;

	uint32_t core[2] = {0, 0}, start[1] = {0};
	wr(gmu, GMU_R(0x5191), 0xffffffffu);              /* GMU2HOST_INTR_CLR: stale bits */
	if (hfi_send(gmu, 4, perf, sizeof(perf) / 4u, NULL) ||
	    hfi_send(gmu, 3, bw, sizeof(bw) / 4u, NULL) ||
	    hfi_send(gmu, 14, core, 2, NULL) ||
	    hfi_send(gmu, 10, start, 1, NULL)) {
		gpu_gmu_report(gmu, "hfi failed");
		return false;
	}
	if (!gpu_rewake) gpu_gmu_report(gmu, "hfi started");
	if (!gpu_rewake) printf("SWEET GPU: stage 5 done: GMU accepted the perf/bw tables and START\n");
	return true;
}

/*
 * ===== Stage 6: GX power through the GMU, first GPU register reads =====
 *
 * Linux v6.6, non-legacy GMU: a6xx_hfi_set_freq() (GX_BW_PERF_VOTE 30,
 * blocking ack, perf index, bw 0), then a6xx_gmu_set_oob(GPU_SET):
 * HOST2GMU_INTR_SET bit 30, ack GMU2HOST_INTR_INFO bit 31, cleared via
 * GMU2HOST_INTR_CLR. The GMU then powers the GX domain and rail itself.
 * The AHB fence (AO_AHB_FENCE_CTRL) is put in allow mode (0) first, as
 * Linux leaves it. GPU registers: Linux a6xx.xml.h, n*4 from 0x2c00000.
 * The OOB is left set (GX stays on); no GPU register is written.
 */
#define GPU_PA            0x02c00000u
#define GPU_SIZE          0x00040000u
#define GPU_GOV_PERIOD_MS  50u
#define GPU_GOV_START_S    60u
#define GPU_GOV_TARGET_PCT 80u
#define GPU_GOV_LP_TARGET_PCT 90u
#define GPU_GOV_DOWN_SAMPLES 3u
#define GPU_GOV_BOOST_MS   300u
#define GPU_GOV_IDLE_BOOST_MS 200u
/*
 * 2026-12-28: the longest stretch of work of a sample, not only its average. Work comes a frame at a time: a game's 10 ms of
 * every 16.7 at 257 MHz is "61% busy", under the 80% aimed at, so the clock stayed at its lowest (Minecraft, 2026-12-26: 257 MHz
 * at 47-61% busy) while each frame waited 10 ms for the GPU instead of 4. The level is now also the one at which that stretch
 * would take kern.sweet_gpufreq_frame_us; 5500 is half a frame at 90 Hz, 0: by the average alone.
 * relish115: on by default, and measured at last. Only redwood_gpu_submit told it about work, and our driver submits through
 * sweet_gpu_submit_v2: the longest stretch was 0 us always (Minecraft, minecraftpe-1229-0946: 345 MHz at 64-76% busy, while its drawing
 * thread waited 38% of the time for the frames before).
 */
#define GPU_GOV_FRAME_US   5500
#define GPU_GOV_KICK_MS    10u
#define GMU_PC_ENABLE      GMU_R(0x5040u)
#define GMU_PC_SELECT_0    GMU_R(0x5041u)
#define GMU_PC_XOCLK_0_L   GMU_R(0x5044u)
#define GMU_PC_XOCLK_0_H   GMU_R(0x5045u)
#define GMU_GPU_CX_BUSY_MASK GMU_R(0x930eu)
#define GPU_XO_HZ          19200000ull

static vm_offset_t gpu_gmu_live;
static bool gpu_gx_on, gpu_gmu_counter_ok;
static int sweet_gpufreq_gov = 1;
static bool gpu_gov_boot_fixed, gpu_gov_running, gpu_gov_failed;
static uint32_t gpu_gov_fixed_level, gpu_gov_level = 5, gpu_gov_busy_pct;
static uint64_t gpu_gov_votes, gpu_gov_boosts, gpu_gov_fails, gpu_gov_changes;
static uint64_t gpu_gov_level_ticks[7], gpu_gov_last_log_ns;
static volatile uint64_t gpu_gov_boost_until;
static volatile int gpu_gov_paused, gpu_gov_vote_inflight, gpu_gov_force_vote;
static uint64_t gpu_busy_counter_last;
static unsigned gpu_busy_stuck_samples;
static bool gpu_gov_use_gmu, gpu_gov_announced;
static uint64_t gpu_backend_published_at;
static volatile uint64_t gpu_idle_since;
static volatile uint64_t gpu_fence_busy_total, gpu_fence_busy_since;
static volatile uint64_t gpu_burst_longest;       /* of the stretches that ended in this sample (mach units) */
static volatile int gpu_gov_kicked;
static volatile uint64_t gpu_gov_kick_after;
static int sweet_gpufreq_frame_us = GPU_GOV_FRAME_US;
static uint32_t gpu_gov_burst_us;
static uint64_t gpu_gov_kicks, gpu_gov_burst_ups;

extern int sweet_lowpower;
void sweet_gpufreq_boost(void);
uint32_t sweet_gpu_current_level_khz(void);
static void gpu_gov_thread_start(void);
static void gpu_gov_pause_for_recovery(void);
static void gpu_gov_resume_after_recovery(void);

static uint64_t
gpu_gmu_busy_counter(vm_offset_t gmu)
{
	uint32_t hi0, lo, hi1;
	do {
		hi0 = rd(gmu, GMU_PC_XOCLK_0_H);
		lo = rd(gmu, GMU_PC_XOCLK_0_L);
		hi1 = rd(gmu, GMU_PC_XOCLK_0_H);
	} while (hi0 != hi1);
	return ((uint64_t)hi1 << 32) | lo;
}

static bool
gpu_gmu_busy_counter_setup(vm_offset_t gmu)
{
	/* Linux a6xx_gmu.c: CX GMU counter 0 selects GPU busy ticks (0x20),
	 * with the GPU CX busy mask, then enables counter 0. Register numbers
	 * are from a6xx_gmu.xml: mask 0x930e, select 0x5041, enable 0x5040.
	 * The XOCLK counter pair is 0x5044/0x5045, counting at 19.2 MHz.
	 */
	wr(gmu, GMU_GPU_CX_BUSY_MASK, 0xff000000u);
	wr(gmu, GMU_PC_SELECT_0, (rd(gmu, GMU_PC_SELECT_0) & ~0xffu) | 0x20u);
	wr(gmu, GMU_PC_ENABLE, rd(gmu, GMU_PC_ENABLE) | 1u);
	bool ok = (rd(gmu, GMU_PC_ENABLE) & 1u) != 0 &&
	    (rd(gmu, GMU_PC_SELECT_0) & 0xffu) == 0x20u;
	printf("SWEET GPU: GMU busy counter %s enable=%#x select=%#x count=%#llx\n",
	    ok ? "enabled" : "unavailable", rd(gmu, GMU_PC_ENABLE), rd(gmu, GMU_PC_SELECT_0),
	    (unsigned long long)gpu_gmu_busy_counter(gmu));
	return ok;
}

static bool
gpu_stage6(void)
{
	vm_offset_t gmu = ml_io_map(GMU_PA, GMU_SIZE);
	vm_offset_t gpucc = ml_io_map(GPUCC_PA, GPUCC_SIZE);
	if (!gmu || !gpucc) {
		return false;
	}
	gpu_gmu_live = gmu;
	uint32_t gov = 1;
	(void)PE_parse_boot_argn("sweetgpugov", &gov, sizeof(gov));
	sweet_gpufreq_gov = gov != 0;
	gpu_gov_boot_fixed = !sweet_gpufreq_gov;
	gpu_gmu_counter_ok = gpu_gmu_busy_counter_setup(gmu);
	printf("SWEET GPU: stage 6: GX power via GMU OOB\n");
	printf("SWEET GPU: before: GX GDSC %#010x RPMH_POWER_STATE %#x SPTPRAC %#x AHB_FENCE %#x\n",
	    rd(gpucc, 0x100c), rd(gmu, GMU_R(0x50ec)), rd(gmu, GMU_R(0x50d0)), rd(gmu, GMU_R(0x9310)));
	wr(gmu, GMU_R(0x9310), 0);                        /* AO_AHB_FENCE_CTRL: allow */
	/*
	 * 0147: the top level (5: 585 MHz, NOM) instead of 1 (257 MHz, LOW_SVS); boot-arg sweetgpufreq=1..5
	 * picks another (ios-flame 0107 did the same, at 499 MHz).
	 */
	uint32_t level = gpu_top_level;
	(void)PE_parse_boot_argn("sweetgpufreq", &level, sizeof(level));
	if (gov) {
		level = gpu_top_level;
	} else if (level < 1 || level > gpu_top_level) {
		level = gpu_top_level;
	}
	gpu_gov_fixed_level = level;
	gpu_gov_level = level;
	uint32_t vote[4] = {0, 1, level, 0};              /* hdr, ack_type blocking, perf index, bw 0 */
	printf("SWEET GPU: GX perf vote: level %u (%u kHz), governor %s\n", level,
	    gpu_level_khz[level], gov ? "enabled" : "fixed");
	if (hfi_send(gmu, 30, vote, 4, NULL)) {
		printf("SWEET GPU: GX_BW_PERF_VOTE failed\n");
		return false;
	}
	gpu_checkpoint("about to ask the GMU for GX (OOB GPU_SET)");
	wr(gmu, GMU_R(0x5194), 1u << 30);                 /* HOST2GMU_INTR_SET: OOB GPU_SET */
	bool ack = wait_bits(gmu, GMU_R(0x5192), 1u << 31, true, 100000);
	uint32_t info = rd(gmu, GMU_R(0x5192));
	wr(gmu, GMU_R(0x5191), 1u << 31);                 /* GMU2HOST_INTR_CLR */
	uint32_t gx = rd(gpucc, 0x100c);
	printf("SWEET GPU: OOB GPU_SET %s (info %#x); GX GDSC %#010x (%s) RPMH_POWER_STATE %#x SPTPRAC %#x\n",
	    ack ? "acked" : "TIMEOUT", info, gx, (gx & GDSC_PWR_ON) ? "on" : "off",
	    rd(gmu, GMU_R(0x50ec)), rd(gmu, GMU_R(0x50d0)));
	gpu_gmu_report(gmu, "oob");
	if (!ack || !(gx & GDSC_PWR_ON)) {
		printf("SWEET GPU: GX not powered: GPU registers not read\n");
		return false;
	}
	gpu_gx_on = true;
	vm_offset_t gpu = ml_io_map(GPU_PA, GPU_SIZE);
	if (!gpu) {
		return false;
	}
	gpu_checkpoint("GX on; about to read RBBM_STATUS");
	printf("SWEET GPU: RBBM_STATUS %#x STATUS1 %#x INT_0_STATUS %#x\n",
	    rd(gpu, 0x210 * 4u), rd(gpu, 0x211 * 4u), rd(gpu, 0x201 * 4u));
	printf("SWEET GPU: CP_SQE_CNTL %#x CP_HW_FAULT %#x CP_STATUS_1 %#x CP_PROTECT_CNTL %#x GBIF_HALT %#x\n",
	    rd(gpu, 0x808 * 4u), rd(gpu, 0x821 * 4u), rd(gpu, 0x825 * 4u), rd(gpu, 0x84f * 4u),
	    rd(gpu, 0x3c45 * 4u));
	printf("SWEET GPU: stage 6 done: GX powered by the GMU, GPU registers readable (OOB left set)\n");
	return true;
}

/*
 * ===== Stage 7: GPU-side SMMU context, GPU memory, register init (no CP start) =====
 *
 * Linux v6.6 a6xx_gpu.c hw_init() for the a640, up to but NOT including
 * "gpu_write(CP_SQE_CNTL, 1)": GBIF unhalt, secure TSB off, 64-bit address
 * mode, HWCG (a640_hwcg[], SP clock gated around it, RBBM_CLOCK_CNTL
 * 0x8aa8aa82), GBIF QoS, UCHE ranges (GMEM 1 MiB at 0x100000), ROQ/mem
 * pool, PC_DBG_ECO 0x00200200, UBWC (amsbc 1, hbb_lo 2), hang detection,
 * CP protect (a6xx_protect[], 32 slots), SQE image (first dword skipped,
 * adreno_fw_create_bo) at CP_SQE_INSTR_BASE, a 32 KiB ring at CP_RB_BASE
 * with RB_CNTL BUFSZ 12 BLKSZ 2 NO_UPDATE (no hw APRIV on a640) and the
 * RPTR shadow. Register numbers: a6xx.xml.h. mxtpasontop's A618 notes:
 * an early SQE_CNTL write was not harmless; this stage never writes it.
 * GPU traffic (DT gfx3d_user: SID 0 mask 0x401) -> exact SMRs 0x000/0x400
 * -> CB1 (the GMU keeps CB0 for now); its tables map the buffers at GPU VA
 * 0x01000000 (ring/SQE read-only, shadow privileged, as Linux maps them).
 */
#define GPU_REG(n)        ((uint32_t)(n) * 4u)
#define GPUMEM_SIZE       0x100000u
#define GPUMEM_SQE        0x10000u
#define GPUMEM_RB         0x20000u
#define GPUMEM_SHADOW     0x30000u
#define GVA_SQE           0x01000000ull
#define GVA_RB            0x01010000ull
#define GVA_SHADOW        0x01020000ull
#define RB_SIZE           0x8000u
#define SMMU_CB1          0x9000u
#define PTE_AP_RO         (2ull << 6)

static vm_offset_t gpumem;
static uint64_t gpumem_pa;

static const struct { uint16_t reg; uint32_t val; } a640_hwcg[] = {
	{0x00b0, 0x02222222},	/* RBBM_CLOCK_CNTL_SP0 */
	{0x00b4, 0x02222220},	/* RBBM_CLOCK_CNTL2_SP0 */
	{0x00b8, 0x00000080},	/* RBBM_CLOCK_DELAY_SP0 */
	{0x00bc, 0x0000F3CF},	/* RBBM_CLOCK_HYST_SP0 */
	{0x00c0, 0x02222222},	/* RBBM_CLOCK_CNTL_TP0 */
	{0x00c4, 0x22222222},	/* RBBM_CLOCK_CNTL2_TP0 */
	{0x00c8, 0x22222222},	/* RBBM_CLOCK_CNTL3_TP0 */
	{0x00cc, 0x00022222},	/* RBBM_CLOCK_CNTL4_TP0 */
	{0x00d0, 0x11111111},	/* RBBM_CLOCK_DELAY_TP0 */
	{0x00d4, 0x11111111},	/* RBBM_CLOCK_DELAY2_TP0 */
	{0x00d8, 0x11111111},	/* RBBM_CLOCK_DELAY3_TP0 */
	{0x00dc, 0x00011111},	/* RBBM_CLOCK_DELAY4_TP0 */
	{0x00e0, 0x77777777},	/* RBBM_CLOCK_HYST_TP0 */
	{0x00e4, 0x77777777},	/* RBBM_CLOCK_HYST2_TP0 */
	{0x00e8, 0x77777777},	/* RBBM_CLOCK_HYST3_TP0 */
	{0x00ec, 0x00077777},	/* RBBM_CLOCK_HYST4_TP0 */
	{0x00f0, 0x22222222},	/* RBBM_CLOCK_CNTL_RB0 */
	{0x00f4, 0x01002222},	/* RBBM_CLOCK_CNTL2_RB0 */
	{0x00f8, 0x00002220},	/* RBBM_CLOCK_CNTL_CCU0 */
	{0x0100, 0x00040F00},	/* RBBM_CLOCK_HYST_RB_CCU0 */
	{0x0104, 0x05222022},	/* RBBM_CLOCK_CNTL_RAC */
	{0x0105, 0x00005555},	/* RBBM_CLOCK_CNTL2_RAC */
	{0x0106, 0x00000011},	/* RBBM_CLOCK_DELAY_RAC */
	{0x0107, 0x00445044},	/* RBBM_CLOCK_HYST_RAC */
	{0x0108, 0x04222222},	/* RBBM_CLOCK_CNTL_TSE_RAS_RBBM */
	{0x0111, 0x00002222},	/* RBBM_CLOCK_MODE_VFD */
	{0x0114, 0x00222222},	/* RBBM_CLOCK_MODE_GPC */
	{0x0117, 0x00000002},	/* RBBM_CLOCK_DELAY_HLSQ_2 */
	{0x011b, 0x00002222},	/* RBBM_CLOCK_MODE_HLSQ */
	{0x0109, 0x00004000},	/* RBBM_CLOCK_DELAY_TSE_RAS_RBBM */
	{0x0112, 0x00002222},	/* RBBM_CLOCK_DELAY_VFD */
	{0x0115, 0x00000200},	/* RBBM_CLOCK_DELAY_GPC */
	{0x011c, 0x00000000},	/* RBBM_CLOCK_DELAY_HLSQ */
	{0x010a, 0x00000000},	/* RBBM_CLOCK_HYST_TSE_RAS_RBBM */
	{0x0113, 0x00000000},	/* RBBM_CLOCK_HYST_VFD */
	{0x0116, 0x04104004},	/* RBBM_CLOCK_HYST_GPC */
	{0x011d, 0x00000000},	/* RBBM_CLOCK_HYST_HLSQ */
	{0x0120, 0x00000222},	/* RBBM_CLOCK_CNTL_TEX_FCHE */
	{0x0121, 0x00000111},	/* RBBM_CLOCK_DELAY_TEX_FCHE */
	{0x0122, 0x00000000},	/* RBBM_CLOCK_HYST_TEX_FCHE */
	{0x010b, 0x22222222},	/* RBBM_CLOCK_CNTL_UCHE */
	{0x0110, 0x00000004},	/* RBBM_CLOCK_HYST_UCHE */
	{0x010f, 0x00000002},	/* RBBM_CLOCK_DELAY_UCHE */
	{0x0533, 0x00000182},	/* RBBM_ISDB_CNT */
	{0x0044, 0x00000000},	/* RBBM_RAC_THRESHOLD_CNT */
	{0x0042, 0x00000000},	/* RBBM_SP_HYST_CNT */
	{0x0118, 0x00000222},	/* RBBM_CLOCK_CNTL_GMU_GX */
	{0x0119, 0x00000111},	/* RBBM_CLOCK_DELAY_GMU_GX */
	{0x011a, 0x00000555},	/* RBBM_CLOCK_HYST_GMU_GX */
};

static const uint32_t a6xx_protect[32] = {
	0x13fc0000,	/* RDONLY 0x00000 +0x04ff */
	0x00140501,	/* RDONLY 0x00501 +0x0005 */
	0x0bd0050b,	/* RDONLY 0x0050b +0x02f4 */
	0x8000050e,	/* NORDWR 0x0050e +0x0000 */
	0x80000510,	/* NORDWR 0x00510 +0x0000 */
	0x80000534,	/* NORDWR 0x00534 +0x0000 */
	0x82080800,	/* NORDWR 0x00800 +0x0082 */
	0x802008a0,	/* NORDWR 0x008a0 +0x0008 */
	0x809008ab,	/* NORDWR 0x008ab +0x0024 */
	0x02b808de,	/* RDONLY 0x008de +0x00ae */
	0x81340900,	/* NORDWR 0x00900 +0x004d */
	0x89c8098d,	/* NORDWR 0x0098d +0x0272 */
	0x80040e00,	/* NORDWR 0x00e00 +0x0001 */
	0x80300e03,	/* NORDWR 0x00e03 +0x000c */
	0x830c3c00,	/* NORDWR 0x03c00 +0x00c3 */
	0x7ffc3cc4,	/* RDONLY 0x03cc4 +0x1fff */
	0x873c8630,	/* NORDWR 0x08630 +0x01cf */
	0x80008e00,	/* NORDWR 0x08e00 +0x0000 */
	0x80008e08,	/* NORDWR 0x08e08 +0x0000 */
	0x807c8e50,	/* NORDWR 0x08e50 +0x001f */
	0x876c9624,	/* NORDWR 0x09624 +0x01db */
	0x80049e70,	/* NORDWR 0x09e70 +0x0001 */
	0x861c9e78,	/* NORDWR 0x09e78 +0x0187 */
	0x873ca630,	/* NORDWR 0x0a630 +0x01cf */
	0x8000ae02,	/* NORDWR 0x0ae02 +0x0000 */
	0x8cbcae50,	/* NORDWR 0x0ae50 +0x032f */
	0x8000b604,	/* NORDWR 0x0b604 +0x0000 */
	0x8004be02,	/* NORDWR 0x0be02 +0x0001 */
	0xdf7cbe20,	/* NORDWR 0x0be20 +0x17df */
	0xaffcf000,	/* NORDWR 0x0f000 +0x0bff */
	0x7ffcfc00,	/* RDONLY 0x0fc00 +0x1fff */
	0x80011c00,	/* NORDWR 0x11c00 +0x0000 */
};

static void
gwr(vm_offset_t gpu, uint32_t n, uint32_t v)
{
	wr(gpu, GPU_REG(n), v);
}

static void
gwr64(vm_offset_t gpu, uint32_t n, uint64_t v)
{
	wr(gpu, GPU_REG(n), (uint32_t)v);
	wr(gpu, GPU_REG(n + 1), (uint32_t)(v >> 32));
}

static uint32_t
grd(vm_offset_t gpu, uint32_t n)
{
	return rd(gpu, GPU_REG(n));
}

static bool
gpu_mem_setup(void)
{
	if (gpumem == 0) {
		vm_offset_t kva;
		if (kmem_alloc_contig(kernel_map, &kva, GPUMEM_SIZE, PAGE_MASK, 0, 0,
		    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			printf("SWEET GPU: no contiguous GPU memory\n");
			return false;
		}
		ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)kva);
		if (!pn) {
			return false;
		}
		gpumem = kva;
		gpumem_pa = ptoa_64(pn);
	}
	DTEntry node;
	const void *prop;
	unsigned int size;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, "sqe-firmware", &prop, &size) != kSuccess ||
	    size < 8 || size - 4u > 0x10000u) {
		printf("SWEET GPU: no usable /sweet-gpu sqe-firmware\n");
		return false;
	}
	const uint32_t *sqe = (const uint32_t *)prop;
	bzero((void *)gpumem, GPUMEM_SIZE);
	memcpy((void *)(gpumem + GPUMEM_SQE), &sqe[1], size - 4u);
	/* a6xx_ucode_check_version() for a630_sqe.fw (looks at the image as loaded) */
	const uint32_t *img = (const uint32_t *)(gpumem + GPUMEM_SQE);
	bool whereami = (((img[0] & 0xfu) == 0xau) && (img[2] & 0xfu) >= 1u) || (img[0] & 0xfffu) >= 0x190u;
	printf("SWEET GPU: SQE %u bytes, version %#x (dw0 %#x dw2 %#x): %s\n", size - 4u,
	    img[0] & 0xfffu, img[0], img[2], whereami ? "has WHERE_AM_I, ok" : "TOO OLD (< 0x190)");
	/* tables: L1[0] -> L2, L2[8] -> L3 (GPU VA 0x01000000..0x011fffff) */
	uint64_t *l1 = (uint64_t *)gpumem, *l2 = (uint64_t *)(gpumem + 0x1000u), *l3 = (uint64_t *)(gpumem + 0x2000u);
	l1[0] = (gpumem_pa + 0x1000u) | PTE_TABLE;
	l2[(GVA_SQE >> 21) & 0x1ffu] = (gpumem_pa + 0x2000u) | PTE_TABLE;
	for (uint32_t o = 0; o < 0x10000u; o += 0x1000u) {
		l3[((GVA_SQE + o) >> 12) & 0x1ffu] = (gpumem_pa + GPUMEM_SQE + o) | PTE_AF | PTE_SH_OS |
		    PTE_AP_UNPRIV | PTE_AP_RO | PTE_PAGE;
	}
	for (uint32_t o = 0; o < RB_SIZE; o += 0x1000u) {
		l3[((GVA_RB + o) >> 12) & 0x1ffu] = (gpumem_pa + GPUMEM_RB + o) | PTE_AF | PTE_SH_OS |
		    PTE_AP_UNPRIV | PTE_AP_RO | PTE_PAGE;
	}
	l3[(GVA_SHADOW >> 12) & 0x1ffu] = (gpumem_pa + GPUMEM_SHADOW) | PTE_AF | PTE_SH_OS | PTE_PAGE;
	flush_dcache64((addr64_t)gpumem, GPUMEM_SIZE, FALSE);
	printf("SWEET GPU: GPU memory %#llx: SQE @%#llx RB @%#llx shadow @%#llx (GPU VA)\n",
	    (unsigned long long)gpumem_pa, GVA_SQE, GVA_RB, GVA_SHADOW);
	return whereami;
}

static bool
gpu_smmu_gpu_context(void)
{
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	if (!smmu) {
		return false;
	}
	wr(smmu, SMMU_CB1 + 0x000, 0);
	wr(smmu, SMMU_GR1 + 0x004, (1u << 16) | (0xfu << 12) | (3u << 8) | 2u);  /* CBAR1: S1, WB, NSH, VMID 2 */
	wr(smmu, SMMU_GR1 + 0x804, 1u);                                         /* CBA2R1: VA64 */
	wr(smmu, SMMU_CB1 + 0x010, (7u << 15) | (1u << 4) | 1u);
	wr64(smmu, SMMU_CB1 + 0x020, gpumem_pa);
	wr64(smmu, SMMU_CB1 + 0x028, 0);
	wr(smmu, SMMU_CB1 + 0x030, 26u | (2u << 12) | (1u << 23));             /* relish108: T0SZ 26, 256 GB */
	wr(smmu, SMMU_CB1 + 0x034, 0);
	wr(smmu, SMMU_CB1 + 0x038, 0xf404ff44u);
	wr(smmu, SMMU_CB1 + 0x03c, 0);
	wr(smmu, SMMU_CB1 + 0x058, rd(smmu, SMMU_CB1 + 0x058));
	wr(smmu, SMMU_CB1 + 0x618, 0);
	wr(smmu, SMMU_CB1 + 0x7f0, 0);
	bool sync = wait_bits(smmu, SMMU_CB1 + 0x7f4, 1u, false, 1000);
	const uint32_t sids[2] = {0x000u, 0x400u};
	bool stuck = true;
	for (unsigned i = 0; i < 2; ++i) {
		wr(smmu, 0xc00 + 4 * (4 + i), 1u);                  /* S2CR4/5 -> CB1 */
		wr(smmu, 0x800 + 4 * (4 + i), (1u << 31) | sids[i]);
		uint32_t smr = rd(smmu, 0x800 + 4 * (4 + i));
		stuck &= smr == ((1u << 31) | sids[i]);
		printf("SWEET GPU: smmu SMR%u %#010x S2CR%u %#010x\n", 4 + i, smr, 4 + i, rd(smmu, 0xc00 + 4 * (4 + i)));
	}
	wr(smmu, SMMU_CB1 + 0x000, 0x1067u);
	printf("SWEET GPU: smmu CB1 (GPU) sync %s SCTLR %#x TTBR0 %#llx FSR %#x sGFSR %#x\n",
	    sync ? "ok" : "TIMEOUT", rd(smmu, SMMU_CB1), (unsigned long long)rd64(smmu, SMMU_CB1 + 0x020),
	    rd(smmu, SMMU_CB1 + 0x058), rd(smmu, 0x48));
	return sync && stuck;
}

/*
 * hw_init's register writes (Linux v6.6 a6xx_hw_init), shared by stage 7 and the 0238 hang recovery, which
 * runs them again after RBBM_SW_RESET: GBIF un-halted, 64-bit address modes, HWCG, UCHE, CP ROQ / protect,
 * ring empty at GVA_RB (pointers 0), SQE microcode base.
 */
static void
gpu_hw_regs(vm_offset_t gpu, vm_offset_t gmu)
{
	gwr(gpu, 0x3c45, 0);                              /* GBIF_HALT */
	gwr(gpu, 0x0016, 0);                              /* RBBM_GBIF_HALT */
	gwr(gpu, 0xf803, 0);                              /* RBBM_SECVID_TSB_CNTL */
	gwr64(gpu, 0xf800, 0);                            /* TSB_TRUSTED_BASE */
	gwr(gpu, 0xf802, 0);                              /* TSB_TRUSTED_SIZE */
	static const uint16_t addr_mode[] = {0x842, 0xc01, 0x8601, 0x8e05, 0x9e01, 0xbe05,
	    0xa601, 0x9601, 0xe00, 0xae01, 0xb601, 0xf810};
	for (unsigned i = 0; i < sizeof(addr_mode) / sizeof(addr_mode[0]); ++i) {
		gwr(gpu, addr_mode[i], 1);                    /* *_ADDR_MODE_CNTL: 64-bit */
	}
	/* HWCG: gate the SP clock while programming (GMU GX_SPTPRAC_CLOCK_CONTROL bit 0) */
	wr(gmu, GMU_R(0x80), rd(gmu, GMU_R(0x80)) & ~1u);
	for (unsigned i = 0; i < sizeof(a640_hwcg) / sizeof(a640_hwcg[0]); ++i) {
		gwr(gpu, a640_hwcg[i].reg, a640_hwcg[i].val);
	}
	wr(gmu, GMU_R(0x80), rd(gmu, GMU_R(0x80)) | 1u);
	gwr(gpu, 0x00ae, 0x8aa8aa82u);                    /* RBBM_CLOCK_CNTL */
	for (unsigned i = 0; i < 4; ++i) {
		gwr(gpu, 0x3c03 + i, 0x00071620u);            /* GBIF_QSB_SIDE0..3 */
	}
	gwr(gpu, 0x0011, 0x3);                            /* RBBM_GBIF_CLIENT_QOS_CNTL */
	gwr(gpu, 0x050b, 0xffffffffu);                    /* RBBM_PERFCTR_GPU_BUSY_MASKED */
	gwr64(gpu, 0x0e05, 0x0001ffffffffffc0ull);        /* UCHE_WRITE_RANGE_MAX */
	gwr64(gpu, 0x0e09, 0x0001fffffffff000ull);        /* UCHE_TRAP_BASE */
	gwr64(gpu, 0x0e07, 0x0001fffffffff000ull);        /* UCHE_WRITE_THRU_BASE */
	gwr64(gpu, 0x0e0b, 0x00100000ull);                /* UCHE_GMEM_RANGE_MIN */
	gwr64(gpu, 0x0e0d, 0x00100000ull + 0x100000ull - 1); /* UCHE_GMEM_RANGE_MAX (GMEM 1 MiB) */
	gwr(gpu, 0x0e18, 0x804);                          /* UCHE_FILTER_CNTL */
	gwr(gpu, 0x0e17, 0x4);                            /* UCHE_CACHE_WAYS */
	gwr(gpu, 0x08c2, 0x02000140u);                    /* CP_ROQ_THRESHOLDS_2 */
	gwr(gpu, 0x08c1, 0x8040362cu);                    /* CP_ROQ_THRESHOLDS_1 */
	gwr(gpu, 0x08c3, 128);                            /* CP_MEM_POOL_SIZE */
	gwr(gpu, 0x9e00, 0x00200200u);                    /* PC_DBG_ECO_CNTL */
	gwr(gpu, 0x098d, 0x1);                            /* CP_AHB_CNTL */
	gwr(gpu, 0x0500, 0x1);                            /* RBBM_PERFCTR_CNTL */
	gwr(gpu, 0x08d0, 0);                              /* CP_PERFCTR_CP_SEL(0): ALWAYS_COUNT */
	gwr(gpu, 0x8e08, (1u << 4) | (2u << 1));          /* RB_NC_MODE_CNTL: amsbc, hbb_lo 2 */
	gwr(gpu, 0xb604, 2u << 1);                        /* TPL1_NC_MODE_CNTL */
	gwr(gpu, 0xae02, 2u << 1);                        /* SP_NC_MODE_CNTL */
	gwr(gpu, 0x0e01, 2u << 21);                       /* UCHE_MODE_CNTL */
	gwr(gpu, 0x001f, (1u << 30) | 0x1fffffu);         /* RBBM_INTERFACE_HANG_INT_CNTL */
	gwr(gpu, 0x0e19, 1);                              /* UCHE_CLIENT_PF */
	gwr(gpu, 0x084f, 0x1u | 0x2u | 0x8u);             /* CP_PROTECT_CNTL */
	for (unsigned i = 0; i < 31; ++i) {
		gwr(gpu, 0x850 + i, a6xx_protect[i]);         /* CP_PROTECT(i) */
	}
	gwr(gpu, 0x850 + 31, a6xx_protect[31]);
	/* adreno_hw_init: ring empty, pointers 0 */
	gwr(gpu, 0x0807, 0);                              /* CP_RB_WPTR */
	gwr64(gpu, 0x0830, GVA_SQE);                      /* CP_SQE_INSTR_BASE */
	gwr64(gpu, 0x0800, GVA_RB);                       /* CP_RB_BASE */
	gwr(gpu, 0x0802, 0x0800020cu);                    /* CP_RB_CNTL: BUFSZ 12, BLKSZ 2, NO_UPDATE */
	gwr64(gpu, 0x0804, GVA_SHADOW);                   /* CP_RB_RPTR_ADDR */
}

static bool
gpu_stage7(void)
{
	vm_offset_t gpu = ml_io_map(GPU_PA, GPU_SIZE);
	vm_offset_t gmu = ml_io_map(GMU_PA, GMU_SIZE);
	if (!gpu || !gmu) {
		return false;
	}
	printf("SWEET GPU: stage 7: GPU SMMU context + memory + hw_init registers (CP stays halted)\n");
	if (!gpu_mem_setup() || !gpu_smmu_gpu_context()) {
		return false;
	}
	gpu_checkpoint("about to program the GPU registers");
	gpu_hw_regs(gpu, gmu);

	printf("SWEET GPU: readback RB_BASE %#x:%#x RB_CNTL %#x SQE_BASE %#x:%#x RPTR_ADDR %#x:%#x\n",
	    grd(gpu, 0x801), grd(gpu, 0x800), grd(gpu, 0x802), grd(gpu, 0x831), grd(gpu, 0x830),
	    grd(gpu, 0x805), grd(gpu, 0x804));
	printf("SWEET GPU: readback CLOCK_CNTL %#x PROTECT_CNTL %#x PROTECT31 %#x GMEM_MAX %#x ROQ2 %#x\n",
	    grd(gpu, 0x0ae), grd(gpu, 0x84f), grd(gpu, 0x86f), grd(gpu, 0xe0d), grd(gpu, 0x8c2));
	printf("SWEET GPU: status RBBM %#x INT_0 %#x CP_HW_FAULT %#x CP_PROTECT_STATUS %#x RPTR %#x WPTR %#x SQE_CNTL %#x\n",
	    grd(gpu, 0x210), grd(gpu, 0x201), grd(gpu, 0x821), grd(gpu, 0x824), grd(gpu, 0x806),
	    grd(gpu, 0x807), grd(gpu, 0x808));
	gpu_gmu_report(gmu, "stage 7");
	printf("SWEET GPU: stage 7 done: GPU programmed, CP still halted (no SQE_CNTL write)\n");
	return true;
}

/*
 * ===== Stage 8: start the CP, first commands =====
 *
 * Linux v6.6 hw_init()/a6xx_cp_init()/a6xx_flush(): CP_SQE_CNTL = 1, then
 * one CP_ME_INIT (opcode 72, 8 dwords: 0x2f, 3, 0x20000000, 0 x5) and, as
 * update_shadow_rptr() does on WHERE_AM_I-capable a640 microcode, a
 * CP_WHERE_AM_I (98) that writes the read pointer to the shadow; then
 * CP_RB_WPTR. Type-7 header: 0x70000000 | cnt | parity(cnt) << 15 |
 * opcode << 16 | parity(opcode) << 23 (adreno_gpu.h OUT_PKT7/PM4_PARITY).
 * Idle = rptr == wptr and RBBM_STATUS & ~CP_AHB_BUSY_CX_MASTER == 0.
 * No zap shader yet: the GPU stays in its secure mode (stage 9).
 */
static uint32_t
pm4_parity(uint32_t v)
{
	return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^
	    (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static uint32_t
pkt7(uint32_t opcode, uint32_t cnt)
{
	return 0x70000000u | cnt | (pm4_parity(cnt) << 15) | ((opcode & 0x7fu) << 16) |
	       (pm4_parity(opcode) << 23);
}

static void
gpu_cp_report(vm_offset_t gpu, const char *when)
{
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
	printf("SWEET GPU: [%s] SQE_CNTL %#x RBBM_STATUS %#x INT_0 %#x CP_INT %#x CP_HW_FAULT %#x\n",
	    when, grd(gpu, 0x808), grd(gpu, 0x210), grd(gpu, 0x201), grd(gpu, 0x823), grd(gpu, 0x821));
	printf("SWEET GPU: [%s] CP_STATUS_1 %#x PROTECT_STATUS %#x RB_RPTR %#x WPTR %#x shadow %#x\n",
	    when, grd(gpu, 0x825), grd(gpu, 0x824), grd(gpu, 0x806), grd(gpu, 0x807),
	    *(volatile uint32_t *)(gpumem + GPUMEM_SHADOW));
	if (smmu) {
		printf("SWEET GPU: [%s] smmu CB1 FSR %#x FSYNR0 %#x FAR %#llx sGFSR %#x sGFSYNR0 %#x\n",
		    when, rd(smmu, SMMU_CB1 + 0x058), rd(smmu, SMMU_CB1 + 0x068),
		    (unsigned long long)rd64(smmu, SMMU_CB1 + 0x060), rd(smmu, 0x48), rd(smmu, 0x50));
	}
}

static bool
gpu_stage8(void)
{
	vm_offset_t gpu = ml_io_map(GPU_PA, GPU_SIZE);
	if (!gpu) {
		return false;
	}
	printf("SWEET GPU: stage 8: start the CP\n");
	uint32_t *rb = (uint32_t *)(gpumem + GPUMEM_RB);
	unsigned w = 0;
	rb[w++] = pkt7(72, 8);                            /* CP_ME_INIT */
	rb[w++] = 0x0000002f;
	rb[w++] = 0x00000003;                             /* multiple hw contexts */
	rb[w++] = 0x20000000;                             /* error detection */
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = 0;                                      /* no workarounds */
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = pkt7(98, 2);                            /* CP_WHERE_AM_I -> shadow */
	rb[w++] = (uint32_t)GVA_SHADOW;
	rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
	*(volatile uint32_t *)(gpumem + GPUMEM_SHADOW) = 0xdeadbeefu;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
	printf("SWEET GPU: ring: ME_INIT hdr %#x, WHERE_AM_I hdr %#x, %u dwords\n", rb[0], rb[9], w);
	gpu_cp_report(gpu, "before SQE start");

	gpu_checkpoint("about to write CP_SQE_CNTL = 1");
	gwr(gpu, 0x808, 1);                               /* CP_SQE_CNTL: start the SQE */
	delay(1000);
	gpu_cp_report(gpu, "SQE started");
	if (grd(gpu, 0x823) || grd(gpu, 0x821)) {
		printf("SWEET GPU: CP fault right after SQE start; ring not submitted\n");
		return false;
	}

	gpu_checkpoint("about to submit the ring (CP_RB_WPTR)");
	gwr(gpu, 0x807, w);                               /* CP_RB_WPTR */
	unsigned ms = 0;
	uint32_t shadow = 0;
	bool idle = false;
	for (; ms < 500; ++ms) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
		shadow = *(volatile uint32_t *)(gpumem + GPUMEM_SHADOW);
		if (shadow == w && !(grd(gpu, 0x210) & ~1u) && !(grd(gpu, 0x201) & (1u << 23))) {
			idle = true;
			break;
		}
		if (grd(gpu, 0x823) || grd(gpu, 0x821)) {
			break;
		}
		delay(1000);
	}
	printf("SWEET GPU: ring %s after %u ms: shadow rptr %#x (want %#x)\n",
	    idle ? "DRAINED, CP idle" : "NOT drained", ms, shadow, w);
	gpu_cp_report(gpu, "after submit");
	if (idle) {
		printf("SWEET GPU: stage 8 done: the CP executed ME_INIT and WHERE_AM_I\n");
	}
	return idle;
}

/*
 * ===== Stage 9: zap shader through TrustZone, leave secure mode =====
 *
 * Linux v6.6 a6xx_zap_shader_init() -> adreno zap loader -> qcom_mdt_load()
 * with PAS id 13 (live DT /soc/qcom,kgsl-hyp qcom,pas-id 13, "a640_zap"),
 * then hw_init()'s CP_SET_SECURE_MODE(0) packet. SCM over SMCCC (Linux
 * qcom_scm-smc.c): x0 = 0x42000000 | svc << 8 | cmd (std call, SMC64, SIP
 * owner), x1 = arginfo (count | type << (4 + 2 i), RW = 2), x2.. = args;
 * x0 = status, x1 = first result; status 1 (INTERRUPTED) re-enters with
 * x0 = 1 and x6 as returned. PIL svc 2: INIT_IMAGE 1 (pas, metadata PA),
 * MEM_SETUP 2 (pas, addr, size), AUTH_AND_RESET 5 (pas), IS_SUPPORTED 7.
 * Metadata = ELF header + phdrs + hash segment = a640_zap.mdt as shipped;
 * it goes to uncached low RAM outside XNU's window (0xf0000000). The
 * loadable segments (a640_zap.bNN, NN = phdr index) go to the reserved
 * 8 KiB pil_gpu_region 0x98b15000, relocated if the ELF says so.
 */
#define ZAP_PAS_ID        13u
#define ZAP_MEM_SIZE      0x200000u   /* 1 MiB aligned, 2 MiB span for headroom */
#define ZAP_META_PA       0xf0000000u
#define ZAP_META_SIZE     0x4000u

static vm_offset_t zap_mem;       /* kernel VA of the 1 MiB-aligned PAS region */
static uint64_t zap_mem_pa;

static bool
gpu_zap_mem_alloc(void)
{
	if (zap_mem) {
		return true;
	}
	/* kmem_alloc_contig's alignment-mask argument did not 1 MiB-align the
	 * result on this kernel (0x0023 got 0x1060b8000). So over-allocate by
	 * 1 MiB and take the aligned physical sub-block ourselves; the extra
	 * span means the aligned PA still has ZAP_MEM_SIZE usable bytes. The
	 * block is physically contiguous, so a contiguous PA range maps to a
	 * contiguous VA range at the same offset. */
	vm_offset_t kva;
	vm_size_t total = ZAP_MEM_SIZE + 0x100000u;
	if (kmem_alloc_contig(kernel_map, &kva, total, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("SWEET GPU: no contiguous zap memory\n");
		return false;
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)kva);
	if (!pn) {
		return false;
	}
	uint64_t base_pa = ptoa_64(pn);
	uint64_t aligned_pa = (base_pa + 0xfffffu) & ~0xfffffull;
	zap_mem = kva + (vm_offset_t)(aligned_pa - base_pa);
	zap_mem_pa = aligned_pa;
	printf("SWEET GPU: zap memory alloc %#llx -> aligned %#llx (+%#x, %s)\n",
	    (unsigned long long)base_pa, (unsigned long long)zap_mem_pa, ZAP_MEM_SIZE,
	    (zap_mem_pa & 0xfffffu) ? "STILL NOT ALIGNED!" : "1MiB-aligned");
	return (zap_mem_pa & 0xfffffu) == 0;
}

static uint64_t
scm_call_svc(uint32_t svc, uint32_t cmd, uint32_t arginfo, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t *res)
{
	register uint64_t x0 __asm__("x0") = 0x42000000u | ((svc & 0xffu) << 8) | cmd;
	register uint64_t x1 __asm__("x1") = arginfo;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = a3;
	register uint64_t x4 __asm__("x4") = a4;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;
	for (unsigned tries = 0; tries < 1000; ++tries) {
		__asm__ volatile ("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6)
		    : : "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 != 1) {                                /* QCOM_SCM_INTERRUPTED */
			break;
		}
		x0 = 1;                                       /* resume; x6 carries the session */
	}
	if (res) {
		*res = x1;
	}
	return x0;
}

/* 2026-12-21: the SCM call for other drivers (bsd/dev/sweet_venus.c: the video firmware's PAS calls) */
uint64_t sweet_scm_call(uint32_t svc, uint32_t cmd, uint32_t arginfo, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t *res);
uint64_t
sweet_scm_call(uint32_t svc, uint32_t cmd, uint32_t arginfo, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t *res)
{
	return scm_call_svc(svc, cmd, arginfo, a2, a3, a4, res);
}

/* PIL service (2): every call before 0238 */
static uint64_t
scm_call(uint32_t cmd, uint32_t arginfo, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t *res)
{
	return scm_call_svc(2u, cmd, arginfo, a2, a3, a4, res);
}

static const void *
gpu_adt_blob(const char *name, unsigned *size)
{
	DTEntry node;
	const void *prop;
	unsigned int sz;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, name, &prop, &sz) != kSuccess) {
		return NULL;
	}
	*size = sz;
	return prop;
}

static bool
gpu_zap_load(void)
{
	uint64_t r = 0;
	/* 0099 left no stage-9 line at all: make the first SMC observable. */
	gpu_checkpoint("about to call SCM PAS_IS_SUPPORTED(13) (first SMC to the SIP service)");
	uint64_t st = scm_call(7, 1, ZAP_PAS_ID, 0, 0, &r);
	printf("SWEET GPU: SCM PAS_IS_SUPPORTED(13) status %#llx result %#llx%s\n",
	    (unsigned long long)st, (unsigned long long)r,
	    (st || r != 1) ? " (ignored: Linux's zap loader never asks, it goes straight to INIT_IMAGE)" : "");
	unsigned msz = 0;
	const uint8_t *mdt = gpu_adt_blob("zap-metadata", &msz);
	if (!mdt || msz < 0x34 || msz > ZAP_META_SIZE || mdt[0] != 0x7f || mdt[4] != 1) {
		printf("SWEET GPU: zap-metadata missing or not ELF32\n");
		return false;
	}
	uint32_t phoff = *(const uint32_t *)(mdt + 0x1c);
	unsigned phnum = *(const uint16_t *)(mdt + 0x2c), phsz = *(const uint16_t *)(mdt + 0x2a);
	if (phsz != 32 || phnum > 8 || phoff + phnum * 32u > msz) {
		printf("SWEET GPU: zap ELF phdrs unexpected (off %#x n %u sz %u)\n", phoff, phnum, phsz);
		return false;
	}
	/* Linux __qcom_mdt_load: relocate = any PT_LOAD with flag bit 27; extent
	 * is min(p_paddr)..ALIGN(max(p_paddr+p_memsz), 4K) over loadable segments;
	 * MEM_SETUP is called only when relocatable; segment offset = p_paddr -
	 * (relocate ? min_addr : mem_phys). */
	uint32_t min_a = 0xffffffffu, max_a = 0;
	bool reloc = false;
	for (unsigned i = 0; i < phnum; ++i) {
		const uint32_t *ph = (const uint32_t *)(mdt + phoff + 32u * i);
		bool hash = (ph[6] & (7u << 24)) == (2u << 24);
		printf("SWEET GPU: zap phdr %u type %u off %#x paddr %#x filesz %#x memsz %#x flags %#x align %#x%s\n",
		    i, ph[0], ph[1], ph[3], ph[4], ph[5], ph[6], ph[7], hash ? " (hash)" : "");
		if (ph[0] != 1 || hash || !ph[5]) {
			continue;
		}
		if (ph[6] & (1u << 27)) {
			reloc = true;
		}
		if (ph[3] < min_a) {
			min_a = ph[3];
		}
		uint32_t end = (ph[3] + ph[5] + 0xfffu) & ~0xfffu;
		if (end > max_a) {
			max_a = end;
		}
	}
	if (min_a >= max_a || max_a - min_a > ZAP_MEM_SIZE) {
		printf("SWEET GPU: zap extent %#x..%#x does not fit %#x\n", min_a, max_a, ZAP_MEM_SIZE);
		return false;
	}
	if (!gpu_zap_mem_alloc()) {
		return false;
	}
	uint32_t mem_reloc = reloc ? min_a : (uint32_t)zap_mem_pa;
	vm_offset_t meta = ml_io_map(ZAP_META_PA, ZAP_META_SIZE);
	if (!meta) {
		return false;
	}
	for (unsigned i = 0; i < msz / 4u; ++i) {
		wr(meta, 4u * i, ((const uint32_t *)mdt)[i]);
	}
	gpu_checkpoint("about to call SCM PAS_INIT_IMAGE(13)");
	st = scm_call(1, 2u | (2u << 6), ZAP_PAS_ID, ZAP_META_PA, 0, &r);
	printf("SWEET GPU: SCM PAS_INIT_IMAGE status %#llx result %#llx\n",
	    (unsigned long long)st, (unsigned long long)r);
	if (st || r) {
		return false;
	}
	if (reloc) {
		st = scm_call(2, 3, ZAP_PAS_ID, zap_mem_pa, max_a - min_a, &r);
		printf("SWEET GPU: SCM PAS_MEM_SETUP(%#llx, %#x) status %#llx result %#llx\n",
		    (unsigned long long)zap_mem_pa, max_a - min_a, (unsigned long long)st, (unsigned long long)r);
		if (st || r) {
			return false;
		}
	} else {
		printf("SWEET GPU: zap image not relocatable; skipping MEM_SETUP\n");
	}
	for (unsigned i = 0; i < phnum; ++i) {
		const uint32_t *ph = (const uint32_t *)(mdt + phoff + 32u * i);
		bool hash = (ph[6] & (7u << 24)) == (2u << 24);
		if (ph[0] != 1 || hash || !ph[4]) {
			continue;
		}
		int64_t off = (int64_t)ph[3] - (int64_t)mem_reloc;
		if (off < 0 || (uint64_t)off + ph[5] > ZAP_MEM_SIZE) {
			printf("SWEET GPU: zap segment %u outside memory range (off %#llx)\n", i,
			    (unsigned long long)off);
			return false;
		}
		char name[8] = "zap-b0";
		name[6] = (char)('0' + i);
		name[7] = 0;
		unsigned bsz = 0;
		const uint32_t *seg = gpu_adt_blob(name, &bsz);
		if (!seg || bsz < ph[4]) {
			printf("SWEET GPU: %s missing or short (%u < %#x)\n", name, bsz, ph[4]);
			return false;
		}
		for (uint32_t k = 0; k < ph[4] / 4u; ++k) {
			*(volatile uint32_t *)(zap_mem + (uint32_t)off + 4u * k) = seg[k];
		}
		printf("SWEET GPU: zap segment %u (%s, %#x bytes) at %#llx\n", i, name, ph[4],
		    (unsigned long long)(zap_mem_pa + (uint32_t)off));
	}
	flush_dcache64((addr64_t)zap_mem, ZAP_MEM_SIZE, FALSE);
	gpu_checkpoint("about to call SCM PAS_AUTH_AND_RESET(13)");
	st = scm_call(5, 1, ZAP_PAS_ID, 0, 0, &r);
	printf("SWEET GPU: SCM PAS_AUTH_AND_RESET status %#llx result %#llx\n",
	    (unsigned long long)st, (unsigned long long)r);
	return st == 0 && r == 0;
}

static bool
gpu_stage9(void)
{
	printf("SWEET GPU: stage 9: zap shader + leave secure mode\n");
	vm_offset_t gpu = ml_io_map(GPU_PA, GPU_SIZE);
	if (!gpu) {
		return false;
	}
	if (!gpu_zap_load()) {
		printf("SWEET GPU: zap shader not loaded; GPU stays in secure mode\n");
		return false;
	}
	uint32_t *rb = (uint32_t *)(gpumem + GPUMEM_RB);
	unsigned w = grd(gpu, 0x807);
	rb[w++] = pkt7(102, 1);                           /* CP_SET_SECURE_MODE */
	rb[w++] = 0;
	rb[w++] = pkt7(98, 2);                            /* CP_WHERE_AM_I */
	rb[w++] = (uint32_t)GVA_SHADOW;
	rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	gwr(gpu, 0x807, w);
	unsigned ms = 0;
	uint32_t shadow = 0;
	for (; ms < 500; ++ms) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
		shadow = *(volatile uint32_t *)(gpumem + GPUMEM_SHADOW);
		if (shadow == w || grd(gpu, 0x823) || grd(gpu, 0x821)) {
			break;
		}
		delay(1000);
	}
	bool ok = shadow == w && !grd(gpu, 0x823) && !grd(gpu, 0x821);
	printf("SWEET GPU: CP_SET_SECURE_MODE(0) %s after %u ms (shadow %#x want %#x)\n",
	    ok ? "executed" : "FAILED", ms, shadow, w);
	gpu_cp_report(gpu, "secure mode off");
	if (ok) {
		printf("SWEET GPU: stage 9 done: zap authenticated, GPU out of secure mode\n");
	}
	return ok;
}

/*
 * ===== Stage 10: command-path self-test (indirect buffer + fence) =====
 *
 * The real Mesa path, in miniature and entirely in the kernel: build a
 * command buffer in GPU memory, run it from the ring with CP_INDIRECT_BUFFER
 * (opcode 63, iova + dword count), and signal completion with a timestamp
 * fence (CP_EVENT_WRITE CACHE_FLUSH_TS, Linux a6xx_gpu.c submit). The IB
 * does two CP_MEM_WRITE (opcode 61: iova, value) to a scratch GPU buffer.
 * Success = both scratch words and the fence word land in memory, read back
 * through the same SMMU (CB1). Proves IB dispatch, GPU DMA writes and the
 * fence that Mesa waits on. GPU VA layout adds: IB at 0x01030000, scratch
 * at 0x01040000, fence at 0x01050000 (all in the stage-7 1 MiB block).
 */
#define GPUMEM_IB         0x40000u
#define GPUMEM_SCRATCH    0x50000u
#define GPUMEM_FENCE      0x60000u
#define GVA_IB            0x01030000ull
#define GVA_SCRATCH       0x01040000ull
#define GVA_FENCE         0x01050000ull

static bool
gpu_stage10(void)
{
	vm_offset_t gpu = ml_io_map(GPU_PA, GPU_SIZE);
	if (!gpu || !gpumem) {
		return false;
	}
	printf("SWEET GPU: stage 10: IB + fence self-test\n");

	/* Map the three new buffers into the GPU's CB1 page tables (RW). The
	 * stage-7 L3 table covers GPU VA 0x1000000..0x11fffff, so these fall in
	 * it. 0104 faulted (CB1 FSR 0x408, FAR 0x1030000 = the IB) because the
	 * TLB was invalidated BEFORE the new PTEs were flushed to memory. Order
	 * now: write PTEs -> flush the page tables (NC walks read RAM directly)
	 * -> invalidate the TLB -> only then submit. */
	uint64_t *l3 = (uint64_t *)(gpumem + 0x2000u);
	const struct { uint64_t va; uint32_t off; } maps[] = {
		{GVA_IB, GPUMEM_IB}, {GVA_SCRATCH, GPUMEM_SCRATCH}, {GVA_FENCE, GPUMEM_FENCE},
	};
	/* 0105: FSR 0x408 = format | PF (bit 3, PERMISSION fault, not a
	 * translation fault), FAR = the IB. Commands in the ring run privileged
	 * but an IB runs at the unprivileged level, and so do its CP_MEM_WRITEs:
	 * the IB and scratch pages need AP[1] (EL0 access), as Linux maps user
	 * BOs (no IOMMU_PRIV). The fence is written from the ring but is mapped
	 * the same way for simplicity. */
	for (unsigned i = 0; i < 3; ++i) {
		l3[(maps[i].va >> 12) & 0x1ffu] = (gpumem_pa + maps[i].off) | PTE_AF | PTE_SH_OS |
		    PTE_AP_UNPRIV | PTE_PAGE;
	}
	flush_dcache64((addr64_t)(gpumem + 0x2000u), 0x1000u, FALSE);
	__asm__ volatile("dsb sy" ::: "memory");
	for (unsigned i = 0; i < 3; ++i) {
		printf("SWEET GPU: map %#llx -> PTE %#llx\n", (unsigned long long)maps[i].va,
		    (unsigned long long)l3[(maps[i].va >> 12) & 0x1ffu]);
	}
	vm_offset_t smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	if (smmu) {
		wr(smmu, SMMU_CB1 + 0x618, 0);                /* TLBIALL */
		wr(smmu, SMMU_CB1 + 0x7f0, 0);                /* TLBSYNC */
		bool sync = wait_bits(smmu, SMMU_CB1 + 0x7f4, 1u, false, 1000);
		wr(smmu, SMMU_CB1 + 0x058, rd(smmu, SMMU_CB1 + 0x058));  /* clear any stale FSR */
		printf("SWEET GPU: CB1 TLB invalidate %s, FSR %#x\n", sync ? "ok" : "TIMEOUT",
		    rd(smmu, SMMU_CB1 + 0x058));
	}

	volatile uint32_t *scratch = (volatile uint32_t *)(gpumem + GPUMEM_SCRATCH);
	volatile uint32_t *fence = (volatile uint32_t *)(gpumem + GPUMEM_FENCE);
	scratch[0] = 0;
	scratch[1] = 0;
	*fence = 0;
	/*
	 * 0122: these zeroes must reach RAM before the GPU writes there, and
	 * the polls below must not read (or write back) cached copies. Until
	 * now neither page was flushed here and the poll only covered scratch
	 * (0x50000..0x51fff), not the fence at 0x60000: one boot (gl1) read
	 * scratch right and the fence as 0 for 500 ms, and RedwoodGPU was not
	 * published.
	 */
	flush_dcache64((addr64_t)(gpumem + GPUMEM_SCRATCH), 0x1000u, FALSE);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCE), 0x1000u, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");

	/* IB body: two CP_MEM_WRITE (opcode 61, 3 dwords: addr_lo, addr_hi, val). */
	uint32_t *ib = (uint32_t *)(gpumem + GPUMEM_IB);
	unsigned n = 0;
	ib[n++] = pkt7(61, 3);
	ib[n++] = (uint32_t)GVA_SCRATCH;
	ib[n++] = (uint32_t)(GVA_SCRATCH >> 32);
	ib[n++] = 0xcafe0001u;
	ib[n++] = pkt7(61, 3);
	ib[n++] = (uint32_t)(GVA_SCRATCH + 4);
	ib[n++] = (uint32_t)((GVA_SCRATCH + 4) >> 32);
	ib[n++] = 0xcafe0002u;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_IB), 0x1000u, FALSE);

	/* Ring: CP_INDIRECT_BUFFER (63, 3) iova_lo/hi/size, then the fence. */
	uint32_t *rb = (uint32_t *)(gpumem + GPUMEM_RB);
	unsigned w = grd(gpu, 0x807);
	rb[w++] = pkt7(63, 3);
	rb[w++] = (uint32_t)GVA_IB;
	rb[w++] = (uint32_t)(GVA_IB >> 32);
	rb[w++] = n;
	rb[w++] = pkt7(70, 4);                            /* CP_EVENT_WRITE */
	/* 0106: the IB ran (both scratch words landed) but the fence word got
	 * 0x2c1e74c3: the TIMESTAMP flag (bit 30) makes the CP store its own
	 * counter sample, not our payload. Linux's submit fence is
	 * EVENT(CACHE_FLUSH_TS) | IRQ (bit 31), which writes the payload. */
	rb[w++] = 0x4u | 0x80000000u;                     /* CACHE_FLUSH_TS | IRQ */
	rb[w++] = (uint32_t)GVA_FENCE;
	rb[w++] = (uint32_t)(GVA_FENCE >> 32);
	rb[w++] = 0xf00dface;                             /* fence value */
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);

	gpu_checkpoint("about to submit the IB + fence");
	gwr(gpu, 0x807, w);                               /* CP_RB_WPTR */
	unsigned ms = 0;
	uint32_t fv = 0, s0 = 0, s1 = 0;
	for (; ms < 500; ++ms) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SCRATCH), 0x1000u, FALSE);
		flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCE), 0x1000u, FALSE);
		fv = *fence;
		s0 = scratch[0];
		s1 = scratch[1];
		if (fv == 0xf00dface) {
			break;
		}
		if (grd(gpu, 0x823) || grd(gpu, 0x821)) {
			break;
		}
		delay(1000);
	}
	bool ok = fv == 0xf00dface && s0 == 0xcafe0001u && s1 == 0xcafe0002u;
	uint32_t int0 = grd(gpu, 0x201);
	printf("SWEET GPU: RBBM_INT_0_STATUS %#x (CACHE_FLUSH_TS bit 0x100000 %s)\n", int0,
	    (int0 & 0x100000u) ? "set: the fence IRQ fired" : "clear");
	gwr(gpu, 0x0037, int0);                           /* RBBM_INT_CLEAR_CMD */
	printf("SWEET GPU: IB %s after %u ms: scratch %#x %#x fence %#x (want cafe0001 cafe0002 f00dface)\n",
	    ok ? "EXECUTED" : "did not complete", ms, s0, s1, fv);
	gpu_cp_report(gpu, "after IB");
	if (ok) {
		printf("SWEET GPU: stage 10 done: the GPU ran an indirect buffer and signalled a fence\n");
		printf("SWEET GPU: *** command path works end to end; ready for the Mesa user client ***\n");
	}
	return ok;
}

/*
 * ===== Backend: the redwood_gpu_* interface for RedwoodGPU.cpp =====
 *
 * Same shape as ios-topaz's TopazAdreno.cpp (HackiOS, APSL 2.0), on our
 * A640 bring-up: a GPU address-space allocator, CB1 page tables grown on
 * demand, a ring with per-submission fence numbers written by
 * CACHE_FLUSH_TS, and the 14 functions RedwoodGPU.cpp calls. Stages 1..10
 * must have run (sweetgpu>=11 keeps the GPU up and publishes this). The
 * fence memory is one page at GPU VA 0x01060000; the ring wraps.
 */
#define GVA_FENCEMEM      0x01060000ull
#define GPUMEM_FENCEMEM   0x70000u
#define GVA_USER_START    0x01100000ull    /* VA given to clients starts here */
#define GVA_WIN_START     0x40000000ull    /* 0144: Turnip clients' windows, up to GVA_USER_END */
/*
 * 0148: 64 GB of GPU VA (CB1 TCR T0SZ 28, was 32: 4 GB). backboardd imports every app's layer
 * surfaces into its window; at 512 MB of 2.75 GB it was refused (OutOfMemory(Device), mtl2 run 9:
 * Telegram's layers never composited, backboardd at 100% CPU retrying).
 */
/*
 * relish108: 256 GB (T0SZ 26; still one 4 KB L1 page). An app had 1 GB for all its buffers and textures; Dune (Unity) filled it while
 * loading, and freedreno crashed on the refused buffer (2026-12-29). Every app has 4 GB now (SweetAccelerator.cpp SWEET_V2_WIN_*).
 */
#define GVA_USER_END      0x4000000000ull
#define RB_DWORDS         (RB_SIZE / 4u)

/* Prototypes: RedwoodGPU.cpp calls these (extern "C"). */
bool redwood_gpu_ready(void);
bool redwood_gpu_parameter(uint32_t which, uint64_t *value);
uint64_t redwood_gpu_address(uint64_t size);
void redwood_gpu_address_free(uint64_t address, uint64_t size);
bool redwood_gpu_map(uint64_t address, uint64_t phys, bool read_only);
void redwood_gpu_mapped(void);
void redwood_gpu_unmap(uint64_t address, uint64_t size);
void redwood_gpu_to_memory(void *start, uint64_t size);
uint32_t redwood_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count);
bool redwood_gpu_done(uint32_t fence);
uint32_t redwood_gpu_last(void);
uint32_t sweet_gpu_done_fence(void);
void redwood_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
void redwood_gpu_report(const char *why);
void redwood_gpu_stop(void);

static vm_offset_t be_gpu, be_smmu;
static uint32_t be_wptr, be_seqno;
static volatile uint32_t *be_fence;
static volatile uint32_t *be_fence_uncached;
static bool be_ready, be_tables_dirty;
static volatile bool gpu_asleep;        /* relish84: its power is off; nobody may touch its registers */
static bool gpu_wake_locked(void);
extern lck_mtx_t *gpu_be_lock;
lck_mtx_t *gpu_be_lock;
extern lck_grp_t *gpu_be_grp;
lck_grp_t *gpu_be_grp;

static uint64_t gpu_slept_at;            /* its clock then */

/* VA free list (merged on free), from darwin-redwood via topaz. */
static struct { uint64_t start, size; } be_va[1024];
static unsigned be_va_count;

/* On-demand L2/L3 tables for CB1, carved from contiguous pages. */
#define BE_L3_SLOTS       (GVA_USER_END >> 21)
static uint64_t *be_l3_pa;      /* [BE_L3_SLOTS], 0 = none; one L3 covers 2 MB. 1 MB each, allocated with the backend (relish108) */
static vm_offset_t *be_l3_kva;  /* kernel VA of that L3 page */
/*
 * 2026-11-27 (Claude): the L3 tables written since the last flush (one bit per 2 MB slot). redwood_gpu_mapped() cleaned
 * every L3 table that exists (a loop over 32768 slots and 4 KB of cache clean per table, after each 1024-page piece of
 * every BoMap); tables are never freed, so the cost grew with every address ever mapped. Turnip's BoMap was 3.8% of
 * backboardd in a Control Center profile. Now only the tables written are cleaned.
 */
static uint64_t be_l3_dirty[(GVA_USER_END >> 21) / 64];
static unsigned be_l3_dirty_lo = ~0u, be_l3_dirty_hi;

extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern void thread_deallocate(thread_t);

static uint64_t
gpu_fence_busy_snapshot(void)
{
	uint64_t accumulated = __atomic_load_n(&gpu_fence_busy_total, __ATOMIC_ACQUIRE);
	uint64_t since = __atomic_load_n(&gpu_fence_busy_since, __ATOMIC_ACQUIRE);
	uint64_t now = mach_absolute_time();
	return accumulated + (since && now > since ? now - since : 0);
}

static void
gpu_fence_busy_submit(bool wake_boost)
{
	uint64_t now = mach_absolute_time();
	uint64_t expected = 0;
	if (__atomic_compare_exchange_n(&gpu_fence_busy_since, &expected, now, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
		uint64_t idle_since = __atomic_load_n(&gpu_idle_since, __ATOMIC_ACQUIRE);
		uint64_t idle_ns = 0;
		if (idle_since != 0 && now > idle_since) {
			absolutetime_to_nanoseconds(now - idle_since, &idle_ns);
		}
		if (wake_boost && idle_ns >= (uint64_t)GPU_GOV_IDLE_BOOST_MS * NSEC_PER_MSEC) {
			sweet_gpufreq_boost();
		}
		return;
	}
	/* more work for a GPU that has not come to rest for longer than a frame's share: the governor looks now, not at the
	 * end of its 50 ms (at most every GPU_GOV_KICK_MS; not at the top level, where there is nothing to gain) */
	const int frame_us = sweet_gpufreq_frame_us;
	if (frame_us <= 0 || sweet_lowpower || gpu_gov_level >= gpu_top_level || !gpu_gov_running) return;
	uint64_t longest = 0;
	clock_interval_to_absolutetime_interval((uint32_t)frame_us, NSEC_PER_USEC, &longest);
	if (now <= expected || now - expected < longest || now < __atomic_load_n(&gpu_gov_kick_after, __ATOMIC_RELAXED)) return;
	uint64_t next = 0;
	clock_interval_to_deadline(GPU_GOV_KICK_MS, NSEC_PER_MSEC, &next);
	__atomic_store_n(&gpu_gov_kick_after, next, __ATOMIC_RELAXED);
	__atomic_store_n(&gpu_gov_kicked, 1, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&gpu_gov_running);
}

static void
gpu_fence_busy_complete_if_idle(uint32_t done)
{
	uint32_t last = __atomic_load_n(&be_seqno, __ATOMIC_ACQUIRE);
	if (last == 0 || (int32_t)(done - last) < 0) return;
	uint64_t since = __atomic_exchange_n(&gpu_fence_busy_since, 0, __ATOMIC_ACQ_REL);
	uint64_t now = mach_absolute_time();
	if (since != 0 && now > since) {
		(void)__atomic_add_fetch(&gpu_fence_busy_total, now - since, __ATOMIC_RELEASE);
		uint64_t longest = __atomic_load_n(&gpu_burst_longest, __ATOMIC_RELAXED);
		while (now - since > longest && !__atomic_compare_exchange_n(&gpu_burst_longest, &longest, now - since, false,
		    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {}
		__atomic_store_n(&gpu_idle_since, now, __ATOMIC_RELEASE);
	}
	/* relish115: work that came between the look and the exchange starts a stretch of its own */
	if (__atomic_load_n(&be_seqno, __ATOMIC_ACQUIRE) != last) {
		uint64_t none = 0;
		(void)__atomic_compare_exchange_n(&gpu_fence_busy_since, &none, now, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
	}
}

void
sweet_gpufreq_boost(void)
{
	uint64_t until;
	clock_interval_to_deadline(GPU_GOV_BOOST_MS, NSEC_PER_MSEC, &until);
	uint64_t old = __atomic_load_n(&gpu_gov_boost_until, __ATOMIC_RELAXED);
	if (mach_absolute_time() >= old) {
		(void)__atomic_add_fetch(&gpu_gov_boosts, 1, __ATOMIC_RELAXED);
	}
	__atomic_store_n(&gpu_gov_boost_until, until, __ATOMIC_RELEASE);
}

static void
gpu_gov_wait_ms(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&gpu_gov_running, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
gpu_gov_now_ns(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

static void
gpu_gov_log_change(unsigned level, unsigned busy, const char *reason)
{
	uint64_t now = gpu_gov_now_ns();
	if (gpu_gov_last_log_ns == 0 || now - gpu_gov_last_log_ns >= NSEC_PER_SEC) {
		printf("SWEET GPU: governor level %u (%u kHz), busy %u%% (%s)\n",
		    level, gpu_level_khz[level], busy, reason);
		gpu_gov_last_log_ns = now;
	}
}

static bool
gpu_gov_vote_level(unsigned level, bool force)
{
	if (!gpu_gx_on || !gpu_gmu_live || level < 1 || level > gpu_top_level) return false;
	if (!force && level == gpu_gov_level) return true;
	if (__atomic_load_n(&gpu_gov_paused, __ATOMIC_ACQUIRE)) return false;
	__atomic_store_n(&gpu_gov_vote_inflight, 1, __ATOMIC_RELEASE);
	if (__atomic_load_n(&gpu_gov_paused, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&gpu_gov_vote_inflight, 0, __ATOMIC_RELEASE);
		return false;
	}
	uint32_t vote[4] = {0, 1, level, 0};
	int error = hfi_send(gpu_gmu_live, 30, vote, 4, NULL);
	if (error) {
		(void)__atomic_add_fetch(&gpu_gov_fails, 1, __ATOMIC_RELAXED);
		gpu_gov_failed = true;
		sweet_gpufreq_gov = 0;
		printf("SWEET GPU: governor stopped (vote failed %d at level %u); voting top %u once\n",
		    error, level, gpu_top_level);
		uint32_t top_vote[4] = {0, 1, gpu_top_level, 0};
		if (hfi_send(gpu_gmu_live, 30, top_vote, 4, NULL) == 0) {
			gpu_gov_level = gpu_top_level;
			(void)__atomic_add_fetch(&gpu_gov_votes, 1, __ATOMIC_RELAXED);
		}
		__atomic_store_n(&gpu_gov_vote_inflight, 0, __ATOMIC_RELEASE);
		gpu_gov_running = false;
		return false;
	}
	__atomic_store_n(&gpu_gov_vote_inflight, 0, __ATOMIC_RELEASE);
	(void)__atomic_add_fetch(&gpu_gov_votes, 1, __ATOMIC_RELAXED);
	if (level != gpu_gov_level) {
		gpu_gov_level = level;
		(void)__atomic_add_fetch(&gpu_gov_changes, 1, __ATOMIC_RELAXED);
		gpu_gov_log_change(level, gpu_gov_busy_pct, "load");
	}
	return true;
}

uint32_t
sweet_gpu_current_level_khz(void)
{
	unsigned level = __atomic_load_n(&gpu_gov_level, __ATOMIC_RELAXED);
	return level < sizeof(gpu_level_khz) / sizeof(gpu_level_khz[0]) ? gpu_level_khz[level] : 0;
}

static uint32_t
gpu_gov_pick_level(uint32_t current, uint32_t busy, uint32_t target)
{
	uint64_t need_khz = (uint64_t)gpu_level_khz[current] * busy / target;
	unsigned level = 1;
	while (level < gpu_top_level && gpu_level_khz[level] < need_khz) ++level;
	return level;
}

/* the level at which work that took burst_us at `current` takes frame_us (its clock-bound part; what waits for memory gains less) */
static uint32_t
gpu_gov_burst_level(uint32_t current, uint32_t burst_us, uint32_t frame_us)
{
	uint64_t need_khz = frame_us ? (uint64_t)gpu_level_khz[current] * burst_us / frame_us : 0;
	unsigned level = 1;
	while (level < gpu_top_level && gpu_level_khz[level] < need_khz) ++level;
	return level;
}

/* the longest stretch of work since the last sample, the running one included, in us; no more than the GPU was busy at all
 * (a fence nobody waited for is seen late, and the stretch looks longer than it was) */
static uint32_t
gpu_gov_take_burst(uint64_t now, uint64_t elapsed_ns, uint32_t busy)
{
	uint64_t burst = __atomic_exchange_n(&gpu_burst_longest, 0, __ATOMIC_ACQ_REL);
	uint64_t since = __atomic_load_n(&gpu_fence_busy_since, __ATOMIC_ACQUIRE);
	if (since != 0 && now > since) burst = MAX(burst, now - since);
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(burst, &ns);
	return (uint32_t)(MIN(ns, elapsed_ns * busy / 100) / NSEC_PER_USEC);
}

static void
gpu_gov_thread(__unused void *arg, __unused wait_result_t wr)
{
	unsigned down = 0;
	if (gpu_gmu_counter_ok) {
		gpu_gov_use_gmu = true;
		gpu_busy_counter_last = gpu_gmu_busy_counter(gpu_gmu_live);
	} else {
		gpu_gov_use_gmu = false;
		printf("SWEET GPU: load source fence (GMU counter unavailable)\n");
	}
	uint64_t fence_last = gpu_fence_busy_snapshot();
	uint64_t t_last = mach_absolute_time();
	gpu_gov_running = true;
	for (;;) {
		gpu_gov_wait_ms(sweet_quiet_ms(GPU_GOV_PERIOD_MS, 500));
		if (gpu_gov_failed) return;
		uint64_t now = mach_absolute_time();
		if (__atomic_load_n(&gpu_gov_paused, __ATOMIC_ACQUIRE)) {
			down = 0;
			t_last = now;
			if (gpu_gov_use_gmu) gpu_busy_counter_last = gpu_gmu_busy_counter(gpu_gmu_live);
			fence_last = gpu_fence_busy_snapshot();
			continue;
		}
		if (__atomic_exchange_n(&gpu_gov_force_vote, 0, __ATOMIC_ACQ_REL)) {
			if (!gpu_gov_vote_level(gpu_gov_level, true) && gpu_gov_failed) return;
			down = 0;
			t_last = now;
			if (gpu_gov_use_gmu) gpu_busy_counter_last = gpu_gmu_busy_counter(gpu_gmu_live);
			fence_last = gpu_fence_busy_snapshot();
			continue;
		}
		uint64_t elapsed_ns = 0;
		absolutetime_to_nanoseconds(now - t_last, &elapsed_ns);
		if (elapsed_ns == 0) elapsed_ns = (uint64_t)GPU_GOV_PERIOD_MS * NSEC_PER_MSEC;
		unsigned sample_level = gpu_gov_level;
		uint32_t busy = 0;
		uint64_t fence_now = gpu_fence_busy_snapshot();
		if (gpu_gov_use_gmu) {
			uint64_t count = gpu_gmu_busy_counter(gpu_gmu_live);
			uint64_t delta = count - gpu_busy_counter_last;
			gpu_busy_counter_last = count;
			if (delta == 0 && sweet_gpu_done_fence() != redwood_gpu_last()) {
				if (++gpu_busy_stuck_samples >= 3) {
					gpu_gov_use_gmu = false;
					printf("SWEET GPU: GMU busy counter stuck with work outstanding; load source fence\n");
				}
			} else if (delta != 0) {
				gpu_busy_stuck_samples = 0;
			}
			if (gpu_gov_use_gmu) {
				uint64_t expected = elapsed_ns * GPU_XO_HZ / NSEC_PER_SEC;
				busy = expected ? (uint32_t)MIN(100ull, delta * 100ull / expected) : 0;
			}
		}
		if (!gpu_gov_use_gmu) {
			uint64_t busy_ns = 0;
			absolutetime_to_nanoseconds(fence_now - fence_last, &busy_ns);
			busy = elapsed_ns ? (uint32_t)MIN(100ull, busy_ns * 100ull / elapsed_ns) : 0;
		}
		const bool kicked = __atomic_exchange_n(&gpu_gov_kicked, 0, __ATOMIC_ACQ_REL) != 0;
		gpu_gov_kicks += kicked;
		const uint32_t burst_us = gpu_gov_take_burst(now, elapsed_ns, busy);
		gpu_gov_burst_us = burst_us;
		gpu_gov_busy_pct = busy;
		(void)__atomic_add_fetch(&gpu_gov_level_ticks[sample_level], now - t_last, __ATOMIC_RELAXED);
		t_last = now;
		fence_last = fence_now;
		uint64_t since_publish = now - gpu_backend_published_at;
		uint64_t start_ns = 0;
		absolutetime_to_nanoseconds(since_publish, &start_ns);
		bool started = start_ns >= (uint64_t)GPU_GOV_START_S * NSEC_PER_SEC;
		if (started && sweet_gpufreq_gov && !gpu_gov_announced) {
			printf("SWEET GPU: governor on (%u levels, top %u kHz, load source %s)\n",
			    gpu_top_level, gpu_level_khz[gpu_top_level], gpu_gov_use_gmu ? "gmu" : "fence");
			gpu_gov_announced = true;
		}
		uint64_t boost_until = __atomic_load_n(&gpu_gov_boost_until, __ATOMIC_ACQUIRE);
		bool boost = now < boost_until;
		unsigned want;
		bool immediate = false;
		if (!started) {
			/* Keep the startup vote unchanged for the first minute after publish. */
			want = gpu_gov_level;
			down = 0;
		} else if (sweet_gpufreq_gov == 0) {
			want = gpu_gov_boot_fixed ? gpu_gov_fixed_level : gpu_top_level;
			down = 0;
			immediate = true;
		} else if (boost) {
			want = gpu_top_level;
			down = 0;
			immediate = true;
		} else {
			want = gpu_gov_pick_level(sample_level, busy,
			    sweet_lowpower ? GPU_GOV_LP_TARGET_PCT : GPU_GOV_TARGET_PCT);
			if (sweet_gpufreq_frame_us > 0 && !sweet_lowpower) {
				const unsigned by_burst = gpu_gov_burst_level(sample_level, burst_us, (uint32_t)sweet_gpufreq_frame_us);
				if (by_burst > want) {
					gpu_gov_burst_ups += by_burst > sample_level;
					want = by_burst;
				}
			}
			if (want >= sample_level) {
				down = 0;
				immediate = true;
			} else if (!kicked && ++down >= GPU_GOV_DOWN_SAMPLES) { /* (a kicked sample is a short one) */
				down = 0;
				immediate = true;
			}
		}
		if (immediate && want != gpu_gov_level) {
			if (!gpu_gov_vote_level(want, false) && gpu_gov_failed) return;
		}
	}
}

static void
gpu_gov_thread_start(void)
{
	if (gpu_gov_running || gpu_gov_failed || !gpu_gx_on || !gpu_gmu_live) return;
	thread_t thread;
	if (kernel_thread_start(gpu_gov_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("SWEET GPU: governor thread start failed\n");
	}
}

static void
gpu_gov_pause_for_recovery(void)
{
	if (!gpu_gov_running) return;
	__atomic_store_n(&gpu_gov_paused, 1, __ATOMIC_RELEASE);
	while (__atomic_load_n(&gpu_gov_vote_inflight, __ATOMIC_ACQUIRE)) IOSleep(1);
}

static void
gpu_gov_resume_after_recovery(void)
{
	if (!gpu_gov_running || gpu_gov_failed) return;
	__atomic_store_n(&gpu_gov_force_vote, 1, __ATOMIC_RELEASE);
	__atomic_store_n(&gpu_gov_paused, 0, __ATOMIC_RELEASE);
}

static int
sysctl_sweet_gpufreq_gov(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	int error = sysctl_handle_int(oidp, &sweet_gpufreq_gov, 0, req);
	if (error == 0 && req->newptr != USER_ADDR_NULL) {
		sweet_gpufreq_gov = sweet_gpufreq_gov != 0;
		gpu_gov_boot_fixed = false;
	}
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpufreq_gov, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_gpufreq_gov, "I", "GPU frequency governor: 1=load based, 0=fixed top level");

/* relish58: the GPU's clock now, MHz (sweet_hitch.c) */
uint32_t sweet_gpufreq_mhz(void);
uint32_t
sweet_gpufreq_mhz(void)
{
	return gpu_level_khz[gpu_gov_level] / 1000;
}

static int
sysctl_sweet_gpufreq_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
	struct sysctl_req *req)
{
	char s[512];
	const char *source = gpu_gov_use_gmu ? "gmu" : "fence";
	int n = snprintf(s, sizeof(s), "gov %d level %u %u kHz busy %u%% votes %llu boosts %llu fails %llu source %s",
	    sweet_gpufreq_gov, gpu_gov_level, gpu_level_khz[gpu_gov_level], gpu_gov_busy_pct,
	    (unsigned long long)gpu_gov_votes, (unsigned long long)gpu_gov_boosts,
	    (unsigned long long)gpu_gov_fails, source);
	for (unsigned level = 1; level <= gpu_top_level && n < (int)sizeof(s) - 40; ++level) {
		uint64_t ns = 0;
		absolutetime_to_nanoseconds(gpu_gov_level_ticks[level], &ns);
		n += snprintf(s + n, sizeof(s) - (size_t)n, " | L%u %llums", level,
		    (unsigned long long)(ns / NSEC_PER_MSEC));
	}
	if (n < (int)sizeof(s) - 80) {
		n += snprintf(s + n, sizeof(s) - (size_t)n, " | longest work %u us (aim %d), raised for it %llu, kicks %llu", gpu_gov_burst_us,
		    sweet_gpufreq_frame_us, (unsigned long long)gpu_gov_burst_ups, (unsigned long long)gpu_gov_kicks);
	}
	return SYSCTL_OUT(req, s, (size_t)n + 1);
}
SYSCTL_INT(_kern, OID_AUTO, sweet_gpufreq_frame_us, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_gpufreq_frame_us, 0,
	"GPU governor: how long a stretch of GPU work may take, us (5500; 0: by the average load alone)");
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpufreq_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
	NULL, 0, sysctl_sweet_gpufreq_stats, "A", "GPU governor load, votes, source and time at each level");

static void
be_l3_mark(uint64_t va)
{
	unsigned slot = (unsigned)(va >> 21);
	be_l3_dirty[slot / 64] |= 1ull << (slot % 64);
	if (slot < be_l3_dirty_lo) {
		be_l3_dirty_lo = slot;
	}
	if (slot > be_l3_dirty_hi) {
		be_l3_dirty_hi = slot;
	}
}

/* clean the written L3 tables to memory (the SMMU's walks do not snoop) */
static void
be_l3_clean(void)
{
	if (be_l3_dirty_lo > be_l3_dirty_hi) {
		return;
	}
	for (unsigned w = be_l3_dirty_lo / 64; w <= be_l3_dirty_hi / 64; w++) {
		uint64_t bits = be_l3_dirty[w];
		be_l3_dirty[w] = 0;
		while (bits) {
			unsigned s = w * 64 + (unsigned)__builtin_ctzll(bits);
			bits &= bits - 1;
			if (be_l3_pa[s]) {
				flush_dcache64((addr64_t)be_l3_kva[s], 0x1000u, FALSE);
			}
		}
	}
	be_l3_dirty_lo = ~0u;
	be_l3_dirty_hi = 0;
}
/* 0144: the L2 table of each GB of GPU VA (TCR T0SZ 32: four L1 entries); [0] is the stage-7 one */
static uint64_t *be_l2[GVA_USER_END >> 30];

static uint64_t *
be_l3_for(uint64_t va, bool create)
{
	/* All client VA lives in [0x1000000, 0xf0000000): one L1 entry (L1[0],
	 * 0..1 GB) whose L2 is the stage-7 table at gpumem + 0x1000. Grow only
	 * the L3 tables (one per 2 MB), carved as single contiguous pages. */
	if (va < 0x200000ull || va >= GVA_USER_END) {
		return NULL;                   /* below the IB/ring block or out of range */
	}
	unsigned slot = (unsigned)(va >> 21);
	/* 0108 panicked here on the second page of a slot: the L3 pages are
	 * separate allocations, not inside gpumem, so "pa - gpumem_pa + gpumem"
	 * was a wild pointer (data abort, FAR = that + 8 * index). Keep the VA. */
	if (be_l3_pa == NULL) {
		return NULL;
	}
	if (be_l3_pa[slot]) {
		return (uint64_t *)be_l3_kva[slot];
	}
	if (!create) {
		return NULL;
	}
	/*
	 * 0144: the L2 of this GB. Only L1[0] had one, and the L2 index wrapped at 1 GB, so VA above
	 * 1 GB silently aliased VA below it (the GL path never got that far; Turnip's windows do).
	 */
	unsigned gb = (unsigned)(va >> 30);
	if (be_l2[0] == NULL) {
		be_l2[0] = (uint64_t *)(gpumem + 0x1000u);     /* stage-7 L2 (L1[0]) */
	}
	if (be_l2[gb] == NULL) {
		vm_offset_t l2kva;
		if (kmem_alloc_contig(kernel_map, &l2kva, 0x1000u, PAGE_MASK, 0, 0,
		    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			return NULL;
		}
		ppnum_t l2pn = pmap_find_phys(kernel_pmap, (addr64_t)l2kva);
		if (!l2pn) {
			return NULL;
		}
		flush_dcache64((addr64_t)l2kva, 0x1000u, FALSE);
		be_l2[gb] = (uint64_t *)l2kva;
		((uint64_t *)gpumem)[gb] = ptoa_64(l2pn) | PTE_TABLE;
		flush_dcache64((addr64_t)gpumem, 0x1000u, FALSE);
	}
	vm_offset_t kva;
	if (kmem_alloc_contig(kernel_map, &kva, 0x1000u, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return NULL;
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)kva);
	if (!pn) {
		return NULL;
	}
	uint64_t pa = ptoa_64(pn);
	flush_dcache64((addr64_t)kva, 0x1000u, FALSE);
	be_l2[gb][(va >> 21) & 0x1ffu] = pa | PTE_TABLE;
	be_l3_pa[slot] = pa;
	be_l3_kva[slot] = kva;
	flush_dcache64((addr64_t)be_l2[gb], 0x1000u, FALSE);
	return (uint64_t *)kva;
}

bool
redwood_gpu_ready(void)
{
	return be_ready;
}

bool
redwood_gpu_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01: *value = 640; return true;                       /* GPU_ID */
	case 0x02: *value = 0x100000; return true;                  /* GMEM_SIZE (1 MiB) */
	case 0x03: *value = A640_CHIPID; return true;               /* CHIP_ID */
	case 0x04: *value = (uint64_t)gpu_level_khz[gpu_top_level] * 1000ull; return true; /* MAX_FREQ */
	case 0x05:                                                  /* TIMESTAMP: CP always-on */
		*value = gpu_asleep ? gpu_slept_at : be_ready ? (((uint64_t)grd((vm_offset_t)be_gpu, 0x981) << 32) |
		    grd((vm_offset_t)be_gpu, 0x980)) : 0;
		return true;
	case 0x06: *value = 0x100000; return true;                  /* GMEM_BASE */
	case 0x07: *value = 1; return true;                         /* PRIORITIES */
	case 0x10: *value = 15; return true;                        /* HIGHEST_BANK_BIT (a640) */
	case 0x12: *value = 6; return true;                         /* UBWC_SWIZZLE */
	case 0x08: case 0x09: case 0x0a: case 0x11: case 0x13:
		*value = 0;
		return true;
	default:
		return false;
	}
}

uint64_t
redwood_gpu_address(uint64_t size)
{
	size = (size + 0xffffull) & ~0xffffull;
	for (unsigned i = 0; i < be_va_count; i++) {
		if (be_va[i].size >= size) {
			uint64_t a = be_va[i].start;
			be_va[i].start += size;
			be_va[i].size -= size;
			if (be_va[i].size == 0) {
				memmove(&be_va[i], &be_va[i + 1], (--be_va_count - i) * sizeof(be_va[0]));
			}
			return a;
		}
	}
	return 0;
}

void
redwood_gpu_address_free(uint64_t address, uint64_t size)
{
	unsigned at;
	size = (size + 0xffffull) & ~0xffffull;
	for (at = 0; at < be_va_count && be_va[at].start < address; at++) {
	}
	if (at > 0 && be_va[at - 1].start + be_va[at - 1].size == address) {
		be_va[at - 1].size += size;
		if (at < be_va_count && address + size == be_va[at].start) {
			be_va[at - 1].size += be_va[at].size;
			memmove(&be_va[at], &be_va[at + 1], (--be_va_count - at) * sizeof(be_va[0]));
		}
	} else if (at < be_va_count && address + size == be_va[at].start) {
		be_va[at].start = address;
		be_va[at].size += size;
	} else if (be_va_count < 1024) {
		memmove(&be_va[at + 1], &be_va[at], (be_va_count++ - at) * sizeof(be_va[0]));
		be_va[at].start = address;
		be_va[at].size = size;
	}
}

bool
redwood_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	uint64_t *t = be_l3_for(address, true);
	if (t == NULL) {
		return false;
	}
	t[(address >> 12) & 0x1ffu] = (phys & ~0xfffull) | PTE_AF | PTE_SH_OS | PTE_AP_UNPRIV |
	    (read_only ? PTE_AP_RO : 0) | PTE_PAGE;
	be_l3_mark(address);
	be_tables_dirty = true;
	return true;
}

static void
be_tlb_flush(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	wr(be_smmu, SMMU_CB1 + 0x618, 0);
	wr(be_smmu, SMMU_CB1 + 0x7f0, 0);
	wait_bits(be_smmu, SMMU_CB1 + 0x7f4, 1u, false, 1000);
}

void
redwood_gpu_mapped(void)
{
	if (be_tables_dirty) {
		be_tables_dirty = false;
		be_l3_clean();
		be_tlb_flush();
	}
}

/* relish124: what was taken out of the GPU's address space lately, for the report of a reset */
#define GPU_UNMAPS      512
static struct {
	uint64_t at, bytes, when;
	int pid;
} gpu_unmaps[GPU_UNMAPS];
static uint32_t gpu_unmaps_n;
extern int proc_selfpid(void);

void
redwood_gpu_unmap(uint64_t address, uint64_t size)
{
	const uint32_t u = __atomic_fetch_add(&gpu_unmaps_n, 1, __ATOMIC_RELAXED) % GPU_UNMAPS;
	gpu_unmaps[u].at = address;
	gpu_unmaps[u].bytes = size;
	gpu_unmaps[u].when = mach_absolute_time();
	gpu_unmaps[u].pid = proc_selfpid();
	for (uint64_t off = 0; off < size; off += 0x1000ull) {
		uint64_t *t = be_l3_for(address + off, false);
		if (t != NULL) {
			t[((address + off) >> 12) & 0x1ffu] = 0;
			be_l3_mark(address + off);
		} else {
			/* relish108: nothing was ever mapped in these 2 MB: on to the next (an app's window is 4 GB) */
			off += 0x200000ull - ((address + off) & 0x1fffffull) - 0x1000ull;
		}
	}
	be_l3_clean();          /* 2026-11-27: the cleared entries reach memory before the TLB forgets the old ones */
	be_tlb_flush();
}

void
redwood_gpu_to_memory(void *start, uint64_t size)
{
	if (start != NULL && size != 0) {
		flush_dcache64((addr64_t)start, (unsigned)size, FALSE);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
be_ring_free(void)
{
	uint32_t r = grd((vm_offset_t)be_gpu, 0x806), w = be_wptr % RB_DWORDS;
	return (r + RB_DWORDS - w - 1) % RB_DWORDS;
}

static void
be_emit(uint32_t v)
{
	((volatile uint32_t *)(gpumem + GPUMEM_RB))[be_wptr % RB_DWORDS] = v;
	be_wptr++;
}

/* the last jobs: whose, and (relish124) where in the ring, so that a reset can queue them again. More than fit in the ring (13 dwords a job at least) */
#define SWEET_GPU_HIST  1024
static struct {
	uint32_t fence, pid, n, dwords;
	uint32_t ring_at, ring_n;       /* the first ring dword (counted as be_wptr) and how many, without the fence's five */
	uint64_t iova;
} sweet_gpu_hist[SWEET_GPU_HIST];

/* gpu_be_lock held; before the fence is emitted. ring_at: be_wptr before the job's first dword */
static void
sweet_gpu_hist_note(uint32_t fence, const uint64_t *iova, const uint32_t *dwords, unsigned n, uint32_t ring_at)
{
	unsigned i = fence % SWEET_GPU_HIST;
	sweet_gpu_hist[i].fence = fence;
	sweet_gpu_hist[i].pid = (uint32_t)proc_selfpid();
	sweet_gpu_hist[i].n = n;
	sweet_gpu_hist[i].dwords = n ? dwords[0] : 0;
	sweet_gpu_hist[i].iova = n ? iova[0] : 0;
	sweet_gpu_hist[i].ring_at = ring_at;
	sweet_gpu_hist[i].ring_n = be_wptr - ring_at;
}

static void
be_emit_fence(uint32_t fence)
{
	be_emit(pkt7(70, 4));
	be_emit(0x4u | 0x80000000u);                   /* CACHE_FLUSH_TS | IRQ */
	be_emit((uint32_t)GVA_FENCEMEM);
	be_emit((uint32_t)(GVA_FENCEMEM >> 32));
	be_emit(fence);
}

/* Match Linux a6xx_fenced_write() for CP_RB_WPTR. The GMU can drop this
 * register write while IFPC has the AHB path fenced; a CPU barrier alone
 * does not prove the CP saw the new ring tail. Register offsets are from
 * a6xx_gmu.xml: GMU_AHB_FENCE_STATUS=0x23b13 and _CLR=0x23b14, mapped here
 * as GMU_R(0x9313/0x9314) using the GMU-core window's 0x6a000 delta.
 */
#define GPU_AHB_FENCE_STATUS       GMU_R(0x9313u)
#define GPU_AHB_FENCE_STATUS_CLR   GMU_R(0x9314u)
#define GPU_AHB_FENCE_WRITEDROP0   (1u << 0)

static bool
be_publish_wptr(uint32_t wptr)
{
	vm_offset_t gmu = gpu_gmu_live;
	if (gmu != 0) {
		/* Clear the previous sticky drop indication before this particular write. */
		wr(gmu, GPU_AHB_FENCE_STATUS_CLR, 0x7u);
		__asm__ volatile("dsb sy" ::: "memory");
	}
	gwr((vm_offset_t)be_gpu, 0x807, wptr);
	__asm__ volatile("dsb sy" ::: "memory");
	if (gmu == 0) return true;
	for (unsigned attempt = 0; attempt < 2; attempt++) {
		for (unsigned poll = 0; poll < 100; poll++) {
			if ((rd(gmu, GPU_AHB_FENCE_STATUS) & GPU_AHB_FENCE_WRITEDROP0) == 0)
				return true;
			delay(10); /* Linux fence_status_check: 10 us before retrying the write */
			gwr((vm_offset_t)be_gpu, 0x807, wptr);
			__asm__ volatile("dsb sy" ::: "memory");
		}
		/* Linux retries the fenced register write for a second 1 ms window. */
		gwr((vm_offset_t)be_gpu, 0x807, wptr);
		__asm__ volatile("dsb sy" ::: "memory");
	}
	printf("SWEET GPU: fenced CP_RB_WPTR write failed wptr=%u AHB=%#x\n",
	    wptr, rd(gmu, GPU_AHB_FENCE_STATUS));
	return false;
}

uint32_t
redwood_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	if (!be_ready || count == 0) {
		return 0;
	}
	uint32_t need = 4u * count + 5u;
	lck_mtx_lock(gpu_be_lock);
	if (gpu_asleep && !gpu_wake_locked()) {
		lck_mtx_unlock(gpu_be_lock);
		return 0;
	}
	for (int spin = 0; be_ring_free() < need && spin < 20000; spin++) {
		delay(100);
	}
	if (be_ring_free() < need) {
		lck_mtx_unlock(gpu_be_lock);
		return 0;
	}
	const uint32_t ring_at = be_wptr;
	for (uint32_t i = 0; i < count; i++) {
		be_emit(pkt7(63, 3));
		be_emit((uint32_t)addresses[i]);
		be_emit((uint32_t)(addresses[i] >> 32));
		be_emit(words[i]);
	}
	if (++be_seqno == 0) {
		be_seqno = 1;
	}
	uint32_t fence = be_seqno;
	sweet_gpu_hist_note(fence, addresses, words, count, ring_at);
	be_emit_fence(fence);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	(void)be_publish_wptr(be_wptr % RB_DWORDS);
	lck_mtx_unlock(gpu_be_lock);
	gpu_fence_busy_submit(true);
	return fence;
}

bool
redwood_gpu_done(uint32_t fence)
{
	if (be_fence == NULL) {
		return true;
	}
	uint32_t done;
	if (be_fence_uncached != NULL) {
		done = *be_fence_uncached;
	} else {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
		done = *be_fence;
	}
	if ((int32_t)(done - be_seqno) >= 0) gpu_fence_busy_complete_if_idle(done);
	return (int32_t)(done - fence) >= 0;
}

/* Diagnostic snapshot for the scaler: cached view after explicit CIVAC vs
 * the device/uncached alias of the same fence word. */
void
sweet_gpu_fence_snapshot(uint32_t *cached, uint32_t *uncached)
{
	uint32_t c = 0, u = 0;
	if (be_fence != NULL) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
		c = *be_fence;
		u = be_fence_uncached != NULL ? *be_fence_uncached : c;
	}
	if (cached != NULL) *cached = c;
	if (uncached != NULL) *uncached = u;
}

uint32_t
redwood_gpu_last(void)
{
	return be_seqno;
}

/* 0175: the last fence the GPU has written (0 before the backend runs) */
uint32_t sweet_gpu_done_fence(void);
uint32_t
sweet_gpu_done_fence(void)
{
	if (be_fence == NULL) {
		return 0;
	}
	if (be_fence_uncached != NULL) return *be_fence_uncached;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
	return *be_fence;
}

/*
 * 0176: who queued each recent job (fence, pid, first IB and its size, IB count), and a report when the GPU
 * stops: the CP's position (ring and IB1/IB2 pointers, remaining dwords), RBBM/CP status and the SMMU fault
 * registers, with the jobs around the stuck one. A hang = the done fence has not moved for 2 s while later
 * jobs are queued. Reported once per stuck fence.
 */
extern int proc_selfpid(void);
extern void proc_name(int pid, char *buf, int size);

static uint32_t sweet_gpu_hang_seen_done, sweet_gpu_hang_reported, sweet_gpu_hang_reports;
static uint64_t sweet_gpu_hang_since;

/*
 * 0238: GPU hang recovery. A job whose shader never ends (Subway Surfers' daily wheel, 0179 report) kept the CP in
 * its IB forever: every later fence waited on it and the phone froze until reboot; killing the game did not help.
 * When a fence waiter (thread context, not the display path) sees the done fence stuck for sweetgpurecoverms
 * (default 3000, 0 = off) with jobs queued, the GPU core is reset and restarted, as msm's a6xx_recover /
 * a6xx_gmu_force_off do it short of the power collapse: halt the SQE, clear GBIF's pending transactions, assert
 * RBBM_SW_RESET_CMD >= 100 us, hw_init's registers again, SQE start + CP_ME_INIT, zap shader resume (SCM
 * BOOT_SET_REMOTE_STATE(0, 0), msm's path after the first load), CP_SET_SECURE_MODE(0). The ring restarts empty
 * at 0. The stuck job and every job queued behind it are dropped: the fence page gets the last queued fence, so
 * their waiters return (their pictures are whatever was drawn). If the restart fails, the backend stops taking
 * work (submits return 0: clients fail instead of the phone freezing) and the display falls back to the CPU.
 * relish124: only the stuck job is dropped, as msm does it; those behind it are queued again. Opening Maps on macOS reset the GPU twice, and
 * some fifty jobs of WindowServer's went with it: it took those pieces of its picture for drawn, and they stayed without the Dock. A program
 * whose job was stuck in the last 2 s as well loses its queued ones too (each would take another half second).
 * GMU, SMMU, page tables and GPU memory are not touched.
 */
static uint32_t sweet_gpu_recover_ms = 0xffffffffu;   /* not read yet */
static uint32_t sweet_gpu_recoveries;
static vm_offset_t sweet_gpu_recover_gmu;

static bool __attribute__((unused))
be_ring_run(vm_offset_t g, unsigned w, unsigned ms_max)
{
	for (unsigned ms = 0; ms < ms_max; ++ms) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
		if (*(volatile uint32_t *)(gpumem + GPUMEM_SHADOW) == w) {
			return true;
		}
		if (grd(g, 0x823) || grd(g, 0x821)) {
			return false;
		}
		delay(1000);
	}
	return false;
}

static bool
be_wait_reg(vm_offset_t g, uint32_t reg, uint32_t mask, unsigned us)
{
	for (unsigned t = 0; t < us; t += 10) {
		if ((grd(g, reg) & mask) == mask) {
			return true;
		}
		delay(10);
	}
	return false;
}

/*
 * iOS 27.2 (2026-11-14 log): a backboardd job hung; the reset itself went through (GBIF acks 1 1 1, RBBM_STATUS 1,
 * rptr 0) but CP_ME_INIT never ran: shadow still 0xdeadbeef, CP_INT 0x80 (a6xx CP_INT bit 7: illegal instruction).
 * be_ring_run gives up at the first nonzero CP_INT read, so a status left over from the reset also ends the try.
 * Now: the SQE image in gpumem is compared with /sweet-gpu sqe-firmware and restored if it differs, the CP state
 * after the reset is logged, the ring wait only looks at the shadow, and a failed try is repeated once with the GPU
 * taken out of secure mode by register (RBBM_SECVID_TRUST_CNTL = 0, msm's path when there is no zap shader).
 */
static unsigned
sweet_gpu_sqe_restore(void)
{
	DTEntry node;
	const void *prop;
	unsigned int size;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, "sqe-firmware", &prop, &size) != kSuccess ||
	    size < 8 || size - 4u > 0x10000u) {
		return 0;
	}
	const uint32_t *src = (const uint32_t *)prop + 1;
	uint32_t *img = (uint32_t *)(gpumem + GPUMEM_SQE);
	unsigned words = (size - 4u) / 4u, bad = 0;
	for (unsigned i = 0; i < words; ++i) {
		bad += img[i] != src[i];
	}
	if (bad != 0) {
		memcpy(img, src, size - 4u);
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SQE), size - 4u, FALSE);
	}
	return bad;
}

static bool
be_ring_run_shadow(unsigned w, unsigned ms_max)
{
	for (unsigned ms = 0; ms < ms_max; ++ms) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
		if (*(volatile uint32_t *)(gpumem + GPUMEM_SHADOW) == w) {
			return true;
		}
		delay(1000);
	}
	return false;
}

static uint32_t be_again[RB_DWORDS];
#define GPU_RESETS      8
static char gpu_reset_note[GPU_RESETS][256];

/* gpu_be_lock held; before the ring is written anew: the jobs behind the stuck one into be_again. Returns how many dwords */
static uint32_t
be_keep_queued(uint32_t done, uint32_t last, uint32_t *kept, uint32_t *dropped)
{
	static uint32_t bad_pid;
	static uint64_t bad_at;
	const unsigned b = (done + 1) % SWEET_GPU_HIST;
	const uint32_t pid = sweet_gpu_hist[b].fence == done + 1 ? sweet_gpu_hist[b].pid : 0;
	const uint64_t now = mach_absolute_time();
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(now - bad_at, &ns);
	const bool twice = pid != 0 && pid == bad_pid && ns < 2000000000ull;
	bad_pid = pid;
	bad_at = now;
	*kept = *dropped = 0;
	uint32_t at = 0;
	for (uint32_t f = done + 2; (int32_t)(last - f) >= 0; f++) {
		const unsigned i = f % SWEET_GPU_HIST;
		const uint32_t n = sweet_gpu_hist[i].ring_n;
		/* room: this job and its fence, and 5 dwords for each fence after it; the ring's start is taken by the CP's own (< 64) */
		const uint64_t rest = 5ull * (last - f + 1);
		if (sweet_gpu_hist[i].fence == f && !(twice && sweet_gpu_hist[i].pid == pid) && at + n + rest <= RB_DWORDS - 64u) {
			for (uint32_t k = 0; k < n; k++) {
				be_again[at++] = ((volatile uint32_t *)(gpumem + GPUMEM_RB))[(sweet_gpu_hist[i].ring_at + k) % RB_DWORDS];
			}
			(*kept)++;
		} else {
			(*dropped)++;
			if (at + rest > RB_DWORDS - 64u) {
				continue;       /* the last fence counts for all before it */
			}
		}
		be_again[at++] = pkt7(70, 4);
		be_again[at++] = 0x4u | 0x80000000u;    /* CACHE_FLUSH_TS | IRQ */
		be_again[at++] = (uint32_t)GVA_FENCEMEM;
		be_again[at++] = (uint32_t)(GVA_FENCEMEM >> 32);
		be_again[at++] = f;
	}
	return at;
}

/* for kern.sweet_gpu_stuck: whose job, what it could not reach, and who had taken that away */
static void
gpu_reset_noted(uint32_t n, uint32_t job, uint32_t fsr, uint64_t far, uint64_t ib1, uint32_t kept, uint32_t dropped)
{
	char owner[32] = "?", gone[96] = "";
	const unsigned b = job % SWEET_GPU_HIST;
	if (sweet_gpu_hist[b].fence == job) {
		proc_name((int)sweet_gpu_hist[b].pid, owner, sizeof(owner));
	}
	const uint64_t now = mach_absolute_time();
	uint64_t up = 0;
	absolutetime_to_nanoseconds(now, &up);
	far &= 0xffffffffffffull;
	if (fsr & 2u) {
		const uint32_t last = __atomic_load_n(&gpu_unmaps_n, __ATOMIC_RELAXED);
		strlcpy(gone, ", not unmapped lately", sizeof(gone));
		for (uint32_t k = 1; k <= GPU_UNMAPS && k <= last; k++) {
			const uint32_t u = (last - k) % GPU_UNMAPS;
			if (far >= gpu_unmaps[u].at && far - gpu_unmaps[u].at < gpu_unmaps[u].bytes) {
				char who[32] = "?";
				uint64_t ns = 0;
				proc_name(gpu_unmaps[u].pid, who, sizeof(who));
				absolutetime_to_nanoseconds(now - gpu_unmaps[u].when, &ns);
				snprintf(gone, sizeof(gone), ", unmapped %llu ms before by %s (%#llx+%#llx)", ns / 1000000ull, who, gpu_unmaps[u].at,
				    gpu_unmaps[u].bytes);
				break;
			}
		}
	}
	snprintf(gpu_reset_note[(n - 1) % GPU_RESETS], sizeof(gpu_reset_note[0]),
	    "reset #%u at %llu.%03llu s: job %u of %s, FSR %#x, address %#llx%s, IB1 %#llx; %u jobs behind it queued again, %u dropped\n",
	    n, up / 1000000000ull, up / 1000000ull % 1000ull, job, owner, fsr, far, gone, ib1, kept, dropped);
}

/* gpu_be_lock held */
static bool
sweet_gpu_recover_locked(uint32_t done, uint32_t last)
{
	vm_offset_t g = (vm_offset_t)be_gpu;
	if (sweet_gpu_recover_gmu == 0) {
		sweet_gpu_recover_gmu = ml_io_map(GMU_PA, GMU_SIZE);
	}
	if (g == 0 || sweet_gpu_recover_gmu == 0) {
		return false;
	}
	uint32_t n = ++sweet_gpu_recoveries;
	printf("SWEET GPU: RECOVER #%u: job %u stuck, queued up to %u: halting the CP and resetting the GPU core\n",
	    n, done + 1, last);
	const uint64_t ib1 = ((uint64_t)grd(g, 0x929) << 32) | grd(g, 0x928);
	uint32_t kept = 0, dropped = 0;
	const uint32_t again = be_keep_queued(done, last, &kept, &dropped);
	gpu_reset_noted(n, done + 1, be_smmu ? rd(be_smmu, SMMU_CB1 + 0x058) : 0, be_smmu ? rd64(be_smmu, SMMU_CB1 + 0x060) : 0, ib1, kept, dropped);
	gwr(g, 0x808, 3);                                 /* CP_SQE_CNTL: halt the SQE (msm a6xx_recover) */
	/* msm a6xx_bus_clear_pending_transactions(gx_off = true) */
	gwr(g, 0x0016, 1);                                /* RBBM_GBIF_HALT */
	bool h0 = be_wait_reg(g, 0x0017, 1u, 10000);      /* RBBM_GBIF_HALT_ACK */
	gwr(g, 0x3c45, 1u);                               /* GBIF_HALT: client requests */
	bool h1 = be_wait_reg(g, 0x3c46, 1u, 10000);      /* GBIF_HALT_ACK */
	gwr(g, 0x3c45, 2u);                               /* GBIF_HALT: AXI arbiter */
	bool h2 = be_wait_reg(g, 0x3c46, 2u, 10000);
	gwr(g, 0x3c45, 0);
	/* msm a6xx_gpu_sw_reset: asserted for at least 100 us */
	gwr(g, 0x0043, 1);                                /* RBBM_SW_RESET_CMD */
	(void)grd(g, 0x0043);
	delay(200);
	gwr(g, 0x0043, 0);
	(void)grd(g, 0x0043);
	delay(100);
	printf("SWEET GPU: RECOVER #%u: GBIF halt acks %d %d %d; after reset RBBM_STATUS %#x rptr %#x\n",
	    n, h0, h1, h2, grd(g, 0x210), grd(g, 0x806));
	/*
	 * The 27.2 hang was an SMMU translation fault on the CP's IB fetch (CB1 FSR 0x402, FAR = IB1 base): the fault
	 * stays latched in CB1's FSR. Record and clear it and drop the GPU context's TLB before the CP starts again.
	 */
	if (be_smmu) {
		uint32_t fsr = rd(be_smmu, SMMU_CB1 + 0x058);
		printf("SWEET GPU: RECOVER #%u: smmu CB1 FSR %#x FSYNR0 %#x FAR %#llx -> cleared, TLB flushed\n", n, fsr,
		    rd(be_smmu, SMMU_CB1 + 0x068), (unsigned long long)rd64(be_smmu, SMMU_CB1 + 0x060));
		wr(be_smmu, SMMU_CB1 + 0x058, fsr);
		wr(be_smmu, SMMU_CB1 + 0x618, 0);                 /* TLBIALL */
		wr(be_smmu, SMMU_CB1 + 0x7f0, 0);                 /* TLBSYNC */
		wait_bits(be_smmu, SMMU_CB1 + 0x7f4, 1u, false, 1000);
	}
	unsigned sqe_bad = sweet_gpu_sqe_restore();
	printf("SWEET GPU: RECOVER #%u: SQE image %s (%u words differed); CP_INT %#x HW_FAULT %#x SQE_STAT %#x\n", n,
	    sqe_bad ? "RESTORED" : "intact", sqe_bad, grd(g, 0x823), grd(g, 0x821), grd(g, 0x80f));
	bool ok = false;
	uint32_t *rb = (uint32_t *)(gpumem + GPUMEM_RB);
	unsigned w = 0;
	for (unsigned attempt = 0; attempt < 2 && !ok; ++attempt) {
	if (attempt == 1) {
		/* second try: reset again, then leave secure mode by register before the CP starts */
		gwr(g, 0x808, 3);
		gwr(g, 0x0043, 1);
		(void)grd(g, 0x0043);
		delay(200);
		gwr(g, 0x0043, 0);
		(void)grd(g, 0x0043);
		delay(100);
		gwr(g, 0xf400, 0);                        /* RBBM_SECVID_TRUST_CNTL */
		printf("SWEET GPU: RECOVER #%u: retry with secure mode off (RBBM_SECVID_TRUST_CNTL 0), CP_INT %#x\n", n,
		    grd(g, 0x823));
	}
	gpu_hw_regs(g, sweet_gpu_recover_gmu);

	/* the ring from 0: CP_ME_INIT + CP_WHERE_AM_I, as stage 8 */
	w = 0;
	rb[w++] = pkt7(72, 8);                            /* CP_ME_INIT */
	rb[w++] = 0x0000002f;
	rb[w++] = 0x00000003;
	rb[w++] = 0x20000000;
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = 0;
	rb[w++] = pkt7(98, 2);                            /* CP_WHERE_AM_I -> shadow */
	rb[w++] = (uint32_t)GVA_SHADOW;
	rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
	*(volatile uint32_t *)(gpumem + GPUMEM_SHADOW) = 0xdeadbeefu;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	gwr(g, 0x808, 1);                                 /* CP_SQE_CNTL: start */
	delay(1000);
	gwr(g, 0x807, w);
	ok = be_ring_run_shadow(w, 500);
	printf("SWEET GPU: RECOVER #%u: try %u: CP_ME_INIT %s (shadow %#x want %#x, CP_INT %#x HW_FAULT %#x rptr %#x)\n",
	    n, attempt + 1, ok ? "ran" : "FAILED", *(volatile uint32_t *)(gpumem + GPUMEM_SHADOW), w, grd(g, 0x823),
	    grd(g, 0x821), grd(g, 0x806));
	}
	if (ok) {
		uint64_t r = 0;
		uint64_t st = scm_call_svc(1u, 0x0au, 2u, 0, 0, 0, &r);   /* BOOT_SET_REMOTE_STATE(ZAP_RESUME, 0) */
		printf("SWEET GPU: RECOVER #%u: SCM zap resume status %#llx result %#llx\n", n,
		    (unsigned long long)st, (unsigned long long)r);
		rb[w++] = pkt7(102, 1);                   /* CP_SET_SECURE_MODE */
		rb[w++] = 0;
		rb[w++] = pkt7(98, 2);                    /* CP_WHERE_AM_I */
		rb[w++] = (uint32_t)GVA_SHADOW;
		rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
		flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
		__asm__ volatile ("dsb sy" ::: "memory");
		gwr(g, 0x807, w);
		ok = be_ring_run_shadow(w, 500);
		printf("SWEET GPU: RECOVER #%u: CP_SET_SECURE_MODE(0) %s\n", n, ok ? "ran" : "FAILED");
	}
	be_wptr = w;
	/* the stuck job counts as done (without a GPU: all of them) */
	*be_fence = ok ? done + 1 : last;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	if (!ok) {
		be_ready = false;
		printf("SWEET GPU: RECOVER #%u FAILED: GPU backend stopped (new GPU work is refused until reboot)\n", n);
		return false;
	}
	if (again != 0) {
		for (uint32_t i = 0; i < again; i++) {
			be_emit(be_again[i]);
		}
		flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
		__asm__ volatile ("dsb sy" ::: "memory");
		(void)be_publish_wptr(be_wptr % RB_DWORDS);
	}
	/* where they are in the ring now, should the next one be stuck too */
	uint32_t at = w;
	for (uint32_t f = done + 2; (int32_t)(last - f) >= 0; f++) {
		const unsigned i = f % SWEET_GPU_HIST;
		if (sweet_gpu_hist[i].fence != f) {
			continue;
		}
		/* its place is known by the fence that follows it */
		uint32_t e = at;
		while (e + 4 < w + again && !(be_again[e - w] == pkt7(70, 4) && be_again[e - w + 4] == f && be_again[e - w + 2] == (uint32_t)GVA_FENCEMEM)) {
			e++;
		}
		if (e + 4 < w + again) {
			sweet_gpu_hist[i].ring_at = at;
			sweet_gpu_hist[i].ring_n = e - at;
			at = e + 5;
		} else {
			sweet_gpu_hist[i].ring_n = 0;
		}
	}
	printf("SWEET GPU: RECOVER #%u done: GPU running again, job %u dropped, of those behind it %u queued again, %u dropped\n", n, done + 1, kept,
	    dropped);
	return true;
}
/*
 * 0177: stall threshold, boot-arg sweetgpuhangms (default 2000). A short one (e.g. 150) catches the stalls that,
 * with the ring refusing work, end as DeviceLost/flicker instead of a frozen UI. At most 12 reports a boot.
 */
static uint32_t sweet_gpu_hang_ms;

static void
sweet_gpu_hang_check(bool may_recover)
{
	if (be_fence == NULL || be_gpu == 0) {
		return;
	}
	uint32_t done = *be_fence, last = be_seqno;
	uint64_t now = mach_absolute_time();
	if (done != sweet_gpu_hang_seen_done || done == last) {
		sweet_gpu_hang_seen_done = done;
		sweet_gpu_hang_since = now;
		return;
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(now - sweet_gpu_hang_since, &ns);
	if (sweet_gpu_recover_ms == 0xffffffffu) {
		uint32_t rms = 3000;
		(void)PE_parse_boot_argn("sweetgpurecoverms", &rms, sizeof(rms));
		sweet_gpu_recover_ms = rms != 0 && rms < 500 ? 500 : rms;
	}
	/*
	 * 0238: stuck long enough: reset the GPU (once the 0179 report below has had its chance, at 2 s). An SMMU
	 * translation fault latched in CB1 (an IB or buffer that is not mapped) never resolves by itself: then 500 ms.
	 */
	uint64_t need_ms = sweet_gpu_recover_ms;
	if (need_ms > 500 && be_smmu && (rd(be_smmu, SMMU_CB1 + 0x058) & 2u)) {
		need_ms = 500;
	}
	if (may_recover && sweet_gpu_recover_ms != 0 && be_ready && ns >= need_ms * 1000000ull) {
		lck_mtx_lock(gpu_be_lock);
		flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
		if (be_ready && *be_fence == done && be_seqno != done) {
			gpu_gov_pause_for_recovery();
			(void)sweet_gpu_recover_locked(done, be_seqno);
			gpu_gov_resume_after_recovery();
		}
		lck_mtx_unlock(gpu_be_lock);
		sweet_gpu_hang_seen_done = *be_fence;
		sweet_gpu_hang_since = mach_absolute_time();
		return;
	}
	if (sweet_gpu_hang_ms == 0) {
		uint32_t ms = 2000;
		(void)PE_parse_boot_argn("sweetgpuhangms", &ms, sizeof(ms));
		sweet_gpu_hang_ms = ms < 20 ? 20 : ms;
	}
	/*
	 * 0179: the 12 reports went on short stalls while loading (threshold 150 ms), before the hang that mattered.
	 * A stall of 2 s or more is always reported (once per stuck job, at most 12 of those too), whatever the cap.
	 */
	static uint32_t long_reported, long_reports;
	bool is_long = ns >= 2000000000ull;
	if (is_long) {
		if (long_reported == done + 1 || long_reports >= 12) {
			return;
		}
		long_reported = done + 1;
		long_reports++;
	} else {
		if (ns < (uint64_t)sweet_gpu_hang_ms * 1000000ull || sweet_gpu_hang_reported == done + 1 ||
		    sweet_gpu_hang_reports >= 12) {
			return;
		}
		sweet_gpu_hang_reported = done + 1;
		sweet_gpu_hang_reports++;
	}
	vm_offset_t g = (vm_offset_t)be_gpu;
	printf("SWEET GPU: HANG%s: done %u, queued up to %u, stuck %llu ms\n", is_long ? " (long)" : "", done, last, ns / 1000000ull);
	printf("SWEET GPU: HANG: RBBM_STATUS %#x STATUS3 %#x CP rptr %#x wptr %#x HW_FAULT %#x INT %#x STATUS_1 %#x\n",
	    grd(g, 0x210), grd(g, 0x213), grd(g, 0x806), be_wptr % RB_DWORDS, grd(g, 0x821), grd(g, 0x823), grd(g, 0x825));
	printf("SWEET GPU: HANG: IB1 %#llx rem %#x  IB2 %#llx rem %#x\n",
	    ((uint64_t)grd(g, 0x929) << 32) | grd(g, 0x928), grd(g, 0x92a),
	    ((uint64_t)grd(g, 0x92c) << 32) | grd(g, 0x92b), grd(g, 0x92d));
	redwood_gpu_report("hang");
	for (uint32_t f = done > 3 ? done - 3 : 1; f <= done + 4 && f <= last; f++) {
		unsigned i = f % SWEET_GPU_HIST;
		char name[32] = "?";
		if (sweet_gpu_hist[i].fence == f) {
			if (sweet_gpu_hist[i].pid == 0) {
				strlcpy(name, "kernel (display blit)", sizeof(name));
			} else {
				proc_name((int)sweet_gpu_hist[i].pid, name, sizeof(name));
			}
		}
		printf("SWEET GPU: HANG: %s job %u: pid %u %s, %u IB(s), first %#llx (%u dwords)\n",
		    f == done + 1 ? ">>" : "  ", f, sweet_gpu_hist[i].pid, name, sweet_gpu_hist[i].n,
		    (unsigned long long)sweet_gpu_hist[i].iova, sweet_gpu_hist[i].dwords);
	}
}

void
redwood_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	*microseconds = 0;
	*submissions = be_seqno;
	bzero(by, 7 * sizeof(uint32_t));
}

void
redwood_gpu_report(const char *why)
{
	if (be_fence) {
		flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
	}
	if (gpu_asleep) {
		printf("SWEET GPU: report %s: asleep\n", why);
		return;
	}
	printf("SWEET GPU: report %s: fence seq %u done %u rptr %#x wptr %#x RBBM %#x CP_INT %#x CP_HW_FAULT %#x\n",
	    why, be_seqno, be_fence ? *be_fence : 0, grd((vm_offset_t)be_gpu, 0x806),
	    be_wptr % RB_DWORDS, grd((vm_offset_t)be_gpu, 0x210), grd((vm_offset_t)be_gpu, 0x823),
	    grd((vm_offset_t)be_gpu, 0x821));
	if (be_smmu) {
		printf("SWEET GPU: report %s: smmu CB1 FSR %#x FSYNR0 %#x FAR %#llx\n", why,
		    rd(be_smmu, SMMU_CB1 + 0x058), rd(be_smmu, SMMU_CB1 + 0x068),
		    (unsigned long long)rd64(be_smmu, SMMU_CB1 + 0x060));
	}
}

void
redwood_gpu_stop(void)
{
	if (be_ready && !gpu_asleep) {
		gwr((vm_offset_t)be_gpu, 0x808, 0);
	}
	be_ready = false;
}

/*
 * 0144: what the Turnip client (iokit/Kernel/arm/SweetAccelerator.cpp, the NativeAdreno ABI of
 * UniXNU's darwin backend, as ios-flame 0115 has it) needs from the GPU core, on top of the
 * functions above.
 *
 * GPU pool test: constrain Turnip to the dedicated upper 2 GiB aperture. This keeps the
 * write-combined CPU / non-cacheable GPU allocations out of XNU's cacheable physmap, and
 * measures whether the upper aperture alone is sufficient before any lower RAM is reclaimed.
 * First fit over 64 KB chunks.
 */
#define GPU_POOL_CHUNK    0x10000ull
/*
 * 0147: the GPU supports 36-bit output addresses (TCR2 PASIZE). For this staged RAM-split test,
 * do not allocate from the low 688 MiB; only the 2 GiB high aperture is available.
 */
/*
 * 2026-11-17 (mkadt --ram5g): XNU now has 0x1_00000000-0x2_40000000 (5 GiB), so the pool keeps only the top 1 GiB of
 * the high aperture and takes DDR XNU does not manage instead, ~2 GiB in all (2025 MiB):
 *   0x2_40000000-0x2_80000000  1024 MiB, first (first fit prefers it)
 *   0xc4000000-0xe0000000       448 MiB  (old low range; below it 0xc0000000-0xc4000000 stays unused)
 *   0xe1000000-0xf0000000       240 MiB  (old low range; 0xe0000000 + 16 MB is wland's radio pool)
 *   0xace00000-0xbbb00000       237 MiB  (low bank above mtp_mem, below the 0xbbb00000 DDR hole: no reservation)
 *   0xa0000000-0xa4c00000        76 MiB  (low bank between bootloader_log_mem and cdsp_sec_regions)
 * Untouched: 0xf0000000 (zap metadata), 0xfd800000.. (adspd's FastRPC heap, buffers, PCM), the cont-splash region.
 * Boot-arg sweetgpuhigh=0 takes the first (high) range away.
 */
/*
 * 2026-11-25 (hotdogg prep): the ranges come from ADT /sweet-gpu pool-ranges (u64 start, end pairs, written by
 * mkadt.py for boards other than guacamole); without that property the guacamole table below is used, so a
 * guacamole ADT behaves exactly as before. Ranges must be 64 KB aligned; the first one is the "high" range that
 * sweetgpuhigh=0 takes away. A bad property is ignored (the defaults are used) and logged.
 */
struct gpu_pool_range { uint64_t start, end; };
static const struct gpu_pool_range gpu_pool_default[] = {
	{ 0x240000000ull, 0x280000000ull },
	{ 0xc4000000ull, 0xe0000000ull },
	{ 0xe1000000ull, 0xf0000000ull },
	{ 0xace00000ull, 0xbbb00000ull },
	{ 0xa0000000ull, 0xa4c00000ull },
};
#define GPU_POOL_MAX_RANGES 8
#define GPU_POOL_MAX_BYTES  0x100000000ull      /* 4 GiB: 64 KB of chunk map */
#define GPU_POOL_MAX_CHUNKS (GPU_POOL_MAX_BYTES / GPU_POOL_CHUNK)
static struct gpu_pool_range gpu_pool_ranges[GPU_POOL_MAX_RANGES];
static unsigned gpu_pool_nranges;
static uint64_t gpu_pool_nchunks;               /* 0 until gpu_pool_setup */
static uint8_t gpu_pool_used[GPU_POOL_MAX_CHUNKS];
static uint64_t gpu_pool_free_bytes;
static bool gpu_pool_ready;

static uint64_t
gpu_pool_pa(uint64_t chunk)
{
	for (unsigned r = 0; r < gpu_pool_nranges; r++) {
		uint64_t n = (gpu_pool_ranges[r].end - gpu_pool_ranges[r].start) / GPU_POOL_CHUNK;
		if (chunk < n) {
			return gpu_pool_ranges[r].start + chunk * GPU_POOL_CHUNK;
		}
		chunk -= n;
	}
	return 0;
}

/* 2026-12-11: ADT /sweet-gpu unified-memory (u32, written by mkadt --gpuum): the default for sweetgpuum, -1 if absent */
int sweet_gpu_um_adt(void);
int
sweet_gpu_um_adt(void)
{
	DTEntry node;
	void const *prop;
	unsigned int size;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, "unified-memory", &prop, &size) != kSuccess || size != 4) {
		return -1;
	}
	return (int)*(const uint32_t *)prop;
}

/* ADT /sweet-gpu pool-ranges into gpu_pool_ranges; false (nothing changed) if absent or unusable */
static bool
gpu_pool_from_adt(void)
{
	DTEntry node;
	void const *prop;
	unsigned int size;
	if (SecureDTLookupEntry(NULL, "/sweet-gpu", &node) != kSuccess ||
	    SecureDTGetProperty(node, "pool-ranges", &prop, &size) != kSuccess) {
		return false;
	}
	unsigned n = size / 16;
	if (size == 0 || size % 16 || n > GPU_POOL_MAX_RANGES) {
		printf("SWEET GPU: /sweet-gpu pool-ranges has %u bytes: ignored\n", size);
		return false;
	}
	struct gpu_pool_range r[GPU_POOL_MAX_RANGES];
	uint64_t total = 0;
	for (unsigned i = 0; i < n; i++) {
		memcpy(&r[i].start, (const uint8_t *)prop + 16 * i, 8);
		memcpy(&r[i].end, (const uint8_t *)prop + 16 * i + 8, 8);
		if (r[i].end <= r[i].start || (r[i].start | r[i].end) % GPU_POOL_CHUNK ||
		    r[i].end - r[i].start > GPU_POOL_MAX_BYTES - total) {
			printf("SWEET GPU: /sweet-gpu pool-ranges entry %u %#llx-%#llx unusable: ignored\n", i,
			    (unsigned long long)r[i].start, (unsigned long long)r[i].end);
			return false;
		}
		total += r[i].end - r[i].start;
	}
	memcpy(gpu_pool_ranges, r, n * sizeof(r[0]));
	gpu_pool_nranges = n;
	return true;
}

/* With gpu_be_lock held: once, sweetgpuhigh=0 takes the last range away */
static void
gpu_pool_setup(void)
{
	if (gpu_pool_ready) {
		return;
	}
	gpu_pool_ready = true;
	bool adt = gpu_pool_from_adt();
	if (!adt) {
		memcpy(gpu_pool_ranges, gpu_pool_default, sizeof(gpu_pool_default));
		gpu_pool_nranges = sizeof(gpu_pool_default) / sizeof(gpu_pool_default[0]);
	}
	gpu_pool_nchunks = 0;
	for (unsigned r = 0; r < gpu_pool_nranges; r++) {
		gpu_pool_nchunks += (gpu_pool_ranges[r].end - gpu_pool_ranges[r].start) / GPU_POOL_CHUNK;
	}
	gpu_pool_free_bytes = gpu_pool_nchunks * GPU_POOL_CHUNK;
	uint32_t high = 1;
	(void)PE_parse_boot_argn("sweetgpuhigh", &high, sizeof(high));
	uint64_t n = (gpu_pool_ranges[0].end - gpu_pool_ranges[0].start) / GPU_POOL_CHUNK;
	if (!high) {
		memset(&gpu_pool_used[0], 1, n);
		gpu_pool_free_bytes -= n * GPU_POOL_CHUNK;
	}
	printf("SWEET GPU: pool %llu MB in %u ranges from %s%s\n", gpu_pool_free_bytes >> 20, gpu_pool_nranges,
	    adt ? "the ADT" : "the guacamole table", high ? "" : " (sweetgpuhigh=0: first range off)");
}

int
sweet_gpu_pool_alloc(uint64_t bytes, uint64_t *pa)
{
	uint64_t need = (bytes + GPU_POOL_CHUNK - 1) / GPU_POOL_CHUNK, first = 0, run = 0;
	if (need == 0) {
		return EINVAL;
	}
	lck_mtx_lock(gpu_be_lock);
	gpu_pool_setup();
	for (uint64_t c = 0; c < gpu_pool_nchunks; c++) {
		/* a buffer must not straddle two ranges */
		if (gpu_pool_used[c] || (run != 0 && gpu_pool_pa(c) != gpu_pool_pa(c - 1) + GPU_POOL_CHUNK)) {
			run = 0;
			if (gpu_pool_used[c]) {
				continue;
			}
		}
		if (run++ == 0) {
			first = c;
		}
		if (run == need) {
			memset(&gpu_pool_used[first], 1, need);
			gpu_pool_free_bytes -= need * GPU_POOL_CHUNK;
			lck_mtx_unlock(gpu_be_lock);
			*pa = gpu_pool_pa(first);
			return 0;
		}
	}
	lck_mtx_unlock(gpu_be_lock);
	return ENOMEM;
}

/*
 * 2026-12-21: a run of the pool below limit, aligned to align (a power of two >= the chunk): for devices with 32-bit
 * addresses (bsd/dev/sweet_venus.c: the video firmware's queue block, IOVA = PA through its SMMU bank).
 */
int sweet_gpu_pool_alloc_below(uint64_t bytes, uint64_t align, uint64_t limit, uint64_t *pa);
int
sweet_gpu_pool_alloc_below(uint64_t bytes, uint64_t align, uint64_t limit, uint64_t *pa)
{
	uint64_t need = (bytes + GPU_POOL_CHUNK - 1) / GPU_POOL_CHUNK;
	if (need == 0 || align < GPU_POOL_CHUNK || (align & (align - 1))) {
		return EINVAL;
	}
	lck_mtx_lock(gpu_be_lock);
	gpu_pool_setup();
	for (uint64_t c = 0; c + need <= gpu_pool_nchunks; c++) {
		uint64_t start = gpu_pool_pa(c);
		if ((start & (align - 1)) || start + need * GPU_POOL_CHUNK > limit) {
			continue;
		}
		bool ok = true;
		for (uint64_t k = 0; k < need && ok; k++) {
			ok = !gpu_pool_used[c + k] && gpu_pool_pa(c + k) == start + k * GPU_POOL_CHUNK;
		}
		if (ok) {
			memset(&gpu_pool_used[c], 1, need);
			gpu_pool_free_bytes -= need * GPU_POOL_CHUNK;
			lck_mtx_unlock(gpu_be_lock);
			*pa = start;
			return 0;
		}
	}
	lck_mtx_unlock(gpu_be_lock);
	return ENOMEM;
}

void
sweet_gpu_pool_free(uint64_t pa, uint64_t bytes)
{
	uint64_t n = (bytes + GPU_POOL_CHUNK - 1) / GPU_POOL_CHUNK;
	lck_mtx_lock(gpu_be_lock);
	for (uint64_t c = 0; c < gpu_pool_nchunks && n; c++) {
		if (gpu_pool_pa(c) == pa) {
			for (; n && c < gpu_pool_nchunks; n--, c++) {
				gpu_pool_used[c] = 0;
				gpu_pool_free_bytes += GPU_POOL_CHUNK;
			}
			break;
		}
	}
	lck_mtx_unlock(gpu_be_lock);
}

uint64_t
sweet_gpu_pool_avail(void)
{
	lck_mtx_lock(gpu_be_lock);
	gpu_pool_setup();
	lck_mtx_unlock(gpu_be_lock);
	return gpu_pool_free_bytes;
}

/* 2026-12-11: kern.sweet_gpu_pool: the pool's size, free and largest free run (MB), and its ranges */
static int
sysctl_sweet_gpu_pool SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[512];
	int n;
	uint64_t run = 0, best = 0;
	lck_mtx_lock(gpu_be_lock);
	gpu_pool_setup();
	for (uint64_t c = 0; c < gpu_pool_nchunks; c++) {
		run = gpu_pool_used[c] || (run && gpu_pool_pa(c) != gpu_pool_pa(c - 1) + GPU_POOL_CHUNK) ? !gpu_pool_used[c] : run + 1;
		best = run > best ? run : best;
	}
	n = snprintf(s, sizeof(s), "pool %llu MB, free %llu MB, largest free run %llu MB, %u ranges:",
	    (gpu_pool_nchunks * GPU_POOL_CHUNK) >> 20, gpu_pool_free_bytes >> 20, (best * GPU_POOL_CHUNK) >> 20, gpu_pool_nranges);
	for (unsigned r = 0; r < gpu_pool_nranges && n > 0 && (size_t)n < sizeof(s) - 48; r++) {
		n += snprintf(s + n, sizeof(s) - (size_t)n, " %#llx-%#llx", gpu_pool_ranges[r].start, gpu_pool_ranges[r].end);
	}
	lck_mtx_unlock(gpu_be_lock);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_pool, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_gpu_pool, "A", "GPU memory pool: size, free, largest free run, ranges");

/*
 * A client's GPU VA window (the client picks addresses inside it): 256 MB slots in
 * [GVA_WIN_START, GVA_USER_END), apart from RedwoodGPU's allocator (its own lock) below.
 */
#define GVA_WIN_SLOT      0x10000000ull
#define GVA_WIN_SLOTS     ((GVA_USER_END - GVA_WIN_START) / GVA_WIN_SLOT)
static uint8_t gva_win_used[GVA_WIN_SLOTS];

int
sweet_gpu_window_alloc(uint64_t bytes, uint64_t *base)
{
	uint64_t need = (bytes + GVA_WIN_SLOT - 1) / GVA_WIN_SLOT;
	lck_mtx_lock(gpu_be_lock);
	for (uint64_t i = 0; need && i + need <= GVA_WIN_SLOTS; i++) {
		uint64_t k = 0;
		while (k < need && !gva_win_used[i + k]) {
			k++;
		}
		if (k == need) {
			memset(&gva_win_used[i], 1, need);
			lck_mtx_unlock(gpu_be_lock);
			*base = GVA_WIN_START + i * GVA_WIN_SLOT;
			return 0;
		}
	}
	lck_mtx_unlock(gpu_be_lock);
	return ENOMEM;
}

void
sweet_gpu_window_free(uint64_t base, uint64_t bytes)
{
	lck_mtx_lock(gpu_be_lock);
	redwood_gpu_unmap(base, bytes);
	for (uint64_t i = (base - GVA_WIN_START) / GVA_WIN_SLOT, n = (bytes + GVA_WIN_SLOT - 1) / GVA_WIN_SLOT;
	    n && i < GVA_WIN_SLOTS; i++, n--) {
		gva_win_used[i] = 0;
	}
	lck_mtx_unlock(gpu_be_lock);
}

/* 4K pages at a given GPU address (non-cacheable for the GPU, read-write) */
int
sweet_gpu_map_at(uint64_t iova, const uint64_t *pages, uint32_t npages)
{
	lck_mtx_lock(gpu_be_lock);
	for (uint32_t i = 0; i < npages; i++) {
		if (!redwood_gpu_map(iova + 4096ull * i, pages[i], false)) {
			lck_mtx_unlock(gpu_be_lock);
			return ENOMEM;
		}
	}
	redwood_gpu_mapped();
	lck_mtx_unlock(gpu_be_lock);
	return 0;
}

void
sweet_gpu_unmap_at(uint64_t iova, uint64_t bytes)
{
	lck_mtx_lock(gpu_be_lock);
	redwood_gpu_unmap(iova, bytes);
	lck_mtx_unlock(gpu_be_lock);
}

uint32_t sweet_gpu_submit_scaler(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy);

/*
 * Up to 128 IBs as one job (16 before ABI 2), wrapped like msm's a6xx_submit: the CCU (colour and depth) invalidated
 * first, the fence written by CACHE_FLUSH_TS (redwood_gpu_submit's tail). 0 = not queued (*busy:
 * the ring is full, try again).
 */
static uint32_t
sweet_gpu_submit_v2_common(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy, bool trace_wptr)
{
	*busy = false;
	if (!be_ready || n == 0 || n > 128) {          /* ABI 2: up to 128 IBs (4 dwords each in an 8192-dword ring) */
		return 0;
	}
	uint32_t need = 4u * n + 5u + 4u;
	lck_mtx_lock(gpu_be_lock);
	if (gpu_asleep && !gpu_wake_locked()) {
		lck_mtx_unlock(gpu_be_lock);
		return 0;
	}
	if (be_ring_free() < need) {
		lck_mtx_unlock(gpu_be_lock);
		*busy = true;
		return 0;
	}
	const uint32_t ring_at = be_wptr;
	be_emit(pkt7(70, 1));
	be_emit(24u);                                   /* PC_CCU_INVALIDATE_DEPTH */
	be_emit(pkt7(70, 1));
	be_emit(25u);                                   /* PC_CCU_INVALIDATE_COLOR */
	for (unsigned i = 0; i < n; i++) {
		be_emit(pkt7(63, 3));                   /* CP_INDIRECT_BUFFER */
		be_emit((uint32_t)iova[i]);
		be_emit((uint32_t)(iova[i] >> 32));
		be_emit(dwords[i]);
	}
	if (++be_seqno == 0) {
		be_seqno = 1;
	}
	uint32_t fence = be_seqno;
	sweet_gpu_hist_note(fence, iova, dwords, n, ring_at);  /* 0176 */
	be_emit_fence(fence);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	uint32_t publish_wptr = be_wptr % RB_DWORDS;
	uint32_t before_rptr = trace_wptr ? grd((vm_offset_t)be_gpu, 0x806) : 0;
	uint32_t before_wptr = trace_wptr ? grd((vm_offset_t)be_gpu, 0x807) : 0;
	bool published = be_publish_wptr(publish_wptr);
	lck_mtx_unlock(gpu_be_lock);
	gpu_fence_busy_submit(false);                   /* relish115. No 300 ms at the top clock for work after a pause: touches ask for that */
	if (trace_wptr) {
		IOSleep(1);
		uint32_t after_rptr = grd((vm_offset_t)be_gpu, 0x806);
		uint32_t after_wptr = grd((vm_offset_t)be_gpu, 0x807);
		printf("SWEET GPU: scaler WPTR publish rptr/wptr=%u/%u -> %u/%u target=%u fenced=%u\n",
		    before_rptr, before_wptr, after_rptr, after_wptr, publish_wptr, published ? 1u : 0u);
	}
	return fence;
}

uint32_t
sweet_gpu_submit_v2(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy)
{
	return sweet_gpu_submit_v2_common(iova, dwords, n, busy, false);
}

uint32_t
sweet_gpu_submit_scaler(const uint64_t *iova, const uint32_t *dwords, unsigned n, bool *busy)
{
	return sweet_gpu_submit_v2_common(iova, dwords, n, busy, false);   /* relish71: no write-pointer trace (1 ms and a log line a copy) */
}

extern int get_preemption_level(void);   /* osfmk/arm/cpu_data.h */

/*
 * 2026-11-27 (Claude): fence waits woken by the GPU's own interrupt. Every submit already ends with
 * CP_EVENT_WRITE(CACHE_FLUSH_TS | IRQ); with RBBM_INT_0_MASK bit 20 set the Adreno raises SPI 300 (INTID 332,
 * pexpert/arm/pe_fiq.c sweet_gic_enable_spi) when the fence word lands, and sweet_gpu_irq (from sleh_irq) clears
 * it and wakes every waiter, which look at their fence again. A waiter sleeps until that wakeup, at most
 * GPU_IRQ_FALLBACK_US (in case one is lost or the mask was reset), and only once an interrupt has really been
 * seen; until then the 64 short sleeps below. kern.sweet_gpu_irq: 0 = never wait on the interrupt; reads back
 * how many came.
 */
#define GPU_INT_CACHE_FLUSH_TS  (1u << 20)
#define GPU_IRQ_FALLBACK_US     2000
static int gpu_irq_use = 1;
/* the longest a waiter sleeps between looks when no interrupt comes (us); sysctl kern.sweet_gpu_irq_nap_us */
static int gpu_irq_nap_us = GPU_IRQ_FALLBACK_US;
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_irq_nap_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gpu_irq_nap_us, 0,
    "GPU fence wait: longest sleep between looks without an interrupt, us");
static uint64_t gpu_irq_count, gpu_irq_wakes, gpu_irq_fallbacks, gpu_irq_deadline_ends;
static bool gpu_irq_enabled;
static int gpu_fence_event;
static uint32_t gpu_done_now(void);

void sweet_gpu_irq(void);
void
sweet_gpu_irq(void)
{
	if (!be_ready || be_gpu == 0 || gpu_asleep) {
		return;
	}
	uint32_t status = grd((vm_offset_t)be_gpu, 0x201);              /* RBBM_INT_0_STATUS */
	gwr((vm_offset_t)be_gpu, 0x0037, status);                       /* RBBM_INT_CLEAR_CMD */
	gpu_irq_count++;
	gpu_fence_busy_complete_if_idle(gpu_done_now());        /* relish115: the end of a stretch when it ends, not when somebody asks */
	thread_wakeup((event_t)&gpu_fence_event);
}

static int
sysctl_sweet_gpu_irq SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[200];
	int error;
	if (req->newptr != USER_ADDR_NULL) {
		/* sysctl(8) sends a string property's new value as text: "0" / "1" */
		char in[8] = "";
		size_t n = req->newlen < sizeof(in) - 1 ? req->newlen : sizeof(in) - 1;
		error = SYSCTL_IN(req, in, n);
		if (error) {
			return error;
		}
		gpu_irq_use = in[0] != '0';
		return 0;
	}
	snprintf(s, sizeof(s), "use %d, enabled %d, interrupts %llu, waits woken %llu, 2 ms fallback timeouts %llu, "
	    "caller deadline reached %llu\n", gpu_irq_use, gpu_irq_enabled, gpu_irq_count, gpu_irq_wakes,
	    gpu_irq_fallbacks, gpu_irq_deadline_ends);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_irq, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_gpu_irq, "A", "GPU fence interrupt: write 0 to stop waiting on it");

extern int sweet_gic_enable_spi(uint32_t intid);        /* pexpert/arm/pe_fiq.c */

/*
 * ===== relish84: the GPU's sleep (2026-12-27) =====
 *
 * Until now GX stayed powered at 257 MHz for good (stage 6 leaves its OOB set). Down as Linux v6.6 a6xx_gmu_shutdown for a GMU that is
 * not legacy: idle, the bus halted, OOB cleared, HFI PREPARE_SLUMBER (33), the GMU then takes GX down, and RPMh drops the GPU's rails
 * (a6xx_rpmh_stop). CX and the SMMU stay. Up as at boot: the GMU held in reset, its firmware loaded again (relish86: as OnePlus's
 * driver does out of every slumber; relish84 started it over what the last run had left in its memory: the first try failed), stage 5, 6, then the GPU's registers and the CP as after a reset (sweet_gpu_recover_locked).
 * kern.sweet_gpu_sleep: 2 = down and up five times at once, a job run after each (a test, display on or off; then as before); 1 (the default) = with the display off (SweetFramebuffer.cpp asks every 5 s; work wakes it by itself). Text: how it went.
 */
static int gpu_may_sleep = 1;           /* 2026-12-27: relish88 slept and woke 5 of 5 times in 11 ms, and at a real lock and wake */
static uint32_t gpu_sleeps, gpu_wakes, gpu_sleep_fails;
static uint64_t gpu_sleep_since, gpu_sleep_total, gpu_wake_us, gpu_wake_us_max;
static uint32_t gpu_sleep_gx;
static char gpu_sleep_note[1100];         /* what went wrong, for kern.sweet_gpu_sleep_stats: dmesg forgets too soon */
static const char *gpu_wake_at = "";
static vm_offset_t gpu_sleep_cc;
extern int sweet_display_off;
static uint32_t gpu_done_now(void);

static void
gpu_sleep_say(const char *f, ...)
{
	va_list a;
	const size_t n = strlen(gpu_sleep_note);
	va_start(a, f);
	vsnprintf(gpu_sleep_note + n, sizeof(gpu_sleep_note) - n, f, a);
	va_end(a);
}

/*
 * relish87: the GPU's own rail (gfx.lvl) held by us too, at its lowest running level (LOW_SVS, what the GMU asks for at 257 MHz). On
 * relish86 GX's switch stopped at its first step (GDSCR 0x8222000) on the way up, as it does without a supply; at boot the rail has never
 * been off yet when the GMU turns GX on.
 */
static bool gpu_rail_held, gpu_rail_needed;

static int
gpu_rail(bool on)
{
	uint16_t lvl[16];
	unsigned n = 0;
	uint32_t vote = 0;
	const uint32_t offset = 0;
	if (on == gpu_rail_held) {
		return 0;
	}
	int e = sweet_cmd_db_aux("gfx.lvl", lvl, 16, &n);
	if (e != 0) {
		return e;
	}
	while (on && vote + 1 < n && lvl[vote] < 64) {
		vote++;
	}
	e = sweet_rpmh_write("gfx.lvl", 1, &offset, &vote);
	if (e == 0) {
		gpu_rail_held = on;
	}
	return e;
}

/* the GMU's answer to OOB GPU_SET, and GX on; with the rail held if it does not come by itself. What helped is in the note. */
static bool
gpu_gx_up(vm_offset_t gmu, vm_offset_t cc)
{
	const uint32_t ack = 1u << 31;
	if (gpu_rail_needed) {
		(void)gpu_rail(true);
	}
	wr(gmu, GMU_R(0x5194), 1u << 30);                 /* OOB GPU_SET */
	if (wait_bits(gmu, GMU_R(0x5192), ack, true, 5000)) {
		return (rd(cc, 0x100c) & GDSC_PWR_ON) != 0;
	}
	gpu_sleep_say("; no GX (GDSCR %#x, misc %#x, reset %#x, rpmh state %#x, sptprac %#x, rsc %#x)", rd(cc, 0x100c), rd(cc, 0x1508),
	    rd(cc, 0x1008), rd(gmu, GMU_R(0x50ec)), rd(gmu, GMU_R(0x50d0)), rd(gmu, RSCC_R(0x004)));
	const int e = gpu_rail(true);
	if (wait_bits(gmu, GMU_R(0x5192), ack, true, 10000)) {
		gpu_rail_needed = true;
		gpu_sleep_say("; came with the rail held (%d)", e);
		return (rd(cc, 0x100c) & GDSC_PWR_ON) != 0;
	}
	gpu_sleep_say("; rail held (%d), GDSCR %#x", e, rd(cc, 0x100c));
	/* the GMU's own log: its write pointer, and the last words */
	flush_dcache64((addr64_t)(gmem + GMEM_LOG), 0x4000u, FALSE);
	const uint32_t *l = (const uint32_t *)(gmem + GMEM_LOG);
	unsigned last = 0x1000;
	while (last > 0 && l[last - 1] == 0) {
		last--;
	}
	gpu_sleep_say("; its log (%#x):", rd(gmu, GMU_R(0x5101)));
	for (unsigned i = last > 12 ? last - 12 : 0; i < last; i++) {
		gpu_sleep_say(" %x", l[i]);
	}
	return false;
}

/* GX off by us, the GMU in reset (a6xx_gmu_suspend: the regulator off, its clamp on): a second try starts from here */
static void
gpu_gx_down(vm_offset_t gmu, vm_offset_t cc)
{
	wr(gmu, GMU_SYSRESET, 1);
	if (cc != 0 && (rd(cc, 0x100c) & 1u) == 0) {
		wr(cc, 0x100c, rd(cc, 0x100c) | 1u);
		(void)wait_bits(cc, 0x100c, GDSC_PWR_ON, false, 2000);
		wr(cc, 0x1508, rd(cc, 0x1508) | 1u);
	}
}

/*
 * relish88: the whole firmware again, as OnePlus's load_gmu_fw does out of every slumber, not only its two tightly coupled memories: the
 * block at 0x57000 is the starting values of its variables, in ordinary memory. With what the last run had left there (relish84-87) it
 * took GX for something it was not and never answered. What it keeps besides (its zeroed variables) is as at boot too.
 */
static void
gpu_fw_reload(vm_offset_t gmu)
{
	bzero((void *)(gmem + GMEM_DCACHE), CACHE_SIZE);
	for (unsigned o = 0; o + 16u <= gmu_fw_size; ) {
		const uint32_t *b = (const uint32_t *)((uintptr_t)gmu_fw + o);
		const uint32_t a = b[0], len = b[1];
		if (a >= GVA_DCACHE && a + len <= GVA_DCACHE + CACHE_SIZE) {
			memcpy((void *)(gmem + GMEM_DCACHE + (a - GVA_DCACHE)), &b[4], len);
		}
		o += 16u + len;
	}
	bzero((void *)(gmem + GMEM_LOG), 0x4000u);
	flush_dcache64((addr64_t)(gmem + GMEM_DCACHE), CACHE_SIZE, FALSE);
	flush_dcache64((addr64_t)(gmem + GMEM_LOG), 0x4000u, FALSE);
	for (unsigned i = 0; i < 0x1000u; i++) {
		wr(gmu, GMU_R(0x1c00 + i), 0);            /* CM3_DTCM */
	}
	gpu_fw_tcm_load(gmu);
}

/* gpu_be_lock held */
static bool
gpu_wake_once(void)
{
	const vm_offset_t gmu = gpu_gmu_live, g = (vm_offset_t)be_gpu;
	bool ok = false;
	gpu_rewake = true;
	gpu_wake_at = "rpmh";
	wr(gmu, GMU_SYSRESET, 1);
	gpu_hfi_table_init();
	wr(gmu, GMU_R(0x51cc), 1);                        /* GENERAL_7: register retention */
	if (!gpu_rpmh_start(gmu)) {
		goto out;
	}
	gpu_wake_at = "GMU start";
	gpu_fw_reload(gmu);
	const bool legacy = rd(gmu, GMU_R(0x1c00 + 0xff8)) <= 0x20010004u;
	wr(gmu, GMU_FW_INIT, 0);
	wr(gmu, GMU_R(0x5001), 0x02);                     /* CM3_BOOT_CONFIG */
	wr(gmu, GMU_R(0x5185), GVA_HFI);
	wr(gmu, GMU_R(0x5184), 1);
	wr(gmu, GMU_R(0x9311), (1u << 31) | (0xau << 18) | 0xa0u);
	wr(gmu, GMU_R(0x502d), 0x4052);
	wr(gmu, GMU_R(0x5182), (A640_CHIPID & 0xffff0000u) | ((A640_CHIPID << 4) & 0xf000u) | ((A640_CHIPID << 8) & 0x0f00u));
	wr(gmu, GMU_R(0x5100), GVA_LOG | (0x4000u / 0x1000u - 1u));
	wr(gmu, GMU_R(0x4c0f), 1);
	wr(gmu, GMU_R(0x4c00), 1);
	wr(gmu, GMU_R(0x4c01), 1);
	wr(gmu, GMU_R(0x50c0), 0x9c40400);
	wr(gmu, GMU_R(0x50e8), rd(gmu, GMU_R(0x50e8)) | 0xf11u);
	wr(gmu, GMU_SYSRESET, 1);
	wr(gmu, GMU_R(0x5101), 0);
	wr(gmu, GMU_SYSRESET, 0);
	const uint32_t want = legacy ? 0xbabefaceu : 0x100u, mask = legacy ? 0xffffffffu : 0x1ffu;
	unsigned us = 0;
	while (us < 200000u && (rd(gmu, GMU_FW_INIT) & mask) != want) {
		delay(10);
		us += 10u;
	}
	if (us >= 200000u) {
		printf("SWEET GPU: wake: the GMU did not start (%#x)\n", rd(gmu, GMU_FW_INIT));
		goto out;
	}
	gpu_wake_at = "hfi tables";
	if (!gpu_stage5()) {
		goto out;
	}
	gpu_wake_at = "clock vote";
	(void)gpu_gmu_busy_counter_setup(gmu);
	wr(gmu, GMU_R(0x9310), 0);                        /* AO_AHB_FENCE_CTRL: allow */
	const unsigned level = gpu_gov_boot_fixed ? gpu_gov_fixed_level : gpu_top_level;
	uint32_t vote[4] = {0, 1, level, 0};
	if (hfi_send(gmu, 30, vote, 4, NULL)) {
		goto out;
	}
	gpu_wake_at = "GX";
	const bool gx = gpu_sleep_cc != 0 && gpu_gx_up(gmu, gpu_sleep_cc);
	wr(gmu, GMU_R(0x5191), 1u << 31);
	if (!gx) {
		goto out;
	}
	gpu_gov_level = level;
	gpu_wake_at = "CP start";
	be_tlb_flush();
	gpu_hw_regs(g, gmu);
	uint32_t *rb = (uint32_t *)(gpumem + GPUMEM_RB);
	unsigned w = 0;
	static const uint32_t me_init[8] = {0x2f, 3, 0x20000000, 0, 0, 0, 0, 0};
	rb[w++] = pkt7(72, 8);                            /* CP_ME_INIT */
	for (unsigned i = 0; i < 8; i++) {
		rb[w++] = me_init[i];
	}
	rb[w++] = pkt7(98, 2);                            /* CP_WHERE_AM_I -> shadow */
	rb[w++] = (uint32_t)GVA_SHADOW;
	rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
	*(volatile uint32_t *)(gpumem + GPUMEM_SHADOW) = 0xdeadbeefu;
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_SHADOW), 0x1000u, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	gwr(g, 0x808, 1);                                 /* CP_SQE_CNTL: start */
	delay(100);
	gwr(g, 0x807, w);
	if (!be_ring_run_shadow(w, 200)) {
		printf("SWEET GPU: wake: CP_ME_INIT did not run (CP_INT %#x HW_FAULT %#x)\n", grd(g, 0x823), grd(g, 0x821));
		goto out;
	}
	gpu_wake_at = "secure mode off";
	uint64_t res = 0;
	(void)scm_call_svc(1u, 0x0au, 2u, 0, 0, 0, &res);         /* zap resume, as after a reset */
	rb[w++] = pkt7(102, 1);                           /* CP_SET_SECURE_MODE */
	rb[w++] = 0;
	rb[w++] = pkt7(98, 2);
	rb[w++] = (uint32_t)GVA_SHADOW;
	rb[w++] = (uint32_t)(GVA_SHADOW >> 32);
	flush_dcache64((addr64_t)(gpumem + GPUMEM_RB), RB_SIZE, FALSE);
	__asm__ volatile ("dsb sy" ::: "memory");
	gwr(g, 0x807, w);
	if (!be_ring_run_shadow(w, 200)) {
		printf("SWEET GPU: wake: still in secure mode\n");
		goto out;
	}
	gwr(g, 0x0037, grd(g, 0x201));
	gwr(g, 0x38, grd(g, 0x38) | GPU_INT_CACHE_FLUSH_TS);
	be_wptr = w;
	ok = true;
out:
	gpu_rewake = false;
	if (!ok) {
		const size_t n = strlen(gpu_sleep_note);
		snprintf(gpu_sleep_note + n, sizeof(gpu_sleep_note) - n, "; stopped at %s (FW_INIT %#x, GMU2HOST %#x, GX %#x)", gpu_wake_at,
		    rd(gmu, GMU_FW_INIT), rd(gmu, GMU_R(0x5192)), gpu_sleep_cc ? rd(gpu_sleep_cc, 0x100c) : 0);
	}
	return ok;
}

static bool
gpu_park(vm_offset_t gmu)
{
	wr(gmu, GMU_R(0x9307), 1);                        /* RSCC_CONTROL_REQ (a6xx_rpmh_stop) */
	const bool off = wait_bits(gmu, RSCC_R(0x004), 1u << 16, true, 10000);
	wr(gmu, GMU_R(0x9307), 0);
	return off;
}

/* gpu_be_lock held */
static bool
gpu_wake_locked(void)
{
	const uint64_t t = mach_absolute_time();
	bool ok = gpu_wake_once();
	if (!ok) {
		gpu_sleep_fails++;
		gpu_may_sleep = 0;
		gpu_gx_down(gpu_gmu_live, gpu_sleep_cc);
		(void)gpu_park(gpu_gmu_live);
		ok = gpu_wake_once();
	}
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	gpu_wake_us = ns / 1000;
	gpu_wake_us_max = gpu_wake_us > gpu_wake_us_max ? gpu_wake_us : gpu_wake_us_max;
	gpu_sleep_total += t - gpu_sleep_since;
	gpu_wakes++;
	gpu_gx_on = ok;
	if (!ok) {
		be_ready = false;
		strlcat(gpu_sleep_note, "; DEAD until the phone starts again", sizeof(gpu_sleep_note));
		printf("SWEET GPU: it did NOT come out of its sleep: no GPU until the phone starts again\n");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	gpu_asleep = false;
	if (ok) {
		gpu_gov_resume_after_recovery();
	}
	return ok;
}

/* gpu_be_lock held */
static void
gpu_sleep_locked(bool test)
{
	const vm_offset_t gmu = gpu_gmu_live, g = (vm_offset_t)be_gpu;
	if (gpu_asleep || !be_ready || !gpu_gx_on || !gmu || (!test && !sweet_display_off) || gpu_done_now() != be_seqno ||
	    be_ring_free() != RB_DWORDS - 1 || (grd(g, 0x210) & ~1u) != 0) {
		return;
	}
	gpu_gov_pause_for_recovery();
	gpu_slept_at = ((uint64_t)grd(g, 0x981) << 32) | grd(g, 0x980);
	gpu_asleep = true;                      /* whoever reads its registers without the lock is done in 2 ms */
	__asm__ volatile ("dsb sy" ::: "memory");
	IOSleep(2);
	gwr(g, 0x0016, 1);                                /* a6xx_bus_clear_pending_transactions */
	(void)be_wait_reg(g, 0x0017, 1u, 10000);
	gwr(g, 0x3c45, 1u);
	(void)be_wait_reg(g, 0x3c46, 1u, 10000);
	gwr(g, 0x3c45, 2u);
	(void)be_wait_reg(g, 0x3c46, 2u, 10000);
	gwr(g, 0x3c45, 0);
	wr(gmu, GMU_R(0x5194), 1u << 31);                 /* clear OOB GPU_SET */
	wr(gmu, GMU_PC_ENABLE, 0);
	uint32_t msg[3] = {0, 0, 0};
	gpu_rewake = true;                                /* quietly */
	const int e = hfi_send(gmu, 33, msg, 3, NULL);    /* PREPARE_SLUMBER */
	gpu_rewake = false;
	wr(gmu, GMU_R(0x9310), 0);
	const bool idle = wait_bits(gmu, GMU_R(0x930c), 1u << 23, false, 10000); /* CX_BUSY: GPUBUSYIGNAHB */
	wr(gmu, GMU_SYSRESET, 1);                         /* as a6xx_rpmh_power_off_gpu: in reset first, until it is loaded again */
	const bool parked = gpu_park(gmu);
	(void)gpu_rail(false);
	vm_offset_t cc = gpu_sleep_cc;
	if (cc == 0) {
		cc = gpu_sleep_cc = ml_io_map(GPUCC_PA, GPUCC_SIZE);
	}
	gpu_sleep_gx = cc ? rd(cc, 0x100c) : 0;
	gpu_gx_on = false;
	gpu_sleep_since = mach_absolute_time();
	if (gpu_sleeps++ == 0 || e || !idle || !parked) {
		printf("SWEET GPU: asleep: slumber %d idle %d rpmh parked %d GX GDSC %#x (%s)\n", e, idle, parked, gpu_sleep_gx,
		    (gpu_sleep_gx & GDSC_PWR_ON) ? "still ON" : "off");
	}
	if (e || !parked) {
		gpu_sleep_fails++;
		gpu_may_sleep = 0;              /* not again; whatever state it is in, start it anew */
		const size_t n = strlen(gpu_sleep_note);
		snprintf(gpu_sleep_note + n, sizeof(gpu_sleep_note) - n, "; going to sleep: slumber %d idle %d parked %d", e, idle, parked);
		(void)gpu_wake_locked();
	}
}

/* on: 0 asleep, if it may and has nothing to do; 1 awake */
void sweet_gpu_power(int on);
void
sweet_gpu_power(int on)
{
	if (!be_ready || gpu_be_lock == NULL || (!on && !gpu_may_sleep) || (on && !gpu_asleep)) {
		return;
	}
	lck_mtx_lock(gpu_be_lock);
	if (!on) {
		gpu_sleep_locked(false);
	} else if (gpu_asleep) {
		(void)gpu_wake_locked();
	}
	lck_mtx_unlock(gpu_be_lock);
}

static uint64_t gpu_test_ib;            /* the backend's first job (gpu_backend_start): writes one word */
static vm_offset_t gpu_test_kva;
static uint32_t gpu_test_words;

/* kern.sweet_gpu_sleep=2 */
static void
gpu_sleep_test(void)
{
	unsigned done = 0;
	for (unsigned i = 0; i < 5 && be_ready && gpu_test_ib != 0; i++) {
		bool slept = false;
		for (unsigned t = 0; t < 1000 && !slept && be_ready; t++) {     /* until it has nothing to do for a moment */
			lck_mtx_lock(gpu_be_lock);
			gpu_sleep_locked(true);
			slept = gpu_asleep;
			lck_mtx_unlock(gpu_be_lock);
			if (!slept) {
				IOSleep(2);
			}
		}
		if (!slept) {
			break;
		}
		IOSleep(50);
		volatile uint32_t *out = (volatile uint32_t *)(gpu_test_kva + 0x1000);
		*out = 0;
		flush_dcache64((addr64_t)(gpu_test_kva + 0x1000), 0x1000u, FALSE);
		const uint32_t f = redwood_gpu_submit(&gpu_test_ib, &gpu_test_words, 1);        /* wakes it */
		for (unsigned ms = 0; f != 0 && ms < 500 && !redwood_gpu_done(f); ms++) {
			IOSleep(1);
		}
		flush_dcache64((addr64_t)(gpu_test_kva + 0x1000), 0x1000u, FALSE);
		if (f == 0 || *out != 0xbeef6400u) {
			gpu_sleep_fails++;
			const size_t n = strlen(gpu_sleep_note);
			snprintf(gpu_sleep_note + n, sizeof(gpu_sleep_note) - n, "; test %u: the job did not run (fence %u, %#x)", i + 1, f, *out);
			break;
		}
		done++;
	}
	const size_t n = strlen(gpu_sleep_note);
	snprintf(gpu_sleep_note + n, sizeof(gpu_sleep_note) - n, "; test: %u of 5 rounds fine", done);
}

static int
sysctl_sweet_gpu_sleep SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int v = gpu_may_sleep;
	const int error = sysctl_handle_int(oidp, &v, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (v == 2) {
		gpu_sleep_test();
	} else {
		gpu_may_sleep = v != 0;
	}
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_sleep, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_gpu_sleep, "I",
    "SWEET: the GPU's power goes off with the display");

static int
sysctl_sweet_gpu_sleep_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[1400];
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(gpu_sleep_total + (gpu_asleep ? mach_absolute_time() - gpu_sleep_since : 0), &ns);
	snprintf(s, sizeof(s), "%s, %u times for %llu ms in all, woken %u times in %llu us (at most %llu), %u failures, GX GDSC then %#x%s",
	    gpu_asleep ? "asleep" : be_ready ? "awake" : "DEAD", gpu_sleeps, ns / 1000000, gpu_wakes, gpu_wake_us, gpu_wake_us_max, gpu_sleep_fails, gpu_sleep_gx,
	    gpu_sleep_note);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_sleep_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_gpu_sleep_stats,
    "A", "SWEET: how often the GPU slept, and how long its wake takes");

static void
gpu_irq_start(void)
{
	uint32_t mask = grd((vm_offset_t)be_gpu, 0x38);                 /* RBBM_INT_0_MASK */
	gwr((vm_offset_t)be_gpu, 0x0037, grd((vm_offset_t)be_gpu, 0x201));
	gwr((vm_offset_t)be_gpu, 0x38, mask | GPU_INT_CACHE_FLUSH_TS);
	gpu_irq_enabled = sweet_gic_enable_spi(SWEET_GPU_INTID) == 0;
	printf("SWEET GPU: fence interrupt %s (RBBM_INT_0_MASK %#x -> %#x)\n", gpu_irq_enabled ? "on" : "NOT on",
	    mask, grd((vm_offset_t)be_gpu, 0x38));
}

/*
 * 2026-12-19: how long a blocking wait spins before it sleeps on the fence interrupt. The 2 ms spin was 9.6% of
 * backboardd's samples in an iOS profile (prof269: relish's completion thread waiting on every command buffer, ~50 a
 * second), CPU taken from the little cores the UI runs on. kern.sweet_gpu_spin_us sets it at run time (0: sleep at
 * once; the interrupt wakes the waiter, kern.sweet_gpu_irq counts wakes and late fallbacks).
 */
static int gpu_spin_us = 0;           /* 2026-12-19: 0 by default (tested live on iOS: fence wait 9.9% -> 2.8%) */
SYSCTL_INT(_kern, OID_AUTO, sweet_gpu_spin_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gpu_spin_us, 0,
    "GPU fence wait: microseconds of spinning before sleeping on the fence interrupt (default 0; 2026-12-19)");

/* 0 when the fence has passed; ETIMEDOUT after timeout_ns (0: just look) */
int sweet_gpu_wait_fence_ns(uint32_t fence, uint64_t timeout_ns);

/*
 * relish51: waits for the GPU longer than 250 ms, kept where dmesg cannot rotate them out (relish50: a scaler copy timed
 * out after 5 s and its log lines were gone). kern.sweet_gpu_stuck: who waited, how long, whose job was next to
 * finish when the wait began, how far the GPU got meanwhile; the last 24, and the number of GPU resets.
 */
#define GPU_STUCK_N     24
static char gpu_stuck[GPU_STUCK_N][192];
static uint32_t gpu_stuck_count;

static uint32_t
gpu_done_now(void)
{
	if (be_fence == NULL) {
		return 0;
	}
	if (be_fence_uncached != NULL) {
		return *be_fence_uncached;
	}
	flush_dcache64((addr64_t)(gpumem + GPUMEM_FENCEMEM), 0x1000u, FALSE);
	return *be_fence;
}

static void
gpu_stuck_note(uint32_t fence, uint32_t done0, uint64_t ns, int error)
{
	char me[32] = "?", owner[32] = "?";
	unsigned h = (done0 + 1) % SWEET_GPU_HIST;
	proc_name(proc_selfpid(), me, sizeof(me));
	if (sweet_gpu_hist[h].fence == done0 + 1) {
		proc_name((int)sweet_gpu_hist[h].pid, owner, sizeof(owner));
	}
	uint64_t up = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &up);
	uint32_t n = __atomic_fetch_add(&gpu_stuck_count, 1, __ATOMIC_RELAXED);
	snprintf(gpu_stuck[n % GPU_STUCK_N], sizeof(gpu_stuck[0]),
	    "#%u at %llu.%03llu s: %s waited %llu ms for job %u%s; next to finish was %u of %s; done %u -> %u, queued to %u\n",
	    n + 1, up / 1000000000ull, up / 1000000ull % 1000ull, me, ns / 1000000ull, fence, error ? " (TIMED OUT)" : "",
	    done0 + 1, owner, done0, gpu_done_now(), be_seqno);
}

static int
sweet_gpu_wait_fence_inner(uint32_t fence, uint64_t timeout_ns)
{
	uint64_t deadline;
	nanoseconds_to_absolutetime(timeout_ns, &deadline);
	deadline += mach_absolute_time();
	/* Scaler and present fences normally complete in well under a frame. Avoid
	 * putting their caller to sleep before that first completion is visible:
	 * timer/idle wakeups on this board can otherwise arrive hundreds of ms late.
	 * Keep the spin bounded, and only do it for a blocking, preemptible caller. */
	if (timeout_ns != 0 && get_preemption_level() == 0 && ml_get_interrupts_enabled()) {
		uint64_t spinEnd;
		uint64_t spinUs = gpu_spin_us > 0 ? (uint64_t)gpu_spin_us : 0;
		nanoseconds_to_absolutetime((spinUs > 100000 ? 100000 : spinUs) * 1000ull, &spinEnd);
		spinEnd += mach_absolute_time();
		if (spinEnd > deadline) spinEnd = deadline;
		while (mach_absolute_time() < spinEnd) {
			if (redwood_gpu_done(fence)) return 0;
		}
	}
	for (unsigned spin = 0;; spin++) {
		if (redwood_gpu_done(fence)) {
			return 0;
		}
		if (timeout_ns == 0 || mach_absolute_time() >= deadline) {
			sweet_gpu_hang_check(timeout_ns != 0);  /* 0176; 0238: a real waiter may reset the GPU */
			return ETIMEDOUT;
		}
		if (gpu_irq_use && gpu_irq_enabled && get_preemption_level() == 0 &&
		    ml_get_interrupts_enabled()) {
			if (!gpu_asleep && !(grd((vm_offset_t)be_gpu, 0x38) & GPU_INT_CACHE_FLUSH_TS)) {
				gwr((vm_offset_t)be_gpu, 0x38, grd((vm_offset_t)be_gpu, 0x38) | GPU_INT_CACHE_FLUSH_TS);
			}
			uint64_t until;
			clock_interval_to_deadline(gpu_irq_nap_us > 20 ? (uint32_t)gpu_irq_nap_us : 20, NSEC_PER_USEC, &until);
			if (until > deadline) {
				until = deadline;
			}
			assert_wait_deadline((event_t)&gpu_fence_event, THREAD_UNINT, until);
			if (redwood_gpu_done(fence)) {          /* landed between the look and the wait */
				clear_wait(current_thread(), THREAD_AWAKENED);
				return 0;
			}
			if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
				if (until == deadline) {
					gpu_irq_deadline_ends++;        /* the caller's own timeout, not a missed interrupt */
				} else {
					gpu_irq_fallbacks++;
				}
			} else {
				gpu_irq_wakes++;
			}
			continue;
		}
		if (spin < 64) {
			/*
			 * Most fences pass within a frame: look often first. 2026-11-27 (Claude): a timed sleep, not delay(20),
			 * which spun (20 us is under the CPU's idle latency): up to 1.3 ms of CPU per wait, 2.8% of backboardd
			 * in a Control Center profile. Same 64 looks, the CPU free in between.
			 */
			if (get_preemption_level() != 0 || !ml_get_interrupts_enabled()) {
				delay(20);              /* a caller that may not block keeps the spin */
			} else {
				uint64_t until;
				clock_interval_to_deadline(50, NSEC_PER_USEC, &until);
				assert_wait_deadline((event_t)&sweet_gpu_wait_fence_ns, THREAD_UNINT, until);
				thread_block(THREAD_CONTINUE_NULL);
			}
		} else {
			/* The interrupt has not been observed yet. Use a short timed
			 * recheck instead of IOSleep(1), whose scheduler granularity can
			 * turn a sub-ms fence into a multi-hundred-ms wait. */
			uint64_t until;
			clock_interval_to_deadline(200, NSEC_PER_USEC, &until);
			if (until > deadline) until = deadline;
			assert_wait_deadline((event_t)&sweet_gpu_wait_fence_ns, THREAD_UNINT, until);
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
}

int
sweet_gpu_wait_fence_ns(uint32_t fence, uint64_t timeout_ns)
{
	if (timeout_ns < 250000000ull || get_preemption_level() != 0 || !ml_get_interrupts_enabled()) {
		return sweet_gpu_wait_fence_inner(fence, timeout_ns);
	}
	uint64_t t0 = mach_absolute_time(), ns = 0;
	uint32_t done0 = gpu_done_now();
	int error = sweet_gpu_wait_fence_inner(fence, timeout_ns);
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	if (ns >= 250000000ull) {
		gpu_stuck_note(fence, done0, ns, error);
	}
	return error;
}

static int
sysctl_sweet_gpu_stuck SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	const size_t cap = 128 + sizeof(gpu_stuck) + sizeof(gpu_reset_note);
	char *b = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (b == NULL) {
		return ENOMEM;
	}
	uint32_t c = __atomic_load_n(&gpu_stuck_count, __ATOMIC_RELAXED);
	snprintf(b, cap, "%u waits over 250 ms, %u GPU resets\n", c, sweet_gpu_recoveries);
	for (uint32_t i = c > GPU_STUCK_N ? c - GPU_STUCK_N : 0; i < c; i++) {
		strlcat(b, gpu_stuck[i % GPU_STUCK_N], cap);
	}
	const uint32_t resets = sweet_gpu_recoveries;
	for (uint32_t i = resets > GPU_RESETS ? resets - GPU_RESETS : 0; i < resets; i++) {
		strlcat(b, gpu_reset_note[i % GPU_RESETS], cap);
	}
	int error = SYSCTL_OUT(req, b, strlen(b) + 1);
	kfree_data(b, cap);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_gpu_stuck, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_gpu_stuck, "A", "waits for the GPU over 250 ms (the last 24) and GPU resets (relish51)");

uint64_t
sweet_gpu_timestamp(void)
{
	uint64_t t = 0;
	redwood_gpu_parameter(0x05, &t);
	return t;
}

/* Real one arrives with RedwoodGPU.cpp (0109); weak stub so 0108 links and
 * the backend self-test can run on its own. */
__attribute__((weak)) void RedwoodGPUStart(void);
__attribute__((weak)) void
RedwoodGPUStart(void)
{
	printf("SWEET GPU: RedwoodGPUStart stub (user client not built yet)\n");
}

/* Turn the finished stage-10 state into the running backend. */
static void
gpu_backend_start(void)
{
	be_gpu = ml_io_map(GPU_PA, GPU_SIZE);
	be_smmu = ml_io_map(SMMU_PA, SMMU_SIZE);
	be_wptr = grd((vm_offset_t)be_gpu, 0x807);
	be_seqno = 0;
	/* fence page at GVA_FENCEMEM */
	uint64_t *l3 = (uint64_t *)(gpumem + 0x2000u);
	l3[(GVA_FENCEMEM >> 12) & 0x1ffu] = (gpumem_pa + GPUMEM_FENCEMEM) | PTE_AF | PTE_SH_OS |
	    PTE_AP_UNPRIV | PTE_PAGE;
	be_fence = (volatile uint32_t *)(gpumem + GPUMEM_FENCEMEM);
	*be_fence = 0;
	be_fence_uncached = (volatile uint32_t *)ml_io_map((vm_offset_t)(gpumem_pa + GPUMEM_FENCEMEM), 0x1000u);
	printf("SWEET GPU: fence uncached alias %s pa=%#llx\n", be_fence_uncached ? "ready" : "unavailable",
	    (unsigned long long)(gpumem_pa + GPUMEM_FENCEMEM));
	/* 0122: flush after the zero, or redwood_gpu_done()'s first clean +
	 * invalidate could write a stale 0 over the GPU's first fence. */
	flush_dcache64((addr64_t)gpumem, GPUMEM_SIZE, FALSE);
	/* 0109: the self-test IB at 0x1100000 shares 2 MB slot 8 with the
	 * stage-7 kernel block (0x1000000..: SQE, ring, shadow, IB test, fence).
	 * be_l3_for() saw no L3 recorded for slot 8, allocated a fresh one and
	 * pointed L2[8] at it: the ring, the fence page and the SQE vanished
	 * from the GPU's view (fence never landed, RBBM busy 0x800005).
	 * Register the existing stage-7 L3 table for slot 8 first. */
	if (be_l3_pa == NULL) {
		vm_offset_t tables = 0;
		if (kmem_alloc(kernel_map, &tables, BE_L3_SLOTS * (sizeof(*be_l3_pa) + sizeof(*be_l3_kva)),
		    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			printf("SWEET GPU: no memory for the page table lists: no GPU\n");
			return;
		}
		be_l3_kva = (vm_offset_t *)(tables + BE_L3_SLOTS * sizeof(*be_l3_pa));
		be_l3_pa = (uint64_t *)tables;
	}
	be_l3_pa[GVA_SQE >> 21] = gpumem_pa + 0x2000u;
	be_l3_kva[GVA_SQE >> 21] = gpumem + 0x2000u;
	be_va_count = 0;
	/* 0144: RedwoodGPU (the GL path) keeps the first GB; Turnip's windows take the rest (GVA_WIN_*) */
	redwood_gpu_address_free(GVA_USER_START, GVA_WIN_START - GVA_USER_START);
	gpu_be_grp = lck_grp_alloc_init("sweet-gpu", LCK_GRP_ATTR_NULL);
	gpu_be_lock = lck_mtx_alloc_init(gpu_be_grp, LCK_ATTR_NULL);
	be_ready = true;
	be_tlb_flush();
	gpu_irq_start();        /* 2026-11-27: fence waits woken by the GPU's interrupt */

	/* smoke test through the backend: a client-style IB that writes a word */
	uint64_t va = redwood_gpu_address(0x2000);
	vm_offset_t kva;
	kmem_alloc_contig(kernel_map, &kva, 0x2000u, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT);
	uint64_t pa = ptoa_64(pmap_find_phys(kernel_pmap, (addr64_t)kva));
	redwood_gpu_map(va, pa, false);
	redwood_gpu_map(va + 0x1000, pa + 0x1000, false);
	redwood_gpu_mapped();
	uint32_t *ib = (uint32_t *)kva;            /* IB at va */
	volatile uint32_t *out = (volatile uint32_t *)(kva + 0x1000); /* scratch at va+0x1000 */
	unsigned n = 0;
	ib[n++] = pkt7(61, 3);
	ib[n++] = (uint32_t)(va + 0x1000);
	ib[n++] = (uint32_t)((va + 0x1000) >> 32);
	ib[n++] = 0xbeef6400u;
	*out = 0;
	redwood_gpu_to_memory((void *)kva, 0x2000);
	uint64_t ibaddr = va;
	gpu_test_kva = kva;
	gpu_test_words = n;
	gpu_test_ib = va;
	uint32_t f = redwood_gpu_submit(&ibaddr, &n, 1);
	unsigned ms = 0;
	for (; ms < 500 && !redwood_gpu_done(f); ms++) {
		delay(1000);
	}
	flush_dcache64((addr64_t)kva, 0x2000u, FALSE);
	printf("SWEET GPU: backend self-test: fence %u done=%d out %#x (want beef6400), last %u\n",
	    f, redwood_gpu_done(f), *out, redwood_gpu_last());
	redwood_gpu_report("backend ready");
	RedwoodGPUStart();
	printf("SWEET GPU: *** Adreno 640 backend published (RedwoodGPU) ***\n");
	gpu_backend_published_at = mach_absolute_time();
	__atomic_store_n(&gpu_idle_since, gpu_backend_published_at, __ATOMIC_RELEASE);
	gpu_gov_thread_start();
}


static unsigned gpu_stage;

static void
gpu_thread(void *arg, wait_result_t result)
{
	unsigned delay_s = 2;
	(void)arg;
	(void)result;
	/*
	 * Was 60 s (after root mount, the lock screen and the touch driver) while bring-up could hang the SoC.
	 * 2026-11-26: 2 s, so the GPU is ready before WindowServer/backboardd draw; touch starts at 2 s too,
	 * haptics at 4 s (sweet_touch.c, sweet_haptic.c). sweetgpudelay=SECS still overrides.
	 */
	(void)PE_parse_boot_argn("sweetgpudelay", &delay_s, sizeof(delay_s));
	printf("SWEET GPU: Adreno 640 stage 1 (read-only) in %u s\n", delay_s);
	gpu_wait_ms(delay_s * 1000u);

	vm_offset_t gcc = ml_io_map(GCC_PA, GCC_SIZE);
	vm_offset_t gpucc = ml_io_map(GPUCC_PA, GPUCC_SIZE);
	vm_offset_t qfprom = ml_io_map(QFPROM_PA, QFPROM_SIZE);
	if (!gcc || !gpucc || !qfprom) {
		printf("SWEET GPU: MMIO mapping failed\n");
		goto out;
	}

	uint32_t vote = rd(gcc, 0x52004);
	printf("SWEET GPU: gcc vote 0x52004=%#x (gpll0 %u gpll0_div %u)\n", vote,
	    (vote >> 15) & 1u, (vote >> 16) & 1u);
	for (unsigned i = 0; i < sizeof(gcc_regs) / sizeof(gcc_regs[0]); ++i) {
		uint32_t v = rd(gcc, gcc_regs[i].off);
		printf("SWEET GPU: gcc %-16s %#x = %#010x (%s)\n", gcc_regs[i].name,
		    gcc_regs[i].off, v, (v & CBCR_CLK_OFF) ? "off" : "on");
	}

	uint32_t cx = rd(gpucc, 0x106c), cxhw = rd(gpucc, 0x1540), gx = rd(gpucc, 0x100c);
	printf("SWEET GPU: gdsc cx %#010x (%s) hw-ctrl %#x, gx %#010x (%s)\n",
	    cx, (cx & GDSC_PWR_ON) ? "on" : "off", cxhw, gx, (gx & GDSC_PWR_ON) ? "on" : "off");
	uint32_t rcg = rd(gpucc, 0x1120), rcgcfg = rd(gpucc, 0x1124);
	printf("SWEET GPU: gmu rcg cmd %#x cfg %#x (src %u div %u)\n", rcg, rcgcfg,
	    (rcgcfg >> 8) & 7u, rcgcfg & 0x1fu);
	for (unsigned i = 0; i < sizeof(gpucc_cbcrs) / sizeof(gpucc_cbcrs[0]); ++i) {
		uint32_t v = rd(gpucc, gpucc_cbcrs[i].off);
		printf("SWEET GPU: gpucc %-12s %#x = %#010x (%s)\n", gpucc_cbcrs[i].name,
		    gpucc_cbcrs[i].off, v, (v & CBCR_CLK_OFF) ? "off" : "on");
	}

	uint32_t fuse = rd(qfprom, SPEED_BIN_OFF);
	gpu_speed_bin = (fuse & 0xe0000000u) >> 29;
	gpu_top_level = gpu_speed_bin == 1 ? 6 : 5;
	printf("SWEET GPU: qfprom %#x = %#x, speed bin %u\n", QFPROM_PA + SPEED_BIN_OFF,
	    fuse, gpu_speed_bin);

	if (!(cx & GDSC_PWR_ON)) {
		printf("SWEET GPU: CX domain off: GMU/GPU SMMU not read (expected after ABL)\n");
	} else {
		printf("SWEET GPU: CX domain on after ABL: GMU state is read in stage 2\n");
	}
	/* The firmware comes from the ADT; this only lists the copies on the root, which may not be mounted yet. */
	vnode_t root = vfs_rootvnode();
	if (root != NULLVP) {
		vnode_put(root);
		gpu_fw_report();
	} else {
		printf("SWEET GPU: root not mounted yet: firmware file report skipped (the ADT copies are used)\n");
	}
	printf("SWEET GPU: stage 1 done\n");
	if (gpu_stage >= 2 && gpu_stage2(gcc, gpucc) && gpu_stage >= 3 && gpu_stage3() &&
	    gpu_stage >= 4 && gpu_stage4() && gpu_stage >= 5 && gpu_stage5() && gpu_stage >= 6 &&
	    gpu_stage6() && gpu_stage >= 7 && gpu_stage7() && gpu_stage >= 8 && gpu_stage8() &&
	    gpu_stage >= 9 && gpu_stage9() && gpu_stage >= 10 && gpu_stage10() &&
	    gpu_stage >= 11) {
		gpu_backend_start();
		gpu_ddr_vote();
	}
out:
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

/*
 * 0147: DDR (BCM "MC0") and the memory NoC ("SH0") voted to the top once the GPU runs, as ios-flame's
 * 0122 (8-thread CPU bandwidth 13.7 -> 19 GB/s, its compositor ~20% faster there). Linux's msm driver
 * votes the GPU's bandwidth through the interconnect framework (qcom/icc-bcm-voter.c, BCM_TCS_CMD:
 * commit bit 30, valid bit 29, vote_x << 14, vote_y); nobody votes here, so DDR runs at whatever the
 * boot left. Boot-arg sweetddr=0 leaves it so.
 */
static bool gpu_ddr_voted;
static void
gpu_ddr_vote(void)
{
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetddr", &on, sizeof(on));
	if (!on) {
		return;
	}
	static const struct { const char *name; uint32_t vote; } votes[] = {
		{ "MC0", (1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu },
		{ "SH0", (1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu },
		/* Linux sm8150 mc_virt pairs ACV with MC0; ACV enable_mask is APPS BIT(3). */
		{ "ACV", (1u << 30) | (1u << 29) | (1u << 3) },
	};
	for (unsigned i = 0; i < sizeof(votes) / sizeof(votes[0]); i++) {
		const uint32_t offset = 0;
		int error = sweet_rpmh_write(votes[i].name, 1, &offset, &votes[i].vote);
        sweet_rpmh_vote_note(votes[i].name, error);
		printf("SWEET GPU: %s voted to the top: %d\n", votes[i].name, error);
	}
	gpu_ddr_voted = true;
}

/*
 * relish83: the same two votes low while the display is off (29 mA), at the top again before anything is drawn
 * (SweetFramebuffer.cpp). Nothing before gpu_ddr_vote has voted.
 */
static LCK_GRP_DECLARE(gpu_ddr_grp, "sweet_gpu_ddr");
static LCK_MTX_DECLARE(gpu_ddr_lock, &gpu_ddr_grp);
extern int sweet_display_off;
void sweet_gpu_memory(int low);
void
sweet_gpu_memory(int low)
{
	static int is_low;
	const uint32_t offset = 0, level = low ? 0x200u : 0x3fffu;
	const uint32_t vote = (1u << 30) | (1u << 29) | (level << 14) | level;
	lck_mtx_lock(&gpu_ddr_lock);
	if (gpu_ddr_voted && low != is_low && (!low || sweet_display_off)) {
		const int a = sweet_rpmh_write("MC0", 1, &offset, &vote);
		const int b = sweet_rpmh_write("SH0", 1, &offset, &vote);
		if (a != 0 || b != 0) {
			printf("SWEET GPU: memory %s: %d %d\n", low ? "low" : "top", a, b);
		}
		is_low = low;
	}
	lck_mtx_unlock(&gpu_ddr_lock);
}

void
sweet_gpu_probe(void)
{
	unsigned stage = 0;
	(void)PE_parse_boot_argn("sweetgpu", &stage, sizeof(stage));
	gpu_stage = stage;
	if (stage == 0) {
		printf("SWEET GPU: disabled (sweetgpu=0)\n");
		return;
	}
	thread_t thread;
	if (kernel_thread_start(gpu_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("SWEET GPU: thread start failed\n");
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

/*
 * /dev/pmem: physical memory for userland hardware experiments (the GPU
 * bring-up in work/userland/gpu runs on it over SSH, no reboot per try).
 * Root only (0600); boot-arg sweetpmem=0 leaves the node out.
 *
 *   pread/pwrite at offset = physical address.
 *     Managed DRAM goes through the physical aperture with the lines
 *     cleaned+invalidated to the point of coherency before and after, so
 *     data a device wrote is seen and CPU writes reach memory (IO is not
 *     coherent here). Anything else (MMIO, carve-outs such as the panel
 *     framebuffer) is mapped as device memory and accessed with 32-bit
 *     loads/stores only: offset and length must be multiples of 4.
 *     Reading an unclocked block hangs the SoC, as with poke scripts.
 *   ioctl PMEM_ALLOC   {size, align} -> {pa}: zeroed, physically contiguous
 *                      kernel memory (stays until PMEM_FREE, survives exit)
 *   ioctl PMEM_FREE    {pa}
 *   ioctl PMEM_SMC     x0..x7 in, x0..x3 out (SMCCC; e.g. SCM PAS calls)
 *   ioctl PMEM_LIST    allocation table, for tools that lost their state
 *   ioctl PMEM_IRQS    say which interrupts this program waits for (relish82), PMEM_WAIT waits for them,
 *                      PMEM_POKE ends such a wait from another thread
 *   ioctl PMEM_RPMB  the flash's replay protected memory (relish137)
 *   ioctl PMEM_RPMH    one RPMh active vote: resource name, 1-4 (offset, value) commands
 *                      (ARC levels, VRM rails; bsd/dev/sweet_rpmh.c)
 *
 * Userland side: userland/wland/pmem.h (same structs and numbers).
 *
 * guacamole (0138): from ios-flame (NWylynko/ios-flame) patches 0094 and
 * 0102, for its userland Wi-Fi daemon wland (modem boot over SCM, SMEM,
 * GLINK, the WLAN copy engines). Changes: off unless boot-arg sweetpmem=1
 * (root gets all of physical memory and SMC); MMIO goes through mmio_rd/
 * mmio_wr, single base-register ldr/str, because the hypervisor traps some
 * SMMU registers and decodes only that form (as sweet_gpu.c's rd/wr).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/ioccom.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <machine/machine_routines.h>
#include <arm/caches_internal.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern boolean_t pmap_valid_address(uint64_t pa);
extern vm_map_address_t phystokv(uint64_t pa);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern void _disable_preemption(void);
extern void _enable_preemption(void);
void sweet_pmem_init(void);

struct pmem_alloc {
	uint64_t size;          /* in: bytes (rounded up to pages) */
	uint64_t align;         /* in: bytes, power of 2, 0 = page */
	uint64_t pa;            /* out */
};
struct pmem_smc {
	uint64_t x[8];
};
#define PMEM_LIST_MAX   64
struct pmem_list {
	uint32_t count;
	uint32_t pad;
	struct {
		uint64_t pa, size;
	} ent[PMEM_LIST_MAX];
};
#define PMEM_ALLOC      _IOWR('P', 1, struct pmem_alloc)
#define PMEM_FREE       _IOW('P', 2, uint64_t)
#define PMEM_SMC        _IOWR('P', 3, struct pmem_smc)
#define PMEM_LIST       _IOR('P', 4, struct pmem_list)
struct pmem_rpmh {
	char res[16];           /* cmd-db name, e.g. "mss.lvl", "ldoa1" */
	uint32_t n;             /* 1..4 commands */
	uint32_t offset[4];     /* from the resource address */
	uint32_t value[4];
};
#define PMEM_RPMH       _IOW('P', 5, struct pmem_rpmh)
extern int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);
/*
 * 2026-11-26: map [pa, pa + size) into the caller as device memory (iokit/Kernel/arm/SweetPlatformExpert.cpp
 * sweet_pmem_map_user). Page aligned, at most 16 MB, and only memory the kernel does not manage: a kernel-managed
 * page (pm_alloc buffers) is cacheable in the kernel and stays on read/write, which keep it coherent. EPERM then.
 */
struct pmem_map {
	uint64_t pa;            /* in */
	uint64_t size;          /* in */
	uint64_t uaddr;         /* out */
};
#define PMEM_MAP        _IOWR('P', 6, struct pmem_map)
#define PMEM_MAP_MAX    (16ull << 20)
#define PMEM_MAP_LOW    0x100000ull     /* nothing below this is ever mapped into a process */
extern int sweet_pmem_map_user(uint64_t pa, uint64_t size, uint64_t *uaddr);
extern void sweet_log_sync(uint32_t ms);
extern bool sweet_try_skips(int what);         /* relish117, bsd/dev/sweet_ufs.c */
extern void sweet_mark(const char *what, uint64_t a, uint64_t b);

/* sysctl kern.sweet_log_sync=MS: write the console log to the partition now and wait up to MS (tools/pmemtest) */
static int
sysctl_sweet_log_sync(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int ms = 0, error = sysctl_handle_int(oidp, &ms, 0, req);
	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	sweet_log_sync(ms > 0 && ms <= 5000 ? (uint32_t)ms : 500);
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_log_sync, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_log_sync,
    "I", "write the console log to flash now (ms to wait)");
static uint64_t pm_st_umaps;

/*
 * relish82: the userland drivers (wland, adspd, slpid) wait for their hardware's interrupt instead of asking it every
 * millisecond. A program names its interrupts once (INTIDs; from 1024 up "soft" ones, posted by the kernel or by
 * PMEM_POKE) and then waits for any of them. What comes between two waits is kept. An edge interrupt just counts as
 * come; a level one is masked until the program waits again, which it does when its device is quiet.
 */
#define PI_WAITERS      8
#define PI_IDS          16
#define PI_SOFT         1024u
struct pmem_irqs {
	uint32_t n, edge;       /* how many; bit i: id[i] is pulsed, not held */
	uint32_t id[PI_IDS];
	uint32_t handle;        /* out */
	uint32_t pad;
};
struct pmem_wait {
	uint32_t handle, us;
	uint32_t fired;         /* out: bit i for id[i]; 0: the time is over */
	uint32_t pad;
};
#define PMEM_IRQS       _IOWR('P', 7, struct pmem_irqs)
#define PMEM_WAIT       _IOWR('P', 8, struct pmem_wait)
#define PMEM_POKE       _IOW('P', 9, uint32_t)
/* relish137: the flash's protected memory, for TrustZone's programs (sweet_ufs.c, sweet_ufs_rpmb) */
struct pmem_rpmb {
	uint64_t uaddr;
	uint32_t len;
	uint16_t op, idn;
};
#define PMEM_RPMB       _IOW('P', 10, struct pmem_rpmb)
extern int sweet_ufs_rpmb(int op, uint8_t idn, uint8_t *buf, uint32_t len);
static struct pi_wait {
	uint32_t n, edge, id[PI_IDS];
	uint32_t pending, masked;
} pi_w[PI_WAITERS];
extern int sweet_spi_register(uint32_t intid, void (*fn)(void *arg, uint32_t intid), void *arg);
extern int sweet_spi_is_free(uint32_t intid, void (*fn)(void *arg, uint32_t intid));
extern int sweet_gic_enable_spi(uint32_t intid);
extern int sweet_gic_enable_spi_edge(uint32_t intid);
extern int sweet_spi_mask(uint32_t intid, int masked);
extern kern_return_t clear_wait(thread_t thread, wait_result_t result);
void sweet_pmem_post(uint32_t id);

static void
pi_irq(void *arg, uint32_t intid)
{
	struct pi_wait *w = arg;
	for (uint32_t i = 0; i < w->n; i++) {
		if (w->id[i] == intid) {
			if (!((w->edge >> i) & 1u)) {
				(void)sweet_spi_mask(intid, 1);
				__atomic_fetch_or(&w->masked, 1u << i, __ATOMIC_RELEASE);
			}
			__atomic_fetch_or(&w->pending, 1u << i, __ATOMIC_RELEASE);
		}
	}
	thread_wakeup((event_t)w);
}

/* a soft one: whoever waits for it */
void
sweet_pmem_post(uint32_t id)
{
	for (unsigned k = 0; k < PI_WAITERS; k++) {
		struct pi_wait *w = &pi_w[k];
		for (uint32_t i = 0; i < w->n; i++) {
			if (w->id[i] == id) {
				__atomic_fetch_or(&w->pending, 1u << i, __ATOMIC_RELEASE);
				thread_wakeup((event_t)w);
			}
		}
	}
}

/* under sweet_pmem_lock */
static int
pi_claim(struct pmem_irqs *q)
{
	int slot = -1;
	if (q->n == 0 || q->n > PI_IDS) {
		return EINVAL;
	}
	for (uint32_t i = 0; i < q->n; i++) {
		if (q->id[i] < 32 || (q->id[i] >= 1020 && q->id[i] < PI_SOFT)) {
			return EINVAL;
		}
		if (q->id[i] < 1020 && !sweet_spi_is_free(q->id[i], pi_irq)) {
			return EBUSY;                   /* a kernel driver's */
		}
	}
	/* the first name says who it is: a program that starts again, or names more, gets its place back */
	for (int k = PI_WAITERS - 1; k >= 0; k--) {
		if (pi_w[k].n == 0 || pi_w[k].id[0] == q->id[0]) {
			slot = k;
			if (pi_w[k].n != 0) {
				break;
			}
		}
	}
	if (slot < 0) {
		return ENOSPC;
	}
	struct pi_wait *w = &pi_w[slot];
	for (uint32_t i = 0; i < w->n; i++) {           /* the old ones are quiet while the list changes */
		if (w->id[i] < 1020) {
			(void)sweet_spi_mask(w->id[i], 1);
		}
	}
	w->n = 0;
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	memcpy(w->id, q->id, sizeof(w->id));
	w->edge = q->edge;
	w->masked = 0;
	w->pending = 0xffffffffu;                       /* whatever came before: look once */
	__atomic_store_n(&w->n, q->n, __ATOMIC_RELEASE);
	for (uint32_t i = 0; i < q->n; i++) {
		if (q->id[i] < 1020 && (sweet_spi_register(q->id[i], pi_irq, w) != 0 ||
		    (((q->edge >> i) & 1u) ? sweet_gic_enable_spi_edge(q->id[i]) : sweet_gic_enable_spi(q->id[i])) != 0)) {
			return EIO;
		}
	}
	q->handle = (uint32_t)slot;
	printf("SWEET PMEM: pid %d waits for %u interrupts from %u on (place %d)\n", proc_selfpid(), q->n, q->id[0], slot);
	return 0;
}

static int
pi_wait(struct pmem_wait *q)
{
	if (q->handle >= PI_WAITERS || pi_w[q->handle].n == 0) {
		return EINVAL;
	}
	struct pi_wait *w = &pi_w[q->handle];
	uint32_t held = __atomic_exchange_n(&w->masked, 0, __ATOMIC_ACQ_REL);
	for (uint32_t i = 0; held != 0; i++, held >>= 1) {
		if (held & 1u) {
			(void)sweet_spi_mask(w->id[i], 0);
		}
	}
	uint64_t deadline;
	clock_interval_to_deadline(q->us > 10000000u ? 10000000u : q->us, NSEC_PER_USEC, &deadline);
	(void)assert_wait_deadline((event_t)w, THREAD_ABORTSAFE, deadline);
	if (__atomic_load_n(&w->pending, __ATOMIC_ACQUIRE) != 0) {
		(void)clear_wait(current_thread(), THREAD_AWAKENED);
	}
	const wait_result_t r = thread_block(THREAD_CONTINUE_NULL);
	q->fired = __atomic_exchange_n(&w->pending, 0, __ATOMIC_ACQ_REL);
	return r == THREAD_INTERRUPTED && q->fired == 0 ? EINTR : 0;
}

/*
 * 2026-11-26: was 16. wland alone touches ~12 windows (its 16 MB ring/buffer pool at 0xe0000000 is 8, plus WCSS,
 * SMEM, APCS IPC, TCSR, QMP), adspd its 15 MB FastRPC heap (8) and more, btbridge its own: with 16 shared round robin
 * nearly every access remapped a window (ml_io_unmap + ml_io_map_unmappable: kernel VM work and a TLB flush on all
 * CPUs). 64 x 2 MB = 128 MB of kernel VA. kern.sweet_pmem_stats counts hits and remaps.
 */
#define PMEM_MAPS       64              /* 2 MB device windows, round robin */
#define PMEM_WIN        0x200000ULL

static struct {
	vm_offset_t va;
	uint64_t pa, size;
} pm_alloc[PMEM_LIST_MAX];
static struct {
	vm_offset_t va;
	uint64_t win;
} pm_map[PMEM_MAPS];
static unsigned pm_map_next, pm_map_last;
static uint64_t pm_st_calls, pm_st_ram, pm_st_hits, pm_st_remaps;
static uint32_t pm_bounce[PAGE_SIZE / 4];

static inline uint32_t
mmio_rd(volatile uint32_t *p)
{
	uint32_t v;
	__asm__ volatile ("ldr %w0, [%1]" : "=r"(v) : "r"(p) : "memory");
	return v;
}

static inline void
mmio_wr(volatile uint32_t *p, uint32_t v)
{
	__asm__ volatile ("str %w0, [%1]" : : "r"(v), "r"(p) : "memory");
}

static LCK_GRP_DECLARE(sweet_pmem_grp, "sweet_pmem");
static LCK_MTX_DECLARE(sweet_pmem_lock, &sweet_pmem_grp);

/*
 * Device mapping of the 2 MB window holding pa, from a small round-robin
 * cache. ml_io_map's mappings are permanent (unmapping one panics) and come
 * from the small io_submap (a 2 MB one panicked "kmem_alloc failed"), so
 * windows use ml_io_map_unmappable: kernel_map, freed by ml_io_unmap.
 */
static volatile uint32_t *
pm_io(uint64_t pa)
{
	uint64_t win = pa & ~(PMEM_WIN - 1);
	if (pm_map[pm_map_last].va && pm_map[pm_map_last].win == win) {
		pm_st_hits++;
		return (volatile uint32_t *)(pm_map[pm_map_last].va + (pa - win));
	}
	for (unsigned i = 0; i < PMEM_MAPS; i++) {
		if (pm_map[i].va && pm_map[i].win == win) {
			pm_st_hits++;
			pm_map_last = i;
			return (volatile uint32_t *)(pm_map[i].va + (pa - win));
		}
	}
	pm_st_remaps++;
	unsigned i = pm_map_next++ % PMEM_MAPS;
	pm_map_last = i;
	if (pm_map[i].va) {
		ml_io_unmap(pm_map[i].va, PMEM_WIN);
	}
	pm_map[i].va = ml_io_map_unmappable((vm_offset_t)win, PMEM_WIN, VM_WIMG_IO);
	pm_map[i].win = win;
	return pm_map[i].va ? (volatile uint32_t *)(pm_map[i].va + (pa - win)) : NULL;
}

static int
pm_rw(struct uio *uio, bool write)
{
	int err = 0;
	lck_mtx_lock(&sweet_pmem_lock);
	pm_st_calls++;
	while (!err && uio_resid(uio) > 0) {
		uint64_t pa = (uint64_t)uio_offset(uio);
		uint64_t off = pa & PAGE_MASK;
		unsigned n = (unsigned)MIN((user_ssize_t)(PAGE_SIZE - off), uio_resid(uio));
		if (pmap_valid_address(pa)) {
			pm_st_ram++;
			caddr_t va = (caddr_t)phystokv(pa);
			flush_dcache64((addr64_t)pa, n, TRUE);
			err = uiomove(va, (int)n, uio);
			flush_dcache64((addr64_t)pa, n, TRUE);
			continue;
		}
		if ((pa | n) & 3) {
			err = EINVAL;
			break;
		}
		volatile uint32_t *r = pm_io(pa);
		if (r == NULL) {
			err = ENOMEM;
			break;
		}
		if (write) {
			err = uiomove((caddr_t)pm_bounce, (int)n, uio);
			__asm__ volatile ("dmb oshst" ::: "memory");
			for (unsigned i = 0; !err && i < n / 4; i++) {
				mmio_wr(r + i, pm_bounce[i]);
			}
			__asm__ volatile ("dsb osh" ::: "memory");
		} else {
			for (unsigned i = 0; i < n / 4; i++) {
				pm_bounce[i] = mmio_rd(r + i);
			}
			__asm__ volatile ("dmb oshld" ::: "memory");
			err = uiomove((caddr_t)pm_bounce, (int)n, uio);
		}
	}
	lck_mtx_unlock(&sweet_pmem_lock);
	return err;
}

static int
sysctl_sweet_pmem_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char s[256];
	unsigned used = 0;
	for (unsigned i = 0; i < PMEM_MAPS; i++) {
		used += pm_map[i].va != 0;
	}
	snprintf(s, sizeof(s), "calls %llu | RAM pages %llu | device windows: hits %llu remaps %llu, %u of %u in use | "
	    "user maps %llu", pm_st_calls, pm_st_ram, pm_st_hits, pm_st_remaps, used, (unsigned)PMEM_MAPS, pm_st_umaps);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_pmem_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_pmem_stats, "A", "/dev/pmem: read/write calls, RAM pages, device window hits and remaps");

static int
pm_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	return pm_rw(uio, false);
}

static int
pm_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	return pm_rw(uio, true);
}

static int
pm_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	if (sweet_try_skips(3)) {
		return ENXIO;
	}
	sweet_mark("pmem opened by pid", (uint64_t)proc_selfpid(), 0);
	return 0;
}

static int
pm_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static void
pm_smc_once(uint64_t x[8])
{
	register uint64_t x0 __asm__("x0") = x[0];
	register uint64_t x1 __asm__("x1") = x[1];
	register uint64_t x2 __asm__("x2") = x[2];
	register uint64_t x3 __asm__("x3") = x[3];
	register uint64_t x4 __asm__("x4") = x[4];
	register uint64_t x5 __asm__("x5") = x[5];
	register uint64_t x6 __asm__("x6") = x[6];
	register uint64_t x7 __asm__("x7") = x[7];
	__asm__ volatile ("smc #0"
            : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
            :
            : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	x[0] = x0;
	x[1] = x1;
	x[2] = x2;
	x[3] = x3;
	x[6] = x6;
}

/*
 * Qualcomm TZ returns QCOM_SCM_INTERRUPTED (1) when a non-secure interrupt
 * arrives during a call (the shim never saw it: interrupts off). Like
 * Linux's __scm_smc_do_quirk: call again with x0 = 1, the same arguments
 * and the x6 TZ handed back (ARM_SMCCC_QUIRK_QCOM_A6)
 * until a final result.
 *
 * relish136: programs in TrustZone (the fingerprint sensor's) take up to seconds. Between two resumes this thread may be
 * preempted and go on elsewhere, as Linux's, and the calls have a lock of their own: the Wi-Fi driver's reads and writes here go on.
 */
#define QCOM_SCM_INTERRUPTED    1
static LCK_MTX_DECLARE(sweet_smc_lock, &sweet_pmem_grp);

static void
pm_smc(struct pmem_smc *s)
{
	uint64_t x[8], fn = s->x[0];
	unsigned resumes = 0;
	memcpy(x, s->x, sizeof(x));
	lck_mtx_lock(&sweet_smc_lock);
	for (;;) {
		_disable_preemption();
		pm_smc_once(x);
		_enable_preemption();
		if (x[0] != QCOM_SCM_INTERRUPTED || resumes >= 100000) {
			break;
		}
		uint64_t a6 = x[6];
		memcpy(x, s->x, sizeof(x));
		x[0] = QCOM_SCM_INTERRUPTED;
		x[6] = a6;
		resumes++;
	}
	lck_mtx_unlock(&sweet_smc_lock);
	memcpy(s->x, x, 4 * sizeof(uint64_t));
	if (resumes > 200) {
		printf("SWEET PMEM: smc %llx resumed %u times -> %llx\n", fn, resumes, x[0]);
	}
}

static int
pm_do_alloc(struct pmem_alloc *a)
{
	vm_size_t size = round_page(a->size);
	uint64_t align = a->align > PAGE_SIZE ? a->align : PAGE_SIZE;
	if (size == 0 || (align & (align - 1))) {
		return EINVAL;
	}
	int slot = -1;
	for (int i = 0; i < PMEM_LIST_MAX; i++) {
		if (!pm_alloc[i].va) {
			slot = i;
			break;
		}
	}
	if (slot < 0) {
		return ENOSPC;
	}
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, size, PAGE_MASK, 0, (ppnum_t)(atop_64(align) - 1),
	    KMA_DATA | KMA_ZERO, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ENOMEM;
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)va);
	if (!pn) {
		kmem_free(kernel_map, va, size);
		return ENOMEM;
	}
	a->pa = ptoa_64(pn);
	flush_dcache64((addr64_t)a->pa, (unsigned)size, TRUE);
	pm_alloc[slot].va = va;
	pm_alloc[slot].pa = a->pa;
	pm_alloc[slot].size = size;
	printf("SWEET PMEM: alloc %llu bytes at 0x%llx (pid %d)\n", (uint64_t)size, a->pa, proc_selfpid());
	return 0;
}

static int
pm_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int flag, __unused struct proc *p)
{
	int err = 0;
	if (cmd == PMEM_WAIT) {                         /* not under the lock */
		return pi_wait((struct pmem_wait *)data);
	}
	if (cmd == PMEM_POKE) {
		sweet_pmem_post(*(uint32_t *)data);
		return 0;
	}
	if (cmd == PMEM_SMC) {
		sweet_mark("pmem smc", ((struct pmem_smc *)data)->x[0], ((struct pmem_smc *)data)->x[2]);
		pm_smc((struct pmem_smc *)data);
		return 0;
	}
	if (cmd == PMEM_RPMB) {
		const struct pmem_rpmb *q = (const struct pmem_rpmb *)data;
		if (q->len == 0 || q->len > 65536) {
			return EINVAL;
		}
		uint8_t *b = kalloc_data(q->len, Z_WAITOK | Z_ZERO);
		if (b == NULL) {
			return ENOMEM;
		}
		err = q->op == 2 ? copyin((user_addr_t)q->uaddr, b, q->len) : 0;
		if (err == 0) {
			err = sweet_ufs_rpmb(q->op, (uint8_t)q->idn, b, q->len);
		}
		if (err == 0 && q->op != 2) {
			err = copyout(b, (user_addr_t)q->uaddr, q->len);
		}
		kfree_data(b, q->len);
		return err;
	}
	lck_mtx_lock(&sweet_pmem_lock);
	switch (cmd) {
	case PMEM_IRQS:
		err = pi_claim((struct pmem_irqs *)data);
		break;
	case PMEM_ALLOC:
		err = pm_do_alloc((struct pmem_alloc *)data);
		break;
	case PMEM_FREE: {
		uint64_t pa = *(uint64_t *)data;
		err = ENOENT;
		for (int i = 0; i < PMEM_LIST_MAX; i++) {
			if (pm_alloc[i].va && pm_alloc[i].pa == pa) {
				kmem_free(kernel_map, pm_alloc[i].va, (vm_size_t)pm_alloc[i].size);
				pm_alloc[i].va = 0;
				err = 0;
				break;
			}
		}
		break;
	}
	case PMEM_LIST: {
		struct pmem_list *l = (struct pmem_list *)data;
		bzero(l, sizeof(*l));
		for (int i = 0; i < PMEM_LIST_MAX; i++) {
			if (pm_alloc[i].va) {
				l->ent[l->count].pa = pm_alloc[i].pa;
				l->ent[l->count].size = pm_alloc[i].size;
				l->count++;
			}
		}
		break;
	}
	case PMEM_MAP: {
		struct pmem_map *m = (struct pmem_map *)data;
		lck_mtx_unlock(&sweet_pmem_lock);       /* mapping into the caller's map: not under our lock */
		if (m->size == 0 || m->size > PMEM_MAP_MAX || ((m->pa | m->size) & PAGE_MASK) || m->pa + m->size < m->pa) {
			return EINVAL;
		}
		/* 2026-11-26: mapping the window at physical 0 (pmemtest 0x100000) took the phone down inside the map call */
		if (m->pa < PMEM_MAP_LOW) {
			return EINVAL;
		}
		for (uint64_t o = 0; o < m->size; o += PAGE_SIZE) {
			if (pmap_valid_address(m->pa + o)) {
				return EPERM;
			}
		}
		err = sweet_pmem_map_user(m->pa, m->size, &m->uaddr);
		printf("SWEET PMEM: map %#llx +%#llx into pid %d: %d at %#llx\n", m->pa, m->size, proc_selfpid(), err,
		    err ? 0ull : m->uaddr);
		if (err == 0) {
			__atomic_fetch_add(&pm_st_umaps, 1, __ATOMIC_RELAXED);
		}
		return err;
	}
	case PMEM_RPMH: {
		struct pmem_rpmh *r = (struct pmem_rpmh *)data;
		r->res[sizeof(r->res) - 1] = 0;
		lck_mtx_unlock(&sweet_pmem_lock);       /* waits up to 100 ms; not under our lock */
		sweet_mark(r->res, r->offset[0], r->value[0]);
		err = sweet_rpmh_write(r->res, r->n, r->offset, r->value);
		printf("SWEET PMEM: rpmh %s %u cmds (%#x=%u ...) -> %d\n", r->res, r->n, r->offset[0], r->value[0], err);
		return err;
	}
	default:
		err = ENOTTY;
	}
	lck_mtx_unlock(&sweet_pmem_lock);
	return err;
}

static const struct cdevsw sweet_pmem_cdevsw = {
	.d_open       = pm_open,
	.d_close      = pm_close,
	.d_read       = pm_read,
	.d_write      = pm_write,
	.d_ioctl      = pm_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = 0,
};

void
sweet_pmem_init(void)
{
	uint32_t on = 0;
	PE_parse_boot_argn("sweetpmem", &on, sizeof(on));
	if (!on) {
		return;
	}
	int major = cdevsw_add(-1, &sweet_pmem_cdevsw);
	if (major < 0) {
		printf("SWEET PMEM: cdevsw_add failed (%d)\n", major);
		return;
	}
	devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "pmem");
	printf("SWEET PMEM: /dev/pmem ready (major %d)\n", major);
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

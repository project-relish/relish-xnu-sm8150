/*
 * SM8150: power an idle core off instead of only stopping its clock (relish81, 2026-12-27).
 *
 * cpu_idle() asks sweet_idle_enter() before its WFI. When nothing is due on this core for a while, the core is handed
 * to the firmware (PSCI CPU_SUSPEND, "rail-pc": the core's supply goes off; OnePlus's sm8150-pm.dtsi has the states and
 * their times). It comes back through the reset vector like a core that is started: sweet_secondary_entry, XNU's
 * own resume_idle_cpu and arm_init_idle_cpu, which calls sweet_idle_resume() here for what XNU takes for granted on
 * Apple's cores: the timer, the interrupt controller's registers in the core and a few system registers.
 *
 * The core's own timer stops with it. The timer that stays on is the memory-mapped one: its one deadline is the
 * earliest of all the cores that are off, its interrupt goes to that core, and whoever takes it wakes the others that
 * are due by an IPI.
 *
 * kern.sweet_idle (bsd/dev/sweet_sleep.c): 0 WFI only, 1 off while the display is off, 2 always.
 */
#include <pexpert/arm64/board_config.h>
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <mach/mach_types.h>
#include <mach/machine.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/misc_protos.h>
#include <arm/cpu_data.h>
#include <arm/cpu_data_internal.h>
#include <arm/caches_internal.h>
#include <arm/machine_routines.h>
#include <arm/misc_protos.h>
#include <arm64/proc_reg.h>
#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>

extern void sweet_secondary_entry(void);
extern int sweet_spi_register(uint32_t intid, void (*fn)(void *arg, uint32_t intid), void *arg);
extern int sweet_gic_enable_spi(uint32_t intid);
extern int sweet_spi_route(uint32_t intid, uint64_t mpidr);
extern void sweet_sgi(uint64_t mpidr);
extern int sweet_display_off;           /* bsd/dev/sweet_keys.c */

boolean_t sweet_idle_enter(cpu_data_t *cdp);
void sweet_idle_resume(cpu_data_t *cdp);
int sweet_idle_setup(void);
int sweet_idle_text(char *buf, unsigned size);

int sweet_idle_mode;                    /* 1 from half a minute after the boot (sweet_keys.c) */
uint32_t sweet_idle_cpus = 0xff;        /* which cores may (kern.sweet_idle_cpus) */
int sweet_kthreads_text(char *buf, unsigned size);
extern void thread_get_thread_name(thread_t th, char *name);
extern int sweet_kstack_pcs(thread_t th, uint64_t *pcs, int max);      /* sweet_kstack.c */

#define SI_CPUS         8u
#define SI_HZ           19200000ull
#define SI_US(us)       ((us) * SI_HZ / 1000000ull)
#define SI_MIN          SI_US(5000)     /* sm8150-pm.dtsi: worth it from 3.9 ms (little) and 4.5 ms (big) */
#define SI_EARLY        SI_US(1000)     /* on again this much before it is due (exit: 0.9 and 1.5 ms) */
#define SI_NEVER        (~0ull)
#define SI_STATE        0x40000004ull   /* PSCI: loses its state, core rail off, nothing for the cluster */
#define PSCI_CPU_SUSPEND 0xC4000001ull

/* the memory-mapped timer (sm8150.dtsi timer@17c20000, frame 0: SPI 6 virtual, SPI 8 physical) */
#define ST_CTL_PA       0x17c20000u
#define ST_FRAME_PA     0x17c21000u

static struct si_cpu {
	uint64_t cval, ctl, cntkctl, tcr, mdscr;
	uint64_t since;                 /* the counter when it went off; 0: it is not */
	uint64_t offs, back, off_ticks, early, soon;
	int64_t  last;                  /* the firmware's last answer when it did not go off */
	uint32_t failed;                /* such answers in a row */
	uint64_t due;                   /* under si_lock: when it has to be on again */
} __attribute__((aligned(128))) si[SI_CPUS];

static vm_offset_t st_frame;
static uint32_t st_cval, st_ctl, st_intid;
static uint64_t st_set = SI_NEVER;      /* under si_lock: the deadline in the timer */
static uint32_t si_lock;
static bool si_ready;
static uint32_t st_fired, st_test, si_stopped;
static vm_offset_t si_entry;

static inline uint64_t
si_now(void)
{
	__builtin_arm_isb(ISB_SY);
	return __builtin_arm_rsr64("CNTVCT_EL0");
}

static inline uint32_t
st_rd(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static inline void
st_wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(st_frame + off) = v;
}

/* interrupts are off everywhere this is taken */
static inline void
si_take(void)
{
	while (__atomic_exchange_n(&si_lock, 1, __ATOMIC_ACQUIRE) != 0) {
		while (__atomic_load_n(&si_lock, __ATOMIC_RELAXED) != 0) {
			__asm__ volatile ("yield");
		}
	}
}

static inline void
si_give(void)
{
	__atomic_store_n(&si_lock, 0, __ATOMIC_RELEASE);
}

static uint64_t
si_mpidr(unsigned cpu)
{
	return ml_get_topology_info()->cpus[cpu].phys_id;
}

/* under si_lock */
static void
st_program(uint64_t when, unsigned cpu)
{
	st_wr(st_ctl, 0);
	st_set = when;
	if (when != SI_NEVER) {
		(void)sweet_spi_route(st_intid, si_mpidr(cpu));
		st_wr(st_cval, (uint32_t)when);
		st_wr(st_cval + 4, (uint32_t)(when >> 32));
		__builtin_arm_dsb(DSB_SY);
		st_wr(st_ctl, 1);
	}
	__builtin_arm_dsb(DSB_SY);
}

static void
st_irq(__unused void *arg, __unused uint32_t intid)
{
	uint32_t wake = 0;
	uint64_t next = SI_NEVER;
	unsigned who = 0;

	st_fired++;
	si_take();
	const uint64_t now = si_now();
	for (unsigned i = 0; i < SI_CPUS; i++) {
		if (si[i].due == SI_NEVER) {
			continue;
		}
		if (si[i].due <= now + SI_US(50)) {
			si[i].due = SI_NEVER;
			wake |= 1u << i;
		} else if (si[i].due < next) {
			next = si[i].due;
			who = i;
		}
	}
	st_program(next, who);
	si_give();
	wake &= ~(1u << cpu_number());
	for (unsigned i = 0; wake != 0; i++, wake >>= 1) {
		if (wake & 1u) {
			sweet_sgi(si_mpidr(i));
		}
	}
}

/* Once, from a thread, at the first kern.sweet_idle other than 0: the timer, tried out. 0: ready. */
int
sweet_idle_setup(void)
{
	static uint32_t begun;
	if (si_ready) {
		return 0;
	}
	if (__atomic_exchange_n(&begun, 1, __ATOMIC_ACQ_REL) != 0) {
		return 16;                      /* EBUSY: being done, or it failed */
	}
	for (unsigned i = 0; i < SI_CPUS; i++) {
		si[i].due = SI_NEVER;
	}
	const vm_offset_t ctl = ml_io_map(ST_CTL_PA, 0x1000);
	st_frame = ml_io_map(ST_FRAME_PA, 0x1000);
	if (ctl == 0 || st_frame == 0) {
		return 12;
	}
	const uint32_t tidr = st_rd(ctl, 0x08);
	*(volatile uint32_t *)(ctl + 0x40) = 0x3f;      /* CNTACR0: all of frame 0 to us, as Linux asks */
	__builtin_arm_dsb(DSB_SY);
	const uint32_t acr = st_rd(ctl, 0x40);
	uint32_t count;
	if ((tidr & 2u) && (acr & 0x12u) == 0x12u) {
		st_cval = 0x30;
		st_ctl = 0x3c;
		st_intid = 32 + 6;
		count = 0x08;
	} else if ((acr & 0x21u) == 0x21u) {
		st_cval = 0x20;
		st_ctl = 0x2c;
		st_intid = 32 + 8;
		count = 0x00;
	} else {
		printf("SWEET IDLE: the shared timer is not ours (frames %#x, access %#x)\n", tidr, acr);
		return 1;
	}
	const uint32_t apart = (uint32_t)si_now() - st_rd(st_frame, count);
	if (apart + (uint32_t)SI_US(1000) > 2u * (uint32_t)SI_US(1000)) {
		printf("SWEET IDLE: the shared timer counts otherwise (%#x apart)\n", apart);
		return 5;
	}
	st_wr(st_ctl, 0);
	if (sweet_spi_register(st_intid, st_irq, NULL) != 0 || sweet_gic_enable_spi(st_intid) != 0) {
		return 6;
	}
	/* does it ring, and on the core that it is sent to? */
	const uint32_t before = st_fired;
	boolean_t on = ml_set_interrupts_enabled(FALSE);
	si_take();
	st_program(si_now() + SI_US(3000), 0);
	si_give();
	(void)ml_set_interrupts_enabled(on);
	delay(20000);
	st_test = st_fired - before;
	if (st_test != 1) {
		printf("SWEET IDLE: the shared timer rang %u times instead of once\n", st_test);
		st_wr(st_ctl, 0);
		return 5;
	}
	si_entry = (vm_offset_t)ml_static_vtop((vm_offset_t)&sweet_secondary_entry);
	printf("SWEET IDLE: ready (%s timer, entry %#llx)\n", st_intid == 38 ? "virtual" : "physical", (uint64_t)si_entry);
	__atomic_store_n(&si_ready, true, __ATOMIC_RELEASE);
	return 0;
}

static int64_t
si_suspend(uint64_t state, uint64_t entry)
{
	register uint64_t x0 __asm__("x0") = PSCI_CPU_SUSPEND;
	register uint64_t x1 __asm__("x1") = state;
	register uint64_t x2 __asm__("x2") = entry;
	register uint64_t x3 __asm__("x3") = 0;
	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : :
	    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "cc", "memory");
	return (int32_t)x0;
}

/*
 * On the idle thread's core, interrupts off. FALSE: not now, do the WFI. TRUE: something was pending already and the
 * firmware came straight back. A core that really went off does not come back here (sweet_idle_resume).
 */
boolean_t
sweet_idle_enter(cpu_data_t *cdp)
{
	const unsigned cpu = (unsigned)cdp->cpu_number;
	const int mode = sweet_idle_mode;

	if (mode == 0 || !si_ready || cpu >= SI_CPUS || !(sweet_idle_cpus & (1u << cpu)) || (mode == 1 && !sweet_display_off) ||
	    cdp->cpu_reset_handler == 0) {
		return FALSE;
	}
	struct si_cpu *c = &si[cpu];
	c->ctl = __builtin_arm_rsr64("CNTV_CTL_EL0");
	c->cval = __builtin_arm_rsr64("CNTV_CVAL_EL0");
	const uint64_t now = si_now();
	uint64_t due = SI_NEVER;
	if ((c->ctl & 3u) == 1u) {              /* on and not masked */
		if ((int64_t)(c->cval - now) < (int64_t)SI_MIN) {
			c->soon++;
			return FALSE;
		}
		due = c->cval - SI_EARLY;
	}
	c->cntkctl = __builtin_arm_rsr64("CNTKCTL_EL1");
	c->tcr = __builtin_arm_rsr64("TCR_EL1");
	c->mdscr = __builtin_arm_rsr64("MDSCR_EL1");
	c->since = now;
	si_take();
	c->due = due;
	if (due < st_set) {
		st_program(due, cpu);
	}
	si_give();
	/* the reset vector reads this with the caches off */
	CleanPoC_DcacheRegion_Force((vm_offset_t)cdp, sizeof(cpu_data_t));
	__builtin_arm_dsb(DSB_SY);
	__builtin_arm_isb(ISB_SY);

	const int64_t r = si_suspend(SI_STATE, si_entry);

	si_take();
	c->due = SI_NEVER;
	si_give();
	c->since = 0;
	c->back++;
	c->last = r;
	if (r == 0) {
		c->failed = 0;
	} else if (++c->failed >= 20) {         /* it will not: this core stays with WFI */
		__atomic_and_fetch(&sweet_idle_cpus, ~(1u << cpu), __ATOMIC_RELAXED);
		si_stopped |= 1u << cpu;
	}
	return r == 0;
}

/* arm_init_idle_cpu: the core has power again, the MMU is on, interrupts are off */
void
sweet_idle_resume(cpu_data_t *cdp)
{
	const unsigned cpu = (unsigned)cdp->cpu_number;
	if (cpu >= SI_CPUS || si[cpu].since == 0) {
		return;
	}
	struct si_cpu *c = &si[cpu];
	if (__builtin_arm_rsr64("TCR_EL1") != c->tcr) {
		__builtin_arm_wsr64("TCR_EL1", c->tcr);
		__builtin_arm_isb(ISB_SY);
		flush_mmu_tlb();
	}
	__builtin_arm_wsr64("CNTKCTL_EL1", c->cntkctl);
	__builtin_arm_wsr64("MDSCR_EL1", c->mdscr);
	/* the deadline before the enable: fiq_context_init turns the timer on next */
	__builtin_arm_wsr64("CNTV_CTL_EL0", 0);
	__builtin_arm_wsr64("CNTV_CVAL_EL0", c->cval);
	__builtin_arm_wsr64("CNTV_CTL_EL0", c->ctl & 3u);
	__builtin_arm_isb(ISB_SY);
	pe_init_fiq();                          /* the interrupt controller's side of this core */

	const uint64_t off = si_now() - c->since;
	c->since = 0;
	c->offs++;
	c->off_ticks += off;
	c->failed = 0;
	if (off < SI_US(3000)) {
		c->early++;
	}
	si_take();
	c->due = SI_NEVER;
	si_give();
}

/* the kernel's own threads and how often each has run: "tid switches name", or where one without a name goes on */
int
sweet_kthreads_text(char *buf, unsigned size)
{
	thread_t th;
	int n = 0;
	char name[MAXTHREADNAMESIZE];
	buf[0] = 0;
	task_lock(kernel_task);
	queue_iterate(&kernel_task->threads, th, thread_t, task_threads) {
		if (n >= (int)size - 160) {
			break;
		}
		name[0] = 0;
		thread_get_thread_name(th, name);
		name[sizeof(name) - 1] = 0;
		if (name[0] != 0) {
			n += scnprintf(buf + n, size - (unsigned)n, "%llu %u %s\n", thread_tid(th), th->c_switch, name);
		} else {
			/* no name: where it waits (from below thread_block; unslid, without the leading fffffff) */
			uint64_t pcs[5];
			const int k = sweet_kstack_pcs(th, pcs, 5);
			n += scnprintf(buf + n, size - (unsigned)n, "%llu %u at", thread_tid(th), th->c_switch);
			for (int i = 1; i < k; i++) {
				n += scnprintf(buf + n, size - (unsigned)n, "-%llx",
				    (unsigned long long)VM_KERNEL_UNSLIDE(pcs[i]) & 0xfffffffffull);
			}
			n += scnprintf(buf + n, size - (unsigned)n, "\n");
		}
	}
	task_unlock(kernel_task);
	return n;
}

int
sweet_idle_text(char *buf, unsigned size)
{
	int n = scnprintf(buf, size, "mode %d ready %d cores %#x (given up %#x) timer rang %u", sweet_idle_mode, si_ready,
	    sweet_idle_cpus, si_stopped, st_fired);
	for (unsigned i = 0; i < SI_CPUS && n < (int)size - 1; i++) {
		n += scnprintf(buf + n, size - (unsigned)n, "\ncpu %u off %llu times %llu ms short %llu, came back %llu (%lld), due soon %llu",
		    i, si[i].offs, si[i].off_ticks / (SI_HZ / 1000), si[i].early, si[i].back, si[i].last, si[i].soon);
	}
	return n;
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

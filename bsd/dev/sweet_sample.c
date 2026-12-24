/*
 * SWEET process sampler: where is a daemon stuck?
 *
 * The phone has no debugger and daemons log nowhere readable. Every
 * interval a kernel thread prints, for each process named in boot-arg
 * sweetsample (comma separated, default "SpringBoard,backboardd"; "-" = off)
 * and for each of its threads, the user pc/lr/sp and a frame-pointer
 * backtrace as "SMP name[pid] tN pc ... lr ... bt ..." (header line with the
 * shared region slide and the main binary's mach header, to symbolicate
 * with tools/sweet-crash.py). A thread blocked in a syscall shows the
 * syscall stub in pc and its caller in lr/bt.
 *
 * First sample 90 s after start, then every 120 s, 40 samples at most.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/proc_internal.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <kern/kalloc.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <arm/cpu_number.h>
#include <arm/thread.h>

extern task_t proc_task(proc_t);
extern int hz;
extern kern_return_t thread_terminate(thread_t);
extern void sweet_sample_start(void);

static char sweet_sample_names[128];

static bool
sweet_sample_wanted(const char *name)
{
	size_t n = strlen(name);
	for (const char *t = sweet_sample_names; *t;) {
		const char *end = strchr(t, ',');
		size_t tl = end ? (size_t)(end - t) : strlen(t);
		if (tl == n && n > 0 && strncmp(t, name, n) == 0) {
			return true;
		}
		if (!end) {
			break;
		}
		t = end + 1;
	}
	return false;
}

extern void sweet_sample_task(const char *name, int pid, task_t task);  /* osfmk/kern/exception.c */

static int
sweet_sample_proc(proc_t p, __unused void *arg)
{
	char name[32];
	proc_name(proc_pid(p), name, sizeof(name));
	if (sweet_sample_wanted(name)) {
		task_t task = proc_task(p);
		if (task != TASK_NULL) {
			sweet_sample_task(name, proc_pid(p), task);
		}
	}
	return PROC_RETURNED;
}

static void
sweet_sample_thread(__unused void *arg, __unused wait_result_t wr)
{
	static int chan;
	if (!PE_parse_boot_argn("sweetsample", sweet_sample_names, sizeof(sweet_sample_names))) {
		strlcpy(sweet_sample_names, "SpringBoard,backboardd", sizeof(sweet_sample_names));
	}
	if (sweet_sample_names[0] == '-') {
		return;
	}
	(void)tsleep(&chan, PZERO, "sweetsmp", 90 * hz);
	for (int i = 0; i < 40; i++) {
		printf("SMP --- sample %d\n", i);
		proc_iterate(PROC_ALLPROCLIST, sweet_sample_proc, NULL, NULL, NULL);
		(void)tsleep(&chan, PZERO, "sweetsmp", 120 * hz);
	}
}

void
sweet_sample_start(void)
{
	thread_t thread;
	if (kernel_thread_start(sweet_sample_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/*
 * 2026-11-26 profiler: where does a process spend its CPU?
 *
 *   sysctl kern.sweet_profile="backboardd 10"     start: sample NAME's running threads every 1 ms for SECS (1-60)
 *   sysctl -n kern.sweet_profile                  "running ..." until done, then the report
 *
 * Each tick takes the user stack of every thread of the process that is on a CPU or waiting for one
 * (osfmk/kern/exception.c sweet_profile_stacks: CPUs running them get an IPI first, so the position is current).
 * The report: the shared region slide, the images outside the shared cache with their load addresses, then the
 * addresses seen most often as the leaf (pc: where the time is spent) and anywhere in the stack (inclusive: which
 * callers it is spent under; return addresses as found, i.e. just after the call). A thread in a system call shows
 * the call's stub as its leaf, so kernel time is charged to the user code that asked for it.
 * tools/sweet-profile.py turns the report into function names. One profile at a time.
 *
 * 2026-11-27: also the most common call chains ("call N LEAF RET1 .. RET5": the leaf and the first five frames
 * above it), so a syscall stub's time (clock traps, mach_msg, madvise) shows who asked for it.
 */
#define PROF_SLOTS      8192u           /* per table, power of two */
#define PROF_THREADS    64
#define PROF_DEPTH      24
#define PROF_TOP        300
#define PROF_CHAIN      6               /* call chain: leaf + 5 frames */
#define PROF_CHAIN_TOP  200
#define PROF_REPORT     (128u << 10)
#define PROF_CACHE_LO   0x180000000ull  /* shared cache range before the slide (tools/sweet-crash.py) */
#define PROF_CACHE_HI   0x300000000ull
#define PROF_VA_MASK    0x0000007fffffffffull
#define KPROF_CPUS      8
#define KPROF_SLOTS     1024
#define KPROF_TOP       12

/* 2026-11-27: the EL0 vector's clock-trap shortcut (osfmk/arm64/locore.s), 0 = every clock trap the long way */
extern int sweet_fast_abstime;
SYSCTL_INT(_kern, OID_AUTO, sweet_fast_abstime, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_fast_abstime, 0,
    "1: mach_absolute_time / mach_continuous_time traps answered at the exception vector");

/* 2026-12-24: 24 MHz mach timebase on the 19.2 MHz counter (osfmk/arm64/machine_routines.c) */
extern int sweet_tb24;
SYSCTL_INT(_kern, OID_AUTO, sweet_tb24, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_tb24, 0, "1: 24 MHz mach timebase");
extern unsigned sweet_tb24_traps;
SYSCTL_UINT(_kern, OID_AUTO, sweet_tb24_traps, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_tb24_traps, 0,
    "user reads of CNTVCT/CNTFRQ answered by the kernel");
extern int sweet_tb_user_get(void);
extern void sweet_tb_user_set(int on);
static int
sysctl_sweet_tb_user(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int v = sweet_tb_user_get();
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err == 0 && req->newptr) {
		sweet_tb_user_set(v != 0);
	}
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_tb_user, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_tb_user,
    "I", "1: the patched mach_absolute_time scales the counter itself, 0: it traps");

extern int sweet_profile_stacks(task_t task, uint64_t *out, int max_threads, int depth);
extern int sweet_profile_images(task_t task, uint64_t cache_lo, uint64_t cache_hi, char *s, int cap);
extern void sweet_profile_task_info(task_t task, uint64_t *slide, uint64_t *mh);

struct prof_slot {
	uint64_t a;
	uint32_t n, pad;
};

struct prof_chain {
	uint64_t a[PROF_CHAIN];
	uint32_t n, pad;
};

static int prof_running;                /* 1 while a profile thread runs */
static char *prof_report;               /* the last report (PROF_REPORT bytes), kept until the next profile */
static char prof_name[32];
static int prof_pid, prof_secs;
static uint64_t prof_slide, prof_mh;

/* IRQ-side, allocation-free per-CPU histogram of interrupted kernel PCs/LRs. */
struct kprof_slot { uint64_t pc, lr; uint32_t timer, ipi, other; };
static struct kprof_slot kprof[KPROF_CPUS][KPROF_SLOTS];
static uint64_t kprof_samples[KPROF_CPUS][3];
static volatile int prof_kernel;

void
sweet_profile_kernel_irq(const arm_saved_state_t *state, int is_timer, int is_ipi)
{
	if (!__atomic_load_n(&prof_kernel, __ATOMIC_RELAXED) || state == NULL ||
	    ((get_saved_state_cpsr(state) & 0xf) == 0)) { /* PSTATE.M[3:0] == EL0t */
		return;
	}
	int cpu = cpu_number();
	if (cpu < 0 || cpu >= KPROF_CPUS) return;
	uint64_t pc = get_saved_state_pc(state) & PROF_VA_MASK;
	uint64_t lr = get_saved_state_lr(state) & PROF_VA_MASK;
	if (!pc) return;
	unsigned kind = is_timer ? 0 : (is_ipi ? 1 : 2);
	__atomic_fetch_add(&kprof_samples[cpu][kind], 1, __ATOMIC_RELAXED);
	uint32_t h = (uint32_t)(((pc >> 2) ^ (lr >> 4) ^ (pc >> 17)) & (KPROF_SLOTS - 1));
	for (uint32_t i = 0; i < KPROF_SLOTS; i++) {
		struct kprof_slot *s = &kprof[cpu][(h + i) & (KPROF_SLOTS - 1)];
		uint64_t seen = __atomic_load_n(&s->pc, __ATOMIC_RELAXED);
		if (seen == pc && s->lr == lr) {
			if (kind == 0) __atomic_fetch_add(&s->timer, 1, __ATOMIC_RELAXED);
			else if (kind == 1) __atomic_fetch_add(&s->ipi, 1, __ATOMIC_RELAXED);
			else __atomic_fetch_add(&s->other, 1, __ATOMIC_RELAXED);
			return;
		}
		if (seen == 0 && __sync_bool_compare_and_swap(&s->pc, 0, UINT64_MAX)) {
			s->lr = lr;
			if (kind == 0) s->timer = 1;
			else if (kind == 1) s->ipi = 1;
			else s->other = 1;
			__atomic_store_n(&s->pc, pc, __ATOMIC_RELEASE);
			return;
		}
	}
}

static int
kprof_report(char *out, int cap)
{
	int n = snprintf(out, cap, "kernel interrupt samples (per CPU, interrupted kernel PC and LR)\n");
	for (int cpu = 0; cpu < KPROF_CPUS && n < cap - 256; cpu++) {
		uint64_t *c = kprof_samples[cpu];
		n += snprintf(out + n, cap - n, "cpu %d timer %llu ipi %llu other %llu\\n", cpu,
		    c[0], c[1], c[2]);
		int chosen[KPROF_TOP];
		for (int i = 0; i < KPROF_TOP; i++) chosen[i] = -1;
		for (int rank = 0; rank < KPROF_TOP && n < cap - 96; rank++) {
			int best = -1; uint64_t best_count = 0;
			for (int i = 0; i < KPROF_SLOTS; i++) {
				struct kprof_slot *s = &kprof[cpu][i];
				uint64_t pc = __atomic_load_n(&s->pc, __ATOMIC_ACQUIRE);
				if (!pc || pc == UINT64_MAX) continue;
				uint64_t count = (uint64_t)s->timer + s->ipi + s->other;
				bool already = false;
				for (int j = 0; j < rank; j++) if (chosen[j] == i) already = true;
				if (!already && count > best_count) { best = i; best_count = count; }
			}
			if (best < 0) break;
			chosen[rank] = best;
			struct kprof_slot *s = &kprof[cpu][best];
			n += snprintf(out + n, cap - n, "  %llu pc 0x%llx lr 0x%llx (timer %u ipi %u other %u)\n",
			    best_count, s->pc, s->lr, s->timer, s->ipi, s->other);
		}
	}
	return n;
}

static bool
prof_add(struct prof_slot *t, uint64_t a, uint32_t *dropped)
{
	uint32_t h = (uint32_t)((a * 0x9E3779B97F4A7C15ull) >> 51);    /* 13 bits */
	for (uint32_t i = 0; i < PROF_SLOTS; i++) {
		struct prof_slot *s = &t[(h + i) & (PROF_SLOTS - 1)];
		if (s->a == a) {
			s->n++;
			return true;
		}
		if (s->a == 0) {
			s->a = a;
			s->n = 1;
			return true;
		}
	}
	(*dropped)++;
	return false;
}

static void
prof_add_chain(struct prof_chain *t, const uint64_t *f, uint32_t *dropped)
{
	uint64_t k[PROF_CHAIN], h64 = 0;
	for (int i = 0; i < PROF_CHAIN; i++) {
		k[i] = (i == 0 || k[i - 1]) ? (f[i] & PROF_VA_MASK) : 0;
		h64 = (h64 ^ k[i]) * 0x9E3779B97F4A7C15ull;
	}
	uint32_t h = (uint32_t)(h64 >> 51);
	for (uint32_t i = 0; i < PROF_SLOTS; i++) {
		struct prof_chain *s = &t[(h + i) & (PROF_SLOTS - 1)];
		if (s->n && memcmp(s->a, k, sizeof(k)) == 0) {
			s->n++;
			return;
		}
		if (s->n == 0) {
			memcpy(s->a, k, sizeof(k));
			s->n = 1;
			return;
		}
	}
	(*dropped)++;
}

static int
prof_top_chains(struct prof_chain *t, char *s, int cap)
{
	int n = 0;
	for (int k = 0; k < PROF_CHAIN_TOP && n < cap - 160; k++) {
		struct prof_chain *best = NULL;
		for (uint32_t i = 0; i < PROF_SLOTS; i++) {
			if (t[i].n && (best == NULL || t[i].n > best->n)) {
				best = &t[i];
			}
		}
		if (best == NULL) {
			break;
		}
		n += snprintf(s + n, cap - n, "call %u", best->n);
		for (int i = 0; i < PROF_CHAIN && n < cap - 24; i++) {
			n += snprintf(s + n, cap - n, " 0x%llx", best->a[i]);
		}
		n += snprintf(s + n, cap - n, "\n");
		best->n = 0;
	}
	return n;
}

/* The PROF_TOP biggest counts of t as "tag COUNT ADDR" lines (empties t). */
static int
prof_top(struct prof_slot *t, const char *tag, char *s, int cap)
{
	int n = 0;
	for (int k = 0; k < PROF_TOP && n < cap - 64; k++) {
		struct prof_slot *best = NULL;
		for (uint32_t i = 0; i < PROF_SLOTS; i++) {
			if (t[i].n && (best == NULL || t[i].n > best->n)) {
				best = &t[i];
			}
		}
		if (best == NULL) {
			break;
		}
		n += snprintf(s + n, cap - n, "%s %u 0x%llx\n", tag, best->n, best->a);
		best->n = 0;
	}
	return n;
}

static void
prof_wait_ms(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&prof_running, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
sweet_profile_thread(void *arg, __unused wait_result_t wr)
{
	task_t task = (task_t)arg;
	if (__atomic_load_n(&prof_kernel, __ATOMIC_ACQUIRE)) {
		uint64_t begin = mach_absolute_time(), end, now, ns;
		clock_interval_to_deadline((uint32_t)prof_secs * 1000u, NSEC_PER_MSEC, &end);
		while ((now = mach_absolute_time()) < end) prof_wait_ms(1);
		__atomic_store_n(&prof_kernel, 0, __ATOMIC_RELEASE);
		absolutetime_to_nanoseconds(mach_absolute_time() - begin, &ns);
		char *r = kalloc_data(PROF_REPORT, Z_WAITOK | Z_ZERO);
		if (r) {
			int n = snprintf(r, PROF_REPORT, "kernel_task interrupt-PC profile %llu ms\n", ns / 1000000);
			n += kprof_report(r + n, (int)PROF_REPORT - n);
			printf("SWEET PROFILE: kernel_task done: %llu ms, report %d bytes (sysctl -n kern.sweet_profile)\n",
			    ns / 1000000, n);
		}
		char *old = prof_report;
		prof_report = r;
		if (old) kfree_data(old, PROF_REPORT);
		__atomic_store_n(&prof_running, 0, __ATOMIC_RELEASE);
		(void)thread_terminate(current_thread());
		thread_block(THREAD_CONTINUE_NULL);
		return;
	}
	size_t table = PROF_SLOTS * sizeof(struct prof_slot), stacks = PROF_THREADS * PROF_DEPTH * sizeof(uint64_t);
	struct prof_slot *leaf = kalloc_data(table, Z_WAITOK | Z_ZERO), *incl = kalloc_data(table, Z_WAITOK | Z_ZERO);
	size_t ctable = PROF_SLOTS * sizeof(struct prof_chain);
	struct prof_chain *chains = kalloc_data(ctable, Z_WAITOK | Z_ZERO);
	uint64_t *st = kalloc_data(stacks, Z_WAITOK | Z_ZERO);
	char *r = kalloc_data(PROF_REPORT, Z_WAITOK | Z_ZERO);
	uint64_t ticks = 0, samples = 0, begin = mach_absolute_time(), end, now, ns;
	uint32_t dropped = 0, maxrun = 0;

	clock_interval_to_deadline((uint32_t)prof_secs * 1000u, NSEC_PER_MSEC, &end);
	if (leaf && incl && chains && st && r) {
		while ((now = mach_absolute_time()) < end) {
			int nt = sweet_profile_stacks(task, st, PROF_THREADS, PROF_DEPTH);
			ticks++;
			samples += (uint64_t)nt;
			if ((uint32_t)nt > maxrun) {
				maxrun = (uint32_t)nt;
			}
			for (int t = 0; t < nt; t++) {
				uint64_t *f = st + (size_t)t * PROF_DEPTH, seen[PROF_DEPTH];
				int ns_ = 0;
				if (f[0] == 0) {
					continue;
				}
				prof_add(leaf, f[0] & PROF_VA_MASK, &dropped);
				prof_add_chain(chains, f, &dropped);
				for (int i = 0; i < PROF_DEPTH && f[i] != 0; i++) {
					uint64_t a = f[i] & PROF_VA_MASK;
					bool dup = false;
					for (int j = 0; j < ns_; j++) {
						dup = dup || seen[j] == a;
					}
					if (!dup) {
						seen[ns_++] = a;
						prof_add(incl, a, &dropped);
					}
				}
			}
			prof_wait_ms(1);
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - begin, &ns);
		int n = snprintf(r, PROF_REPORT, "profile %s[%d] %llu ms, %llu ticks, %llu thread samples (%llu.%02llu threads "
		    "running per tick on average, %u at most), %u dropped\nslide 0x%llx mh 0x%llx\n", prof_name, prof_pid,
		    ns / 1000000, ticks, samples, ticks ? samples / ticks : 0, ticks ? (samples * 100 / ticks) % 100 : 0,
		    maxrun, dropped, prof_slide, prof_mh);
		n += sweet_profile_images(task, PROF_CACHE_LO + prof_slide, PROF_CACHE_HI + prof_slide, r + n,
		    (int)PROF_REPORT / 4);
		n += prof_top(leaf, "leaf", r + n, (int)PROF_REPORT - n);
		n += prof_top(incl, "incl", r + n, (int)PROF_REPORT - n);
		n += prof_top_chains(chains, r + n, (int)PROF_REPORT - n);
		printf("SWEET PROFILE: %s[%d] done: %llu ticks, %llu samples, report %d bytes (sysctl -n kern.sweet_profile)\n",
		    prof_name, prof_pid, ticks, samples, n);
	} else {
		if (r) {
			snprintf(r, PROF_REPORT, "profile %s: out of memory\n", prof_name);
		}
	}
	task_deallocate(task);
	if (leaf) {
		kfree_data(leaf, table);
	}
	if (incl) {
		kfree_data(incl, table);
	}
	if (chains) {
		kfree_data(chains, ctable);
	}
	if (st) {
		kfree_data(st, stacks);
	}
	char *old = prof_report;
	prof_report = r;
	if (old) {
		kfree_data(old, PROF_REPORT);
	}
	__atomic_store_n(&prof_running, 0, __ATOMIC_RELEASE);
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

static int prof_found_pid;

static int
prof_find(proc_t p, void *arg)
{
	char name[32];
	proc_name(proc_pid(p), name, sizeof(name));
	if (prof_found_pid == 0 && strcmp(name, (const char *)arg) == 0) {
		prof_found_pid = proc_pid(p);
	}
	return PROC_RETURNED;
}

static int
sweet_profile_start(const char *cmd)
{
	char name[32] = "";
	int secs = 10, i = 0;
	while (*cmd == ' ') {
		cmd++;
	}
	while (*cmd && *cmd != ' ' && i < (int)sizeof(name) - 1) {
		name[i++] = *cmd++;
	}
	name[i] = 0;
	while (*cmd == ' ') {
		cmd++;
	}
	if (*cmd) {
		secs = 0;
		while (*cmd >= '0' && *cmd <= '9') {
			secs = secs * 10 + (*cmd++ - '0');
		}
	}
	if (name[0] == 0 || secs < 1 || secs > 60) {
		return EINVAL;
	}
	if (__atomic_exchange_n(&prof_running, 1, __ATOMIC_ACQ_REL)) {
		return EBUSY;
	}
	bool kernel_mode = strcmp(name, "kernel_task") == 0;
	prof_found_pid = 0;
	proc_t p = PROC_NULL;
	task_t task = TASK_NULL;
	if (!kernel_mode) {
		proc_iterate(PROC_ALLPROCLIST, prof_find, name, NULL, NULL);
		p = prof_found_pid ? proc_find(prof_found_pid) : PROC_NULL;
		task = p != PROC_NULL ? proc_task(p) : TASK_NULL;
		if (task == TASK_NULL) {
			if (p != PROC_NULL) proc_rele(p);
			__atomic_store_n(&prof_running, 0, __ATOMIC_RELEASE);
			return ESRCH;
		}
		task_reference(task);
		proc_rele(p);
	}
	strlcpy(prof_name, name, sizeof(prof_name));
	prof_pid = kernel_mode ? 0 : prof_found_pid;
	prof_secs = secs;
	if (kernel_mode) {
		bzero(kprof, sizeof(kprof));
		bzero(kprof_samples, sizeof(kprof_samples));
		prof_slide = prof_mh = 0;
		__atomic_store_n(&prof_kernel, 1, __ATOMIC_RELEASE);
	} else {
		sweet_profile_task_info(task, &prof_slide, &prof_mh);
	}
	thread_t thread;
	if (kernel_thread_start(sweet_profile_thread, task, &thread) != KERN_SUCCESS) {
		if (task) task_deallocate(task);
		__atomic_store_n(&prof_kernel, 0, __ATOMIC_RELEASE);
		__atomic_store_n(&prof_running, 0, __ATOMIC_RELEASE);
		return ENOMEM;
	}
	thread_deallocate(thread);
	printf("SWEET PROFILE: %s%s for %d s\n", prof_name, kernel_mode ? " interrupt-PC" : "", secs);
	return 0;
}

static int
sysctl_sweet_profile(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	if (req->newptr != USER_ADDR_NULL) {
		char cmd[64];
		if (req->newlen == 0 || req->newlen >= sizeof(cmd)) {
			return EINVAL;
		}
		int error = SYSCTL_IN(req, cmd, req->newlen);
		if (error) {
			return error;
		}
		cmd[req->newlen] = 0;
		return sweet_profile_start(cmd);
	}
	if (__atomic_load_n(&prof_running, __ATOMIC_ACQUIRE) || prof_report == NULL) {
		char s[160];
		if (prof_running) {
			snprintf(s, sizeof(s), "running: %s[%d] for %d s\n", prof_name, prof_pid, prof_secs);
		} else {
			strlcpy(s, "no profile yet: sysctl kern.sweet_profile=\"backboardd 10\"\n", sizeof(s));
		}
		return SYSCTL_OUT(req, s, strlen(s) + 1);
	}
	return SYSCTL_OUT(req, prof_report, strlen(prof_report) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_profile, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_profile,
    "A", "sampling profiler: write \"NAME SECS\", read the report");


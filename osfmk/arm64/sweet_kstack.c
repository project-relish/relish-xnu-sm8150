/*
 * SWEET (2026-12-07): blocked-thread stack watcher for the APFS write test (boot-arg sweetapfstest=1).
 *
 * umount of the APFS test volume hangs in state U with no I/O pending. iOS here has no sysctl binary or
 * stackshot tooling, so every 10 s this thread walks all threads and prints, once per change, the kernel
 * stack of each waiting thread that either belongs to umount / mount_apfs / sync / fsck_apfs, or has a
 * frame inside the prelinked kext text (APFS, corecrypto, ...). The lines go to the console log, which
 * the sweetlog ring writes to the ios27 partition.
 */
#include <pexpert/arm64/board_config.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <kern/thread.h>
#include <kern/task.h>
#include <kern/processor.h>
#include <kern/queue.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <kern/misc_protos.h>
#include <kern/cpu_number.h>
#include <kern/cpu_data.h>
#include <kern/clock.h>
#include <arm/cpu_data.h>
#include <arm/cpu_data_internal.h>

#if defined(SWEET) /* 2026-12-08: macOS on SWEET roots on APFS like iOS */

extern vm_offset_t segPRELINKTEXTB;
extern unsigned long segSizePRELINKTEXT;
extern char *proc_name_address(void *p);
extern int proc_pid(void *p);

#define SKS_FRAMES   28
#define SKS_SEEN     256

static struct { uint64_t tid; uint64_t sig; } sks_seen[SKS_SEEN];
static uint32_t sks_pass;

static bool
sks_in_kext(uint64_t pc)
{
	return segSizePRELINKTEXT && pc >= segPRELINKTEXTB && pc < segPRELINKTEXTB + segSizePRELINKTEXT;
}

static uint64_t
sks_strip(uint64_t v)
{
#if __has_feature(ptrauth_calls)
	return (uint64_t)ptrauth_strip((void *)v, ptrauth_key_return_address);
#else
	return v;
#endif
}

static int
sks_walk(thread_t th, uint64_t *pcs)
{
	int n = 0;
	vm_offset_t lo = th->kernel_stack, hi = lo + kernel_stack_size;
	if (!lo) {
		return 0;
	}
	arm_kernel_saved_state_t ss;
	vm_offset_t ksp = (vm_offset_t)thread_get_kernel_state(th);
	if (ksp < lo || ksp >= hi || ml_nofault_copy(ksp, (vm_offset_t)&ss, sizeof(ss)) != sizeof(ss)) {
		return 0;
	}
	pcs[n++] = sks_strip(ss.lr);
	uint64_t fp = sks_strip(ss.fp);
	while (n < SKS_FRAMES && fp >= lo && fp + 16 <= hi && (fp & 7) == 0) {
		uint64_t fr[2];
		if (ml_nofault_copy((vm_offset_t)fp, (vm_offset_t)fr, sizeof(fr)) != sizeof(fr)) {
			break;
		}
		uint64_t pc = sks_strip(fr[1]);
		if (!pc) {
			break;
		}
		pcs[n++] = pc;
		uint64_t next = sks_strip(fr[0]);
		if (next <= fp) {
			break;
		}
		fp = next;
	}
	return n;
}

/* the first MAX return addresses of a thread that waits (0: it runs, or has no stack) */
int sweet_kstack_pcs(thread_t th, uint64_t *pcs, int max);
int
sweet_kstack_pcs(thread_t th, uint64_t *pcs, int max)
{
	uint64_t all[SKS_FRAMES];
	int n = sks_walk(th, all);
	n = n < max ? n : max;
	for (int i = 0; i < n; i++) {
		pcs[i] = all[i];
	}
	return n;
}

static bool
sks_eq(const char *a, const char *b)
{
	while (*a && *a == *b) {
		a++; b++;
	}
	return *a == *b;
}

static bool
sks_interesting_name(const char *name)
{
	return name && (sks_eq(name, "umount") || sks_eq(name, "mount_apfs") || sks_eq(name, "sync") ||
	       sks_eq(name, "fsck_apfs") || sks_eq(name, "apfsd"));
}

static bool
sks_changed(uint64_t tid, uint64_t sig)
{
	int freeslot = -1;
	for (int i = 0; i < SKS_SEEN; i++) {
		if (sks_seen[i].tid == tid) {
			if (sks_seen[i].sig == sig) {
				return false;
			}
			sks_seen[i].sig = sig;
			return true;
		}
		if (freeslot < 0 && sks_seen[i].tid == 0) {
			freeslot = i;
		}
	}
	if (freeslot < 0) {
		freeslot = (int)(sig % SKS_SEEN);
	}
	sks_seen[freeslot].tid = tid;
	sks_seen[freeslot].sig = sig;
	return true;
}

static void
sks_scan(void)
{
	static uint64_t pcs[SKS_FRAMES];
	static char line[600];
	thread_t th;
	int printed = 0;

	sks_pass++;
	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&threads, th, thread_t, threads) {
		if (th == current_thread() || printed >= 8) {
			continue;
		}
		int state = th->state;
		/* 2026-12-07: running threads too (their saved stack is where they last blocked or were switched out):
		 * the APFS root mount showed no waiting thread at all */
		if ((state & (TH_TERMINATE | TH_IDLE)) || th->kernel_stack == 0) {
			continue;
		}
		task_t task = get_threadtask(th);
		void *p = task ? get_bsdtask_info(task) : NULL;
		const char *name = p ? proc_name_address(p) : "kernel_task";
		int n = sks_walk(th, pcs);
		bool kext = false;
		for (int i = 0; i < n; i++) {
			kext |= sks_in_kext(pcs[i]);
		}
		if (!kext && !sks_interesting_name(name)) {
			continue;
		}
		uint64_t sig = (uint64_t)th->wait_event * 31 + (uint64_t)state;
		for (int i = 0; i < n; i++) {
			sig = sig * 1099511628211ULL + pcs[i];
		}
		uint64_t tid = thread_tid(th);
		/* 2026-12-07: unchanged stacks are printed again every 3rd pass (30 s), so they stay on the -v screen */
		if (!sks_changed(tid, sig) && (sks_pass % 3) != 0) {
			continue;
		}
		int len = snprintf(line, sizeof(line),
		    "SWEET KSTACK #%u tid %llu pid %d %s st 0x%x pri %d ev 0x%llx hint %u cont 0x%llx:",
		    sks_pass, tid, p ? proc_pid(p) : 0, name, state, th->sched_pri,
		    (uint64_t)th->wait_event, (unsigned)th->block_hint,
		    sks_strip((uint64_t)th->continuation));
		for (int i = 0; i < n && len < (int)sizeof(line) - 24; i++) {
			len += snprintf(line + len, sizeof(line) - len, " %s%llx", sks_in_kext(pcs[i]) ? "K" : "", pcs[i]);
		}
		printf("%s\n", line);
		printed++;
	}
	lck_mtx_unlock(&tasks_threads_lock);
}

/*
 * 2026-12-07: one thread's saved kernel stack on one console line, for the repeating root status
 * (bsd/dev/sweet_ufs.c): the thread that runs IOFindBSDRoot + vfs_mountroot.
 */
void sweet_kstack_print_thread(thread_t th, const char *tag);
void
sweet_kstack_print_thread(thread_t th, const char *tag)
{
	static uint64_t pcs[SKS_FRAMES];
	static char line[600];
	if (th == NULL || th == current_thread()) {
		return;
	}
	int n = sks_walk(th, pcs);
	int len = snprintf(line, sizeof(line), "%s st 0x%x ev 0x%llx:", tag, th->state, (uint64_t)th->wait_event);
	for (int i = 0; i < n && len < (int)sizeof(line) - 24; i++) {
		len += snprintf(line + len, sizeof(line) - len, " %s%llx", sks_in_kext(pcs[i]) ? "K" : "", pcs[i]);
	}
	printf("%s\n", line);
}

/*
 * 2026-12-07: running-thread sampler. The APFS root mount thread stays TH_RUN with an unchanging saved
 * stack (machine_switch_context), so its real position is only visible while it is on a CPU. Send an
 * xcall IPI to every other CPU; the CPU that is running the target records the interrupted pc/lr and
 * the fp chain from cpu_int_state. A CPU that never answers has interrupts masked.
 */
#define SKS_SFRAMES 10
/*
 * relish59, for the slow-frame recorder (bsd/dev/sweet_hitch.c): what TASK's main thread and thread swap_tid are blocked on in
 * the kernel, as "K tid hint event pc..." lines (unslid) into s. Returns the length written.
 */
int sweet_hitch_blocked(task_t task, uint32_t swap_tid, char *s, int cap);
int
sweet_hitch_blocked(task_t task, uint32_t swap_tid, char *s, int cap)
{
	static uint64_t pcs[SKS_FRAMES];
	thread_t th;
	int len = 0;
	bool first = true;

	task_lock(task);
	queue_iterate(&task->threads, th, thread_t, task_threads) {
		const bool want = first || (uint32_t)thread_tid(th) == swap_tid;
		first = false;
		if (!want || (th->state & TH_WAIT) == 0) {
			continue;
		}
		const int n = sks_walk(th, pcs);
		if (n == 0 || len > cap - 60) {
			continue;       /* waiting with no kernel stack: a message, nothing to explain */
		}
		len += scnprintf(s + len, (size_t)(cap - len), "K %u %u 0x%llx", (uint32_t)thread_tid(th), th->block_hint,
		    (uint64_t)VM_KERNEL_UNSLIDE_OR_PERM(th->wait_event));
		for (int i = 0; i < n && i < 16; i++) {
			len += scnprintf(s + len, (size_t)(cap - len), " %llx", (uint64_t)VM_KERNEL_UNSLIDE(pcs[i]));
		}
		len += scnprintf(s + len, (size_t)(cap - len), "\n");
	}
	task_unlock(task);
	return len;
}

/* the name of kernel thread TID, "" if it has none or is gone; b holds MAXTHREADNAMESIZE */
void sweet_hitch_kname(uint32_t tid, char *b);
void
sweet_hitch_kname(uint32_t tid, char *b)
{
	thread_t th;
	b[0] = 0;
	task_lock(kernel_task);
	queue_iterate(&kernel_task->threads, th, thread_t, task_threads) {
		if ((uint32_t)thread_tid(th) == tid) {
			thread_get_thread_name(th, b);
			break;
		}
	}
	task_unlock(kernel_task);
}

static struct sks_cpu {
	volatile uint32_t done;
	uint32_t hit, n;
	uint64_t pc, lr, fp, frames[SKS_SFRAMES];
} sks_cpu[MAX_CPUS];
static thread_t volatile sks_target;
static int sks_dummy = 1;

static void
sks_sample_cb(__unused void *arg)
{
	int cpu = cpu_number();
	if (cpu < 0 || cpu >= MAX_CPUS) {
		return;
	}
	struct sks_cpu *s = &sks_cpu[cpu];
	thread_t th = current_thread();
	if (th == sks_target) {
		const arm_saved_state_t *st = (const arm_saved_state_t *)getCpuDatap()->cpu_int_state;
		if (st) {
			s->pc = sks_strip(get_saved_state_pc(st));
			s->lr = sks_strip(get_saved_state_lr(st));
			s->fp = get_saved_state_fp(st);
			uint64_t fp = s->fp;
			vm_offset_t lo = th->kernel_stack, hi = lo + kernel_stack_size;
			uint32_t n = 0;
			while (n < SKS_SFRAMES && fp >= lo && fp + 16 <= hi && (fp & 7) == 0) {
				uint64_t fr[2];
				if (ml_nofault_copy((vm_offset_t)fp, (vm_offset_t)fr, sizeof(fr)) != sizeof(fr)) {
					break;
				}
				uint64_t pc = sks_strip(fr[1]);
				if (!pc) {
					break;
				}
				s->frames[n++] = pc;
				if (fr[0] <= fp) {
					break;
				}
				fp = fr[0];
			}
			s->n = n;
		}
		s->hit = 1;
	}
	os_atomic_store(&s->done, 1, release);
}

/* Returns the number of console lines printed. */
int sweet_kstack_sample_running(thread_t th, const char *tag);
int
sweet_kstack_sample_running(thread_t th, const char *tag)
{
	static char line[600];
	int lines = 0;
	if (th == NULL || th == current_thread()) {
		return 0;
	}
	int maxcpu = ml_get_max_cpu_number() + 1;
	if (maxcpu > MAX_CPUS) {
		maxcpu = MAX_CPUS;
	}
	uint32_t sent = 0;
	__builtin_memset(sks_cpu, 0, sizeof(sks_cpu));
	sks_target = th;
	disable_preemption();
	int self = cpu_number();
	uint32_t busy = 0;
	for (int c = 0; c < maxcpu; c++) {
		cpu_data_t *cd = CpuDataEntries[c].cpu_data_vaddr;
		if (c == self || cd == NULL) {
			continue;
		}
		/*
		 * v7 panicked ("CPU has failed to respond to cross-call"): a CPU that never took the previous
		 * sample's IPI still has SIGPxcall pending, and a second cpu_xcall to it spins to the timeout.
		 * Such a CPU runs with interrupts masked: report it as BUSY and leave it alone.
		 */
		if (cd->cpu_signal & SIGPxcall) {
			busy |= 1u << c;
			continue;
		}
		if (cpu_xcall(c, sks_sample_cb, &sks_dummy) == KERN_SUCCESS) {
			sent |= 1u << c;
		}
	}
	enable_preemption();
	for (int i = 0; i < 200; i++) {          /* up to 200 ms */
		uint32_t pending = 0;
		for (int c = 0; c < maxcpu; c++) {
			if ((sent & (1u << c)) && !os_atomic_load(&sks_cpu[c].done, acquire)) {
				pending |= 1u << c;
			}
		}
		if (!pending) {
			break;
		}
		delay(1000);
	}
	/* where the scheduler thinks the thread is */
	int oncpu = -1;
	for (int c = 0; c < maxcpu; c++) {
		processor_t pr = cpu_to_processor(c);
		if (pr && pr->active_thread == th) {
			oncpu = c;
		}
	}
	/* unlocked read: thread_get_runq() asserts the thread lock (v8 panicked "Lock not owned" here) */
	processor_t rq = os_atomic_load(&th->__runq.runq, relaxed);
	processor_t lp = th->last_processor;
	uint32_t noans = 0;
	for (int c = 0; c < maxcpu; c++) {
		if ((sent & (1u << c)) && !sks_cpu[c].done) {
			noans |= 1u << c;
		}
	}
	printf("%s: st 0x%x pri %d oncpu %d runq %d lastcpu %d self %d sent 0x%x NOANSWER 0x%x BUSY 0x%x\n", tag,
	    th->state, th->sched_pri, oncpu, rq ? rq->cpu_id : -1, lp ? lp->cpu_id : -1, self, sent, noans, busy);
	lines++;
	for (int c = 0; c < maxcpu; c++) {
		struct sks_cpu *s = &sks_cpu[c];
		if (!s->hit) {
			continue;
		}
		int len = snprintf(line, sizeof(line), "%s cpu%d pc %s%llx lr %s%llx fp %llx:", tag, c,
		    sks_in_kext(s->pc) ? "K" : "", s->pc, sks_in_kext(s->lr) ? "K" : "", s->lr, s->fp);
		for (uint32_t i = 0; i < s->n && len < (int)sizeof(line) - 24; i++) {
			len += snprintf(line + len, sizeof(line) - len, " %s%llx", sks_in_kext(s->frames[i]) ? "K" : "", s->frames[i]);
		}
		printf("%s\n", line);
		lines++;
	}
	sks_target = NULL;
	return lines;
}

/*
 * 2026-12-07: live stack scan. A thread spinning with interrupts masked can't be sampled by IPI, but its
 * kernel stack is plain memory: find the lowest address in the stack that starts a chain of >= 4 frame
 * records (fp up the stack, lr in kernel or kext text) and print that chain. Deeper stale frames can
 * show up at the leaf end; the chain joins the live one where the frames are still in use.
 */
static bool
sks_is_code(uint64_t pc)
{
	return (pc >= vm_kernel_stext && pc < vm_kernel_etext) || sks_in_kext(pc);
}

int sweet_kstack_scan_live(thread_t th, const char *tag);
int
sweet_kstack_scan_live(thread_t th, const char *tag)
{
	static char line[600];
	static uint64_t pcs[SKS_FRAMES];
	if (th == NULL || th->kernel_stack == 0) {
		return 0;
	}
	vm_offset_t lo = th->kernel_stack, hi = lo + kernel_stack_size;
	for (vm_offset_t a = lo; a + 16 <= hi; a += 8) {
		uint64_t fp = a;
		int n = 0;
		while (n < SKS_FRAMES && fp >= lo && fp + 16 <= hi && (fp & 7) == 0) {
			uint64_t fr[2];
			if (ml_nofault_copy((vm_offset_t)fp, (vm_offset_t)fr, sizeof(fr)) != sizeof(fr)) {
				break;
			}
			uint64_t pc = sks_strip(fr[1]);
			if (!sks_is_code(pc)) {
				break;
			}
			pcs[n++] = pc;
			uint64_t next = sks_strip(fr[0]);
			if (next <= fp) {
				break;
			}
			fp = next;
		}
		if (n < 4) {
			continue;
		}
		int len = snprintf(line, sizeof(line), "%s depth 0x%lx:", tag, (unsigned long)(hi - a));
		for (int i = 0; i < n && len < (int)sizeof(line) - 24; i++) {
			len += snprintf(line + len, sizeof(line) - len, " %s%llx", sks_in_kext(pcs[i]) ? "K" : "", pcs[i]);
		}
		printf("%s\n", line);
		return 1;
	}
	printf("%s: no frame chain found\n", tag);
	return 1;
}

/*
 * 2026-12-07: IRQ-time sampler. v9 showed the mount thread running on CPU 0 (oncpu 0, not on a run
 * queue) and cpu_xcall to CPU 0 failing (sent 0x7e), so the xcall sampler never reaches it. sleh_irq
 * calls this for every IRQ taken while sweet_irq_target is the current thread.
 */
thread_t volatile sweet_irq_target;
static struct {
	uint32_t count, cpu, intid, n;
	uint64_t pc, lr, fp, frames[SKS_SFRAMES];
} sks_irq;

void sweet_irq_sample(const arm_saved_state_t *st, uint32_t intid);
void
sweet_irq_sample(const arm_saved_state_t *st, uint32_t intid)
{
	thread_t th = current_thread();
	sks_irq.count++;
	sks_irq.cpu = (uint32_t)cpu_number();
	sks_irq.intid = intid;
	sks_irq.pc = sks_strip(get_saved_state_pc(st));
	sks_irq.lr = sks_strip(get_saved_state_lr(st));
	sks_irq.fp = get_saved_state_fp(st);
	uint64_t fp = sks_irq.fp;
	vm_offset_t lo = th->kernel_stack, hi = lo + kernel_stack_size;
	uint32_t n = 0;
	while (n < SKS_SFRAMES && fp >= lo && fp + 16 <= hi && (fp & 7) == 0) {
		uint64_t fr[2];
		if (ml_nofault_copy((vm_offset_t)fp, (vm_offset_t)fr, sizeof(fr)) != sizeof(fr)) {
			break;
		}
		uint64_t pc = sks_strip(fr[1]);
		if (!pc) {
			break;
		}
		sks_irq.frames[n++] = pc;
		if (fr[0] <= fp) {
			break;
		}
		fp = fr[0];
	}
	sks_irq.n = n;
}

int sweet_irq_report(thread_t th, const char *tag);
int
sweet_irq_report(thread_t th, const char *tag)
{
	static char line[600];
	sweet_irq_target = th;
	uint32_t c0sig = CpuDataEntries[0].cpu_data_vaddr ? (uint32_t)CpuDataEntries[0].cpu_data_vaddr->cpu_signal : 0xffffffffu;
	if (sks_irq.count == 0) {
		printf("%s: no IRQ taken by the mount thread yet (cpu0 signal 0x%x)\n", tag, c0sig);
		return 1;
	}
	int len = snprintf(line, sizeof(line), "%s: %u irqs, last cpu%u int %u pc %s%llx lr %s%llx fp %llx:", tag,
	    sks_irq.count, sks_irq.cpu, sks_irq.intid, sks_in_kext(sks_irq.pc) ? "K" : "", sks_irq.pc,
	    sks_in_kext(sks_irq.lr) ? "K" : "", sks_irq.lr, sks_irq.fp);
	for (uint32_t i = 0; i < sks_irq.n && len < (int)sizeof(line) - 24; i++) {
		len += snprintf(line + len, sizeof(line) - len, " %s%llx", sks_in_kext(sks_irq.frames[i]) ? "K" : "", sks_irq.frames[i]);
	}
	printf("%s\n", line);
	return 1;
}

/*
 * 2026-12-07: console freeze. Once set, console_write (osfmk/console/serial_console.c) drops screen output
 * from every thread but this one (it still reaches the persistent log), so the final diagnostic text
 * stays on the -v screen instead of being scrolled away by the keys/GPU lines.
 */
thread_t volatile sweet_console_owner;

static void
sks_thread(__unused void *arg, __unused wait_result_t wr)
{
	static int sleeper;
	printf("SWEET KSTACK: watching blocked threads every 10 s (slide 0x%lx, kext text 0x%lx+0x%lx)\n",
	    (unsigned long)vm_kernel_slide, (unsigned long)segPRELINKTEXTB, segSizePRELINKTEXT);
	for (;;) {
		assert_wait_timeout((event_t)&sleeper, THREAD_UNINT, 10000, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
		sks_scan();
	}
}

void sweet_kstack_watch_start(void);
void
sweet_kstack_watch_start(void)
{
	thread_t th;
	if (kernel_thread_start(sks_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}

#endif

/*
 * SWEET slow-frame recorder (relish58): why was that frame late?
 *
 *   sysctl kern.sweet_hitch=1          on (2..200: the gap in ms from which a frame is late; 1: 25); 0: off
 *   sysctl -n kern.sweet_hitch_log     the records; tools: ProjectRelish scripts/ios/hitch.sh, hitch-report.py
 *
 * A frame is only known to be late when it arrives, so the past has to be on record: osfmk/kern/sched_prim.c writes every
 * thread switch and wakeup into a ring per CPU while this is on. When CoreAnimation hands a frame over
 * (SweetFramebuffer.cpp swap) more than the limit after the one before, a kernel thread works out from the rings what
 * ran in between, for how long, what waited for a CPU or for another thread, and who woke it. While a frame is already
 * late (15 ms without one, within 3 s of a touch) that thread also takes the user stacks of SpringBoard, backboardd and the
 * busiest other process every 2 ms. Only gaps with a touch in them, or in which those three used a quarter of a CPU or more,
 * are recorded: the rest are pauses with nothing to draw. Off, it costs a load and a branch per switch.
 *
 * Record lines (times in us):
 *   H n at_ms gap touches samples gpu_busy_samples gpu_mhz_lo-hi a55_lo-hi a76_lo-hi prime_lo-hi idle_percent
 *   C tid pid name cpu cpu_on_big waited_for_cpu blocked switches pri cpus        (most CPU time first)
 *   W tid pid name after blocked_for on woken_by_tid pid name                     (waits of 2 ms and more of the watched)
 *   S pid name tid how count pc lr ret...                                         (stacks seen, most often first)
 *   M free wanted wanted_privileged lowest_free target                              (memory pages, now and while it was late)
 *   K tid hint event pc...           (relish59: what the main and the swapping thread were blocked on, 60 and 400 ms in)
 *   G ms:frames ...                         (relish129, once, after the first line: frames by the time since the one before)
 *   N tid name                                                             (the kernel threads named in C and W)
 *   P pid name slide mach_header, then "img LOAD PATH" lines                      (once a process, to name addresses)
 * MIT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/proc_internal.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/kalloc.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <mach/mach_time.h>

struct sweet_hev {                      /* osfmk/kern/sched_prim.c */
	uint64_t ts;
	uint32_t tid;
	int32_t pid;
	uint32_t arg;
	uint8_t kind, hint, pri, flag;
};
#define HEV_CPUS        8
#define HEV_RING        16384u          /* events a CPU, power of two: 384 KB each */
extern int sweet_hitch_on;
extern struct sweet_hev *sweet_hitch_ring[HEV_CPUS];
extern uint32_t sweet_hitch_head[HEV_CPUS], sweet_hitch_mask;

extern task_t proc_task(proc_t);
extern uint64_t thread_tid(thread_t);
extern kern_return_t kernel_thread_start_priority(thread_continue_t, void *, integer_t, thread_t *);
extern int sweet_hitch_stacks(task_t, uint32_t, uint64_t *, uint32_t *, char *, int, int);
extern int sweet_profile_images(task_t, uint64_t, uint64_t, char *, int);
extern void sweet_profile_task_info(task_t, uint64_t *, uint64_t *);
extern void sweet_cpufreq_mhz(uint32_t mhz[3]);
extern uint32_t sweet_gpufreq_mhz(void);
extern uint32_t redwood_gpu_last(void);
extern int sweet_gpu_wait_fence_ns(uint32_t, uint64_t);
extern int sweet_hitch_blocked(task_t, uint32_t, char *, int);  /* osfmk/arm64/sweet_kstack.c */
extern void sweet_hitch_kname(uint32_t, char *);
extern unsigned int vm_page_free_count, vm_page_free_wanted, vm_page_free_wanted_privileged, vm_page_free_target;
extern void sweet_hitch_touch(void);
extern void sweet_hitch_swap(uint64_t now);

#define LOG_BYTES       (1u << 20)
#define DEPTH           20
#define STACKS          96
#define THREADS         128
#define WAITS           12
#define KTEXT           3000
#define VA_MASK         0x0000007fffffffffull
#define CACHE_LO        0x180000000ull
#define CACHE_HI        0x300000000ull

static struct { uint64_t from, to; } hq[16];
static uint32_t hq_put, hq_get;
static uint32_t h_ms = 25, h_swap_tid, h_touches, h_touches_at_swap;
static uint64_t h_last_swap, h_last_touch;
static uint64_t h_frames, h_late, h_kept, h_quiet, h_long, h_lost;
static uint32_t h_hist[41];             /* relish129: frames by the whole ms since the one before; [40]: 40 and more */
static bool h_mac;                      /* relish129: macOS: WindowServer is watched, and no touch is needed (a window moves by itself) */
static int h_started, h_chan;
static lck_grp_t *h_grp;
static lck_mtx_t *h_lock;                       /* the log */
static char *h_log;
static uint32_t h_len;
static bool h_full;

struct hstack {
	uint64_t a[DEPTH];
	int pid;
	uint32_t tid, n;
	char how;
};
struct hthread {
	uint32_t tid, switches, tracked;
	int pid;
	uint64_t cpu, big, runq, blocked;
	uint64_t off;                           /* blocked since (0: not known to be) */
	uint8_t hint, pri, cpus;
	bool seen, on;
};
struct hwait {
	uint32_t tid, by;
	int pid;
	uint64_t at, len;
	uint8_t hint;
};
static struct hstack *hs;
static uint32_t hs_n;
static struct hthread *ht;
static uint32_t ht_n;
static struct hwait hw[WAITS];
static uint32_t hw_n;
static uint64_t hs_gap;                         /* the frame the samples belong to */
static uint32_t hs_samples, hs_gpu, hs_mhz[4][2];
static uint32_t hs_free, hs_looks;              /* fewest free pages; how often the kernel stacks were taken */
static char hs_k[KTEXT];
static int hs_klen;
static int h_sb = -5, h_bb = -5, h_app = -5;
static uint64_t h_pids_at;
static int h_named[48];
static uint32_t h_nnamed;
static uint32_t h_run, h_knamed[8];             /* the recording; in which one a kernel thread's name was last written */

static uint32_t
us(uint64_t ticks)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(ticks, &ns);
	ns /= 1000;
	return ns > UINT32_MAX ? UINT32_MAX : (uint32_t)ns;
}

/* the touch thread: a finger came, moved or was there again */
void
sweet_hitch_touch(void)
{
	h_last_touch = mach_absolute_time();
	h_touches++;
}

/* CoreAnimation's render thread, at every frame it hands over */
void
sweet_hitch_swap(uint64_t now)
{
	if (!sweet_hitch_on) {
		return;
	}
	const uint64_t last = h_last_swap;
	h_swap_tid = (uint32_t)thread_tid(current_thread());
	h_last_swap = now;
	h_frames++;
	if (last != 0 && now > last) {
		const uint32_t gap = us(now - last);
		h_hist[MIN(gap / 1000u, 40u)]++;
		if (gap >= h_ms * 1000u) {
			h_late++;
			if (gap > 2000000u) {
				h_long++;
			} else if (hq_put - __atomic_load_n(&hq_get, __ATOMIC_ACQUIRE) >= 16) {
				h_lost++;
			} else {
				hq[hq_put % 16].from = last;
				hq[hq_put % 16].to = now;
				__atomic_store_n(&hq_put, hq_put + 1, __ATOMIC_RELEASE);
				thread_wakeup((event_t)&h_chan);
			}
		}
	}
}

static void
h_wait_ms(uint32_t ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&h_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static int
h_find(proc_t p, __unused void *arg)
{
	char name[32];
	proc_name(proc_pid(p), name, sizeof(name));
	if (strcmp(name, "SpringBoard") == 0) {
		h_sb = proc_pid(p);
	} else if (strcmp(name, "backboardd") == 0) {
		h_bb = proc_pid(p);
	} else if (strcmp(name, "WindowServer") == 0) {
		h_bb = proc_pid(p);
		h_mac = true;
	} else if (strcmp(name, "macos-moves") == 0) {
		h_sb = proc_pid(p);
	}
	return PROC_RETURNED;
}

static task_t
h_task(int pid)
{
	proc_t p = pid > 0 ? proc_find(pid) : PROC_NULL;
	task_t t = TASK_NULL;
	if (p != PROC_NULL) {
		t = proc_task(p);
		if (t != TASK_NULL) {
			task_reference(t);
		}
		proc_rele(p);
	}
	return t;
}

/* ---- the log, under h_lock ---- */
static void __printflike(1, 2)
h_put(const char *f, ...)
{
	va_list ap;
	if (h_log == NULL || h_full) {
		return;
	}
	va_start(ap, f);
	int n = vsnprintf(h_log + h_len, LOG_BYTES - h_len, f, ap);
	va_end(ap);
	if (n < 0 || h_len + (uint32_t)n >= LOG_BYTES - 1) {
		h_log[h_len] = 0;
		h_full = true;
	} else {
		h_len += (uint32_t)n;
	}
}

static const char *
h_name(int pid, char *b, size_t n)
{
	if (pid < 0) {
		return "idle";
	}
	if (pid == 0) {
		return "kernel_task";
	}
	b[0] = 0;
	proc_name(pid, b, (int)n);
	if (b[0] == 0) {
		return "?";
	}
	for (char *c = b; *c; c++) {
		if (*c == ' ') {
			*c = '_';
		}
	}
	return b;
}

/* ---- the rings ---- */
struct hcur { uint32_t i, end; };

static uint64_t
h_ev(int cpu, uint32_t i, struct sweet_hev *e)
{
	const struct sweet_hev *s = &sweet_hitch_ring[cpu][i & sweet_hitch_mask];
	const uint64_t ts = __atomic_load_n(&s->ts, __ATOMIC_ACQUIRE);
	*e = *s;
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	return ts != 0 && __atomic_load_n(&s->ts, __ATOMIC_RELAXED) == ts ? ts : 0;
}

/* from the last switch at or before `from` (what was running then) to the newest event */
static struct hcur
h_open(int cpu, uint64_t from)
{
	struct hcur c;
	struct sweet_hev e;
	c.end = __atomic_load_n(&sweet_hitch_head[cpu], __ATOMIC_ACQUIRE);
	const uint32_t have = c.end < HEV_RING - 64 ? c.end : HEV_RING - 64;
	c.i = c.end;
	while (c.end - c.i < have) {
		c.i--;
		const uint64_t ts = h_ev(cpu, c.i, &e);
		if (ts != 0 && ts <= from && e.kind == 0) {
			break;
		}
	}
	return c;
}

static struct hthread *
h_thread(uint32_t tid, int pid)
{
	uint32_t i = (tid * 2654435761u) >> 25;         /* 7 bits */
	for (uint32_t k = 0; k < THREADS; k++, i = (i + 1) % THREADS) {
		if (ht[i].seen && ht[i].tid == tid) {
			return &ht[i];
		}
		if (!ht[i].seen) {
			if (ht_n >= THREADS - 1) {
				return NULL;
			}
			ht_n++;
			ht[i].seen = true;
			ht[i].tid = tid;
			ht[i].pid = pid;
			return &ht[i];
		}
	}
	return NULL;
}

static void
h_waited(const struct hthread *t, uint64_t at, uint64_t len, uint32_t by)
{
	uint32_t k = hw_n;
	if (us(len) < 2000) {
		return;
	}
	if (hw_n < WAITS) {
		hw_n++;
	} else {
		k = 0;
		for (uint32_t i = 1; i < WAITS; i++) {
			if (hw[i].len < hw[k].len) {
				k = i;
			}
		}
		if (hw[k].len >= len) {
			return;
		}
	}
	hw[k].tid = t->tid;
	hw[k].pid = t->pid;
	hw[k].by = by;
	hw[k].at = at;
	hw[k].len = len;
	hw[k].hint = t->hint;
}

/* everything that ran in [from, to): ht, hw. Returns the CPUs' idle time added up. */
static uint64_t
h_replay(uint64_t from, uint64_t to)
{
	struct hcur c[HEV_CPUS];
	struct sweet_hev e[HEV_CPUS];
	uint64_t next[HEV_CPUS], since[HEV_CPUS], idle = 0;
	struct hthread *on[HEV_CPUS];
	bool isidle[HEV_CPUS];

	bzero(ht, THREADS * sizeof(*ht));
	ht_n = hw_n = 0;
	for (int cpu = 0; cpu < HEV_CPUS; cpu++) {
		on[cpu] = NULL;
		since[cpu] = from;
		isidle[cpu] = false;
		next[cpu] = 0;
		c[cpu].i = c[cpu].end = 0;
		if (sweet_hitch_ring[cpu] != NULL) {
			c[cpu] = h_open(cpu, from);
		}
	}
	for (;;) {
		int b = -1;
		for (int cpu = 0; cpu < HEV_CPUS; cpu++) {
			while (next[cpu] == 0 && c[cpu].i != c[cpu].end) {
				next[cpu] = h_ev(cpu, c[cpu].i++, &e[cpu]);
			}
			if (next[cpu] != 0 && (b < 0 || next[cpu] < next[b])) {
				b = cpu;
			}
		}
		if (b < 0 || next[b] >= to) {
			break;
		}
		const struct sweet_hev v = e[b];
		const uint64_t ts = next[b] > from ? next[b] : from;
		next[b] = 0;
		struct hthread *t = v.pid >= 0 ? h_thread(v.tid, v.pid) : NULL;
		if (v.kind == 1) {
			if (t != NULL && !t->on && v.ts > from) {
				/* blocked since it left a CPU, or since before the frame */
				const uint64_t off = t->off > from ? t->off : from;
				t->blocked += ts - off;
				if (t->pid == h_sb || t->pid == h_bb || t->pid == h_app) {
					h_waited(t, off, ts - off, v.flag ? 0 : v.arg);
				}
				t->off = 0;
			}
			continue;
		}
		/* a switch: the thread that was on this CPU is off it */
		struct hthread *o = on[b];
		if (o != NULL) {
			o->cpu += ts - since[b];
			o->big += b >= 4 ? ts - since[b] : 0;
			o->on = false;
			o->off = v.flag ? ts : 0;
			o->hint = v.flag ? v.hint : 0;
		} else if (isidle[b]) {
			idle += ts - since[b];
		}
		since[b] = ts;
		isidle[b] = v.pid < 0;
		on[b] = t;
		if (t != NULL) {
			t->on = true;
			t->off = 0;
			t->pri = v.pri;
			t->cpus |= (uint8_t)(1u << b);
			if (v.ts > from) {
				t->switches++;
				t->runq += MIN((uint64_t)v.arg, ts - from);
			}
		}
	}
	for (int cpu = 0; cpu < HEV_CPUS; cpu++) {
		if (on[cpu] != NULL) {
			on[cpu]->cpu += to - since[cpu];
			on[cpu]->big += cpu >= 4 ? to - since[cpu] : 0;
		} else if (isidle[cpu]) {
			idle += to - since[cpu];
		}
	}
	return idle;
}

/* the process that used the most CPU since `from`, but for the two that always matter and the kernel */
static int
h_busiest(uint64_t from, uint64_t to)
{
	uint64_t best = 0;
	int pid = -5;                   /* none: no process has it */
	(void)h_replay(from, to);
	for (uint32_t i = 0; i < THREADS; i++) {
		uint64_t sum = 0;
		if (!ht[i].seen || ht[i].pid <= 0 || ht[i].pid == h_sb || ht[i].pid == h_bb) {
			continue;
		}
		for (uint32_t k = 0; k < THREADS; k++) {
			sum += ht[k].seen && ht[k].pid == ht[i].pid ? ht[k].cpu : 0;
		}
		if (sum > best) {
			best = sum;
			pid = ht[i].pid;
		}
	}
	return pid;
}

/* ---- samples while a frame is late ---- */
static void
h_range(uint32_t k, uint32_t v)
{
	hs_mhz[k][0] = hs_samples == 0 ? v : MIN(hs_mhz[k][0], v);
	hs_mhz[k][1] = hs_samples == 0 ? v : MAX(hs_mhz[k][1], v);
}

static void
h_sample(uint64_t gap)
{
	static uint64_t st[8 * DEPTH];
	uint32_t tids[8], mhz[3];
	char how[8];
	if (gap != hs_gap) {
		hs_gap = gap;
		hs_n = hs_samples = hs_gpu = hs_looks = 0;
		hs_klen = 0;
		hs_k[0] = 0;
		hs_free = vm_page_free_count;
		h_app = h_busiest(gap, mach_absolute_time());
	}
	const uint32_t f = redwood_gpu_last();
	sweet_cpufreq_mhz(mhz);
	h_range(0, sweet_gpufreq_mhz());
	h_range(1, mhz[0]);
	h_range(2, mhz[1]);
	h_range(3, mhz[2]);
	hs_gpu += f != 0 && sweet_gpu_wait_fence_ns(f, 0) != 0;
	hs_samples++;
	const int pids[3] = { h_bb, h_sb, h_app };
	hs_free = MIN(hs_free, vm_page_free_count);
	const uint32_t late = us(mach_absolute_time() - gap);
	const bool look = (hs_looks == 0 && late >= 60000) || (hs_looks == 1 && late >= 400000);
	hs_looks += look;
	for (int i = 0; i < 3; i++) {
		task_t t = h_task(pids[i]);
		if (t == TASK_NULL) {
			continue;
		}
		const int nt = sweet_hitch_stacks(t, h_swap_tid, st, tids, how, 8, DEPTH);
		if (look && hs_klen < KTEXT - 100) {
			hs_klen += sweet_hitch_blocked(t, h_swap_tid, hs_k + hs_klen, KTEXT - hs_klen);
		}
		task_deallocate(t);
		for (int k = 0; k < nt; k++) {
			uint64_t *a = st + k * DEPTH;
			uint32_t j;
			for (int d = 0; d < DEPTH; d++) {
				a[d] &= VA_MASK;
			}
			for (j = 0; j < hs_n; j++) {
				if (hs[j].tid == tids[k] && hs[j].how == how[k] && memcmp(hs[j].a, a, sizeof(hs[j].a)) == 0) {
					break;
				}
			}
			if (j == hs_n) {
				if (hs_n >= STACKS) {
					continue;
				}
				memcpy(hs[j].a, a, sizeof(hs[j].a));
				hs[j].pid = pids[i];
				hs[j].tid = tids[k];
				hs[j].how = how[k];
				hs[j].n = 0;
				hs_n++;
			}
			hs[j].n++;
		}
	}
}

static void
h_images(int pid)
{
	char nb[40];
	uint64_t slide = 0, mh = 0;
	for (uint32_t i = 0; i < h_nnamed; i++) {
		if (h_named[i] == pid) {
			return;
		}
	}
	task_t t = h_nnamed < sizeof(h_named) / sizeof(h_named[0]) ? h_task(pid) : TASK_NULL;
	if (t == TASK_NULL) {
		return;
	}
	h_named[h_nnamed++] = pid;
	const uint32_t cap = 24576;
	char *b = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (b != NULL) {
		sweet_profile_task_info(t, &slide, &mh);
		(void)sweet_profile_images(t, CACHE_LO + slide, CACHE_HI + slide, b, (int)cap);
		h_put("P %d %s 0x%llx 0x%llx\n%s", pid, h_name(pid, nb, sizeof(nb)), slide, mh, b);
		kfree_data(b, cap);
	}
	task_deallocate(t);
}

static int
h_pid_of(uint32_t tid)
{
	for (uint32_t i = 0; i < THREADS; i++) {
		if (ht[i].seen && ht[i].tid == tid) {
			return ht[i].pid;
		}
	}
	return -2;
}

static void
h_kname(uint32_t tid)
{
	static uint32_t done[8];
	static uint32_t n;
	char b[MAXTHREADNAMESIZE];
	for (uint32_t i = 0; i < 8; i++) {
		if (done[i] == tid && h_len != 0 && h_knamed[i] == h_run) {
			return;
		}
	}
	done[n % 8] = tid;
	h_knamed[n++ % 8] = h_run;
	sweet_hitch_kname(tid, b);
	b[sizeof(b) - 1] = 0;
	h_put("N %u %s\n", tid, b[0] ? b : "-");
}

static void
h_record(uint64_t from, uint64_t to)
{
	static uint32_t n;
	char nb[40], nb2[40];
	const uint32_t gap = us(to - from), touches = h_touches - h_touches_at_swap;
	h_touches_at_swap = h_touches;
	const bool sampled = hs_gap == from;
	if (!sampled) {
		h_app = h_busiest(from, to);
	}
	const uint64_t idle = h_replay(from, to);
	uint64_t ui = 0;
	for (uint32_t i = 0; i < THREADS; i++) {
		if (ht[i].seen && (ht[i].pid == h_sb || ht[i].pid == h_bb || (h_app > 0 && ht[i].pid == h_app))) {
			ui += ht[i].cpu;
		}
	}
	const bool touched = h_last_touch >= from && touches != 0;
	if (!touched && ui * 4 < to - from) {
		h_quiet++;
		return;
	}
	h_kept++;
	lck_mtx_lock(h_lock);
	h_put("H %u %u %u %u %u %u %u-%u %u-%u %u-%u %u-%u %llu\n", ++n, us(from) / 1000, gap, touches, sampled ? hs_samples : 0,
	    sampled ? hs_gpu : 0, sampled ? hs_mhz[0][0] : 0, sampled ? hs_mhz[0][1] : 0, sampled ? hs_mhz[1][0] : 0,
	    sampled ? hs_mhz[1][1] : 0, sampled ? hs_mhz[2][0] : 0, sampled ? hs_mhz[2][1] : 0, sampled ? hs_mhz[3][0] : 0,
	    sampled ? hs_mhz[3][1] : 0, idle * 100 / ((to - from) * HEV_CPUS));
	/* the watched processes' threads and the busiest others */
	for (int k = 0; k < 16; k++) {
		struct hthread *b = NULL;
		for (uint32_t i = 0; i < THREADS; i++) {
			if (ht[i].seen && !ht[i].tracked && ht[i].cpu != 0 && (b == NULL || ht[i].cpu > b->cpu)) {
				b = &ht[i];
			}
		}
		if (b == NULL || (us(b->cpu) < 200 && k >= 6)) {
			break;
		}
		b->tracked = 1;
		h_put("C %u %d %s %u %u %u %u %u %u %02x\n", b->tid, b->pid, h_name(b->pid, nb, sizeof(nb)), us(b->cpu), us(b->big),
		    us(b->runq), us(b->blocked), b->switches, b->pri, b->cpus);
		if (b->pid == 0) {
			h_kname(b->tid);
		}
	}
	for (uint32_t i = 0; i < hw_n; i++) {
		const int by = hw[i].by ? h_pid_of(hw[i].by) : -2;
		h_put("W %u %d %s %u %u %u %u %d %s\n", hw[i].tid, hw[i].pid, h_name(hw[i].pid, nb, sizeof(nb)), us(hw[i].at - from),
		    us(hw[i].len), hw[i].hint, hw[i].by, by, by == -2 ? (hw[i].by ? "?" : "interrupt") : h_name(by, nb2, sizeof(nb2)));
		if (by == 0) {
			h_kname(hw[i].by);
		}
	}
	h_put("M %u %u %u %u %u\n", vm_page_free_count, vm_page_free_wanted, vm_page_free_wanted_privileged,
	    sampled ? hs_free : vm_page_free_count, vm_page_free_target);
	if (sampled) {
		h_put("%s", hs_k);
		for (int k = 0; k < 14; k++) {
			struct hstack *b = NULL;
			for (uint32_t i = 0; i < hs_n; i++) {
				if (hs[i].n != 0 && (b == NULL || hs[i].n > b->n)) {
					b = &hs[i];
				}
			}
			if (b == NULL) {
				break;
			}
			h_put("S %d %s %u %c %u", b->pid, h_name(b->pid, nb, sizeof(nb)), b->tid, b->how, b->n);
			for (int d = 0; d < DEPTH && b->a[d] != 0; d++) {
				h_put(" %llx", b->a[d]);
			}
			h_put("\n");
			b->n = 0;
		}
		h_images(h_bb);
		h_images(h_sb);
		h_images(h_app);
	}
	lck_mtx_unlock(h_lock);
}

static void
h_thread_main(__unused void *arg, __unused wait_result_t wr)
{
	uint64_t near = 0, find = 0;
	nanoseconds_to_absolutetime(3000ull * NSEC_PER_MSEC, &near);
	nanoseconds_to_absolutetime(1000ull * NSEC_PER_MSEC, &find);
	for (;;) {
		if (!sweet_hitch_on) {
			hq_get = hq_put;
			h_wait_ms(500);
			continue;
		}
		uint64_t now = mach_absolute_time();
		while (hq_get != __atomic_load_n(&hq_put, __ATOMIC_ACQUIRE)) {
			const uint64_t from = hq[hq_get % 16].from, to = hq[hq_get % 16].to;
			__atomic_store_n(&hq_get, hq_get + 1, __ATOMIC_RELEASE);
			if (!h_mac && from > h_last_touch && from - h_last_touch > near) {
				h_quiet++;              /* nobody was touching it */
			} else {
				h_record(from, to);
			}
		}
		if (h_pids_at == 0 || now - h_pids_at > find) {
			h_pids_at = now;                /* a respring gives them new pids */
			proc_iterate(PROC_ALLPROCLIST, h_find, NULL, NULL, NULL);
		}
		now = mach_absolute_time();
		const uint64_t last = h_last_swap, touch = h_last_touch;
		if (!h_mac && (touch == 0 || (now > touch && now - touch > near))) {
			h_wait_ms(20);
			continue;
		}
		if (last != 0 && now > last) {
			const uint32_t late = us(now - last);
			if (late >= 15000 && late < 600000) {
				h_sample(last);
			} else if (late < 15000) {
				/* no frame is late: touches from here on belong to the next one */
				if (hq_get == __atomic_load_n(&hq_put, __ATOMIC_ACQUIRE) && late < 4000) {
					h_touches_at_swap = h_touches;
				}
			}
		}
		h_wait_ms(2);
	}
}

static int
h_start(void)
{
	thread_t thread;
	if (h_started) {
		return 0;
	}
	h_grp = lck_grp_alloc_init("sweet_hitch", LCK_GRP_ATTR_NULL);
	h_lock = lck_mtx_alloc_init(h_grp, LCK_ATTR_NULL);
	h_log = kalloc_data(LOG_BYTES, Z_WAITOK | Z_ZERO);
	hs = kalloc_data(STACKS * sizeof(*hs), Z_WAITOK | Z_ZERO);
	ht = kalloc_data(THREADS * sizeof(*ht), Z_WAITOK | Z_ZERO);
	if (h_log == NULL || hs == NULL || ht == NULL) {
		return ENOMEM;
	}
	sweet_hitch_mask = HEV_RING - 1;
	for (int i = 0; i < HEV_CPUS; i++) {
		struct sweet_hev *r = kalloc_data(HEV_RING * sizeof(struct sweet_hev), Z_WAITOK | Z_ZERO);
		if (r == NULL) {
			return ENOMEM;
		}
		__atomic_store_n(&sweet_hitch_ring[i], r, __ATOMIC_RELEASE);
	}
	/* above the apps and backboardd: it has to run while they keep every CPU busy */
	if (kernel_thread_start_priority(h_thread_main, NULL, 90, &thread) != KERN_SUCCESS) {
		return ENOMEM;
	}
	thread_deallocate(thread);
	h_started = 1;
	return 0;
}

static int
sysctl_sweet_hitch SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	static int busy;
	int v = sweet_hitch_on ? (int)h_ms : 0;
	int error = sysctl_handle_int(oidp, &v, 0, req);
	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (v < 0 || v > 200) {
		return EINVAL;
	}
	if (v == 0) {
		sweet_hitch_on = 0;
		return 0;
	}
	if (__atomic_exchange_n(&busy, 1, __ATOMIC_ACQ_REL)) {
		return EBUSY;
	}
	error = h_start();
	if (error == 0) {
		sweet_hitch_on = 0;
		lck_mtx_lock(h_lock);           /* a new recording */
		h_len = 0;
		h_log[0] = 0;
		h_full = false;
		h_nnamed = 0;
		h_run++;
		h_frames = h_late = h_kept = h_quiet = h_long = h_lost = 0;
		bzero(h_hist, sizeof(h_hist));
		h_last_swap = 0;
		h_ms = v == 1 ? 25 : (uint32_t)v;
		lck_mtx_unlock(h_lock);
		__atomic_store_n(&sweet_hitch_on, 1, __ATOMIC_RELEASE);
		thread_wakeup((event_t)&h_chan);
		printf("SWEET HITCH: recording frames %u ms and more after the one before\n", h_ms);
	}
	__atomic_store_n(&busy, 0, __ATOMIC_RELEASE);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hitch, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_hitch, "I",
    "slow-frame recorder: 0 off, 1 on (25 ms), 2-200 on with this limit in ms; kern.sweet_hitch_log has the records");

static int
sysctl_sweet_hitch_log SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[320];
	if (!h_started) {
		strlcpy(s, "never on: sysctl kern.sweet_hitch=1\n", sizeof(s));
		return SYSCTL_OUT(req, s, strlen(s) + 1);
	}
	lck_mtx_lock(h_lock);
	snprintf(s, sizeof(s), "hitch 1: %s, limit %u ms; frames %llu, late %llu: recorded %llu, nothing going on %llu, over 2 s %llu, "
	    "lost %llu; log %u bytes%s\n", sweet_hitch_on ? "on" : "off", h_ms, h_frames, h_late, h_kept, h_quiet, h_long, h_lost,
	    h_len, h_full ? " FULL" : "");
	int error = SYSCTL_OUT(req, s, strlen(s));
	/* G: ms since the frame before:frames */
	int k = snprintf(s, sizeof(s), "G");
	for (int i = 0; i <= 40; i++) {
		if (h_hist[i] != 0 && k < (int)sizeof(s) - 20) {
			k += snprintf(s + k, sizeof(s) - (size_t)k, " %d:%u", i, h_hist[i]);
		}
	}
	strlcat(s, "\n", sizeof(s));
	if (error == 0) {
		error = SYSCTL_OUT(req, s, strlen(s));
	}
	if (error == 0) {
		error = SYSCTL_OUT(req, h_log, h_len + 1);
	}
	lck_mtx_unlock(h_lock);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_hitch_log, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_hitch_log, "A",
    "the slow-frame recorder's records (bsd/dev/sweet_hitch.c)");
#endif /* ARM64_BOARD_CONFIG_SWEET */

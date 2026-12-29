/*
 * SWEET (guacamole, SM8150) CPU clocks: the OSM (operating state manager) of each CPU domain.
 *
 * Nothing here ran the CPU clocks: every core stayed at what the boot left. On SM8150 the OSM picks a domain's
 * frequency and voltage from a table it was given by the boot; the OS asks for a row of it. Android's DT
 * ("qcom,clk-cpu-osm"): pwrcl 0x18323000 (cpu 0-3, Cortex-A55, up to 1785.6 MHz), perfcl 0x18325800 (cpu 4-6,
 * Cortex-A76, 2419.2 MHz), perfpcl 0x18327800 (cpu 7, 2956.8 MHz). Registers as Linux's qcom-cpufreq-hw "v1" and
 * the downstream clk-cpu-osm.c have them: the table from 0x110 in rows of 32 bytes (FREQ: bits 31:30 clock source,
 * 0 = the 300 MHz init rate, else 7:0 = multiple of 19.2 MHz; bits 18:16 core count), the requested row at 0x920
 * (DCVS_PERF_STATE_DESIRED). Thermal limits stay with the hardware (LMh), as under Linux.
 *
 * Boot-arg sweetcpufreq: 1 (default) reads and logs the tables and the requested rows; 2 asks the A76 domains for
 * their top row; 3 the A55 domain as well; 0 leaves the block alone.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <pexpert/pexpert.h>
#include <machine/machine_routines.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/task.h>
#include <kern/kalloc.h>
#include <sys/proc_internal.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern void sweet_sched_cpu_masks(uint64_t preferred, uint64_t migrate, uint64_t *set_preferred, uint64_t *set_migrate);
extern void sweet_sched_cpu_masks_get(uint64_t *preferred, uint64_t *migrate);
extern int sweet_sched_task_threads(task_t task, char *buffer, size_t capacity);
extern unsigned int ml_get_cpu_count(void);
void sweet_cpufreq_init(void);

/*
 * 2026-11-17 big cores first. The eight cores are one homogeneous SMP cluster to the scheduler (cluster-type 0 in
 * the ADT, MAX_CPU_CLUSTERS 1), and with no CLPC to steer it, choose_processor() takes the LOWEST idle CPU
 * (lsb_first): ptop on the phone showed the A55s (cpu 0-3) 50-80% busy while the A76s (cpu 4-7) sat at 0-10%, the UI
 * included. The Edge scheduler's CPU-rotation masks are CLPC's way to steer within a pset and work without it:
 * preferred = the A76s (an idle one is taken first, round robin), migration = the A55s (a thread whose quantum
 * expires there moves to an idle A76; an idle A55 is used only when no A76 is idle). Boot-arg sweetbigfirst=0
 * leaves the masks empty (old behaviour).
 */
#define SWEET_BIG_CPUS          0xf0ull         /* cpu 4-6 perfcl, cpu 7 perfpcl */

static void
sweet_big_first(void)
{
	uint32_t on = 1;
	(void)PE_parse_boot_argn("sweetbigfirst", &on, sizeof(on));
	unsigned n = ml_get_cpu_count();
	uint64_t online = n >= 64 ? ~0ull : ((1ull << n) - 1);
	uint64_t big = SWEET_BIG_CPUS & online, little = ~SWEET_BIG_CPUS & online;
	if (!on || big == 0 || little == 0) {
		printf("SWEET CPUFREQ: big cores first: off (sweetbigfirst=%u, %u cpus)\n", on, n);
		return;
	}
	/* take 2: the Edge call above is an empty stub without __AMP__ (ptop 11-17: still everything on cpu 0-3) */
	uint64_t got_big = 0, got_little = 0;
	sweet_sched_cpu_masks(big, little, &got_big, &got_little);
	printf("SWEET CPUFREQ: big cores first: preferred %#llx, migrate off %#llx (asked %#llx %#llx, %u cpus)\n", got_big,
	    got_little, big, little, n);
}

#define OSM_SIZE                0x1400u
#define OSM_FREQ_LUT            0x110u
#define OSM_LUT_ROW             32u
#define OSM_LUT_ROWS            40u
#define OSM_PERF_STATE          0x920u
#define OSM_XO_KHZ              19200u

static const struct {
	const char *name;
	uint64_t pa;
	unsigned first_cpu, last_cpu;
	bool big;
} sweet_osm[] = {
	{ "pwrcl (A55, cpu 0-3)", 0x18323000ull, 0, 3, false },
	{ "perfcl (A76, cpu 4-6)", 0x18325800ull, 4, 6, true },
	{ "perfpcl (A76, cpu 7)", 0x18327800ull, 7, 7, true },
};

static inline uint32_t
osm_rd(vm_offset_t b, uint32_t off)
{
	return *(volatile uint32_t *)(b + off);
}

static inline void
osm_wr(vm_offset_t b, uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(b + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * 2026-11-26 governor. Until now every domain stayed on its top row from boot (sweetcpufreq=3): flat out, hot, and the
 * LMh limiter throttling under sustained load. Now, 60 s after boot (the boot itself stays at the top), every 20 ms:
 * a domain's load is its busiest CPU's busy share since the last sample (recount idle time, osfmk/kern/processor.c
 * sweet_cpu_idle_mach); it gets the lowest row that would run that load at <= 80 % busy. Up at once, down after
 * 100 ms of less. A touch (sweet_touch.c) holds the A76 domains on their top row for 300 ms. sysctl
 * kern.sweet_cpufreq_gov=0: top rows again (the old behaviour); kern.sweet_cpufreq_stats: rows, loads, counts.
 */
#define GOV_DOMAINS             3
#define GOV_PERIOD_MS           20
#define GOV_TARGET_PCT          80
#define GOV_DOWN_SAMPLES        5
#define GOV_BOOST_MS            300
#define GOV_START_S             60
#define GOV_CPUS                8

extern void sweet_cpu_idle_mach(uint64_t *idle, unsigned n);
extern int sweet_sched_qos;
extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);  /* sweet_sleep.c */
extern void thread_deallocate(thread_t);
void sweet_cpufreq_boost(void);

/*
 * Low Power Mode (2026-11-26): sysctl kern.sweet_lowpower, written by sweet-displayd from iOS's own setting
 * (powerd's notify state / NSProcessInfo lowPowerModeEnabled). While on: no touch boost and aim at 90 % busy;
 * SweetFramebuffer lets a frame begin at most every 33.3 ms (the UI at ~30 fps), so there is less to do and the
 * rows fall by themselves. (Take 1 also capped the rows at ~1.5 / 1.2 GHz: 22 fps, the CPU flat out.)
 */
#define GOV_LP_TARGET_PCT       90
int sweet_lowpower;

static vm_offset_t gov_b[GOV_DOMAINS];
static uint32_t gov_khz[GOV_DOMAINS][OSM_LUT_ROWS], gov_rows[GOV_DOMAINS], gov_row[GOV_DOMAINS], gov_load[GOV_DOMAINS];
static bool gov_domain_on[GOV_DOMAINS], gov_running;
static int sweet_cpufreq_gov = 1;
static uint64_t gov_boost_until, gov_boost_log_after, gov_boosts, gov_changes;
static int sweet_touch_boost = 1;

/*
 * 2026-12-07 frame boost: the touch boost above lasts 300 ms from the last touch event, but a fling or an animation
 * started by a touch keeps drawing after the finger is up, and the A76 rows could fall in the middle of it (the home
 * screen's late frames came after release; a real iPhone's performance controller follows frame deadlines). Each frame
 * SweetFramebuffer takes (sweet_cpufreq_frame, from its swap) now renews the boost for GOV_FRAME_BOOST_MS, but only
 * within GOV_FRAME_TOUCH_MS of the last touch: the boost lasts as long as touch-driven animation keeps drawing, and
 * video or a clock ticking on an untouched screen never holds the big cores up. Off: sysctl kern.sweet_frame_boost=0.
 */
#define GOV_FRAME_BOOST_MS      100
#define GOV_FRAME_TOUCH_MS      2000
static uint64_t gov_last_touch, gov_frame_boost_abs, gov_frame_touch_abs, gov_frame_boosts;
static int sweet_frame_boost = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_frame_boost, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_frame_boost, 0,
    "renew the touch boost on every frame for 100 ms, within 2 s of the last touch: 1 (default), 0 = off");
void sweet_cpufreq_frame(void);

/*
 * relish52: the boost for every domain's top row. Typing in Notes (tsample, relish51): the app's main thread was busy
 * 37% of the time, once ~1.5 s without a break (keys queued up); the perfcl cores stopped two rows short and the A55s (the keyboard's helpers,
 * XPC peers) got no boost. kern.sweet_boost_all=0: as before (perfcl third-highest, A55 by load).
 */
static int sweet_boost_all = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_boost_all, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_boost_all, 0,
    "touch boost: 1 every CPU domain on its top row (default), 0 prime core on top, perfcl third-highest, A55 by load");

/* Touchdown boost, 300 ms: every domain to max (sweet_boost_all), or perfcl to its third-highest step and perfpcl to max. */
void
sweet_cpufreq_boost(void)
{
	if (!sweet_touch_boost) {
		return;
	}
	uint64_t now = mach_absolute_time(), until;
	gov_last_touch = now;
	clock_interval_to_deadline(GOV_BOOST_MS, NSEC_PER_MSEC, &until);
	if (now >= gov_boost_until) {
		gov_boosts++;
	}
	gov_boost_until = until;
	thread_wakeup((event_t)&gov_b);
	if (now >= gov_boost_log_after) {
		clock_interval_to_deadline(1000, NSEC_PER_MSEC, &gov_boost_log_after);
		printf("SWEET CPUFREQ: touch boost 300 ms (%s)\n",
		    sweet_boost_all ? "all max" : "perfcl >= 3rd-highest, prime=max");
	}
}

void
sweet_cpufreq_frame(void)
{
	if (!sweet_frame_boost || !sweet_touch_boost || sweet_lowpower) {
		return;
	}
	uint64_t now = mach_absolute_time();
	if (gov_frame_boost_abs == 0) {
		nanoseconds_to_absolutetime((uint64_t)GOV_FRAME_BOOST_MS * NSEC_PER_MSEC, &gov_frame_boost_abs);
		nanoseconds_to_absolutetime((uint64_t)GOV_FRAME_TOUCH_MS * NSEC_PER_MSEC, &gov_frame_touch_abs);
	}
	if (gov_last_touch == 0 || now - gov_last_touch > gov_frame_touch_abs) {
		return;
	}
	uint64_t until = now + gov_frame_boost_abs;
	if (until <= gov_boost_until) {
		return;                 /* the touch boost (or an earlier frame's) already covers it */
	}
	bool was_off = now >= gov_boost_until;
	gov_boost_until = until;
	if (was_off) {
		gov_frame_boosts++;
		thread_wakeup((event_t)&gov_b);
	}
}

static void
gov_set(unsigned d, uint32_t row)
{
	if (row != gov_row[d]) {
		osm_wr(gov_b[d], OSM_PERF_STATE, row);
		gov_row[d] = row;
		gov_changes++;
	}
}

static void
gov_wait_ms(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	assert_wait_deadline((event_t)&gov_b, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
gov_thread(__unused void *arg, __unused wait_result_t wr)
{
	uint64_t idle0[GOV_CPUS], idle1[GOV_CPUS], t0, t1;
	unsigned down[GOV_DOMAINS] = { 0 };
	gov_wait_ms(GOV_START_S * 1000u);
	printf("SWEET CPUFREQ: governor on (kern.sweet_cpufreq_gov=0 for top rows)\n");
	sweet_cpu_idle_mach(idle0, GOV_CPUS);
	t0 = mach_absolute_time();
	for (;;) {
		gov_wait_ms(sweet_quiet_ms(GOV_PERIOD_MS, 100));
		sweet_cpu_idle_mach(idle1, GOV_CPUS);
		t1 = mach_absolute_time();
		uint64_t elapsed = t1 - t0;
		bool lp = sweet_lowpower != 0;
		bool boost = !lp && t1 < gov_boost_until;
		for (unsigned d = 0; d < GOV_DOMAINS; d++) {
			if (!gov_domain_on[d]) {
				continue;
			}
			uint32_t top = gov_rows[d] - 1;
			if (!sweet_cpufreq_gov) {
				down[d] = 0;
				gov_set(d, top);
				continue;
			}
			uint32_t load = 0;
			for (unsigned c = sweet_osm[d].first_cpu; c <= sweet_osm[d].last_cpu && c < GOV_CPUS; c++) {
				uint64_t di = idle1[c] - idle0[c];
				uint32_t busy = elapsed == 0 ? 100 : 100 - (uint32_t)MIN(100, di * 100 / elapsed);
				load = MAX(load, busy);
			}
			gov_load[d] = load;
			uint64_t need = (uint64_t)gov_khz[d][gov_row[d]] * load / (lp ? GOV_LP_TARGET_PCT : GOV_TARGET_PCT);
			uint32_t want = 0;
			while (want < top && gov_khz[d][want] < need) {
				want++;
			}
			if (boost && sweet_boost_all) {
				want = top;
			} else if (boost && d == 1 && gov_rows[d] >= 3) {
				want = MAX(want, gov_rows[d] - 3);
			} else if (boost && d == 2) {
				want = top;
			}
			if (want >= gov_row[d]) {
				down[d] = 0;
				gov_set(d, want);
			} else if (++down[d] >= GOV_DOWN_SAMPLES) {
				down[d] = 0;
				gov_set(d, want);
			}
		}
		memcpy(idle0, idle1, sizeof(idle0));
		t0 = t1;
	}
}

SYSCTL_INT(_kern, OID_AUTO, sweet_cpufreq_gov, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_cpufreq_gov, 0,
    "CPU frequency governor: 1 = load based (default), 0 = every domain on its top row");
SYSCTL_INT(_kern, OID_AUTO, sweet_lowpower, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_lowpower, 0,
    "Low Power Mode (sweet-displayd mirrors iOS's): UI at ~30 fps, no touch boost, 90 % busy target");
extern int sweet_sched_pull;            /* osfmk/kern/sched_prim.c, relish110 */
SYSCTL_INT(_kern, OID_AUTO, sweet_sched_pull, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_sched_pull, 0,
    "an idle A76 takes an interface thread off an A55 (1), or the thread stays there until its quantum ends (0)");
SYSCTL_INT(_kern, OID_AUTO, sweet_sched_qos, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_sched_qos, 0,
    "utility/background threads on the little cores first: 1 (default), 0 = off");

/* relish74: osfmk/kern/syscall_subr.c sweet_yield_backoff */
extern int sweet_yield_us;
extern uint64_t sweet_yield_sleeps;
SYSCTL_INT(_kern, OID_AUTO, sweet_yield_us, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_yield_us, 0,
    "a thread spinning in sched_yield sleeps this long at first, us (0: never)");
SYSCTL_QUAD(_kern, OID_AUTO, sweet_yield_sleeps, CTLFLAG_RD | CTLFLAG_LOCKED, &sweet_yield_sleeps, "how often one did");

static pid_t sweet_sched_info_pid;

static int
sysctl_sweet_sched_info(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	if (req->newptr != USER_ADDR_NULL) {
		char input[64];
		if (req->newlen == 0 || req->newlen >= sizeof(input)) return EINVAL;
		int error = SYSCTL_IN(req, input, req->newlen);
		if (error) return error;
		size_t len = req->newlen;
		input[len] = '\0';
		/* Accept NAME:=PID from ksysctl while retaining plain numeric PID writes. */
		char *pid_text = input;
		for (size_t i = 0; i + 1 < len; i++) {
			if (input[i] == ':' && input[i + 1] == '=') {
				pid_text = input + i + 2;
				break;
			}
		}
		pid_t pid = 0;
		bool have_digit = false;
		for (char *p = pid_text; *p != '\0' && *p != '\n'; p++) {
			if (*p < '0' || *p > '9' || pid > (INT_MAX - (*p - '0')) / 10) return EINVAL;
			pid = pid * 10 + (*p - '0');
			have_digit = true;
		}
		if (!have_digit) return EINVAL;
		sweet_sched_info_pid = pid;
	}
	const size_t cap = 32768;
	char *buf = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (!buf) return ENOMEM;
	uint64_t preferred = 0, migrate = 0;
	sweet_sched_cpu_masks_get(&preferred, &migrate);
	int n = snprintf(buf, cap, "preferred=%#llx migrate_off=%#llx pid=%d",
	    preferred, migrate, sweet_sched_info_pid);
	proc_t p = sweet_sched_info_pid ? proc_find(sweet_sched_info_pid) : PROC_NULL;
	if (sweet_sched_info_pid && p == PROC_NULL) {
		n += snprintf(buf + n, cap - (size_t)n, " process=not-found");
	} else if (p != PROC_NULL) {
		task_t task = proc_task(p);
		if (task != TASK_NULL) {
			task_reference(task);
			int added = sweet_sched_task_threads(task, buf + n, cap - (size_t)n);
			if (added > 0) n += added;
			task_deallocate(task);
		}
		proc_rele(p);
	}
	int error = SYSCTL_OUT(req, buf, (size_t)n + 1);
	kfree_data(buf, cap);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_sched_info, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_sched_info, "A", "scheduler masks and per-thread last CPU/QoS; write PID or NAME:=PID then read");

/* relish58: each domain's clock now, MHz (sweet_hitch.c) */
void sweet_cpufreq_mhz(uint32_t mhz[3]);
void
sweet_cpufreq_mhz(uint32_t mhz[3])
{
	for (unsigned d = 0; d < GOV_DOMAINS; d++) {
		mhz[d] = gov_domain_on[d] ? gov_khz[d][gov_row[d]] / 1000 : 0;
	}
}

static int
sysctl_sweet_cpufreq_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char s[600];
	extern uint64_t sweet_pulled;
	extern uint64_t sweet_held_kept, sweet_held_lost;       /* osfmk/kern/sched_prim.c, relish76 */
	int n = snprintf(s, sizeof(s), "gov %d qos %d lowpower %d%s", sweet_cpufreq_gov, sweet_sched_qos, sweet_lowpower,
	    gov_running ? "" : " (governor not running)");
	for (unsigned d = 0; d < GOV_DOMAINS && n < (int)sizeof(s) - 80; d++) {
		if (gov_domain_on[d]) {
			n += snprintf(s + n, sizeof(s) - (size_t)n, " | %s: %u MHz (row %u/%u), load %u%%", sweet_osm[d].name,
			    gov_khz[d][gov_row[d]] / 1000, gov_row[d], gov_rows[d] - 1, gov_load[d]);
		}
	}
	snprintf(s + n, sizeof(s) - (size_t)n, " | touch boosts %llu, frame boosts %llu (frame boost %s), row changes %llu"
	    " | interface threads kept for a big core %llu, lost %llu, taken off a small one %llu", gov_boosts,
	    gov_frame_boosts, sweet_frame_boost ? "on" : "off", gov_changes, sweet_held_kept, sweet_held_lost, sweet_pulled);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_cpufreq_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_cpufreq_stats, "A", "governor: each domain's row, frequency and load");

void
sweet_cpufreq_init(void)
{
	uint32_t mode = 1;
	uint32_t touch_boost = 1;
	(void)PE_parse_boot_argn("sweettouchboost", &touch_boost, sizeof(touch_boost));
	sweet_touch_boost = touch_boost != 0;
	printf("SWEET CPUFREQ: touch boost %s (sweettouchboost=0 disables)\n", sweet_touch_boost ? "on" : "off");
	(void)PE_parse_boot_argn("sweetcpufreq", &mode, sizeof(mode));
	if (mode == 0) {
		printf("SWEET CPUFREQ: off (sweetcpufreq=0)\n");
		return;
	}
	for (unsigned d = 0; d < sizeof(sweet_osm) / sizeof(sweet_osm[0]); d++) {
		vm_offset_t b = ml_io_map(sweet_osm[d].pa, OSM_SIZE);
		if (b == 0) {
			continue;
		}
		/* the table's rows up to the first repeated one (the rest of the 40 repeat the top) */
		uint32_t khz[OSM_LUT_ROWS], rows = 0;
		char line[400];
		int at = 0;
		for (uint32_t i = 0; i < OSM_LUT_ROWS; i++) {
			uint32_t f = osm_rd(b, OSM_FREQ_LUT + i * OSM_LUT_ROW);
			uint32_t k = (f >> 30) == 0 ? 300000u : (f & 0xffu) * OSM_XO_KHZ;
			if (i > 0 && k == khz[i - 1]) {
				break;
			}
			khz[rows++] = k;
			if (at < (int)sizeof(line) - 12) {
				at += snprintf(line + at, sizeof(line) - (size_t)at, " %u", k / 1000);
			}
		}
		line[at] = 0;
		uint32_t cur = osm_rd(b, OSM_PERF_STATE);
		printf("SWEET CPUFREQ: %s: %u rows (MHz)%s; requested row %u (%u MHz)\n", sweet_osm[d].name, rows, line, cur,
		    cur < rows ? khz[cur] / 1000 : 0);
		if (rows > 1 && ((mode >= 2 && sweet_osm[d].big) || mode >= 3)) {
			osm_wr(b, OSM_PERF_STATE, rows - 1);
			printf("SWEET CPUFREQ: %s: asked row %u (%u MHz), reads back %u\n", sweet_osm[d].name, rows - 1,
			    khz[rows - 1] / 1000, osm_rd(b, OSM_PERF_STATE));
			/* the governor takes this domain over 60 s after boot */
			gov_b[d] = b;
			memcpy(gov_khz[d], khz, rows * sizeof(khz[0]));
			gov_rows[d] = rows;
			gov_row[d] = rows - 1;
			gov_domain_on[d] = true;
		}
	}
	sweet_big_first();
	if (gov_domain_on[0] || gov_domain_on[1] || gov_domain_on[2]) {
		thread_t thread;
		if (kernel_thread_start(gov_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
			gov_running = true;
		}
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

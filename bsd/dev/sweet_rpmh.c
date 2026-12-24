/*
 * SWEET PM6150L L11C bring-up; see report.md for DT and source evidence.
 * Sole XNU apps-DRV owner, called from thread context with deep idle disabled.
 * No sleep/wake programming, SPMI writes or GIC handler. A vote that times out keeps only its own TCS;
 * the other ACTIVE TCS serves the next votes, and the first is taken back once the hardware is done with it.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int get_preemption_level(void);   /* osfmk/arm/cpu_data.h */
int sweet_rpmh_vreg_enable(const char *res, unsigned mv);
void sweet_rpmh_vote_note(const char *name, int error);
int sweet_cmd_db_aux(const char *res, uint16_t *out, unsigned max, unsigned *count);

/* Live downstream DT has two positional reg entries, no reg-names. */
#define RH_RSC_PA       0x18220000u
#define RH_TCS_PA       0x18220d00u
#define RH_TCS_SIZE     0x3000u
#define RH_DICT_PA      0x0c3f000cu
#define RH_DRV          2u
#define RH_ACTIVE_N     2u       /* DT order: ACTIVE 2, SLEEP 3, WAKE 3 */
#define RH_NORMAL_N     8u       /* hidden CONTROL TCS is not in this bank */
#define RH_TCS_STRIDE   0x2a0u
#define RH_CMD_STRIDE   0x14u
#define RH_IRQ_EN       0x00u
#define RH_IRQ_STATUS   0x04u
#define RH_IRQ_CLEAR    0x08u
#define RH_WAIT         0x10u
#define RH_CONTROL      0x14u
#define RH_STATUS       0x18u
#define RH_ENABLE       0x1cu
#define RH_MSGID        0x30u
#define RH_ADDR         0x34u
#define RH_DATA         0x38u
#define RH_CMD_STATUS   0x3cu
#define RH_AMC_EN       (1u << 16)
#define RH_TRIGGER      (1u << 24)
#define RH_ISSUED       (1u << 8)
#define RH_COMPLETE     (1u << 16)
#define RH_WRITE_ACK    (8u | (1u << 8) | (1u << 16))
#define RH_DB_MAGIC     0x0c0330dbu
#define RH_DB_HEADER    144u
#define RH_DB_ENTRY     24u
#define RH_DB_MAX       0x100000u /* policy bound, not a DT size */
#define RH_VRM          4u
#define RH_ARC          3u
#define RH_BCM          5u
#define RH_TIMEOUT_US   100000u

static vm_offset_t rh_rsc, rh_tcs, rh_dict, rh_db;
static uint32_t rh_db_size;
static unsigned rh_ncpt;
static unsigned rh_lock;
static bool rh_poisoned;
static uint32_t rh_stuck;               /* ACTIVE TCSs whose vote timed out (under rh_lock) */
static unsigned rh_late, rh_timeouts, rh_reclaimed, rh_lock_waits;
static bool rh_sh_dumped;
#define RH_DIAG_KEEP 16u
#define RH_SH_KEEP 128u
#define RH_VOTE_KEEP 16u
static unsigned rh_diag_count;
static int rh_diag_last_error;
static char rh_diag_lines[RH_DIAG_KEEP][192];
static unsigned rh_sh_resource_count;
static char rh_sh_resource_lines[RH_SH_KEEP][96];
static unsigned rh_vote_count;
static char rh_vote_lines[RH_VOTE_KEEP][96];

static int
sysctl_sweet_rpmh_diag(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
    char line[256];
    unsigned diagCount = __atomic_load_n(&rh_diag_count, __ATOMIC_RELAXED);
    int n = snprintf(line, sizeof(line), "events %u last-error %d busy %u poisoned %u stuck %#x timeouts %u "
        "taken-back %u unseen-start %u lock-waits %u\nlast 16 RPMh diagnostics:",
        diagCount, __atomic_load_n(&rh_diag_last_error, __ATOMIC_RELAXED),
        __atomic_load_n(&rh_lock, __ATOMIC_RELAXED), rh_poisoned ? 1u : 0u,
        rh_stuck, rh_timeouts, rh_reclaimed, rh_late, rh_lock_waits);
    int error = SYSCTL_OUT(req, line, (size_t)n);
    if (error) return error;
    unsigned first = diagCount > RH_DIAG_KEEP ? diagCount - RH_DIAG_KEEP : 0;
    for (unsigned seq = first; seq < diagCount; seq++) {
        char saved[sizeof(rh_diag_lines[0])];
        bcopy(rh_diag_lines[seq % RH_DIAG_KEEP], saved, sizeof(saved));
        n = snprintf(line, sizeof(line), "\n%u %s", seq + 1, saved);
        if ((error = SYSCTL_OUT(req, line, (size_t)n)) != 0) return error;
    }
    unsigned shCount = __atomic_load_n(&rh_sh_resource_count, __ATOMIC_RELAXED);
    n = snprintf(line, sizeof(line), "\nSH resource id entries (%u; retained %u):", shCount,
        shCount < RH_SH_KEEP ? shCount : RH_SH_KEEP);
    if ((error = SYSCTL_OUT(req, line, (size_t)n)) != 0) return error;
    for (unsigned i = 0; i < shCount && i < RH_SH_KEEP; i++) {
        char saved[sizeof(rh_sh_resource_lines[0])];
        bcopy(rh_sh_resource_lines[i], saved, sizeof(saved));
        n = snprintf(line, sizeof(line), "\n%s", saved);
        if ((error = SYSCTL_OUT(req, line, (size_t)n)) != 0) return error;
    }
    unsigned voteCount = __atomic_load_n(&rh_vote_count, __ATOMIC_RELAXED);
    n = snprintf(line, sizeof(line), "\nGPU DDR/NoC vote results (%u; last %u):", voteCount,
        voteCount < RH_VOTE_KEEP ? voteCount : RH_VOTE_KEEP);
    if ((error = SYSCTL_OUT(req, line, (size_t)n)) != 0) return error;
    unsigned voteFirst = voteCount > RH_VOTE_KEEP ? voteCount - RH_VOTE_KEEP : 0;
    for (unsigned seq = voteFirst; seq < voteCount; seq++) {
        char saved[sizeof(rh_vote_lines[0])];
        bcopy(rh_vote_lines[seq % RH_VOTE_KEEP], saved, sizeof(saved));
        n = snprintf(line, sizeof(line), "\n%s", saved);
        if ((error = SYSCTL_OUT(req, line, (size_t)n)) != 0) return error;
    }
    return SYSCTL_OUT(req, "\0", 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_rpmh_diag, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_sweet_rpmh_diag, "A", "Sweet RPMh recent diagnostics, SH resources and GPU vote results");

static void
rh_diag(const char *name, const char *reason, int error)
{
    __atomic_store_n(&rh_diag_last_error, error, __ATOMIC_RELAXED);
    unsigned seq = __atomic_fetch_add(&rh_diag_count, 1, __ATOMIC_RELAXED);
    char entry[sizeof(rh_diag_lines[0])];
    snprintf(entry, sizeof(entry), "%s: %s -> %d", name ? name : "(unknown)", reason, error);
    bcopy(entry, rh_diag_lines[seq % RH_DIAG_KEEP], sizeof(entry));
    if (seq < RH_DIAG_KEEP) {
        printf("SWEET RPMH: %s\n", entry);
    }
}

void
sweet_rpmh_vote_note(const char *name, int error)
{
    unsigned seq = __atomic_fetch_add(&rh_vote_count, 1, __ATOMIC_RELAXED);
    char entry[sizeof(rh_vote_lines[0])];
    snprintf(entry, sizeof(entry), "%s voted-to-top result=%d", name ? name : "(unknown)", error);
    bcopy(entry, rh_vote_lines[seq % RH_VOTE_KEEP], sizeof(entry));
}

static uint32_t
rh_read(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
rh_write(vm_offset_t base, uint32_t off, uint32_t value)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = value;
	__asm__ volatile("dsb osh" ::: "memory");
}

static bool
rh_sync(uint32_t off, uint32_t value)
{
	rh_write(rh_tcs, off, value);
	for (unsigned i = 0; i < 1000; ++i) {
		if (rh_read(rh_tcs, off) == value) {
			return true;
		}
		delay(1);
	}
	printf("SWEET RPMH: readback timeout off=%#x want=%#x got=%#x\n",
	    off, value, rh_read(rh_tcs, off));
	return false;
}

/* DB is little endian; avoid packed structs and unaligned Device loads. */
static uint16_t
rh_db16(uint32_t off)
{
	uint32_t v = rh_read(rh_db, off & ~3u);
	return (uint16_t)(v >> (8u * (off & 3u)));
}

static bool
rh_range(uint32_t off, uint32_t size)
{
	return off <= rh_db_size && size <= rh_db_size - off;
}

/* Dump every SH* command-DB resource once; these are the memory-NoC BCMs. */
static void
rh_dump_sh_resources(void)
{
	if (rh_sh_dumped) {
		return;
	}
	rh_sh_dumped = true;
	for (unsigned i = 0; i < 8; ++i) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = rh_db16(h);
		if (!slave) break;
		uint32_t entries = RH_DB_HEADER + rh_db16(h + 2);
		unsigned count = rh_db16(h + 6);
		if ((entries & 3u) || !rh_range(entries, count * RH_DB_ENTRY)) {
			rh_diag("cmd-db", "invalid slave table while listing SH resources", EINVAL);
			return;
		}
		for (unsigned j = 0; j < count; ++j) {
			uint32_t e = entries + RH_DB_ENTRY * j;
			uint32_t k0 = rh_read(rh_db, e), k1 = rh_read(rh_db, e + 4);
			char id[9];
			for (unsigned c = 0; c < 4; ++c) id[c] = (char)(k0 >> (8u * c));
			for (unsigned c = 0; c < 4; ++c) id[4 + c] = (char)(k1 >> (8u * c));
			id[8] = '\0';
			if (id[0] == 'S' && id[1] == 'H') {
                char line[sizeof(rh_sh_resource_lines[0])];
                snprintf(line, sizeof(line), "id=%s addr=%#x slave=%u", id, rh_read(rh_db, e + 16), slave);
                unsigned seen = __atomic_fetch_add(&rh_sh_resource_count, 1, __ATOMIC_RELAXED);
                if (seen < RH_SH_KEEP) bcopy(line, rh_sh_resource_lines[seen], sizeof(line));
                printf("SWEET RPMH: SH resource %s\n", line);
            }
		}
	}
}

static int
rh_map(const char *name)
{
	if (!rh_rsc) {
		rh_rsc = ml_io_map(RH_RSC_PA, 0x100);
	}
	if (!rh_tcs) {
		rh_tcs = ml_io_map(RH_TCS_PA, RH_TCS_SIZE);
	}
	if (!rh_dict) {
		rh_dict = ml_io_map(RH_DICT_PA, 8);
	}
	if (!rh_rsc || !rh_tcs || !rh_dict) {
		printf("SWEET RPMH: RSC/locator mapping failed\n");
		return ENOMEM;
	}
	uint32_t id = rh_read(rh_rsc, 0);
	uint32_t solver = rh_read(rh_rsc, 4);
	uint32_t config = rh_read(rh_rsc, 0x0c);
	unsigned major = (id >> 16) & 0xffu;
	unsigned count = (config >> (6u * RH_DRV)) & 0x3fu;
	rh_ncpt = (config >> 27) & 0x1fu;
	printf("SWEET RPMH: rsc=%#x tcs=%#x DRV=%u id=%#x solver=%#x config=%#x TCS=%u ncpt=%u\n",
	    RH_RSC_PA, RH_TCS_PA, RH_DRV, id, solver, config, count, rh_ncpt);
	/* This client implements the pre-v3 layout only; do not guess v3 offsets. */
	if ((major != 1 && major != 2) || config == 0xffffffffu ||
	    solver == 0xffffffffu || count < RH_NORMAL_N ||
	    count > RH_TCS_SIZE / RH_TCS_STRIDE || rh_ncpt < 3 || rh_ncpt > 16) {
		printf("SWEET RPMH: unsupported RSC geometry/revision\n");
		rh_diag(name, "unsupported RSC geometry/revision", ENODEV);
		return ENODEV;
	}
	if (!rh_db) {
		uint32_t pa = rh_read(rh_dict, 0);
		uint32_t size = rh_read(rh_dict, 4);
		printf("SWEET RPMH: cmd-db locator=%#x pa=%#x size=%#x\n", RH_DICT_PA, pa, size);
		/* Firmware supplies the reserved RAM address; never scan physical RAM. */
		if (pa < 0x80000000u || (pa & 3u) || (size & 3u) ||
		    size < RH_DB_HEADER || size > RH_DB_MAX ||
		    (uint64_t)pa + size > 0x100000000ULL) {
			printf("SWEET RPMH: invalid cmd-db locator\n");
			rh_diag(name, "invalid command-DB locator address/size", EINVAL);
			return EINVAL;
		}
		rh_db = ml_io_map(pa, size);
		if (!rh_db) {
			return ENOMEM;
		}
		rh_db_size = size;
	}
	uint32_t db_version = rh_read(rh_db, 0);
	uint32_t magic = rh_read(rh_db, 4);
	uint32_t flags = rh_read(rh_db, 140);
	printf("SWEET RPMH: cmd-db version=%#x magic=%#x checksum=%#x flags=%#x\n",
	    db_version, magic, rh_read(rh_db, 136), flags);
	/* Linux only checks magic; version 1 is an intentionally stricter policy. */
	if (magic != RH_DB_MAGIC || db_version != 1 || (flags & 1u)) {
		printf("SWEET RPMH: unsupported/standalone cmd-db\n");
		rh_diag(name, "unsupported/standalone command-DB header", EINVAL);
		return EINVAL;
	}
	rh_dump_sh_resources();
	return 0;
}

static int
rh_lookup(const char *res, uint32_t *address)
{
	uint32_t key[2] = {0, 0};
	for (unsigned i = 0; i < 8 && res[i]; ++i) {
		key[i / 4] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4));
	}
	unsigned matches = 0, differing = 0;
	uint32_t first = 0;
	for (unsigned i = 0; i < 8; ++i) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = rh_db16(h);
		if (!slave) {
			break;
		}
		uint32_t entries = RH_DB_HEADER + rh_db16(h + 2);
		uint32_t aux = RH_DB_HEADER + rh_db16(h + 4);
		unsigned count = rh_db16(h + 6);
		if (slave < 3 || slave > 5 || (entries & 3u) ||
		    !rh_range(entries, count * RH_DB_ENTRY) || !rh_range(aux, 0)) {
			printf("SWEET RPMH: malformed cmd-db slave header %u\n", i);
			rh_diag(res, "malformed command-DB slave header", EINVAL);
			return EINVAL;
		}
		for (unsigned j = 0; j < count; ++j) {
			uint32_t e = entries + RH_DB_ENTRY * j;
			if (rh_read(rh_db, e) != key[0] || rh_read(rh_db, e + 4) != key[1]) {
				continue;
			}
			uint32_t addr = rh_read(rh_db, e + 16);
			/* 0147: BCM (bus clock manager) resources too: the GPU's DDR vote (sweet_gpu.c) */
			/* VRM/ARC command addresses are 16-byte aligned; BCM vote registers are 32-bit aligned. */
			uint32_t align_mask = slave == RH_BCM ? 3u : 15u;
			if ((slave != RH_VRM && slave != RH_ARC && slave != RH_BCM) || (addr >> 16) != slave ||
			    (addr & align_mask) || !rh_range(aux + rh_db16(e + 22), rh_db16(e + 20))) {
				printf("SWEET RPMH: invalid VRM/ARC/BCM entry for %s\n", res);
				rh_diag(res, "invalid resource type/address/aux range in command-DB", EINVAL);
				return EINVAL;
			}
			/* (camera: "bobc1" is listed twice with the same address; only different addresses are ambiguous) */
			if (matches && addr != first) {
				++differing;
			}
			if (!matches) {
				first = addr;
			}
			*address = first;
			++matches;
			printf("SWEET RPMH: %s addr=%#x slave=%u aux-version=%#x priority=%#x:%#x\n",
			    res, addr, slave, rh_db16(h + 8),
			    rh_read(rh_db, e + 8), rh_read(rh_db, e + 12));
		}
	}
	if (matches == 0 || differing) {
		printf("SWEET RPMH: %s lookup matches=%u; refusing\n", res, matches);
		rh_diag(res, differing ? "ambiguous command-DB address" : "resource not found in command-DB", ENODEV);
		return ENODEV;
	}
	return 0;
}

/*
 * GUACAMOLE: cmd-db auxiliary data of one resource (any slave type), as
 * the little-endian 16-bit words Linux's cmd_db_read_aux_data() returns:
 * the ARC levels ("gfx.lvl", "cx.lvl", "mx.lvl") the GMU perf table needs.
 * Read-only; no RSC traffic.
 */
int
sweet_cmd_db_aux(const char *res, uint16_t *out, unsigned max, unsigned *count)
{
	int err = rh_map(res);
	if (err) {
		return err;
	}
	uint32_t key[2] = {0, 0};
	for (unsigned i = 0; i < 8 && res[i]; ++i) {
		key[i / 4] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4));
	}
	for (unsigned i = 0; i < 8; ++i) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = rh_db16(h);
		if (!slave) {
			break;
		}
		uint32_t entries = RH_DB_HEADER + rh_db16(h + 2);
		uint32_t aux = RH_DB_HEADER + rh_db16(h + 4);
		unsigned n = rh_db16(h + 6);
		if ((entries & 3u) || !rh_range(entries, n * RH_DB_ENTRY) || !rh_range(aux, 0)) {
			rh_diag(res, "malformed command-DB auxiliary slave header", EINVAL);
			return EINVAL;
		}
		for (unsigned j = 0; j < n; ++j) {
			uint32_t e = entries + RH_DB_ENTRY * j;
			if (rh_read(rh_db, e) != key[0] || rh_read(rh_db, e + 4) != key[1]) {
				continue;
			}
			uint32_t len = rh_db16(e + 20), off = aux + rh_db16(e + 22);
			if ((len & 1u) || !rh_range(off, len)) {
				rh_diag(res, "invalid command-DB auxiliary range", EINVAL);
				return EINVAL;
			}
			unsigned words = len / 2u;
			for (unsigned k = 0; k < words && k < max; ++k) {
				out[k] = rh_db16(off + 2u * k);
			}
			*count = words < max ? words : max;
			return 0;
		}
	}
	return ENOENT;
}

static bool
rh_free(unsigned t)
{
	uint32_t b = t * RH_TCS_STRIDE;
	/* Idle alone is insufficient: a sleep/wake payload can be armed and idle. */
	return rh_read(rh_tcs, b + RH_STATUS) != 0 &&
	    rh_read(rh_tcs, b + RH_STATUS) != 0xffffffffu &&
	    rh_read(rh_tcs, b + RH_CONTROL) == 0 &&
	    rh_read(rh_tcs, b + RH_ENABLE) == 0 &&
	    rh_read(rh_tcs, b + RH_WAIT) == 0 &&
	    !(rh_read(rh_tcs, RH_IRQ_STATUS) & (1u << t));
}

/*
 * One vote at a time. A second caller waits for the first (it used to get EBUSY at once, and wland, adspd and
 * slpid take any error as final). Sleeps when it may; at most 500 ms, as one vote takes at most 100.
 */
static bool
rh_acquire(void)
{
	uint64_t now, end;

	if (!__atomic_exchange_n(&rh_lock, 1, __ATOMIC_ACQUIRE)) {
		return true;
	}
	__atomic_fetch_add(&rh_lock_waits, 1, __ATOMIC_RELAXED);
	clock_interval_to_deadline(500, NSEC_PER_MSEC, &end);
	do {
		if (get_preemption_level() == 0 && ml_get_interrupts_enabled()) {
			(void)tsleep(&rh_lock, PZERO, "rpmh", 1);
		} else {
			delay(20);
		}
		if (!__atomic_exchange_n(&rh_lock, 1, __ATOMIC_ACQUIRE)) {
			return true;
		}
		now = mach_absolute_time();
	} while (now < end);
	return false;
}

/* Free our own commands in TCS t: trigger off before the mode, then the enables and the interrupt status. */
static bool
rh_release(unsigned t)
{
	uint32_t b = t * RH_TCS_STRIDE, bit = 1u << t;

	if (!rh_sync(b + RH_CONTROL, RH_AMC_EN) || !rh_sync(b + RH_CONTROL, 0) ||
	    !rh_sync(b + RH_ENABLE, 0) || !rh_sync(b + RH_WAIT, 0)) {
		return false;
	}
	rh_write(rh_tcs, RH_IRQ_CLEAR, bit); /* W1C: never clear other TCS bits */
	return !(rh_read(rh_tcs, RH_IRQ_STATUS) & bit);
}

/* A TCS whose vote timed out: take it back once the hardware says idle with every enabled command complete. */
static void
rh_reclaim(void)
{
	for (unsigned t = 0; t < RH_ACTIVE_N; ++t) {
		uint32_t b = t * RH_TCS_STRIDE;
		if (!(rh_stuck & (1u << t))) {
			continue;
		}
		uint32_t idle = rh_read(rh_tcs, b + RH_STATUS), enabled = rh_read(rh_tcs, b + RH_ENABLE);
		bool complete = idle != 0 && idle != 0xffffffffu;
		for (unsigned c = 0; c < rh_ncpt; ++c) {
			if (enabled & (1u << c)) {
				uint32_t st = rh_read(rh_tcs, b + RH_CMD_STATUS + c * RH_CMD_STRIDE);
				complete &= st != 0xffffffffu &&
				    (st & (RH_ISSUED | RH_COMPLETE)) == (RH_ISSUED | RH_COMPLETE);
			}
		}
		if (complete && rh_release(t)) {
			rh_stuck &= ~(1u << t);
			++rh_reclaimed;
			printf("SWEET RPMH: TCS%u finished late; taken back\n", t);
		}
	}
}

static int
rh_send_cmds(uint32_t address, unsigned n, const uint32_t *offsets, const uint32_t *values)
{
	if (n == 0 || n > 4 || n > rh_ncpt || offsets == NULL || values == NULL) {
		rh_diag("RPMh send", "invalid command count/pointers", EINVAL);
		return EINVAL;
	}
	/* Linux bcm_voter sends one 32-bit BCM_TCS_CMD at the CMD-DB address itself. */
	bool bcm = (address >> 16) == RH_BCM;
	if (bcm && (n != 1 || offsets[0] != 0)) {
		rh_diag("RPMh BCM send", "BCM vote must be one command at the resource address", EINVAL);
		return EINVAL;
	}
	rh_reclaim();
	int chosen = -1;
	for (unsigned t = 0; t < RH_ACTIVE_N; ++t) {
		uint32_t b = t * RH_TCS_STRIDE;
		uint32_t enabled = rh_read(rh_tcs, b + RH_ENABLE);
		printf("SWEET RPMH: ACTIVE TCS%u idle=%#x control=%#x enable=%#x wait=%#x\n",
		    t, rh_read(rh_tcs, b + RH_STATUS), rh_read(rh_tcs, b + RH_CONTROL),
		    enabled, rh_read(rh_tcs, b + RH_WAIT));
		if (enabled & ~((1u << rh_ncpt) - 1u)) {
			return EIO;
		}
		for (unsigned c = 0; c < rh_ncpt; ++c) {
			if ((enabled & (1u << c)) &&
			    (rh_read(rh_tcs, b + RH_ADDR + c * RH_CMD_STRIDE) & ~15u) == address) {
				printf("SWEET RPMH: conflicting inherited request for %#x in TCS%u\n", address, t);
				return EBUSY;
			}
		}
		if (chosen < 0 && rh_free(t)) {
			chosen = (int)t;
		}
	}
	if (chosen < 0) {
		printf("SWEET RPMH: no empty idle ACTIVE TCS; leaving inherited state intact\n");
		return EBUSY;
	}
	unsigned t = (unsigned)chosen;
	uint32_t b = t * RH_TCS_STRIDE, bit = 1u << t;
	uint32_t irq_en = rh_read(rh_tcs, RH_IRQ_EN);
	if (irq_en == 0xffffffffu || !rh_free(t)) {
		return EBUSY;
	}
	/* Only this TCS's source is masked. Other sources/CPU IRQs remain intact. */
	if (!rh_sync(RH_IRQ_EN, irq_en & ~bit)) {
		rh_poisoned = true;
		return EIO;
	}
	if (!rh_free(t)) {
		/* No payload was touched. Do not acknowledge somebody else's IRQ. */
		if (!rh_sync(RH_IRQ_EN, (rh_read(rh_tcs, RH_IRQ_EN) & ~bit) | (irq_en & bit))) {
			rh_poisoned = true;
		}
		return EBUSY;
	}
	/* From here a register that does not read back stops all votes for this boot (a timeout does not). */
	rh_poisoned = true;
	uint32_t mask = (1u << n) - 1u;
	printf("SWEET RPMH: TCS%u ACTIVE %u commands at %#x (first %#x=%u) irq-enable=%#x\n", t, n, address,
	    offsets[0], values[0], irq_en);
	for (unsigned c = 0; c < n; ++c) {
		uint32_t cmd = b + c * RH_CMD_STRIDE;
		uint32_t command_address = bcm ? address : address + offsets[c];
		if (!rh_sync(cmd + RH_MSGID, RH_WRITE_ACK) ||
		    !rh_sync(cmd + RH_ADDR, command_address) ||
		    !rh_sync(cmd + RH_DATA, values[c])) {
			return EIO;
		}
	}
	if (!rh_sync(b + RH_WAIT, mask) || !rh_sync(b + RH_ENABLE, mask) ||
	    !rh_sync(b + RH_CONTROL, 0) || !rh_sync(b + RH_CONTROL, RH_AMC_EN)) {
		return EIO;
	}
	rh_write(rh_tcs, b + RH_CONTROL, RH_AMC_EN | RH_TRIGGER);
	uint32_t irq = 0, idle = 0, status[4] = {0, 0, 0, 0};
	bool done = false, progress = false;
	uint64_t settled, end;
	clock_interval_to_deadline(1, NSEC_PER_MSEC, &settled);
	clock_interval_to_deadline(RH_TIMEOUT_US, NSEC_PER_USEC, &end);
	for (;;) {
		uint64_t now = mach_absolute_time();    /* before the reads: a pause after them only means one more round */
		irq = rh_read(rh_tcs, RH_IRQ_STATUS);
		idle = rh_read(rh_tcs, b + RH_STATUS);
		bool complete = true;
		for (unsigned c = 0; c < n; ++c) {
			status[c] = rh_read(rh_tcs, b + RH_CMD_STATUS + c * RH_CMD_STRIDE);
			complete &= status[c] != 0xffffffffu &&
			    (status[c] & (RH_ISSUED | RH_COMPLETE)) == (RH_ISSUED | RH_COMPLETE);
		}
		/* A fresh IRQ or observed execution transition excludes stale CMD_STATUS. */
		progress |= idle == 0 || !complete;
		/*
		 * A vote takes microseconds. If this thread is preempted between the trigger and the first read, the
		 * busy phase is over and never seen, and our IRQ is masked, so its status stays 0: a finished vote was
		 * then called a timeout, and every later vote of the boot refused (no Wi-Fi, no sound). A millisecond
		 * after the trigger, idle with all commands complete is this vote's own result.
		 */
		if (idle && idle != 0xffffffffu && irq != 0xffffffffu &&
		    ((irq & bit) || progress || now >= settled) && complete) {
			if (!(irq & bit) && !progress) {
				__atomic_fetch_add(&rh_late, 1, __ATOMIC_RELAXED);
			}
			done = true;
			break;
		}
		if (now >= end) {
			break;
		}
		delay(1);
	}
	printf("SWEET RPMH: TCS%u done=%d irq=%#x idle=%#x control=%#x cmd-status=%#x/%#x/%#x\n",
	    t, done, irq, idle, rh_read(rh_tcs, b + RH_CONTROL), status[0], status[1], status[2]);
	if (!done) {
		/* Only this TCS is out of use; rh_reclaim() takes it back if the hardware finishes. */
		rh_stuck |= bit;
		++rh_timeouts;
		rh_poisoned = false;
		printf("SWEET RPMH: timeout; TCS%u set aside, the next votes use the other one\n", t);
		return ETIMEDOUT;
	}
	/* Proven completion: clear trigger before mode, then free only our commands. */
	if (!rh_release(t) ||
	    !rh_sync(RH_IRQ_EN, (rh_read(rh_tcs, RH_IRQ_EN) & ~bit) | (irq_en & bit))) {
		return EIO;
	}
	rh_poisoned = false;
	printf("SWEET RPMH: ACTIVE vote complete (rail voltage requires hardware verification)\n");
	return 0;
}

static int
rh_send(uint32_t address, unsigned mv)
{
	/* HPM (raw 7) is supported by this PMIC5 LDO; enable comes last. */
	const uint32_t offsets[3] = {0, 8, 4};
	const uint32_t values[3] = {mv, 7, 1};
	return rh_send_cmds(address, 3, offsets, values);
}

/*
 * Any VRM or ARC resource, 1-4 commands (offset from the resource address,
 * value): for /dev/pmem's PMEM_RPMH (userland bring-up of the modem and
 * WLAN: ARC levels of cx/mss, WLAN rails). No policy: a debugging path.
 */
int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);

int
sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values)
{
	if (!res || n == 0 || n > 4) {
		rh_diag(res, "invalid write arguments", EINVAL);
		return EINVAL;
	}
	if (!rh_acquire()) {
		rh_diag(res, "another vote held the RPMh lock for 500 ms", EBUSY);
		return EBUSY;
	}
	int error = EIO;
	uint32_t address = 0;
	if (!rh_poisoned) {
		error = rh_map(res);
		if (!error) {
			error = rh_lookup(res, &address);
		}
		if (!error) {
			error = rh_send_cmds(address, n, offsets, values);
		}
	}
    if (error != 0) rh_diag(res, "write returned error", error);
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

int
sweet_rpmh_vreg_enable(const char *res, unsigned mv)
{
	/* Board-specific helper: do not apply PMIC5-LDO policy to arbitrary resources. */
	/* GUACAMOLE: the touch rail is pm8150 L17A, DT range 2856..3008 mV. */
	if (!res || strcmp(res, "ldoa17") || mv < 2856 || mv > 3008) {
		printf("SWEET RPMH: expected ldoa17 and 2856..3008 mV\n");
		rh_diag(res, "invalid LDO helper resource or voltage", EINVAL);
		return EINVAL;
	}
	if (!rh_acquire()) {
		rh_diag(res, "another vote held the RPMh lock for 500 ms", EBUSY);
		return EBUSY;
	}
	int error = EIO;
	uint32_t address = 0;
	if (rh_poisoned) {
		printf("SWEET RPMH: previous uncertain transaction; refusing further access\n");
		goto out;
	}
	error = rh_map(res);
	if (!error) {
		error = rh_lookup(res, &address);
	}
	if (!error) {
		error = rh_send(address, mv);
	}
out:
	if (error) {
		printf("SWEET RPMH: enable failed errno=%d\n", error);
	}
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

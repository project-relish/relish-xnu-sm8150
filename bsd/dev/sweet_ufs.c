/*
 * SWEET internal UFS root device.
 *
 * The Qualcomm UFS host (UFSHCI 2.1) is left enabled with the link up by the
 * bootloader, which loaded our boot image from it. This driver reuses that
 * state: it points the transfer request list at its own memory (verifying the
 * host took it before ringing any doorbell) and issues polled SCSI commands,
 * one at a time, to LUN 0. It finds one GPT partition by name (boot-arg
 * ufsroot=, default "userdata") and exposes it as the BSD disk ufsroot0
 * (rufsroot0), with 512-byte logical sectors over the device's 4 KiB blocks.
 * Root on it with rd=ufsroot0.
 *
 * All DMA goes through one physically contiguous allocation (descriptors and
 * a 1 MiB bounce buffer); the host is not cache coherent, so caches are
 * cleaned/invalidated around each command.
 *
 * Writes are refused unless boot-arg ufsrw=1 is set. Every write is checked
 * against the partition bounds again right before it is issued, so nothing
 * outside the named partition can be written.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/kalloc.h>
#include <machine/machine_routines.h>
#include <arm/caches_internal.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <libkern/libkern.h>
#include <machine/atomic.h>
#include <sys/sysctl.h>

extern void sweet_apfs_test_start(void);

extern void sweet_media_publish(const char *name, int major, int minor, uint64_t bytes, uint32_t blockSize, int writable);
extern void sweet_venus_start(void);           /* bsd/dev/sweet_venus.c: publishes SweetVenus (2026-12-21) */
extern void sweet_syscfg_publish(void);         /* iokit/Kernel/arm/SweetSysCfg.cpp (2026-12-21) */

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
/* osfmk/arm/machine_routines.h, not exported to the BSD layer */
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
/* osfmk/arm/cpu_data.h, not exported to the BSD layer */
extern int get_preemption_level(void);
extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern void thread_deallocate(thread_t);
extern int hz;
static void sweet_log_start(void);
extern void sweet_sample_start(void);
extern void sweet_keys_init(void);
extern void sweet_touch_init(void);
extern void sweet_haptic_init(void);	/* 0248 */
extern void sweet_bootb_init(void);	/* /dev/sweetbootb (bsd/dev/sweet_bootb.c) */
extern void sweet_camhw_init(void);	/* IMX586 bring-up, boot-arg sweetcamhw */
extern void sweet_cpufreq_init(void);
extern void sweet_usb_probe(void);
extern void sweet_gpu_probe(void);
extern void sweet_mailbox_probe(void);
extern void sweet_pcie1_start(void);

#define REG_CAP         0x00
#define REG_IS          0x20
#define REG_IE          0x24
#define REG_HCS         0x30
#define REG_HCE         0x34
#define REG_UTRLBA      0x50
#define REG_UTRLBAU     0x54
#define REG_UTRLDBR     0x58
#define REG_UTRLCLR     0x5c
#define REG_UTRLRSR     0x60

#define HCS_DP          (1u << 0)
#define HCS_UTRLRDY     (1u << 1)
#define CAP_64AS        (1u << 24)              /* 64-bit DMA addressing */

#define UFS_BLOCK       4096u
#define BOUNCE_SIZE     (1u << 20)
#define PRDT_CHUNK      (256u << 10)            /* PRDT byte count field: 18 bits */
#define PRDT_MAX        (BOUNCE_SIZE / PRDT_CHUNK)
#define CMD_TIMEOUT_NS  (5ull * NSEC_PER_SEC)
#define CMD_SPIN_NS     (50ull * NSEC_PER_USEC)
#define CMD_SLEEP_NS    (200ull * NSEC_PER_USEC)

/* Wire format emitted by tools/sweet-rootfile/sweetrootmap.c and embedded
 * verbatim as /chosen/sweet-rootfile-map by tools/mkadt.py. */
#define SWEET_ROOTFILE_MAGIC "SWRFEXT1"
#define SWEET_ROOTFILE_VERSION 1u
#define SWEET_ROOTFILE_MAX_EXTENTS 4096u
#define SWEET_ROOTFILE_MAP_MAX (sizeof(struct sweet_rootfile_header) + \
	SWEET_ROOTFILE_MAX_EXTENTS * sizeof(struct sweet_rootfile_extent))

struct sweet_rootfile_header {
	char magic[8];
	uint32_t version;
	uint32_t header_bytes;
	uint32_t total_bytes;
	uint32_t extent_count;
	uint32_t block_size;
	uint32_t reserved;
	uint64_t file_bytes;
	uint64_t partition_first_block;
	uint64_t partition_blocks;
	uint64_t checksum;
};

struct sweet_rootfile_extent {
	uint64_t logical_block;
	uint64_t physical_block;
	uint64_t block_count;
};

struct utrd {
	uint32_t dw0, dw1, dw2, dw3;
	uint32_t ucdba, ucdbau;
	uint32_t resp;          /* [31:16] response UPIU offset, [15:0] length, DWORDs */
	uint32_t prdt;          /* [31:16] PRDT offset (DWORDs), [15:0] entries */
};

struct ucd {
	uint8_t cmd[512];
	uint8_t resp[512];
	struct {
		uint32_t addr_lo, addr_hi, rsvd, dbc;
	} prdt[PRDT_MAX];
};

/*
 * 2026-12-07 (hotdogg, roots moved into files on userdata): the persistent console log lives in the free space
 * that tools/gpt-userdata-full.py leaves at the end of LUN 0, right below the shim's 4 MiB boot-menu block
 * (last usable LBA - 1023 .. last usable LBA): log blocks [last usable - 1023 - SWEET_TAIL_LOG_BLOCKS,
 * last usable - 1023). Used only when no GPT entry overlaps that range. Pull it from One UI or TWRP with
 * tools/sweet-log-pull.sh (TAIL=1).
 */
#define SWEET_TAIL_LOG_BLOCKS   1025u           /* == SWEET_LOG_BLOCKS: header + 4 MiB ring */
#define SWEET_TAIL_MENU_BLOCKS  1024u

/* Layout of the contiguous DMA allocation. */
#define DMA_UTRL        0x0000                  /* 1 KiB aligned */
#define DMA_UCD         0x1000                  /* 128 byte aligned */
#define DMA_BOUNCE      0x4000
#define DMA_SIZE        (DMA_BOUNCE + BOUNCE_SIZE)

static struct {
	vm_offset_t regs;
	vm_offset_t dma;                        /* kernel VA of the DMA allocation */
	uint64_t dma_pa;
	uint8_t lun;
	uint8_t tag;
	uint64_t first_block, nblocks;          /* partition, in 4 KiB device blocks */
	uint64_t root_first, root_n;            /* 2026-12-21: the root partition's, kept (the helpers swap the two above) */
	uint64_t rootfile_bytes;
	uint32_t rootfile_extent_count;
	struct sweet_rootfile_extent rootfile_extents[SWEET_ROOTFILE_MAX_EXTENTS];
	bool rootfile;
	uint64_t log_base;                      /* 2026-12-07: LUN-tail log area (no GPT entry), 0 = partition tail */
	uint32_t secsize;                       /* logical sector size for the BSD layer */
	bool writable;                          /* boot-arg ufsrw=1 */
	bool cache;                             /* boot-arg ufscache=1 */
	bool wait;                              /* boot-arg ufswait=1 */
	int bmajor, cmajor;
	dev_t bdev;
	bool ready;
} su;

static LCK_GRP_DECLARE(sweet_ufs_grp, "sweet_ufs");
static LCK_MTX_DECLARE(sweet_ufs_lock, &sweet_ufs_grp);
/* the LUN of slot 0's commands: su.lun, but for boot_b's (LUN 4) while sweet_ufs_lock is held. The fast path has its own use of su.lun: never change that */
static uint8_t ufs_slot0_lun;

static uint64_t
rootfile_checksum(const uint8_t *bytes, size_t length)
{
	/* FNV-1a-64; checksum field is zeroed by the producer while hashing. */
	uint64_t h = 14695981039346656037ULL;
	for (size_t i = 0; i < length; i++) {
		h ^= bytes[i];
		h *= 1099511628211ULL;
	}
	return h;
}

static int
sweet_ufs_load_rootfile_map(const char *partition_name)
{
	DTEntry chosen;
	const void *bytes = NULL;
	unsigned int size = 0;
	uint32_t enabled = 0;
	/*
	 * 2026-12-07: on by default for ufsroot=userdata (a root on userdata is always a file; the boot-args are at
	 * XNU's 607-byte limit). sweetrootfile=0 turns it off; sweetrootfile=1 still forces it.
	 */
	if (!PE_parse_boot_argn("sweetrootfile", &enabled, sizeof(enabled))) {
		enabled = strcmp(partition_name, "userdata") == 0;
	}
	if (enabled != 1) {
		return 0;
	}
	if (strcmp(partition_name, "userdata") != 0) {
		printf("SWEET UFS: sweetrootfile requires ufsroot=userdata\n");
		return EINVAL;
	}
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "sweet-rootfile-map", &bytes, &size) != kSuccess ||
	    bytes == NULL || size < sizeof(struct sweet_rootfile_header) || size > SWEET_ROOTFILE_MAP_MAX) {
		printf("SWEET UFS: sweetrootfile map missing or out of bounds\n");
		return EINVAL;
	}
	const struct sweet_rootfile_header *h = (const struct sweet_rootfile_header *)bytes;
	if (memcmp(h->magic, SWEET_ROOTFILE_MAGIC, 8) != 0 || h->version != SWEET_ROOTFILE_VERSION ||
	    h->header_bytes != sizeof(*h) || h->total_bytes != size || h->block_size != UFS_BLOCK ||
	    h->reserved != 0 || h->extent_count == 0 || h->extent_count > SWEET_ROOTFILE_MAX_EXTENTS ||
	    h->file_bytes == 0 || (h->file_bytes & (UFS_BLOCK - 1)) != 0 ||
	    h->partition_first_block != 0 || h->partition_blocks != su.nblocks ||
	    size != sizeof(*h) + h->extent_count * sizeof(struct sweet_rootfile_extent)) {
		printf("SWEET UFS: sweetrootfile map header/length validation failed\n");
		return EINVAL;
	}
	/* Copy to aligned kernel storage after validating the checksum. */
	uint8_t *copy = (uint8_t *)kalloc_data(size, Z_WAITOK | Z_ZERO);
	if (copy == NULL) {
		return ENOMEM;
	}
	memcpy(copy, bytes, size);
	((struct sweet_rootfile_header *)copy)->checksum = 0;
	uint64_t checksum = rootfile_checksum(copy, size);
	if (checksum != h->checksum) {
		printf("SWEET UFS: sweetrootfile map checksum mismatch\n");
		kfree_data(copy, size);
		return EINVAL;
	}
	const struct sweet_rootfile_extent *ext =
	    (const struct sweet_rootfile_extent *)((const uint8_t *)bytes + sizeof(*h));
	uint64_t logical = 0;
	for (uint32_t i = 0; i < h->extent_count; i++) {
		if (ext[i].logical_block != logical || ext[i].block_count == 0 ||
		    ext[i].physical_block >= su.nblocks || ext[i].block_count > su.nblocks - ext[i].physical_block ||
		    ext[i].block_count > UINT64_MAX - logical) {
			printf("SWEET UFS: sweetrootfile extent %u invalid (logical=%llu physical=%llu blocks=%llu)\n",
			    i, ext[i].logical_block, ext[i].physical_block, ext[i].block_count);
			kfree_data(copy, size);
			return EINVAL;
		}
		/* FIEMAP output is sorted by logical offset; reject physical aliasing too. */
		for (uint32_t j = 0; j < i; j++) {
			uint64_t a0 = ext[i].physical_block, a1 = a0 + ext[i].block_count;
			uint64_t b0 = ext[j].physical_block, b1 = b0 + ext[j].block_count;
			if (a0 < b1 && b0 < a1) {
				printf("SWEET UFS: sweetrootfile physical extents overlap (%u,%u)\n", j, i);
				kfree_data(copy, size);
				return EINVAL;
			}
		}
		logical += ext[i].block_count;
	}
	if (logical != h->file_bytes / UFS_BLOCK) {
		printf("SWEET UFS: sweetrootfile coverage mismatch: %llu blocks for %llu bytes\n",
		    logical, h->file_bytes);
		kfree_data(copy, size);
		return EINVAL;
	}
	memcpy(su.rootfile_extents, ext, h->extent_count * sizeof(*ext));
	su.rootfile_extent_count = h->extent_count;
	su.rootfile_bytes = h->file_bytes;
	su.rootfile = true;
	kfree_data(copy, size);
	printf("SWEET UFS: validated HFS+ root file map: %llu MiB, %u extents, userdata partition %llu blocks\n",
	    su.rootfile_bytes >> 20, su.rootfile_extent_count, su.nblocks);
	return 0;
}

static int
sweet_ufs_rootfile_lba(uint64_t logical_lba, uint64_t *physical_lba, uint64_t *available)
{
	for (uint32_t i = 0; i < su.rootfile_extent_count; i++) {
		const struct sweet_rootfile_extent *e = &su.rootfile_extents[i];
		if (logical_lba >= e->logical_block && logical_lba - e->logical_block < e->block_count) {
			uint64_t delta = logical_lba - e->logical_block;
			*physical_lba = su.first_block + e->physical_block + delta;
			*available = e->block_count - delta;
			return 0;
		}
	}
	return EINVAL;
}

static inline uint32_t
ufs_rd(uint32_t off)
{
	return *(volatile uint32_t *)(su.regs + off);
}

static inline void
ufs_wr(uint32_t off, uint32_t v)
{
	*(volatile uint32_t *)(su.regs + off) = v;
}

static void
dma_sync(uint32_t off, uint32_t len)
{
	flush_dcache64((addr64_t)(su.dma_pa + off), len, TRUE);
}

static void
dma_clean(uint32_t off, uint32_t len)
{
	clean_dcache64((addr64_t)(su.dma_pa + off), len, TRUE);
}

static void uf_kick(void);                      /* 2026-12-21: the fast path's thread (below) */

/*
 * One SCSI command in slot 0, data (if any) to/from the bounce buffer
 * (to the device when write is set). Returns 0 or an errno.
 */
static int
ufs_scsi(const uint8_t *cdb, unsigned cdb_len, uint32_t len, bool write)
{
	struct utrd *utrd = (struct utrd *)(su.dma + DMA_UTRL);
	struct ucd *ucd = (struct ucd *)(su.dma + DMA_UCD);
	uint64_t ucd_pa = su.dma_pa + DMA_UCD, bounce_pa = su.dma_pa + DMA_BOUNCE;

	assert(len <= BOUNCE_SIZE);
	bzero(utrd, sizeof(*utrd));
	bzero(ucd, sizeof(*ucd));

	ucd->cmd[0] = 0x01;                     /* COMMAND UPIU */
	ucd->cmd[1] = len ? (write ? 0x20 : 0x40) : 0x00;      /* W: data out, R: data in */
	ucd->cmd[2] = ufs_slot0_lun;
	ucd->cmd[3] = 0;                        /* 2026-12-21: tag 0 = slot 0 (the fast path tags its slot number) */
	ucd->cmd[12] = (uint8_t)(len >> 24);
	ucd->cmd[13] = (uint8_t)(len >> 16);
	ucd->cmd[14] = (uint8_t)(len >> 8);
	ucd->cmd[15] = (uint8_t)len;
	memcpy(&ucd->cmd[16], cdb, cdb_len);

	/* DD: 1 = memory to device, 2 = device to memory. */
	utrd->dw0 = (1u << 28) | ((len ? (write ? 1u : 2u) : 0u) << 25) | (1u << 24);
	utrd->dw2 = 0x0f;                       /* OCS invalid until updated */
	utrd->ucdba = (uint32_t)ucd_pa;
	utrd->ucdbau = (uint32_t)(ucd_pa >> 32);
	utrd->resp = (512u / 4) << 16 | (512u / 4);
	if (len) {
		uint32_t n = 0;
		for (uint32_t done = 0; done < len; done += PRDT_CHUNK, n++) {
			uint32_t chunk = MIN(PRDT_CHUNK, len - done);
			ucd->prdt[n].addr_lo = (uint32_t)(bounce_pa + done);
			ucd->prdt[n].addr_hi = (uint32_t)((bounce_pa + done) >> 32);
			ucd->prdt[n].dbc = chunk - 1;
		}
		utrd->prdt = (1024u / 4) << 16 | n;
	}

	if (su.cache) {
		dma_clean(DMA_UTRL, sizeof(*utrd));
		dma_clean(DMA_UCD, 16 + cdb_len);
		dma_sync(DMA_UCD + offsetof(struct ucd, resp), sizeof(ucd->resp));
		if (len) {
			dma_clean(DMA_UCD + offsetof(struct ucd, prdt),
			    (utrd->prdt & 0xffff) * sizeof(ucd->prdt[0]));
		}
	} else {
		dma_sync(DMA_UTRL, sizeof(*utrd));
		dma_sync(DMA_UCD, sizeof(*ucd));
	}
	if (len) {
		if (su.cache && write) {
			dma_clean(DMA_BOUNCE, len);
		} else {
			dma_sync(DMA_BOUNCE, len);
		}
	}
	__builtin_arm_dsb(0xf);

	ufs_wr(REG_UTRLDBR, 1);
	uint64_t deadline;
	nanoseconds_to_absolutetime(CMD_TIMEOUT_NS, &deadline);
	deadline += mach_absolute_time();
	bool sleepable = su.wait && su.ready && ml_get_interrupts_enabled() &&
	    !ml_at_interrupt_context() && get_preemption_level() == 0;
	uint64_t spin_until = 0, sleep_interval = 0;
	if (sleepable) {
		nanoseconds_to_absolutetime(CMD_SPIN_NS, &spin_until);
		spin_until += mach_absolute_time();
		nanoseconds_to_absolutetime(CMD_SLEEP_NS, &sleep_interval);
	}
	while (ufs_rd(REG_UTRLDBR) & 1) {
		uint64_t now = mach_absolute_time();
		if (now > deadline) {
			ufs_wr(REG_UTRLCLR, ~1u);
			printf("SWEET UFS: command 0x%02x timed out\n", cdb[0]);
			return ETIMEDOUT;
		}
		if (sleepable && now >= spin_until) {
			uint64_t wake = now + MIN(sleep_interval, deadline - now);
			/* Keep the mutex: slot 0 and the bounce buffer are still owned. */
			if (assert_wait_deadline_with_leeway((event_t)&su.wait, THREAD_UNINT,
			    TIMEOUT_URGENCY_SYS_CRITICAL, wake, 0) == THREAD_WAITING) {
				thread_block(THREAD_CONTINUE_NULL);
			}
		} else {
			delay(1);
		}
	}
	__builtin_arm_dsb(0xf);
	ufs_wr(REG_IS, ufs_rd(REG_IS));         /* acknowledge completion status */
	uf_kick();                              /* a fast slot's completion may have been acknowledged here too */

	dma_sync(DMA_UTRL, sizeof(*utrd));
	if (su.cache) {
		dma_sync(DMA_UCD + offsetof(struct ucd, resp), sizeof(ucd->resp));
	} else {
		dma_sync(DMA_UCD, sizeof(*ucd));
	}
	if (len && !(su.cache && write)) {
		dma_sync(DMA_BOUNCE, len);
	}

	uint32_t ocs = utrd->dw2 & 0xff;
	if (ocs || ucd->resp[0] != 0x21 || ucd->resp[6] || ucd->resp[7]) {
		printf("SWEET UFS: command 0x%02x failed: ocs 0x%x upiu 0x%x response 0x%x status 0x%x\n",
		    cdb[0], ocs, ucd->resp[0], ucd->resp[6], ucd->resp[7]);
		return EIO;
	}
	return 0;
}

/*
 * SWEET (2026-11-22): the UFS device's Health Descriptor (JESD220 IDN 0x09), read once at start with a QUERY
 * REQUEST UPIU in slot 0: pre-EOL information and the two life-time estimates (wear). Read only; nothing is
 * written to the device. sysctl kern.sweet_ufs_health shows it.
 */
static char sweet_ufs_health[128] = "not read";
SYSCTL_STRING(_kern, OID_AUTO, sweet_ufs_health, CTLFLAG_RD | CTLFLAG_LOCKED, sweet_ufs_health, 0,
    "UFS Health Descriptor: pre-EOL info, life time estimate A/B");

static void
ufs_query_health(void)
{
	struct utrd *utrd = (struct utrd *)(su.dma + DMA_UTRL);
	struct ucd *ucd = (struct ucd *)(su.dma + DMA_UCD);
	uint64_t ucd_pa = su.dma_pa + DMA_UCD;
	const uint16_t want = 0x2c;             /* the descriptor's size; the device returns what it has */

	bzero(utrd, sizeof(*utrd));
	bzero(ucd, sizeof(*ucd));
	ucd->cmd[0] = 0x16;                     /* QUERY REQUEST UPIU */
	ucd->cmd[3] = 0;
	ucd->cmd[5] = 0x01;                     /* standard read request */
	ucd->cmd[12] = 0x01;                    /* READ DESCRIPTOR */
	ucd->cmd[13] = 0x09;                    /* Health Descriptor */
	ucd->cmd[18] = (uint8_t)(want >> 8);
	ucd->cmd[19] = (uint8_t)want;
	utrd->dw0 = (1u << 28) | (1u << 24);    /* UFS storage, no data phase, interrupt */
	utrd->dw2 = 0x0f;
	utrd->ucdba = (uint32_t)ucd_pa;
	utrd->ucdbau = (uint32_t)(ucd_pa >> 32);
	utrd->resp = (512u / 4) << 16 | (512u / 4);
	dma_sync(DMA_UTRL, sizeof(*utrd));
	dma_sync(DMA_UCD, sizeof(*ucd));
	__builtin_arm_dsb(0xf);
	ufs_wr(REG_UTRLDBR, 1);
	uint64_t deadline;
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &deadline);
	deadline += mach_absolute_time();
	while (ufs_rd(REG_UTRLDBR) & 1) {
		if (mach_absolute_time() > deadline) {
			ufs_wr(REG_UTRLCLR, ~1u);
			snprintf(sweet_ufs_health, sizeof(sweet_ufs_health), "query timed out");
			printf("SWEET UFS: health query timed out\n");
			return;
		}
		delay(1);
	}
	__builtin_arm_dsb(0xf);
	ufs_wr(REG_IS, ufs_rd(REG_IS));
	dma_sync(DMA_UTRL, sizeof(*utrd));
	dma_sync(DMA_UCD, sizeof(*ucd));
	const uint8_t *r = ucd->resp, *d = ucd->resp + 32;
	uint32_t ocs = utrd->dw2 & 0xff, seg = ((uint32_t)r[10] << 8) | r[11];
	if (ocs || r[0] != 0x36 || r[6] != 0 || seg < 5 || d[1] != 0x09) {
		snprintf(sweet_ufs_health, sizeof(sweet_ufs_health), "query failed: ocs 0x%x upiu 0x%x response 0x%x len %u idn 0x%x",
		    ocs, r[0], r[6], seg, d[1]);
		printf("SWEET UFS: health %s\n", sweet_ufs_health);
		return;
	}
	snprintf(sweet_ufs_health, sizeof(sweet_ufs_health), "pre-EOL 0x%02x, life time A 0x%02x, B 0x%02x (descriptor %u bytes)",
	    d[2], d[3], d[4], d[0]);
	printf("SWEET UFS: health %s\n", sweet_ufs_health);
}

/*
 * relish137: the flash's replay protected memory (RPMB, its LUN 0xc4) for the programs in TrustZone, which keep the gatekeeper's passwords there
 * (ios/fp/rpmb.c through /dev/pmem). What goes through here is signed by TrustZone and checked by the flash itself; this only carries it: SECURITY
 * PROTOCOL OUT and IN with protocol 0xec, number 1, and the three descriptors that say how much fits. Nothing else can be sent this way.
 *   op 0: descriptor idn (0 device, 2 that LUN's, 7 geometry), 1: in, 2: out
 */
#define UFS_RPMB_LUN    0xc4u
int sweet_ufs_rpmb(int op, uint8_t idn, uint8_t *buf, uint32_t len);

static int
ufs_read_descriptor(uint8_t idn, uint8_t index, uint8_t *buf, uint32_t len)
{
	struct utrd *utrd = (struct utrd *)(su.dma + DMA_UTRL);
	struct ucd *ucd = (struct ucd *)(su.dma + DMA_UCD);
	const uint64_t ucd_pa = su.dma_pa + DMA_UCD;
	const uint16_t want = 0xff;
	bzero(utrd, sizeof(*utrd));
	bzero(ucd, sizeof(*ucd));
	ucd->cmd[0] = 0x16;                     /* as ufs_query_health */
	ucd->cmd[5] = 0x01;
	ucd->cmd[12] = 0x01;
	ucd->cmd[13] = idn;
	ucd->cmd[14] = index;
	ucd->cmd[19] = (uint8_t)want;
	utrd->dw0 = (1u << 28) | (1u << 24);
	utrd->dw2 = 0x0f;
	utrd->ucdba = (uint32_t)ucd_pa;
	utrd->ucdbau = (uint32_t)(ucd_pa >> 32);
	utrd->resp = (512u / 4) << 16 | (512u / 4);
	dma_sync(DMA_UTRL, sizeof(*utrd));
	dma_sync(DMA_UCD, sizeof(*ucd));
	__builtin_arm_dsb(0xf);
	ufs_wr(REG_UTRLDBR, 1);
	uint64_t deadline;
	clock_interval_to_deadline(1, NSEC_PER_SEC, &deadline);
	while (ufs_rd(REG_UTRLDBR) & 1) {
		if (mach_absolute_time() > deadline) {
			ufs_wr(REG_UTRLCLR, ~1u);
			return ETIMEDOUT;
		}
		delay(1);
	}
	__builtin_arm_dsb(0xf);
	ufs_wr(REG_IS, ufs_rd(REG_IS));
	uf_kick();
	dma_sync(DMA_UTRL, sizeof(*utrd));
	dma_sync(DMA_UCD, sizeof(*ucd));
	const uint8_t *r = ucd->resp, *d = ucd->resp + 32;
	const uint32_t seg = MIN((uint32_t)r[10] << 8 | r[11], sizeof(ucd->resp) - 32);
	if ((utrd->dw2 & 0xff) || r[0] != 0x36 || r[6] != 0 || seg < 2 || d[1] != idn) {
		return EIO;
	}
	memcpy(buf, d, MIN(seg, len));
	return 0;
}

int
sweet_ufs_rpmb(int op, uint8_t idn, uint8_t *buf, uint32_t len)
{
	static const uint8_t tur[6] = { 0x00 };
	static bool awake;                      /* it answered since the start: its first command gets a "was restarted" */
	int err = 0;
	if (!su.ready || (op == 0 ? len == 0 || len > 255 || (idn != 0 && idn != 2 && idn != 7) : len == 0 || len % 512 || len > 65536) || op < 0 || op > 2) {
		return EINVAL;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	if (op == 0) {
		err = ufs_read_descriptor(idn, idn == 2 ? UFS_RPMB_LUN : 0, buf, len);
	} else {
		const uint8_t cdb[12] = {
			op == 1 ? 0xa2 : 0xb5, 0xec, 0x00, 0x01, 0, 0,
			(uint8_t)(len >> 24), (uint8_t)(len >> 16), (uint8_t)(len >> 8), (uint8_t)len, 0, 0,
		};
		ufs_slot0_lun = UFS_RPMB_LUN;
		for (int i = 0; !awake && i < 3; i++) {
			awake = ufs_scsi(tur, sizeof(tur), 0, false) == 0;
		}
		if (op == 2) {
			memcpy((void *)(su.dma + DMA_BOUNCE), buf, len);
		}
		err = ufs_scsi(cdb, sizeof(cdb), len, op == 2);
		if (err) {
			awake = false;
		} else if (op == 1) {
			memcpy(buf, (void *)(su.dma + DMA_BOUNCE), len);
		}
		ufs_slot0_lun = su.lun;
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	return err;
}

/* READ(10) of count device blocks at lba into the bounce buffer. */
static int
ufs_read_blocks(uint64_t lba, uint32_t count)
{
	if (lba > UINT32_MAX || count > BOUNCE_SIZE / UFS_BLOCK) {
		return EINVAL;
	}
	uint8_t cdb[10] = {
		0x28, 0,
		(uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba,
		0, (uint8_t)(count >> 8), (uint8_t)count, 0
	};
	return ufs_scsi(cdb, sizeof(cdb), count * UFS_BLOCK, false);
}

/*
 * WRITE(10) of count device blocks from the bounce buffer to lba. The range
 * must lie inside the partition: this is the only place data goes out.
 */
static int
ufs_write_blocks(uint64_t lba, uint32_t count)
{
	bool in_log = su.log_base && lba >= su.log_base && count <= SWEET_TAIL_LOG_BLOCKS &&
	    lba - su.log_base <= SWEET_TAIL_LOG_BLOCKS - count;
	if (!su.writable || count == 0 || count > BOUNCE_SIZE / UFS_BLOCK || lba + count - 1 > UINT32_MAX ||
	    (!in_log && (!su.nblocks || lba < su.first_block || lba - su.first_block >= su.nblocks ||
	    count > su.nblocks - (lba - su.first_block)))) {
		printf("SWEET UFS: refusing write of %u blocks at 0x%llx\n", count, lba);
		return EPERM;
	}
	uint8_t cdb[10] = {
		0x2a, 0,
		(uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba,
		0, (uint8_t)(count >> 8), (uint8_t)count, 0
	};
	return ufs_scsi(cdb, sizeof(cdb), count * UFS_BLOCK, true);
}

static int
ufs_sync_cache(void)
{
	static const uint8_t cdb[10] = { 0x35 };       /* SYNCHRONIZE CACHE(10), whole LUN */
	return ufs_scsi(cdb, sizeof(cdb), 0, false);
}

static int
ufs_find_partition(const char *want)
{
	const uint8_t *b = (const uint8_t *)(su.dma + DMA_BOUNCE);
	int error = ufs_read_blocks(1, 1);
	if (error) {
		return error;
	}
	if (memcmp(b, "EFI PART", 8) != 0) {
		printf("SWEET UFS: LUN %u has no GPT\n", su.lun);
		return ENXIO;
	}
	uint64_t entry_lba, last_usable;
	uint32_t nent, esz;
	memcpy(&last_usable, b + 48, 8);
	memcpy(&entry_lba, b + 72, 8);
	memcpy(&nent, b + 80, 4);
	memcpy(&esz, b + 84, 4);
	if (esz != 128 || nent == 0 || nent * esz > BOUNCE_SIZE) {
		printf("SWEET UFS: unsupported GPT entries %u x %u\n", nent, esz);
		return ENXIO;
	}
	error = ufs_read_blocks(entry_lba, (nent * esz + UFS_BLOCK - 1) / UFS_BLOCK);
	if (error) {
		return error;
	}
	su.log_base = 0;
	if (last_usable > SWEET_TAIL_MENU_BLOCKS + SWEET_TAIL_LOG_BLOCKS + 34) {
		uint64_t lo = last_usable + 1 - SWEET_TAIL_MENU_BLOCKS - SWEET_TAIL_LOG_BLOCKS;
		uint64_t hi = lo + SWEET_TAIL_LOG_BLOCKS - 1;
		bool clash = false;
		for (uint32_t i = 0; i < nent && !clash; i++) {
			const uint8_t *e = b + i * esz;
			uint64_t f, l;
			static const uint8_t zero[16];
			if (memcmp(e, zero, 16) == 0) {
				continue;
			}
			memcpy(&f, e + 32, 8);
			memcpy(&l, e + 40, 8);
			clash = !(l < lo || f > hi);
		}
		if (!clash) {
			su.log_base = lo;
		}
	}
	for (uint32_t i = 0; i < nent; i++) {
		const uint8_t *e = b + i * esz;
		char name[37];
		unsigned c;
		for (c = 0; c < 36; c++) {
			uint16_t ch = (uint16_t)(e[56 + 2 * c] | e[57 + 2 * c] << 8);
			if (ch == 0 || ch > 0x7f) {
				break;
			}
			name[c] = (char)ch;
		}
		name[c] = 0;
		if (strcmp(name, want) != 0) {
			continue;
		}
		uint64_t first, last;
		memcpy(&first, e + 32, 8);
		memcpy(&last, e + 40, 8);
		if (last < first) {
			return ENXIO;
		}
		su.first_block = first;
		su.nblocks = last - first + 1;
		return 0;
	}
	printf("SWEET UFS: no GPT partition named \"%s\"\n", want);
	return ENOENT;
}

static int
ufs_take_over_host(void)
{
	uint32_t hce = ufs_rd(REG_HCE), hcs = ufs_rd(REG_HCS);
	if (!(hce & 1) || !(hcs & HCS_DP) || !(hcs & HCS_UTRLRDY)) {
		printf("SWEET UFS: host not ready (hce 0x%x hcs 0x%x)\n", hce, hcs);
		return ENXIO;
	}
	if (ufs_rd(REG_UTRLDBR)) {
		printf("SWEET UFS: requests outstanding from the bootloader\n");
		return EBUSY;
	}
	/* With RAM above 4 GiB (mkadt.py --highmem) the DMA memory can be there too. */
	if (((su.dma_pa + DMA_SIZE - 1) >> 32) && !(ufs_rd(REG_CAP) & CAP_64AS)) {
		printf("SWEET UFS: DMA memory at 0x%llx but the host has no 64-bit addressing\n",
		    su.dma_pa);
		return ENXIO;
	}
	ufs_wr(REG_IE, 0);                      /* polled operation */
	ufs_wr(REG_IS, ufs_rd(REG_IS));
	ufs_wr(REG_UTRLRSR, 0);
	uint64_t list = su.dma_pa + DMA_UTRL;
	ufs_wr(REG_UTRLBA, (uint32_t)list);
	ufs_wr(REG_UTRLBAU, (uint32_t)(list >> 32));
	ufs_wr(REG_UTRLRSR, 1);
	/* Never ring a doorbell unless the host uses our list. */
	if (ufs_rd(REG_UTRLBA) != (uint32_t)list || ufs_rd(REG_UTRLBAU) != (uint32_t)(list >> 32) ||
	    !(ufs_rd(REG_UTRLRSR) & 1)) {
		printf("SWEET UFS: host did not take our request list\n");
		return EIO;
	}
	return 0;
}

static int
sweet_ufs_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p)
{
	if (!su.ready) {
		return ENXIO;
	}
	return ((flags & FWRITE) && !su.writable) ? EROFS : 0;
}

static int
sweet_ufs_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static void
sweet_ufs_strategy(buf_t bp)
{
	int error = 0;
	caddr_t vaddr = NULL;
	uint64_t off = (uint64_t)buf_blkno(bp) * su.secsize;
	uint32_t count = buf_count(bp);
	uint64_t part_bytes = su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK;

	bool rd = buf_flags(bp) & B_READ;

	buf_setresid(bp, count);
	if (!rd && !su.writable) {
		error = EROFS;
		goto done;
	}
	if (off > part_bytes || count > part_bytes - off) {
		error = EINVAL;
		goto done;
	}
	if (count == 0) {
		goto done;
	}
	/*
	 * 2026-11-20: raw I/O (physio from /dev/rdisk*, e.g. macOS's boot-time fsck_hfs) hands us a B_PHYS buffer whose
	 * data pointer is the caller's USER address; buf_map returns that address as is, and a plain memcpy to it is a
	 * kernel access to a user page: PAN permission fault (macOS 27 panic "Kernel data abort" in memmove from
	 * sweet_ufs_strategy, task fsck_hfs). physio runs the strategy in the caller's thread with the pages wired, so
	 * copyout/copyin to the user address are right there. iOS never did raw reads, so it never got here.
	 * 2026-11-23: but uncached file I/O (F_NOCACHE: every copyfile(), so cp on macOS, NSFileManager copies, the
	 * wallpaper snapshots on iOS) also comes as B_PHYS: cluster_io's direct-I/O buffers carry the caller's pages as
	 * a UPL, and their data pointer is only the offset in it, not a user address. copyin from it gave EFAULT ("cp:
	 * fcopyfile failed: Bad address", "AllLevelsExceptFloating.atx couldn't be copied"). Only a B_PHYS buffer
	 * without a UPL is physio's user address; one with a UPL is mapped by buf_map like any other.
	 */
	bool user = (buf_flags(bp) & B_PHYS) != 0 && buf_upl(bp) == NULL;
	user_addr_t uaddr = user ? (user_addr_t)buf_dataptr(bp) : 0;
	if (!user && buf_map(bp, &vaddr)) {
		error = EIO;
		goto done;
	}

	lck_mtx_lock(&sweet_ufs_lock);
	for (uint32_t done = 0; done < count;) {
		uint64_t pos = off + done;
		uint64_t lba = pos / UFS_BLOCK;
		uint32_t skip = (uint32_t)(pos % UFS_BLOCK);
		uint64_t physical_lba = su.first_block + lba;
		uint64_t extent_blocks = UINT64_MAX;
		if (su.rootfile) {
			error = sweet_ufs_rootfile_lba(lba, &physical_lba, &extent_blocks);
			if (error) {
				break;
			}
		}
		uint64_t extent_bytes = extent_blocks > UINT64_MAX / UFS_BLOCK ? UINT64_MAX : extent_blocks * UFS_BLOCK;
		uint64_t extent_room = extent_bytes > skip ? extent_bytes - skip : 0;
		uint32_t want = (uint32_t)MIN((uint64_t)MIN(count - done, BOUNCE_SIZE - skip), extent_room);
		if (want == 0) {
			error = EINVAL;
			break;
		}
		uint32_t blocks = (skip + want + UFS_BLOCK - 1) / UFS_BLOCK;
		void *bounce = (void *)(su.dma + DMA_BOUNCE);
		if (rd) {
			error = ufs_read_blocks(physical_lba, blocks);
			if (!error) {
				if (user) {
					error = copyout((const char *)bounce + skip, uaddr + done, want);
				} else {
					memcpy(vaddr + done, (const char *)bounce + skip, want);
				}
			}
		} else {
			/* Partial device blocks at either end: read, merge, write back. */
			if (skip || (want % UFS_BLOCK)) {
				error = ufs_read_blocks(physical_lba, blocks);
			}
			if (!error) {
				if (user) {
					error = copyin(uaddr + done, (char *)bounce + skip, want);
				} else {
					memcpy((char *)bounce + skip, vaddr + done, want);
				}
			}
			if (!error) {
				error = ufs_write_blocks(physical_lba, blocks);
			}
		}
		if (error) {
			break;
		}
		done += want;
		buf_setresid(bp, count - done);
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	if (!user) {
		buf_unmap(bp);
	}

done:
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
sweet_ufs_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int flag,
    __unused struct proc *p, int is_char)
{
	uint32_t *f = (uint32_t *)data;
	uint64_t *o = (uint64_t *)data;

	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*f = su.secsize;
		return 0;
	case DKIOCSETBLOCKSIZE:
		if (is_char) {
			return ENODEV;
		}
		if (*f < DEV_BSIZE || *f > UFS_BLOCK || (*f & (*f - 1))) {
			return EINVAL;
		}
		su.secsize = *f;
		return 0;
	case DKIOCGETPHYSICALBLOCKSIZE:
		*f = UFS_BLOCK;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*o = (su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK) / su.secsize;
		return 0;
	case DKIOCISWRITABLE:
		*f = su.writable;
		return 0;
	case DKIOCSYNCHRONIZE:
	case DKIOCSYNCHRONIZECACHE: {
		if (!su.writable) {
			return 0;
		}
		lck_mtx_lock(&sweet_ufs_lock);
		int error = ufs_sync_cache();
		lck_mtx_unlock(&sweet_ufs_lock);
		return error;
	}
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*o = BOUNCE_SIZE / su.secsize;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*o = su.writable ? BOUNCE_SIZE / su.secsize : 0;
		return 0;
	case DKIOCGETMAXSEGMENTCOUNTREAD:
	case DKIOCGETMAXSEGMENTCOUNTWRITE:
		*o = 1;
		return 0;
	default:
		return ENOTTY;
	}
}

static int
sweet_ufs_bioctl(dev_t dev, u_long cmd, caddr_t data, int flag, struct proc *p)
{
	return sweet_ufs_ioctl(dev, cmd, data, flag, p, 0);
}

static int
sweet_ufs_cioctl(dev_t dev, u_long cmd, caddr_t data, int flag, struct proc *p)
{
	return sweet_ufs_ioctl(dev, cmd, data, flag, p, 1);
}

static int
sweet_ufs_psize(__unused dev_t dev)
{
	uint64_t bytes = su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK;
	return su.ready ? (int)MIN(bytes / su.secsize, INT_MAX) : -1;
}

static int
sweet_ufs_read(dev_t dev, struct uio *uio, __unused int ioflag)
{
	return physio(sweet_ufs_strategy, NULL, dev, B_READ, minphys, uio, (int)su.secsize);
}

static int
sweet_ufs_write(dev_t dev, struct uio *uio, __unused int ioflag)
{
	if (!su.writable) {
		return EROFS;
	}
	return physio(sweet_ufs_strategy, NULL, dev, B_WRITE, minphys, uio, (int)su.secsize);
}

static const struct bdevsw sweet_ufs_bdevsw = {
	.d_open     = sweet_ufs_open,
	.d_close    = sweet_ufs_close,
	.d_strategy = sweet_ufs_strategy,
	.d_ioctl    = sweet_ufs_bioctl,
	.d_dump     = eno_dump,
	.d_psize    = sweet_ufs_psize,
	.d_type     = D_DISK,
};

static const struct cdevsw sweet_ufs_cdevsw = {
	.d_open       = sweet_ufs_open,
	.d_close      = sweet_ufs_close,
	.d_read       = sweet_ufs_read,
	.d_write      = sweet_ufs_write,
	.d_ioctl      = sweet_ufs_cioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

/*
 * 2026-12-21 (relish): the root's fast path. The APFS root's I/O (iokit/Kernel/arm/SweetAPFSTest.cpp) went through
 * sweet_ufs_root_io: one command at a time in slot 0, every byte copied through the 1 MiB bounce buffer (and once
 * more through an IOMallocData chunk), the whole descriptor flushed, and the caller spinning on the doorbell: a
 * 308 MB file read at 286 MB/s with a core busy for 70% of it (UFS 3.0: ~1.5 GB/s). Here a request's pages are
 * the DMA target themselves (a PRDT built from the caller's physical segments), up to 15 commands are in flight at
 * once (the even slots 2..30: a slot's 32-byte UTRD then has its 64-byte cache line to itself, as the host is not
 * cache coherent), the caller does not wait (its completion runs on the "sweet_ufs" thread), and that thread
 * sleeps on the host's interrupt (SPI 265, INTID 297; UTRCE only). Slot 0 stays the old polled path for the log,
 * the partition helpers, the health query and anything the fast path does not take (unaligned or user buffers).
 * kern.sweet_ufs_fast: bit 0 reads, bit 1 writes (default 1: reads only for the first test; 3 turns writes on at
 * run time). kern.sweet_ufs_stats: counters and the UniPro link (gear, lanes, mode) read once at start.
 */
#define REG_VER         0x08
#define REG_UICCMD      0x90
#define REG_UCMDARG1    0x94
#define REG_UCMDARG2    0x98
#define REG_UCMDARG3    0x9c
#define HCS_UCRDY       (1u << 3)
#define IS_UTRCS        (1u << 0)
#define IS_UCCS         (1u << 10)
#define IE_UTRCE        (1u << 0)

#define UF_SLOTS        32u
#define UF_PRDT_MAX     128u
#define UF_UCD_BYTES    4096u                   /* cmd 512 + resp 512 + 128 PRDT entries x 16 */
#define UF_PIECE_MAX    (1u << 20)
#define UF_TIMEOUT_NS   (5ull * NSEC_PER_SEC)
#define SWEET_UFS_INTID 297u                    /* ufshc@1d84000: interrupts = <0 0x109 ...>, SPI 265 */

struct sweet_ufs_seg {
	uint64_t pa;
	uint32_t len;
	uint32_t pad;
};

struct uf_req {
	struct uf_req *next;                    /* 2026-12-21b: the callback thread's queue */
	int error;
	uint32_t pending;                       /* commands in flight + 1 while submitting (uf_lock) */
	void (*done)(void *ctx, int error);
	void *ctx;
};

struct uf_ucd {
	uint8_t cmd[512];
	uint8_t resp[512];
	struct {
		uint32_t addr_lo, addr_hi, rsvd, dbc;
	} prdt[UF_PRDT_MAX];
};

static struct {
	bool on, irq, cap64;
	vm_offset_t ucd;                        /* slot s's descriptor at (s / 2) * UF_UCD_BYTES */
	uint64_t ucd_pa;
	uint32_t usable, claimed, busy;
	struct {
		struct uf_req *req;
		uint64_t start, deadline;
		uint32_t bytes;
		bool write;
	} slot[UF_SLOTS];
	thread_t thread, cb_thread;
	int event, slot_event, cb_event, idle_event;
	uint32_t waiters;
	bool paused;                            /* a link change: no new commands */
	uint32_t lanes;                         /* active lanes (the lower of tx/rx) at the last readout */
	struct uf_req *cbq_head, *cbq_tail;     /* finished requests waiting for their completion to run */
	uint64_t why[16];                       /* not taken, by reason (UF_WHY_*) */
	uint64_t reads, writes, rbytes, wbytes, cmds, cmd_abs, irqs, errors, timeouts, notsup, inflight_max, slot_waits;
	char link[192];
} uf;
static LCK_MTX_DECLARE(uf_lock, &sweet_ufs_grp);
/* 2026-12-21b: writes on by default (reads and writes were tested live on relish23) */
static int sweet_ufs_fast = 3;
SYSCTL_INT(_kern, OID_AUTO, sweet_ufs_fast, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_ufs_fast, 0,
    "UFS root fast path (2026-12-21): bit 0 reads, bit 1 writes; 0 = the old polled bounce path");
/* why a request went to the polled path (kern.sweet_ufs_stats); 8.. are counted by SweetAPFSTest.cpp */
enum {
	UF_WHY_OFF, UF_WHY_THREAD, UF_WHY_REQ, UF_WHY_SEG_ALIGN, UF_WHY_SEG_4G, UF_WHY_SHORT, UF_WHY_MAP, UF_WHY_MEM,
	UF_WHY_PREPARE, UF_WHY_BIG, UF_WHY_FRAG, UF_WHY_NOPHYS, UF_WHY_BOUNCED, UF_WHY_BOUNCE_FAIL, UF_WHY_N
};
static const char *const uf_why_names[UF_WHY_N] = {
	"off", "own thread", "request alignment", "segment alignment", "above 4 GB", "short", "outside the root",
	"memory", "prepare", "over 64 MB", "over 512 segments", "no physical segment", "bounced (taken)", "bounce failed"
};
void sweet_ufs_fast_note(unsigned why);
void
sweet_ufs_fast_note(unsigned why)
{
	if (why < UF_WHY_N) {
		uf.why[why]++;
	}
}

extern kern_return_t kernel_thread_start_priority(thread_continue_t, void *, integer_t, thread_t *);
extern void thread_set_thread_name(thread_t th, const char *name);
extern thread_t current_thread(void);
extern int sweet_spi_register(uint32_t intid, void (*fn)(void *arg, uint32_t intid), void *arg);
extern int sweet_gic_enable_spi(uint32_t intid);
extern int sweet_spi_mask(uint32_t intid, int masked);

static inline struct utrd *
uf_utrd(unsigned s)
{
	return (struct utrd *)(su.dma + DMA_UTRL + 32u * s);
}

static inline struct uf_ucd *
uf_ucd(unsigned s)
{
	return (struct uf_ucd *)(uf.ucd + (s / 2u) * UF_UCD_BYTES);
}

static inline uint64_t
uf_ucd_pa(unsigned s)
{
	return uf.ucd_pa + (s / 2u) * UF_UCD_BYTES;
}

/* The root's logical 4 KiB block to the device block, from the bounds saved at start (su.first_block is swapped
 * temporarily by the partition helpers under sweet_ufs_lock; the fast path does not take that lock). */
static int
uf_lba(uint64_t lba, uint64_t *physical, uint64_t *available)
{
	if (!su.rootfile) {
		if (lba >= su.root_n) {
			return EINVAL;
		}
		*physical = su.root_first + lba;
		*available = su.root_n - lba;
		return 0;
	}
	for (uint32_t i = 0; i < su.rootfile_extent_count; i++) {
		const struct sweet_rootfile_extent *e = &su.rootfile_extents[i];
		if (lba >= e->logical_block && lba - e->logical_block < e->block_count) {
			uint64_t delta = lba - e->logical_block;
			*physical = su.root_first + e->physical_block + delta;
			*available = e->block_count - delta;
			return 0;
		}
	}
	return EINVAL;
}

static void
uf_irq(__unused void *arg, __unused uint32_t intid)
{
	uint32_t is = ufs_rd(REG_IS);
	if (is) {
		ufs_wr(REG_IS, is);
	}
	uf.irqs++;
	thread_wakeup((event_t)&uf.event);
}

static int
uf_get_slot(void)
{
	lck_mtx_lock(&uf_lock);
	for (;;) {
		uint32_t free = uf.paused ? 0 : uf.usable & ~uf.claimed;
		if (free) {
			int s = __builtin_ctz(free);
			uf.claimed |= 1u << s;
			lck_mtx_unlock(&uf_lock);
			return s;
		}
		uf.waiters++;
		uf.slot_waits++;
		assert_wait((event_t)&uf.slot_event, THREAD_UNINT);
		lck_mtx_unlock(&uf_lock);
		thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&uf_lock);
		uf.waiters--;
	}
}

static void
uf_put_slot_locked(int s)
{
	uf.claimed &= ~(1u << s);
	if (uf.waiters) {
		thread_wakeup((event_t)&uf.slot_event);
	}
	if (!uf.claimed) {
		thread_wakeup((event_t)&uf.idle_event);
	}
}

/*
 * 2026-12-21b: completions run on their own thread ("sweet_ufs_cb"), not on the thread that frees the slots: APFS's
 * completions start the next I/O right there (read-ahead), which the slot thread could only take on the polled path
 * (it must never wait for a slot it frees itself): relish23 sent 40% of all requests that way ("not taken 46080").
 * The callback thread may wait for a slot; the slot thread never runs a completion.
 */
static void
uf_finish(struct uf_req *req)
{
	lck_mtx_lock(&uf_lock);
	req->next = NULL;
	if (uf.cbq_tail) {
		uf.cbq_tail->next = req;
	} else {
		uf.cbq_head = req;
	}
	uf.cbq_tail = req;
	thread_wakeup((event_t)&uf.cb_event);
	lck_mtx_unlock(&uf_lock);
}

static void
uf_cb_thread(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		lck_mtx_lock(&uf_lock);
		struct uf_req *list = uf.cbq_head;
		uf.cbq_head = uf.cbq_tail = NULL;
		if (!list) {
			assert_wait((event_t)&uf.cb_event, THREAD_UNINT);
			lck_mtx_unlock(&uf_lock);
			thread_block(THREAD_CONTINUE_NULL);
			continue;
		}
		lck_mtx_unlock(&uf_lock);
		while (list) {
			struct uf_req *next = list->next;
			list->done(list->ctx, list->error);
			kfree_data(list, sizeof(*list));
			list = next;
		}
	}
}

static void
uf_thread(__unused void *arg, __unused wait_result_t wr)
{
	for (;;) {
		struct {
			int s;
			struct uf_req *req;
			bool timedout;
		} fin[UF_SLOTS];
		unsigned nfin = 0;

		lck_mtx_lock(&uf_lock);
		uint32_t db = ufs_rd(REG_UTRLDBR);
		uint32_t done = uf.busy & ~db;
		uint64_t now = mach_absolute_time();
		uint32_t late = 0;
		for (uint32_t b = uf.busy & db; b; b &= b - 1) {
			int s = __builtin_ctz(b);
			if (now > uf.slot[s].deadline) {
				late |= 1u << s;
			}
		}
		if (late) {
			ufs_wr(REG_UTRLCLR, ~late);
			uf.timeouts += __builtin_popcount(late);
			done |= late;
		}
		for (uint32_t b = done; b; b &= b - 1) {
			int s = __builtin_ctz(b);
			fin[nfin].s = s;
			fin[nfin].req = uf.slot[s].req;
			fin[nfin].timedout = (late >> s) & 1;
			nfin++;
		}
		uf.busy &= ~done;
		if (!nfin) {
			/* The interrupt wakes us; 2 ms (0.2 ms without it) covers a completion acknowledged by the polled path. */
			if (uf.busy) {
				assert_wait_timeout((event_t)&uf.event, THREAD_UNINT, uf.irq ? 2000u : 200u, (uint32_t)NSEC_PER_USEC);
			} else {
				assert_wait((event_t)&uf.event, THREAD_UNINT);
			}
			lck_mtx_unlock(&uf_lock);
			thread_block(THREAD_CONTINUE_NULL);
			continue;
		}
		lck_mtx_unlock(&uf_lock);

		int err[UF_SLOTS];
		for (unsigned i = 0; i < nfin; i++) {
			int s = fin[i].s;
			struct utrd *t = uf_utrd(s);
			struct uf_ucd *u = uf_ucd(s);
			flush_dcache64((addr64_t)(su.dma_pa + DMA_UTRL + 32u * s), 32, TRUE);
			flush_dcache64((addr64_t)(uf_ucd_pa(s) + offsetof(struct uf_ucd, resp)), sizeof(u->resp), TRUE);
			uint32_t ocs = t->dw2 & 0xff;
			err[i] = 0;
			if (fin[i].timedout) {
				err[i] = ETIMEDOUT;
				printf("SWEET UFS: fast slot %d timed out (%s %u bytes)\n", s, uf.slot[s].write ? "write" : "read",
				    uf.slot[s].bytes);
			} else if (ocs || u->resp[0] != 0x21 || u->resp[6] || u->resp[7]) {
				err[i] = EIO;
				printf("SWEET UFS: fast slot %d failed: ocs 0x%x upiu 0x%x response 0x%x status 0x%x\n", s, ocs,
				    u->resp[0], u->resp[6], u->resp[7]);
			}
			if (!uf.slot[s].write) {
				/* drop any line the CPU fetched while the device wrote the pages */
				unsigned n = t->prdt & 0xffff;
				for (unsigned k = 0; k < n && k < UF_PRDT_MAX; k++) {
					uint64_t pa = ((uint64_t)u->prdt[k].addr_hi << 32) | u->prdt[k].addr_lo;
					flush_dcache64((addr64_t)pa, u->prdt[k].dbc + 1, TRUE);
				}
			}
			uf.cmd_abs += mach_absolute_time() - uf.slot[s].start;
			uf.cmds++;
		}

		struct uf_req *finished[UF_SLOTS];
		unsigned nf = 0;
		lck_mtx_lock(&uf_lock);
		for (unsigned i = 0; i < nfin; i++) {
			int s = fin[i].s;
			struct uf_req *req = fin[i].req;
			uf.slot[s].req = NULL;
			uf_put_slot_locked(s);
			if (err[i]) {
				uf.errors++;
				if (!req->error) {
					req->error = err[i];
				}
			}
			if (--req->pending == 0) {
				finished[nf++] = req;
			}
		}
		lck_mtx_unlock(&uf_lock);
		for (unsigned i = 0; i < nf; i++) {
			uf_finish(finished[i]);
		}
	}
}

/* One UIC command (0x01 DME_GET, 0x02 DME_SET, 0x03 DME_PEER_GET), polled. Only with the UFS interrupt masked or before
 * it is on (its handler acknowledges every status bit). */
static int
uf_uic(uint32_t cmd, uint16_t attr, uint32_t set, uint32_t *value)
{
	for (int i = 0; !(ufs_rd(REG_HCS) & HCS_UCRDY); i++) {
		if (i > 1000) {
			return ETIMEDOUT;
		}
		delay(10);
	}
	ufs_wr(REG_IS, IS_UCCS);
	ufs_wr(REG_UCMDARG1, (uint32_t)attr << 16);
	ufs_wr(REG_UCMDARG2, 0);
	ufs_wr(REG_UCMDARG3, set);
	ufs_wr(REG_UICCMD, cmd);
	for (int i = 0; !(ufs_rd(REG_IS) & IS_UCCS); i++) {
		if (i > 10000) {
			return ETIMEDOUT;
		}
		delay(10);
	}
	ufs_wr(REG_IS, IS_UCCS);
	if (ufs_rd(REG_UCMDARG2) & 0xff) {
		return EIO;
	}
	if (value) {
		*value = ufs_rd(REG_UCMDARG3);
	}
	return 0;
}

#define PA_ACTIVETXDATALANES    0x1560
#define PA_CONNECTEDTXDATALANES 0x1561
#define PA_TXGEAR               0x1568
#define PA_HSSERIES             0x156a
#define PA_PWRMODE              0x1571
#define PA_ACTIVERXDATALANES    0x1580
#define PA_CONNECTEDRXDATALANES 0x1581
#define PA_RXGEAR               0x1583
#define PA_MAXRXHSGEAR          0x1587
#define IS_UPMS                 (1u << 4)

static void
uf_read_link(void)
{
	static const uint16_t attrs[9] = { PA_ACTIVETXDATALANES, PA_ACTIVERXDATALANES, PA_TXGEAR, PA_RXGEAR, PA_PWRMODE,
		                           PA_HSSERIES, PA_MAXRXHSGEAR, PA_CONNECTEDTXDATALANES, PA_CONNECTEDRXDATALANES };
	uint32_t v[9], peer_gear = 0, peer_tx = 0, peer_rx = 0;
	for (int i = 0; i < 9; i++) {
		if (uf_uic(0x01, attrs[i], 0, &v[i])) {
			snprintf(uf.link, sizeof(uf.link), "link: DME_GET 0x%04x failed", attrs[i]);
			printf("SWEET UFS: %s\n", uf.link);
			return;
		}
	}
	bool peer = uf_uic(0x03, PA_MAXRXHSGEAR, 0, &peer_gear) == 0 &&
	    uf_uic(0x03, PA_CONNECTEDTXDATALANES, 0, &peer_tx) == 0 && uf_uic(0x03, PA_CONNECTEDRXDATALANES, 0, &peer_rx) == 0;
	uf.lanes = MIN(v[0], v[1]);
	static const char *const modes[8] = { "?", "fast", "slow", "?", "fast-auto", "slow-auto", "?", "hibern8" };
	snprintf(uf.link, sizeof(uf.link), "link: lanes tx %u rx %u (connected %u/%u), gear tx %u rx %u, mode tx %s rx %s, "
	    "%s series, host max rx gear %u; device:%s max rx gear %u, connected lanes %u/%u; host 0x%08x",
	    v[0], v[1], v[7], v[8], v[2], v[3], modes[v[4] & 7], modes[(v[4] >> 4) & 7],
	    v[5] == 2 ? "B" : v[5] == 1 ? "A" : "?", v[6], peer ? "" : " (peer read failed)", peer_gear, peer_tx, peer_rx,
	    ufs_rd(REG_VER));
	printf("SWEET UFS: %s\n", uf.link);
}

/*
 * 2026-12-21b: the link to both lanes. ABL leaves it on one lane (relish23: "lanes tx 1 rx 1", HS-G3 rate B) although
 * the phone wires two. A power mode change (UniPro PACP with the device) to PA_ACTIVE{TX,RX}DATALANES = 2, same gear,
 * series and fast mode: no commands in flight (the fast path paused, the polled path held by sweet_ufs_lock), the UFS
 * interrupt masked (its handler would acknowledge the status bits polled here), then PA_PWRMODE written and the
 * power mode status (IS.UPMS, HCS.UPMCRS: 1 = done) polled. Run by hand: sysctl kern.sweet_ufs_link=2. A failed change
 * can leave the link down: the root is gone and the phone reboots (nothing is written while it runs).
 */
static char uf_link_msg[160] = "not tried";

static int
uf_link_lanes(uint32_t lanes)
{
	int err = 0;
	uint32_t ctx = 0, crx = 0, mode = 0;
	lck_mtx_lock(&sweet_ufs_lock);
	lck_mtx_lock(&uf_lock);
	uf.paused = true;
	uint64_t deadline;
	clock_interval_to_deadline(2000, (uint32_t)NSEC_PER_MSEC, &deadline);
	while (uf.claimed && mach_absolute_time() < deadline) {
		assert_wait_deadline((event_t)&uf.idle_event, THREAD_UNINT, deadline);
		lck_mtx_unlock(&uf_lock);
		thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&uf_lock);
	}
	bool idle = uf.claimed == 0 && ufs_rd(REG_UTRLDBR) == 0;
	lck_mtx_unlock(&uf_lock);
	if (!idle) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "not idle (claimed 0x%x doorbell 0x%x): not changed", uf.claimed,
		    ufs_rd(REG_UTRLDBR));
		err = EBUSY;
		goto out;
	}
	if (uf.irq) {
		sweet_spi_mask(SWEET_UFS_INTID, 1);
	}
	if ((err = uf_uic(0x01, PA_CONNECTEDTXDATALANES, 0, &ctx)) || (err = uf_uic(0x01, PA_CONNECTEDRXDATALANES, 0, &crx))) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "connected lanes unreadable (%d): not changed", err);
		goto unmask;
	}
	if (ctx < lanes || crx < lanes) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "only %u/%u lanes connected: not changed", ctx, crx);
		err = ENODEV;
		goto unmask;
	}
	if ((err = uf_uic(0x01, PA_PWRMODE, 0, &mode))) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "PA_PWRMODE unreadable (%d): not changed", err);
		goto unmask;
	}
	if ((err = uf_uic(0x02, PA_ACTIVETXDATALANES, lanes, NULL)) || (err = uf_uic(0x02, PA_ACTIVERXDATALANES, lanes, NULL))) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "DME_SET lanes failed (%d): not changed", err);
		goto unmask;
	}
	ufs_wr(REG_IS, IS_UPMS);
	/* the same power mode as now (fast / fast, from PA_PWRMODE): writing it starts the change */
	if ((err = uf_uic(0x02, PA_PWRMODE, (mode & 0x77) ? (mode & 0x77) : 0x11, NULL))) {
		snprintf(uf_link_msg, sizeof(uf_link_msg), "DME_SET PA_PWRMODE failed (%d)", err);
		goto unmask;
	}
	{
		int i;
		for (i = 0; !(ufs_rd(REG_IS) & IS_UPMS) && i < 100000; i++) {
			delay(10);
		}
		uint32_t st = (ufs_rd(REG_HCS) >> 8) & 7;
		ufs_wr(REG_IS, IS_UPMS);
		if (i >= 100000) {
			snprintf(uf_link_msg, sizeof(uf_link_msg), "power mode change: no status after 1 s (UPMCRS %u)", st);
			err = ETIMEDOUT;
		} else if (st != 1) {
			snprintf(uf_link_msg, sizeof(uf_link_msg), "power mode change failed: UPMCRS %u", st);
			err = EIO;
		} else {
			snprintf(uf_link_msg, sizeof(uf_link_msg), "power mode change to %u lanes done in %d us", lanes, i * 10);
		}
	}
	uf_read_link();
unmask:
	ufs_wr(REG_IS, ufs_rd(REG_IS) & ~IS_UTRCS);
	if (uf.irq) {
		sweet_spi_mask(SWEET_UFS_INTID, 0);
	}
out:
	lck_mtx_lock(&uf_lock);
	uf.paused = false;
	thread_wakeup((event_t)&uf.slot_event);
	lck_mtx_unlock(&uf_lock);
	lck_mtx_unlock(&sweet_ufs_lock);
	printf("SWEET UFS: link: %s\n", uf_link_msg);
	return err;
}

/* read only: the link (read at start and after a change) and the last change's result */
static int
sysctl_sweet_ufs_link SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[400];
	snprintf(s, sizeof(s), "%s; last change: %s\n", uf.link[0] ? uf.link : "link not read", uf_link_msg);
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_ufs_link, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_ufs_link, "A", "UFS link and the last lane change (2026-12-21)");

/*
 * 2026-12-21c: the lane switch as a number (relish24's string sysctl refused the "2" before trying: "Invalid
 * argument"). Reads the active lanes (both directions, from the last readout); write 2 to change to two lanes.
 */
static bool uf_h8_on(void);
static int
sysctl_sweet_ufs_lanes SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = (int)uf.lanes, changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);
	if (error || !changed) {
		return error;
	}
	if (!uf.on || value != 2 || uf_h8_on()) {
		return EINVAL;
	}
	return uf_link_lanes(2) ? EIO : 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_ufs_lanes, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_ufs_lanes, "I", "UFS active lanes; write 2 to change the link to two lanes (2026-12-21)");

/*
 * 2026-12-27: the link hibernates by itself (HIBERN8) after MS without a request, and wakes for the next one (UFSHCI Auto-Hibernate
 * Idle Timer, as OnePlus's driver sets it: with nothing in flight). kern.sweet_ufs_h8: ms, 0 never (default until proven).
 * uf_uic needs the link awake: no lane change while this is on.
 */
#define REG_AHIT                0x18
#define CAP_AUTOH8              (1u << 23)
static int uf_h8_ms;

static bool
uf_h8_on(void)
{
	return uf_h8_ms != 0;
}

static int
uf_h8_set(int ms)
{
	int err = 0;
	uint64_t deadline;
	if (!(ufs_rd(REG_CAP) & CAP_AUTOH8)) {
		return ENOTSUP;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	lck_mtx_lock(&uf_lock);
	uf.paused = true;
	clock_interval_to_deadline(2000, (uint32_t)NSEC_PER_MSEC, &deadline);
	while (uf.claimed && mach_absolute_time() < deadline) {
		assert_wait_deadline((event_t)&uf.idle_event, THREAD_UNINT, deadline);
		lck_mtx_unlock(&uf_lock);
		thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&uf_lock);
	}
	if (uf.claimed || ufs_rd(REG_UTRLDBR)) {
		err = EBUSY;
	} else {
		ufs_wr(REG_AHIT, ms ? (3u << 10) | (uint32_t)ms : 0);  /* scale 3: 1 ms */
		uf_h8_ms = ms;
	}
	uf.paused = false;
	thread_wakeup((event_t)&uf.slot_event);
	lck_mtx_unlock(&uf_lock);
	lck_mtx_unlock(&sweet_ufs_lock);
	printf("SWEET UFS: link hibernates after %d ms: %d (AHIT %#x)\n", ms, err, ufs_rd(REG_AHIT));
	return err;
}

static int
sysctl_sweet_ufs_h8 SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
	int ms = uf_h8_ms;
	const int error = sysctl_handle_int(oidp, &ms, 0, req);
	if (error || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	return ms < 0 || ms > 1000 || !uf.on ? EINVAL : uf_h8_set(ms);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_ufs_h8, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_ufs_h8, "I", "UFS: the link hibernates after this many ms without a request (0: never)");

static void
uf_start(void)
{
	uint32_t cap = ufs_rd(REG_CAP);
	uint32_t nutrs = (cap & 0x1f) + 1;
	uf.cap64 = (cap & CAP_64AS) != 0;
	for (uint32_t s = 2; s < nutrs && s < UF_SLOTS; s += 2) {
		uf.usable |= 1u << s;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	uf_read_link();
	lck_mtx_unlock(&sweet_ufs_lock);
	if (!uf.usable) {
		printf("SWEET UFS: fast path off: the host has %u request slots\n", nutrs);
		return;
	}
	if (kmem_alloc_contig(kernel_map, &uf.ucd, (UF_SLOTS / 2) * UF_UCD_BYTES, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("SWEET UFS: fast path off: no contiguous memory\n");
		return;
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)uf.ucd);
	if (!pn) {
		return;
	}
	uf.ucd_pa = ptoa_64(pn);
	if (((uf.ucd_pa + (UF_SLOTS / 2) * UF_UCD_BYTES - 1) >> 32) && !uf.cap64) {
		printf("SWEET UFS: fast path off: descriptors at 0x%llx, no 64-bit addressing\n", uf.ucd_pa);
		return;
	}
	if (kernel_thread_start_priority(uf_thread, NULL, 95, &uf.thread) != KERN_SUCCESS) {
		printf("SWEET UFS: fast path off: no thread\n");
		return;
	}
	thread_set_thread_name(uf.thread, "sweet_ufs");
	if (kernel_thread_start_priority(uf_cb_thread, NULL, 93, &uf.cb_thread) != KERN_SUCCESS) {
		printf("SWEET UFS: fast path off: no completion thread\n");
		return;
	}
	thread_set_thread_name(uf.cb_thread, "sweet_ufs_cb");
	if (sweet_spi_register(SWEET_UFS_INTID, uf_irq, NULL) == 0 && sweet_gic_enable_spi(SWEET_UFS_INTID) == 0) {
		ufs_wr(REG_IS, ufs_rd(REG_IS));
		ufs_wr(REG_IE, IE_UTRCE);
		uf.irq = true;
	}
	uf.on = true;
	/* 2026-12-21c: two lanes at start (relish25, by hand: 90 us, 438 -> 725 MB/s); kern.sweet_ufs_link shows the result */
	if (uf.lanes == 1) {
		uint32_t ctx = 0, crx = 0;
		lck_mtx_lock(&sweet_ufs_lock);
		bool two = uf_uic(0x01, PA_CONNECTEDTXDATALANES, 0, &ctx) == 0 && uf_uic(0x01, PA_CONNECTEDRXDATALANES, 0, &crx) == 0 &&
		    ctx >= 2 && crx >= 2;
		lck_mtx_unlock(&sweet_ufs_lock);
		if (two) {
			uf_link_lanes(2);
		}
	}
	printf("SWEET UFS: fast path on: %u slots in flight, interrupt %s, %s addressing, reads%s (kern.sweet_ufs_fast %d)\n",
	    __builtin_popcount(uf.usable), uf.irq ? "INTID 297" : "none (0.2 ms polling)", uf.cap64 ? "64-bit" : "32-bit",
	    (sweet_ufs_fast & 2) ? " and writes" : " only", sweet_ufs_fast);
}

static void
uf_rewind(const struct sweet_ufs_seg *segs, uint32_t *si, uint64_t *soff, uint64_t bytes)
{
	while (bytes) {
		if (*soff == 0) {
			(*si)--;
			*soff = segs[*si].len;
		}
		uint64_t t = MIN(bytes, *soff);
		*soff -= t;
		bytes -= t;
	}
}

/*
 * The root's bytes [off, off + count) to or from the physical segments segs (64-byte aligned, lengths multiples of
 * 64). 0: accepted, and done(ctx, error) runs exactly once later on the sweet_ufs thread (or before this returns).
 * ENOTSUP: not taken (nothing started; use the polled path). Called from a thread that may sleep.
 */
int sweet_ufs_root_dma(uint64_t off, uint32_t count, const struct sweet_ufs_seg *segs, uint32_t nsegs, int write,
    void (*done)(void *ctx, int error), void *ctx);
int
sweet_ufs_root_dma(uint64_t off, uint32_t count, const struct sweet_ufs_seg *segs, uint32_t nsegs, int write,
    void (*done)(void *ctx, int error), void *ctx)
{
	uint64_t part_bytes = su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK;
	unsigned why = UF_WHY_N;
	if (!uf.on || !su.ready || !(sweet_ufs_fast & (write ? 2 : 1)) || (write && !su.writable) || !done) {
		why = UF_WHY_OFF;
	} else if (current_thread() == uf.thread) {
		why = UF_WHY_THREAD;
	} else if (count == 0 || (off % UFS_BLOCK) || (count % UFS_BLOCK) || off > part_bytes || count > part_bytes - off ||
	    !segs || !nsegs) {
		why = UF_WHY_REQ;
	}
	if (why != UF_WHY_N) {
		uf.notsup++;
		uf.why[why]++;
		return ENOTSUP;
	}
	uint64_t have = 0;
	for (uint32_t i = 0; i < nsegs; i++) {
		if ((segs[i].pa & 63) || (segs[i].len & 63) || segs[i].len == 0) {
			why = UF_WHY_SEG_ALIGN;
		} else if (!uf.cap64 && ((segs[i].pa + segs[i].len - 1) >> 32)) {
			why = UF_WHY_SEG_4G;
		}
		if (why != UF_WHY_N) {
			uf.notsup++;
			uf.why[why]++;
			return ENOTSUP;
		}
		have += segs[i].len;
	}
	if (have < count) {
		uf.notsup++;
		uf.why[UF_WHY_SHORT]++;
		return ENOTSUP;
	}
	/* every block must map inside the root before anything starts */
	for (uint64_t pos = 0; pos < count;) {
		uint64_t plba, avail;
		if (uf_lba((off + pos) / UFS_BLOCK, &plba, &avail) || plba < su.root_first ||
		    plba - su.root_first >= su.root_n || plba > UINT32_MAX) {
			uf.notsup++;
			uf.why[UF_WHY_MAP]++;
			return ENOTSUP;
		}
		pos += MIN((uint64_t)count - pos, avail * UFS_BLOCK);
	}
	struct uf_req *req = (struct uf_req *)kalloc_data(sizeof(*req), Z_WAITOK | Z_ZERO);
	if (!req) {
		uf.why[UF_WHY_MEM]++;
		return ENOTSUP;
	}
	req->pending = 1;
	req->done = done;
	req->ctx = ctx;
	if (write) {
		uf.writes++;
		uf.wbytes += count;
	} else {
		uf.reads++;
		uf.rbytes += count;
	}

	uint32_t si = 0;
	uint64_t soff = 0;
	for (uint64_t pos = 0; pos < count;) {
		uint64_t plba, avail;
		if (uf_lba((off + pos) / UFS_BLOCK, &plba, &avail)) {
			req->error = EINVAL;
			break;
		}
		uint32_t piece = (uint32_t)MIN(MIN((uint64_t)count - pos, (uint64_t)UF_PIECE_MAX), avail * UFS_BLOCK);
		int s = uf_get_slot();
		struct utrd *t = uf_utrd(s);
		struct uf_ucd *u = uf_ucd(s);
		uint32_t n = 0, covered = 0;
		while (covered < piece && n < UF_PRDT_MAX) {
			uint64_t take = MIN(MIN((uint64_t)segs[si].len - soff, (uint64_t)(piece - covered)), (uint64_t)PRDT_CHUNK);
			uint64_t pa = segs[si].pa + soff;
			u->prdt[n].addr_lo = (uint32_t)pa;
			u->prdt[n].addr_hi = (uint32_t)(pa >> 32);
			u->prdt[n].rsvd = 0;
			u->prdt[n].dbc = (uint32_t)take - 1;
			n++;
			covered += (uint32_t)take;
			soff += take;
			if (soff == segs[si].len) {
				si++;
				soff = 0;
			}
		}
		/* out of PRDT entries: end the command on a block boundary */
		uint32_t trim = covered % UFS_BLOCK;
		uf_rewind(segs, &si, &soff, trim);
		while (trim) {
			uint32_t last = u->prdt[n - 1].dbc + 1;
			if (last <= trim) {
				n--;
				trim -= last;
			} else {
				u->prdt[n - 1].dbc -= trim;
				trim = 0;
			}
		}
		piece = covered - (covered % UFS_BLOCK);
		uint32_t blocks = piece / UFS_BLOCK;
		if (!piece || plba + blocks - 1 > UINT32_MAX || plba < su.root_first || plba - su.root_first >= su.root_n ||
		    blocks > su.root_n - (plba - su.root_first)) {
			printf("SWEET UFS: fast %s of %u blocks at 0x%llx refused\n", write ? "write" : "read", blocks, plba);
			lck_mtx_lock(&uf_lock);
			uf_put_slot_locked(s);
			lck_mtx_unlock(&uf_lock);
			req->error = EIO;
			break;
		}
		for (uint32_t k = 0; k < n; k++) {
			uint64_t pa = ((uint64_t)u->prdt[k].addr_hi << 32) | u->prdt[k].addr_lo;
			if (write) {
				clean_dcache64((addr64_t)pa, u->prdt[k].dbc + 1, TRUE);
			} else {
				flush_dcache64((addr64_t)pa, u->prdt[k].dbc + 1, TRUE);
			}
		}
		bzero(u, offsetof(struct uf_ucd, prdt));
		u->cmd[0] = 0x01;                       /* COMMAND UPIU */
		u->cmd[1] = write ? 0x20 : 0x40;
		u->cmd[2] = su.lun;
		u->cmd[3] = (uint8_t)s;                 /* task tag: the slot (the polled path uses 0) */
		u->cmd[12] = (uint8_t)(piece >> 24);
		u->cmd[13] = (uint8_t)(piece >> 16);
		u->cmd[14] = (uint8_t)(piece >> 8);
		u->cmd[15] = (uint8_t)piece;
		u->cmd[16] = write ? 0x2a : 0x28;       /* WRITE(10) / READ(10) */
		u->cmd[18] = (uint8_t)(plba >> 24);
		u->cmd[19] = (uint8_t)(plba >> 16);
		u->cmd[20] = (uint8_t)(plba >> 8);
		u->cmd[21] = (uint8_t)plba;
		u->cmd[23] = (uint8_t)(blocks >> 8);
		u->cmd[24] = (uint8_t)blocks;
		bzero(t, sizeof(*t));
		t->dw0 = (1u << 28) | ((write ? 1u : 2u) << 25) | (1u << 24);
		t->dw2 = 0x0f;
		t->ucdba = (uint32_t)uf_ucd_pa(s);
		t->ucdbau = (uint32_t)(uf_ucd_pa(s) >> 32);
		t->resp = (512u / 4) << 16 | (512u / 4);
		t->prdt = (1024u / 4) << 16 | n;
		flush_dcache64((addr64_t)uf_ucd_pa(s), (unsigned)(offsetof(struct uf_ucd, prdt) + n * sizeof(u->prdt[0])), TRUE);
		flush_dcache64((addr64_t)(su.dma_pa + DMA_UTRL + 32u * s), 32, TRUE);
		__builtin_arm_dsb(0xf);

		lck_mtx_lock(&uf_lock);
		req->pending++;
		uf.slot[s].req = req;
		uf.slot[s].bytes = piece;
		uf.slot[s].write = write != 0;
		uf.slot[s].start = mach_absolute_time();
		nanoseconds_to_absolutetime(UF_TIMEOUT_NS, &uf.slot[s].deadline);
		uf.slot[s].deadline += uf.slot[s].start;
		ufs_wr(REG_UTRLDBR, 1u << s);
		uf.busy |= 1u << s;
		uint32_t inflight = (uint32_t)__builtin_popcount(uf.busy);
		if (inflight > uf.inflight_max) {
			uf.inflight_max = inflight;
		}
		lck_mtx_unlock(&uf_lock);
		pos += piece;
	}
	lck_mtx_lock(&uf_lock);
	bool last = --req->pending == 0;
	lck_mtx_unlock(&uf_lock);
	if (last) {
		uf_finish(req);
	}
	return 0;
}

static int
sysctl_sweet_ufs_stats SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char s[1200];
	uint64_t us = 0;
	if (uf.cmds) {
		absolutetime_to_nanoseconds(uf.cmd_abs / uf.cmds, &us);
		us /= 1000;
	}
	char why[400] = "";
	for (unsigned i = 0; i < UF_WHY_N; i++) {
		if (uf.why[i]) {
			size_t l = strlen(why);
			snprintf(why + l, sizeof(why) - l, "%s%s %llu", l ? ", " : "", uf_why_names[i], uf.why[i]);
		}
	}
	snprintf(s, sizeof(s), "fast path %s (kern.sweet_ufs_fast %d), interrupt %s (%llu): reads %llu (%llu MB), writes %llu "
	    "(%llu MB), commands %llu (average %llu us), most in flight %llu of %u, waits for a slot %llu, not taken %llu "
	    "(%s), errors %llu, timeouts %llu; %s\n",
	    uf.on ? "on" : "off", sweet_ufs_fast, uf.irq ? "on" : "off", uf.irqs, uf.reads, uf.rbytes >> 20, uf.writes,
	    uf.wbytes >> 20, uf.cmds, us, uf.inflight_max, __builtin_popcount(uf.usable), uf.slot_waits, uf.notsup,
	    why[0] ? why : "-", uf.errors, uf.timeouts, uf.link[0] ? uf.link : "link not read");
	return SYSCTL_OUT(req, s, strlen(s) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_ufs_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_ufs_stats, "A", "UFS root fast path counters and link (2026-12-21)");

static void
uf_kick(void)
{
	if (uf.busy && ml_get_interrupts_enabled() && !ml_at_interrupt_context()) {
		thread_wakeup((event_t)&uf.event);
	}
}

static int
sweet_ufs_init(void)
{
	DTEntry node;
	uintptr_t const *reg = NULL;
	unsigned int size = 0;
	char want[64] = "userdata";
	int error;

	if (SecureDTLookupEntry(NULL, "/sweet-ufs", &node) != kSuccess ||
	    SecureDTGetProperty(node, "reg", (void const **)&reg, &size) != kSuccess ||
	    size < 2 * sizeof(uintptr_t)) {
		printf("SWEET UFS: no /sweet-ufs node in the device tree\n");
		return ENXIO;
	}
	PE_parse_boot_argn("ufsroot", want, sizeof(want));
	uint32_t rw = 0;
	PE_parse_boot_argn("ufsrw", &rw, sizeof(rw));
	uint32_t cache = 0, wait = 0;
	PE_parse_boot_argn("ufscache", &cache, sizeof(cache));
	PE_parse_boot_argn("ufswait", &wait, sizeof(wait));
	su.cache = (cache == 1);
	su.wait = (wait == 1);

	su.regs = ml_io_map(reg[0], reg[1]);
	if (kmem_alloc_contig(kernel_map, &su.dma, DMA_SIZE, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("SWEET UFS: no contiguous DMA memory\n");
		return ENOMEM;
	}
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)su.dma);
	if (!pn) {
		return ENOMEM;
	}
	su.dma_pa = ptoa_64(pn);
	su.lun = 0;
	su.secsize = DEV_BSIZE;

	lck_mtx_lock(&sweet_ufs_lock);
	error = ufs_take_over_host();
	if (!error) {
		static const uint8_t tur[6] = { 0x00 };
		/* The first command after the bootloader may report a unit attention. */
		for (int i = 0; i < 3 && (error = ufs_scsi(tur, sizeof(tur), 0, false)); i++) {
		}
	}
	if (!error) {
		ufs_query_health();
	}
	if (!error) {
		error = ufs_find_partition(want);
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	if (error) {
		return error;
	}
	error = sweet_ufs_load_rootfile_map(want);
	if (error) {
		return error;
	}

	su.bmajor = bdevsw_add(-1, &sweet_ufs_bdevsw);
	if (su.bmajor < 0) {
		return ENXIO;
	}
	su.cmajor = cdevsw_add_with_bdev(-1, &sweet_ufs_cdevsw, su.bmajor);
	if (su.cmajor < 0) {
		return ENXIO;
	}
	su.bdev = makedev(su.bmajor, 0);
#if 0 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was XNU_TARGET_OS_OSX) */
	/*
	 * macOS: only disk0 / rdisk0 (below). With ufsroot0 made first, the mounted root was still named /dev/ufsroot0
	 * (the device's first devfs name), and Disk Arbitration could not match it to disk0.
	 */
#else
	devfs_make_node(su.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "ufsroot0");
	devfs_make_node(makedev(su.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rufsroot0");
#endif
	/* Only now, with the partition bounds known, can writes be allowed. */
	su.writable = (rw != 0);
	su.root_first = su.first_block;
	su.root_n = su.nblocks;
	su.ready = true;
	uf_start();                             /* 2026-12-21: the root's fast path */
#if 0 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was XNU_TARGET_OS_OSX) */
	/*
	 * macOS (2026-11-22): the disk as disk0 / rdisk0 (not ufsroot0), and published to Disk Arbitration under that name
	 * (iokit/Kernel/arm/SweetMedia.cpp); the root is mounted from /dev/disk0 (IOKitBSDInit.cpp). hfs.util -p only
	 * takes "disk..." or "/dev/fd/N" devices: for "ufsroot0" it failed with FSUR_IO_FAIL, the probe failed, Disk
	 * Arbitration never linked the root volume, and LaunchServices aborted on it (Finder, About This Mac).
	 */
	devfs_make_node(su.bdev, DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "disk0");
	devfs_make_node(makedev(su.cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rdisk0");
	sweet_media_publish("disk0", su.bmajor, 0,
	    su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK, su.secsize, su.writable);
#else
	sweet_media_publish("ufsroot0", su.bmajor, 0,
	    su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK, su.secsize, su.writable);
	sweet_apfs_test_start();
#endif
#if XNU_TARGET_OS_OSX
	/* 2026-12-21: macOS only. On iOS (relish27) the lock screen looped on unlock with it published: iOS keeps
	 * MobileGestalt's answers cached and has its own syscfg users, which took the stand-in's refusal as an error. */
	sweet_syscfg_publish();
#endif
	sweet_venus_start();

	printf("SWEET UFS: \"%s\" on LUN %u: first block 0x%llx, %llu MiB%s, %s, DMA at 0x%llx\n",
	    want, su.lun, su.first_block, (su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK) >> 20,
	    su.rootfile ? " HFS+ file" : "",
	    su.writable ? "read-write" : "read-only", su.dma_pa);
	/* The legacy logger writes to the last 64 KiB of the selected GPT
	 * partition. That is acceptable only for the old dedicated root partition;
	 * on userdata it would corrupt ext4 even when the HFS+ file extents are
	 * elsewhere. Keep the log in RAM for file-root boots. */
	if (su.log_base || !su.rootfile) {
		sweet_log_start();      /* 2026-12-07: LUN-tail area when present (safe for file roots) */
	} else {
		printf("SWEET UFS: persistent raw log writes disabled for ext4 file-root safety\n");
	}
	sweet_sample_start();
	/* Input drivers (HID services in iokit/Kernel/arm/hid/SweetHID.cpp). */
	sweet_keys_init();
	sweet_touch_init();
	sweet_haptic_init();	/* 0248: AW8697 vibration motor, boot-arg sweethaptic */
	sweet_bootb_init();	/* /dev/sweetbootb: the Relish app writes boot images through it */
	sweet_camhw_init();	/* IMX586 power + CCI chip ID (bsd/dev/sweet_camhw.c), boot-arg sweetcamhw=1 */
	sweet_cpufreq_init();                   /* 0156 */
	sweet_usb_probe();
	sweet_gpu_probe();	/* GUACAMOLE: boot-arg sweetgpu=N */
	sweet_mailbox_probe();	/* GUACAMOLE: boot-arg sweetmailbox=1 */
	sweet_pcie1_start();	/* hotdogg /sweet-board: PCIe1 RC for SDX55 */
	return 0;
}

/*
 * Persistent console log ("sweetlog"). Filming the phone screen is the only
 * other way to see the console, so every character that reaches the
 * console (kernel printf and /dev/console writes of daemons, both through
 * _cnputs) is also kept in a 4 MiB ring, and once the partition is known
 * and writable a thread copies new ring blocks to the LAST 4 MiB + 4 KiB of
 * the partition every ufslogsecs seconds (default 10), far behind the HFS
 * image at its start. Device block 0 of that area is a header:
 *   "SWEETLOG" | u32 version 1 | u32 ring size | u64 total bytes written
 *   | u64 flush sequence
 * ring offset of byte n = n % ring size. Read it from a recovery with
 * tools/sweet-log-pull.sh. Disabled with boot-arg sweetlog=0.
 */
#define SWEET_LOG_SIZE          (4u << 20)
#define SWEET_LOG_BLOCKS        (1 + SWEET_LOG_SIZE / UFS_BLOCK)
#define SWEET_LOG_SECS          10u

static char sweet_log_ring[SWEET_LOG_SIZE];
static uint64_t _Atomic sweet_log_total;
static int sweet_log_chan;
static uint32_t sweet_log_secs = SWEET_LOG_SECS;

/* Called for all console output, any context: never blocks. */
void sweet_log_append(const char *c, int size);


int sweet_ufs_read_partition(const char *part, uint64_t offset, uint32_t size, void **buf_out);
int sweet_ufs_partition_size_bytes(const char *part, uint64_t *bytes_out);
void sweet_ufs_free_partition_buffer(void *buffer, uint32_t size);
int sweet_ufs_stamp_partition(const char *part, const uint8_t sector[512]);

int
sweet_ufs_partition_size_bytes(const char *part, uint64_t *bytes_out)
{
	if (!part || !bytes_out || !su.ready) return ENXIO;
	lck_mtx_lock(&sweet_ufs_lock);
	uint64_t saved_first = su.first_block, saved_n = su.nblocks;
	int err = ufs_find_partition(part);
	uint64_t nblocks = su.nblocks;
	su.first_block = saved_first;
	su.nblocks = saved_n;
	lck_mtx_unlock(&sweet_ufs_lock);
	if (!err) *bytes_out = nblocks * UFS_BLOCK;
	return err;
}

void
sweet_ufs_free_partition_buffer(void *buffer, uint32_t size)
{
	if (buffer && size) kmem_free(kernel_map, (vm_offset_t)buffer, size);
}

int
sweet_ufs_read_partition(const char *part, uint64_t offset, uint32_t size,
    void **buf_out)
{
	/* The root filesystem uses the same controller state and bounce buffer
	 * (under sweet_ufs_lock): look the partition up once under the lock,
	 * then copy chunk by chunk, each chunk under the lock with su's
	 * partition bounds swapped in and restored before unlocking. */
	if (size == 0 || size > 64u * 1024u * 1024u) {
		return EINVAL;
	}
	vm_offset_t kva;
	if (kmem_alloc(kernel_map, &kva, size, KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ENOMEM;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	uint64_t saved_first = su.first_block, saved_n = su.nblocks;
	int err = ufs_find_partition(part);
	uint64_t part_lba = su.first_block, part_n = su.nblocks;
	su.first_block = saved_first;
	su.nblocks = saved_n;
	lck_mtx_unlock(&sweet_ufs_lock);
	if (err) {
		kmem_free(kernel_map, kva, size);
		return err;
	}
	uint8_t *dst = (uint8_t *)kva;
	uint64_t lba0 = offset / UFS_BLOCK;
	uint32_t total = (size + UFS_BLOCK - 1) / UFS_BLOCK, done = 0;
	while (!err && done < total) {
		uint32_t n = total - done;
		if (n > BOUNCE_SIZE / UFS_BLOCK) {
			n = BOUNCE_SIZE / UFS_BLOCK;
		}
		if (lba0 + done + n > part_n) {
			err = EIO;
			break;
		}
		lck_mtx_lock(&sweet_ufs_lock);
		err = ufs_read_blocks(part_lba + lba0 + done, n);
		if (!err) {
			uint32_t doff = done * UFS_BLOCK, bytes = n * UFS_BLOCK;
			if (doff + bytes > size) {
				bytes = size - doff;
			}
			memcpy(dst + doff, (const uint8_t *)(su.dma + DMA_BOUNCE), bytes);
		}
		lck_mtx_unlock(&sweet_ufs_lock);
		done += n;
	}
	if (err) {
		kmem_free(kernel_map, kva, size);
		return err;
	}
	*buf_out = (void *)kva;
	return 0;
}

/*
 * 2026-12-07 (APFS write test): write whole device blocks of another named GPT partition. offset and size must be
 * multiples of the 4 KiB device block. Same scheme as sweet_ufs_read_partition: look the partition up once, then
 * per chunk, under sweet_ufs_lock, bound su to that partition so ufs_write_blocks' range check applies to it, copy
 * into the bounce buffer, write, and restore su. Needs ufsrw=1 like every other write.
 */
int sweet_ufs_write_partition(const char *part, uint64_t offset, uint32_t size, const void *buf);
int sweet_ufs_sync(void);

int
sweet_ufs_write_partition(const char *part, uint64_t offset, uint32_t size, const void *buf)
{
	if (size == 0 || (offset % UFS_BLOCK) != 0 || (size % UFS_BLOCK) != 0 || buf == NULL) {
		return EINVAL;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	uint64_t saved_first = su.first_block, saved_n = su.nblocks;
	int err = ufs_find_partition(part);
	uint64_t part_lba = su.first_block, part_n = su.nblocks;
	su.first_block = saved_first;
	su.nblocks = saved_n;
	lck_mtx_unlock(&sweet_ufs_lock);
	if (err) {
		return err;
	}
	const uint8_t *src = (const uint8_t *)buf;
	uint64_t lba0 = offset / UFS_BLOCK;
	uint32_t total = size / UFS_BLOCK, done = 0;
	while (!err && done < total) {
		uint32_t n = total - done;
		if (n > BOUNCE_SIZE / UFS_BLOCK) {
			n = BOUNCE_SIZE / UFS_BLOCK;
		}
		if (lba0 + done + n > part_n) {
			err = EIO;
			break;
		}
		lck_mtx_lock(&sweet_ufs_lock);
		saved_first = su.first_block;
		saved_n = su.nblocks;
		su.first_block = part_lba;
		su.nblocks = part_n;
		memcpy((uint8_t *)(su.dma + DMA_BOUNCE), src + (uint64_t)done * UFS_BLOCK, (size_t)n * UFS_BLOCK);
		err = ufs_write_blocks(part_lba + lba0 + done, n);
		su.first_block = saved_first;
		su.nblocks = saved_n;
		lck_mtx_unlock(&sweet_ufs_lock);
		done += n;
	}
	return err;
}

int
sweet_ufs_sync(void)
{
	lck_mtx_lock(&sweet_ufs_lock);
	int err = ufs_sync_cache();
	lck_mtx_unlock(&sweet_ufs_lock);
	return err;
}

/*
 * boot_b for /dev/sweetbootb. It is not on LUN 0 like the rest here but on LUN 4 (relish-shim/shim/ufs.c looks through all six). su's bounds and log_base
 * describe LUN 0: they are put back before the lock is dropped, or the log would go to LUN 4's block numbers on LUN 0. OP: 0 size, 1 read, 2 write, 3 sync.
 */
int sweet_ufs_bootb(int op, uint64_t offset, uint32_t size, void *buf, uint64_t *bytes_out);

/*
 * The boot menu's memory: one block in the unallocated space at the end of LUN 0 (relish-shim/shim/ufs.c bootmem_lba). Written only when it already is what
 * the menu made ("SWBM"): a phone without that space gets ENXIO. For kern.sweet_next_start (sweet_recovery.c).
 */
int sweet_ufs_menu_block(int write, void *block);
int
sweet_ufs_menu_block(int write, void *block)
{
	if (!su.ready) {
		return ENXIO;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	uint8_t *bounce = (uint8_t *)(su.dma + DMA_BOUNCE);
	uint64_t last = 0;
	int err = ufs_read_blocks(1, 1);
	if (!err) {
		memcpy(&last, bounce + 48, 8);
		err = memcmp(bounce, "EFI PART", 8) != 0 || last < 2048 || last > UINT32_MAX ? ENXIO : 0;
	}
	const uint64_t lba = last + 1 - SWEET_TAIL_MENU_BLOCKS;
	if (!err) {
		err = ufs_read_blocks(lba, 1);
	}
	if (!err && memcmp(bounce, "SWBM\1", 5) != 0) {
		err = ENXIO;
	}
	if (!err && !write) {
		memcpy(block, bounce, UFS_BLOCK);
	} else if (!err) {
		const uint64_t first = su.first_block, n = su.nblocks, log = su.log_base;
		memcpy(bounce, block, UFS_BLOCK);
		su.first_block = lba;
		su.nblocks = 1;
		su.log_base = 0;
		err = ufs_write_blocks(lba, 1);
		su.first_block = first;
		su.nblocks = n;
		su.log_base = log;
		if (!err) {
			err = ufs_sync_cache();
		}
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	return err;
}

int
sweet_ufs_bootb(int op, uint64_t offset, uint32_t size, void *buf, uint64_t *bytes_out)
{
	static const uint8_t tur[6] = { 0x00 };
	static uint8_t at_lun = 0xff;           /* where it was found (under the lock) */
	if (!su.ready || offset % UFS_BLOCK || size % UFS_BLOCK || size > BOUNCE_SIZE || ((op == 1 || op == 2) && (size == 0 || !buf))) {
		return EINVAL;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	const uint64_t first = su.first_block, n = su.nblocks, log = su.log_base;
	int err = ENOENT;
	for (uint8_t lun = at_lun != 0xff ? at_lun : 0; lun < 6 && err; lun++) {
		ufs_slot0_lun = lun;
		for (int i = 0; i < 3 && (err = ufs_scsi(tur, sizeof(tur), 0, false)); i++) {
		}
		if (!err) {
			err = ufs_find_partition("boot_b");
		}
		if (!err) {
			at_lun = lun;
		} else if (at_lun != 0xff) {
			break;
		}
	}
	su.log_base = 0;                        /* no exception in ufs_write_blocks */
	void *bounce = (void *)(su.dma + DMA_BOUNCE);
	const uint64_t at = offset / UFS_BLOCK;
	const uint32_t count = size / UFS_BLOCK;
	if (!err && (op == 1 || op == 2) && (at >= su.nblocks || count > su.nblocks - at)) {
		err = EIO;
	} else if (!err && op == 0) {
		*bytes_out = su.nblocks * UFS_BLOCK;
	} else if (!err && op == 1) {
		err = ufs_read_blocks(su.first_block + at, count);
		if (!err) {
			memcpy(buf, bounce, size);
		}
	} else if (!err && op == 2) {
		memcpy(bounce, buf, size);
		err = ufs_write_blocks(su.first_block + at, count);
	} else if (!err && op == 3) {
		err = ufs_sync_cache();
	}
	ufs_slot0_lun = su.lun;
	su.first_block = first;
	su.nblocks = n;
	su.log_base = log;
	lck_mtx_unlock(&sweet_ufs_lock);
	return err;
}

int
sweet_ufs_stamp_partition(const char *part, const uint8_t sector[512])
{
	lck_mtx_lock(&sweet_ufs_lock);
	uint64_t saved_first = su.first_block, saved_n = su.nblocks;
	int err = ufs_find_partition(part);
	if (!err) {
		/* ufs_write_blocks only writes inside su's bounds: bound it to the
		 * named partition's first block for this one write. */
		uint64_t lba = su.first_block;
		su.nblocks = 1;
		bzero((uint8_t *)(su.dma + DMA_BOUNCE), UFS_BLOCK);
		memcpy((uint8_t *)(su.dma + DMA_BOUNCE), sector, 512);
		err = ufs_write_blocks(lba, 1);
	}
	su.first_block = saved_first;
	su.nblocks = saved_n;
	lck_mtx_unlock(&sweet_ufs_lock);
	return err;
}

void
sweet_log_append(const char *c, int size)
{
	if (size <= 0) {
		return;
	}
	uint64_t at = os_atomic_add_orig(&sweet_log_total, (uint64_t)size, relaxed);
	for (int i = 0; i < size; i++) {
		sweet_log_ring[(at + (uint64_t)i) % SWEET_LOG_SIZE] = c[i];
	}
}

/*
 * Copy console bytes [*pos, total) (at most max) for live log streaming
 * (sweet_usb.c). A reader that fell more than the ring behind skips ahead.
 * Returns the byte count; *pos advances.
 */
uint32_t sweet_log_copy(uint64_t *pos, char *out, uint32_t max);

uint32_t
sweet_log_copy(uint64_t *pos, char *out, uint32_t max)
{
	uint64_t total = os_atomic_load(&sweet_log_total, relaxed);
	if (total - *pos > SWEET_LOG_SIZE) {
		*pos = total - SWEET_LOG_SIZE;
	}
	uint32_t n = (uint32_t)MIN((uint64_t)max, total - *pos);
	for (uint32_t i = 0; i < n; i++) {
		out[i] = sweet_log_ring[(*pos + i) % SWEET_LOG_SIZE];
	}
	*pos += n;
	return n;
}

uint64_t sweet_log_position(void);

uint64_t
sweet_log_position(void)
{
	return os_atomic_load(&sweet_log_total, relaxed);
}

#define SWEET_TRY_MAGIC         0x31595254u     /* "TRY1" */
#define SWEET_TRY_TEXT          3500u
struct sweet_log_header {
	char magic[8];
	uint32_t version, size;
	uint64_t total, seq;
	/* relish117 (sweet_try): nothing else reads past seq */
	uint32_t try_magic, try_n, try_open, try_len;
	char try_text[SWEET_TRY_TEXT];
};
_Static_assert(sizeof(struct sweet_log_header) <= UFS_BLOCK, "one block");

/*
 * relish117: macOS resets the phone a second or two after WindowServer's first frame, without a panic (2026-12-29). The kernel looks for the cause
 * itself: a macOS boot that does not reach 90 s has failed, and the next one leaves something out (sweet_try_skips). The number, whether the last
 * boot was still under way when it ended, and the last lines of each failed boot are kept in the log's header block, which iOS hands on
 * unchanged. kern.sweet_try shows it; writing N starts at N again (0: nothing left out, the looking is off).
 */
#define SWEET_TRY_MAX           4u
#define SWEET_TRY_OK_S          90u
static uint32_t sweet_try_n = 0, sweet_try_open, sweet_try_len; /* relish128: 0, nothing left out: what reset macOS was an instruction (MakeInc.def) */
static char sweet_try_text[SWEET_TRY_TEXT];
static const char *const sweet_try_what[SWEET_TRY_MAX + 1] = {
	"nothing left out", "no hardware cursor on the panel", "no GPU copies nor hardware cursor on the panel",
	"no /dev/pmem (no Wi-Fi, sound, Bluetooth)", "no GPU copies on the panel, no /dev/pmem",
};
/* what: 1 the panel's hardware cursor, 2 its GPU copies, 3 /dev/pmem */
bool sweet_try_skips(int what);
bool
sweet_try_skips(int what)
{
#if XNU_TARGET_OS_OSX
	switch (what) {
	case 1: return sweet_try_n == 1 || sweet_try_n == 2 || sweet_try_n == 4;
	case 2: return sweet_try_n == 2 || sweet_try_n == 4;
	case 3: return sweet_try_n >= 3;
	}
#else
#pragma unused(what)
#endif
	return false;
}

/* a line that is on the disk before what comes after it: for steps that may take the phone down. macOS's first minutes only, 60 at most. */
void sweet_log_sync(uint32_t ms);
/* relish125: the steps on the disk in a running macOS, too */
static int sweet_mark_on;
SYSCTL_INT(_kern, OID_AUTO, sweet_marks, CTLFLAG_RW | CTLFLAG_LOCKED, &sweet_mark_on, 0, "macOS: note the steps of the display's GPU path on the disk (60 a start)");
void sweet_mark(const char *what, uint64_t a, uint64_t b);
void
sweet_mark(const char *what, uint64_t a, uint64_t b)
{
#if XNU_TARGET_OS_OSX
	static uint32_t _Atomic n;
	if ((sweet_try_open || sweet_mark_on) && os_atomic_inc(&n, relaxed) <= 60) {
		printf("SWEET MARK: %s %#llx %#llx\n", what, a, b);
		sweet_log_sync(1000);           /* relish125: 200 ms were not always enough while macOS starts */
	}
#else
#pragma unused(what, a, b)
#endif
}

static void
sweet_try_add(const char *s, uint32_t n)
{
	if (n > SWEET_TRY_TEXT - 1) {
		s += n - (SWEET_TRY_TEXT - 1);
		n = SWEET_TRY_TEXT - 1;
	}
	if (sweet_try_len + n > SWEET_TRY_TEXT - 1) {           /* the oldest goes */
		const uint32_t cut = sweet_try_len + n - (SWEET_TRY_TEXT - 1);
		memmove(sweet_try_text, sweet_try_text + cut, sweet_try_len - cut);
		sweet_try_len -= cut;
	}
	memcpy(sweet_try_text + sweet_try_len, s, n);
	sweet_try_len += n;
	sweet_try_text[sweet_try_len] = 0;
}

/* the header of the boot before, and the end of its log */
static void
sweet_try_begin(const struct sweet_log_header *h, const char *log, uint32_t len)
{
	char line[160];
	if (h != NULL && h->try_magic == SWEET_TRY_MAGIC && h->try_n <= SWEET_TRY_MAX && h->try_len < SWEET_TRY_TEXT) {
		sweet_try_n = h->try_n;
		sweet_try_open = h->try_open != 0;
		sweet_try_len = h->try_len;
		memcpy(sweet_try_text, h->try_text, h->try_len);
		if (sweet_try_open && sweet_try_n != 0) {
			const uint32_t tail = MIN(len, 700u);
			int k = snprintf(line, sizeof(line), "\n== macOS try %u FAILED (%s); its last lines:\n", sweet_try_n, sweet_try_what[sweet_try_n]);
			sweet_try_add(line, (uint32_t)k);
			sweet_try_add(log + len - tail, tail);
			sweet_try_n = sweet_try_n < SWEET_TRY_MAX ? sweet_try_n + 1 : 1;
		}
	}
	sweet_try_open = 0;
#if XNU_TARGET_OS_OSX
	sweet_try_open = sweet_try_n != 0;
	printf("SWEET TRY: macOS try %u: %s\n", sweet_try_n, sweet_try_what[sweet_try_n]);
#endif
}

/* the log's thread, every second: macOS has been up long enough */
static void
sweet_try_tick(void)
{
	uint64_t ns = 0;
	if (!sweet_try_open) {
		return;
	}
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);         /* the clock starts with the boot loader's: not later than this kernel */
	static uint64_t first;
	if (first == 0) {
		first = ns;
	}
	if (ns - first >= SWEET_TRY_OK_S * NSEC_PER_SEC) {
		char line[128];
		sweet_try_open = 0;
		int k = snprintf(line, sizeof(line), "\n== macOS try %u OK, up %u s (%s)\n", sweet_try_n, SWEET_TRY_OK_S, sweet_try_what[sweet_try_n]);
		sweet_try_add(line, (uint32_t)k);
		printf("SWEET TRY: macOS try %u is up for %u s: it stays this way\n", sweet_try_n, SWEET_TRY_OK_S);
	}
}

static int
sysctl_sweet_try SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (req->newptr != USER_ADDR_NULL) {
		char c[4] = "";
		int err = SYSCTL_IN(req, c, MIN(req->newlen, sizeof(c) - 1));
		if (err != 0) {
			return err;
		}
		if (c[0] < '0' || c[0] > '0' + (int)SWEET_TRY_MAX) {
			return EINVAL;
		}
		sweet_try_n = (uint32_t)(c[0] - '0');
		sweet_try_open = 0;             /* from the next macOS boot on */
		sweet_try_len = 0;
		printf("SWEET TRY: the next macOS boot is try %u\n", sweet_try_n);
		sweet_log_sync(1500);
		return 0;
	}
	char *s = kalloc_data(SWEET_TRY_TEXT + 256, Z_WAITOK | Z_ZERO);
	if (s == NULL) {
		return ENOMEM;
	}
	snprintf(s, SWEET_TRY_TEXT + 256, "macOS try %u (%s)%s\n%s", sweet_try_n, sweet_try_what[sweet_try_n], sweet_try_open ? ", not judged yet" : "",
	    sweet_try_text);
	int err = SYSCTL_OUT(req, s, strlen(s) + 1);
	kfree_data(s, SWEET_TRY_TEXT + 256);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_try, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_try, "A",
    "relish117: what macOS leaves out to stay up, and how its boots ended");

static uint64_t _Atomic sweet_log_flushed;
static bool sweet_log_running;

/*
 * SWEET: write everything logged so far to the partition now and wait (up to ms)
 * for it. For paths that are about to panic in a normal thread context (initproc
 * exit, kern_exit.c), so the last lines (launchd's own abort message, CRASH lines)
 * reach the disk instead of dying in the ring between two periodic flushes.
 */
void sweet_log_sync(uint32_t ms);
void
sweet_log_sync(uint32_t ms)
{
	if (!sweet_log_running) {
		return;
	}
	uint64_t want = os_atomic_load(&sweet_log_total, relaxed);
	for (uint32_t waited = 0; waited < ms; waited += 10) {
		if (os_atomic_load(&sweet_log_flushed, relaxed) >= want) {
			return;
		}
		wakeup(&sweet_log_chan);
		delay(10 * 1000);
	}
}

static uint64_t sweet_log_wr_flushed, sweet_log_wr_seq;

/* Write ring bytes [flushed, total) and the header; caller holds sweet_ufs_lock. Polled I/O only. */
static int
sweet_log_write_pending(uint64_t total)
{
	uint64_t base = su.log_base ? su.log_base : su.first_block + su.nblocks - SWEET_LOG_BLOCKS;
	void *bounce = (void *)(su.dma + DMA_BOUNCE);
	uint64_t flushed = sweet_log_wr_flushed;
	uint64_t pos = total - flushed >= SWEET_LOG_SIZE ? total - SWEET_LOG_SIZE : flushed;
	int error = 0;

	{
		while (pos < total && !error) {
			uint32_t off = (uint32_t)(pos % SWEET_LOG_SIZE);
			uint32_t blk = off / UFS_BLOCK;
			uint64_t need = ((uint64_t)off % UFS_BLOCK + (total - pos) + UFS_BLOCK - 1) / UFS_BLOCK;
			uint32_t n = (uint32_t)MIN(MIN(need, (uint64_t)(SWEET_LOG_SIZE / UFS_BLOCK - blk)),
			    (uint64_t)(BOUNCE_SIZE / UFS_BLOCK));
			memcpy(bounce, sweet_log_ring + (uint64_t)blk * UFS_BLOCK, n * UFS_BLOCK);
			error = ufs_write_blocks(base + 1 + blk, n);
			pos += (uint64_t)(blk + n) * UFS_BLOCK - off;
		}
		if (!error) {
			static struct sweet_log_header h;       /* sweet_ufs_lock is held */
			memcpy(h.magic, "SWEETLOG", 8);
			h.version = 1;
			h.size = SWEET_LOG_SIZE;
			h.total = total;
			h.seq = ++sweet_log_wr_seq;
			h.try_magic = SWEET_TRY_MAGIC;
			h.try_n = sweet_try_n;
			h.try_open = sweet_try_open;
			h.try_len = sweet_try_len;
			bzero(bounce, UFS_BLOCK);
			memcpy(bounce, &h, offsetof(struct sweet_log_header, try_text));
			memcpy((char *)bounce + offsetof(struct sweet_log_header, try_text), sweet_try_text, sweet_try_len);
			error = ufs_write_blocks(base, 1);
		}
		if (!error) {
			error = ufs_sync_cache();
		}
	}
	if (!error) {
		sweet_log_wr_flushed = total;
		os_atomic_store(&sweet_log_flushed, total, relaxed);
	}
	return error;
}

static void
sweet_log_thread(__unused void *arg, __unused wait_result_t wr)
{
	_Static_assert(SWEET_LOG_BLOCKS == SWEET_TAIL_LOG_BLOCKS, "tail log size");
	printf("SWEET LOG: console log, %u KiB at LUN block 0x%llx (%s)\n", SWEET_LOG_BLOCKS * UFS_BLOCK >> 10,
	    su.log_base ? su.log_base : su.first_block + su.nblocks - SWEET_LOG_BLOCKS,
	    su.log_base ? "LUN tail, below the boot menu block" : "end of the root partition");
	for (;;) {
		sweet_try_tick();
		(void)tsleep(&sweet_log_chan, PZERO, "sweetlog", hz * (int)sweet_log_secs);
		uint64_t total = os_atomic_load(&sweet_log_total, relaxed);
		if (total == sweet_log_wr_flushed) {
			continue;
		}
		lck_mtx_lock(&sweet_ufs_lock);
		int error = sweet_log_write_pending(total);
		lck_mtx_unlock(&sweet_ufs_lock);
		if (error) {
			printf("SWEET LOG: write failed (%d), stopping\n", error);
			sweet_log_running = false;
			return;
		}
	}
}

/*
 * 2026-12-07: called from the panic path (osfmk/arm64/sweet_early.c) right after the panic screen is drawn, so
 * the panic text reaches the partition and can be read from TWRP (tools/sweet-log-pull.sh). Best effort: skipped
 * if a UFS command is in flight (the lock is held) or the writer never started.
 */
void sweet_log_panic_flush(void);
void
sweet_log_panic_flush(void)
{
	if (!sweet_log_running) {
		return;
	}
	if (!lck_mtx_try_lock(&sweet_ufs_lock)) {
		return;
	}
	(void)sweet_log_write_pending(os_atomic_load(&sweet_log_total, relaxed));
	lck_mtx_unlock(&sweet_ufs_lock);
}

/*
 * relish39 (2026-12-21): the previous boot's console log, readable on the phone: before this boot's writer starts
 * overwriting the ring, its last 256 KiB (where a panic's text lands, written by sweet_log_panic_flush) is read from
 * the disk into memory. sysctl kern.sweet_log_prev shows it; no TWRP or Android pull needed for a panic.
 */
#define SWEET_LOG_PREV_MAX      (256u << 10)
static char *sweet_log_prev;
static uint32_t sweet_log_prev_len;

static void
sweet_log_read_prev(void)
{
	uint64_t base = su.log_base ? su.log_base : su.first_block + su.nblocks - SWEET_LOG_BLOCKS;
	void *bounce = (void *)(su.dma + DMA_BOUNCE);
	static struct sweet_log_header h;               /* once, before the writer starts */
	lck_mtx_lock(&sweet_ufs_lock);
	int error = ufs_read_blocks(base, 1);
	memcpy(&h, bounce, sizeof(h));
	if (error || memcmp(h.magic, "SWEETLOG", 8) != 0 || h.size != SWEET_LOG_SIZE || h.total == 0) {
		lck_mtx_unlock(&sweet_ufs_lock);
		printf("SWEET LOG: no previous log on disk (error %d)\n", error);
		sweet_try_begin(NULL, NULL, 0);
		return;
	}
	uint32_t want = (uint32_t)MIN(h.total, (uint64_t)SWEET_LOG_PREV_MAX);
	char *buf = kalloc_data(want + 1, Z_WAITOK | Z_ZERO);
	uint32_t got = 0;
	uint64_t pos = h.total - want;
	while (buf && got < want && !error) {
		uint32_t off = (uint32_t)(pos % SWEET_LOG_SIZE), blk = off / UFS_BLOCK, in = off % UFS_BLOCK;
		uint32_t n = MIN((uint32_t)(BOUNCE_SIZE / UFS_BLOCK), SWEET_LOG_SIZE / UFS_BLOCK - blk);
		error = ufs_read_blocks(base + 1 + blk, n);
		uint32_t take = MIN(n * UFS_BLOCK - in, want - got);
		if (!error) {
			memcpy(buf + got, (char *)bounce + in, take);
		}
		got += take;
		pos += take;
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	if (!buf || error) {
		if (buf) {
			kfree_data(buf, want + 1);
		}
		printf("SWEET LOG: previous log not read (error %d)\n", error);
		sweet_try_begin(&h, "", 0);
		return;
	}
	sweet_log_prev = buf;
	sweet_log_prev_len = want;
	printf("SWEET LOG: previous boot's last %u KiB kept (sysctl kern.sweet_log_prev)\n", want >> 10);
	sweet_try_begin(&h, buf, want);
}

static int
sysctl_sweet_log_prev SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (!sweet_log_prev) {
		static const char none[] = "no previous log\n";
		return SYSCTL_OUT(req, none, sizeof(none));
	}
	return SYSCTL_OUT(req, sweet_log_prev, sweet_log_prev_len);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_log_prev, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_log_prev, "A", "the previous boot's last 256 KiB of console log (a panic's text included)");

static void
sweet_log_start(void)
{
	uint32_t on = 1;
	thread_t thread;

	PE_parse_boot_argn("sweetlog", &on, sizeof(on));
	if (!on || !su.writable || (!su.log_base && su.nblocks < 2 * SWEET_LOG_BLOCKS)) {
		return;
	}
	{
		/* 2026-12-07: the APFS probe can reset the phone within seconds of this point; flush every second. */
		uint32_t apfstest = 0;
		if (PE_parse_boot_argn("sweetapfstest", &apfstest, sizeof(apfstest)) && apfstest == 1) {
			sweet_log_secs = 1;
		}
	}
	PE_parse_boot_argn("ufslogsecs", &sweet_log_secs, sizeof(sweet_log_secs));
	if (sweet_log_secs == 0 || sweet_log_secs > 60) {
		sweet_log_secs = SWEET_LOG_SECS;
	}
	sweet_log_read_prev();
	if (kernel_thread_start(sweet_log_thread, NULL, &thread) == KERN_SUCCESS) {
		sweet_log_running = true;
		thread_deallocate(thread);
	}
}

/* Root device for rd=ufsroot0 (IOFindBSDRoot). */
int sweet_ufs_rootdev(dev_t *dev);

int
sweet_ufs_rootdev(dev_t *dev)
{
	if (!su.ready) {
		int error = sweet_ufs_init();
		if (error) {
			return error;
		}
	}
	*dev = su.bdev;
	return 0;
}

/* Size of the root partition in bytes (0 before sweet_ufs_init), for the "disk0" nub in IOKitBSDInit.cpp. */
uint64_t sweet_ufs_size_bytes(void);

uint64_t
sweet_ufs_size_bytes(void)
{
	return su.ready ? (su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK) : 0;
}

/* relish132: for apfs-grow, which has APFS take the room of a root file that was made larger. */
static int
sysctl_sweet_root_bytes SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint64_t bytes = sweet_ufs_size_bytes();
	return SYSCTL_OUT(req, &bytes, sizeof(bytes));
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_root_bytes, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_root_bytes, "QU", "size of the disk the root lies on (partition or root file), in bytes");

/*
 * 2026-12-07 (APFS root): byte I/O on the root device (the ufsroot partition, or the root file through its extent
 * map) for SweetAPFSDisk (iokit/Kernel/arm/SweetAPFSTest.cpp), kernel buffers only. Same path as
 * sweet_ufs_strategy, under the same lock.
 */
int sweet_ufs_root_io(uint64_t off, uint32_t count, void *kbuf, int write);
int
sweet_ufs_root_io(uint64_t off, uint32_t count, void *kbuf, int write)
{
	uint64_t part_bytes = su.rootfile ? su.rootfile_bytes : su.root_n * UFS_BLOCK;
	int error = 0;
	if (!su.ready || kbuf == NULL) {
		return ENXIO;
	}
	if (write && !su.writable) {
		return EROFS;
	}
	if (off > part_bytes || count > part_bytes - off) {
		return EINVAL;
	}
	lck_mtx_lock(&sweet_ufs_lock);
	for (uint32_t done = 0; done < count && !error;) {
		uint64_t pos = off + done;
		uint64_t lba = pos / UFS_BLOCK;
		uint32_t skip = (uint32_t)(pos % UFS_BLOCK);
		uint64_t physical_lba = su.first_block + lba;
		uint64_t extent_blocks = UINT64_MAX;
		if (su.rootfile) {
			error = sweet_ufs_rootfile_lba(lba, &physical_lba, &extent_blocks);
			if (error) {
				break;
			}
		}
		uint64_t extent_bytes = extent_blocks > UINT64_MAX / UFS_BLOCK ? UINT64_MAX : extent_blocks * UFS_BLOCK;
		uint64_t extent_room = extent_bytes > skip ? extent_bytes - skip : 0;
		uint32_t want = (uint32_t)MIN((uint64_t)MIN(count - done, BOUNCE_SIZE - skip), extent_room);
		if (want == 0) {
			error = EINVAL;
			break;
		}
		uint32_t blocks = (skip + want + UFS_BLOCK - 1) / UFS_BLOCK;
		void *bounce = (void *)(su.dma + DMA_BOUNCE);
		if (!write) {
			error = ufs_read_blocks(physical_lba, blocks);
			if (!error) {
				memcpy((char *)kbuf + done, (const char *)bounce + skip, want);
			}
		} else {
			if (skip || (want % UFS_BLOCK)) {
				error = ufs_read_blocks(physical_lba, blocks);
			}
			if (!error) {
				memcpy((char *)bounce + skip, (const char *)kbuf + done, want);
				error = ufs_write_blocks(physical_lba, blocks);
			}
		}
		done += want;
	}
	lck_mtx_unlock(&sweet_ufs_lock);
	return error;
}

void sweet_root_status(const char *fmt, ...) __printflike(1, 2);
/* 1 when the root device holds an APFS container (NX superblock magic "NXSB" at byte 32 of block 0). */
int sweet_ufs_root_is_apfs(void);
int
sweet_ufs_root_is_apfs(void)
{
	static uint8_t blk[UFS_BLOCK];
	int err = sweet_ufs_root_io(0, sizeof(blk), blk, 0);
	sweet_root_status("block 0 of ufsroot0: read %d, bytes 32-35 %02x %02x %02x %02x (%s)", err,
	    blk[32], blk[33], blk[34], blk[35], (!err && memcmp(blk + 32, "NXSB", 4) == 0) ? "APFS container" : "not APFS");
	return !err && memcmp(blk + 32, "NXSB", 4) == 0;
}
/*
 * 2026-12-07: root-lookup status that stays on screen. The other drivers keep printing while the root is looked up,
 * so a one-time line scrolls away. sweet_root_status() prints the newest step and a thread prints it again every
 * 3 s, "SWEET ROOT (Ns): ...", until bsd_init has mounted the root (sweet_root_status_done()).
 */
#include <stdarg.h>
void sweet_root_status(const char *fmt, ...) __printflike(1, 2);
void sweet_root_status_done(void);
static char sweet_root_msg[256];
static bool _Atomic sweet_root_done;
static bool sweet_root_thread_on;
static thread_t sweet_root_mount_thread;       /* the thread in IOFindBSDRoot / vfs_mountroot */
#if 1 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was !XNU_TARGET_OS_OSX) */
extern void sweet_kstack_print_thread(thread_t th, const char *tag);   /* osfmk/arm64/sweet_kstack.c */
extern int sweet_kstack_sample_running(thread_t th, const char *tag);
extern int sweet_kstack_scan_live(thread_t th, const char *tag);
extern int sweet_irq_report(thread_t th, const char *tag);
extern uint32_t sweet_apfs_io_count;   /* iokit/Kernel/arm/SweetAPFSTest.cpp */
extern uint64_t sweet_apfs_io_last;
extern thread_t volatile sweet_console_owner;
extern vm_offset_t vm_kernel_slide;
#endif
extern thread_t current_thread(void);

static bool
sweet_root_msg_has(const char *w)
{
	for (const char *p = sweet_root_msg; *p; p++) {
		const char *a = p, *b = w;
		while (*b && *a == *b) {
			a++; b++;
		}
		if (!*b) {
			return true;
		}
	}
	return false;
}

static void
sweet_root_status_thread(__unused void *arg, __unused wait_result_t wr)
{
	uint32_t secs = 0;
#if 1 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was !XNU_TARGET_OS_OSX) */
	uint32_t stuck = 0, io_prev = 0;   /* seconds with "mounting" and no disk0 I/O */
#endif
	while (!os_atomic_load(&sweet_root_done, relaxed)) {
		(void)tsleep(&sweet_root_msg, PZERO, "rootstat", hz * 3);
		if (os_atomic_load(&sweet_root_done, relaxed)) {
			break;
		}
		secs += 3;
#if 1 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was !XNU_TARGET_OS_OSX) */
		/*
		 * 2026-12-07: once the mount has made no disk0 I/O for 6 s, sample where the mount thread is running
		 * (IPI to the other CPUs) every 3 s. After 18 s stuck the console is frozen to this thread, the samples are printed once more as the
		 * final screen, and this thread stops: the text stays on screen for a photo.
		 */
		if (sweet_root_msg_has("mounting") && sweet_apfs_io_count == io_prev) {
			stuck += 3;
		} else {
			stuck = 0;
		}
		io_prev = sweet_apfs_io_count;
		if (stuck >= 6) {
			sweet_kstack_sample_running(sweet_root_mount_thread, "SWEET PC");
			sweet_irq_report(sweet_root_mount_thread, "SWEET IRQPC");
		}
		if (stuck >= 18) {
			sweet_console_owner = current_thread();
			printf("\n\n==== SWEET ROOT HALT: APFS root mount stuck; screen frozen, photo this ====\n");
			printf("SWEET ROOT: %s [disk0 io %u, last block %llu] slide 0x%lx\n", sweet_root_msg,
			    sweet_apfs_io_count, sweet_apfs_io_last, (unsigned long)vm_kernel_slide);
			sweet_kstack_print_thread(sweet_root_mount_thread, "SWEET ROOT saved");
			for (int i = 0; i < 3; i++) {
				sweet_kstack_sample_running(sweet_root_mount_thread, "SWEET PC final");
				sweet_irq_report(sweet_root_mount_thread, "SWEET IRQPC final");
				delay(300000);
			}
			printf("==== SWEET ROOT HALT (end) ====\n");
			return;
		}
		printf("SWEET ROOT (%us): %s [disk0 io %u, last block %llu]\n", secs, sweet_root_msg,
		    sweet_apfs_io_count, sweet_apfs_io_last);
#else
		printf("SWEET ROOT (%us): %s\n", secs, sweet_root_msg);
#endif
	}
}

void
sweet_root_status(const char *fmt, ...)
{
	char line[sizeof(sweet_root_msg)];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	strlcpy(sweet_root_msg, line, sizeof(sweet_root_msg));
	printf("SWEET ROOT: %s\n", line);
	if (!sweet_root_thread_on && !os_atomic_load(&sweet_root_done, relaxed)) {
		thread_t t;
		sweet_root_thread_on = true;
		sweet_root_mount_thread = current_thread();
		if (kernel_thread_start(sweet_root_status_thread, NULL, &t) == KERN_SUCCESS) {
			thread_deallocate(t);
		}
	}
}

void
sweet_root_status_done(void)
{
	os_atomic_store(&sweet_root_done, true, relaxed);
#if 1 /* 2026-12-08: macOS on SWEET roots on APFS like iOS (was !XNU_TARGET_OS_OSX) */
	sweet_console_owner = NULL;      /* unfreeze if the mount finished after the halt screen */
#endif
	wakeup(&sweet_root_msg);
	printf("SWEET ROOT: mounted (%s)\n", sweet_root_msg);
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

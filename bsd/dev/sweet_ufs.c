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
	ucd->cmd[2] = su.lun;
	ucd->cmd[3] = ++su.tag;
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
	ucd->cmd[3] = ++su.tag;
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
	uint64_t part_bytes = su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK;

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
		*o = (su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK) / su.secsize;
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
	uint64_t bytes = su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK;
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
	su.ready = true;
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
	    su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK, su.secsize, su.writable);
#else
	sweet_media_publish("ufsroot0", su.bmajor, 0,
	    su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK, su.secsize, su.writable);
	sweet_apfs_test_start();
#endif
	printf("SWEET UFS: \"%s\" on LUN %u: first block 0x%llx, %llu MiB%s, %s, DMA at 0x%llx\n",
	    want, su.lun, su.first_block, (su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK) >> 20,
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

struct sweet_log_header {
	char magic[8];
	uint32_t version, size;
	uint64_t total, seq;
};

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
			struct sweet_log_header h = {
				.magic = { 'S', 'W', 'E', 'E', 'T', 'L', 'O', 'G' },
				.version = 1, .size = SWEET_LOG_SIZE, .total = total, .seq = ++sweet_log_wr_seq,
			};
			bzero(bounce, UFS_BLOCK);
			memcpy(bounce, &h, sizeof(h));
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
	return su.ready ? (su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK) : 0;
}

/*
 * 2026-12-07 (APFS root): byte I/O on the root device (the ufsroot partition, or the root file through its extent
 * map) for SweetAPFSDisk (iokit/Kernel/arm/SweetAPFSTest.cpp), kernel buffers only. Same path as
 * sweet_ufs_strategy, under the same lock.
 */
int sweet_ufs_root_io(uint64_t off, uint32_t count, void *kbuf, int write);
int
sweet_ufs_root_io(uint64_t off, uint32_t count, void *kbuf, int write)
{
	uint64_t part_bytes = su.rootfile ? su.rootfile_bytes : su.nblocks * UFS_BLOCK;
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

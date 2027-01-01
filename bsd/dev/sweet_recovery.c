/*
 * sweet_recovery: iOS's kernel as a small recovery system (boot-arg sweetrecovery=1; the boot menu's Recovery button adds it). Instead of iOS's root it
 * mounts a RAM disk that build.sh put into the device tree (/sweet-recovery "image", made by relish-userland/recovery), whose /sbin/launchd is our own
 * static program. iOS's disk is there as /dev/ufsroot0 (HFS+) or, asked for, as APFS volumes. Nothing of Apple's is in it.
 *
 *   /dev/recovery   write at an offset: pixels of the panel (32 bits, the rows as RECOVERY_INFO says)
 *                   read: struct recovery_event, one or more; waits up to the time set with RECOVERY_WAIT, then returns 0 bytes
 *   kern.sweet_next_start   1: the boot menu goes straight to recovery at the next start, once (also from a running iOS)
 *
 * 2026-12-31. MIT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/ioccom.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/vm_map.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <vm/vm_kern_xnu.h>

struct recovery_event {
	uint32_t type;                  /* 0 key (a: 0 power, 1 volume up, 2 volume down), 1 finger (a: which; x, y in panel pixels) */
	uint32_t a, down;
	int32_t x, y;
};
struct recovery_info {
	uint32_t width, height, rowbytes, version;
	char board[32];
	int32_t disk;                   /* errno of iOS's disk; 0: /dev/ufsroot0 is there */
	int32_t apfs;                   /* 1: it holds an APFS container (RECOVERY_APFS makes its volumes appear) */
	uint64_t disk_bytes;
};
struct recovery_apfs {
	int32_t error;
	char name[60];                  /* the root volume, "disk1s1"; or why not */
};
#define RECOVERY_INFO   _IOR('R', 1, struct recovery_info)
#define RECOVERY_WAIT   _IOW('R', 2, uint32_t)          /* milliseconds */
#define RECOVERY_APFS   _IOR('R', 3, struct recovery_apfs)

extern vm_offset_t ml_io_map_wcomb(vm_offset_t, vm_size_t);
extern dev_t mdevadd(int devid, uint64_t base, unsigned int size, int phys);
extern int sweet_ufs_rootdev(dev_t *dev);
extern int sweet_ufs_root_is_apfs(void);
extern uint64_t sweet_ufs_size_bytes(void);
extern int sweet_ufs_menu_block(int write, void *block);
extern int sweet_apfs_find_root(dev_t *dev, char *name, size_t size, const char **why);        /* IOKitBSDInit.cpp */
extern void sweet_bootpic_stop(void);
extern int sweet_console_muted;          /* video_console.c */
bool sweet_recovery_on(void);
int sweet_recovery_rootdev(dev_t *dev);
void sweet_recovery_event(uint32_t type, uint32_t a, uint32_t down, int32_t x, int32_t y);

static LCK_GRP_DECLARE(rec_grp, "sweet_recovery");
static LCK_MTX_DECLARE(rec_mtx, &rec_grp);
static struct recovery_event rec_q[64];
static unsigned rec_head, rec_tail;
static uint32_t rec_wait_ms = 100;
static int rec_disk = ENXIO, rec_apfs;
static PE_Video rec_video;
static vm_offset_t rec_pixels;

bool
sweet_recovery_on(void)
{
	static int on = -1;
	if (on < 0) {
		uint32_t v = 0;
		(void)PE_parse_boot_argn("sweetrecovery", &v, sizeof(v));
		on = v == 1;
	}
	return on;
}

/* from the key and touch threads */
void
sweet_recovery_event(uint32_t type, uint32_t a, uint32_t down, int32_t x, int32_t y)
{
	if (!sweet_recovery_on()) {
		return;
	}
	lck_mtx_lock(&rec_mtx);
	if (rec_head - rec_tail == sizeof(rec_q) / sizeof(rec_q[0])) {
		rec_tail++;                     /* full: the oldest goes */
	}
	rec_q[rec_head++ % (sizeof(rec_q) / sizeof(rec_q[0]))] = (struct recovery_event){ type, a, down, x, y };
	wakeup(&rec_q);
	lck_mtx_unlock(&rec_mtx);
}

static int
rec_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return kauth_cred_issuser(kauth_cred_get()) ? 0 : EPERM;
}

static int
rec_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static int
rec_read(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	int error = 0;
	bool waited = false;
	lck_mtx_lock(&rec_mtx);
	for (;;) {
		while (rec_tail != rec_head && uio_resid(uio) >= (user_ssize_t)sizeof(rec_q[0]) && !error) {
			struct recovery_event e = rec_q[rec_tail++ % (sizeof(rec_q) / sizeof(rec_q[0]))];
			lck_mtx_unlock(&rec_mtx);
			error = uiomove((caddr_t)&e, sizeof(e), uio);
			lck_mtx_lock(&rec_mtx);
			waited = true;
		}
		if (error || waited || rec_wait_ms == 0) {
			break;
		}
		struct timespec ts = { rec_wait_ms / 1000, (rec_wait_ms % 1000) * 1000000 };
		error = msleep(&rec_q, &rec_mtx, PWAIT | PCATCH, "recovery", &ts);
		if (error == EWOULDBLOCK) {
			error = 0;
		}
		waited = rec_tail == rec_head;
	}
	lck_mtx_unlock(&rec_mtx);
	return error;
}

static int
rec_write(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	const uint64_t size = (uint64_t)rec_video.v_rowBytes * rec_video.v_height;
	const int64_t at = uio_offset(uio);
	const int64_t n = uio_resid(uio);
	if (rec_pixels == 0) {
		return ENXIO;
	}
	if (at < 0 || n < 0 || (uint64_t)at > size || (uint64_t)n > size - (uint64_t)at || ((at | n) & 3)) {
		return EINVAL;
	}
	sweet_console_muted = 1;                /* the kernel's text was wanted until here; a panic shows it again */
	return uiomove((caddr_t)(uintptr_t)(rec_pixels + (uint64_t)at), (int)n, uio);
}

static int
rec_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int flag, __unused struct proc *p)
{
	if (cmd == RECOVERY_INFO) {
		struct recovery_info *i = (struct recovery_info *)(void *)data;
		bzero(i, sizeof(*i));
		i->width = (uint32_t)rec_video.v_width;
		i->height = (uint32_t)rec_video.v_height;
		i->rowbytes = (uint32_t)rec_video.v_rowBytes;
		i->version = 1;
		i->disk = rec_disk;
		i->apfs = rec_apfs;
		i->disk_bytes = rec_disk ? 0 : sweet_ufs_size_bytes();
		DTEntry b;
		const void *name = NULL;
		unsigned n = 0;
		if (SecureDTLookupEntry(NULL, "/sweet-board", &b) == kSuccess && SecureDTGetProperty(b, "board", &name, &n) == kSuccess && n > 0) {
			strlcpy(i->board, (const char *)name, MIN(sizeof(i->board), n + 1));
		} else {
			strlcpy(i->board, "guacamole", sizeof(i->board));
		}
		return 0;
	}
	if (cmd == RECOVERY_WAIT) {
		rec_wait_ms = MIN(*(uint32_t *)(void *)data, 60000);
		return 0;
	}
	if (cmd == RECOVERY_APFS) {
		struct recovery_apfs *a = (struct recovery_apfs *)(void *)data;
		static struct recovery_apfs known;
		static bool asked;
		if (!asked) {                   /* the container can be published once only */
			const char *why = "not APFS";
			dev_t d;
			asked = true;
			known.error = rec_disk ? rec_disk : !rec_apfs ? EINVAL : sweet_apfs_find_root(&d, known.name, sizeof(known.name), &why);
			if (known.error) {
				strlcpy(known.name, why, sizeof(known.name));
			}
			printf("SWEET RECOVERY: APFS: %s (%d)\n", known.name, known.error);
		}
		*a = known;
		return 0;
	}
	return ENOTTY;
}

static const struct cdevsw rec_cdevsw = {
	.d_open = rec_open,
	.d_close = rec_close,
	.d_read = rec_read,
	.d_write = rec_write,
	.d_ioctl = rec_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_ttys = NULL,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type = 0,
};

/*
 * The image: "SWRECOV1", u32 its size, u32 pieces, then for each u32 offset, u32 length; then the pieces' bytes, in that order. What no piece covers is zero.
 */
static int
rec_unpack(vm_offset_t *va_out, uint32_t *size_out)
{
	DTEntry node;
	const void *v = NULL;
	unsigned n = 0;
	if (SecureDTLookupEntry(NULL, "/sweet-recovery", &node) != kSuccess || SecureDTGetProperty(node, "image", &v, &n) != kSuccess || n < 16 ||
	    memcmp(v, "SWRECOV1", 8) != 0) {
		printf("SWEET RECOVERY: this boot image has none\n");
		return ENOENT;
	}
	const uint8_t *p = v;
	uint32_t size, pieces;
	memcpy(&size, p + 8, 4);
	memcpy(&pieces, p + 12, 4);
	if (size == 0 || size > (64u << 20) || (size & PAGE_MASK) || pieces > (n - 16) / 8) {
		return EINVAL;
	}
	vm_offset_t va = 0;
	if (kmem_alloc(kernel_map, &va, size, KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ENOMEM;
	}
	uint64_t from = 16 + 8ull * pieces;
	for (uint32_t i = 0; i < pieces; i++) {
		uint32_t at, len;
		memcpy(&at, p + 16 + 8 * i, 4);
		memcpy(&len, p + 20 + 8 * i, 4);
		if (at > size || len > size - at || len > n - from) {
			printf("SWEET RECOVERY: the image is damaged (piece %u)\n", i);
			return EINVAL;
		}
		memcpy((void *)(va + at), p + from, len);
		from += len;
	}
	*va_out = va;
	*size_out = size;
	return 0;
}

/* IOFindBSDRoot, in place of iOS's root */
int
sweet_recovery_rootdev(dev_t *dev)
{
	vm_offset_t va;
	uint32_t size;
	dev_t ios;
	int error = rec_unpack(&va, &size);
	if (error) {
		return error;
	}
	PE_current_console(&rec_video);         /* v_baseAddr is physical */
	if (rec_video.v_baseAddr != 0 && rec_video.v_rowBytes >= rec_video.v_width * 4) {
		rec_pixels = ml_io_map_wcomb((vm_offset_t)rec_video.v_baseAddr, (vm_size_t)round_page_64((uint64_t)rec_video.v_rowBytes * rec_video.v_height));
	}
	/* iOS's disk, the keys and the touch screen: all start with the disk's driver. Without the disk there is still a recovery, without touch */
	rec_disk = sweet_ufs_rootdev(&ios);
	rec_apfs = rec_disk == 0 && sweet_ufs_root_is_apfs();
	const int major = cdevsw_add(-1, &rec_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "recovery") == NULL) {
		return ENXIO;
	}
	*dev = mdevadd(-1, (uint64_t)va >> 12, size >> 12, 0);
	sweet_bootpic_stop();
	printf("SWEET RECOVERY: root on a RAM disk of %u KiB; iOS's disk: %d%s; screen %lux%lu\n", size >> 10, rec_disk, rec_apfs ? " (APFS)" : "",
	    rec_video.v_width, rec_video.v_height);
	return 0;
}

/* the boot menu's memory (relish-shim/shim/shim.c): bytes 20-22 "RC" and 0xad mean recovery, once */
static int
sysctl_sweet_next_start SYSCTL_HANDLER_ARGS
{
	static LCK_MTX_DECLARE(m, &rec_grp);
	static uint8_t block[4096];
	lck_mtx_lock(&m);
	int error = sweet_ufs_menu_block(0, block);
	const bool set = !error && block[20] == 'R' && block[21] == 'C' && block[22] == (uint8_t)~'R';
	int v = error ? -error : set;
	lck_mtx_unlock(&m);
	int e = sysctl_handle_int(oidp, &v, 0, req);
	if (e || !req->newptr) {
		return e;
	}
	if (v != 0 && v != 1) {
		return EINVAL;
	}
	lck_mtx_lock(&m);
	error = sweet_ufs_menu_block(0, block);
	if (!error) {
		block[20] = v ? 'R' : 0;
		block[21] = v ? 'C' : 0;
		block[22] = v ? (uint8_t)~'R' : 0;
		error = sweet_ufs_menu_block(1, block);
	}
	lck_mtx_unlock(&m);
	printf("SWEET RECOVERY: next start %s: %d\n", v ? "in recovery" : "as usual", error);
	return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_next_start, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_next_start, "I",
    "1: the next start goes to recovery, once; negative: errno of the boot menu's memory");
#endif /* ARM64_BOARD_CONFIG_SWEET */

/*
 * /dev/sweetbootb: the partition boot_b, and no other, for the Relish app's updates (relish-userland ios/settings/relish-update.c). Root only,
 * one opener at a time. Reads and writes are whole 4 KiB blocks, up to 1 MiB each, at the offset of pread/pwrite.
 *
 * The first block takes only an Android boot image's header, or zeros: the writer clears it first, writes the rest, reads it all back and writes the
 * header last. A phone that goes off halfway then has no boot image there, which the bootloader sees at once, instead of half of one.
 * sysctl kern.sweet_bootb_size: the partition's size in bytes (0: not there). Needs ufsrw=1 like every other write. 2026-12-28. MIT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <kern/locks.h>
#include <kern/startup.h>
#include <libkern/OSAtomic.h>
#include <libkern/libkern.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/malloc.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern int sweet_ufs_bootb(int op, uint64_t offset, uint32_t size, void *buf, uint64_t *bytes_out);

#define BLOCK   4096u
#define MOST    (1u << 20)

static SInt32 bootb_open_count;
static bool bootb_written;

static int
bootb_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	if (!OSCompareAndSwap(0, 1, (volatile UInt32 *)&bootb_open_count)) {
		return EBUSY;
	}
	bootb_written = false;
	return 0;
}

static int
bootb_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	const int error = bootb_written ? sweet_ufs_bootb(3, 0, 0, NULL, NULL) : 0;

	OSCompareAndSwap(1, 0, (volatile UInt32 *)&bootb_open_count);
	return error;
}

/* what of the request can be done: whole blocks inside the partition */
static int
bootb_range(struct uio *uio, uint64_t *at, uint32_t *n)
{
	uint64_t bytes = 0;
	const int64_t offset = uio_offset(uio);
	const int64_t left = uio_resid(uio);
	const int error = sweet_ufs_bootb(0, 0, 0, NULL, &bytes);

	if (error != 0) {
		return error;
	}
	if (offset < 0 || offset % BLOCK != 0 || left < 0 || left % BLOCK != 0) {
		return EINVAL;
	}
	*at = (uint64_t)offset;
	*n = left > MOST ? MOST : (uint32_t)left;
	if (*at >= bytes) {
		*n = 0;
	} else if (*n > bytes - *at) {
		*n = (uint32_t)(bytes - *at);
	}
	return 0;
}

static int
bootb_read(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	uint64_t at = 0;
	uint32_t n = 0;
	void *b = NULL;
	int error = bootb_range(uio, &at, &n);

	if (error != 0 || n == 0) {
		return error;
	}
	if ((b = kalloc_data(n, Z_WAITOK)) == NULL) {
		return ENOMEM;
	}
	if ((error = sweet_ufs_bootb(1, at, n, b, NULL)) == 0) {
		error = uiomove(b, (int)n, uio);
	}
	kfree_data(b, n);
	return error;
}

static int
bootb_write(__unused dev_t dev, struct uio *uio, __unused int flag)
{
	uint64_t at = 0;
	uint32_t n = 0;
	int error = bootb_range(uio, &at, &n);

	if (error != 0) {
		return error;
	}
	if (n == 0) {
		return uio_resid(uio) == 0 ? 0 : ENOSPC;
	}
	uint8_t *b = kalloc_data(n, Z_WAITOK);

	if (b == NULL) {
		return ENOMEM;
	}
	error = uiomove((caddr_t)b, (int)n, uio);
	if (error == 0 && at == 0 && memcmp(b, "ANDROID!", 8) != 0) {
		for (uint32_t i = 0; i < BLOCK && error == 0; i++) {
			error = b[i] != 0 ? EFTYPE : 0;
		}
	}
	if (error == 0) {
		bootb_written = true;
		error = sweet_ufs_bootb(2, at, n, b, NULL);
	}
	kfree_data(b, n);
	return error;
}

static const struct cdevsw bootb_cdevsw = {
	.d_open = bootb_open,
	.d_close = bootb_close,
	.d_read = bootb_read,
	.d_write = bootb_write,
	.d_ioctl = eno_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
};

static int
sysctl_sweet_bootb_size SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint64_t bytes = 0;

	if (sweet_ufs_bootb(0, 0, 0, NULL, &bytes) != 0) {
		bytes = 0;
	}
	return SYSCTL_OUT(req, &bytes, sizeof(bytes));
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_bootb_size, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_sweet_bootb_size, "QU", "size of boot_b in bytes; it can be written through /dev/sweetbootb");

void sweet_bootb_init(void);

void
sweet_bootb_init(void)
{
	const int major = cdevsw_add(-1, &bootb_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "sweetbootb") == NULL) {
		printf("SWEET BOOTB: no /dev/sweetbootb\n");
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

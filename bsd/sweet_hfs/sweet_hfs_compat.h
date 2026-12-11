/*
 * Compile Apple's HFS kext sources inside SWEET the way the kext is built:
 * with the kext (KPI) view of the kernel headers, and with only HFS's own
 * kext-config.h deciding features. The kernel's -DCONFIG_* options are not
 * visible to a kext build, so the ones HFS tests are cleared first. SWEET
 * has no AppleKeyStore, so content protection stays off.
 */
#ifndef SWEET_HFS_COMPAT_H
#define SWEET_HFS_COMPAT_H
#define SWEET_HFS_BUILTIN 1
#include <sys/types.h>
#include <sys/vnode.h>
#include <sys/errno.h>
#undef BSD_KERNEL_PRIVATE
#undef XNU_KERNEL_PRIVATE
#undef CONFIG_PROTECT
#undef CONFIG_SEARCHFS
#undef CONFIG_HFS_DIRLINK
#undef CONFIG_SECLUDED_RENAME
#undef CONFIG_MACF
#undef CONFIG_HFS_RBTREE
#undef QUOTA
#undef NAMEDSTREAMS
#undef FIFO
#undef HFS_COMPRESSION
#include "core/kext-config.h"

/* The iPhone HFS configuration enables content protection, but this kernel
 * has no AppleKeyStore service. Keep the HFS protection implementation out
 * of the built-in SWEET variant. */
#undef CONFIG_PROTECT

/* XNU 12377 no longer exports this HFS snapshot hook; SWEET has no
 * snapshot service, so preserve the legacy HFS call sites as a no-op. */
static inline int
nspace_snapshot_event(struct vnode *vp, time_t ctime, uint64_t op_type, void *arg)
{
	(void)vp;
	(void)ctime;
	(void)op_type;
	(void)arg;
	return 0;
}

/* The namespace resolver was removed from this XNU build. */
static inline int
resolve_nspace_item(struct vnode *vp, uint64_t op_type)
{
	(void)vp;
	(void)op_type;
	return ENOTSUP;
}

/*
 * XNU 12377 fortifies bcopy/memcpy/memmove with the MEMBER size of the
 * destination (__builtin_dynamic_object_size(ptr, 1)). HFS copies whole
 * on-disk records through their first member, e.g. 32 bytes of Finder info
 * through the 16-byte userInfo of HFSPlusCatalogFolder (buildrecord ->
 * "string operation caused an overflow" on the first cat_create). The HFS
 * kext is not built that way; check against the whole object instead.
 */
#include <sys/systm.h>
#include <string.h>
#define bcopy(src, dst, n)      __nochk_bcopy((src), (dst), (n))
#define memcpy(dst, src, n)     __nochk_memcpy((dst), (src), (n))
#define memmove(dst, src, n)    __nochk_memmove((dst), (src), (n))

/* Built in, not a loadable kext (see sweet_hfs_iokit.c). */
#define OSKextGetCurrentLoadTag sweet_hfs_current_load_tag
#endif

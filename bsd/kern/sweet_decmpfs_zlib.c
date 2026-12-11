/*
 * SWEET: built-in decmpfs decompressors for the zlib compression types (3 and 4).
 *
 * On Apple systems the AppleFSCompressionTypeZlib kext registers these; SWEET has no kexts. The iOS 26
 * root image (tools/mkios26root-mac.sh, built with macOS tar onto HFS+) keeps the IPSW's transparent
 * compression: 181,932 type-3 and 16,392 type-4 files. Without a decompressor every read of them failed
 * ("decmp_get_func: tried to access a compressed file of unregistered type 3") and boot looped.
 *
 * Formats (as written by AppleFSCompression / ditto --hfsCompression):
 *  type 3: com.apple.decmpfs = 16-byte header + payload. Payload byte 0 with low nibble 0xF: the rest is the
 *          raw data. Otherwise the payload is one zlib stream of the whole file.
 *  type 4: data in the resource fork (com.apple.ResourceFork):
 *          0x000 u32 BE data offset (0x100), map offset, data length, map length
 *          0x100 u32 BE length of the resource that follows
 *          0x104 u32 LE block count n
 *          0x108 n x { u32 LE offset (from 0x104), u32 LE size }
 *          each block inflates to 64 KiB (the last one to the remainder); a block whose first byte is 0xFF
 *          holds raw data after that byte.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <sys/xattr.h>
#include <sys/uio.h>
#include <sys/errno.h>
#include <sys/decmpfs.h>
#include <libkern/OSByteOrder.h>
#include <libkern/zlib.h>
#include <kern/kalloc.h>

#if FS_COMPRESSION && defined(ARM64_BOARD_CONFIG_SWEET)

#define SWEET_CMP_ZLIB_XATTR    3
#define SWEET_CMP_ZLIB_RSRC     4
#define SWEET_ZBLOCK            0x10000u
#define SWEET_RSRC_BASE         0x104u
#define SWEET_RSRC_MAX_BLOCKS   (1u << 20)      /* 64 GiB of data: anything larger is corrupt */

/* zlib allocator: remember the size in front of the block for kfree_data */
static voidpf
sweet_zalloc(__unused voidpf opaque, uInt items, uInt size)
{
	size_t n = (size_t)items * size + 16;
	char *p = kalloc_data(n, Z_WAITOK | Z_ZERO);
	if (p == NULL) {
		return NULL;
	}
	*(size_t *)p = n;
	return p + 16;
}

static void
sweet_zfree(__unused voidpf opaque, voidpf ptr)
{
	if (ptr != NULL) {
		char *p = (char *)ptr - 16;
		kfree_data(p, *(size_t *)p);
	}
}

/* Inflate src into dst; returns the number of bytes produced or -1. */
static int64_t
sweet_inflate(const void *src, size_t srclen, void *dst, size_t dstlen)
{
	z_stream zs;
	bzero(&zs, sizeof(zs));
	zs.zalloc = sweet_zalloc;
	zs.zfree = sweet_zfree;
	zs.next_in = (Bytef *)(uintptr_t)src;
	zs.avail_in = (uInt)srclen;
	zs.next_out = dst;
	zs.avail_out = (uInt)dstlen;
	if (inflateInit(&zs) != Z_OK) {
		return -1;
	}
	int r = inflate(&zs, Z_FINISH);
	int64_t out = (int64_t)zs.total_out;
	inflateEnd(&zs);
	return (r == Z_STREAM_END || r == Z_OK || r == Z_BUF_ERROR) ? out : -1;
}

/* Copy src[0..len) of the uncompressed stream, which starts at file position src_pos, into the part of the
 * vectors covering [offset, offset+size). */
static void
sweet_copy_out(const char *src, uint64_t src_pos, uint64_t len, off_t offset, user_ssize_t size,
    int nvec, decmpfs_vector *vec)
{
	uint64_t pos = (uint64_t)offset;
	for (int i = 0; i < nvec && pos < (uint64_t)offset + (uint64_t)size; i++) {
		uint64_t vlen = MIN((uint64_t)vec[i].size, (uint64_t)offset + (uint64_t)size - pos);
		uint64_t lo = MAX(pos, src_pos), hi = MIN(pos + vlen, src_pos + len);
		if (lo < hi) {
			memcpy((char *)vec[i].buf + (lo - pos), src + (lo - src_pos), (size_t)(hi - lo));
		}
		pos += vlen;
	}
}

static int
sweet_validate_type3(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr)
{
	return hdr->attr_size > sizeof(decmpfs_disk_header) ? 0 : EINVAL;
}

static int
sweet_fetch_type3(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr, off_t offset,
    user_ssize_t size, int nvec, decmpfs_vector *vec, uint64_t *bytes_read)
{
	uint64_t usize = hdr->uncompressed_size;
	size_t plen = hdr->attr_size - sizeof(decmpfs_disk_header);
	const unsigned char *payload = hdr->attr_bytes;
	int err = 0;

	if (offset < 0 || (uint64_t)offset >= usize) {
		*bytes_read = 0;
		return 0;
	}
	size = (user_ssize_t)MIN((uint64_t)size, usize - (uint64_t)offset);

	if ((payload[0] & 0x0f) == 0x0f) {
		if (plen - 1 < usize) {
			return EINVAL;
		}
		sweet_copy_out((const char *)payload + 1, 0, usize, offset, size, nvec, vec);
	} else {
		char *buf = kalloc_data((vm_size_t)usize, Z_WAITOK);
		if (buf == NULL) {
			return ENOMEM;
		}
		int64_t got = sweet_inflate(payload, plen, buf, (size_t)usize);
		if (got != (int64_t)usize) {
			err = EIO;
		} else {
			sweet_copy_out(buf, 0, usize, offset, size, nvec, vec);
		}
		kfree_data(buf, (vm_size_t)usize);
	}
	if (err == 0) {
		*bytes_read = (uint64_t)size;
	}
	return err;
}

static int
sweet_rsrc_read(vnode_t vp, vfs_context_t ctx, uint64_t off, void *buf, size_t len)
{
	uio_t uio = uio_create(1, (off_t)off, UIO_SYSSPACE, UIO_READ);
	if (uio == NULL) {
		return ENOMEM;
	}
	uio_addiov(uio, CAST_USER_ADDR_T(buf), (user_size_t)len);
	size_t got = 0;
	int err = vn_getxattr(vp, XATTR_RESOURCEFORK_NAME, uio, &got, XATTR_NOSECURITY, ctx);
	if (err == 0 && uio_resid(uio) != 0) {
		err = EIO;
	}
	uio_free(uio);
	return err;
}

static int
sweet_validate_type4(__unused vnode_t vp, __unused vfs_context_t ctx, __unused decmpfs_header *hdr)
{
	return 0;
}

static void
sweet_adjust_type4(__unused vnode_t vp, __unused vfs_context_t ctx, decmpfs_header *hdr, off_t *offset,
    user_ssize_t *size)
{
	/* whole 64 KiB blocks: each fetch inflates every block it touches anyway */
	uint64_t start = (uint64_t)*offset & ~(uint64_t)(SWEET_ZBLOCK - 1);
	uint64_t end = ((uint64_t)*offset + (uint64_t)*size + SWEET_ZBLOCK - 1) & ~(uint64_t)(SWEET_ZBLOCK - 1);
	end = MIN(end, hdr->uncompressed_size);
	if (end > start) {
		*offset = (off_t)start;
		*size = (user_ssize_t)(end - start);
	}
}

static int
sweet_fetch_type4(vnode_t vp, vfs_context_t ctx, decmpfs_header *hdr, off_t offset, user_ssize_t size,
    int nvec, decmpfs_vector *vec, uint64_t *bytes_read)
{
	uint64_t usize = hdr->uncompressed_size;
	uint32_t nblocks_le;
	int err;

	if (offset < 0 || (uint64_t)offset >= usize) {
		*bytes_read = 0;
		return 0;
	}
	size = (user_ssize_t)MIN((uint64_t)size, usize - (uint64_t)offset);

	err = sweet_rsrc_read(vp, ctx, SWEET_RSRC_BASE, &nblocks_le, sizeof(nblocks_le));
	if (err) {
		return err;
	}
	uint32_t nblocks = OSSwapLittleToHostInt32(nblocks_le);
	if (nblocks == 0 || nblocks > SWEET_RSRC_MAX_BLOCKS ||
	    (uint64_t)nblocks * SWEET_ZBLOCK < usize) {
		return EINVAL;
	}

	uint32_t first = (uint32_t)((uint64_t)offset / SWEET_ZBLOCK);
	uint32_t last = (uint32_t)(((uint64_t)offset + (uint64_t)size - 1) / SWEET_ZBLOCK);
	uint32_t count = last - first + 1;
	uint32_t *table = kalloc_data(count * 8u, Z_WAITOK);
	char *out = kalloc_data(SWEET_ZBLOCK, Z_WAITOK);
	char *in = NULL;
	size_t in_cap = 0;
	if (table == NULL || out == NULL) {
		err = ENOMEM;
		goto done;
	}
	err = sweet_rsrc_read(vp, ctx, SWEET_RSRC_BASE + 4 + 8ull * first, table, count * 8u);
	if (err) {
		goto done;
	}
	for (uint32_t b = 0; b < count; b++) {
		uint32_t boff = OSSwapLittleToHostInt32(table[2 * b]);
		uint32_t bsize = OSSwapLittleToHostInt32(table[2 * b + 1]);
		uint64_t bpos = (uint64_t)(first + b) * SWEET_ZBLOCK;
		uint64_t blen = MIN((uint64_t)SWEET_ZBLOCK, usize - bpos);
		if (bsize == 0 || bsize > 2 * SWEET_ZBLOCK) {
			err = EINVAL;
			goto done;
		}
		if (bsize > in_cap) {
			if (in != NULL) {
				kfree_data(in, in_cap);
			}
			in_cap = bsize;
			in = kalloc_data(in_cap, Z_WAITOK);
			if (in == NULL) {
				in_cap = 0;
				err = ENOMEM;
				goto done;
			}
		}
		err = sweet_rsrc_read(vp, ctx, SWEET_RSRC_BASE + (uint64_t)boff, in, bsize);
		if (err) {
			goto done;
		}
		if ((unsigned char)in[0] == 0xff) {
			if (bsize - 1 < blen) {
				err = EINVAL;
				goto done;
			}
			memcpy(out, in + 1, (size_t)blen);
		} else if (sweet_inflate(in, bsize, out, (size_t)blen) != (int64_t)blen) {
			err = EIO;
			goto done;
		}
		sweet_copy_out(out, bpos, blen, offset, size, nvec, vec);
	}
	*bytes_read = (uint64_t)size;
done:
	if (in != NULL) {
		kfree_data(in, in_cap);
	}
	if (out != NULL) {
		kfree_data(out, SWEET_ZBLOCK);
	}
	if (table != NULL) {
		kfree_data(table, count * 8u);
	}
	return err;
}

static const decmpfs_registration sweet_zlib_xattr_reg = {
	.decmpfs_registration = DECMPFS_REGISTRATION_VERSION,
	.validate = sweet_validate_type3,
	.adjust_fetch = NULL,
	.fetch = sweet_fetch_type3,
	.free_data = NULL,
	.get_flags = NULL,
};

static const decmpfs_registration sweet_zlib_rsrc_reg = {
	.decmpfs_registration = DECMPFS_REGISTRATION_VERSION,
	.validate = sweet_validate_type4,
	.adjust_fetch = sweet_adjust_type4,
	.fetch = sweet_fetch_type4,
	.free_data = NULL,
	.get_flags = NULL,
};

void sweet_decmpfs_zlib_init(void);

void
sweet_decmpfs_zlib_init(void)
{
	int e3 = register_decmpfs_decompressor(SWEET_CMP_ZLIB_XATTR, &sweet_zlib_xattr_reg);
	int e4 = register_decmpfs_decompressor(SWEET_CMP_ZLIB_RSRC, &sweet_zlib_rsrc_reg);
	printf("SWEET decmpfs: built-in zlib decompressors for types 3/4 (%d/%d)\n", e3, e4);
}

#endif /* FS_COMPRESSION && ARM64_BOARD_CONFIG_SWEET */

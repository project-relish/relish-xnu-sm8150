/*
 * The phone's own Wi-Fi address, as Android has it. OnePlus writes it at the factory into the file wlan_mac.bin of the partition "persist"
 * ("Intf0MacAddress=" and 12 hex digits), and Android's Wi-Fi driver takes it from there; the radio's own memory has none.
 *
 * sysctl kern.sweet_wifi_mac gives it as aa:bb:cc:dd:ee:ff, or "" when there is none, to root only: wland asks for it once a boot
 * (relish-userland, wland/wifimac.h). Read only, nothing is written, and it is not logged: it says which phone this is.
 *
 * persist is ext4. The file is smaller than a block, so it begins one: every block that begins with the file's first word is looked at. The defaults in
 * Qualcomm's configuration files (00:0a:f5:...) stand in the middle of theirs and are left out by their address as well. 2026-12-28. MIT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/param.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern int sweet_ufs_read_partition(const char *part, uint64_t offset, uint32_t size, void **buf_out);
extern int sweet_ufs_partition_size_bytes(const char *part, uint64_t *bytes_out);
extern void sweet_ufs_free_partition_buffer(void *buffer, uint32_t size);

#define BLOCK   4096u
#define CHUNK   (1u << 20)

static LCK_GRP_DECLARE(wifimac_group, "sweet-wifimac");
static LCK_MTX_DECLARE(wifimac_lock, &wifimac_group);
static bool wifimac_looked;
static char wifimac[18];

static int
hex(uint8_t c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static bool
wifimac_in_block(const uint8_t *b, char out[18])
{
	static const char key[] = "Intf0MacAddress=";
	uint8_t m[6];

	if (memcmp(b, key, sizeof(key) - 1) != 0) {
		return false;
	}
	b += sizeof(key) - 1;
	for (int i = 0; i < 6; i++) {
		const int h = hex(b[2 * i]), l = hex(b[2 * i + 1]);

		if (h < 0 || l < 0) {
			return false;
		}
		m[i] = (uint8_t)(h << 4 | l);
	}
	/* one address, given by a maker, and not Qualcomm's example */
	if ((m[0] & 3) != 0 || (m[0] | m[1] | m[2]) == 0 || (m[0] == 0 && m[1] == 0x0a && m[2] == 0xf5)) {
		return false;
	}
	snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
	return true;
}

static int
wifimac_look(void)
{
	uint64_t bytes = 0;
	int error = sweet_ufs_partition_size_bytes("persist", &bytes);

	bytes = bytes > 128ull << 20 ? 128ull << 20 : bytes;
	for (uint64_t at = 0; error == 0 && at + CHUNK <= bytes && wifimac[0] == 0; at += CHUNK) {
		void *chunk = NULL;

		if ((error = sweet_ufs_read_partition("persist", at, CHUNK, &chunk)) != 0) {
			break;
		}
		for (uint32_t o = 0; o < CHUNK && !wifimac_in_block((const uint8_t *)chunk + o, wifimac); o += BLOCK) {
		}
		sweet_ufs_free_partition_buffer(chunk, CHUNK);
	}
	printf("SWEET WIFI: the phone's own address: %s (%d)\n", wifimac[0] ? "found" : "not found", error);
	return error;
}

static int
sysctl_sweet_wifi_mac SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char own[18];

	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	lck_mtx_lock(&wifimac_lock);
	if (!wifimac_looked) {
		wifimac_looked = wifimac_look() == 0;   /* a failed read: again next time */
	}
	memcpy(own, wifimac, sizeof(own));
	lck_mtx_unlock(&wifimac_lock);
	return SYSCTL_OUT(req, own, strlen(own) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_wifi_mac, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_MASKED, NULL, 0,
    sysctl_sweet_wifi_mac, "A", "the phone's own Wi-Fi address (root only)");
#endif /* ARM64_BOARD_CONFIG_SWEET */

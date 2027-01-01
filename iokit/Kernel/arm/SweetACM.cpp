/*
 * redfin 1195: SweetACM, a stand-in for Apple's credential manager (AppleCredentialManager +
 * AppleCredentialManagerUserClient) for libACM (LocalAuthentication SharedUtils: coreauthd, ModuleACM,
 * Security). Design: logs/research/passcode-acm-design-2026-11-18.md.
 *
 * Published on IOResources only when kern.sweet_passcode != 0 (boot-arg sweetpasscode=1..3 or the sysctl);
 * at 0 it does not exist (as today), and if the mode drops back to 0 every call answers kIOReturnNotPermitted.
 *
 * User client (iPhone 8 kernelcache): selector 0 = command channel (struct in/out), 1 and 2 = one scalar out.
 * Command buffer (libACM LibCall_BuildCommand): le32 'DRCS' | u8 cmd | u8 0 | u8 arg | u8 0 | payload.
 * Errors are the IOReturn itself in libACM's numbering (-3: unsupported / bad parameter; ContextCreate falls
 * back from cmd 36 to cmd 1 on -3).
 *
 * Emulated: contexts (1, 2, 18), AddCredential (5): PassphraseEntered is checked against the stored passcode
 * verifier (sweet_passcode.c, same failure counter/backoff), PasscodeValidated cannot be added from userland,
 * BiometryMatched only when the kernel armed a verified match (sweet_acm_note_verified_match, no caller yet:
 * SweetMesa calls it later, only for keymaster-verified matches); RemoveCredentials (6, 9); VerifyPolicy (3):
 * satisfied iff the context holds a fresh passcode-validated or verified biometric credential.
 * Accepted no-ops: 26 KernelControl, 28 DoubleClickNotify, 44 SetEnvironmentVariable. Everything else -3.
 * Every command is logged; payload bytes only for commands that cannot carry a secret (never cmd 5).
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <sys/sysctl.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <string.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/OSAtomic.h>

extern "C" {
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/random.h>
#include <kern/clock.h>
int sweet_pc_mode(void);
int sweet_pc_check_kbuf(const uint8_t *pw, uint32_t len, int unlock);
void sweet_acm_publish(void);
void sweet_acm_note_verified_match(void);
int sweet_acm_resolve_secret(uint8_t *buf, uint32_t *len, uint32_t cap, int *ctxno);
void sweet_pc_hkdf32(const uint8_t *ikm, uint32_t ikml, const uint8_t *salt, uint32_t saltl, const uint8_t *info,
    uint32_t infol, uint8_t out[32]);
}

#define SAY(fmt, ...) IOLog("SWEET ACM: " fmt, ##__VA_ARGS__)

#define ACM_MAGIC       0x53435244u     /* 'DRCS' */
#define ACM_HDR         8
#define ACM_IO_MAX      16384
#define ACM_CTX_MAX     64
#define ACM_ID          16
#define ACM_CRED_HDR    32              /* u32 type @0 ... u32 data length @0x1c */
#define ACM_TTL_S       600             /* passcode / biometric credential freshness */
#define ACM_BIO_ARM_S   5               /* a verified match must be consumed within this */
#define ACM_ERR         ((IOReturn)-3)
#include "SweetACMGCM.h"
#define ACM_NOT_FOUND   ((IOReturn)-7)    /* guacamole: what ACMLib callers read as "no such item" */

/* credential types (kernel ACM name table order) */
enum {
	kCredPasscodeValidated = 1, kCredPassphraseEntered = 2, kCredBiometryMatched = 3, kCredUserConsent = 4,
	kCredPasscodeValidated2 = 10, kCredDeviceRestrictedMode = 11, kCredMax = 21,
};

/* libACM commands (SharedUtils LibCall_*) */
static const char *
acm_name(uint32_t c)
{
	switch (c) {
	case 1: return "ContextCreate";
	case 2: return "ContextDelete";
	case 3: return "VerifyPolicy";
	case 5: return "AddCredential";
	case 6: return "RemoveCredentialsByValue";
	case 9: return "RemoveCredentialsByType";
	case 18: return "ContextCreateWithExternalForm";
	case 19: return "ContextGetExternalForm";
	case 25: return "GetEnvironmentVariable";
	case 26: return "KernelControl";
	case 27: return "GlobalContextCredentialGetProperty";
	case 28: return "KernDoubleClickNotify";
	case 31: return "GetAclAuthMethod";
	case 33: return "ContextCredentialGetProperty";
	case 36: return "ContextCreate2";
	case 37: return "ContextCreateWithExternalForm2";
	case 38: return "TRMLoadState";
	case 40: return "ContextSetData";
	case 41: return "ContextGetData";
	case 44: return "SetEnvironmentVariable";
	case 45: return "PublishTrustedAccessories";
	case 46: return "ContextGetInfo";
	case 48: return "ContextLoadFromImage";
	case 49: return "ContextUnloadToImage";
	case 51: return "SEPControl";
	default: return "?";
	}
}

struct acm_ctx {
	bool used;
	uint8_t id[ACM_ID];
	uint64_t serial;
	clock_sec_t pass_at, bio_at;
	uint32_t creds;                 /* bit per credential type added */
	/* passcode4: ContextSetData values (iOS 27 coreauthd stores its DTO config, key 9, 20 bytes) */
	struct { uint32_t key, len; uint8_t v[64]; bool used; } data[4];
	/* passcode17: key 7 unwrapped when it is stored (the passcode, as the SEP would see it) */
	bool pwok;
	uint32_t pwlen;
	uint8_t pw[64];
};

static acm_ctx gCtx[ACM_CTX_MAX];
static acm_ctx gGlobal;                 /* id all zero */
static IOLock *gL;
static uint64_t gSerial;
static clock_sec_t gBioArmedAt;
static int gBio;                        /* kern.sweet_acm_bio: a fingerprint helper is there and knows a finger */
static volatile UInt32 gPublished;
static uint32_t nCmds, nUnsup, nRefused, nPassOk, nPassBad, nBioOk, nBioRefused, nCtx, nPolicyYes, nPolicyNo;
static uint32_t gLastCmd;
static IOReturn gLastRet;
static uint32_t gLogged[64];
/*
 * passcode16: key 13 is one key for every context (made once per boot), not one per context. Preferences takes
 * key 13 from one context and stores the wrapped passcode (key 7) on another (the confirm entry: ctx #31's key,
 * ctx #30's key 7), so per-context keys unwrapped it to garbage and the stored verifier never matched.
 */
static uint8_t gKey13[32];
static bool gKey13Made;
#define ACM_GONE        16
static uint8_t gGone[ACM_GONE][ACM_ID];   /* ids of recently deleted contexts (possible HKDF salts) */
static uint32_t gGoneNext;

/* gL held */
static const uint8_t *
key13(void)
{
	if (!gKey13Made) {
		read_random(gKey13, sizeof(gKey13));
		gKey13Made = true;
	}
	return gKey13;
}

/*
 * passcode17 (iOS 27.2): ACMEncryptDataEx mode 2 = AES-256-GCM under HKDF-SHA256(ikm = key-13 seed, salt = the
 * externalized ACM context passed to -[LACACMHelper encodeData:seed:externalizedContext:error:] (LAC 0x207b35aac),
 * info = "acm_transport") (LAC 0x207c53310 -> 0x207c527ac cchkdf), blob 0x02 | IV16 | ct | tag16. passcode10-16
 * used the seed itself as the AES key: garbage (profiled 'nil argument' for letters, keyboardType 2 for digits,
 * no unlock). Which context was the salt is not known here, so every candidate is tried and the GCM tag decides.
 * gL held. Returns 1 with the plaintext in out; how: 0 own context, N other live ctx #N, -1 deleted, -2 zero, -3 none.
 */
static int
acm_unwrap(const acm_ctx *own, const uint8_t *b, uint32_t len, uint8_t *out, uint32_t cap, uint32_t *olen, int *how)
{
	static const uint8_t info[] = "acm_transport";
	static const uint8_t zero[ACM_ID] = { 0 };
	if (len < 33 || b[0] != 2 || len - 33 > cap) {
		return 0;
	}
	uint32_t n = len - 33;
	uint8_t k[32];
	for (int i = -1; i < ACM_CTX_MAX + ACM_GONE + 2; i++) {
		const uint8_t *salt;
		uint32_t sl = ACM_ID;
		int h;
		if (i == -1) {
			if (own == NULL || own == &gGlobal) {
				continue;
			}
			salt = own->id;
			h = 0;
		} else if (i < ACM_CTX_MAX) {
			if (!gCtx[i].used || &gCtx[i] == own) {
				continue;
			}
			salt = gCtx[i].id;
			h = (int)gCtx[i].serial;
		} else if (i < ACM_CTX_MAX + ACM_GONE) {
			salt = gGone[i - ACM_CTX_MAX];
			if (memcmp(salt, zero, ACM_ID) == 0) {
				continue;
			}
			h = -1;
		} else if (i == ACM_CTX_MAX + ACM_GONE) {
			salt = zero;
			h = -2;
		} else {
			salt = NULL;
			sl = 0;
			h = -3;
		}
		sweet_pc_hkdf32(key13(), 32, salt, sl, info, sizeof(info) - 1, k);
		if (gcm_open16(k, b + 1, b + 17, n, b + 17 + n, out)) {
			bzero(k, sizeof(k));
			*olen = n;
			*how = h;
			return 1;
		}
	}
	bzero(k, sizeof(k));
	bzero(out, n);
	return 0;
}

static clock_sec_t
acm_now(void)
{
	clock_sec_t s;
	clock_usec_t us;
	clock_get_system_microtime(&s, &us);
	return s;
}

static uint32_t
le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void
put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

/* gL held */
static acm_ctx *
ctx_find(const uint8_t *id)
{
	static const uint8_t zero[ACM_ID] = { 0 };
	if (memcmp(id, zero, ACM_ID) == 0) {
		return &gGlobal;
	}
	for (int i = 0; i < ACM_CTX_MAX; i++) {
		if (gCtx[i].used && memcmp(gCtx[i].id, id, ACM_ID) == 0) {
			return &gCtx[i];
		}
	}
	return NULL;
}

/* gL held: a free slot, else the oldest */
static acm_ctx *
ctx_new(void)
{
	acm_ctx *c = NULL;
	for (int i = 0; i < ACM_CTX_MAX && c == NULL; i++) {
		if (!gCtx[i].used) {
			c = &gCtx[i];
		}
	}
	if (c == NULL) {
		c = &gCtx[0];
		for (int i = 1; i < ACM_CTX_MAX; i++) {
			if (gCtx[i].serial < c->serial) {
				c = &gCtx[i];
			}
		}
	}
	bzero(c, sizeof(*c));
	c->used = true;
	c->serial = ++gSerial;
	read_random(c->id, ACM_ID);
	c->id[0] |= 1;                  /* never the all-zero global id */
	nCtx++;
	return c;
}

static bool
fresh(clock_sec_t t, clock_sec_t now)
{
	return t != 0 && now - t <= ACM_TTL_S;
}

/*
 * touchid1 (iOS 27.3.1): a requirement as ACMLib reads it (DeserializeRequirement): u32 type, u32 state (2 satisfied), u32, u32 data length, data.
 * Type 1 is the passcode, 3 a finger or face, 7 "k of n": u32 k, u32 n, then the n requirements. 512 bytes of data cover what 1 and 3 need (coreauthd's
 * ModuleACM knows 1, 2, 3, 7 and some others, not 4 and 5).
 */
#define ACM_REQ         (16 + 512)
static uint32_t
put_req(uint8_t *o, uint32_t type, uint32_t state)
{
	put32(o, type);
	put32(o + 4, state);
	put32(o + 12, 512);
	return ACM_REQ;
}

/* One command. p/n = payload after the 8-byte header. Fills o (cap ocap), *olen. */
static IOReturn
acm_cmd(uint32_t cmd, const uint8_t *p, uint32_t n, uint8_t *o, uint32_t ocap, uint32_t *olen, char *note,
    size_t notesz)
{
	IOReturn r = kIOReturnSuccess;
	clock_sec_t now = acm_now();
	acm_ctx *c;
	*olen = 0;
	switch (cmd) {
	case 1:                                 /* ContextCreate: out id16 + u8 */
		if (ocap < ACM_ID + 1) {
			return ACM_ERR;
		}
		IOLockLock(gL);
		c = ctx_new();
		memcpy(o, c->id, ACM_ID);
		o[ACM_ID] = 0;
		IOLockUnlock(gL);
		*olen = ACM_ID + 1;
		snprintf(note, notesz, "ctx #%llu", c->serial);
		return r;
	case 18:                                /* ContextCreateWithExternalForm: id16 ... */
	case 37:                                /* ContextCreateWithExternalForm2 */
		/*
		 * passcode9 (iOS 27.2): LibCall_ACMContextCreateWithExternalForm (LAC 0x207c55698) tries cmd 37 with
		 * 9 bytes of room, then cmd 18 with 5: u32 (0 = no context, the call then returns nil), u8 flag, and
		 * for 37 a u32 kept with the context. The id is the 16 bytes it sent. profiled needs this to check the
		 * new passcode against the profile rules ("Couldn't create wrapper context for externalized context").
		 */
		if (n < ACM_ID || (ocap != 5 && ocap != 9 && ocap < ACM_ID + 1)) {
			return ACM_ERR;
		}
		IOLockLock(gL);
		c = ctx_find(p);
		if (c != NULL && c != &gGlobal && (ocap == 5 || ocap == 9)) {
			bzero(o, ocap);
			put32(o, (uint32_t)c->serial);
			if (ocap == 9) {
				put32(o + 5, (uint32_t)c->serial);
			}
			*olen = ocap;
			snprintf(note, notesz, "ctx #%llu (short form)", c->serial);
		} else if (c != NULL && c != &gGlobal) {
			memcpy(o, c->id, ACM_ID);
			o[ACM_ID] = 0;
			*olen = ACM_ID + 1;
			snprintf(note, notesz, "ctx #%llu", c->serial);
		} else {
			r = ACM_ERR;
			snprintf(note, notesz, "unknown context");
		}
		IOLockUnlock(gL);
		return r;
	case 2:                                 /* ContextDelete: id16 */
		if (n < ACM_ID) {
			return ACM_ERR;
		}
		IOLockLock(gL);
		c = ctx_find(p);
		if (c != NULL && c != &gGlobal) {
			snprintf(note, notesz, "ctx #%llu", c->serial);
			memcpy(gGone[gGoneNext++ % ACM_GONE], c->id, ACM_ID);
			bzero(c, sizeof(*c));
		}
		IOLockUnlock(gL);
		return r;
	case 5: {                               /* AddCredential: id16 | cred hdr32 + data | u32 scope */
		if (n < ACM_ID + ACM_CRED_HDR) {
			return ACM_ERR;
		}
		uint32_t type = le32(p + ACM_ID), dlen = le32(p + ACM_ID + 0x1c);
		const uint8_t *data = p + ACM_ID + ACM_CRED_HDR;
		if (dlen > n - ACM_ID - ACM_CRED_HDR || type > kCredMax) {
			return ACM_ERR;
		}
		if (type == kCredPasscodeValidated || type == kCredPasscodeValidated2 || type == kCredDeviceRestrictedMode) {
			nRefused++;
			snprintf(note, notesz, "type %u REFUSED (only SweetACM grants it)", type);
			return ACM_ERR;
		}
		if (type == kCredPassphraseEntered) {
			int e = sweet_pc_check_kbuf(data, dlen, 0);     /* never logged: length only */
			IOLockLock(gL);
			c = ctx_find(p);
			if (c != NULL && e == 0) {
				c->pass_at = now;
				c->creds |= 1u << kCredPasscodeValidated;
			}
			IOLockUnlock(gL);
			if (e == 0) {
				nPassOk++;
			} else {
				nPassBad++;
			}
			snprintf(note, notesz, "passphrase len %u -> %s%s", dlen, e == 0 ? "validated" : e == EBUSY ? "backoff" :
			    "WRONG (not granted)", c == NULL ? " (unknown context)" : "");
			return c == NULL ? ACM_ERR : kIOReturnSuccess;
		}
		if (type == kCredBiometryMatched) {
			IOLockLock(gL);
			bool armed = gBioArmedAt != 0 && now - gBioArmedAt <= ACM_BIO_ARM_S;
			c = ctx_find(p);
			if (armed && c != NULL) {
				gBioArmedAt = 0;                        /* one match, one credential */
				c->bio_at = now;
				c->creds |= 1u << kCredBiometryMatched;
			}
			IOLockUnlock(gL);
			if (!armed || c == NULL) {
				nBioRefused++;
				snprintf(note, notesz, "BiometryMatched REFUSED: no kernel-verified match armed");
				return ACM_ERR;
			}
			nBioOk++;
			snprintf(note, notesz, "BiometryMatched from a verified match");
			return r;
		}
		IOLockLock(gL);
		c = ctx_find(p);
		if (c != NULL) {
			c->creds |= 1u << type;
		}
		IOLockUnlock(gL);
		snprintf(note, notesz, "type %u len %u recorded%s", type, dlen, c == NULL ? " (unknown context)" : "");
		return c == NULL ? ACM_ERR : r;
	}
	case 6:                                 /* RemoveCredentialsByValue(AndScope) */
	case 9:                                 /* RemoveCredentialsByType(AndScope) */
		if (n < ACM_ID) {
			return ACM_ERR;
		}
		IOLockLock(gL);
		c = ctx_find(p);
		if (c != NULL) {
			c->creds = 0;
			c->pass_at = 0;
			c->bio_at = 0;
		}
		IOLockUnlock(gL);
		return r;
	case 3: {                               /* VerifyPolicy: id16 | policy cstring | u8 | u32 | params */
		if (n < ACM_ID + 1) {
			return ACM_ERR;
		}
		char pol[48];
		uint32_t pl = 0;
		while (ACM_ID + pl < n && pl < sizeof(pol) - 1 && p[ACM_ID + pl] >= 0x20 && p[ACM_ID + pl] < 0x7f) {
			pol[pl] = (char)p[ACM_ID + pl];
			pl++;
		}
		pol[pl] = 0;
		IOLockLock(gL);
		c = ctx_find(p);
		bool bio = c != NULL && fresh(c->bio_at, now), sat = bio || (c != NULL && fresh(c->pass_at, now));
		IOLockUnlock(gL);
		/*
		 * touchid1: with a finger known, apps that ask for biometrics alone get that, and "the owner" is a finger or the passcode. Without one all
		 * is as before (the passcode stands in for both).
		 */
		bool alone = false, either = false;
		if (gBio) {
			alone = strcmp(pol, "DeviceOwnerAuthenticationWithBiometrics") == 0 || strcmp(pol, "DeviceOwnerAuthenticationWithBiometricsOrWatch") == 0;
			either = strcmp(pol, "DeviceOwnerAuthentication") == 0;
			if (alone) {
				sat = bio;
			}
		}
		/*
		 * passcode5 (iOS 27.2): Stolen Device Protection is off here (the SEPControl ratchet answer says so), so
		 * its extra biometric step has nothing to ask: coreauthd checks 'BiometricRatchetAuthentication' on the
		 * global context before every passcode change and cancelled it when told "not satisfied".
		 */
		if (strcmp(pol, "BiometricRatchetAuthentication") == 0) {
			sat = true;
		}
		if (sat) {
			nPolicyYes++;
		} else {
			nPolicyNo++;
		}
		snprintf(note, notesz, "policy '%s' -> %s%s", pol, sat ? "satisfied" : "NOT satisfied",
		    c == NULL ? " (unknown context)" : "");
		/*
		 * passcode5 (iOS 27.2): u32 satisfied, then the requirement: u32 type, u32 state, u32, u32 data length,
		 * data (LibCall_ACMContextVerifyPolicyAndCopyRequirementEx 0x207ae1858 -> parser 0x207ae2218). The parser
		 * refuses (-16) a data length below the size its type needs; the iOS 16 answer had 0 there, so every
		 * VerifyPolicy failed as "ACM verification of ... failed: -16". 512 zero bytes cover the type-1 size.
		 */
		if (ocap < 4 + 16 + 512) {
			return ACM_ERR;
		}
		bzero(o, 4 + 16 + 512);
		put32(o, sat ? 1 : 0);
		if (alone) {
			*olen = 4 + put_req(o + 4, 3, sat ? 2 : 0);
			return r;
		}
		if (either) {
			const uint32_t all = 4 + 24 + 2 * ACM_REQ;
			if (ocap < all) {
				return ACM_ERR;
			}
			bzero(o + 4, all - 4);
			put32(o + 4, 7);                /* one of these two */
			put32(o + 8, sat ? 2 : 0);
			put32(o + 16, all - 4 - 16);
			put32(o + 20, 1);
			put32(o + 24, 2);
			put_req(o + 28 + put_req(o + 28, 3, bio ? 2 : 0), 1, sat && !bio ? 2 : 0);
			*olen = all;
			return r;
		}
		put32(o + 4, 1);                /* requirement: type 1 (passcode) */
		put32(o + 8, sat ? 1 : 0);      /* state */
		put32(o + 16, 512);             /* data length */
		*olen = 4 + 16 + 512;
		return r;
	}
	case 26:
	case 28:
	case 44:
		snprintf(note, notesz, "accepted (no-op)");
		return r;
	case 19:                                /* ContextGetExternalForm: id16 (the form is the id itself) */
		/*
		 * passcode4 (iOS 27.2): ACMContextGetExternalForm (LAC 0x207c41b58: cmd 0x13, 16-byte input, no output)
		 * only asks whether the context exists; -3 failed every "externalizedContextWithReply" in coreauthd.
		 */
		if (n < ACM_ID) {
			return ACM_ERR;
		}
		IOLockLock(gL);
		c = ctx_find(p);
		IOLockUnlock(gL);
		snprintf(note, notesz, "%s", c != NULL ? "known context" : "unknown context");
		return c != NULL ? r : ACM_NOT_FOUND;
	case 40:                                /* ContextSetData: id16 | u32 key | u32 len | data */
	case 41: {                              /* ContextGetData: id16 | u32 key -> u32 len | data */
		/*
		 * passcode4 (iOS 27.2): coreauthd's "DTOConfig update" sets key 9 (20 bytes) on the evaluation context and
		 * fails the passcode change with "Failed to set ACM credential data: -3" when refused. Kept per context.
		 */
		if (n < ACM_ID + 4) {
			return ACM_ERR;
		}
		uint32_t key = le32(p + ACM_ID), dl = n >= ACM_ID + 8 ? le32(p + ACM_ID + 4) : 0;
		/*
		 * passcode18 (iOS 27.2): GetData is id16 | u32 key | u8 size-only | extra (LAC serializer 0x207c51f98,
		 * LibCall_ACMContextGetData 0x207c575c4); ACMContextGetDataEx asks the size (flag 1) and then the bytes
		 * (flag 0). passcode6-17 told them apart by a 4-byte reply buffer, so the bytes of a 4-character passcode
		 * came back as its length ("\4\0\0\0"): profiled saw a non-digit passcode and saved keyboardType 2
		 * (the full keyboard on the lock screen).
		 */
		bool sizeq = cmd == 41 && n > ACM_ID + 4 && p[ACM_ID + 4] != 0;
		IOLockLock(gL);
		c = ctx_find(p);
		if (c == NULL) {
			IOLockUnlock(gL);
			snprintf(note, notesz, "key %u: unknown context", key);
			return ACM_NOT_FOUND;
		}
		int slot = -1, free_slot = -1;
		for (int i = 0; i < 4; i++) {
			if (c->data[i].used && c->data[i].key == key) {
				slot = i;
			} else if (!c->data[i].used && free_slot < 0) {
				free_slot = i;
			}
		}
		if (cmd == 40) {
			if (dl > sizeof(c->data[0].v) || ACM_ID + 8 + dl > n) {
				IOLockUnlock(gL);
				snprintf(note, notesz, "key %u len %u: too long", key, dl);
				return ACM_ERR;
			}
			if (slot < 0) {
				slot = free_slot >= 0 ? free_slot : 0;
			}
			c->data[slot].used = true;
			c->data[slot].key = key;
			c->data[slot].len = dl;
			memcpy(c->data[slot].v, p + ACM_ID + 8, dl);
			if ((key & 0xffff) == 7) {
				int how = 0;
				c->pwok = false;
				if (dl == 0) {
					c->pwok = true;         /* empty: no passcode */
					c->pwlen = 0;
				} else if (acm_unwrap(c, c->data[slot].v, dl, c->pw, sizeof(c->pw), &c->pwlen, &how)) {
					c->pwok = true;
				}
				IOLockUnlock(gL);
				if (dl == 0) {
					snprintf(note, notesz, "key 7 len 0 stored (empty passcode), ctx #%llu", c->serial);
				} else if (c->pwok) {
					snprintf(note, notesz, "key 7 len %u stored, ctx #%llu, unwrapped (%u bytes, salt %s%d)", dl,
					    c->serial, c->pwlen, how == 0 ? "own ctx" : how > 0 ? "ctx #" : how == -1 ? "deleted ctx" :
					    how == -2 ? "zero id" : "none", how > 0 ? how : 0);
				} else {
					snprintf(note, notesz, "key 7 len %u stored, ctx #%llu, NOT unwrapped (no salt matched the tag)",
					    dl, c->serial);
				}
				return r;
			}
			IOLockUnlock(gL);
			snprintf(note, notesz, "key %u len %u stored", key, dl);
			return r;
		}
		if (cmd == 41 && slot < 0 && (key & 0xffff) == 13 && (slot = free_slot >= 0 ? free_slot : 0) >= 0) {
			/*
			 * passcode7 (iOS 27.2): key 13 is data ACM itself holds on every context; LAC asks its size
			 * (property, 4 bytes) and then uses it with ACMEncryptDataEx to wrap the new passcode as an
			 * "extractable password" (0x207b35aac; a size of 0 failed that as "Failed to obtain encryption size
			 * -3"). Made on first use: 32 random bytes, kept with the context.
			 */
			c->data[slot].used = true;
			c->data[slot].key = 13;
			c->data[slot].len = 32;
			memcpy(c->data[slot].v, key13(), 32);
		}
		/*
		 * passcode10 (iOS 27.2): key 7 holds the new passcode as LocalAuthentication wrapped it with key 13
		 * (ACMEncryptDataEx mode 2: 0x02 | IV16 | ciphertext | tag16, AES-256-GCM). profiled reads key 7 back and
		 * takes it as the UTF-8 passcode (ManagedConfiguration+0x64734: NSString initWithBytes:length:encoding:4)
		 * to check the profile's passcode rules: the SEP hands out the unwrapped bytes. Same here (tag not
		 * checked). The plaintext only exists in this reply; nothing is logged or kept.
		 */
		uint8_t plain[64];
		uint32_t plain_len = 0;
		bool unwrapped = false;
		/*
		 * passcode11: only the short (25-byte payload) read gets the unwrapped passcode: profiled's. coreauthd
		 * reads key 7 with a 34-byte payload to hand the wrapped blob to Preferences, which unwraps it itself
		 * with key 13 (passcode10 gave it 4 bytes: "Failed to obtain plain data size -16" = 4 - 33).
		 */
		if (cmd == 41 && slot >= 0 && (key & 0xffff) == 7 && n < ACM_ID + 16 && c->data[slot].len >= 33 &&
		    c->data[slot].v[0] == 2) {
			if (!c->pwok) {
				IOLockUnlock(gL);
				snprintf(note, notesz, "key 7: wrapped passcode could not be unwrapped");
				return ACM_ERR;
			}
			plain_len = c->pwlen;
			memcpy(plain, c->pw, plain_len);
			unwrapped = true;
		}
		if (unwrapped) {
			if (sizeq && ocap >= 4) {
				put32(o, plain_len);
				*olen = 4;
			} else if (ocap >= plain_len) {
				memcpy(o, plain, plain_len);
				*olen = plain_len;
			}
			bzero(plain, sizeof(plain));
			IOLockUnlock(gL);
			snprintf(note, notesz, "key 7: unwrapped passcode, %u bytes%s", plain_len, sizeq ? " (size)" : "");
			return *olen ? r : ACM_NOT_FOUND;
		}
		if (sizeq && ocap >= 4) {
			/*
			 * passcode6 (iOS 27.2): a 4-byte answer is ACMContextGetDataProperty (LAC 0x207c438b4 -> GetData with
			 * the property in the key's upper half), asked for key 13 on a fresh context when the new passcode is
			 * turned into an "extractable password" credential. -7 there aborted Preferences ("Failed to create
			 * extractable password ... Not found"). Answered 0 (the property of data that is not there).
			 */
			put32(o, slot >= 0 ? c->data[slot].len : 0);
			*olen = 4;
			IOLockUnlock(gL);
			snprintf(note, notesz, "key 0x%x property -> %u", key, le32(o));
			return r;
		}
		/*
		 * passcode8: ContextGetData answers the bare bytes; the caller asks the size first (property, above)
		 * and passes exactly that much room (key 13: out 0/32 -> passcode7's u32-length form did not fit -> -7).
		 */
		if (slot < 0 || ocap < c->data[slot].len) {
			IOLockUnlock(gL);
			snprintf(note, notesz, "key %u: not set (or room %u)", key, ocap);
			return ACM_NOT_FOUND;
		}
		memcpy(o, c->data[slot].v, c->data[slot].len);
		*olen = c->data[slot].len;
		IOLockUnlock(gL);
		snprintf(note, notesz, "key %u len %u returned", key, *olen);
		return r;
	}
	case 25:                                /* GetEnvironmentVariable: u32 variable */
		/*
		 * guacamole (iOS 27.2): nothing is stored, so every variable is "not set". LocalAuthenticationCore's KVS
		 * read (0x207ae6030) takes -7 as a nil value and -14 / anything else as an error; -3 failed every
		 * coreauthd query (DTO enablement mode var 0x2b, context pool 0x45, ...) and with it the Stolen Device
		 * Protection ratchet check that runs before "Set Passcode".
		 */
		if (n >= 4 && le32(p) == 0x45 && ocap >= 26) {
			/*
			 * passcode12 (iOS 27.2): var 0x45 = the context pools (LAC 0x207acfab0, 26 bytes, u16s): +0 all
			 * contexts, +2 the disposable pool, +6 in use, +8 disposable in use -> [LACContextPool
			 * initWithSize:(+0 - +8) used:+6] and initWithSize:+2 used:+8. Without it coreauthd thought the pool
			 * full and invalidated the oldest context at every new one: the first entry of the new passcode
			 * ("Invalidated due to exceeded number of allocated contexts" -> Preferences aborted on confirm).
			 */
			uint32_t used = 0;
			IOLockLock(gL);
			for (int i = 0; i < ACM_CTX_MAX; i++) {
				used += gCtx[i].used ? 1 : 0;
			}
			IOLockUnlock(gL);
			bzero(o, 26);
			o[0] = ACM_CTX_MAX;             /* u16 little-endian */
			o[2] = 16;
			o[6] = (uint8_t)used;
			*olen = 26;
			snprintf(note, notesz, "var 0x45 (context pools) -> %u of %u in use", used, ACM_CTX_MAX);
			return r;
		}
		snprintf(note, notesz, "var 0x%x -> not set", n >= 4 ? le32(p) : 0);
		return ACM_NOT_FOUND;
	case 51: {                              /* SEPControl: id16 | u32 | u32 len | data */
		/*
		 * guacamole (iOS 27.2): LACDTORatchetManager's state query (0x207b36c08) sends ACMSEPControl data
		 * {1, 2, 0} and accepts only a 512-byte answer ("Failed to fetch ratchet state and config (stat: %d)"
		 * otherwise, and the passcode change is refused before its keypad shows). All zero: ratchet not started,
		 * Stolen Device Protection off. Other SEPControl requests stay unsupported (logged with their data).
		 */
		uint32_t dl = n >= 24 ? le32(p + 20) : 0;
		uint32_t w0 = n >= 28 ? le32(p + 24) : 0, w1 = n >= 32 ? le32(p + 28) : 0;
		/*
		 * passcode3: the answer is ACMLib's serialized parameter, u32 length + bytes (0x207c5253c reads the length
		 * first; length 0 = no data). passcode2 sent 512 bare zero bytes: the length word read 0 -> "Ratchet
		 * config-and-status payload anomaly (reason=1)" (0x207b12dac: 1 = empty, 2 = short, 3 = long) and coreauthd
		 * then dereferenced the missing data (SIGSEGV far 0x120) at every start: Settings hung on it.
		 */
		if (dl == 12 && n >= 36 && w0 == 1 && w1 == 2 && ocap >= 4 + 512) {
			bzero(o, 4 + 512);
			put32(o, 512);
			*olen = 4 + 512;
			snprintf(note, notesz, "ratchet state query -> 512 zero bytes (not started, feature off)");
			return r;
		}
		nUnsup++;
		snprintf(note, notesz, "SEPControl len %u data %08x %08x unsupported", dl, w0, w1);
		return ACM_ERR;
	}
	default:
		nUnsup++;
		return ACM_ERR;
	}
}

class AppleCredentialManager : public IOService {
	OSDeclareDefaultStructors(AppleCredentialManager);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleCredentialManager, IOService);

bool
AppleCredentialManager::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setProperty(kIOUserClientClassKey, "AppleCredentialManagerUserClient");
	return true;
}

class AppleCredentialManagerUserClient : public IOUserClient {
	OSDeclareDefaultStructors(AppleCredentialManagerUserClient);

public:
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleCredentialManagerUserClient, IOUserClient);

IOReturn
AppleCredentialManagerUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

/* descriptor copies are prepare()d (1194) */
static bool
md_copy(IOMemoryDescriptor *md, void *buf, uint32_t len, bool out)
{
	if (len == 0) {
		return true;
	}
	if (md->prepare() != kIOReturnSuccess) {
		return false;
	}
	IOByteCount k = out ? md->writeBytes(0, buf, len) : md->readBytes(0, buf, len);
	md->complete();
	return k == len;
}

IOReturn
AppleCredentialManagerUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target, __unused void *reference)
{
	char pn[32], note[112];
	IOReturn r = kIOReturnSuccess;
	uint32_t in_len = args->structureInputDescriptor != NULL ?
	    (uint32_t)args->structureInputDescriptor->getLength() : args->structureInputSize;
	uint32_t out_cap = args->structureOutputDescriptor != NULL ?
	    (uint32_t)args->structureOutputDescriptor->getLength() : args->structureOutputSize;
	uint32_t cmd = 0, olen = 0;
	uint8_t *in = NULL, *out = NULL;
	bool dump = false;
	note[0] = 0;
	proc_selfname(pn, (int)sizeof(pn));

	if (sweet_pc_mode() == 0) {
		r = kIOReturnNotPermitted;
		snprintf(note, sizeof(note), "kern.sweet_passcode=0");
		goto done;
	}
	if (selector == 1 || selector == 2) {
		for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
			args->scalarOutput[i] = 0;
		}
		goto done;
	}
	if (selector != 0) {
		r = kIOReturnUnsupported;
		goto done;
	}
	if (in_len < ACM_HDR || in_len > ACM_IO_MAX || out_cap > ACM_IO_MAX) {
		r = ACM_ERR;
		goto done;
	}
	in = (uint8_t *)IOMallocData(in_len);
	out = out_cap ? (uint8_t *)IOMallocZeroData(out_cap) : NULL;
	if (in == NULL || (out_cap && out == NULL)) {
		r = kIOReturnNoMemory;
		goto done;
	}
	if (args->structureInputDescriptor != NULL) {
		if (!md_copy(args->structureInputDescriptor, in, in_len, false)) {
			r = kIOReturnVMError;
			goto done;
		}
	} else {
		memcpy(in, args->structureInput, in_len);
	}
	if (le32(in) != ACM_MAGIC) {
		r = ACM_ERR;
		snprintf(note, sizeof(note), "bad magic 0x%08x", le32(in));
		goto done;
	}
	cmd = in[4];
	nCmds++;
	r = acm_cmd(cmd, in + ACM_HDR, in_len - ACM_HDR, out, out_cap, &olen, note, sizeof(note));
	dump = (cmd != 5 && r == ACM_ERR && note[0] == 0);
	if (olen > 0) {
		if (args->structureOutputDescriptor != NULL) {
			if (md_copy(args->structureOutputDescriptor, out, olen, true)) {
				args->structureOutputDescriptorSize = olen;
			} else {
				r = kIOReturnVMError;
			}
		} else {
			memcpy(args->structureOutput, out, olen);
			args->structureOutputSize = olen;
		}
	} else if (args->structureOutputDescriptor != NULL) {
		args->structureOutputDescriptorSize = 0;
	} else {
		args->structureOutputSize = 0;
	}
	gLastCmd = cmd;
	gLastRet = r;
done:
	if (selector != 0 || cmd >= 64 || gLogged[cmd]++ < 40 || r != kIOReturnSuccess || (gLogged[cmd] % 100) == 0) {
		char hx[3 * 24 + 1];
		hx[0] = 0;
		if (dump && in != NULL) {
			uint32_t k = in_len - ACM_HDR < 24 ? in_len - ACM_HDR : 24;
			for (uint32_t i = 0; i < k; i++) {
				snprintf(hx + 3 * i, 4, "%02x ", in[ACM_HDR + i]);
			}
		}
		SAY("%s sel %u cmd %u(%s) arg %u in %u out %u/%u -> 0x%x %s%s%s\n", pn, selector, cmd, acm_name(cmd),
		    in != NULL && in_len >= ACM_HDR ? in[6] : 0, in_len, olen, out_cap, r, note, hx[0] ? " | " : "", hx);
	}
	if (in != NULL) {
		bzero(in, in_len);              /* may hold a passphrase */
		IOFreeData(in, in_len);
	}
	if (out != NULL) {
		IOFreeData(out, out_cap);
	}
	return r;
}

/* ---- publish (once; never withdrawn: at mode 0 calls are refused) ---- */
extern "C" void
sweet_acm_publish(void)
{
	if (!OSCompareAndSwap(0, 1, &gPublished)) {
		return;
	}
	gL = IOLockAlloc();
	IOService *res = IOService::getResourceService();
	AppleCredentialManager *s = OSTypeAlloc(AppleCredentialManager);
	if (gL == NULL || res == NULL || s == NULL || !s->init()) {
		SAY("publish failed (alloc)\n");
		OSSafeReleaseNULL(s);
		return;
	}
	if (!s->attach(res)) {
		s->release();
		SAY("publish failed (attach)\n");
		return;
	}
	if (!s->start(res)) {
		s->detach(res);
		s->release();
		SAY("publish failed (start)\n");
		return;
	}
	s->registerService();
	SAY("AppleCredentialManager published (user client AppleCredentialManagerUserClient)\n");
}

/*
 * Kernel-only: SweetMesa calls this for a match that keymaster verified (1192 6.4) and only with
 * kern.sweet_mesa_match=1. It arms one BiometryMatched credential for ACM_BIO_ARM_S seconds.
 * No userland path reaches it. (No caller in 1195.)
 */
extern "C" /*
 * passcode15 (iOS 27.2): profiled changes the passcode with MKBKeyBagChangeSystemSecretWithACM, so keybagd hands
 * AppleKeyStore (aks_change_secret) the 16-byte ACM context id instead of the passcode: the real kext asks the SEP
 * for that context's passcode (data key 7, wrapped with the context's key 13). passcode14 stored a verifier of the
 * 16 id bytes, so the 4 typed digits from SpringBoard (sel 9) never matched. A 16-byte secret that names a live
 * context is replaced by the context's passcode (empty when key 7 is empty: "no old passcode").
 * Returns 1 when resolved (buf/len replaced), 0 when buf is not a context id (left as is).
 */
int
sweet_acm_resolve_secret(uint8_t *buf, uint32_t *len, uint32_t cap, int *ctxno)
{
	static const uint8_t zero[ACM_ID] = { 0 };
	if (gL == NULL || *len != ACM_ID || memcmp(buf, zero, ACM_ID) == 0) {
		return 0;
	}
	IOLockLock(gL);
	acm_ctx *c = ctx_find(buf);
	if (c == NULL || c == &gGlobal) {
		IOLockUnlock(gL);
		return 0;
	}
	int k7 = -1;
	for (int i = 0; i < 4; i++) {
		if (c->data[i].used && (c->data[i].key & 0xffff) == 7) {
			k7 = i;
		}
	}
	uint32_t n = 0;
	if (k7 >= 0 && c->pwok && c->pwlen <= cap) {
		n = c->pwlen;
		memcpy(buf, c->pw, n);
	} else if (k7 >= 0 && c->data[k7].len <= cap && !(c->data[k7].len > 0 && c->data[k7].v[0] == 2)) {
		n = c->data[k7].len;            /* unwrapped (or empty) */
		memcpy(buf, c->data[k7].v, n);
	} else if (k7 >= 0) {
		IOLockUnlock(gL);
		*ctxno = -1;                    /* wrapped but no key: cannot resolve */
		return 0;
	}
	*ctxno = (int)c->serial;
	IOLockUnlock(gL);
	*len = n;
	return 1;
}

void
sweet_acm_note_verified_match(void)
{
	if (gL == NULL) {
		return;
	}
	IOLockLock(gL);
	gBioArmedAt = acm_now();
	IOLockUnlock(gL);
	SAY("verified biometric match armed for %d s\n", ACM_BIO_ARM_S);
}

static int
sysctl_sweet_acm_state(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char b[320];
	int live = 0;
	for (int i = 0; i < ACM_CTX_MAX; i++) {
		live += gCtx[i].used;
	}
	snprintf(b, sizeof(b), "published=%u cmds=%u unsup=%u contexts=%u live=%d pass_ok=%u pass_bad=%u bio_ok=%u "
	    "bio_refused=%u refused=%u policy_yes=%u policy_no=%u last=%u(%s)->0x%x",
	    gPublished, nCmds, nUnsup, nCtx, live, nPassOk, nPassBad, nBioOk, nBioRefused, nRefused, nPolicyYes,
	    nPolicyNo, gLastCmd, acm_name(gLastCmd), gLastRet);
	return SYSCTL_OUT(req, b, strlen(b) + 1);
}
/*
 * touchid1: a finger was found for this context (16 bytes, its id). Root only: relish-fpd, which has the sensor's own answer. On an iPhone the SEP does this
 * itself; here the helper is what is trusted, as for kern.sweet_passcode_finger, and for the same reason not before the passcode was given once
 * (relish-fpd asks kern.sweet_passcode_state).
 */
static int
sysctl_sweet_acm_match(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint8_t id[ACM_ID];
	if (req->newptr == USER_ADDR_NULL || req->newlen != sizeof(id)) {
		return EINVAL;
	}
	int e = SYSCTL_IN(req, id, sizeof(id));
	if (e) {
		return e;
	}
	if (gL == NULL || sweet_pc_mode() == 0 || !gBio) {
		return EPERM;
	}
	IOLockLock(gL);
	acm_ctx *c = ctx_find(id);
	unsigned long long n = 0;
	if (c == NULL || c == &gGlobal) {
		e = ENOENT;
	} else {
		c->bio_at = acm_now();
		c->creds |= 1u << kCredBiometryMatched;
		n = c->serial;
		nBioOk++;
	}
	IOLockUnlock(gL);
	SAY("finger for ctx #%llu%s\n", n, e ? ": no such context" : "");
	return e;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_acm_match, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, 0, 0, sysctl_sweet_acm_match, "S", "a finger was found for this ACM context");
SYSCTL_INT(_kern, OID_AUTO, sweet_acm_bio, CTLFLAG_RW | CTLFLAG_LOCKED, &gBio, 0, "apps may ask for a finger");
SYSCTL_PROC(_kern, OID_AUTO, sweet_acm_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_acm_state, "A", "redfin 1195: SweetACM counters");
#endif /* SWEET */

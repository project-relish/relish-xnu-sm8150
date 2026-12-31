/*
 * SWEET SPMI access, observer EXT_READL.
 * Reads through the observer channels; 0167 adds sweet_spmi_write for selected
 * PM8150B charger controls, through
 * the write channel of an APID EE0 owns (shim/spmi.c's PON write: a write to
 * another layout went to CrashDump on guac-probe v3). Writes are restricted
 * to enumerated battery/camera devices and hotdogg's SDX55 reset GPIO9.
 * Init is serialized by the single built-in SweetBattery personality.
 * Battery APIDs are disjoint from the existing keys' 008/4c1 APIDs.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <machine/machine_routines.h>
#include <IOKit/IOLocks.h>
#include "sweet_spmi.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);

#define SP_CORE_PA 0x0c440000u
#define SP_OBS_PA  0x0e600000u
#define SP_CFG_PA  0x0c40a000u
#define SP_CHN_PA  0x0c600000u   /* write channels: + 0x10000 * APID (Linux spmi-pmic-arb.c, v5) */
#define SP_NO_APID 0xffffu

static vm_offset_t sp_core, sp_obs, sp_cfg;
static IOLock *sp_lock;
static unsigned sp_count;
static bool sp_attempted, sp_ready;
/* A timed-out command may complete late: never reuse that lane this boot. */
static bool sp_poisoned[512];
static vm_offset_t sp_chn[512];   /* write channels mapped so far */

static uint32_t
sp_rd(vm_offset_t base, unsigned off)
{
	uint32_t value = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return value;
}

static uint16_t
sp_find_apid(unsigned ppid)
{
	uint16_t found = SP_NO_APID;
	for (unsigned i = 0; i < sp_count; ++i) {
		uint32_t map = sp_rd(sp_core, 0x900u + 4u * i);
		if (!map || ((map >> 8) & 0xfffu) != ppid) {
			continue;
		}
		unsigned owner = sp_rd(sp_cfg, 0x700u + 4u * i) & 7u;
		if (found == SP_NO_APID || owner == 0) {
			found = (uint16_t)i;
		}
	}
	return found;
}

int
sweet_spmi_init(void)
{
	if (sp_attempted) {
		return sp_ready ? 0 : -1;
	}
	sp_attempted = true;
	sp_lock = IOLockAlloc();
	if (!sp_lock) {
		return -1;
	}
	sp_core = ml_io_map(SP_CORE_PA, 0x2000);
	sp_cfg = ml_io_map(SP_CFG_PA, 0x1000);
	sp_obs = ml_io_map(SP_OBS_PA, 0x10000); /* EE 0, 512 * 0x80 */
	if (!sp_core || !sp_cfg || !sp_obs) {
		printf("SWEET BATTERY: SPMI mapping failed\n");
		return -1;
	}
	uint32_t arb_version = sp_rd(sp_core, 0);
	sp_count = sp_rd(sp_core, 4) & 0x7ffu;
	if (arb_version < 0x50000000u || arb_version >= 0x70000000u ||
	    !sp_count || sp_count > 512) {
		printf("SWEET BATTERY: unsupported SPMI arb=%#x APIDs=%u\n",
		    arb_version, sp_count);
		return -1;
	}
	sp_ready = true;
	printf("SWEET BATTERY: SPMI arb=%#x APIDs=%u, observer reads only\n",
	    arb_version, sp_count);
	return 0;
}

int
sweet_spmi_read(unsigned sid, unsigned addr, uint8_t *out)
{
	/* Restrict access to the battery blocks; keys retain their own lanes. */
	unsigned peripheral = addr >> 8;
	bool charger = peripheral >= 0x10 && peripheral <= 0x13;       /* SMB5 CHGR, DCDC, BATIF, USBIN */
	bool modem_gpio9 = sid == 4 && peripheral == 0xc8 &&
	    (addr & 0xffu) >= 0x40 && (addr & 0xffu) <= 0x46;
	bool allowed = (sid == 0 && (charger || peripheral == 0x48 || peripheral == 0x60)) ||
	    (sid == 2 && (charger || peripheral == 0x15 || peripheral == 0x17 || peripheral == 0x40 || peripheral == 0x41)) ||  /* 0x17: PD PHY (sweet_pd.c) */
	    modem_gpio9; /* hotdogg SDX55 reset, PM8150L GPIO9 */
	if (!sp_ready) {
		return ENXIO;
	}
	if (!out || !allowed || addr > 0xffffu) {
		return EINVAL;
	}
	IOLockLock(sp_lock);
	uint16_t apid = sp_find_apid((sid << 8) | peripheral);
	if (apid == SP_NO_APID || sp_poisoned[apid]) {
		IOLockUnlock(sp_lock);
		return apid == SP_NO_APID ? ENXIO : EIO;
	}
	unsigned off = 0x80u * apid;
	uint32_t cmd = (1u << 27) | ((addr & 0xffu) << 4);
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(sp_obs + off) = cmd; /* EXT_READL, BC=0 */
	__asm__ volatile("dsb osh" ::: "memory");
	for (unsigned i = 0; i < 1000; ++i) {
		uint32_t status = sp_rd(sp_obs, off + 0x08u);
		if (status & 1u) {
			if (status & 0x0eu) {
				IOLockUnlock(sp_lock);
				return EIO;
			}
			*out = (uint8_t)sp_rd(sp_obs, off + 0x18u);
			IOLockUnlock(sp_lock);
			return 0;
		}
		delay(1);
	}
	sp_poisoned[apid] = true;
	printf("SWEET BATTERY: SPMI timeout sid=%u addr=%#x APID=%u disabled\n",
	    sid, addr, apid);
	IOLockUnlock(sp_lock);
	return ETIMEDOUT;
}
int
sweet_spmi_write(unsigned sid, unsigned addr, uint8_t value)
{
	/*
	 * 2026-11-26: + USB-C host power (SweetBattery setupTypec/checkTypec, as OnePlus's qpnp-smb5.c /
	 * smb5-lib.c): DCDC_CMD_OTG 0x1140, DCDC_OTG_CURRENT_LIMIT_CFG 0x1152, DCDC_OTG_CFG 0x1153,
	 * TYPE_C_MODE_CFG 0x1544
	 */
	static const unsigned writable[] = { 0x1061, 0x1342, 0x1365, 0x1366, 0x1370, 0x1140, 0x1152, 0x1153, 0x1544,
	                                     0x1550, 0x1562 };   /* 2026-12-09 sweet_pd.c: PR_Swap flags */
	bool allowed = false;
	for (unsigned i = 0; i < sizeof(writable) / sizeof(writable[0]); ++i) {
		allowed |= sid == 2 && addr == writable[i];
	}
	allowed |= sid == 2 && (addr >> 8) == 0x17;          /* 2026-12-09: the PM8150B PD PHY (sweet_pd.c) */
	/* the camera's DVDD switch, PM8150L (SID 4) GPIO 1: MODE, DIG_VIN, DIG_PULL, OUT_SRC, EN (sweet_camhw.c) */
	allowed |= sid == 4 && (addr == 0xc040 || addr == 0xc041 || addr == 0xc042 || addr == 0xc044 || addr == 0xc046);
	/*
	 * the front camera's pop-up motor (sweet_camhw.c pop_*): its six PMIC GPIOs' 0x40-0x46 (PM8150 GPIO 10 nSLEEP,
	 * PM8150B GPIO 5 M0 and 12 boost, PM8150L GPIO 8 M1, 10 STEP, 11 DIR) and the PM8150L LPG channel 2's 0x41-0x47
	 */
	{
		unsigned per = addr >> 8, reg = addr & 0xffu;
		bool gpio_reg = reg >= 0x40 && reg <= 0x46;
		allowed |= gpio_reg && ((sid == 0 && per == 0xc9) || (sid == 2 && (per == 0xc4 || per == 0xcb)) ||
		    (sid == 4 && (per == 0xc1 || per == 0xc3)) ||   /* PM8150L GPIO 2 and 4: the ultra-wide's VANA and VAF switches */
		    (sid == 4 && (per == 0xc7 || per == 0xc8 || per == 0xc9 || per == 0xca || per == 0xcb))); /* 0xc8: hotdogg
		                                                                               * SDX55 reset; 0xcb: PM8150L GPIO 12,
		                                                                               * the front sensor's VANA switch */
		allowed |= sid == 5 && per == 0xbd && reg >= 0x41 && reg <= 0x47;
	}
	allowed |= sid == 0 && (addr == 0x085a || addr == 0x085b);      /* relish132: what the PM8150 does when PS_HOLD drops (sweet_rtc.c, power off) */
	if (!sp_ready) {
		return ENXIO;
	}
	if (!allowed) {
		return EINVAL;
	}
	IOLockLock(sp_lock);
	uint16_t apid = sp_find_apid((sid << 8) | (addr >> 8));
	if (apid == SP_NO_APID || sp_poisoned[apid] || (sp_rd(sp_cfg, 0x700u + 4u * apid) & 7u) != 0) {
		IOLockUnlock(sp_lock);
		printf("SWEET CHARGE: no EE0 write channel for sid=%u addr=%#x\n", sid, addr);
		return apid == SP_NO_APID ? ENXIO : EIO;
	}
	if (!sp_chn[apid]) {
		sp_chn[apid] = ml_io_map(SP_CHN_PA + 0x10000u * apid, 0x1000);
	}
	vm_offset_t ch = sp_chn[apid];
	if (!ch) {
		IOLockUnlock(sp_lock);
		return ENOMEM;
	}
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(ch + 0x10u) = value;                    /* WDATA0 */
	__asm__ volatile("dsb osh" ::: "memory");
	*(volatile uint32_t *)(ch + 0x00u) = (addr & 0xffu) << 4;      /* EXT_WRITEL, BC=0 */
	__asm__ volatile("dsb osh" ::: "memory");
	for (unsigned i = 0; i < 1000; ++i) {
		uint32_t status = sp_rd(ch, 0x08u);
		if (status & 1u) {
			IOLockUnlock(sp_lock);
			return (status & 0x0eu) ? EIO : 0;
		}
		delay(1);
	}
	sp_poisoned[apid] = true;
	printf("SWEET CHARGE: SPMI write timeout sid=%u addr=%#x APID=%u disabled\n", sid, addr, apid);
	IOLockUnlock(sp_lock);
	return ETIMEDOUT;
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

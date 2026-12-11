/*
 * SWEET (macOS 27 on hotdogg, 2026-12-08): USB host bring-up for the native macOS USB stack.
 *
 * The Snapdragon's DWC3 (0x0a600000) is an xHCI host once its port capability says HOST. SweetUSBPCI.kext presents
 * its xHCI registers to IOPCIFamily as a PCI xHCI function so Apple's AppleUSBXHCIPCI drives it; before that kext
 * lets IOPCIFamily scan, it calls sweet_usbhost_prepare() here, which does what userland/usb/usbhost.c "dmatest"
 * proved on this phone:
 *   1. the controller's power domain and clocks are on (ABL leaves them on for fastboot; touching a gated block hangs)
 *   2. the apps SMMU passes the controller's stream (SID 0x140, Linux sm8150 iommus <&apps_smmu 0x140 0>) through
 *      untranslated: Qualcomm's hypervisor refuses S2CR bypass, so (as Linux's arm-smmu-qcom and adspd do) an S1
 *      context bank with SCTLR.M = 0. Without it the xHCI's first DRAM access ends in USBSTS.HSE.
 *   3. the high-speed-only setup dwc3-msm does (v30, userland/usb/usbhost.c phyfix/utmiswitch):
 *      a. the femto HS PHY (0x088e2000, DT "qcom,usb-hsphy-snps-femto") is left by the bootloader in charger
 *         detection: CFG0 UTMI data path + common control overrides on, UTMI_CTRL0 OPMODE non-driving. The PHY then
 *         ignores the controller and cannot chirp (a port reset gives full speed). Undone as phy-msm-snps-hs.c does.
 *      b. the USB 3 port's logic runs on the QMP SS PHY's PIPE clock, and that PHY is never brought up: the first
 *         write to PORTSC2 never completes and wedges every later port register write (PORTSC1 too, across HCRST),
 *         so AppleUSBXHCI could never clear a connect change or reset the port. dwc3_msm_switch_utmi: PIPE domain
 *         clocked from UTMI (QSCRATCH GENERAL_CFG PIPE_UTMI_CLK_SEL + PIPE3_PHYSTATUS_SW, gated around the switch).
 *   4. DWC3 GCTL.PRTCAPDIR = HOST, then an xHCI reset (HCRST), controller left halted for the xHCI driver.
 * The hypervisor traps apps SMMU accesses and decodes only a single base-register ldr/str (as sweet_pmem.c).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define GCC_PA          0x00100000ull
#define GCC_USB_PAGE    0x0000f000ull           /* GDSC 0xf004, master CBCR 0xf00c, NoC CBCR 0xf078 */
#define DWC3_PA         0x0a600000ull
#define DWC3_SIZE       0x00010000u
#define GCTL            0xc110u
#define HSPHY_PA        0x088e2000ull           /* femto HS PHY, 8-bit registers */
#define HSPHY_UTMI_CTRL0 0x3cu                  /* SLEEPM 0, OPMODE 4:3 */
#define HSPHY_CFG0      0x94u                   /* UTMI_PHY_DATAPATH_CTRL_OVERRIDE_EN 0, UTMI_PHY_CMN_CTRL_OVERRIDE_EN 1 */
#define QSCRATCH_PA     (DWC3_PA + 0xf8800ull)
#define QS_GENERAL_CFG  0x08u                   /* PIPE_UTMI_CLK_SEL 0, PIPE3_PHYSTATUS_SW 3, PIPE_UTMI_CLK_DIS 8 */
#define SMMU_PA         0x15000000ull
#define SMMU_SIZE       0x00100000u
#define USB_SID         0x140u
#define CB_CBAR         0x0001f000u             /* S1 translation, S2 bypass, as ABL's banks */
#define CB_CBA2R        0x00000001u             /* AArch64 */
#define CB_SCTLR        0x000000e0u             /* CFCFG | CFIE | CFRE, M = 0: no translation */

static vm_offset_t gcc_va, dwc3_va, smmu_va;
static int usbhost_state;                       /* 0 not tried, 1 ready, -errno failed */

static inline uint32_t
mmio_rd(vm_offset_t va)
{
	uint32_t v;
	__asm__ volatile ("ldr %w0, [%1]" : "=r"(v) : "r"((volatile uint32_t *)va) : "memory");
	return v;
}

static inline void
mmio_wr(vm_offset_t va, uint32_t v)
{
	__asm__ volatile ("str %w0, [%1]" : : "r"(v), "r"((volatile uint32_t *)va) : "memory");
}

#define SMMU(off)       (smmu_va + (off))

static int
usbhost_smmu_identity(void)
{
	uint32_t id0 = mmio_rd(SMMU(0x20)), id1 = mmio_rd(SMMU(0x24));
	uint32_t nsmr = id0 & 0xff, ncb = id1 & 0xff;
	uint32_t psize = (id1 >> 31) ? 0x10000 : 0x1000, npage = 1u << (((id1 >> 28) & 7) + 1);
	vm_offset_t gr1 = SMMU(psize), cb0 = SMMU((vm_offset_t)npage * psize);

	for (uint32_t i = 0; i < nsmr && i < 128; i++) {
		uint32_t smr = mmio_rd(SMMU(0x800 + 4 * i)), s2cr = mmio_rd(SMMU(0xc00 + 4 * i));
		uint32_t id = smr & 0x7fff, m = (smr >> 16) & 0x7fff;
		if ((smr >> 31) && ((id ^ USB_SID) & ~m) == 0) {
			uint32_t c = s2cr & 0xff;
			int good = ((s2cr >> 16) & 3) == 0 && c < ncb && mmio_rd(gr1 + 4 * c) == CB_CBAR &&
			    !(mmio_rd(cb0 + (vm_offset_t)c * psize) & 1);
			printf("SWEET USBHOST: SID %#x already in SMR%u (S2CR %08x, CB%u)%s\n", USB_SID, i, s2cr, c,
			    good ? ", untranslated: ok" : ": translated by someone else, not touching it");
			return good ? 0 : EBUSY;
		}
	}
	int cb = -1;
	for (uint32_t c = 5; c < ncb && c < 256 && cb < 0; c++) {    /* a bank already set up this way */
		if (mmio_rd(gr1 + 4 * c) == CB_CBAR && mmio_rd(cb0 + (vm_offset_t)c * psize) == CB_SCTLR) {
			cb = (int)c;
		}
	}
	uint64_t used[4] = { 0 };
	for (uint32_t i = 0; i < nsmr && i < 128; i++) {
		uint32_t smr = mmio_rd(SMMU(0x800 + 4 * i)), s2cr = mmio_rd(SMMU(0xc00 + 4 * i));
		if ((smr >> 31) && ((s2cr >> 16) & 3) == 0) {
			used[(s2cr & 0xff) / 64] |= 1ull << ((s2cr & 0xff) % 64);
		}
	}
	for (uint32_t c = 0; c < ncb && c < 256 && cb < 0; c++) {
		if (!(used[c / 64] & (1ull << (c % 64))) && !(mmio_rd(cb0 + (vm_offset_t)c * psize) & 1) &&
		    mmio_rd(gr1 + 4 * c) == 0) {
			cb = (int)c;
		}
	}
	if (cb < 0 || (uint64_t)(npage + (uint32_t)cb + 1) * psize > SMMU_SIZE) {
		printf("SWEET USBHOST: no free SMMU context bank\n");
		return ENOSPC;
	}
	vm_offset_t cbp = cb0 + (vm_offset_t)cb * psize;
	if (mmio_rd(gr1 + 4 * cb) != CB_CBAR || mmio_rd(cbp) != CB_SCTLR) {
		mmio_wr(cbp + 0x58, 0xffffffff);        /* FSR */
		mmio_wr(cbp + 0x20, 0);                 /* TTBR0 */
		mmio_wr(cbp + 0x24, 0);
		mmio_wr(cbp + 0x30, 0);                 /* TCR */
		mmio_wr(cbp + 0x10, 0);                 /* TCR2 */
		mmio_wr(cbp + 0x38, 0);                 /* MAIR */
		mmio_wr(cbp + 0x3c, 0);
		mmio_wr(gr1 + 0x800 + 4 * cb, CB_CBA2R);
		mmio_wr(gr1 + 4 * cb, CB_CBAR);
		mmio_wr(cbp, CB_SCTLR);
	}
	int slot = -1;
	for (uint32_t i = 0; i < nsmr && i < 128 && slot < 0; i++) {
		if (!(mmio_rd(SMMU(0x800 + 4 * i)) >> 31)) {
			slot = (int)i;
		}
	}
	if (slot < 0) {
		printf("SWEET USBHOST: no free SMMU stream match register\n");
		return ENOSPC;
	}
	mmio_wr(SMMU(0xc00 + 4 * slot), (uint32_t)cb);
	mmio_wr(SMMU(0x800 + 4 * slot), (1u << 31) | USB_SID);
	uint32_t smr = mmio_rd(SMMU(0x800 + 4 * slot)), s2cr = mmio_rd(SMMU(0xc00 + 4 * slot));
	int good = (smr >> 31) && (smr & 0x7fff) == USB_SID && (s2cr & 0xff) == (uint32_t)cb && ((s2cr >> 16) & 3) == 0;
	if (!good) {
		mmio_wr(SMMU(0xc00 + 4 * slot), 2u << 16);      /* nothing half-written: fault */
	}
	mmio_wr(SMMU(0x70), 0);                         /* TLBGSYNC */
	for (int i = 0; i < 1000 && (mmio_rd(SMMU(0x74)) & 1); i++) {
		delay(1000);
	}
	printf("SWEET USBHOST: SID %#x -> CB%d via SMR%d (SMR %08x S2CR %08x, SCTLR %08x): %s\n", USB_SID, cb, slot, smr,
	    s2cr, mmio_rd(cbp), good ? "untranslated" : "REFUSED by the hypervisor");
	return good ? 0 : EPERM;
}

/*
 * Called by SweetUSBPCI.kext before IOPCIFamily maps the xHCI. 0 = the controller is a halted, reset xHCI host whose
 * DMA reaches DRAM untranslated; *xhci_pa/*xhci_size = the register block to present as BAR0.
 */
/* v39: boot-arg sweetusbcorereset=0 skips the core soft reset (default on) */
static int
sweet_usbhost_coreresets(void)
{
	int on = 1;
	PE_parse_boot_argn("sweetusbcorereset", &on, sizeof(on));
	return on;
}

int sweet_usbhost_prepare(uint64_t *xhci_pa, uint64_t *xhci_size);
static int pipeutmi = 1;

int
sweet_usbhost_prepare(uint64_t *xhci_pa, uint64_t *xhci_size)
{
	if (usbhost_state != 0) {
		goto done;
	}
	usbhost_state = -EIO;
	gcc_va = ml_io_map((vm_offset_t)(GCC_PA + GCC_USB_PAGE), PAGE_SIZE);
	uint32_t gdsc = mmio_rd(gcc_va + 0x004), master = mmio_rd(gcc_va + 0x00c), noc = mmio_rd(gcc_va + 0x078);
	if (!(gdsc >> 31) || (master >> 31) || (noc >> 31)) {
		printf("SWEET USBHOST: controller unpowered or unclocked (GDSC %08x master %08x noc %08x): no USB host\n",
		    gdsc, master, noc);
		usbhost_state = -ENXIO;
		goto done;
	}
	smmu_va = ml_io_map((vm_offset_t)SMMU_PA, SMMU_SIZE);
	int err = usbhost_smmu_identity();
	if (err) {
		usbhost_state = -err;
		goto done;
	}
	dwc3_va = ml_io_map((vm_offset_t)DWC3_PA, DWC3_SIZE);
	uint32_t caplen = mmio_rd(dwc3_va) & 0xff, nports = mmio_rd(dwc3_va + 4) >> 24;
	if (caplen < 0x20 || nports == 0 || nports > 4) {
		printf("SWEET USBHOST: xHCI capability registers look wrong (CAPLENGTH %u, %u ports)\n", caplen, nports);
		goto done;
	}
	vm_offset_t op = dwc3_va + caplen;
	/*
	 * v39: the core comes from the bootloader's fastboot device mode and was switched to host without a core soft
	 * reset (Linux dwc3_core_init always does one first). v38: full-size (512-byte) HS bulk IN packets end in babble
	 * and an EOF2 port disable (SSD READ(10), the dock's hub) while short transfers work; RX FIFO 0 is the
	 * bootloader's 0x28 words. DCTL.CSFTRST (still in device mode here) as dwc3_core_soft_reset, then the
	 * bootloader's PHY interface, bus and frame timing settings put back (the reset clears them too); the FIFO
	 * sizes are left at whatever the reset gives (logged before and after).
	 */
	if (((mmio_rd(dwc3_va + GCTL) >> 12) & 3) == 2 && sweet_usbhost_coreresets()) {
		static const uint32_t keep[] = { 0xc100, 0xc104, 0xc11c, 0xc12c, 0xc200, 0xc2c0, 0xc608, 0xc630, GCTL };
		uint32_t saved[sizeof(keep) / sizeof(keep[0])];
		for (unsigned k = 0; k < sizeof(keep) / sizeof(keep[0]); k++) {
			saved[k] = mmio_rd(dwc3_va + keep[k]);
		}
		printf("SWEET USBHOST: before core reset: GRXFIFOSIZ %08x %08x %08x GTXFIFOSIZ %08x %08x %08x %08x\n",
		    mmio_rd(dwc3_va + 0xc380), mmio_rd(dwc3_va + 0xc384), mmio_rd(dwc3_va + 0xc388), mmio_rd(dwc3_va + 0xc300),
		    mmio_rd(dwc3_va + 0xc304), mmio_rd(dwc3_va + 0xc308), mmio_rd(dwc3_va + 0xc30c));
		mmio_wr(dwc3_va + 0xc704, mmio_rd(dwc3_va + 0xc704) | (1u << 30));      /* DCTL.CSFTRST */
		int r;
		for (r = 0; r < 1000 && (mmio_rd(dwc3_va + 0xc704) & (1u << 30)); r++) {
			delay(100);
		}
		delay(1000);
		for (unsigned k = 0; k < sizeof(keep) / sizeof(keep[0]); k++) {
			mmio_wr(dwc3_va + keep[k], saved[k]);
		}
		printf("SWEET USBHOST: core soft reset %s after %d00 us; after: GRXFIFOSIZ %08x %08x %08x GTXFIFOSIZ %08x %08x %08x %08x\n",
		    (mmio_rd(dwc3_va + 0xc704) & (1u << 30)) ? "STUCK" : "done", r, mmio_rd(dwc3_va + 0xc380),
		    mmio_rd(dwc3_va + 0xc384), mmio_rd(dwc3_va + 0xc388), mmio_rd(dwc3_va + 0xc300), mmio_rd(dwc3_va + 0xc304),
		    mmio_rd(dwc3_va + 0xc308), mmio_rd(dwc3_va + 0xc30c));
	}
	vm_offset_t phy = ml_io_map((vm_offset_t)HSPHY_PA, PAGE_SIZE), qs = ml_io_map((vm_offset_t)(QSCRATCH_PA & ~(uint64_t)PAGE_MASK), PAGE_SIZE);
	if (phy && qs) {
		qs += (vm_offset_t)(QSCRATCH_PA & PAGE_MASK);
		uint32_t cfg0 = mmio_rd(phy + HSPHY_CFG0) & 0xff, ctrl0 = mmio_rd(phy + HSPHY_UTMI_CTRL0) & 0xff;
		mmio_wr(phy + HSPHY_CFG0, cfg0 & ~1u);                  /* data path override off */
		mmio_wr(phy + HSPHY_UTMI_CTRL0, ctrl0 & ~0x18u);        /* OPMODE normal */
		mmio_wr(phy + HSPHY_CFG0, mmio_rd(phy + HSPHY_CFG0) & 0xff & ~2u);    /* common override off */
		uint32_t g = mmio_rd(qs + QS_GENERAL_CFG);
		/*
		 * Required: without it no root-port register takes writes (v40). v36-v39's babble + EOF2 on full-size HS
		 * packets was the SOF timer, fixed below (v41). Boot-arg sweetusbpipeutmi=0 leaves it off.
		 */
		pipeutmi = 1;
		PE_parse_boot_argn("sweetusbpipeutmi", &pipeutmi, sizeof(pipeutmi));
		if (pipeutmi) {
			mmio_wr(qs + QS_GENERAL_CFG, g | (1u << 8));            /* PIPE_UTMI_CLK_DIS */
			delay(10);
			mmio_wr(qs + QS_GENERAL_CFG, mmio_rd(qs + QS_GENERAL_CFG) | 1u | (1u << 3));
			delay(10);
			mmio_wr(qs + QS_GENERAL_CFG, mmio_rd(qs + QS_GENERAL_CFG) & ~(1u << 8));
			delay(1000);
		}
		printf("SWEET USBHOST: HS PHY CFG0 %02x -> %02x, UTMI_CTRL0 %02x -> %02x; GENERAL_CFG %08x -> %08x (PIPE domain on UTMI: %s)\n",
		    cfg0, mmio_rd(phy + HSPHY_CFG0) & 0xff, ctrl0, mmio_rd(phy + HSPHY_UTMI_CTRL0) & 0xff, g,
		    mmio_rd(qs + QS_GENERAL_CFG), pipeutmi ? "yes" : "no, USB 3 port not used");
	} else {
		printf("SWEET USBHOST: HS PHY / QSCRATCH map failed: ports may not take writes\n");
	}
	/*
	 * v36: GUCTL (0xc12c) is left 0d014802 by the bootloader: DTCT 0 (use DTFT) with DTFT 2, a device response
	 * timeout too short for a high-speed reply relayed by a hub: v35's USB 2 flash drive behind the dock's hub
	 * failed Address Device with Transaction Error every time while full-speed devices (split through the hub's TT)
	 * and the hub itself worked; DTFT 0x10 (the core's reset value) fixed it live.
	 */
	{
		uint32_t guctl = mmio_rd(dwc3_va + 0xc12cu);
		if ((guctl & 0x7ffu) < 0x10u) {
			mmio_wr(dwc3_va + 0xc12cu, (guctl & ~0x7ffu) | 0x10u);
		}
		printf("SWEET USBHOST: GUCTL %08x -> %08x (device response timeout DTFT 0x10)\n", guctl, mmio_rd(dwc3_va + 0xc12cu));
	}
	/*
	 * v41: with the PIPE domain on UTMI the SOF/ITP microframe timer runs from the 60 MHz UTMI clock, but the
	 * bootloader set it up for the 19.2 MHz ref_clk (GUCTL REFCLKPER 52, GFLADJ 8c80c8a0: REFCLK_LPM_SEL, DECR 12 +
	 * PLS1): measured 40 us microframes (MFINDEX 25000/s), so a 512-byte HS packet ran past EOF2 = babble and a
	 * disabled port. Measured live (usbhost mfindex): REFCLK_LPM_SEL off + 240MHZ_DECR 4 (480/60) = exactly 125 us;
	 * SOFITPSYNC off; REFCLKPER 16 and FLADJ 5208 (dwc3_ref_clk_period's values for 60 MHz) for the LPM paths.
	 */
	if (pipeutmi) {
		uint32_t gu = mmio_rd(dwc3_va + 0xc12cu), gf = mmio_rd(dwc3_va + 0xc630u), gc = mmio_rd(dwc3_va + GCTL);
		mmio_wr(dwc3_va + 0xc12cu, (gu & 0x003fffffu) | (16u << 22));
		mmio_wr(dwc3_va + 0xc630u, (gf & 0x004000ffu) | (4u << 24) | (5208u << 8));
		mmio_wr(dwc3_va + GCTL, gc & ~(1u << 10));
		printf("SWEET USBHOST: SOF timer on 60 MHz UTMI: GUCTL %08x -> %08x, GFLADJ %08x -> %08x, GCTL %08x -> %08x\n",
		    gu, mmio_rd(dwc3_va + 0xc12cu), gf, mmio_rd(dwc3_va + 0xc630u), gc, mmio_rd(dwc3_va + GCTL));
	}
	uint32_t gctl = mmio_rd(dwc3_va + GCTL);
	if (((gctl >> 12) & 3) != 1) {
		mmio_wr(dwc3_va + GCTL, (gctl & ~(3u << 12)) | (1u << 12));
		delay(10000);
	}
	if (mmio_rd(op) & 1) {                          /* USBCMD.RS: halt first */
		mmio_wr(op, mmio_rd(op) & ~1u);
		for (int i = 0; i < 100 && !(mmio_rd(op + 4) & 1); i++) {
			delay(1000);
		}
	}
	mmio_wr(op, 1u << 1);                           /* HCRST */
	int i;
	for (i = 0; i < 500 && ((mmio_rd(op) & 2) || (mmio_rd(op + 4) & (1u << 11))); i++) {
		delay(1000);
	}
	printf("SWEET USBHOST: DWC3 GCTL %08x -> %08x (HOST), xHCI reset %s after %d ms, %u ports, USBSTS %08x\n", gctl,
	    mmio_rd(dwc3_va + GCTL), i < 500 ? "done" : "TIMED OUT", i, nports, mmio_rd(op + 4));
	if (i >= 500) {
		goto done;
	}
	usbhost_state = 1;
done:
	if (usbhost_state == 1) {
		if (xhci_pa) {
			*xhci_pa = DWC3_PA;
		}
		if (xhci_size) {
			*xhci_size = 0x100000;          /* the PCI BAR: 1 MiB, naturally aligned at 0x0a600000 */
		}
		return 0;
	}
	return usbhost_state < 0 ? -usbhost_state : EIO;
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

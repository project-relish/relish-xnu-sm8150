/*
 * Copyright (c) 2021 Apple Inc. All rights reserved.
 */

#include <stdint.h>
#include <arm64/proc_reg.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <machine/atomic.h>
#include <machine/machine_routines.h>
#include <pexpert/device_tree.h>
#include <pexpert/arm64/board_config.h>

#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <libkern/section_keywords.h>
SECURITY_READ_ONLY_LATE(uint32_t) sweet_vtimer_intid = SWEET_VTIMER_INTID;
#endif


#if HAS_GIC_V3
#define GICR_WAKE_TIMEOUT_NS (1000000000ULL) // timeout for redistributor wakeup (default 1s)
MACHINE_TIMEOUT(gicr_wake_timeout_ns, "gicr-wake-timeout", GICR_WAKE_TIMEOUT_NS, MACHINE_TIMEOUT_UNIT_NSEC, NULL);

static vm_offset_t gicd_base;
static vm_offset_t gicr_base;
static vm_offset_t gicr_size;

static uint32_t
_gic_read32(vm_offset_t addr)
{
	return *((volatile uint32_t *) addr);
}

static uint64_t
_gic_read64(vm_offset_t addr)
{
	return *((volatile uint64_t *) addr);
}

static void
_gic_write32(vm_offset_t addr, uint32_t value)
{
	*((volatile uint32_t *) addr) = value;
}

#define gicd_read32(offset) (_gic_read32(gicd_base + (offset)))
#define gicd_write32(offset, data) (_gic_write32(gicd_base + (offset), (data)))
#define gicr_read32(offset) (_gic_read32(gicr_pe_base + (offset)))
#define gicr_write32(offset, data) (_gic_write32(gicr_pe_base + (offset), (data)))
#define gicr_read64(offset) (_gic_read64(gicr_pe_base + (offset)))

#if defined(ARM64_BOARD_CONFIG_SWEET)
/*
 * 2026-11-27 (Claude): one shared peripheral interrupt on, as a level-triggered Group 1 IRQ routed to the boot
 * CPU (as Linux's gic_dist_config / gic_set_affinity leave it). sleh_irq hands it on by INTID. 0 = done.
 */
static int
gic_enable_spi(uint32_t intid, bool edge)
{
	if (gicd_base == 0 || intid < 32 || intid >= 1020) {
		return -1;
	}
	uint32_t word = intid / 32, bit = 1U << (intid % 32);
	gicd_write32(0x180 + 4 * word, bit);                                             /* GICD_ICENABLER: off while it changes */
	while (gicd_read32(GICD_CTLR) & GICD_CTLR_RWP) {
	}
	gicd_write32(0x80 + 4 * word, gicd_read32(0x80 + 4 * word) | bit);             /* GICD_IGROUPR: group 1 */
	gicd_write32(0xd00 + 4 * word, gicd_read32(0xd00 + 4 * word) & ~bit);          /* GICD_IGRPMODR: non-secure */
	uint32_t cfg = 0xc00 + 4 * (intid / 16), shift = 2 * (intid % 16) + 1;
	gicd_write32(cfg, (gicd_read32(cfg) & ~(1U << shift)) | ((edge ? 1U : 0U) << shift)); /* GICD_ICFGR */
	uint32_t pri = 0x400 + (intid & ~3U), pshift = 8 * (intid & 3);
	gicd_write32(pri, (gicd_read32(pri) & ~(0xffU << pshift)) | (0xa0U << pshift));  /* GICD_IPRIORITYR */
	uint64_t mpidr = __builtin_arm_rsr64("MPIDR_EL1");
	uint64_t route = mpidr & 0xff00ffffffULL;                                         /* Aff3.Aff2.Aff1.Aff0, IRM 0 */
	*(volatile uint32_t *)(gicd_base + 0x6000 + 8 * intid) = (uint32_t)route;       /* GICD_IROUTER */
	*(volatile uint32_t *)(gicd_base + 0x6000 + 8 * intid + 4) = (uint32_t)(route >> 32);
	__builtin_arm_dsb(0xf);                                                          /* DSB SY */
	gicd_write32(0x100 + 4 * word, bit);                                             /* GICD_ISENABLER */
	while (gicd_read32(GICD_CTLR) & GICD_CTLR_RWP) {
	}
	kprintf("SWEET GIC: SPI INTID %u on (%s), routed to MPIDR %#llx\n", intid, edge ? "edge" : "level", route);
	return 0;
}

int
sweet_gic_enable_spi(uint32_t intid)
{
	return gic_enable_spi(intid, false);
}

/* relish82: one that is only pulsed (the DSPs' and the modem's doorbells); the controller keeps it till it is taken */
int sweet_gic_enable_spi_edge(uint32_t intid);
int
sweet_gic_enable_spi_edge(uint32_t intid)
{
	return gic_enable_spi(intid, true);
}

/*
 * 2026-12-08: a small SPI dispatch table for drivers outside this file (the macOS USB host's interrupt controller in
 * SweetUSBPCI.kext registers the DWC3's line here). sleh_irq calls sweet_spi_dispatch for every SPI that is not the
 * GPU's; a handler runs in primary interrupt context, before the EOI. Level lines: the handler (or the IOKit
 * interrupt event source behind it) masks the line with sweet_spi_mask until the device is quiet.
 */
#define SWEET_SPI_SLOTS 32
static struct {
	uint32_t intid;
	void (*fn)(void *arg, uint32_t intid);
	void *arg;
} sweet_spi_table[SWEET_SPI_SLOTS];

/* 1: nobody has it, or FN itself */
int sweet_spi_is_free(uint32_t intid, void (*fn)(void *arg, uint32_t intid));
int
sweet_spi_is_free(uint32_t intid, void (*fn)(void *arg, uint32_t intid))
{
	for (int i = 0; i < SWEET_SPI_SLOTS; i++) {
		if (sweet_spi_table[i].fn != NULL && sweet_spi_table[i].intid == intid) {
			return sweet_spi_table[i].fn == fn;
		}
	}
	return intid != SWEET_GPU_INTID;
}

int
sweet_spi_register(uint32_t intid, void (*fn)(void *arg, uint32_t intid), void *arg)
{
	if (gicd_base == 0 || intid < 32 || intid >= 1020 || fn == NULL) {
		return -1;
	}
	for (int i = 0; i < SWEET_SPI_SLOTS; i++) {
		if (sweet_spi_table[i].fn == NULL || sweet_spi_table[i].intid == intid) {
			sweet_spi_table[i].arg = arg;
			sweet_spi_table[i].intid = intid;
			__builtin_arm_dmb(0xb);                 /* DMB ISH: arg/intid before fn */
			sweet_spi_table[i].fn = fn;
			return 0;
		}
	}
	return -1;
}

/* relish81: the core that takes it (any level interrupt; sweet_idle.c's timer goes to the core it is set for) */
int sweet_spi_route(uint32_t intid, uint64_t mpidr);
int
sweet_spi_route(uint32_t intid, uint64_t mpidr)
{
	if (gicd_base == 0 || intid < 32 || intid >= 1020) {
		return -1;
	}
	const uint64_t route = mpidr & 0xff00ffffffULL;
	*(volatile uint32_t *)(gicd_base + 0x6000 + 8 * intid) = (uint32_t)route;
	*(volatile uint32_t *)(gicd_base + 0x6000 + 8 * intid + 4) = (uint32_t)(route >> 32);
	__builtin_arm_dsb(0xf);
	return 0;
}

/* an IPI with nothing to do: it only wakes that core (as SweetCPU::signalCPU sends them) */
void sweet_sgi(uint64_t mpidr);
void
sweet_sgi(uint64_t mpidr)
{
	const uint64_t sgi = (((mpidr >> 32) & 0xff) << 48) | (((mpidr >> 16) & 0xff) << 32) | (((mpidr >> 8) & 0xff) << 16) |
	    ((uint64_t)SWEET_IPI_SGI << 24) | (1ULL << (mpidr & 0xf));
	__builtin_arm_dsb(0xa);
	__builtin_arm_wsr64("ICC_SGI1R_EL1", sgi);
	__builtin_arm_isb(0xf);
}

int
sweet_spi_mask(uint32_t intid, int masked)
{
	if (gicd_base == 0 || intid < 32 || intid >= 1020) {
		return -1;
	}
	uint32_t word = intid / 32, bit = 1U << (intid % 32);
	gicd_write32((masked ? 0x180 : 0x100) + 4 * word, bit);      /* GICD_ICENABLER / GICD_ISENABLER */
	if (masked) {
		while (gicd_read32(GICD_CTLR) & GICD_CTLR_RWP) {
		}
	}
	return 0;
}

int
sweet_spi_dispatch(uint32_t intid)
{
	for (int i = 0; i < SWEET_SPI_SLOTS; i++) {
		if (sweet_spi_table[i].fn != NULL && sweet_spi_table[i].intid == intid) {
			sweet_spi_table[i].fn(sweet_spi_table[i].arg, intid);
			return 1;
		}
	}
	return 0;
}
#endif

static vm_offset_t
find_gicr_pe_base()
{
	// We only care about aff1 and aff0
	uint32_t phys_id = __builtin_arm_rsr64("MPIDR_EL1") & (MPIDR_AFF1_MASK | MPIDR_AFF0_MASK);

	for (vm_offset_t offset = 0; offset < gicr_size; offset += GICR_PE_SIZE) {
		vm_offset_t gicr_pe_base = gicr_base + offset;
		uint64_t gicr_typer = gicr_read64(GICR_TYPER);
		uint32_t aff_value = (uint32_t) (gicr_typer >> GICR_TYPER_AFFINITY_VALUE_SHIFT) & (MPIDR_AFF1_MASK | MPIDR_AFF0_MASK);

		if (phys_id == aff_value) {
			return gicr_pe_base;
		}

		if (gicr_typer & GICR_TYPER_LAST) {
			break;
		}
	}

	panic("%s: cannot find GICR base for core %u", __func__, ml_get_cpu_number(phys_id));
}

void
pe_init_fiq()
{
	int error;
	DTEntry entry;

	// gicd_base is 0x0 only before it's initialized by the boot processor.
	// Avoid calling SecureDT* routines on secondary processors to avoid
	// race conditions because they are not thread-safe.
	if (!gicd_base) {
		// Find GIC DT node
		error = SecureDTLookupEntry(NULL, "/arm-io/gic", &entry);
		if (error != kSuccess) {
			panic("%s: cannot find GIC node in DT", __func__);
		}

		// Find "reg" property
		void const *prop;
		unsigned int prop_size;
		error = SecureDTGetProperty(entry, "reg", &prop, &prop_size);
		if (error != kSuccess) {
			panic("%s: cannot find GIC MMIO regions in DT", __func__);
		}

		// Need at least GICD base, GICD size, GICR base and GICR size
		if (prop_size < 4 * sizeof(uint64_t)) {
			panic("%s: incorrect reg property size in GIC DT node; expecting 32 bytes but got %u bytes", __func__, prop_size);
		}

#if defined(ARM64_BOARD_CONFIG_SWEET)
		void const *timer_prop;
		unsigned int timer_size;
		if (SecureDTGetProperty(entry, "virtual-timer-intid", &timer_prop, &timer_size) == kSuccess) {
			if (timer_size != sizeof(uint32_t)) {
				panic("%s: invalid virtual-timer-intid size %u", __func__, timer_size);
			}
			uint32_t intid = *(const uint32_t *)timer_prop;
			if (intid < 16 || intid >= 32) {
				panic("%s: virtual timer INTID %u is not a PPI", __func__, intid);
			}
			sweet_vtimer_intid = intid;
		}
		kprintf("SWEET GIC: virtual timer INTID %u\n", sweet_vtimer_intid);
#endif

		vm_offset_t soc_base_phys = pe_arm_get_soc_base_phys();

		uint64_t const gicd_base_prop = ((uint64_t const *) prop)[0];
		uint64_t const gicd_size_prop = ((uint64_t const *) prop)[1];
		uint64_t const gicr_base_prop = ((uint64_t const *) prop)[2];
		uint64_t const gicr_size_prop = ((uint64_t const *) prop)[3];

		// Find GICD base address
		gicd_base = ml_io_map(soc_base_phys + gicd_base_prop, gicd_size_prop);

		if (!gicd_base) {
			panic("%s: cannot map GICD region", __func__);
		}

		// Find GICR base address
		gicr_base = ml_io_map(soc_base_phys + gicr_base_prop, gicr_size_prop);

		if (!gicr_base) {
			panic("%s: cannot map GICR region", __func__);
		}

		gicr_size = gicr_size_prop;
	}

	// Find the redistributor for this processor
	vm_offset_t gicr_pe_base = find_gicr_pe_base();

	// Mark this PE to be awake
	uint32_t gicr_waker = gicr_read32(GICR_WAKER);
	if (gicr_waker & GICR_WAKER_CHILDRENASLEEP) {
		gicr_waker &= ~GICR_WAKER_PROCESSORSLEEP;

		gicr_write32(GICR_WAKER, gicr_waker);

		uint64_t gicr_wake_deadline;
		nanoseconds_to_deadline(os_atomic_load(&gicr_wake_timeout_ns, relaxed), &gicr_wake_deadline);
		while (gicr_read32(GICR_WAKER) & GICR_WAKER_CHILDRENASLEEP) {
			// Spin
			if (gicr_wake_timeout_ns > 0 && mach_absolute_time() > gicr_wake_deadline) {
				panic("%s: core %u timed out waiting for redistributor to wake up",
				    __func__, ml_get_cpu_number_local());
			}
		}
	}

	// Configure timers and legacy FIQ to be group 0
#if defined(ARM64_BOARD_CONFIG_SWEET)
	/* TrustZone owns Group 0. Our timer and IPIs arrive as Group 1 IRQs. */
	gicr_write32(GICR_IGROUPR0, 0xFFFFFFFF);
	for (unsigned int i = 0; i < 32; i += 4) {
		gicr_write32(GICR_IPRIORITYR0 + i, 0xA0A0A0A0);
	}
	gicr_write32(GICR_ISENABLER0, (1U << sweet_vtimer_intid) | (1U << SWEET_IPI_SGI));
#else
	gicr_write32(GICR_IGROUPR0, 0x81FFFFFF);

	// Enable PPI 27
	gicr_write32(GICR_ISENABLER0, (1 << 27));
#endif

	// Enable system register access
	uint64_t icc_sre = __builtin_arm_rsr64("ICC_SRE_EL1");
	icc_sre |= ICC_SRE_SRE;
	__builtin_arm_wsr64("ICC_SRE_EL1", icc_sre);
	__builtin_arm_isb(ISB_SY);

	// Set priority masks and binary point for group 0
#if defined(ARM64_BOARD_CONFIG_SWEET)
	__builtin_arm_wsr64("ICC_BPR1_EL1", 0);
#else
	__builtin_arm_wsr64("ICC_BPR0_EL1", 0);
#endif
	__builtin_arm_wsr64("ICC_PMR_EL1", 0xFF);

	// Set EOI mode of this processor
	uint64_t icc_ctlr = __builtin_arm_rsr64("ICC_CTLR_EL1");
	icc_ctlr &= ~ICC_CTLR_EOIMODE;
	__builtin_arm_wsr64("ICC_CTLR_EL1", icc_ctlr);

	// Enable the forwarding of the vtimer interrupt
	uint32_t gicd_ctlr = gicd_read32(GICD_CTLR);
#if defined(ARM64_BOARD_CONFIG_SWEET)
	gicd_ctlr |= GICD_CTLR_ARE_NS | GICD_CTLR_ENABLEGRP1A | GICD_CTLR_ENABLEGRP1;
	gicd_write32(GICD_CTLR, gicd_ctlr);
	while (gicd_read32(GICD_CTLR) & GICD_CTLR_RWP) { }
	__builtin_arm_wsr64("ICC_IGRPEN1_EL1", 1);
#else
	gicd_ctlr |= GICD_CTLR_ENABLEGRP0;
	gicd_write32(GICD_CTLR, gicd_ctlr);
	__builtin_arm_wsr64("ICC_IGRPEN0_EL1", 1);
#endif
	__builtin_arm_isb(ISB_SY);
}
#else
void
pe_init_fiq()
{
}
#endif

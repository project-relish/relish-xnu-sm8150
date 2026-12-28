/*
 * SM8150 (guacamole) CPUs for SWEET through XNU's legacy IOCPU interface and PSCI.
 * The architected timer and SGI1 already enter through pe_fiq/sleh_irq.
 *
 * xnu-12377 boots a processor inside ml_processor_register() (processor_boot ->
 * processor_dostartup -> cpu_start -> PE_cpu_start_internal -> startCPU), and
 * processor_start() from a driver is a no-op. So: the boot CPU registers in its
 * nub's start(); the secondaries' nubs only publish themselves, and a kernel
 * thread registers them one by one once every selected nub is present (never
 * wait in a nub's start(): matching may be serialized), waits for each to come
 * alive (initCPU + its self-SGI delivered), and then completes CPU init once.
 * Ported from the iOS 16 kernel's patches 0065/0078 (8 cores, PSCI CPU_ON).
 * CPU_OFF, suspend and cluster power management are not implemented.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOCPU.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <arm64/proc_reg.h>
#include <machine/atomic.h>
#include <kern/clock.h>
#include <kern/processor.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" void sweet_secondary_entry(void);
extern "C" boolean_t sweet_cpu_signal_is_enabled(unsigned int cpu);

class SweetCPU;
static SweetCPU *sweet_cpus[MAX_CPUS];
static uint32_t sweet_cpus_present;

/* SMCCC 1.0: x0 is the signed PSCI result; do not assume x1-x17 survive. */
static int32_t
sweet_psci_cpu_on(uint64_t target, uint64_t entry, uint64_t context)
{
	register uint64_t x0 __asm__("x0") = 0xC4000003ULL;
	register uint64_t x1 __asm__("x1") = target;
	register uint64_t x2 __asm__("x2") = entry;
	register uint64_t x3 __asm__("x3") = context;
	__asm__ volatile ("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) : :
                 "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
                 "x14", "x15", "x16", "x17", "cc", "memory");
	return (int32_t)x0;
}

class SweetCPU : public IOCPU {
	OSDeclareDefaultStructors(SweetCPU);
	const OSSymbol *cpuName = NULL;
	uint32_t initialized = 0; /* release/acquire publication from initCPU */

	kern_return_t registerProcessor(void);
	static void finishStartup(void);

public:
	static void startSecondaries(void *arg, wait_result_t result);
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;
	void initCPU(bool boot) APPLE_KEXT_OVERRIDE;
	void quiesceCPU(void) APPLE_KEXT_OVERRIDE;
	kern_return_t startCPU(vm_offset_t start_paddr, vm_offset_t arg_paddr) APPLE_KEXT_OVERRIDE;
	void haltCPU(void) APPLE_KEXT_OVERRIDE;
	void signalCPU(IOCPU *target) APPLE_KEXT_OVERRIDE;
	const OSSymbol *getCPUName(void) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetCPU, IOCPU);

kern_return_t
SweetCPU::registerProcessor(void)
{
	const ml_topology_cpu_t *cpu = &ml_get_topology_info()->cpus[getCPUNumber()];
	ml_processor_info_t info = {};
	info.cpu_id = reinterpret_cast<cpu_id_t>(this);
	info.phys_id = cpu->phys_id;
	info.log_id = cpu->cpu_id;
	info.cluster_id = cpu->cluster_id;
	info.cluster_type = cpu->cluster_type;
	info.l2_cache_id = cpu->l2_cache_id;
	info.l2_cache_size = cpu->l2_cache_size;
	info.l3_cache_id = cpu->l3_cache_id;
	info.l3_cache_size = cpu->l3_cache_size;
	perfmon_interrupt_handler_func pmi_handler = NULL;
	/* Boots the processor (12377): the boot CPU synchronously, a secondary through startCPU (PSCI). */
	kern_return_t result = ml_processor_register(&info, &machProcessor, &ipi_handler, &pmi_handler);
	if (result == KERN_SUCCESS && pmi_handler != NULL) {
		panic("SWEET CPU: PMI routing is not implemented");
	}
	return result;
}

bool
SweetCPU::start(IOService *provider)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	OSNumber *logical = OSDynamicCast(OSNumber, provider->getProperty("logical-cpu-id"));
	OSData *reg = OSDynamicCast(OSData, provider->getProperty("reg"));

	/* cpus=N leaves the other cores out of the topology: their nubs do not start. */
	if (logical == NULL || reg == NULL || reg->getLength() != sizeof(uint32_t) ||
	    logical->unsigned32BitValue() >= topology->num_cpus) {
		return false;
	}
	const ml_topology_cpu_t *cpu = &topology->cpus[logical->unsigned32BitValue()];
	if (*(const uint32_t *)reg->getBytesNoCopy() != cpu->phys_id) {
		return false;
	}
	/* MPIDR Aff1 = core: 0x000-0x500 A55, 0x600/0x700 A76 */
	if (cpu->phys_id > 0x700 || (cpu->phys_id & 0xff) != 0 ||
	    topology->num_cpus > SWEET_SMP_MAX_CPUS) {
		panic("SWEET CPU: invalid topology cpu=%u mpidr=0x%x count=%u",
		    cpu->cpu_id, cpu->phys_id, topology->num_cpus);
	}
	if (!IOCPU::start(provider)) {
		return false;
	}
	cpuName = OSSymbol::withCStringNoCopy("Kryo 485");
	if (cpuName == NULL) {
		return false;
	}
	setCPUNumber(cpu->cpu_id);
	__atomic_store_n(&sweet_cpus[cpu->cpu_id], this, __ATOMIC_RELEASE);

	if (cpu == topology->boot_cpu) {
		if (cpu->cpu_id != 0 || cpu->phys_id != 0) {
			panic("SWEET CPU: expected boot MPIDR 0 and logical CPU 0");
		}
		kern_return_t result = registerProcessor();
		if (result != KERN_SUCCESS) {
			panic("SWEET CPU: boot CPU ml_processor_register failed: %d", result);
		}
		if (getCPUState() != kIOCPUStateRunning) {
			panic("SWEET CPU: boot CPU not running after ml_processor_register (state %d)",
			    (int)getCPUState());
		}
		/*
		 * relish82: its own first IPI too (initCPU sends the others theirs). Without it SIGPdisabled stayed set for good:
		 * cpu_idle() never let core 0 rest, it spun in the idle loop from boot on, and no other core could signal it.
		 */
		signalCPU(this);
		uint64_t deadline;
		nanoseconds_to_deadline(NSEC_PER_SEC, &deadline);
		while (!sweet_cpu_signal_is_enabled(0) && mach_absolute_time() < deadline) {
			IOSleep(1);
		}
		IOLog("SWEET CPU: cpu=0 signals %s\n", sweet_cpu_signal_is_enabled(0) ? "on" : "OFF: it cannot idle");
	}
	registerService();
	__atomic_add_fetch(&sweet_cpus_present, 1, __ATOMIC_ACQ_REL);

	if (cpu == topology->boot_cpu) {
		if (topology->num_cpus == 1) {
			finishStartup();
		} else {
			thread_t thread;
			kern_return_t kr = kernel_thread_start(&SweetCPU::startSecondaries, NULL, &thread);
			if (kr != KERN_SUCCESS) {
				panic("SWEET CPU: cannot create startup thread: %d", kr);
			}
			thread_deallocate(thread);
		}
	}
	return true;
}

/* Exactly once, after every selected CPU has completed initCPU(). */
void
SweetCPU::finishStartup(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	SweetCPU *boot = __atomic_load_n(&sweet_cpus[topology->boot_cpu->cpu_id], __ATOMIC_ACQUIRE);
	ml_cpu_init_completed();
	boot->cpusRunning();
	IOService::publishResource(gIOAllCPUInitializedKey, kOSBooleanTrue);
	ml_set_max_cpus(topology->max_cpu_id + 1);
	IOLog("SWEET CPU: %u CPU(s) running\n", topology->num_cpus);
}

void
SweetCPU::startSecondaries(void *arg __unused, wait_result_t result __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	IOLog("SWEET CPU: starting %u secondary CPU(s) (cpus=, max %u)\n",
	    topology->num_cpus - 1, SWEET_SMP_MAX_CPUS);

	uint64_t deadline;
	nanoseconds_to_deadline(10 * NSEC_PER_SEC, &deadline);
	while (__atomic_load_n(&sweet_cpus_present, __ATOMIC_ACQUIRE) != topology->num_cpus) {
		if (mach_absolute_time() > deadline) {
			for (unsigned int i = 0; i < topology->num_cpus; i++) {
				if (__atomic_load_n(&sweet_cpus[i], __ATOMIC_ACQUIRE) == NULL) {
					IOLog("SWEET CPU: cpu=%u nub never started (IOKit matching timeout)\n", i);
				}
			}
			panic("SWEET CPU: CPU nub matching timeout");
		}
		IOSleep(1);
	}
	for (unsigned int i = 0; i < topology->num_cpus; i++) {
		if (&topology->cpus[i] == topology->boot_cpu) {
			continue;
		}
		SweetCPU *cpu = __atomic_load_n(&sweet_cpus[i], __ATOMIC_ACQUIRE);
		kern_return_t kr = cpu->registerProcessor();
		if (kr != KERN_SUCCESS) {
			panic("SWEET CPU: cpu=%u ml_processor_register failed: %d", i, kr);
		}
		nanoseconds_to_deadline(5 * NSEC_PER_SEC, &deadline);
		while (__atomic_load_n(&cpu->initialized, __ATOMIC_ACQUIRE) == 0 ||
		    !sweet_cpu_signal_is_enabled(i)) {
			if (mach_absolute_time() > deadline) {
				panic("SWEET CPU: cpu=%u mpidr=0x%x not alive after 5 s (initialized %u, signals %s)",
				    i, topology->cpus[i].phys_id, __atomic_load_n(&cpu->initialized, __ATOMIC_ACQUIRE),
				    sweet_cpu_signal_is_enabled(i) ? "on" : "off");
			}
			IOSleep(1);
		}
		IOLog("SWEET CPU: cpu=%u mpidr=0x%x came alive; SGI1 OK\n", i, topology->cpus[i].phys_id);
	}
	finishStartup();
	thread_terminate(current_thread());
}

void
SweetCPU::free(void)
{
	OSSafeReleaseNULL(cpuName);
	IOCPU::free();
}

void
SweetCPU::initCPU(bool boot)
{
	if (!boot) {
		panic("SWEET CPU: cpu=%u resume is not implemented", getCPUNumber());
	}
	assert(cpu_number() == (int)getCPUNumber());

	ml_broadcast_cpu_event(CPU_BOOTED, getCPUNumber());
	if (getCPUNumber() != (UInt32)ml_get_boot_cpu_number()) {
		/* Secondary startup runs with IRQs masked: queue the self-IPI and return; it clears
		 * SIGPdisabled once this CPU unmasks IRQs (startSecondaries waits for that). */
		signalCPU(this);
	}
	setCPUState(kIOCPUStateRunning);
	__atomic_store_n(&initialized, 1, __ATOMIC_RELEASE);
}

void
SweetCPU::signalCPU(IOCPU *target)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	unsigned int logical = target->getCPUNumber();
	if (logical >= topology->num_cpus) {
		panic("SWEET CPU: invalid SGI target %u", logical);
	}
	/* Use the TARGET affinity, including Aff1, never the sender's MPIDR. */
	uint64_t mpidr = topology->cpus[logical].phys_id;
	unsigned int aff0 = mpidr & 0xff;
	if (aff0 >= 16) {
		panic("SWEET CPU: SGI target requires unsupported range selector");
	}
	uint64_t sgi = (((mpidr >> 32) & 0xff) << 48) |
	    (((mpidr >> 16) & 0xff) << 32) |
	    (((mpidr >> 8) & 0xff) << 16) |
	    ((uint64_t)SWEET_IPI_SGI << 24) | (1ULL << aff0);
	__builtin_arm_dsb(DSB_ISHST);
	__builtin_arm_wsr64("ICC_SGI1R_EL1", sgi);
	__builtin_arm_isb(ISB_SY);
}

kern_return_t
SweetCPU::startCPU(vm_offset_t start_paddr, vm_offset_t arg_paddr)
{
	const ml_topology_cpu_t *cpu = &ml_get_topology_info()->cpus[getCPUNumber()];
	/* cpu_start() passes NULL,NULL: the reset vector finds the CPU data by MPIDR. */
	if (start_paddr != 0 || arg_paddr != 0 || cpu->phys_id == 0 ||
	    __atomic_load_n(&initialized, __ATOMIC_ACQUIRE) != 0) {
		panic("SWEET CPU: cpu=%u unsupported restart", getCPUNumber());
	}
	vm_offset_t entry = ml_static_vtop((vm_offset_t)&sweet_secondary_entry);
	__builtin_arm_dsb(DSB_SY);
	int32_t rc = sweet_psci_cpu_on(cpu->phys_id, entry, getCPUNumber());
	IOLog("SWEET CPU: cpu=%u PSCI CPU_ON mpidr=0x%x entry_pa=0x%llx rc=%d\n",
	    getCPUNumber(), cpu->phys_id, (uint64_t)entry, rc);
	/* cpu_start() ignores PE_cpu_start's result; do not carry on silently. */
	if (rc != 0) {
		panic("SWEET CPU: cpu=%u PSCI CPU_ON failed: %d", getCPUNumber(), rc);
	}
	return KERN_SUCCESS;
}

void
SweetCPU::quiesceCPU(void)
{
	panic("SWEET CPU: CPU quiesce is not implemented");
}

void
SweetCPU::haltCPU(void)
{
	panic("SWEET CPU: CPU halt/suspend is not implemented");
}

const OSSymbol *
SweetCPU::getCPUName(void)
{
	return cpuName;
}
#endif /* SWEET */

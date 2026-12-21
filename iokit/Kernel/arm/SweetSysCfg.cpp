/*
 * SWEET (2026-12-21): a stand-in AppleDiagnosticDataAccessReadOnly, the service Apple's devices read their system
 * configuration (syscfg: serial-like keys, housing colour) through. MobileGestalt waits for it to appear when a
 * question needs syscfg, and AppKit asks one in every app's start (NSApplication init -> NSColorGetUserAccentColor
 * -> the hardware accent colour): with no such service every macOS app waited out MobileGestalt's ~7.6 s timeout
 * before it started (DTrace on hotdogg, relish26: IOServiceAddMatchingNotification for
 * AppleDiagnosticDataAccessReadOnly at 230 ms, the next IOKit call at 7865 ms). The service is there now, so the wait
 * ends at once; it opens no user client, so every syscfg question is simply answered "not present". Published on both
 * OSes (iOS keeps MobileGestalt's cached answers, but asks the same way when its cache misses).
 */
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#include <kern/thread_call.h>

class AppleDiagnosticDataAccessReadOnly : public IOService {
	OSDeclareDefaultStructors(AppleDiagnosticDataAccessReadOnly);
public:
	IOReturn newUserClient(task_t, void *, UInt32, IOUserClient **handler) override
	{
		if (handler) {
			*handler = NULL;
		}
		return kIOReturnUnsupported;
	}
};
OSDefineMetaClassAndStructors(AppleDiagnosticDataAccessReadOnly, IOService);

static thread_call_t gSweetSysCfgCall;

static void
sweet_syscfg_publish_now(thread_call_param_t, thread_call_param_t)
{
	AppleDiagnosticDataAccessReadOnly *s = OSTypeAlloc(AppleDiagnosticDataAccessReadOnly);
	if (!s || !s->init()) {
		OSSafeReleaseNULL(s);
		IOLog("SWEET SYSCFG: allocation failed\n");
		return;
	}
	if (!s->attach(IOService::getResourceService())) {
		s->release();
		IOLog("SWEET SYSCFG: attach failed\n");
		return;
	}
	s->registerService();
	IOLog("SWEET SYSCFG: AppleDiagnosticDataAccessReadOnly published (no syscfg: every key absent)\n");
	s->release();
}

extern "C" void sweet_syscfg_publish(void);
extern "C" void
sweet_syscfg_publish(void)
{
	if (gSweetSysCfgCall) {
		return;
	}
	gSweetSysCfgCall = thread_call_allocate(sweet_syscfg_publish_now, NULL);
	if (gSweetSysCfgCall) {
		thread_call_enter(gSweetSysCfgCall);
	}
}

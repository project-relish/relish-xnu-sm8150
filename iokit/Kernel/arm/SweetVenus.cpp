/*
 * IOKit service "SweetVenus" and its user client, from ios-redfin iokit/Kernel/arm/SweetVenus.cpp (MIT, Copyright (c)
 * 2026 dipa-studio). Relish (2026-12-21, relish35): published from sweet_ufs's start on both OSes
 * (sweet_venus_publish); the codec is only touched when a client sends OPEN. A client that dies is closed by
 * clientClose, which closes its session and powers the codec down.
 */
#include <pexpert/arm64/board_config.h>
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <sys/errno.h>

extern "C" {
#include "../../../bsd/dev/sweet_venus_abi.h"
}
#include "SweetSurface.h"
extern "C" void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);   /* osfmk/arm/caches_internal.h */
extern "C" void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);

/*
 * relish38: place one decoded picture (Venus NV12: Y stride x scanlines, then interleaved CbCr) into IOSurface id,
 * a '420v'/'420f' buffer of the client's pool at the visible size. One copy by the kernel from the codec's cached
 * window (the caller invalidated it); the surface's lines are cleaned to memory after, for the GPU and display.
 * 0, or an errno for this surface (the client gets it back as UNCREDIT and the picture goes the copy-out way).
 */
#define SV_MIN(a, b) ((a) < (b) ? (a) : (b))
#define SV_FCC(a, b, c, d) (((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) | ((uint32_t)(c) << 8) | (uint32_t)(d))
extern "C" int
sweet_venus_surf_place(uint32_t id, const uint8_t *src, uint32_t stride, uint32_t scanlines, uint32_t cx, uint32_t cy,
    uint32_t cw, uint32_t ch)
{
	SweetSurface *s = sweet_surface_copy(id);
	if (s == NULL) {
		return ENOENT;
	}
	int err = 0;
	uint32_t crows = (ch + 1u) / 2u, wb = (cw + 1u) & ~1u;
	if (s->planeCount != 2 || (s->pixelFormat != SV_FCC('4', '2', '0', 'v') && s->pixelFormat != SV_FCC('4', '2', '0', 'f')) ||
	    s->planes[0].width != cw || s->planes[0].height != ch || s->planes[1].height < crows ||
	    s->planes[0].bytesPerRow < wb || s->planes[1].bytesPerRow < wb || s->readOnly ||
	    (uint64_t)s->planes[0].offset + (uint64_t)s->planes[0].bytesPerRow * ch > s->allocSize ||
	    (uint64_t)s->planes[1].offset + (uint64_t)s->planes[1].bytesPerRow * crows > s->allocSize ||
	    (cx & 1u) || cx + wb > stride || cy + ch > scanlines) {
		err = EINVAL;
	}
	uint8_t *kva = err ? NULL : (uint8_t *)s->kernelAddress();
	if (!err && kva == NULL) {
		err = ENOMEM;
	}
	if (!err) {
		uint8_t *dy = kva + s->planes[0].offset, *dc = kva + s->planes[1].offset;
		uint32_t ybpr = s->planes[0].bytesPerRow, cbpr = s->planes[1].bytesPerRow;
		const uint8_t *sy = src + (size_t)cy * stride + cx;
		const uint8_t *sc = src + (size_t)stride * scanlines + (size_t)(cy / 2u) * stride + cx;
		if (cx == 0 && ybpr == stride && cbpr == stride) {
			memcpy(dy, sy, (size_t)stride * ch);
			memcpy(dc, sc, (size_t)stride * crows);
		} else {
			for (uint32_t r = 0; r < ch; r++) {
				memcpy(dy + (size_t)r * ybpr, sy + (size_t)r * stride, wb);
			}
			for (uint32_t r = 0; r < crows; r++) {
				memcpy(dc + (size_t)r * cbpr, sc + (size_t)r * stride, wb);
			}
		}
		CleanPoC_DcacheRegion((vm_offset_t)dy, (size_t)ybpr * ch);
		CleanPoC_DcacheRegion((vm_offset_t)dc, (size_t)cbpr * crows);
		__builtin_arm_dsb(0xf);
		s->kwritten++;
		sweet_surface_written(s);       /* relish116 */
	}
	s->release();
	return err;
}

/*
 * relish41 (encoder): copy IOSurface id ('420v'/'420f', w x h) into Venus's NV12 input layout at dst (Y stride x
 * scanlines, then CbCr). The surface's lines are flushed first (a camera or the GPU may have written it behind the
 * CPU's caches). 0 or an errno.
 * relish107: first the GPU has to be done with it (sweet_surface_gpu_wait): a screen recording's pictures came with half of the frame before in
 * them. And they are read through the cacheable view: every read of the write-combined one was uncached. Not with sv_lock held.
 */
extern "C" int
sweet_venus_surf_read(uint32_t id, uint8_t *dst, uint32_t stride, uint32_t scanlines, uint32_t w, uint32_t h)
{
	SweetSurface *s = sweet_surface_copy(id);
	if (s == NULL) {
		return ENOENT;
	}
	int err = 0;
	if (s->planeCount != 2 || (s->pixelFormat != SV_FCC('4', '2', '0', 'v') && s->pixelFormat != SV_FCC('4', '2', '0', 'f'))) {
		err = EINVAL;
	}
	uint32_t cw = 0, ch = 0, crows = 0;
	if (!err) {
		cw = SV_MIN(SV_MIN(s->planes[0].width, w), stride) & ~1u;
		ch = SV_MIN(SV_MIN(s->planes[0].height, h), scanlines);
		crows = SV_MIN(s->planes[1].height, (ch + 1u) / 2u);
		if ((uint64_t)s->planes[0].offset + (uint64_t)s->planes[0].bytesPerRow * ch > s->allocSize ||
		    (uint64_t)s->planes[1].offset + (uint64_t)s->planes[1].bytesPerRow * crows > s->allocSize ||
		    s->planes[0].bytesPerRow < cw || s->planes[1].bytesPerRow < cw) {
			err = EINVAL;
		}
	}
	uint8_t *kva = err ? NULL : (uint8_t *)s->kernelAddressCached();
	if (!err && kva == NULL) {
		err = ENOMEM;
	}
	if (!err) {
		sweet_surface_gpu_wait(s, 0, true);
		const uint64_t began = mach_absolute_time();
		uint64_t ns = 0;
		const uint8_t *sy = kva + s->planes[0].offset, *sc = kva + s->planes[1].offset;
		uint32_t ybpr = s->planes[0].bytesPerRow, cbpr = s->planes[1].bytesPerRow;
		FlushPoC_DcacheRegion((vm_offset_t)sy, (size_t)ybpr * ch);
		FlushPoC_DcacheRegion((vm_offset_t)sc, (size_t)cbpr * crows);
		__builtin_arm_dsb(0xf);
		uint8_t *dc = dst + (size_t)stride * scanlines;
		for (uint32_t r = 0; r < ch; r++) {
			memcpy(dst + (size_t)r * stride, sy + (size_t)r * ybpr, cw);
		}
		for (uint32_t r = 0; r < crows; r++) {
			memcpy(dc + (size_t)r * stride, sc + (size_t)r * cbpr, cw);
		}
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		sweet_capture_copied(ns);
	}
	s->release();
	return err;
}


class SweetVenus : public IOService {
	OSDeclareDefaultStructors(SweetVenus);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(SweetVenus, IOService);

bool
SweetVenus::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setProperty(kIOUserClientClassKey, "SweetVenusUserClient");
	registerService();
	return true;
}

class SweetVenusUserClient : public IOUserClient {
	OSDeclareDefaultStructors(SweetVenusUserClient);
	task_t fTask;
	int    fCid;

public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(SweetVenusUserClient, IOUserClient);

bool
SweetVenusUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
		return false;
	}
	fTask = owningTask;
	fCid = -1;
	int cid = -1;
	if (sweet_venus_uc_open(&cid) != 0) {
		return false;
	}
	fCid = cid;
	return true;
}

IOReturn
SweetVenusUserClient::clientClose(void)
{
	int cid = __atomic_exchange_n(&fCid, -1, __ATOMIC_ACQ_REL);
	if (cid >= 0) {
		sweet_venus_uc_close(cid);
	}
	terminate();
	return kIOReturnSuccess;
}

static IOReturn
sv_errno_to_ior(int err)
{
	switch (err) {
	case 0:
		return kIOReturnSuccess;
	case ETIMEDOUT:
		return kIOReturnTimeout;
	case ENOSPC:
		return kIOReturnNoSpace;
	case EINVAL:
		return kIOReturnBadArgument;
	case ENOMEM:
		return kIOReturnNoMemory;
	case EBUSY:
		return kIOReturnBusy;
	case EPIPE:
	case ECANCELED:
	case EINTR:
		return kIOReturnAborted;
	case ENODEV:
		return kIOReturnNotReady;
	case EFAULT:
		return kIOReturnVMError;
	default:
		return kIOReturnError;
	}
}

IOReturn
SweetVenusUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target, __unused void *reference)
{
	int cid = __atomic_load_n(&fCid, __ATOMIC_ACQUIRE);
	if (cid < 0) {
		return kIOReturnNotOpen;
	}

	switch (selector) {
	case SVENUS_SEL_SEND: {
		if (args->structureInput == NULL ||
		    args->structureInputSize != sizeof(struct sweet_venus_msg)) {
			return kIOReturnBadArgument;
		}
		uint64_t uaddr = (args->scalarInput && args->scalarInputCount >= 1) ? args->scalarInput[0] : 0;
		uint32_t ulen  = (args->scalarInput && args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 0;
		uint32_t tmo   = (args->scalarInput && args->scalarInputCount >= 3) ? (uint32_t)args->scalarInput[2] : 2000u;
		const struct sweet_venus_msg *m = (const struct sweet_venus_msg *)args->structureInput;
		if (ulen != m->len || ulen > SV_MAX_AU || (ulen > 0 && uaddr == 0)) {
			return kIOReturnBadArgument;
		}
		int err = sweet_venus_uc_send(cid, m, uaddr, ulen, tmo);
		return sv_errno_to_ior(err);
	}
	case SVENUS_SEL_RECV: {
		if (args->structureOutput == NULL ||
		    args->structureOutputSize < sizeof(struct sweet_venus_msg)) {
			return kIOReturnBadArgument;
		}
		uint64_t uaddr = (args->scalarInput && args->scalarInputCount >= 1) ? args->scalarInput[0] : 0;
		uint32_t ucap  = (args->scalarInput && args->scalarInputCount >= 2) ? (uint32_t)args->scalarInput[1] : 0;
		uint32_t tmo   = (args->scalarInput && args->scalarInputCount >= 3) ? (uint32_t)args->scalarInput[2] : 250u;
		struct sweet_venus_msg out;
		bzero(&out, sizeof(out));
		uint32_t needed = 0;
		int err = sweet_venus_uc_recv(cid, &out, uaddr, ucap, tmo, &needed);
		if (args->scalarOutput && args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = needed;
		}
		if (err == ENOSPC) {
			/* XNU IOUserClient skips scalarOutput copyout on error returns; signal needed size via structureOutputSize=0. */
			args->structureOutputSize = 0;
			return kIOReturnSuccess;
		}
		if (err == 0) {
			memcpy(args->structureOutput, &out, sizeof(out));
			args->structureOutputSize = sizeof(out);
		}
		return sv_errno_to_ior(err);
	}
	case SVENUS_SEL_SHUTDOWN:
		sweet_venus_uc_shutdown(cid);
		return kIOReturnSuccess;
	case SVENUS_SEL_INFO: {
		if (args->structureOutput == NULL ||
		    args->structureOutputSize < sizeof(struct sweet_venus_info)) {
			return kIOReturnBadArgument;
		}
		struct sweet_venus_info info;
		bzero(&info, sizeof(info));
		sweet_venus_uc_info(&info);
		memcpy(args->structureOutput, &info, sizeof(info));
		args->structureOutputSize = sizeof(info);
		return kIOReturnSuccess;
	}
	default:
		return kIOReturnUnsupported;
	}
}

extern "C" void
sweet_venus_publish(void)
{
	IOService *res = IOService::getResourceService();
	SweetVenus *s = OSTypeAlloc(SweetVenus);
	if (res == NULL || s == NULL || !s->init()) {
		OSSafeReleaseNULL(s);
		return;
	}
	if (!s->attach(res)) {
		s->release();
		return;
	}
	if (!s->start(res)) {
		s->detach(res);
		s->release();
		return;
	}
	IOLog("SWEET VENUS: SweetVenus IOService published\n");
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

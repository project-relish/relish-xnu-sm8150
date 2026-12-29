/*
 * Built-in IOSurface for SWEET (see SweetSurface.cpp).
 *
 * Shared with SweetFramebuffer.cpp: the framebuffer looks surfaces up by
 * id when a swap names them and publishes the panel memory itself as the
 * default framebuffer surface.
 */
#ifndef _SWEET_SURFACE_H
#define _SWEET_SURFACE_H

#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSObject.h>
#include <mach/mach_types.h>

#define SWEET_SURFACE_MAX_PLANES        20

struct sweet_surface_plane {
	uint32_t width, height, bytesPerRow, offset, size;
	uint16_t bytesPerElement;
	uint8_t  elementWidth, elementHeight;
};

class SweetSurface : public OSObject {
	OSDeclareDefaultStructors(SweetSurface);

public:
	uint32_t id;
	uint32_t width, height, bytesPerRow, offset, pixelFormat, allocSize;
	uint16_t bytesPerElement;
	uint8_t  elementWidth, elementHeight;
	uint32_t cacheMode, planeCount, parentID;
	struct sweet_surface_plane planes[SWEET_SURFACE_MAX_PLANES];

	IOMemoryDescriptor       *memory;       /* pixels (buffer or physical) */
	IOOptionBits              mapCache;     /* cache mode for user mappings */
	IOBufferMemoryDescriptor *state;        /* shared state page, read-only for users */
	IOMemoryMap              *kernelMap;    /* lazily created for kernel copies */
	IOMemoryMap              *kernelMapCached; /* relish44: cacheable view for kernel CPU work (cache upkeep by hand) */
	uint32_t                  wrapDelta;    /* wrapped client memory: where it starts in its first page */
	bool                      wrapped;      /* memory is a prepared range of a task (IOSurfaceWrapClient*) */
	bool                      readOnly;     /* ... that the task may only read: mapped read-only */
	uint32_t                  drawn;        /* RedwoodGPU: the last submission naming it (0: none) */
	uint32_t                  kwritten;     /* relish107: pictures the kernel wrote into it (decoder, scaler) */
	uint32_t                  readSeed, readKwritten;       /* relish107: its seed and kwritten at the last sweet_surface_gpu_wait */

	bool init() APPLE_KEXT_OVERRIDE { wrapDelta = 0; wrapped = false; readOnly = false; drawn = 0; kwritten = readSeed = readKwritten = 0; kernelMapCached = NULL; return OSObject::init(); }
	void free() APPLE_KEXT_OVERRIDE;

	/* Kernel address of the pixels (mapped on first use), or 0. */
	uintptr_t kernelAddress();
	/* relish44: a cacheable kernel view of the pixels (buffer surfaces: the same as kernelAddress). The caller keeps the
	 * caches right: FlushPoC before reading what a device or another mapping wrote, CleanPoC after writing. */
	uintptr_t kernelAddressCached();
};

/* Retained surface for an id, or NULL. */
SweetSurface *sweet_surface_copy(uint32_t id);

/*
 * Publish physical memory (the panel framebuffer) as a surface. Returns a
 * retained surface that stays in the id table until released by the caller
 * and every user.
 */
SweetSurface *sweet_surface_create_physical(uint64_t phys, uint32_t width,
    uint32_t height, uint32_t bytesPerRow, uint32_t pixelFormat);

/* relish56: retained and marked in use (IOSurfaceIsInUse) while the display scans it, so its pool does not hand it out */
void sweet_surface_hold(SweetSurface *s);
void sweet_surface_unhold(SweetSurface *s);
/* relish57: a kernel-only '420v'/'420f' surface (no id, no user ever sees it), and whether anyone holds it */
SweetSurface *sweet_surface_create_yuv(uint32_t width, uint32_t height, uint32_t pixelFormat);
bool sweet_surface_in_use(SweetSurface *s);
/*
 * relish116: the kernel (video decoder, scaler) has written a new picture into s: its seed goes up, as after a CPU's IOSurfaceUnlock. The GPU
 * driver makes the RGB picture of a video surface again only when the seed has changed; without this it showed the first one for ever.
 */
void sweet_surface_written(SweetSurface *s);

/*
 * relish57 (SweetFramebuffer.cpp): backboardd shows a scaled copy of each decoded picture. The scaler says here which
 * picture a copy came from; when the copy is shown as a video layer the display scans the picture itself.
 */
struct sweet_video_rect { uint32_t x, y, w, h; };
bool sweet_video_link_wanted(uint32_t w, uint32_t h);   /* false: switched off, or a copy of the screen, not a video */
void sweet_video_link(SweetSurface *full, const struct sweet_video_rect *from, SweetSurface *copy, const struct sweet_video_rect *to);
void sweet_video_unlink(SweetSurface *copy);            /* about to be written with something else */
SweetSurface *sweet_video_turn_buffer(uint32_t w, uint32_t h, uint32_t pixelFormat);  /* held (unhold it), or NULL */

/*
 * relish107 (SweetAccelerator.cpp): before the CPU or the display's writeback reads a picture the GPU draws: until the last job of the processes
 * that have it imported has ended, 30 ms at most. Not for one the CPU, the decoder or the scaler wrote since the last look. who: 0 the encoder,
 * 1 the scaler. late: a picture may be handed over before its drawing reached the ring: up to 4 ms for it. No lock may be held that others wait for.
 */
void sweet_surface_gpu_wait(SweetSurface *s, unsigned who, bool late);
void sweet_capture_copied(uint64_t ns);         /* the encoder's copy of one picture (kern.sweet_capture) */

/* Send right for the surface in task (IOSurfaceLookupFromMachPort). */
mach_port_name_t sweet_surface_port_in_task(SweetSurface *surface, task_t task);

#endif /* SWEET */
#endif /* _SWEET_SURFACE_H */

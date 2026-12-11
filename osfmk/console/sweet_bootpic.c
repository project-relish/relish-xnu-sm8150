/*
 * sweet_bootpic: the boot picture, drawn by the kernel too (2026-11-23). The boot menu (shim) shows it while it hands
 * over, but the kernel's console start-up repaints the panel about a second later; the kernel redraws it, centred,
 * whenever its console changes the screen and when the display driver starts, until the first frame of the GUI.
 * The pixels are the boot menu's own picture (shim/out/bootpic.bin, made by tools/mkbootpic.py from a file the user
 * gives it), written into sweet_bootpic_data.c by `tools/mkbootpic.py ... --kernel work/xnu-12377`; that generated
 * file is not part of any repository. With no picture (width 0) nothing is drawn.
 * Format: 'SWBP', u16 width, u16 height, then RGB bytes.
 */
#include <stdint.h>
#include <console/video_console.h>

#if defined(ARM64_BOARD_CONFIG_SWEET)
extern const unsigned char sweet_bootpic_data[];
extern const unsigned int sweet_bootpic_size;

void sweet_bootpic_draw(uintptr_t base, uint32_t rowbytes, uint32_t width, uint32_t height);
void sweet_bootpic_stop(void);

static volatile int sweet_bootpic_stopped;
extern int sweet_console_quiet_early(void);

/* the GUI has drawn: the picture is no longer put back */
void
sweet_bootpic_stop(void)
{
	sweet_bootpic_stopped = 1;
}

void
sweet_bootpic_draw(uintptr_t base, uint32_t rowbytes, uint32_t width, uint32_t height)
{
	const unsigned char *p = sweet_bootpic_data;
	/* The boot picture is for quiet boots. When the video console is enabled,
	 * its mode changes and the display driver's startup must not repaint the
	 * logo over the verbose kernel text. */
	if (!sweet_console_quiet_early()) {
		return;
	}
	if (sweet_bootpic_stopped || base == 0 || sweet_bootpic_size < 8 || p[0] != 'S' || p[1] != 'W' || p[2] != 'B' ||
	    p[3] != 'P') {
		return;
	}
	uint32_t w = p[4] | (uint32_t)p[5] << 8, h = p[6] | (uint32_t)p[7] << 8;
	if (w == 0 || h == 0 || w > width || h > height || rowbytes < width * 4 ||
	    8u + (uint64_t)w * h * 3 > sweet_bootpic_size) {
		return;
	}
	uint32_t x0 = (width - w) / 2, y0 = (height - h) / 2;
	p += 8;
	for (uint32_t y = 0; y < h; y++) {
		volatile uint32_t *row = (volatile uint32_t *)(base + (uint64_t)(y0 + y) * rowbytes) + x0;
		for (uint32_t x = 0; x < w; x++, p += 3) {
			row[x] = 0xff000000u | (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2];
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}
#endif /* ARM64_BOARD_CONFIG_SWEET */

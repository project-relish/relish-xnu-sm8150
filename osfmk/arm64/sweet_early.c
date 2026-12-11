/*
 * Redmi Note 10 Pro bootstrap console. No allocation, locks, ADT parsing or
 * per-CPU state: panic() can reach this before a current thread exists.
 * start.s maps the splash framebuffer VA=PA as Normal Non-Cacheable memory.
 * arm_vm_init installs a reserved kernel VA alias before removing TTBR0;
 * retain this console until the normal framebuffer serial console is ready.
 */
#include <arm64/sweet_early.h>

#if defined(SWEET)
#include <stdint.h>
#include <kern/misc_protos.h>

static volatile uint32_t *early_fb = (volatile uint32_t *)(uintptr_t)0x9c000000;
#define EARLY_FB early_fb
/* GUACAMOLE (OnePlus 7 Pro): ABL splash is 1440x3120 a8r8g8b8, stride 5760 */
#define EARLY_WIDTH 1440u
#define EARLY_HEIGHT 3120u
#define EARLY_STRIDE (5760u / 4)
#define EARLY_SCALE 3u
#define EARLY_CELL_W (8u * EARLY_SCALE)
#define EARLY_CELL_H (16u * EARLY_SCALE)
#define EARLY_ROWS ((EARLY_HEIGHT - 32u) / EARLY_CELL_H)
#define EARLY_COLS (EARLY_WIDTH / EARLY_CELL_W)

extern unsigned char iso_font[256 * 16];

/* Initialized data must remain writable until disable, including panics. */
static unsigned int early_row, early_col;
static unsigned int early_started, early_disabled, early_panicking;
static unsigned int early_verbose;
int sweet_early_panic_drawn;

static void
sweet_early_clear_screen(void)
{
	for (unsigned int y = 0; y < EARLY_HEIGHT; y++) {
		volatile uint32_t *line = EARLY_FB + y * EARLY_STRIDE;
		for (unsigned int x = 0; x < EARLY_WIDTH; x++) {
			line[x] = 0xff000000u;
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

/* Called from arm_init before the first stage mark, using the raw boot args. */
void
sweet_early_enable_from_cmdline(const char *cmdline)
{
	static const char key[] = "sweetquiet=0";
	if (cmdline == NULL) {
		return;
	}
	for (const char *p = cmdline; *p; p++) {
		if ((p == cmdline || p[-1] == ' ') &&
		    p[0] == key[0]) {
			unsigned int i = 0;
			while (key[i] && p[i] == key[i]) {
				i++;
			}
			if (key[i] == '\0' && (p[i] == '\0' || p[i] == ' ')) {
				early_verbose = 1;
				return;
			}
		}
	}
}

static void
sweet_early_clear_row(void)
{
	for (unsigned int y = 0; y < EARLY_CELL_H; y++) {
		volatile uint32_t *line = EARLY_FB + (early_row * EARLY_CELL_H + y) * EARLY_STRIDE;
		for (unsigned int x = 0; x < EARLY_WIDTH; x++) {
			line[x] = 0xff000000u;
		}
	}
}

void
sweet_early_putc(char c)
{
	if (early_disabled) {
		return;
	}
	if (!early_started) {
		early_started = 1;
		if (early_verbose) {
			/* Remove the boot-menu icon so the last visible stage is unambiguous. */
			sweet_early_clear_screen();
		} else {
			sweet_early_clear_row();
		}
	}
	if (c == '\r') {
		early_col = 0;
		return;
	}
	if (c == '\n' || early_col == EARLY_COLS) {
		early_col = 0;
		early_row = (early_row + 1) % EARLY_ROWS;
		sweet_early_clear_row();
		if (c == '\n') {
			return;
		}
	}
	const unsigned char *glyph = iso_font + (unsigned char)c * 16;
	for (unsigned int gy = 0; gy < 16; gy++) {
		for (unsigned int sy = 0; sy < EARLY_SCALE; sy++) {
			volatile uint32_t *line = EARLY_FB +
			    (early_row * EARLY_CELL_H + gy * EARLY_SCALE + sy) * EARLY_STRIDE +
			    early_col * EARLY_CELL_W;
			for (unsigned int gx = 0; gx < 8; gx++) {
				uint32_t pixel = (glyph[gy] & (1u << gx)) ? 0xffffffffu : 0xff000000u;
				for (unsigned int sx = 0; sx < EARLY_SCALE; sx++) {
					line[gx * EARLY_SCALE + sx] = pixel;
				}
			}
		}
	}
	early_col++;
}

static void
sweet_early_string(const char *s)
{
	while (*s) {
		sweet_early_putc(*s++);
	}
}

void
sweet_early_mark(unsigned int stage, const char *label)
{
	if (!early_verbose || early_disabled || stage > 99) {
		return;
	}
	if (stage <= 20) {
		uint32_t color = 0xff00ff00u | ((stage & 7u) * 32u << 16);
		for (unsigned int y = EARLY_HEIGHT - 32; y < EARLY_HEIGHT; y++) {
			for (unsigned int x = stage * 48; x < (stage + 1) * 48; x++) {
				EARLY_FB[y * EARLY_STRIDE + x] = color;
			}
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
	sweet_early_string("SWEET EARLY ");
	if (stage >= 10) {
		sweet_early_putc((char)('0' + stage / 10));
	}
	sweet_early_putc((char)('0' + stage % 10));
	sweet_early_string(": ");
	sweet_early_string(label);
	sweet_early_putc('\n');
}

void
sweet_early_panic(const char *fmt, va_list *args)
{
	if (early_disabled || early_panicking) {
		return;
	}
	early_panicking = 1;
	/* 2026-12-07: with -v the video console text fills the panel; start the panic on a clear screen and keep
	 * the video console off it from now on (serial_console.c _cnputs checks sweet_early_panic_drawn). */
	sweet_early_panic_drawn = 1;
	__asm__ volatile("dsb sy" ::: "memory");
	sweet_early_clear_screen();
	early_started = 1;
	early_row = 0;
	early_col = 0;
	sweet_early_string("SWEET EARLY PANIC: ");
	va_list copy;
	va_copy(copy, *args);
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wformat-nonliteral"
	_doprnt(fmt, &copy, sweet_early_putc, 16);
#pragma clang diagnostic pop
	va_end(copy);
	sweet_early_putc('\n');
	/*
	 * 2026-12-08: the caller chain (frame pointers; the kernel and prelinked kexts are unslid, so these addresses
	 * are their symbols' addresses), on the screen and into the log below. Walk only kernel-VA, 16-byte-aligned,
	 * strictly ascending frames.
	 */
	uint64_t bt[20];
	int nbt = 0;
	{
		uint64_t fp = (uint64_t)__builtin_frame_address(0), last = 0;
		while (nbt < 20 && fp > last && (fp & 0xf) == 0 && fp >= 0xfffffe0000000000ULL) {
			uint64_t lr = ((uint64_t *)fp)[1] & 0x0000007fffffffffULL;     /* no PAC here; keep it to the VA */
			if (lr == 0) {
				break;
			}
			bt[nbt++] = lr | 0xffffff8000000000ULL;
			last = fp;
			fp = ((uint64_t *)fp)[0];
		}
		static const char hex[] = "0123456789abcdef";
		sweet_early_string("bt:");
		for (int i = 0; i < nbt; i++) {
			sweet_early_putc(' ');
			for (int sh = 36; sh >= 0; sh -= 4) {          /* the low 40 bits: fffffff0xxxxxxxx -> 0xxxxxxxxx */
				sweet_early_putc(hex[(bt[i] >> sh) & 0xf]);
			}
		}
		sweet_early_putc('\n');
	}
	__asm__ volatile("dsb sy" ::: "memory");
	{
		/* 2026-12-07: the panic text into the persistent log, then onto the partition (read from TWRP). */
		extern void sweet_log_append(const char *c, int size);
		extern void sweet_log_panic_flush(void);
		extern int vsnprintf(char *, size_t, const char *, va_list);
		static char panic_line[2048];
		va_list copy2;
		va_copy(copy2, *args);
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wformat-nonliteral"
		int n = vsnprintf(panic_line, sizeof(panic_line), fmt, copy2);
#pragma clang diagnostic pop
		va_end(copy2);
		if (n > 0) {
			sweet_log_append("\nSWEET EARLY PANIC: ", 20);
			sweet_log_append(panic_line, n < (int)sizeof(panic_line) ? n : (int)sizeof(panic_line) - 1);
			sweet_log_append("\n", 1);
		}
		{
			extern int snprintf(char *, size_t, const char *, ...);
			char line[24];
			sweet_log_append("SWEET EARLY PANIC bt:", 21);
			for (int i = 0; i < nbt; i++) {
				int m = snprintf(line, sizeof(line), " 0x%llx", (unsigned long long)bt[i]);
				sweet_log_append(line, m);
			}
			sweet_log_append("\n", 1);
		}
		sweet_log_panic_flush();
	}
}

void
sweet_early_relocate(uint64_t base)
{
	sweet_early_mark(8, "leaving bootstrap TTBR0");
	early_fb = (volatile uint32_t *)(uintptr_t)base;
	__asm__ volatile("dsb sy" ::: "memory");
	sweet_early_mark(9, "kernel framebuffer VA live");
}

void
sweet_early_disable(void)
{
	early_disabled = 1;
	__asm__ volatile("dsb sy" ::: "memory");
}
#endif /* SWEET */

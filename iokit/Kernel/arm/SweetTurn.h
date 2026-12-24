/*
 * relish57: turn one plane of a picture by 90 degrees at its own size. Plain C, no SIMD registers (the kernel does not
 * use them here): 8x8 bytes, or 4x4 CbCr pairs, are turned at a time in eight 64-bit words. MIT.
 *
 * out(x, y) = in(flipy ? w - 1 - y : y, flipx ? x : h - 1 - x), out is h wide and w high (as sweet_scaler_yuv_turn).
 */
#ifndef _SWEET_TURN_H
#define _SWEET_TURN_H
#include <stdint.h>
#include <stdbool.h>

static inline uint64_t sweet_turn_ld(const uint8_t *p) { uint64_t v; __builtin_memcpy(&v, p, 8); return v; }
static inline void sweet_turn_st(uint8_t *p, uint64_t v) { __builtin_memcpy(p, &v, 8); }

#define SWEET_TURN_SWAP(a, b, n, m) do { uint64_t t_ = (((a) >> (n)) ^ (b)) & (m); (b) ^= t_; (a) ^= t_ << (n); } while (0)

static void
sweet_turn_y(const uint8_t *in, uint32_t ip, uint32_t w, uint32_t h, uint8_t *out, uint32_t op, bool flipx, bool flipy)
{
	const uint32_t w8 = w & ~7u, h8 = h & ~7u;
	for (uint32_t y = 0; y < w8; y += 8) {
		const uint8_t *col = in + (flipy ? w - 8 - y : y);
		uint8_t *q = out + (uint64_t)y * op;
		for (uint32_t x = 0; x < h8; x += 8) {
			uint64_t v[8];
			for (uint32_t i = 0; i < 8; i++) {
				v[i] = sweet_turn_ld(col + (uint64_t)(flipx ? x + i : h - 1 - x - i) * ip);
			}
			for (uint32_t i = 0; i < 4; i++) {
				SWEET_TURN_SWAP(v[i], v[i + 4], 32, 0x00000000ffffffffull);
			}
			for (uint32_t i = 0; i < 8; i += 4) {
				SWEET_TURN_SWAP(v[i], v[i + 2], 16, 0x0000ffff0000ffffull);
				SWEET_TURN_SWAP(v[i + 1], v[i + 3], 16, 0x0000ffff0000ffffull);
			}
			for (uint32_t i = 0; i < 8; i += 2) {
				SWEET_TURN_SWAP(v[i], v[i + 1], 8, 0x00ff00ff00ff00ffull);
			}
			for (uint32_t j = 0; j < 8; j++) {
				sweet_turn_st(q + (uint64_t)j * op + x, v[flipy ? 7 - j : j]);
			}
		}
	}
	for (uint32_t y = 0; y < w; y++) {
		for (uint32_t x = y < w8 ? h8 : 0; x < h; x++) {
			out[(uint64_t)y * op + x] = in[(uint64_t)(flipx ? x : h - 1 - x) * ip + (flipy ? w - 1 - y : y)];
		}
	}
}

/* w, h in CbCr pairs */
static void
sweet_turn_uv(const uint8_t *in, uint32_t ip, uint32_t w, uint32_t h, uint8_t *out, uint32_t op, bool flipx, bool flipy)
{
	const uint32_t w4 = w & ~3u, h4 = h & ~3u;
	for (uint32_t y = 0; y < w4; y += 4) {
		const uint8_t *col = in + 2ull * (flipy ? w - 4 - y : y);
		uint8_t *q = out + (uint64_t)y * op;
		for (uint32_t x = 0; x < h4; x += 4) {
			uint64_t v[4];
			for (uint32_t i = 0; i < 4; i++) {
				v[i] = sweet_turn_ld(col + (uint64_t)(flipx ? x + i : h - 1 - x - i) * ip);
			}
			SWEET_TURN_SWAP(v[0], v[2], 32, 0x00000000ffffffffull);
			SWEET_TURN_SWAP(v[1], v[3], 32, 0x00000000ffffffffull);
			SWEET_TURN_SWAP(v[0], v[1], 16, 0x0000ffff0000ffffull);
			SWEET_TURN_SWAP(v[2], v[3], 16, 0x0000ffff0000ffffull);
			for (uint32_t j = 0; j < 4; j++) {
				sweet_turn_st(q + (uint64_t)j * op + 2ull * x, v[flipy ? 3 - j : j]);
			}
		}
	}
	for (uint32_t y = 0; y < w; y++) {
		for (uint32_t x = y < w4 ? h4 : 0; x < h; x++) {
			const uint8_t *p = in + (uint64_t)(flipx ? x : h - 1 - x) * ip + 2ull * (flipy ? w - 1 - y : y);
			out[(uint64_t)y * op + 2ull * x] = p[0];
			out[(uint64_t)y * op + 2ull * x + 1] = p[1];
		}
	}
}
#endif /* _SWEET_TURN_H */

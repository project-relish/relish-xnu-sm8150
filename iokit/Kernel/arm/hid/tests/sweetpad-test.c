/* sweetpad-test: fingers in, HID events out, on any computer:  cc -fsanitize=address,undefined -o /tmp/t sweetpad-test.c && /tmp/t   MIT. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../SweetPad.h"
static struct { int moves, mx, my, ticks, downs[4], zooms, zend, swipes, motion, send, began, changed, ended, cancelled, coast, coast_end, cut, zbegan, sbegan; long sx, sy, cx, cy, z; int prog, speed; uint32_t held; } S;
static void mv(void *c, int x, int y) { S.moves++; S.mx += x; S.my += y; }
static void bt(void *c, uint32_t b) { if (b && !S.held) S.downs[b & 3]++; S.held = b; }
static void sc(void *c, int32_t x, int32_t y, int ph, int co) { if (co == PAD_COAST_START || co == PAD_COAST_GO) { S.coast++; S.cx += x; S.cy += y; } else { S.sx += x; S.sy += y; } if (co == PAD_COAST_END) S.coast_end++; if (co == PAD_COAST_CUT) S.cut++;
	S.began += ph == PAD_BEGAN; S.changed += ph == PAD_CHANGED; S.ended += ph == PAD_ENDED; S.cancelled += ph == PAD_CANCELLED; }
static void zo(void *c, int32_t by, int ph) { S.zooms++; S.z += by; S.zbegan += ph == PAD_BEGAN; S.zend += ph & (PAD_ENDED | PAD_CANCELLED) ? 1 : 0; }
static void sw(void *c, int m, int32_t p, int32_t v, int ph) { S.swipes++; S.motion = m; S.prog = p; S.speed = v; S.sbegan += ph == PAD_BEGAN; S.send += ph & (PAD_ENDED | PAD_CANCELLED) ? 1 : 0; }
static void tk(void *c) { S.ticks++; }
static const struct pad_out O = { mv, bt, sc, zo, sw, tk };
static struct sweet_pad P; static uint64_t T; static int64_t X[8], Y[8]; static bool D[8];
static void frame(void) { int64_t x[5], y[5]; int n = 0; for (int i = 0; i < 8; i++) if (D[i]) { if (n < 5) { x[n] = X[i]; y[n] = Y[i]; } n++; } pad_frame(&P, T, n, x, y); }
static void wait_ms(int ms) { for (int i = 0; i < ms; i += 8) { T += 8 * PAD_MS; pad_coast(&P, T); } }
static void down(int i, int x, int y) { D[i] = true; X[i] = PAD_PX(x); Y[i] = PAD_PX(y); frame(); T += 4 * PAD_MS; }
static void up(int i) { D[i] = false; frame(); T += 4 * PAD_MS; }
/* every finger moves in its own report, as the touch controller sends them */
static void slide(int steps, int dx, int dy) { for (int s = 0; s < steps; s++) { for (int i = 0; i < 8; i++) if (D[i]) { X[i] += PAD_PX(dx); Y[i] += PAD_PX(dy); frame(); } T += 8 * PAD_MS; } }
static void spread(int steps, int by) { int n = 0; for (int i = 0; i < 8; i++) n += D[i]; for (int s = 0; s < steps; s++) { int k = 0; for (int i = 0; i < 8; i++) if (D[i]) { X[i] += PAD_PX((k & 1) ? by : -by); Y[i] += PAD_PX((n == 2 ? k : k > 1) ? by : -by); k++; frame(); } T += 8 * PAD_MS; } }
static int fails; static void check(const char *n, bool ok) { printf("%s %s\n", ok ? "ok  " : "FAIL", n); fails += !ok; }
static void fresh(void) { pad_reset(&P, T); memset(D, 0, sizeof(D)); wait_ms(1000); memset(&S, 0, sizeof(S)); }
static void four(void) { down(0, 300, 500); down(1, 420, 470); down(2, 540, 480); down(3, 650, 520); }
static bool quiet(void) { return S.held == 0; }
int main(void)
{
	P.out = &O; P.unit_x = PAD_PX(700); P.unit_y = PAD_PX(700); T = 5000 * PAD_MS;
	fresh(); down(0, 100, 100); wait_ms(60); up(0); check("a tap clicks", S.downs[1] == 1 && S.ticks == 1 && quiet() && !S.moves);
	wait_ms(100); down(0, 100, 100); wait_ms(50); up(0); check("a second one makes a double click", S.downs[1] == 2 && quiet());
	fresh(); down(0, 100, 100); slide(20, 5, 2); up(0); check("one finger moves the pointer", S.mx > 130 && S.mx < 160 && S.my > 50 && !S.downs[1]);
	fresh(); down(0, 100, 100); wait_ms(50); up(0); wait_ms(100); down(0, 100, 100); slide(10, 5, 0); check("tap, then slide holds the button", S.held == 1 && S.mx > 60); up(0); check("... until it lifts", quiet());
	fresh(); down(0, 100, 100); down(1, 200, 100); wait_ms(50); up(0); up(1); check("two fingers tap: right click", S.downs[2] == 1 && !S.downs[1] && !S.began && quiet());
	fresh(); down(0, 100, 100); down(1, 200, 110); slide(20, 0, 12); up(0); up(1); check("two fingers scroll, begun and ended once", S.began == 1 && S.ended == 1 && S.changed > 20 && S.sy > 20 * 65536 && S.sx == 0 && !S.zooms && !S.moves && !S.downs[2]);
	wait_ms(3000); check("it coasts on and stops", S.coast > 20 && S.coast_end == 1 && S.cy > 5 * 65536 && S.cx == 0);
	fresh(); down(0, 100, 100); down(1, 200, 110); slide(20, 0, -12); up(1); up(0); wait_ms(80); { int c = S.coast; down(0, 100, 100); check("a touch stops the coasting", c && S.cut == 1); up(0); wait_ms(500); check("... for good", S.coast == c); }
	fresh(); down(0, 100, 100); down(1, 200, 110); slide(20, 0, 12); wait_ms(100); up(0); up(1); wait_ms(500); check("fingers that rest first do not throw", S.coast == 0 && S.ended == 1);
	fresh(); down(0, 300, 300); down(1, 420, 300); slide(20, 14, 1); up(0); up(1); check("sideways scroll", S.sx > 20 * 65536 && S.sy == 0);
	fresh(); down(0, 300, 300); down(1, 420, 420); spread(20, 5); up(0); up(1); check("apart: zoom in", S.zbegan == 1 && S.zend == 1 && S.z > 65536 && !S.began && !S.downs[2]);
	fresh(); down(0, 200, 200); down(1, 620, 500); spread(20, -5); up(0); up(1); check("together: zoom out", S.zbegan == 1 && S.zend == 1 && S.z < -16384 && !S.began);
	fresh(); down(0, 300, 300); down(1, 400, 300); down(2, 500, 300); slide(30, 5, 0); check("three fingers drag", S.held == 1 && S.mx > 150 && !S.began); up(2); check("... until one lifts", quiet()); up(1); up(0); check("... and no click after", S.downs[1] == 1 && !S.downs[2]);
	fresh(); four(); slide(20, 12, 0); check("four fingers sideways: no button", S.held == 0 && S.downs[1] == 0 && S.motion == PAD_HORIZONTAL && S.prog > 16384); up(3); up(2); up(1); up(0); check("... begun and ended once, with speed", S.sbegan == 1 && S.send == 1 && S.speed > 65536 && !S.downs[1] && !S.downs[2] && !S.moves);
	fresh(); four(); slide(20, -12, 1); up(0); up(1); up(2); up(3); check("... the other way", S.prog < -16384 && S.speed < -65536);
	fresh(); four(); slide(20, 0, -12); up(0); up(1); up(2); up(3); check("four up", S.motion == PAD_VERTICAL && S.prog < -16384 && S.send == 1);
	fresh(); four(); spread(20, 6); up(0); up(1); up(2); up(3); check("four apart", S.motion == PAD_SCALE && S.prog > 16384 && S.send == 1);
	fresh(); down(0, 300, 300); slide(10, 4, 0); down(1, 400, 300); down(2, 500, 300); down(3, 600, 310); slide(15, 0, 12); up(0); up(1); up(2); up(3); check("four landing one after another", S.motion == PAD_VERTICAL && S.send == 1 && S.downs[1] == 0);
	fresh(); down(0, 100, 100); down(1, 200, 110); slide(10, 0, 12); up(1); { int m = S.moves; slide(5, 3, 3); check("the last finger does not jerk the pointer", S.moves == m); wait_ms(250); slide(10, 3, 3); check("... and moves it after a rest", S.moves > m); } up(0); check("... without a click", !S.downs[1]);
	fresh(); down(0, 100, 100); down(1, 200, 100); slide(10, 0, 12); pad_reset(&P, T); check("a reset cancels", S.cancelled == 1 && S.coast == 0 && quiet());
	srand(7); fresh(); for (int k = 0; k < 400000; k++) { int i = rand() % 8; if (rand() % 9 == 0) D[i] = !D[i], X[i] = PAD_PX(rand() % 3000), Y[i] = PAD_PX(rand() % 3000); else if (D[i]) X[i] += rand() % 9000 - 4500, Y[i] += rand() % 9000 - 4500; T += (uint64_t)(rand() % 12) * PAD_MS; frame(); if (rand() % 3 == 0) pad_coast(&P, T); }
	for (int i = 0; i < 8; i++) if (D[i]) up(i); wait_ms(20000);
	check("400,000 random reports: every begin has its end", S.began == S.ended + S.cancelled && S.zbegan == S.zend && S.sbegan == S.send && quiet() && !P.coasting && S.began > 100 && S.sbegan > 100);
	printf(fails ? "%d FAILED\n" : "all right\n", fails); return fails != 0;
}

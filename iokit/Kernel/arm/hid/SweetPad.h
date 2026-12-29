/*
 * SweetPad: what fingers on the touchscreen mean when it is a trackpad (macOS). No kernel calls and no floating point in here, so that it can be tested
 * on any computer (tests/sweetpad-test.c); SweetHID.cpp feeds it the fingers and sends what comes out as HID events. 2026-12-28. MIT.
 *
 *   one finger        moves the pointer; a tap clicks; a tap, then down again and slide, drags
 *   two fingers       slide: scroll, with the phases and the coasting of a Mac's trackpad (rubber band at the ends, pages back and forward in Safari);
 *                     apart or together: zoom; a tap: right click
 *   three fingers     drag (hold the button)
 *   four fingers      left and right: the next space; up: Mission Control; down: the app's windows; together or apart: Apps and the desktop
 *   (five: SweetHID.cpp switches between trackpad and touchscreen)
 *
 * Positions are screen pixels << 8. Several fingers do not land or lift in the same instant: what more fingers mean waits for PAD_LAND_NS or for a movement,
 * and the fingers that stay behind after a gesture do nothing until they are all up or have rested a while.
 */
#ifndef SWEET_PAD_H
#define SWEET_PAD_H
#include <stdint.h>
#include <stdbool.h>

#define PAD_FINGERS     5
#define PAD_MS          1000000ull
#define PAD_LAND_NS     (70 * PAD_MS)           /* three fingers wait so long for a fourth */
#define PAD_TAP_NS      (250 * PAD_MS)
#define PAD_TAP_AGAIN_NS (300 * PAD_MS)
#define PAD_REST_NS     (180 * PAD_MS)          /* a finger left over from a gesture moves the pointer again after this */
#define PAD_PX(n)       ((int64_t)(n) * 256)
#define PAD_ONE         0x10000                 /* 1.0 */

enum { PAD_BEGAN = 1, PAD_CHANGED = 2, PAD_ENDED = 4, PAD_CANCELLED = 8 };
enum { PAD_COAST_NONE, PAD_COAST_START, PAD_COAST_GO, PAD_COAST_END, PAD_COAST_CUT, PAD_COAST_WILL };
enum { PAD_HORIZONTAL = 1, PAD_VERTICAL = 2, PAD_SCALE = 3 };           /* as kIOHIDGestureMotion* */

struct pad_out {                        /* where it all goes */
	void (*move)(void *c, int dx, int dy);
	void (*buttons)(void *c, uint32_t mask);
	void (*scroll)(void *c, int32_t x, int32_t y, int phase, int coast);            /* 16.16 lines */
	void (*zoom)(void *c, int32_t by, int phase);                                   /* 16.16, 1.0 = twice as large */
	void (*swipe)(void *c, int motion, int32_t progress, int32_t speed, int phase); /* 16.16; speed a second */
	void (*tick)(void *c);          /* the haptic click */
};

enum pad_mode { PAD_NONE, PAD_MOVE, PAD_DRAG, PAD_TWO, PAD_SCROLL, PAD_ZOOM, PAD_THREE, PAD_DRAG3, PAD_FOUR, PAD_SWIPE, PAD_LEFTOVER };

struct sweet_pad {
	const struct pad_out *out;
	void *c;
	int64_t unit_x, unit_y;         /* screen pixels << 8 of a swipe's 1.0 (the next space): about 35 mm of glass */
	int mode, count, most;
	int64_t cx, cy, spread;         /* the fingers' centre and size at the last frame */
	int64_t ox, oy, ospread;        /* ... and where this meaning began */
	int64_t moved;                  /* the whole way, for taps */
	int64_t rem_x, rem_y;
	uint64_t began, changed, last_tap;
	uint32_t held;                  /* buttons */
	int axis;                       /* scrolling along one axis only: 1 x, 2 y, 0 both */
	int64_t off_axis;
	int motion;                     /* PAD_SWIPE's */
	int64_t progress;
	struct { uint64_t t; int64_t x, y; } trail[8];          /* the last movements, for the speed at the end */
	unsigned ntrail;
	bool coasting;
	int64_t vx, vy;                 /* coasting: pixels << 8 a second */
	uint64_t coast_at;
	bool coast_first;
};

static inline int64_t pad_abs(int64_t v) { return v < 0 ? -v : v; }

static inline int64_t
pad_sqrt(uint64_t v)
{
	uint64_t r = 0, b = 1ull << 62;
	while (b > v) {
		b >>= 2;
	}
	for (; b; b >>= 2) {
		if (v >= r + b) {
			v -= r + b;
			r = (r >> 1) + b;
		} else {
			r >>= 1;
		}
	}
	return (int64_t)r;
}

/* 10 pixels a line, as scrolling was here before */
static inline int32_t pad_lines(int64_t px8) { return (int32_t)(px8 * 256 / 10); }

static inline void
pad_hold(struct sweet_pad *p, uint32_t b)
{
	if (b != p->held) {
		p->held = b;
		p->out->buttons(p->c, b);
	}
}

static inline void
pad_note(struct sweet_pad *p, uint64_t now, int64_t dx, int64_t dy)
{
	const unsigned i = p->ntrail++ & 7;
	p->trail[i].t = now;
	p->trail[i].x = dx;
	p->trail[i].y = dy;
}

/* the speed over the last 80 ms, pixels << 8 a second; none when the fingers rested before they lifted */
static inline void
pad_speed(const struct sweet_pad *p, uint64_t now, int64_t *vx, int64_t *vy)
{
	int64_t x = 0, y = 0;
	uint64_t first = now, last = 0;
	*vx = *vy = 0;
	for (unsigned i = 0; i < 8 && i < p->ntrail; i++) {
		if (now - p->trail[i].t > 80 * PAD_MS) {
			continue;
		}
		x += p->trail[i].x;
		y += p->trail[i].y;
		first = p->trail[i].t < first ? p->trail[i].t : first;
		last = p->trail[i].t > last ? p->trail[i].t : last;
	}
	if (last == 0 || now - last > 45 * PAD_MS) {
		return;
	}
	int64_t ms = (int64_t)((now - first) / PAD_MS);
	ms = ms < 16 ? 16 : ms;
	*vx = x * 1000 / ms;
	*vy = y * 1000 / ms;
}

static inline void
pad_coast_stop(struct sweet_pad *p, bool cut)
{
	if (p->coasting) {
		p->coasting = false;
		p->out->scroll(p->c, 0, 0, 0, cut ? PAD_COAST_CUT : PAD_COAST_END);
	}
}

/* call it every 8 ms or so while p->coasting */
static inline void
pad_coast(struct sweet_pad *p, uint64_t now)
{
	if (!p->coasting || now <= p->coast_at) {
		return;
	}
	int64_t ms = (int64_t)((now - p->coast_at) / PAD_MS);
	if (ms == 0) {
		return;
	}
	p->coast_at += (uint64_t)ms * PAD_MS;
	ms = ms > 50 ? 50 : ms;
	const int64_t dx = p->vx * ms / 1000, dy = p->vy * ms / 1000;
	for (int64_t i = 0; i < ms; i++) {              /* e to the -t/325 ms */
		p->vx -= p->vx / 325;
		p->vy -= p->vy / 325;
	}
	if (pad_abs(p->vx) + pad_abs(p->vy) < PAD_PX(30)) {
		pad_coast_stop(p, false);
		return;
	}
	p->out->scroll(p->c, pad_lines(dx), pad_lines(dy), 0, p->coast_first ? PAD_COAST_START : PAD_COAST_GO);
	p->coast_first = false;
}

/* what is going on ends: properly, or (CANCEL) as if it had not been meant */
static inline void
pad_finish(struct sweet_pad *p, uint64_t now, bool cancel)
{
	int64_t vx = 0, vy = 0;
	pad_speed(p, now, &vx, &vy);
	switch (p->mode) {
	case PAD_SCROLL:
		vx = p->axis == 2 ? 0 : vx;
		vy = p->axis == 1 ? 0 : vy;
		if (!cancel && pad_abs(vx) + pad_abs(vy) > PAD_PX(180)) {
			const int64_t most = PAD_PX(9000);
			p->vx = vx > most ? most : vx < -most ? -most : vx;
			p->vy = vy > most ? most : vy < -most ? -most : vy;
			p->out->scroll(p->c, 0, 0, PAD_ENDED, PAD_COAST_WILL);
			p->coasting = p->coast_first = true;
			p->coast_at = now;
		} else {
			p->out->scroll(p->c, 0, 0, cancel ? PAD_CANCELLED : PAD_ENDED, PAD_COAST_NONE);
		}
		break;
	case PAD_ZOOM:
		p->out->zoom(p->c, 0, cancel ? PAD_CANCELLED : PAD_ENDED);
		break;
	case PAD_SWIPE: {
		/* the trail of a swipe is its progress, 16.16 */
		p->out->swipe(p->c, p->motion, (int32_t)p->progress, (int32_t)(vx > 40 * PAD_ONE ? 40 * PAD_ONE : vx < -40 * PAD_ONE ? -40 * PAD_ONE : vx),
		    cancel ? PAD_CANCELLED : PAD_ENDED);
		break;
	}
	default:
		break;
	}
	pad_hold(p, 0);
	p->ntrail = 0;
}

/* everything off, e.g. when the screen changes */
static inline void
pad_reset(struct sweet_pad *p, uint64_t now)
{
	pad_coast_stop(p, true);
	pad_finish(p, now, true);
	p->mode = PAD_NONE;
	p->count = p->most = 0;
	p->moved = p->rem_x = p->rem_y = 0;
	p->last_tap = 0;
}

static inline void
pad_begin(struct sweet_pad *p, uint64_t now, int mode)
{
	p->mode = mode;
	p->changed = now;
	p->ox = p->cx;
	p->oy = p->cy;
	p->ospread = p->spread;
	p->ntrail = 0;
	p->axis = 0;
	p->off_axis = 0;
}

static inline void
pad_pointer(struct sweet_pad *p, int64_t dx, int64_t dy)
{
	/* 1.5 times the finger's way; macOS adds its own acceleration */
	p->rem_x += dx * 3 / 2;
	p->rem_y += dy * 3 / 2;
	const int mx = (int)(p->rem_x / 256), my = (int)(p->rem_y / 256);
	p->rem_x -= (int64_t)mx * 256;
	p->rem_y -= (int64_t)my * 256;
	if (mx || my) {
		p->out->move(p->c, mx, my);
	}
}

static inline void
pad_scroll(struct sweet_pad *p, uint64_t now, int64_t dx, int64_t dy, int phase)
{
	/* nearly straight down does not wander sideways, until it is clearly meant */
	if (p->axis) {
		p->off_axis += p->axis == 2 ? dx : dy;
		if (pad_abs(p->off_axis) > PAD_PX(60)) {
			p->axis = 0;
		} else if (p->axis == 2) {
			dx = 0;
		} else {
			dy = 0;
		}
	}
	if (dx || dy || phase == PAD_BEGAN) {
		pad_note(p, now, dx, dy);
		p->out->scroll(p->c, pad_lines(dx), pad_lines(dy), phase, PAD_COAST_NONE);
	}
}

static inline void
pad_swipe(struct sweet_pad *p, uint64_t now, int phase)
{
	const int64_t was = p->progress;
	switch (p->motion) {
	case PAD_HORIZONTAL:
		p->progress = (p->cx - p->ox) * PAD_ONE / p->unit_x;
		break;
	case PAD_VERTICAL:
		p->progress = (p->cy - p->oy) * PAD_ONE / p->unit_y;
		break;
	default:
		p->progress = (p->spread - p->ospread) * PAD_ONE / (p->ospread > PAD_PX(20) ? p->ospread : PAD_PX(20));
		break;
	}
	const int64_t most = 4 * PAD_ONE;
	p->progress = p->progress > most ? most : p->progress < -most ? -most : p->progress;
	if (p->progress != was || phase == PAD_BEGAN) {
		pad_note(p, now, p->progress - was, 0);
		p->out->swipe(p->c, p->motion, (int32_t)p->progress, 0, phase);
	}
}

/* the fingers now down (COUNT may be more than PAD_FINGERS; X and Y hold the first PAD_FINGERS) */
static inline void
pad_frame(struct sweet_pad *p, uint64_t now, int count, const int64_t *x, const int64_t *y)
{
	const int n = count > PAD_FINGERS ? PAD_FINGERS : count;
	int64_t cx = 0, cy = 0, spread = 0;
	for (int i = 0; i < n; i++) {
		cx += x[i];
		cy += y[i];
	}
	if (n) {
		cx /= n;
		cy /= n;
	}
	for (int i = 0; i < n && n > 1; i++) {          /* the mean distance from the centre; two fingers: half their distance */
		const int64_t ax = (x[i] - cx) >> 4, ay = (y[i] - cy) >> 4;
		spread += pad_sqrt((uint64_t)(ax * ax + ay * ay)) << 4;
	}
	spread = n > 1 ? spread / n : 0;

	if (count != p->count) {
		const int before = p->count;
		p->count = count;
		if (before == 0) {
			pad_coast_stop(p, true);        /* a touch stops the coasting */
			p->began = now;
			p->most = 0;
			p->moved = 0;
			p->rem_x = p->rem_y = 0;
		}
		p->most = count > p->most ? count : p->most;
		if (count > 0) {
			p->cx = cx;
			p->cy = cy;
			p->spread = spread;
		}
		if (count > before) {
			if (p->mode == PAD_DRAG || p->mode == PAD_DRAG3 || p->mode == PAD_SWIPE) {
				return;                 /* goes on with more fingers; the centre starts anew above */
			}
			if (p->mode == PAD_SCROLL || p->mode == PAD_ZOOM) {
				pad_finish(p, now, true);
			}
			if (count == 1) {
				if (before == 0 && p->last_tap && now - p->last_tap < PAD_TAP_AGAIN_NS) {
					pad_begin(p, now, PAD_DRAG);
					pad_hold(p, 1);
					p->out->tick(p->c);
				} else {
					pad_begin(p, now, PAD_MOVE);
				}
			} else {
				pad_begin(p, now, count == 2 ? PAD_TWO : count == 3 ? PAD_THREE : PAD_FOUR);
			}
			p->last_tap = 0;
			return;
		}
		if (count > 0) {                        /* one of them lifted */
			if ((p->mode == PAD_DRAG && count >= 1) || (p->mode == PAD_DRAG3 && count >= 3)) {
				return;
			}
			if (p->mode != PAD_LEFTOVER) {
				const bool meant = p->mode == PAD_SCROLL || p->mode == PAD_ZOOM || p->mode == PAD_SWIPE || p->mode == PAD_DRAG3;
				pad_finish(p, now, false);
				if (meant) {
					p->moved += PAD_PX(1000);       /* no tap at the end */
				}
			}
			pad_begin(p, now, PAD_LEFTOVER);
			return;
		}
		/* all up */
		const bool plain = p->mode == PAD_MOVE || p->mode == PAD_TWO || p->mode == PAD_LEFTOVER;
		const bool tap = plain && now - p->began < PAD_TAP_NS && p->moved < PAD_PX(12);
		pad_finish(p, now, false);
		p->mode = PAD_NONE;
		p->last_tap = 0;
		if (tap && p->most <= 2) {
			pad_hold(p, p->most == 1 ? 1 : 2);
			pad_hold(p, 0);
			p->out->tick(p->c);
			p->last_tap = p->most == 1 ? now : 0;
		}
		return;
	}
	if (count == 0) {
		return;
	}

	const int64_t dx = cx - p->cx, dy = cy - p->cy;
	p->cx = cx;
	p->cy = cy;
	p->spread = spread;
	p->moved += pad_abs(dx) + pad_abs(dy);
	const int64_t wx = cx - p->ox, wy = cy - p->oy, ax = pad_abs(wx), ay = pad_abs(wy), far = ax > ay ? ax : ay;
	const int64_t open = spread - p->ospread;

	switch (p->mode) {
	case PAD_MOVE:
	case PAD_DRAG:
	case PAD_DRAG3:
		pad_pointer(p, dx, dy);
		break;
	case PAD_LEFTOVER:
		if (count == 1 && now - p->changed > PAD_REST_NS) {
			pad_begin(p, now, PAD_MOVE);
			p->moved += PAD_PX(1000);
		}
		break;
	case PAD_TWO:
		if (pad_abs(open) > PAD_PX(14) && pad_abs(open) > far) {
			pad_begin(p, now, PAD_ZOOM);
			p->moved += PAD_PX(1000);
			p->out->zoom(p->c, 0, PAD_BEGAN);
		} else if (far > PAD_PX(8)) {
			const int axis = ay > ax * 2 ? 2 : ax > ay * 2 ? 1 : 0;
			pad_begin(p, now, PAD_SCROLL);
			p->axis = axis;
			p->moved += PAD_PX(1000);
			pad_scroll(p, now, dx, dy, PAD_BEGAN);
		}
		break;
	case PAD_SCROLL:
		pad_scroll(p, now, dx, dy, PAD_CHANGED);
		break;
	case PAD_ZOOM: {
		/* what the size grew by since the last frame, of the size it began with */
		const int64_t was = p->off_axis, all = open * PAD_ONE / (p->ospread > PAD_PX(20) ? p->ospread : PAD_PX(20));
		if (all != was) {
			p->off_axis = all;
			p->out->zoom(p->c, (int32_t)(all - was), PAD_CHANGED);
		}
		break;
	}
	case PAD_THREE:
		if (now - p->changed > PAD_LAND_NS) {
			pad_begin(p, now, PAD_DRAG3);
			pad_hold(p, 1);
			p->out->tick(p->c);
			pad_pointer(p, wx, wy);         /* the way it made while it waited */
		}
		break;
	case PAD_FOUR:
		if (far > PAD_PX(12) || pad_abs(open) > PAD_PX(24)) {
			const int64_t ox = p->ox, oy = p->oy, os = p->ospread;
			p->motion = pad_abs(open) > PAD_PX(24) && pad_abs(open) > far ? PAD_SCALE : ax > ay ? PAD_HORIZONTAL : PAD_VERTICAL;
			pad_begin(p, now, PAD_SWIPE);
			p->ox = ox;                     /* counted from where the fingers landed */
			p->oy = oy;
			p->ospread = os;
			p->progress = 0;
			p->moved += PAD_PX(1000);
			pad_swipe(p, now, PAD_BEGAN);
		}
		break;
	case PAD_SWIPE:
		pad_swipe(p, now, PAD_CHANGED);
		break;
	default:
		break;
	}
}
#endif /* SWEET_PAD_H */

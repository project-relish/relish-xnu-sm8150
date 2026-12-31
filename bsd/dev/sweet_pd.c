/*
 * hotdogg (OnePlus 7T Pro 5G McLaren, SM8150 + PM8150B), macOS 27: USB Power Delivery on the USB-C port (2026-12-09).
 *
 * Why: a USB-C dock with its charger plugged in. One UI (2026-12-09, outputs/oneui-pddump): dock attached first, the
 * phone is the source and USB host; when the dock's charger is then plugged in, the DOCK sends PR_Swap, the phone
 * accepts, turns its VBUS off, becomes the sink (charging, 5 V PD 3 A) and stays the USB host (a power role swap
 * leaves the data role alone). The dock only asks once a PD contract exists, so the phone has to be a PD source
 * first. Without PD the phone only powers the dock and never charges from it.
 *
 * The PD PHY: PM8150B peripheral 0x1700 on SPMI SID 2 (Linux msm-4.14 drivers/usb/pd/qpnp-pdphy.c; DT pdphy@1700).
 * The hardware sends GoodCRC itself and retries transmissions; software sends/receives whole messages:
 *   0x40 MSG_CONFIG (bit 3 data role DFP, bit 2 power role source, bits 1:0 spec revision 1 = PD 2.0)
 *   0x42 TX_SIZE (bytes - 1)   0x44 TX_CONTROL (6:5 retries, 4:2 frame type, 1 send signal, 0 send message)
 *   0x46 EN_CONTROL (bit 0)    0x48 RX_SIZE (bytes - 1)   0x4a RX_STATUS (2:0 frame type)   0x4b RX_ACKNOWLEDGE
 *   0x4c FRAME_FILTER (bit 5 hard reset, bit 0 SOP)   0x60 TX header (2 bytes), 0x62 TX data objects, 0x80 RX buffer
 *   interrupts (peripheral INT block, latched status 0x18, clear 0x14): 0 sig-tx, 1 sig-rx (hard reset received),
 *   2 msg-tx (sent, GoodCRC received), 3 msg-rx, 4 msg-tx-failed, 5 msg-tx-discarded, 6 msg-rx-discarded.
 * Polled here (no PMIC arbiter interrupts in this kernel): a thread, every 1 ms while something is attached.
 *
 * Policy (Linux drivers/usb/pd/policy_engine.c, the One UI log, USB PD 2.0):
 *   phone source (Type-C: attached, source mode, Rd): Source_Capabilities (one PDO: 5 V 1.5 A, dual-role power,
 *   USB communications, dual-role data) every 150 ms until GoodCRC'd, Request -> Accept, 25 ms, PS_RDY.
 *   PR_Swap -> Accept, 25 ms, swap flags (TYPE_C_EXIT_STATE_CFG 0x1550 bit 3 bypass vSafe0V, TYPE_C_DEBOUNCE_OPTION
 *   0x1562 bit 2 2 ms CC debounce: smblib_set_prop_pr_swap_in_progress), VBUS off (DCDC_CMD_OTG 0x1140 bit 0),
 *   TYPE_C_MODE_CFG 0x1544 sink only, MSG_CONFIG sink, 450 ms, PS_RDY, wait for the dock's PS_RDY (1 s), sink.
 *   phone sink: Source_Capabilities -> Request PDO 1 (5 V) at its current (at most 3 A), Accept, PS_RDY.
 *   DR_Swap / VCONN_Swap -> Reject (stay the USB host). Get_Sink_Cap / Get_Source_Cap answered. Soft_Reset accepted.
 *   Hard reset received: start over (3 in a row: PD off until detach). Detach: PHY off, the port back to dual role.
 * SweetBattery's 1 s Type-C check (SweetBattery.cpp checkTypec) leaves VBUS alone while sweet_pd_owns_port().
 *
 * 2026-12-28, charging from the dock (it had stayed at 5 V 500 mA; One UI gets 3 A from the same dock, half a second after the swap):
 * we now do the two things One UI's driver does and this one did not. (1) PD 3.0: we begin with revision 3.0 and go down to the
 * partner's (USB PD 3.0 6.2.1.1.5). The dock's Rp steps in the One UI log, default, 1.5 A, 3.0 A, are PD 3.0's SinkTxNG / SinkTxOK, so that
 * contract was a 3.0 one; ours were 2.0. As the sink we begin a message sequence only at Rp 3.0 A (SinkTxOK), as the source we show 3.0 A
 * so that the dock may ask for its PR_Swap. (2) An offer under 900 mA is accepted with Capability Mismatch and 900 mA as the
 * maximum: the dock then knows that we want more. Then its capabilities are asked for again after 3 s, and every 10 s, 6 times.
 * SweetBattery takes the contract's current as the charger's input limit (sweet_pd_contract_ma): it went by Rp alone before, which says
 * nothing about a PD contract. 5 V only, at most 3 A, as One UI.
 * A brick plugged into the dock later was not noticed at all: the power role swap depended on the way round the plug was. While VBUS is off the Type-C
 * machine is detached and the PD PHY's CC line goes back to CC1; One UI's driver pins it to the plug's side for the swap (TYPE_C_CCOUT_CONTROL 0x1548,
 * smblib_set_prop_pr_swap_in_progress). Ours did not: v47 (CC1) swapped, v48 and v49 (CC2) could not send PS_RDY, the dock reset the link, and PD stayed
 * off until the dock was unplugged. Now the line is pinned until the port is attached again as a sink, and a failed swap or three hard resets end in a
 * Type-C error recovery (attach anew) instead. And if the dock does not ask for the swap itself: as the source we ask it now and then for its
 * own capabilities; when it says it has power from outside (unconstrained power), we ask for the swap.
 * Two hard resets while speaking 3.0 within a minute: 2.0 until they stop. sysctl kern.sweet_pd_rev 2 or 3 (from the next plug-in on).
 *
 * Boot-arg sweetpd: 1 (default) on, 0 off, 2 listen only (never transmit). sysctl kern.sweet_pd (read): live PD PHY
 * and Type-C registers, the state, and the log (every message in and out decoded, every state change and register
 * write, milliseconds since attach); the same lines go to the kernel log as "SWEET PD:".
 * MIT, as the rest of the SWEET code.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET) && XNU_TARGET_OS_OSX
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLocks.h>
#include <stdarg.h>

extern int sweet_spmi_read(unsigned sid, unsigned addr, uint8_t *out);
extern int sweet_spmi_write(unsigned sid, unsigned addr, uint8_t value);
extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern void IOSleep(unsigned int milliseconds);
extern unsigned sweet_quiet_ms(unsigned ms, unsigned off_ms);  /* sweet_sleep.c */

int sweet_pd_start(void);
int sweet_pd_owns_port(void);
unsigned sweet_pd_contract_ma(void);

#define SID             2u
#define PDPHY           0x1700u
#define PHY_INT_SET_TYPE  0x11u
#define PHY_INT_POL_HIGH  0x12u
#define PHY_INT_POL_LOW   0x13u
#define PHY_INT_CLR       0x14u
#define PHY_INT_EN_SET    0x15u
#define PHY_INT_LATCHED   0x18u
#define PHY_MSG_CONFIG    0x40u
#define PHY_TX_SIZE       0x42u
#define PHY_TX_CONTROL    0x44u
#define PHY_EN_CONTROL    0x46u
#define PHY_RX_SIZE       0x48u
#define PHY_RX_STATUS     0x4au
#define PHY_RX_ACK        0x4bu
#define PHY_FRAME_FILTER  0x4cu
#define PHY_TX_HDR        0x60u
#define PHY_TX_DATA       0x62u
#define PHY_RX_BUF        0x80u

#define IRQ_SIG_TX      (1u << 0)
#define IRQ_SIG_RX      (1u << 1)
#define IRQ_MSG_TX      (1u << 2)
#define IRQ_MSG_RX      (1u << 3)
#define IRQ_TX_FAILED   (1u << 4)
#define IRQ_TX_DISCARD  (1u << 5)
#define IRQ_RX_DISCARD  (1u << 6)

#define TC_SNK_STATUS   0x1506u         /* the partner's Rp: bit 3 default, 2 1.5 A, 1 3.0 A */
#define TC_SRC_STATUS   0x1508u
#define TC_SM_STATUS    0x1509u
#define TC_MISC_STATUS  0x150bu
#define TC_MODE_CFG     0x1544u
#define TC_CCOUT        0x1548u         /* bit 2 buffer on, bit 1 side (1: CC2), bit 0 by software */
#define TC_EXIT_STATE   0x1550u
#define TC_CURRSRC_CFG  0x1552u         /* bits 1:0, our Rp: 0 default, 1 1.5 A, 2 3.0 A */
#define TC_DEBOUNCE     0x1562u
#define DCDC_CMD_OTG    0x1140u
#define MODE_TRY_SNK    0x10u
#define MODE_SNK_ONLY   0x02u

/* message types */
enum { C_GOODCRC = 1, C_GOTOMIN, C_ACCEPT, C_REJECT, C_PING, C_PS_RDY, C_GET_SRC_CAP, C_GET_SNK_CAP, C_DR_SWAP,
       C_PR_SWAP, C_VCONN_SWAP, C_WAIT, C_SOFT_RESET, C_NOT_SUPPORTED = 16 };
enum { REV_20 = 1, REV_30 = 2 };        /* the header's revision field */
enum { D_SRC_CAP = 1, D_REQUEST, D_BIST, D_SNK_CAP, D_VDM = 15 };

enum pd_state {
	PD_IDLE, PD_OFF, PD_SRC_WAIT_VBUS, PD_SRC_SEND_CAPS, PD_SRC_WAIT_REQUEST, PD_SRC_READY,
	PD_SNK_WAIT_CAPS, PD_SNK_WAIT_ACCEPT, PD_SNK_WAIT_PS_RDY, PD_SNK_READY, PD_SWAP_WAIT_SRC_ON,
};
static const char *const state_names[] = { "idle", "off", "src-wait-vbus", "src-send-caps", "src-wait-request",
	"src-ready", "snk-wait-caps", "snk-wait-accept", "snk-wait-ps-rdy", "snk-ready", "swap-wait-source-on" };

static struct {
	int mode;                       /* boot-arg sweetpd */
	bool started;
	volatile int state;
	volatile bool owns;             /* SweetBattery keeps off VBUS / the Type-C mode */
	bool swapped;                   /* we changed TC_MODE_CFG / the swap flags: restore at detach */
	int pr, dr;                     /* 1 = source, 1 = DFP */
	unsigned txid;
	int rx_last_id, rx_last_type;
	unsigned caps_sent, hard_resets, tx_fail_streak;
	unsigned contract_ma;           /* sink: the current of our last request */
	volatile unsigned active_ma;    /* sink: what the contract in force lets us draw (0: none); SweetBattery reads it */
	unsigned rev;                   /* REV_20 / REV_30: ours, or the partner's when that is lower */
	unsigned rev3_resets;           /* hard resets and error recoveries while speaking 3.0 ... */
	uint64_t rev3_reset_at;         /* ... and when the last one was */
	uint64_t ready_at;              /* sink: this contract's PS_RDY */
	uint64_t tx_ng_since;           /* 3.0 sink: waiting for SinkTxOK since (0: not) */
	bool rp_changed;                /* we show Rp 3.0 A: put back at detach */
	uint8_t rp_boot;
	bool cc_pinned;                 /* the swap's flags are set; dropped once attached as a sink, or at ... */
	uint64_t cc_pinned_until;
	uint32_t dock_pdo;              /* source: the dock's own first capability, 0 not known */
	bool dock_power_asked, dock_power_mute;         /* Get_Source_Cap is out; the dock does not answer it */
	bool swap_asked;                /* our PR_Swap is out (answer until deadline2) */
	unsigned swap_tries;
	unsigned swap_fails;            /* two within 2 minutes: no swaps until then, rather lose the charge than the display again and again */
	uint64_t swap_failed_at;
	bool hush;                      /* do not log this message */
	bool dp_refresh;                /* a power role swap: ask for the DP status again at the next contract */
	unsigned get_caps_asked;        /* sink: Get_Source_Cap sent while the contract is under 1.5 A */
	bool snk_hard_reset_sent;       /* sink: one hard reset when no capabilities come ... */
	bool snk_phy_cycled;            /* sink: PHY restarted once first (per attach) */
	uint64_t snk_hard_reset_at;     /* ... and none again within 60 s, re-attach (VBUS cycle) or not */
	unsigned blips;                 /* short Type-C detaches ignored since the last summary */
	/* DisplayPort alternate mode (dp_*) */
	int dp_step;
	bool dp_waiting;                /* a request is out, dp_deadline is its response timeout */
	unsigned dp_tries;
	uint64_t dp_deadline;
	uint32_t dp_caps, dp_status;
	unsigned dp_pos, dp_pin;        /* mode object position; chosen pin assignment bit (2 = C, 3 = D, 4 = E) */
	int hpd;                        /* -1 unknown */
	unsigned hpd_changes, irq_hpds;
	bool cc2;
	uint64_t blips_since;
	uint64_t t_attach, deadline;
	uint8_t mode_cfg_boot;          /* TC_MODE_CFG as setupTypec left it (try.SNK) */
	uint64_t last_activity;         /* v50: last message in or out: poll fast for 30 ms after it */
	bool dr_swap_asked;             /* v50: DR_Swap requested once per attach (sink, UFP) */
	uint64_t deadline2;             /* v50: DR_Swap answer timeout (0: none outstanding) */
	unsigned recoveries;            /* v51: Type-C error recoveries since the last contract */
	unsigned caps_unanswered;       /* v51: capabilities delivered without a Request, since the last recovery */
	unsigned caps_fail_run;         /* v51: Source_Capabilities without GoodCRC in a row */
	uint32_t pending;               /* latched interrupt bits not yet handled */
	uint32_t partner_pdo[7];
	unsigned partner_npdo;
	IOLock *log_lock;
	char log[16384];
	size_t log_len;
} pd;

/* ---- time and log ---- */

static uint64_t
now_ms(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ull;
}

static void pd_log(const char *fmt, ...) __printflike(1, 2);
static void
pd_log(const char *fmt, ...)
{
	char line[256];
	uint64_t t = pd.t_attach ? now_ms() - pd.t_attach : 0;
	int n = snprintf(line, sizeof(line), "[%5llu] ", (unsigned long long)t);
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	va_end(ap);
	printf("SWEET PD: %s\n", line);
	if (!pd.log_lock) {
		return;
	}
	IOLockLock(pd.log_lock);
	size_t l = strlen(line);
	if (pd.log_len + l + 2 > sizeof(pd.log)) {        /* drop the oldest half */
		size_t keep = pd.log_len / 2;
		memmove(pd.log, pd.log + pd.log_len - keep, keep);
		pd.log_len = keep;
	}
	memcpy(pd.log + pd.log_len, line, l);
	pd.log_len += l;
	pd.log[pd.log_len++] = '\n';
	pd.log[pd.log_len] = 0;
	IOLockUnlock(pd.log_lock);
}

static void
set_state(int s, const char *why)
{
	if (s != pd.state) {
		pd_log("state %s -> %s (%s)", state_names[pd.state], state_names[s], why);
	}
	pd.state = s;
}

/* ---- registers ---- */

static int
rd(unsigned addr, uint8_t *v)
{
	int e = sweet_spmi_read(SID, addr, v);
	if (e) {
		pd_log("SPMI read %#x failed (%d)", addr, e);
	}
	return e;
}

static int
wr(unsigned addr, uint8_t v)
{
	int e = sweet_spmi_write(SID, addr, v);
	if (e) {
		pd_log("SPMI write %#x = %#x failed (%d)", addr, v, e);
	}
	return e;
}

static int
wr_logged(unsigned addr, uint8_t v, const char *what)
{
	uint8_t before = 0, after = 0;
	(void)sweet_spmi_read(SID, addr, &before);
	int e = wr(addr, v);
	(void)sweet_spmi_read(SID, addr, &after);
	pd_log("%s: %#x %#04x -> %#04x (wrote %#04x%s)", what, addr, before, after, v, e ? ", FAILED" : "");
	return e;
}

static uint32_t
phy_irqs(void)
{
	uint8_t st = 0;
	if (sweet_spmi_read(SID, PDPHY + PHY_INT_LATCHED, &st) == 0 && st) {
		(void)sweet_spmi_write(SID, PDPHY + PHY_INT_CLR, st);
	}
	pd.pending |= st;
	return pd.pending;
}

static int
phy_roles(void)
{
	return wr(PDPHY + PHY_MSG_CONFIG, (uint8_t)((pd.dr ? 8u : 0u) | (pd.pr ? 4u : 0u) | 1u));
}

static int
phy_on(void)
{
	int e = 0;
	e |= wr(PDPHY + PHY_EN_CONTROL, 0);
	e |= wr(PDPHY + PHY_INT_SET_TYPE, 0xff);        /* edge */
	e |= wr(PDPHY + PHY_INT_POL_HIGH, 0xff);        /* rising */
	e |= wr(PDPHY + PHY_INT_POL_LOW, 0);
	e |= wr(PDPHY + PHY_INT_CLR, 0xff);
	e |= wr(PDPHY + PHY_INT_EN_SET, 0x7f);          /* latch them (the PMIC arbiter does not forward them) */
	e |= phy_roles();
	e |= wr(PDPHY + PHY_FRAME_FILTER, 0x21);        /* SOP + hard reset */
	e |= wr(PDPHY + PHY_EN_CONTROL, 1);
	e |= wr(PDPHY + PHY_RX_ACK, 0);
	pd.pending = 0;
	uint8_t cfg = 0, en = 0, filt = 0;
	(void)sweet_spmi_read(SID, PDPHY + PHY_MSG_CONFIG, &cfg);
	(void)sweet_spmi_read(SID, PDPHY + PHY_EN_CONTROL, &en);
	(void)sweet_spmi_read(SID, PDPHY + PHY_FRAME_FILTER, &filt);
	pd_log("PHY on (%s, %s): MSG_CONFIG %#04x EN_CONTROL %#04x FRAME_FILTER %#04x%s", pd.pr ? "source" : "sink",
	    pd.dr ? "DFP" : "UFP", cfg, en, filt, e ? " -- register writes FAILED" : "");
	return e;
}

static void
phy_off(void)
{
	(void)sweet_spmi_write(SID, PDPHY + PHY_EN_CONTROL, 0);
	(void)sweet_spmi_write(SID, PDPHY + PHY_INT_CLR, 0xff);
	pd.pending = 0;
}

/*
 * v49: one line of everything that tells a dead link from a dead partner: the PD PHY's live and latched interrupt
 * status, enable / roles / RX buffer state, the Type-C state, VBUS (our boost's real-time status, USBIN), our OTG.
 */
static unsigned rx_total;                       /* messages received since boot */
static void
phy_diag(const char *why)
{
	static const uint16_t r[] = { 0x1710, 0x1718, 0x1740, 0x1744, 0x1746, 0x1748, 0x174a, 0x174b, 0x1508, 0x1509,
		0x150b, 0x1110, 0x1310, 0x1140 };
	static const char *const nm[] = { "INT_RT", "LATCHED", "MSG_CONFIG", "TX_CONTROL", "EN", "RX_SIZE", "RX_STATUS",
		"RX_ACK", "TC_SRC", "TC_SM", "TC_MISC", "DCDC_RT", "USBIN", "OTG" };
	char line[220];
	size_t n = 0;
	line[0] = 0;
	for (unsigned i = 0; i < sizeof(r) / sizeof(r[0]) && n < sizeof(line) - 16; i++) {
		uint8_t v = 0;
		int e = sweet_spmi_read(SID, r[i], &v);
		n += (size_t)snprintf(line + n, sizeof(line) - n, e ? " %s=err" : " %s=%02x", nm[i], v);
	}
	pd_log("diag (%s):%s; %u messages received since boot", why, line, rx_total);
}

/* ---- messages ---- */

static const char *
type_name(bool data, unsigned t)
{
	static const char *const c[] = { "?0", "GoodCRC", "GotoMin", "Accept", "Reject", "Ping", "PS_RDY", "Get_Source_Cap",
		"Get_Sink_Cap", "DR_Swap", "PR_Swap", "VCONN_Swap", "Wait", "Soft_Reset", "?14", "?15", "Not_Supported" };
	static const char *const d[] = { "?0", "Source_Capabilities", "Request", "BIST", "Sink_Capabilities", "?5", "?6",
		"?7", "?8", "?9", "?10", "?11", "?12", "?13", "?14", "Vendor_Defined" };
	if (data) {
		return t < 16 ? d[t] : "?";
	}
	return t < 17 ? c[t] : "?";
}

static void
log_msg(const char *dir, uint16_t hdr, const uint32_t *obj, unsigned n, const char *extra)
{
	unsigned type = hdr & 0x1f;
	char objs[160];
	size_t o = 0;
	objs[0] = 0;
	for (unsigned i = 0; i < n && o < sizeof(objs) - 12; i++) {
		o += (size_t)snprintf(objs + o, sizeof(objs) - o, " %08x", obj[i]);
	}
	pd_log("%s %s id %u (hdr %04x: %s %s rev %u)%s%s%s", dir, type_name(n > 0, type), (hdr >> 9) & 7, hdr,
	    (hdr & 0x100) ? "src" : "snk", (hdr & 0x20) ? "dfp" : "ufp", ((hdr >> 6) & 3) + 1, n ? " objs" : "", objs,
	    extra ? extra : "");
}

static void
log_pdos(const char *who, const uint32_t *p, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		unsigned kind = p[i] >> 30;
		if (kind == 0) {
			pd_log("  %s PDO %u fixed %u mV %u mA%s%s%s%s%s", who, i + 1, ((p[i] >> 10) & 0x3ff) * 50, (p[i] & 0x3ff) * 10,
			    (p[i] & (1u << 29)) ? " dual-role-power" : "", (p[i] & (1u << 28)) ? " usb-suspend" : "",
			    (p[i] & (1u << 27)) ? " unconstrained" : "", (p[i] & (1u << 26)) ? " usb-comm" : "",
			    (p[i] & (1u << 25)) ? " dual-role-data" : "");
		} else {
			pd_log("  %s PDO %u type %u raw %08x", who, i + 1, kind, p[i]);
		}
	}
}

/* 0 sent (GoodCRC), 1 failed, 2 discarded (a message came in first), 3 listen-only, -1 PHY error */
static int
send(unsigned type, const uint32_t *obj, unsigned n)
{
	uint16_t hdr = (uint16_t)((type & 0x1f) | (pd.dr ? 0x20u : 0) | (pd.rev << 6) | (pd.pr ? 0x100u : 0) |
	    ((pd.txid & 7u) << 9) | ((n & 7u) << 12));
	if (pd.mode == 2) {
		log_msg("tx (listen only, NOT sent)", hdr, obj, n, NULL);
		return 3;
	}
	int e = 0;
	e |= wr(PDPHY + PHY_TX_HDR, (uint8_t)hdr);
	e |= wr(PDPHY + PHY_TX_HDR + 1, (uint8_t)(hdr >> 8));
	for (unsigned i = 0; i < n; i++) {
		for (unsigned b = 0; b < 4; b++) {
			e |= wr(PDPHY + PHY_TX_DATA + 4 * i + b, (uint8_t)(obj[i] >> (8 * b)));
		}
	}
	e |= wr(PDPHY + PHY_TX_SIZE, (uint8_t)(4 * n + 1));
	e |= wr(PDPHY + PHY_TX_CONTROL, 0);
	pd.pending &= ~(IRQ_MSG_TX | IRQ_TX_FAILED | IRQ_TX_DISCARD);
	e |= wr(PDPHY + PHY_TX_CONTROL, (uint8_t)((2u << 5) | 1u));     /* 2 retries, SOP, send */
	if (e) {
		log_msg("tx PHY ERROR", hdr, obj, n, NULL);
		return -1;
	}
	uint64_t t0 = now_ms();
	int r = 1;
	const char *res = " -> no completion in 80 ms";
	pd.last_activity = t0;
	while (now_ms() - t0 < 80) {
		uint32_t irq = phy_irqs();
		if (irq & IRQ_MSG_TX) {
			r = 0;
			res = NULL;
			break;
		}
		if (irq & IRQ_TX_FAILED) {
			res = " -> FAILED (no GoodCRC)";
			break;
		}
		if (irq & IRQ_TX_DISCARD) {
			r = 2;
			res = " -> discarded (incoming message)";
			break;
		}
		delay(100);
	}
	pd.pending &= ~(IRQ_MSG_TX | IRQ_TX_FAILED | IRQ_TX_DISCARD);
	if (r == 0) {
		pd.txid = (pd.txid + 1) & 7u;
		pd.tx_fail_streak = 0;
	} else {
		pd.tx_fail_streak++;
		if (pd.tx_fail_streak == 1 || pd.tx_fail_streak % 10 == 0) {
			char more[64];
			snprintf(more, sizeof(more), "%s (failure %u in a row)", res, pd.tx_fail_streak);
			log_msg("tx", hdr, obj, n, more);
			phy_diag("transmit failed");
		}
		return r;                                /* v51: the rest of a streak is not logged one by one */
	}
	if (!pd.hush) {
		log_msg("tx", hdr, obj, n, res);
	}
	return r;
}

static int
send_hard_reset(void)
{
	if (pd.mode == 2) {
		pd_log("tx Hard Reset (listen only, NOT sent)");
		return 3;
	}
	(void)wr(PDPHY + PHY_TX_CONTROL, 0);
	pd.pending &= ~IRQ_SIG_TX;
	(void)wr(PDPHY + PHY_TX_CONTROL, 2u);           /* send signal: hard reset */
	uint64_t t0 = now_ms();
	while (now_ms() - t0 < 20 && !(phy_irqs() & IRQ_SIG_TX)) {
		delay(100);
	}
	bool ok = (pd.pending & IRQ_SIG_TX) != 0;
	pd.pending &= ~IRQ_SIG_TX;
	pd_log("tx Hard Reset%s", ok ? "" : " (no sig-tx completion)");
	pd.txid = 0;
	pd.rx_last_id = -1;
	return ok ? 0 : 1;
}

struct msg {
	uint16_t hdr;
	unsigned type, n, id;
	bool ext;                       /* PD 3.0 extended message */
	uint32_t obj[7];
};

/* 1: a new message in *m; 0: none */
static int
receive(struct msg *m)
{
	uint32_t irq = phy_irqs();
	if (irq & IRQ_RX_DISCARD) {
		pd.pending &= ~IRQ_RX_DISCARD;
		pd_log("rx: a message was discarded by the PHY (buffer busy)");
	}
	if (!(irq & IRQ_MSG_RX)) {
		return 0;
	}
	pd.pending &= ~IRQ_MSG_RX;
	uint8_t size = 0, status = 0, buf[32];
	if (rd(PDPHY + PHY_RX_SIZE, &size) || rd(PDPHY + PHY_RX_STATUS, &status)) {
		(void)wr(PDPHY + PHY_RX_ACK, 0);
		return 0;
	}
	/*
	 * v50: the length comes from the message header (2 + 4 * objects); RX_SIZE once read short (v49: "header 2a4f
	 * says 2 objects, only 2 bytes"), so it is only cross-checked. Only the bytes the message has are read (each
	 * read is an SPMI transaction; the buffer must go back to the PHY before the partner's next message).
	 */
	unsigned len = (unsigned)size + 1;
	if (rd(PDPHY + PHY_RX_BUF, &buf[0]) || rd(PDPHY + PHY_RX_BUF + 1, &buf[1])) {
		(void)wr(PDPHY + PHY_RX_ACK, 0);
		return 0;
	}
	unsigned need = 2 + 4 * ((unsigned)(buf[1] >> 4) & 7u);
	if (len != need) {
		pd_log("rx: RX_SIZE says %u bytes, the header %02x%02x %u: using the header", len, buf[1], buf[0], need);
		len = need;
	}
	for (unsigned i = 2; i < len; i++) {
		if (rd(PDPHY + PHY_RX_BUF + i, &buf[i])) {
			(void)wr(PDPHY + PHY_RX_ACK, 0);
			return 0;
		}
	}
	(void)wr(PDPHY + PHY_RX_ACK, 0);              /* the buffer back to the PHY */
	if ((status & 7u) != 0) {
		pd_log("rx: frame type %u (not SOP), %u bytes, ignored", status & 7u, len);
		return 0;
	}
	m->hdr = (uint16_t)(buf[0] | buf[1] << 8);
	m->type = m->hdr & 0x1f;
	m->n = (m->hdr >> 12) & 7;
	m->id = (m->hdr >> 9) & 7;
	m->ext = (m->hdr & 0x8000u) != 0;
	unsigned their = (m->hdr >> 6) & 3;
	if (their < pd.rev) {
		pd.rev = their >= REV_20 ? their : REV_20;
		pd_log("the partner speaks PD %u.0: so do we", pd.rev + 1);
	}
	if (2 + 4 * m->n > len) {
		pd_log("rx: header %04x says %u objects, only %u bytes", m->hdr, m->n, len);
		return 0;
	}
	for (unsigned i = 0; i < m->n; i++) {
		m->obj[i] = (uint32_t)buf[2 + 4 * i] | (uint32_t)buf[3 + 4 * i] << 8 | (uint32_t)buf[4 + 4 * i] << 16 |
		    (uint32_t)buf[5 + 4 * i] << 24;
	}
	bool soft_reset = m->n == 0 && m->type == C_SOFT_RESET;
	if (!soft_reset && (int)m->id == pd.rx_last_id && (int)(m->type | (m->n ? 0x20 : 0)) == pd.rx_last_type) {
		log_msg("rx (repeat, dropped)", m->hdr, m->obj, m->n, NULL);
		return 0;
	}
	pd.rx_last_id = (int)m->id;
	pd.rx_last_type = (int)(m->type | (m->n ? 0x20 : 0));
	rx_total++;                              /* (no extended message is ever type 13, count 0) */
	pd.last_activity = now_ms();
	if (!(pd.pr && m->n == 1 && !m->ext && m->type == D_SRC_CAP && m->obj[0] == pd.dock_pdo)) {   /* the same answer every 10 s */
		log_msg("rx", m->hdr, m->obj, m->n, NULL);
	}
	return 1;
}

static void dp_kick(const char *why);          /* DisplayPort alternate mode, below */

/* ---- capabilities ---- */

static uint32_t
src_pdo(void)
{
	/* fixed 5 V 1.5 A (the OTG boost: DCDC_OTG_CURRENT_LIMIT_CFG 2 A on macOS), dual-role power, USB comm, DRD */
	return (1u << 29) | (1u << 26) | (1u << 25) | (100u << 10) | 150u;
}

static uint32_t
snk_pdo(void)
{
	return (1u << 29) | (1u << 26) | (1u << 25) | (100u << 10) | 300u;      /* 5 V 3 A */
}

/* ---- Type-C ---- */

struct tc {
	uint8_t sm, misc, src;
	bool attached, source, rd;
};

static int
tc_read(struct tc *t)
{
	if (sweet_spmi_read(SID, TC_SM_STATUS, &t->sm) || sweet_spmi_read(SID, TC_MISC_STATUS, &t->misc) ||
	    sweet_spmi_read(SID, TC_SRC_STATUS, &t->src)) {
		return -1;
	}
	t->attached = (t->sm & 0x20u) != 0;
	t->source = t->attached && (t->misc & 0x40u);
	t->rd = t->source && (t->src & 0x0cu);
	return 0;
}

static void
vbus(bool on)
{
	uint8_t cmd = 0;
	(void)sweet_spmi_read(SID, DCDC_CMD_OTG, &cmd);
	(void)wr_logged(DCDC_CMD_OTG, (uint8_t)(on ? (cmd | 1u) : (cmd & ~1u)), on ? "VBUS on" : "VBUS off");
}

static void
swap_flags(bool on)
{
	uint8_t v = 0, misc = 0;
	if (on && !sweet_spmi_read(SID, TC_MISC_STATUS, &misc) && !sweet_spmi_read(SID, TC_CCOUT, &v)) {
		(void)wr_logged(TC_CCOUT, (uint8_t)((v & ~7u) | 5u | (misc & 2u)), (misc & 2u) ? "CC pinned to CC2" : "CC pinned to CC1");
	}
	if (!sweet_spmi_read(SID, TC_EXIT_STATE, &v)) {
		(void)wr_logged(TC_EXIT_STATE, (uint8_t)(on ? (v | 8u) : (v & ~8u)), on ? "bypass vSafe0V on" : "bypass vSafe0V off");
	}
	if (!sweet_spmi_read(SID, TC_DEBOUNCE, &v)) {
		(void)wr_logged(TC_DEBOUNCE, (uint8_t)(on ? (v | 4u) : (v & ~4u)), on ? "2 ms CC debounce on" : "2 ms CC debounce off");
	}
	if (!on && !sweet_spmi_read(SID, TC_CCOUT, &v)) {
		(void)wr_logged(TC_CCOUT, (uint8_t)(v & ~1u), "CC by the plug again");
	}
	pd.cc_pinned = on;
	pd.cc_pinned_until = 0;
}

static void
restore_port(const char *why)
{
	if (pd.swapped) {
		pd_log("restoring the port (%s)", why);
		if (pd.cc_pinned) {
			swap_flags(false);
		}
		uint8_t mode = 0;
		if (!sweet_spmi_read(SID, TC_MODE_CFG, &mode)) {
			(void)wr_logged(TC_MODE_CFG, (uint8_t)((mode & ~0x1fu) | (pd.mode_cfg_boot & 0x1fu)), "Type-C mode back to dual role");
		}
		pd.swapped = false;
	}
	pd.owns = false;
}

static void
reset_protocol(void)
{
	pd.txid = 0;
	pd.rx_last_id = -1;
	pd.rx_last_type = -1;
}

/* ---- the revision, and who may speak (PD 3.0) ---- */

static uint32_t pd_rev_wanted = 3;
SYSCTL_UINT(_kern, OID_AUTO, sweet_pd_rev, CTLFLAG_RW | CTLFLAG_LOCKED, &pd_rev_wanted, 0,
    "USB-PD: the revision we begin with, 3 or 2 (from the next plug-in on)");

static void
begin_revision(void)
{
	const bool bad = pd.rev3_resets >= 2 && now_ms() - pd.rev3_reset_at < 60000;
	pd.rev = pd_rev_wanted == 2 || bad ? REV_20 : REV_30;
	pd.tx_ng_since = 0;
	pd_log("beginning with PD %u.0%s", pd.rev + 1, bad ? " (3.0 ended in hard resets)" : "");
}

/* before what drops the link: remember it when 3.0 was spoken */
static void
count_reset(void)
{
	if (pd.rev != REV_30) {
		return;
	}
	if (now_ms() - pd.rev3_reset_at > 60000) {
		pd.rev3_resets = 0;
	}
	pd.rev3_resets++;
	pd.rev3_reset_at = now_ms();
}

/*
 * May we begin a message sequence? 2.0: always. 3.0 as the sink: at Rp 3.0 A (SinkTxOK). After 2 s of SinkTxNG we speak anyway: a source that never
 * changes its Rp is not using it.
 */
static bool
may_speak(void)
{
	uint8_t rp = 0;
	if (pd.rev < REV_30 || pd.pr) {
		return true;
	}
	if (!sweet_spmi_read(SID, TC_SNK_STATUS, &rp) && (rp & 2u)) {
		pd.tx_ng_since = 0;
		return true;
	}
	if (pd.tx_ng_since == 0) {
		pd.tx_ng_since = now_ms();
		pd_log("waiting for the dock to let us speak (Rp %#x, not 3.0 A)", rp);
	} else if (now_ms() - pd.tx_ng_since > 2000) {
		pd_log("Rp still %#x after 2 s: speaking anyway", rp);
		return true;
	}
	return false;
}

/* 3.0 as the source: Rp 3.0 A tells the dock that it may speak (its PR_Swap). The current it may draw is the contract's, not Rp's */
static void
show_sink_tx_ok(void)
{
	uint8_t v = 0;
	if (pd.rev < REV_30 || pd.rp_changed || sweet_spmi_read(SID, TC_CURRSRC_CFG, &v)) {
		return;
	}
	pd.rp_boot = v;
	pd.rp_changed = true;
	(void)wr_logged(TC_CURRSRC_CFG, (uint8_t)((v & ~3u) | 2u), "our Rp 3.0 A (SinkTxOK)");
}

static void
restore_rp(void)
{
	if (pd.rp_changed) {
		pd.rp_changed = false;
		(void)wr_logged(TC_CURRSRC_CFG, pd.rp_boot, "our Rp as before");
	}
}

/* ---- policy ---- */

static void
src_accept_request(const struct msg *m)
{
	uint32_t rdo = m->obj[0];
	unsigned pos = (rdo >> 28) & 7, op = ((rdo >> 10) & 0x3ff) * 10, max = (rdo & 0x3ff) * 10;
	pd_log("  request: PDO %u, %u mA operating, %u mA max%s%s%s", pos, op, max, (rdo & (1u << 26)) ? " mismatch" : "",
	    (rdo & (1u << 25)) ? " usb-comm" : "", (rdo & (1u << 24)) ? " no-usb-suspend" : "");
	if (pos != 1 || op > 150 * 10) {
		(void)send(C_REJECT, NULL, 0);
		set_state(PD_SRC_SEND_CAPS, "request rejected");
		pd.deadline = now_ms() + 150;
		return;
	}
	if (send(C_ACCEPT, NULL, 0) != 0) {
		set_state(PD_SRC_SEND_CAPS, "Accept not delivered");
		pd.deadline = now_ms() + 150;
		return;
	}
	IOSleep(25);                                     /* tSrcTransition: 5 V stays 5 V */
	if (send(C_PS_RDY, NULL, 0) == 0) {
		set_state(PD_SRC_READY, "contract: we supply 5 V");
		pd.deadline = now_ms() + 5000;           /* then: has the dock power of its own? */
		pd.dock_power_asked = pd.swap_asked = false;
		pd.deadline2 = 0;
		pd.swap_tries = 0;
		pd.hard_resets = 0;
		pd.recoveries = 0;
		pd.caps_unanswered = 0;
		show_sink_tx_ok();
		dp_kick("contract as source");
	} else {
		set_state(PD_SRC_SEND_CAPS, "PS_RDY not delivered");
		pd.deadline = now_ms() + 150;
	}
}

static void
swap_failed(void)
{
	pd.swap_fails = pd.swap_failed_at && now_ms() - pd.swap_failed_at < 120000 ? pd.swap_fails + 1 : 1;
	pd.swap_failed_at = now_ms();
}

static bool
may_swap(void)
{
	return pd.swap_fails < 2 || now_ms() - pd.swap_failed_at > 120000;
}

/* OURS: we asked and the dock accepted; else it asked and we accept here */
static void
pr_swap_to_sink(bool ours)
{
	pd.swap_asked = false;
	pd.deadline2 = 0;
	pd_log("PR_Swap: we become the sink (data role stays %s)", pd.dr ? "DFP / USB host" : "UFP");
	pd.owns = true;
	pd.swapped = true;
	pd.active_ma = 0;
	if (!ours && send(C_ACCEPT, NULL, 0) != 0) {
		pd_log("PR_Swap: Accept not delivered, staying source");
		pd.owns = false;
		pd.swapped = false;
		return;
	}
	IOSleep(25);                                     /* tSrcTransition */
	swap_flags(true);
	vbus(false);
	uint8_t mode = 0;
	if (!sweet_spmi_read(SID, TC_MODE_CFG, &mode)) {
		(void)wr_logged(TC_MODE_CFG, (uint8_t)((mode & ~0x1fu) | MODE_SNK_ONLY), "Type-C mode sink only (Rd)");
	}
	pd.pr = 0;
	pd.dp_refresh = true;
	pd.get_caps_asked = 0;
	(void)phy_roles();
	IOSleep(450);                                    /* VBUS discharge, < tSrcSwapStdby 650 ms */
	struct tc t;
	if (!tc_read(&t)) {
		pd_log("PR_Swap: Type-C before PS_RDY: state %#x misc %#x src %#x", t.sm, t.misc, t.src);
	}
	/* v50: v49's PS_RDY never completed (TX_CONTROL still 0x41) and the dock hard-reset: up to 3 tries */
	int r = -1;
	for (unsigned i = 0; i < 3 && r != 0; i++) {
		r = send(C_PS_RDY, NULL, 0);
		if (r != 0) {
			phy_diag("PR_Swap: PS_RDY not delivered");
		}
	}
	if (r != 0) {
		pd_log("PR_Swap: our PS_RDY not delivered in 3 tries");
	}
	set_state(PD_SWAP_WAIT_SRC_ON, "waiting for the dock's PS_RDY");
	pd.deadline = now_ms() + 1000;                   /* tPSSourceOn 480 ms, with margin */
}

static void
snk_request(const struct msg *m)
{
	pd.partner_npdo = m->n;
	for (unsigned i = 0; i < m->n; i++) {
		pd.partner_pdo[i] = m->obj[i];
	}
	log_pdos("partner", m->obj, m->n);
	uint32_t p = m->obj[0];
	unsigned cur = p & 0x3ff;                        /* 10 mA */
	if ((p >> 30) != 0 || ((p >> 10) & 0x3ff) != 100) {
		pd_log("  PDO 1 is not fixed 5 V: requesting it at 500 mA anyway");
		cur = 50;
	}
	if (cur > 300) {
		cur = 300;
	}
	/* under 900 mA: take it, and say that it is not enough (Capability Mismatch, bit 26; the maximum is then what we want) */
	const bool little = cur < 90;
	uint32_t rdo = (1u << 28) | (little ? 1u << 26 : 0) | (1u << 25) | (1u << 24) | (cur << 10) | (little ? 90u : cur);
	pd_log("  requesting PDO 1 at %u mA%s", cur * 10, little ? ", mismatch: we want 900 mA or more" : "");
	pd.contract_ma = cur * 10;
	if (pd.active_ma > pd.contract_ma) {
		pd.active_ma = pd.contract_ma;           /* less than before: at once. More only with PS_RDY */
	}
	int r = send(D_REQUEST, &rdo, 1);
	if (r == 0 || r == 3) {
		set_state(PD_SNK_WAIT_ACCEPT, "request sent");
		pd.deadline = now_ms() + 100;
	}
}


/* ---- DisplayPort alternate mode (2026-12-09) ----
 * Structured VDMs (USB PD 2.0 6.4.4, VESA DisplayPort Alt Mode on USB Type-C 1.0): as the DFP we discover the dock's
 * identity, SVIDs and DP modes, enter DP mode, exchange DP status and configure the pin assignment. The dock then
 * reports its HPD (a monitor) in Attention messages. Nothing else of DP is driven yet (PHY, AUX, link: later steps).
 * VDM header: 31:16 SVID, 15 structured, 14:13 version (0), 10:8 object position, 7:6 type (0 REQ 1 ACK 2 NAK 3 BUSY),
 * 4:0 command (1 Discover Identity, 2 SVIDs, 3 Modes, 4 Enter Mode, 5 Exit, 6 Attention, 16 DP Status, 17 DP Configure).
 */
enum { DP_NONE, DP_IDENTITY, DP_SVIDS, DP_MODES, DP_ENTER, DP_STATUS, DP_CONFIGURE, DP_DONE, DP_FAILED, DP_UNSUPPORTED };
static const char *const dp_names[] = { "none", "discover-identity", "discover-svids", "discover-modes", "enter-mode",
	"dp-status", "dp-configure", "configured", "failed", "no DP mode" };
#define SVID_PD 0xff00u
#define SVID_DP 0xff01u
#define VDM_VERSION (pd.rev >= REV_30 ? 1u << 13 : 0u)  /* structured VDM 2.0 with PD 3.0, 1.0 with 2.0 */

static void
dp_set(int step, const char *why)
{
	if (step != pd.dp_step) {
		pd_log("DP alt mode: %s -> %s (%s)", dp_names[pd.dp_step], dp_names[step], why);
	}
	pd.dp_step = step;
	pd.dp_waiting = false;
	pd.dp_tries = 0;
	pd.dp_deadline = now_ms();
}

static void
dp_reset(const char *why)
{
	if (pd.dp_step != DP_NONE) {
		pd_log("DP alt mode reset (%s)", why);
	}
	pd.dp_step = DP_NONE;
	pd.dp_waiting = false;
	pd.hpd = -1;
}

static void
dp_log_status(const char *what, uint32_t st)
{
	static const char *const conn[] = { "nothing", "DFP_D", "UFP_D", "DFP_D+UFP_D" };
	pd_log("  %s %08x: connected %s, %s%s%s%s%s, HPD %s%s", what, st, conn[st & 3], (st & 4) ? "power low, " : "",
	    (st & 8) ? "enabled" : "not enabled", (st & 16) ? ", multi-function preferred" : "",
	    (st & 32) ? ", USB configuration requested" : "", (st & 64) ? ", EXIT requested" : "", (st & 128) ? "HIGH" : "low",
	    (st & 256) ? " + IRQ_HPD" : "");
	int h = (st & 128) ? 1 : 0;
	if (h != pd.hpd) {
		if (pd.hpd >= 0) {
			pd.hpd_changes++;
		}
		pd_log("HPD %s: %s", h ? "HIGH" : "low", h ? "a monitor is connected to the dock" : "no monitor");
		pd.hpd = h;
	}
	if (st & 256) {
		pd.irq_hpds++;
	}
	pd.dp_status = st;
}

static void
dp_send(void)
{
	uint32_t v[2];
	unsigned n = 1;
	switch (pd.dp_step) {
	case DP_IDENTITY:
		v[0] = (SVID_PD << 16) | 0x8000u | VDM_VERSION | 1u;
		break;
	case DP_SVIDS:
		v[0] = (SVID_PD << 16) | 0x8000u | VDM_VERSION | 2u;
		break;
	case DP_MODES:
		v[0] = (SVID_DP << 16) | 0x8000u | VDM_VERSION | 3u;
		break;
	case DP_ENTER:
		v[0] = (SVID_DP << 16) | 0x8000u | VDM_VERSION | (pd.dp_pos << 8) | 4u;
		break;
	case DP_STATUS:
		v[0] = (SVID_DP << 16) | 0x8000u | VDM_VERSION | (pd.dp_pos << 8) | 16u;
		v[1] = 1u;                              /* we: DFP_D connected */
		n = 2;
		break;
	case DP_CONFIGURE:
		/* UFP_U as UFP_D (2), DP v1.3 signalling (1 << 2), the pin assignment */
		v[0] = (SVID_DP << 16) | 0x8000u | VDM_VERSION | (pd.dp_pos << 8) | 17u;
		v[1] = ((1u << pd.dp_pin) << 8) | (1u << 2) | 2u;
		n = 2;
		break;
	default:
		return;
	}
	pd.dp_tries++;
	pd_log("DP alt mode: %s request (try %u)", dp_names[pd.dp_step], pd.dp_tries);
	int r = send(D_VDM, v, n);
	pd.dp_waiting = true;
	pd.dp_deadline = now_ms() + (r == 0 || r == 3 ? 60 : 20);     /* tVDMSenderResponse 30 ms, lenient */
}

/* in a ready state with nothing received: send / time out */
static void
dp_poll(void)
{
	int s = pd.dp_step;
	if (s == DP_NONE || s == DP_DONE || s == DP_FAILED || s == DP_UNSUPPORTED) {
		return;
	}
	if (now_ms() < pd.dp_deadline) {
		return;
	}
	if (pd.dp_waiting && pd.dp_tries >= 3) {
		dp_set(DP_FAILED, "no answer to 3 requests");
		return;
	}
	if (!may_speak()) {
		return;
	}
	if (pd.dp_waiting) {
		pd_log("DP alt mode: %s: no answer in time", dp_names[s]);
	}
	dp_send();
}

/* a contract is in place and we are the DFP: start (or refresh after a swap) */
static void
dp_kick(const char *why)
{
	if (!pd.dr) {
		return;
	}
	if (pd.dp_step == DP_DONE && pd.dp_pos) {
		dp_set(DP_STATUS, why);                  /* after a PR_Swap: refresh the status (HPD) */
	} else if (pd.dp_step == DP_NONE || pd.dp_step == DP_FAILED) {
		dp_set(DP_IDENTITY, why);
	} else {
		return;
	}
	pd.dp_deadline = now_ms() + 300;
}

static void
dp_rx(const struct msg *m)
{
	uint32_t h = m->obj[0];
	unsigned svid = h >> 16, type = (h >> 6) & 3, cmd = h & 0x1f, pos = (h >> 8) & 7;
	static const char *const types[] = { "REQ", "ACK", "NAK", "BUSY" };
	if (!(h & 0x8000u)) {
		pd_log("  unstructured VDM from SVID %#06x ignored", svid);
		return;
	}
	pd_log("  VDM %s SVID %#06x command %u position %u, %u data objects", types[type], svid, cmd, pos, m->n - 1);
	if (type == 0) {
		if (svid == SVID_DP && cmd == 6 && m->n >= 2) {
			dp_log_status("Attention: DP status", m->obj[1]);
			if ((m->obj[1] & 64) && pd.dp_step == DP_DONE) {
				pd_log("DP alt mode: the dock asks to exit DP mode (not done yet)");
			}
		} else if ((cmd >= 1 && cmd <= 5) || cmd == 16 || cmd == 17) {
			/* v50: not a mode we offer: NAK (v49 stayed silent and the dock asked again) */
			uint32_t nak = (svid << 16) | 0x8000u | VDM_VERSION | (pos << 8) | (2u << 6) | cmd;
			pd_log("  (a VDM request from the dock: NAK)");
			(void)send(D_VDM, &nak, 1);
		} else {
			pd_log("  (a VDM request from the dock: ignored)");
		}
		return;
	}
	static const unsigned want[] = { 0, 1, 2, 3, 4, 16, 17 };
	if (pd.dp_step < DP_IDENTITY || pd.dp_step > DP_CONFIGURE || cmd != want[pd.dp_step] || !pd.dp_waiting) {
		pd_log("  (unexpected response in %s)", dp_names[pd.dp_step]);
		return;
	}
	if (type == 3) {                                 /* BUSY: ask again shortly */
		pd.dp_waiting = false;
		pd.dp_deadline = now_ms() + 50;
		return;
	}
	if (type == 2) {
		if (pd.dp_step == DP_IDENTITY) {
			dp_set(DP_SVIDS, "identity NAKed, trying the SVIDs anyway");
		} else if (pd.dp_step == DP_STATUS && pd.dp_pos) {
			dp_set(DP_ENTER, "status NAKed (mode not entered any more?)");
		} else {
			dp_set(DP_FAILED, "NAK");
		}
		return;
	}
	switch (pd.dp_step) {
	case DP_IDENTITY: {
		uint32_t id = m->n > 1 ? m->obj[1] : 0, prod = m->n > 3 ? m->obj[3] : 0;
		static const char *const ufp[] = { "undefined", "PDUSB hub", "PDUSB peripheral", "?3", "?4", "alternate mode adapter",
			"?6", "?7" };
		pd_log("  identity: VID %04x PID %04x bcdDevice %04x, %s%s%s, modal operation %s", id & 0xffff, prod >> 16,
		    prod & 0xffff, ufp[(id >> 27) & 7], (id & (1u << 31)) ? ", USB host" : "", (id & (1u << 30)) ? ", USB device" : "",
		    (id & (1u << 26)) ? "supported" : "NOT supported");
		for (unsigned i = 4; i < m->n; i++) {
			pd_log("  identity VDO %u: %08x", i, m->obj[i]);
		}
		dp_set(DP_SVIDS, "identity known");
		break;
	}
	case DP_SVIDS: {
		bool dp = false;
		for (unsigned i = 1; i < m->n; i++) {
			unsigned a = m->obj[i] >> 16, b = m->obj[i] & 0xffff;
			pd_log("  SVIDs: %04x %04x", a, b);
			dp |= a == SVID_DP || b == SVID_DP;
		}
		dp_set(dp ? DP_MODES : DP_UNSUPPORTED, dp ? "the dock has DisplayPort (0xff01)" : "no 0xff01 SVID");
		break;
	}
	case DP_MODES: {
		if (m->n < 2) {
			dp_set(DP_FAILED, "no modes");
			break;
		}
		for (unsigned i = 1; i < m->n; i++) {
			uint32_t c = m->obj[i];
			static const char *const port[] = { "?", "UFP_D", "DFP_D", "UFP_D+DFP_D" };
			pd_log("  mode %u: %08x: %s, %s, DP%s, DFP_D pins %02x, UFP_D pins %02x%s", i, c, port[c & 3],
			    (c & 64) ? "receptacle" : "plug", (c & 4) ? " 1.3" : "", (c >> 8) & 0xff, (c >> 16) & 0xff,
			    (c & 128) ? ", USB 2.0 not needed" : "");
		}
		uint32_t c = m->obj[1];
		unsigned pins = (c & 64) ? (c >> 16) & 0xff : (c >> 8) & 0xff;
		pd.dp_caps = c;
		pd.dp_pos = 1;
		pd.dp_pin = (pins & 4) ? 2 : (pins & 8) ? 3 : (pins & 16) ? 4 : 0;
		if (!(c & 1) || !pd.dp_pin) {
			dp_set(DP_FAILED, "no UFP_D with pin assignment C, D or E");
			break;
		}
		pd_log("  using mode 1, pin assignment %c (%s)", 'A' + pd.dp_pin, pd.dp_pin == 3 ? "2 DP lanes + USB 3" :
		    "4 DP lanes");
		dp_set(DP_ENTER, "mode chosen");
		break;
	}
	case DP_ENTER:
		dp_set(DP_STATUS, "mode entered");
		break;
	case DP_STATUS:
		if (m->n >= 2) {
			dp_log_status("DP status", m->obj[1]);
		}
		dp_set(DP_CONFIGURE, "status known");
		break;
	case DP_CONFIGURE:
		dp_set(DP_DONE, "configured");
		pd_log("DP alt mode ON: pin assignment %c, plug orientation %s, HPD %s", 'A' + pd.dp_pin, pd.cc2 ? "CC2 (flipped)" :
		    "CC1", pd.hpd > 0 ? "high" : pd.hpd == 0 ? "low" : "unknown");
		break;
	default:
		break;
	}
}

static void
not_supported(void)
{
	(void)send(pd.rev >= REV_30 ? C_NOT_SUPPORTED : C_REJECT, NULL, 0);
}

static void
handle_common(const struct msg *m)
{
	if (m->ext) {
		pd_log("  extended message %u: not supported", m->type);
		not_supported();
		return;
	}
	if (m->n == 0) {
		switch (m->type) {
		case C_GET_SNK_CAP: {
			uint32_t p = snk_pdo();
			(void)send(D_SNK_CAP, &p, 1);
			return;
		}
		case C_GET_SRC_CAP: {
			uint32_t p = src_pdo();
			(void)send(D_SRC_CAP, &p, 1);
			if (pd.pr) {
				set_state(PD_SRC_WAIT_REQUEST, "caps resent on request");
				pd.deadline = now_ms() + 100;
			}
			return;
		}
		case C_DR_SWAP:
			/*
			 * The dock with its charger plugged in first is the USB host, and asks within half a second whether we want to be that: yes. (It
			 * used to be refused, and our own question 0.1 s later accepted.)
			 */
			if (!pd.pr && !pd.dr && pd.state == PD_SNK_READY && send(C_ACCEPT, NULL, 0) == 0) {
				pd.dr = 1;
				pd.dr_swap_asked = true;
				pd.deadline2 = 0;
				(void)phy_roles();
				pd_log("DR_Swap from the dock accepted: we are the DFP / USB host now");
				dp_kick("after DR_Swap");
			} else if (pd.dr || pd.pr || pd.state != PD_SNK_READY) {
				(void)send(C_REJECT, NULL, 0);
			}
			return;
		case C_VCONN_SWAP:
			not_supported();
			return;
		case C_PR_SWAP:
			if (pd.pr && pd.state == PD_SRC_READY && may_swap()) {
				pr_swap_to_sink(false);
			} else {
				(void)send(C_REJECT, NULL, 0);
			}
			return;
		case C_SOFT_RESET:
			reset_protocol();
			(void)send(C_ACCEPT, NULL, 0);
			if (pd.pr) {
				set_state(PD_SRC_SEND_CAPS, "soft reset");
				pd.deadline = now_ms();
				pd.caps_sent = 0;
			} else {
				set_state(PD_SNK_WAIT_CAPS, "soft reset");
				pd.deadline = now_ms() + 2500;
			}
			return;
		case C_PING:
		case C_GOODCRC:
		case C_ACCEPT:
		case C_REJECT:
		case C_WAIT:
		case C_PS_RDY:
		case C_NOT_SUPPORTED:
			pd_log("  (%s ignored in %s)", type_name(false, m->type), state_names[pd.state]);
			return;
		default:
			not_supported();
			return;
		}
	}
	switch (m->type) {
	case D_SRC_CAP:
		if (!pd.pr) {
			snk_request(m);
		} else {
			const bool powered = (m->obj[0] & (1u << 27)) != 0;
			pd.dock_power_asked = false;
			if (m->obj[0] != pd.dock_pdo) {
				log_pdos("the dock as a source would give:", m->obj, m->n);
				pd_log("the dock %s", powered ? "has power from outside" : "has no power of its own");
				pd.dock_pdo = m->obj[0];
				pd.swap_tries = 0;
			}
		}
		return;
	case D_REQUEST:
		if (pd.pr) {
			src_accept_request(m);
		}
		return;
	case D_SNK_CAP:
		log_pdos("partner sink", m->obj, m->n);
		return;
	case D_VDM:
		dp_rx(m);
		return;
	default:
		if (pd.rev >= REV_30 && m->type != D_BIST) {
			pd_log("  data message %u: not supported", m->type);
			not_supported();
		} else {
			pd_log("  data message %u ignored", m->type);
		}
		return;
	}
}

static void
attach(const struct tc *t)
{
	pd.t_attach = now_ms();
	reset_protocol();
	pd.caps_sent = pd.hard_resets = pd.tx_fail_streak = 0;
	pd.active_ma = 0;
	pd.dp_refresh = true;
	pd.dock_pdo = 0;
	pd.dock_power_asked = pd.dock_power_mute = pd.swap_asked = false;
	pd.swap_tries = 0;
	begin_revision();
	pd.partner_npdo = 0;
	pd.get_caps_asked = 0;
	if (now_ms() - pd.snk_hard_reset_at > 60000) {
		pd.snk_hard_reset_sent = false;
	}
	pd.blips = 0;
	pd.blips_since = now_ms();
	pd.snk_phy_cycled = false;
	pd.dr_swap_asked = false;
	pd.deadline2 = 0;
	dp_reset("attach");
	pd.hpd_changes = pd.irq_hpds = 0;
	pd.dp_pos = pd.dp_pin = 0;
	pd.cc2 = (t->misc & 2u) != 0;
	pd.pr = t->source ? 1 : 0;
	pd.dr = t->source ? 1 : 0;              /* the Type-C default: source = DFP. Our DWC3 is a host either way */
	pd_log("attach: Type-C state %#x misc %#x src %#x -> phone is the %s (%s)", t->sm, t->misc, t->src,
	    pd.pr ? "source" : "sink", pd.dr ? "DFP" : "UFP");
	if (pd.pr) {
		set_state(PD_SRC_WAIT_VBUS, "attached as source");
		pd.deadline = now_ms() + 3000;
	} else {
		(void)phy_on();
		set_state(PD_SNK_WAIT_CAPS, "attached as sink");
		pd.deadline = now_ms() + 2500;
	}
}

static void
detach(const char *why)
{
	pd_log("detach (%s) in %s", why, state_names[pd.state]);
	dp_reset(why);
	pd.recoveries = 0;                       /* a real unplug: fresh tries (error recovery restores its count) */
	pd.caps_unanswered = 0;
	pd.caps_fail_run = 0;
	pd.active_ma = 0;
	phy_off();
	restore_rp();
	restore_port(why);
	set_state(PD_IDLE, why);
	pd.t_attach = 0;
}

/*
 * v49: a source whose capabilities are not answered by a Request in tSenderResponse sends a Hard Reset and cycles
 * VBUS (USB PD 2.0 8.3.3.2: PE_SRC_Hard_Reset); v48 sent its capabilities again instead and the dock (HDMI monitor
 * attached) never answered another message. nHardResetCount 2, then PD off until detach.
 */
/*
 * v51: a dock whose PD controller missed its start stays silent through hard resets and VBUS cycles (v48, v50: one
 * GoodCRC in ~150 Source_Capabilities, nothing received). Type-C error recovery (USB Type-C 4.5.2.2.2, Linux
 * typec_disable_cmd): the port off for 150 ms is a real detach to the dock; it attaches again from scratch, and our
 * first capabilities wait 1 s after VBUS (the dock's own start). Two per attach episode, then PD off until unplug.
 */
static void detach(const char *why);
static void
typec_error_recovery(const char *why)
{
	pd.recoveries++;
	count_reset();
	pd_log("Type-C error recovery %u (%s)", pd.recoveries, why);
	phy_diag(why);
	if (pd.recoveries > 3) {
		set_state(PD_OFF, "3 error recoveries did not help: PD off until the dock is unplugged");
		phy_off();
		return;
	}
	dp_reset("error recovery");
	phy_off();
	uint8_t mode = 0;
	if (sweet_spmi_read(SID, TC_MODE_CFG, &mode)) {
		return;
	}
	pd.owns = true;
	vbus(false);
	(void)wr_logged(TC_MODE_CFG, (uint8_t)(mode | 1u), "Type-C port disabled (error recovery)");
	IOSleep(pd.recoveries >= 3 ? 3000 : 150);        /* relish120: the last one long enough for a dock with a charge of its own to lose power */
	(void)wr_logged(TC_MODE_CFG, (uint8_t)(mode & ~1u), "Type-C port enabled again");
	pd.owns = false;                                 /* SweetBattery turns VBUS on again when the dock attaches */
	unsigned keep = pd.recoveries;
	detach("error recovery");
	pd.recoveries = keep;
	pd.caps_unanswered = 0;
	pd.caps_fail_run = 0;
}

static void
src_hard_reset(const char *why)
{
	pd.hard_resets++;
	pd_log("source hard reset %u (%s)", pd.hard_resets, why);
	phy_diag(why);
	dp_reset("hard reset");
	if (pd.hard_resets > 3) {
		typec_error_recovery("3 hard resets of ours");
		return;
	}
	(void)send_hard_reset();
	reset_protocol();
	restore_rp();
	count_reset();
	begin_revision();
	bool owned = pd.owns;
	pd.owns = true;
	IOSleep(30);                                     /* tPSHardReset */
	vbus(false);
	IOSleep(700);                                    /* tSrcRecover */
	vbus(true);
	pd.owns = owned;
	IOSleep(250);                                    /* let the dock power up (tFirstSourceCap 250 ms) */
	(void)phy_on();
	set_state(PD_SRC_SEND_CAPS, "after our hard reset");
	pd.deadline = now_ms();
	pd.caps_sent = 0;
}

static void
hard_reset_received(void)
{
	pd.pending &= ~IRQ_SIG_RX;
	pd.hard_resets++;
	if (pd.state == PD_SWAP_WAIT_SRC_ON) {
		swap_failed();
	}
	pd_log("hard reset RECEIVED (%u in a row) in %s", pd.hard_resets, state_names[pd.state]);
	dp_reset("hard reset");
	reset_protocol();
	restore_rp();                            /* no contract: Rp says again what we can give */
	pd.active_ma = 0;
	count_reset();
	begin_revision();
	if (pd.hard_resets >= 3) {
		restore_port("hard resets");
		typec_error_recovery("3 hard resets from the dock");
		return;
	}
	if (pd.cc_pinned) {
		swap_flags(false);                       /* in the middle of a swap: it is over */
	}
	if (pd.pr) {
		/* source: VBUS to vSafe0V and back (tSrcRecover), then capabilities again; SweetBattery keeps off meanwhile */
		bool owned = pd.owns;
		pd.owns = true;
		vbus(false);
		IOSleep(700);
		vbus(true);
		IOSleep(100);
		pd.owns = owned;
		(void)phy_on();
		set_state(PD_SRC_SEND_CAPS, "after hard reset");
		pd.deadline = now_ms();
		pd.caps_sent = 0;
	} else {
		(void)phy_on();
		set_state(PD_SNK_WAIT_CAPS, "after hard reset");
		pd.deadline = now_ms() + 2500;
	}
}

/*
 * 2026-12-11 (Relish, kernel_task CPU): the loop no longer runs every 1 ms when the port is quiet. A pass reads the PD
 * PHY and up to three Type-C registers over SPMI (each read spins until the PMIC answers), so 1 ms passes were ~1,000
 * wakeups and thousands of spinning reads a second for as long as a charger or dock was attached. Fast passes stay
 * wherever timing matters: negotiation states, 50 us passes for 30 ms after any message (v50), DP alt-mode steps,
 * pending deadlines. A settled contract sleeps sweet_pd_idle_ms between passes; an attached-state detach check
 * sweet_pd_detach_ms. kern.sweet_pd_passes counts passes (read it twice, 10 s apart, for the rate).
 */
static uint32_t pd_idle_ms = 10, pd_detach_ms = 5;
static uint64_t pd_passes;
SYSCTL_UINT(_kern, OID_AUTO, sweet_pd_idle_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &pd_idle_ms, 0,
    "USB-PD: ms between passes with a settled contract and nothing pending (was 1)");
SYSCTL_UINT(_kern, OID_AUTO, sweet_pd_detach_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &pd_detach_ms, 0,
    "USB-PD: ms between Type-C detach checks while attached (was 1)");
SYSCTL_QUAD(_kern, OID_AUTO, sweet_pd_passes, CTLFLAG_RD | CTLFLAG_LOCKED, &pd_passes, "USB-PD loop passes");

static bool
pd_settled(void)
{
	/* 2026-12-11 (relish6 test: 290 passes/s with a charger): a sink still waiting for Source_Capabilities from a
	 * charger that does not speak PD sits in PD_SNK_WAIT_CAPS for good (deadline 30 s out), so that state is quiet
	 * too while its deadline is far; a PD charger's capabilities are read within pd_idle_ms (the reply may take
	 * tSenderResponse, 24-30 ms). */
	if (pd.state != PD_SRC_READY && pd.state != PD_SNK_READY && pd.state != PD_SNK_WAIT_CAPS) {
		return false;
	}
	if (pd.deadline2 || (pd.dp_step >= DP_IDENTITY && pd.dp_step <= DP_CONFIGURE)) {
		return false;
	}
	uint64_t now = now_ms();
	return pd.deadline == 0 || pd.deadline > now + 2u * pd_idle_ms;
}

static void
step(void)
{
	pd_passes++;
	/*
	 * v50: the PD PHY has one receive buffer; a partner's next message 1-5 ms after the last one was discarded
	 * (no GoodCRC, then its Soft_Reset) while this loop slept ~1-2 ms and read three Type-C registers first. Now:
	 * the PHY first, the Type-C state at most every 5 ms (idle: every pass), and 50 us passes for 30 ms after any
	 * message in or out.
	 */
	static struct tc t;
	static uint64_t tc_at;
	if (pd.state == PD_IDLE || pd.state == PD_OFF || now_ms() - tc_at >= 5) {
		if (tc_read(&t)) {
			IOSleep(50);
			return;
		}
		tc_at = now_ms();
	}
	if (pd.state == PD_IDLE) {
		if (t.attached && (!t.source || t.rd)) {
			attach(&t);
		} else {
			IOSleep(sweet_quiet_ms(20, 250));       /* nothing plugged in */
		}
		return;
	}
	if (pd.cc_pinned && !pd.cc_pinned_until && pd.state != PD_SWAP_WAIT_SRC_ON) {
		pd.cc_pinned_until = now_ms() + 1000;    /* the wait ended without the dock's PS_RDY (its capabilities, a Soft_Reset) */
	}
	if (pd.cc_pinned && pd.cc_pinned_until && ((t.attached && !t.source) || now_ms() > pd.cc_pinned_until)) {
		pd_log("after the swap: Type-C state %#x misc %#x", t.sm, t.misc);
		swap_flags(false);
	}
	/* detach: not attached for 60 ms; ignored during a swap (the Type-C machine re-attaches on the other side) */
	static uint64_t gone;
	if (t.attached || pd.state == PD_SWAP_WAIT_SRC_ON || pd.cc_pinned) {
		if (gone) {
			/* v47: a few ms "detached" a couple of times a second (PMIC Type-C state machine): counted, summarised */
			pd.blips++;
		}
		gone = 0;
		if (pd.blips && now_ms() - pd.blips_since > 60000) {
			pd_log("%u short Type-C detaches (< 60 ms) ignored in the last minute", pd.blips);
			pd.blips = 0;
			pd.blips_since = now_ms();
		}
	}
	if (!t.attached && pd.state != PD_SWAP_WAIT_SRC_ON && !pd.cc_pinned) {
		if (!gone) {
			gone = now_ms();
		}
		if (now_ms() - gone > 60) {
			gone = 0;
			detach("Type-C detached");
		}
		tc_at = 0;                               /* re-read the Type-C state next pass */
		IOSleep(pd_detach_ms >= 1 && pd_detach_ms <= 20 ? pd_detach_ms : 5);   /* 2026-12-11: was 1 */
		return;
	}
	if (pd.state == PD_OFF) {
		IOSleep(20);
		return;
	}
	if (phy_irqs() & IRQ_SIG_RX) {
		hard_reset_received();
		return;
	}
	struct msg m;
	bool got = receive(&m) == 1;
	uint64_t now = now_ms();
	switch (pd.state) {
	case PD_SRC_WAIT_VBUS: {
		uint8_t cmd = 0;
		(void)sweet_spmi_read(SID, DCDC_CMD_OTG, &cmd);
		if (cmd & 1u) {
			/* v49: the dock powers up first (tFirstSourceCap 250 ms); v51: 1 s after an error recovery */
			IOSleep(pd.recoveries ? 1000 : 200);
			(void)phy_on();
			set_state(PD_SRC_SEND_CAPS, "our VBUS is on");
			pd.deadline = now_ms();
		} else if (now > pd.deadline) {
			pd_log("our VBUS never came on (SweetBattery checkTypec): PD off");
			set_state(PD_OFF, "no VBUS");
		}
		break;
	}
	case PD_SRC_SEND_CAPS:
		if (got) {
			handle_common(&m);
		} else if (now >= pd.deadline) {
			uint32_t p = src_pdo();
			if (pd.caps_sent == 0) {
				log_pdos("our source", &p, 1);
			}
			pd.caps_sent++;
			int r = send(D_SRC_CAP, &p, 1);
			if (r == 0 || r == 3) {
				pd.caps_fail_run = 0;
				set_state(PD_SRC_WAIT_REQUEST, "capabilities delivered");
				pd.deadline = now_ms() + 100;    /* tSenderResponse 30 ms, lenient */
			} else if (++pd.caps_fail_run >= 10) {
				typec_error_recovery("10 Source_Capabilities in a row without GoodCRC");
			} else if (pd.caps_sent >= 50) {
				if (pd.hard_resets < 3) {
					src_hard_reset("50 Source_Capabilities without GoodCRC");
				} else {
					set_state(PD_OFF, "50 Source_Capabilities without GoodCRC: no PD partner");
					phy_off();
				}
			} else {
				pd.deadline = now_ms() + 150;    /* tTypeCSendSourceCap */
			}
		}
		break;
	case PD_SRC_WAIT_REQUEST:
		if (got) {
			handle_common(&m);
		} else if (now > pd.deadline) {
			if (++pd.caps_unanswered >= 2) {
				typec_error_recovery("capabilities delivered twice, no Request");
			} else {
				src_hard_reset("capabilities delivered, no Request in 100 ms");
			}
		}
		break;
	case PD_SRC_READY:
		if (got && pd.swap_asked && m.n == 0 && !m.ext && (m.type == C_ACCEPT || m.type == C_REJECT || m.type == C_WAIT ||
		    m.type == C_NOT_SUPPORTED)) {
			if (m.type == C_ACCEPT) {
				pr_swap_to_sink(true);
			} else {
				pd_log("the dock %s our PR_Swap", m.type == C_WAIT ? "puts off" : "refuses");
				pd.swap_asked = false;
				pd.deadline2 = 0;
			}
		} else if (got && pd.dock_power_asked && m.n == 0 && !m.ext && (m.type == C_REJECT || m.type == C_NOT_SUPPORTED)) {
			pd_log("the dock does not say whether it has power: not asking again");
			pd.dock_power_asked = false;
			pd.dock_power_mute = true;
			pd.deadline = 0;
		} else if (got) {
			handle_common(&m);
		} else if (pd.swap_asked && now > pd.deadline2) {
			pd_log("no answer to our PR_Swap");
			pd.swap_asked = false;
			pd.deadline2 = 0;
		} else if (pd.dp_step >= DP_IDENTITY && pd.dp_step <= DP_CONFIGURE) {
			dp_poll();
		} else if (!pd.swap_asked && !pd.dock_power_mute && now > pd.deadline) {
			/*
			 * A dock with a brick plugged in asks for the swap itself, usually after some seconds. This is for when it does not: 10 s
			 * after it said it has power, three times.
			 */
			pd.deadline = now + 10000;
			if ((pd.dock_pdo & (1u << 27)) && pd.swap_tries < 3 && may_swap()) {
				pd.swap_tries++;
				pd_log("the dock has power and did not ask: asking for a PR_Swap (%u/3)", pd.swap_tries);
				if (send(C_PR_SWAP, NULL, 0) == 0) {
					pd.swap_asked = true;
					pd.deadline2 = now_ms() + 100;
				}
			} else {
				pd.hush = pd.dock_pdo != 0;
				pd.dock_power_asked = send(C_GET_SRC_CAP, NULL, 0) == 0;
				pd.hush = false;
			}
		}
		break;
	case PD_SNK_READY:
		/*
		 * v50: the dock with its charger plugged in first came up as source AND USB host (v49 test B): the phone is
		 * the UFP and the dock's hub cannot work. Ask once for a data role swap (the dock's PDO 1 says dual-role
		 * data); accepted: we are the DFP / USB host, and DP alt mode starts.
		 */
		if (got && pd.dr_swap_asked && pd.deadline2 && m.n == 0 && (m.type == C_ACCEPT || m.type == C_REJECT ||
		    m.type == C_WAIT || m.type == C_NOT_SUPPORTED)) {
			pd.deadline2 = 0;
			if (m.type == C_ACCEPT) {
				pd.dr = 1;
				(void)phy_roles();
				pd_log("DR_Swap accepted: we are the DFP / USB host now (the dock's hub should appear)");
				dp_kick("after DR_Swap");
			} else {
				pd_log("DR_Swap %s by the dock: we stay the UFP", m.type == C_WAIT ? "answered Wait" : "rejected");
			}
		} else if (got) {
			handle_common(&m);
		} else if (!pd.dr && !pd.dr_swap_asked && pd.partner_npdo && (pd.partner_pdo[0] & (1u << 25)) &&
		    now_ms() > pd.ready_at + 500 && may_speak()) {
			pd.dr_swap_asked = true;
			pd_log("we are the UFP and the dock has dual-role data: asking for DR_Swap");
			if (send(C_DR_SWAP, NULL, 0) == 0) {
				pd.deadline2 = now_ms() + 100;
			}
		} else if (pd.deadline2 && now_ms() > pd.deadline2) {
			pd.deadline2 = 0;
			pd_log("DR_Swap: no answer in 100 ms");
		} else if (pd.dp_step >= DP_IDENTITY && pd.dp_step <= DP_CONFIGURE) {
			dp_poll();
		} else if (pd.contract_ma < 1500 && pd.get_caps_asked < 6 && now > pd.deadline && may_speak()) {
			/*
			 * v47: after the swap the dock offered 5 V 500 mA (One UI ended at 3 A): its own charger was probably
			 * still negotiating. Ask again every 10 s, 6 times, while the contract is under 1.5 A.
			 */
			pd.get_caps_asked++;
			pd_log("contract %u mA: asking for the source's capabilities again (%u/6)", pd.contract_ma,
			    pd.get_caps_asked);
			(void)send(C_GET_SRC_CAP, NULL, 0);
			pd.deadline = now_ms() + 10000;
		} else if (pd.deadline && now > pd.deadline && (pd.contract_ma >= 1500 || pd.get_caps_asked >= 6)) {
			pd.deadline = 0;                         /* nothing left to ask: quiet passes (it was 1 ms from here on) */
		}
		break;
	case PD_SWAP_WAIT_SRC_ON:
		if (got && m.n == 0 && m.type == C_PS_RDY) {
			pd_log("PR_Swap done: the dock supplies VBUS; we are the sink");
			set_state(PD_SNK_WAIT_CAPS, "swap complete");
			pd.deadline = now_ms() + 2500;
			pd.cc_pinned_until = now_ms() + 1000;    /* step() drops the swap's flags when the port is a sink */
		} else if (got) {
			handle_common(&m);
		} else if (now > pd.deadline) {
			struct tc t2;
			(void)tc_read(&t2);
			pd_log("PR_Swap: no PS_RDY from the dock in 1 s (Type-C state %#x misc %#x src %#x): hard reset", t2.sm,
			    t2.misc, t2.src);
			(void)send_hard_reset();
			restore_port("swap failed");
			swap_failed();
			typec_error_recovery("the power role swap failed");
		}
		break;
	case PD_SNK_WAIT_CAPS:
		if (got) {
			handle_common(&m);
		} else if (now > pd.deadline) {
			if (!pd.snk_hard_reset_sent && !pd.swapped && !pd.snk_phy_cycled) {
				/* v49: nothing received as the sink at attach (v47, v48): look, then restart the PHY once first */
				pd.snk_phy_cycled = true;
				phy_diag("sink: no Source_Capabilities in 2.5 s");
				phy_off();
				IOSleep(5);
				(void)phy_on();
				pd.deadline = now_ms() + 2500;
			} else if (!pd.snk_hard_reset_sent && !pd.swapped) {
				/*
				 * v47: a charger attached at boot had given up on PD before this PHY listened (its
				 * Source_Capabilities never GoodCRC'd); a hard reset restarts it (Linux: SinkWaitCapTimer)
				 */
				pd.snk_hard_reset_sent = true;
				pd.snk_hard_reset_at = now_ms();
				pd_log("no Source_Capabilities in 2.5 s: hard reset to restart the source's PD (once)");
				(void)send_hard_reset();
				pd.deadline = now_ms() + 5000;
			} else {
				pd_log("no Source_Capabilities (still charging at the Type-C current); waiting on");
				pd.deadline = now_ms() + 30000;
			}
		}
		break;
	case PD_SNK_WAIT_ACCEPT:
		if (got && m.n == 0 && m.type == C_ACCEPT) {
			set_state(PD_SNK_WAIT_PS_RDY, "accepted");
			pd.deadline = now_ms() + 600;            /* tPSTransition 550 ms */
		} else if (got && m.n == 0 && (m.type == C_REJECT || m.type == C_WAIT)) {
			if (pd.active_ma) {                      /* the contract in force stays */
				pd.contract_ma = pd.active_ma;
				set_state(PD_SNK_READY, "request rejected / wait: the old contract stays");
				pd.deadline = now_ms() + 10000;
			} else {
				set_state(PD_SNK_WAIT_CAPS, "request rejected / wait");
				pd.deadline = now_ms() + 2500;
			}
		} else if (got) {
			handle_common(&m);
		} else if (now > pd.deadline) {
			set_state(PD_SNK_WAIT_CAPS, "no Accept in 100 ms");
			pd.deadline = now_ms() + 2500;
		}
		break;
	case PD_SNK_WAIT_PS_RDY:
		if (got && m.n == 0 && m.type == C_PS_RDY) {
			pd.hard_resets = 0;
			set_state(PD_SNK_READY, "contract: we take 5 V");
			pd.ready_at = now_ms();
			pd.deadline = pd.ready_at + (pd.get_caps_asked ? 10000 : 3000);
			if (pd.active_ma != pd.contract_ma) {
				pd_log("we may draw %u mA (was %u)", pd.contract_ma, pd.active_ma);
			}
			pd.active_ma = pd.contract_ma;
			/* a new current alone leaves DisplayPort as it is: relish-dockd takes a step out of "configured" for an unplug */
			if (pd.dp_step != DP_DONE || pd.dp_refresh) {
				dp_kick("contract as sink");
			}
			pd.dp_refresh = false;
		} else if (got) {
			handle_common(&m);
		} else if (now > pd.deadline) {
			set_state(PD_SNK_WAIT_CAPS, "no PS_RDY in 600 ms");
			pd.deadline = now_ms() + 2500;
		}
		break;
	default:
		break;
	}
	if (now_ms() - pd.last_activity < 30) {
		delay(50);
	} else if (pd_settled()) {
		IOSleep(pd_idle_ms >= 1 && pd_idle_ms <= 50 ? pd_idle_ms : 10);        /* 2026-12-11: was 1 */
	} else {
		IOSleep(1);
	}
}

static void
pd_thread(void *arg __unused, wait_result_t wr_ __unused)
{
	pd_log("thread running (sweetpd=%d%s)", pd.mode, pd.mode == 2 ? ": listen only" : "");
	uint8_t id[6] = { 0 };
	int ide = 0;
	for (unsigned i = 0; i < 6; i++) {
		ide |= sweet_spmi_read(SID, PDPHY + i, &id[i]);
	}
	pd_log("PD PHY peripheral 0x1700: revision %02x %02x %02x %02x, type %02x subtype %02x%s", id[0], id[1], id[2],
	    id[3], id[4], id[5], ide ? " (SPMI read FAILED)" : "");
	for (;;) {
		step();
	}
}

int
sweet_pd_start(void)
{
	if (pd.started) {
		return 0;
	}
	pd.mode = 1;
	(void)PE_parse_boot_argn("sweetpd", &pd.mode, sizeof(pd.mode));
	if (pd.mode == 0) {
		printf("SWEET PD: off (sweetpd=0)\n");
		return 0;
	}
	pd.log_lock = IOLockAlloc();
	pd.state = PD_IDLE;
	pd.rev = REV_30;
	(void)sweet_spmi_read(SID, TC_MODE_CFG, &pd.mode_cfg_boot);
	if ((pd.mode_cfg_boot & 0x1fu) != MODE_TRY_SNK) {
		pd_log("Type-C mode cfg %#x at start (expected try.SNK %#x)", pd.mode_cfg_boot, MODE_TRY_SNK);
	}
	thread_t th;
	if (kernel_thread_start(pd_thread, NULL, &th) != KERN_SUCCESS) {
		pd_log("thread start FAILED");
		return ENOMEM;
	}
	thread_deallocate(th);
	pd.started = true;
	return 0;
}

int
sweet_pd_owns_port(void)
{
	return pd.owns ? 1 : 0;
}

/* what the contract lets us draw from the charger or dock at 5 V; 0 without one (then Rp and the charger type decide) */
unsigned
sweet_pd_contract_ma(void)
{
	return pd.active_ma;
}

static int
sysctl_sweet_pd SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	static const uint16_t regs[] = { 0x1704, 0x1705, 0x1710, 0x1711, 0x1712, 0x1713, 0x1715, 0x1718, 0x1719, 0x1740,
		0x1742, 0x1744, 0x1746, 0x1748, 0x174a, 0x174b, 0x174c, 0x1508, 0x1509, 0x150b, 0x1544, 0x1548, 0x1550, 0x1562, 0x1140,
		0x1310, 0x1506, 0x1552, 0x1370, 0x1106, 0x1107, 0x1108, 0x110a, 0x110b, 0x1006, 0x1007, 0x1061 };
	size_t cap = sizeof(pd.log) + 2048;
	char *buf = kalloc_data(cap, Z_WAITOK | Z_ZERO);
	if (!buf) {
		return ENOMEM;
	}
	size_t n = (size_t)snprintf(buf, cap, "state %s, %s, %s, owns port %d, swapped %d, txid %u, sweetpd=%d\n"
	    "DP alt mode %s, pin assignment %c, caps %08x, status %08x, HPD %s (%u changes, %u IRQ_HPD), plug %s\n",
	    state_names[pd.state], pd.pr ? "source" : "sink", pd.dr ? "DFP" : "UFP", pd.owns, pd.swapped, pd.txid, pd.mode,
	    dp_names[pd.dp_step], pd.dp_pin ? 'A' + pd.dp_pin : '-', pd.dp_caps, pd.dp_status,
	    pd.hpd > 0 ? "high" : pd.hpd == 0 ? "low" : "unknown", pd.hpd_changes, pd.irq_hpds, pd.cc2 ? "CC2" : "CC1");
	for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]) && n < cap - 32; i++) {
		uint8_t v = 0;
		int e = sweet_spmi_read(SID, regs[i], &v);
		n += (size_t)snprintf(buf + n, cap - n, e ? "%#x=err%d%s" : "%#x=%#04x%s", regs[i], e ? e : v,
		    (i % 8 == 7) ? "\n" : " ");
	}
	uint8_t limit = 0, inforce = 0;
	(void)sweet_spmi_read(SID, 0x1370, &limit);
	(void)sweet_spmi_read(SID, 0x1107, &inforce);
	n += (size_t)snprintf(buf + n, cap - n, "\nPD %u.0, contract %u mA; charger input limit set %u mA, in force %u mA\n", pd.rev + 1,
	    pd.active_ma, limit * 50u, inforce * 50u);
	if (pd.log_lock) {
		IOLockLock(pd.log_lock);
		size_t l = strlcpy(buf + n, pd.log, cap - n);
		n += l < cap - n ? l : cap - n - 1;
		IOLockUnlock(pd.log_lock);
	}
	int e = SYSCTL_OUT(req, buf, n + 1);
	kfree_data(buf, cap);
	return e;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_pd, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, sysctl_sweet_pd, "A",
    "USB PD: live PD PHY / Type-C registers, state and log");
#endif /* ARM64_BOARD_CONFIG_SWEET && XNU_TARGET_OS_OSX */

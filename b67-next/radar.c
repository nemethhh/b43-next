// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The radar detector of the 5 GHz core, for DFS (phy/dfs.md)
 *
 * With ax_dfs, the AP's interface combination has the radar widths, so that
 * mac80211 and hostapd run the CAC and the in-service monitoring on a DFS
 * channel; its radar_enabled turns the detector on. The detector is the
 * PHY's: its thresholds and fields (burst A', 3.1, 14), P 0x25c = 1 to enable
 * it and P 0x25a = 1 to open its gate; it fills two FIFOs of 6-word records,
 * which a host poll reads every 151 ms with the MAC suspended, as stock's (5).
 * What a record holds is not known (10 item 1): the records are kept as they
 * are, for debugfs, and no pulse is decoded yet, so no radar is detected but
 * one simulated (b67_radar_simulate()).
 *
 * The detector is off in every calibration: a switch turns it off first, as
 * stock's switch to a non-DFS channel does (11.6), and the chanspec's
 * programming after the switch writes it again, gate closed first (burst B).
 * The calibration of a DFS channel thus stays in the channel set, before the
 * CAC, where stock defers it to the CAC end (3.3, 9 item 6 [I]).
 *
 * The hold: radar_enabled without a running AP, which is mac80211's CAC, and
 * also the short time from the CAC's end, where mac80211 lets the channel go,
 * to the AP's start on it. As in stock's CAC (4.2 [M]), the own address is
 * blanked in SHM 0x308-0x30c and the AMT SELF entry, so that the microcode
 * answers nothing [I], and no frame is let out (b67_tx_allow()): mac80211's
 * are refused, where stock's queues hold theirs (D11 0x0d4 bits 5:0, 4.2
 * [I]), which is not written. The AP's start writes its address again
 * (b67_ap_start()), and the hold ends there, as stock's ISM entry (6 [M]).
 */

#include <linux/bitfield.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "b67.h"
#include "beacon.h"
#include "main.h"
#include "radar.h"
#include "xmit.h"

bool b67_modparam_ax_dfs;
module_param_named(ax_dfs, b67_modparam_ax_dfs, bool, 0444);
MODULE_PARM_DESC(ax_dfs,
		 "802.11ax: DFS on the 5 GHz core: the channels 52-144, the radar widths for mac80211's CAC, the radar detector and its raw records in debugfs. Test only: no pulse is decoded, so no radar is ever detected; do not run an AP on a DFS channel with it outside a test (default off)");

/*
 * The radar block of the PHY (phy/dfs.md 3.1, 5, 14 [M]). Each poll reads
 * P 0x250, the first field, P 0x260 (0x3237, a field) and P 0x160 (0x0043).
 * radarargs' thresh0 and thresh1 are written twice, one copy for each FIFO
 * [I], as is fmdemodcfg once. P 0x25c enables the detector, and P 0x25a,
 * closed around a calibration, gates it [I].
 */
#define B67_PHY_RADAR_FIELDS		0x0250
#define B67_PHY_RADAR_COUNT(f)		(0x0251 + (f))	/* FIFO f's count */
#define B67_PHY_RADAR_DATA(f)		(0x0253 + (f))	/* FIFO f's words */
#define B67_PHY_RADAR_THRESH0		0x0255
#define B67_PHY_RADAR_THRESH1		0x0256
#define B67_PHY_RADAR_FMDEMOD		0x0259
#define B67_PHY_RADAR_GATE		0x025a
#define B67_PHY_RADAR_ENABLE		0x025c
#define B67_PHY_RADAR_THRESH0_B		0x0266
#define B67_PHY_RADAR_THRESH1_B		0x0267
#define B67_PHY_RADAR_UNK_260		0x0260
#define B67_PHY_UNK_160			0x0160

/* A count register (5 [M]) */
#define B67_RADAR_COUNT_WORDS		GENMASK(8, 0)	/* The reads that follow */
#define B67_RADAR_COUNT_FULL		BIT(10)		/* Set at 504 alone [I: full] */
#define B67_RADAR_COUNT_NEVER		(BIT(9) | GENMASK(15, 11))

/* The values of radar on (3.1 radarargs, 14 [M]; thresh0 by chanspec below) */
#define B67_RADAR_THRESH0		0x06b0
#define B67_RADAR_THRESH0_UPPER		0x06a8
#define B67_RADAR_THRESH1		0x0030
#define B67_RADAR_FMDEMODCFG		0x7f09
/* And of radar off: the bandwidth step's (3.1, 14 [M]) */
#define B67_RADAR_THRESH1_OFF		0x0040

/* Stock's poll interval (5: median 151.00 ms in all phases [M]) */
#define B67_RADAR_POLL_MS		151

/*
 * thresh0 (P 0x255/0x266) by the chanspec's centre channel and bandwidth:
 * 0x06a8 from channel 100 on at 20 and 80 MHz, 0x06b0 otherwise (14). [M] at
 * every DFS chanspec, at 36/80 and at those of UNII-1 and 3 of 14.1 (36/20,
 * 36l, 40u, 149/20, 149l, 153u, 149/80, 161/80); [I] by the rule at the
 * other chanspecs of UNII-1 and 3.
 */
static u16 b67_radar_thresh0(u16 chanspec)
{
	if (FIELD_GET(B67_CHANSPEC_CHAN, chanspec) >= 100 &&
	    b67_chanspec_bw(chanspec) != 1)
		return B67_RADAR_THRESH0_UPPER;
	return B67_RADAR_THRESH0;
}

static void b67_radar_hostf1(struct b67_wl *wl, bool on)
{
	u16 v = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1);

	v = on ? v | B67_HOSTF1_RADARW : v & ~B67_HOSTF1_RADARW;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1, v);
}

/*
 * The detector on for @chanspec, with the MAC suspended: stock's burst B, P
 * 0x25a = P 0x25c = 0, then burst A' whole, in its order (3.1, 3.2 [M]): the
 * thresholds, SHM 0x66, P 0x25c = 1, the fields with P 0x25a = 1, then the
 * channel's extra (14), and SHM 0x5e bit 13 (3.2). No bandwidth step after it.
 */
static void b67_radar_on(struct b67_wl *wl, u16 chanspec)
{
	u16 thresh0 = b67_radar_thresh0(chanspec);

	b67_phy_write(wl, B67_PHY_RADAR_GATE, 0);
	b67_phy_write(wl, B67_PHY_RADAR_ENABLE, 0);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH0, thresh0);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH1, B67_RADAR_THRESH1);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH0_B, thresh0);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH1_B, B67_RADAR_THRESH1);
	b67_phy_write(wl, B67_PHY_RADAR_FMDEMOD, B67_RADAR_FMDEMODCFG);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_RADAR,
			B67_RADAR_THRESH1);
	b67_phy_write(wl, B67_PHY_RADAR_ENABLE, 1);
	b67_phy_ax_radar_fields(wl, chanspec);
	b67_phy_ax_radar_extra(wl, chanspec);
	b67_radar_hostf1(wl, true);
}

/*
 * The detector off on @chanspec, with the MAC suspended: the non-radar end
 * state of an up (9 item 2; 3.1, 14 [M]), P 0x25a = P 0x25c = 0 and the
 * bandwidth step's values, thresh1 0x0040 among them; and SHM 0x5e bit 13
 * cleared, as stock's radar 0 (11.7). thresh0, P 0x259 and SHM 0x66 stay, as
 * there; so does the channel's extra, a channel rule (14).
 */
static void b67_radar_off(struct b67_wl *wl, u16 chanspec)
{
	unsigned int bw = b67_chanspec_bw(chanspec);

	b67_phy_write(wl, B67_PHY_RADAR_GATE, 0);
	b67_phy_write(wl, B67_PHY_RADAR_ENABLE, 0);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH1, B67_RADAR_THRESH1_OFF);
	b67_phy_write(wl, B67_PHY_RADAR_THRESH1_B, B67_RADAR_THRESH1_OFF);
	b67_phy_write(wl, B67_PHY_RADAR_FIELDS, bw ? 0xac32 : 0xa419);
	b67_phy_write(wl, 0x025b, bw == 2 ? 0x0020 : bw ? 0x0010 : 0x0008);
	b67_phy_write(wl, 0x0261, bw ? 0x0028 : 0x0014);
	b67_phy_write(wl, 0x0262, bw ? 0x0190 : 0x00c8);
	b67_phy_write(wl, 0x0263, bw ? 0x0032 : 0x0019);
	b67_radar_hostf1(wl, false);
}

/* The chanspec the detector is for, or 0 */
static u16 b67_radar_target(const struct b67_wl *wl)
{
	const struct b67_radar *r = wl->radar;
	u16 cs = wl->chanspec;

	if (!(r->want || r->forced) || !b67_chanspec_5g(cs) ||
	    b67_chanspec_bw(cs) > 2)
		return 0;
	return cs;
}

/* Whether the poll runs: stock's stops at an event (9 item 4 [M]) */
static bool b67_radar_polling(const struct b67_wl *wl)
{
	const struct b67_radar *r = wl->radar;

	return r->prog && wl->up && wl->tuned && !wl->visit &&
	       (!r->taken || r->forced);
}

/* The next poll, if none is queued */
static void b67_radar_queue(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;

	ieee80211_queue_delayed_work(wl->hw, &r->poll_work,
				     msecs_to_jiffies(READ_ONCE(r->poll_ms)));
}

/*
 * The detector and the hold as mac80211 and debugfs want them now, with the
 * mutex held. Off the chanspec (a switch or a visit) or down, nothing: the
 * switch and the down have turned the detector off, and the way back and the
 * next up come here again. After a switch, the detector is programmed anew
 * for the chanspec, or its thresholds and SHM bit go. The TX is held before
 * the own address goes, and let out after it is back.
 */
void b67_radar_apply(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;
	bool hold, prog;
	u16 cs;
	int err;

	if (!r)
		return;
	lockdep_assert_held(&wl->mutex);
	if (!wl->up || !wl->tuned || wl->visit)
		return;
	cs = b67_radar_target(wl);
	hold = r->want && !READ_ONCE(wl->ap.on);
	prog = cs != r->prog || (!cs && r->armed);
	if (hold && !r->hold) {
		WRITE_ONCE(r->hold, true);
		b67_tx_allow(wl->tx, 0);
		r->holds++;
		dev_dbg(&wl->core->dev, "radar: TX held on chanspec 0x%04x\n",
			wl->chanspec);
	}
	if (prog || hold != r->blanked) {
		err = b67_mac_suspend(wl);
		if (err) {
			r->suspend_errs++;
			dev_err(&wl->core->dev, "radar detector not set for chanspec 0x%04x (%d)\n",
				cs, err);
			return;
		}
		if (prog) {
			if (cs)
				b67_radar_on(wl, cs);
			else
				b67_radar_off(wl, wl->chanspec);
			r->prog = cs;
			r->armed = cs != 0;
			r->taken = false;
			if (cs)
				r->progs++;
			dev_dbg(&wl->core->dev, "radar detector %s on chanspec 0x%04x\n",
				cs ? "on" : "off", wl->chanspec);
		}
		if (hold != r->blanked) {
			b67_self_blank(wl, hold);
			r->blanked = hold;
		}
		b67_mac_resume(wl);
	}
	if (!hold && r->hold) {
		WRITE_ONCE(r->hold, false);
		b67_tx_open(wl);
		dev_dbg(&wl->core->dev, "radar: TX let out on chanspec 0x%04x\n",
			wl->chanspec);
	}
	if (b67_radar_polling(wl))
		b67_radar_queue(wl);
}

/* b67_radar_apply() with the mutex taken */
void b67_radar_update(struct b67_wl *wl)
{
	if (!wl->radar)
		return;
	mutex_lock(&wl->mutex);
	b67_radar_apply(wl);
	mutex_unlock(&wl->mutex);
}

/* mac80211's radar_enabled, of each config; b67_radar_update() applies it */
void b67_radar_want(struct b67_wl *wl, bool on)
{
	if (!wl->radar)
		return;
	mutex_lock(&wl->mutex);
	wl->radar->want = on;
	mutex_unlock(&wl->mutex);
}

/*
 * Before the PHY's switch, with the MAC suspended and the mutex held: the
 * detector off for its calibration, P 0x25a = P 0x25c = 0, as stock's switch
 * to a non-DFS channel writes them (11.6 [M]); the thresholds and the SHM
 * words stay, for b67_radar_apply() after the switch
 */
void b67_radar_switch(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;

	if (!r || !r->prog)
		return;
	b67_phy_write(wl, B67_PHY_RADAR_GATE, 0);
	b67_phy_write(wl, B67_PHY_RADAR_ENABLE, 0);
	r->prog = 0;
}

/*
 * At the down, once the core is no longer up and before its reset, without
 * the mutex: the reset takes the detector and the hold's blanking; the TX is
 * closed there, and the up's b67_radar_apply() holds it again if need be
 */
void b67_radar_down(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;

	if (!r)
		return;
	cancel_delayed_work_sync(&r->poll_work);
	mutex_lock(&wl->mutex);
	r->prog = 0;
	r->armed = false;
	r->blanked = false;
	WRITE_ONCE(r->hold, false);
	r->taken = false;
	mutex_unlock(&wl->mutex);
}

/* Whether mac80211 wants the detector (radar_enabled), with the mutex held */
bool b67_radar_wanted(const struct b67_wl *wl)
{
	return wl->radar && wl->radar->want;
}

/* Whether the TX is held for the radar (b67_radar_apply()) */
bool b67_radar_hold(const struct b67_wl *wl)
{
	return wl->radar && READ_ONCE(wl->radar->hold);
}

/* Into the rings of radar_fifo: the oldest entry goes for a new one */
static void b67_radar_ring_rec(struct b67_radar *r,
			       const struct b67_radar_rec *rec)
{
	if (r->n_recs == B67_RADAR_RECS) {
		r->recs_first = (r->recs_first + 1) % B67_RADAR_RECS;
		r->n_recs--;
		r->recs_lost++;
	}
	r->recs[(r->recs_first + r->n_recs++) % B67_RADAR_RECS] = *rec;
}

static void b67_radar_ring_poll(struct b67_radar *r,
				const struct b67_radar_poll *p)
{
	if (r->n_pl == B67_RADAR_POLLS) {
		r->pl_first = (r->pl_first + 1) % B67_RADAR_POLLS;
		r->n_pl--;
		r->polls_lost++;
	}
	r->pl[(r->pl_first + r->n_pl++) % B67_RADAR_POLLS] = *p;
}

/* The poll's line and its records, in 6 words each, as read */
static void b67_radar_keep(struct b67_radar *r,
			   const struct b67_radar_poll *p,
			   const unsigned int *n)
{
	struct b67_radar_rec rec = { .poll = p->poll };
	unsigned int f, i;

	b67_radar_ring_poll(r, p);
	for (f = 0; f < B67_RADAR_FIFOS; f++) {
		rec.fifo = f;
		for (i = 0; i < n[f]; i += B67_RADAR_REC_WORDS) {
			rec.n = min(n[f] - i, B67_RADAR_REC_WORDS);
			memset(rec.w, 0, sizeof(rec.w));
			memcpy(rec.w, &r->buf[f][i], rec.n * sizeof(rec.w[0]));
			b67_radar_ring_rec(r, &rec);
		}
	}
}

/*
 * The words to read of a FIFO's count register, and its counts: a count above
 * 504, which stock never saw, is read as 504 and counted among the bits
 */
static unsigned int b67_radar_count(struct b67_radar *r, unsigned int f,
				    u16 count)
{
	unsigned int n = FIELD_GET(B67_RADAR_COUNT_WORDS, count);
	bool full = count & B67_RADAR_COUNT_FULL;

	if ((count & B67_RADAR_COUNT_NEVER) || n > B67_RADAR_FULL_WORDS ||
	    full != (n == B67_RADAR_FULL_WORDS))
		r->bits[f]++;
	n = min(n, B67_RADAR_FULL_WORDS);
	r->records[f] += n / B67_RADAR_REC_WORDS;
	if (n % B67_RADAR_REC_WORDS)
		r->odd[f]++;
	if (full)
		r->full[f]++;
	return n;
}

/*
 * One poll, with the mutex held (5 [M]): the MAC suspended, P 0x250, 0x160
 * and 0x260, then each FIFO's count register and as many reads of its data
 * register as its bits 8:0 say, FIFO A first. Stock reads P 0x250 before the
 * suspend; here every PHY access is in one. The TSF and the clock come before
 * it, for the records' time.
 */
static void b67_radar_poll(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;
	struct b67_radar_poll p = { .poll = r->polls };
	unsigned int f, i, n[B67_RADAR_FIFOS];
	ktime_t start;
	int err;

	p.ns = ktime_get_ns();
	b67_tsf_read(wl, &p.tsf);
	start = ktime_get();
	err = b67_mac_suspend(wl);
	if (err) {
		r->suspend_errs++;
		dev_err_ratelimited(&wl->core->dev, "radar poll: MAC not suspended (%d)\n",
				    err);
		return;
	}
	p.p250 = b67_phy_read(wl, B67_PHY_RADAR_FIELDS);
	p.p160 = b67_phy_read(wl, B67_PHY_UNK_160);
	p.p260 = b67_phy_read(wl, B67_PHY_RADAR_UNK_260);
	for (f = 0; f < B67_RADAR_FIFOS; f++) {
		p.count[f] = b67_phy_read(wl, B67_PHY_RADAR_COUNT(f));
		n[f] = b67_radar_count(r, f, p.count[f]);
		for (i = 0; i < n[f]; i++)
			r->buf[f][i] = b67_phy_read(wl,
						    B67_PHY_RADAR_DATA(f));
	}
	b67_mac_resume(wl);
	p.us = min_t(s64, ktime_us_delta(ktime_get(), start), U16_MAX);
	r->polls++;
	r->us_sum += p.us;
	r->us_max = max(r->us_max, p.us);
	r->last = p;
	b67_radar_keep(r, &p, n);
}

static void b67_radar_poll_work(struct work_struct *work)
{
	struct b67_radar *r = container_of(to_delayed_work(work),
					   struct b67_radar, poll_work);
	struct b67_wl *wl = r->wl;

	mutex_lock(&wl->mutex);
	if (b67_radar_polling(wl)) {
		b67_radar_poll(wl);
		b67_radar_queue(wl);
	}
	mutex_unlock(&wl->mutex);
}

/*
 * debugfs radar_detector: the detector and its poll on (or off again) on any
 * 5 GHz chanspec, without a CAC, as stock's radar 1 (12 [M]); while on, the
 * poll also runs on after an event
 */
int b67_radar_force(struct b67_wl *wl, bool on)
{
	struct b67_radar *r = wl->radar;

	if (!r)
		return -EOPNOTSUPP;
	mutex_lock(&wl->mutex);
	r->forced = on;
	b67_radar_apply(wl);
	mutex_unlock(&wl->mutex);
	return 0;
}

/*
 * debugfs radar_simulate: a radar on all of mac80211's channel contexts, which
 * mac80211 and cfg80211 take as a detection there (the CAC's end, or hostapd's
 * channel switch and the non-occupancy period). The poll then stops, as
 * stock's.
 */
int b67_radar_simulate(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;

	if (!r)
		return -EOPNOTSUPP;
	mutex_lock(&wl->mutex);
	r->simulated++;
	if (r->prog)
		r->taken = true;
	mutex_unlock(&wl->mutex);
	dev_info(&wl->core->dev, "radar simulated on chanspec 0x%04x\n",
		 wl->chanspec);
	ieee80211_radar_detected(wl->hw, NULL);
	return 0;
}

/*
 * The AP's combination with the radar widths of the detector, that of @c
 * without ax_dfs
 */
const struct ieee80211_iface_combination *
b67_radar_comb(struct b67_wl *wl, const struct ieee80211_iface_combination *c)
{
	struct b67_radar *r = wl->radar;

	if (!r)
		return c;
	r->comb = *c;
	r->comb.radar_detect_widths = BIT(NL80211_CHAN_WIDTH_20_NOHT) |
				      BIT(NL80211_CHAN_WIDTH_20) |
				      BIT(NL80211_CHAN_WIDTH_40) |
				      BIT(NL80211_CHAN_WIDTH_80);
	return &r->comb;
}

/*
 * Whether the channel of @chanspec is listed: those of DFS, 52-144, only with
 * the detector (ax_dfs). cfg80211 sets their radar flag from the regulatory
 * domain.
 */
bool b67_radar_listed(const struct b67_wl *wl, u16 chanspec)
{
	unsigned int chan = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);

	return wl->radar || !b67_chanspec_5g(chanspec) || chan < 50 ||
	       chan > 146;
}

int b67_radar_alloc(struct b67_wl *wl)
{
	struct b67_radar *r;

	if (!b67_modparam_ax_dfs || b67_band_2g(wl))
		return 0;
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->recs = kvcalloc(B67_RADAR_RECS, sizeof(*r->recs), GFP_KERNEL);
	r->pl = kvcalloc(B67_RADAR_POLLS, sizeof(*r->pl), GFP_KERNEL);
	if (!r->recs || !r->pl) {
		kvfree(r->recs);
		kvfree(r->pl);
		kfree(r);
		return -ENOMEM;
	}
	r->wl = wl;
	r->poll_ms = B67_RADAR_POLL_MS;
	INIT_DELAYED_WORK(&r->poll_work, b67_radar_poll_work);
	wl->radar = r;
	return 0;
}

void b67_radar_free(struct b67_wl *wl)
{
	struct b67_radar *r = wl->radar;

	if (!r)
		return;
	cancel_delayed_work_sync(&r->poll_work);
	kvfree(r->recs);
	kvfree(r->pl);
	kfree(r);
	wl->radar = NULL;
}

void b67_radar_dump(struct b67_wl *wl, struct seq_file *s)
{
	struct b67_radar *r = wl->radar;
	const struct b67_radar_poll *p = &r->last;
	unsigned int f;

	mutex_lock(&wl->mutex);
	seq_printf(s, "detector %s, chanspec 0x%04x, thresholds %u: mac80211 %u, debugfs %u, event taken %u, TX held %u, address blanked %u, poll %s every %u ms\n",
		   r->prog ? "on" : "off", r->prog, r->armed, r->want,
		   r->forced, r->taken, r->hold, r->blanked,
		   b67_radar_polling(wl) ? "on" : "off", r->poll_ms);
	seq_printf(s, "polls %u, MAC suspended %llu us on average, %u at most, %u not suspended; programmed %u, holds %u, simulated %u\n",
		   r->polls, r->polls ? div_u64(r->us_sum, r->polls) : 0,
		   r->us_max, r->suspend_errs, r->progs, r->holds,
		   r->simulated);
	for (f = 0; f < B67_RADAR_FIFOS; f++)
		seq_printf(s, "FIFO %c (P 0x%03x): %u records, full %u, not of whole records %u, other bits %u\n",
			   'A' + f, B67_PHY_RADAR_DATA(f), r->records[f],
			   r->full[f], r->odd[f], r->bits[f]);
	seq_printf(s, "kept for radar_fifo: %u polls of %u (%u lost), %u records of %u (%u lost)\n",
		   r->n_pl, B67_RADAR_POLLS, r->polls_lost, r->n_recs,
		   B67_RADAR_RECS, r->recs_lost);
	seq_printf(s, "last poll %u: P 0x251 %04x, 0x252 %04x, 0x250 %04x, 0x160 %04x, 0x260 %04x, %u us\n",
		   p->poll, p->count[0], p->count[1], p->p250, p->p160,
		   p->p260, p->us);
	mutex_unlock(&wl->mutex);
}

/* The longest lines of b67_radar_text() */
#define B67_RADAR_POLL_LINE		96
#define B67_RADAR_REC_LINE		48

static size_t b67_radar_rec_line(char *buf, size_t size,
				 const struct b67_radar_rec *rec)
{
	size_t at;
	unsigned int i;

	at = scnprintf(buf, size, "R %u %c", rec->poll, 'A' + rec->fifo);
	for (i = 0; i < rec->n; i++)
		at += scnprintf(buf + at, size - at, " %04x", rec->w[i]);
	at += scnprintf(buf + at, size - at, "\n");
	return at;
}

/* Of a ring: its @n entries of @size from @first on, in order, into @to */
static void b67_radar_ring_copy(void *to, const void *ring, unsigned int max,
				unsigned int first, unsigned int n, size_t size)
{
	unsigned int head = min(n, max - first);
	const u8 *from = ring;
	u8 *dst = to;

	memcpy(dst, from + first * size, head * size);
	memcpy(dst + head * size, from, (n - head) * size);
}

/*
 * debugfs radar_fifo: what the rings keep since the last read, which this
 * read takes: for each poll a line "P <poll> <ns> <tsf> <P 0x251> <P 0x252>
 * <P 0x250> <P 0x160> <P 0x260> <us suspended>", then its records "R <poll>
 * <A|B> <words>", in hex. Records of a poll whose line went first come before
 * the next line.
 */
char *b67_radar_text(struct b67_wl *wl, size_t *len)
{
	struct b67_radar *r = wl->radar;
	struct b67_radar_rec *recs;
	struct b67_radar_poll *pl;
	unsigned int n_recs, n_pl, i, j = 0;
	size_t size, at = 0;
	char *text = NULL;

	recs = kvcalloc(B67_RADAR_RECS, sizeof(*recs), GFP_KERNEL);
	pl = kvcalloc(B67_RADAR_POLLS, sizeof(*pl), GFP_KERNEL);
	if (!recs || !pl)
		goto out;
	mutex_lock(&wl->mutex);
	n_recs = r->n_recs;
	n_pl = r->n_pl;
	b67_radar_ring_copy(recs, r->recs, B67_RADAR_RECS, r->recs_first,
			    n_recs, sizeof(*recs));
	b67_radar_ring_copy(pl, r->pl, B67_RADAR_POLLS, r->pl_first, n_pl,
			    sizeof(*pl));
	r->recs_first = 0;
	r->n_recs = 0;
	r->pl_first = 0;
	r->n_pl = 0;
	mutex_unlock(&wl->mutex);

	size = n_pl * B67_RADAR_POLL_LINE + n_recs * B67_RADAR_REC_LINE + 1;
	text = kvmalloc(size, GFP_KERNEL);
	if (!text)
		goto out;
	for (i = 0; i < n_pl; i++) {
		for (; j < n_recs && recs[j].poll < pl[i].poll; j++)
			at += b67_radar_rec_line(text + at, size - at,
						 &recs[j]);
		at += scnprintf(text + at, size - at,
				"P %u %llu %llu %04x %04x %04x %04x %04x %u\n",
				pl[i].poll, pl[i].ns, pl[i].tsf,
				pl[i].count[0], pl[i].count[1], pl[i].p250,
				pl[i].p160, pl[i].p260, pl[i].us);
		for (; j < n_recs && recs[j].poll == pl[i].poll; j++)
			at += b67_radar_rec_line(text + at, size - at,
						 &recs[j]);
	}
	for (; j < n_recs; j++)
		at += b67_radar_rec_line(text + at, size - at, &recs[j]);
	*len = at;
out:
	kvfree(recs);
	kvfree(pl);
	return text;
}

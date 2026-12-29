// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The BCM4366c0's radar poll, with B43_NEXT_B67_DFS: for tests only, not a
 * certified radar detector.
 *
 * The PHY's init arms the detector on a DFS chanspec with known thresholds
 * (phy_ac.c, b67_phy_ac_radar_5g()). While an AP is on such a chanspec, its
 * two FIFOs are read every B43_RADAR_POLL_MS, as the firmware 10.10 reads
 * them in the askey-rtv1907 traces (efw-sweep 09-11 and 16, efw-sweep-dfs20
 * 00-02), and earlier when one is half full. Their records go to b43-next's
 * matcher (radar_ac.c), and b67 reports a radar to mac80211 while it asks for
 * detection. The firmware's
 * poll comes every 149.6-149.9 ms there: 870 polls in 263 of its reads of
 * the TSF, which it makes each second (efw-sweep 10).
 *
 * The meaning of a record (b67_ac_radar_pulse()) was measured between the two
 * radios of one AP-344, not with a real radar signal: what it misses is in
 * docs/b67-4366c0-todo.md. debugfs radar_simulate reports a radar, for the
 * tests of the CAC and of the channel switch after a detection.
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "../b43-next/radar_ac.h"
#include "ac.h"
#include "ac_radar.h"
#include "b67.h"
#include "lmac.h"
#include "main.h"
#include "phy_ac.h"

/*
 * The detector's registers. At 160 MHz the second one has the radar channels,
 * see b67_phy_ac_radar_160(). The first one has 36 to 48 there and is not read.
 */
#define B67_AC_RADAR_FIRST		0x0250
#define B67_AC_RADAR_SECOND		0x1160
#define B67_AC_RADAR_FIFOS		2	/* The second one has one */
#define B67_AC_RADAR_COUNT(r, f)	((r)->base + 1 + (f))
#define B67_AC_RADAR_DATA(r, f)		((r)->base + 3 + (f))
/* Of a count: the words to read, and the flag at 504 words (full) */
#define  B67_AC_RADAR_COUNT_WORDS	0x01ff
#define  B67_AC_RADAR_COUNT_FULL	0x0400
/* Every count of the traces is of whole records, 504 words at most */
#define B67_AC_RADAR_REC_WORDS		6
#define B67_AC_RADAR_FULL_WORDS		504
/*
 * A full FIFO records nothing more. Beside a busy network on the channel it
 * took 15 ms at the least to fill, half of the times under 106 ms. So this
 * often the counts are looked at, and a FIFO that is half full is read.
 */
#define B67_AC_RADAR_CHECK_MS		10

struct b67_ac_radar {
	struct b67_wl *wl;
	struct wiphy_delayed_work poll;
	unsigned long match_at;	/* The next call of the matcher, in jiffies */
	bool on;
	u16 chanspec;		/* The matcher's, 0: b67_ac_radar_drop() */
	u16 base;		/* The detector's registers and FIFOs */
	unsigned int fifos;
	enum b43_radar_region region;	/* Of b67_ac_radar_region() */
	struct b43_radar match;
	/* The poll's words */
	u16 buf[B67_AC_RADAR_FIFOS][B67_AC_RADAR_FULL_WORDS];
	unsigned int n[B67_AC_RADAR_FIFOS];
	/* For debugfs radar_fifo: the counts, the last poll with records */
	u32 polls;
	u32 records[B67_AC_RADAR_FIFOS];
	u32 full[B67_AC_RADAR_FIFOS];
	u32 odd[B67_AC_RADAR_FIFOS];	/* Counts not of whole records */
	u32 missed[B67_AC_RADAR_FIFOS];	/* The matcher's buffer was full */
	u32 suspend_errs;
	u32 detected;
	u16 fields;
	u16 last_count[B67_AC_RADAR_FIFOS];
	/* The words of the last poll that had records */
	u16 last[B67_AC_RADAR_FIFOS][B67_AC_RADAR_FULL_WORDS];
	unsigned int n_last[B67_AC_RADAR_FIFOS];
};

static const struct ieee80211_iface_limit b67_ac_radar_limits[] = {
	{
		.max = 1,
		.types = BIT(NL80211_IFTYPE_AP) | BIT(NL80211_IFTYPE_STATION),
	},
};

/*
 * One AP or station, as b67_ac_op_add_interface() takes. Only here 160 MHz:
 * not tried with two access points.
 */
static const struct ieee80211_iface_combination b67_ac_radar_comb = {
	.limits = b67_ac_radar_limits,
	.n_limits = ARRAY_SIZE(b67_ac_radar_limits),
	.max_interfaces = 1,
	.num_different_channels = 1,
	.radar_detect_widths = B67_AC_RADAR_WIDTHS |
			       (IS_ENABLED(CONFIG_B43_NEXT_B67_160) ?
				BIT(NL80211_CHAN_WIDTH_160) : 0),
};

/* The combination with the radar widths, before the wiphy's registration */
void b67_ac_radar_wiphy(struct wiphy *wiphy)
{
	wiphy->iface_combinations = &b67_ac_radar_comb;
	wiphy->n_iface_combinations = 1;
}

/*
 * A record as a pulse of radar_ac.c. Its time is in words 0, 1 and 3 as in
 * the BCM4360's entries (radar_ac.h), in 50 ns units at all widths,
 * 30 bits at 80 MHz, 31 at 40 MHz. Shifted to 12.5 ns, the time keeps its
 * differences modulo 2^32, as radar_ac.c takes them.
 *
 * Its width is word 2 bits 7:0 and, below them, word 1 bits 15:12, in 50 ns
 * units at all widths (the BCM4360's unit follows the channel's width).
 * Word 4 bits 8:0, signed, are its offset from the channel's centre in 0.5 MHz
 * units. Word 3 bit 5 is set on a tone from 1 us up, and clear on noise. All
 * were measured with pulses that one radio of an AP-344 sent to the other on
 * channel 36.
 */
static void b67_ac_radar_pulse(const u16 *w, struct b43_radar_pulse *p)
{
	u32 t = (u32)w[0] << 16 | (u32)(w[1] & 0x0fff) << 4 | (w[3] & 0x000f);

	p->ts = t << 2;
	p->width = ((w[2] & 0x00ff) << 4 | w[1] >> 12) / 4;
	p->offset = sign_extend32(w[4], 8);
	p->coherent = w[3] & 0x0020;
}

/* The words of a FIFO's count, and its counts */
static unsigned int b67_ac_radar_words(struct b67_ac_radar *r, unsigned int f,
				       u16 count)
{
	unsigned int n = min_t(unsigned int,
			       count & B67_AC_RADAR_COUNT_WORDS,
			       B67_AC_RADAR_FULL_WORDS);

	if (count & B67_AC_RADAR_COUNT_FULL)
		r->full[f]++;
	if (n % B67_AC_RADAR_REC_WORDS)
		r->odd[f]++;
	r->records[f] += n / B67_AC_RADAR_REC_WORDS;
	return n;
}

/*
 * Whether a FIFO is half full. Without a MAC suspend, which costs airtime,
 * and without the firmware's writes before a read: the counts are the same.
 */
static bool b67_ac_radar_filling(struct b67_ac_radar *r)
{
	unsigned int f, n;

	for (f = 0; f < r->fifos; f++) {
		n = b67_phy_read(r->wl, B67_AC_RADAR_COUNT(r, f)) &
		    B67_AC_RADAR_COUNT_WORDS;
		/* More than a FIFO holds: the chip does not answer */
		if (n >= B67_AC_RADAR_FULL_WORDS / 2 &&
		    n <= B67_AC_RADAR_FULL_WORDS)
			return true;
	}
	return false;
}

/*
 * One read, in the firmware's order (efw-sweep 10, seq 0x20af65 on): 0x8000
 * to each RF core's 0x07d0 (what it does is not known), 0x0250, then with
 * the MAC suspended both counts, and as many reads of each FIFO's data port
 * as bits 8:0 of its count say, FIFO 0 first
 */
static void b67_ac_radar_read(struct b67_ac_radar *r)
{
	struct b67_wl *wl = r->wl;
	unsigned int co, f, i;
	u16 count[B67_AC_RADAR_FIFOS] = {};

	r->n[0] = 0;
	r->n[1] = 0;
	for_each_core(co)
		b67_phy_write(wl, 0x07d0 + co, 0x8000);
	r->fields = b67_phy_read(wl, r->base);
	if (b67_lmac_suspend(wl)) {
		r->suspend_errs++;
		return;
	}
	for (f = 0; f < r->fifos; f++) {
		count[f] = b67_phy_read(wl, B67_AC_RADAR_COUNT(r, f));
		/* The chip does not answer: no record */
		if (count[f] == U16_MAX)
			count[f] = 0;
	}
	for (f = 0; f < r->fifos; f++) {
		r->n[f] = b67_ac_radar_words(r, f, count[f]);
		for (i = 0; i < r->n[f]; i++)
			r->buf[f][i] = b67_phy_read(wl,
						    B67_AC_RADAR_DATA(r, f));
	}
	b67_lmac_resume(wl);
	r->polls++;
	r->last_count[0] = count[0];
	r->last_count[1] = count[1];
	if (!r->n[0] && !r->n[1])
		return;
	for (f = 0; f < B67_AC_RADAR_FIFOS; f++) {
		memcpy(r->last[f], r->buf[f], r->n[f] * sizeof(r->buf[f][0]));
		r->n_last[f] = r->n[f];
	}
}

/* The records of a read to the matcher's buffer */
static void b67_ac_radar_add(struct b67_ac_radar *r)
{
	struct b43_radar_pulse p;
	unsigned int f, i;

	for (f = 0; f < B67_AC_RADAR_FIFOS; f++)
		for (i = 0; i + B67_AC_RADAR_REC_WORDS <= r->n[f];
		     i += B67_AC_RADAR_REC_WORDS) {
			b67_ac_radar_pulse(&r->buf[f][i], &p);
			if (!b43_radar_pulse_add(&r->match, f, &p))
				r->missed[f]++;
		}
}

/* Whether the matcher's buffer may not take all of one more read */
static bool b67_ac_radar_crowded(const struct b67_ac_radar *r)
{
	const unsigned int left = B43_RADAR_FIFO_PULSES -
				  B67_AC_RADAR_FULL_WORDS / B67_AC_RADAR_REC_WORDS;

	return r->match.nfifo[0] > left || r->match.nfifo[1] > left;
}

/* Whether the matcher finds a radar in what was added since its last call */
static bool b67_ac_radar_match(struct b67_ac_radar *r)
{
	const struct b43_radar_type *t;

	t = b43_radar_match(&r->match);
	/* Not at info level: a slow console holds up the report to mac80211 */
	if (t)
		dev_dbg(&r->wl->core->dev, "radar: %s pulses\n",
			b43_radar_type_name(t));
	return t;
}

/*
 * Under the wiphy's lock. The matcher is called every B43_RADAR_POLL_MS, not
 * after each read: a call without a pulse empties its history. It is called
 * earlier when its buffer gets full, and the next B43_RADAR_POLL_MS count from
 * there. FCC 5 counts its 12 s in calls: an early one does not count. A radar is
 * reported only while mac80211 asks for detection: with the emulated channel
 * contexts, radar_enabled changes without a config call (as b43's
 * b43_phy_ac_radar_work() says), so it is read here.
 */
static void b67_ac_radar_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_radar *r = container_of(work, struct b67_ac_radar,
					      poll.work);
	struct b67_wl *wl = r->wl;
	bool due = time_after_eq(jiffies, r->match_at);

	if (!r->on)
		return;
	if (r->chanspec != wl->ac.chanspec) {
		r->chanspec = wl->ac.chanspec;
		if (b67_phy_ac_160(r->chanspec)) {
			r->base = B67_AC_RADAR_SECOND;
			r->fifos = 1;
		} else {
			r->base = B67_AC_RADAR_FIRST;
			r->fifos = B67_AC_RADAR_FIFOS;
		}
		/* These records are dropped */
		b67_ac_radar_read(r);
		b43_radar_reset(&r->match);
	}
	r->match.region = READ_ONCE(r->region);
	if (due || b67_ac_radar_filling(r)) {
		b67_ac_radar_read(r);
		b67_ac_radar_add(r);
	}
	if (due || b67_ac_radar_crowded(r)) {
		r->match_at = jiffies + msecs_to_jiffies(B43_RADAR_POLL_MS);
		if (!due)
			r->match.poll--;
		if (b67_ac_radar_match(r) && wl->hw->conf.radar_enabled) {
			r->detected++;
			b67_ac_radar_found(wl);
		}
	}
	wiphy_delayed_work_queue(wiphy, &r->poll,
				 msecs_to_jiffies(B67_AC_RADAR_CHECK_MS));
}

/*
 * An init or a calibration fills both FIFOs with records of its own: the next
 * look, 10 ms later at most, drops them. Under the wiphy's lock.
 */
void b67_ac_radar_drop(struct b67_ac_radar *r)
{
	if (r)
		r->chanspec = 0;
}

/*
 * The poll on or off, under the wiphy's lock: on while an AP is on a DFS
 * chanspec where the init armed the detector (ac.c)
 */
void b67_ac_radar_poll_on(struct b67_ac_radar *r, bool on)
{
	if (!r || r->on == on)
		return;
	r->on = on;
	b67_ac_radar_drop(r);
	r->match_at = jiffies + msecs_to_jiffies(B43_RADAR_POLL_MS);
	if (on)
		wiphy_delayed_work_queue(r->wl->hw->wiphy, &r->poll,
					 msecs_to_jiffies(B67_AC_RADAR_CHECK_MS));
	else
		wiphy_delayed_work_cancel(r->wl->hw->wiphy, &r->poll);
}

/* The radar types of the DFS region, as b43's b43_reg_notifier() */
void b67_ac_radar_region(struct b67_ac_radar *r,
			 enum nl80211_dfs_regions region)
{
	enum b43_radar_region types;

	switch (region) {
	case NL80211_DFS_FCC:
		types = B43_RADAR_FCC;
		break;
	case NL80211_DFS_ETSI:
		types = B43_RADAR_ETSI;
		break;
	default:
		types = B43_RADAR_ALL;
		break;
	}
	WRITE_ONCE(r->region, types);
}

/* The longest text of debugfs radar_fifo: both FIFOs full */
#define B67_AC_RADAR_TEXT		8192

static ssize_t b67_ac_radar_text(struct wiphy *wiphy, struct file *file,
				 char *buf, size_t size, void *data)
{
	struct b67_ac_radar *r = data;
	unsigned int f, i;
	size_t at;

	at = scnprintf(buf, size, "poll %s, chanspec 0x%04x, polls %u, MAC not suspended %u, detected %u, matching cut short %u\n",
		       r->on ? "on" : "off", r->chanspec, r->polls,
		       r->suspend_errs, r->detected, r->match.cut);
	at += scnprintf(buf + at, size - at,
			"last poll: P 0x%x %04x, 0x%x %04x, 0x%x %04x\n",
			r->base, r->fields,
			B67_AC_RADAR_COUNT(r, 0), r->last_count[0],
			B67_AC_RADAR_COUNT(r, 1), r->last_count[1]);
	for (f = 0; f < B67_AC_RADAR_FIFOS; f++) {
		at += scnprintf(buf + at, size - at,
				"FIFO %u: %u records, full %u, not of whole records %u, not matched %u\n",
				f, r->records[f], r->full[f], r->odd[f],
				r->missed[f]);
		for (i = 0; i < r->n_last[f]; i++)
			at += scnprintf(buf + at, size - at, "%04x%c",
					r->last[f][i],
					(i + 1) % B67_AC_RADAR_REC_WORDS &&
					i + 1 < r->n_last[f] ? ' ' : '\n');
	}
	return at;
}

/* Under the wiphy's lock, which the wiphy's unregistration holds */
static ssize_t b67_ac_radar_read_file(struct file *file, char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct b67_ac_radar *r = file->private_data;
	char *buf = kmalloc(B67_AC_RADAR_TEXT, GFP_KERNEL);
	ssize_t ret;

	if (!buf)
		return -ENOMEM;
	ret = wiphy_locked_debugfs_read(r->wl->hw->wiphy, file, buf,
					B67_AC_RADAR_TEXT, ubuf, count, ppos,
					b67_ac_radar_text, r);
	kfree(buf);
	return ret;
}

static const struct file_operations b67_ac_radar_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = b67_ac_radar_read_file,
	.llseek = default_llseek,
};

/* 1: a radar, as if the matcher had found one, as radar_simulate_write() */
static ssize_t b67_ac_radar_simulate(struct file *file,
				     const char __user *ubuf, size_t count,
				     loff_t *ppos)
{
	struct b67_ac_radar *r = file->private_data;
	bool on;
	int err;

	err = kstrtobool_from_user(ubuf, count, &on);
	if (err)
		return err;
	if (!on)
		return count;
	dev_info(&r->wl->core->dev, "radar simulated on chanspec 0x%04x\n",
		 r->wl->ac.chanspec);
	b67_ac_radar_found(r->wl);
	return count;
}

static const struct file_operations b67_ac_radar_simulate_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = b67_ac_radar_simulate,
	.llseek = noop_llseek,
};

/*
 * In the wiphy's debugfs directory, once it is registered, with the names of
 * debugfs.c: radar_fifo (the counts and the last poll's records, 6 words a
 * line, for the decoding) and radar_simulate (1 reports a radar)
 */
void b67_ac_radar_debugfs(struct b67_ac_radar *r)
{
	struct dentry *dir = r->wl->hw->wiphy->debugfsdir;

	debugfs_create_file("radar_fifo", 0400, dir, r, &b67_ac_radar_fops);
	debugfs_create_file("radar_simulate", 0200, dir, r,
			    &b67_ac_radar_simulate_fops);
}

struct b67_ac_radar *b67_ac_radar_alloc(struct b67_wl *wl)
{
	struct b67_ac_radar *r = kvzalloc(sizeof(*r), GFP_KERNEL);

	if (!r)
		return NULL;
	r->wl = wl;
	r->base = B67_AC_RADAR_FIRST;
	wiphy_delayed_work_init(&r->poll, b67_ac_radar_work);
	b43_radar_reset(&r->match);
	/* A 0.5 us pulse reads 0.4 us or more; pulses go missing under load */
	r->match.min_width = 2;
	r->match.need_pct = 60;
	r->match.skip_frames = true;
	r->match.skip_toned = true;
	r->match.any_pair = true;
	/* 12 ms on the AP-344 at a client's join; less lost test bursts */
	r->match.max_trains = 8000;
	return r;
}

/* After the wiphy's unregistration: the poll stopped with the last down */
void b67_ac_radar_free(struct b67_ac_radar *r)
{
	kvfree(r);
}

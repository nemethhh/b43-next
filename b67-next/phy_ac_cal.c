// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The AC-PHY of the BCM4366c0: its calibration
 *
 * The firmware's, op for op, as phy_ac.c (test/b67_phy_ac): the idle TSSI
 * of each RF core that an init measures, after the chanspec, and the
 * calibration that follows an up and the way back of a scan. Its steps are
 * those of the AX-PHY's (phy_ax_cal.c) and of b43's AC-PHY rev 1, with
 * four RF cores. "Inference" marks a rule that the captures fit, but whose
 * every input they do not show: the 80 MHz FIRs.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/math.h>
#include <linux/minmax.h>

#include "b67.h"
#include "lmac.h"
#include "main.h"
#include "phy_ac.h"
#include "qmath.h"
#include "radio_20693.h"
#include "tables_phy_ac.h"

/* The sample player: it plays table 0x0e */
#define B67_PHY_AC_SAMP_CTL		0x460
#define  B67_PHY_AC_SAMP_CTL_START	0x0001
#define  B67_PHY_AC_SAMP_CTL_STOP	0x0002
#define  B67_PHY_AC_SAMP_CTL_0200	0x0200
#define B67_PHY_AC_SAMP_LOOPS		0x461
#define B67_PHY_AC_SAMP_WAIT		0x462
#define B67_PHY_AC_SAMP_LAST		0x463	/* Cells, less one */
#define B67_PHY_AC_SAMP_STATUS		0x464
#define  B67_PHY_AC_SAMP_PLAYING	0x0001
#define B67_PHY_AC_TXCAL_CTL		0x382
#define  B67_PHY_AC_TXCAL_CTL_TONE	0x8000

/* An estimator of the received signal, runs over a count of samples */
#define B67_PHY_AC_IQEST_CMD		0x270
#define  B67_PHY_AC_IQEST_CMD_START	0x0001	/* Until it has ended */
#define B67_PHY_AC_IQEST_WAIT		0x271
#define  B67_PHY_AC_IQEST_WAIT_VAL	0x0020
#define B67_PHY_AC_IQEST_SAMPS		0x272
/* Of core 0, the high halfword first: I and Q powers, their product */
#define B67_PHY_AC_IQEST_II		0x6c2
#define B67_PHY_AC_IQEST_QQ		0x6c4
#define B67_PHY_AC_IQEST_IQ		0x6c0

/*
 * The auxiliary ADC: the TSSI of RF core 0 to 2 in B67_PHY_AC_AUX_TSSI, 13
 * bits, that of core 3 through its receiver's Q
 */
#define B67_PHY_AC_AUX_START		0x393
#define  B67_PHY_AC_AUX_START_GO	0x8000
#define B67_PHY_AC_AUX_SEL		0x394
#define  B67_PHY_AC_AUX_SEL_TSSI	0x0110	/* and the core */
#define B67_PHY_AC_AUX_0013		0x013
#define B67_PHY_AC_AUX_TSSI		0x012
#define B67_PHY_AC_RX_TSSI		0x1aa
#define  B67_PHY_AC_RX_TSSI_ON		0x2000

#define B67_PHY_AC_TAB_TXCAL		0x32
/* Each core's baseband multiplier, and its copy */
#define  B67_PHY_AC_TXCAL_BBMULT	0x063
#define  B67_PHY_AC_TXCAL_COPY		0x010
#define  B67_PHY_AC_TXCAL_CORE		0x004

#define B67_PHY_AC_IDLE_TSSI_MASK	0x03ff
#define B67_PHY_AC_IDLE_TSSI_SAMPLES	8
/* The core whose TSSI the estimator measures */
#define B67_PHY_AC_RX_TSSI_CORE		3
#define B67_PHY_AC_RX_TSSI_SAMPS	8

#define B67_PHY_AC_MMIO_UNK_B2E		0xb2e

/* The RF sequences of a TX calibration, in place of b67_actab_07_000/070 */
static const u16 b67_phy_ac_cal_rfseq_cmd[16] = {
	0x0084, 0x0001, 0x0002, 0x0008, 0x0005, 0x0000, 0x0085, 0x0006,
	0x0003, 0x000f, 0x0004, 0x0000, 0x0035, 0x000f, 0x0036, 0x001f,
};

static const u16 b67_phy_ac_cal_rfseq_dly[16] = {
	0x0008, 0x0006, 0x0006, 0x0004, 0x0004, 0x0002, 0x0012, 0x0010,
	0x0026, 0x0017, 0x0005, 0x0001, 0x0004, 0x00fa, 0x0002, 0x0001,
};

/* An estimate of one RF core: the sums of I^2, of Q^2 and of I times Q */
struct b67_phy_ac_cal_iq {
	u32 ii;
	u32 qq;
	s32 iq;
};

/* Who plays a tone, which they start and stop differently */
enum b67_phy_ac_tone_kind {
	B67_PHY_AC_TONE_IDLE_TSSI,	/* With the baseband multipliers at 0 */
	B67_PHY_AC_TONE_TXCAL,		/* The TX calibration's engine */
	B67_PHY_AC_TONE_RX,
};

/* What a tone playing changed */
struct b67_phy_ac_tone {
	enum b67_phy_ac_tone_kind kind;
	u16 bbmult[B67_PHY_AC_CORES];
};

static u16 b67_phy_ac_bbmult_offset(unsigned int core)
{
	return B67_PHY_AC_TXCAL_BBMULT + core * B67_PHY_AC_TXCAL_CORE;
}

static u16 b67_phy_ac_bbmult_get(struct b67_wl *wl, unsigned int core)
{
	u16 val;

	b67_phy_ac_tbl_lock(wl);
	b67_actab_read_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL,
				   b67_phy_ac_bbmult_offset(core), 16, 1, &val);
	b67_phy_ac_tbl_unlock(wl);
	return val;
}

/* In the table gate's hold or not */
static void b67_phy_ac_bbmult_set(struct b67_wl *wl, unsigned int core,
				  u16 val)
{
	u16 offset = b67_phy_ac_bbmult_offset(core);
	u16 gate;

	gate = b67_phy_ac_tbl_lock(wl);
	b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL, offset, 16, val);
	b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL,
			offset + B67_PHY_AC_TXCAL_COPY, 16, val);
	b67_phy_ac_tbl_restore(wl, gate);
}

/*
 * Play @n cells of table 0x0e until b67_phy_ac_tone_stop(): by the TX
 * calibration's engine, or by the sample player
 */
static void b67_phy_ac_tone_play(struct b67_wl *wl, unsigned int n,
				 bool txcal)
{
	u16 mode;

	b67_phy_set(wl, B67_PHY_AC_SAMP_CTL, B67_PHY_AC_SAMP_CTL_0200);
	b67_phy_rewrite(wl, 0x0471);
	b67_phy_write(wl, B67_PHY_AC_SAMP_LAST, n - 1);
	b67_phy_write(wl, B67_PHY_AC_SAMP_LOOPS, 0xffff);
	b67_phy_write(wl, B67_PHY_AC_SAMP_WAIT, 0x003c);
	mode = b67_phy_read(wl, B67_PHY_AC_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_MODE, B67_PHY_AC_RFSEQ_MODE_CORES);
	b67_phy_rewrite(wl, B67_PHY_AC_SAMP_CTL);
	b67_phy_rewrite(wl, B67_PHY_AC_SAMP_CTL);
	b67_phy_clear(wl, B67_PHY_AC_TXCAL_CTL, B67_PHY_AC_TXCAL_CTL_TONE);
	b67_phy_ac_tbl_lock(wl);
	if (txcal)
		b67_phy_set(wl, B67_PHY_AC_TXCAL_CTL, B67_PHY_AC_TXCAL_CTL_TONE);
	else
		b67_phy_set(wl, B67_PHY_AC_SAMP_CTL, B67_PHY_AC_SAMP_CTL_START);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_poll(wl, B67_PHY_AC_RFSEQ_STATUS, 0xffff, 0);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_MODE, mode);
}

static void b67_phy_ac_tone_start(struct b67_wl *wl,
				  struct b67_phy_ac_tone *tone, unsigned int n,
				  enum b67_phy_ac_tone_kind kind)
{
	bool txcal = kind == B67_PHY_AC_TONE_TXCAL;
	unsigned int core;

	tone->kind = kind;
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		tone->bbmult[core] = b67_phy_ac_bbmult_get(wl, core);
	if (kind == B67_PHY_AC_TONE_IDLE_TSSI)
		for (core = 0; core < B67_PHY_AC_CORES; core++)
			b67_phy_ac_bbmult_set(wl, core, 0);
	if (!txcal)
		b67_phy_ac_reset_cca(wl);
	b67_phy_ac_tone_play(wl, n, txcal);
}

static void b67_phy_ac_tone_stop(struct b67_wl *wl,
				 const struct b67_phy_ac_tone *tone)
{
	unsigned int core;

	b67_read16(wl, B67_PHY_AC_MMIO_UNK_B2E);
	if (b67_phy_read(wl, B67_PHY_AC_SAMP_STATUS) &
	    B67_PHY_AC_SAMP_PLAYING) {
		b67_phy_ac_tbl_lock(wl);
		b67_phy_set(wl, B67_PHY_AC_SAMP_CTL, B67_PHY_AC_SAMP_CTL_STOP);
		b67_phy_ac_tbl_unlock(wl);
	} else if (tone->kind == B67_PHY_AC_TONE_TXCAL) {
		b67_phy_clear(wl, B67_PHY_AC_TXCAL_CTL,
			      B67_PHY_AC_TXCAL_CTL_TONE);
	}
	b67_phy_rewrite(wl, B67_PHY_AC_SAMP_CTL);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_bbmult_set(wl, core, tone->bbmult[core]);
	b67_phy_ac_reset_cca(wl);
}

/* As b67_phy_ax_cal_gain_pulse(): bits of each core's RF controls, and back */
static void b67_phy_ac_gain_pulse(struct b67_wl *wl)
{
	static const u16 regs[] = { 0x0739, 0x073a, 0x0725 };
	static const u16 bits[ARRAY_SIZE(regs)] = { 0x0081, 0x0088, 0x0204 };
	u16 old[B67_PHY_AC_CORES][ARRAY_SIZE(regs)];
	unsigned int core, i;

	for (core = 0; core < B67_PHY_AC_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			u16 reg = regs[i] + core * B67_PHY_AC_CORE_STRIDE;

			old[core][i] = b67_phy_read(wl, reg);
			b67_phy_write(wl, reg, old[core][i] | bits[i]);
		}
	while (core--)
		for (i = ARRAY_SIZE(regs); i--; )
			b67_phy_write(wl, regs[i] + core * B67_PHY_AC_CORE_STRIDE,
				      old[core][i]);
}

static const u16 b67_phy_ac_rx_hold_regs[] = { 0x0720, 0x0728, 0x0721, 0x0729 };

/* Keep RF core @core out of a run of the estimator for another */
static void b67_phy_ac_rx_hold(struct b67_wl *wl, unsigned int core,
			       u16 *saved)
{
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_rx_hold_regs); i++)
		saved[i] = b67_phy_read(wl, b67_phy_ac_rx_hold_regs[i] + co);
	b67_phy_set(wl, 0x0720 + co, 0x0001);
	b67_phy_rewrite(wl, 0x0728 + co);
	b67_phy_set(wl, 0x0721 + co, 0x0004);
	b67_phy_clear(wl, 0x0729 + co, 0x0002);
}

static void b67_phy_ac_rx_release(struct b67_wl *wl, unsigned int core,
				  const u16 *saved)
{
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	unsigned int i;

	for (i = ARRAY_SIZE(b67_phy_ac_rx_hold_regs); i--; )
		b67_phy_write(wl, b67_phy_ac_rx_hold_regs[i] + co, saved[i]);
}

static void b67_phy_ac_iqest_read(struct b67_wl *wl, unsigned int core,
				  struct b67_phy_ac_cal_iq *est)
{
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	u32 hi;

	hi = b67_phy_read(wl, B67_PHY_AC_IQEST_II + 1 + co);
	est->ii = hi << 16 | b67_phy_read(wl, B67_PHY_AC_IQEST_II + co);
	hi = b67_phy_read(wl, B67_PHY_AC_IQEST_QQ + 1 + co);
	est->qq = hi << 16 | b67_phy_read(wl, B67_PHY_AC_IQEST_QQ + co);
	hi = b67_phy_read(wl, B67_PHY_AC_IQEST_IQ + 1 + co);
	est->iq = (s32)(hi << 16 | b67_phy_read(wl, B67_PHY_AC_IQEST_IQ + co));
}

/*
 * A run of the estimator over @samps samples for each RF core in turn, the
 * others kept out of it
 */
static int b67_phy_ac_iqest(struct b67_wl *wl, u16 samps,
			    struct b67_phy_ac_cal_iq *est)
{
	u16 saved[B67_PHY_AC_CORES][ARRAY_SIZE(b67_phy_ac_rx_hold_regs)];
	unsigned int core, other;
	int err;

	b67_phy_write(wl, B67_PHY_AC_IQEST_SAMPS, samps);
	b67_phy_rmw(wl, B67_PHY_AC_IQEST_WAIT, 0x00ff,
		    B67_PHY_AC_IQEST_WAIT_VAL);
	b67_phy_rewrite(wl, B67_PHY_AC_IQEST_CMD);
	/* 2.4 GHz runs it once for all cores, none kept out (trace A) */
	if (wl->ac.band_2g) {
		b67_phy_ac_tbl_lock(wl);
		b67_phy_set(wl, B67_PHY_AC_IQEST_CMD,
			    B67_PHY_AC_IQEST_CMD_START);
		b67_phy_ac_tbl_unlock(wl);
		err = b67_phy_ac_poll(wl, B67_PHY_AC_IQEST_CMD,
				      B67_PHY_AC_IQEST_CMD_START, 0);
		if (err)
			return err;
		b67_phy_read(wl, B67_PHY_AC_IQEST_CMD);
		for (core = 0; core < B67_PHY_AC_CORES; core++)
			b67_phy_ac_iqest_read(wl, core, &est[core]);
		return 0;
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		for (other = 0; other < B67_PHY_AC_CORES; other++)
			if (other != core)
				b67_phy_ac_rx_hold(wl, other, saved[other]);
		b67_phy_ac_tbl_lock(wl);
		b67_phy_set(wl, B67_PHY_AC_IQEST_CMD,
			    B67_PHY_AC_IQEST_CMD_START);
		b67_phy_ac_tbl_unlock(wl);
		err = b67_phy_ac_poll(wl, B67_PHY_AC_IQEST_CMD,
				      B67_PHY_AC_IQEST_CMD_START, 0);
		for (other = B67_PHY_AC_CORES; other--; )
			if (other != core)
				b67_phy_ac_rx_release(wl, other, saved[other]);
		if (err)
			return err;
		b67_phy_read(wl, B67_PHY_AC_IQEST_CMD);
		b67_phy_ac_iqest_read(wl, core, &est[core]);
	}
	return 0;
}

/* One TSSI sample of RF core 0 to 2, in 1/8 */
static u16 b67_phy_ac_aux_tssi(struct b67_wl *wl, unsigned int core)
{
	b67_phy_read(wl, B67_PHY_AC_AUX_START);
	b67_phy_write(wl, B67_PHY_AC_AUX_SEL, B67_PHY_AC_AUX_SEL_TSSI + core);
	b67_phy_write(wl, B67_PHY_AC_AUX_START, B67_PHY_AC_AUX_START_GO);
	b67_phy_read(wl, B67_PHY_AC_AUX_0013);
	return b67_phy_read(wl, B67_PHY_AC_AUX_TSSI);
}

/*
 * One TSSI sample of RF core 3, in 1/8: the TSSI goes into its receiver's
 * Q, as 1024 less it in the capture's, where every value fits the root of
 * the mean of Q^2 rounded half down
 */
static int b67_phy_ac_rx_tssi(struct b67_wl *wl, u16 *val)
{
	struct b67_phy_ac_cal_iq est[B67_PHY_AC_CORES];
	int err;

	b67_phy_read(wl, B67_PHY_AC_AUX_START);
	b67_phy_write(wl, B67_PHY_AC_AUX_SEL,
		      B67_PHY_AC_AUX_SEL_TSSI + B67_PHY_AC_RX_TSSI_CORE);
	b67_phy_write(wl, B67_PHY_AC_AUX_START, B67_PHY_AC_AUX_START_GO);
	b67_phy_set(wl, B67_PHY_AC_RX_TSSI, B67_PHY_AC_RX_TSSI_ON);
	b67_phy_ac_gain_pulse(wl);
	err = b67_phy_ac_iqest(wl, B67_PHY_AC_RX_TSSI_SAMPS, est);
	b67_phy_clear(wl, B67_PHY_AC_RX_TSSI, B67_PHY_AC_RX_TSSI_ON);
	if (err)
		return err;
	*val = (8192 + 4 -
		int_sqrt((u64)est[B67_PHY_AC_RX_TSSI_CORE].qq *
			 B67_PHY_AC_RX_TSSI_SAMPS)) >> 3;
	return 0;
}

/*
 * On 2.4 GHz trace A sets bits 1:0 of 0x6b4 and bits 7:6 of 0x6b8 around
 * the idle TSSI, and clears bits 7:6 after it. What they do is unknown.
 */
static void b67_phy_ac_tssi_gpio(struct b67_wl *wl, bool on)
{
	if (!wl->ac.band_2g)
		return;
	b67_maskset16(wl, B67_PHY_AC_MMIO_UNK_6B4, ~0, 0x0003);
	b67_maskset16(wl, B67_PHY_AC_MMIO_UNK_6B8, ~0x00c0, on ? 0x00c0 : 0);
}

/*
 * The TSSI of RF core @core with a tone of nothing transmitted, the mean of
 * its samples
 */
static int b67_phy_ac_idle_tssi_core(struct b67_wl *wl, unsigned int core,
				     u16 *tssi)
{
	struct b67_phy_ac_tone tone;
	unsigned int c, i, sum = 0;
	u16 sel, start, val;
	int err = 0;

	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_read(wl, 0x040f);
	b67_phy_rewrite(wl, 0x040f);
	sel = b67_phy_read(wl, B67_PHY_AC_AUX_SEL);
	start = b67_phy_read(wl, B67_PHY_AC_AUX_START);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
	for (c = 0; c < B67_PHY_AC_CORES; c++) {
		static const u16 regs[] = {
			0x0747, 0x0732, 0x0733, 0x0734, 0x0722, 0x0727, 0x073c,
		};
		u16 co = c * B67_PHY_AC_CORE_STRIDE;

		if (!(b67_phy_ac_rxchain(wl) & BIT(c)))
			continue;

		b67_actab_peek(wl, B67_PHY_AC_TAB_TXCAL,
			       b67_phy_ac_bbmult_offset(c), 16, 1);
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			b67_phy_read(wl, regs[i] + co);
	}
	b67_phy_ac_tbl_unlock(wl);

	b67_phy_ac_tssi_gpio(wl, true);
	b67_phy_ac_tone_start(wl, &tone, 1, B67_PHY_AC_TONE_IDLE_TSSI);
	b67_phy_ac_gain_pulse(wl);
	for (i = 0; i < B67_PHY_AC_IDLE_TSSI_SAMPLES; i++) {
		if (core == B67_PHY_AC_RX_TSSI_CORE) {
			err = b67_phy_ac_rx_tssi(wl, &val);
			if (err)
				break;
		} else {
			val = b67_phy_ac_aux_tssi(wl, core) >> 3;
		}
		sum += val;
	}
	b67_phy_ac_tone_stop(wl, &tone);
	b67_phy_ac_tssi_gpio(wl, false);

	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
	b67_phy_write(wl, B67_PHY_AC_AUX_SEL, sel);
	b67_phy_write(wl, B67_PHY_AC_AUX_START, start);
	b67_phy_rewrite(wl, 0x040f);
	b67_phy_ac_tbl_unlock(wl);
	*tssi = sum / B67_PHY_AC_IDLE_TSSI_SAMPLES;
	return err;
}

static void b67_phy_ac_idle_tssi_write(struct b67_wl *wl, unsigned int core,
				       u16 tssi)
{
	static const u16 regs[] = { 0x0645, 0x064c, 0x06b6 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_rmw(wl, regs[i] + core * B67_PHY_AC_CORE_STRIDE,
			    B67_PHY_AC_IDLE_TSSI_MASK, tssi);
}


/*
 * The words measured before, after a switch to 160 MHz and back. The idle
 * TSSI is not the same at both widths: 0x021b and 0x0287 on core 0 of the
 * AP-344 (trace T1). The firmware keeps those of 160 MHz at 20, and there its
 * estimate goes to 0 and the gain up: inference, over the target. With those
 * of 20 MHz at 160 the estimate is too high, and the power low.
 */
void b67_phy_ac_idle_tssi_restore(struct b67_wl *wl, bool w160)
{
	const u16 *idle = wl->ac.idle_tssi[w160];
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (idle[core])
			b67_phy_ac_idle_tssi_write(wl, core, idle[core]);
}

/* What every core's RF controls read, before a TSSI is measured */
static void b67_phy_ac_tssi_regs(struct b67_wl *wl)
{
	static const u16 radio_regs[] = {
		0x08c, 0x08c, 0x08c, 0x0d8, 0x0d4, 0x06a, 0x068, 0x06a, 0x068,
	};
	u8 rxchain = b67_phy_ac_rxchain(wl);
	u16 co;

	for_each_core(co) {
		if (!(rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE)))
			continue;
		b67_phy_rewrite(wl, 0x0072);
		b67_phy_set(wl, 0x01a5, 0x0004);
		b67_phy_rewrite(wl, 0x0168);
		b67_phy_clear(wl, 0x01a5, 0x0004);
		b67_phy_rewrite(wl, 0x0727 + co);
		b67_phy_rewrite(wl, 0x073c + co);
	}
	b67_radio_rewrite(wl, 0x06f);
	b67_radio_rewrite(wl, 0x06d);
	b67_radio_rewrite(wl, 0x06e);
	b67_radio_rewrite(wl, 0x06d);
	b67_radio_rewrite(wl, 0x06e);
	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_radio_rewrite_list(wl, co, radio_regs,
					       ARRAY_SIZE(radio_regs));
}

/*
 * The idle TSSI of the RF cores @cores into idle_tssi[@w160], core 3's
 * receiver on its TSSI meanwhile, then the carrier search on again. Only
 * @cores go from receive to transmit: with rxchain 0xb the firmware leaves
 * core 2 out in the same way (router-batch1 R4).
 */
static int b67_phy_ac_tssi(struct b67_wl *wl, bool w160, u8 cores)
{
	const u16 co3 = B67_PHY_AC_RX_TSSI_CORE * B67_PHY_AC_CORE_STRIDE;
	u16 *idle = wl->ac.idle_tssi[w160];
	unsigned int core;
	u16 rx_tssi, rfseq_cores;
	int err = 0;

	b67_phy_ac_tssi_regs(wl);
	b67_phy_set(wl, 0x01a5, 0x0001);
	rx_tssi = b67_phy_read(wl, B67_PHY_AC_RX_TSSI);
	b67_phy_read(wl, 0x01a5);
	b67_phy_rewrite(wl, B67_PHY_AC_RX_TSSI);
	b67_phy_set(wl, 0x0180, 0x0100);
	b67_phy_rewrite(wl, 0x0730 + co3);
	b67_phy_rewrite(wl, 0x0734 + co3);
	b67_phy_set(wl, 0x0722 + co3, 0x0002);
	b67_phy_set(wl, 0x0722 + co3, 0x0008);
	rfseq_cores = b67_phy_read(wl, B67_PHY_AC_RFSEQ_CORES);
	/* The cores in bits 3:0, then 15:12: 0xffbf, 0xffbb, 0xbfbb in R4 */
	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_CORES, 0x000f, cores);
	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_CORES, 0xf000, cores << 12);

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(cores & BIT(core)))
			continue;
		err = b67_phy_ac_idle_tssi_core(wl, core, &idle[core]);
		if (err)
			break;
		b67_phy_ac_idle_tssi_write(wl, core, idle[core]);
	}

	b67_phy_write(wl, B67_PHY_AC_RFSEQ_CORES, rfseq_cores);
	b67_phy_clear(wl, 0x01a5, 0x0001);
	b67_phy_write(wl, B67_PHY_AC_RX_TSSI, rx_tssi);
	b67_phy_clear(wl, 0x0180, 0x0100);
	b67_phy_clear(wl, 0x0722 + co3, 0x0002);
	b67_phy_clear(wl, 0x0722 + co3, 0x0008);
	b67_phy_ac_carrier_search(wl, true);
	return err;
}

/* With the TX calibration's RF sequences and the carrier search off */
static int b67_phy_ac_tssi_seq(struct b67_wl *wl, bool w160, u8 cores)
{
	int err;

	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x000, 16,
				    ARRAY_SIZE(b67_phy_ac_cal_rfseq_cmd),
				    b67_phy_ac_cal_rfseq_cmd);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x070, 16,
				    ARRAY_SIZE(b67_phy_ac_cal_rfseq_dly),
				    b67_phy_ac_cal_rfseq_dly);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_carrier_search(wl, false);
	b67_phy_ac_reset_cca(wl);
	err = b67_phy_ac_tssi(wl, w160, cores);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x000, 16, 16,
				    b67_actab_07_000);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x070, 16, 16,
				    b67_actab_07_070);
	b67_phy_ac_tbl_unlock(wl);
	return err;
}

/* The idle TSSI of each RF core, which an init measures after the chanspec */
void b67_phy_ac_idle_tssi(struct b67_wl *wl)
{
	memset(wl->ac.idle_tssi[1], 0, sizeof(wl->ac.idle_tssi[1]));
	b67_phy_set(wl, 0x016e, 0x0002);
	b67_phy_set(wl, 0x016e, 0x0001);
	b67_phy_set(wl, 0x016e, 0x0010);
	b67_phy_write(wl, 0x016f, 0x07d0);
	b67_phy_write(wl, 0x0170, 0x07d0);
	b67_phy_ac_tssi_seq(wl, false, b67_phy_ac_rxchain(wl));
}

/*
 * The idle TSSI of RF cores 0 and 1 at 160 MHz, once after an init. They are
 * on the lower 80 MHz (36 to 48), and alone send the frames before the
 * calibration at 160 MHz, which waits for the AP's leave. With the words of
 * 20 MHz the estimate without any output is 32 to 43 on the AP-344 (trace
 * T1), over the lowest target of 8, so the loop can only lower the gain. The
 * firmware calibrates before it authenticates.
 */
int b67_phy_ac_idle_tssi_160(struct b67_wl *wl)
{
	B67_REQUIRE_RET(wl, B67_STATE_UCODE, B67_STATE_MAC_EN, -EIO);
	if (wl->ac.idle_tssi[1][0])
		return 0;
	return b67_phy_ac_tssi_seq(wl, true, b67_phy_ac_rxchain(wl) & 0x3);
}

/* The radio's registers of an RF core that the TX calibration changes */
static const u16 b67_phy_ac_txcal_radio_regs[] = {
	0x08c, 0x068, 0x08e, 0x062, 0x0e9, 0x06a, 0x06c, 0x0f2, 0x060, 0x06b,
	0x0d4, 0x0d8, 0x069, 0x088, 0x050, 0x04f, 0x08d, 0x08b, 0x04e, 0x0ee,
	0x063, 0x054, 0x058, 0x05c,
};

/* Of each RF core, by its own radio's: the same in every capture */
static const u16 b67_phy_ac_txcal_radio_069[B67_PHY_AC_CORES] = {
	0x0097, 0x0099, 0x0098, 0x0095,
};

/* The PHY's RF controls of an RF core that the TX calibration changes */
static const u16 b67_phy_ac_txcal_regs[] = {
	0x0725, 0x0739, 0x073a, 0x0721, 0x0729, 0x0720, 0x0728, 0x0724,
	0x0736, 0x0723, 0x0735, 0x0737, 0x0738, 0x0727, 0x073c,
};

/* The order they go back in, 0x073e first */
static const u16 b67_phy_ac_txcal_old[] = {
	0x0721, 0x0729, 0x0720, 0x0728, 0x0724, 0x0736, 0x0723, 0x0735,
	0x0737, 0x0738, 0x0727, 0x073c, 0x0725, 0x0739, 0x073a,
};

#define B67_PHY_AC_TAB_TXGAIN		0x70
/* The TX gain of each RF core once a calibration is over */
#define B67_PHY_AC_TXGAIN_NOMINAL	0x30
#define B67_PHY_AC_TXGAIN_NOMINAL_HIGH	0x40	/* b67_phy_ax_5g_hi() */
/* The entry of table 0x70 of the TX calibration's gain */
#define B67_PHY_AC_TXCAL_GAIN		0x23
/* Table 0x07's TX gain of RF core 0 to 2, at a stride of 3; that of core 3 */
#define B67_PHY_AC_RFSEQ_TXGAIN		0x100
#define B67_PHY_AC_RFSEQ_TXGAIN_3	0x501
#define B67_PHY_AC_RFSEQ_TXGAIN_WORDS	3

static u16 b67_phy_ac_rfgain_offset(unsigned int core, unsigned int i)
{
	if (core == 3)
		return B67_PHY_AC_RFSEQ_TXGAIN_3 + 3 * i;
	return B67_PHY_AC_RFSEQ_TXGAIN + 3 * i + core;
}

/*
 * The TX gain of RF core @core into @old if not NULL, then @new's; in the
 * table gate's hold
 */
static void b67_phy_ac_gain_swap(struct b67_wl *wl, unsigned int core,
				 struct b67_phy_ac_gain *old,
				 const struct b67_phy_ac_gain *new)
{
	u16 offset = b67_phy_ac_bbmult_offset(core);
	unsigned int i;

	if (old)
		for (i = 0; i < B67_PHY_AC_RFSEQ_TXGAIN_WORDS; i++)
			b67_actab_read_bulk(wl, B67_ACTAB_RFSEQ,
					    b67_phy_ac_rfgain_offset(core, i),
					    16, 1, &old->rf[i]);
	for (i = 0; i < B67_PHY_AC_RFSEQ_TXGAIN_WORDS; i++)
		b67_actab_write(wl, B67_ACTAB_RFSEQ,
				b67_phy_ac_rfgain_offset(core, i), 16,
				new->rf[i]);
	if (old)
		b67_actab_read_bulk(wl, B67_PHY_AC_TAB_TXCAL, offset, 16, 1,
				    &old->bbmult);
	b67_phy_ac_bbmult_set(wl, core, new->bbmult);
}

/*
 * The TX gain of an entry of table 0x70, as table 0x07 and the multiplier
 * take it
 */
static void b67_phy_ac_txgain(struct b67_wl *wl, u16 index, bool locked,
			      struct b67_phy_ac_gain *gain)
{
	u16 w[3];

	if (locked)
		b67_actab_read_bulk_locked(wl, B67_PHY_AC_TAB_TXGAIN, index, 48,
					   1, w);
	else
		b67_actab_read_bulk(wl, B67_PHY_AC_TAB_TXGAIN, index, 48, 1, w);
	gain->rf[0] = (w[1] & 0xff) << 8 | w[0] >> 8;
	gain->rf[1] = (w[2] & 0xff) << 8 | w[1] >> 8;
	gain->rf[2] = w[2] >> 8;
	gain->bbmult = w[0] & 0xff;
}

/* The TX gain of entry @index of table 0x70 into RF core @core */
void b67_phy_ac_txgain_load(struct b67_wl *wl, unsigned int core, u16 index)
{
	struct b67_phy_ac_gain gain;

	b67_phy_ac_txgain(wl, index, false, &gain);
	b67_phy_ac_gain_swap(wl, core, NULL, &gain);
}

/* @gain into RF core @core, after a read of entry @index of table 0x70 */
void b67_phy_ac_txgain_set(struct b67_wl *wl, unsigned int core, u16 index,
			   const struct b67_phy_ac_gain *gain)
{
	struct b67_phy_ac_gain unused;

	b67_phy_ac_txgain(wl, index, false, &unused);
	b67_phy_ac_gain_swap(wl, core, NULL, gain);
}

/*
 * The entry of table 0x70 of the TX gain a calibration leaves, by the
 * subband as the AX-PHY's
 */
u16 b67_phy_ac_txgain_nominal(u16 chanspec)
{
	return b67_phy_ax_5g_hi(chanspec) ? B67_PHY_AC_TXGAIN_NOMINAL_HIGH :
					    B67_PHY_AC_TXGAIN_NOMINAL;
}

/* A calibration, with the MAC suspended */
struct b67_phy_ac_cal_run {
	struct b67_wl *wl;
	u8 bw;			/* 0: 20 MHz, 1: 40, 2: 80, and 160 */
	/* TX IQ at four tones, for a filter: at 80 MHz, not at 160 (trace I) */
	bool txfir;
	u16 classctl;
	u16 tpc_core[B67_PHY_AC_CORES];
	u16 radio[B67_PHY_AC_CORES][ARRAY_SIZE(b67_phy_ac_txcal_radio_regs)];
	u16 rfctl[B67_PHY_AC_CORES][ARRAY_SIZE(b67_phy_ac_txcal_regs)];
	u16 rfctl_073e[B67_PHY_AC_CORES];
	u16 gate;
	u16 reg_040f;
	struct b67_phy_ac_gain gain[B67_PHY_AC_CORES];
	struct b67_phy_ac_gain txcal_gain;
	/* The TX IQ/LO results of each core: a, b and the LO */
	u16 txiq[B67_PHY_AC_CORES][2];
	u16 txlo[B67_PHY_AC_CORES];
	/* At 80 MHz, a and b at each tone of the fine IQ command */
	s16 txiq_tone[B67_PHY_AC_CORES][4][2];
};

#define B67_PHY_AC_TPC_CORE		0x678
#define  B67_PHY_AC_TPC_CORE_OFF	0x0004

/* TX power control off, as the AX-PHY's b67_phy_ax_cal_tpc_off() */
static void b67_phy_ac_cal_tpc_off(struct b67_wl *wl)
{
	u16 co;

	b67_phy_clear(wl, B67_PHY_AC_TPC, B67_PHY_AC_TPC_ON);
	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co)
		b67_phy_set(wl, B67_PHY_AC_TPC_CORE + co,
			    B67_PHY_AC_TPC_CORE_OFF);
}

static void b67_phy_ac_cal_begin(struct b67_phy_ac_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	unsigned int core;
	u16 co;

	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co)
		b67_phy_read(wl, B67_PHY_AC_TPC_EST + co);
	b67_phy_ac_cal_tpc_off(wl);
	b67_phy_ac_override_clear(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_reset_cca(wl);
	b67_phy_ac_tbl_unlock(wl);
	b67_radio_read(wl, 0x039);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(b67_phy_ac_rxchain(wl) & BIT(core)))
			continue;
		b67_phy_ac_tbl_lock(wl);
		b67_phy_ac_txgain(wl, B67_PHY_AC_TXCAL_GAIN, true,
				  &r->txcal_gain);
		b67_phy_ac_tbl_unlock(wl);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		r->tpc_core[core] = b67_phy_read(wl, B67_PHY_AC_TPC_CORE + co);
		b67_phy_rewrite(wl, B67_PHY_AC_TPC_CORE + co);
	}
	b67_phy_ac_carrier_search(wl, false);
	b67_phy_ac_reset_cca(wl);
	r->classctl = b67_phy_read(wl, B67_PHY_AC_CLASSCTL);
	b67_phy_clear(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_CCKEN |
		      B67_PHY_AC_CLASSCTL_OFDMEN);
}

/* The radio of RF core @core for its TX calibration, and every core's 0x069 */
static void b67_phy_ac_txcal_radio_setup(struct b67_phy_ac_cal_run *r,
					 unsigned int core)
{
	u16 co = core * B67_RADIO_20693_CORE_STRIDE;
	struct b67_wl *wl = r->wl;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_txcal_radio_regs); i++)
		r->radio[core][i] = b67_radio_read(wl,
						   b67_phy_ac_txcal_radio_regs[i] +
						   co);
	b67_radio_rmw(wl, 0x08c + co, 0x0090, 0x0080);
	if (wl->ac.band_2g) {
		b67_radio_rewrite(wl, 0x04e + co);
		b67_radio_set(wl, 0x050 + co, 0x0008);
		b67_radio_rmw(wl, 0x04e + co, 0x01a0, 0x00a0);
		b67_radio_set(wl, 0x04f + co, 0x4000);
		b67_radio_set(wl, 0x04e + co, 0x0008);
	} else {
		b67_radio_rewrite(wl, 0x060 + co);
		b67_radio_set(wl, 0x062 + co, 0x0100);
		b67_radio_rewrite(wl, 0x060 + co);
		b67_radio_set(wl, 0x062 + co, 0x0040);
		b67_radio_rewrite(wl, 0x060 + co);
	}
	b67_radio_rewrite(wl, 0x08c + co);
	b67_radio_rewrite(wl, 0x08c + co);
	b67_radio_rewrite(wl, 0x06a + co);
	b67_radio_rewrite(wl, 0x068 + co);
	b67_radio_rewrite(wl, 0x06a + co);
	b67_radio_clear(wl, 0x068 + co, 0x0004);
	b67_radio_set(wl, 0x0e9 + co, 0x03c0);
	b67_radio_set(wl, 0x06c + co, 0x0002);
	b67_radio_clear(wl, 0x06b + co, 0x0010);
	b67_radio_set(wl, 0x06c + co, 0x0001);
	b67_radio_set(wl, 0x06b + co, 0x0001);
	b67_radio_rewrite(wl, 0x088 + co);
	b67_radio_set(wl, 0x08b + co, 0x0100);
	b67_radio_rewrite(wl, 0x08d + co);
	b67_radio_set(wl, 0x06a + co, 0x0004);
	b67_radio_set(wl, 0x068 + co, 0x0100);
	b67_radio_set(wl, 0x06a + co, 0x0001);
	for (i = 0; i < B67_PHY_AC_CORES; i++)
		b67_radio_rmw(wl, 0x069 + i * B67_RADIO_20693_CORE_STRIDE, 0x00ff,
			      b67_phy_ac_txcal_radio_069[i]);
	b67_radio_rewrite(wl, 0x0d8 + co);
	b67_radio_rewrite(wl, 0x0d4 + co);
	b67_radio_rewrite(wl, 0x0f2 + co);
	b67_radio_rewrite(wl, 0x0f2 + co);
	b67_radio_rewrite(wl, 0x0ee + co);
}

/*
 * The PHY's RF controls of RF core @core for its TX calibration, as b43's
 * b43_phy_ac_b2j_ops on the AC-PHY rev 1
 */
static void b67_phy_ac_txcal_rfctl(struct b67_phy_ac_cal_run *r,
				   unsigned int core)
{
	static const u16 bits_0721[] = {
		0x0040, 0x0080, 0x0020, 0x2000, 0x0800, 0x0400,
	};
	static const u16 bits_0729[] = {
		0x0040, 0x0080, 0x0020, 0xe000, 0x0800, 0x0400,
	};
	/* Of each bandwidth: 0x0735's bits 9:8, its bits 12:10 and 0x0738's */
	static const u16 txcal_0735[] = { 3, 0, 1 };
	static const u16 txcal_0738[] = { 5, 5, 6 };
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	struct b67_wl *wl = r->wl;
	unsigned int i;

	for (i = 0; i < 5; i++)
		b67_phy_rewrite(wl, 0x073e + co);
	b67_phy_set(wl, 0x073e + co, 0x1000);
	b67_phy_set(wl, 0x073e + co, 0x0400);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_txcal_regs); i++)
		r->rfctl[core][i] = b67_phy_read(wl, b67_phy_ac_txcal_regs[i] +
						 co);
	b67_radio_read(wl, (wl->ac.band_2g ? 0x046 : 0x060) + co);
	b67_phy_set(wl, 0x0728 + co, 0x0002);
	b67_phy_set(wl, 0x0720 + co, 0x0002);
	for (i = 0; i < ARRAY_SIZE(bits_0721); i++) {
		b67_phy_set(wl, 0x0721 + co, bits_0721[i]);
		b67_phy_clear(wl, 0x0729 + co, bits_0729[i]);
	}
	b67_phy_set(wl, 0x0721 + co, 0x4000);
	b67_phy_clear(wl, 0x0728 + co, 0x3800);
	b67_phy_set(wl, 0x0721 + co, 0x1000);
	b67_phy_clear(wl, 0x0729 + co, 0x1000);
	b67_phy_set(wl, 0x0720 + co, 0x0020);
	b67_phy_set(wl, 0x0728 + co, 0x0020);
	b67_phy_set(wl, 0x0720 + co, 0x0040);
	b67_phy_set(wl, 0x0728 + co, 0x0040);
	b67_phy_set(wl, 0x0720 + co, 0x0010);
	b67_phy_set(wl, 0x0728 + co, 0x0010);
	b67_phy_set(wl, 0x0721 + co, 0x0100);
	b67_phy_set(wl, 0x0729 + co, 0x0100);
	b67_phy_set(wl, 0x0727 + co, 0x0004);
	b67_phy_set(wl, 0x073c + co, 0x0010);
	b67_phy_write(wl, 0x0724 + co, 0x03ff);
	b67_phy_write(wl, 0x0736 + co, 0x0152);
	b67_phy_set(wl, 0x0723 + co, 0x0008);
	b67_phy_set(wl, 0x0723 + co, 0x0010);
	b67_phy_set(wl, 0x0723 + co, 0x0800);
	b67_phy_rmw(wl, 0x0735 + co, 0x0300, txcal_0735[r->bw] << 8);
	b67_phy_rmw(wl, 0x0735 + co, 0x1c00, txcal_0738[r->bw] << 10);
	b67_phy_rmw(wl, 0x0738 + co, 0x0007, txcal_0738[r->bw]);
	b67_phy_set(wl, 0x0723 + co, 0x0001);
	b67_phy_clear(wl, 0x0735 + co, 0x0001);
	b67_phy_set(wl, 0x0723 + co, 0x0020);
	b67_phy_clear(wl, 0x0735 + co, 0x4000);
	b67_phy_set(wl, 0x0723 + co, 0x0002);
	b67_phy_rmw(wl, 0x0735 + co, 0x001e, 0x0008);
}

/* The TX IQ/LO engine's steps of a measurement: LO, then IQ */
static const u16 b67_phy_ac_txcal_ladder_lo[] = {
	0x0100, 0x0200, 0x0300, 0x0500, 0x0700, 0x0a00, 0x0e00, 0x0e01,
	0x0e02, 0x0e03, 0x0e04, 0x0e05, 0x0e06, 0x0e07, 0x1307, 0x1c07,
	0x2707, 0x3807,
};

static const u16 b67_phy_ac_txcal_ladder_iq[] = {
	0x0100, 0x0200, 0x0300, 0x0500, 0x0700, 0x0a00, 0x0e00, 0x1300,
	0x1c00, 0x2700, 0x3800, 0x3801, 0x3802, 0x3803, 0x3804, 0x3805,
	0x3806, 0x3807,
};

/* On 2.4 GHz: smaller steps (trace A) */
static const u16 b67_phy_ac_txcal_ladder_lo_2g[] = {
	0x0000, 0x0100, 0x0100, 0x0200, 0x0400, 0x0500, 0x0800, 0x0801,
	0x0802, 0x0803, 0x0804, 0x0805, 0x0806, 0x0807, 0x0b07, 0x1007,
	0x1707, 0x2107,
};

static const u16 b67_phy_ac_txcal_ladder_iq_2g[] = {
	0x0000, 0x0100, 0x0100, 0x0200, 0x0400, 0x0500, 0x0800, 0x0b00,
	0x1000, 0x1700, 0x2100, 0x2101, 0x2102, 0x2103, 0x2104, 0x2105,
	0x2106, 0x2107,
};

/* Table 0x32: the steps, where a command begins, where it leaves its result */
#define B67_PHY_AC_TXCAL_LADDER_LO	0x000
#define B67_PHY_AC_TXCAL_LADDER_IQ	0x020
#define B67_PHY_AC_TXCAL_START_IQ	0x040
#define B67_PHY_AC_TXCAL_START_LO	0x043
#define B67_PHY_AC_TXCAL_START_CORE	0x008
#define B67_PHY_AC_TXCAL_RES_IQ		0x080
#define B67_PHY_AC_TXCAL_RES_LO		0x083
#define B67_PHY_AC_TXCAL_RES_CORE	0x007
#define B67_PHY_AC_TXCAL_IQ		0x060
#define B67_PHY_AC_TXCAL_LO		0x062

#define B67_PHY_AC_TXCAL_CMD		0x380
#define  B67_PHY_AC_TXCAL_CMD_BUSY	0x8000
#define  B67_PHY_AC_TXCAL_CMD_CORE	0x1000
/* Inference: as the AX-PHY's, coarse then fine */
#define  B67_PHY_AC_TXCAL_LO_COARSE	0x0265
#define  B67_PHY_AC_TXCAL_LO_FINE	0x0234
#define  B67_PHY_AC_TXCAL_IQ_COARSE	0x0084
#define  B67_PHY_AC_TXCAL_IQ_MID	0x0074
#define  B67_PHY_AC_TXCAL_IQ_FINE	0x0056
#define B67_PHY_AC_TXCAL_381		0x381
/* The TX IQ filter of 80 MHz, its taps from B67_PHY_AC_TXFIR on */
#define B67_PHY_AC_TXFIR_CTL		0x066
#define  B67_PHY_AC_TXFIR_CTL_ON	0x0001
#define  B67_PHY_AC_TXFIR_CTL_LOAD	0x0002
#define B67_PHY_AC_TXCAL_383		0x383
/* The capture's longest command took 1028 reads */
#define B67_PHY_AC_TXCAL_POLLS		4000
#define B67_PHY_AC_TXCAL_POLL_US	20

/*
 * The tones of table 0x0e: 40 cells for each 20 MHz, their steps from a
 * cell to the next in 4.5 degrees, as the AX-PHY's
 */
#define B67_PHY_AC_TONE_CELLS		40
#define B67_PHY_AC_TONE_CELLS_MAX	(B67_PHY_AC_TONE_CELLS << 2)
#define B67_PHY_AC_TONE_UNIT		(9 << 15)	/* 4.5 degrees Q16 */
#define B67_PHY_AC_TXCAL_AMP		250
#define B67_PHY_AC_TXCAL_STEP		4
#define B67_PHY_AC_RXIQ_AMP		181
#define B67_PHY_AC_RXIQ_STEP		4

/*
 * The angle between two cells of a tone of @step. At 160 MHz half of it, with
 * the cells of 80 MHz (traces I and T1): inference, the player is twice as
 * fast there, so the tone is the same.
 */
static s32 b67_phy_ac_tone_theta(struct b67_wl *wl, int step)
{
	s32 theta = step * B67_PHY_AC_TONE_UNIT;

	return b67_phy_ac_160(wl->ac.chanspec) ? theta / 2 : theta;
}

/* The @n cells of a tone of @amp, @theta degrees Q16 apart */
static void b67_phy_ac_tone_cells(struct b67_wl *wl, unsigned int cnt,
				  int amp, s32 theta)
{
	u32 cells[B67_PHY_AC_TONE_CELLS_MAX];
	s32 angle = 0, rot, cos_q16, sin_q16, i_val, q_val;
	unsigned int n;

	for (n = 0; n < cnt; n++) {
		int a = amp;

		if (angle > 180 << 16)
			angle -= 360 << 16;
		else if (angle < -180 * (1 << 16))
			angle += 360 << 16;
		rot = angle;
		if (angle > 90 << 16) {
			rot = angle - (180 << 16);
			a = -amp;
		} else if (angle < -90 * (1 << 16)) {
			rot = angle + (180 << 16);
			a = -amp;
		}
		b67_cordic_rotate(rot, &cos_q16, &sin_q16);
		i_val = (a * cos_q16 + (1 << 15)) >> 16;
		q_val = (a * sin_q16 + (1 << 15)) >> 16;
		cells[n] = (i_val & 0x3ff) << 10 | (q_val & 0x3ff);
		angle += theta;
	}
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, 0x0e, 0x000, 32, cnt, cells);
	b67_phy_ac_tbl_unlock(wl);
}

static int b67_phy_ac_txcal_cmd(struct b67_phy_ac_cal_run *r, u16 cmd)
{
	/* Of each bandwidth */
	static const u16 txcal_381[] = { 0x7d76, 0x7e87, 0x7e98 };
	struct b67_wl *wl = r->wl;
	unsigned int n;

	b67_phy_write(wl, B67_PHY_AC_TXCAL_381, txcal_381[r->bw]);
	b67_phy_write(wl, B67_PHY_AC_TXCAL_383, 0x003d);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_write(wl, B67_PHY_AC_TXCAL_CMD, B67_PHY_AC_TXCAL_CMD_BUSY | cmd);
	b67_phy_ac_tbl_unlock(wl);
	for (n = 0; n < B67_PHY_AC_TXCAL_POLLS; n++) {
		if (!(b67_phy_read(wl, B67_PHY_AC_TXCAL_CMD) &
		      B67_PHY_AC_TXCAL_CMD_BUSY))
			return 0;
		udelay(B67_PHY_AC_TXCAL_POLL_US);
	}
	dev_err(&wl->core->dev, "AC-PHY: TX IQ/LO command 0x%04x still busy after %u reads\n",
		cmd, B67_PHY_AC_TXCAL_POLLS);
	wl->ac.timeouts++;
	return -ETIMEDOUT;
}

/* A command of RF core @core, and its result where the next one begins */
static int b67_phy_ac_txcal_step(struct b67_phy_ac_cal_run *r,
				 unsigned int core, u16 cmd)
{
	bool lo = cmd == B67_PHY_AC_TXCAL_LO_COARSE ||
		  cmd == B67_PHY_AC_TXCAL_LO_FINE;
	u16 start = core * B67_PHY_AC_TXCAL_START_CORE;
	u16 res = core * B67_PHY_AC_TXCAL_RES_CORE;
	u16 *val = lo ? &r->txlo[core] : r->txiq[core];
	unsigned int len = lo ? 1 : 2;
	struct b67_wl *wl = r->wl;
	int err;

	err = b67_phy_ac_txcal_cmd(r, cmd | core * B67_PHY_AC_TXCAL_CMD_CORE);
	if (err)
		return err;
	start += lo ? B67_PHY_AC_TXCAL_START_LO : B67_PHY_AC_TXCAL_START_IQ;
	res += lo ? B67_PHY_AC_TXCAL_RES_LO : B67_PHY_AC_TXCAL_RES_IQ;
	b67_phy_ac_tbl_lock(wl);
	b67_actab_read_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL, res, 16, len, val);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL, start, 16, len,
				    val);
	b67_phy_ac_tbl_unlock(wl);
	return 0;
}

/* The tone of the TX calibration at another step, playing at once */
static void b67_phy_ac_txcal_tone(struct b67_phy_ac_cal_run *r, int step)
{
	unsigned int n = B67_PHY_AC_TONE_CELLS << r->bw;

	b67_phy_ac_tone_cells(r->wl, n, B67_PHY_AC_TXCAL_AMP,
			      b67_phy_ac_tone_theta(r->wl, step));
	b67_phy_ac_tone_play(r->wl, n, true);
}

/*
 * The two LO commands, and the three for a and b, of an RF core. At 80 MHz
 * each four times but core 0's first four, the last at four tones, then
 * the fine LO again four times.
 */
static int b67_phy_ac_txcal_core(struct b67_phy_ac_cal_run *r,
				 unsigned int core)
{
	static const u16 cmds[] = {
		B67_PHY_AC_TXCAL_LO_COARSE, B67_PHY_AC_TXCAL_LO_FINE,
		B67_PHY_AC_TXCAL_IQ_COARSE, B67_PHY_AC_TXCAL_IQ_MID,
	};
	static const s8 steps[] = { 4, 2, -2, -4 };
	bool wide = r->txfir;
	unsigned int reps = wide && core ? 4 : 1;
	struct b67_wl *wl = r->wl;
	const u16 *lo = wl->ac.band_2g ? b67_phy_ac_txcal_ladder_lo_2g :
					 b67_phy_ac_txcal_ladder_lo;
	const u16 *iq = wl->ac.band_2g ? b67_phy_ac_txcal_ladder_iq_2g :
					 b67_phy_ac_txcal_ladder_iq;
	unsigned int i, k;
	int err;

	b67_phy_ac_tbl_lock(wl);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_txcal_ladder_lo); i++) {
		b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL,
				B67_PHY_AC_TXCAL_LADDER_LO + i, 16, lo[i]);
		b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL,
				B67_PHY_AC_TXCAL_LADDER_IQ + i, 16, iq[i]);
	}
	b67_phy_ac_tbl_unlock(wl);
	for (i = 0; i < ARRAY_SIZE(cmds); i++)
		for (k = 0; k < reps; k++) {
			err = b67_phy_ac_txcal_step(r, core, cmds[i]);
			if (err)
				return err;
		}
	if (!wide)
		return b67_phy_ac_txcal_step(r, core, B67_PHY_AC_TXCAL_IQ_FINE);
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		b67_phy_ac_txcal_tone(r, steps[i]);
		err = b67_phy_ac_txcal_step(r, core, B67_PHY_AC_TXCAL_IQ_FINE);
		if (err)
			return err;
		r->txiq_tone[core][i][0] = r->txiq[core][0];
		r->txiq_tone[core][i][1] = r->txiq[core][1];
	}
	b67_phy_ac_txcal_tone(r, B67_PHY_AC_TXCAL_STEP);
	for (k = 0; k < 4; k++) {
		err = b67_phy_ac_txcal_step(r, core, B67_PHY_AC_TXCAL_LO_FINE);
		if (err)
			return err;
	}
	return 0;
}

/* Each core's results, and their copies */
static void b67_phy_ac_txcal_load(struct b67_phy_ac_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	unsigned int core, i;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		u16 offset = core * B67_PHY_AC_TXCAL_CORE;

		for (i = 0; i < 2; i++) {
			b67_phy_ac_tbl_lock(wl);
			b67_actab_write_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL,
						    B67_PHY_AC_TXCAL_IQ + offset +
						    i * B67_PHY_AC_TXCAL_COPY,
						    16, 2, r->txiq[core]);
			b67_phy_ac_tbl_unlock(wl);
		}
		for (i = 0; i < 2; i++) {
			b67_phy_ac_tbl_lock(wl);
			b67_actab_write_locked(wl, B67_PHY_AC_TAB_TXCAL,
					       B67_PHY_AC_TXCAL_LO + offset +
					       i * B67_PHY_AC_TXCAL_COPY,
					       16, r->txlo[core]);
			b67_phy_ac_tbl_unlock(wl);
		}
	}
}

/*
 * TX IQ/LO: a tone of the TX calibration's engine with every core at the
 * calibration's gain, the commands of each core in turn
 */
static int b67_phy_ac_txcal(struct b67_phy_ac_cal_run *r)
{
	static const u16 zero[][2] = {
		{ 0x40, 2 }, { 0x43, 1 }, { 0x44, 1 }, { 0x45, 1 },
	};
	static const u16 zeros[2];
	struct b67_wl *wl = r->wl;
	u8 rxchain = b67_phy_ac_rxchain(wl);
	struct b67_phy_ac_tone tone;
	unsigned int core, i;
	u16 co;
	int err = 0;

	/* A core outside rxchain keeps its radio, controls and gain (R4, R8) */
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (rxchain & BIT(core))
			b67_phy_ac_txcal_radio_setup(r, core);
	r->gate = b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	r->reg_040f = b67_phy_read(wl, 0x040f);
	b67_phy_set(wl, 0x01a5, 0x0001);
	b67_phy_set(wl, B67_PHY_AC_RX_TSSI, 0x4000);
	b67_phy_rewrite(wl, 0x0072);
	b67_phy_rewrite(wl, 0x040f);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (rxchain & BIT(core))
			b67_phy_ac_txcal_rfctl(r, core);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_rewrite(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_ac_gain_pulse(wl);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (rxchain & BIT(core))
			b67_phy_ac_gain_swap(wl, core, &r->gain[core],
					     &r->txcal_gain);
	b67_phy_ac_tbl_unlock(wl);
	for (i = 0; i < 5; i++)
		b67_phy_write(wl, 0x0060 + i, 0);
	b67_phy_write(wl, B67_PHY_AC_TXCAL_CTL, 0x8a09);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(zero); i++) {
			b67_phy_ac_tbl_lock(wl);
			b67_actab_write_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL,
						    zero[i][0] + core *
						    B67_PHY_AC_TXCAL_START_CORE,
						    16, zero[i][1], zeros);
			b67_phy_ac_tbl_unlock(wl);
		}
	/* At 160 MHz that of an 80 MHz channel before it */
	if (r->txfir || b67_phy_ac_160(wl->ac.chanspec))
		b67_phy_clear(wl, B67_PHY_AC_TXFIR_CTL, B67_PHY_AC_TXFIR_CTL_ON);
	b67_phy_ac_tone_cells(wl, B67_PHY_AC_TONE_CELLS << r->bw,
			      B67_PHY_AC_TXCAL_AMP,
			      b67_phy_ac_tone_theta(wl, B67_PHY_AC_TXCAL_STEP));
	b67_phy_ac_tone_start(wl, &tone, B67_PHY_AC_TONE_CELLS << r->bw,
			      B67_PHY_AC_TONE_TXCAL);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		u16 offset = b67_phy_ac_bbmult_offset(core);

		b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL, offset, 16,
				r->txcal_gain.bbmult);
		b67_actab_write(wl, B67_PHY_AC_TAB_TXCAL,
				offset + B67_PHY_AC_TXCAL_COPY, 16,
				r->txcal_gain.bbmult);
	}
	b67_phy_ac_tbl_unlock(wl);
	for_each_core(co) {
		b67_phy_clear(wl, 0x073a + co, 0x0100);
		b67_phy_rewrite(wl, 0x0725 + co);
	}
	for (core = 0; core < B67_PHY_AC_CORES && !err; core++)
		err = b67_phy_ac_txcal_core(r, core);
	if (!err)
		b67_phy_ac_txcal_load(r);
	b67_phy_ac_tone_stop(wl, &tone);
	b67_phy_write(wl, B67_PHY_AC_TXCAL_CTL, 0);
	return err;
}

/*
 * The TX IQ filter of each RF core at 80 MHz: none, or a step of the
 * delay either way, as the AX-PHY's RX filter (phy_ax_cal.c)
 */
#define B67_PHY_AC_TXFIR		0x1625
#define B67_PHY_AC_TXFIR_TAPS		7

static const s16 b67_phy_ac_txfir_rows[][B67_PHY_AC_TXFIR_TAPS] = {
	{ 0, 0, 0, 1023, 0, 0, 0 },
	{ -10, 16, -31, 1023, 32, -16, 10 },
	{ 10, -16, 32, 1023, -31, 16, -10 },
};

/*
 * Inference, from the five captures at 80 MHz: the row is the slope of a
 * across the tones, the sum of each tone's step times its a over 8 rounded
 * down, a step at most either way. a and b are the means over the tones,
 * rounded half up: 39 of their 40 a and 28 of their 40 b. No rule of the
 * four tones' results fits them all: the firmware's mean is likely of what
 * it has before their rounding.
 */
static void b67_phy_ac_txfir(struct b67_phy_ac_cal_run *r)
{
	static const s8 steps[] = { 4, 2, -2, -4 };
	struct b67_wl *wl = r->wl;
	unsigned int core, i, k, row[B67_PHY_AC_CORES];
	u16 iq[B67_PHY_AC_CORES][2];
	u16 co;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		s32 xy = 0, sum[2] = {};

		for (i = 0; i < ARRAY_SIZE(steps); i++) {
			xy += steps[i] * r->txiq_tone[core][i][0];
			for (k = 0; k < 2; k++)
				sum[k] += r->txiq_tone[core][i][k];
		}
		for (k = 0; k < 2; k++)
			iq[core][k] = (sum[k] + 2) >> 2;
		xy = clamp(-xy >> 3, -1, 1);
		row[core] = xy < 0 ? 2 : xy;
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		for (i = 0; i < 2; i++) {
			b67_phy_ac_tbl_lock(wl);
			b67_actab_write_bulk_locked(wl, B67_PHY_AC_TAB_TXCAL,
						    B67_PHY_AC_TXCAL_IQ +
						    core * B67_PHY_AC_TXCAL_CORE +
						    i * B67_PHY_AC_TXCAL_COPY,
						    16, 2, iq[core]);
			b67_phy_ac_tbl_unlock(wl);
		}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_phy_set(wl, 0x0065, 0x0002);
		b67_phy_clear(wl, B67_PHY_AC_TXFIR_CTL,
			      B67_PHY_AC_TXFIR_CTL_LOAD);
		b67_phy_set(wl, B67_PHY_AC_TXFIR_CTL, B67_PHY_AC_TXFIR_CTL_LOAD);
		b67_phy_rewrite(wl, 0x0067);
		for (i = 0; i < B67_PHY_AC_TXFIR_TAPS; i++)
			b67_phy_write(wl, B67_PHY_AC_TXFIR + i + co,
				      b67_phy_ac_txfir_rows[row[core]][i]);
	}
	b67_phy_set(wl, B67_PHY_AC_TXFIR_CTL, B67_PHY_AC_TXFIR_CTL_ON);
}

/* What the TX IQ/LO calibration changed, back */
static void b67_phy_ac_txcal_end(struct b67_phy_ac_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	u8 rxchain = b67_phy_ac_rxchain(wl);
	unsigned int core, i;
	u16 co;

	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (rxchain & BIT(core))
			b67_phy_ac_gain_swap(wl, core, NULL, &r->gain[core]);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_clear(wl, 0x01a5, 0x0001);
	b67_phy_clear(wl, B67_PHY_AC_RX_TSSI, 0x4000);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(rxchain & BIT(core)))
			continue;
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_phy_write(wl, 0x073e + co, r->rfctl_073e[core]);
		for (i = 0; i < ARRAY_SIZE(b67_phy_ac_txcal_old); i++) {
			unsigned int j = 0;

			while (b67_phy_ac_txcal_regs[j] !=
			       b67_phy_ac_txcal_old[i])
				j++;
			b67_phy_write(wl, b67_phy_ac_txcal_old[i] + co,
				      r->rfctl[core][j]);
		}
	}
	b67_phy_write(wl, B67_PHY_AC_TBL_GATE, r->gate);
	b67_phy_write(wl, 0x040f, r->reg_040f);
	b67_phy_ac_reset_cca(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(rxchain & BIT(core)))
			continue;
		co = core * B67_RADIO_20693_CORE_STRIDE;
		for (i = 0; i < ARRAY_SIZE(b67_phy_ac_txcal_radio_regs); i++)
			b67_radio_write(wl, b67_phy_ac_txcal_radio_regs[i] + co,
					r->radio[core][i]);
	}
	b67_phy_write(wl, B67_PHY_AC_CLASSCTL, r->classctl);
	if (r->txfir)
		b67_phy_ac_txfir(r);
	b67_phy_ac_carrier_search(wl, true);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_write(wl, B67_PHY_AC_TPC_CORE +
			      core * B67_PHY_AC_CORE_STRIDE, r->tpc_core[core]);
	b67_phy_ac_carrier_search(wl, false);
	b67_phy_ac_reset_cca(wl);
}

/*
 * The DC offset of each RF core's receiver: three rounds of 50 samples of
 * its I and Q, each moving the correction by the rounded sum over 2^14
 */
#define B67_PHY_AC_RXDC			0x698	/* I, then Q */
#define B67_PHY_AC_RXDC_CORR		0x6af
#define  B67_PHY_AC_RXDC_CORR_I		0x003f
#define  B67_PHY_AC_RXDC_CORR_Q		0x0fc0
#define B67_PHY_AC_RXDC_ROUNDS		3
#define B67_PHY_AC_RXDC_SAMPLES		50
#define B67_PHY_AC_RXDC_SHIFT		14

/* Bits of the table gate of each RF core's DC loop: off for its calibration */
static const u16 b67_phy_ac_rxdc_gate[B67_PHY_AC_CORES] = {
	0x0040, 0x0080, 0x0100, 0x0400,
};

static s32 b67_phy_ac_rxdc_field(u16 corr, u16 mask)
{
	s32 v = (corr & mask) >> __ffs(mask);

	return v >= 32 ? v - 64 : v;
}

static u16 b67_phy_ac_rxdc_step(u16 corr, u16 mask, s32 sum)
{
	s32 v = b67_phy_ac_rxdc_field(corr, mask) -
		((sum + BIT(B67_PHY_AC_RXDC_SHIFT - 1)) >>
		 B67_PHY_AC_RXDC_SHIFT);

	v = clamp(v, -32, 31);
	return (corr & ~mask) | (((u16)v << __ffs(mask)) & mask);
}

static void b67_phy_ac_rxdc(struct b67_phy_ac_cal_run *r)
{
	u16 bd[B67_PHY_AC_CORES], b2[B67_PHY_AC_CORES], d7[B67_PHY_AC_CORES];
	u16 corr[B67_PHY_AC_CORES] = {};
	struct b67_wl *wl = r->wl;
	const bool g = wl->ac.band_2g;
	/* The bits of 0x0d7 that 2.4 GHz changes too */
	const u16 d7_mask = g ? 0x001a : 0x000a;
	unsigned int core, round, i;
	u16 r1a5, r1aa, co;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		if (g) {
			bd[core] = b67_radio_read(wl, 0x0bf + co);
			b67_radio_set(wl, 0x0cd + co, 0x0001);
			/* Read after the set: the end leaves it set */
			b2[core] = b67_radio_read(wl, 0x0cd + co);
			b67_radio_clear(wl, 0x0bf + co, 0x0001);
		} else {
			bd[core] = b67_radio_read(wl, 0x0bd + co);
			b2[core] = b67_radio_read(wl, 0x0b2 + co);
			b67_radio_clear(wl, 0x0b2 + co, 0x0001);
			b67_radio_set(wl, 0x0bd + co, 0x0010);
		}
		d7[core] = b67_radio_read(wl, 0x0d7 + co);
		b67_radio_rmw(wl, 0x0d7 + co, d7_mask, 0x0002);
	}
	r1a5 = b67_phy_read(wl, 0x01a5);
	r1aa = b67_phy_read(wl, B67_PHY_AC_RX_TSSI);
	b67_phy_set(wl, 0x01a5, 0x0001);
	b67_phy_rewrite(wl, B67_PHY_AC_RX_TSSI);
	b67_phy_clear(wl, B67_PHY_AC_RFSEQ_TRIGGER, 0x8000);
	b67_phy_ac_06ba_pulse(wl);
	for_each_core(co)
		b67_phy_set(wl, 0x06ba + co, 0x0040);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
		b67_phy_clear(wl, B67_PHY_AC_TBL_GATE, b67_phy_ac_rxdc_gate[core]);
	}
	for_each_core(co)
		b67_phy_write(wl, B67_PHY_AC_RXDC_CORR + co, 0);

	for (round = 0; round < B67_PHY_AC_RXDC_ROUNDS; round++) {
		s32 sum[B67_PHY_AC_CORES][2] = {};

		for (i = 0; i < B67_PHY_AC_RXDC_SAMPLES; i++)
			for (core = 0; core < B67_PHY_AC_CORES; core++) {
				co = core * B67_PHY_AC_CORE_STRIDE;
				sum[core][0] += (s16)b67_phy_read(wl,
						B67_PHY_AC_RXDC + co);
				sum[core][1] += (s16)b67_phy_read(wl,
						B67_PHY_AC_RXDC + 1 + co);
			}
		for (core = 0; core < B67_PHY_AC_CORES; core++) {
			co = core * B67_PHY_AC_CORE_STRIDE;
			corr[core] = b67_phy_ac_rxdc_step(corr[core],
							  B67_PHY_AC_RXDC_CORR_I,
							  sum[core][0]);
			corr[core] = b67_phy_ac_rxdc_step(corr[core],
							  B67_PHY_AC_RXDC_CORR_Q,
							  sum[core][1]);
			b67_phy_write(wl, B67_PHY_AC_RXDC_CORR + co, corr[core]);
			if (round == B67_PHY_AC_RXDC_ROUNDS - 1)
				b67_phy_set(wl, B67_PHY_AC_TBL_GATE,
					    b67_phy_ac_rxdc_gate[core]);
		}
	}

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		b67_radio_rmw(wl, 0x0d7 + co, d7_mask, d7[core] & d7_mask);
		if (g) {
			b67_radio_rmw(wl, 0x0cd + co, 0x0001,
				      b2[core] & 0x0001);
			b67_radio_rmw(wl, 0x0bf + co, 0x0001,
				      bd[core] & 0x0001);
			continue;
		}
		b67_radio_rmw(wl, 0x0bd + co, 0x0010, bd[core] & 0x0010);
		b67_radio_rmw(wl, 0x0b2 + co, 0x0001, b2[core] & 0x0001);
	}
	for_each_core(co)
		b67_phy_clear(wl, 0x06ba + co, 0x0040);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_TRIGGER, 0x8000);
	b67_phy_rmw(wl, 0x01a5, 0x0001, r1a5 & 0x0001);
	b67_phy_rmw(wl, B67_PHY_AC_RX_TSSI, 0x0000, r1aa);
	b67_phy_ac_06ba_pulse(wl);
	b67_phy_ac_carrier_search(wl, true);
	b67_phy_ac_carrier_search(wl, false);
	b67_phy_ac_reset_cca(wl);
}

/* The PHY's registers of an RF core that the RX IQ calibration keeps */
static const u16 b67_phy_ac_rxiq_regs[] = {
	0x0720, 0x0721, 0x0722, 0x0723, 0x0724, 0x0725, 0x0726, 0x0727,
	0x0728, 0x0729, 0x0732, 0x0733, 0x0730, 0x0731, 0x0734, 0x0735,
	0x0737, 0x0738, 0x0736, 0x0739, 0x073a, 0x073b, 0x073c, 0x073d,
	0x0747,
};

/* The order they go back in, after 0x073e and 0x0678 */
static const u16 b67_phy_ac_rxiq_old[] = {
	0x0720, 0x0721, 0x0722, 0x0723, 0x0724, 0x0725, 0x0727, 0x0726,
	0x0728, 0x0729, 0x0732, 0x0733, 0x0730, 0x0731, 0x0734, 0x0735,
	0x0737, 0x0738, 0x0736, 0x0739, 0x073a, 0x073b, 0x073c, 0x073d,
	0x0747,
};

#define B67_PHY_AC_IQ_COMP		0x6a0	/* a, then b */
#define B67_PHY_AC_IQ_COMP_MASK		0x03ff
#define B67_PHY_AC_RXIQ_ENTRY		0x690

/*
 * The loopback's gain: from entry 0x68 of table 0x70 down by 0x0c to the
 * first that has the receiver's power above the level, as the AX-PHY's
 * (phy_ax_cal.c). No capture goes under 0x38.
 */
#define B67_PHY_AC_RXIQ_GAIN_INIT	0x64
#define B67_PHY_AC_RXIQ_GAIN_TOP	0x68
#define B67_PHY_AC_RXIQ_GAIN_STEP	0x0c
#define B67_PHY_AC_RXIQ_GAIN_LOW	0x08
/*
 * Of qq / 2^10: the RT-AC86U's searches go on up to 17760 and stop from
 * 17782 on (91 runs); ii does not divide them (stops from 17544, goes on
 * up to 17835)
 */
#define B67_PHY_AC_RXIQ_POWER		17760
/*
 * A core that does not reach the power: 9 more tries at the lowest gain,
 * 18 in all (R4 and R8: core 2, outside rxchain, measures 0)
 */
#define B67_PHY_AC_RXIQ_TRIES		18
#define B67_PHY_AC_RXIQ_BBMULT		0x20
#define B67_PHY_AC_RXIQ_SEARCH_SAMPS	0x0400
#define B67_PHY_AC_RXIQ_SAMPS		0x4000
#define B67_PHY_AC_RXIQ_SAMPS_80	0x3000

/* Of each bandwidth, the tones' steps */
static const struct {
	s8 steps[6];
	unsigned int n;
} b67_phy_ac_rxiq_bw[] = {
	{ { 4, -4 }, 2 },
	{ { 4, -4 }, 2 },
	{ { 4, -4, 12, -12, 16, -16 }, 6 },
};

/* The PHY's RF controls of RF core @co for the RX IQ loopback */
static void b67_phy_ac_rxiq_rfctl(struct b67_wl *wl, u16 co)
{
	/* Bit 3 on 2.4 GHz, bit 4 on 5 GHz */
	const u16 band = wl->ac.band_2g ? 0x0008 : 0x0010;

	b67_phy_rewrite(wl, 0x073e + co);
	b67_phy_rewrite(wl, 0x073e + co);
	b67_phy_set(wl, 0x073e + co, 0x1000);
	b67_phy_rewrite(wl, 0x0721 + co);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_set(wl, 0x0721 + co, band);
	b67_phy_set(wl, 0x0729 + co, band);
	b67_phy_set(wl, 0x0721 + co, 0x0004);
	b67_phy_set(wl, 0x0729 + co, 0x0002);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_set(wl, 0x0721 + co, 0x0020);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_set(wl, 0x0721 + co, 0x0040);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_rewrite(wl, 0x0721 + co);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_set(wl, 0x0721 + co, 0x2000);
	b67_phy_rewrite(wl, 0x0728 + co);
	b67_phy_rewrite(wl, 0x0721 + co);
	b67_phy_rewrite(wl, 0x0729 + co);
	b67_phy_set(wl, 0x0721 + co, wl->ac.band_2g ? 0x0800 : 0x0400);
	b67_phy_set(wl, 0x0728 + co, 0x0002);
	b67_phy_set(wl, 0x0720 + co, 0x0002);
	b67_phy_set(wl, 0x0729 + co, 0x0020);
	b67_phy_set(wl, 0x0729 + co, 0x0200);
	b67_phy_set(wl, 0x0721 + co, 0x0200);
	b67_phy_read(wl, B67_PHY_AC_TPC_CORE + co);
	b67_phy_rewrite(wl, B67_PHY_AC_TPC_CORE + co);
	b67_phy_rewrite(wl, B67_PHY_AC_RXIQ_ENTRY + co);
	b67_phy_rewrite(wl, B67_PHY_AC_RXIQ_ENTRY + co);
}

/* The 2.4 GHz radio of RF core @co for the loopback, and back; 0x0cc in @cc */
static void b67_phy_ac_rxiq_radio_2g(struct b67_wl *wl, u16 co, bool on,
				     u16 *cc)
{
	if (!on) {
		b67_radio_clear(wl, 0x0f2 + co, 0x0800);
		b67_radio_rewrite(wl, 0x0e9 + co);
		b67_radio_clear(wl, 0x04e + co, 0x0001);
		b67_radio_clear(wl, 0x0c9 + co, 0x0040);
		b67_radio_rewrite(wl, 0x0c0 + co);
		b67_radio_clear(wl, 0x0cb + co, 0x0002);
		b67_radio_write(wl, 0x0cc + co, *cc);
		b67_radio_set(wl, 0x0bf + co, 0x0004);
		b67_radio_set(wl, 0x0bf + co, 0x0001);
		b67_radio_clear(wl, 0x0cd + co, 0x0004);
		b67_radio_clear(wl, 0x0cd + co, 0x0002);
		b67_radio_clear(wl, 0x0cd + co, 0x0010);
		b67_radio_clear(wl, 0x0cd + co, 0x0001);
		b67_radio_rewrite(wl, 0x0cc + co);
		b67_radio_rewrite(wl, 0x0c0 + co);
		b67_radio_rewrite(wl, 0x0cc + co);
		return;
	}
	b67_radio_set(wl, 0x0f2 + co, 0x0800);
	b67_radio_rewrite(wl, 0x0e9 + co);
	*cc = b67_radio_read(wl, 0x0cc + co);
	b67_radio_set(wl, 0x04e + co, 0x0001);
	b67_radio_set(wl, 0x0c9 + co, 0x0040);
	b67_radio_rewrite(wl, 0x0c9 + co);
	b67_radio_set(wl, 0x0cb + co, 0x0002);
	b67_radio_clear(wl, 0x04e + co, 0x0006);
	b67_radio_rewrite(wl, 0x0c9 + co);
	b67_radio_set(wl, 0x0cd + co, 0x0002);
	b67_radio_rewrite(wl, 0x0bf + co);
	b67_radio_set(wl, 0x0cd + co, 0x0004);
	b67_radio_clear(wl, 0x0bf + co, 0x0004);
	b67_radio_set(wl, 0x0cd + co, 0x0010);
	b67_radio_rewrite(wl, 0x0bf + co);
	b67_radio_rewrite(wl, 0x0bf + co);
	b67_radio_rewrite(wl, 0x0cd + co);
	b67_radio_clear(wl, 0x0bf + co, 0x0001);
	b67_radio_set(wl, 0x0cc + co, 0x0008);
	b67_radio_rewrite(wl, 0x0c0 + co);
}

/* The radio of RF core @co for the loopback, and back */
static void b67_phy_ac_rxiq_radio(struct b67_wl *wl, u16 co, bool on)
{
	if (!on) {
		b67_radio_clear(wl, 0x0f2 + co, 0x0800);
		b67_radio_rewrite(wl, 0x0e9 + co);
		b67_radio_clear(wl, 0x060 + co, 0x0001);
		b67_radio_clear(wl, 0x0bc + co, 0x0100);
		b67_radio_clear(wl, 0x0bc + co, 0x0020);
		b67_radio_set(wl, 0x0b2 + co, 0x0001);
		b67_radio_set(wl, 0x0b2 + co, 0x0004);
		b67_radio_clear(wl, 0x0bd + co, 0x0001);
		b67_radio_clear(wl, 0x0bd + co, 0x0002);
		b67_radio_clear(wl, 0x0bd + co, 0x0010);
		b67_radio_clear(wl, 0x0bd + co, 0x0008);
		return;
	}
	b67_radio_set(wl, 0x0f2 + co, 0x0800);
	b67_radio_rewrite(wl, 0x0e9 + co);
	b67_radio_set(wl, 0x060 + co, 0x0001);
	b67_radio_set(wl, 0x0bc + co, 0x0100);
	b67_radio_set(wl, 0x0bc + co, 0x0020);
	b67_radio_clear(wl, 0x060 + co, 0x0006);
	b67_radio_rewrite(wl, 0x0bc + co);
	b67_radio_set(wl, 0x0bd + co, 0x0001);
	b67_radio_rewrite(wl, 0x0b2 + co);
	b67_radio_set(wl, 0x0bd + co, 0x0002);
	b67_radio_rewrite(wl, 0x0b2 + co);
	b67_radio_set(wl, 0x0bd + co, 0x0010);
	b67_radio_clear(wl, 0x0b2 + co, 0x0001);
	b67_radio_set(wl, 0x0bd + co, 0x0008);
	b67_radio_clear(wl, 0x0b2 + co, 0x0004);
	b67_radio_rewrite(wl, 0x0bc + co);
	b67_radio_rewrite(wl, 0x0b3 + co);
}


/* One run of the estimator over every core at once */
static int b67_phy_ac_iqest_all(struct b67_wl *wl, u16 samps,
				struct b67_phy_ac_cal_iq *est)
{
	unsigned int core;
	int err;

	b67_phy_write(wl, B67_PHY_AC_IQEST_SAMPS, samps);
	b67_phy_rmw(wl, B67_PHY_AC_IQEST_WAIT, 0x00ff,
		    B67_PHY_AC_IQEST_WAIT_VAL);
	b67_phy_rewrite(wl, B67_PHY_AC_IQEST_CMD);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AC_IQEST_CMD, B67_PHY_AC_IQEST_CMD_START);
	b67_phy_ac_tbl_unlock(wl);
	err = b67_phy_ac_poll(wl, B67_PHY_AC_IQEST_CMD,
			      B67_PHY_AC_IQEST_CMD_START, 0);
	if (err)
		return err;
	b67_phy_read(wl, B67_PHY_AC_IQEST_CMD);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_iqest_read(wl, core, &est[core]);
	return 0;
}

/*
 * A tone of the loopback, of @step, and the estimate of
 * every core: at once, or of each in turn with the others held. In a gain
 * search, the radio's 0x0b7 and 0x0dd of RF core @settle are read first.
 */
static int b67_phy_ac_rx_tone(struct b67_wl *wl, u8 bw, int step,
			      u16 samps, bool hold, int settle,
			      struct b67_phy_ac_cal_iq *est)
{
	struct b67_phy_ac_tone tone;
	unsigned int i;
	int err;

	b67_phy_ac_tone_cells(wl, B67_PHY_AC_TONE_CELLS << bw,
			      B67_PHY_AC_RXIQ_AMP,
			      b67_phy_ac_tone_theta(wl, step));
	b67_phy_ac_tone_start(wl, &tone, B67_PHY_AC_TONE_CELLS << bw,
			      B67_PHY_AC_TONE_RX);
	for (i = 0; settle >= 0 && i < 8; i++) {
		u16 co = settle * B67_RADIO_20693_CORE_STRIDE;

		b67_radio_read(wl, 0x0b7 + co);
		b67_radio_read(wl, 0x0dd + co);
		b67_radio_read(wl, 0x0dd + co);
	}
	b67_phy_ac_gain_pulse(wl);
	if (hold)
		err = b67_phy_ac_iqest(wl, samps, est);
	else
		err = b67_phy_ac_iqest_all(wl, samps, est);
	b67_phy_ac_tone_stop(wl, &tone);
	return err;
}

/* The loopback's TX gain of RF core @core */
static int b67_phy_ac_rxiq_search(struct b67_wl *wl, u8 bw,
				  unsigned int core)
{
	struct b67_phy_ac_cal_iq est[B67_PHY_AC_CORES];
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	u16 index = B67_PHY_AC_RXIQ_GAIN_TOP, loaded = 0;
	unsigned int n;
	int err;

	for (n = 0; ; n++) {
		b67_phy_rewrite(wl, B67_PHY_AC_RX_TSSI);
		b67_phy_set(wl, 0x0722 + co, 0x0002);
		b67_phy_write(wl, 0x0730 + co,
			      wl->ac.band_2g ? 0x001d : 0x001f);
		b67_phy_write(wl, 0x0731 + co, 0x0000);
		b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
		/* A try again at the same gain does not load it again */
		if (index != loaded) {
			b67_phy_ac_tbl_lock(wl);
			b67_phy_ac_txgain_load(wl, core, index);
			b67_phy_ac_tbl_unlock(wl);
			loaded = index;
		}
		err = b67_phy_ac_rx_tone(wl, bw, B67_PHY_AC_RXIQ_STEP,
					 B67_PHY_AC_RXIQ_SEARCH_SAMPS, false,
					 core, est);
		if (err)
			return err;
		b67_phy_read(wl, B67_PHY_AC_IQEST_CMD);
		if (est[core].qq >> 10 > B67_PHY_AC_RXIQ_POWER ||
		    n + 1 == B67_PHY_AC_RXIQ_TRIES)
			return 0;
		if (index > B67_PHY_AC_RXIQ_GAIN_LOW)
			index -= B67_PHY_AC_RXIQ_GAIN_STEP;
	}
}

/*
 * The RX filter of 80 MHz: a step of its delay either way from none, as the
 * AX-PHY's b67_phy_ax_fir. Inference: row 2, which no capture has, as row
 * 1 to -1.
 */
#define B67_PHY_AC_RXFIR		0x6a4
#define B67_PHY_AC_RXFIR_TAPS		11
#define B67_PHY_AC_RXFIR_ROWS		2	/* either way */

static const s16 b67_phy_ac_rxfir_rows[][B67_PHY_AC_RXFIR_TAPS] = {
	{ -24, 30, -40, 60, -120, 1024, 122, -61, 41, -30, 24 },
	{ -12, 15, -20, 30, -60, 1024, 61, -30, 20, -15, 12 },
	{ 0, 0, 0, 0, 0, 1024, 0, 0, 0, 0, 0 },
	{ 12, -15, 20, -30, 61, 1024, -60, 30, -20, 15, -12 },
	{ 24, -30, 41, -61, 122, 1024, -120, 60, -40, 30, -24 },
};

static void b67_phy_ac_rxfir(struct b67_wl *wl, const s8 *row)
{
	unsigned int core, i;
	u16 co;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		const s16 *taps = b67_phy_ac_rxfir_rows[row[core] +
						       B67_PHY_AC_RXFIR_ROWS];

		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_phy_rmw(wl, 0x0210, 0x0007, 0x0004);
		b67_phy_rewrite(wl, 0x0211);
		b67_phy_rewrite(wl, 0x0211);
		b67_phy_clear(wl, 0x0212, 0x0001);
		for (i = 0; i < B67_PHY_AC_RXFIR_TAPS; i++)
			b67_phy_write(wl, B67_PHY_AC_RXFIR + i + co, taps[i]);
	}
	b67_phy_set(wl, 0x0211, 0x0001);
}

/*
 * The correction of each RF core from the means over the tones of its
 * mismatch's angle and magnitude, as the AX-PHY's; at 80 MHz the row of
 * the filter from the slope of a across the tones, the sum of each step
 * times a, a in 2^20: inference, a row for each 2^19 of it rounded, which
 * the five captures at 80 MHz fit
 */
static int b67_phy_ac_rxiq_measure(struct b67_wl *wl, u8 bw, u16 *comp,
				   s8 *row)
{
	struct b67_phy_ac_cal_iq est[B67_PHY_AC_CORES];
	unsigned int n = b67_phy_ac_rxiq_bw[bw].n;
	s64 mag[B67_PHY_AC_CORES] = {}, xy[B67_PHY_AC_CORES] = {};
	s32 angle[B67_PHY_AC_CORES] = {};
	unsigned int i, core;
	int err;

	for (i = 0; i < n; i++) {
		err = b67_phy_ac_rx_tone(wl, bw,
					 b67_phy_ac_rxiq_bw[bw].steps[i],
					 bw == 2 ? B67_PHY_AC_RXIQ_SAMPS_80 :
					 B67_PHY_AC_RXIQ_SAMPS, true, -1, est);
		if (err)
			return err;
		for (core = 0; core < B67_PHY_AC_CORES; core++) {
			s32 tone_angle;
			u32 tone_mag;

			b67_iq_mismatch(est[core].iq, est[core].ii, est[core].qq,
					&tone_angle, &tone_mag);
			angle[core] += tone_angle;
			mag[core] += tone_mag;
			if (est[core].ii)
				xy[core] += b67_phy_ac_rxiq_bw[bw].steps[i] *
					    b67_div_near(-(s64)est[core].iq *
							 (1 << 20), est[core].ii);
		}
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		s16 a, b;

		b67_rx_iq_comp_mismatch(b67_div_near(angle[core], n),
					b67_div_near(mag[core], n), &a, &b);
		/* Cut to 10 bits, a larger one would change its sign */
		comp[2 * core] = clamp(a, -512, 511) & B67_PHY_AC_IQ_COMP_MASK;
		comp[2 * core + 1] = clamp(b, -512, 511) &
				     B67_PHY_AC_IQ_COMP_MASK;
		row[core] = clamp_t(s64, b67_div_near(xy[core], 1 << 19),
				    -B67_PHY_AC_RXFIR_ROWS,
				    B67_PHY_AC_RXFIR_ROWS);
	}
	return 0;
}

/*
 * RX IQ, from a loopback of each RF core's transmitter: the gain of each
 * core's loopback, then the tones
 */
static int b67_phy_ac_rxiq(struct b67_phy_ac_cal_run *r)
{
	u16 saved[B67_PHY_AC_CORES][ARRAY_SIZE(b67_phy_ac_rxiq_regs)];
	u16 tpc[B67_PHY_AC_CORES], entry[B67_PHY_AC_CORES], cc[B67_PHY_AC_CORES];
	u16 r073e[B67_PHY_AC_CORES], r040f, r0401, r01a5, r01aa;
	u16 comp[2 * B67_PHY_AC_CORES];
	s8 row[B67_PHY_AC_CORES];
	struct b67_phy_ac_gain gain[B67_PHY_AC_CORES];
	struct b67_wl *wl = r->wl;
	struct b67_phy_ac_tone tone;
	unsigned int core, i;
	u16 co, gate;
	int err = 0;

	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RESET2RX);
	for_each_core(co) {
		b67_phy_write(wl, B67_PHY_AC_IQ_COMP + co, 0);
		b67_phy_write(wl, B67_PHY_AC_IQ_COMP + 1 + co, 0);
	}
	b67_phy_rewrite(wl, 0x0211);
	b67_phy_ac_tbl_lock(wl);
	r040f = b67_phy_read(wl, 0x040f);
	b67_phy_rewrite(wl, 0x040f);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		for (i = 0; i < ARRAY_SIZE(b67_phy_ac_rxiq_regs); i++)
			saved[core][i] = b67_phy_read(wl,
						      b67_phy_ac_rxiq_regs[i] +
						      co);
		b67_actab_read_bulk(wl, B67_PHY_AC_TAB_TXCAL,
				    b67_phy_ac_bbmult_offset(core), 16, 1,
				    &gain[core].bbmult);
		for (i = 0; i < B67_PHY_AC_RFSEQ_TXGAIN_WORDS; i++)
			b67_actab_read_bulk(wl, B67_ACTAB_RFSEQ,
					    b67_phy_ac_rfgain_offset(core, i),
					    16, 1, &gain[core].rf[i]);
		r073e[core] = b67_phy_read(wl, 0x073e + co);
	}
	r0401 = b67_phy_read(wl, B67_PHY_AC_RFSEQ_CORES);
	r01a5 = b67_phy_read(wl, 0x01a5);
	r01aa = b67_phy_read(wl, B67_PHY_AC_RX_TSSI);
	b67_phy_set(wl, 0x01a5, 0x0001);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		entry[core] = b67_phy_read(wl, B67_PHY_AC_RXIQ_ENTRY +
					   core * B67_PHY_AC_CORE_STRIDE);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_clear(wl, B67_PHY_AC_RFSEQ_CORES, 0xf000);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_phy_ac_rxiq_rfctl(wl, co);
		tpc[core] = r->tpc_core[core];
	}
	b67_phy_ac_tbl_unlock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		if (wl->ac.band_2g)
			b67_phy_ac_rxiq_radio_2g(wl, co, true, &cc[core]);
		else
			b67_phy_ac_rxiq_radio(wl, co, true);
		b67_phy_ac_tbl_lock(wl);
		b67_phy_ac_txgain_load(wl, core, B67_PHY_AC_RXIQ_GAIN_INIT);
		b67_phy_ac_tbl_unlock(wl);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_bbmult_set(wl, core, B67_PHY_AC_RXIQ_BBMULT);
	b67_phy_ac_tone_cells(wl, B67_PHY_AC_TONE_CELLS << r->bw,
			      B67_PHY_AC_RXIQ_AMP,
			      b67_phy_ac_tone_theta(wl, B67_PHY_AC_RXIQ_STEP));
	b67_phy_ac_tone_start(wl, &tone, B67_PHY_AC_TONE_CELLS << r->bw,
			      B67_PHY_AC_TONE_RX);
	b67_phy_ac_06ba_pulse(wl);
	b67_phy_ac_tone_stop(wl, &tone);

	for (core = 0; core < B67_PHY_AC_CORES && !err; core++)
		err = b67_phy_ac_rxiq_search(wl, r->bw, core);
	if (!err)
		err = b67_phy_ac_rxiq_measure(wl, r->bw, comp, row);
	if (!err) {
		for (core = 0; core < B67_PHY_AC_CORES; core++) {
			co = core * B67_PHY_AC_CORE_STRIDE;
			b67_phy_write(wl, B67_PHY_AC_IQ_COMP + co,
				      comp[2 * core]);
			b67_phy_write(wl, B67_PHY_AC_IQ_COMP + 1 + co,
				      comp[2 * core + 1]);
		}
		if (r->bw == 2)
			b67_phy_ac_rxfir(wl, row);
	}

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		if (wl->ac.band_2g)
			b67_phy_ac_rxiq_radio_2g(wl, co, false, &cc[core]);
		else
			b67_phy_ac_rxiq_radio(wl, co, false);
	}
	b67_phy_ac_tbl_lock(wl);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_CORES, r0401);
	b67_phy_write(wl, 0x01a5, r01a5);
	b67_phy_write(wl, B67_PHY_AC_RX_TSSI, r01aa);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		/*
		 * Core 0's words one place on in every capture, its first
		 * twice: the nominal gain overwrites them
		 */
		for (i = 0; i < B67_PHY_AC_RFSEQ_TXGAIN_WORDS; i++)
			b67_actab_write(wl, B67_ACTAB_RFSEQ,
					b67_phy_ac_rfgain_offset(core, i), 16,
					gain[core].rf[core || !i ? i : i - 1]);
		gate = b67_phy_ac_tbl_lock(wl);
		b67_phy_ac_txgain_load(wl, core, wl->ac.txgain_index);
		b67_phy_ac_tbl_restore(wl, gate);
		gate = b67_phy_ac_tbl_lock(wl);
		b67_phy_ac_tbl_restore(wl, gate);
		b67_phy_ac_bbmult_set(wl, core, gain[core].bbmult);
		b67_phy_write(wl, 0x073e + co, r073e[core]);
		b67_phy_write(wl, B67_PHY_AC_TPC_CORE + co, tpc[core]);
		for (i = 0; i < ARRAY_SIZE(b67_phy_ac_rxiq_old); i++) {
			unsigned int j = 0;

			while (b67_phy_ac_rxiq_regs[j] != b67_phy_ac_rxiq_old[i])
				j++;
			b67_phy_write(wl, b67_phy_ac_rxiq_old[i] + co,
				      saved[core][j]);
		}
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_write(wl, B67_PHY_AC_RXIQ_ENTRY +
			      core * B67_PHY_AC_CORE_STRIDE, entry[core]);
	b67_phy_write(wl, 0x040f, r040f);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RESET2RX);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_06ba_pulse(wl);
	b67_phy_ac_reset_cca(wl);
	b67_phy_ac_carrier_search(wl, true);
	return err;
}

/*
 * The results read back, as b43's b43_phy_ac_cal_restore() on the AC-PHY
 * rev 1 (its block D): a mark in table 0x32, then each core's TX IQ/LO
 * coefficients and their copies, its RX IQ correction and its TSSI words
 */
static void b67_phy_ac_cal_readback(struct b67_wl *wl)
{
	static const struct {
		u16 offset;
		u16 len;
	} cells[] = {
		{ B67_PHY_AC_TXCAL_IQ, 2 },
		{ B67_PHY_AC_TXCAL_LO, 1 },
		{ B67_PHY_AC_TXCAL_IQ + B67_PHY_AC_TXCAL_COPY, 2 },
		{ B67_PHY_AC_TXCAL_LO + B67_PHY_AC_TXCAL_COPY, 1 },
	};
	unsigned int core, i;
	u16 co;

	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, B67_PHY_AC_TAB_TXCAL, 0x05f, 16, 0xacdc);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_peek_locked(wl, B67_PHY_AC_TAB_TXCAL, 0x05f, 16, 1);
	b67_phy_ac_tbl_unlock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		for (i = 0; i < ARRAY_SIZE(cells); i++) {
			b67_phy_ac_tbl_lock(wl);
			b67_actab_peek_locked(wl, B67_PHY_AC_TAB_TXCAL,
					      cells[i].offset +
					      core * B67_PHY_AC_TXCAL_CORE, 16,
					      cells[i].len);
			b67_phy_ac_tbl_unlock(wl);
		}
		b67_phy_read(wl, B67_PHY_AC_IQ_COMP + co);
		b67_phy_read(wl, B67_PHY_AC_IQ_COMP + 1 + co);
		b67_phy_read(wl, B67_PHY_AC_TPC_EST + co);
		b67_phy_read(wl, 0x0645 + co);
	}
}

/* TX power control on, as the AX-PHY's b67_phy_ax_cal_tpc_on() */
static void b67_phy_ac_cal_tpc_on(struct b67_wl *wl)
{
	u16 co;

	b67_phy_set(wl, B67_PHY_AC_TPC, B67_PHY_AC_TPC_ON);
	for_each_core(co)
		b67_phy_rewrite(wl, B67_PHY_AC_TPC_START + co);
	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co)
		b67_phy_clear(wl, B67_PHY_AC_TPC_CORE + co,
			      B67_PHY_AC_TPC_CORE_OFF);
}

/* RF sequences to transmit and back, every core's controls overridden */
static void b67_phy_ac_cal_rxtx(struct b67_wl *wl)
{
	u16 classctl, mode;

	b67_phy_ac_mac_check(wl);
	b67_phy_read(wl, B67_PHY_AC_RXCORES);
	classctl = b67_phy_read(wl, B67_PHY_AC_CLASSCTL);
	b67_phy_clear(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_CCKEN |
		      B67_PHY_AC_CLASSCTL_OFDMEN);
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	b67_phy_read(wl, B67_PHY_AC_RFSEQ_CORES);
	mode = b67_phy_read(wl, B67_PHY_AC_RFSEQ_MODE);
	/* Back to the RX cores of the up: rxchain's are on before the cal */
	b67_phy_rmw(wl, B67_PHY_AC_RXCORES, 0x000f, b67_phy_ac_rxcores(wl));
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_clear(wl, B67_PHY_AC_RFSEQ_CORES, B67_PHY_AC_RFSEQ_CORES_TX);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_MODE, B67_PHY_AC_RFSEQ_MODE_CORES);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RX2TX);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_TX2RX);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_CORES, B67_PHY_AC_RFSEQ_CORES_TX);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_MODE, mode);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_clear(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	b67_phy_write(wl, B67_PHY_AC_CLASSCTL, classctl);
}

/* After the measurements, whether they failed or not */
static void b67_phy_ac_cal_end(struct b67_wl *wl)
{
	b67_phy_ac_cal_readback(wl);
	b67_phy_ac_tssi_regs(wl);
	b67_phy_ac_cal_tpc_on(wl);
	b67_phy_ac_cal_rxtx(wl);
	b67_phy_ac_reset_cca(wl);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x000, 16, 16,
				    b67_actab_07_000);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, B67_ACTAB_RFSEQ, 0x070, 16, 16,
				    b67_actab_07_070);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_override_set(wl);
	b67_phy_rewrite(wl, 0x046a);
}

/*
 * The calibration of the chanspec programmed, which the firmware runs after
 * an up and after the way back of a scan: TX IQ/LO, the receiver's DC
 * offset, the idle TSSI and RX IQ. With the MAC suspended.
 */
int b67_phy_ac_calibrate(struct b67_wl *wl)
{
	struct b67_phy_ac_cal_run r = {
		.wl = wl,
		/* At 160 MHz the RF cores calibrate their own 80 MHz */
		.bw = min(b67_chanspec_bw(wl->ac.chanspec), 2),
		.txfir = b67_chanspec_bw(wl->ac.chanspec) == 2,
	};
	int err;

	B67_REQUIRE_RET(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN, -EIO);
	b67_phy_ac_cal_begin(&r);
	err = b67_phy_ac_txcal(&r);
	b67_phy_ac_txcal_end(&r);
	if (!err)
		b67_phy_ac_rxdc(&r);
	if (!err)
		err = b67_phy_ac_tssi(wl, b67_phy_ac_160(wl->ac.chanspec),
				      b67_phy_ac_rxchain(wl));
	if (!err) {
		b67_phy_ac_carrier_search(wl, false);
		b67_phy_ac_reset_cca(wl);
		err = b67_phy_ac_rxiq(&r);
	}
	b67_phy_ac_cal_end(wl);
	return err;
}

/*
 * The temperature sensor, which the firmware reads after an up, before the
 * calibration, and every tenth watchdog: radio 0x066 to 0x06c of RF core 0
 * into the auxiliary ADC, B67_PHY_AC_TEMP_SAMPS reads of it in each of four
 * steps of radio 0x066 bits 2 and 1 (1, 0; 1, 1; 0, 1; 0, 0 to the steps'
 * order), as the AC-PHY rev 1's radio 0x00e. Each core's DC loop is off
 * meanwhile. How the firmware makes a temperature of the sums the captures
 * do not show.
 */
#define B67_PHY_AC_AUX_392		0x392
#define B67_PHY_AC_TEMP_STEPS		4
#define B67_PHY_AC_TEMP_SAMPS		200

static const u16 b67_phy_ac_temp_regs[] = {
	0x0727, 0x073c, 0x0721, 0x0729, B67_PHY_AC_TBL_GATE, 0x0720, 0x0728,
	0x0722, 0x0734, 0x01a5, B67_PHY_AC_RX_TSSI, 0x0724, 0x0736, 0x0725,
	0x0739, 0x073a,
};

/*
 * b67_phy_ac_temp_regs[]'s, in the order they go back: 0x073e, which is not
 * read, is written 0 after the first ones
 */
static const u8 b67_phy_ac_temp_back_first[] = { 4, 10, 9 };
static const u8 b67_phy_ac_temp_back[] = {
	0, 1, 2, 3, 5, 6, 11, 12, 13, 14, 15, 7, 8,
};

static const u16 b67_phy_ac_temp_radio[] = {
	0x066, 0x067, 0x06b, 0x06c, 0x068, 0x069, 0x06a, 0x0d4, 0x0d6, 0x0d8,
	0x0f2, 0x0e9, 0x0df,
};

static const u8 b67_phy_ac_temp_radio_back[] = {
	1, 0, 3, 2, 6, 4, 5, 9, 10, 11, 7, 12, 8,
};

static void b67_phy_ac_temp_setup(struct b67_wl *wl)
{
	unsigned int core;

	b67_phy_set(wl, 0x0727, 0x0002);
	b67_phy_set(wl, 0x073c, 0x0002);
	b67_phy_set(wl, 0x0727, 0x0001);
	b67_phy_set(wl, 0x073c, 0x0001);
	b67_phy_set(wl, 0x0721, 0x0100);
	b67_phy_rewrite(wl, 0x0729);
	b67_phy_write(wl, 0x0736, 0x0154);
	b67_phy_write(wl, 0x0724, 0x03ff);
	b67_phy_set(wl, 0x0721, 0x0040);
	b67_phy_set(wl, 0x0721, 0x0080);
	b67_phy_rewrite(wl, 0x0729);
	b67_phy_rewrite(wl, 0x0729);
	b67_phy_set(wl, 0x0720, 0x0020);
	b67_phy_set(wl, 0x0728, 0x0020);
	b67_phy_set(wl, 0x0720, 0x0040);
	b67_phy_rewrite(wl, 0x0728);
	b67_phy_set(wl, 0x0720, 0x0010);
	b67_phy_set(wl, 0x0728, 0x0010);
	b67_phy_set(wl, 0x0722, 0x0004);
	b67_phy_rewrite(wl, 0x0734);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_clear(wl, B67_PHY_AC_TBL_GATE,
			      b67_phy_ac_rxdc_gate[core]);
	b67_phy_rewrite(wl, 0x01a5);
	b67_phy_set(wl, 0x01a5, 0x0001);
	b67_phy_read(wl, 0x01a5);
	b67_phy_rewrite(wl, B67_PHY_AC_RX_TSSI);
}

static void b67_phy_ac_temp_radio_setup(struct b67_wl *wl)
{
	b67_radio_set(wl, 0x067, 0x0001);
	b67_radio_set(wl, 0x066, 0x0001);
	b67_radio_set(wl, 0x06c, 0x0001);
	b67_radio_set(wl, 0x06b, 0x0001);
	b67_radio_rewrite(wl, 0x06b);
	b67_radio_set(wl, 0x06c, 0x0002);
	b67_radio_rewrite(wl, 0x06b);
	b67_radio_rewrite(wl, 0x06a);
	b67_radio_rewrite(wl, 0x068);
	b67_radio_set(wl, 0x06a, 0x0001);
	b67_radio_rmw(wl, 0x069, 0x00fd, 0x007d);
	b67_radio_set(wl, 0x06a, 0x0004);
	b67_radio_rmw(wl, 0x068, 0x0700, 0x0500);
	b67_radio_rewrite(wl, 0x068);
	b67_radio_rewrite(wl, 0x06a);
	b67_radio_rmw(wl, 0x068, 0x0006, 0x0002);
	b67_radio_rewrite(wl, 0x0d8);
	b67_radio_set(wl, 0x0f2, 0x0800);
	b67_radio_rmw(wl, 0x0e9, 0x03c0, 0x03c0);
	b67_radio_set(wl, 0x0d4, 0x0400);
	b67_radio_set(wl, 0x0df, 0x0100);
	b67_radio_clear(wl, 0x0d4, 0x0200);
	b67_radio_set(wl, 0x0df, 0x0080);
	b67_radio_clear(wl, 0x0d6, 0x0001);
}

/* The sums of the samples of each step into @sum */
void b67_phy_ac_tempsense(struct b67_wl *wl, u32 *sum)
{
	u16 regs[ARRAY_SIZE(b67_phy_ac_temp_regs)];
	u16 radio[ARRAY_SIZE(b67_phy_ac_temp_radio)];
	u16 sel, start;
	unsigned int i, step;

	B67_REQUIRE(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		regs[i] = b67_phy_read(wl, b67_phy_ac_temp_regs[i]);
	b67_phy_ac_temp_setup(wl);
	for (i = 0; i < ARRAY_SIZE(radio); i++)
		radio[i] = b67_radio_read(wl, b67_phy_ac_temp_radio[i]);
	b67_phy_ac_temp_radio_setup(wl);
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_read(wl, 0x040f);
	b67_phy_rewrite(wl, 0x040f);
	sel = b67_phy_read(wl, B67_PHY_AC_AUX_SEL);
	start = b67_phy_read(wl, B67_PHY_AC_AUX_START);

	for (step = 0; step < B67_PHY_AC_TEMP_STEPS; step++) {
		b67_radio_set(wl, 0x067, 0x0002);
		b67_radio_set(wl, 0x067, 0x0004);
		b67_radio_rmw(wl, 0x066, 0x0004, step & 2 ? 0x0004 : 0);
		b67_radio_rmw(wl, 0x066, 0x0002, step & 1 ? 0 : 0x0002);
		b67_phy_write(wl, B67_PHY_AC_AUX_392, 0xffff);
		b67_phy_write(wl, B67_PHY_AC_AUX_START, 0xffff);
		b67_phy_write(wl, B67_PHY_AC_AUX_SEL, B67_PHY_AC_AUX_SEL_TSSI);
		sum[step] = 0;
		for (i = 0; i < B67_PHY_AC_TEMP_SAMPS; i++)
			sum[step] += b67_phy_read(wl, B67_PHY_AC_AUX_0013);
	}

	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_temp_back_first); i++) {
		unsigned int j = b67_phy_ac_temp_back_first[i];

		b67_phy_write(wl, b67_phy_ac_temp_regs[j], regs[j]);
	}
	b67_phy_write(wl, 0x073e, 0);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_temp_back); i++) {
		unsigned int j = b67_phy_ac_temp_back[i];

		b67_phy_write(wl, b67_phy_ac_temp_regs[j], regs[j]);
	}
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_temp_radio_back); i++) {
		unsigned int j = b67_phy_ac_temp_radio_back[i];

		b67_radio_write(wl, b67_phy_ac_temp_radio[j], radio[j]);
	}
	b67_radio_set(wl, 0x067, 0x0001);
	b67_radio_clear(wl, 0x066, 0x0001);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
	b67_phy_write(wl, B67_PHY_AC_AUX_SEL, sel);
	b67_phy_write(wl, B67_PHY_AC_AUX_START, start);
	b67_phy_rewrite(wl, 0x040f);
	b67_phy_clear(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
}

// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The BCM4366c0 (802.11 core rev 65, AC-PHY rev 33) on b67: its probe, up
 * and down, in the firmware's order: the core's reset, the microcode and
 * the MAC's init (lmac.c), the PHY's init on the chanspec, the MAC's
 * enable, the temperature; the calibration with the MAC suspended, on the
 * first channel where the driver may transmit; then a watchdog that reads
 * the temperature every tenth second, as the firmware.
 *
 * Frames go through ac_dma.c, at the legacy, HT and VHT rates of the 5 GHz
 * band on 20, 40 and 80 MHz channels, to a station, an access point or a
 * monitor interface; on a radio of 2.4 GHz (its device ID, its DT node's
 * ieee80211-freq-limit, or ac_chanspec) at its CCK, legacy and HT rates on 20
 * and 40 MHz channels. Not seen by any capture: the core's wrapper bits, as
 * b43's AC core reset sets them, and the core's interrupt through the PCIe2
 * core of a chip whose own CPU takes it otherwise.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/of_net.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_beacon.h"
#include "ac_dma.h"
#include "ac_key.h"
#include "ac_radar.h"
#include "b67.h"
#include "dma.h"
#include "lmac.h"
#include "main.h"
#include "phy_ax.h"
#include "radio_20693.h"
#include "tables_phy_ac.h"
#include "tables_phy_ac_2g.h"

#define B67_AC_WATCHDOG_MS	1000
#define B67_AC_UP_TRIES		5	/* One second apart */
#define B67_AC_TEMP_TICKS	10
#define B67_AC_TXERR_TICKS	5	/* In a row with PHY TX errors */
#define B67_AC_RESTARTS		3	/* In a row, at once */
#define B67_AC_HOLD		(60 * HZ)	/* Before the next one */
#define B67_AC_CALM		(300 * HZ)	/* The end of a row */
#define B67_AC_STALL_TICKS	5	/* In a row without a TX status */
#define B67_AC_STALL_RESTART	10	/* Of them: the longest seen was 0.23 s */
#define B67_AC_IRQ_PHY_TXERR	0x00000800	/* As b43's */
#define B67_AC_BEACON_MS	10	/* Until a template is free */
#define B67_AC_POWER_MAX	17	/* dBm, not tested above */
#define B67_AC_POWER_MAX_2G	14	/* B67_PHY_AC_TPC_TARGET_MAX_2G */
#define B67_AC_RNG		0x65a	/* Where rev 130 has B67_MMIO_RNG */
/* The firmware's. With 0 the microcode drops half of the frames as too old */
#define B67_AC_AGING_THRSH	800
#define B67_AC_PHY_TYPE		0x0b
#define B67_AC_PHY_REV		33
#define B67_AC_IRQS		(B67_AC_IRQ_DMA | B67_IRQ_TX_OK | \
				 B67_IRQ_TBTT_INDI)
#define B67_AC_GROUP_MAX	128	/* Frames waiting for a DTIM beacon */
#define B67_AC_FLUSH_US		500000	/* As B67_FLUSH_MS */
#define B67_AC_REKEY_MS		100	/* The longest wait for a new key */
#define B67_AC_RX_FIFO_IRQS	0x5	/* FIFOs 0 and 2 */
/* No 160 MHz frame without a beacon of the AP in this time */
#define B67_AC_160_BEACON	(HZ / 2)

/*
 * The microcode's beamforming block: its address in words at 0x00b0, the
 * slots from 0x38 on, as the chip's own firmware fills them for beamformees
 */
#define B67_AC_SH_TXBF_BLK	0x00b0
#define B67_AC_TXBF_SLOT0	0x38
#define B67_AC_TXBF_SLOT_LEN	0x20
#define B67_AC_TXBF_SLOTS	2	/* No trace has more in use */
/* Of word 0: a report is there. The firmware clears it when a client leaves */
#define B67_AC_TXBF_W0_REPORT	0x0100
/* With the microcode's own 0x001d there is no sounding */
#define B67_AC_TXBF_W4		0x0015
/* Sound with 4 RF cores; the microcode adds their mask, 0x0f00 */
#define B67_AC_TXBF_W5		0x0005
/* With the microcode's own 0x40e5 the client reports for 40 MHz on 80 */
#define B67_AC_TXBF_W6		0x000d

/* The device's state of ac.c: the DMA, the watchdog, the band */
struct b67_ac_dev {
	struct b67_ac_dma *dma;
	struct b67_lmac_rings rings;
	struct wiphy_delayed_work watchdog;
	unsigned int ticks;
	unsigned int txerr_ticks;
	bool rx_dead;		/* A receive FIFO has stopped */
	unsigned int restarts;	/* In a row */
	unsigned long restarted;	/* The last, in jiffies */
	bool held;		/* The next one waits */
	u32 stalls;		/* Of the TX, since the probe */
	u32 rx_uflows;		/* Interrupts that found no posted RX buffer */
	u32 dma_errs;		/* B67_DMAIRQ_ERRORS seen since the probe */
	u32 temp[4];		/* b67_phy_ac_tempsense()'s, the last */
	struct debugfs_u32_array temp_file;
	struct ieee80211_supported_band band_2g;
	struct ieee80211_supported_band band_5g;
	/* Of a station, as wl->mgd of the AX part. Beside one AP at most */
	struct ieee80211_vif *mgd;
	/* The APs', without a gap */
	struct ieee80211_vif *vifs[B67_AC_BSSES];
	/* Those with their beacon on, without a gap */
	struct ieee80211_vif *aps[B67_AC_BSSES];
	struct wiphy_delayed_work beacon;
	spinlock_t pull_lock;		/* A round over mac80211's TX queues */
	/* For after a DTIM beacon, by the BSS's place. Without the mode at 0 */
	struct sk_buff_head group[B67_AC_PLACES];
	unsigned int tbtts;		/* Counted by the interrupts */
	bool mbss_on;			/* The mode for several BSSes */
	unsigned int mbss_tbtt;		/* Of its last beacons */
	bool dtim_next;			/* By its last interrupt */
	unsigned long groups;		/* Places with frames in the FIFO */
	struct b67_ac_mbss mbss;
	unsigned int csa_tbtt;		/* Of the last step of a countdown */
	struct wiphy_work group_work;
	u32 filter;		/* MACCTL's filter bits */
	struct mutex service;	/* The rings, by the IRQ or the watchdog */
	unsigned int irqs;	/* The IRQ thread's runs */
	unsigned int irqs_seen;	/* Of them, at the watchdog's last tick */
	bool irq_on;
	bool cal_due;		/* No calibration since the PHY's init */
	struct ieee80211_sta *bfee[B67_AC_TXBF_SLOTS];	/* In the beam slots */
	struct ieee80211_sta *ps_sta;	/* In object select 7 */
	struct wiphy_work ps_work;
	struct wiphy_delayed_work rekey_work;
	bool up;
	struct b67_ac_radar *radar;	/* With B43_NEXT_B67_DFS */
	/* The channel of a CAC that a restart cut, for cac_work */
	struct cfg80211_chan_def cac_cut;
	struct wiphy_work cac_work;
	/* An AP whose channel had no full CAC: not in aps, nothing is sent */
	bool silent;
	int chan_err;		/* Of the last change of the channel */
	/* With B43_NEXT_B67_160: see b67_ac_tx_160() */
	bool radar_found;	/* By an AP, since the chanspec */
	bool authorized;	/* Of a station, as all below */
	bool cal_160;		/* Calibrated at 160 MHz since the PHY's init */
	u8 bssid[ETH_ALEN];
	unsigned long beacon_rx;	/* The AP's last one, in jiffies */
};

static const struct ieee80211_iface_limit b67_ac_mbss_limits[] = {
	{ .max = B67_AC_BSSES, .types = BIT(NL80211_IFTYPE_AP) },
};

/* A repeater's */
static const struct ieee80211_iface_limit b67_ac_apsta_limits[] = {
	{ .max = 1, .types = BIT(NL80211_IFTYPE_AP) },
	{ .max = 1, .types = BIT(NL80211_IFTYPE_STATION) },
};

/* On one channel, as if_comb[] in ath9k and in mt76's mt7603 */
static const struct ieee80211_iface_combination b67_ac_mbss_comb[] = {
	{
		.limits = b67_ac_mbss_limits,
		.n_limits = ARRAY_SIZE(b67_ac_mbss_limits),
		.max_interfaces = B67_AC_BSSES,
		.num_different_channels = 1,
		.beacon_int_infra_match = true,
		.radar_detect_widths = B67_AC_RADAR_WIDTHS,
	}, {
		/* No radar widths: OpenWrt starts an AP there without a CAC */
		.limits = b67_ac_apsta_limits,
		.n_limits = ARRAY_SIZE(b67_ac_apsta_limits),
		.max_interfaces = 2,
		.num_different_channels = 1,
	},
};

/* What the addresses of two interfaces have in common */
static const u8 b67_ac_addr_mask[ETH_ALEN] = {
	0xff, 0xff, 0xff, 0xff, 0xff, (u8)~(B67_AC_PLACES - 1),
};

static struct ieee80211_rate b67_ac_rates[] = {
	{ .bitrate = 60 }, { .bitrate = 90 }, { .bitrate = 120 },
	{ .bitrate = 180 }, { .bitrate = 240 }, { .bitrate = 360 },
	{ .bitrate = 480 }, { .bitrate = 540 },
};

/* CCK's 1, 2, 5.5 and 11 Mbit/s, then those of b67_ac_rates[] */
static struct ieee80211_rate b67_ac_rates_2g[] = {
	{ .bitrate = 10, .hw_value = B67_CCK_RATE_1MB },
	{ .bitrate = 20, .hw_value = B67_CCK_RATE_2MB,
	  .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 55, .hw_value = B67_CCK_RATE_5MB,
	  .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 110, .hw_value = B67_CCK_RATE_11MB,
	  .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 60, .hw_value = B67_OFDM_RATE_6MB },
	{ .bitrate = 90, .hw_value = B67_OFDM_RATE_9MB },
	{ .bitrate = 120, .hw_value = B67_OFDM_RATE_12MB },
	{ .bitrate = 180, .hw_value = B67_OFDM_RATE_18MB },
	{ .bitrate = 240, .hw_value = B67_OFDM_RATE_24MB },
	{ .bitrate = 360, .hw_value = B67_OFDM_RATE_36MB },
	{ .bitrate = 480, .hw_value = B67_OFDM_RATE_48MB },
	{ .bitrate = 540, .hw_value = B67_OFDM_RATE_54MB },
};

static ushort modparam_ac_chanspec[2];
module_param_array_named(ac_chanspec, modparam_ac_chanspec, ushort, NULL,
			 0444);
MODULE_PARM_DESC(ac_chanspec, "BCM4366c0: the first chanspec of each bus, and with it its band: 0x1001 to 0x100c for 2.4 GHz (default: the first channel of the band that the board's device ID and ieee80211-freq-limit leave; 0xd024, 36/20, when they leave both)");

static bool modparam_ac_txbf = true;
module_param_named(ac_txbf, modparam_ac_txbf, bool, 0444);
MODULE_PARM_DESC(ac_txbf, "BCM4366c0: beamform to two VHT beamformees, if the VASIP files are there (default on)");

static bool modparam_ac_mbss;
module_param_named(ac_mbss, modparam_ac_mbss, bool, 0444);
MODULE_PARM_DESC(ac_mbss, "BCM4366c0: up to four access points on a radio, or one and a station, whose addresses differ in the low 3 bits only; no radar detection beside a station (default off)");

/*
 * 160 MHz only for one interface: b67_ac_tx_160() has the rules of an AP or of
 * a station, not of both
 */
static bool b67_ac_may_160(void)
{
	return IS_ENABLED(CONFIG_B43_NEXT_B67_160) && !modparam_ac_mbss;
}

static bool b67_ac_20mhz(u16 chanspec)
{
	return (chanspec & 0x3800) == 0x1000;
}

/*
 * The PHY's reset at the width of @chanspec. Some registers take their
 * value for the width only here, and no init writes them (0x06d0, 0x0273).
 */
static void b67_ac_phy_reset(struct bcmn_device *core, u16 chanspec)
{
	b67_ioctl_maskset(core, ~(B67_BCMA_IOCTL_PHY_BW | B67_IOCTL_BW_160),
			  b67_phy_ax_ioctl_bw(chanspec) |
			  B67_BCMA_IOCTL_PHY_RESET | BCMN_IOCTL_FGC);
	b67_ioctl_maskset(core, ~(B67_BCMA_IOCTL_PHY_RESET |
				  B67_BCMA_IOCTL_PHY_CLKEN | BCMN_IOCTL_FGC), 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);
}

/*
 * mac80211's TX power, which has the limit of the primary channel. At 160 MHz
 * 52 to 64 can have a lower one: then that one for all.
 */
static int b67_ac_power(struct b67_wl *wl)
{
	const struct cfg80211_chan_def *def = &wl->hw->conf.chandef;
	int power = wl->hw->conf.power_level;
	struct ieee80211_channel *ch;
	int ofs;

	if (def->width != NL80211_CHAN_WIDTH_160)
		return power;
	for (ofs = -70; ofs <= 70; ofs += 20) {
		ch = ieee80211_get_channel(wl->hw->wiphy,
					   def->center_freq1 + ofs);
		if (ch)
			power = min(power, ch->max_power);
	}
	return power;
}

/*
 * The core out of reset with the PHY's clock, as b43's AC core reset. Before
 * it the chip's memory: with that core in reset, the receive DMA takes its
 * descriptors but never writes a frame.
 */
static int b67_ac_core_up(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	struct bcmn_device *mem = bcmn_find_core(core->bus, BCMN_CORE_SYS_MEM);
	u16 rev, id;
	u32 tmp;
	int err;

	if (!mem)
		return -ENODEV;
	if (!bcmn_core_is_enabled(mem)) {
		err = bcmn_core_enable(mem, 0);
		if (err)
			return err;
	}
	err = bcmn_core_reset(core, B67_BCMA_IOCTL_PHY_CLKEN, 0);
	if (err)
		return err;
	b67_ioctl_maskset(core, ~0, B67_IOCTL_DAC_LOW);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_CLKEN, 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);
	bcmn_core_set_clockmode(core, BCMN_CLKMODE_FAST);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if (!(tmp & BCMN_CLKCTLST_HAVEHT)) {
		dev_err(&core->dev, "no HT clock: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}
	b67_ac_phy_reset(core, wl->chanspec);
	/* G mode for 2.4 GHz; MACCTL's bit 31 reads it back (trace A) */
	if (b67_chanspec_2g(wl->chanspec))
		b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_GMODE);

	tmp = b67_read16(wl, B67_MMIO_PHY_VER);
	if (((tmp >> 8) & 0xf) != B67_AC_PHY_TYPE ||
	    (tmp & 0xff) != B67_AC_PHY_REV) {
		dev_err(&core->dev, "PHY version 0x%04x, not an AC-PHY rev %u\n",
			tmp, B67_AC_PHY_REV);
		return -ENODEV;
	}
	rev = b67_radio_read(wl, B67_RADIO_20693_REV);
	id = b67_radio_read(wl, B67_RADIO_20693_ID);
	if (id != B67_RADIO_20693_ID_20693 || rev != B67_RADIO_20693_REV_21) {
		dev_err(&core->dev, "radio 0x%04x rev 0x%02x, not 0x03eb rev 0x21\n",
			id, rev);
		return -ENODEV;
	}
	wl->state = B67_STATE_CLOCKED;
	return 0;
}

/* With the MAC suspended, as the firmware does */
static int b67_ac_tempsense(struct b67_wl *wl)
{
	int err = b67_lmac_suspend(wl);

	if (err)
		return err;
	b67_phy_ac_tempsense(wl, wl->ac_dev->temp);
	b67_lmac_resume(wl);
	return 0;
}

/*
 * With the MAC suspended, after the RX cores of rxchain in a suspend of
 * their own (as the firmware on the RT-AC86U)
 */
static int b67_ac_calibrate(struct b67_wl *wl)
{
	int err = b67_lmac_suspend(wl);

	if (err)
		return err;
	b67_phy_ac_cal_rxcores(wl);
	b67_lmac_resume(wl);
	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	err = b67_phy_ac_calibrate(wl);
	wl->ac_dev->cal_due = err;
	b67_phy_ac_tpc_hold(wl);
	if (b67_phy_ac_160(wl->ac.chanspec))
		WRITE_ONCE(wl->ac_dev->cal_160, !err);
	b67_lmac_resume(wl);
	b67_ac_radar_drop(wl->ac_dev->radar);
	return err;
}

/*
 * Whether a frame may be 160 MHz wide, and so on the radar channels 52 to 64
 * too. An AP detects radar itself: not from a radar on, nor while it announces
 * a switch. For a station its AP does: so only while the AP's beacons come,
 * and only once it has let the station in.
 */
bool b67_ac_tx_160(struct b67_wl *wl)
{
	const struct b67_ac_dev *m = wl->ac_dev;
	const struct ieee80211_vif *ap;
	unsigned int i;

	if (!IS_ENABLED(CONFIG_B43_NEXT_B67_160) ||
	    !b67_phy_ac_160(wl->chanspec) || !READ_ONCE(m->cal_160))
		return false;
	for (i = 0; i < B67_AC_BSSES; i++) {
		ap = READ_ONCE(m->aps[i]);
		if (ap && READ_ONCE(ap->bss_conf.csa_active))
			return false;
	}
	if (READ_ONCE(m->aps[0]))
		return !READ_ONCE(m->radar_found);
	return READ_ONCE(m->authorized) &&
	       time_before(jiffies, READ_ONCE(m->beacon_rx) + B67_AC_160_BEACON);
}

/*
 * A radar: the frames stay in the lower 80 MHz from now on, 36 to 48. hostapd
 * then announces the switch to another channel.
 */
void b67_ac_radar_found(struct b67_wl *wl)
{
	WRITE_ONCE(wl->ac_dev->radar_found, true);
	ieee80211_radar_detected(wl->hw, NULL);
}

/*
 * No 160 MHz frame before the next beacon: the time of the last one can be of
 * another AP, or 0
 */
static void b67_ac_beacon_forget(struct b67_ac_dev *m)
{
	WRITE_ONCE(m->beacon_rx, jiffies - B67_AC_160_BEACON);
}

/* In the IRQ thread */
void b67_ac_rx_beacon(struct b67_wl *wl, const u8 *bssid)
{
	struct b67_ac_dev *m = wl->ac_dev;

	if (ether_addr_equal(bssid, m->bssid))
		WRITE_ONCE(m->beacon_rx, jiffies);
}

/*
 * In the mode for several BSSes DTIM_TBTT comes before a DTIM beacon and
 * TBTT_INDI before the others, both 5 ms before it (read in a trace)
 */
static u32 b67_ac_irqs(const struct b67_ac_dev *m)
{
	return B67_AC_IRQS | (READ_ONCE(m->mbss_on) ? B67_IRQ_DTIM_TBTT : 0);
}

static irqreturn_t b67_ac_irq(int irq, void *data)
{
	struct b67_wl *wl = data;
	u32 reason;

	if (!READ_ONCE(wl->ac_dev->irq_on))
		return IRQ_NONE;
	reason = b67_read32(wl, B67_MMIO_GEN_IRQ_REASON);
	/* All ones: the chip does not answer. The watchdog restarts it */
	if (reason == U32_MAX || !(reason & b67_ac_irqs(wl->ac_dev)))
		return IRQ_NONE;
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	return IRQ_WAKE_THREAD;
}

/*
 * As the firmware: GEN_IRQ_REASON, then the receive FIFOs' DMA statuses
 * that DMAINT stands for, each acknowledged, then their frames; TXS, the TX
 * statuses
 */
static irqreturn_t b67_ac_irq_thread(int irq, void *data)
{
	struct b67_wl *wl = data;
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int f;
	u32 reason, st;

	reason = b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) & b67_ac_irqs(m);
	if (reason & B67_AC_IRQ_DMA) {
		for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++) {
			if (!(B67_AC_RX_FIFO_IRQS & BIT(f)))
				continue;
			st = b67_read32(wl, B67_MMIO_DMA0_REASON + 8 * f);
			if (!st || st == U32_MAX)
				continue;
			/* The errors stay for b67_ac_dma_errors() */
			b67_write32(wl, B67_MMIO_DMA0_REASON + 8 * f,
				    st & ~B67_DMAIRQ_ERRORS);
			if (st & B67_DMAIRQ_RDESC_UFLOW)
				m->rx_uflows++;
		}
	}
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, reason);
	mutex_lock(&m->service);
	WRITE_ONCE(m->irqs, m->irqs + 1);
	if (reason & B67_AC_IRQ_DMA)
		b67_ac_dma_rx(m->dma);
	if (reason & B67_IRQ_TX_OK)
		b67_ac_dma_txstatus(m->dma);
	mutex_unlock(&m->service);
	if (reason & (B67_IRQ_TBTT_INDI | B67_IRQ_DTIM_TBTT)) {
		/* With both this comes late, and the next one is not known */
		WRITE_ONCE(m->dtim_next, !(reason & B67_IRQ_TBTT_INDI));
		WRITE_ONCE(m->tbtts, m->tbtts + 1);
		if (READ_ONCE(m->mbss_on))
			wiphy_delayed_work_queue(wl->hw->wiphy, &m->beacon, 0);
		else if (!skb_queue_empty(&m->group[0]))
			wiphy_work_queue(wl->hw->wiphy, &m->group_work);
	}
	if (reason & B67_IRQ_TX_OK && READ_ONCE(m->groups))
		wiphy_work_queue(wl->hw->wiphy, &m->group_work);
	if (READ_ONCE(m->irq_on))
		b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, b67_ac_irqs(m));
	return IRQ_HANDLED;
}

static int b67_ac_irq_on(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	int err;

	err = request_threaded_irq(core->irq, b67_ac_irq, b67_ac_irq_thread,
				   IRQF_SHARED, KBUILD_MODNAME, wl);
	if (err)
		return err;
	err = bcmn_host_pci_irq_ctl(core->bus, core, true);
	if (err) {
		free_irq(core->irq, wl);
		return err;
	}
	WRITE_ONCE(wl->ac_dev->irq_on, true);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, B67_AC_IRQS);
	return 0;
}

static void b67_ac_irq_off(struct b67_wl *wl)
{
	WRITE_ONCE(wl->ac_dev->irq_on, false);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	bcmn_host_pci_irq_ctl(wl->core->bus, wl->core, false);
	free_irq(wl->core->irq, wl);
}

static void b67_ac_filter_write(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_FILTER,
		      wl->ac_dev->filter);
}

/*
 * The radar poll: while an AP is on a DFS chanspec where the init armed the
 * detector, but not in its scans of other channels. The firmware polls only
 * on DFS chanspecs too (askey-rtv1907 efw-sweep 12-15 and 17: armed, no poll).
 */
static void b67_ac_radar_check(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;

	b67_ac_radar_poll_on(m->radar, m->up && m->vifs[0] &&
			     !(wl->hw->conf.flags & IEEE80211_CONF_OFFCHANNEL) &&
			     b67_phy_ac_radar_known(wl->ac.chanspec));
}

static int b67_ac_up(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	int err;
	u8 ac;

	err = b67_ac_core_up(wl);
	if (!err)
		err = b67_ac_dma_start(m->dma, &m->rings);
	if (err)
		goto fail_core;
	err = b67_lmac_up(wl, &m->rings);
	if (err)
		goto fail;
	wl->ac.ucode_patch = b67_shm_read16(wl, B67_SHM_SHARED,
					    B67_SHM_SH_UCODEPATCH);
	/*
	 * As b67_coreinit(). Without it the RF cores leave the receive state
	 * at a table access after a tone.
	 */
	b67_ioctl_maskset(wl->core, ~0, B67_BCMA_IOCTL_MACPHYCLKEN);
	/* As a switch. The microcode refuses frames for another chanspec */
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, wl->chanspec);
	/* Again: the first, just after the core's reset, can miss the width */
	b67_ac_phy_reset(wl->core, wl->chanspec);
	err = b67_phy_ac_init_chanspec(wl, wl->chanspec);
	if (!err && b67_phy_ac_160(wl->chanspec))
		err = b67_phy_ac_idle_tssi_160(wl);
	if (err)
		goto fail;
	wl->ac.chanspec = wl->chanspec;
	b67_phy_ac_set_power(wl, b67_ac_power(wl));
	b67_phy_ac_tpc_start_target(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_AGING_THRSH,
			B67_AC_AGING_THRSH);
	if (!wl->mac_held)
		b67_lmac_enable(wl);
	/* The calibration comes with the channel: b67_ac_config_chan() */
	m->cal_due = true;
	m->cal_160 = false;
	err = b67_ac_tempsense(wl);
	if (!err)
		err = b67_ac_irq_on(wl);
	if (err)
		goto fail;
	b67_ac_filter_write(wl);
	m->up = true;
	b67_ac_radar_check(wl);
	m->ticks = 0;
	m->txerr_ticks = 0;
	m->rx_dead = false;
	/* The frames that waited for a TX status before a down or a hang */
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++)
		b67_ac_tx_pull(wl, ac);
	wiphy_delayed_work_queue(wl->hw->wiphy, &m->watchdog,
				 msecs_to_jiffies(B67_AC_WATCHDOG_MS));
	dev_info(&wl->core->dev, "up on chanspec 0x%04x, microcode %u.%u, temperature sums %u %u %u %u\n",
		 wl->chanspec,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 wl->ac.ucode_patch, m->temp[0], m->temp[1],
		 m->temp[2], m->temp[3]);
	return 0;

fail:
	b67_lmac_stop(wl);
fail_core:
	bcmn_core_disable(wl->core, 0);
	b67_ac_dma_stop(m->dma);
	wl->state = 0;
	return err;
}

/*
 * Object select 7 names the station whose frames the microcode gives back
 * suppressed (reason 1) instead of sending them, as the chip's firmware uses
 * it (trace I): one station at a time, from its sleep until its frames are
 * back. Word 0 has the address's first four bytes, word 1 the last two and
 * B67_PMQ_STA_ON; both 0 to end it.
 */
static void b67_ac_ps_name(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	u32 lo = 0, hi = 0;

	if (sta) {
		lo = get_unaligned_le32(&sta->addr[0]);
		hi = get_unaligned_le16(&sta->addr[4]) | B67_PMQ_STA_ON << 16;
	}
	b67_shm_write32(wl, B67_SHM_PMQ_STA, 0, lo);
	b67_shm_write32(wl, B67_SHM_PMQ_STA, 1, hi);
	wl->ac_dev->ps_sta = sta;
}

/* A station that sleeps with frames in the FIFOs, for select 7 */
static void b67_ac_ps_find(void *data, struct ieee80211_sta *sta)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	struct b67_wl *wl = data;
	struct b67_ac_dev *m = wl->ac_dev;

	if (!m->ps_sta && READ_ONCE(s->asleep) &&
	    b67_ac_dma_sta_queued(m->dma, sta))
		b67_ac_ps_name(wl, sta);
}

/*
 * In the wiphy work, as every other write to the shared memory's registers:
 * select 7 ends when its station is awake or has no frame left in the FIFOs,
 * then names the next one that needs it
 */
static void b67_ac_ps_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev, ps_work);
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	struct b67_wl *wl = hw->priv;
	struct ieee80211_sta *sta = m->ps_sta;

	if (!m->up)
		return;
	if (sta && (!READ_ONCE(((struct b67_ac_sta *)sta->drv_priv)->asleep) ||
		    !b67_ac_dma_sta_queued(m->dma, sta)))
		b67_ac_ps_name(wl, NULL);
	if (!m->ps_sta)
		ieee80211_iterate_stations_mtx(hw, b67_ac_ps_find, wl);
}

/* In any context */
void b67_ac_ps_kick(struct b67_wl *wl)
{
	wiphy_work_queue(wl->hw->wiphy, &wl->ac_dev->ps_work);
}

/* After a down the frames are gone with the rings: these too */
static void b67_ac_ps_purge(void *data, struct ieee80211_sta *sta)
{
	struct b67_wl *wl = data;

	ieee80211_purge_tx_queue(wl->hw,
				 &((struct b67_ac_sta *)sta->drv_priv)->held);
}

static void b67_ac_group_purge(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < B67_AC_PLACES; i++)
		ieee80211_purge_tx_queue(wl->hw, &wl->ac_dev->group[i]);
}

static void b67_ac_down(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int i;

	if (!m->up)
		return;
	m->up = false;
	/* A stop of the AP meanwhile is missed. A restart tells of a running one */
	memset(m->aps, 0, sizeof(m->aps));
	WRITE_ONCE(m->silent, false);
	WRITE_ONCE(m->mbss_on, false);
	/* A sender on another CPU may have seen m->up, as ath10k_drain_tx() */
	synchronize_net();
	b67_ac_radar_check(wl);
	wiphy_delayed_work_cancel(wl->hw->wiphy, &m->watchdog);
	wiphy_delayed_work_cancel(wl->hw->wiphy, &m->beacon);
	wiphy_work_cancel(wl->hw->wiphy, &m->ps_work);
	wiphy_delayed_work_cancel(wl->hw->wiphy, &m->rekey_work);
	b67_ac_irq_off(wl);
	wiphy_work_cancel(wl->hw->wiphy, &m->group_work);
	b67_ac_group_purge(wl);
	WRITE_ONCE(m->groups, 0);
	b67_lmac_stop(wl);
	b67_ac_key_wipe(wl);
	/* The core's reset leaves the radio on, which disturbs another radio */
	b67_radio_20693_off(wl);
	bcmn_core_disable(wl->core, 0);
	b67_ac_dma_stop(m->dma);
	wl->state = 0;
	/* A restart authorizes the beamformees again */
	for (i = 0; i < B67_AC_TXBF_SLOTS; i++) {
		if (m->bfee[i])
			WRITE_ONCE(((struct b67_ac_sta *)m->bfee[i]->drv_priv)->beam, 0);
		m->bfee[i] = NULL;
	}
	m->ps_sta = NULL;
	WRITE_ONCE(m->authorized, false);
	b67_ac_beacon_forget(m);
	ieee80211_iterate_stations_mtx(wl->hw, b67_ac_ps_purge, wl);
}

/*
 * A workaround while the core's interrupt is not known to reach the host
 * (docs/b67-4366c0.md): frames waiting a whole tick without an IRQ are
 * taken here, once a second, with a warning. Not a mode to run in.
 */
static void b67_ac_irq_missed(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int irqs = READ_ONCE(m->irqs);

	if (irqs == m->irqs_seen && b67_ac_dma_pending(m->dma)) {
		dev_warn_once(&wl->core->dev,
			      "frames waiting without an interrupt, taken by the watchdog\n");
		mutex_lock(&m->service);
		b67_ac_dma_rx(m->dma);
		b67_ac_dma_txstatus(m->dma);
		mutex_unlock(&m->service);
	}
	m->irqs_seen = irqs;
}

/* With a TX power loop that has no TSSI, a low gain instead. Logged once */
static void b67_ac_tpc_watch(struct b67_wl *wl)
{
	if (wl->ac.tpc_lost || b67_phy_ac_tpc_check(wl))
		return;
	dev_err(&wl->core->dev, "a TX power loop has no TSSI: loops off, low fixed gain\n");
	if (b67_lmac_suspend(wl))
		return;
	b67_phy_ac_tpc_hold(wl);
	b67_lmac_resume(wl);
}

/*
 * A receive FIFO can stop for good, and only the chip's restart helps. With
 * FIFO 2 stopped, the AP keeps its clients, but the MAC acknowledges no
 * management frame, so no new client gets in.
 */
static void b67_ac_rx_watch(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;

	mutex_lock(&m->service);
	m->rx_dead = b67_ac_dma_rx_dead(m->dma);
	mutex_unlock(&m->service);
}

/* Each error bit of the FIFOs' DMA engines is logged once */
static void b67_ac_dma_errors(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int f;
	u32 st;

	for (f = 0; f <= B67_AC_TX_GROUP; f++) {
		st = b67_read32(wl, B67_MMIO_DMA0_REASON + 8 * f);
		if (st == U32_MAX)
			return;
		st &= B67_DMAIRQ_ERRORS;
		if (st & ~m->dma_errs)
			dev_err(&wl->core->dev, "DMA errors 0x%08x of FIFO %u\n",
				st, f);
		m->dma_errs |= st;
	}
}

static void b67_ac_count_asleep(void *data, struct ieee80211_sta *sta)
{
	unsigned int *n = data;

	*n += b67_ac_sta_asleep(sta);
}

/*
 * A TX stall: counted once, with what may tell its cause. Returns whether it
 * lasts so long that only a restart helps.
 */
static bool b67_ac_tx_watch(struct b67_wl *wl)
{
	/* Three lines a minute */
	static DEFINE_RATELIMIT_STATE(rs, 60 * HZ, 3);
	struct b67_ac_dev *m = wl->ac_dev;
	/* The wait for a beacon is well under B67_AC_STALL_TICKS */
	const bool beacons = m->aps[0] && m->aps[0]->bss_conf.beacon_int <= 1000;
	unsigned int asleep = 0;
	struct b67_ac_stall s;

	b67_ac_dma_stall(m->dma, beacons, &s);
	if (s.ticks != B67_AC_STALL_TICKS)
		return s.ticks >= B67_AC_STALL_RESTART;
	m->stalls++;
	if (!__ratelimit(&rs))
		return false;
	ieee80211_iterate_stations_mtx(wl->hw, b67_ac_count_asleep, &asleep);
	dev_err(&wl->core->dev, "TX stall %u: FIFO %u without a TX status for %u s, head %u, tail %u (frame control 0x%04x), AQM at %u; interrupt reason 0x%08x, MACCTL 0x%08x, state 0x%04x; %u stations asleep, select 7 %s\n",
		m->stalls, s.fifo, s.ticks, s.head, s.tail, s.fc, s.aqm,
		b67_read32(wl, B67_MMIO_GEN_IRQ_REASON),
		b67_read32(wl, B67_MMIO_MACCTL), wl->state, asleep,
		m->ps_sta ? "on" : "off");
	return false;
}

/*
 * Whether only a new up helps: the main PSM's watchdog (as on rev 130), PHY
 * TX errors that do not end, or an operation that failed and left the MAC
 * suspended or the PHY's state faulted
 */
static bool b67_ac_hung(struct b67_wl *wl)
{
	const u32 reason = b67_read32(wl, B67_MMIO_GEN_IRQ_REASON);
	struct b67_ac_dev *m = wl->ac_dev;

	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_AC_IRQ_PHY_TXERR);
	if (reason & B67_AC_IRQ_PHY_TXERR)
		m->txerr_ticks++;
	else
		m->txerr_ticks = 0;
	return reason & B67_IRQ_TIMER0 ||
	       m->txerr_ticks >= B67_AC_TXERR_TICKS ||
	       m->rx_dead ||
	       !(wl->state & B67_STATE_MAC_EN) ||
	       wl->state & B67_STATE_FAULTED;
}

/*
 * Whether a restart may come now. A fault that restarts do not cure must not
 * fill the log: from the fourth in a row on each waits, twice as long as the
 * one before, from one minute to 32.
 */
static bool b67_ac_restart_due(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned long next = m->restarted;

	if (m->restarts >= B67_AC_RESTARTS)
		next += B67_AC_HOLD << min(m->restarts - B67_AC_RESTARTS, 5);
	if (m->restarts && time_before(jiffies, next)) {
		if (!m->held)
			dev_err(&wl->core->dev, "restart %u in a row held for %u s\n",
				m->restarts + 1,
				jiffies_to_msecs(next - jiffies) / 1000);
		m->held = true;
		return false;
	}
	if (time_after(jiffies, next + B67_AC_CALM))
		m->restarts = 0;
	m->restarts++;
	m->restarted = jiffies;
	m->held = false;
	return true;
}

/* An AP without beacons on a radar channel */
static bool b67_ac_in_cac(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;

	return IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) && m->vifs[0] &&
	       !m->aps[0] &&
	       cfg80211_chandef_dfs_required(wl->hw->wiphy,
					     &wl->hw->conf.chandef,
					     NL80211_IFTYPE_AP) > 0;
}

/* A radar channel without a full CAC: a restart cut it, or it is closed */
static bool b67_ac_no_cac(struct b67_wl *wl)
{
	const struct cfg80211_chan_def *def = &wl->hw->conf.chandef;

	return IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) &&
	       cfg80211_chandef_dfs_required(wl->hw->wiphy, def,
					     NL80211_IFTYPE_AP) > 0 &&
	       (cfg80211_chandef_identical(def, &wl->ac_dev->cac_cut) ||
		!cfg80211_reg_can_beacon(wl->hw->wiphy,
					 &wl->hw->conf.chandef,
					 NL80211_IFTYPE_AP));
}

static void b67_ac_watchdog(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev,
					    watchdog.work);
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	struct b67_wl *wl = hw->priv;
	bool stalled;

	if (!m->up)
		return;
	if (++m->ticks % B67_AC_TEMP_TICKS == 0)
		b67_ac_tempsense(wl);
	b67_ac_irq_missed(wl);
	b67_ac_dma_errors(wl);
	b67_ac_rx_watch(wl);
	b67_ac_tpc_watch(wl);
	stalled = b67_ac_tx_watch(wl);
	if ((b67_ac_hung(wl) || stalled) && b67_ac_restart_due(wl)) {
		dev_err(&wl->core->dev, "restart: interrupt reason 0x%08x, state 0x%04x, PHY TX errors for %u s%s%s\n",
			b67_read32(wl, B67_MMIO_GEN_IRQ_REASON), wl->state,
			m->txerr_ticks,
			m->rx_dead ? ", RX FIFO stopped" : "",
			stalled ? ", TX stall" : "");
		if (b67_ac_in_cac(wl))
			m->cac_cut = hw->conf.chandef;
		/* mac80211's start comes after this work, with the rest of it */
		ieee80211_restart_hw(hw);
		b67_ac_down(wl);
		wl->mac_held = true;
		return;
	}
	wiphy_delayed_work_queue(wiphy, &m->watchdog,
				 msecs_to_jiffies(B67_AC_WATCHDOG_MS));
}

/*
 * The next frame of @q to the group FIFO, the @last one for this beacon or not:
 * whether there was one and it is in
 */
static bool b67_ac_group_post(struct ieee80211_hw *hw, struct sk_buff_head *q,
			      bool last)
{
	struct sk_buff *skb = skb_dequeue(q);
	struct b67_wl *wl = hw->priv;
	struct ieee80211_hdr *hdr;

	if (!skb)
		return false;
	hdr = (void *)skb->data;
	if (!last && !skb_queue_empty(q))
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	if (b67_ac_dma_tx(wl->ac_dev->dma, NULL, skb, true, false)) {
		ieee80211_free_txskb(hw, skb);
		return false;
	}
	return true;
}

/* How many access points have their beacon on */
static unsigned int b67_ac_aps(const struct b67_ac_dev *m)
{
	unsigned int n = 0;

	while (n < B67_AC_BSSES && m->aps[n])
		n++;
	return n;
}

/* Of the mode for several BSSes: the group frames of a DTIM beacon are out */
static void b67_ac_mbss_group_done(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;

	if (!m->groups || !b67_ac_dma_group_empty(m->dma))
		return;
	b67_ac_mbss_cookies_clear(wl, m->groups);
	WRITE_ONCE(m->groups, 0);
}

/*
 * Of the mode for several BSSes, before a DTIM beacon: the group frames of all
 * BSSes go to the one FIFO. After the beacon the microcode sends those of the
 * BSSes whose bit is set, up to the ID of the last one. A trace shows it with
 * one frame a BSS, "the last one" is from the AX part (b67_groups()). The BSSes
 * take turns, as in mt76x02_enqueue_buffered_bc(): a client that gets no frame
 * soon after the beacon goes to sleep again. Each BSS has the same part of the
 * FIFO. What is left waits for the next DTIM beacon.
 */
static void b67_ac_mbss_group(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	u16 last[B67_AC_PLACES];
	unsigned long places = 0;
	unsigned int i, n, left, place;

	b67_ac_mbss_group_done(wl);
	/* Some of the DTIM beacon before are still there: they go first */
	if (m->groups)
		return;
	n = b67_ac_aps(m);
	left = n ? B67_AC_TX_RING / n : 0;
	while (left--) {
		for (i = 0; i < n; i++) {
			place = b67_ac_place(m->aps[i]);
			if (!b67_ac_group_post(wl->hw, &m->group[place], !left))
				continue;
			last[place] = b67_ac_dma_group_last(m->dma);
			places |= BIT(place);
		}
	}
	for_each_set_bit(place, &places, B67_AC_PLACES)
		b67_ac_mbss_cookie(wl, place, last[place]);
	b67_ac_mbss_groups(wl, places);
	WRITE_ONCE(m->groups, places);
}

/*
 * After a beacon. The microcode sends the frames of the group FIFO after the
 * next beacon, DTIM or not. So they go there only when the next one is a DTIM
 * beacon, and only when the FIFO is empty. In the mode for several BSSes after
 * a TX status.
 */
static void b67_ac_group_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev,
					    group_work);
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);

	if (!m->up)
		return;
	if (m->mbss_on) {
		b67_ac_mbss_group_done(hw->priv);
		return;
	}
	if (b67_ac_beacon_dtim_next(hw->priv) && b67_ac_dma_group_empty(m->dma))
		while (!skb_queue_empty(&m->group[0]))
			b67_ac_group_post(hw, &m->group[0], false);
}

static void b67_ac_beacon_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev,
					    beacon.work);
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	struct b67_wl *wl = hw->priv;
	unsigned int tbtts = READ_ONCE(m->tbtts);

	if (!m->up || !m->aps[0])
		return;
	if (m->mbss_on) {
		/* Once, in the time before a TBTT: also set_tim comes here */
		if (m->mbss_tbtt == tbtts)
			return;
		m->mbss_tbtt = tbtts;
		b67_ac_mbss_beacons(wl, m->aps);
		if (READ_ONCE(m->dtim_next))
			b67_ac_mbss_group(wl);
		return;
	}
	if (!m->aps[0]->bss_conf.csa_active) {
		if (b67_ac_beacon_update(wl, m->aps[0]))
			return;
	} else if (m->csa_tbtt != tbtts) {
		/* Each update counts down: one per beacon, also with set_tim */
		m->csa_tbtt = tbtts;
		if (ieee80211_beacon_cntdwn_is_complete(m->aps[0], 0)) {
			ieee80211_csa_finish(m->aps[0], 0);
			return;
		}
		b67_ac_beacon_update(wl, m->aps[0]);
	}
	wiphy_delayed_work_queue(wiphy, &m->beacon,
				 msecs_to_jiffies(B67_AC_BEACON_MS));
}

/*
 * The own address, for which the microcode acknowledges. Not in a CAC: nothing
 * may go out there. Other APs' and a station's beside an AP have no row
 * (b67_ac_mbss_addr()).
 */
static void b67_ac_self_write(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	struct ieee80211_vif *vif = m->vifs[0];

	/* Without a beacon the mode is off, and with it a second address */
	if (m->mgd && !m->aps[0])
		vif = m->mgd;
	if (vif != m->mgd && b67_ac_in_cac(wl))
		b67_amt_write(wl, B67_AMT_SELF, NULL, 0);
	else
		b67_amt_write(wl, B67_AMT_SELF, vif->addr, B67_AMT_F_SELF);
}

/*
 * A chanspec change: a switch where the PHY has one, an init otherwise. An
 * init also where it arms the radar detector: the firmware arms it in an
 * up's init, and its switches arm nothing (phy_ac.c). To 160 MHz a station
 * switches, as the firmware does.
 */
static int b67_ac_set_chanspec(struct b67_wl *wl, u16 chanspec)
{
	bool init;
	int err;

	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	wl->chanspec = chanspec;
	WRITE_ONCE(wl->ac_dev->radar_found, false);
	/*
	 * After 160 MHz a switch is enough for a scan's visit. An init leaves
	 * nothing of it on the channel to stay on.
	 */
	if ((b67_phy_ac_radar_known(chanspec) &&
	     (!b67_phy_ac_160(chanspec) || wl->ac_dev->vifs[0])) ||
	    (wl->ac.was_160 && !b67_phy_ac_160(chanspec) &&
	     !(wl->hw->conf.flags & IEEE80211_CONF_OFFCHANNEL)))
		err = -EOPNOTSUPP;
	else
		err = b67_phy_ac_switch_chanspec(wl, chanspec);
	init = err == -EOPNOTSUPP;
	if (init) {
		b67_ac_phy_reset(wl->core, chanspec);
		err = b67_phy_ac_init_chanspec(wl, chanspec);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, chanspec);
		/* The init lets the microcode answer probe requests again */
		if (wl->ac_dev->mbss_on)
			b67_ac_mbss_no_probe_resp(wl);
		/* The init clears it. Without it no beacon of the AP comes */
		if (!is_zero_ether_addr(wl->ac_dev->bssid))
			b67_amt_write(wl, B67_AMT_BSSID, wl->ac_dev->bssid,
				      B67_AMT_F_BSSID_STA);
		wl->ac_dev->cal_due = true;
		wl->ac_dev->cal_160 = false;
		/* The init clears the interrupt mask */
		if (READ_ONCE(wl->ac_dev->irq_on))
			b67_write32(wl, B67_MMIO_GEN_IRQ_MASK,
				    b67_ac_irqs(wl->ac_dev));
	}
	if (!err && b67_phy_ac_160(chanspec))
		err = b67_phy_ac_idle_tssi_160(wl);
	if (!err) {
		wl->ac.chanspec = chanspec;
		b67_phy_ac_set_power(wl, b67_ac_power(wl));
		/* A switch starts them where they were */
		if (init)
			b67_phy_ac_tpc_start_target(wl);
		b67_ac_beacon_chan(wl, wl->ac_dev->aps[0] ?
				       &wl->ac_dev->aps[0]->bss_conf : NULL);
	}
	if (wl->ac_dev->vifs[0] || wl->ac_dev->mgd)
		b67_ac_self_write(wl);
	b67_lmac_resume(wl);
	return err;
}

static int b67_ac_set_power(struct b67_wl *wl)
{
	int err = b67_lmac_suspend(wl);

	if (err)
		return err;
	b67_phy_ac_set_power(wl, b67_ac_power(wl));
	b67_phy_ac_tpc_start_target(wl);
	b67_lmac_resume(wl);
	return 0;
}

/*
 * A client can count a frame with the old key after it has its new one, and
 * then drops all frames as replays until the next key (iwlwifi does). So the
 * last one goes out well before: a station gets no data from message 1 of a
 * new handshake on, and message 3 waits until its frames have left the FIFOs.
 */
static void b67_ac_rekey_start(struct b67_wl *wl, struct ieee80211_sta *sta,
			       struct sk_buff *skb)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	const u8 *eapol;

	if (!(IEEE80211_SKB_CB(skb)->control.flags &
	      IEEE80211_TX_CTRL_PORT_CTRL_PROTO) || !READ_ONCE(s->ptk))
		return;
	eapol = skb->data + ieee80211_get_hdrlen_from_skb(skb) +
		IEEE80211_CCMP_HDR_LEN + sizeof(rfc1042_header) + 2;
	/* An EAPOL-Key frame, its key type pairwise */
	if (eapol + 7 > skb_tail_pointer(skb) || eapol[1] != 3 ||
	    !(eapol[6] & BIT(3)))
		return;
	WRITE_ONCE(s->rekey,
		   (jiffies + msecs_to_jiffies(B67_AC_REKEY_MS)) | 1);
	wiphy_delayed_work_queue(wl->hw->wiphy, &wl->ac_dev->rekey_work, 1);
}

static bool b67_ac_rekey_wait(struct b67_ac_dev *m, struct ieee80211_txq *txq)
{
	const struct b67_ac_sta *s = (void *)txq->sta->drv_priv;

	return READ_ONCE(s->rekey) &&
	       (txq->ac != IEEE80211_AC_VO ||
		b67_ac_dma_sta_queued(m->dma, txq->sta));
}

/* The queues that waited are not in mac80211's schedule any more */
static void b67_ac_rekey_sta(void *data, struct ieee80211_sta *sta)
{
	struct b67_wl *wl = data;
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	unsigned int i;

	if (s->rekey && time_after(jiffies, s->rekey))
		WRITE_ONCE(s->rekey, 0);
	if (s->rekey)
		wiphy_delayed_work_queue(wl->hw->wiphy,
					 &wl->ac_dev->rekey_work, 1);
	for (i = 0; i < ARRAY_SIZE(sta->txq); i++)
		if (sta->txq[i])
			ieee80211_schedule_txq(wl->hw, sta->txq[i]);
}

static void b67_ac_rekey_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	unsigned int ac;

	ieee80211_iterate_stations_mtx(hw, b67_ac_rekey_sta, hw->priv);
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++)
		b67_ac_tx_pull(hw->priv, ac);
}

/* Not while the chip is down, and not on a channel without a full CAC */
static bool b67_ac_may_tx(const struct b67_ac_dev *m)
{
	return m->up && !READ_ONCE(m->silent) && !READ_ONCE(m->cac_cut.chan);
}

/* With @more b67_ac_dma_kick() follows */
static void b67_ac_tx(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
		      struct sk_buff *skb, bool more)
{
	struct b67_wl *wl = hw->priv;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct b67_ac_dev *m = wl->ac_dev;
	struct sk_buff_head *q;

	if (info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM) {
		q = &m->group[modparam_ac_mbss ?
			      b67_ac_place(info->control.vif) : 0];
		if (skb_queue_len(q) < B67_AC_GROUP_MAX)
			skb_queue_tail(q, skb);
		else
			ieee80211_free_txskb(hw, skb);
		return;
	}
	if (sta)
		b67_ac_rekey_start(wl, sta, skb);
	if (!b67_ac_may_tx(m) ||
	    b67_ac_dma_tx(m->dma, sta, skb, false, more))
		ieee80211_free_txskb(hw, skb);
}

static void b67_ac_op_tx(struct ieee80211_hw *hw,
			 struct ieee80211_tx_control *control,
			 struct sk_buff *skb)
{
	b67_ac_tx(hw, control->sta, skb, false);
}

/*
 * Frames of mac80211's TX queues as long as the FIFO has room, in the order of
 * airtime. A round comes for each new frame and after TX statuses, so a FIFO
 * that is full always brings another one. The FIFO is kicked once for the
 * frames of a TX queue.
 */
void b67_ac_tx_pull(struct b67_wl *wl, u8 ac)
{
	struct b67_ac_dev *m = wl->ac_dev;
	struct ieee80211_txq *txq;
	struct sk_buff *skb;

	spin_lock_bh(&m->pull_lock);
	rcu_read_lock();
	ieee80211_txq_schedule_start(wl->hw, ac);
	while (b67_ac_dma_queued(m->dma, ac) < B67_AC_TX_INFLIGHT &&
	       (txq = ieee80211_next_txq(wl->hw, ac))) {
		/*
		 * Its station fell asleep during a round, which put the queue
		 * back. mac80211 schedules it again after the wake-up call.
		 */
		if (txq->sta && b67_ac_sta_asleep(txq->sta))
			continue;
		if (txq->sta && b67_ac_rekey_wait(m, txq))
			continue;
		while (b67_ac_dma_queued(m->dma, ac) < B67_AC_TX_INFLIGHT &&
		       (skb = ieee80211_tx_dequeue(wl->hw, txq)))
			b67_ac_tx(wl->hw, txq->sta, skb, true);
		if (m->up)
			b67_ac_dma_kick(m->dma);
		ieee80211_return_txq(wl->hw, txq, false);
	}
	ieee80211_txq_schedule_end(wl->hw, ac);
	rcu_read_unlock();
	spin_unlock_bh(&m->pull_lock);
}

static void b67_ac_op_wake_tx_queue(struct ieee80211_hw *hw,
				    struct ieee80211_txq *txq)
{
	b67_ac_tx_pull(hw->priv, txq->ac);
}

/*
 * mac80211's CAC timer goes on over a restart, but the detector was off. A CAC
 * must listen without a break, so this one must not succeed. No call ends just
 * the CAC: report a radar, as ath10k_recalc_radar_detection() does. That is for
 * a CAC that still runs. If its timer has run out, mac80211 may have ended it
 * before this, or ends it before the report's work: b67_ac_cac_work() comes
 * after both.
 */
static void b67_ac_cac_fail(struct b67_wl *wl)
{
	if (!wl->ac_dev->cac_cut.chan)
		return;
	dev_warn(&wl->core->dev, "restart in a CAC: this CAC does not count\n");
	if (wl->hw->conf.radar_enabled)
		ieee80211_radar_detected(wl->hw, NULL);
	wiphy_work_queue(wl->hw->wiphy, &wl->ac_dev->cac_work);
}

/* An AP may send on the channel only if the cut CAC succeeded: close it */
static void b67_ac_cac_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev, cac_work);

	if (cfg80211_reg_can_beacon(wiphy, &m->cac_cut, NL80211_IFTYPE_AP))
		cfg80211_radar_event(wiphy, &m->cac_cut, GFP_KERNEL);
	WRITE_ONCE(m->cac_cut.chan, NULL);
}

static int b67_ac_op_start(struct ieee80211_hw *hw)
{
	struct b67_wl *wl = hw->priv;
	unsigned int i;
	int err;

	/* An error here in a restart makes mac80211 close all interfaces */
	for (i = 1; ; i++) {
		err = b67_ac_up(wl);
		if (!err)
			return 0;
		dev_err(&wl->core->dev, "up %u of %u failed: %d\n", i,
			B67_AC_UP_TRIES, err);
		if (i == B67_AC_UP_TRIES) {
			wl->mac_held = false;
			/* mac80211 closes them without telling the driver */
			wl->ac_dev->mgd = NULL;
			memset(wl->ac_dev->vifs, 0,
			       sizeof(wl->ac_dev->vifs));
			b67_ac_cac_fail(wl);
			return err;
		}
		msleep(1000);
	}
}

/*
 * After a restart. Until here the chip has no keys, and the frames of a
 * station without a key can stop receive FIFO 2.
 */
static void b67_ac_op_reconfig_complete(struct ieee80211_hw *hw,
					enum ieee80211_reconfig_type type)
{
	struct b67_wl *wl = hw->priv;

	if (!wl->mac_held)
		return;
	wl->mac_held = false;
	b67_lmac_enable(wl);
	b67_ac_cac_fail(wl);
}

static void b67_ac_op_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct b67_wl *wl = hw->priv;

	b67_ac_down(wl);
	wl->mac_held = false;
	b67_ac_cac_fail(wl);
}

/* The place of @vif in a list without a gap, or the first free one, or NULL */
static struct ieee80211_vif **b67_ac_vif_slot(struct ieee80211_vif **list,
					      const struct ieee80211_vif *vif)
{
	unsigned int i;

	for (i = 0; i < B67_AC_BSSES; i++)
		if (!list[i] || list[i] == vif)
			return &list[i];
	return NULL;
}

/* Out of such a list. Whether it was there */
static bool b67_ac_vif_del(struct ieee80211_vif **list,
			   const struct ieee80211_vif *vif)
{
	struct ieee80211_vif **slot = b67_ac_vif_slot(list, vif);

	if (!slot || !*slot)
		return false;
	for (; slot < &list[B67_AC_BSSES - 1]; slot++)
		*slot = slot[1];
	*slot = NULL;
	return true;
}

/*
 * One station or access point, its address the one the microcode
 * acknowledges for. With ac_mbss an access point and more of them or a
 * station: the firmware refuses an address that differs in more than the low
 * bits. mac80211 checks addr_mask only when an address changes, so here it is
 * checked for each interface.
 */
static int b67_ac_op_add_interface(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_dev *m = wl->ac_dev;
	struct ieee80211_vif **slot, *other;

	if (vif->type == NL80211_IFTYPE_MONITOR)
		return 0;
	/* A restart adds the same ones again */
	if (vif->type == NL80211_IFTYPE_STATION) {
		if (m->vifs[1] || (m->mgd && m->mgd != vif))
			return -EOPNOTSUPP;
		slot = &m->mgd;
		other = m->vifs[0];
	} else if (vif->type == NL80211_IFTYPE_AP) {
		slot = b67_ac_vif_slot(m->vifs, vif);
		if (!slot || (slot != m->vifs && m->mgd))
			return -EOPNOTSUPP;
		other = slot == m->vifs ? m->mgd : m->vifs[0];
	} else {
		return -EOPNOTSUPP;
	}
	if (other && !modparam_ac_mbss)
		return -EOPNOTSUPP;
	if (other && !ether_addr_equal_masked(vif->addr, other->addr,
					      b67_ac_addr_mask)) {
		dev_err(&wl->core->dev, "no other interface: its address may differ from the first one's in the low 3 bits only\n");
		return -EINVAL;
	}
	*slot = vif;
	if (m->up)
		b67_ac_self_write(wl);
	if (m->up && m->mbss_on && vif == m->mgd)
		b67_ac_mbss_addr(wl, vif);
	b67_ac_radar_check(wl);
	return 0;
}

static void b67_ac_op_remove_interface(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_dev *m = wl->ac_dev;

	if (vif == m->mgd)
		m->mgd = NULL;
	else if (!b67_ac_vif_del(m->vifs, vif))
		return;
	b67_ac_radar_check(wl);
	if (m->up && (m->vifs[0] || m->mgd)) {
		b67_ac_self_write(wl);
	} else if (m->up) {
		b67_amt_write(wl, B67_AMT_SELF, NULL, 0);
		b67_amt_write(wl, B67_AMT_BSSID, NULL, 0);
	}
}

static bool b67_ac_csa(const struct b67_ac_dev *m)
{
	unsigned int i;

	for (i = 0; i < B67_AC_BSSES && m->aps[i]; i++)
		if (m->aps[i]->bss_conf.csa_active)
			return true;
	return false;
}

/*
 * The chanspec of a channel, or an error where the driver can not work. An AP
 * on radar channels only where the driver finds radar: by the regulatory
 * domain, at 160 MHz always.
 */
static int b67_ac_chan_check(struct b67_wl *wl,
			     const struct cfg80211_chan_def *def)
{
	int chanspec = b67_chandef_chanspec(def);

	if (chanspec < 0)
		return chanspec;
	if (!b67_phy_ac_chanspec_known(chanspec))
		return -EINVAL;
	if (wl->ac_dev->vifs[0] && !b67_phy_ac_radar_known(chanspec) &&
	    (b67_phy_ac_160(chanspec) ||
	     (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) &&
	      !(wl->hw->conf.flags & IEEE80211_CONF_OFFCHANNEL) &&
	      cfg80211_chandef_dfs_required(wl->hw->wiphy, def,
					    NL80211_IFTYPE_AP) > 0))) {
		dev_warn(&wl->core->dev, "no AP on chanspec 0x%04x: %s\n",
			 chanspec,
			 IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) ?
			 "no radar detection there" :
			 "it needs radar detection, B43_NEXT_B67_DFS");
		return -EINVAL;
	}
	return chanspec;
}

/*
 * A calibration, which makes tones, only on a channel where the driver may
 * transmit, after the PHY's init. On a radar channel it waits for the AP's
 * start after the CAC (b67_ac_ap_changed()), at 160 MHz, which has radar
 * channels, for the AP's leave (b67_ac_op_sta_state()): the firmware does not
 * wait, and calibrates before it authenticates. A running AP switches only to one
 * that is past its CAC. With B43_NEXT_B67_DFS, an AP on a radar channel needs
 * the detector's thresholds of the chanspec: an error here fails mac80211's
 * channel context, and with it the CAC.
 */
static int b67_ac_config_chan(struct b67_wl *wl,
			      const struct cfg80211_chan_def *def)
{
	bool tx_ok = !(def->chan->flags & (IEEE80211_CHAN_DISABLED |
					   IEEE80211_CHAN_NO_IR |
					   IEEE80211_CHAN_RADAR));
	int chanspec = b67_ac_chan_check(wl, def);
	struct b67_ac_dev *m = wl->ac_dev;
	int err = 0;

	if (chanspec < 0)
		return chanspec;
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) && m->aps[0])
		tx_ok = true;
	if (m->up && chanspec != wl->chanspec) {
		/* The template is still the old channel's: b67_ac_ap_changed() */
		if (b67_ac_csa(m))
			b67_ac_bss_stop(wl);
		err = b67_ac_set_chanspec(wl, chanspec);
	}
	wl->chanspec = chanspec;
	if (b67_phy_ac_160(chanspec))
		tx_ok = (m->authorized || m->aps[0]) && !m->cal_160;
	else
		tx_ok = tx_ok && m->cal_due;
	if (!err && m->up && tx_ok)
		err = b67_ac_calibrate(wl);
	b67_ac_radar_check(wl);
	return err;
}

static int b67_ac_op_config(struct ieee80211_hw *hw, int radio_idx,
			    u32 changed)
{
	struct b67_wl *wl = hw->priv;
	int err;

	if (changed & IEEE80211_CONF_CHANGE_CHANNEL && hw->conf.chandef.chan) {
		err = b67_ac_config_chan(wl, &hw->conf.chandef);
		wl->ac_dev->chan_err = err;
		if (err) {
			/* It can be a radar's channel */
			if (b67_ac_csa(wl->ac_dev))
				b67_ac_bss_stop(wl);
			return err;
		}
	}
	if (changed & IEEE80211_CONF_CHANGE_POWER && wl->ac_dev->up)
		return b67_ac_set_power(wl);
	return 0;
}

/*
 * mac80211's emulation drops the error of b67_ac_op_config(). With it mac80211
 * stops the APs, whose radio is still on the old channel.
 */
static int b67_ac_op_switch_vif_chanctx(struct ieee80211_hw *hw,
					struct ieee80211_vif_chanctx_switch *vifs,
					int n_vifs,
					enum ieee80211_chanctx_switch_mode mode)
{
	struct b67_wl *wl = hw->priv;
	int err;

	err = ieee80211_emulate_switch_vif_chanctx(hw, vifs, n_vifs, mode);
	return err ?: wl->ac_dev->chan_err;
}

static int b67_ac_op_conf_tx(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif, unsigned int link_id,
			     u16 ac,
			     const struct ieee80211_tx_queue_params *params)
{
	static const u16 shm[IEEE80211_NUM_ACS] = {
		[IEEE80211_AC_VO] = B67_QOS_VOICE,
		[IEEE80211_AC_VI] = B67_QOS_VIDEO,
		[IEEE80211_AC_BE] = B67_QOS_BESTEFFORT,
		[IEEE80211_AC_BK] = B67_QOS_BACKGROUND,
	};
	struct b67_wl *wl = hw->priv;
	int err;

	/* Between a down and mac80211's restart, which sets them again */
	if (!wl->ac_dev->up)
		return 0;
	/* The microcode has one set of them, the first BSS's */
	if (vif->type == NL80211_IFTYPE_AP && vif != wl->ac_dev->vifs[0])
		return 0;
	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	b67_qos_ac_upload(wl, params, shm[ac], B67_AC_RNG);
	b67_lmac_resume(wl);
	return 0;
}

/*
 * Whether an AP can be in addition to the one that is on, as
 * b67_mbss_refusal(). cfg80211 has refused another beacon interval before.
 */
static int b67_ac_op_start_ap(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      struct ieee80211_bss_conf *conf)
{
	struct b67_wl *wl = hw->priv;
	const struct ieee80211_vif *other;
	unsigned int i;

	for (i = 0; i < B67_AC_BSSES && wl->ac_dev->vifs[i]; i++) {
		other = wl->ac_dev->vifs[i];
		/* Also one that is silent: it may send after a channel switch */
		if (other == vif || !other->bss_conf.enable_beacon)
			continue;
		/* B67_SHM_SH_DTIMPER holds one for all */
		if (conf->dtim_period != other->bss_conf.dtim_period) {
			dev_err(&wl->core->dev, "no other BSS: its DTIM period %u is not that of a running one, %u\n",
				conf->dtim_period, other->bss_conf.dtim_period);
			return -EINVAL;
		}
	}
	return 0;
}

/* @vif's beacon goes on or off */
static void b67_ac_ap_list(struct b67_ac_dev *m, struct ieee80211_vif *vif,
			   bool on)
{
	struct ieee80211_vif **slot = b67_ac_vif_slot(m->aps, vif);

	if (!on)
		b67_ac_vif_del(m->aps, vif);
	else if (slot)
		*slot = vif;
}

/* Whether @vif's beacon should be on, but b67_ac_no_cac() kept it off */
static bool b67_ac_ap_silent(struct b67_ac_dev *m,
			     const struct ieee80211_vif *vif)
{
	struct ieee80211_vif **slot = b67_ac_vif_slot(m->aps, vif);

	return vif->bss_conf.enable_beacon && !(slot && *slot);
}

static bool b67_ac_any_silent(struct b67_ac_dev *m)
{
	unsigned int i;

	for (i = 0; i < B67_AC_BSSES && m->vifs[i]; i++)
		if (b67_ac_ap_silent(m, m->vifs[i]))
			return true;
	return false;
}

static void b67_ac_mbss_irqs(struct b67_wl *wl, bool on)
{
	struct b67_ac_dev *m = wl->ac_dev;

	WRITE_ONCE(m->mbss_on, on);
	if (READ_ONCE(m->irq_on))
		b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, b67_ac_irqs(m));
}

/*
 * With ac_mbss, after b67_ac_ap_list(): the mode is on from the first BSS's
 * start to the last one's stop, as the firmware does not change it under a
 * running BSS. Another BSS's beacon comes with the next interrupt. What is
 * common to all, as the TSF, is written for the first one only.
 */
static int b67_ac_mbss_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
			       const struct ieee80211_bss_conf *conf, bool on)
{
	struct b67_ac_dev *m = wl->ac_dev;
	bool empty;
	int err;

	if (!on) {
		ieee80211_purge_tx_queue(wl->hw, &m->group[b67_ac_place(vif)]);
		/* What is in the FIFO goes out after a beacon only */
		if (m->groups &&
		    read_poll_timeout(b67_ac_dma_group_empty, empty, empty,
				      1000, B67_AC_FLUSH_US, false, m->dma))
			dev_warn(&wl->core->dev, "group frames of a BSS that stops are still queued\n");
		b67_ac_mbss_group_done(wl);
		if (m->aps[0])
			return b67_ac_mbss_del(wl, vif, b67_ac_aps(m));
		b67_ac_bss_stop(wl);
		if (!m->mbss_on)
			return 0;
		b67_ac_mbss_irqs(wl, false);
		return b67_ac_mbss_stop(wl, &m->mbss);
	}
	if (!m->mbss_on) {
		err = b67_ac_mbss_start(wl, &m->mbss);
		if (err)
			return err;
		b67_ac_mbss_irqs(wl, true);
	}
	/* Only the first interface has a row (b67_ac_self_write()) */
	err = b67_ac_mbss_add(wl, vif, vif != m->vifs[0] || m->mgd);
	if (err || m->aps[1])
		return err;
	m->mbss_tbtt = READ_ONCE(m->tbtts);
	b67_ac_mbss_beacons(wl, m->aps);
	b67_ac_bss_start(wl, conf, !is_zero_ether_addr(m->bssid));
	return 0;
}

static void b67_ac_ap_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
			      struct ieee80211_bss_conf *conf, u64 changed)
{
	struct b67_ac_dev *m = wl->ac_dev;
	bool on;
	int err;

	/* After a channel switch the AP may send again */
	if (b67_ac_ap_silent(m, vif) && changed & BSS_CHANGED_BEACON)
		changed |= BSS_CHANGED_BEACON_ENABLED;
	if (changed & BSS_CHANGED_BEACON_ENABLED) {
		on = conf->enable_beacon && !b67_ac_no_cac(wl);
		b67_ac_ap_list(m, vif, on);
		WRITE_ONCE(m->silent, b67_ac_any_silent(m));
		/*
		 * After a CAC: the channel's calibration, as the firmware
		 * makes it after the 402 radar polls of its CAC (efw-sweep
		 * 09 and 10, efw-sweep-dfs20 01)
		 */
		if (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) && m->aps[0] &&
		    m->cal_due)
			b67_ac_calibrate(wl);
		if (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) || m->mgd)
			b67_ac_self_write(wl);
		if (modparam_ac_mbss) {
			err = b67_ac_mbss_changed(wl, vif, conf, on);
			if (err)
				dev_err(&wl->core->dev, "BSS at place %u: beacon not %s (%d)\n",
					b67_ac_place(vif), on ? "on" : "off",
					err);
		} else if (m->aps[0]) {
			b67_ac_beacon_work(wl->hw->wiphy, &m->beacon.work);
			b67_ac_bss_start(wl, conf, false);
		} else {
			b67_ac_bss_stop(wl);
			ieee80211_purge_tx_queue(wl->hw, &m->group[0]);
		}
		/* No beacon goes out that could count down */
		if (b67_ac_ap_silent(m, vif) && conf->csa_active)
			ieee80211_csa_finish(vif, 0);
	} else if (changed & BSS_CHANGED_BEACON && m->mbss_on) {
		/*
		 * The next interrupt brings it. But after a channel switch the
		 * beacons are off, until all BSSes have the new channel's
		 */
		if (!b67_ac_csa(m) &&
		    !(b67_read32(wl, B67_MMIO_MACCTL) & B67_MACCTL_AP)) {
			b67_ac_mbss_beacons(wl, m->aps);
			b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
		}
	} else if (changed & BSS_CHANGED_BEACON) {
		b67_ac_beacon_work(wl->hw->wiphy, &m->beacon.work);
		/* Off since a channel switch */
		if (!conf->csa_active)
			b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
	} else if (changed & BSS_CHANGED_BASIC_RATES && vif == m->aps[0]) {
		/* hostapd gives them after its start: the beacons' rate */
		b67_ac_beacon_work(wl->hw->wiphy, &m->beacon.work);
		b67_ac_beacon_tsf(wl, conf, !is_zero_ether_addr(m->bssid));
	}
}

/*
 * The microcode makes the A-MPDUs and the block acks by itself, so a session
 * is only its window in the TX header. mac80211 sorts the received MPDUs.
 */
static int b67_ac_op_ampdu_action(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_ampdu_params *params)
{
	struct b67_ac_sta *s = (void *)params->sta->drv_priv;

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START:
	case IEEE80211_AMPDU_RX_STOP:
		return 0;
	case IEEE80211_AMPDU_TX_START:
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		WRITE_ONCE(s->win[params->tid], params->buf_size);
		return 0;
	case IEEE80211_AMPDU_TX_STOP_CONT:
		WRITE_ONCE(s->win[params->tid], 0);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, params->sta->addr,
						params->tid);
		return 0;
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		WRITE_ONCE(s->win[params->tid], 0);
		return 0;
	}
	return -EOPNOTSUPP;
}

/*
 * A free slot for an authorized VHT beamformee of the AP: the microcode then
 * sounds it and takes its report. A station without a key has no row that
 * could name slot 1 (b67_ac_key_beam()), so it gets slot 0 only.
 */
static void b67_ac_txbf_link(struct b67_wl *wl, struct ieee80211_vif *vif,
			     struct ieee80211_sta *sta)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int slots = s->ptk ? B67_AC_TXBF_SLOTS : 1;
	unsigned int i = 0;
	u16 slot;

	while (i < slots && m->bfee[i])
		i++;
	if (!m->up || s->beam || i == slots ||
	    vif->type != NL80211_IFTYPE_AP ||
	    !(sta->deflink.vht_cap.cap &
	      IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE) ||
	    b67_lmac_suspend(wl))
		return;
	slot = 2 * b67_shm_read16(wl, B67_SHM_SHARED, B67_AC_SH_TXBF_BLK) +
	       B67_AC_TXBF_SLOT0 + i * B67_AC_TXBF_SLOT_LEN;
	/* Not the report of the slot's last station */
	b67_shm_write16(wl, B67_SHM_SHARED, slot,
			b67_shm_read16(wl, B67_SHM_SHARED, slot) &
			~B67_AC_TXBF_W0_REPORT);
	b67_shm_write16(wl, B67_SHM_SHARED, slot + 8, B67_AC_TXBF_W4);
	b67_shm_write16(wl, B67_SHM_SHARED, slot + 10, B67_AC_TXBF_W5);
	b67_shm_write16(wl, B67_SHM_SHARED, slot + 12, B67_AC_TXBF_W6);
	m->bfee[i] = sta;
	WRITE_ONCE(s->beam, i + 1);
	if (s->ptk)
		b67_ac_key_beam(wl, sta, s->ptk);
	b67_lmac_resume(wl);
}

static void b67_ac_txbf_next(void *data, struct ieee80211_sta *sta)
{
	struct b67_wl *wl = data;

	if (((struct b67_ac_sta *)sta->drv_priv)->authorized)
		b67_ac_txbf_link(wl, wl->ac_dev->vifs[0], sta);
}

/*
 * Without the beamformed frames the microcode does not sound the slot. The
 * first beamformee that is still there without one takes it.
 */
static void b67_ac_txbf_unlink(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;

	if (!s->beam)
		return;
	wl->ac_dev->bfee[s->beam - 1] = NULL;
	WRITE_ONCE(s->beam, 0);
	ieee80211_iterate_stations_mtx(wl->hw, b67_ac_txbf_next, wl);
}

/* Of a station: its AP lets it in, or not any more */
static void b67_ac_sta_authorized(struct b67_wl *wl, bool on)
{
	struct b67_ac_dev *m = wl->ac_dev;

	WRITE_ONCE(m->authorized, on);
	if (!on)
		b67_ac_beacon_forget(m);
	if (on && m->up && b67_phy_ac_160(wl->chanspec) && !m->cal_160)
		b67_ac_calibrate(wl);
}

static void b67_ac_sta_count(void *data, struct ieee80211_sta *sta)
{
	(*(unsigned int *)data)++;
}

static int b67_ac_op_sta_state(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       struct ieee80211_sta *sta,
			       enum ieee80211_sta_state old_state,
			       enum ieee80211_sta_state new_state)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	unsigned int stas = 0;

	if (old_state == IEEE80211_STA_NOTEXIST) {
		/*
		 * A key slot for each: hostapd knows max_ap_assoc_sta, but does
		 * not refuse a station for it. A restart adds no station.
		 */
		ieee80211_iterate_stations_mtx(hw, b67_ac_sta_count, &stas);
		if (stas >= B67_AC_STAS && !wl->mac_held)
			return -ENOBUFS;
		skb_queue_head_init(&s->held);
	} else if (new_state == IEEE80211_STA_NOTEXIST) {
		if (wl->ac_dev->ps_sta == sta)
			b67_ac_ps_name(wl, NULL);
		ieee80211_purge_tx_queue(hw, &s->held);
	}
	s->authorized = new_state == IEEE80211_STA_AUTHORIZED;
	if (new_state == IEEE80211_STA_AUTHORIZED)
		b67_ac_txbf_link(hw->priv, vif, sta);
	else if (old_state == IEEE80211_STA_AUTHORIZED)
		b67_ac_txbf_unlink(hw->priv, sta);
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_160) &&
	    vif->type == NL80211_IFTYPE_STATION)
		b67_ac_sta_authorized(wl, new_state == IEEE80211_STA_AUTHORIZED);
	return 0;
}

/*
 * The AP of a station announces a channel switch. At 160 MHz it can be for a
 * radar, so the station does not stay for the countdown: with the error
 * mac80211 disconnects at once. An AP's own switch to a channel that the driver
 * refuses fails here, before the countdown, so hostapd can do something else.
 */
static int b67_ac_op_pre_channel_switch(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif,
					struct ieee80211_channel_switch *ch_switch)
{
	struct b67_wl *wl = hw->priv;

	if (vif->type != NL80211_IFTYPE_STATION || !b67_phy_ac_160(wl->chanspec))
		return min(b67_ac_chan_check(wl, &ch_switch->chandef), 0);
	WRITE_ONCE(wl->ac_dev->authorized, false);
	b67_ac_beacon_forget(wl->ac_dev);
	return -EOPNOTSUPP;
}

/*
 * mac80211 has the power save from the frames' PM bit, and holds its own
 * frames for a station that sleeps. Those in the FIFOs come back suppressed
 * once select 7 names it, and wait in b67_ac_sta.held. At its wake-up they go
 * before mac80211's, which it sends after this call.
 */
static void b67_ac_op_sta_notify(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 enum sta_notify_cmd cmd,
				 struct ieee80211_sta *sta)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_sta *s = (void *)sta->drv_priv;

	WRITE_ONCE(s->asleep, cmd == STA_NOTIFY_SLEEP);
	if (!wl->ac_dev->up)
		return;
	if (cmd == STA_NOTIFY_AWAKE)
		b67_ac_dma_awake(wl->ac_dev->dma, sta);
	b67_ac_ps_kick(wl);
}

/*
 * The answer to a PS-Poll: one frame. A held one is older than those of the TX
 * queue. mac80211 takes the next PS-Poll after the answer's TX status, or
 * after ieee80211_sta_eosp(). Not IEEE80211_TX_CTL_NO_PS_BUFFER: mac80211
 * would free a lost answer with it.
 */
static void b67_ac_op_release_buffered_frames(struct ieee80211_hw *hw,
					      struct ieee80211_sta *sta,
					      u16 tids, int n_frames,
					      enum ieee80211_frame_release_type reason,
					      bool more_data)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	struct b67_wl *wl = hw->priv;
	struct b67_ac_dev *m = wl->ac_dev;
	const struct ieee80211_key_conf *key;
	const u8 tid = __ffs(tids);
	struct ieee80211_tx_info *info;
	struct ieee80211_hdr *hdr;
	unsigned long depth;
	struct sk_buff *skb;
	bool held;

	skb = b67_ac_dma_held(sta, tid, &held);
	if (!held)
		ieee80211_sta_set_buffered(sta, tid, false);
	if (!skb)
		skb = ieee80211_tx_dequeue(hw, sta->txq[tid]);
	if (!skb) {
		ieee80211_sta_eosp(sta);
		return;
	}
	info = IEEE80211_SKB_CB(skb);
	info->flags |= IEEE80211_TX_STATUS_EOSP | IEEE80211_TX_CTL_REQ_TX_STATUS;
	hdr = (void *)skb->data;
	ieee80211_txq_get_depth(sta->txq[tid], &depth, NULL);
	if (more_data || held || depth)
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	/* Not with a key that mac80211 has replaced, as b67_ac_dma_awake() */
	key = info->control.hw_key;
	if (!b67_ac_may_tx(m) || (key && key != READ_ONCE(s->ptk)) ||
	    b67_ac_dma_tx(m->dma, sta, skb, false, false)) {
		ieee80211_free_txskb(hw, skb);
		ieee80211_sta_eosp(sta);
	}
}

/* In any context. The TIM of the next beacon */
static int b67_ac_op_set_tim(struct ieee80211_hw *hw,
			     struct ieee80211_sta *sta, bool set)
{
	struct b67_wl *wl = hw->priv;

	wiphy_delayed_work_queue(hw->wiphy, &wl->ac_dev->beacon, 0);
	return 0;
}

static int b67_ac_op_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			     struct ieee80211_vif *vif,
			     struct ieee80211_sta *sta,
			     struct ieee80211_key_conf *key)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_sta *s = sta ? (void *)sta->drv_priv : NULL;
	bool ptk = s && key->flags & IEEE80211_KEY_FLAG_PAIRWISE;
	int err;

	if (cmd == SET_KEY) {
		err = wl->ac_dev->up ?
			b67_ac_key_set(wl, wl->ac_dev->dma, vif, sta, key) : 1;
		if (!err && ptk)
			WRITE_ONCE(s->ptk, key);
		if (ptk)
			WRITE_ONCE(s->rekey, 0);
		return err;
	}
	if (wl->ac_dev->up)
		b67_ac_key_clear(wl, key);
	/*
	 * mac80211 frees the key after this call, and held frames point to it.
	 * They go now. b67_ac_dma_awake() drops those that come back later.
	 */
	if (ptk) {
		WRITE_ONCE(s->ptk, NULL);
		ieee80211_purge_tx_queue(hw, &s->held);
	}
	return 0;
}

/*
 * Before a station's keys go, as iwlwifi's iwl_mvm_mac_flush_sta(): its frames
 * need them. mac80211 holds the wiphy lock meanwhile.
 */
static void b67_ac_op_flush_sta(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif,
				struct ieee80211_sta *sta)
{
	struct b67_wl *wl = hw->priv;
	bool queued;

	if (!wl->ac_dev->up || wl->mac_held)
		return;
	if (read_poll_timeout(b67_ac_dma_sta_queued, queued, !queued, 1000,
			      B67_AC_FLUSH_US, false, wl->ac_dev->dma, sta))
		dev_warn(&wl->core->dev, "frames of a station that left are still queued\n");
}

/* Of a station, the BSSID's entry of the address match table */
static void b67_ac_op_bss_info_changed(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif,
				       struct ieee80211_bss_conf *conf,
				       u64 changed)
{
	struct b67_wl *wl = hw->priv;

	if (!wl->ac_dev->up)
		return;
	if (vif->type == NL80211_IFTYPE_AP) {
		b67_ac_ap_changed(wl, vif, conf, changed);
		return;
	}
	if (!(changed & BSS_CHANGED_BSSID))
		return;
	if (conf->bssid && !is_zero_ether_addr(conf->bssid)) {
		b67_amt_write(wl, B67_AMT_BSSID, conf->bssid, B67_AMT_F_BSSID_STA);
		ether_addr_copy(wl->ac_dev->bssid, conf->bssid);
	} else {
		b67_amt_write(wl, B67_AMT_BSSID, NULL, 0);
		eth_zero_addr(wl->ac_dev->bssid);
	}
	b67_ac_beacon_forget(wl->ac_dev);
}

/*
 * Not FIF_FCSFAIL and FIF_OTHER_BSS (KEEP_BAD and PROMISC): with them data
 * frames go to RX FIFO 2, and it can then stop for good. The chip's own
 * firmware with a monitor loses it too.
 */
#define B67_AC_FIFS	(FIF_CONTROL | FIF_BCN_PRBRESP_PROMISC | FIF_ALLMULTI)

static void b67_ac_op_configure_filter(struct ieee80211_hw *hw,
				       unsigned int changed,
				       unsigned int *total, u64 multicast)
{
	struct b67_wl *wl = hw->priv;
	struct b67_ac_dev *m = wl->ac_dev;
	u32 f = 0;

	*total &= B67_AC_FIFS;
	if (*total & FIF_CONTROL)
		f |= B67_MACCTL_KEEP_CTL;
	if (*total & FIF_BCN_PRBRESP_PROMISC)
		f |= B67_MACCTL_BEACPROMISC;
	m->filter = f;
	if (m->up)
		b67_ac_filter_write(wl);
}

/*
 * No pairwise cipher that mac80211 would have to do: a station whose key the
 * chip does not have has an upload that stands still for seconds, and can stop
 * receive FIFO 2. TKIP is for the group key of a mixed WPA and WPA2 network,
 * b67_ac_key_set() refuses it as a pairwise key.
 */
static const u32 b67_ac_ciphers[] = {
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
	WLAN_CIPHER_SUITE_BIP_CMAC_256,
	WLAN_CIPHER_SUITE_BIP_GMAC_128,
	WLAN_CIPHER_SUITE_BIP_GMAC_256,
};

/* mac80211 joins @skb to a slow path @head with the fast path's header length */
static bool b67_ac_op_can_aggregate_in_amsdu(struct ieee80211_hw *hw,
					     struct sk_buff *head,
					     struct sk_buff *skb)
{
	return IEEE80211_SKB_CB(head)->control.flags &
	       IEEE80211_TX_CTRL_FAST_XMIT;
}

static const struct ieee80211_ops b67_ac_ops = {
	.add_chanctx		= ieee80211_emulate_add_chanctx,
	.remove_chanctx		= ieee80211_emulate_remove_chanctx,
	.change_chanctx		= ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx	= b67_ac_op_switch_vif_chanctx,
	.tx			= b67_ac_op_tx,
	.wake_tx_queue		= b67_ac_op_wake_tx_queue,
	.start			= b67_ac_op_start,
	.stop			= b67_ac_op_stop,
	.reconfig_complete	= b67_ac_op_reconfig_complete,
	.add_interface		= b67_ac_op_add_interface,
	.remove_interface	= b67_ac_op_remove_interface,
	.start_ap		= b67_ac_op_start_ap,
	.config			= b67_ac_op_config,
	.bss_info_changed	= b67_ac_op_bss_info_changed,
	.configure_filter	= b67_ac_op_configure_filter,
	.conf_tx		= b67_ac_op_conf_tx,
	.set_tim		= b67_ac_op_set_tim,
	.set_key		= b67_ac_op_set_key,
	.flush_sta		= b67_ac_op_flush_sta,
	.ampdu_action		= b67_ac_op_ampdu_action,
	.can_aggregate_in_amsdu	= b67_ac_op_can_aggregate_in_amsdu,
	.sta_state		= b67_ac_op_sta_state,
	.pre_channel_switch	= b67_ac_op_pre_channel_switch,
	.sta_notify		= b67_ac_op_sta_notify,
	.release_buffered_frames = b67_ac_op_release_buffered_frames,
};

/* A VHT MCS map of MCS 0 to 9 for streams 1 to @nss, and none above */
static __le16 b67_ac_vht_map(unsigned int nss)
{
	u16 map = 0xffff;
	unsigned int i;

	for (i = 0; i < nss; i++) {
		map &= ~(IEEE80211_VHT_MCS_NOT_SUPPORTED << (2 * i));
		map |= IEEE80211_VHT_MCS_SUPPORT_0_9 << (2 * i);
	}
	return cpu_to_le16(map);
}

/*
 * HT and VHT of as many streams to receive as RX cores, and to send as TX
 * chains, as b67_band_caps() of the AX; on 2.4 GHz HT only. Of other TX
 * than RX streams, HT has the number of TX streams in its TX parameters.
 */
static void b67_ac_band_caps(struct b67_wl *wl,
			     struct ieee80211_supported_band *band)
{
	struct ieee80211_sta_vht_cap *vht = &band->vht_cap;
	struct ieee80211_sta_ht_cap *ht = &band->ht_cap;
	bool txbf = modparam_ac_txbf && wl->ac.vasip;
	/*
	 * Bit 8 without a sw_rxchain_mask key gives no RX core. One stream
	 * then, not none: HT has no set without MCS 0-7 (inference: no trace
	 * shows what such a radio receives).
	 */
	unsigned int nrx = hweight8(b67_phy_ac_rxcores(wl)) ? : 1;
	unsigned int ntx = b67_phy_ac_txchains(wl);
	const bool w160 = b67_ac_may_160() && band->band == NL80211_BAND_5GHZ;

	ht->ht_supported = true;
	ht->cap = IEEE80211_HT_CAP_LDPC_CODING |
		  IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		  WLAN_HT_CAP_SM_PS_DISABLED << IEEE80211_HT_CAP_SM_PS_SHIFT |
		  IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40;
	ht->ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	ht->ampdu_density = IEEE80211_HT_MPDU_DENSITY_8;
	memset(ht->mcs.rx_mask, 0xff, nrx);
	ht->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	if (ntx != nrx)
		ht->mcs.tx_params |=
			IEEE80211_HT_MCS_TX_RX_DIFF |
			FIELD_PREP(IEEE80211_HT_MCS_TX_MAX_STREAMS_MASK, ntx - 1);

	if (band->band == NL80211_BAND_2GHZ)
		return;
	vht->vht_supported = true;
	/*
	 * MPDUs of up to 11454 bytes, as the chip's own firmware says on the
	 * AP-344: mac80211 makes A-MSDUs no longer than both sides take
	 */
	vht->cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 |
		   IEEE80211_VHT_CAP_RXLDPC | IEEE80211_VHT_CAP_SHORT_GI_80 |
		   IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK;
	/* An NDP of the four RF cores. mac80211 keeps the beamformees' bit */
	if (txbf)
		vht->cap |= IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
			    (B67_PHY_AC_CORES - 1) <<
			    IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_SHIFT;
	/*
	 * At 160 MHz each 80 MHz has two RF cores. Without the extended NSS
	 * of 802.11-2020 9.4.2.157.2 the two streams are for all widths.
	 */
	if (w160) {
		vht->cap |= IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160MHZ |
			    IEEE80211_VHT_CAP_SHORT_GI_160;
		nrx = min(nrx, 2);
		ntx = min(ntx, 2);
	}
	vht->vht_mcs.rx_mcs_map = b67_ac_vht_map(nrx);
	vht->vht_mcs.tx_mcs_map = b67_ac_vht_map(ntx);
}

/* Whether the PHY has the rows of the 5 GHz chanspec @bw at centre @chan */
static bool b67_ac_wide_known(unsigned int chan, unsigned int bw)
{
	return b67_phy_ac_chanspec_known(B67_CHANSPEC_BAND_5G |
					 FIELD_PREP(B67_CHANSPEC_BW, bw) |
					 chan);
}

/* The widths of 20 MHz channel @chan: those that the PHY has rows of */
static u32 b67_ac_chan_flags(unsigned int chan)
{
	/* The 160 MHz channel that has @chan, of 36 to 64 and 100 to 128 */
	const unsigned int c160 = chan < 100 ? 50 : 114;
	u32 flags = 0;

	/* Without the option, or of 114, whose upper half has no rows */
	if (!b67_ac_may_160() || chan > c160 + 14 ||
	    !b67_ac_wide_known(c160, B67_CHANSPEC_BW_160))
		flags |= IEEE80211_CHAN_NO_160MHZ;
	if (!b67_ac_wide_known(chan - 2, B67_CHANSPEC_BW_40))
		flags |= IEEE80211_CHAN_NO_HT40MINUS;
	if (!b67_ac_wide_known(chan + 2, B67_CHANSPEC_BW_40))
		flags |= IEEE80211_CHAN_NO_HT40PLUS;
	if (!b67_ac_wide_known(chan - 6, B67_CHANSPEC_BW_80) &&
	    !b67_ac_wide_known(chan - 2, B67_CHANSPEC_BW_80) &&
	    !b67_ac_wide_known(chan + 2, B67_CHANSPEC_BW_80) &&
	    !b67_ac_wide_known(chan + 6, B67_CHANSPEC_BW_80))
		flags |= IEEE80211_CHAN_NO_80MHZ;
	/*
	 * 100 to 144 have rows of 80 MHz but none of 40 MHz. hostapd
	 * starts no 80 MHz AP where the primary's 40 MHz pair is not allowed.
	 * A 40 MHz chandef there still gets -EINVAL.
	 */
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) &&
	    !(flags & IEEE80211_CHAN_NO_80MHZ))
		flags &= (chan - 36) / 4 % 2 ? ~IEEE80211_CHAN_NO_HT40MINUS :
					       ~IEEE80211_CHAN_NO_HT40PLUS;
	return flags;
}

/*
 * The 20 MHz channels of b67_ac_chans_2g[]. cfg80211 sets the HT40 flags of
 * 2.4 GHz: the rows have every 40 MHz centre of these channels.
 */
static int b67_ac_band_2g(struct b67_wl *wl)
{
	struct ieee80211_supported_band *band = &wl->ac_dev->band_2g;
	struct ieee80211_channel *ch;
	unsigned int i, n = 0;

	ch = devm_kcalloc(&wl->core->dev, ARRAY_SIZE(b67_ac_chans_2g),
			  sizeof(*ch), GFP_KERNEL);
	if (!ch)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(b67_ac_chans_2g); i++) {
		u16 cs = b67_ac_chans_2g[i].chanspec;

		if (!b67_ac_20mhz(cs))
			continue;
		ch[n].band = NL80211_BAND_2GHZ;
		ch[n].center_freq = ieee80211_channel_to_frequency(cs & 0xff,
							NL80211_BAND_2GHZ);
		ch[n].hw_value = cs;
		ch[n].max_power = B67_AC_POWER_MAX_2G;
		n++;
	}
	band->band = NL80211_BAND_2GHZ;
	band->channels = ch;
	band->n_channels = n;
	band->bitrates = b67_ac_rates_2g;
	band->n_bitrates = ARRAY_SIZE(b67_ac_rates_2g);
	b67_ac_band_caps(wl, band);
	wl->hw->wiphy->bands[NL80211_BAND_2GHZ] = band;
	return 0;
}

/* The 20 MHz channels of b67_phy_ac_chans[] */
static int b67_ac_band(struct b67_wl *wl)
{
	struct ieee80211_supported_band *band = &wl->ac_dev->band_5g;
	struct ieee80211_channel *ch;
	unsigned int i, n = 0;

	ch = devm_kcalloc(&wl->core->dev, b67_phy_ac_n_chans, sizeof(*ch),
			  GFP_KERNEL);
	if (!ch)
		return -ENOMEM;
	for (i = 0; i < b67_phy_ac_n_chans; i++) {
		u16 cs = b67_phy_ac_chans[i].chanspec;

		if (!b67_ac_20mhz(cs))
			continue;
		ch[n].band = NL80211_BAND_5GHZ;
		ch[n].center_freq = ieee80211_channel_to_frequency(cs & 0xff,
							NL80211_BAND_5GHZ);
		ch[n].hw_value = cs;
		ch[n].max_power = B67_AC_POWER_MAX;
		ch[n].flags = b67_ac_chan_flags(cs & 0xff);
		n++;
	}
	band->band = NL80211_BAND_5GHZ;
	band->channels = ch;
	band->n_channels = n;
	band->bitrates = b67_ac_rates;
	band->n_bitrates = ARRAY_SIZE(b67_ac_rates);
	b67_ac_band_caps(wl, band);
	wl->hw->wiphy->bands[NL80211_BAND_5GHZ] = band;
	return 0;
}

/*
 * The bands of the devid in the board's data: those that the BCM4366c0's
 * firmware gives for that devid in the board's NVRAM (brcmfmac on the
 * RT-AC86U, devids 0x4300 to 0x43ff). 0 without a devid or for another one:
 * every BCM4366c0 has PCI device ID 0x4365, so it does not tell the band.
 */
static u8 b67_ac_bands(struct bcmn_device *core)
{
	switch (core->bus->sprom.dev_id) {
	case 0x43c0:
	case 0x43c3:
	case 0x43ca:
		return BIT(NL80211_BAND_2GHZ) | BIT(NL80211_BAND_5GHZ);
	case 0x43c2:
	case 0x43c5:
	case 0x43cc:
		return BIT(NL80211_BAND_5GHZ);
	case 0x43c1:
	case 0x43c4:
	case 0x43c6 ... 0x43c9:
	case 0x43cb:
	case 0x43cd ... 0x43cf:
		return BIT(NL80211_BAND_2GHZ);
	}
	return 0;
}

/* The first channel of a band that is not disabled, or NULL */
static struct ieee80211_channel *
b67_ac_first_chan(const struct ieee80211_supported_band *band)
{
	unsigned int i;

	for (i = 0; band && i < band->n_channels; i++)
		if (!(band->channels[i].flags & IEEE80211_CHAN_DISABLED))
			return &band->channels[i];
	return NULL;
}

/* The channel of a chanspec in its band, or NULL */
static struct ieee80211_channel *
b67_ac_chan(const struct ieee80211_supported_band *band, u16 chanspec)
{
	unsigned int i;

	for (i = 0; band && i < band->n_channels; i++)
		if (band->channels[i].hw_value == chanspec)
			return &band->channels[i];
	return NULL;
}

static void b67_ac_drop_band(struct b67_wl *wl, enum nl80211_band band)
{
	struct wiphy *wiphy = wl->hw->wiphy;

	if (!wiphy->bands[band])
		return;
	devm_kfree(&wl->core->dev, wiphy->bands[band]->channels);
	wiphy->bands[band] = NULL;
}

/*
 * The first chanspec: the first channel that the devid's bands and
 * ieee80211-freq-limit leave, or ac_chanspec. b67 has one band per radio,
 * so the other band is dropped.
 */
static int b67_ac_pick_band(struct b67_wl *wl)
{
	struct wiphy *wiphy = wl->hw->wiphy;
	struct bcmn_device *core = wl->core;
	struct ieee80211_channel *ch;
	enum nl80211_band band;

	if (!b67_ac_first_chan(wiphy->bands[NL80211_BAND_2GHZ]))
		b67_ac_drop_band(wl, NL80211_BAND_2GHZ);
	if (!b67_ac_first_chan(wiphy->bands[NL80211_BAND_5GHZ]))
		b67_ac_drop_band(wl, NL80211_BAND_5GHZ);
	/* Of both bands, the chip's default one */
	if (wiphy->bands[NL80211_BAND_2GHZ] &&
	    (!wiphy->bands[NL80211_BAND_5GHZ] ||
	     b67_chanspec_2g(wl->chip->chanspec[0])))
		band = NL80211_BAND_2GHZ;
	else
		band = NL80211_BAND_5GHZ;
	ch = b67_ac_first_chan(wiphy->bands[band]);
	if (ch)
		wl->chanspec = ch->hw_value;
	if (core->bus->num < ARRAY_SIZE(modparam_ac_chanspec) &&
	    modparam_ac_chanspec[core->bus->num])
		wl->chanspec = modparam_ac_chanspec[core->bus->num];
	band = b67_chanspec_2g(wl->chanspec) ? NL80211_BAND_2GHZ :
					       NL80211_BAND_5GHZ;
	ch = b67_ac_chan(wiphy->bands[band], wl->chanspec);
	if (!wiphy->bands[band] ||
	    (ch && ch->flags & IEEE80211_CHAN_DISABLED)) {
		dev_err(&core->dev, "chanspec 0x%04x: not in the board's bands\n",
			wl->chanspec);
		return -EINVAL;
	}
	if (!b67_ac_20mhz(wl->chanspec) ||
	    !b67_phy_ac_chanspec_known(wl->chanspec)) {
		dev_err(&core->dev, "chanspec 0x%04x: not one with init data\n",
			wl->chanspec);
		return -EINVAL;
	}
	b67_ac_drop_band(wl, band == NL80211_BAND_2GHZ ? NL80211_BAND_5GHZ :
							 NL80211_BAND_2GHZ);
	return 0;
}

/* As b43_get_mac_address(): of the core's node or of its PCI device's */
static int b67_ac_of_addr(struct bcmn_device *core, u8 *addr)
{
	int err = of_get_mac_address(core->dev.of_node, addr);

	if (err == -ENODEV)
		err = of_get_mac_address(core->bus->dev->of_node, addr);
	return err;
}

/* The radar types to match follow the DFS region (b67_ac_radar_region()) */
static void b67_ac_reg_notifier(struct wiphy *wiphy,
				struct regulatory_request *request)
{
	struct b67_wl *wl = wiphy_to_ieee80211_hw(wiphy)->priv;

	b67_ac_radar_region(wl->ac_dev->radar, request->dfs_region);
}

int b67_ac_probe(struct bcmn_device *core, const struct b67_chip *chip)
{
	struct ieee80211_hw *hw;
	struct b67_wl *wl;
	unsigned int i;
	u8 bands;
	int err;

	hw = ieee80211_alloc_hw(sizeof(*wl), &b67_ac_ops);
	if (!hw)
		return -ENOMEM;
	wl = hw->priv;
	wl->hw = hw;
	wl->core = core;
	wl->chip = chip;
	bands = b67_ac_bands(core) ?:
		BIT(NL80211_BAND_2GHZ) | BIT(NL80211_BAND_5GHZ);
	wl->ac_dev = devm_kzalloc(&core->dev, sizeof(*wl->ac_dev), GFP_KERNEL);
	if (!wl->ac_dev) {
		err = -ENOMEM;
		goto err_free;
	}
	wl->ac_dev->dma = b67_ac_dma_alloc(wl);
	if (!wl->ac_dev->dma) {
		err = -ENOMEM;
		goto err_free;
	}
	wiphy_delayed_work_init(&wl->ac_dev->watchdog, b67_ac_watchdog);
	wiphy_delayed_work_init(&wl->ac_dev->beacon, b67_ac_beacon_work);
	spin_lock_init(&wl->ac_dev->pull_lock);
	for (i = 0; i < B67_AC_PLACES; i++)
		skb_queue_head_init(&wl->ac_dev->group[i]);
	wiphy_work_init(&wl->ac_dev->group_work, b67_ac_group_work);
	wiphy_work_init(&wl->ac_dev->ps_work, b67_ac_ps_work);
	wiphy_work_init(&wl->ac_dev->cac_work, b67_ac_cac_work);
	wiphy_delayed_work_init(&wl->ac_dev->rekey_work, b67_ac_rekey_work);
	mutex_init(&wl->ac_dev->service);
	err = b67_ac_of_addr(core, wl->addr);
	if (err == -EPROBE_DEFER)
		goto err_dma;
	if (err && is_valid_ether_addr(core->bus->sprom.il0mac))
		ether_addr_copy(wl->addr, core->bus->sprom.il0mac);
	else if (err)
		eth_random_addr(wl->addr);
	err = b67_request_all_fw(wl);
	if (err)
		goto err_fw;
	/* The beams need the VASIP program, which the chip's firmware loads */
	wl->ac.vasip = b67_phy_ac_vasip_ok(wl);
	if (wl->ac.vasip)
		dev_info(&core->dev, "VASIP files %s and %s: each up loads them\n",
			 wl->chip->vasip_prog, wl->chip->vasip_data);
	else
		dev_info(&core->dev, "no valid VASIP files: no beamforming\n");
	if (bands & BIT(NL80211_BAND_2GHZ)) {
		err = b67_ac_band_2g(wl);
		if (err)
			goto err_fw;
	}
	if (bands & BIT(NL80211_BAND_5GHZ)) {
		err = b67_ac_band(wl);
		if (err)
			goto err_fw;
	}
	SET_IEEE80211_DEV(hw, &core->dev);
	wiphy_read_of_freq_limits(hw->wiphy);
	err = b67_ac_pick_band(wl);
	if (err)
		goto err_fw;
	if (modparam_ac_mbss) {
		hw->wiphy->iface_combinations = b67_ac_mbss_comb;
		hw->wiphy->n_iface_combinations =
			ARRAY_SIZE(b67_ac_mbss_comb);
		/* As rt2x00dev.c */
		hw->wiphy->addr_mask[ETH_ALEN - 1] = B67_AC_PLACES - 1;
	}
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_DFS) &&
	    !b67_chanspec_2g(wl->chanspec)) {
		wl->ac_dev->radar = b67_ac_radar_alloc(wl);
		if (!wl->ac_dev->radar) {
			err = -ENOMEM;
			goto err_fw;
		}
		if (!modparam_ac_mbss)
			b67_ac_radar_wiphy(hw->wiphy);
		hw->wiphy->reg_notifier = b67_ac_reg_notifier;
	}

	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_AP) |
				     BIT(NL80211_IFTYPE_AP_VLAN) |
				     BIT(NL80211_IFTYPE_MONITOR);
	hw->wiphy->software_iftypes |= BIT(NL80211_IFTYPE_AP_VLAN);
	hw->wiphy->flags |= WIPHY_FLAG_HAS_CHANNEL_SWITCH;
	hw->wiphy->max_ap_assoc_sta = B67_AC_STAS;
	hw->wiphy->cipher_suites = b67_ac_ciphers;
	hw->wiphy->n_cipher_suites = ARRAY_SIZE(b67_ac_ciphers);
	hw->queues = B67_AC_TX_FIFOS;
	hw->max_rates = B67_AC_TX_RATES_MAX;
	hw->max_rate_tries = 7;
	ieee80211_hw_set(hw, RX_INCLUDES_FCS);
	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	/* No fallback to software, so AP_VLAN is ours to offer, as ath10k */
	ieee80211_hw_set(hw, SW_CRYPTO_CONTROL);
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	ieee80211_hw_set(hw, SUPPORTS_AMSDU_IN_AMPDU);
	ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
	ieee80211_hw_set(hw, TX_AMSDU);
	hw->sta_data_size = sizeof(struct b67_ac_sta);
	/* As tested; of 1500 bytes the length above ends them at seven */
	hw->max_tx_fragments = 8;
	wiphy_ext_feature_set(hw->wiphy,
			      NL80211_EXT_FEATURE_CAN_REPLACE_PTK0);
	/* The TX status has the airtime */
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_AIRTIME_FAIRNESS);
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_AQL);
	SET_IEEE80211_PERM_ADDR(hw, wl->addr);
	bcmn_set_drvdata(core, hw);
	err = ieee80211_register_hw(hw);
	if (err)
		goto err_fw;
	b67_ac_dma_debugfs(wl->ac_dev->dma, hw->wiphy->debugfsdir);
	debugfs_create_u32("b67_tx_stalls", 0400, hw->wiphy->debugfsdir,
			   &wl->ac_dev->stalls);
	wl->ac_dev->temp_file.array = wl->ac_dev->temp;
	wl->ac_dev->temp_file.n_elements = ARRAY_SIZE(wl->ac_dev->temp);
	debugfs_create_u32_array("b67_temp", 0400, hw->wiphy->debugfsdir,
				 &wl->ac_dev->temp_file);
	debugfs_create_u32("b67_rx_underflows", 0400, hw->wiphy->debugfsdir,
			   &wl->ac_dev->rx_uflows);
	debugfs_create_x32("b67_dma_errors", 0400, hw->wiphy->debugfsdir,
			   &wl->ac_dev->dma_errs);
	if (wl->ac_dev->radar) {
		b67_ac_radar_debugfs(wl->ac_dev->radar);
		dev_warn(&core->dev, "B43_NEXT_B67_DFS: radar channels for tests only, not a certified detector\n");
	}
	dev_info(&core->dev, "BCM4366c0, rev 65: %s\n",
		 b67_chanspec_2g(wl->chanspec) ? "2.4 GHz" : "5 GHz");
	return 0;

err_fw:
	b67_release_all_fw(wl);
	b67_ac_radar_free(wl->ac_dev->radar);
err_dma:
	b67_ac_dma_free(wl->ac_dev->dma);
err_free:
	ieee80211_free_hw(hw);
	return err;
}

void b67_ac_remove(struct bcmn_device *core)
{
	struct ieee80211_hw *hw = bcmn_get_drvdata(core);
	struct b67_wl *wl = hw->priv;

	ieee80211_unregister_hw(hw);
	b67_release_all_fw(wl);
	b67_ac_radar_free(wl->ac_dev->radar);
	b67_ac_dma_free(wl->ac_dev->dma);
	ieee80211_free_hw(hw);
}
